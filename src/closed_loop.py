"""Closed-loop runner: the nominal MPC flying a plan on a simulator (notebook entry 05, "Simulator versus controller
timing", with implementation (b) of entry 06, section 11).

One control period, starting at t_k:
  1. read the state; 2. solve the MPC for the command that will act from t_{k+1};
  3. meanwhile hold the previous command over the plant steps of this period, each one through the injected delay
     buffer (entry 05 step 4a, entry 07 section 1), then the simulator's lag, mixer and rigid body (steps 4b to 4d).
The one-period computation delay is thus in the loop and known to the MPC. The injected delay is in the plant only.

The simulator is anything with h, state() and step(f_cmd): src/sim_mujoco.MujocoSim, or a reference plant.
"""
import json
import pathlib
import time
import tomllib
from collections import deque
from dataclasses import asdict, dataclass

import numpy as np

from . import params as P
from .nominal_mpc import KINDS, MpcDesign, NominalMPC, heading_split
from .plans import make_plan
from .plant import POS, QUAT, hover_state
from .rotation import rotation_matrix


class DelayBuffer:
    """Releases each command exactly D after it entered, in whole plant steps (entry 05, step 4a; entry 07, s.3)."""

    def __init__(self, delay, h, initial):
        n = int(round(delay / h))
        if abs(n * h - delay) > 1e-12:
            raise ValueError("the injected delay must be a whole number of plant steps")
        self.queue = deque([np.array(initial, float)] * n)

    def __call__(self, command):
        self.queue.append(command)
        return self.queue.popleft()


@dataclass
class FlightLog:
    """One row per control period, taken at t_k before the solve."""
    t: np.ndarray               # s
    state: np.ndarray           # (n, 17) state of src/plant.py
    reference: np.ndarray       # (n, 4) planned x, y, z, psi
    command: np.ndarray         # (n, 4) commanded rotor thrusts computed at t_k, acting from t_k + dt [N]
    active: np.ndarray          # (n, 6) active constraint rows over the horizon, by nominal_mpc.KINDS
    slacks: np.ndarray          # (n, 2) tilt [rad], altitude [m]
    status: np.ndarray          # DAQP exit flag
    iterations: np.ndarray
    solve_time: np.ndarray      # s, DAQP iterations; the three times are the only fields that are not reproducible
    setup_time: np.ndarray      # s, DAQP set-up
    wall_time: np.ndarray       # s, the whole controller call in Python
    diverged: bool              # stopped early at the position-error limit

    @property
    def error(self):
        """(n, 3) position minus plan, world axes [m]."""
        return self.state[:, POS] - self.reference[:, :3]

    @property
    def tilt(self):
        """(n,) angle between body z and vertical [rad] (entry 03: cos = R_33)."""
        return np.array([np.arccos(np.clip(rotation_matrix(q)[2, 2], -1, 1)) for q in self.state[:, QUAT]])

    @property
    def yaw_error(self):
        """(n,) heading minus planned yaw, wrapped [rad]."""
        psi = np.array([heading_split(q)[0] for q in self.state[:, QUAT]])
        return (psi - self.reference[:, 3] + np.pi) % (2 * np.pi) - np.pi

    def save(self, path, **metadata):
        """Arrays to path.npz, and the settings of the run to path.json."""
        path = pathlib.Path(path)
        path.parent.mkdir(parents=True, exist_ok=True)
        arrays = {k: v for k, v in vars(self).items() if k != "diverged"}
        np.savez_compressed(path.with_suffix(".npz"), kinds=np.array(KINDS), diverged=self.diverged, **arrays)
        path.with_suffix(".json").write_text(json.dumps(metadata, indent=1))


def start_state(plan, offset=(0.0, 0.0, 0.0)):
    """Hover at the plan's first point (entry 04), moved by offset. Zero yaw only, which all Phase 3 plans have."""
    return hover_state(plan.flat(0.0)[0, 0, :3] + np.asarray(offset))


def fly(mpc, sim, plan, duration, delay=0.0, correction=None, stop_position_error=np.inf):
    """Fly plan for duration seconds from the simulator's current state. Resets the controller, not the simulator.

    correction is passed to NominalMPC.control every period (a constant or per-sample shift, or a function of t).
    """
    dt = mpc.design.dt
    substeps = int(round(dt / sim.h))
    if abs(substeps * sim.h - dt) > 1e-12:
        raise ValueError("the control period must be a whole number of plant steps")
    mpc.reset()
    buffer = DelayBuffer(delay, sim.h, np.full(4, P.f_hover))
    in_flight = np.full(4, P.f_hover)
    rows, diverged = [], False
    for k in range(int(round(duration / dt))):
        t = k * dt
        x, ref = sim.state(), plan.flat(t)[0, 0]
        if not np.linalg.norm(x[POS] - ref[:3]) < stop_position_error:      # also true for a NaN state
            diverged = True
            break
        shift = correction(t) if callable(correction) else correction
        tic = time.perf_counter()
        command, sol = mpc.control(x, t, plan, shift)
        wall = time.perf_counter() - tic
        rows.append((t, x, ref, command, [sol.active[c] for c in KINDS], sol.slacks, sol.status, sol.iterations,
                     sol.solve_time, sol.setup_time, wall))
        for _ in range(substeps):
            sim.step(buffer(in_flight))
        in_flight = command
    return FlightLog(*(np.array(column) for column in zip(*rows)), diverged)


def load_config(path):
    """Configuration file as a dict of tables."""
    with open(path, "rb") as file:
        return tomllib.load(file)


def design_from(config, **changes):
    """MpcDesign from the [mpc] table, with any changes."""
    return MpcDesign(**{**config["mpc"], **changes})


def flight_from(config, name):
    """(plan, duration) of the flight called name."""
    table = dict(config["flights"][name])
    duration = table.pop("duration")
    return make_plan(**table), duration


def score(log, head=0.0, tail=0.0):
    """Tracking, tilt, constraint and solve-time summary over [head, end - tail] (errors in m, angles in rad, s)."""
    dt = log.t[1] - log.t[0]
    keep = (log.t >= head - 1e-9) & (log.t < log.t[-1] + dt - tail - 1e-9)
    e, distance = log.error[keep], np.linalg.norm(log.error[keep], axis=1)
    return dict(rms=np.sqrt(np.mean(distance**2)), max=distance.max(), rms_axis=np.sqrt(np.mean(e**2, axis=0)),
                mean_axis=e.mean(axis=0), max_axis=np.abs(e).max(axis=0), yaw_max=np.abs(log.yaw_error[keep]).max(),
                tilt_max=log.tilt[keep].max(), active_periods=int((log.active[keep].sum(axis=1) > 0).sum()),
                active_rows=dict(zip(KINDS, log.active[keep].max(axis=0).tolist())), periods=int(keep.sum()),
                solve_median=np.median(log.solve_time), solve_p99=np.quantile(log.solve_time, 0.99),
                solve_max=log.solve_time.max(), setup_median=np.median(log.setup_time), wall_max=log.wall_time.max(),
                iterations_max=int(log.iterations.max()))


def metadata(config, name, mpc, sim, **extra):
    """What is needed to repeat a run, for FlightLog.save."""
    return dict(flight=name, config=config, design=asdict(mpc.design), h=sim.h, **extra)
