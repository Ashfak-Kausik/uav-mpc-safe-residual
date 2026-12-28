"""Shared by the Phase 3 stability runs: hover with a small start offset, and the growth rate read from the flight."""
import pathlib
import sys

import numpy as np

ROOT = pathlib.Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from src import params as P  # noqa: E402
from src.closed_loop import design_from, flight_from, fly, load_config, start_state  # noqa: E402
from src.nominal_mpc import NominalMPC, heading_split  # noqa: E402
from src.sim_mujoco import MujocoSim  # noqa: E402

CONFIG = load_config(ROOT / "configs" / "phase3_nominal.toml")


def start_offset():
    """The same small random position offset for every run (seed and length from the configuration file)."""
    v = np.random.default_rng(CONFIG["perturbation"]["seed"]).normal(size=3)
    return CONFIG["perturbation"]["position"] * v / np.linalg.norm(v)


def hover_with_delay(delay, seconds=12.0, dt=0.010, horizon=20, h=None, inertia=P.I_full):
    """Hover in MuJoCo from the small offset, with an injected delay. Returns the log."""
    plan, _ = flight_from(CONFIG, "hover")
    sim = MujocoSim(start_state(plan, start_offset()), h or CONFIG["sim"]["h"], inertia=inertia)
    return fly(NominalMPC(design_from(CONFIG, dt=dt, horizon=horizon)), sim, plan, seconds, delay=delay,
               stop_position_error=CONFIG["sim"]["stop_position_error"])


def measured_rate(log, skip=1.0, width=0.5, low=1e-9, high=0.05):
    """Growth rate [1/s]: slope of ln(RMS tilt) over windows of `width` s, after `skip` s for the fast modes to fade.

    Only windows whose RMS tilt lies in [low, high] rad count: above rounding, and small enough for the loop to be
    linear with no constraint active. Comparable with src.loop_analysis.growth_rate. NaN if fewer than 3 windows.
    """
    tilt = np.array([np.linalg.norm(heading_split(q)[1]) for q in log.state[:, 6:10]])
    n = int(round(width / (log.t[1] - log.t[0])))
    m = len(tilt) // n
    rms = np.sqrt((tilt[:m * n].reshape(m, n) ** 2).mean(axis=1))
    quiet = log.active[:m * n].sum(axis=1).reshape(m, n).max(axis=1) == 0
    centre = (np.arange(m) + 0.5) * width
    use = (centre > skip) & (rms > low) & (rms < high) & quiet
    return np.polyfit(centre[use], np.log(rms[use]), 1)[0] if use.sum() >= 3 else np.nan
