"""Phase 4C: corrections that read the state, on the frozen MPC. Shared by predictions, flights and tables.

Nothing in src/ is changed. The correction reaches the MPC through its existing entrance, the shift of the reference window.

The stand-in for an imperfect learned correction (entry 10, section 9):
  shift of window sample i = trust * ( oracle(sample i) + part ),   part = g * S_DELTA * K * (state - planned state) / DEV
The part is the same for the whole window, as in entry 10. The planned state is the exact motion of the plan (entry 08, section 8), so on the plan
the part is zero and the correction has the right size. The realistic case is the averaging mass estimator of entry 10 over
0.1 s, in the right direction, ALONE: it is meant to find the mass itself, so it gets no oracle.

Every case is flown twice: "on", started on the plan, and "off", started 1 mm away from it. The difference between the two is a disturbance on
the flown path; its growth rate says whether the loop is stable there. The worlds "model" and "mujoco" are those of
phase4b_common.py. Every flight is stored as soon as it is finished and is never computed twice.
"""
import functools
import json
import multiprocessing as mp
import sys

import numpy as np

import phase4a_grid
from phase3_common import CONFIG, ROOT, NominalMPC, design_from, flight_from, start_offset, start_state
from phase4a2_model import Effect
from phase4a_flights import summary
from phase4a_grid import DT, LOST_ERROR
from phase4a_predict import predict
from phase4b_common import SCORED, cached, dump, name_of, slug
from src.faults import Fault, fly_fault
from src.linear_model import flatness_maps, planned_parts
from src.nominal_mpc import QUAT, POS, RATE, VEL, heading_split
from src.oracle import Oracle, Shift
from src import params as P

sys.path.insert(0, str(ROOT / "notebook" / "checks"))
import state10  # noqa: E402
from loop10 import DEV_RIGID, S_DELTA  # noqa: E402

OUT = ROOT / "results" / "phase4c"
SECONDS, N = 9.0, 900
FLIGHTS = ("hover", "figure8", "tilted_circle")
FAULTS = {"no fault": Fault(), "delay 10 ms": Fault(delay=0.01), "delay 20 ms": Fault(delay=0.02), "lag x0.5": Fault(lag=0.5),
          "lag x2": Fault(lag=2.0), "mass x1.2": Fault(mass=1.2), "offset 1 mm": Fault(offset=(0.001, 0.0))}
WINDOW = 10                                      # samples of the mass estimator
MAPS = [f"{c}{s}" for c in state10.channels() for s in "+-"] + ["estimator"]
MULTIPLES = (0, 0.25, 0.5, 0.75, 0.9, 1.1, 1.5)
for _name in FLIGHTS:
    phase4a_grid.PROPOSED[_name] = (flight_from(CONFIG, _name)[0], SECONDS)


def linear(fault):
    """Arguments of state10 for a fault."""
    return dict(mass_ratio=fault.mass, drag_scale=fault.drag, tau_ratio=fault.lag, D=fault.delay, offset=fault.offset)


@functools.lru_cache(maxsize=None)
def limit(which, fault, sim_h=0.001):
    """Gain at which the linear loop at hover loses stability; sim_h None: exact plant, otherwise the simulator's own steps."""
    if which == "estimator":
        return float(state10.limit_estimator(WINDOW, sim_h=sim_h, **linear(fault)))
    return float(state10.limit(state10.channels()[which[:-1]], 1 if which[-1] == "+" else -1, sim_h=sim_h, **linear(fault)))


@functools.lru_cache(maxsize=None)
def bound(which, fault):
    """The structured bound of entry 10 on the gain, 0.9 / ||K G||, exact plant."""
    if which == "estimator":
        return float(state10.bound_estimator(WINDOW, **linear(fault)))
    return float(state10.bound(state10.channels()[which[:-1]], **linear(fault)))


def linear_rate(which, fault, gain, sim_h=0.001):
    """Growth rate [1/s] of the linear loop at hover."""
    if which == "estimator":
        A, b, k = state10.with_estimator(WINDOW, sim_h=sim_h, **linear(fault))
        return state10.rate(A + gain * np.outer(b, k))
    A, B, C = state10.loop(sim_h=sim_h, **linear(fault))
    return state10.rate(A + (gain if which[-1] == "+" else -gain) * B @ state10.channels()[which[:-1]] @ C[:12])


@functools.lru_cache(maxsize=None)
def planned(flight):
    """(N + 1, 16) planned state in world axes: linear flatness plus what it misses (entry 08, section 8). Zero planned yaw."""
    flat = flight_from(CONFIG, flight)[0].flat(np.arange(N + 1) * DT)
    return flat.reshape(N + 1, 24) @ flatness_maps()[0].T + planned_parts(flat, CONFIG["mpc"]["feedforward"])[0]


def oracle_shift(flight, fault):
    """(N, 4) the oracle of Phase 4B, kept on disk."""
    def make():
        o = Oracle(fault, N)
        return dict(shift=o.correction(o.loop.fly(flight_from(CONFIG, flight)[0], N)))
    return cached(OUT / "oracle" / flight / f"{slug(name_of(fault))}.npz", make)["shift"]


class Reading:
    """The correction that reads the state. see(k, state, thrust estimate) first, then call it with the time."""

    def __init__(self, which, gain, shift, plan_states, trust=1.0):
        self.base, self.gain, self.plan, self.trust, self.which = Shift(shift), gain, plan_states, trust, which
        self.K = None if which == "estimator" else (1 if which[-1] == "+" else -1) * S_DELTA[:, None] * state10.channels()[which[:-1]] / DEV_RIGID
        self.v, self.f, self.part, self.parts = [0.0] * WINDOW, [0.0] * WINDOW, np.zeros(4), []

    def see(self, k, rigid, f_hat):
        e = rigid[:12] - self.plan[k, :12]
        if self.K is not None:
            self.part = self.gain * self.K @ e
        else:                                                     # vertical acceleration not explained by the thrust, entry 10, section 5
            found = (e[5] - self.v[-1]) / (WINDOW * DT) - sum(self.f) / (WINDOW * P.m)
            self.part = np.array([0, 0, -self.gain * state10.KAPPA * found, 0])
            self.v, self.f = [e[5]] + self.v[:-1], [float(np.sum(f_hat - self.plan[k, 12:16]))] + self.f[:-1]
        self.parts.append(self.part)

    def __call__(self, t):
        return self.trust * (self.base(t) + self.part)


class Replay:
    """A recorded correction as a fixed plan: the same shifts at the same times, whatever the state. Zero after the record."""

    def __init__(self, shift, parts, trust=1.0):
        self.base, self.trust = Shift(shift), trust
        self.record = np.vstack([parts, np.zeros((N + 1 - len(parts), 4))])

    def __call__(self, t):
        return self.trust * (self.base(t) + self.record[round(t / DT)])


class ReadingMPC(NominalMPC):
    """The frozen MPC. Before each solve the correction is shown the measured state that the MPC itself gets."""

    def __init__(self, design, reader):
        super().__init__(design)
        self.reader, self.states = reader, []

    def control(self, x, t, plan, correction=None):
        psi, th = heading_split(x[QUAT])
        rigid = np.r_[x[POS], x[VEL], th[:2], psi, x[RATE]]
        self.states.append(rigid)
        if hasattr(self.reader, "see"):
            self.reader.see(round(t / DT), rigid, self.f_hat)
        return super().control(x, t, plan, self.reader(t))


def fly_once(world, flight, fault, correction, off, h=0.001):
    """Summary of one flight up to the loss of control, with the scaled deviation from the plan and the state part."""
    if world == "model":
        assert h == 0.001
        effect = Effect(offset=fault.offset) if any(fault.offset) else None
        seen = []
        class Watch:                                              # notes the state, then lets the correction see it
            def see(self, k, x, f):
                seen.append(np.array(x))
                if hasattr(correction, "see"):
                    correction.see(k, x, f)
            def __call__(self, t):
                return correction(t)
        r = predict((flight, Fault(fault.mass, fault.drag, fault.lag, fault.delay), True, "force", off, effect, Watch()))[1]
        r["any"], states, tilt = r["any_active"], np.array(seen), r["tilt"]
    else:
        mpc = ReadingMPC(design_from(CONFIG), correction)
        plan = flight_from(CONFIG, flight)[0]
        log = fly_fault(mpc, plan, SECONDS, fault, start_state(plan, start_offset() if off else (0, 0, 0)), h=h, stop_position_error=LOST_ERROR)
        r = summary(log)
        r["any"], states, tilt = log.active[:r["periods"]].sum(axis=1) > 0, np.array(mpc.states), np.degrees(r["tilt"].max())
    n, num = len(r["err"]), lambda v: np.nan if v is None else float(v)
    return dict(err=r["err"], dev=(states[:n] - planned(flight)[:n, :12]) / DEV_RIGID, any=np.asarray(r["any"])[:n], tilt=tilt,
                lost=num(r["lost"]), first=num(r["first"]), rows=np.array([r["rows"][k] for k in ("box+", "box-", "rate", "tilt", "alt")]),
                part=np.array(getattr(correction, "parts", np.zeros((0, 4))))[:n])


def shift_for(which, flight, fault):
    return np.zeros((N, 4)) if which == "estimator" else oracle_shift(flight, fault)


def flown(world, flight, fault, which, gain, off, trust=1.0, h=0.001):
    """fly_once with the state-reading correction, kept on disk. The key holds the exact gain and trust."""
    if gain == 0:
        which = "estimator" if which == "estimator" else "oracle"        # one flight for all channels
    if trust == 0:                                                # no correction at all, whatever the map
        which, gain = "estimator", 0
    trust = 1.0 if gain == 0 and which == "estimator" else trust
    key = f"{which}_g{gain:.9g}_a{trust:.9g}_{'off' if off else 'on'}" + ("" if h == 0.001 else f"_h{1e3 * h:g}")

    def make():
        real = "position+" if which == "oracle" else which
        return fly_once(world, flight, fault, Reading(real, gain, shift_for(which, flight, fault), planned(flight), trust), off, h)
    return cached(OUT / world / flight / slug(name_of(fault)) / f"{key}.npz", make)


def growth(a, b):
    """(rate [1/s], windows used) of the difference of two flights: slope of ln(RMS scaled deviation) over windows of 0.5 s
    from 1 s to 8 s while it stays between 1e-8 and 0.3 (3 cm). If fewer than three fit, windows of 0.1 s from the start."""
    n = min(len(a["dev"]), len(b["dev"]), N - 100)
    d = np.linalg.norm(a["dev"][:n] - b["dev"][:n], axis=1)
    for skip, w in ((100, 50), (0, 10)):
        u = d[skip:]
        r = np.sqrt((u[:len(u) // w * w].reshape(-1, w)**2).mean(axis=1))
        bad = np.flatnonzero(~((r > 1e-8) & (r < 0.3)))
        r = r[:bad[0]] if len(bad) else r
        if len(r) >= 3:
            return float(np.polyfit(w * DT * np.arange(len(r)), np.log(r), 1)[0]), len(r)
    return np.nan, len(r)


def onset(r, size=0.3):
    """(time the deviation first exceeds `size` acceptable deviations, first active limit) [s], nan if never."""
    d = np.flatnonzero(np.linalg.norm(r["dev"], axis=1) > size)
    a = np.flatnonzero(r["any"])
    return (d[0] * DT if len(d) else np.nan), (a[0] * DT if len(a) else np.nan)


def row(world, flight, name, which, gain, trust=1.0, h=0.001, **extra):
    """Everything the tables need about one case (its two flights). Hover is reported from the "off" flight."""
    fault = FAULTS[name] if isinstance(name, str) else name
    on, off = (flown(world, flight, fault, which, gain, o, trust, h) for o in (False, True))
    main = off if flight == "hover" else on
    rate, windows = growth(on, off)
    lost = float(main["lost"])
    size = np.linalg.norm(main["err"], axis=1) * 1e3
    grown, first = onset(main)
    return dict(flight=flight, fault=name_of(fault), which=which, gain=gain, trust=trust, h=h, rate=rate, windows=windows, lost=None if np.isnan(lost) else lost,
                lost_twin=None if np.isnan((on if main is off else off)["lost"]) else float((on if main is off else off)["lost"]),
                rms=None if np.isfinite(lost) else float(np.sqrt(np.mean(size[SCORED]**2))), worst=float(size.max()), tilt=float(main["tilt"]),
                periods=int(main["any"].sum()), scored=int(main["any"][SCORED].sum()), first=None if np.isnan(first) else first,
                grown=None if np.isnan(grown) else grown, **extra)


def run_rows(function, jobs, processes, label):
    """[function(job)] in a pool, printing each as it is finished (the flights themselves are already on disk)."""
    with mp.Pool(processes, maxtasksperchild=40) as pool:
        out = []
        for i, r in enumerate(pool.imap(function, jobs, chunksize=1)):
            out.append(r)
            if i % 25 == 0 or i == len(jobs) - 1:
                print(f"{label} {i + 1} of {len(jobs)}", flush=True)
    return out
