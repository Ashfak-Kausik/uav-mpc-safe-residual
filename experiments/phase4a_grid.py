"""Phase 4A: the grid of entry 07 and the definitions shared by predictions, flights and figures."""
import itertools

import numpy as np

from phase3_common import CONFIG, flight_from
from src.faults import Fault

FLIGHTS = ("hover", "line", "circle", "figure8")
SINGLE = {"mass": [Fault(mass=v) for v in (0.8, 0.9, 1.1, 1.2, 1.3)],
          "drag": [Fault(drag=v) for v in (1, 2, 4, 8, 16)],
          "lag": [Fault(lag=v) for v in (0.15, 0.3, 0.5, 0.7, 1.3, 1.5, 2.0, 3.0, 4.0)],
          "delay": [Fault(delay=v / 1000) for v in (5, 10, 15, 20, 30, 40, 60, 80)],
          "speed": [Fault(lag=v, lag_form="speed") for v in (0.5, 1.0, 1.5, 2.0)]}
COMBINED = [Fault(m, d, s, k / 100) for m, d, s, k in itertools.product((1.0, 1.2), (1, 4), (0.5, 1.0, 1.5), (0, 1, 2))]
UNSTABLE = {Fault(lag=v) for v in (0.15, 3.0, 4.0)} | {Fault(delay=v / 1000) for v in (30, 40, 60, 80)} \
    | {f for f in COMBINED if f.lag == 0.5 and f.delay == 0.02}                       # entry 07, sections 7 and 10
HEAD, TAIL, DT = CONFIG["score"]["head"], CONFIG["score"]["tail"], CONFIG["mpc"]["dt"]
STRESS_SECONDS = 30.0                    # longest flight of an unstable point
LOST_TILT, LOST_ERROR = np.radians(60), 1.0       # loss of control: whichever comes first


def label(f):
    parts = [f"mass x{f.mass:g}"] * (f.mass != 1) + [f"drag x{f.drag:g}"] * (f.drag != 0)
    parts += [f"lag x{f.lag:g}" + (" (speed form)" if f.lag_form == "speed" else "")] * (f.lag != 1 or f.lag_form == "speed")
    parts += [f"delay {f.delay * 1e3:.0f} ms"] * (f.delay != 0)
    return ", ".join(parts) or "no fault"


def points():
    """(flight, fault) of the whole grid: single faults on every flight, combinations on the figure-8."""
    singles = [f for group in SINGLE.values() for f in group]
    return [(n, f) for n in FLIGHTS for f in singles] + [("figure8", f) for f in COMBINED]


PROPOSED = {}                            # name: (plan, seconds) of flights that are not in the configuration file


def plan_of(name, fault):
    """(plan, seconds): the committed flight; longer for the unstable points."""
    if name in PROPOSED:
        return PROPOSED[name]
    plan, duration = flight_from(CONFIG, name)
    return plan, STRESS_SECONDS if fault in UNSTABLE else duration
