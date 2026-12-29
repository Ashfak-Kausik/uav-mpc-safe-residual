"""Stability margin that each stable fault leaves: the EXTRA injected delay the loop can still take with the fault present.

Computed the same way for every point: the linear loop of entry 07 at hover (full inertia, continuous time, limits not
active) with the fault's own delay plus the extra one; the first crossing of |eigenvalue| = 1, bracketed in 0.25 ms steps.
The rotor-speed lag form equals the thrust form for small signals (entry 07, section 2), so it has the same margin.
Usage: python experiments/phase4a_margin.py [check]. check: fly hover just inside and just outside a few margins.
"""
import json
import multiprocessing as mp
import sys

import numpy as np

from phase3_common import CONFIG, ROOT, NominalMPC, design_from, flight_from, measured_rate, start_offset, start_state
from phase4a_grid import COMBINED, SINGLE, UNSTABLE, label
from phase4a_predict import growth_rate
from src.faults import Fault, fly_fault

sys.path.insert(0, str(ROOT / "notebook" / "checks"))
from ref08 import bisect  # noqa: E402

CHECKED = [Fault(mass=0.8), Fault(mass=1.3), Fault(drag=16), Fault(lag=0.3), Fault(lag=2.0), Fault(1.0, 4, 1.5, 0.01)]


def margin(f):
    """Extra delay [ms] at which the loop with fault f loses stability."""
    rate = lambda extra: growth_rate(Fault(f.mass, f.drag, f.lag, f.delay + extra))
    lo = 0.0
    while rate(lo + 0.00025) < 0:
        lo += 0.00025
    return 1e3 * bisect(rate, lo, lo + 0.00025)


def fly_near(job):
    """Growth rate [1/s] read from a hover flight with the fault plus a whole number of ms of extra delay."""
    f, extra = job
    plan, _ = flight_from(CONFIG, "hover")
    g = Fault(f.mass, f.drag, f.lag, f.delay + extra / 1000)
    log = fly_fault(NominalMPC(design_from(CONFIG)), plan, 8.0, g, start_state(plan, start_offset()), stop_position_error=1.0)
    return job, measured_rate(log)


def main():
    faults = [Fault()] + [f for group in SINGLE.values() for f in group if f not in UNSTABLE] + [f for f in COMBINED if f not in UNSTABLE]
    with mp.Pool(2) as pool:
        m = dict(zip(faults, pool.map(margin, faults)))
        for f in faults:
            print(f"{label(f):44s} {m[f]:6.2f} ms")
        (ROOT / "results" / "phase4a" / "margins.json").write_text(json.dumps({label(f): v for f, v in m.items()}, indent=1))
        if "check" in sys.argv:
            jobs = [(f, e) for f in CHECKED for e in (int(np.floor(m[f])) - 1, int(np.ceil(m[f])) + 1)]
            print("\nhover flights near the margin: extra delay, growth rate flown (negative: settles)")
            for (f, e), r in pool.map(fly_near, jobs):
                print(f"{label(f):34s} margin {m[f]:6.2f} ms, flown with {e:3d} ms: {r:+.2f} 1/s")


if __name__ == "__main__":
    main()
