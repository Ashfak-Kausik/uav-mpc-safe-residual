"""Phase 3, step 7: the registered predictions. Usage: python experiments/phase3_mismatch.py

Mass +10 % and +20 % at hover, and injected delays at hover from a 1 mm start offset. The two extra delay columns
(diagonal inertia; h = 0.5 ms) are diagnostics for the explanation. They change nothing in the controller or the plant.
"""
import multiprocessing as mp

import numpy as np

from phase3_common import CONFIG, P, design_from, flight_from, fly, hover_with_delay, measured_rate, start_state
from src.linear_model import I_DIAG
from src.loop_analysis import growth_rate
from src.nominal_mpc import NominalMPC
from src.sim_mujoco import MujocoSim

DELAYS = (0, 10, 20, 24, 25, 30)
PLANTS = {"committed": dict(), "diagonal inertia": dict(inertia=I_DIAG), "h = 0.5 ms": dict(h=0.0005)}


def mass_run(ratio):
    plan, _ = flight_from(CONFIG, "hover")
    sim = MujocoSim(start_state(plan), CONFIG["sim"]["h"], mass=ratio * P.m)
    log = fly(NominalMPC(design_from(CONFIG)), sim, plan, 10.0)
    return log.error[-100:].mean(axis=0), np.ptp(log.error[-100:], axis=0).max(), int(log.active.any(axis=1).sum())


def delay_run(job):
    plant, delay = job
    log = hover_with_delay(delay / 1000, **PLANTS[plant])
    last = log.t > log.t[-1] - 1.0
    return (measured_rate(log), np.linalg.norm(log.error, axis=1)[last].max(), log.tilt[last].max(), log.t[-1],
            log.diverged, int(log.active.any(axis=1).sum()))


def main():
    jobs = [(plant, delay) for plant in PLANTS for delay in DELAYS]
    with mp.Pool(8) as pool:
        masses = pool.map(mass_run, (1.1, 1.2))
        delays = dict(zip(jobs, pool.map(delay_run, jobs, chunksize=1)))
    for ratio, (mean, spread, active) in zip((1.1, 1.2), masses):
        print(f"mass x{ratio}: steady error xyz {np.round(mean * 1e3, 4)} mm, change over the last second "
              f"{spread * 1e3:.1e} mm, periods with active constraints {active}")
    mpc = NominalMPC(design_from(CONFIG))
    for plant, options in PLANTS.items():
        print(f"\n{plant}: delay | rate measured, predicted [1/s] | last second: max error, max tilt | end, diverged, active")
        for delay in DELAYS:
            rate, error, tilt, end, diverged, active = delays[plant, delay]
            expected = growth_rate(mpc, delay / 1000, I=options.get("inertia", P.I_full),
                                   sim_h=options.get("h", CONFIG["sim"]["h"]))
            print(f"  {delay:2d} ms | {rate:+7.3f} {expected:+7.3f} | {error * 1e3:10.2e} mm {np.degrees(tilt):9.2e} deg "
                  f"| {end:5.2f} s {diverged} {active}")


if __name__ == "__main__":
    main()
