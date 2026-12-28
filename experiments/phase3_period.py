"""Phase 3, step 6: control periods of 5, 10 and 20 ms. Usage: python experiments/phase3_period.py

Same weights, same 200 ms horizon (40, 20, 10 periods), same rate limit per second. The terminal cost is the Riccati
solution at each period. Implementation (b) throughout, so the modelled computation delay is one period and changes too.
"""
import multiprocessing as mp

import numpy as np

from phase3_common import CONFIG, P, design_from, flight_from, fly, hover_with_delay, measured_rate, start_state
from src.closed_loop import score
from src.linear_model import I_DIAG
from src.loop_analysis import delay_margin, growth_rate
from src.nominal_mpc import NominalMPC
from src.sim_mujoco import MujocoSim

PERIODS = {0.005: 40, 0.010: 20, 0.020: 10}
DELAYS = range(21, 27)


def flight(job):
    dt, name = job
    plan, duration = flight_from(CONFIG, name)
    log = fly(NominalMPC(design_from(CONFIG, dt=dt, horizon=PERIODS[dt])),
              MujocoSim(start_state(plan), CONFIG["sim"]["h"]), plan, duration)
    return score(log, CONFIG["score"]["head"], CONFIG["score"]["tail"]), score(log)


def rate(job):
    dt, delay = job
    return measured_rate(hover_with_delay(delay / 1000, seconds=8.0, dt=dt, horizon=PERIODS[dt]))


def crossing(delays, rates):
    """Delay at which the rate changes sign, by linear interpolation between whole milliseconds."""
    i = next(i for i, r in enumerate(rates) if r > 0)
    return delays[i - 1] - rates[i - 1] * (delays[i] - delays[i - 1]) / (rates[i] - rates[i - 1])


def main():
    flights = [(dt, name) for dt in PERIODS for name in CONFIG["flights"]]
    loops = [(dt, delay) for dt in PERIODS for delay in DELAYS]
    with mp.Pool(8) as pool:
        rates = dict(zip(loops, pool.map(rate, loops, chunksize=1)))
        scores = dict(zip(flights, pool.map(flight, flights, chunksize=1)))
    for dt, N in PERIODS.items():
        mpc = NominalMPC(design_from(CONFIG, dt=dt, horizon=N))
        print(f"\ndt = {dt * 1e3:.0f} ms, N = {N}, {mpc.nz} variables, rate limit {mpc.design.du_max:.4f} N per period")
        for name in CONFIG["flights"]:
            inner, whole = scores[dt, name]
            print(f"   {name:8s} RMS interior {inner['rms'] * 1e3:8.4f} whole {whole['rms'] * 1e3:8.4f} mm, max {whole['max'] * 1e3:8.4f} mm, "
                  f"mean z {inner['mean_axis'][2] * 1e3:8.4f} mm, active in {whole['active_periods']}/{whole['periods']}")
        measured = [rates[dt, d] for d in DELAYS]
        simulated = [growth_rate(mpc, d / 1000, I=P.I_full, sim_h=CONFIG["sim"]["h"]) for d in DELAYS]
        print(f"   delay margin [ms]: linear, diagonal inertia {delay_margin(mpc, I=I_DIAG) * 1e3:.2f}; full inertia "
              f"{delay_margin(mpc, I=P.I_full) * 1e3:.2f}; simulator steps {crossing(DELAYS, simulated):.2f}; "
              f"MuJoCo {crossing(DELAYS, measured):.2f}")
        print("   rates 1/s, MuJoCo (linear): " + "  ".join(f"{d}: {m:+.3f} ({s:+.3f})"
                                                            for d, m, s in zip(DELAYS, measured, simulated)))
    print("\nSolve time, one process, figure-8 then circle:")
    for dt, N in PERIODS.items():                                    # after the pool has closed, so nothing competes
        for name in ("figure8", "circle"):
            plan, duration = flight_from(CONFIG, name)
            mpc = NominalMPC(design_from(CONFIG, dt=dt, horizon=N))
            log = fly(mpc, MujocoSim(start_state(plan), CONFIG["sim"]["h"]), plan, duration)
            q = lambda v: "median %.3f p99 %.3f max %.3f" % tuple(1e3 * np.quantile(v, [0.5, 0.99, 1.0]))
            print(f"   {dt * 1e3:3.0f} ms {name:8s} iterations: {q(log.solve_time)} | set-up: {q(log.setup_time)} | "
                  f"whole Python call: {q(log.wall_time)} ms | max iterations {log.iterations.max()} | "
                  f"calls over the period {(log.wall_time > dt).sum()}")


if __name__ == "__main__":
    main()
