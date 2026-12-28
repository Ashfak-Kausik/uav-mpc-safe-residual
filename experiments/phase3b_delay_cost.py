"""Phase 3b: why lift compensation changes the paired cost of a delay on the figure-8. A diagnostic; it changes nothing
in the controller. Usage: python experiments/phase3b_delay_cost.py

1. The paired cost on each plant of the ladder of phase3_errors.py, 20 ms, without and with compensation.
2. With compensation, on MuJoCo: only ONE part of the command is delayed, the compensation u_c or the rest v = u - u_c.
"""
import multiprocessing as mp

import numpy as np

from phase3_common import CONFIG, P, design_from, flight_from, start_state
from phase3_errors import ModelPlant
from src.closed_loop import DelayBuffer
from src.linear_model import lift_compensation
from src.nominal_mpc import NominalMPC
from src.sim_mujoco import MujocoSim

HEAD, TAIL, DT = CONFIG["score"]["head"], CONFIG["score"]["tail"], CONFIG["mpc"]["dt"]
D = 0.020


def run(job):
    plant, lift, delay_v, delay_c = job
    plan, duration = flight_from(CONFIG, "figure8")
    x0 = start_state(plan)
    sim = MujocoSim(x0, 1e-3) if plant == "F" else ModelPlant(x0, "D", P.I_full) if plant == "E" else ModelPlant(x0, plant)
    mpc = NominalMPC(design_from(CONFIG, feedforward="lift" if lift else "off"))
    v_buf = DelayBuffer(delay_v, 1e-3, np.full(4, P.f_hover))
    c_buf = DelayBuffer(delay_c, 1e-3, np.zeros(4))
    flying_v, flying_c, error = np.full(4, P.f_hover), np.zeros(4), []
    for k in range(round(duration / DT)):
        t, x = k * DT, sim.state()
        error.append(x[:3] - plan.flat(t)[0, 0, :3])
        u, _ = mpc.control(x, t, plan)
        c = np.full(4, lift_compensation(plan.flat(t + DT))[1][0]) if lift else np.zeros(4)
        for _ in range(10):
            sim.step(v_buf(flying_v) + c_buf(flying_c))
        flying_v, flying_c = u - c, c
    return job, np.array(error)[round(HEAD / DT):-round(TAIL / DT)] * 1e3


if __name__ == "__main__":
    jobs = [(p, lift, d, d) for p in "ABCDEF" for lift in (False, True) for d in (0.0, D)]
    jobs += [("F", True, D, 0.0), ("F", True, 0.0, D)]
    with mp.Pool(12) as pool:
        e = dict(pool.map(run, jobs, chunksize=1))
    show = lambda d: f"{np.sqrt((d**2).sum(1).mean()):.4f} (x/y/z {'/'.join(f'{v:.3f}' for v in np.sqrt((d**2).mean(0)))})"
    for p in "ABCDEF":
        print(p, *(f"| lift {'on ' if c else 'off'} {show(e[p, c, D, D] - e[p, c, 0.0, 0.0])}" for c in (False, True)))
    base = e["F", True, 0.0, 0.0]
    v, c, both = e["F", True, D, 0.0] - base, e["F", True, 0.0, D] - base, e["F", True, D, D] - base
    print("only v delayed", show(v), "| only u_c delayed", show(c), "| both", show(both), "| both - (v + c)", show(both - v - c))
    print("off, all delayed, against on, only v delayed:", show(e["F", False, D, D] - e["F", False, 0.0, 0.0] - v))
