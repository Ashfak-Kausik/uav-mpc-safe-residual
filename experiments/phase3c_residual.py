"""Phase 3c: what the exact feedforward leaves on the figure-8, and why some of it is sideways. A diagnostic; it changes
nothing in the controller. Usage: python experiments/phase3c_residual.py

The controller of setting exact_full flies the true continuous plant (plant E). Its command is v + u_c, and both parts
are held over a period. Here either part can follow its smooth planned course inside the period instead:
  smooth u_c      the known part u_c(t) is not held
  smooth u_ref    the linear planned part u_ref(t) is not held (v - u_ref(t_k) still is)
Second question: do the axes couple? "thrust only" and "torque only" smooth just that part of u_c.
"""
import multiprocessing as mp

import numpy as np

from phase3_common import CONFIG, P, design_from, flight_from, start_state
from phase3_errors import ModelPlant
from src.linear_model import flatness_maps, planned_parts
from src.mixer import M
from src.nominal_mpc import NominalMPC

DT, HEAD, TAIL = CONFIG["mpc"]["dt"], CONFIG["score"]["head"], CONFIG["score"]["tail"]
EU = flatness_maps()[1]
THRUST = np.linalg.inv(M) @ np.diag([1.0, 0, 0, 0]) @ M            # projects rotor commands on their common part
CASES = {"both held (as flown)": (0 * THRUST, 0), "smooth u_c": (np.eye(4), 0), "smooth u_c, thrust only": (THRUST, 0),
         "smooth u_c, torque only": (np.eye(4) - THRUST, 0), "smooth u_ref": (0 * THRUST, 1), "smooth u_c and u_ref": (np.eye(4), 1)}


def run(case):
    pick, linear = CASES[case]
    plan, duration = flight_from(CONFIG, "figure8")
    sim, mpc = ModelPlant(start_state(plan), "D", P.I_full), NominalMPC(design_from(CONFIG))
    known = lambda t: planned_parts(plan.flat(t), "exact_full")[1] @ pick.T
    ref = lambda t: linear * plan.flat(t).reshape(-1, 24) @ EU.T
    in_flight, error = np.full(4, P.f_hover), []
    for k in range(round(duration / DT)):
        t, x = k * DT, sim.state()
        error.append(x[:3] - plan.flat(t)[0, 0, :3])
        u, _ = mpc.control(x, t, plan)
        inside = t + 1e-3 * (np.arange(10) + 0.5)
        change = known(inside) - known(t) + ref(inside) - ref(t)
        for i in range(10):
            sim.step(in_flight + change[i])
        in_flight = u
    return case, np.array(error)[round(HEAD / DT):-round(TAIL / DT)] * 1e3


if __name__ == "__main__":
    with mp.Pool(4) as pool:
        for case, e in pool.map(run, CASES, chunksize=1):
            print(f"{case:26s} RMS {np.sqrt((e**2).sum(1).mean()):.4f} mm, x/y/z {'/'.join(f'{v:.4f}' for v in np.sqrt((e**2).mean(0)))}")
