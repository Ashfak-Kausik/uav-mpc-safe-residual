"""Phase 4A-2, part 1: why the no-fault error of the tilted circle is larger than G4 predicted. Made AFTER the flights.

Usage: python experiments/phase4a2_stepping.py
MuJoCo's step applies the thrust of the END of each step during the whole step (entry 05), so thrust acts about h/2
early. That is a delay of -h/2. If this is the cause, the flown path at step h minus the path on the continuous plant
(src/plant.step) must equal -h/2 divided by 10 ms, times the paired path of the 10 ms delay flight.
"""
import multiprocessing as mp

import numpy as np

from phase3_common import CONFIG, NominalMPC, design_from, flight_from, start_state
from phase3_errors import ReferencePlant
from phase4a_flights import interior, rms, run
from phase4a_predict import predict
from src.closed_loop import fly
from src.faults import Fault

FLIGHTS = ("tilted_circle", "figure8")
STEPS = (0.001, 0.0005, 0.00025)


def path(job):
    name, kind, value = job
    if kind == "continuous":
        plan, seconds = flight_from(CONFIG, name)
        return fly(NominalMPC(design_from(CONFIG)), ReferencePlant(start_state(plan)), plan, seconds).error
    if kind == "predicted":
        return predict((name, Fault(), value, "force"))[1]["err"]
    return run((name, Fault(delay=value) if kind == "delay" else Fault(), value if kind == "mujoco" else 0.001))[1]["err"]


if __name__ == "__main__":
    kinds = [("continuous", 0), ("predicted", True), ("delay", 0.010)] + [("mujoco", h) for h in STEPS]
    jobs = [(n, *k) for n in FLIGHTS for k in kinds]
    with mp.Pool(4) as pool:
        out = {j: interior(e) for j, e in zip(jobs, pool.map(path, jobs, chunksize=1))}
    for n in FLIGHTS:
        smooth, late = out[n, "continuous", 0], out[n, "delay", 0.010] - out[n, "mujoco", 0.001]
        print(f"{n}: RMS on the continuous plant {rms(smooth):.4f} mm, predicted {rms(out[n, 'predicted', True]):.4f} mm")
        for h in STEPS:
            extra = out[n, "mujoco", h] - smooth
            print(f"   MuJoCo at {h * 1e3:g} ms: RMS {rms(out[n, 'mujoco', h]):.4f} mm; difference to the continuous plant {rms(extra):.4f} mm; "
                  f"left after taking out a delay of -h/2: {rms(extra + h / 2 / 0.010 * late):.4f} mm")
