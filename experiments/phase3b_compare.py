"""Phase 3b, step 5: the nominal MPC without and with lift compensation (notebook entry 08, section 7).
Usage: python experiments/phase3b_compare.py

Prints, for every flight and for both controllers: tracking in MuJoCo, where the error comes from, and what an injected
delay costs by itself, as a PAIRED difference (same plan and settings, with and without the delay).
The plants A to F are those of phase3_errors.py. The base of the breakdown is always the uncompensated MPC on plant A,
the MPC's own linear model: a compensated MPC would push plant A up, because that plant loses no lift.
"circle, old" is the circle of Phase 3, with its 1.5 s fade-in.
"""
import multiprocessing as mp

import numpy as np

from phase3_common import CONFIG, ROOT, P, design_from, flight_from, fly, start_state
from phase3_errors import ModelPlant
from src.closed_loop import score
from src.nominal_mpc import NominalMPC
from src.plans import make_plan
from src.sim_mujoco import MujocoSim

NAMES = ["hover", "step", "line", "figure8", "circle, old", "circle"]
PLANTS = ["A", "B", "C", "D", "E", "F", "F/2", "F+10ms", "F+20ms"]
HEAD, TAIL, DT = CONFIG["score"]["head"], CONFIG["score"]["tail"], CONFIG["mpc"]["dt"]


def flight(name):
    if name != "circle, old":
        return flight_from(CONFIG, name)
    table = {**CONFIG["flights"]["circle"], "tb": 1.5}
    return make_plan(**{k: v for k, v in table.items() if k != "duration"}), table["duration"]


def run(job):
    name, lift, plant = job
    plan, duration = flight(name)
    x0 = start_state(plan)
    if plant in "ABCD":
        sim = ModelPlant(x0, plant)
    elif plant == "E":
        sim = ModelPlant(x0, "D", P.I_full)
    else:
        sim = MujocoSim(x0, 5e-4 if plant == "F/2" else 1e-3)
    delay = {"F+10ms": 0.010, "F+20ms": 0.020}.get(plant, 0.0)
    log = fly(NominalMPC(design_from(CONFIG, feedforward="lift" if lift else "off")), sim, plan, duration, delay=delay)
    return job, log


def main():
    jobs = [(n, lift, p) for n in NAMES for lift in (False, True) for p in PLANTS]
    with mp.Pool(12) as pool:
        logs = dict(pool.map(run, jobs, chunksize=1))
    out = ROOT / "results" / "phase3b"
    out.mkdir(parents=True, exist_ok=True)
    np.savez_compressed(out / "compare.npz", **{f"{n}__{'on' if c else 'off'}__{p}".replace("/", "_"): v.error for (n, c, p), v in logs.items()})
    rms = lambda d: 1e3 * np.sqrt(np.mean(np.sum(d**2, axis=1)))
    axes = lambda d: "/".join(f"{v:.3f}" for v in 1e3 * np.sqrt(np.mean(d**2, axis=0)))
    for n in NAMES:
        inner = slice(round(HEAD / DT), len(logs[n, False, "F"].t) - round(TAIL / DT))
        print(f"\n===== {n}")
        for lift in (False, True):
            log = logs[n, lift, "F"]
            i, w = score(log, HEAD, TAIL), score(log)
            assert (log.status == 1).all() and not log.diverged
            print(f" lift {'on ' if lift else 'off'} interior RMS {i['rms']*1e3:7.3f} (x/y/z {'/'.join(f'{v*1e3:.3f}' for v in i['rms_axis'])}), "
                  f"mean z {i['mean_axis'][2]*1e3:+.3f}, max {i['max']*1e3:.2f} | whole RMS {w['rms']*1e3:.3f}, max {w['max']*1e3:.2f} mm | "
                  f"tilt max {np.degrees(w['tilt_max']):.2f} deg | active {w['active_periods']}/{w['periods']} "
                  f"{ {k: v for k, v in w['active_rows'].items() if v} } | command [{log.command.min():.4f}, {log.command.max():.4f}] N")
        for lift in (False, True):
            e = {p: logs[n, lift, p].error[inner] for p in PLANTS}
            base = logs[n, False, "A"].error[inner]
            rows = [("controller on its own model", base), ("lift lost when tilting", e["B"] - base), ("horizontal thrust", e["C"] - e["B"]),
                    ("attitude and gyroscopic", e["D"] - e["C"]), ("full inertia", e["E"] - e["D"]), ("all modelling", e["E"] - base),
                    ("numerical, h = 1 ms", e["F"] - e["E"]), ("change from halving h", e["F"] - e["F/2"]),
                    ("paired cost of 10 ms delay", e["F+10ms"] - e["F"]), ("paired cost of 20 ms delay", e["F+20ms"] - e["F"])]
            print(f" lift {'on ' if lift else 'off'} " + " | ".join(f"{t} {rms(d):.4f} ({axes(d)})" for t, d in rows))
            print(f"          plain error RMS with 0 / 10 / 20 ms: {rms(e['F']):.4f} / {rms(e['F+10ms']):.4f} / {rms(e['F+20ms']):.4f}")


if __name__ == "__main__":
    main()
