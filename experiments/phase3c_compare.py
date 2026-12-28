"""Phase 3c: the nominal MPC at its four feedforward settings (notebook entry 08, section 8).
Usage: python experiments/phase3c_compare.py [workers]       (default 4; about 200 flights)

Per flight and setting: tracking in MuJoCo, the paired cost of a 10 and 20 ms delay, the effect of halving the physics
step, and mass +10 % and +20 %.
Breakdown: known effects are switched on in the CONTROLLER one after the other, always on the true continuous plant
(plant E of phase3_errors.py). The path change from one setting to the next is the error that this effect had caused.
What exact_full leaves on plant E is not modelling error of the body; MuJoCo minus plant E is the numerical error.
"""
import multiprocessing as mp
import sys

import numpy as np

from phase3_common import CONFIG, ROOT, P, design_from, flight_from, fly, start_state
from phase3_errors import ModelPlant
from src.closed_loop import score
from src.linear_model import FEEDFORWARD
from src.nominal_mpc import NominalMPC
from src.sim_mujoco import MujocoSim

NAMES = list(CONFIG["flights"])
HEAD, TAIL, DT = CONFIG["score"]["head"], CONFIG["score"]["tail"], CONFIG["mpc"]["dt"]
RUNS = {"E": {}, "F": {}, "F/2": dict(h=5e-4), "F+10ms": dict(delay=0.010), "F+20ms": dict(delay=0.020),
        "m1.1": dict(mass=1.1), "m1.2": dict(mass=1.2)}


def run(job):
    name, setting, kind = job
    plan, duration = flight_from(CONFIG, name)
    x0, o = start_state(plan), RUNS[kind]
    if kind == "E":
        sim = ModelPlant(x0, "D", P.I_full)
    else:
        sim = MujocoSim(x0, o.get("h", 1e-3), mass=o.get("mass", 1.0) * P.m)
    log = fly(NominalMPC(design_from(CONFIG, feedforward=setting)), sim, plan, duration, delay=o.get("delay", 0.0))
    return job, log


def main():
    jobs = [(n, s, k) for n in NAMES for s in FEEDFORWARD for k in RUNS if k[0] != "m" or n in ("hover", "figure8", "circle")]
    with mp.Pool(int(sys.argv[1]) if len(sys.argv) > 1 else 4) as pool:
        logs = dict(pool.imap_unordered(run, jobs))
    out = ROOT / "results" / "phase3c"
    out.mkdir(parents=True, exist_ok=True)
    np.savez_compressed(out / "compare.npz", **{"__".join(j).replace("/", "_"): v.error for j, v in logs.items()})
    rms = lambda d: 1e3 * np.sqrt(np.mean(np.sum(d**2, axis=1)))
    axes = lambda d: "/".join(f"{v:.3f}" for v in 1e3 * np.sqrt(np.mean(d**2, axis=0)))
    for n in NAMES:
        e = {(s, k): logs[n, s, k].error[round(HEAD / DT):len(logs[n, s, k].t) - round(TAIL / DT)]
             for s in FEEDFORWARD for k in RUNS if (n, s, k) in logs}
        print(f"\n===== {n}")
        for s in FEEDFORWARD:
            log = logs[n, s, "F"]
            assert all((logs[n, s, k].status == 1).all() and not logs[n, s, k].diverged for k in RUNS if (n, s, k) in logs)
            i, w = score(log, HEAD, TAIL), score(log)
            print(f" {s:10s} RMS {i['rms']*1e3:8.4f} ({axes(e[s, 'F'])}) mean z {i['mean_axis'][2]*1e3:+.4f} max {i['max']*1e3:.3f} | whole RMS "
                  f"{w['rms']*1e3:.3f} max {w['max']*1e3:.3f} | tilt max {np.degrees(w['tilt_max']):.2f} | active {w['active_periods']}/{w['periods']}")
            print(f"            half step: RMS {rms(e[s, 'F/2']):.4f}, path change {rms(e[s, 'F'] - e[s, 'F/2']):.4f} | plant E: RMS {rms(e[s, 'E']):.4f} "
                  f"({axes(e[s, 'E'])}), MuJoCo minus E {rms(e[s, 'F'] - e[s, 'E']):.4f} ({axes(e[s, 'F'] - e[s, 'E'])})")
            print("            paired delay " + ", ".join(f"{d} ms {rms(e[s, f'F+{d}ms'] - e[s, 'F']):.4f} ({axes(e[s, f'F+{d}ms'] - e[s, 'F'])}), "
                  f"plain RMS {rms(e[s, f'F+{d}ms']):.4f}" for d in (10, 20)))
            if (n, s, "m1.1") in logs:
                print("            mass " + ", ".join(f"{k[1:]}: mean z {e[s, k][:, 2].mean()*1e3:+.3f}, RMS {rms(e[s, k]):.3f} ({axes(e[s, k])}), "
                      f"active {int(logs[n, s, k].active.any(axis=1).sum())}" for k in ("m1.1", "m1.2")))
        steps = [("lift lost when tilting", "off", "lift"), ("small-angle attitude, rate, gyroscopic", "lift", "exact_diag"),
                 ("diagonal inertia", "exact_diag", "exact_full")]
        print(" breakdown on plant E: " + " | ".join(f"{t} {rms(e[a, 'E'] - e[b, 'E']):.4f} ({axes(e[a, 'E'] - e[b, 'E'])})" for t, a, b in steps)
              + f" | left at exact_full {rms(e['exact_full', 'E']):.4f}")


if __name__ == "__main__":
    main()
