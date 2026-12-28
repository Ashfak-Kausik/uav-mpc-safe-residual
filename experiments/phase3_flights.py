"""Phase 3, step 4: the nominal MPC in MuJoCo without any fault. Usage: python experiments/phase3_flights.py

Prints one table and writes the full logs to results/phase3/flights/ (not committed).
"""
import pathlib
import sys

import numpy as np

ROOT = pathlib.Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from src.closed_loop import design_from, flight_from, fly, load_config, metadata, score, start_state  # noqa: E402
from src.nominal_mpc import NominalMPC  # noqa: E402
from src.sim_mujoco import MujocoSim  # noqa: E402

CONFIG = load_config(ROOT / "configs" / "phase3_nominal.toml")
OUT = ROOT / "results" / "phase3" / "flights"


def main():
    mpc = NominalMPC(design_from(CONFIG))
    head, tail = CONFIG["score"]["head"], CONFIG["score"]["tail"]
    mm = lambda v: np.array2string(np.asarray(v) * 1e3, precision=4, suppress_small=True, floatmode="fixed")
    for name in CONFIG["flights"]:
        plan, duration = flight_from(CONFIG, name)
        sim = MujocoSim(start_state(plan), CONFIG["sim"]["h"])
        log = fly(mpc, sim, plan, duration, stop_position_error=CONFIG["sim"]["stop_position_error"])
        log.save(OUT / name, **metadata(CONFIG, name, mpc, sim))
        for label, s in (("whole", score(log)), ("interior", score(log, head, tail))):
            print(f"{name:8s} {label:8s} rms {mm(s['rms'])} max {mm(s['max'])} mm | rms xyz {mm(s['rms_axis'])} "
                  f"mean xyz {mm(s['mean_axis'])} max xyz {mm(s['max_axis'])} mm | yaw max {np.degrees(s['yaw_max']):.4f} deg "
                  f"| tilt max {np.degrees(s['tilt_max']):.2f} deg | active in {s['active_periods']}/{s['periods']}")
        print(f"{'':8s} active rows (max per solve) {s_all(log)} | slack max {log.slacks.max(axis=0)} | solve ms: median "
              f"{s['solve_median']*1e3:.3f} p99 {s['solve_p99']*1e3:.3f} max {s['solve_max']*1e3:.3f}, set-up median {s['setup_median']*1e3:.3f} "
              f"| iterations max {s['iterations_max']} | wall median {np.median(log.wall_time)*1e3:.3f} max {s['wall_max']*1e3:.3f}")
        print(f"{'':8s} final error {np.linalg.norm(log.error[-1])*1e3:.2e} mm | status all 1: {bool((log.status == 1).all())}")


def s_all(log):
    return {k: v for k, v in score(log)["active_rows"].items() if v}


if __name__ == "__main__":
    main()
