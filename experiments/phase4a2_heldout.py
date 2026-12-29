"""Phase 4A-2, part 3: the TEST-ONLY faults on the uncorrected MPC (entry 07, section 12). The baseline, flown ONCE.

Usage: python experiments/phase4a2_heldout.py predict | fly
predict: the linear prediction with limits and exact force (phase4a2_model.py), and the delay margins. No MuJoCo.
fly:     MuJoCo at 1 ms. Refuses to run if the result file already exists.
"""
import json
import multiprocessing as mp
import sys

import numpy as np

from phase3_common import CONFIG, ROOT, NominalMPC, design_from, flight_from, start_state
from phase4a2_grid import forecast, show, table_of
from phase4a2_model import Effect
from phase4a_flights import summary
from phase4a_grid import LOST_ERROR
from src.held_out_faults import HeldOutFault, fly_held_out, held_out_faults

NAMES = ("figure8", "tilted_circle")
FAULTS = {"no fault": HeldOutFault(), **held_out_faults("uncorrected baseline")}
OUT = ROOT / "results" / "phase4a2"
RESULT = OUT / "heldout_fly.json"


def effect(fault):
    return Effect(rotors=fault.rotors, inertia=fault.inertia, wind=fault.wind, wind_hz=fault.wind_hz)


def flight(job):
    name, fault = job
    plan, seconds = flight_from(CONFIG, name)
    log = fly_held_out(NominalMPC(design_from(CONFIG)), plan, seconds, fault, start_state(plan), stop_position_error=LOST_ERROR)
    return job, dict(summary(log), yaw=float(np.degrees(np.abs(log.yaw_error).max())))


def main():
    OUT.mkdir(parents=True, exist_ok=True)
    if sys.argv[1] == "predict":
        with mp.Pool(5) as pool:
            out = dict(pool.imap_unordered(forecast, [(n, effect(f)) for n in NAMES for f in FAULTS.values()]))
            margins = dict(zip(FAULTS, pool.map(Effect.margin, map(effect, FAULTS.values()))))
        table = table_of(out, NAMES, lambda n, s: (n, effect(FAULTS[s])), FAULTS)
        for key, m in table.items():
            m["margin"] = margins[key.split("|")[1]]
            show(key, m, f"| flown {m['seconds']:.2f} s, margin {m['margin']:.2f} ms")
        (OUT / "heldout_predict.json").write_text(json.dumps(table, indent=1))
        return
    if RESULT.exists():
        raise SystemExit(f"already flown once: {RESULT}. The next flight of these faults is the final evaluation.")
    predicted = json.loads((OUT / "heldout_predict.json").read_text())
    with mp.Pool(5) as pool:
        out = dict(pool.imap_unordered(flight, [(n, f) for n in NAMES for f in FAULTS.values()]))
    table = table_of(out, NAMES, lambda n, s: (n, FAULTS[s]), FAULTS)
    for key, m in table.items():
        n, s = key.split("|")
        p, m["yaw"] = predicted[key], out[n, FAULTS[s]]["yaw"]
        ratio = 100 * (m["paired"] / p["paired"] - 1) if p["paired"] > 1e-9 else 0.0
        show(key, m, f"| yaw {m['yaw']:.2f} deg | predicted {p['paired']:.3f} ({ratio:+.1f} %), lost {p['lost']}, {p['active'] or 'none'}")
    RESULT.write_text(json.dumps(table, indent=1))
    np.savez_compressed(OUT / "heldout_paths.npz", **{f"{n}|{s}": out[n, f]["err"] for n in NAMES for s, f in FAULTS.items()})


if __name__ == "__main__":
    main()
