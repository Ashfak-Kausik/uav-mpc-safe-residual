"""Phase 4A-2, part 1: the tilted circle, a flight close to the thrust ceiling.

Usage: python experiments/phase4a2_circle.py predict | fly
predict: the linear prediction with limits and the exact force on the vehicle (mode "force" of phase4a_predict.py), at 1 ms.
fly:     MuJoCo at 1 ms and 0.5 ms, compared with the predictions G1 to G8 and H1 to H7 (phase4a2_predictions.md).
"""
import json
import multiprocessing as mp
import sys

import numpy as np

from phase3_common import ROOT
from phase4a_flights import interior, rms, run
from phase4a_grid import DT, label
from phase4a_predict import predict
from src.faults import Fault

FLIGHT = "tilted_circle"
MASS = [Fault(mass=1.1), Fault(mass=1.2)]
SUBSET = [Fault(drag=1), Fault(drag=4), Fault(lag=0.5), Fault(lag=1.5), Fault(lag=2.0), Fault(delay=0.010), Fault(delay=0.020)]
OUT = ROOT / "results" / "phase4a2"


def row(r, base):
    """Numbers of one flight or forecast; base is the no-fault error history of the same kind."""
    e = interior(r["err"])
    active = {k: v for k, v in r["rows"].items() if v}
    return dict(plain=rms(e), paired=rms(e - interior(base)[:len(e)]), mean_z=float(1e3 * e[:, 2].mean()),
                worst=float(1e3 * np.linalg.norm(r["err"], axis=1).max()), first=r["first"], lost=r["lost"], active=active,
                tilt=float(r["tilt"] if np.isscalar(r["tilt"]) else np.degrees(r["tilt"].max())), room=r["room"])


def show(name, m):
    print(f"{name:16s} plain {m['plain']:8.3f} paired {m['paired']:8.3f} mean z {m['mean_z']:+8.2f} worst {m['worst']:7.2f} mm | tilt {m['tilt']:4.1f} "
          f"room {m['room']:6.2f} mN | first {m['first']} lost {m['lost']} | {m['active'] or 'no active limit'}")


def main():
    faults, OUT_NAME = [Fault()] + MASS + SUBSET, "circle_" + sys.argv[1]
    OUT.mkdir(parents=True, exist_ok=True)
    if sys.argv[1] == "predict":
        with mp.Pool(4) as pool:
            out = dict(pool.map(predict, [(FLIGHT, f, True, "force") for f in faults], chunksize=1))
        table = {label(f): row(out[FLIGHT, f, True, "force"], out[FLIGHT, Fault(), True, "force"]["err"]) for f in faults}
    else:
        with mp.Pool(4) as pool:
            out = dict(pool.map(run, [(FLIGHT, f, h) for f in faults for h in (0.001, 0.0005)], chunksize=1))
        table = {}
        for f in faults:
            a, b = (row(out[FLIGHT, f, h], out[FLIGHT, Fault(), h]["err"]) for h in (0.001, 0.0005))
            d = [out[FLIGHT, f, h]["err"] - (out[FLIGHT, Fault(), h]["err"] if f != Fault() else 0) for h in (0.001, 0.0005)]
            table[label(f)] = dict(a, half=b, change=rms(interior(d[0] - d[1])))
        np.savez_compressed(OUT / "circle_paths.npz", **{label(f): out[FLIGHT, f, 0.001]["err"] for f in faults})
    for name, m in table.items():
        show(name, m)
        if "half" in m:
            show("   0.5 ms", m["half"])
            print(f"                 change of the {'path' if name == 'no fault' else 'paired path'} {m['change']:.4f} mm")
    (OUT / f"{OUT_NAME}.json").write_text(json.dumps(table, indent=1))


if __name__ == "__main__":
    main()
