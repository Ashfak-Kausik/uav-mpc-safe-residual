"""Phase 4A-2, part 2: the centre-of-mass offset on the flights of the grid and on the tilted circle.

Usage: python experiments/phase4a2_grid.py predict | fly
predict: the linear prediction with limits and exact force, with the offset of phase4a2_model.py. No MuJoCo.
fly:     MuJoCo at 1 ms and 0.5 ms, next to the prediction.
"""
import json
import multiprocessing as mp
import sys

import numpy as np

from phase3_common import ROOT
from phase4a2_circle import row
from phase4a2_model import Effect
from phase4a_flights import interior, rms, run
from phase4a_grid import FLIGHTS
from phase4a_predict import predict
from src.faults import Fault

ALL = FLIGHTS + ("tilted_circle",)
OUT = ROOT / "results" / "phase4a2"
q = 1e-3 / 2**0.5
OFFSETS = {"no fault": (0.0, 0.0), "offset 0.5 mm": (0.0005, 0.0), "offset 1 mm": (0.001, 0.0), "offset 2 mm": (0.002, 0.0),
           "offset 3 mm": (0.003, 0.0), "offset 1 mm diagonal": (q, q), "offset 2 mm diagonal": (2 * q, 2 * q)}


def forecast(job):
    name, effect = job
    return job, predict((name, Fault(), True, "force", False, effect))[1]


def table_of(out, names, key, effects):
    """Rows {flight | fault: numbers}, each paired with the no-fault flight of the same kind."""
    table = {}
    for n in names:
        for label in effects:
            r = out[key(n, label)]
            m = row(r, out[key(n, "no fault")]["err"])
            e = interior(r["err"]) - interior(out[key(n, "no fault")]["err"])[:len(interior(r["err"]))]
            table[f"{n}|{label}"] = dict(m, mean=(1e3 * interior(r["err"]).mean(axis=0)).tolist(), seconds=len(r["err"]) * 0.01,
                                         axes=(1e3 * np.sqrt((e**2).mean(axis=0))).tolist())
    return table


def show(key, m, extra=""):
    n, label = key.split("|")
    print(f"{n:14s} {label:22s} paired {m['paired']:8.3f} mean ({', '.join(f'{v:+7.2f}' for v in m['mean'])}) worst {m['worst']:7.1f} mm | tilt {m['tilt']:4.1f} "
          f"room {m['room']:5.1f} | {'lost ' + format(m['lost'], '.2f') if m['lost'] is not None else ''} {m['active'] or 'none'} {extra}")


def compare(table, half, change, predicted):
    for key, m in table.items():
        m["half"], m["change"] = half[key], change[key]
        p = predicted[key]
        ratio = 100 * (m["paired"] / p["paired"] - 1) if p["paired"] > 1e-9 else 0.0
        show(key, m, f"| predicted {p['paired']:.3f} ({ratio:+.1f} %), {p['active'] or 'none'} | 0.5 ms: {half[key]['paired']:.3f}, {half[key]['active'] or 'none'}, path change {change[key]:.3f} mm")


def main():
    OUT.mkdir(parents=True, exist_ok=True)
    if sys.argv[1] == "predict":
        with mp.Pool(5) as pool:
            out = dict(pool.imap_unordered(forecast, [(n, Effect(o)) for n in ALL for o in OFFSETS.values()]))
        table = table_of(out, ALL, lambda n, s: (n, Effect(OFFSETS[s])), OFFSETS)
        for key, m in table.items():
            show(key, m)
        (OUT / "offset_predict.json").write_text(json.dumps(table, indent=1))
        return
    jobs = [(n, Fault(offset=o), h) for n in ALL for o in OFFSETS.values() for h in (0.001, 0.0005)]
    with mp.Pool(5) as pool:
        out = dict(pool.imap_unordered(run, jobs))
    tables = [table_of(out, ALL, lambda n, s: (n, Fault(offset=OFFSETS[s]), h), OFFSETS) for h in (0.001, 0.0005)]
    path = lambda n, s, h: interior(out[n, Fault(offset=OFFSETS[s]), h]["err"]) - (interior(out[n, Fault(), h]["err"]) if s != "no fault" else 0)
    change = {f"{n}|{s}": rms(path(n, s, 0.001) - path(n, s, 0.0005)) for n in ALL for s in OFFSETS}
    compare(*tables, change, json.loads((OUT / "offset_predict.json").read_text()))
    (OUT / "offset_fly.json").write_text(json.dumps(tables[0], indent=1))


if __name__ == "__main__":
    main()
