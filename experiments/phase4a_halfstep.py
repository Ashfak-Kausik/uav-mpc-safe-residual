"""Phase 4A, step 6: does any result depend on the simulator's step? The whole grid at 1 ms and at 0.5 ms.

Usage: python experiments/phase4a_halfstep.py     reads flights_1, flights_0.5, paths_1 and paths_0.5
"""
import json

import numpy as np

from phase3_common import ROOT
from phase4a_grid import DT, HEAD, TAIL

FOLDER = ROOT / "results" / "phase4a"


def main():
    load = lambda h: {(r["flight"], r["fault"]): r for r in json.loads((FOLDER / f"flights_{h}.json").read_text())}
    a, b = load("1"), load("0.5")
    pa, pb = np.load(FOLDER / "paths_1.npz"), np.load(FOLDER / "paths_0.5.npz")
    rows, verdicts = {}, []
    for key, m in a.items():
        n, f = key
        h = b[key]
        if m["unstable"]:
            s = lambda v: "not lost" if v is None else f"{v:.2f}"
            print(f"{n:8s} {f:42s} first limit {m['first']:.2f} -> {h['first']:.2f} s, lost {s(m['lost'])} -> {s(h['lost'])}, worst {m['worst']:.0f} -> {h['worst']:.0f} mm")
            if (m["lost"] is None) != (h["lost"] is None):
                verdicts.append(f"{n} {f}: lost {s(m['lost'])} -> {s(h['lost'])}")
            continue
        cut = slice(round(HEAD / DT), len(pa[f"{n}|{f}|err"]) - round(TAIL / DT))
        d = lambda p: (p[f"{n}|{f}|err"] - p[f"{n}|no fault|err"])[cut]          # paired path
        change = 1e3 * np.sqrt(np.mean(np.sum((d(pa) - d(pb))**2, axis=1)))
        rows[key] = (m["paired"], h["paired"], change)
        if (h["lost"] is not None) or m["rows"].keys() != h["rows"].keys() or any((m["rows"][k] > 0) != (h["rows"][k] > 0) for k in m["rows"]):
            verdicts.append(f"{n} {f}: limits or stability differ")
        if n != "hover" or f.startswith("mass"):
            print(f"{n:8s} {f:42s} paired {m['paired']:9.4f} -> {h['paired']:9.4f} mm, change of the paired path {change:.4f} mm ({100 * change / max(m['paired'], 1e-12):.2f} %), room {m['room']:.2f} -> {h['room']:.2f}, tilt rows {m['rows']['tilt']} -> {h['rows']['tilt']}")
    used = {k: v for k, v in rows.items() if v[0] > 1e-3}
    print("\nlargest relative change:", sorted(((round(100 * v[2] / v[0], 2), k) for k, v in used.items()), reverse=True)[:6])
    print("largest change [mm]:", sorted(((round(v[2], 4), k) for k, v in used.items()), reverse=True)[:4])
    print("hover, no error expected: largest paired RMS", max(v[1] for k, v in rows.items() if k[0] == "hover" and not k[1].startswith("mass")))
    print("verdicts that differ:", verdicts or "none")


if __name__ == "__main__":
    main()
