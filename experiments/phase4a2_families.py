"""Phase 4A-2, part 4: what the data say about each fault, for the family table and the main figure.

Usage: python experiments/phase4a2_families.py     reads results/phase4a and results/phase4a2, flies nothing
Reads the baseline results of the test-only faults; it chooses no severity, weight or threshold from them.
Per fault, severity and flight:
  paired   interior RMS of the path with the fault minus the path without it [mm]
  steady   |mean of that difference| / its RMS: 1 is a constant offset, 0 is an error that swings about zero
"""
import json

import numpy as np

from phase3_common import ROOT
from phase4a_flights import interior, rms
from phase4a2_model import Effect

A, B = ROOT / "results" / "phase4a", ROOT / "results" / "phase4a2"
FLIGHTS = ("hover", "line", "circle", "figure8", "tilted_circle")
GROUPS = {"mass": ["mass x0.8", "mass x0.9", "mass x1.1", "mass x1.2", "mass x1.3"], "drag": [f"drag x{v}" for v in (1, 2, 4, 8, 16)],
          "offset": [f"offset {v} mm" for v in (0.5, 1, 2, 3)] + ["offset 1 mm diagonal", "offset 2 mm diagonal"],
          "lag": [f"lag x{v}" for v in (0.3, 0.5, 0.7, 1.3, 1.5, 2)], "delay": [f"delay {v} ms" for v in (5, 10, 15, 20)],
          "wind": ["wind 3.5 %", "wind 7 %"], "gust": ["gust 7 %, 1 Hz"], "battery": ["battery 90 %", "battery 80 %"],
          "one rotor": ["one rotor 95 %", "one rotor 90 %"], "inertia": ["inertia x0.7", "inertia x1.3"]}
TEST_ONLY = ("wind", "gust", "battery", "one rotor", "inertia")


def load():
    """{(flight, severity): (paired, steady)}, {severity: margin [ms]}"""
    out, margin = {}, json.loads((A / "margins.json").read_text())
    add = lambda n, s, d: out.__setitem__((n, s), (rms(d), float(1e3 * np.linalg.norm(d.mean(axis=0)) / max(rms(d), 1e-9))))
    grid, circle, held = np.load(A / "paths_1.npz"), np.load(B / "circle_paths.npz"), np.load(B / "heldout_paths.npz")
    for s in GROUPS["mass"] + GROUPS["drag"] + GROUPS["lag"] + GROUPS["delay"]:
        for n in FLIGHTS[:4]:
            add(n, s, interior(grid[f"{n}|{s}|err"]) - interior(grid[f"{n}|no fault|err"]))
        if s in circle:
            add("tilted_circle", s, interior(circle[s]) - interior(circle["no fault"]))
    for key, m in json.loads((B / "offset_fly.json").read_text()).items():
        n, s = key.split("|")
        if s != "no fault":
            out[n, s] = m["paired"], float(np.linalg.norm(m["mean"]) / m["paired"])
            r = [float(v) for v in [s.split()[1]]][0] / 1e3
            margin[s] = margin.get(s) or Effect((r / 2**0.5,) * 2 if "diagonal" in s else (r, 0.0)).margin()
    for key, m in json.loads((B / "heldout_predict.json").read_text()).items():
        n, s = key.split("|")
        margin[s] = m["margin"]
        if s != "no fault":
            add(n, s, interior(held[key]) - interior(held[f"{n}|no fault"]))
    return out, margin


def main():
    out, margin = load()
    span = lambda v: "-" if not v else f"{min(v):.3g}" if max(v) - min(v) < 0.005 * max(v) else f"{min(v):.3g} to {max(v):.3g}"
    print(f"{'fault':10s} {'margin left (ms)':18s}" + "".join(f"{n + ': paired (mm), steady':42s}" for n in FLIGHTS))
    for g, names in GROUPS.items():
        cells = []
        for n in FLIGHTS:
            v = [out[n, s] for s in names if (n, s) in out]
            cells.append(f"{span([p for p, _ in v]):18s} {span([q for p, q in v if p > 1e-3]):23s}")
        print(f"{g:10s} {span([margin[s] for s in names]):18s}" + "".join(cells))
    (B / "families.json").write_text(json.dumps(dict(points={f"{n}|{s}": v for (n, s), v in out.items()}, margin=margin), indent=1))


if __name__ == "__main__":
    main()
