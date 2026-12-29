"""Every point of Phase 4A in one table (phase4a_points.md), and the ranges per fault for the summary table.

Usage: python experiments/phase4a_tables.py     reads results/phase4a
"""
import json

from phase3_common import ROOT

FOLDER = ROOT / "results" / "phase4a"
FLOOR = dict(hover=0.0, line=0.0012, circle=0.019, figure8=0.065)
HEAD = """# Phase 4A: every point

Written by `phase4a_tables.py`. Explanations and conclusions: `phase4a_results.md`.

- **Plain**: interior RMS of position minus plan. **Paired**: RMS of the path with the fault minus the path without it. Interior: without the first 1.5 s and the last 1 s.
- **/ floor**: the error divided by the no-fault floor of that flight (line 0.0012, circle 0.019, figure-8 0.065 mm). Hover has no floor (0), so no ratio.
- **Active limits**: periods with an active row anywhere in the horizon, by type, out of the periods flown.
- **Ceiling room**: smallest distance of a commanded rotor thrust to the ceiling; 48.9 mN at hover.
- **0.5 ms**: the paired error, or the time of loss, with the half plant step.
- Unstable points start from the 1 mm offset and have no paired error: the no-fault flight has no such offset.

"""


def sig(v):
    return f"{v:.4f}" if v < 0.1 else f"{v:.3f}" if v < 10 else f"{v:.1f}"


def main():
    load = lambda n: {(r["flight"], r["fault"]): r for r in json.loads((FOLDER / n).read_text())}
    a, b, margin = load("flights_1.json"), load("flights_0.5.json"), json.loads((FOLDER / "margins.json").read_text())
    out = [HEAD, "## Stable points", "", "| Flight | Fault | Plain (mm) | / floor | Paired (mm) | / floor | Mean z (mm) | Largest tilt (°) | Active limits (periods) | Ceiling room (mN) | Delay margin left (ms) | Paired, 0.5 ms |",
           "|---|---|---|---|---|---|---|---|---|---|---|---|"]
    kind = lambda f: "combinations" if "," in f else "speed" if "speed" in f else f.split()[0]
    ranges = {}
    for (n, f), m in a.items():
        if m["unstable"]:
            continue
        over = lambda v: f"{v / FLOOR[n]:.1f}" if FLOOR[n] else "–"
        rows = ", ".join(f"{k} {v} of {m['periods']}" for k, v in m["rows"].items() if v) or "none"
        out.append(f"| {n} | {f} | {sig(m['plain'])} | {over(m['plain'])} | {sig(m['paired'])} | {over(m['paired'])} | {m['mean_z']:+.2f} | {m['tilt']:.1f} | {rows} | {m['room']:.1f} | {margin[f]:.2f} | {sig(b[n, f]['paired'])} |")
        if f != "no fault":
            ranges.setdefault((kind(f), n), []).append((m["paired"], m["paired"] / FLOOR[n] if FLOOR[n] else 0, m["room"], margin[f], m["tilt"]))
    out += ["", "## Unstable points", "", "| Flight | Fault | First active limit (s) | Loss of control (s) | Largest error (mm) | Largest tilt (°) | Active limits (periods) | 0.5 ms: loss (s) | 0.5 ms: largest error (mm) |", "|---|---|---|---|---|---|---|---|---|"]
    s = lambda v: "not lost in 30 s" if v is None else f"{v:.2f}"
    for (n, f), m in a.items():
        if m["unstable"]:
            rows = ", ".join(f"{k} {v}" for k, v in m["rows"].items() if v)
            out.append(f"| {n} | {f} | {m['first']:.2f} | {s(m['lost'])} | {m['worst']:.0f} | {m['tilt']:.1f} | {rows}, of {m['periods']} | {s(b[n, f]['lost'])} | {b[n, f]['worst']:.0f} |")
    (ROOT / "experiments" / "phase4a_points.md").write_text("\n".join(out) + "\n")
    for (k, n), v in ranges.items():
        c = list(zip(*v))
        print(f"{k:13s} {n:8s} paired {min(c[0]):.4f} to {max(c[0]):.4f} mm | {min(c[1]):.1f} to {max(c[1]):.1f} floors | room from {min(c[2]):.1f} mN | margin {min(c[3]):.2f} to {max(c[3]):.2f} ms | tilt up to {max(c[4]):.1f}")
    print(len(a) - 4, "faulty points;", sum(m["unstable"] for m in a.values()), "unstable")


if __name__ == "__main__":
    main()
