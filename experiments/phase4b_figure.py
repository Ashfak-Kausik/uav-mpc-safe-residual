"""The main table and the main figure of phase4b_results.md.

Usage: python experiments/phase4b_figure.py [model]     reads results/phase4b/main_<world>.json
Writes experiments/figures/phase4b_main.svg and experiments/phase4b_points.md (every point), and prints the main table.
"""
import json
import sys

import numpy as np

from phase3_common import ROOT
from phase4a_figures import AQUA, BLUE, GREY, INK, ORANGE, SOFT, Figure, decades, log_scale
from phase4b_common import FLIGHTS, OUT, SCORED, SINGLE, cached, name_of, slug

KEYS = ("none", "constant", "oracle", "iterated")
LOOK = {"none": (GREY, "circle", "no correction"), "constant": (ORANGE, "square", "best constant shift"), "oracle": (BLUE, "diamond", "oracle"),
        "iterated": (AQUA, "triangle", "iterated oracle")}
FLOOR = {"figure8": 0.065, "circle": 0.019, "tilted_circle": 0.42}
TITLE = {"figure8": "Figure-8", "circle": "Circle", "tilted_circle": "Tilted circle"}
GAP = 0.6                                                              # rows left free between two faults
short = lambda v: "lost" if v is None else f"{v:.0f}" if v >= 99.95 else f"{v:.1f}" if v >= 9.995 else f"{v:.2f}" if v >= 0.0995 else f"{v:.3f}"


def add_scored(data, world):
    """Periods with an active limit, and the largest shift, in the scored part alone (the oracle ends with a large push at 8.49 s)."""
    for (n, name), r in data.items():
        for k, what in (("none", "none"), ("constant", r["best"]["constant"]), ("oracle", "oracle0"), ("iterated", r["best"]["iterated"])):
            z = cached(OUT / world / n / slug(name) / f"{what}.npz", None)
            r[k]["scored"] = int(z["any"][SCORED].sum())
            size = 1e3 * (np.atleast_2d(z["shift"])[:, :3]**2).sum(axis=1)**0.5
            r[k]["scored_shift"] = float(size.max() if len(size) == 1 else size[SCORED].max())


def rows_of():
    y, out = 0.0, []
    for group in SINGLE.values():
        for f in group:
            out.append((name_of(f), y))
            y += 1
        y += GAP
    return out, y - GAP - 1


def panel(f, rows, data, flight, names):
    f.axes([(v, s) for v, s in decades(0.01, 100)], [])
    for v, _ in decades(0.01, 100):
        f.line(f.x(v), f.t, f.x(v), f.t + f.h)
    f.text(f.l, f.t - 12, f"{TITLE[flight]}" + (" (close to the thrust ceiling)" if flight == "tilted_circle" else " (a gentle flight)"), 13.5, INK, weight=600)
    f.line(f.x(FLOOR[flight]), f.t, f.x(FLOOR[flight]), f.t + f.h, SOFT, 1.2, "5 4")
    f.text(f.x(FLOOR[flight]) + 4, f.t + f.h - 5, f"no-fault floor {FLOOR[flight]:g}", 11)
    for name, y in rows:
        r = data[flight, name]
        values = {k: r[k]["plain"] for k in KEYS}
        seen = [max(v, 0.004) for v in values.values() if v is not None]
        f.line(f.x(min(seen)), f.y(y), f.x(max(seen)), f.y(y), "#d0d0d0", 1.5)
        if names:
            f.text(f.l - 8, f.y(y) + 4, name.replace(" x", " ×"), 11.5, INK, "end")
        for k in KEYS:
            if values[k] is not None:
                periods = r[k]["scored"]
                f.mark(max(values[k], 0.004), y, LOOK[k][0], LOOK[k][1], hollow=k == "none", r=7 if k == "none" else 4.5, tip=f"{name}, {LOOK[k][2]}: {short(values[k])} mm" + (f", limits active in {periods} periods" if periods else ""))


def figure(data):
    rows, last = rows_of()
    size, height = (1180, 760), 590
    y = lambda v: 1 - (v + 0.7) / (last + 2.3)
    make = lambda left: Figure("A constant shift removes mass and offset on the figure-8; drag, lag and delay need the oracle",
                               "Position error left with each correction, one row per fault severity. Left is better. Interior RMS, MuJoCo at 1 ms. Below 0.004 mm a mark is drawn at 0.004.",
                               log_scale(0.003, 700), y, "position error, interior RMS (mm, log scale)", "", size=size, box=(left, 116, 480, height))
    a, b = make(168), make(676)
    a.parts = []; b.parts = b.parts[2:]
    a.text(24, 28, "A constant shift removes mass and offset on the figure-8; drag, lag and delay need the oracle", 17, INK, weight=600)
    a.text(24, 49, "Position error left with each correction, one row per fault severity. Left is better. Interior RMS, MuJoCo at 1 ms. Below 0.004 mm a mark is drawn at 0.004.", 12.5, SOFT)
    a.text(a.l + a.w / 2, a.t + a.h + 42, "position error, interior RMS (mm, log scale)", 13, INK, "middle")
    panel(a, rows, data, "figure8", True)
    panel(b, rows, data, "tilted_circle", False)
    at = 24
    for k in KEYS:
        a.mark(at + 6, 74, *LOOK[k][:2], hollow=k == "none", pixels=True)
        a.text(at + 18, 78, LOOK[k][2], 12.5, INK)
        at += 44 + 7 * len(LOOK[k][2])
    a.parts += b.parts
    a.save("phase4b_main.svg")


def cell(r):
    """none -> constant / oracle / iterated, with * where a limit is active in the scored part."""
    return " / ".join(short(r[k]["plain"]) + ("\\*" if r[k]["scored"] else "") for k in KEYS)


def main_table(data):
    print("| Fault | " + " | ".join(TITLE[n] for n in FLIGHTS) + " |\n|---|---|---|---|")
    for group in SINGLE.values():
        for f in group:
            print(f"| {name_of(f).replace(' x', ' ×')} | " + " | ".join(cell(data[n, name_of(f)]) for n in FLIGHTS) + " |")
    print(f"| *No fault* | " + " | ".join(cell(data[n, "no fault"]) for n in FLIGHTS) + " |")


def points(data, world):
    share = lambda r, k: "–" if r[k]["plain"] is None else f"{100 * (1 - r[k]['plain'] / r['none']['plain']):.1f}"
    lines = ["# Phase 4B: every point of stage 2", "", f"Written by `phase4b_figure.py` from results/phase4b/main_{world}.json. Interior RMS in mm. Removed: share of the uncorrected error, in %. "
             "Paired: RMS of the path minus the no-fault, uncorrected path. Limits: periods with an active row in the scored part, of 650. Shift: largest shift of the target in the scored part, and in the whole flight in brackets.", "",
             "| Flight | Fault | None | Constant | Oracle | Iterated | Removed: constant / oracle / iterated | Paired: none / constant / oracle / iterated | Shift: oracle / iterated | Largest error: none / oracle / iterated | Limits: none / constant / oracle / iterated |",
             "|" + "---|" * 11]
    for (n, name), r in data.items():
        lines.append(f"| {TITLE[n]} | {name.replace(' x', ' ×')} | " + " | ".join(short(r[k]["plain"]) for k in KEYS) + " | " + " / ".join(share(r, k) for k in KEYS[1:]) + " | "
                     + " / ".join(short(r[k]["paired"]) for k in KEYS) + " | " + " / ".join(f"{r[k]['scored_shift']:.1f} ({r[k]['shift']:.0f})" for k in KEYS[2:]) + " | "
                     + " / ".join(short(r[k]["worst"]) for k in ("none", "oracle", "iterated")) + " | " + " / ".join(str(r[k]["scored"]) for k in KEYS) + " |")
    half = [(n, name, k, m, data[n, name][k]) for (n, name), r in data.items() for k, m in (r.get("half_step") or {}).items()]
    if half:
        lines += ["", "## Plain errors below 1 mm on the tilted circle, repeated at 0.5 ms (decision of 2026-12-29)", "", "The same correction, flown with a 0.5 ms plant step. The simulator error of this flight is 0.25 mm at 1 ms.", "",
                  "| Fault | Correction | 1 ms | 0.5 ms |", "|---|---|---|---|"]
        lines += [f"| {name.replace(' x', ' ×')} | {k} | {short(a['plain'])} | {short(m['plain'])} |" for _, name, k, m, a in half]
    (ROOT / "experiments" / "phase4b_points.md").write_text("\n".join(lines) + "\n")


if __name__ == "__main__":
    world = sys.argv[1] if len(sys.argv) > 1 else "mujoco"
    data = {(r["flight"], r["fault"]): r for r in json.loads((OUT / f"main_{world}.json").read_text())}
    add_scored(data, world)
    figure(data)
    points(data, world)
    main_table(data)
