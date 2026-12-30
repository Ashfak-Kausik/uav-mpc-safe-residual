"""The main figure and the tables of phase4c_results.md.

Usage: python experiments/phase4c_figure.py [model]     reads results/phase4c/*_<world>.json
Writes experiments/figures/phase4c_trust.svg and experiments/phase4c_points.md (every case).
"""
import sys

import numpy as np

from phase3_common import ROOT
from phase4a_figures import BLUE, GREY, INK, ORANGE, SOFT, Figure, linear
from phase4c_common import FAULTS, FLIGHTS, MAPS, bound, limit, linear as arguments, name_of, state10
from phase4c_judge import crossing, harmful, load, sweeps
from phase4c_trust import SWEEP, fixed_gain

LOOK = {"+": (BLUE, "circle", "with the deviation"), "-": (ORANGE, "square", "against the deviation")}
TITLE = {"hover": "Hover", "figure8": "Figure-8", "tilted_circle": "Tilted circle"}
CHANNEL = {"position": "Position", "velocity": "Velocity", "tilt": "Tilt", "rate": "Body rate"}
TOP = 1.6
lab = lambda m: m if m == "estimator" else CHANNEL[m[:-1]].lower() + ", " + ("with" if m[-1] == "+" else "against")
g3 = lambda v: f"{v:.0f}" if v >= 99.95 else f"{v:.3g}"


def margin(fault):
    """Injected delay [ms] that the loop WITHOUT a correction still stands on top of the fault's own."""
    kw = arguments(fault)
    own = kw.pop("D")
    return 1e3 * (state10.delay_limit(np.zeros((4, 12)), 0.0, tol=1e-5, **kw) - own)


def figure(table):
    title = "Under delay, only corrections that read tilt or body rate lose their safe trust"
    note = "One fixed map per line, stable on a healthy drone at full trust. Marks: flown on the figure-8. Lines: predicted. Dashed: the bound of entry 10."
    left, found = {f: margin(f) for f in SWEEP}, sweeps(table)
    parts, base = [], None
    for i, (c, name) in enumerate(CHANNEL.items()):
        f = Figure("", "", lambda v: 1 - v / 25, linear(0, TOP), "", "", size=(1180, 560), box=(70 + 280 * i, 156, 236, 310))
        f.parts = []
        f.axes([(v, str(v)) for v in (20, 15, 10, 5, 0)], [(v, f"{v:g}" if i == 0 else "") for v in (0, 0.5, 1, 1.5)])
        f.line(f.l, f.y(1), f.l + f.w, f.y(1), GREY, 1.4)
        f.text(f.l, f.t - 12, name, 14, INK, weight=600)
        if i == 0:
            f.text(f.l + 4, f.y(1) - 5, "full trust", 11)
        for s, (colour, shape, _) in LOOK.items():
            m, delays = c + s, [x for x in SWEEP if x.lag == 1]
            line = [(left[x], min(limit(m, x) / fixed_gain(m), TOP)) for x in delays]
            f.path(line, colour)
            dash = [(left[x], min(bound(m, x) / fixed_gain(m), TOP)) for x in delays]
            for a, b in zip(dash, dash[1:]):
                f.line(f.x(a[0]), f.y(a[1]), f.x(b[0]), f.y(b[1]), colour, 1.5, "4 4")
            for x in SWEEP:
                rows = found["figure8", m, name_of(x)]
                safe = rows[0]["safe"]
                full = next(r for r in rows if r["trust"] == 1)
                v = crossing(rows, safe) if safe < 1 else None
                tip = f"{name_of(x)}, {lab(m)}: predicted {safe:.2f}, " + (f"flown {v:.2f}" if v else f"stable at full trust ({full['rate']:+.2f} 1/s)" if full["rate"] < 0 else f"grows at full trust ({full['rate']:+.2f} 1/s)")
                f.mark(left[x], min(v or safe, TOP), colour, shape, hollow=x.lag != 1, r=5, tip=tip)
        parts += f.parts
        base = base or f
    base.parts = []
    base.text(24, 28, title, 17, INK, weight=600)
    base.text(24, 49, note, 12.5, SOFT)
    at = 24
    for colour, shape, text in list(LOOK.values()) + [(GREY, "circle", "filled: growing delay, 0 to 20 ms")]:
        base.mark(at + 6, 78, colour, shape, pixels=True)
        base.text(at + 18, 82, text, 12.5, INK)
        at += 44 + 7 * len(text)
    base.mark(at + 6, 78, GREY, "circle", hollow=True, pixels=True)
    base.text(at + 18, 82, "hollow: motor lag ×0.5 to ×2", 12.5, INK)
    base.text(590, 514, "delay margin left without a correction (ms); less margin to the right", 13, INK, "middle")
    base.text(24, 106, "safe trust" + f" (values above {TOP:g} are drawn at {TOP:g}; above 1 the mark is the prediction, the flight at full trust was stable)", 12.5, INK)
    base.parts += parts
    base.save("phase4c_trust.svg")


def points(main, trust, world):
    out = ["# Phase 4C: every case", "", f"Written by `phase4c_figure.py` from results/phase4c/*_{world}.json.", "",
           "Error left (mm), or **L** and the time of the loss (s); in brackets the growth rate of a 1 mm difference (1/s). H: harmful. \\*: a limit was active in the interior.", ""]
    for n in FLIGHTS:
        out += [f"## {TITLE[n]}", "", "| Map | Fault | limit | 0 | 0.25 | 0.5 | 0.75 | 0.9 | 1.1 | 1.5 |", "|" + "---|" * 10]
        for m in MAPS:
            for f in FAULTS:
                R = [r for r in main if (r["flight"], r["which"], r["fault"]) == (n, m, f)]
                cells = [(f"**L {r['lost']:.1f}**" if r["lost"] is not None else g3(r["rms"])) + ("\\*" if r["scored"] else "") + f" ({r['rate']:+.1f})" + (" H" if harmful(r, main) else "") for r in R]
                out.append(f"| {lab(m)} | {f.replace(' x', ' ×')} | {limit(m, FAULTS[f]):.2f} | " + " | ".join(cells) + " |")
        out.append("")
    out += ["## Safe trust of the fixed maps", "", "Predicted / found in hover / on the figure-8 / on the tilted circle. –: full trust is predicted to be safe, so no crossing was looked for.", "",
            "| Map | " + " | ".join(name_of(f).replace(" x", " ×") for f in SWEEP[1:]) + " |", "|" + "---|" * len(SWEEP)]
    found = sweeps(trust)
    for m in MAPS[:-1]:
        cells = []
        for f in SWEEP[1:]:
            rows = {n: found[n, m, name_of(f)] for n in FLIGHTS}
            safe = rows["hover"][0]["safe"]
            cells.append(f"{safe:.2f} / " + (" / ".join(f"{crossing(rows[n], safe):.2f}" for n in FLIGHTS) if safe < 1 else "–"))
        out.append(f"| {lab(m)} | " + " | ".join(cells) + " |")
    (ROOT / "experiments" / "phase4c_points.md").write_text("\n".join(out) + "\n")


def main():
    world = sys.argv[1] if len(sys.argv) > 1 else "mujoco"
    figure(load("trust", world))
    points(load("main", world), load("trust", world), world)


if __name__ == "__main__":
    main()
