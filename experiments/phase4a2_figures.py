"""The main figure of phase4a2_results.md: tracking cost against the stability margin left, for all nine faults.

Usage: python experiments/phase4a2_figures.py     reads results/phase4a2/families.json (phase4a2_families.py)
"""
import json

from phase3_common import ROOT
from phase4a2_families import GROUPS, TEST_ONLY
from phase4a_figures import AQUA, BLUE, GREY, INK, ORANGE, SOFT, Figure, decades, linear, log_scale

TITLE = "On gentle flights the faults separate by tracking cost; on the tilted circle they do not"
FLOOR = {"figure8": 0.065, "tilted_circle": 0.42}
# Where the name of a group stands: (severity it belongs to, dx, dy, anchor). The groups of CLUSTER leave the margin alone,
# so their marks lie on top of each other at 22.5 to 23.0 ms; they are listed in the free corner instead.
NAMES = {"lag": ("lag x2", 0, -13, "middle"), "delay": ("delay 20 ms", 0, 22, "middle"), "battery": ("battery 80 %", 0, -13, "middle"),
         "one rotor": ("one rotor 90 %", 12, -6, "start"), "inertia": ("inertia x1.3", 0, -13, "middle")}
CLUSTER = ("mass", "offset", "drag", "wind", "gust")
SHAPE = {"offset": "square", "one rotor": "square", "lag": "diamond", "delay": "diamond", "inertia": "diamond", "gust": "triangle"}
WORDS = {"offset": "centre-of-mass offset", "lag": "motor lag", "one rotor": "one weak rotor", "battery": "weak battery", "inertia": "wrong inertia", "wind": "steady wind"}


def panel(f, points, margin, flight, title):
    f.axes([(v, str(v)) for v in range(0, 31, 5)], decades(0.1, 1000))
    f.text(f.l, f.t - 12, title, 13.5, INK, weight=600)
    f.line(f.l, f.y(FLOOR[flight]), f.l + f.w, f.y(FLOOR[flight]), SOFT, 1.2, "5 4")
    f.text(f.l + 6, f.y(FLOOR[flight]) + 15, f"no-fault floor {FLOOR[flight]:g} mm")
    f.line(f.x(23.02), f.t, f.x(23.02), f.t + f.h, SOFT, 1.2, "5 4")
    f.text(f.x(23.02) - 6, f.t + f.h - 8, "no fault: 23.0 ms", anchor="end")
    for g, names in GROUPS.items():
        colour, held = (ORANGE, True) if g in TEST_ONLY else (BLUE, False)
        pts = [(margin[s], points[f"{flight}|{s}"][0], s) for s in names if f"{flight}|{s}" in points]
        for m, e, s in pts:
            f.mark(m, e, colour, SHAPE.get(g, "circle"), hollow=held, tip=f"{s}: {e:.3g} mm, {m:.2f} ms left", r=5)
        if g in NAMES:
            s, dx, dy, anchor = NAMES[g]
            f.text(f.x(margin[s]) + dx, f.y(points[f"{flight}|{s}"][0]) + dy, WORDS.get(g, g), 12, INK, anchor)
    f.text(f.l + 12, f.t + 18, "The column at 22.5 to 23.0 ms:", 12, SOFT)
    for i, g in enumerate(CLUSTER):
        e = [points[f"{flight}|{s}"][0] for s in GROUPS[g] if f"{flight}|{s}" in points]
        span = f"{min(e):.0f} to {max(e):.0f} mm" if len(e) > 1 else f"{e[0]:.0f} mm"
        f.mark(f.l + 18, f.t + 33 + 16 * i, ORANGE if g in TEST_ONLY else BLUE, SHAPE.get(g, "circle"), hollow=g in TEST_ONLY, pixels=True, r=4)
        f.text(f.l + 30, f.t + 37 + 16 * i, f"{WORDS.get(g, g)}: {span}", 12, INK)

def main():
    data = json.loads((ROOT / "results" / "phase4a2" / "families.json").read_text())
    size = (1180, 640)
    make = lambda left: Figure(TITLE, "Each mark is one severity, every one stable. Up: worse tracking. Left: closer to instability. The margin is computed at hover, with no limit active.",
                               linear(0, 34), log_scale(0.03, 1000), "extra delay the loop can still take with the fault present (ms)",
                               "paired error, interior RMS (mm, log scale)", size=size, box=(left, 136, 500, 420))
    a, b = make(78), make(650)
    b.parts = b.parts[2:]                                    # the title and the note once
    panel(a, data["points"], data["margin"], "figure8", "Figure-8 (a gentle flight)")
    panel(b, data["points"], data["margin"], "tilted_circle", "Tilted circle (close to the thrust ceiling)")
    at = 28
    for colour, shape, hollow, s in ((BLUE, "circle", False, "training fault"), (ORANGE, "circle", True, "test-only fault"), (GREY, "circle", False, "push"),
                                     (GREY, "square", False, "twist"), (GREY, "diamond", False, "changed response"), (GREY, "triangle", False, "fast")):
        a.mark(at + 6, 80, colour, shape, hollow=hollow, pixels=True)
        a.text(at + 18, 84, s, 12.5, INK)
        at += 42 + 7.0 * len(s)
    a.parts += b.parts
    a.save("phase4a2_main.svg")


if __name__ == "__main__":
    main()
