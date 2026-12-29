"""The figures of phase4a_results.md, written as SVG by hand (no plotting package is installed).

Usage: python experiments/phase4a_figures.py     reads results/phase4a, writes experiments/figures/phase4a_*.svg
"""
import json
import math
from html import escape

from phase3_common import ROOT

OUT = ROOT / "experiments" / "figures"
INK, SOFT, GRID, PAPER, SHADE = "#191919", "#666666", "#e4e4e4", "#ffffff", "#f3f3f3"
BLUE, ORANGE, AQUA, GREY = "#257de0", "#f47230", "#00b894", "#8a8a8a"
FLOOR = {"line": 0.0012, "circle": 0.019, "figure8": 0.065}
STEP = {"figure8": 0.019}
STYLE = {"line": (BLUE, "circle"), "circle": (ORANGE, "square"), "figure8": (AQUA, "diamond"), "hover": (GREY, "triangle")}
NAME = {"line": "line", "circle": "circle", "figure8": "figure-8", "hover": "hover"}


class Figure:
    """One pair of axes. x and y are functions from data to [0, 1]."""

    def __init__(self, title, note, x, y, xlabel, ylabel, size=(860, 520), box=(78, 78, 590, 366)):
        self.size, (self.l, self.t, self.w, self.h) = size, box
        self.x, self.y = (lambda v: self.l + self.w * x(v)), (lambda v: self.t + self.h * (1 - y(v)))
        self.parts = []
        self.text(self.l - 50, 28, title, 17, INK, weight=600)
        self.text(self.l - 50, 49, note, 12.5, SOFT)
        self.text(self.l + self.w / 2, self.t + self.h + 42, xlabel, 13, INK, "middle")
        self.parts.append(f'<text transform="translate({self.l - 54},{self.t + self.h / 2}) rotate(-90)" text-anchor="middle" font-size="13" fill="{INK}">{escape(ylabel)}</text>')

    def text(self, x, y, s, size=12, colour=SOFT, anchor="start", weight=400):
        self.parts.append(f'<text x="{x:.1f}" y="{y:.1f}" font-size="{size}" fill="{colour}" text-anchor="{anchor}" font-weight="{weight}">{escape(s)}</text>')

    def line(self, x1, y1, x2, y2, colour=GRID, width=1.0, dash=None):
        self.parts.append(f'<line x1="{x1:.1f}" y1="{y1:.1f}" x2="{x2:.1f}" y2="{y2:.1f}" stroke="{colour}" stroke-width="{width}"' + (f' stroke-dasharray="{dash}"' if dash else "") + "/>")

    def rect(self, x1, x2, label=None):
        a, b = max(self.x(x1), self.l), min(self.x(x2), self.l + self.w)
        self.parts.append(f'<rect x="{a:.1f}" y="{self.t}" width="{b - a:.1f}" height="{self.h}" fill="{SHADE}"/>')
        if label:
            self.text((a + b) / 2, self.t + 16, label, 12, SOFT, "middle")

    def axes(self, xticks, yticks):
        for v, s in yticks:
            self.line(self.l, self.y(v), self.l + self.w, self.y(v))
            self.text(self.l - 8, self.y(v) + 4, s, 12, SOFT, "end")
        self.line(self.l, self.t + self.h, self.l + self.w, self.t + self.h, GREY)
        for v, s in xticks:
            self.text(self.x(v), self.t + self.h + 19, s, 12, SOFT, "middle")

    def path(self, points, colour):
        self.parts.append('<polyline fill="none" stroke-width="2" stroke-linejoin="round" stroke="%s" points="%s"/>' % (colour, " ".join(f"{self.x(a):.1f},{self.y(b):.1f}" for a, b in points)))

    def mark(self, x, y, colour, shape, hollow=False, tip="", pixels=False, r=5.5):
        cx, cy = (x, y) if pixels else (self.x(x), self.y(y))
        look = f'fill="{PAPER if hollow else colour}" stroke="{colour if hollow else PAPER}" stroke-width="2"'
        points = {"diamond": [(0, -1.3), (1.3, 0), (0, 1.3), (-1.3, 0)], "triangle": [(0, -1.2), (1.15, 0.9), (-1.15, 0.9)]}
        inside = f"<title>{escape(tip)}</title>" if tip else ""
        if shape == "circle":
            self.parts.append(f'<circle cx="{cx:.1f}" cy="{cy:.1f}" r="{r}" {look}>{inside}</circle>')
        elif shape == "square":
            self.parts.append(f'<rect x="{cx - r:.1f}" y="{cy - r:.1f}" width="{2 * r}" height="{2 * r}" rx="1" {look}>{inside}</rect>')
        else:
            self.parts.append(f'<polygon points="{" ".join(f"{cx + a * r:.1f},{cy + b * r:.1f}" for a, b in points[shape])}" {look}>{inside}</polygon>')

    def save(self, name):
        OUT.mkdir(exist_ok=True)
        w, h = self.size
        (OUT / name).write_text(f'<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 {w} {h}" width="{w}" height="{h}" font-family="system-ui, sans-serif">\n'
                                f'<rect width="{w}" height="{h}" fill="{PAPER}"/>\n' + "\n".join(self.parts) + "\n</svg>\n")


def log_scale(lo, hi):
    return lambda v: (math.log10(v) - math.log10(lo)) / (math.log10(hi) - math.log10(lo))


def linear(lo, hi):
    return lambda v: (v - lo) / (hi - lo)


def decades(lo, hi):
    return [(10.0**e, f"{10.0**e:g}") for e in range(round(math.log10(lo)), round(math.log10(hi)) + 1)]


def load(name):
    return json.loads((ROOT / "results" / "phase4a" / name).read_text())


def fault_figure(meas, file, title, note, values, name, xlabel, x, xticks, ylim, flights, shade=(), second=None, straight=False, gap=0):
    """Paired error against the severity, one curve per flight; dashed: that flight's no-fault floor. No curve is drawn across `gap`."""
    f = Figure(title, note, x, linear(*ylim) if straight else log_scale(*ylim), xlabel, "paired error, interior RMS (mm)")
    for a, b, label in shade:
        f.rect(a, b, label)
    ticks = [(v, f"{v}") for v in range(0, int(ylim[1]) + 1, 50)] if straight else decades(*ylim)
    f.axes(xticks, ticks)
    ends = []
    for n in flights:
        colour, shape = STYLE[n]
        pts = [(v, meas[n, name(v)]["paired"]) for v in values]      # paired, so zero without a fault
        if n in FLOOR and not straight:
            f.line(f.l, f.y(FLOOR[n]), f.l + f.w, f.y(FLOOR[n]), colour, 1.2, "5 4")
            ends.append([f.y(FLOOR[n]), f"floor, {NAME[n]}: {FLOOR[n]:g}", None])
        for part in ([p for p in pts if p[0] < gap], [p for p in pts if p[0] > gap]):      # no curve across a gap
            if part:
                f.path(part, colour)
        for v, e in pts:
            f.mark(v, e, colour, shape, tip=f"{NAME[n]}, {name(v)}: {e:.3g} mm")
        ends.append([f.y(pts[-1][1]), f"{NAME[n]}: {pts[-1][1]:.3g} mm", (colour, shape)])
        if second:
            for v in second[0]:
                e = meas[n, second[1](v)]["paired"]
                f.mark(v, e, colour, shape, hollow=True, tip=f"{NAME[n]}, {second[1](v)}: {e:.3g} mm", r=8.5 if v != 1 else 5.5)
                if v != 1:
                    f.mark(v, meas[n, name(v)]["paired"], colour, shape)
    ends.sort()
    for a, b in zip(ends, ends[1:]):
        b[0] = max(b[0], a[0] + 17)
    for y, s, look in ends:
        if look:
            f.mark(f.l + f.w + 16, y, *look, pixels=True, r=4.5)
        f.text(f.l + f.w + 28, y + 4, s, 12, INK if look else SOFT)
    f.save(file)


def main_figure(meas, margins):
    """Tracking cost on the figure-8 against the delay margin left. All points are computed the same way."""
    f = Figure("What each fault costs: tracking error against stability margin left",
               "Figure-8, one of the gentle flights of the grid; every stable point. Up: worse tracking. Left: closer to instability.",
               linear(0, 25), log_scale(0.01, 1000), "extra delay the loop can still take with the fault present (ms)",
               "paired error, interior RMS (mm, log scale)", size=(860, 600), box=(78, 100, 700, 420))
    f.axes([(v, str(v)) for v in range(0, 26, 5)], decades(0.01, 1000))
    f.line(f.l, f.y(FLOOR["figure8"]), f.l + f.w, f.y(FLOOR["figure8"]), SOFT, 1.2, "5 4")
    f.text(f.l + 6, f.y(FLOOR["figure8"]) - 6, "no-fault floor 0.065 mm")
    f.line(f.x(23.02), f.t, f.x(23.02), f.t + f.h, SOFT, 1.2, "5 4")
    f.text(f.x(23.02) - 6, f.t + f.h - 8, "no fault: 23.0 ms", anchor="end")
    look = {"mass": (BLUE, "circle"), "drag": (ORANGE, "square"), "lag": (AQUA, "diamond"), "delay": (INK, "triangle"), "combined": (GREY, "circle")}
    rows = [(k[1], m) for k, m in meas.items() if k[0] == "figure8" and not m["unstable"] and k[1] != "no fault" and "speed" not in k[1]]
    kind = lambda s: "combined" if "," in s else s.split()[0]
    for s, m in sorted(rows, key=lambda r: kind(r[0]) != "combined"):
        f.mark(margins[s], m["paired"], *look[kind(s)], hollow=kind(s) == "combined", tip=f"{s}: {m['paired']:.3g} mm, {margins[s]:.2f} ms left")
        if kind(s) in ("lag", "delay"):
            right = s in ("lag x1.3",)
            f.text(f.x(margins[s]) + (10 if right else 0), f.y(m["paired"]) + (4 if right else 21 if kind(s) == "delay" else -11), s.replace(" x", " ×"), 11.5, INK, "start" if right else "middle")
    f.text(f.x(23.02) + 12, f.y(107) + 4, "mass", 12.5, INK)
    f.text(f.x(23.02) + 12, f.y(19) + 4, "drag", 12.5, INK)
    f.text(f.x(8), f.y(270), "combinations: tracking cost of mass and drag, margin cost of lag and delay", 11.5, SOFT, "middle")
    at = f.l - 50
    for k, s in (("mass", "mass ×0.8 to ×1.3"), ("drag", "drag ×1 to ×16"), ("lag", "lag ×0.3 to ×2"), ("delay", "delay 5 to 20 ms"), ("combined", "combinations")):
        f.mark(at + 6, 72, *look[k], hollow=k == "combined", pixels=True)
        f.text(at + 18, 76, s, 12.5, INK)
        at += 34 + 7.0 * len(s)
    f.save("phase4a_main.svg")


def main():
    meas = {(r["flight"], r["fault"]): r for r in load("flights_1.json")}
    moving = ("line", "circle", "figure8")
    fault_figure(meas, "phase4a_mass.svg", "Mass: a height offset of about 53 mm per 10 %, on every flight",
                 "All points are stable. The four curves almost coincide.", (0.8, 0.9, 1.0, 1.1, 1.2, 1.3), lambda v: "no fault" if v == 1 else f"mass x{v:g}",
                 "true mass / modelled mass", linear(0.76, 1.34), [(v, f"×{v:g}") for v in (0.8, 0.9, 1.0, 1.1, 1.2, 1.3)], (0, 200),
                 ("hover", *moving), straight=True)
    fault_figure(meas, "phase4a_drag.svg", "Drag: tens to hundreds of millimetres, growing with speed",
                 "All points are stable. Hover: no error. Line ×16: the tilt limit is active.", (1, 2, 4, 8, 16), lambda v: f"drag x{v:g}",
                 "multiple of the physical rotor drag (log scale)", log_scale(0.85, 19), [(v, f"×{v}") for v in (1, 2, 4, 8, 16)], (0.001, 1000), moving)
    fault_figure(meas, "phase4a_lag.svg", "Motor lag: at most 2 mm on the gentle flights of the grid, until the loop is unstable",
                 "Hover: no error. Filled: lag on thrust (no error at ×1). Outline: lag on rotor speed, the same within 0.02 mm.", (0.3, 0.5, 0.7, 1.3, 1.5, 2.0),
                 lambda v: f"lag x{v:g}", "true motor time constant / modelled one (log scale)", log_scale(0.13, 4.6),
                 [(v, f"×{v:g}") for v in (0.15, 0.3, 0.5, 0.7, 1, 1.5, 2, 3, 4)], (0.0001, 10), moving,
                 shade=((0.13, 0.213, "unstable"), (2.795, 4.6, "unstable")), gap=1, second=((0.5, 1.0, 1.5, 2.0), lambda v: f"lag x{v:g} (speed form)"))
    fault_figure(meas, "phase4a_delay.svg", "Injected delay: under 1 mm on the gentle flights of the grid; unstable from 23.0 ms",
                 "Hover: no error. 40, 60 and 80 ms (not shown) are unstable too.", (5, 10, 15, 20), lambda v: f"delay {v} ms",
                 "injected delay (ms)", linear(0, 32), [(v, str(v)) for v in (0, 5, 10, 15, 20, 25, 30)], (0.001, 10), moving,
                 shade=((23.02, 32, "unstable"),))
    main_figure(meas, load("margins.json"))


if __name__ == "__main__":
    main()
