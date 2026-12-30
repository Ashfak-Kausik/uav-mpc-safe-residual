"""Phase 4C: definitions of harm, and the judge of the registered predictions. Written before the flights.

Usage: python experiments/phase4c_judge.py main | half | trust     predictions against the flights
"""
import json
import sys

import numpy as np

from phase4c_common import FAULTS, FLIGHTS, MAPS, OUT


def load(what, world):
    return json.loads((OUT / f"{what}_{world}.json").read_text())


def reference(r, table):
    """The same flight and fault at gain 0: the oracle alone, or no correction for the estimator."""
    return next(x for x in table if x["gain"] == 0 and (x["flight"], x["fault"], x["which"]) == (r["flight"], r["fault"], r["which"]))


def harmful(r, table):
    """Control lost, or the error is more than 10 % and more than 0.1 mm above that of the flight without the part that reads the state."""
    if r["gain"] == 0:
        return False
    ref = reference(r, table)["rms"]
    return r["lost"] is not None or (r["rms"] > 1.1 * ref and r["rms"] > ref + 0.1)


EARLY = {"hover": 0.0, "figure8": 0.019, "tilted_circle": 0.247}         # mm, the simulator's early thrust (Phase 4B); the forecast lacks it
CHANGED = ("no fault", "delay 10 ms", "delay 20 ms", "lag x0.5", "lag x2")


def hard(r):
    """The thrust ceiling is active for a third of the flight without any state reading, or the estimator is several times too large."""
    return r["fault"] == "mass x1.2" and (r["flight"] == "tilted_circle" or r["which"] == "estimator")


def key(r):
    return r["flight"], r["fault"], r["which"], r.get("multiple"), r.get("kind"), round(r["trust"], 9)


def num(v):
    return np.nan if v is None else float(v)


def verdict(name, results, need=1.0, show=12):
    """results: {key: (ok, text)}. Holds if at least the share `need` is ok."""
    bad = {k: t for k, (ok, t) in results.items() if not ok}
    good = len(results) - len(bad)
    print(f"{name}: {'HOLDS' if results and good >= need * len(results) else 'FAILS'} ({good} of {len(results)}" + (f", needed {need:.0%})" if need < 1 else ")"))
    for k, t in list(bad.items())[:show]:
        print("    ", *(x for x in k if x is not None), "|", t)


def order(world, r):
    """Scaled distance between the two flights of a case when the first limit becomes active in either (0.01 at the start), nan if none does."""
    from phase4c_common import flown
    fault = FAULTS[r["fault"]]
    a, b = (flown(world, r["flight"], fault, r["which"], r["gain"], o) for o in (False, True))
    n = min(len(a["dev"]), len(b["dev"]), 800)
    d = np.linalg.norm(a["dev"][:n] - b["dev"][:n], axis=1)
    first = np.flatnonzero(a["any"][:n] | b["any"][:n])
    return float(d[first[0]]) if len(first) else np.nan


def judge_main():
    pre, fly = ({key(r): r for r in load("main", w)} for w in ("model", "mujoco"))
    tab = {w: list(t.values()) for w, t in (("model", pre), ("mujoco", fly))}
    both = {k: (pre[k], fly[k]) for k in pre}
    easy = {k: v for k, v in both.items() if not hard(v[0])}
    verdict("S1 which side of the limit", {k: (np.sign(p["rate"]) == np.sign(f["rate"]), f"forecast {p['rate']:+.2f}, flown {f['rate']:+.2f} 1/s")
                                          for k, (p, f) in easy.items() if abs(p["rate"]) >= 0.15})
    for name, flights, floor, share in (("S2 rates in hover", ("hover",), 0.1, 0.1), ("S3 rates in flight", ("figure8", "tilted_circle"), 0.2, 0.25)):
        verdict(name, {k: (abs(p["rate"] - f["rate"]) <= max(floor, share * abs(p["rate"])), f"forecast {p['rate']:+.2f}, flown {f['rate']:+.2f} 1/s")
                       for k, (p, f) in easy.items() if k[0] in flights and k[3] <= 1.1}, 0.95)
    verdict("S4 errors below the limit", {k: (abs(num(p["rms"]) - num(f["rms"])) <= max(0.25 * p["rms"], 0.05 + 2 * EARLY[k[0]] / (1 - k[3])),
                                             f"forecast {num(p['rms']):.3g}, flown {num(f['rms']):.3g} mm") for k, (p, f) in easy.items() if k[3] <= 0.9}, 0.95)
    lost = {w: {k for k, r in t.items() if k[3] <= 0.9 and r["lost"] is not None} for w, t in (("model", pre), ("mujoco", fly))}
    verdict("S5 control lost at 0.9 times the limit or less", {k: (k in lost["model"] and k in lost["mujoco"], f"forecast {num(pre[k]['lost']):.2f}, flown {num(fly[k]['lost']):.2f} s")
                                                             for k in sorted(lost["model"] | lost["mujoco"])})
    above = {k: v for k, v in both.items() if k[3] > 1}
    verdict("S6a lost or not, above the limit", {k: ((p["lost"] is None) == (f["lost"] is None), f"forecast {num(p['lost']):.2f}, flown {num(f['lost']):.2f} s") for k, (p, f) in above.items()}, 0.85, 40)
    verdict("S6b time of the loss", {k: (abs(p["lost"] - f["lost"]) <= max(0.5, 0.2 * p["lost"]), f"forecast {p['lost']:.2f}, flown {f['lost']:.2f} s")
                                     for k, (p, f) in above.items() if p["lost"] and f["lost"]}, 0.85)
    grows = {k: f for k, f in fly.items() if k[1] in CHANGED and k[2] != "estimator" and k[3] > 1}
    for flights, need in ((("hover", "figure8"), 0.95), (("tilted_circle",), 0.85)):
        verdict(f"S7 growth before limits, {' and '.join(flights)}", {k: (not order("mujoco", r) < 0.03, f"distance {order('mujoco', r):.3f} at the first limit") for k, r in grows.items() if k[0] in flights}, need)
    verdict("S8 harmful or not", {k: (harmful(p, tab["model"]) == harmful(f, tab["mujoco"]), f"forecast {num(p['rms']):.3g}, flown {num(f['rms']):.3g} mm") for k, (p, f) in both.items() if k[3] > 0}, 0.9, 60)
    for w in ("model", "mujoco"):
        h = [r for r in tab[w] if harmful(r, tab[w]) and r["multiple"] <= 0.9]
        print(f"   {w}: harmful although stable (at most 0.9 times the limit): {len(h)} of {sum(0 < r['multiple'] <= 0.9 for r in tab[w])}; by map",
              {m: sum(r["which"] == m for r in h) for m in MAPS})
    R = load("replay", "mujoco")
    verdict("S9 the same replay is the flight, bit for bit", {(r["flight"], r["fault"], r["which"], r["multiple"]): (r["same"], f"off by {r['difference']:.1e}") for r in R})
    G = [r for r in R if r["live"] > 0.1 and not hard(r)]
    verdict("S10 frozen, the difference dies out", {(r["flight"], r["fault"], r["which"], r["multiple"]): (r["left_twin"] < 0.1 * r["left_live"], f"live {r['left_live']:.3g}, frozen {r['left_twin']:.3g} at {r['at']:.2f} s") for r in G})
    verdict("S11 hover, correction of the undisturbed flight", {(r["flight"], r["fault"], r["which"], r["multiple"]): (r["left_notwin"] < 0.1 * r["left_reported"], f"live {r['left_reported']:.3g}, frozen {r['left_notwin']:.3g}")
                                                                for r in G if r["flight"] == "hover" and r["fault"] in CHANGED})


def judge_half():
    one, half = ({key(r): r for r in t} for t in (load("main", "mujoco"), load("main", "mujoco_half")))
    pick = {k: (one[k], h) for k, h in half.items() if not hard(h)}
    verdict("S12a 0.5 ms: side of the limit", {k: (np.sign(h["linear"]) == np.sign(h["rate"]), f"linear {h['linear']:+.2f}, flown {h['rate']:+.2f} 1/s") for k, (o, h) in pick.items() if abs(h["linear"]) >= 0.15}, 0.95)
    verdict("S12b 0.5 ms: change of the rate in hover", {k: (abs((h["rate"] - o["rate"]) - (h["linear"] - o["linear"])) <= max(0.15, 0.15 * abs(o["rate"])),
            f"1 ms {o['rate']:+.2f}, 0.5 ms {h['rate']:+.2f}, linear {o['linear']:+.2f} and {h['linear']:+.2f} 1/s") for k, (o, h) in pick.items() if k[0] == "hover"}, 0.95)


def crossing(rows, safe):
    """Trust at which the growth rate passes zero, on the straight line through the flights at 0.9 and 1.1 times the predicted safe trust."""
    (a, ra), (b, rb) = sorted((r["trust"], r["rate"]) for r in rows if abs(r["trust"] / safe - 1) < 0.11 and abs(abs(r["trust"] / safe - 1) - 0.1) < 1e-6)
    return a - ra * (b - a) / (rb - ra)


def sweeps(table):
    """{(flight, map, fault): rows} of the fixed maps."""
    out = {}
    for r in table:
        if r["kind"] == "fixed":
            out.setdefault((r["flight"], r["which"], r["fault"]), []).append(r)
    return out


def judge_trust():
    pre, fly = ({key(r) + (round(r["gain"], 9),): r for r in load("trust", w)} for w in ("model", "mujoco"))
    easy = {k: (pre[k], fly[k]) for k in pre if not hard(pre[k])}
    text = lambda p, f: f"forecast {p['rate']:+.2f}, flown {f['rate']:+.2f} 1/s"
    for name, kind in (("T1 maps at 1.5 times their limit", "cases"), ("T2 fixed maps", "fixed")):
        verdict(name + ": which side", {k[:-1]: (np.sign(p["rate"]) == np.sign(f["rate"]), text(p, f)) for k, (p, f) in easy.items() if p["kind"] == kind and abs(p["rate"]) >= 0.15})
    found = {k: (crossing(v, v[0]["safe"]), v[0]) for k, v in sweeps(fly.values()).items() if v[0]["safe"] < 1}
    for flights, share, need in ((("hover",), 0.05, 0.95), (("figure8", "tilted_circle"), 0.10, 0.90)):
        verdict(f"T3 safe trust found in flight, {' and '.join(flights)}", {k: (abs(c / r["safe"] - 1) <= share, f"predicted {r['safe']:.3f}, flown {c:.3f}") for k, (c, r) in found.items() if k[0] in flights}, need)
    inside = {k: f for k, (p, f) in {k: (pre[k], fly[k]) for k in pre}.items() if 0 < f["trust"] <= f["bound"]}
    verdict("T4a bound of entry 10, no ceiling: stable wherever it allows the trust", {k[:-1]: (f["rate"] < 0 and f["lost"] is None, f"bound {f['bound']:.2f}, rate {f['rate']:+.2f} 1/s") for k, f in inside.items() if not hard(f)})
    w = {k[:-1]: (f["rate"] < 0 and f["lost"] is None, f"bound {f['bound']:.2f}, rate {f['rate']:+.2f} 1/s, lost {f['lost']}") for k, f in inside.items() if hard(f)}
    broken = [k for k, (ok, _) in w.items() if not ok]
    print(f"T4b bound of entry 10 with the ceiling active: {'HOLDS' if broken else 'FAILS'}: predicted to be broken at least once, broken {len(broken)} of {len(w)} times")
    for k in broken:
        print("    ", *k, w[k][1])


if __name__ == "__main__":
    {"main": judge_main, "half": judge_half, "trust": judge_trust}[sys.argv[1]]()
