"""Phase 4B: predictions Q1 to Q9 (phase4b_predictions.md) against the flights. Written before the flights.

Usage: python experiments/phase4b_judge.py table   the registered numbers, from the model run
       python experiments/phase4b_judge.py         the verdicts
"""
import json
import sys

import numpy as np

from phase4b_common import OUT, ROOT

SIM = dict(figure8=0.019, circle=0.007, tilted_circle=0.25)          # simulator error at 1 ms [mm] (decisions.md, 2026-12-29)
KEYS = ("none", "constant", "oracle", "iterated")
HARD = {("circle", "drag x16"), ("tilted_circle", "mass x1.2"), ("tilted_circle", "mass x1.3"), ("tilted_circle", "drag x8"),
        ("tilted_circle", "drag x16"), ("tilted_circle", "offset 3 mm"), ("tilted_circle", "offset 2 mm diagonal"), ("tilted_circle", "mass x1.1")}
SHORT = 0.10                                                          # "falls short": more than 10 % of the error is left


def load(world):
    rows = json.loads((OUT / f"main_{world}.json").read_text())
    return {(r["flight"], r["fault"]): r for r in rows}


def expected(row, key):
    """The simulator's early thrust (G4) is in the flights and not in the model. The repeats remove it."""
    v = row[key]["plain"]
    return v if key == "iterated" else float(np.hypot(v, SIM[row["flight"]]))


def allowed(point, key, value):
    if key == "iterated":
        return max(0.3, (0.25 if point in HARD else 1.0) * value)
    return max(0.2, (0.2 if point in HARD else 0.1) * value)


def active(m):
    return sum((m.get("active") or {}).values())


def table():
    rows = load("model")
    print("| Flight | Fault | None | Constant | Oracle | Iterated | Largest shift, oracle | Periods with an active limit: none / constant / oracle / iterated |\n|---|---|---|---|---|---|---|---|")
    for (n, f), r in rows.items():
        print(f"| {n} | {f} | " + " | ".join(f"{expected(r, k):.3g}" if expected(r, k) < 100 else f"{expected(r, k):.0f}" for k in KEYS)
              + f" | {r['oracle']['shift']:.0f} | " + " / ".join(str(r[k]["periods"]) for k in KEYS) + " |")


def main():
    model, flown = load("model"), load("mujoco")
    assert model.keys() == flown.keys()
    say = lambda tag, bad, total: print(f"{tag}: {'HOLDS' if not bad else 'FAILS'} ({total - len(bad)} of {total})" + "".join(f"\n     {b}" for b in bad))
    for tag, key in (("Q2 constant", "constant"), ("Q3 oracle", "oracle"), ("Q4 iterated", "iterated")):
        bad = []
        for p, r in flown.items():
            e, v = expected(model[p], key), r[key]["plain"]
            if v is None or abs(v - e) > allowed(p, key, e):
                bad.append(f"{p}: predicted {e:.3f} +- {allowed(p, key, e):.3f}, flown {v if v is None else round(v, 3)}")
        say(tag, bad, len(flown))
    old = {}
    for name in ("circle_fly", "offset_fly"):
        old.update({(k.split("|") if "|" in k else ["tilted_circle", k])[0] + "|" + k.split("|")[-1]: v["plain"] for k, v in
                    json.loads((ROOT / "results/phase4a2" / f"{name}.json").read_text()).items()})
    old.update({f"{r['flight']}|{r['fault']}": r["plain"] for r in json.loads((ROOT / "results/phase4a/flights_1.json").read_text()) if "plain" in r})
    same = [(p, r) for p, r in flown.items() if "|".join(p) in old]
    say("Q1 no correction = Phase 4A", [f"{p}: {r['none']['plain']} against {old['|'.join(p)]}" for p, r in same if abs(r["none"]["plain"] - old["|".join(p)]) > 1e-9], len(same))
    left = lambda r, k="oracle": (r[k]["plain"] or np.inf) / r["none"]["plain"]
    faulty = [p for p in flown if p[1] != "no fault"]
    say("Q5 where the oracle falls short", [f"{p}: left {left(model[p]):.3f} predicted, {left(flown[p]):.3f} flown" for p in faulty
                                             if (left(model[p]) > SHORT) != (left(flown[p]) > SHORT)], len(faulty))
    bad = []
    for p, r in flown.items():
        for k in KEYS[:3]:
            a, b = model[p][k]["periods"], r[k].get("periods", 0)
            if abs(a - b) > max(5, 0.2 * a):
                bad.append(f"{p} {k}: {a} periods predicted, {b} flown")
    say("Q6 periods with an active limit", bad, 3 * len(flown))
    say("Q7 no reported flight is lost", [f"{p} {k}" for p, r in flown.items() for k in KEYS if r[k]["plain"] is None], 4 * len(flown))
    say("Q8 no correction makes a flight worse", [f"{p} {k}: {r['none']['plain']:.4f} -> {r[k]['plain']}" for p, r in flown.items() for k in KEYS[1:]
                                                  if r[k]["plain"] is None or r[k]["plain"] > r["none"]["plain"]], 3 * len(flown))
    better = lambda r: r["constant"]["plain"] <= r["oracle"]["plain"]
    say("Q9 where the constant is as good as the oracle", [f"{p}: constant {flown[p]['constant']['plain']:.3f}, oracle {flown[p]['oracle']['plain']:.3f} (predicted {model[p]['constant']['plain']:.3f}, {model[p]['oracle']['plain']:.3f})"
                                                          for p in faulty if better(model[p]) != better(flown[p])], len(faulty))
    half = [(p, k, m, flown[p][k]) for p in flown for k, m in (flown[p].get("half_step") or {}).items()]
    say("Q10 0.5 ms step", [f"{p} {k}: 1 ms {a['plain']:.3f}, 0.5 ms {m['plain']:.3f}" for p, k, m, a in half if abs(m["plain"] - a["plain"]) > 0.25], len(half))


if __name__ == "__main__":
    table() if sys.argv[1:] == ["table"] else main()
