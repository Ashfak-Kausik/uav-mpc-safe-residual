"""Compare the Phase 4A flights with the registered predictions F1 to F11, using the criteria written there."""
import json
import sys

from phase3_common import ROOT

H = sys.argv[1] if len(sys.argv) > 1 else "1"
folder = ROOT / "results" / "phase4a"
pred = {(r["flight"], r["fault"]): r for r in json.loads((folder / "predictions.json").read_text())}
meas = {(r["flight"], r["fault"]): r for r in json.loads((folder / f"flights_{H}.json").read_text())}
verdict = {f"F{i}": [] for i in range(1, 12)}


def off(a, b, relative, absolute=0.0):
    return abs(a - b) > relative * abs(b) and abs(a - b) > absolute


for key, m in meas.items():
    (n, f), p = key, pred[key]
    combined = "," in f
    active = " ".join(f"{k}:{v}" for k, v in m["rows"].items() if v) or "-"
    bad = lambda k, why: verdict[k].append(f"{n} {f}: {why}")
    if m["unstable"]:
        s = lambda v: "none" if v is None else f"{v:.2f}"
        print(f"{n:8s} {f:44s} first {s(m['first'])} ({s(p['first_sim'])}) lost {s(m['lost'])} ({s(p['lost_sim'])}) s, worst {m['worst']:.0f} ({p['worst_sim']:.0f}) mm, tilt {m['tilt']:.1f} | {active}")
        if combined:
            if m["first"] is None or off(m["first"], p["first_sim"], 0.2, 0.2):
                bad("F10", f"first limit {s(m['first'])}, predicted {s(p['first_sim'])}")
        else:
            if (m["lost"] is None) != (p["lost_sim"] is None):
                bad("F8", f"lost {s(m['lost'])}, predicted {s(p['lost_sim'])}")
            elif m["lost"] is not None and off(m["lost"], p["lost_sim"], 0.2, 0.2):
                bad("F9", f"lost {s(m['lost'])}, predicted {s(p['lost_sim'])}")
        if m["first"] is None:
            bad("F7", "no limit ever reached")
        continue
    print(f"{n:8s} {f:44s} plain {m['plain']:8.3f} ({p['plain_sim']:8.3f}) paired {m['paired']:8.3f} ({p['paired_sim']:8.3f}) z {m['mean_z']:+8.2f} tilt {m['tilt']:5.1f} ({p['tilt']:5.1f}) room {m['room']:5.1f} ({p['room']:5.1f}) | {active}")
    if m["lost"] is not None:
        bad("F7", f"lost at {m['lost']}")
    exempt = (n, f) == ("line", "drag x16")
    if any(m["rows"].values()) != exempt:
        bad("F3", f"active rows {active}")
    if combined:
        if off(m["plain"], p["plain_sim"], 0.03):
            bad("F7", f"RMS {m['plain']:.3f}, predicted {p['plain_sim']:.3f}")
    elif f.startswith("mass"):
        if off(m["plain"], p["plain_sim"], 0.01):
            bad("F1", f"RMS {m['plain']:.3f}, predicted {p['plain_sim']:.3f}")
    elif f.startswith("drag"):
        if m["plain"] > 1e-3 if n == "hover" else off(m["plain"], p["plain_sim"], 0.10 if exempt else 0.03):
            bad("F2", f"RMS {m['plain']:.4f}, predicted {p['plain_sim']:.4f}")
    elif f != "no fault":
        if off(m["paired"], p["paired_sim"], 0.10, 0.05) or (n == "hover" and m["plain"] > 1e-3):
            bad("F5" if f.startswith("delay") else "F4", f"paired {m['paired']:.4f}, predicted {p['paired_sim']:.4f}")
        if "speed" in f:
            other = f.replace(" (speed form)", "")
            same = 0.0 if other == "lag x1" else meas[n, other]["paired"]
            if abs(m["paired"] - same) > 0.05:
                bad("F6", f"paired {m['paired']:.4f}, thrust form {same:.4f}")
stable = {k: m for k, m in meas.items() if not m["unstable"]}
least = min(stable, key=lambda k: stable[k]["room"])
want = min((k for k in stable), key=lambda k: pred[k]["room"])
print(f"smallest ceiling room among stable points: {stable[least]['room']:.2f} mN at {least}; predicted {pred[want]['room']:.2f} at {want}")
if off(stable[least]["room"], pred[want]["room"], 0, 2.0) or not least[1].startswith("mass x1.3"):
    verdict["F11"].append(f"{least}: {stable[least]['room']:.2f} mN")
print()
for k, v in verdict.items():
    print(k, "holds" if not v else "FAILS: " + "; ".join(v))
