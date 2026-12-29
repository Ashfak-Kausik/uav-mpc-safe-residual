"""Why F7 failed in part: the registered prediction again, with the thrust turned by the vehicle's actual tilt.

Made AFTER the flights, to explain them. Usage: python experiments/phase4a_residual.py [processes]
"""
import json
import multiprocessing as mp
import sys

from phase3_common import ROOT
from phase4a_grid import UNSTABLE, label, points
from phase4a_predict import interior, predict, rms

FOLDER = ROOT / "results" / "phase4a"


def main():
    load = lambda name: {(r["flight"], r["fault"]): r for r in json.loads((FOLDER / name).read_text())}
    flown, registered = load("flights_1.json"), load("predictions.json")
    grid = [(n, f) for n, f in dict.fromkeys(points()) if f not in UNSTABLE and n != "hover"]
    with mp.Pool(int(sys.argv[1]) if len(sys.argv) > 1 else 4) as pool:
        out = dict(pool.imap_unordered(predict, [(n, f, True, True) for n, f in grid], chunksize=2))
    print("interior RMS / mean z [mm]: flown | registered prediction | with the thrust turned by the actual tilt | RMS off by, before and after")
    worst = [0.0, 0.0]
    for n, f in grid:
        m, p, e = flown[n, label(f)], registered[n, label(f)], interior(out[n, f, True, True]["err"])
        new = rms(e), 1e3 * e[:, 2].mean()
        off = [100 * (v / m["plain"] - 1) for v in (p["plain_sim"], new[0])]
        if m["plain"] > 10:
            worst = [max(w, abs(o)) for w, o in zip(worst, off)]
        print(f"{n:8s} {label(f):42s} {m['plain']:8.3f} {m['mean_z']:+8.2f} | {p['plain_sim']:8.3f} {p['mean_z_sim']:+8.2f} | {new[0]:8.3f} {new[1]:+8.2f} | {off[0]:+6.2f} % {off[1]:+6.2f} %")
    print(f"largest RMS deviation among points above 10 mm: {worst[0]:.2f} % registered, {worst[1]:.2f} % with the term")


if __name__ == "__main__":
    main()
