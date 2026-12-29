"""Why the term that explains F7 makes drag x16 worse. Made AFTER the flights. Usage: python experiments/phase4a_drag16.py

Three versions of the linear prediction, each with one more part of the force made exact (see phase4a_predict.predict).
"""
import json
import multiprocessing as mp

from phase3_common import ROOT
from phase4a_grid import label
from phase4a_predict import interior, predict, rms
from src.faults import Fault

FAULTS = [Fault(drag=4), Fault(drag=8), Fault(drag=16), Fault(mass=1.2, drag=4)]
FLIGHTS = ("line", "circle", "figure8")


def main():
    folder = ROOT / "results" / "phase4a"
    flown = {(r["flight"], r["fault"]): r for r in json.loads((folder / "flights_1.json").read_text())}
    modes = ((), (True,), ("thrust",), ("force",))
    jobs = [(n, f, True, *m) for f in FAULTS for n in FLIGHTS for m in modes if f.mass == 1 or n == "figure8"]
    with mp.Pool(2) as pool:
        out = dict(pool.imap_unordered(predict, jobs))
    print("interior RMS [mm] flown | registered, tilt term, + actual thrust, + actual drag | deviation from the flight")
    for f in FAULTS:
        for n in FLIGHTS:
            if (n, f, True) in out:
                m = flown[n, label(f)]["plain"]
                v = [rms(interior(out[(n, f, True, *k)]["err"])) for k in modes]
                print(f"{n:8s} {label(f):22s} {m:8.3f} | " + " ".join(f"{x:8.3f}" for x in v) + " | " + " ".join(f"{100 * (x / m - 1):+6.2f} %" for x in v))


if __name__ == "__main__":
    main()
