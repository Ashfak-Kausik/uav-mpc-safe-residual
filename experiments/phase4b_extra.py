"""Phase 4B, stage 3: trust, wrong corrections and short preview, on the figure-8 and the tilted circle.

Usage: python experiments/phase4b_extra.py model | mujoco [processes]
One representative severity per fault (phase4b_common.REPRESENTATIVE). Always the oracle of the linear loop, scaled:
  trust     0, 0.25, 0.5, 0.75, 1, 1.25 times the oracle, on its own fault
  wrong     1.5, 2 and -1 times (0.5 is already there), on its own fault
  healthy   the full oracle of each fault, on a drone without a fault
  preview   only errors up to L samples after the corrected one are used, weights dropped and not optimised again:
            L = 50 is entry 08's "0.5 s". The MPC first reads a sample 21 periods before its time, so 0.5 s of future at THAT
            moment is L = 29. The error at a moment itself depends on the plan 21 periods ahead: without any plan beyond the
            0.5 s, L = 8.
Finished flights are read from results/phase4b/.
"""
import multiprocessing as mp
import sys

from phase4b_common import OUT, REPRESENTATIVE, Fault, dump, flown, linear_error, name_of, numbers, oracle_for

FLIGHTS = ("figure8", "tilted_circle")
SCALES = (0.0, 0.25, 0.5, 0.75, 1.0, 1.25, 1.5, 2.0, -1.0)
PREVIEWS = (50, 29, 8)


def group(job):
    world, flight, family = job
    fault = REPRESENTATIVE[family]
    base = flown(world, flight, Fault(), "none", None)["err"]
    o, planned = oracle_for(fault), linear_error(flight, fault)
    full = o.correction(planned)
    one = lambda f, what, shift: numbers(flown(world, flight, f, what, shift), base)
    row = dict(flight=flight, family=family, fault=name_of(fault), scale={}, preview={})
    for a in SCALES:
        what, shift = ("none", None) if a == 0 else ("oracle0", full) if a == 1 else (f"scale{a:g}", a * full)
        row["scale"][f"{a:g}"] = one(fault, what, shift)
    row["healthy"] = one(Fault(), f"healthy_{family}", full)
    for L in PREVIEWS:
        row["preview"][str(L)] = one(fault, f"preview{L}", o.correction(planned, preview=L))
    row["preview"]["all"] = row["scale"]["1"]
    return row


def cell(m):
    return f"LOST {m['lost']:.1f}s" if m["plain"] is None else f"{m['plain']:.3f}" + "*" * bool(m["active"])


def main():
    world, processes = sys.argv[1], int(sys.argv[2]) if len(sys.argv) > 2 else 8
    with mp.Pool(processes, maxtasksperchild=1) as pool:
        for flight in FLIGHTS:
            pool.apply(flown, (world, flight, Fault(), "none", None))
        rows = []
        for row in pool.imap(group, [(world, n, f) for n in FLIGHTS for f in REPRESENTATIVE], chunksize=1):
            rows.append(row)
            print(f"{row['flight']:14s}{row['fault']:14s} scale", " ".join(f"{a}: {cell(m)}" for a, m in row["scale"].items()),
                  "| healthy", cell(row["healthy"]), "| preview", " ".join(f"{a}: {cell(m)}" for a, m in row["preview"].items()), flush=True)
    dump(OUT / f"extra_{world}.json", rows)


if __name__ == "__main__":
    main()
