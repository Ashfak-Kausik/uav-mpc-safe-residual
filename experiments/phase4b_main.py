"""Phase 4B, stage 2: no correction, constant, oracle and iterated oracle for every stable training fault.

Usage: python experiments/phase4b_main.py model | mujoco [processes]
model:  the forecast that the registered predictions quote (phase4b_predictions.md). mujoco: the flights at 1 ms, and at
0.5 ms every plain error below 1 mm on the tilted circle (decision of 2026-12-29).
Can be stopped and started again at any time: finished flights are read from results/phase4b/.
"""
import json
import multiprocessing as mp
import sys

from phase4b_common import OUT, Fault, cached, cost, dump, flown, name_of, numbers, point, points


def fine(job):
    """The same corrections at a 0.5 ms plant step, for plain errors below 1 mm on the tilted circle."""
    flight, fault, row = job
    files = dict(none="none", constant=row["best"]["constant"], oracle="oracle0", iterated=row["best"]["iterated"])
    base = flown("mujoco", flight, Fault(), "none", None, h=0.0005)["err"]
    out = {}
    for key, what in files.items():
        if row[key]["plain"] is not None and row[key]["plain"] < 1:
            shift = flown_shift(flight, fault, what)
            out[key] = numbers(flown("mujoco", flight, fault, what, shift, h=0.0005), base)
    return row["fault"], out


def flown_shift(flight, fault, what):
    from phase4b_common import slug
    r = cached(OUT / "mujoco" / flight / slug(name_of(fault)) / f"{what}.npz", None)
    return None if what == "none" else r["shift"]


def show(row):
    cell = lambda m: f"LOST {m['lost']:.1f} s" if m["plain"] is None else f"{m['plain']:8.3f}" + ("*" if m["active"] else " ")
    print(f"{row['flight']:14s}{row['fault']:46s} linear {row['linear']:8.3f} | none {cell(row['none'])} constant {cell(row['constant'])} oracle {cell(row['oracle'])} "
          f"iterated {cell(row['iterated'])} | shift {row['oracle']['shift'] or 0:7.1f} {row['iterated']['shift'] or 0:7.1f} mm | {row['oracle'].get('active') or '-'}", flush=True)


def main():
    world, processes = sys.argv[1], int(sys.argv[2]) if len(sys.argv) > 2 else 8
    jobs = [(world, n, f) for n, f in points()]
    with mp.Pool(processes, maxtasksperchild=4) as pool:
        for flight in dict.fromkeys(j[1] for j in jobs):                     # the shared no-fault flights first
            pool.apply(flown, (world, flight, Fault(), "none", None))
        if world == "mujoco":
            pool.apply(flown, (world, "tilted_circle", Fault(), "none", None, 0.0005))
        rows = []
        for row in pool.imap(point, jobs, chunksize=1):
            rows.append(row)
            show(row)
        if world == "mujoco":
            chosen = {(r["flight"], r["fault"]): r for r in rows}
            low = [(n, f, chosen[n, name_of(f)]) for _, n, f in jobs if n == "tilted_circle"]
            for fault, out in pool.imap(fine, low, chunksize=1):
                chosen["tilted_circle", fault]["half_step"] = out
    dump(OUT / f"main_{world}.json", rows)
    print(f"{len(rows)} points written")


if __name__ == "__main__":
    main()
