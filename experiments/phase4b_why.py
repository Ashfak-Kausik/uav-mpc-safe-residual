"""Phase 4B, AFTER the flights of stage 2: why Q2 and Q3 failed at three points, and where the large shifts and limits lie.

Usage: python experiments/phase4b_why.py
The registered numbers added the simulator's early thrust (G4) as an independent error, root of the sum of squares. It is not
independent: it is a fixed path, the same in every flight, which acts like a delay of -0.5 ms. Here it is added as that path,
taken from the two no-fault flights alone, and nothing is fitted.
"""
import numpy as np

from phase4b_common import DT, FLIGHTS, OUT, SCORED, Fault, cached, interior, name_of, points, rms, slug
from phase4b_judge import SIM, allowed, expected, load


def stored(world, flight, name, what):
    return cached(OUT / world / flight / slug(name) / f"{what}.npz", None)


def main():
    model, flown = load("model"), load("mujoco")
    early = {n: stored("mujoco", n, "no fault", "none")["err"] - stored("model", n, "no fault", "none")["err"] for n in FLIGHTS}
    print("simulator path error, interior RMS:", {n: round(rms(interior(e)), 4) for n, e in early.items()})
    for key, what in (("constant", None), ("oracle", "oracle0")):
        before, after, bad = [], [], []
        for (n, f), r in flown.items():
            path = stored("model", n, f, what or model[n, f]["best"][key])["err"]
            if len(path) != len(early[n]):
                continue
            signed, v = rms(interior(path + early[n])), r[key]["plain"]
            registered = expected(model[n, f], key)
            before.append(abs(registered - v)); after.append(abs(signed - v))
            failed = abs(registered - v) > allowed((n, f), key, registered)
            if failed or abs(signed - v) > allowed((n, f), key, signed):
                print(f"{key:9s} {n:14s} {f:14s} flown {v:.3f} | registered {registered:.3f} | with the sign {signed:.3f} {'(was a failure)' if failed else '(NEW failure)'}")
        print(f"{key}: median distance to the flights {np.median(before):.4f} mm as registered, {np.median(after):.4f} mm with the sign; tilted circle, lag and delay only: "
              + " -> ".join(f"{np.max([d for d, p in zip(x, flown) if p[0] == 'tilted_circle' and p[1].split()[0] in ('lag', 'delay')]):.3f}" for x in (before, after)) + " mm at most")
    print("\nwhere the oracle's largest shift and its active limits lie (start: before 1.5 s, scored, end: after 8 s)")
    at_end, total = 0, 0
    for n, f in dict.fromkeys((n, name_of(f)) for n, f in points()):
        r = stored("mujoco", n, f, "oracle0")
        size = 1e3 * np.linalg.norm(r["shift"][:, :3], axis=1)
        total += 1; at_end += size.argmax() * DT > 8
        if n != "circle" and f.split(",")[0] in ("mass x1.2", "drag x4", "drag x16", "offset 1 mm", "lag x2", "delay 20 ms", "offset 3 mm") and "," not in f:
            a = r["any"]
            print(f"{n:14s} {f:14s} largest {size.max():6.0f} mm at {size.argmax() * DT:.2f} s | start {size[:SCORED.start].max():5.0f}, scored {size[SCORED].max():5.0f}, end {size[SCORED.stop:].max():5.0f} mm | "
                  f"limits: start {a[:SCORED.start].sum():3d}, scored {a[SCORED].sum():3d}, end {a[SCORED.stop:].sum():3d} periods")
    print(f"largest shift after 8 s in {at_end} of {total} flights")


if __name__ == "__main__":
    main()
