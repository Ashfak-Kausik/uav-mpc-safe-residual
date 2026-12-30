"""Phase 4C, stage 2, point 6: the replay test. Resumable.

Usage: python experiments/phase4c_replay.py model|mujoco [processes]
Taken: every case of stage 2 that is harmful (phase4c_judge.harmful), judged in the same world. Its correction is recorded and flown as a fixed plan.

  same     same fault, same start, the test as it was asked for. The plant and the controller have no randomness, so this
           flight MUST be the recorded one, bit for bit, whatever the cause of the harm. It proves the recording, nothing more.
  twin     the same recorded correction from the other start, 1 mm away. The live loop makes the difference between
           the two starts grow. If the frozen correction lets it die out, the growth came from the feedback loop.
  no twin  the correction recorded in the flight WITHOUT the 1 mm start offset (hover only, where that flight never moves),
           flown WITH the offset. Same fault, same start as the harmful flight, the same map, but it cannot react to the offset.

Compared at one moment: when the live distance first reaches 0.3 acceptable deviations (3 cm), or at the end of the record. Later the
recorded shifts are so large that they hit the limits themselves, and then even a stable loop does not bring two flights together.

Flights that lost control: the record ends at the loss. The replays are compared up to the last recorded period only; what
they do after it says nothing (the record has no more values, the shift is then zero) and is not used.
"""
import json
import sys

import numpy as np

from phase4c_common import FAULTS, OUT, Replay, cached, dump, flown, fly_once, growth, name_of, run_rows, shift_for, slug
from phase4c_judge import harmful, load


def left(a, b, c, d, n, size=0.3):
    """(time, distance between a and b, distance between c and d), scaled, when the first distance first reaches `size`, or at the end."""
    k = min(n, *(len(v["dev"]) for v in (a, b, c, d)))
    live, frozen = (np.linalg.norm(p["dev"][:k] - q["dev"][:k], axis=1) for p, q in ((a, b), (c, d)))
    over = np.flatnonzero(live >= size)
    i = over[0] if len(over) else k - 1
    return float(i * 0.01), float(live[i]), float(frozen[i])


def replay(job):
    world, r = job
    flight, name, which, gain = r["flight"], r["fault"], r["which"], r["gain"]
    fault = FAULTS[name]
    live = {off: flown(world, flight, fault, which, gain, off) for off in (False, True)}
    start = flight == "hover"                                    # the start of the flight that is reported
    shift, folder = shift_for(which, flight, fault), OUT / world / "replay" / flight / slug(name)

    def fly(record, off, what):
        make = lambda: fly_once(world, flight, fault, Replay(shift, live[record]["part"]), off)
        return cached(folder / f"{which}_g{gain:.9g}_{what}.npz", make)

    n = len(live[start]["err"])
    same, twin = fly(start, start, "same"), fly(start, not start, "twin")
    out = dict(flight=flight, fault=name, which=which, gain=gain, multiple=r["multiple"], live=r["rate"], linear=r["linear"], lost=r["lost"], periods=n,
               same=bool(np.array_equal(same["dev"][:n], live[start]["dev"])),
               difference=float(np.abs(same["dev"][:n] - live[start]["dev"]).max()))
    cut = lambda v: {"dev": v["dev"][:n]}
    out["replay"], out["windows"] = growth(cut(same), cut(twin))
    out["at"], out["left_live"], out["left_twin"] = left(live[False], live[True], same, twin, n)
    if flight == "hover":
        rest = fly(False, True, "notwin")
        still = {"dev": np.zeros_like(rest["dev"])}               # here the distance is that from the plan itself
        _, out["left_reported"], out["left_notwin"] = left(live[True], {"dev": np.zeros_like(live[True]["dev"])}, rest, still, n)
    return out


def main():
    world, processes = sys.argv[1], int(sys.argv[2]) if len(sys.argv) > 2 else 8
    table = load("main", world)
    dump(OUT / f"replay_{world}.json", run_rows(replay, [(world, r) for r in table if harmful(r, table)], processes, "replays"))


if __name__ == "__main__":
    main()
