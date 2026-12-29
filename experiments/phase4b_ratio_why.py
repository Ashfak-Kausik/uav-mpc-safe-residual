"""Phase 4B, AFTER the ratio flights: why R5 failed. Reads the stored flights only.

Usage: python experiments/phase4b_ratio_why.py
The forecast took "a limit is active in the corrected flight" for "ratio below 1". The two are the same only while the problem
WITHOUT the correction has no active row. Each alarm is sorted by that, and by whether the corrected problem had a limit at all.
"""
import numpy as np

from phase4b_common import DT, OUT, SCORED, cached, name_of, slug
from phase4b_ratio import BELOW, FAULTS


def main():
    print("scored part, 650 periods | alarms: total = corrected problem limited + corrected problem free (of these, uncorrected problem limited) | whole flight: first alarm, first error above 10 %")
    odd = 0
    for f in FAULTS:
        r = cached(OUT / "ratio" / f"{slug(name_of(f))}.npz", None)
        alarm, base, corrected = r["ratio"] < BELOW, r["limited"] > 0, r["corrected"]
        odd += int((alarm != corrected)[~base].sum())
        free = alarm & ~corrected
        before = 1e3 * np.sqrt(np.mean(np.sum(cached(OUT / "mujoco" / "tilted_circle" / slug(name_of(f)) / "none.npz", None)["err"][SCORED]**2, axis=1)))
        over = np.flatnonzero(1e3 * np.linalg.norm(r["err"], axis=1)[SCORED] > 0.1 * before)
        if alarm[SCORED].any() or alarm.any():
            print(f"{name_of(f):22s} {alarm[SCORED].sum():3d} = {(alarm & corrected)[SCORED].sum():3d} + {free[SCORED].sum():3d} ({(free & base)[SCORED].sum():3d}) | "
                  f"{np.flatnonzero(alarm)[0] * DT:.2f} s, {f'{1.5 + over[0] * DT:.2f} s' if len(over) else 'never'} | "
                  f"base limited in {base[SCORED].sum():3d}, of these without an alarm {(base & ~alarm)[SCORED].sum()}")
    print("periods in which the uncorrected problem was free and alarm != limit in the corrected problem:", odd)


if __name__ == "__main__":
    main()
