"""Phase 4C, stage 3: how much trust is safe? Resumable.

Usage: python experiments/phase4c_trust.py model|mujoco [processes]
Trust multiplies the whole correction: the oracle and the part that reads the state.

  cases   the maps at 1.5 times their limit (stage 2) for every fault, at trust 0.25, 0.5 and 0.75. Trust 0 and 1 are flown too.
  fixed   one FIXED map per channel and sign: 0.75 times the limit without a fault, so on a healthy drone it is stable at full trust. It meets
          growing delay and lag at trust 0, 0.25, 0.5, 0.75, 1, and at 0.9 and 1.1 times the predicted safe trust where that is below 1.
          The safe trust found in flight is where the growth rate crosses zero between those last two.
"""
import sys

from phase4c_common import FAULTS, MAPS, OUT, Fault, bound, dump, limit, linear_rate, name_of, oracle_shift, row, run_rows
from phase4c_main import prepare

TRUSTS = (0, 0.25, 0.5, 0.75, 1)
FIXED = 0.75
SWEEP = [Fault()] + [Fault(delay=d / 1000) for d in (5, 10, 15, 20)] + [Fault(lag=v) for v in (0.5, 0.7, 1.3, 1.5, 2.0)]
SWEEP_MAPS = [w for w in MAPS if w != "estimator"]                       # its limit without a fault is 27: no realistic fixed gain
WHERE = ("figure8", "tilted_circle")


def case(job):
    world, kind, flight, fault, which, gain, trust = job
    return row(world, flight, fault, which, gain, trust, kind=kind, linear=linear_rate(which, fault, gain * trust), safe=limit(which, fault) / gain,
               bound=bound(which, fault) / gain)


def fixed_gain(which):
    return FIXED * limit(which, Fault())


def jobs(world):
    out = [(world, "cases", n, f, w, 1.5 * limit(w, f), a) for n in WHERE for f in FAULTS.values() for w in MAPS for a in TRUSTS]
    for n in ("hover",) + WHERE:
        for f in SWEEP:
            for w in SWEEP_MAPS:
                g = fixed_gain(w)
                safe = limit(w, f) / g
                near = [m * safe for m in (0.9, 1.1)] if safe < 1 else []
                out += [(world, "fixed", n, f, w, g, a) for a in (*TRUSTS, *near)]
    return out


def main():
    world, processes = sys.argv[1], int(sys.argv[2]) if len(sys.argv) > 2 else 8
    run_rows(prepare, [(n, f) for n in ("hover",) + WHERE for f in SWEEP], min(processes, 7), "oracles")
    dump(OUT / f"trust_{world}.json", run_rows(case, jobs(world), processes, "trust"))


if __name__ == "__main__":
    main()
