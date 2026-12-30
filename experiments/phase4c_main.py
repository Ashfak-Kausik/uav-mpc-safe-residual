"""Phase 4C, stage 2: every channel, sign and fault at multiples of its predicted limit. Resumable.

Usage: python experiments/phase4c_main.py model|mujoco [processes] [half]
model: the forecast behind the registered predictions, no MuJoCo. half: only the multiples 0.9 and 1.1, at the 0.5 ms plant step.
The limit is that of the linear loop at hover with the simulator's own 1 ms steps, because that is the plant that is flown.
"""
import sys

from phase4c_common import FAULTS, FLIGHTS, MAPS, MULTIPLES, OUT, dump, limit, linear_rate, oracle_shift, row, run_rows


def case(job):
    world, flight, name, which, multiple, h = job
    gain = multiple * limit(which, FAULTS[name])
    return row(world, flight, name, which, gain, h=h, multiple=multiple, linear=linear_rate(which, FAULTS[name], gain, h))


def prepare(job):
    oracle_shift(*job)


def main():
    world, processes, half = sys.argv[1], int(sys.argv[2]) if len(sys.argv) > 2 else 8, "half" in sys.argv
    run_rows(prepare, [(n, f) for n in FLIGHTS for f in FAULTS.values()], min(processes, 7), "oracles")
    h, multiples = (0.0005, (0.9, 1.1)) if half else (0.001, MULTIPLES)
    zero = [(world, n, f, w, 0, h) for n in FLIGHTS for f in FAULTS for w in ("position+", "estimator")] if 0 in multiples else []
    run_rows(case, zero, processes, "zero gain")                          # first, so that no two workers fly the same one
    jobs = [(world, n, f, w, m, h) for n in FLIGHTS for f in FAULTS for w in MAPS for m in multiples]
    dump(OUT / f"main_{world}{'_half' if half else ''}.json", run_rows(case, jobs, processes, "cases"))


if __name__ == "__main__":
    main()
