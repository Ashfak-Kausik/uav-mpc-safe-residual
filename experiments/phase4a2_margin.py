"""Phase 4A-2: does the delay limit computed at hover (23.02 ms) hold in flight?

Usage: python experiments/phase4a2_margin.py predict | fly | why
Two flights of the same plan and fault, one of them started 1 mm off. The difference between them is a disturbance on
the flown path: if it dies out the loop is stable there, if it grows it is not. The rate is the slope of ln(RMS tilt
difference) over windows that repeat with the plan (one period; half of one for the symmetric figure-8). Windows count
after the 2 s fade-in, while the difference is between 1e-10 and 0.05 rad and both flights still fly. "hover" is the rate of
the linear loop at hover for the same simulator step, whose limit is 23.53 ms at 1 ms and 23.29 ms at 0.5 ms (23.02 ms in
continuous time).
predict: the same pair in the linear prediction with limits and exact force (phase4a_predict.py), no MuJoCo.
why: made AFTER the flights, for M3 and M4: how much the rate and the loss change when the delay changes by 1 ms or the start
by 1 mm, in the prediction and in MuJoCo, and up to which tilt the two agree.
"""
import json
import multiprocessing as mp
import sys

import numpy as np

import phase4a_grid
from phase3_common import CONFIG, ROOT, NominalMPC, design_from, flight_from, start_offset, start_state
from phase4a_grid import DT, label
from phase4a_predict import predict
from src.faults import Fault, fly_fault
from src import params as P
from src.loop_analysis import growth_rate
from src.nominal_mpc import heading_split

SECONDS, SKIP = 20.0, 2.0
PERIOD = {"figure8": 1.5, "tilted_circle": 2.0}
CASES = [("figure8", 1.0), ("tilted_circle", 1.0), ("tilted_circle", 1.1), ("tilted_circle", 1.2)]
DELAYS = (18, 20, 22, 23, 24, 26)
OUT = ROOT / "results" / "phase4a2"


def fly(job):
    how, name, mass, delay, offset, h = job
    plan = flight_from(CONFIG, name)[0]
    f = Fault(mass=mass, delay=delay / 1000)
    if how == "predict":
        phase4a_grid.PROPOSED[name] = (plan, SECONDS)
        r = predict((name, f, True, "force", offset))[1]
        return job, r["lean"], r["any_active"]
    log = fly_fault(NominalMPC(design_from(CONFIG)), plan, SECONDS, f, start_state(plan, start_offset() if offset else (0, 0, 0)),
                    h=h, stop_position_error=1.0)
    lean = np.array([heading_split(q)[1][:2] for q in log.state[:, 6:10]])
    over = np.flatnonzero(np.linalg.norm(lean, axis=1) > np.radians(60))
    end = over[0] if len(over) else len(lean)
    return job, lean[:end], log.active[:end].sum(axis=1) > 0


def rate(a, b, period):
    """(slope [1/s], windows used, RMS tilt difference per window)."""
    n, w = min(len(a), len(b)), round(period / DT)
    d = np.linalg.norm(a[:n] - b[:n], axis=1)[round(SKIP / DT):]
    r = np.sqrt((d[:len(d) // w * w].reshape(-1, w)**2).mean(axis=1))
    bad = np.flatnonzero((r < 1e-10) | (r > 0.05))
    r = r[:bad[0]] if len(bad) else r
    return (float(np.polyfit(period * np.arange(len(r)), np.log(r), 1)[0]) if len(r) >= 2 else None), len(r), r.tolist()


def why():
    cases = [("tilted_circle", 1.2, D) for D in (19, 20, 21)] + [("tilted_circle", 1.1, D) for D in (25, 26, 27)]
    kinds = [("predict", 0.001), ("fly", 0.001), ("fly", 0.0005)]
    jobs = [(how, n, m, D, o, h) for n, m, D in cases for how, h in kinds for o in (False, True)]
    with mp.Pool(5) as pool:
        out = {j: lean for j, lean, _ in pool.imap_unordered(fly, jobs)}
    for n, m, D in cases:
        for how, h in kinds:
            a, b = out[how, n, m, D, False, h], out[how, n, m, D, True, h]
            s = rate(a, b, PERIOD[n])[0]
            end = lambda v: f"lost {len(v) * DT:.2f} s" if len(v) < round(SECONDS / DT) else "not lost"
            print(f"mass x{m} delay {D} ms, {how:7s} h {h * 1e3:g} ms: rate {'none' if s is None else f'{s:+.2f}'} 1/s | plain start {end(a)}, 1 mm off {end(b)}")
        p, f = out["predict", n, m, D, False, 0.001], out["fly", n, m, D, False, 0.001]
        k = min(len(p), len(f))
        gap = np.degrees(np.linalg.norm(p[:k] - f[:k], axis=1))
        apart = np.flatnonzero(gap > 5)
        print(f"      prediction and flight are 5 deg apart " + (f"from {apart[0] * DT:.2f} s" if len(apart) else "never"))


def main():
    how = sys.argv[1]
    if how == "why":
        return why()
    steps = (0.001,) if how == "predict" else (0.001, 0.0005)
    jobs = [(how, n, m, D, o, h) for n, m in CASES for D in DELAYS for o in (False, True) for h in steps]
    with mp.Pool(5) as pool:
        out = {j: (lean, act) for j, lean, act in pool.imap_unordered(fly, jobs)}
    table = []
    for n, m in CASES:
        for D in DELAYS:
            for h in steps:
                (a, act), (b, act_b) = out[how, n, m, D, False, h], out[how, n, m, D, True, h]
                s, used, r = rate(a, b, PERIOD[n])
                end = round((SKIP + used * PERIOD[n]) / DT)
                active = int(act[round(SKIP / DT):end].sum())
                table.append(dict(flight=n, mass=m, delay=D, h=h, rate=s, windows=used, history=r, active=active, of=end - round(SKIP / DT),
                                  seconds=[len(a) * DT, len(b) * DT], hover=float(growth_rate(NominalMPC(design_from(CONFIG)), D / 1000, mass=m * P.m, sim_h=h))))
                print(f"{n:14s} mass x{m} delay {D} ms h {h * 1e3:g}: rate {'  none' if s is None else f'{s:+6.2f}'} 1/s over {used} windows (hover {table[-1]['hover']:+.2f}) | "
                      f"limits active {active} of {table[-1]['of']} | flown {len(a) * DT:.1f} / {len(b) * DT:.1f} s | {' '.join(f'{v:.0e}' for v in r)}")
    OUT.mkdir(parents=True, exist_ok=True)
    (OUT / f"margin_{how}.json").write_text(json.dumps(table, indent=1))


if __name__ == "__main__":
    main()
