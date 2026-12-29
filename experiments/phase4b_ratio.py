"""Phase 4B, stage 3, point 10: does the realizability ratio of entry 09 warn before the oracle falls short?

Usage: python experiments/phase4b_ratio.py expect | fly [processes]
expect: what the model run says (limits active in the scored part of the oracle flight), for the registered prediction.
fly:    the oracle flight of every fault on the tilted circle is flown again with a controller that also computes the ratio.
        Its commands are those of the frozen MPC, bit for bit (asserted against the stored flight).

Definitions, fixed before the first evaluation. Nothing is tuned.
  Ratio, every period: solve the MPC at the current state WITHOUT the correction. No row active: r_H, the ratio test over
  all 420 rows. Otherwise r_PWA, the exact ratio of the current active set (hard-layer rule, entry 09). The request is the
  whole correction window that the MPC is about to get.
  Alarm: ratio below 1 in a period. A flight is "warned" if there is an alarm in its scored part (1.5 s to 1 s before the
  end). Alarms before that come from the start of the correction and are reported separately.
  Falls short: the oracle leaves more than 10 % of the uncorrected RMS error, as in Q5.
  Start of a shortfall: first scored period whose error exceeds 10 % of the uncorrected RMS error.
"""
import multiprocessing as mp
import sys
from unittest import mock

import numpy as np

from phase4b_common import (CONFIG, DT, HEAD, LOST_ERROR, OUT, REPEATS, SCORED, SINGLE, Fault, NominalMPC, as_correction, cached, cost, design_from,
                            dump, flight_from, flown, fly_fault, linear_error, name_of, oracle_for, slug, start_state)
import realiz09
from src.linear_model import planned_parts
from src.nominal_mpc import to_heading_frame

FLIGHT = "tilted_circle"
FAULTS = [f for group in SINGLE.values() for f in group]
BELOW = 1 - 1e-9


class WatchedMPC(NominalMPC):
    """The frozen MPC, with the ratio of each request written down before the command is computed."""

    def __init__(self, design):
        super().__init__(design)
        self.log = []

    def control(self, x, t, plan, correction=None):
        self.log.append(self.ratio(x, t, plan, correction))
        return super().control(x, t, plan, correction)

    def ratio(self, x, t, plan, correction):
        """(ratio, 1 if limits were already active without the correction)."""
        window = plan.flat(self.window_times(t))
        now = [v[0] for v in planned_parts(plan.flat(t), self.design.feedforward)]
        known = planned_parts(window, self.design.feedforward)
        x_pred, psi = self.predict(x, now)
        turned = to_heading_frame(window, psi)
        turned[:, 0, 3] = window[:, 0, 3] - psi                     # yaw stays near zero on these flights
        request = to_heading_frame(correction, psi)
        if not request.any():
            return 1.0, 0
        sol = self.solve(x_pred, self.u_flight, turned, known)
        Uc, Tc = known[1][:self.N].ravel(), known[0][1:, 6:8].ravel()
        V, dU = sol.U.ravel() - Uc, realiz09.DU_DR @ request.ravel()
        if not sum(sol.active.values()):
            return realiz09.ratio_test(V, dU, x_pred, self.u_flight, Uc, Tc)[0], 0
        dF = np.zeros(realiz09.FU_F.shape[1]); dF[realiz09.POS_COLS] = request.ravel()
        bounds = realiz09.h_vec
        with mock.patch.object(realiz09, "h_vec", lambda x0, u_prev: bounds(x0, u_prev, Uc, Tc)):
            return realiz09.pwa_ratio(V, x_pred, self.u_flight, turned.reshape(-1), dF)[0], 1


def watch(fault):
    shift = oracle_for(fault).correction(linear_error(FLIGHT, fault))
    stored = flown("mujoco", FLIGHT, fault, "oracle0", shift)

    def make():
        plan, seconds = flight_from(CONFIG, FLIGHT)
        mpc = WatchedMPC(design_from(CONFIG))
        log = fly_fault(mpc, plan, seconds, fault, start_state(plan), correction=as_correction(shift), stop_position_error=LOST_ERROR)
        assert np.array_equal(log.error[:len(stored["err"])], stored["err"])
        r = np.array(mpc.log)
        return dict(ratio=r[:, 0], limited=r[:, 1], err=log.error, corrected=log.active.sum(axis=1) > 0)

    r = cached(OUT / "ratio" / f"{slug(name_of(fault))}.npz", make)
    return row(fault, r["ratio"] < BELOW, r["err"], cost(flown("mujoco", FLIGHT, fault, "none", None)),
               lowest=float(r["ratio"][SCORED].min()), limited=int(r["limited"][SCORED].sum()), agree=int(((r["ratio"] < BELOW) == r["corrected"])[r["limited"] == 0].sum()),
               compared=int((r["limited"] == 0).sum()))


def row(fault, alarm, err, before, **extra):
    size = 1e3 * np.linalg.norm(err, axis=1)
    left = float(np.sqrt(np.mean(size[SCORED]**2)))
    over = np.flatnonzero(size[SCORED] > 0.1 * before)
    first = np.flatnonzero(alarm[SCORED])
    return dict(fault=name_of(fault), before=before, left=left, short=bool(left > 0.1 * before), warned=bool(len(first)), alarms=int(alarm[SCORED].sum()),
                start_alarms=int(alarm[:SCORED.start].sum()), first_alarm=float(HEAD + first[0] * DT) if len(first) else None,
                first_short=float(HEAD + over[0] * DT) if len(over) else None, **extra)


def expect(fault):
    r = flown("model", FLIGHT, fault, "oracle0", oracle_for(fault).correction(linear_error(FLIGHT, fault)))
    return row(fault, r["any"], r["err"], cost(flown("model", FLIGHT, fault, "none", None)))


def main():
    make = {"expect": expect, "fly": watch}[sys.argv[1]]
    with mp.Pool(int(sys.argv[2]) if len(sys.argv) > 2 else 8, maxtasksperchild=2) as pool:
        rows = []
        for r in pool.imap(make, FAULTS, chunksize=1):
            rows.append(r)
            print({(True, True): "HIT        ", (True, False): "MISS       ", (False, True): "FALSE ALARM", (False, False): "silent     "}[r["short"], r["warned"]], r, flush=True)
    for name, s, w in (("hits", 1, 1), ("misses", 1, 0), ("false alarms", 0, 1), ("rightly silent", 0, 0)):
        print(name, sum(r["short"] == bool(s) and r["warned"] == bool(w) for r in rows), [r["fault"] for r in rows if r["short"] == bool(s) and r["warned"] == bool(w)])
    dump(OUT / f"ratio_{sys.argv[1]}.json", rows)


if __name__ == "__main__":
    main()
