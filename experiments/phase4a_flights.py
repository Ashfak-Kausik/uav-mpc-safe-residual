"""Phase 4A: fly the entry 07 grid on the frozen nominal MPC in MuJoCo and compare with the registered predictions.

Usage: python experiments/phase4a_flights.py [processes] [h in ms, default 1]
Writes results/phase4a/flights_<h>.json (one row per point) and paths_<h>.npz (error and tilt histories).
"""
import json
import multiprocessing as mp
import sys

import numpy as np

from phase3_common import CONFIG, ROOT, NominalMPC, P, design_from, start_offset, start_state
from phase4a_grid import DT, FLIGHTS, HEAD, LOST_ERROR, LOST_TILT, TAIL, UNSTABLE, label, plan_of, points
from src.faults import Fault, fly_fault
from src.nominal_mpc import KINDS

FLOOR = dict(hover=0.0, line=0.0012, circle=0.019, figure8=0.065)      # mm, no-fault error (decisions.md, 2026-12-29)
GROUPS = {"box+": ("box+",), "box-": ("box-",), "rate": ("rate+", "rate-"), "tilt": ("tilt",), "alt": ("alt",)}


def run(job):
    """One flight, cut at the loss of control. Unstable points start from the 1 mm offset."""
    name, f, h = job
    plan, seconds = plan_of(name, f)
    x0 = start_state(plan, start_offset() if f in UNSTABLE else (0, 0, 0))
    return job, summary(fly_fault(NominalMPC(design_from(CONFIG)), plan, seconds, f, x0, h=h, stop_position_error=LOST_ERROR))


def summary(log):
    """Error, tilt, active limits and rotor room of one flight, up to the loss of control."""
    tilt = log.tilt
    over = np.flatnonzero(tilt > LOST_TILT)
    end = over[0] if len(over) else len(tilt)
    lost = end * DT if len(over) or log.diverged else None
    active = {g: log.active[:end, [KINDS.index(k) for k in kinds]].sum(axis=1) > 0 for g, kinds in GROUPS.items()}
    anything = np.flatnonzero(np.any(list(active.values()), axis=0))
    assert np.all(np.isin(log.status[:end], (1, 2)))
    return dict(err=log.error[:end], tilt=tilt[:end], lost=lost, periods=int(end),
                     first=float(anything[0] * DT) if len(anything) else None,
                     rows={g: int(a.sum()) for g, a in active.items()},
                     room=float(1e3 * (P.f_max - log.command[:end].max())),
                     floor_room=float(1e3 * (log.command[:end].min() - P.f_min)))


def interior(e):
    return e[round(HEAD / DT):len(e) - round(TAIL / DT)]


def rms(e):
    return float(1e3 * np.sqrt(np.mean(np.sum(e**2, axis=1))))


def main():
    processes = int(sys.argv[1]) if len(sys.argv) > 1 else 4
    h_ms = float(sys.argv[2]) if len(sys.argv) > 2 else 1.0
    grid = [(n, Fault()) for n in FLIGHTS] + points()
    jobs = sorted({(n, f, h_ms / 1000) for n, f in grid}, key=lambda j: j[1] not in UNSTABLE)      # long ones first
    with mp.Pool(processes) as pool:
        out = {j[:2]: r for j, r in pool.imap_unordered(run, jobs)}
    table = []
    for n, f in grid:
        r = out[n, f]
        row = dict(flight=n, fault=label(f), unstable=f in UNSTABLE, tilt=float(np.degrees(r["tilt"].max())),
                   worst=float(1e3 * np.linalg.norm(r["err"], axis=1).max()),
                   **{k: r[k] for k in ("lost", "first", "rows", "periods", "room", "floor_room")})
        if f not in UNSTABLE:
            e, base = interior(r["err"]), interior(out[n, Fault()]["err"])
            assert len(e) == len(base)
            row.update(plain=rms(e), paired=rms(e - base), mean_z=float(1e3 * e[:, 2].mean()), floor=FLOOR[n],
                       last=float(1e3 * np.linalg.norm(r["err"][-1])))
        table.append(row)
    folder = ROOT / "results" / "phase4a"
    folder.mkdir(parents=True, exist_ok=True)
    (folder / f"flights_{h_ms:g}.json").write_text(json.dumps(table, indent=1))
    np.savez_compressed(folder / f"paths_{h_ms:g}.npz", **{f"{n}|{label(f)}|{k}": out[n, f][k] for n, f in grid for k in ("err", "tilt")})


if __name__ == "__main__":
    main()
