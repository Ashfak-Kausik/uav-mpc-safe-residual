"""Phase 4B: the corrections of notebook entry 08 on the plant of Phase 4A. Shared by predictions, flights and tables.

Every flight is written to results/phase4b/<world>/ as soon as it is finished and is never computed twice, so any script
can be stopped at any moment and started again. The world is "model" (the linear prediction with limits and exact force of
phase4a_predict.py, used to register predictions) or "mujoco" (the flights). Both go through exactly the same procedure.

The corrections, all planned before the flight they are used in, none reading the measured state:
  constant   best single shift for the whole flight, from the linear loop with the true fault, then improved REPEATS times
             with the path flown, so that it gets the same help as the iterated oracle
  oracle     entry 08, section 3, from the linear loop with the true fault. Flown once
  iterated   the oracle plus, REPEATS times, the oracle correction for the error left in the path flown
A repeat that does not lower the interior RMS is discarded; the next one starts from the best so far with half the step.
"""
import functools
import json
import os
import pathlib
import re

import numpy as np

from phase3_common import CONFIG, ROOT, NominalMPC, design_from, flight_from, start_state
from phase4a2_model import Effect
from phase4a_flights import interior, rms, summary
from phase4a_grid import COMBINED, DT, HEAD, LOST_ERROR, TAIL, UNSTABLE, label
from phase4a_predict import predict
from src.faults import Fault, fly_fault
from src.oracle import Oracle, Shift

REPEATS = 4
OUT = ROOT / "results" / "phase4b"
FLIGHTS = ("figure8", "circle", "tilted_circle")
q = 1e-3 / 2**0.5
OFFSETS = [(0.0005, 0.0), (0.001, 0.0), (0.002, 0.0), (0.003, 0.0), (q, q), (2 * q, 2 * q)]
SINGLE = {"mass": [Fault(mass=v) for v in (0.8, 0.9, 1.1, 1.2, 1.3)], "drag": [Fault(drag=v) for v in (1, 2, 4, 8, 16)],
          "lag": [Fault(lag=v) for v in (0.3, 0.5, 0.7, 1.3, 1.5, 2.0)], "delay": [Fault(delay=v / 1000) for v in (5, 10, 15, 20)],
          "offset": [Fault(offset=o) for o in OFFSETS]}
STABLE_COMBINED = [f for f in COMBINED if f not in UNSTABLE]
REPRESENTATIVE = {"mass": Fault(mass=1.2), "drag": Fault(drag=4), "lag": Fault(lag=1.5), "delay": Fault(delay=0.02),
                  "offset": Fault(offset=(0.001, 0.0))}
SCORED = slice(round(HEAD / DT), -round(TAIL / DT))


def name_of(f):
    """label of phase4a_grid, with the offset."""
    o = f.offset
    where = f"offset {1e3 * np.hypot(*o):g} mm" + (" diagonal" if o[1] else "") if any(o) else ""
    return where if where and label(f) == "no fault" else label(f) + (", " + where if where else "")


def points():
    """(flight, fault): every single fault on the three flights, the stable combinations on the figure-8."""
    singles = [f for group in SINGLE.values() for f in group]
    assert not any(f in UNSTABLE for f in singles) and len(STABLE_COMBINED) == 32
    return [(n, f) for n in FLIGHTS for f in [Fault()] + singles] + [("figure8", f) for f in STABLE_COMBINED]


def slug(text):
    return re.sub(r"[^A-Za-z0-9.+-]+", "_", text)


def cached(path, make):
    """The arrays stored at path, or make() stored there first. The file appears only when it is complete."""
    path = pathlib.Path(path)
    if not path.exists():
        path.parent.mkdir(parents=True, exist_ok=True)
        part = path.with_name(path.name + f".{os.getpid()}.part")
        with open(part, "wb") as file:
            np.savez_compressed(file, **make())
            file.flush()
            os.fsync(file.fileno())
        os.replace(part, path)
    with np.load(path) as z:
        return {k: z[k] for k in z.files}


def as_correction(shift):
    """What the MPC is given: None, a constant (4,), or the samples (n, 4) as a function of time."""
    return None if shift is None or np.ndim(shift) == 1 else Shift(shift)


def fly_once(world, flight, fault, shift, h=0.001):
    """Summary of one flight, or of its forecast."""
    correction = shift if shift is not None and np.ndim(shift) == 1 else as_correction(shift)
    if world == "model":
        assert h == 0.001
        effect = Effect(offset=fault.offset) if any(fault.offset) else None
        plain = Fault(fault.mass, fault.drag, fault.lag, fault.delay, fault.lag_form)
        r = predict((flight, plain, True, "force", False, effect, correction))[1]
        r["tilt"] = np.radians(r["tilt"])
        r["any"] = r["any_active"]
    else:
        plan, seconds = flight_from(CONFIG, flight)
        log = fly_fault(NominalMPC(design_from(CONFIG)), plan, seconds, fault, start_state(plan), h=h, correction=correction,
                        stop_position_error=LOST_ERROR)
        r = summary(log)
        r["any"] = log.active[:r["periods"]].sum(axis=1) > 0
    num = lambda v: np.nan if v is None else float(v)
    return dict(err=r["err"], any=r["any"], tilt=np.degrees(np.max(r["tilt"])), lost=num(r["lost"]), first=num(r["first"]), room=r["room"],
                rows=np.array([r["rows"][k] for k in ("box+", "box-", "rate", "tilt", "alt")]),
                shift=np.zeros(4) if shift is None else np.asarray(shift))


def flown(world, flight, fault, what, shift, h=0.001):
    """fly_once, kept on disk under the name `what`."""
    step = "" if h == 0.001 else f"_h{1e3 * h:g}"
    path = OUT / world / flight / slug(name_of(fault)) / f"{what}{step}.npz"
    r = cached(path, lambda: fly_once(world, flight, fault, shift, h))
    assert np.array_equal(r["shift"], np.zeros(4) if shift is None else shift), f"{path} belongs to another correction"
    return r


def cost(r):
    """Interior RMS [mm]; infinite if control was lost."""
    return np.inf if np.isfinite(r["lost"]) else rms(interior(r["err"]))


@functools.lru_cache(maxsize=2)
def oracle_for(fault, n=900):
    return Oracle(fault, n)


def linear_error(flight, fault):
    """(n, 3) error without correction in the linear loop with the fault."""
    plan, seconds = flight_from(CONFIG, flight)
    return oracle_for(fault).loop.fly(plan, round(seconds / DT))


def improve(world, flight, fault, what, first, step_for):
    """REPEATS corrections from the path flown. Returns (name of the best flight, its summary, history of (cost, kept))."""
    best, name = flown(world, flight, fault, f"{what}0", first), f"{what}0"
    history, size = [(cost(best), True)], 1.0
    for i in range(1, REPEATS + 1):
        if not np.isfinite(best["lost"]):
            shift = best["shift"] + size * step_for(best["err"])
        else:                                                     # nothing to learn from a lost flight: half the correction
            shift = best["shift"] / 2
        r = flown(world, flight, fault, f"{what}{i}", shift)
        kept = cost(r) < cost(best)
        history.append((cost(r), bool(kept)))
        if kept:
            best, name, size = r, f"{what}{i}", 1.0
        else:
            size /= 2
    return name, best, history


def numbers(r, base):
    """What the tables need. base: error of the no-fault flight without correction, for the paired error."""
    if np.isfinite(r["lost"]):
        return dict(lost=float(r["lost"]), plain=None, paired=None)
    e = interior(r["err"])
    return dict(lost=None, plain=rms(e), paired=rms(e - interior(base)), mean=(1e3 * e.mean(axis=0)).tolist(),
                worst=float(1e3 * np.linalg.norm(r["err"], axis=1).max()), shift=float(1e3 * np.linalg.norm(np.atleast_2d(r["shift"])[:, :3], axis=1).max()),
                tilt=float(r["tilt"]), room=float(r["room"]), first=None if np.isnan(r["first"]) else float(r["first"]),
                active={k: int(v) for k, v in zip(("box+", "box-", "rate", "tilt", "alt"), r["rows"]) if v}, periods=int(r["any"].sum()))


def point(job):
    """All corrections of one (world, flight, fault). Returns the row of the main table."""
    world, flight, fault = job
    base = flown(world, flight, Fault(), "none", None)["err"]
    none = flown(world, flight, fault, "none", None)
    planned = linear_error(flight, fault)
    o = oracle_for(fault)
    c = improve(world, flight, fault, "constant", o.constant(planned, SCORED), lambda e: o.constant(e, SCORED))
    it = improve(world, flight, fault, "oracle", o.correction(planned), o.correction)
    row = dict(flight=flight, fault=name_of(fault), linear=rms(interior(planned)), none=numbers(none, base))
    for key, r in (("constant_planned", flown(world, flight, fault, "constant0", o.constant(planned, SCORED))), ("constant", c[1]),
                   ("oracle", flown(world, flight, fault, "oracle0", o.correction(planned))), ("iterated", it[1])):
        row[key] = numbers(r, base)
    row["best"] = dict(constant=c[0], iterated=it[0])
    row["history"] = dict(constant=c[2], iterated=it[2])
    return row


def dump(path, table):
    path.parent.mkdir(parents=True, exist_ok=True)
    part = path.with_suffix(".part")
    part.write_text(json.dumps(table, indent=1))
    os.replace(part, path)
