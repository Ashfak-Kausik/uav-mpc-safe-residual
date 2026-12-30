"""Phase 4A predictions from the linear analysis, made before the fault flights. Usage: python experiments/phase4a_predict.py

The method is that of notebook/checks/exactff08.predict_flight, extended to the faults of entry 07. The closed loop is
linearised about the EXACT motion that the FAULTY vehicle would need to fly the plan:
  mass   the thrust is m' |a + g e3|;
  drag   the rotors must also push against the drag, so body z points along m'(a + g e3) + d v, and the thrust carries
         the extra vertical-coefficient part (d_z - d) (b3 . v). The rotor-speed factor of d is taken at the planned thrust;
  lag    the command must lead the thrust by the TRUE time constant (speed form: plus its second-order term);
  delay  the command arrives late.
The controller knows none of this. At every period its unconstrained plan is compared with all its limits. If a row is
exceeded, the constrained QP of entry 09 is solved instead, so the limits hold in the prediction too and the periods with
active rows are counted by type. The body stays linear: at large tilt the prediction is only indicative.
"""
import json
import multiprocessing as mp
import sys

import numpy as np

from phase3_common import ROOT, P, start_offset
from phase4a_grid import DT, HEAD, LOST_ERROR, LOST_TILT, TAIL, UNSTABLE, label, plan_of, points
from src.faults import D_HOVER, DZ_OVER_DXY, Fault

sys.path.insert(0, str(ROOT / "notebook" / "checks"))
from exactff08 import exact_motion, planned_parts  # noqa: E402
from linmodel import NU, continuous, f_hover, zoh  # noqa: E402
from mpc06 import A_LAG, Ad, Bd, N  # noqa: E402
from realiz09 import G, POS_COLS, ROW_KIND, TrajQP, affine_U, h_vec  # noqa: E402
from ref08 import closed_loop_traj, flat_window, rho  # noqa: E402

KIND = np.array([k.rstrip("+-") if k[:4] in ("rate", "tilt") else k for k in ROW_KIND])      # box+, box-, rate, tilt, alt


def growth_rate(f):
    """ln(spectral radius)/dt of the linear loop at hover [1/s] (entry 07, section 7)."""
    return float(np.log(rho(closed_loop_traj(mass_ratio=f.mass, drag_scale=f.drag, tau_ratio=f.lag, D=f.delay))) / DT)


def faulty_motion(D, f, dt):
    """(X, U): exact state and command of the faulty vehicle on the plan D (6 x T x 4, samples dt apart), as deviations
    from the nominal hover.

    Drag. Newton's second law asks for T b3 = m'(a + g e3) + d v + (d_z - d)(b3 . v) b3, the last two terms balancing the
    drag. The part not along b3 fixes the attitude: b3 points along a + (d/m') v + g e3. So the exact motion is that of a
    plan whose acceleration is a + (d/m') v (its derivatives likewise, one order lower for v), and the thrust gains
    (d_z - d)(b3 . v). The slow change of d with rotor speed is not differentiated.
    """
    m, v, E = P.m * f.mass, D[1][:, :3], D.copy()
    d = f.drag * D_HOVER * np.full(len(v), np.sqrt(f.mass))
    for _ in range(5 if f.drag else 0):
        push = m * (D[2][:, :3] + [0, 0, P.g]) + d[:, None] * v
        d = f.drag * D_HOVER * np.sqrt(np.linalg.norm(push, axis=1) / (P.m * P.g))
    for order in (2, 3, 4, 5):
        E[order][:, :3] = D[order][:, :3] + (d / m)[:, None] * D[order - 1][:, :3]
    X, U = exact_motion(E, mass=m)
    rate = (U - X[:, 12:]) / P.tau_m
    if f.drag:
        b3 = push / np.linalg.norm(push, axis=1)[:, None]
        extra = d * (DZ_OVER_DXY - 1) * np.sum(b3 * v, axis=1) / 4
        X[:, 12:] += extra[:, None]
        rate = rate + np.gradient(extra, dt)[:, None]
    tau = f.lag * P.tau_m
    U = X[:, 12:] + tau * rate
    if f.lag_form == "speed":                                  # f_hover (W + tau W')^2 with W = sqrt(f / f_hover)
        U = U + tau**2 * rate**2 / (4 * (X[:, 12:] + f_hover))
    return X, U


def step_matrices(f, h, split):
    """One plant step of the faulty vehicle linearised at hover: exact, or split as the simulator does it (lag first,
    then the body under the end-of-step thrusts, entry 05)."""
    A, B = continuous(tau=f.lag * P.tau_m, I=P.I_full)
    m, d = P.m * f.mass, f.drag * D_HOVER * np.sqrt(f.mass)
    A[5, 12:16] = 1 / m
    A[3, 3] = A[4, 4] = -d / m
    A[5, 5] = -d * DZ_OVER_DXY / m
    if not split:
        return zoh(A, B, h)
    body, k = A.copy(), np.exp(-h / (f.lag * P.tau_m))
    body[12:] = 0.0
    Pb = zoh(body, B, h)[0]
    lag, inp = np.eye(16), np.zeros((16, NU))
    lag[12:, 12:] *= k
    inp[12:] = (1 - k) * np.eye(NU)
    return Pb @ lag, Pb @ inp


def body_z(roll, pitch):
    """Body z in world axes for the rotation vector (roll, pitch, 0)."""
    a = np.hypot(roll, pitch)
    s = np.sinc(a / np.pi)
    return np.array([s * pitch, -s * roll, np.cos(a)])


def drag_force(f, thrusts, b3, v):
    """Drag of entry 07, section 4 [N]: -(d v + (d_z - d)(b3 . v) b3), with d at these rotor thrusts."""
    d = f.drag * D_HOVER * np.mean(np.sqrt(np.maximum(thrusts, 0) / f_hover))
    return -d * (v + (DZ_OVER_DXY - 1) * (b3 @ v) * b3)


def predict(job):
    """Error, tilt and limit rows of one point. split: with the simulator's own 1 ms stepping error.

    A fourth entry in job (added after the flights, to explain F7; the registered numbers do not use it) turns the full
    planned thrust with the vehicle's ACTUAL tilt, instead of the hover rule "g times the tilt error, sideways only".
    "thrust" does the same with the actual thrust; "force" also takes the drag at the actual velocity, tilt and rotor
    speeds, so that the force on the vehicle is exact and only its rotation is still linear.
    A fifth entry (Phase 4A-2) says whether to start from the 1 mm offset; without it, only the unstable points do.
    A sixth entry (Phase 4A-2) is a phase4a2_model.Effect: offset, weak rotors, inertia, wind. Only with "force".
    A seventh entry (Phase 4B) is a correction as in closed_loop.fly: a constant (4,) or a function of time.
    Phase 4C: if it has a method `see`, it is shown the state and the thrust estimate of every period first.
    """
    name, f, split, *turned = job
    plan, seconds = plan_of(name, f)
    n, sub = int(round(seconds / DT)), 10
    h, m = DT / sub, P.m * f.mass
    plan_at = lambda t: np.moveaxis(plan.flat(t), 1, 0)
    D = plan_at(np.arange(n + N + 2) * DT)
    Xc, Uc = planned_parts(D, "exact_full")
    Ph, Gh = step_matrices(f, h, split)
    Xe = faulty_motion(D, f, DT)[0]
    Dm = plan_at((np.arange(n * sub) + 0.5) * h)
    Xm, Ue = faulty_motion(Dm, f, h)
    angle = np.linalg.norm(Xm[:, 6:8], axis=1)
    s = np.sinc(angle / np.pi)
    lean = np.column_stack([s * Xm[:, 7], -s * Xm[:, 6], np.cos(angle) - 1]) * h / m
    push = Xm[:, 12:].sum(axis=1) / m + P.g / f.mass          # planned thrust over mass [m/s^2]
    wait = int(round((DT + f.delay) / h))
    d = -Xe[0]
    d[:3] = start_offset() if (turned[1] if len(turned) > 1 else f in UNSTABLE) else 0.0
    effect = turned[2] if len(turned) > 2 else None
    if effect:
        assert turned[0] == "force" and f.lag == 1 and f.mass == 1 and not f.drag
        d[:3] += effect.r                                     # d belongs to the centre of mass, err to the tracked point
        weak = np.array(effect.rotors) - 1
    fhat, flying, cmds = np.zeros(NU), np.zeros(NU), []
    err, tilt, lean_of, rows, lost = np.zeros((n, 3)), np.zeros(n), np.zeros((n, 2)), [], None
    top, low, qp, first = 0.0, 0.0, None, None
    correction = turned[3] if len(turned) > 3 else None

    def window(k):
        flat = flat_window(D, k + 1)
        if correction is not None:                                 # position and yaw entries of the window only
            flat = flat.copy()
            shift = correction(k * DT) if callable(correction) else correction
            flat[POS_COLS] += np.broadcast_to(shift, (N + 1, 4)).ravel()
        return flat

    kinds = ("box+", "box-", "rate", "tilt", "alt")
    for k in range(n):
        x = effect.seen(Xe[k] + d) if effect else Xe[k] + d
        err[k] = x[:3] - Xe[k, :3] if effect else d[:3]
        tilt[k], lean_of[k] = np.linalg.norm(x[6:8]), x[6:8]
        if np.linalg.norm(err[k]) > LOST_ERROR or tilt[k] > LOST_TILT:
            lost, err, tilt = k * DT, err[:k], tilt[:k]
            break
        if hasattr(correction, "see"):
            correction.see(k, x[:12], fhat)
        xt = Ad @ (np.r_[x[:12], fhat] - Xc[k]) + Bd @ (flying - Uc[k])
        V = affine_U(xt, window(k))
        uc, tc = Uc[k + 1:k + 1 + N].ravel(), Xc[k + 2:k + 2 + N, 6:8].ravel()
        beyond = G @ V > h_vec(xt, flying, uc, tc) + 1e-9
        if beyond.any():
            qp = qp or TrajQP()
            z, flag = qp.solve(xt, flying, window(k), uc, tc)
            assert flag in (1, 2), (label(f), k, flag)
            V = z[:-2]
            beyond = h_vec(xt, flying, uc, tc) - G @ V < 1e-7       # soft rows: at or past the limit
            first = k * DT if first is None else first
        rows.append([bool(beyond[KIND == c].any()) for c in kinds])
        u = V[:NU] + Uc[k + 1]
        top, low = max(top, u.max()), min(low, u.min())
        cmds.append(u)
        for i in range(sub):
            c = (k * sub + i - wait) // sub
            d = Ph @ d + Gh @ ((cmds[c] if c >= 0 else 0.0) - Ue[k * sub + i])
            if effect:                                            # the part of the command that is not delivered
                d = d + Gh @ (weak * ((cmds[c] if c >= 0 else 0.0) + f_hover))
            d[3:6] += d[12:16].sum() * lean[k * sub + i]
            j = k * sub + i
            if turned and turned[0] in ("thrust", "force"):
                b1, b0 = body_z(Xm[j, 6] + d[6], Xm[j, 7] + d[7]), body_z(Xm[j, 6], Xm[j, 7])
                f1, f0 = Xm[j, 12:] + d[12:16] + f_hover, Xm[j, 12:] + f_hover
                exact = (f1.sum() * b1 - f0.sum() * b0) / m
                linear = P.g * np.array([d[7], -d[6], 0.0]) + d[12:16].sum() * (lean[j] / h + [0, 0, 1 / m])
                if turned[0] == "force" and f.drag:
                    v0 = Dm[1][j, :3]
                    exact += (drag_force(f, f1, b1, v0 + d[3:6]) - drag_force(f, f0, b0, v0)) / m
                    linear -= f.drag * D_HOVER * np.sqrt(f.mass) / m * d[3:6] * [1, 1, DZ_OVER_DXY]
                if effect:
                    exact += effect.force((j + 0.5) * h) / m
                    spin = effect.spin(f1, Xm[j, 9:12] + d[9:12])
                    d[6:9] += h**2 / 2 * spin                         # as for any torque held over the step
                    d[9:12] += h * spin
                d[3:6] += h * (exact - linear)
            elif turned:
                r1, p1 = Xm[j, 6] + d[6], Xm[j, 7] + d[7]
                a1 = np.hypot(r1, p1)
                s1 = np.sinc(a1 / np.pi)
                d[3:6] += h * (push[j] * np.array([s1 * p1 - s[j] * Xm[j, 7], s[j] * Xm[j, 6] - s1 * r1,
                                                   np.cos(a1) - np.cos(angle[j])]) - P.g * np.array([d[7], -d[6], 0.0]))
        fhat, flying = A_LAG * fhat + (1 - A_LAG) * flying, u
    count = dict(zip(kinds, np.sum(rows, axis=0).tolist()))
    return job, dict(err=err, lean=lean_of[:len(err)], any_active=np.any(rows, axis=1), tilt=float(np.degrees(tilt.max())), rows=count, lost=lost, first=first, seconds=len(err) * DT,
                     worst=float(1e3 * np.linalg.norm(err, axis=1).max()),
                     room=float(1e3 * (P.f_max - f_hover - top)), floor=float(1e3 * (f_hover + low - P.f_min)))


def interior(e):
    return e[round(HEAD / DT):len(e) - round(TAIL / DT)]


def rms(e):
    return float(1e3 * np.sqrt(np.mean(np.sum(e**2, axis=1))))


def main():
    grid = [(n, Fault()) for n in ("hover", "line", "circle", "figure8")] + points()
    with mp.Pool(int(sys.argv[1]) if len(sys.argv) > 1 else 4) as pool:
        out = dict(pool.imap_unordered(predict, [(n, f, s) for n, f in grid for s in (False, True)], chunksize=4))
    table = []
    for n, f in grid:
        row = dict(flight=n, fault=label(f), rate=growth_rate(f), unstable=f in UNSTABLE)
        for key, split in (("", False), ("_sim", True)):
            r = out[n, f, split]
            row["lost" + key], row["first" + key], row["worst" + key] = r["lost"], r["first"], r["worst"]
            if f not in UNSTABLE:
                e = interior(r["err"])
                row["plain" + key], row["paired" + key] = rms(e), rms(e - interior(out[n, Fault(), split]["err"]))
                row["mean_z" + key] = float(1e3 * e[:, 2].mean())
        row.update({k: out[n, f, False][k] for k in ("tilt", "rows", "room", "floor")})
        table.append(row)
        active = " ".join(f"{k}:{v}" for k, v in row["rows"].items() if v) or "-"
        body = (f"first limit {row['first']} / {row['first_sim']}, lost {row['lost']} / {row['lost_sim']} s, worst {row['worst_sim']:.0f} mm" if row["unstable"] else
                f"plain {row['plain']:8.3f} ({row['plain_sim']:8.3f}) paired {row['paired']:8.3f} ({row['paired_sim']:8.3f}) z {row['mean_z']:+8.2f}")
        print(f"{n:8s} {row['fault']:44s} {row['rate']:+7.3f}/s {body} tilt {row['tilt']:5.1f} room {row['room']:6.1f}/{row['floor']:5.1f} mN | {active}")
    path = ROOT / "results" / "phase4a" / "predictions.json"
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps(table, indent=1))


if __name__ == "__main__":
    main()
