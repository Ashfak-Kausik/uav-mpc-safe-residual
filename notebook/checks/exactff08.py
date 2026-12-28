"""Entry 08, section 8: the exact rigid-body feedforward, computed from the plan only, and its error prediction.

Conventions (entry 00): z up, x forward, y left, positive pitch nose down, scalar-first body-to-world quaternion.
Heading is the one the controller uses (entry 06, section 2): q = q_z(psi) (x) q_tilt, q_tilt without a z component.

This file is deliberately NOT the method of src/linear_model.py. There the derivatives of the attitude are written out
analytically. Here the plan is continued over a few milliseconds by its own Taylor polynomial, the exact attitude is
evaluated at 9 points, and an 8th-order polynomial through them is differentiated. The two must agree.
"""
import numpy as np
from math import factorial

import params as P
from linmodel import NX, NU, MIX, continuous, zoh, f_hover
from mpc06 import DT, Ad, Bd, A_LAG
from ref08 import Fx, Fflat, flat_operators, flat_window, lift_thrust, lift_command

SETTINGS = ("off", "lift", "exact_diag", "exact_full")
XI1, UPS1 = (op[:NX, :24] if i == 0 else op[:NU, :24] for i, op in enumerate(flat_operators(1)))


def qmul(p, q):
    p0, pv, q0, qv = p[..., 0], p[..., 1:], q[..., 0], q[..., 1:]
    return np.concatenate([(p0 * q0 - (pv * qv).sum(-1))[..., None],
                           p0[..., None] * qv + q0[..., None] * pv + np.cross(pv, qv)], axis=-1)


def attitude(acc, psi):
    """Quaternion with body z along acc + g e3 and heading psi, and the length n = |acc + g e3|."""
    b = acc + np.array([0, 0, P.g])
    n = np.linalg.norm(b, axis=-1)
    c, s = np.cos(psi), np.sin(psi)
    x, y, z = (c * b[..., 0] + s * b[..., 1]) / n, (-s * b[..., 0] + c * b[..., 1]) / n, b[..., 2] / n
    tilt = np.stack([1 + z, -y, x, 0 * z], axis=-1) / np.sqrt(2 * (1 + z))[..., None]     # shortest turn e3 -> (x, y, z)
    qz = np.stack([np.cos(psi / 2), 0 * psi, 0 * psi, np.sin(psi / 2)], axis=-1)
    return qmul(qz, tilt), n


def exact_motion(D, I=P.I_full, mass=P.m):
    """(X, U): exact state (T x 16) and commanded thrusts (T x 4) on the plan D (6 x T x 4), deviations from hover."""
    s = 0.004 * np.arange(-4, 5)
    V = np.linalg.inv(np.vander(s / s[-1], 9, increasing=True))                          # samples -> polynomial
    der = lambda v, o: factorial(o) / s[-1]**o * np.tensordot(V[o], v, axes=(0, 0))
    acc = sum(D[2 + j][None, :, :3] * (s**j / factorial(j))[:, None, None] for j in range(4))
    psi = sum(D[j][None, :, 3] * (s**j / factorial(j))[:, None] for j in range(6))
    q, n = attitude(acc, psi)
    w_at = lambda dq: 2 * qmul(q[4] * np.array([1, -1, -1, -1]), dq)[..., 1:]
    q0, q1, q2, q3 = (der(q, o) for o in range(4))
    con = lambda v: v * np.array([1, -1, -1, -1])
    w = w_at(q1)                                                                         # w = 2 vec(q* q')
    w1 = 2 * (qmul(con(q1), q1) + qmul(con(q0), q2))[..., 1:]
    w2 = 2 * (2 * qmul(con(q1), q2) + qmul(con(q2), q1) + qmul(con(q0), q3))[..., 1:]
    Iv = lambda v: v @ I.T
    tau = Iv(w1) + np.cross(w, Iv(w))
    tau1 = Iv(w2) + np.cross(w1, Iv(w)) + np.cross(w, Iv(w1))
    wrench, rate = np.column_stack([mass * n[4], tau]), np.column_stack([mass * der(n, 1), tau1])
    Minv = np.linalg.inv(MIX)
    f, f1 = wrench @ Minv.T, rate @ Minv.T
    b = acc[4] + np.array([0, 0, P.g])
    c, sn = np.cos(psi[4]), np.sin(psi[4])
    bx, by = c * b[:, 0] + sn * b[:, 1], -sn * b[:, 0] + c * b[:, 1]
    h = np.hypot(bx, by)
    k = np.where(h > 1e-12, np.arctan2(h, b[:, 2]) / np.maximum(h, 1e-12), 1 / b[:, 2])   # angle / horizontal length
    X = np.column_stack([D[0][:, :3], D[1][:, :3], -k * by, k * bx, D[0][:, 3], w, f - f_hover])
    return X, f + P.tau_m * f1 - f_hover


def linear_motion(D):
    """The small-angle state and command of section 2 (yaw zero, as in all plans here)."""
    flat = np.moveaxis(D, 1, 0).reshape(D.shape[1], 24)
    return flat @ XI1.T, flat @ UPS1.T


def planned_parts(D, setting):
    """(X_c, U_c): the known planned parts that the QP's variables leave out, for each of the four settings."""
    X, U = np.zeros((D.shape[1], NX)), np.zeros((D.shape[1], NU))
    if setting == "lift":
        X[:, 12:] = lift_thrust(D)[0][:, None] / 4
        return X, lift_command(D)
    if setting != "off":
        Xe, Ue = exact_motion(D, P.I_diag if setting == "exact_diag" else P.I_full)
        Xl, Ul = linear_motion(D)
        return Xe - Xl, Ue - Ul
    return X, U


def predict_flight(plan_at, T_s, setting, D=0.0, mass_ratio=1.0, substeps=10, tilted_push=False):
    """Position error (T x 3) [m] of the MPC on a plant linearised about the EXACT planned motion.

    plan_at(t) returns the plan (6 x T x 4). With x_e, u_e the exact motion of the true vehicle (its mass, full
    inertia), the deviation d = x - x_e obeys d' = A d + B (u - u_e), with A, B the hover matrices of that vehicle.
    The command is held over a period and acts dt + D after its instant; u_e is not held. No constraint, no products of
    deviations, and none of the simulator's own error.
    tilted_push (added 2026-12-29, after the flights, to explain them): a thrust error pushes along the PLANNED body z
    axis instead of straight up. The registered prediction left this out.
    """
    n = int(round(T_s / DT)); h = DT / substeps
    t = np.arange(n + 21) * DT
    plan = plan_at(t)
    Xc, Uc = planned_parts(plan, setting)
    A, B = continuous(I=P.I_full); A[5, 12:16] = 1 / (P.m * mass_ratio)
    Ph, Gh = zoh(A, B, h)
    Xe = exact_motion(plan, mass=P.m * mass_ratio)[0]
    fine = (np.arange(n * substeps) + 0.5) * h
    Ue = exact_motion(plan_at(fine), mass=P.m * mass_ratio)[1]
    lag = int(round((DT + D) / h))
    Xf = exact_motion(plan_at(fine))[0][:, 6:8]
    ang = np.linalg.norm(Xf, axis=1); sc = np.sinc(ang / np.pi)
    lean = np.column_stack([sc * Xf[:, 1], -sc * Xf[:, 0], np.cos(ang) - 1]) * tilted_push     # b3 - e3 (yaw zero)
    d = -Xe[0]                                                  # starts in hover at the plan's first point
    d[:3] = 0.0
    fhat, u_flight, cmds, err = np.zeros(NU), np.zeros(NU), [], np.zeros((n, 3))
    for k in range(n):
        err[k] = d[:3]
        x = Xe[k] + d
        xt = np.r_[x[:12], fhat] - Xc[k]
        u = Fx @ (Ad @ xt + Bd @ (u_flight - Uc[k])) + Fflat @ flat_window(plan, k + 1) + Uc[k + 1]
        cmds.append(u)
        for i in range(substeps):
            j = (k * substeps + i - lag) // substeps
            d = Ph @ d + Gh @ ((cmds[j] if j >= 0 else 0.0) - Ue[k * substeps + i])
            d[3:6] += h * d[12:16].sum() / (P.m * mass_ratio) * lean[k * substeps + i]
        fhat, u_flight = A_LAG * fhat + (1 - A_LAG) * u_flight, u
    return err


def simulate_known(plan, setting, dr=None, **mm):
    """ref08.simulate (linear perturbed plant, implementation b) with the known planned parts of `setting` in the
    controller. Returns the state history (T x 16). For showing that a correction dr is answered identically."""
    from ref08 import Fpos, plant_disc, pos_window
    Phi, G0, G1, d, c = plant_disc(**mm)
    T = plan.shape[1]
    dr = np.zeros((T, 4)) if dr is None else dr
    Xc, Uc = planned_parts(plan, setting)
    x, fhat, hist, Xh = np.zeros(NX), np.zeros(NU), [np.zeros(NU)] * (d + 3), np.zeros((T, NX))
    for k in range(T):
        Xh[k], u_prev = x, hist[0]
        xt = Ad @ (np.r_[x[:12], fhat] - Xc[k]) + Bd @ (u_prev - Uc[k])
        u = Fx @ xt + Fflat @ flat_window(plan, k + 1) + Fpos @ pos_window(dr, k + 1) + Uc[min(k + 1, T - 1)]
        hist = [u] + hist[:-1]
        x = Phi @ x + G0 @ hist[d] + G1 @ hist[d + 1] + c
        fhat = A_LAG * fhat + (1 - A_LAG) * u_prev
    return Xh
