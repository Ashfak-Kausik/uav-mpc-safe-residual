"""Linear hover model of the nominal MPC (notebook entries 04, 05, 06 section 2, and 08 sections 2, 7 and 8).

State, as deviations from hover (16): p(0:3), v(3:6), th = (roll, pitch, yaw)(6:9), w(9:12), f(12:16), with f the
delivered rotor thrusts. Input (4): commanded rotor thrusts minus f_hover. Signs (entry 00): positive roll lifts the
left side, positive pitch is nose down, so pitch > 0 accelerates towards +x and roll > 0 towards -y.
"""
from math import comb

import numpy as np
from scipy.linalg import expm

from . import params as P
from .mixer import M

NX, NU, NY = 16, 4, 4
I_DIAG = np.diag(np.diag(P.I_full))      # the MPC uses the diagonal of the inertia, the plant the full matrix (entry 03)


def continuous(tau=P.tau_m, mass=P.m, I=I_DIAG):
    """(A, B) of the hover linearisation (entry 04 with the motor lag of decision Q1).

    v_dot = (g pitch, -g roll, sum(f)/m);  th_dot = w;  w_dot = I^-1 M_tau f;  f_dot = (u - f)/tau.
    The defaults are the MPC's own model; other values describe a perturbed plant for analysis (entry 07, section 7).
    """
    A, B = np.zeros((NX, NX)), np.zeros((NX, NU))
    A[0:3, 3:6] = np.eye(3)
    A[3, 7], A[4, 6] = P.g, -P.g
    A[5, 12:16] = 1 / mass
    A[6:9, 9:12] = np.eye(3)
    A[9:12, 12:16] = np.linalg.solve(I, M[1:4])
    A[12:16, 12:16] = -np.eye(NU) / tau
    B[12:16] = np.eye(NU) / tau
    return A, B


def zoh(A, B, dt):
    """Exact discretisation for an input held over dt, from one matrix exponential (entry 05)."""
    n, k = B.shape
    E = expm(np.block([[A, B], [np.zeros((k, n + k))]]) * dt)
    return E[:n, :n], E[:n, n:]


def flatness_maps():
    """(E_x, E_u): state and input reference from one flat sample (r, r', ..., r^(5)) stacked to 24 numbers.

    Entry 08, section 2, small-angle flatness of the lagged hover model:
      roll = -y''/g, pitch = x''/g, w_x = -y'''/g, w_y = x'''/g, w_z = psi'
      delivered thrust  f = M^-1 (m z'', -Ixx y''''/g, Iyy x''''/g, Izz psi'')
      commanded thrust  u_ref = f + tau_m f'      (inverts the motor lag, hence the fifth derivative)
    """
    g, Minv = P.g, np.linalg.inv(M)
    Ixx, Iyy, Izz = np.diag(I_DIAG)
    col = lambda order, comp: order * NY + comp
    X, Y, Z, PSI = range(4)
    Ex, W, Wdot = np.zeros((NX, 24)), np.zeros((4, 24)), np.zeros((4, 24))
    for i in (X, Y, Z):
        Ex[i, col(0, i)] = Ex[3 + i, col(1, i)] = 1.0
    Ex[6, col(2, Y)], Ex[7, col(2, X)], Ex[8, col(0, PSI)] = -1 / g, 1 / g, 1.0
    Ex[9, col(3, Y)], Ex[10, col(3, X)], Ex[11, col(1, PSI)] = -1 / g, 1 / g, 1.0
    for order, wrench in ((0, W), (1, Wdot)):
        wrench[0, col(2 + order, Z)] = P.m
        wrench[1, col(4 + order, Y)] = -Ixx / g
        wrench[2, col(4 + order, X)] = Iyy / g
        wrench[3, col(2 + order, PSI)] = Izz
    Ex[12:16] = Minv @ W
    return Ex, Minv @ (W + P.tau_m * Wdot)


def lift_compensation(flat):
    """(f_c, u_c) per rotor [N] from plan samples (..., 6, 4): the thrust that tilting costs (entry 08, section 7).

    Missing thrust  dT = m (|a + g e3| - (a_z + g)) >= 0, with a the PLANNED acceleration. f_c = dT / 4 is delivered,
    u_c = (dT + tau_m dT') / 4 is the command that delivers it through the motor lag. dT' comes from the planned jerk.
    """
    a, jerk = flat[..., 2, :3], flat[..., 3, :3]
    b = a + np.array([0.0, 0.0, P.g])
    n = np.linalg.norm(b, axis=-1)
    dT = P.m * (n - b[..., 2])
    dT_rate = P.m * (np.sum(b * jerk, axis=-1) / n - jerk[..., 2])
    return dT / 4, (dT + P.tau_m * dT_rate) / 4


# --- the exact rigid-body feedforward (entry 08, section 8) ---------------------------------------------------------
# A "jet" is a list [v, v', v'', ...] of a quantity and its time derivatives, each an array over the plan samples.

def _times(a, b, mul=np.multiply):
    """Jet of a product, by Leibniz' rule: (ab)^(n) = sum_j C(n, j) a^(j) b^(n-j)."""
    return [sum(comb(n, j) * mul(a[j], b[n - j]) for j in range(n + 1)) for n in range(min(len(a), len(b)))]


def _sqrt(s):
    """Jet of r = sqrt(s), solved order by order from r r = s."""
    r = [np.sqrt(s[0])]
    for n in range(1, len(s)):
        r.append((s[n] - sum(comb(n, j) * r[j] * r[n - j] for j in range(1, n))) / (2 * r[0]))
    return r


def _inverse(s):
    """Jet of r = 1/s, solved order by order from r s = 1."""
    r = [1 / s[0]]
    for n in range(1, len(s)):
        r.append(-sum(comb(n, j) * s[j] * r[n - j] for j in range(1, n + 1)) / s[0])
    return r


def exact_motion(flat, I=P.I_full):
    """(tilt, w, f_e, u_e) of a rigid body flying the plan exactly, from plan samples (..., 6, 4).

    tilt (..., 2): roll and pitch of the rotation vector left once the heading psi is removed (entry 06, section 2).
    w (..., 3): body rate. f_e, u_e (..., 4): delivered and commanded rotor thrusts, as deviations from hover.
    With b = a + g e3 in the heading frame, n = |b| and s = n + b_z:
      thrust T = m n;  tilt = angle(b, vertical) (-b_y, b_x) / |(b_x, b_y)|
      w = (s' b_y - s b_y', s b_x' - s' b_x, b_y b_x' - b_x b_y') / (n s) + psi' (-b_x, -b_y, b_z) / n
      tau = I w' + w x (I w);  u_e = f_e + tau_m f_e'
    b' contains the turning of the heading frame. The second derivative of w needs the plan's fifth derivative.
    """
    d = np.moveaxis(np.asarray(flat, float), -2, 0)                       # d[order][..., component]
    psi = [d[o][..., 3] for o in range(6)]
    cos, sin = [np.cos(psi[0])], [np.sin(psi[0])]
    for k in range(3):                                                    # cos' = -psi' sin, sin' = psi' cos
        cos.append(-sum(comb(k, j) * psi[j + 1] * sin[k - j] for j in range(k + 1)))
        sin.append(sum(comb(k, j) * psi[j + 1] * cos[k - j] for j in range(k + 1)))
    ax, ay, bz = ([d[2 + o][..., i] for o in range(4)] for i in range(3))
    bz[0] = bz[0] + P.g
    add = lambda a, b, sign=1: [u + sign * v for u, v in zip(a, b)]
    bx = add(_times(cos, ax), _times(sin, ay))                            # b seen from the heading frame
    by = add(_times(cos, ay), _times(sin, ax), -1)
    n = _sqrt(add(add(_times(bx, bx), _times(by, by)), _times(bz, bz)))
    s = add(n, bz)

    r, dpsi, wedge = _inverse(_times(n, s)), psi[1:4], lambda p, q: add(_times(p, q[1:]), _times(p[1:], q), -1)
    spin = _times(dpsi, _inverse(n))
    w = [np.stack(c, axis=-1) for c in zip(                               # jet of w up to the second derivative
        [-u - v for u, v in zip(_times(wedge(s, by), r), _times(spin, bx))],
        [u - v for u, v in zip(_times(wedge(s, bx), r), _times(spin, by))],
        [u + v for u, v in zip(_times(wedge(by, bx), r), _times(spin, bz))])]
    Iw = [v @ I.T for v in w]
    tau = [u + v for u, v in zip(Iw[1:], _times(w, Iw, np.cross))]        # tau and tau'
    Minv = np.linalg.inv(M)
    f_e = np.concatenate([(P.m * (n[0] - P.g))[..., None], tau[0]], axis=-1) @ Minv.T
    f_rate = np.concatenate([(P.m * n[1])[..., None], tau[1]], axis=-1) @ Minv.T

    h = np.hypot(bx[0], by[0])
    per_length = np.where(h > 1e-9, np.arctan2(h, bz[0]) / np.maximum(h, 1e-9), 1 / bz[0])
    tilt = np.stack([-by[0] * per_length, bx[0] * per_length], axis=-1)
    return tilt, w[0], f_e, f_e + P.tau_m * f_rate


FEEDFORWARD = ("off", "lift", "exact_diag", "exact_full")
_EX, _EU = flatness_maps()


def planned_parts(flat, setting):
    """(x_c, u_c), shapes (..., 16) and (..., 4): what the linear picture of the plan misses (entry 08, sections 7, 8).

    off: nothing. lift: the thrust lost by tilting. exact_diag, exact_full: exact motion minus the linear motion of
    flatness_maps, with the diagonal or the full inertia matrix. Both motions are written in the heading frame of
    their own sample. Computed from the PLAN alone; x_c is zero in position, velocity and yaw.
    """
    flat = np.asarray(flat, float)
    x_c, u_c = np.zeros((*flat.shape[:-2], NX)), np.zeros((*flat.shape[:-2], NU))
    if setting == "lift":
        f, u = lift_compensation(flat)
        x_c[..., 12:16], u_c[...] = np.asarray(f)[..., None], np.asarray(u)[..., None]
    elif setting in ("exact_diag", "exact_full"):
        tilt, w, f_e, u_e = exact_motion(flat, I_DIAG if setting == "exact_diag" else P.I_full)
        c, s = np.cos(flat[..., 0, 3])[..., None], np.sin(flat[..., 0, 3])[..., None]
        turned = flat.copy()
        turned[..., 0], turned[..., 1] = c * flat[..., 0] + s * flat[..., 1], c * flat[..., 1] - s * flat[..., 0]
        stacked = turned.reshape(*flat.shape[:-2], 24)
        x_l = stacked @ _EX.T
        x_c[..., 6:8], x_c[..., 9:12] = tilt - x_l[..., 6:8], w - x_l[..., 9:12]
        x_c[..., 12:16], u_c[...] = f_e - x_l[..., 12:16], u_e - stacked @ _EU.T
    elif setting != "off":
        raise ValueError(f"feedforward must be one of {FEEDFORWARD}, not {setting!r}")
    return x_c, u_c
