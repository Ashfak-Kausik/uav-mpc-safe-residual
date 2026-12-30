"""Entry 10, sections 8 and 9: the closed loop with ALL five training faults, and corrections that read the state.

loop(...) is loop10.lti with two additions: the centre-of-mass offset (entry 07, section 11), and, with sim_h, the
simulator's own steps (lag first, then the body under the end-of-step thrusts) instead of the exact plant.

The stand-in for an imperfect learned correction: d_ref = S_DELTA K (state - planned state) / DEV_RIGID, times a gain g,
the same for the whole horizon. K reads one channel and has norm 1, so g is the Lipschitz constant of entry 10:
g = 1 moves the target by 0.1 m for one acceptable deviation. A positive g moves the target WITH the deviation.
"""
import numpy as np

import params as P
from linmodel import MIX, NU, NX, continuous, zoh
from loop10 import DEV_RIGID, S_DELTA, first_crossing, hinf_certified
from mpc06 import A_LAG, DT, Ad, Bd
from plant07 import D_HOVER, DZ_OVER_DXY
from ref08 import FPOS_SUM, Fx

FAULTS = {"no fault": {}, "delay 10 ms": dict(D=0.010), "delay 20 ms": dict(D=0.020), "lag x0.5": dict(tau_ratio=0.5),
          "lag x2": dict(tau_ratio=2.0), "mass x1.2": dict(mass_ratio=1.2), "offset 1 mm": dict(offset=(0.001, 0.0))}
KAPPA = 0.0643                                   # m per m/s^2 (entry 10, section 5)


def channels():
    """{name: K (4 x 12)}: scaled deviation of the rigid state -> scaled correction. Tilt and rate act on the axis that they
    accelerate: pitch and w_y on x, minus roll and minus w_x on y (entry 04)."""
    K = {n: np.zeros((4, 12)) for n in ("position", "velocity", "tilt", "rate")}
    K["position"][:3, :3] = np.eye(3)
    K["velocity"][:3, 3:6] = np.eye(3)
    K["tilt"][0, 7], K["tilt"][1, 6] = 1, -1
    K["rate"][0, 10], K["rate"][1, 9] = 1, -1
    return K


def plant(mass_ratio=1.0, drag_scale=0.0, tau_ratio=1.0, offset=(0.0, 0.0)):
    """(A, B) of x' = A x + B u: entry 07 linearised at hover, state of the geometric centre."""
    rx, ry = offset
    r = np.array([rx, ry, 0.0])
    I = P.I_full - P.m * (r @ r * np.eye(3) - np.outer(r, r))
    A, B = continuous(tau=P.tau_m * tau_ratio, I=I)
    m = P.m * mass_ratio
    A[5, 12:16] = 1 / m
    A[3, 3] = A[4, 4] = -drag_scale * D_HOVER / m
    A[5, 5] = -drag_scale * D_HOVER * DZ_OVER_DXY / m
    A[9:12, 12:16] = np.linalg.solve(I, MIX[1:4] + np.outer([-ry, rx, 0], np.ones(NU)))
    A[3:6] += np.array([[0, 0, ry], [0, 0, -rx], [-ry, rx, 0]]) @ A[9:12]          # a_O = a_C - w' x r
    return A, B


def period(A, B, delay, sim_h=None):
    """(Phi, [G_0, G_1, ...]): x_{k+1} = Phi x_k + sum G_j u_{k-j}. One period of computation delay plus the injected delay."""
    total = DT + delay
    if sim_h is None:
        whole = int(np.floor(total / DT + 1e-9))
        first = max(total - whole * DT, 0.0)
        pieces = ([(first, whole + 1)] if first > 1e-12 else []) + [(DT - first, whole)]
        steps = [(*zoh(A, B, length), j) for length, j in pieces]
    else:
        n, late = round(DT / sim_h), round(total / sim_h)
        a = np.exp(sim_h * A[12, 12])
        Pr, Gr = zoh(A[:12, :12], A[:12, 12:], sim_h)
        F = np.block([[Pr, a * Gr], [np.zeros((NU, 12)), a * np.eye(NU)]])
        H = np.vstack([(1 - a) * Gr, (1 - a) * np.eye(NU)])
        steps = [(F, H, -((i - late) // n)) for i in range(n)]
    Phi, G = np.eye(NX), [np.zeros((NX, NU)) for _ in range(max(s[2] for s in steps) + 1)]
    for F, H, j in steps:
        Phi, G = F @ Phi, [F @ g for g in G]
        G[j] = G[j] + H
    return Phi, G


def loop(D=0.0, sim_h=None, **fault):
    """(A, B, C): scaled correction -> scaled deviation of the 12 rigid states and of the command in flight, as loop10.lti.
    State: x (16), thrust estimate (4), u_{k-1}, u_{k-2}, ..."""
    Phi, G = period(*plant(**fault), D, sim_h)
    late = max(len(G) - 1, 1)
    n = NX + NU + NU * late
    slot = lambda j: slice(NX + NU * j, NX + NU * (j + 1))                   # j = 0: thrust estimate; j >= 1: u_{k-j}
    A, B, C = np.zeros((n, n)), np.zeros((n, 4)), np.zeros((16, n))
    A[:NX, :NX] = Phi
    for j in range(1, len(G)):
        A[:NX, slot(j)] = G[j]
    assert not G[0].any()                                                    # the computation delay: u_k acts later
    A[slot(0), slot(0)], A[slot(0), slot(1)] = A_LAG * np.eye(NU), (1 - A_LAG) * np.eye(NU)
    A[slot(1), :12], A[slot(1), slot(0)] = Fx @ Ad[:, :12], Fx @ Ad[:, 12:]
    A[slot(1), slot(1)] += Fx @ Bd
    for j in range(2, late + 1):
        A[slot(j), slot(j - 1)] = np.eye(NU)
    B[slot(1)] = FPOS_SUM @ np.diag(S_DELTA)
    C[:12, :12] = np.diag(1 / DEV_RIGID)
    C[12:, slot(1)] = np.eye(NU) / min(P.f_max - P.m * P.g / 4, P.m * P.g / 4 - P.f_min)
    return A, B, C


def with_estimator(window, D=0.0, sim_h=None, **fault):
    """(A, b, k): the loop with the averaging mass estimator of section 5 over `window` samples, IN THE RIGHT DIRECTION:
    dz = -kappa d_hat, so that a drone that is too heavy raises its target. Correction (scaled) = trust * k z."""
    A, B, _ = loop(D, sim_h, **fault)
    n, L = A.shape[0], window
    Aa, b, k = np.zeros((n + 5 * L,) * 2), np.zeros(n + 5 * L), np.zeros(n + 5 * L)
    Aa[:n, :n], b[:n] = A, B[:, 2]
    Aa[n, 5] = 1                                                             # past vertical velocities
    Aa[n + 1:n + L, n:n + L - 1] = np.eye(L - 1)
    f = n + L                                                                # past thrust estimates
    Aa[f:f + 4, NX:NX + NU] = np.eye(4)
    Aa[f + 4:f + 4 * L, f:f + 4 * (L - 1)] = np.eye(4 * (L - 1))
    k[5], k[n + L - 1], k[f:] = 1 / (L * DT), -1 / (L * DT), -1 / (L * P.m)
    return Aa, b, -KAPPA * k / S_DELTA[2]


def rate(A):
    """ln(spectral radius) / dt [1/s]."""
    return float(np.log(np.abs(np.linalg.eigvals(A)).max()) / DT)


def limit(K, sign=1, hi=60.0, **kw):
    """Smallest gain g > 0 at which the loop with the correction sign * g * K loses stability (inf: none up to hi)."""
    A, B, C = loop(**kw)
    M = sign * B @ K @ C[:12]
    return first_crossing(lambda g: A + g * M, hi=hi)


def limit_estimator(window, hi=60.0, **kw):
    A, b, k = with_estimator(window, **kw)
    return first_crossing(lambda g: A + g * np.outer(b, k), hi=hi)


def bound(K, **kw):
    """The structured bound of section 5 on g: 0.9 / ||K G||."""
    A, B, C = loop(**kw)
    return 0.9 / hinf_certified(A, B, K @ C[:12])


def bound_estimator(window, **kw):
    A, b, k = with_estimator(window, **kw)
    return 0.9 / hinf_certified(A, b[:, None], k[None])


def delay_limit(K, g, tol=1e-6, upper=0.08, **fault):
    """Total injected delay [s] at which the loop with gain g loses stability (0 if it is already unstable without delay)."""
    def r(D):
        A, B, C = loop(D, **fault)
        return rate(A + g * B @ K @ C[:12])
    grid = np.arange(0, upper, 0.001)
    lo = None
    for D in grid:
        if r(D) >= 0:
            break
        lo = D
    if lo is None:
        return 0.0
    hi = lo + 0.001
    while hi - lo > tol:
        mid = (lo + hi) / 2
        lo, hi = (mid, hi) if r(mid) < 0 else (lo, mid)
    return (lo + hi) / 2
