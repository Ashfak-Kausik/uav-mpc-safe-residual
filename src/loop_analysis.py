"""Linear closed loop of the nominal MPC under mismatch, for delay margins (notebook entries 05, 06 s.11, 07 s.7).

Valid where no constraint is active: there the MPC is a linear law, u_k = K x_{k+1|k} + reference terms (entry 06,
section 6), and stability is that of the constant matrix built here.
"""
import numpy as np

from . import params as P
from .linear_model import NU, NX, continuous, zoh


def feedback_gain(mpc):
    """First move of the unconstrained QP per unit predicted state (4 x 16), equal to the LQR gain (entry 08, s.2)."""
    return -np.linalg.solve(mpc.Hu, mpc.F_x)[:NU]


def _sim_step(tau, mass, I, h):
    """(Phi, Gam) of one linearised simulator step: exact lag, then the body under the end-of-step thrust held over
    the step (entry 05, timing steps 4b to 4d). The thrust acts about h/2 earlier than in continuous time."""
    A, B = continuous(tau, mass, I)
    Phi_r, Gam_r = zoh(A[:12, :12], A[:12, 12:], h)
    a = np.exp(-h / tau)
    lag = np.hstack([np.zeros((NU, 12)), a * np.eye(NU)])
    return (np.vstack([np.hstack([Phi_r, a * Gam_r]), lag]),
            np.vstack([(1 - a) * Gam_r, (1 - a) * np.eye(NU)]))


def period_map(dt, delay, tau=P.tau_m, mass=P.m, I=P.I_full, sim_h=None):
    """(Phi, {j: G_j}) with x_{k+1} = Phi x_k + sum_j G_j u_{k-j}, u_k being the command computed at t_k.

    Total delay: dt (implementation b) plus the injected delay. sim_h = None: exact continuous plant, any delay
    (entry 05, "Fractional delays"). sim_h = h: the simulator's own steps, delay a whole number of them.
    I is the plant's inertia: the full matrix (entry 06, section 12), while the controller's model stays diagonal.
    """
    total = dt + delay
    if sim_h is None:
        whole = int(np.floor(total / dt + 1e-9))
        first = max(total - whole * dt, 0.0)
        pieces = [(first, whole + 1)] if first > 1e-12 else []
        pieces.append((dt - first, whole))
        steps = [(*zoh(*continuous(tau, mass, I), length), j) for length, j in pieces]
    else:
        n, d = int(round(dt / sim_h)), int(round(total / sim_h))
        Phi_h, Gam_h = _sim_step(tau, mass, I, sim_h)
        steps = [(Phi_h, Gam_h, -((i - d) // n)) for i in range(n)]       # newest command that is at least d steps old
    Phi, G = np.eye(NX), {}
    for Phi_i, Gam_i, j in steps:
        Phi = Phi_i @ Phi
        G = {key: Phi_i @ value for key, value in G.items()}
        G[j] = G.get(j, 0) + Gam_i
    return Phi, G


def closed_loop_matrix(mpc, delay=0.0, **plant):
    """Matrix of the state [x (16), f_hat (4), u_{k-1}, u_{k-2}, ...] with the reference at zero (entry 06, s.11)."""
    Phi, G = period_map(mpc.design.dt, delay, **plant)
    n_u = max(G)
    n = NX + NU + NU * n_u
    slot = lambda j: slice(NX + NU * j, NX + NU * (j + 1))                # j = 0: f_hat; j >= 1: u_{k-j}
    A = np.zeros((n, n))
    A[:NX, :NX] = Phi
    for j, Gj in G.items():
        A[:NX, slot(j)] = Gj
    A[slot(0), slot(0)] = mpc.a_lag * np.eye(NU)
    A[slot(0), slot(1)] = (1 - mpc.a_lag) * np.eye(NU)
    K = feedback_gain(mpc)
    A[slot(1), :12] = K @ mpc.Phi[:, :12]                                 # u_k = K (Phi [rigid; f_hat] + Gam u_{k-1})
    A[slot(1), slot(0)] = K @ mpc.Phi[:, 12:]
    A[slot(1), slot(1)] += K @ mpc.Gam
    for j in range(2, n_u + 1):
        A[slot(j), slot(j - 1)] = np.eye(NU)
    return A


def spectral_radius(A):
    """Largest eigenvalue magnitude: below 1 the loop is stable (entry 07, section 7)."""
    return float(np.abs(np.linalg.eigvals(A)).max())


def growth_rate(mpc, delay=0.0, **plant):
    """ln(spectral radius) / dt [1/s]: the slowest mode decays (negative) or grows (positive) as exp(rate t)."""
    return np.log(spectral_radius(closed_loop_matrix(mpc, delay, **plant))) / mpc.design.dt


def delay_margin(mpc, upper=0.2, tol=1e-7, **plant):
    """Injected delay [s] at which the loop loses stability, by bisection on the continuous plant (entry 06, s.7)."""
    lo, hi = 0.0, upper
    if growth_rate(mpc, lo, **plant) >= 0 or growth_rate(mpc, hi, **plant) <= 0:
        raise ValueError("no single stability boundary in the interval")
    while hi - lo > tol:
        mid = (lo + hi) / 2
        lo, hi = (mid, hi) if growth_rate(mpc, mid, **plant) < 0 else (lo, mid)
    return (lo + hi) / 2
