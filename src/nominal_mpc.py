"""The nominal MPC: trajectory tracking (notebook entry 08, sections 1-2) under the constraints of entry 06, solved by
DAQP, in implementation (b) (entry 06, section 11).

Cost over the horizon (entry 08, section 2), with U the commanded-thrust deviations u_0 ... u_{N-1}:
  sum_{k<N} |x_k - xi_k|_Q^2 + |u_k - u_ref,k|_R^2  +  |x_N - xi_N|_P^2  +  rho1 (s_t + s_a) + rho2 (s_t^2 + s_a^2)
Hard constraints (entry 06, section 4): rotor box and rate limit on the commands. Soft: tilt and altitude, one slack
per family. No terminal set and no disturbance model, so a constant mismatch leaves a constant offset (Q2, Q3).

Exact feedforward (entry 08, section 8): what an exact rigid body needs to fly the plan, minus the linear picture of
it, is computed from the plan alone as known parts x_c of the state and u_c of the command. The QP keeps its Hessian
and gradient and works on x - x_c and u - u_c, with the box, rate and tilt limits rewritten so that they hold for the
real command and the real tilt. It is feedforward, so the loop is unchanged.

This controller is never modified by a learned correction. The only entrance for one is `correction`, which shifts the
position and yaw entries of the reference and is never differentiated (entry 08, section 2).
"""
from dataclasses import dataclass, field

import daqp
import numpy as np
from scipy.linalg import solve_discrete_are

from . import params as P
from .linear_model import NU, NX, NY, continuous, flatness_maps, planned_parts, zoh
from .plant import POS, QUAT, RATE, VEL

INF = 1e30
KINDS = ("box+", "box-", "rate+", "rate-", "tilt", "alt")


@dataclass(frozen=True)
class MpcDesign:
    """Design constants. The defaults are entry 06, sections 4-5; period and horizon length are entry 05 and 06."""
    dt: float = 0.010                 # s, control period
    horizon: int = 20                 # periods
    dev_position: float = 0.10        # m, acceptable deviations of Bryson's rule: weight = 1/deviation^2
    dev_velocity: float = 0.50        # m/s
    dev_tilt: float = 0.35            # rad
    dev_yaw: float = 0.50             # rad
    dev_rate: float = 2.0             # rad/s
    rate_limit_ranges_per_s: float = 25.0   # thrust ranges (f_max - f_min) per second: a quarter range per 10 ms
    tilt_max: float = 0.35            # rad, soft
    z_min: float = 0.0                # m, soft
    rho1: float = 1e4                 # linear slack penalty
    rho2: float = 1e2                 # quadratic slack penalty
    feedforward: str = "exact_full"   # off (Phase 3), lift (Phase 3b), exact_diag, exact_full: entry 08, sections 7-8

    @property
    def du_max(self):
        """Largest change of a command per period [N]."""
        return self.rate_limit_ranges_per_s * self.dt * (P.f_max - P.f_min)


@dataclass
class Solution:
    U: np.ndarray                     # (N, 4) commanded-thrust deviations, planned part included
    slacks: np.ndarray                # (tilt [rad], altitude [m])
    lam: np.ndarray                   # multipliers: > 0 at an active upper bound, < 0 at an active lower bound
    status: int                       # DAQP exit flag, 1 = optimal
    iterations: int
    solve_time: float                 # s, active-set iterations only, the clock of entry 06, section 10
    setup_time: float                 # s, factorising the Hessian, which is constant and could be done once
    active: dict = field(default_factory=dict)   # number of active rows per kind over the whole horizon


def rotation_vector(q):
    """Rotation vector of a unit quaternion, with q and -q treated as the same attitude (entry 03, sign correction)."""
    q = q if q[0] >= 0 else -q
    n = np.linalg.norm(q[1:])
    return np.zeros(3) if n < 1e-12 else 2 * np.arctan2(n, q[0]) * q[1:] / n


def heading_split(q):
    """(psi, th): heading, and the tilt left over once it is removed (entry 06, section 2, "Heading frame").

    q = q_z(psi) (x) q_tilt with no z component in q_tilt, so psi = 2 atan2(q3, q0) and th = (roll, pitch, 0).
    """
    psi = 2 * np.arctan2(q[3], q[0])
    c, s = np.cos(psi / 2), np.sin(psi / 2)
    # q_z(-psi) (x) q, Hamilton product, scalar first
    tilt = np.array([c * q[0] + s * q[3], c * q[1] + s * q[2], c * q[2] - s * q[1], 0.0])
    return (psi + np.pi) % (2 * np.pi) - np.pi, rotation_vector(tilt)


def to_heading_frame(vectors, psi):
    """Components of world vectors (..., 3 or more) in the frame turned by psi about z: R_z(-psi) on x and y."""
    c, s = np.cos(psi), np.sin(psi)
    out = np.array(vectors, dtype=float)
    x, y = out[..., 0].copy(), out[..., 1].copy()
    out[..., 0], out[..., 1] = c * x + s * y, -s * x + c * y
    return out


class NominalMPC:
    """Condensed QP in z = (U, s_tilt, s_alt); the predicted states are eliminated by the exact ZOH model."""

    def __init__(self, design=MpcDesign()):
        self.design = d = design
        N, nU = d.horizon, NU * d.horizon
        self.N, self.nU, self.nz = N, nU, nU + 2
        self.Phi, self.Gam = zoh(*continuous(), d.dt)
        self.a_lag = np.exp(-d.dt / P.tau_m)

        # Weights (entry 06, section 5). R from the rotor's smaller headroom about hover, the ceiling side.
        headroom = min(P.f_max - P.f_hover, P.f_hover - P.f_min)
        dev = np.r_[[d.dev_position] * 3, [d.dev_velocity] * 3, [d.dev_tilt] * 2, d.dev_yaw, [d.dev_rate] * 3]
        self.Q = np.diag(np.r_[1 / dev**2, np.zeros(4)])
        self.R = np.eye(NU) / headroom**2
        self.P = solve_discrete_are(self.Phi, self.Gam, self.Q, self.R)

        # x_k = Sx[k] x_0 + Su[k] U for k = 0 ... N
        Sx, Su = np.zeros((N + 1, NX, NX)), np.zeros((N + 1, NX, nU))
        Sx[0] = np.eye(NX)
        for k in range(N):
            Sx[k + 1] = self.Phi @ Sx[k]
            Su[k + 1] = self.Phi @ Su[k]
            Su[k + 1][:, NU * k:NU * (k + 1)] = self.Gam
        self.Sx, self.Su = Sx, Su

        # Hessian and the linear maps of the gradient: f = F_x x_0 + F_ref window (entry 08, section 2)
        W = np.array([self.Q] * N + [self.P])
        SuW = np.einsum("kiu,kij->kuj", Su, W)                       # Su' W, one block per step
        Hu = 2 * (np.einsum("kuj,kjv->uv", SuW, Su) + np.kron(np.eye(N), self.R))
        self.Hu = (Hu + Hu.T) / 2
        self.F_x = 2 * np.einsum("kuj,kjx->ux", SuW, Sx)
        Ex, Eu = flatness_maps()
        F_ref = -2 * np.einsum("kuj,jf->ukf", SuW, Ex)               # (nU, N+1, 24)
        for k in range(N):
            F_ref[NU * k:NU * (k + 1), k] -= 2 * self.R @ Eu
        self.F_ref = F_ref.reshape(nU, -1)
        self.H = np.zeros((self.nz, self.nz))
        self.H[:nU, :nU] = self.Hu
        self.H[nU:, nU:] = 2 * d.rho2 * np.eye(2)

        # General rows: rate, tilt (upper and lower side, roll and pitch), altitude (entry 06, section 4)
        rate = np.eye(nU) - np.eye(nU, k=-NU)
        self.tilt_x = Sx[1:, 6:8].reshape(2 * N, NX)
        tilt_u = Su[1:, 6:8].reshape(2 * N, nU)
        self.alt_x, alt_u = Sx[1:, 2], Su[1:, 2]
        one = np.ones((2 * N, 1))
        self.A = np.vstack([np.hstack([rate, np.zeros((nU, 2))]),
                            np.hstack([tilt_u, -one, 0 * one]),
                            np.hstack([-tilt_u, -one, 0 * one]),
                            np.hstack([alt_u, np.zeros((N, 1)), np.ones((N, 1))])])
        self.u_min, self.u_max = P.f_min - P.f_hover, P.f_max - P.f_hover
        self.reset()

    # --- the QP -----------------------------------------------------------------------------------------------------
    def qp_vectors(self, x0, u_prev, window, known=None):
        """(f, lower, upper) for initial state x0, last issued command u_prev and flat window (N+1, 6, 4).

        known: (x_c, u_c) of planned_parts at the window samples, (N+1, 16) and (N+1, 4). The variable is then
        v = u - u_c, and x0 is the state without its known part. u_prev is always the real command. Only the box, rate
        and tilt bounds change (entry 08, section 8).
        """
        d, nU, N = self.design, self.nU, self.N
        x_c, u_c = known if known is not None else (np.zeros((N + 1, NX)), np.zeros((N + 1, NU)))
        c = u_c[:N].reshape(-1)
        c_step = c - np.r_[np.zeros(NU), c[:-NU]]
        f = np.r_[self.F_x @ x0 + self.F_ref @ np.reshape(window, -1), d.rho1, d.rho1]
        rate = np.zeros(nU); rate[:NU] = u_prev
        tx, ax = self.tilt_x @ x0 + x_c[1:, 6:8].reshape(-1), self.alt_x @ x0     # tx: real tilt with v = 0
        lower = np.r_[self.u_min - c, 0, 0, rate - c_step - d.du_max, np.full(4 * N, -INF), d.z_min - ax]
        upper = np.r_[self.u_max - c, INF, INF, rate - c_step + d.du_max, d.tilt_max - tx, d.tilt_max + tx,
                      np.full(N, INF)]
        return f, lower, upper

    def solve(self, x0, u_prev, window, known=None):
        """Solve the QP of entry 08 with the constraints of entry 06 (DAQP, dual active set). Arguments: qp_vectors."""
        f, lower, upper = self.qp_vectors(x0, u_prev, window, known)
        z, _, status, info = daqp.solve(self.H, f, self.A, upper, lower, primal_tol=1e-9)
        z, lam = np.asarray(z), np.asarray(info["lam"])
        nU, N = self.nU, self.N
        box, rate = lam[:nU], lam[self.nz:self.nz + nU]
        tilt, alt = lam[self.nz + nU:self.nz + nU + 4 * N], lam[self.nz + nU + 4 * N:]
        counts = (box > 0, box < 0, rate > 0, rate < 0, tilt != 0, alt != 0)
        U = z[:nU].reshape(N, NU)
        if known is not None:
            U = U + known[1][:N]
        return Solution(U, z[nU:], lam, status, info["iterations"],
                        info["solve_time"], info["setup_time"],
                        {kind: int(c.sum()) for kind, c in zip(KINDS, counts)})

    def kkt_residuals(self, sol, x0, u_prev, window, known=None):
        """(primal [abs], stationarity [relative], complementarity [abs], dual sign) of a solution (entry 06, s.8)."""
        f, lower, upper = self.qp_vectors(x0, u_prev, window, known)
        z = np.r_[(sol.U if known is None else sol.U - known[1][:self.N]).reshape(-1), sol.slacks]
        A = np.vstack([np.eye(self.nz), self.A])
        Az, Hz, lam = A @ z, self.H @ z, sol.lam
        primal = max(0.0, (Az - upper).max(), (lower - Az).max())
        stationarity = np.abs(Hz + f + A.T @ lam).max() / max(1.0, np.abs(f).max(), np.abs(Hz).max())
        gap = np.where(lam > 0, upper - Az, np.where(lam < 0, Az - lower, 0.0))
        # A multiplier may not push on a bound that does not exist.
        one_sided = np.abs(lam[((lam < 0) & (lower <= -INF)) | ((lam > 0) & (upper >= INF))]).max(initial=0.0)
        return primal, stationarity, np.abs(lam * gap).max(), one_sided

    # --- implementation (b) (entry 06, section 11) ------------------------------------------------------------------
    def reset(self):
        """Hover: thrust estimate and command in flight at zero deviation."""
        self.f_hat, self.u_flight = np.zeros(NU), np.zeros(NU)

    def window_times(self, t):
        """Times of the reference window. The command computed at t acts from t + dt, so the window starts there."""
        return t + self.design.dt * np.arange(1, self.N + 2)

    def predict(self, x, known_now=(0.0, 0.0)):
        """(x_{k+1|k} - x_c, psi): state at the end of this period in the heading frame, with the command in flight applied.

        x_{k+1|k} = Phi [rigid; f_hat] + Gam u_{k-1}. The thrusts are the controller's own estimate, because the
        vehicle has no thrust sensor (entry 06, section 2); the true thrusts in x[13:17] are never read.
        known_now: (x_c, u_c) of the plan at this instant, taken out of what the linear model sees (entry 08, s.8).
        """
        x_c, u_c = known_now
        psi, th = heading_split(x[QUAT])
        rigid = np.r_[to_heading_frame(x[POS], psi), to_heading_frame(x[VEL], psi), th, x[RATE]]
        return self.Phi @ (np.r_[rigid, self.f_hat] - x_c) + self.Gam @ (self.u_flight - u_c), psi

    def control(self, x, t, plan, correction=None):
        """One period: from the 17-state x at time t, the commanded thrusts [N] to apply from t + dt, and the solution.

        correction: None, a constant shift (4,), or one per window sample (N+1, 4), of (x, y, z, psi) in world axes.
        It is added to order 0 of the window only, so it reaches no derivative and no feedforward (entry 08, s.2).
        """
        window = plan.flat(self.window_times(t))
        known_now, known = (0.0, 0.0), None
        if self.design.feedforward != "off":                       # from the plan alone, before any correction
            known_now = [v[0] for v in planned_parts(plan.flat(t), self.design.feedforward)]
            known = planned_parts(window, self.design.feedforward)
        if correction is not None:
            window[:, 0] += correction
        x_pred, psi = self.predict(x, known_now)
        window = to_heading_frame(window, psi)
        # Yaw reference relative to the current heading, taken the short way round at the start of the window.
        yaw0 = window[0, 0, 3]
        window[:, 0, 3] += (yaw0 - psi + np.pi) % (2 * np.pi) - np.pi - yaw0
        sol = self.solve(x_pred, self.u_flight, window, known)
        if sol.status != 1:
            raise RuntimeError(f"DAQP exit flag {sol.status} at t = {t:.3f} s")   # feasible by design (entry 06, s.4)
        # Entry 05, timing step 2: clip to the box. This only removes the solver's 1e-9 feasibility tolerance.
        u = np.clip(sol.U[0], self.u_min, self.u_max)
        self.f_hat = self.a_lag * self.f_hat + (1 - self.a_lag) * self.u_flight
        self.u_flight = u
        return P.f_hover + u, sol
