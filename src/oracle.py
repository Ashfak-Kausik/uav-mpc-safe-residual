"""The oracle correction of notebook entry 08, section 3, for the frozen MPC on the plant with a KNOWN fault.

A research instrument, never a controller: it is told the true fault and the whole plan, and it is computed before the
flight. It never reads the measured state, so it is feedforward and cannot change the closed-loop matrix (entry 08, s.1).
It reaches the MPC only through the `correction` argument of NominalMPC.control, which shifts the position entries of the
reference window. Nothing here or there differentiates it.

  y = y0 + S dr        position over the flight in the linear closed loop with the fault
  dr* = argmin |y0 + S dr - r|^2 + lambda |dr|^2 = (S'S + lambda 1)^-1 S' (r - y0),   lambda = 0.01

The linear loop is that of entry 08 (hover linearisation of the faulty plant, unconstrained MPC, implementation b) with the
feedforward the controller really has. For "exact_full" the plant gets the matching known part: what the linear model leaves
out of the exact planned motion, so that without a fault the plan is flown as the frozen controller flies it. With
feedforward "off" both parts vanish and the loop is that of notebook/checks/ref08.py (tests/test_oracle.py).
"""
import numpy as np
from scipy.linalg import cho_factor, cho_solve

from . import params as P
from .faults import D_HOVER, DZ_OVER_DXY, Fault, inertia_about_com
from .linear_model import NU, NX, continuous, flatness_maps, planned_parts, zoh
from .mixer import M
from .nominal_mpc import NominalMPC

LAMBDA = 0.01        # invert the loop only where its gain exceeds 0.1 (entry 08, section 3)
TAIL = 50            # the last 0.5 s stay uncorrected: their effect would fall outside the flight


def fault_matrices(fault):
    """(A, B, c) of x' = A x + B u + c: the faulty plant linearised at hover; x is the deviation of the geometric centre's
    state from hover, u that of the commands. c is what the fault does at hover thrust: the weight a wrong mass leaves
    over (entry 07, s.5) or the twist of an off-centre mass (entry 07, s.11)."""
    if not isinstance(fault, Fault):
        raise TypeError("the oracle is defined for the training faults of entry 07 only")
    mass, drag, I = P.m * fault.mass, fault.drag * D_HOVER, inertia_about_com(fault.offset)
    A, B = continuous(fault.lag * P.tau_m, mass, I)
    A[3, 3] = A[4, 4] = -drag / mass
    A[5, 5] = -drag * DZ_OVER_DXY / mass
    rx, ry = fault.offset
    A[9:12, 12:16] = np.linalg.solve(I, M[1:4] + np.outer([-ry, rx, 0.0], np.ones(NU)))
    # the geometric centre accelerates by -(w' x r) = r x w' more than the centre of mass
    A[3:6] += np.array([[0, 0, ry], [0, 0, -rx], [-ry, rx, 0]]) @ A[9:12]
    c = A[:, 12:16] @ np.full(NU, P.f_hover)
    c[12:16] = 0.0                                              # hover commands hold hover thrusts, whatever the lag
    c[5] -= P.g
    return A, B, c


class LinearLoop:
    """The unconstrained MPC on the faulty linear plant, one step per control period."""

    def __init__(self, fault, mpc=None):
        self.mpc = mpc = mpc or NominalMPC()
        self.dt, self.N = mpc.design.dt, mpc.N
        self.sub = sub = int(round(self.dt / P.h))
        A, B, c = fault_matrices(fault)
        Ph, Gh = zoh(A, B, P.h)
        ch = zoh(A, c[:, None], P.h)[1][:, 0]
        powers = [np.eye(NX)]
        for _ in range(sub):
            powers.append(Ph @ powers[-1])
        self.after = np.array(powers[:sub][::-1])               # what is left at the end of the period of a push in step i
        wait = sub + int(round(fault.delay / P.h))              # modelled computation delay plus the injected one
        self.d, late = divmod(wait, sub)
        self.Phi, self.c = powers[sub], self.after.sum(axis=0) @ ch
        self.G_new, self.G_old = self.after[late:].sum(axis=0) @ Gh, self.after[:late].sum(axis=0) @ Gh
        first = np.linalg.solve(mpc.Hu, np.c_[mpc.F_x, mpc.F_ref])[:NU]
        self.Fx, self.Fw = -first[:, :NX], -first[:, NX:]
        self.Fdr = self.Fw.reshape(NU, self.N + 1, -1)[:, :, :4]                     # gain on the shift of each window sample

    def known_push(self, plan, n):
        """(n, 16) what the linear model leaves out of the exact planned motion, summed over each period (0 for "off")."""
        setting = self.mpc.design.feedforward
        if setting == "off":
            return np.zeros((n, NX))
        Ex, Eu = flatness_maps()
        at = lambda t: plan.flat(t)
        ends, mid = at(np.arange(n * self.sub + 1) * P.h), at((np.arange(n * self.sub) + 0.5) * P.h)
        X = ends.reshape(len(ends), -1) @ Ex.T + planned_parts(ends, setting)[0]
        U = mid.reshape(len(mid), -1) @ Eu.T + planned_parts(mid, setting)[1]
        Ph, Gh = zoh(*continuous(I=P.I_full), P.h)
        left_out = X[1:] - X[:-1] @ Ph.T - U @ Gh.T
        return np.einsum("ijk,nik->nj", self.after, left_out.reshape(n, self.sub, NX))

    def _run(self, x, n, command, push):
        """States (n, 16, m) of m runs side by side."""
        mpc, fhat = self.mpc, np.zeros((NU, x.shape[1]))
        hist, out = [np.zeros_like(fhat)] * (self.d + 3), np.zeros((n, *x.shape))
        for k in range(n):
            out[k], flying = x, hist[0]
            u = command(k, x, fhat, flying)
            hist = [u] + hist[:-1]
            x = self.Phi @ x + self.G_new @ hist[self.d] + self.G_old @ hist[self.d + 1] + push(k)
            fhat = mpc.a_lag * fhat + (1 - mpc.a_lag) * flying
        return out

    def fly(self, plan, n, correction=None, start=None):
        """(n, 3) position minus plan [m]. correction as in NominalMPC.control, or a function of t; start: state deviation."""
        times = np.arange(n + self.N + 2) * self.dt
        flat = plan.flat(times)
        origin = flat[0, 0].copy()
        x_c, u_c = planned_parts(flat, self.mpc.design.feedforward)
        flat[:, 0] -= origin
        push = self.known_push(plan, n) if self.mpc.design.feedforward != "off" else np.zeros((n, NX))
        if self.mpc.design.feedforward != "off":                 # the exact motion was taken with the origin in it
            still = np.zeros(NX); still[:3] = origin[:3]
            push = push - (still - self._nominal_period() @ still)
        x0 = np.zeros((NX, 1)) if start is None else np.reshape(start, (NX, 1)).astype(float)

        def command(k, x, fhat, flying):
            seen = np.r_[x[:12], fhat] - x_c[k][:, None]
            seen = self.mpc.Phi @ seen + self.mpc.Gam @ (flying - u_c[k][:, None])
            window = flat[k + 1:k + 2 + self.N].copy()
            shift = correction(k * self.dt) if callable(correction) else correction
            if shift is not None:
                window[:, 0] += shift
            return self.Fx @ seen + (self.Fw @ window.reshape(-1) + u_c[k + 1])[:, None]

        x = self._run(x0, n, command, lambda k: (push[k] + self.c)[:, None])
        return x[:, :3, 0] - flat[:n, 0, :3]

    def _nominal_period(self):
        return zoh(*continuous(I=P.I_full), self.dt)[0]

    def response(self, n, shift):
        """(n, 3, m) positions caused by m corrections alone; shift(k) is (21, 4, m), the window seen at period k."""
        m = shift(0).shape[2]
        command = lambda k, x, fhat, flying: (self.Fx @ (self.mpc.Phi @ np.r_[x[:12], fhat] + self.mpc.Gam @ flying)
                                              + np.einsum("uks,ksm->um", self.Fdr, shift(k)))
        return self._run(np.zeros((NX, m)), n, command, lambda k: 0.0)[:, :3]


class Oracle:
    """The regularised least-squares correction for one fault and one flight length of n periods."""

    def __init__(self, fault, n, mpc=None, lam=LAMBDA):
        self.loop, self.n, self.lam = LinearLoop(fault, mpc), n, lam
        window = self.loop.N + 1
        self.columns = np.arange(window, n - TAIL)               # from the first full window on

        def pulse(k):                                            # 1 m at sample n, in x, y or z
            shift = np.zeros((window, 4, 3))
            if 0 <= n - (k + 1) < window:
                shift[n - (k + 1), range(3), range(3)] = 1.0
            return shift

        r = self.loop.response(2 * n, pulse)
        self.S = np.array([r[n - j:2 * n - j] for j in self.columns]).transpose(1, 2, 0, 3).reshape(3 * n, -1)
        self.factor = cho_factor(self.S.T @ self.S + lam * np.eye(self.S.shape[1]))
        self.S_constant = self.loop.response(n, lambda k: np.broadcast_to(np.eye(4)[:, :3], (window, 4, 3)))

    def _as_shift(self, z):
        out = np.zeros((self.n, 4))
        out[self.columns, :3] = z.reshape(-1, 3)
        return out

    def correction(self, error, preview=None):
        """(n, 4) correction for a position error (n, 3) [m], position minus plan: S'S + lambda inverted once.

        preview: only errors up to that many samples after the corrected sample may be used. The weights of the full
        solution are kept and the later ones dropped, not optimised again (entry 08, section 3)."""
        if preview is None:
            return self._as_shift(cho_solve(self.factor, -self.S.T @ error.reshape(-1)))
        weights = cho_solve(self.factor, self.S.T).reshape(len(self.columns), 3, self.n, 3)
        weights *= (np.arange(self.n) <= self.columns[:, None] + preview)[:, None, :, None]
        return self._as_shift(np.einsum("jakb,kb->ja", weights, -error))

    def constant(self, error, scored):
        """(4,) best single shift for the whole flight: least squares over the scored periods, no regularisation."""
        z = np.linalg.lstsq(self.S_constant[scored].reshape(-1, 3), -error[scored].reshape(-1), rcond=None)[0]
        return np.r_[z, 0.0]


class Shift:
    """A planned correction (n, 4) as the function of time that closed_loop.fly passes to the MPC: the samples of the window
    that starts one period later, zero after the end. It depends on time and on nothing else."""

    def __init__(self, samples, dt=0.010, horizon=20):
        self.samples, self.dt, self.width = np.vstack([samples, np.zeros((horizon + 2, 4))]), dt, horizon + 1

    def __call__(self, t):
        k = int(round(t / self.dt))
        return self.samples[k + 1:k + 1 + self.width]
