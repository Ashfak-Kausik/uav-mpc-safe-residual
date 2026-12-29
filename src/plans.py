"""Planned trajectories with analytic derivatives (notebook entry 08, section 2: "The reference content").

A plan gives position and yaw and their time derivatives up to the fifth, at any time t. The fifth is needed because
the commanded thrust inverts the motor lag. Every derivative is written out analytically and never differenced: a
fifth-order difference amplifies sample-to-sample roughness by up to 2.5/dt^5 (entry 08, section 2).

Axes (entry 00): x forward, y left, z up, yaw positive counter-clockwise from above. SI units.
Array layout of one sample: flat[order, component], order 0..5, component (x, y, z, psi).
"""
from math import comb

import numpy as np

N_ORD, N_OUT = 6, 4


def poly_jet(coef, t):
    """Value and five derivatives of a polynomial (highest power first): shape (6, len(t))."""
    return np.array([np.polyval(np.polyder(np.asarray(coef, float), o), t) for o in range(N_ORD)])


def sin_jet(w, t, phase=0.0):
    """sin(w t + phase) and five derivatives: each derivative multiplies by w and advances the phase by 90 degrees."""
    return np.array([w**o * np.sin(w * t + phase + o * np.pi / 2) for o in range(N_ORD)])


def product_jet(a, b):
    """Derivatives of a product by Leibniz' rule: (ab)^(n) = sum_j C(n, j) a^(j) b^(n-j)."""
    return np.array([sum(comb(n, j) * a[j] * b[n - j] for j in range(n + 1)) for n in range(N_ORD)])


def _smoothstep(t, tb, coef, after):
    """Polynomial in s = t/tb on [0, tb], zero before it and `after` (a jet) beyond it."""
    scaled = poly_jet(coef, t / tb) / tb ** np.arange(N_ORD)[:, None]
    return np.where(t < 0, 0.0, np.where(t < tb, scaled, after))


def fade_jet(t, tb):
    """S7(t/tb) = 35 s^4 - 84 s^5 + 70 s^6 - 20 s^7, rising from 0 to 1 with zero 1st-3rd derivatives at both ends
    (entry 08, section 5: the figure-8 is "faded in")."""
    one = np.zeros((N_ORD, len(t))); one[0] = 1.0
    return _smoothstep(t, tb, [-20, 70, -84, 35, 0, 0, 0, 0], one)


class Plan:
    """A hover point p0 = (x, y, z, psi) plus a motion about it."""

    def __init__(self, p0=(0.0, 0.0, 1.0, 0.0)):
        self.p0 = np.asarray(p0, float)

    def _motion(self, t):
        return np.zeros((N_ORD, N_OUT, len(t)))

    def flat(self, t):
        """Array (len(t), 6, 4) of the plan and its derivatives at the times t."""
        t = np.atleast_1d(np.asarray(t, float))
        out = np.moveaxis(self._motion(t), 2, 0)
        out[:, 0] += self.p0
        return out


class Hover(Plan):
    """Constant position and yaw (entry 04): every derivative is zero."""


class Step(Plan):
    """Set-point jump at t_step. It carries no derivatives, as a planner supplies none for a jump (entry 08, s.5)."""

    def __init__(self, delta, t_step, **kw):
        super().__init__(**kw)
        self.delta, self.t_step = np.asarray(delta, float), t_step

    def _motion(self, t):
        out = np.zeros((N_ORD, N_OUT, len(t)))
        # Half a nanosecond of tolerance, so that k*dt rounding cannot move the jump by one sample.
        out[0] = self.delta[:, None] * (t >= self.t_step - 5e-10)
        return out


class Line(Plan):
    """Constant speed along +x, entered smoothly over tb: the 1 m/s ramp of entry 08, section 5.

    The speed is V S7(t/tb), so the position is V tb (7 s^5 - 14 s^6 + 10 s^7 - 2.5 s^8), then V tb/2 + V (t - tb).
    """

    def __init__(self, speed, tb, **kw):
        super().__init__(**kw)
        self.speed, self.tb = speed, tb

    def _motion(self, t):
        after = poly_jet([1.0, -self.tb / 2], t)
        s = _smoothstep(t, self.tb, self.tb * np.array([-2.5, 10, -14, 7, 0, 0, 0, 0, 0]), after)
        out = np.zeros((N_ORD, N_OUT, len(t)))
        out[:, 0] = self.speed * s
        return out


class Circle(Plan):
    """Circle of the given radius, counter-clockwise from above, faded in over tb from p0, a point on the circle:
    x = F r sin(wt), y = F r (1 - cos(wt)). Constant yaw. Once F = 1 the centre is p0 + (0, r) and the speed r w."""

    def __init__(self, radius, period, tb, **kw):
        super().__init__(**kw)
        self.r, self.w, self.tb = radius, 2 * np.pi / period, tb

    def _motion(self, t):
        F = fade_jet(t, self.tb)
        one_minus_cos = -sin_jet(self.w, t, np.pi / 2)
        one_minus_cos[0] += 1.0
        out = np.zeros((N_ORD, N_OUT, len(t)))
        out[:, 0] = self.r * product_jet(F, sin_jet(self.w, t))
        out[:, 1] = self.r * product_jet(F, one_minus_cos)
        return out


class Figure8(Plan):
    """x = A sin(wt), y = (A/2) sin(2wt), faded in over tb (entry 08, section 5: A = 0.28 m, period 3 s, tb = 1.5 s)."""

    def __init__(self, amplitude, period, tb, **kw):
        super().__init__(**kw)
        self.A, self.w, self.tb = amplitude, 2 * np.pi / period, tb

    def _motion(self, t):
        F = fade_jet(t, self.tb)
        out = np.zeros((N_ORD, N_OUT, len(t)))
        out[:, 0] = self.A * product_jet(F, sin_jet(self.w, t))
        out[:, 1] = self.A / 2 * product_jet(F, sin_jet(2 * self.w, t))
        return out


class TiltedCircle(Plan):
    """A clockwise circle whose height rises and falls once per turn, faded in over tb: x = F r sin(wt),
    y = F r (cos(wt) - 1), z = F h sin(wt). The aggressive flight of Phase 4A, close to the thrust ceiling."""

    def __init__(self, radius, height, period, tb, **kw):
        super().__init__(**kw)
        self.r, self.height, self.w, self.tb = radius, height, 2 * np.pi / period, tb

    def _motion(self, t):
        F = fade_jet(t, self.tb)
        cos_minus_one = sin_jet(self.w, t, np.pi / 2)
        cos_minus_one[0] -= 1.0
        turn = product_jet(F, sin_jet(self.w, t))
        out = np.zeros((N_ORD, N_OUT, len(t)))
        out[:, 0], out[:, 1], out[:, 2] = self.r * turn, self.r * product_jet(F, cos_minus_one), self.height * turn
        return out


KINDS = {"hover": Hover, "step": Step, "line": Line, "circle": Circle, "figure8": Figure8, "tilted_circle": TiltedCircle}


def make_plan(kind, **kw):
    """Plan from a configuration table: kind is a key of KINDS, the rest are that class's arguments."""
    return KINDS[kind](**kw)
