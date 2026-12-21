"""Nonlinear rigid-body plant with motor lag (notebook entries 00 to 05): the trusted baseline for MuJoCo.

State (17): p(0:3) world position, v(3:6) world velocity, q(6:10) unit quaternion, w(10:13) body angular velocity,
f(13:17) delivered rotor thrusts. Input: the four commanded rotor thrusts f_cmd, held over a step.

Two ways to advance the state, both specified in entry 05:
  step            RK4 on all 17 states ("The plant clock"). Fourth order: this is the reference solution.
  step_interface  exact lag update, then RK4 on the 13 rigid-body states with the new thrusts held ("Simulator
                  versus controller timing", steps b to d). This is the chain our MuJoCo interface will run.
They differ at first order in h, because step_interface applies the end-of-step thrust over the whole step.
Compare MuJoCo with step_interface, and use step to judge how much the splitting itself costs.

Not modelled here: rotor drag, parameter mismatch and injected delay (entry 07). Commands are not clipped: the
controller side of the entry 05 timing chain applies the limits [f_min, f_max].
"""
import numpy as np

from . import params as P
from .mixer import wrench_from_thrusts
from .rotation import quat_rate, rotation_matrix

POS, VEL, QUAT, RATE, THRUST = slice(0, 3), slice(3, 6), slice(6, 10), slice(10, 13), slice(13, 17)

_I_INV = np.linalg.inv(P.I_full)


def hover_state(p=(0.0, 0.0, 0.0)):
    """17-state hover equilibrium at position p: level, at rest, each rotor at m g / 4 (entry 04; entry 02, T = m g)."""
    x = np.zeros(17)
    x[POS] = p
    x[6] = 1.0
    x[THRUST] = P.f_hover
    return x


def rigid_body_rate(s, f):
    """Rate of the 13 rigid-body states for delivered thrusts f (entry 03, "The full equations of motion").

    p_dot = v;  v_dot = (T/m) R(q) e3 - g e3 (entry 02);  q_dot = 1/2 q (x) [0, w];
    w_dot = I^{-1} (tau - w x (I w)), whose cross product is the airframe gyroscopic term (entry 03).
    """
    v, q, w = s[VEL], s[QUAT], s[RATE]
    wrench = wrench_from_thrusts(f)
    ds = np.empty(13)
    ds[POS] = v
    ds[VEL] = wrench[0] / P.m * rotation_matrix(q)[:, 2]
    ds[5] -= P.g
    ds[QUAT] = quat_rate(q, w)
    ds[RATE] = _I_INV @ (wrench[1:] - np.cross(w, P.I_full @ w))
    return ds


def lag_rate(f, f_cmd):
    """f_dot = (f_cmd - f) / tau_m, first-order lag on thrust (entry 01, "Motor lag in the nominal model"; Q1)."""
    return (f_cmd - f) / P.tau_m


def lag_update(f, f_cmd, h=P.h):
    """f + (1 - e^{-h/tau_m}) (f_cmd - f), exact for a command held over h (entry 05, timing step 4b)."""
    return f + (1 - np.exp(-h / P.tau_m)) * (f_cmd - f)


def plant_rate(x, f_cmd):
    """Rate of the full 17-state plant: rigid body plus motor lag (entry 03 with entry 01's actuator states)."""
    return np.concatenate([rigid_body_rate(x[:13], x[THRUST]), lag_rate(x[THRUST], f_cmd)])


def _rk4(rate, x, h):
    """One classical fourth-order Runge-Kutta step (entry 05, "The plant clock")."""
    k1 = rate(x)
    k2 = rate(x + h / 2 * k1)
    k3 = rate(x + h / 2 * k2)
    k4 = rate(x + h * k3)
    return x + h / 6 * (k1 + 2 * k2 + 2 * k3 + k4)


def _renormalise(x):
    """q <- q / |q| in place; returns |q| - 1 from before (entry 03, "Consequence 1": log it as a health metric)."""
    norm = np.linalg.norm(x[QUAT])
    x[QUAT] /= norm
    return norm - 1


def step(x, f_cmd, h=P.h):
    """Reference step: RK4 on all 17 states, then renormalise q (entry 05, "The plant clock").

    Returns (next state, quaternion norm drift before renormalisation).
    """
    x_next = _rk4(lambda s: plant_rate(s, f_cmd), x, h)
    return x_next, _renormalise(x_next)


def step_interface(x, f_cmd, h=P.h):
    """Interface step: exact lag, mixer, then RK4 on the rigid body with thrusts held (entry 05, timing steps 4b-4d).

    The delay buffer of step 4a is an injected mismatch (entry 07) and is not included. Returns the same as step.
    """
    f = lag_update(x[THRUST], f_cmd, h)
    x_next = np.concatenate([_rk4(lambda s: rigid_body_rate(s, f), x[:13], h), f])
    return x_next, _renormalise(x_next)
