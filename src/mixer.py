"""Rotor-to-wrench map and its closed-form inverse (notebook entry 01, "The rotor-to-wrench map").

Rotor order (entry 01, counter-clockwise from above): 1 front-left, 2 back-left, 3 back-right, 4 front-right.
In Crazyflie numbering these are M4, M3, M2, M1. Wrench = (T, tau_x, tau_y, tau_z), torques in the body frame;
positive tau_y is nose down.
"""
import numpy as np

from . import params as P

# Entry 01, matrix M: (T, tau) = M f.
M = np.array([[1, 1, 1, 1],
              [P.a, P.a, -P.a, -P.a],
              [-P.a, P.a, P.a, -P.a],
              [P.c_tf, -P.c_tf, P.c_tf, -P.c_tf]])


def wrench_from_thrusts(f):
    """(T, tau_x, tau_y, tau_z) = M f for the four delivered rotor thrusts (entry 01, matrix M)."""
    return M @ f


def thrusts_from_wrench(wrench):
    """Closed-form f = M^{-1} (T, tau) (entry 01, the expressions for f_1 to f_4).

    The rotor limits are not applied: whether the result lies in [f_min, f_max] is entry 01's admissibility test.
    """
    T, tx, ty, tz = wrench
    t, x, y, z = T / 4, tx / (4 * P.a), ty / (4 * P.a), tz / (4 * P.c_tf)
    return np.array([t + x - y + z,
                     t + x + y - z,
                     t - x + y + z,
                     t - x - y - z])
