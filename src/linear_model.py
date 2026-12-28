"""Linear hover model of the nominal MPC (notebook entries 04, 05, 06 section 2, and 08 section 2).

State, as deviations from hover (16): p(0:3), v(3:6), th = (roll, pitch, yaw)(6:9), w(9:12), f(12:16), with f the
delivered rotor thrusts. Input (4): commanded rotor thrusts minus f_hover. Signs (entry 00): positive roll lifts the
left side, positive pitch is nose down, so pitch > 0 accelerates towards +x and roll > 0 towards -y.
"""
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
