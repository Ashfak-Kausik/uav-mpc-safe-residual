"""Quaternion algebra for the plant (notebook entries 00 and 03).

Convention, fixed in entry 00: Hamilton product, scalar part first, q maps body-frame vectors to world-frame
vectors, angular velocity is expressed in the body frame.
"""
import numpy as np


def quat_mul(p, q):
    """Hamilton product p (x) q, scalar first (entry 03, "Conventions": ij = k)."""
    p0, p1, p2, p3 = p
    q0, q1, q2, q3 = q
    return np.array([p0 * q0 - p1 * q1 - p2 * q2 - p3 * q3,
                     p0 * q1 + p1 * q0 + p2 * q3 - p3 * q2,
                     p0 * q2 - p1 * q3 + p2 * q0 + p3 * q1,
                     p0 * q3 + p1 * q2 - p2 * q1 + p3 * q0])


def rotation_matrix(q):
    """R(q), body to world, for a unit quaternion (entry 03, "The explicit rotation matrix R(q)").

    Its third column is b3, the thrust direction in the world frame.
    """
    q0, q1, q2, q3 = q
    return np.array([[1 - 2 * (q2**2 + q3**2), 2 * (q1 * q2 - q0 * q3), 2 * (q1 * q3 + q0 * q2)],
                     [2 * (q1 * q2 + q0 * q3), 1 - 2 * (q1**2 + q3**2), 2 * (q2 * q3 - q0 * q1)],
                     [2 * (q1 * q3 - q0 * q2), 2 * (q2 * q3 + q0 * q1), 1 - 2 * (q1**2 + q2**2)]])


def quat_rate(q, w):
    """q_dot = 1/2 q (x) [0, w] for body-frame w (entry 03, "Orientation kinematics").

    q on the left is what makes w a body-frame rate; a world-frame rate would multiply from the other side.
    """
    return 0.5 * quat_mul(q, np.array([0.0, w[0], w[1], w[2]]))
