"""Phase 4A-2: what the new faults add to the linear prediction (phase4a_predict.py), and their delay margins.

Effect holds the faults of entry 07, sections 11 and 12, as changes of the vehicle: offset of the centre of mass, one
thrust factor per rotor (on the command), a factor on the inertia, and a wind force. The deviation of the vehicle is
taken from the exact motion of the NOMINAL vehicle. Forces and torques are exact; only the rotation is linear.
"""
from dataclasses import dataclass
from unittest import mock

import numpy as np

from phase3_common import CONFIG, NominalMPC, P, design_from
from src import loop_analysis
from src.faults import inertia_about_com
from src.linear_model import continuous
from src.mixer import M

I_INV = np.linalg.inv(P.I_full)


@dataclass(frozen=True)
class Effect:
    offset: tuple = (0.0, 0.0)              # m, forward and left
    rotors: tuple = (1.0, 1.0, 1.0, 1.0)    # delivered / commanded thrust
    inertia: float = 1.0
    wind: float = 0.0                       # force along +y, in weights
    wind_hz: float = 0.0                    # 0: steady, otherwise wind sin(2 pi wind_hz t)

    @property
    def r(self):
        return np.array([*self.offset, 0.0])

    @property
    def I(self):
        return inertia_about_com(self.offset, self.inertia * P.I_full)

    def force(self, t):
        """Wind [N], world axes."""
        return np.array([0, self.wind * P.m * P.g * (np.sin(2 * np.pi * self.wind_hz * t) if self.wind_hz else 1.0), 0])

    def seen(self, x):
        """State (deviation from hover) of the geometric centre, from that of the centre of mass."""
        if not self.r.any():
            return x
        y, R = x.copy(), turn(x[6:9])
        y[:3] -= R @ self.r
        y[3:6] -= R @ np.cross(x[9:12], self.r)
        return y

    def spin(self, f, w):
        """Angular acceleration of this vehicle minus that of the nominal one, at the same rotor thrusts f [N]."""
        tau = M[1:] @ f
        twist = -np.cross(self.r, [0, 0, f.sum()])
        return (np.linalg.solve(self.I, tau + twist - np.cross(w, self.I @ w)) - I_INV @ (tau - np.cross(w, P.I_full @ w)))

    def linear(self):
        """(A, B) of the vehicle at hover, position and velocity those of the geometric centre."""
        A, B = continuous(P.tau_m, P.m, self.I)
        twist = np.outer([-self.r[1], self.r[0], 0], np.ones(4))
        A[9:12, 12:16] = np.linalg.solve(self.I, M[1:] + twist)
        r = self.r
        A[3:6] += np.array([[0, -r[2], r[1]], [r[2], 0, -r[0]], [-r[1], r[0], 0]]) @ A[9:12]      # -(w' x r) = r x w'
        B[12:16] = np.diag(self.rotors) / P.tau_m
        return A, B

    def with_loop(self, function, **options):
        """A function of src.loop_analysis, with this vehicle in place of the nominal one."""
        A, B = self.linear()
        with mock.patch.object(loop_analysis, "continuous", lambda *_: (A, B)):
            return float(function(NominalMPC(design_from(CONFIG)), **options))

    def margin(self):
        """Extra injected delay [ms] the loop can still take, as in phase4a_margin.py: hover, continuous time, no limit active."""
        return 1e3 * self.with_loop(loop_analysis.delay_margin, upper=0.06)


def turn(th):
    """Rotation matrix of a rotation vector (Rodrigues)."""
    a = np.linalg.norm(th)
    K = np.array([[0, -th[2], th[1]], [th[2], 0, -th[0]], [-th[1], th[0], 0]])
    return np.eye(3) + np.sinc(a / np.pi) * K + 0.5 * np.sinc(a / 2 / np.pi)**2 * K @ K


if __name__ == "__main__":
    q = 1 / 2**0.5
    for name, e in {"no fault": Effect(), **{f"offset {v} mm": Effect((v / 1e3, 0)) for v in (0.5, 1, 2, 3)},
                    **{f"offset {v} mm diagonal": Effect((v * q / 1e3, v * q / 1e3)) for v in (1, 2)},
                    "battery 90 %": Effect(rotors=(0.9,) * 4), "battery 80 %": Effect(rotors=(0.8,) * 4),
                    "rotor 95 %": Effect(rotors=(0.95, 1, 1, 1)), "rotor 90 %": Effect(rotors=(0.9, 1, 1, 1)),
                    "inertia x0.7": Effect(inertia=0.7), "inertia x1.3": Effect(inertia=1.3)}.items():
        print(f"{name:26s} growth without delay {e.with_loop(loop_analysis.growth_rate):+.2f} 1/s, margin {e.margin():.2f} ms")
