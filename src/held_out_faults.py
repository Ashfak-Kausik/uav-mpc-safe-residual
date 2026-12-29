"""TEST-ONLY faults (notebook entry 07, section 12; decisions.md, 2026-12-29), in the simulated plant only.

NEVER used for training, tuning or choosing a threshold. They exist to test what happens when something new appears.
Kept apart from src/faults.py on purpose:
  a HeldOutFault is not a Fault, and src/faults.py refuses it;
  the list is handed out only to a caller that names one of the two allowed PURPOSES;
  tests/test_held_out_faults.py fails if any other file of src/ or experiments/ mentions this module.
"""
from dataclasses import dataclass

import numpy as np

from . import params as P
from .closed_loop import fly
from .sim_mujoco import BODY, MujocoSim

PURPOSES = ("uncorrected baseline", "final evaluation")


@dataclass(frozen=True)
class HeldOutFault:
    """The defaults are "no fault"."""
    wind: float = 0.0                       # side force along world +y, in weights m g
    wind_hz: float = 0.0                    # 0: steady; otherwise the force is wind * sin(2 pi wind_hz t)
    rotors: tuple = (1.0, 1.0, 1.0, 1.0)    # thrust each rotor settles at, over the commanded one
    inertia: float = 1.0                    # factor on the whole inertia matrix

    def __post_init__(self):
        if self.inertia <= 0 or len(self.rotors) != 4 or not all(0 < r <= 1 for r in self.rotors) or self.wind_hz < 0:
            raise ValueError(f"not a fault of entry 07, section 12: {self}")

    def force(self, t):
        """Wind force on the centre of mass [N], world axes."""
        return np.array([0.0, self.wind * P.m * P.g * (np.sin(2 * np.pi * self.wind_hz * t) if self.wind_hz else 1.0), 0.0])


_LIST = {"wind 3.5 %": HeldOutFault(wind=0.035), "wind 7 %": HeldOutFault(wind=0.07), "gust 7 %, 1 Hz": HeldOutFault(wind=0.07, wind_hz=1.0),
         "battery 90 %": HeldOutFault(rotors=(0.9,) * 4), "battery 80 %": HeldOutFault(rotors=(0.8,) * 4),
         "one rotor 95 %": HeldOutFault(rotors=(0.95, 1.0, 1.0, 1.0)), "one rotor 90 %": HeldOutFault(rotors=(0.9, 1.0, 1.0, 1.0)),
         "inertia x0.7": HeldOutFault(inertia=0.7), "inertia x1.3": HeldOutFault(inertia=1.3)}


def held_out_faults(purpose):
    """{name: fault}. Only for the two allowed purposes; training, tuning and thresholds are not among them."""
    if purpose not in PURPOSES:
        raise PermissionError(f"the test-only faults may be loaded only for {PURPOSES}, not for {purpose!r}")
    return dict(_LIST)


class HeldOutSim(MujocoSim):
    """MujocoSim with one test-only fault."""

    def __init__(self, x0=None, fault=HeldOutFault(), h=P.h):
        super().__init__(x0, h, inertia=fault.inertia * P.I_full)
        self.fault, self.rotors, self.body = fault, np.array(fault.rotors), self.model.body(BODY).id

    def step(self, f_cmd):
        if self.fault.wind:                 # a world-frame force, held over the step at its mid-step value
            self.data.xfrc_applied[self.body, :3] = self.fault.force(self.data.time + self.h / 2)
        return super().step(f_cmd if self.fault.rotors == (1.0,) * 4 else self.rotors * f_cmd)


def fly_held_out(mpc, plan, duration, fault, x0, h=P.h, **options):
    """closed_loop.fly on the plant with a test-only fault. The controller does not know about it."""
    return fly(mpc, HeldOutSim(x0, fault, h), plan, duration, **options)
