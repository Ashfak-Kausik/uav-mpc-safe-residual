"""The five training faults of notebook entry 07, in the simulated plant only. The controller never sees anything here.

Order of the actuator chain (entry 07, section 1), repeated every plant step:
  clipped command -> one-period computation delay (modelled by the MPC, src/closed_loop.py) -> injected delay
  (plant only, the buffer of src/closed_loop.py) -> motor lag -> mixer -> rigid body with rotor drag and true mass.

The fifth is the centre-of-mass offset (section 11): the state, and so the tracked point, stays that of the geometric centre.
The test-only faults (section 12) are NOT here: see src/held_out_faults.py.

With no fault the simulator is src/sim_mujoco.MujocoSim, step for step and bit for bit.
"""
from dataclasses import dataclass

import mujoco
import numpy as np

from . import params as P
from .closed_loop import fly
from .mixer import wrench_from_thrusts
from .plant import lag_update
from .sim_mujoco import BODY, GEARS, MujocoSim, build_model, load_spec

# Rotor drag F = -R diag(d, d, d_z) R' v (entry 07, section 4), from Foerster (2015), Appendix A, as derived in entry 01
# and notebook/checks/params.py: 9.1785e-7 kg/rad times the sum of the rotor speeds, the hover speed of one rotor being
# read off his command-to-thrust and command-to-speed maps. An order of magnitude, identified on the Crazyflie 2.0.
_COMMAND = (-1.032633e-6 + np.sqrt(1.032633e-6**2 - 4 * 2.130295e-11 * (5.484560e-4 - P.f_hover))) / (2 * 2.130295e-11)
D_HOVER = 9.1785e-7 * 4 * (0.04076521 * _COMMAND + 380.8359)      # N s/m in-plane at hover, about 7.1e-3
DZ_OVER_DXY = 10.311 / 9.1785                           # vertical over in-plane coefficient
DRAG_ACTUATORS = ("drag_x", "drag_y", "drag_z")


@dataclass(frozen=True)
class Fault:
    """Severities of entry 07. The defaults are "no fault"."""
    mass: float = 1.0            # true mass / modelled mass: a point mass at the centre of mass, inertia unchanged
    drag: float = 0.0            # multiple of the physical rotor drag
    lag: float = 1.0             # true motor time constant / modelled one
    delay: float = 0.0           # s, injected delay, a whole number of plant steps
    lag_form: str = "thrust"     # "thrust": the MPC's own form. "speed": the lag acts on rotor speed (section 2)
    offset: tuple = (0.0, 0.0)   # m, centre of mass seen from the geometric centre: forward, left (section 11)

    def __post_init__(self):
        if self.mass <= 0 or self.drag < 0 or self.lag <= 0 or self.delay < 0 or self.lag_form not in ("thrust", "speed") \
                or len(self.offset) != 2:
            raise ValueError(f"not a fault of entry 07: {self}")


def speed_lag_update(f, f_cmd, h, tau):
    """Delivered thrusts after h when the lag acts on rotor speed (entry 07, section 2), exact for a held command.

    With W = rotor speed / hover speed: f = f_hover W^2 and tau W' = W_cmd - W. No thrust coefficient is needed.
    """
    w, w_cmd = np.sqrt(f / P.f_hover), np.sqrt(np.maximum(f_cmd, 0) / P.f_hover)
    return P.f_hover * (w + (1 - np.exp(-h / tau)) * (w_cmd - w))**2


def inertia_about_com(offset, inertia=P.I_full):
    """I_C = I_O - m (|r|^2 1 - r r'): parallel-axis theorem, the inertia about the geometric centre kept (entry 07, s.11)."""
    r = np.array([*offset, 0.0])
    return inertia - P.m * (r @ r * np.eye(3) - np.outer(r, r))


class FaultySim(MujocoSim):
    """MujocoSim with the mass, drag, lag and centre-of-mass offset of a fault. The injected delay is applied by fly_fault, in front of it."""

    def __init__(self, x0=None, fault=Fault(), h=P.h):
        if not isinstance(fault, Fault):
            raise TypeError("only the training faults of entry 07 fly here, not the test-only ones")
        super().__init__(x0, h, mass=fault.mass * P.m)
        self.fault = fault
        if fault.drag or any(fault.offset):
            x = self.state()
            self.model = _changed_model(h, fault)
            self.data = mujoco.MjData(self.model)
            self.reset(x)

    def drag_coefficients(self):
        """(d, d, d_z) [N s/m] along the body axes; proportional to the sum of the rotor speeds (entry 07, s.4)."""
        d = self.fault.drag * D_HOVER * np.sum(np.sqrt(np.maximum(self.f, 0) / P.f_hover)) / 4
        return np.array([d, d, d * DZ_OVER_DXY])

    def step(self, f_cmd):
        """One plant step, in the order of MujocoSim.step: lag, then the body under the end-of-step thrusts."""
        fault = self.fault
        if fault.lag_form == "speed":
            self.f = speed_lag_update(self.f, f_cmd, self.h, fault.lag * P.tau_m)
        elif fault.lag != 1.0:
            self.f = self.f + (1 - np.exp(-self.h / (fault.lag * P.tau_m))) * (f_cmd - self.f)
        else:
            self.f = lag_update(self.f, f_cmd, self.h)
        self.data.ctrl[:4] = wrench_from_thrusts(self.f)
        if fault.drag:
            # force = -d * velocity along the body axis. The coefficient is held over the step, like the thrusts; the
            # velocity and the axes are MuJoCo's own at every Runge-Kutta stage.
            self.model.actuator_biasprm[4:7, 2] = -self.drag_coefficients()
        mujoco.mj_step(self.model, self.data)
        return self.state()


def _changed_model(h, fault):
    """The simulator's model with an offset centre of mass, and with three body-fixed actuators that act as linear
    dampers along the body axes if there is drag.

    The body origin, whose position and velocity MuJoCo's free joint reports, stays the geometric centre. All actuators
    act at a site there, so MuJoCo itself works out the twist about the centre of mass and the lever terms."""
    spec = load_spec()
    build_model(spec, h, fault.mass * P.m)                               # applies every override of the nominal plant
    if any(fault.offset):
        body, I = spec.body(BODY), inertia_about_com(fault.offset)
        body.ipos = [*fault.offset, 0.0]
        body.fullinertia = [I[0, 0], I[1, 1], I[2, 2], I[0, 1], I[0, 2], I[1, 2]]
    drag_actuators = DRAG_ACTUATORS if fault.drag else ()
    site = spec.actuator("body_thrust").target
    for i, name in enumerate(drag_actuators):
        gear = [0.0] * 6
        gear[i] = 1.0
        spec.add_actuator(name=name, target=site, trntype=mujoco.mjtTrn.mjTRN_SITE, gear=gear,
                          gaintype=mujoco.mjtGain.mjGAIN_FIXED, gainprm=[0.0] * 10,
                          biastype=mujoco.mjtBias.mjBIAS_AFFINE, biasprm=[0.0] * 10,
                          ctrllimited=mujoco.mjtLimited.mjLIMITED_FALSE)
    model = spec.compile()
    if [model.actuator(i).name for i in range(model.nu)] != [*GEARS, *drag_actuators]:
        raise ValueError("the actuators are not the wrench followed by the drag")
    if np.abs(model.body(BODY).ipos - [*fault.offset, 0.0]).max() > 1e-15:
        raise ValueError("the centre of mass is not where the fault puts it")
    return model


def fly_fault(mpc, plan, duration, fault, x0, h=P.h, **options):
    """closed_loop.fly on the faulty plant. The controller gets the measured state, the time and the plan, as always."""
    return fly(mpc, FaultySim(x0, fault, h), plan, duration, delay=fault.delay, **options)
