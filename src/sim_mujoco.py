"""MuJoCo simulator interface (notebook entry 05, "Simulator versus controller timing"; entry 01, "How the
simulators differ from this model").

The rigid body is MuJoCo's; everything between the command and the body wrench is ours. Each 1 ms step:
  exact motor lag -> mixer M -> (T, tau) in the body frame -> one MuJoCo RK4 step.
The state is the 17-vector of src/plant.py, and the chain is that of plant.step_interface, which this must match.

What is overridden in the Menagerie Crazyflie, and why:
  mass, inertia  the model has 27 g and MIT's diagonal inertia; we use the committed values, full matrix (entry 01).
  timestep       the model leaves MuJoCo's 2 ms default; we use h = 1 ms (entry 05). RK4 is set explicitly.
  actuators      the model's moment gears are -1e-5 and its ranges arbitrary (entry 01). We re-gear the same four
                 to +1 with no limits, so ctrl = (T, tau_x, tau_y, tau_z) in N and N m along the body axes.
  fluid          the model sets an air density and viscosity, which makes MuJoCo add its own drag. The nominal plant
                 has none (entry 02), and drag is an injected mismatch with its own model (entry 07), so it is off.

Why re-geared actuators and not xfrc_applied: xfrc_applied is a world-frame wrench, so it has to be rotated by R(q)
once per step and then stays fixed in the world while the body turns through the RK4 stages. That is a first-order
error (1.8 mm after 0.5 s in the rollout of entry 05). The actuators turn with the body at every stage.
tests/test_sim_mujoco.py measures both.

Not modelled here: drag (entry 07); injected delay, which src/closed_loop.py applies in front of this interface; and
clipping, which the controller side does. A mass error is set through the mass argument.
"""
import pathlib

import mujoco
import numpy as np

from . import params as P
from .mixer import wrench_from_thrusts
from .plant import POS, QUAT, RATE, THRUST, VEL, hover_state, lag_update

MODEL_XML = (pathlib.Path(__file__).resolve().parents[1]
             / "third_party" / "mujoco_menagerie" / "bitcraze_crazyflie_2" / "cf2.xml")
BODY = "cf2"
# Actuator name -> gear (force, torque) in the frame of the site at the body origin. The order is that of the wrench.
GEARS = {"body_thrust": [0, 0, 1, 0, 0, 0],
         "x_moment": [0, 0, 0, 1, 0, 0],
         "y_moment": [0, 0, 0, 0, 1, 0],
         "z_moment": [0, 0, 0, 0, 0, 1]}


def load_spec():
    """The unmodified Menagerie model, as an editable specification."""
    return mujoco.MjSpec.from_file(str(MODEL_XML))


def build_model(spec, h=P.h, mass=P.m, inertia=P.I_full):
    """Apply our overrides to the Menagerie specification and compile it.

    mass and inertia default to the committed plant. Another mass is entry 07's mass error, a point mass at the centre
    of mass, which leaves the inertia unchanged (entry 07, section 5).
    """
    spec.option.timestep = h
    spec.option.integrator = mujoco.mjtIntegrator.mjINT_RK4
    spec.option.gravity = [0, 0, -P.g]
    spec.option.density = 0
    spec.option.viscosity = 0
    # By default MuJoCo silently resets a diverged simulation to its initial state. Let it diverge visibly.
    spec.option.disableflags |= mujoco.mjtDisableBit.mjDSBL_AUTORESET

    body, I = spec.body(BODY), inertia
    body.mass = mass
    body.inertia = [0, 0, 0]                 # cleared, because MuJoCo accepts either a diagonal or a full matrix
    body.fullinertia = [I[0, 0], I[1, 1], I[2, 2], I[0, 1], I[0, 2], I[1, 2]]

    for name, gear in GEARS.items():
        actuator = spec.actuator(name)
        actuator.gear = gear
        actuator.ctrllimited = mujoco.mjtLimited.mjLIMITED_FALSE

    model = spec.compile()
    if [model.actuator(i).name for i in range(model.nu)] != list(GEARS):
        raise ValueError("the model's actuators are not (T, tau_x, tau_y, tau_z) in this order")
    if np.any(model.body(BODY).ipos != 0):
        # Entry 00: the free joint tracks the body origin, which is our p and v only if it is the centre of mass.
        raise ValueError("the centre of mass is not at the body origin (entry 00, assumption 2)")
    return model


class MujocoSim:
    """The Crazyflie in MuJoCo, driven by the four commanded rotor thrusts."""

    def __init__(self, x0=None, h=P.h, mass=P.m, inertia=P.I_full):
        self.h = h
        self.model = build_model(load_spec(), h, mass, inertia)
        self.data = mujoco.MjData(self.model)
        self.reset(hover_state() if x0 is None else x0)

    def reset(self, x):
        """Set the full 17-state x, delivered rotor thrusts included."""
        mujoco.mj_resetData(self.model, self.data)
        self.data.qpos[:3], self.data.qpos[3:7] = x[POS], x[QUAT]
        self.data.qvel[:3], self.data.qvel[3:6] = x[VEL], x[RATE]
        self.f = np.array(x[THRUST], dtype=float)

    def state(self):
        """The 17-state of src/plant.py. No conversion is needed, only reordering (entry 00, "Matching the simulator")."""
        qpos, qvel = self.data.qpos, self.data.qvel
        return np.concatenate([qpos[:3], qvel[:3], qpos[3:7], qvel[3:6], self.f])

    def step(self, f_cmd):
        """One plant step of h under the commanded thrusts f_cmd (entry 05, timing steps 4b to 4d). Returns the state."""
        self.f = lag_update(self.f, f_cmd, self.h)
        self.data.ctrl[:] = wrench_from_thrusts(self.f)
        mujoco.mj_step(self.model, self.data)
        return self.state()
