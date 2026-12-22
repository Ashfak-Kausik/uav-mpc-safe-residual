"""Actuation plumbing of the MuJoCo interface, verified against notebook entries 00 to 05.

Entry 00 asks for tests that would fail under the wrong assumption, so wherever a frame or a sign is confirmed, the
alternative is also shown to be wrong. Run from the repository root: python -m pytest -v
"""
import mujoco
import numpy as np
import pytest

from src import params as P
from src.mixer import thrusts_from_wrench, wrench_from_thrusts
from src.plant import (POS, QUAT, RATE, THRUST, VEL, hover_state, lag_update, rigid_body_rate, step, step_interface)
from src.rotation import quat_mul, quat_rate, rotation_matrix
from src.sim_mujoco import BODY, MujocoSim, build_model, load_spec

SEED = 20261222
HOVER = np.full(4, P.f_hover)


def random_state(rng):
    """Arbitrary attitude, moving and rotating, uneven thrusts: no frame or sign error can hide in a symmetry."""
    q = rng.normal(size=4)
    return np.concatenate([rng.uniform(-1, 1, 3), rng.uniform(-2, 2, 3), q / np.linalg.norm(q),
                           rng.uniform(-5, 5, 3), rng.uniform(P.f_min, P.f_max, 4)])


def tilted(axis, angle):
    """Hover state rotated by angle about a body axis (entry 00: q = (cos, n sin) of the half angle)."""
    x = hover_state()
    x[QUAT] = np.r_[np.cos(angle / 2), np.sin(angle / 2) * np.eye(3)[axis]]
    return x


def fly(x0, f_cmd, n):
    sim = MujocoSim(x0)
    for _ in range(n):
        sim.step(f_cmd)
    return sim.state()


def xfrc_acceleration(model, x, force, torque):
    """(linear, body angular) acceleration under xfrc_applied alone, from rest at the attitude of x."""
    data = mujoco.MjData(model)
    data.qpos[3:7] = x[QUAT]
    data.xfrc_applied[model.body(BODY).id] = np.r_[force, torque]
    mujoco.mj_forward(model, data)
    return data.qacc[:3].copy(), data.qacc[3:6].copy()


# --- the overrides -------------------------------------------------------------------------------------------------

def test_model_overrides():
    m = MujocoSim().model
    assert m.opt.timestep == 0.001 and m.opt.integrator == mujoco.mjtIntegrator.mjINT_RK4
    assert np.array_equal(m.opt.gravity, [0, 0, -P.g])
    assert m.opt.density == 0 and m.opt.viscosity == 0
    b = m.body(BODY)
    R = rotation_matrix(b.iquat)                               # principal axes in the body frame
    assert b.mass[0] == P.m and np.array_equal(b.ipos, np.zeros(3))
    assert np.allclose(R @ np.diag(b.inertia) @ R.T, P.I_full, rtol=0, atol=1e-18)
    assert not m.actuator_ctrllimited.any() and not m.actuator_forcelimited.any()


def test_stock_model_traps():
    """Why each override is needed: the unmodified model has inverted moments, a 2 ms step and its own air drag."""
    m = load_spec().compile()
    d = mujoco.MjData(m)
    assert m.opt.timestep == 0.002
    for axis, name in enumerate(["x_moment", "y_moment", "z_moment"]):
        mujoco.mj_resetData(m, d)
        d.actuator(name).ctrl = 1.0
        mujoco.mj_forward(m, d)
        assert d.qacc[3 + axis] < 0                            # positive control, negative moment (entry 01)
    mujoco.mj_resetData(m, d)
    d.qvel[0] = 2.0
    mujoco.mj_forward(m, d)
    print(f"stock fluid drag at 2 m/s: {d.qfrc_passive[0]:.4f} N = {-d.qfrc_passive[0] / (P.m * P.g):.1%} of weight")
    assert d.qfrc_passive[0] < -0.01


# --- xfrc_applied: frame and point (entry 05, "Applying the wrench") ---------------------------------------------

def test_xfrc_applied_is_a_world_frame_wrench():
    rng = np.random.default_rng(SEED)
    model = MujocoSim().model
    for _ in range(20):
        x = random_state(rng)
        R = rotation_matrix(x[QUAT])
        torque, force = rng.uniform(-1e-3, 1e-3, 3), rng.uniform(-0.3, 0.3, 3)
        lin, ang = xfrc_acceleration(model, x, force, torque)
        assert np.allclose(lin, force / P.m - [0, 0, P.g], rtol=0, atol=1e-10)
        assert np.allclose(ang, np.linalg.solve(P.I_full, R.T @ torque), rtol=0, atol=1e-10)    # world frame
        assert not np.allclose(ang, np.linalg.solve(P.I_full, torque), rtol=0, atol=1e-1)       # not body frame


def test_xfrc_applied_force_acts_at_the_centre_of_mass():
    """With the centre of mass moved 1 cm off the origin, a force through the origin would spin the body."""
    spec = load_spec()
    spec.body(BODY).ipos = [0.01, 0, 0]
    lin, ang = xfrc_acceleration(spec.compile(), hover_state(), [0, 0, 0.3], [0, 0, 0])
    assert np.allclose(ang, 0, atol=1e-9)
    assert lin[2] == pytest.approx(0.3 / 0.027 - 9.81)


# --- state mapping (entry 00, "Matching the simulator and the vehicle") --------------------------------------------

def test_state_round_trip():
    x = random_state(np.random.default_rng(SEED))
    assert np.array_equal(MujocoSim(x).state(), x)


def test_state_frames():
    """World velocity, scalar-first body-to-world quaternion, body angular velocity: each against its alternative."""
    rng = np.random.default_rng(SEED)
    h = 1e-6                                                   # finite difference, so accelerations drop out
    for _ in range(20):
        x = random_state(rng)
        R = rotation_matrix(x[QUAT])
        sim = MujocoSim(x, h)
        mujoco.mj_forward(sim.model, sim.data)
        assert np.allclose(sim.data.body(BODY).xmat.reshape(3, 3), R, rtol=0, atol=1e-14)
        dx = (sim.step(x[THRUST]) - x) / h
        assert np.allclose(dx[POS], x[VEL], rtol=0, atol=1e-3)
        assert not np.allclose(dx[POS], R @ x[VEL], rtol=0, atol=1e-1)
        world_rate = 0.5 * quat_mul(np.r_[0, x[RATE]], x[QUAT])
        assert np.allclose(dx[QUAT], quat_rate(x[QUAT], x[RATE]), rtol=0, atol=1e-2)
        assert not np.allclose(dx[QUAT], world_rate, rtol=0, atol=1e-1)


def test_free_joint_tracks_the_body_origin_and_the_interface_refuses_an_offset_centre_of_mass():
    """Entry 00's caveat is real: with an offset, a free-spinning body's reported position is not ballistic."""
    spec = load_spec()
    spec.option.density = spec.option.viscosity = 0
    spec.body(BODY).ipos = [0.01, 0, 0]
    m = spec.compile()
    d = mujoco.MjData(m)
    d.qvel[5] = 10.0                                           # yaw rate; the centre of mass then moves at w x r
    mujoco.mj_forward(m, d)
    assert d.qacc[0] == pytest.approx(10.0**2 * 0.01)          # the origin circles the centre of mass
    with pytest.raises(ValueError, match="centre of mass"):
        spec = load_spec()
        spec.body(BODY).ipos = [0.01, 0, 0]
        build_model(spec)


# --- the wrench we apply -------------------------------------------------------------------------------------------

def test_wrench_gives_the_notebook_accelerations_at_any_attitude():
    """T along b3 = R e3 in the world, tau in the body frame, gyroscopic term included (entries 02 and 03)."""
    rng = np.random.default_rng(SEED)
    for _ in range(50):
        x = random_state(rng)
        sim = MujocoSim(x)
        sim.data.ctrl[:] = wrench_from_thrusts(x[THRUST])
        mujoco.mj_forward(sim.model, sim.data)
        expected = rigid_body_rate(x[:13], x[THRUST])
        assert np.allclose(sim.data.qacc[:3], expected[VEL], rtol=0, atol=1e-10)
        assert np.allclose(sim.data.qacc[3:6], expected[RATE], rtol=0, atol=1e-9)


@pytest.mark.parametrize("axis, column, component, sign, meaning", [
    (0, 1, 2, +1, "positive roll torque: left side up"),
    (1, 0, 2, -1, "positive pitch torque: nose down"),
    (2, 0, 1, +1, "positive yaw torque: nose left"),
])
def test_moment_signs(axis, column, component, sign, meaning):
    """Entry 01's sign table through the whole chain. R[:, 0] is the nose and R[:, 1] the left side, in the world."""
    tau = np.zeros(3)
    tau[axis] = 1e-5
    x = fly(hover_state(), thrusts_from_wrench(np.r_[P.m * P.g, tau]), 200)
    assert x[RATE][axis] > 0, meaning
    assert sign * rotation_matrix(x[QUAT])[component, column] > 1e-3, meaning


@pytest.mark.parametrize("rotor, signs", [
    (0, (+1, -1, +1)),      # rotor 1 front-left,  clockwise         (Crazyflie M4)
    (1, (+1, +1, -1)),      # rotor 2 back-left,   counter-clockwise (M3)
    (2, (-1, +1, +1)),      # rotor 3 back-right,  clockwise         (M2)
    (3, (-1, -1, -1)),      # rotor 4 front-right, counter-clockwise (M1)
])
def test_motor_order(rotor, signs):
    """One rotor above hover, commanded through the chain. The three signs are unique to its corner and spin."""
    f_cmd = HOVER.copy()
    f_cmd[rotor] += 0.01
    sim = MujocoSim()
    x = sim.step(f_cmd)
    torque = P.I_full @ x[RATE] / P.h                          # the full inertia couples the axes, so compare torque
    assert tuple(np.sign(torque)) == signs
    lever = (x[THRUST] - P.f_hover)[rotor] * np.array([P.a, P.a, P.c_tf])
    assert np.allclose(torque, signs * lever, rtol=1e-3)
    assert x[VEL][2] > 0


# --- command and watch (entries 02 and 04) -------------------------------------------------------------------------

def test_hover_holds_position():
    x0 = hover_state((0.3, -0.2, 1.0))
    assert np.max(np.abs(fly(x0, HOVER, 10000) - x0)) < 1e-11


def test_positive_pitch_accelerates_forward():
    x = fly(tilted(1, 0.05), HOVER, 200)
    assert x[0] == pytest.approx(0.5 * P.g * np.sin(0.05) * 0.2**2, rel=1e-9) and abs(x[1]) < 1e-12


def test_positive_roll_accelerates_right():
    x = fly(tilted(0, 0.05), HOVER, 200)
    assert x[1] == pytest.approx(-0.5 * P.g * np.sin(0.05) * 0.2**2, rel=1e-9) and abs(x[0]) < 1e-12


def test_extra_collective_climbs():
    x = fly(hover_state(), 1.1 * HOVER, 200)
    assert x[2] > 0.001 and x[5] > 0 and np.max(np.abs(x[:2])) < 1e-12


# --- agreement with the reference plant ----------------------------------------------------------------------------

def test_agrees_with_reference_plant():
    """One second of changing commands, off level and rotating, against plant.step_interface.

    Regression test. The gap is 9e-12, the difference between two RK4 integrators. Do not loosen the tolerance towards
    the 0.2 mm of the lag splitting (entry 05): both sides run the same splitting, so it cancels here.
    """
    rng = np.random.default_rng(SEED)
    x = hover_state((0.0, 0.0, 1.0))
    x[RATE] = [2.0, -1.5, 3.0]
    sim = MujocoSim(x)
    gap = drift = 0.0
    for f_cmd in P.f_hover + rng.uniform(-0.02, 0.02, size=(100, 4)):      # one command per 10 ms period
        for _ in range(10):
            x, _ = step_interface(x, f_cmd)
            y = sim.step(f_cmd)
        gap = max(gap, np.max(np.abs(y - x)))
        drift = max(drift, abs(np.linalg.norm(y[QUAT]) - 1))
    tilt = np.degrees(np.arccos(rotation_matrix(x[QUAT])[2, 2]))
    print(f"largest gap to step_interface over 1 s: {gap:.1e}; final tilt {tilt:.0f} deg, |w| {np.linalg.norm(x[RATE]):.1f}")
    assert gap < 1e-10 and drift < 1e-14


def order_check(lag_active):
    """Global 17-state error of MujocoSim at T = 0.2 s for h = 4, 2, 1 ms, on the rollout of entry 05's order check.

    The reference is plant.step at 0.1 ms: RK4 on all 17 states, so it has no lag splitting.
    """
    f_cmd = P.f_hover + 0.01 * np.array([1.0, -0.5, 0.8, -0.3])
    x0 = hover_state()
    x0[RATE] = [2.0, -1.5, 3.0]
    if not lag_active:
        x0[THRUST] = f_cmd                                     # delivered = commanded: the lag has nothing to do

    def end(h, stepper):
        x = x0
        for _ in range(round(0.2 / h)):
            x = stepper(x)
        return x

    ref = end(1e-4, lambda x: step(x, f_cmd, 1e-4)[0])
    errors = []
    for h in (4e-3, 2e-3, 1e-3):
        sim = MujocoSim(x0, h)
        errors.append(np.linalg.norm(end(h, lambda _: sim.step(f_cmd)) - ref))
    e4, e2, e1 = errors
    print(f"lag active: {lag_active}; error 4/2/1 ms: {e4:.3e} {e2:.3e} {e1:.3e}, ratios {e4 / e2:.2f} {e2 / e1:.2f}")
    return errors


def test_mujoco_rk4_is_fourth_order():
    """Entry 05, "Order check on MuJoCo", (a): constant delivered thrusts, so only MuJoCo's integrator is measured."""
    e4, e2, e1 = order_check(lag_active=False)
    assert 15 < e4 / e2 < 17 and 15 < e2 / e1 < 17
    assert np.allclose([e4, e2, e1], [4.3e-10, 2.7e-11, 1.7e-12], rtol=0.05)


def test_timing_chain_is_first_order():
    """Entry 05, "Order check on MuJoCo", (b): the lag splitting makes the whole chain first order, by design."""
    e4, e2, e1 = order_check(lag_active=True)
    assert 1.9 < e4 / e2 < 2.1 and 1.9 < e2 / e1 < 2.1
    assert np.allclose([e4, e2, e1], [1.87e-2, 9.41e-3, 4.72e-3], rtol=0.01)


def test_xfrc_applied_would_cost_first_order_accuracy():
    """The reason the interface uses the actuators: a world-frame wrench is held while the body turns."""
    def gap(h, use_xfrc):
        x = hover_state()
        x[RATE] = [2.0, -1.5, 3.0]
        f_cmd = P.f_hover + 0.01 * np.array([1.0, -0.5, 0.8, -0.3])        # the rollout of entry 05
        sim = MujocoSim(x, h)
        for _ in range(round(0.5 / h)):
            if use_xfrc:
                sim.f = lag_update(sim.f, f_cmd, h)
                wrench, R = wrench_from_thrusts(sim.f), rotation_matrix(sim.data.qpos[3:7])
                sim.data.xfrc_applied[sim.model.body(BODY).id] = np.r_[wrench[0] * R[:, 2], R @ wrench[1:]]
                mujoco.mj_step(sim.model, sim.data)
            else:
                sim.step(f_cmd)
            x, _ = step_interface(x, f_cmd, h)
        return np.linalg.norm(sim.state()[POS] - x[POS])
    x2, x1, a1 = gap(2e-3, True), gap(1e-3, True), gap(1e-3, False)
    print(f"position gap at 0.5 s: xfrc_applied 2 ms {x2:.2e}, 1 ms {x1:.2e}; actuators 1 ms {a1:.1e} m")
    assert 1.9 < x2 / x1 < 2.1 and x1 > 1e-3 and a1 < 1e-11


def test_deterministic():
    f_cmd = P.f_hover + np.array([0.01, -0.005, 0.008, -0.003])
    assert np.array_equal(fly(hover_state(), f_cmd, 500), fly(hover_state(), f_cmd, 500))
