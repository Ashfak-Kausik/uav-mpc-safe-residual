"""The nominal MPC against the notebook's own implementation, its optimality conditions and its limits (entries 06, 08).

Run: python -m pytest tests/test_nominal_mpc.py
"""
import pathlib
import sys

import numpy as np
import pytest

from src import params as P
from src.linear_model import (FEEDFORWARD, I_DIAG, NX, exact_motion, flatness_maps, lift_compensation,
                              planned_parts)
from src.loop_analysis import delay_margin, feedback_gain, growth_rate, spectral_radius, closed_loop_matrix
from src.nominal_mpc import MpcDesign, NominalMPC, heading_split, to_heading_frame
from src.plans import Figure8, Hover
from src.plant import QUAT, hover_state, plant_rate
from src.rotation import quat_mul, rotation_matrix

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parents[1] / "notebook" / "checks"))
import exactff08  # noqa: E402
import mpc06  # noqa: E402
import plant07  # noqa: E402
import realiz09  # noqa: E402
import ref08  # noqa: E402

SEED = 20261228
BY_SETTING = {setting: NominalMPC(MpcDesign(feedforward=setting)) for setting in FEEDFORWARD}
MPC = BY_SETTING["off"]                                        # the controller of entry 08, section 2
STATE_SCALE = np.r_[[0.5] * 3, [1.0] * 3, [0.3] * 3, [3.0] * 3, [0.02] * 4]


def cases(n, scales):
    """Random predicted states, previous commands inside the box, and figure-8 windows."""
    rng, plan = np.random.default_rng(SEED), ref08.traj_fig8()
    for _ in range(n):
        s = rng.choice(scales)
        yield (rng.normal(size=NX) * STATE_SCALE * s, rng.uniform(MPC.u_min, MPC.u_max, 4) * s,
               ref08.flat_window(plan, rng.integers(0, 800)))


def yaw_quat(psi):
    return np.array([np.cos(psi / 2), 0, 0, np.sin(psi / 2)])


# --- same controller as notebook/checks ---------------------------------------------------------------------------

def test_design_constants_are_the_notebooks():
    d = MPC.design
    assert (d.dt, d.horizon, d.tilt_max, d.z_min, d.rho1, d.rho2) == (mpc06.DT, mpc06.N, mpc06.TILT_MAX, mpc06.Z_MIN,
                                                                       mpc06.RHO1, mpc06.RHO2)
    assert abs(d.du_max - mpc06.DU_MAX) < 1e-17 and (MPC.u_min, MPC.u_max) == (mpc06.U_MIN, mpc06.U_MAX)
    assert np.allclose(MPC.Q, mpc06.Q, rtol=1e-15) and np.allclose(MPC.R, mpc06.R, rtol=1e-15)
    assert np.abs(feedback_gain(MPC) - mpc06.K).max() < 1e-11
    assert d.feedforward == "off" and MpcDesign().feedforward == "exact_full"


def test_unconstrained_first_command_matches_ref08():
    n = 0
    for x0, u_prev, window in cases(200, [0.01]):
        window = 0.2 * window
        x0[2] += 1.0                                  # vehicle and plan at 1 m, clear of the soft altitude floor
        window.reshape(21, 6, 4)[:, 0, 2] += 1.0
        sol = MPC.solve(x0, 0 * u_prev, window)
        if not any(sol.active.values()):
            n += 1
            assert np.abs(sol.U[0] - (ref08.Fx @ x0 + ref08.Fflat @ window)).max() < 1e-13
    assert n > 150


def test_constrained_plan_matches_realiz09():
    """The whole planned input sequence, with constraints active in most cases."""
    qp, worst, active = realiz09.TrajQP(), 0.0, 0
    for x0, u_prev, window in cases(200, [0.05, 0.3, 1.0]):
        z, flag = qp.solve(x0, u_prev, window)
        sol = MPC.solve(x0, u_prev, window)
        assert flag == sol.status == 1
        worst = max(worst, np.abs(z[:80] - sol.U.reshape(-1)).max())
        active += any(sol.active.values())
    print(f"largest difference {worst:.1e} N, constraints active in {active} of 200")
    assert worst < 1e-12 and active > 150


def test_control_reproduces_the_notebook_loop_from_a_measured_state():
    """The whole call, over 30 periods of figure-8 with its own memory: heading frame, prediction, window, solve."""
    plan, D = Figure8(0.28, 3.0, 1.5), ref08.traj_fig8()
    D[0, :, 2] += 1.0
    qp, plant = realiz09.TrajQP(), plant07.Plant()
    plant.reset((0.02, -0.01, 1.01))
    MPC.reset()
    f_hat, u_prev = np.zeros(4), np.zeros(4)
    for k in range(30):
        x = np.r_[plant.x, plant.f]
        xe = np.r_[plant.x[:6], plant07.logq(plant.x[6:10]), plant.x[10:13], f_hat]
        z, _ = qp.solve(mpc06.Ad @ xe + mpc06.Bd @ u_prev, u_prev, ref08.flat_window(D, k + 1))
        command, _ = MPC.control(x, k * 0.01, plan)
        # The heading frame differs from the notebook's raw rotation vector only through yaw, which stays tiny here.
        assert np.abs(command - P.f_hover - z[:4]).max() < (1e-13 if k == 0 else 1e-4)
        plant.step_period(P.f_hover + u_prev)
        f_hat = mpc06.A_LAG * f_hat + (1 - mpc06.A_LAG) * u_prev
        u_prev = command - P.f_hover
    MPC.reset()


def test_cliffs_are_the_notebooks():
    """Entry 08, section 6: delay 23.02 ms; stable for a true motor time constant between 0.213 and 2.79 times the
    modelled one. With the diagonal inertia, the values superseded on 2026-12-28: 24.59 ms, 0.186 and 2.86."""
    assert abs(delay_margin(MPC) - 0.02302) < 1e-5 and abs(delay_margin(MPC, I=I_DIAG) - 0.02459) < 1e-5
    assert abs(spectral_radius(closed_loop_matrix(MPC)) - 0.9588) < 1e-4
    rate = lambda s, **plant: growth_rate(MPC, tau=s * P.tau_m, **plant)
    assert rate(0.212) > 0 > rate(0.214) and rate(2.79) < 0 < rate(2.80)
    assert rate(0.185, I=I_DIAG) > 0 > rate(0.188, I=I_DIAG) and rate(2.85, I=I_DIAG) < 0 < rate(2.86, I=I_DIAG)


def test_simulator_shift_is_separate():
    """Entry 06, section 12: the simulator steps cross later than the continuous plant, by about half a step."""
    rate = lambda D, h: growth_rate(MPC, D, sim_h=h)
    assert rate(0.023, 0.001) < 0 < rate(0.024, 0.001) and rate(0.023, 0.0005) < 0 < rate(0.0235, 0.0005)


# --- optimality and limits ----------------------------------------------------------------------------------------

@pytest.mark.parametrize("dt, horizon", [(0.005, 40), (0.010, 20), (0.020, 10)])
def test_kkt_and_limits(dt, horizon):
    """KKT conditions and the hard limits, up to far outside normal flight, for the three control periods."""
    mpc = NominalMPC(MpcDesign(dt=dt, horizon=horizon))
    rng, plan = np.random.default_rng(SEED), Figure8(0.28, 3.0, 1.5)
    worst = np.zeros(4)
    for _ in range(100):
        s = rng.choice([0.05, 0.3, 1.0, 3.0])
        x0, u_prev = rng.normal(size=NX) * STATE_SCALE * s, rng.uniform(mpc.u_min, mpc.u_max, 4)
        window = plan.flat(mpc.window_times(rng.uniform(0, 6)))
        size = rng.choice([0, 1, 5])                                      # known parts: none, as planned, far too large
        known = [size * part for part in planned_parts(window, "exact_full")]
        sol = mpc.solve(x0, u_prev, window, known)
        assert sol.status == 1
        worst = np.maximum(worst, mpc.kkt_residuals(sol, x0, u_prev, window, known))
        assert sol.U.min() > mpc.u_min - 1e-9 and sol.U.max() < mpc.u_max + 1e-9
        assert np.abs(np.diff(np.vstack([u_prev, sol.U]), axis=0)).max() < mpc.design.du_max + 1e-9
    print("primal, stationarity, complementarity, wrong-side multiplier:", worst)
    assert worst[0] < 1e-8 and worst[1] < 1e-8 and worst[2] < 1e-7 and worst[3] == 0


# --- the feedforward settings (entry 08, sections 7 and 8) ----------------------------------------------------------

def turning_plan(t, orders=6):
    """A plan that also climbs and yaws, for checks beyond the constant-yaw flights: sinusoids, exact derivatives."""
    A, w, phase = np.array([0.4, 0.3, 0.1, 0.7]), np.array([2.1, 3.0, 1.7, 1.3]), np.array([0.0, 0.4, 1.0, 0.2])
    t = np.atleast_1d(t)[:, None]
    return np.stack([A * w**o * np.sin(w * t + phase + o * np.pi / 2) for o in range(orders)], axis=1)


def exact_state(flat):
    """17-state of the committed plant on the exact planned motion."""
    tilt, w, f, _ = exact_motion(flat)
    angle = np.linalg.norm(tilt)
    q_tilt = np.r_[np.cos(angle / 2), np.sin(angle / 2) * np.r_[tilt, 0] / angle]
    return np.r_[flat[0, :3], flat[1, :3], quat_mul(yaw_quat(flat[0, 3]), q_tilt), w, P.f_hover + f]


def test_exact_motion_is_a_motion_of_the_plant():
    """The nonlinear plant of src/plant.py, put on the exact planned state with the exact command, moves along the plan:
    its rate of change equals the derivative of the planned state, thrust direction, body rate, torque and lag included."""
    s = 1e-4
    for plan in (Figure8(0.28, 3.0, 1.5).flat, turning_plan):
        for t in (0.4, 1.1, 2.3, 4.7):
            x = {k: exact_state(plan(t + k * s)[0]) for k in (-2, -1, 0, 1, 2)}
            slope = (8 * (x[1] - x[-1]) - (x[2] - x[-2])) / (12 * s)
            rate = plant_rate(x[0], P.f_hover + exact_motion(plan(t)[0])[3])
            scale = np.r_[[1.0] * 6, [1.0] * 4, [10.0] * 3, [0.1] * 4]
            assert np.abs((rate - slope) / scale).max() < 1e-8
            assert abs(heading_split(x[0][QUAT])[0] - plan(t)[0, 0, 3]) < 1e-12


def test_planned_parts():
    """Equal to the notebook's independent version; zero in hover, and in position, velocity and yaw; the same at every
    heading; the exact ones reduce to the linear motion for a gentle plan (the difference is of second order)."""
    plan, t = Figure8(0.28, 3.0, 1.5), np.linspace(0, 6, 301)
    flat = plan.flat(t)
    for setting in FEEDFORWARD:
        x_c, u_c = planned_parts(flat, setting)
        x_n, u_n = exactff08.planned_parts(np.moveaxis(flat, 1, 0), setting)
        assert np.abs(x_c - x_n).max() < 1e-11 and np.abs(u_c - u_n).max() < 1e-11
        assert not x_c[:, :6].any() and not x_c[:, 8].any()
        assert not any(np.any(v) for v in planned_parts(Hover().flat(0.0), setting))
        turned = to_heading_frame(flat, -0.8); turned[:, 0, 3] += 0.8
        assert all(np.abs(a - b).max() < 1e-15 for a, b in zip(planned_parts(turned, setting), (x_c, u_c)))
    assert np.abs(planned_parts(turning_plan(t), "exact_full")[1]
                  - exactff08.exact_motion(np.moveaxis(turning_plan(t), 1, 0))[1]
                  + np.array([to_heading_frame(f, f[0, 3]).reshape(-1) for f in turning_plan(t)]) @ flatness_maps()[1].T).max() < 1e-9
    size = lambda s: np.abs(planned_parts(s * flat, "exact_diag")[1]).max()
    assert 3.5 < size(0.02) / size(0.01) < 4.5
    with pytest.raises(ValueError):
        planned_parts(flat, "exact")


def test_lift_formula():
    """dT = m(|a + g e3| - a_z - g): zero without horizontal acceleration, never negative; the rate is its derivative."""
    plan, t = Figure8(0.28, 3.0, 1.5), np.linspace(0, 6, 601)
    f_c, u_c = lift_compensation(plan.flat(t))
    rate = (u_c - f_c) / P.tau_m
    fine = lambda s: lift_compensation(plan.flat(t + s))[0]
    assert f_c.min() >= 0 and np.abs((fine(1e-5) - fine(-1e-5)) / 2e-5 - rate).max() < 1e-6 * np.abs(rate).max()
    a = np.array([2.0, -1.0, 0.7])
    flat = np.zeros((6, 4)); flat[2, :3] = a
    assert abs(4 * lift_compensation(flat)[0] - P.m * (np.linalg.norm(a + [0, 0, P.g]) - a[2] - P.g)) < 1e-16
    flat[2, :2] = 0
    assert lift_compensation(flat) == (0.0, 0.0)
    exact = planned_parts(plan.flat(t), "exact_full")[0][:, 12:]
    assert np.abs(exact.sum(axis=1) - 4 * f_c).max() < 1e-15              # the total thrust of the exact feedforward


@pytest.mark.parametrize("setting", FEEDFORWARD[1:])
def test_feedforward_matches_the_notebook_qp(setting):
    """Box, rate and tilt limits rewritten in the same way, and the limits hold for the real command."""
    qp, mpc, active, tilt_rows = realiz09.TrajQP(), BY_SETTING[setting], 0, 0
    for x0, u_prev, window in cases(100, [0.05, 0.3, 1.0]):
        known = [3 * part for part in planned_parts(window.reshape(21, 6, 4), setting)]     # exaggerated
        z, flag = qp.solve(x0, u_prev, window, known[1][:20].reshape(-1), known[0][1:, 6:8].reshape(-1))
        sol = mpc.solve(x0, u_prev, window, known)
        assert flag == sol.status == 1 and np.abs(z[:80] + known[1][:20].reshape(-1) - sol.U.reshape(-1)).max() < 1e-12
        real_tilt = (mpc.tilt_x @ x0 + mpc.A[mpc.nU:mpc.nU + 40, :80] @ (sol.U - known[1][:20]).reshape(-1)
                     + known[0][1:, 6:8].reshape(-1))
        assert np.abs(real_tilt).max() < mpc.design.tilt_max + sol.slacks[0] + 1e-8
        active, tilt_rows = active + any(sol.active.values()), tilt_rows + (sol.active["tilt"] > 0)
    assert active > 50 and tilt_rows > 10


@pytest.mark.parametrize("setting", FEEDFORWARD[1:])
def test_feedforward_leaves_the_feedback_unchanged(setting):
    """The response of the command to a change of the state is that of setting "off", and so is the delay limit."""
    other = BY_SETTING[setting]
    assert np.array_equal(feedback_gain(other), feedback_gain(MPC))
    assert np.array_equal(closed_loop_matrix(other, 0.013), closed_loop_matrix(MPC, 0.013))
    assert delay_margin(other) == delay_margin(MPC)
    plan, rng = Figure8(0.28, 3.0, 1.5), np.random.default_rng(SEED)
    nominal = exact_state(plan.flat(2.0)[0])                              # on the plan, so that no constraint is active
    for _ in range(20):
        moved = nominal.copy()
        moved[:6] += rng.normal(size=6) * 2e-3; moved[10:13] += rng.normal(size=3) * 1e-2
        change = []
        for mpc in (MPC, other):
            pair = []
            for x in (nominal, moved):
                mpc.reset()
                command, sol = mpc.control(x, 2.0, plan)
                assert not any(sol.active.values())
                pair.append(command)
            change.append(pair[1] - pair[0])
        assert np.abs(change[0] - change[1]).max() < 1e-13 and np.abs(change[0]).max() > 1e-5
    MPC.reset(); other.reset()


@pytest.mark.parametrize("setting", FEEDFORWARD[1:])
def test_feedforward_ignores_the_correction(setting):
    """The known parts come from the plan before the correction is added, and not from the measured state."""
    plan, x, seen = Figure8(0.28, 3.0, 1.5), hover_state((0.0, 0.0, 1.0)), []
    mpc = NominalMPC(MpcDesign(feedforward=setting))
    solve = mpc.solve
    mpc.solve = lambda x0, u, w, known: seen.append(np.hstack(known)) or solve(x0, u, w, known)
    for correction in (None, np.array([0.02, -0.01, 0.03, 0.1]), np.random.default_rng(SEED).normal(size=(21, 4)) * 0.01):
        mpc.reset()
        mpc.control(x, 1.0, plan, correction)
    mpc.reset()
    mpc.control(exact_state(plan.flat(1.3)[0]), 1.0, plan)                # another state: tilted, moving, elsewhere
    assert all(np.array_equal(seen[0], other) for other in seen[1:]) and seen[0].max() > 1e-3


# --- frames and the correction ------------------------------------------------------------------------------------

def test_heading_frame():
    """q = q_z(psi) (x) q_tilt, and vectors go to the heading frame by R_z(-psi) (entry 00 signs)."""
    rng = np.random.default_rng(SEED)
    for _ in range(50):
        psi, tilt = rng.uniform(-3, 3), np.r_[rng.uniform(-0.6, 0.6, 2), 0]
        n = np.linalg.norm(tilt)
        q = quat_mul(yaw_quat(psi), np.r_[np.cos(n / 2), np.sin(n / 2) * tilt / n]) * rng.choice([-1, 1])
        got_psi, got_tilt = heading_split(q)
        assert abs(got_psi - psi) < 1e-12 and np.abs(got_tilt - tilt).max() < 1e-12
        v = rng.normal(size=3)
        assert np.allclose(to_heading_frame(v, psi), rotation_matrix(yaw_quat(psi)).T @ v)


def test_same_command_at_every_heading():
    """Turning the vehicle, its motion and the plan together changes no command (entry 06, section 2)."""
    x = hover_state((0.05, -0.03, 1.02)); x[3:6] = 0.2, -0.1, 0.05; x[10:13] = 0.1, -0.2, 0.05
    base, _ = MPC.control(x, 0.0, Hover())
    for psi in (0.7, 2.0, -2.8, 3.1):
        R, y = rotation_matrix(yaw_quat(psi)), x.copy()
        y[:3], y[3:6], y[QUAT] = R @ x[:3], R @ x[3:6], yaw_quat(psi)
        for turns in (0, 2 * np.pi):
            MPC.reset()
            command, _ = MPC.control(y, 0.0, Hover(p0=(0, 0, 1, psi + turns)))
            assert np.abs(command - base).max() < 1e-12
    MPC.reset()


@pytest.mark.parametrize("setting", FEEDFORWARD)
def test_correction_only_shifts_position_and_yaw(setting):
    """A zero correction gives bit-identical commands. A position shift equals moving the plan, and even a rough
    per-sample correction changes no derivative entry of the window (entry 08, section 2). A yaw shift equals a plan
    with another yaw only without feedforward: the known parts keep the PLANNED heading (entry 08, section 8)."""
    plan, seen = Figure8(0.28, 3.0, 1.5), []
    mpc = NominalMPC(MpcDesign(feedforward=setting))
    solve = mpc.solve
    mpc.solve = lambda x0, u, w, known: seen.append(np.array(w)) or solve(x0, u, w, known)
    x = hover_state((0.0, 0.0, 1.0))
    shift = np.array([0.02, -0.01, 0.03, 0.1 if setting == "off" else 0.0])
    rough = np.random.default_rng(SEED).normal(size=(21, 4)) * 0.01

    def command(correction, p=plan):
        mpc.reset()
        return mpc.control(x, 1.0, p, correction)[0]

    none = command(None)
    assert np.array_equal(none, command(np.zeros(4))) and np.array_equal(none, command(np.zeros((21, 4))))
    moved = Figure8(0.28, 3.0, 1.5, p0=plan.p0 + shift)
    assert np.abs(command(shift) - command(None, moved)).max() < 1e-13
    assert np.abs(command(shift) - none).max() > 1e-4
    command(rough)
    assert np.array_equal(seen[-1][:, 1:], seen[0][:, 1:]) and np.allclose(seen[-1][:, 0] - seen[0][:, 0], rough)
