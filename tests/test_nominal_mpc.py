"""The nominal MPC against the notebook's own implementation, its optimality conditions and its limits (entries 06, 08).

Run: python -m pytest tests/test_nominal_mpc.py
"""
import pathlib
import sys

import numpy as np
import pytest

from src import params as P
from src.linear_model import NX
from src.loop_analysis import delay_margin, feedback_gain, growth_rate, spectral_radius, closed_loop_matrix
from src.nominal_mpc import MpcDesign, NominalMPC, heading_split, to_heading_frame
from src.plans import Figure8, Hover
from src.plant import QUAT, hover_state
from src.rotation import quat_mul, rotation_matrix

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parents[1] / "notebook" / "checks"))
import mpc06  # noqa: E402
import plant07  # noqa: E402
import realiz09  # noqa: E402
import ref08  # noqa: E402

SEED = 20261228
MPC = NominalMPC()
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
    """Entry 08: delay 24.6 ms; stable for a true motor time constant between 0.186 and 2.86 times the modelled one."""
    assert abs(delay_margin(MPC) - 0.02459) < 1e-5
    assert abs(spectral_radius(closed_loop_matrix(MPC)) - 0.9582) < 1e-4
    rate = lambda s: growth_rate(MPC, tau=s * P.tau_m)
    assert rate(0.185) > 0 > rate(0.188) and rate(2.85) < 0 < rate(2.86)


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
        sol = mpc.solve(x0, u_prev, window)
        assert sol.status == 1
        worst = np.maximum(worst, mpc.kkt_residuals(sol, x0, u_prev, window))
        assert sol.U.min() > mpc.u_min - 1e-9 and sol.U.max() < mpc.u_max + 1e-9
        assert np.abs(np.diff(np.vstack([u_prev, sol.U]), axis=0)).max() < mpc.design.du_max + 1e-9
    print("primal, stationarity, complementarity, wrong-side multiplier:", worst)
    assert worst[0] < 1e-8 and worst[1] < 1e-8 and worst[2] < 1e-7 and worst[3] == 0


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


def test_correction_only_shifts_position_and_yaw():
    """A zero correction gives bit-identical commands. A shift equals moving the plan's position, and even a rough
    per-sample correction changes no derivative entry of the window (entry 08, section 2)."""
    plan, seen = Figure8(0.28, 3.0, 1.5), []
    mpc = NominalMPC()
    solve = mpc.solve
    mpc.solve = lambda x0, u, w: seen.append(np.array(w)) or solve(x0, u, w)
    x = hover_state((0.0, 0.0, 1.0))
    shift = np.array([0.02, -0.01, 0.03, 0.1])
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
