"""The faulty plant (src/faults.py) against the notebook's (entry 07). Run: python -m pytest tests/test_faults.py"""
import pathlib
import sys

import mujoco
import numpy as np
import pytest

from src import params as P
from src.closed_loop import flight_from, fly, load_config, start_state
from src.faults import D_HOVER, DZ_OVER_DXY, Fault, FaultySim, fly_fault, inertia_about_com, speed_lag_update
from src.nominal_mpc import NominalMPC
from src.plant import QUAT, RATE, THRUST, VEL, hover_state
from src.rotation import rotation_matrix
from src.sim_mujoco import GEARS, MujocoSim

ROOT = pathlib.Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "notebook" / "checks"))
import plant07  # noqa: E402

CONFIG = load_config(ROOT / "configs" / "phase3_nominal.toml")
SEED = 20261229


def random_state(rng):
    x = hover_state((0, 0, 1))
    x[VEL], x[RATE] = rng.normal(size=3), rng.normal(size=3) * 2
    q = np.r_[1.0, rng.normal(size=3) * 0.3]
    x[QUAT] = q / np.linalg.norm(q)
    x[THRUST] = rng.uniform(P.f_min, P.f_max, 4)
    return x


# --- zero fault ---------------------------------------------------------------------------------------------------

@pytest.mark.parametrize("name", ["hover", "step", "line", "circle", "figure8"])
def test_zero_fault_is_bit_identical(name):
    """The faulty plant with no fault, on the committed flights, against the plant that flew Phase 3c."""
    plan, duration = flight_from(CONFIG, name)
    duration = min(duration, 5.0)
    a = fly(NominalMPC(), MujocoSim(start_state(plan)), plan, duration)
    b = fly_fault(NominalMPC(), plan, duration, Fault(), start_state(plan))
    for field in ("state", "command", "active", "slacks"):
        assert np.array_equal(getattr(a, field), getattr(b, field))


def test_zero_fault_has_no_extra_actuators():
    assert FaultySim().model.nu == len(GEARS) and FaultySim(fault=Fault(drag=1)).model.nu == len(GEARS) + 3


# --- against the notebook plant -----------------------------------------------------------------------------------

FAULTS = {"mass": dict(mass=1.3), "mass, light": dict(mass=0.8), "drag x1": dict(drag=1), "drag x16": dict(drag=16),
          "lag x0.15": dict(lag=0.15), "lag x4": dict(lag=4.0), "delay": dict(delay=0.013),
          "speed lag": dict(lag=1.0, lag_form="speed"), "speed lag x0.5": dict(lag=0.5, lag_form="speed"),
          "all": dict(mass=1.2, drag=4, lag=1.5, delay=0.02), "all, speed": dict(mass=0.9, drag=8, lag=2, delay=0.005, lag_form="speed"),
          "offset x": dict(offset=(0.003, 0.0)), "offset diagonal": dict(offset=(0.002 / 2**0.5, 0.002 / 2**0.5)),
          "all, offset": dict(mass=1.2, drag=4, lag=1.5, delay=0.02, offset=(-0.001, 0.003))}


@pytest.mark.parametrize("name", FAULTS)
def test_matches_the_notebook_plant(name):
    """Half a second of random commands, one per 10 ms, from random moving and tilted states."""
    options = FAULTS[name]
    fault, rng, worst = Fault(**options), np.random.default_rng(SEED), 0.0
    note = plant07.Plant(mass_ratio=fault.mass, drag_scale=fault.drag, tau_ratio=fault.lag, lag_form=fault.lag_form, D=fault.delay, offset=fault.offset)
    for _ in range(3):
        x0 = random_state(rng)
        commands = rng.uniform(P.f_min, P.f_max, (50, 4))
        note.reset(); note.x, note.f = x0[:13].copy(), x0[THRUST].copy()
        flight = Scripted(commands)
        log = fly_fault(flight, StillPlan(), 0.5, fault, x0)
        for k in range(50):
            q = note.x[6:10] * np.sign(note.x[6:10] @ log.state[k, 6:10])
            here = np.r_[note.x[:6], q, note.x[10:13], note.f]
            worst = max(worst, np.abs(log.state[k] - here).max())
            note.step_period(commands[k - 1] if k else np.full(4, P.f_hover))
    print(f"{name}: largest difference {worst:.1e}")
    assert worst < 1e-7


class StillPlan:
    def flat(self, t):
        return np.zeros((np.size(t), 6, 4))


class Scripted:
    """Stands in for the controller: issues the given commands whatever it sees."""
    class design:
        dt = 0.010

    class Result:
        active, slacks, status, iterations, solve_time, setup_time = dict.fromkeys(("box+", "box-", "rate+", "rate-", "tilt", "alt"), 0), np.zeros(2), 1, 0, 0.0, 0.0

    def __init__(self, commands):
        self.commands = commands

    def reset(self):
        pass

    def control(self, x, t, plan, correction):
        return self.commands[int(round(t / 0.010))], self.Result


# --- drag ---------------------------------------------------------------------------------------------------------

def drag_force(x, scale):
    """Force of the drag alone [N], world frame: the difference between two plants that differ in nothing else."""
    out = []
    for drag in (scale, 0.0):
        sim = FaultySim(x, Fault(drag=drag))
        if drag:
            sim.model.actuator_biasprm[4:7, 2] = -sim.drag_coefficients()
        mujoco.mj_forward(sim.model, sim.data)
        out.append(sim.data.qacc.copy())
    d = out[0] - out[1]
    assert np.abs(d[3:]).max() < 1e-9                                     # no torque (entry 01)
    return P.m * d[:3]


def test_drag_force():
    """Opposes the motion at every attitude; linear in speed and in the severity; proportional to rotor speed, that is
    to the square root of thrust; stronger along body z by 10.311/9.1785; equal to the notebook's formula."""
    assert D_HOVER == pytest.approx(plant07.D_HOVER, rel=1e-14) and DZ_OVER_DXY == pytest.approx(plant07.DZ_OVER_DXY, rel=1e-14)
    rng = np.random.default_rng(SEED)
    for _ in range(50):
        x = random_state(rng)
        F = drag_force(x, 1.0)
        assert F @ x[VEL] < 0
        note = plant07.Plant(drag_scale=1.0)
        assert np.allclose(F, note.drag_force(rotation_matrix(x[QUAT]), x[VEL], x[THRUST]), rtol=0, atol=1e-15)
        assert np.allclose(drag_force(x, 16.0), 16 * F, rtol=1e-10, atol=1e-15)
        for change, factor in ((VEL, 2.0), (THRUST, 1.21)):
            y = x.copy(); y[change] = factor * x[change]
            assert np.allclose(drag_force(y, 1.0), (2.0 if change is VEL else 1.1) * F, rtol=1e-9, atol=1e-15)
    x = hover_state()
    for axis, d in ((0, D_HOVER), (1, D_HOVER), (2, D_HOVER * DZ_OVER_DXY)):
        x[VEL] = np.eye(3)[axis]
        assert np.allclose(drag_force(x, 1.0), -d * np.eye(3)[axis], rtol=0, atol=1e-15)


def test_drag_only_brakes():
    """Free flight with hover thrust: the horizontal speed decays with the time constant m/d of entry 07."""
    x = hover_state((0, 0, 1)); x[VEL] = 1.0, -0.5, 0.0
    sim = FaultySim(x, Fault(drag=4))
    for _ in range(1000):
        y = sim.step(np.full(4, P.f_hover))
    assert np.allclose(y[VEL], np.exp(-4 * D_HOVER / P.m) * x[VEL], rtol=0, atol=1e-9)


# --- centre-of-mass offset (entry 07, section 11) -----------------------------------------------------------------

def test_offset_twists_the_right_way():
    """At hover thrust: centre of mass forward gives nose down, to the left gives left side down; size m g r. The
    inertia about it is smaller by m r^2, and the reported point is the geometric centre."""
    for offset, twist in (((0.002, 0.0), (0, 1, 0)), ((0.0, 0.002), (-1, 0, 0))):
        sim = FaultySim(fault=Fault(offset=offset))
        I = inertia_about_com(offset)
        assert np.allclose(np.diag(P.I_full - I), P.m * 0.002**2 * np.array([offset[1] > 0, offset[0] > 0, 1]), rtol=1e-9)
        y = sim.step(np.full(4, P.f_hover))
        assert np.allclose(I @ y[RATE] / 0.001, P.m * P.g * 0.002 * np.array(twist), rtol=0, atol=1e-7)
    assert np.array_equal(FaultySim(hover_state((1, 2, 3)), Fault(offset=(0.003, 0))).state()[:3], [1, 2, 3])


def test_offset_steady_error_is_the_one_derived_by_hand():
    """63.4 mm forward per mm forward, 63.6 mm left per mm left, no height error (entry 07, section 11)."""
    plan, _ = flight_from(CONFIG, "hover")
    log = fly_fault(NominalMPC(), plan, 12.0, Fault(offset=(0.0005, 0.0005)), start_state(plan))
    assert np.allclose(1e3 * log.error[-1], [31.70, 31.79, 0.0], rtol=0, atol=0.02) and log.active.sum() == 0


# --- lag and bookkeeping ------------------------------------------------------------------------------------------

def test_speed_form():
    """Same as the thrust form for a small step (0.06 %), slower up (70 ms) and faster down (50 ms) for large ones."""
    def reach(target, tau=P.tau_m):
        f, n = np.full(4, P.f_hover), 0
        while (f[0] - (P.f_hover + 0.632 * (target - P.f_hover))) * np.sign(target - P.f_hover) < 0:
            f, n = speed_lag_update(f, np.full(4, target), 0.001, tau), n + 1
        return n
    assert abs(reach(P.f_max) - 70) <= 1 and abs(reach(P.f_min) - 50) <= 1 and abs(reach(1.001 * P.f_hover) - 65) <= 1


def test_faults_are_checked_and_repeat():
    for bad in (dict(mass=0), dict(drag=-1), dict(lag=0), dict(delay=-0.01), dict(lag_form="power"), dict(offset=(0, 0, 1))):
        with pytest.raises(ValueError):
            Fault(**bad)
    plan, _ = flight_from(CONFIG, "figure8")
    with pytest.raises(ValueError):
        fly_fault(NominalMPC(), plan, 0.1, Fault(delay=0.0005), start_state(plan))
    fault = Fault(1.2, 4, 1.5, 0.02)
    a, b = (fly_fault(NominalMPC(), plan, 2.0, fault, start_state(plan)) for _ in range(2))
    assert np.array_equal(a.state, b.state) and np.array_equal(a.command, b.command)
