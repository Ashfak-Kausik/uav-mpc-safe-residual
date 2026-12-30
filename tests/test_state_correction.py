"""The state-reading stand-in of Phase 4C and its linear loop. Run: python -m pytest tests/test_state_correction.py"""
import pathlib
import sys

import numpy as np
import pytest

ROOT = pathlib.Path(__file__).resolve().parents[1]
sys.path[:0] = [str(ROOT / "experiments"), str(ROOT / "notebook" / "checks")]
import phase4c_common as c  # noqa: E402
import state10  # noqa: E402
from loop10 import lti  # noqa: E402
from src.closed_loop import start_state  # noqa: E402
from src.faults import Fault, fly_fault  # noqa: E402
from src.loop_analysis import growth_rate  # noqa: E402
from src.nominal_mpc import NominalMPC  # noqa: E402
from src.oracle import LinearLoop, Shift  # noqa: E402


def fly(fault, flight, correction, seconds=2.0, off=False):
    plan, mpc = c.flight_from(c.CONFIG, flight)[0], c.ReadingMPC(c.design_from(c.CONFIG), correction)
    start = start_state(plan, c.start_offset() if off else (0, 0, 0))
    return fly_fault(mpc, plan, seconds, fault, start), mpc


def wave(size=0.01):
    return size * np.sin(np.arange(c.N)[:, None] * 0.05 + np.arange(4)) * [1, 1, 1, 0]


@pytest.mark.parametrize("flight,fault", [("figure8", Fault(delay=0.02)), ("tilted_circle", Fault(mass=1.2))])
def test_zero_gain_is_bit_identical_to_the_planned_correction(flight, fault):
    a = fly(fault, flight, c.Reading("tilt-", 0.0, wave(), c.planned(flight)))[0]
    plan = c.flight_from(c.CONFIG, flight)[0]
    b = fly_fault(NominalMPC(c.design_from(c.CONFIG)), plan, 2.0, fault, start_state(plan), correction=Shift(wave()))
    for field in ("state", "command", "active"):
        assert np.array_equal(getattr(a, field), getattr(b, field))


@pytest.mark.parametrize("which", ["tilt-", "estimator"])
def test_a_replayed_record_repeats_the_flight_bit_for_bit(which):
    """The plant and the controller have no randomness, so this holds whatever caused the harm (Phase 4C, point 6)."""
    fault, reader = Fault(delay=0.02), c.Reading(which, 1.0, wave(), c.planned("figure8"))
    a, mpc = fly(fault, "figure8", reader, off=True)
    b = fly(fault, "figure8", c.Replay(wave(), np.array(reader.parts)), off=True)[0]
    assert np.abs(reader.parts).max() > 1e-6
    assert np.array_equal(a.state, b.state) and np.array_equal(a.command, b.command)


@pytest.mark.parametrize("which", c.MAPS)
def test_the_part_is_zero_on_the_plan_and_has_the_defined_size(which):
    plan = c.planned("tilted_circle")
    r = c.Reading(which, 2.0, np.zeros((c.N, 4)), plan)
    for k in range(30):
        r.see(k, plan[k, :12], plan[k, 12:16])
    assert np.abs(r.parts).max() < 1e-12
    if which != "estimator":                                      # one acceptable deviation moves the target by g * 0.1 m
        read = {"position": 0, "velocity": 3, "tilt": 7, "rate": 10}[which[:-1]]
        moved = plan[30, :12].copy(); moved[read] += c.DEV_RIGID[read]
        r.see(30, moved, plan[30, 12:16])
        assert np.allclose(r.part, [0.2 if which[-1] == "+" else -0.2, 0, 0, 0])


def test_the_estimator_lifts_the_target_of_a_heavy_drone():
    """Entry 10, section 5 had the sign the wrong way round (corrected 2026-12-30)."""
    log = fly(Fault(mass=1.2), "hover", c.Reading("estimator", 1.0, np.zeros((c.N, 4)), c.planned("hover")), seconds=6.0)[0]
    assert abs(1e3 * log.error[-1, 2] - 21.1) < 2.5               # 107 mm low without it


@pytest.mark.parametrize("mm", [{}, dict(mass_ratio=1.2, drag_scale=4, tau_ratio=1.5, D=0.02), dict(D=0.015), dict(tau_ratio=0.3)])
def test_the_loop_is_that_of_entry_10_without_an_offset(mm):
    size = lambda s: np.sort(np.abs(np.linalg.eigvals(s[0])))[-12:]
    assert np.allclose(size(state10.loop(**mm)), size(lti(**mm)), atol=1e-9)
    for w in (1.0, 20.0, 150.0):
        z = np.exp(1j * w * 0.01)
        a, b = ([C @ np.linalg.solve(z * np.eye(len(A)) - A, B) for A, B, C in (state10.loop(**mm), lti(**mm))])
        assert np.abs(a - b).max() < 1e-8


@pytest.mark.parametrize("delay,lag", [(0.0, 1.0), (0.02, 1.0), (0.013, 1.5)])
def test_the_loop_with_simulator_steps_is_that_of_src(delay, lag):
    from src import params as P
    assert abs(state10.rate(state10.loop(D=delay, sim_h=0.001, tau_ratio=lag)[0]) - growth_rate(NominalMPC(), delay, tau=lag * P.tau_m, sim_h=0.001)) < 1e-7


@pytest.mark.parametrize("fault", [Fault(offset=(0.002, -0.001)), Fault(1.2, 4, 1.5, 0.02, offset=(0.001, 0.0))])
def test_the_loop_with_an_offset_is_that_of_the_oracle(fault):
    A, B, C = state10.loop(**c.linear(fault))
    delta, x, seen = np.array([0.1, -0.2, 0.3, 0.0]), np.zeros(len(A)), []
    for _ in range(60):
        seen.append(x[:3].copy()); x = A @ x + B @ delta
    step = LinearLoop(fault).response(60, lambda k: np.broadcast_to((delta * state10.S_DELTA)[None, :, None], (21, 4, 1)))[:, :, 0]
    assert np.abs(np.array(seen) - step).max() < 1e-9


def test_growth_measures_a_known_rate():
    t = np.arange(900) * 0.01
    a = dict(dev=np.zeros((900, 12)))
    for rate in (-2.0, 0.2):
        assert abs(c.growth(a, dict(dev=0.01 * np.exp(rate * t)[:, None] * np.eye(12)[0]))[0] - rate) < 1e-6
    fast = c.growth(a, dict(dev=0.001 * np.exp(8 * t)[:, None] * np.eye(12)[0]))
    assert abs(fast[0] - 8) < 1e-6
