"""Standing tests of the reference plant (notebook entry 03, "Standing numerical tests"; entry 05, order check).

Run from the repository root: python -m pytest -v
"""
import importlib.util
import pathlib

import numpy as np
import pytest

from src import params as P
from src.mixer import M, thrusts_from_wrench, wrench_from_thrusts
from src.plant import (POS, QUAT, RATE, THRUST, VEL, hover_state, lag_update, plant_rate, step, step_interface)
from src.rotation import rotation_matrix

SEED = 20261221
CHECKS = pathlib.Path(__file__).resolve().parents[1] / "notebook" / "checks"
STEPPERS = pytest.mark.parametrize("stepper", [step, step_interface])


def rollout(x, f_cmd, n, stepper=step, h=P.h):
    """n steps under a held command: states (n+1, 17) and quaternion norm drifts (n)."""
    X, drift = [x], []
    for _ in range(n):
        x, d = stepper(x, f_cmd, h)
        X.append(x)
        drift.append(d)
    return np.array(X), np.array(drift)


def tumbling_state():
    """Rotors off, spinning about all three axes, moving: torque-free and ballistic."""
    x = hover_state((0.0, 0.0, 10.0))
    x[VEL] = [1.0, -2.0, 3.0]
    x[RATE] = [6.0, 1.0, 4.0]
    x[THRUST] = 0.0
    return x


def test_params_equal_notebook_params():
    spec = importlib.util.spec_from_file_location("notebook_params", CHECKS / "params.py")
    N = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(N)
    for name in ("g", "m", "arm", "a", "f_max", "f_min", "c_tf", "tau_m"):
        assert getattr(P, name) == getattr(N, name), name
    assert np.array_equal(P.I_full, N.I_full)


def test_mixer_matches_rotor_geometry():
    """Entry 01: torque is the sum of r_i x f_i e3 plus the reaction torque s_i c f_i, from the rotor table."""
    r = P.a * np.array([[1, 1, 0], [-1, 1, 0], [-1, -1, 0], [1, -1, 0]])
    s = np.array([1, -1, 1, -1])
    for i in range(4):
        tau = np.cross(r[i], [0, 0, 1]) + [0, 0, s[i] * P.c_tf]
        assert np.allclose(M[:, i], [1, *tau], rtol=0, atol=1e-16)


def test_mixer_closed_form_inverse():
    rng = np.random.default_rng(SEED)
    for f in rng.uniform(P.f_min, P.f_max, size=(100, 4)):
        assert np.allclose(thrusts_from_wrench(wrench_from_thrusts(f)), f, rtol=0, atol=1e-15)
    assert np.allclose(np.column_stack([thrusts_from_wrench(e) for e in np.eye(4)]), np.linalg.inv(M), rtol=1e-12)


@STEPPERS
def test_rotation_matrix_and_norm_drift(stepper):
    """Entry 03 tests 1 and 2: R stays a rotation at every step; norm drift is at rounding level and not growing."""
    X, drift = rollout(tumbling_state(), np.zeros(4), 4000, stepper)
    R = np.array([rotation_matrix(q) for q in X[:, QUAT]])
    assert np.max(np.abs(np.swapaxes(R, 1, 2) @ R - np.eye(3))) < 1e-14
    assert np.max(np.abs(np.linalg.det(R) - 1)) < 1e-14
    assert np.max(np.abs(drift)) < 1e-14
    assert np.max(np.abs(drift[2000:])) < 2 * np.max(np.abs(drift[:2000]))


@STEPPERS
def test_positive_pitch_rate_is_nose_down(stepper):
    """Entry 03 test 3: body rate (0, 1, 0) held for 0.3 s.

    The full inertia would make a free body precess, so the thrusts carry tau = w x (I w), which holds w constant.
    """
    w = np.array([0.0, 1.0, 0.0])
    x = hover_state()
    x[RATE] = w
    f = thrusts_from_wrench(np.r_[P.m * P.g, np.cross(w, P.I_full @ w)])
    x[THRUST] = f
    X, _ = rollout(x, f, 300, stepper)
    R = rotation_matrix(X[-1, QUAT])
    assert np.allclose(X[-1, RATE], w, rtol=0, atol=1e-12)
    assert np.allclose(R[:, 0], [0.9553, 0, -0.2955], rtol=0, atol=5e-5)      # the numbers written in entry 03
    assert np.allclose(R[:, 2], [0.2955, 0, 0.9553], rtol=0, atol=5e-5)
    assert np.allclose(R[:, 0], [np.cos(0.3), 0, -np.sin(0.3)], rtol=0, atol=1e-12)
    assert X[-1, 0] > 0                                                       # nose down accelerates forward (entry 02)


@STEPPERS
def test_torque_free_momentum_vector_and_energy(stepper):
    """Entry 03 tests 4 and 4b, over 4 s. The world-frame vector catches the gyroscopic sign; energy cannot."""
    X, _ = rollout(tumbling_state(), np.zeros(4), 4000, stepper)
    Iw = X[:, RATE] @ P.I_full
    L = np.array([rotation_matrix(q) @ l for q, l in zip(X[:, QUAT], Iw)])
    E = 0.5 * np.sum(X[:, RATE] * Iw, axis=1)
    assert np.max(np.abs(L - L[0])) / np.linalg.norm(L[0]) < 1e-10
    assert np.max(np.abs(E / E[0] - 1)) < 1e-10
    assert np.max(np.abs(X[:, RATE] - X[0, RATE])) > 1.0      # the body really tumbles, so the test has content


def test_momentum_vector_detects_flipped_gyroscopic_sign():
    """Entry 03: with the wrong sign the world-frame vector drifts visibly while energy stays conserved."""
    def flipped(x, f_cmd, h):
        def rate(s):
            d = plant_rate(s, f_cmd)
            d[RATE] *= -1                                     # torque-free: w_dot is only the gyroscopic term
            return d
        k1 = rate(x); k2 = rate(x + h / 2 * k1); k3 = rate(x + h / 2 * k2); k4 = rate(x + h * k3)
        y = x + h / 6 * (k1 + 2 * k2 + 2 * k3 + k4)
        y[QUAT] /= np.linalg.norm(y[QUAT])
        return y, 0.0
    X, _ = rollout(tumbling_state(), np.zeros(4), 1000, flipped)
    L = np.array([rotation_matrix(x[QUAT]) @ P.I_full @ x[RATE] for x in X])
    E = 0.5 * np.einsum("ni,ij,nj->n", X[:, RATE], P.I_full, X[:, RATE])
    assert np.max(np.linalg.norm(L - L[0], axis=1)) / np.linalg.norm(L[0]) > 0.01
    assert np.max(np.abs(E / E[0] - 1)) < 1e-10


@STEPPERS
def test_ballistic_parabola(stepper):
    """Entry 03 test 5: T = 0 gives an exact parabola and conserves mechanical energy, even while tumbling."""
    x0 = tumbling_state()
    X, _ = rollout(x0, np.zeros(4), 1000, stepper)
    t = P.h * np.arange(1001)[:, None]
    p = x0[POS] + x0[VEL] * t - 0.5 * P.g * t**2 * [0, 0, 1]
    E = 0.5 * P.m * np.sum(X[:, VEL]**2, axis=1) + P.m * P.g * X[:, 2]
    assert np.max(np.abs(X[:, POS] - p)) < 1e-11
    assert np.max(np.abs(E / E[0] - 1)) < 1e-12


@STEPPERS
def test_hover_is_a_fixed_point(stepper):
    """Entry 03 test 6: level at T = m g for 10 s."""
    x0 = hover_state((0.3, -0.2, 1.0))
    X, _ = rollout(x0, np.full(4, P.f_hover), 10000, stepper)
    assert np.max(np.abs(X - x0)) < 1e-11


def test_lag_reaches_the_exact_response():
    """Entry 01 and entry 05 step 4b: the exact update and RK4 both follow the analytic first-order response."""
    f0, fc = np.array([0.05, 0.07, 0.06, 0.08]), np.array([0.11, 0.02, 0.09, 0.04])
    exact = fc + (f0 - fc) * np.exp(-0.1 / P.tau_m)
    x = hover_state()
    x[THRUST] = f0
    f = f0
    for _ in range(100):
        f = lag_update(f, fc)
    assert np.allclose(f, exact, rtol=0, atol=1e-15)
    assert np.allclose(rollout(x, fc, 100)[0][-1, THRUST], exact, rtol=0, atol=1e-11)


def excited_state_and_command():
    """The rollout of entry 05's order check: hover thrust, body rates (2, -1.5, 3) rad/s, uneven command."""
    x = hover_state()
    x[RATE] = [2.0, -1.5, 3.0]
    return x, P.f_hover + 0.01 * np.array([1.0, -0.5, 0.8, -0.3])


def test_rk4_is_fourth_order():
    """Entry 03 test 7 and entry 05, "Order check": halving h cuts the global error about 16x."""
    x0, u = excited_state_and_command()
    end = lambda h: rollout(x0, u, round(0.2 / h), step, h)[0][-1]
    ref = end(1e-4)      # its own error is about 5e-15 by fourth-order scaling, far below the errors measured
    e4, e2, e1 = (np.linalg.norm(end(h) - ref) for h in (4e-3, 2e-3, 1e-3))
    print(f"global error 4/2/1 ms: {e4:.2e} {e2:.2e} {e1:.2e}, ratios {e4 / e2:.1f} {e2 / e1:.1f}")
    assert 15 < e4 / e2 < 18 and 15 < e2 / e1 < 18
    assert np.allclose([e4, e2, e1], [1.3e-8, 7.9e-10, 4.9e-11], rtol=0.05)   # the table in entry 05


def test_agrees_with_notebook_plant07(monkeypatch):
    """Cross-check with notebook/checks/plant07.py (no mismatch) on 0.5 s of changing commands."""
    monkeypatch.syspath_prepend(str(CHECKS))
    import plant07
    rng = np.random.default_rng(SEED)
    old = plant07.Plant()
    old.reset((0.0, 0.0, 1.0))
    old.x[10:13] = [2.0, -1.5, 3.0]
    x = hover_state((0.0, 0.0, 1.0))
    x[RATE] = [2.0, -1.5, 3.0]
    for u in P.f_hover + rng.uniform(-0.02, 0.02, size=(50, 4)):       # one command per 10 ms period
        old.step_period(u)
        for _ in range(plant07.SUB):
            x, _ = step_interface(x, u)
        assert np.max(np.abs(x - np.r_[old.x, old.f])) < 1e-12


def test_interface_step_converges_to_reference_at_first_order():
    """The lag splitting of entry 05's timing chain costs O(h): halving h halves the gap to the reference step."""
    x0, u = excited_state_and_command()
    gap = lambda h: np.linalg.norm((rollout(x0, u, round(0.2 / h), step_interface, h)[0][-1]
                                    - rollout(x0, u, round(0.2 / h), step, h)[0][-1])[:13])
    g2, g1 = gap(2e-3), gap(1e-3)
    print(f"interface-step gap at 0.2 s: h = 2 ms {g2:.2e}, 1 ms {g1:.2e}")
    assert 1.9 < g2 / g1 < 2.1


@pytest.mark.parametrize("steps", [0, 1, 2, 10, 20, 30])
def test_injected_delay_is_exact(monkeypatch, steps):
    """notebook/checks/plant07.py and src/closed_loop.py release a command exactly D after it entered (entry 07, s.3)."""
    monkeypatch.syspath_prepend(str(CHECKS))
    import plant07
    from src.closed_loop import DelayBuffer
    old = plant07.Plant(D=steps * P.h)
    old.reset()
    new = DelayBuffer(steps * P.h, P.h, np.full(4, P.f_hover))
    commands = [np.full(4, 1.0 + i) for i in range(50)]
    expected = [np.full(4, P.f_hover)] * steps + commands[:50 - steps]
    assert np.array_equal([old.delayed(u) for u in commands], expected)
    assert np.array_equal([new(u) for u in commands], expected)
