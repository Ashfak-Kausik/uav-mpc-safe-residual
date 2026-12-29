"""Plans and their analytic derivatives (notebook entry 08, section 2). Run: python -m pytest tests/test_plans.py"""
import pathlib
import sys

import numpy as np
import pytest

from src.plans import Circle, Figure8, Hover, Line, Step, TiltedCircle, make_plan

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parents[1] / "notebook" / "checks"))
import ref08  # noqa: E402

ORIGIN = dict(p0=(0, 0, 0, 0))
SMOOTH = [Line(1.0, 1.0), Circle(0.5, 3.0, 1.5), Figure8(0.28, 3.0, 1.5), TiltedCircle(0.15, 0.5, 2.0, 2.0)]


@pytest.mark.parametrize("plan, notebook", [(Line(1.0, 1.0, **ORIGIN), ref08.traj_ramp()),
                                            (Figure8(0.28, 3.0, 1.5, **ORIGIN), ref08.traj_fig8()),
                                            (Step([0.1, 0, 0, 0], 0.5, **ORIGIN), ref08.traj_step())])
def test_matches_the_notebook_plans(plan, notebook):
    """Same values and derivatives as the symbolic plans of ref08, to rounding, at every sample."""
    ours = np.moveaxis(plan.flat(np.arange(notebook.shape[1]) * ref08.DT), 0, 1)
    scale = np.maximum(np.abs(notebook).max(axis=(1, 2), keepdims=True), 1.0)
    assert (np.abs(ours - notebook) / scale).max() < 1e-12


@pytest.mark.parametrize("plan", SMOOTH, ids=lambda p: type(p).__name__)
def test_each_derivative_is_the_slope_of_the_one_before(plan):
    """Independent of the notebook. Times avoid the end of the fade, where the higher derivatives jump by design."""
    t, d = np.linspace(0.05, 5.0, 397), 1e-5
    t = t[np.abs(t - getattr(plan, "tb")) > 1e-3]
    slope = (plan.flat(t + d) - plan.flat(t - d))[:, :5] / (2 * d)
    exact = plan.flat(t)[:, 1:]
    scale = np.abs(exact).max(axis=(0, 2), keepdims=True)
    assert (np.abs(slope - exact) / scale).max() < 1e-6


def test_circle_geometry():
    """After the fade: centre p0 + (0, r), counter-clockwise, speed 2 pi r / period, acceleration towards the centre."""
    c = Circle(0.5, 3.0, 1.5, p0=(1.0, 2.0, 3.0, 0.4))
    f = c.flat(np.linspace(1.6, 6, 50))
    radial = f[:, 0, :2] - [1.0, 2.5]
    w = 2 * np.pi / 3
    assert np.allclose(np.linalg.norm(radial, axis=1), 0.5) and np.allclose(np.linalg.norm(f[:, 1, :2], axis=1), 0.5 * w)
    assert np.allclose(f[:, 2, :2], -w**2 * radial)
    assert (radial[:, 0] * f[:, 1, 1] - radial[:, 1] * f[:, 1, 0] > 0).all()
    assert np.all(f[:, 0, 2] == 3.0) and np.all(f[:, 0, 3] == 0.4) and not f[:, 1:, 2:].any()


def test_tilted_circle_is_the_registered_candidate():
    """After the fade: x = r sin(wt), y = r (cos(wt) - 1), z = 1 + h sin(wt) (phase4a_aggressive_predictions.md)."""
    t = np.linspace(2.1, 9, 60)
    f = TiltedCircle(0.15, 0.5, 2.0, 2.0).flat(t)[:, 0]
    s, c = np.sin(np.pi * t), np.cos(np.pi * t)
    assert np.allclose(f, np.column_stack([0.15 * s, 0.15 * (c - 1), 1 + 0.5 * s, 0 * t]), rtol=0, atol=1e-12)


def test_hover_and_start_points():
    p0 = (0.1, -0.2, 1.0, 0.3)
    f = Hover(p0=p0).flat([0.0, 2.0])
    assert np.all(f[:, 0] == p0) and not f[:, 1:].any()
    for plan in SMOOTH:
        start = plan.flat(0.0)[0]
        assert np.array_equal(start[0], plan.p0) and np.abs(start[1:4]).max() < 1e-12
    assert isinstance(make_plan("circle", radius=1.0, period=2.0, tb=1.0), Circle)
