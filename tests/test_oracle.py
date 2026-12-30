"""The oracle correction (entry 08, section 3) and its entrance to the frozen MPC. Run: python -m pytest tests/test_oracle.py"""
import inspect
import pathlib
import sys

import numpy as np
import pytest

from src import oracle as module
from src.closed_loop import flight_from, fly, load_config, start_state
from src.faults import Fault, fly_fault
from src.nominal_mpc import MpcDesign, NominalMPC
from src.oracle import LinearLoop, Oracle, Shift, fault_matrices
from src.sim_mujoco import MujocoSim

ROOT = pathlib.Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "notebook" / "checks"))
import ref08  # noqa: E402

CONFIG = load_config(ROOT / "configs" / "phase3_nominal.toml")
FIGURE8 = flight_from(CONFIG, "figure8")[0]
OFF = NominalMPC(MpcDesign(feedforward="off"))                    # the controller of entry 08, section 2
N = 900


# --- zero correction ----------------------------------------------------------------------------------------------

@pytest.mark.parametrize("name,fault", [("figure8", Fault(1.2, 4, 1.5, 0.02)), ("tilted_circle", Fault(mass=1.2)),
                                        ("circle", Fault(offset=(0.001, 0.0)))])
def test_zero_correction_is_bit_identical_to_phase_4a(name, fault):
    plan = flight_from(CONFIG, name)[0]
    a, b = (fly_fault(NominalMPC(), plan, 3.0, fault, start_state(plan), correction=c) for c in (None, Shift(np.zeros((300, 4)))))
    for field in ("state", "command", "active", "slacks"):
        assert np.array_equal(getattr(a, field), getattr(b, field))


# --- against the notebook -----------------------------------------------------------------------------------------

class Held:
    """The figure-8 as ref08 sees it: after the last sample of the flight the plan window repeats that sample."""

    def flat(self, t):
        return FIGURE8.flat(np.minimum(np.atleast_1d(t), (N - 1) * 0.010 + 1e-12))


@pytest.mark.parametrize("known,fault", [(dict(), Fault()), (dict(mass_ratio=1.2), Fault(mass=1.2)), (dict(drag_scale=16), Fault(drag=16)),
                                         (dict(tau_ratio=0.3), Fault(lag=0.3)), (dict(D=0.015), Fault(delay=0.015)),
                                         (dict(mass_ratio=1.2, drag_scale=4, tau_ratio=1.5, D=0.02), Fault(1.2, 4, 1.5, 0.02))])
def test_the_oracle_is_the_notebooks_on_the_linear_plant(known, fault):
    plan = ref08.traj_fig8()
    dr, y0, _, S, columns = ref08.oracle(plan, **known)
    mine = Oracle(fault, N, OFF)
    error = mine.loop.fly(Held(), N)
    assert module.LAMBDA == ref08.LAMBDA == 0.01 and list(mine.columns) == list(columns)
    assert np.abs(mine.S - S).max() < 1e-12
    assert np.abs(error - (y0 - plan[0][:, :3])).max() < 1e-12
    assert np.abs(mine.correction(error) - dr).max() < 1e-12
    corrected = ref08.simulate(plan, dr=dr, **known)[:, :3] - plan[0][:, :3]
    assert np.abs(mine.loop.fly(Held(), N, Shift(dr)) - corrected).max() < 1e-12


def test_limited_preview_is_the_notebooks():
    """Entry 08, section 3: the weights of the full solution, the later ones dropped."""
    plan = ref08.traj_fig8()
    _, y0, G, _, columns = ref08.oracle(plan, D=0.02)
    e, z = (plan[0][:, :3] - y0), np.zeros((N, 4))
    for i, j in enumerate(columns):
        z[j, :3] = np.einsum("akb,kb->a", G[3 * i:3 * i + 3].reshape(3, N, 3)[:, :j + 51], e[:j + 51])
    mine = Oracle(Fault(delay=0.02), N, OFF)
    assert np.abs(mine.correction(-e, preview=50) - z).max() < 1e-12


def test_known_answers():
    """Entry 08, 3(a) and (b): hover needs a constant 1/(1 + lambda) of the offset for mass, and nothing for lag and delay."""
    plan, middle = flight_from(CONFIG, "hover")[0], slice(300, 500)
    for fault, expected in ((Fault(mass=1.2), [0, 0, 0.10403]), (Fault(lag=1.5), [0, 0, 0]), (Fault(delay=0.02), [0, 0, 0]),
                            (Fault(offset=(0.001, 0.0)), [-0.06340 / 1.01, 0, 0])):
        o = Oracle(fault, N)
        dr = o.correction(o.loop.fly(plan, N))
        assert np.abs(dr[middle, :3] - expected).max() < 6e-5
    constant = Oracle(Fault(mass=1.2), N)
    assert np.abs(constant.constant(constant.loop.fly(plan, N), slice(150, 800)) - [0, 0, 0.10507, 0]).max() < 6e-5


@pytest.mark.parametrize("fault", [Fault(mass=1.2), Fault(drag=4), Fault(lag=1.5), Fault(delay=0.01), Fault(offset=(0.0005, 0.0005))])
def test_the_linear_loop_describes_the_flight(fault):
    """Without a correction, against MuJoCo over the first 4 s: within 10 % of the path error for a push or a twist. For lag
    and delay the linear loop misses about 30 % of the path (measured), but that is less than 0.5 mm RMS. What it leaves out is
    above all the lift that changes with a tilt error (F7)."""
    flown = fly_fault(NominalMPC(), FIGURE8, 4.0, fault, start_state(FIGURE8)).error
    size = lambda e: np.sqrt((e**2).sum(axis=1).mean())
    assert size(LinearLoop(fault).fly(FIGURE8, 400) - flown) < max(0.1 * size(flown), 0.5e-3)


def test_no_fault_gives_the_held_feedforward_error_only():
    e = LinearLoop(Fault()).fly(FIGURE8, N)[150:800]
    assert 1e3 * np.sqrt((e**2).sum(axis=1).mean()) < 0.07          # the 0.065 mm floor (decisions.md, 2026-12-29)


# --- never differentiated -----------------------------------------------------------------------------------------

def test_a_correction_reaches_the_position_entries_only():
    """The window the QP gets differs in order 0 alone, and the known parts of the plan do not move, for a rough correction."""
    seen = []

    class Spy(NominalMPC):
        def solve(self, x0, u_prev, window, known=None):
            seen.append((np.array(window), [np.array(v) for v in known]))
            return super().solve(x0, u_prev, window, known)

    rough = np.zeros((N, 4)); rough[:, :3] = 1e-3 * np.random.default_rng(1).normal(size=(N, 3))
    x = start_state(FIGURE8)
    for c in (None, Shift(rough)(2.0)):
        Spy().control(x, 2.0, FIGURE8, c)
    (w0, k0), (w1, k1) = seen
    assert np.abs(w1[:, 0] - w0[:, 0] - rough[201:222]).max() < 1e-15 and np.array_equal(w1[:, 1:], w0[:, 1:])
    assert all(np.array_equal(a, b) for a, b in zip(k0, k1))


def test_a_rough_correction_is_not_amplified():
    """1 mm of noise from sample to sample moves a command by at most the MPC's own gain, not by 1/dt^5 (entry 08, s.2)."""
    mpc, x = NominalMPC(), start_state(FIGURE8)
    gain = np.abs(LinearLoop(Fault(), mpc).Fdr).sum(axis=(1, 2)).max()
    noise = np.zeros((21, 4)); noise[:, :3] = 1e-3 * (-1.0) ** np.arange(21)[:, None]
    u = []
    for c in (None, noise):
        mpc.reset(); u.append(mpc.control(x, 0.0, FIGURE8, c)[0])
    assert 0 < np.abs(u[1] - u[0]).max() <= 1e-3 * gain + 1e-9


def test_the_module_contains_no_difference_quotient():
    text = inspect.getsource(module)
    assert not any(word in text for word in ("np.diff", "np.gradient", "derivative(", "savgol"))


# --- the closed loop does not change ------------------------------------------------------------------------------

@pytest.mark.parametrize("fault", [Fault(), Fault(delay=0.02), Fault(1.2, 4, 1.5, 0.02)])
def test_the_closed_loop_matrix_does_not_change(fault):
    """The answer to a disturbance is the same with and without the oracle: the correction is an input, not part of the loop."""
    o = Oracle(fault, N)
    dr = o.correction(o.loop.fly(FIGURE8, N))
    push = np.zeros(16); push[0], push[7] = 0.01, 0.02
    free, corrected = (o.loop.fly(FIGURE8, N, c, push) - o.loop.fly(FIGURE8, N, c) for c in (None, Shift(dr)))
    assert np.abs(free).max() > 0.005 and np.abs(free - corrected).max() < 1e-12


def test_the_disturbance_response_in_mujoco_does_not_change():
    """The same on the nonlinear plant, to second order: a 0.1 mm start offset dies out the same way."""
    fault, o = Fault(delay=0.01), Oracle(Fault(delay=0.01), N)
    dr = Shift(o.correction(o.loop.fly(FIGURE8, N)))
    answer = [fly_fault(NominalMPC(), FIGURE8, 3.0, fault, start_state(FIGURE8, (1e-4, 0, 0)), correction=c).error
              - fly_fault(NominalMPC(), FIGURE8, 3.0, fault, start_state(FIGURE8), correction=c).error for c in (None, dr)]
    assert np.abs(answer[0]).max() > 9e-5 and np.abs(answer[0] - answer[1]).max() < 1e-6


# --- what it may and may not see ----------------------------------------------------------------------------------

def test_a_shift_depends_on_time_only():
    samples = np.arange(4.0 * N).reshape(N, 4)
    shift = Shift(samples)
    assert list(inspect.signature(shift.__call__).parameters) == ["t"]
    assert np.array_equal(shift(0.0), samples[1:22]) and np.array_equal(shift(8.9)[:9], samples[891:900])
    assert not shift(8.9)[9:].any() and shift(8.99).shape == (21, 4)


def test_only_training_faults_have_an_oracle():
    class Other:
        pass
    with pytest.raises(TypeError):
        fault_matrices(Other())


def test_the_controller_does_not_know_the_oracle():
    for name in ("nominal_mpc.py", "closed_loop.py", "linear_model.py"):
        assert "import" not in [line.split()[0] for line in (ROOT / "src" / name).read_text().splitlines() if "oracle" in line and line.split()]
    log = fly(NominalMPC(), MujocoSim(start_state(FIGURE8)), FIGURE8, 0.5)
    assert np.isfinite(log.state).all()
