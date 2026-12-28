"""The closed-loop runner on MuJoCo (notebook entry 05 timing, entry 06 section 11). Run: python -m pytest tests/test_closed_loop.py"""
import pathlib

import numpy as np
import pytest

from src import params as P
from src.closed_loop import DelayBuffer, design_from, flight_from, fly, load_config, start_state
from src.loop_analysis import period_map
from src.nominal_mpc import MpcDesign, NominalMPC
from src.plans import Hover
from src.plant import hover_state, step_interface
from src.sim_mujoco import MujocoSim

CONFIG = load_config(pathlib.Path(__file__).resolve().parents[1] / "configs" / "phase3_nominal.toml")


def test_config_is_the_notebook_design():
    """The design defaults are entry 06's and are compared with the notebook in test_nominal_mpc.py."""
    assert design_from(CONFIG) == MpcDesign()


class Recorder:
    """A simulator that only records what reaches the motors."""
    h = 0.001

    def __init__(self):
        self.received = []

    def state(self):
        return hover_state((0.01, 0.0, 1.0))

    def step(self, f_cmd):
        self.received.append(np.array(f_cmd))


@pytest.mark.parametrize("delay_ms", [0, 1, 13, 20])
def test_command_timing(delay_ms):
    """The command computed at t_k reaches the motors exactly one period plus the injected delay later."""
    sim = Recorder()
    log = fly(NominalMPC(), sim, Hover(), 0.1, delay=delay_ms / 1000)
    got = np.array(sim.received)
    lead = 10 + delay_ms
    assert np.all(got[:lead] == P.f_hover)
    assert np.array_equal(got[lead:], np.repeat(log.command, 10, axis=0)[:len(got) - lead])


def test_delay_must_be_whole_steps():
    with pytest.raises(ValueError):
        DelayBuffer(0.0015, 0.001, np.zeros(4))


@pytest.mark.parametrize("name", ["step", "figure8"])
def test_flight_respects_limits_and_repeats(name):
    """Box and rate limits on every command issued in MuJoCo; a repeat is bit-identical; zero correction = none."""
    plan, _ = flight_from(CONFIG, name)
    runs = [fly(NominalMPC(), MujocoSim(start_state(plan)), plan, 2.5, correction=c) for c in (None, None, np.zeros(4))]
    log = runs[0]
    for other in runs[1:]:
        assert np.array_equal(log.state, other.state) and np.array_equal(log.command, other.command)
    assert np.all(log.status == 1) and not log.diverged
    assert log.command.min() >= P.f_min and log.command.max() <= P.f_max
    steps = np.diff(np.vstack([np.full(4, P.f_hover), log.command]), axis=0)
    assert np.abs(steps).max() <= MpcDesign().du_max + 1e-9


def test_limits_hold_when_saturated():
    """A 1.5 m set-point jump drives the commands into the box and the rate limit."""
    log = fly(NominalMPC(), MujocoSim(hover_state((-1.5, 0, 0.5))), Hover(), 2.0)
    steps = np.diff(np.vstack([np.full(4, P.f_hover), log.command]), axis=0)
    assert log.active[:, :2].any() and log.active[:, 2:4].any()
    assert log.command.min() >= P.f_min and log.command.max() <= P.f_max
    assert np.abs(steps).max() <= MpcDesign().du_max + 1e-9


@pytest.mark.parametrize("h", [0.001, 0.0005])
def test_linear_simulator_steps_match_the_simulator(h):
    """period_map(sim_h) is the derivative of the real stepping chain at hover (basis of the delay-margin analysis)."""
    Phi, G = period_map(0.01, 0.003, I=P.I_full, sim_h=h)
    rng, eps = np.random.default_rng(1), 1e-6
    u = {j: rng.normal(size=4) for j in G}                       # u_{k-j}
    x = rng.normal(size=16) * 0.1

    def run(sign):
        s = hover_state()
        s[:3] += sign * eps * x[:3]; s[3:6] = sign * eps * x[3:6]; s[7:10] = sign * eps * x[6:9] / 2
        s[10:13] = sign * eps * x[9:12]; s[13:] += sign * eps * x[12:]
        n = round(0.01 / h)
        for i in range(n):                                       # total delay 13 ms: u_{k-2} for 3 ms, then u_{k-1}
            s, _ = step_interface(s, P.f_hover + sign * eps * u[2 if i * h < 0.003 - 1e-12 else 1], h)
        return np.r_[s[:6], 2 * s[7:10], s[10:]]

    slope = (run(1) - run(-1)) / (2 * eps)
    expected = Phi @ x + sum(G[j] @ u[j] for j in G)
    assert np.abs(slope - expected).max() < 1e-6 * max(1, np.abs(expected).max())
