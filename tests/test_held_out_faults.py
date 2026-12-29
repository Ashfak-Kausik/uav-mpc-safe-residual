"""The test-only faults (entry 07, section 12): the plant is right, and nothing can load them by accident.

No MPC flight here: they are flown once, by experiments/phase4a2_heldout.py. Run: python -m pytest tests/test_held_out_faults.py
"""
import dataclasses
import pathlib
import sys

import numpy as np
import pytest

from src import faults
from src import params as P
from src.held_out_faults import PURPOSES, HeldOutFault, HeldOutSim, held_out_faults
from src.nominal_mpc import NominalMPC
from src.plant import QUAT, RATE, THRUST, VEL, hover_state
from src.sim_mujoco import MujocoSim

ROOT = pathlib.Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "notebook" / "checks"))
import plant07  # noqa: E402

LIST = held_out_faults("uncorrected baseline")
# faults.py: a pointer in its docstring. families.py: reads the baseline results for the family table, chooses nothing.
ALLOWED = {"src/held_out_faults.py", "src/faults.py", "experiments/phase4a2_heldout.py", "experiments/phase4a2_families.py"}


def test_only_the_named_files_mention_them():
    """Training code is anything else in src/ or experiments/. A new file that needs them must be added here, in the open."""
    users = {str(p.relative_to(ROOT)) for folder in ("src", "experiments") for p in (ROOT / folder).rglob("*.py")
             if "held_out" in p.read_text().lower() or "heldout" in p.read_text().lower().replace("phase4a2_heldout", "")}
    assert users <= ALLOWED
    assert not any("import" in line and "held_out" in line for line in (ROOT / "src/faults.py").read_text().splitlines())


def test_the_list_needs_an_allowed_purpose():
    for purpose in ("training", "tuning", "threshold", "", None):
        with pytest.raises(PermissionError):
            held_out_faults(purpose)
    with pytest.raises(TypeError):
        held_out_faults()
    assert set(PURPOSES) == {"uncorrected baseline", "final evaluation"} and len(LIST) == 9


def test_the_training_plant_cannot_express_or_accept_them():
    assert [f.name for f in dataclasses.fields(faults.Fault)] == ["mass", "drag", "lag", "delay", "lag_form", "offset"]
    for fault in LIST.values():
        assert not isinstance(fault, faults.Fault)
        with pytest.raises(TypeError):
            faults.FaultySim(fault=fault)
        with pytest.raises((TypeError, AttributeError)):
            faults.fly_fault(NominalMPC(), None, 1.0, fault, hover_state())


def test_no_fault_is_bit_identical():
    rng = np.random.default_rng(20261229)
    a, b = MujocoSim(), HeldOutSim()
    for f in rng.uniform(P.f_min, P.f_max, (300, 4)):
        assert np.array_equal(a.step(f), b.step(f))


@pytest.mark.parametrize("name", LIST)
def test_matches_the_notebook_plant(name):
    """Half a second of random commands, one per 10 ms, from random moving and tilted states."""
    fault, rng, worst = LIST[name], np.random.default_rng(20261229), 0.0
    note = plant07.Plant(thrust_factor=np.array(fault.rotors), inertia_factor=fault.inertia, wind=fault.force if fault.wind else None)
    for _ in range(3):
        x = hover_state((0, 0, 1))
        x[VEL], x[RATE], x[THRUST] = rng.normal(size=3), 2 * rng.normal(size=3), rng.uniform(P.f_min, P.f_max, 4)
        q = np.r_[1.0, 0.3 * rng.normal(size=3)]
        x[QUAT] = q / np.linalg.norm(q)
        sim = HeldOutSim(x, fault)
        note.reset(); note.x, note.f = x[:13].copy(), x[THRUST].copy()
        for f in rng.uniform(P.f_min, P.f_max, (50, 4)):
            for _ in range(10):
                y = sim.step(f)
            note.step_period(f)
            q = note.x[6:10] * np.sign(note.x[6:10] @ y[QUAT])
            worst = max(worst, np.abs(y - np.r_[note.x[:6], q, note.x[10:13], note.f]).max())
    print(f"{name}: largest difference {worst:.1e}")
    assert worst < 1e-7


def test_each_fault_does_what_entry_07_says():
    level = np.full(4, P.f_hover)
    y = HeldOutSim(fault=HeldOutFault(wind=0.07)).step(level)
    assert np.allclose(y[VEL], [0, 0.07 * P.g * 0.001, 0], rtol=0, atol=1e-9)
    gust = HeldOutFault(wind=0.07, wind_hz=1.0)
    assert np.allclose([gust.force(t)[1] for t in (0, 0.25, 0.5, 0.75)], 0.07 * P.m * P.g * np.array([0, 1, 0, -1]), atol=1e-15)
    for rotors in ((0.8,) * 4, (0.9, 1, 1, 1)):
        sim = HeldOutSim(fault=HeldOutFault(rotors=rotors))
        for _ in range(1000):
            y = sim.step(level)
        assert np.allclose(y[THRUST], np.array(rotors) * P.f_hover, rtol=1e-6)
    twist = np.array([1.05, 0.95, 0.95, 1.05]) * P.f_hover
    rate = [HeldOutSim(fault=HeldOutFault(inertia=v)).step(twist)[RATE] for v in (0.7, 1.0, 1.3)]
    assert np.allclose(rate[0] * 0.7, rate[1], rtol=1e-4) and np.allclose(rate[2] * 1.3, rate[1], rtol=1e-4)
    for bad in (dict(inertia=0), dict(rotors=(1, 1, 1)), dict(rotors=(1, 1, 1, 0)), dict(wind_hz=-1)):
        with pytest.raises(ValueError):
            HeldOutFault(**bad)
