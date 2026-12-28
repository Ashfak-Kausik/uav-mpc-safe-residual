"""Phase 3, step 5: where the no-fault tracking error comes from. Usage: python experiments/phase3_errors.py

The same MPC flies the same plan on a ladder of plants, each adding one effect to the one before:
  A linear      the MPC's own continuous model (entry 04), diagonal inertia
  B lift        + vertical acceleration (T/m) cos(tilt) - g instead of T/m - g: lift lost when tilting
  C thrust      + horizontal acceleration (T/m) R e3 instead of g x angle
  D attitude    + quaternion kinematics and the gyroscopic term: the full nonlinear body, diagonal inertia
  E inertia     + the full inertia matrix: src/plant.step, the continuous-time truth (entry 05, "The plant clock")
  F simulator   + the 1 ms timing chain of MuJoCo (lag first, then thrust held over the step)
A to E are integrated by RK4 at 1 ms with the lag inside, whose own error is about 1e-10 (entry 05), so they carry
no numerical error to speak of: F - E is the numerical error, and E - A the modelling error.
For scale, two rows add an injected delay to F, to set beside the lag and delay effects of entry 08.
The size of a step is the RMS distance between the two position histories, not the difference of two RMS errors.
"""
import multiprocessing as mp
import pathlib
import sys

import numpy as np

ROOT = pathlib.Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from src import params as P  # noqa: E402
from src.closed_loop import design_from, flight_from, fly, load_config, start_state  # noqa: E402
from src.linear_model import I_DIAG  # noqa: E402
from src.mixer import M  # noqa: E402
from src.nominal_mpc import NominalMPC, rotation_vector  # noqa: E402
from src.plant import lag_rate, step as reference_step  # noqa: E402
from src.rotation import quat_rate, rotation_matrix  # noqa: E402
from src.sim_mujoco import MujocoSim  # noqa: E402

CONFIG = load_config(ROOT / "configs" / "phase3_nominal.toml")
LADDER = "ABCDEF"


def quaternion(th):
    n = np.linalg.norm(th)
    return np.r_[1.0, th / 2] if n < 1e-12 else np.r_[np.cos(n / 2), np.sin(n / 2) * th / n]


class ModelPlant:
    """Plants A to E in continuous time. In A to C the attitude is the small rotation vector th with th' = w."""

    def __init__(self, x0, level, I=I_DIAG, h=P.h):
        self.h, self.level, self.I, self.linear = h, level, I, level in "ABC"
        att = rotation_vector(x0[6:10]) if self.linear else x0[6:10]
        self.s = np.r_[x0[:6], att, x0[10:]]                       # p, v, attitude (3 or 4), w, f

    def rate(self, s):
        v, att, w, f = s[3:6], s[6:-7], s[-7:-4], s[-4:]
        wrench = M @ f
        T, tau = wrench[0], wrench[1:]
        b3 = rotation_matrix(quaternion(att) if self.linear else att)[:, 2]
        acc = np.array([P.g * att[1], -P.g * att[0], T / P.m - P.g]) if self.linear else None
        if self.level == "B":
            acc[2] = T / P.m * b3[2] - P.g
        elif self.level != "A":
            acc = T / P.m * b3 - [0, 0, P.g]
        gyro = 0 if self.linear else np.cross(w, self.I @ w)
        return np.r_[v, acc, w if self.linear else quat_rate(att, w), np.linalg.solve(self.I, tau - gyro),
                     lag_rate(f, self.f_cmd)]

    def step(self, f_cmd):
        self.f_cmd, h, s = f_cmd, self.h, self.s
        k1 = self.rate(s); k2 = self.rate(s + h / 2 * k1); k3 = self.rate(s + h / 2 * k2); k4 = self.rate(s + h * k3)
        self.s = s + h / 6 * (k1 + 2 * k2 + 2 * k3 + k4)
        if not self.linear:
            self.s[6:10] /= np.linalg.norm(self.s[6:10])

    def state(self):
        s = self.s
        return np.r_[s[:6], quaternion(s[6:9]) if self.linear else s[6:10], s[-7:]]


class ReferencePlant:
    """src/plant.step itself, to confirm that ModelPlant E is the committed plant."""
    h = P.h

    def __init__(self, x0):
        self.x = x0

    def step(self, f_cmd):
        self.x = reference_step(self.x, f_cmd, self.h)[0]

    def state(self):
        return self.x


def run(job):
    name, plant = job
    plan, duration = flight_from(CONFIG, name)
    delay = {"F+10ms": 0.010, "F+20ms": 0.020}.get(plant, 0.0)
    x0 = start_state(plan)
    if plant == "ref":
        sim = ReferencePlant(x0)
    elif plant == "A+I":                                            # inertia alone, on the linear plant
        sim = ModelPlant(x0, "A", P.I_full)
    elif plant in "ABCD":
        sim = ModelPlant(x0, plant)
    elif plant == "E":
        sim = ModelPlant(x0, "D", P.I_full)
    else:                                                           # F and its refinements: MuJoCo at step h
        sim = MujocoSim(x0, {"F/2": 5e-4, "F/4": 2.5e-4}.get(plant, 1e-3))
    log = fly(NominalMPC(design_from(CONFIG)), sim, plan, duration, delay=delay)
    return job, log.error, log.reference


def main():
    plants = list(LADDER) + ["A+I", "F/2", "F/4", "ref", "F+10ms", "F+20ms"]
    jobs = [(name, plant) for name in CONFIG["flights"] for plant in plants]
    with mp.Pool(8) as pool:
        results = pool.map(run, jobs, chunksize=1)
    errors = {job: e for job, e, _ in results}
    out = ROOT / "results" / "phase3"
    out.mkdir(parents=True, exist_ok=True)
    np.savez_compressed(out / "errors.npz", **{f"{n}__{p}".replace("/", "_"): e for (n, p), e in errors.items()})

    head, tail, dt = CONFIG["score"]["head"], CONFIG["score"]["tail"], CONFIG["mpc"]["dt"]
    rms = lambda d: 1e3 * np.sqrt(np.mean(np.sum(d**2, axis=1)))
    axes = lambda d: " ".join(f"{v:8.4f}" for v in 1e3 * np.sqrt(np.mean(d**2, axis=0)))
    for name in CONFIG["flights"]:
        for label, window in (("whole", slice(None)),
                              ("interior", slice(round(head / dt), len(errors[name, "A"]) - round(tail / dt)))):
            e = {p: errors[name, p][window] for p in plants}
            print(f"\n{name}, {label}: tracking error RMS [mm] on each plant  "
                  + "  ".join(f"{p} {rms(e[p]):.4f}" for p in LADDER))
            rows = [("B-A lift lost when tilting", "B", "A"), ("C-B horizontal thrust", "C", "B"),
                    ("D-C attitude and gyroscopic", "D", "C"), ("E-D full inertia matrix", "E", "D"),
                    ("E-A all modelling", "E", "A"), ("F-E numerical, h = 1 ms", "F", "E"),
                    ("F/2-E numerical, h = 0.5 ms", "F/2", "E"), ("F/4-E numerical, h = 0.25 ms", "F/4", "E"),
                    ("F-F/2 change from halving", "F", "F/2"), ("(injected delay 10 ms)", "F+10ms", "F"), ("(injected delay 20 ms)", "F+20ms", "F"),
                    ("(inertia alone on A)", "A+I", "A"),
                    ("(E against src/plant.step)", "E", "ref")]
            for text, a, b in rows:
                d = e[a] - e[b]
                print(f"   {text:30s} rms {rms(d):9.5f}   xyz {axes(d)}   max {1e3 * np.linalg.norm(d, axis=1).max():8.4f}")


if __name__ == "__main__":
    main()
