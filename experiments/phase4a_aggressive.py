"""Candidates for one more aggressive flight, judged from the PLAN ONLY. Nothing here is flown.
Usage: python experiments/phase4a_aggressive.py [scan]

Wanted: rotor or rate limits close to active without a fault, active with +20 % mass, planned tilt below 20 degrees.
"""
import multiprocessing as mp
import sys

import numpy as np

import phase4a_grid
from phase3_common import ROOT, P
from phase4a_grid import DT, label
from phase4a_predict import interior, predict, rms
from src.faults import Fault
from src.nominal_mpc import MpcDesign
from src.plans import N_ORD, N_OUT, Plan, fade_jet, product_jet, sin_jet

sys.path.insert(0, str(ROOT / "notebook" / "checks"))
from exactff08 import exact_motion  # noqa: E402
from linmodel import f_hover  # noqa: E402


class Wave(Plan):
    """Sum of sines on x, y, z, all faded in over tb: terms = [(axis, amplitude [m], angular frequency [rad/s], phase)].
    Each sine starts at zero displacement: its value at t = 0 is subtracted."""

    def __init__(self, terms, tb, **kw):
        super().__init__(**kw)
        self.terms, self.tb = terms, tb

    def _motion(self, t):
        F = fade_jet(t, self.tb)
        out = np.zeros((N_ORD, N_OUT, len(t)))
        for axis, size, w, phase in self.terms:
            jet = sin_jet(w, t, phase)
            jet[0] -= np.sin(phase)
            out[:, axis] += size * product_jet(F, jet)
        return out


def measure(plan, seconds):
    """What the plan alone asks of the vehicle that the MPC knows."""
    t = np.arange(int(round(seconds / DT))) * DT
    D = np.moveaxis(plan.flat(t), 1, 0)
    X, U = exact_motion(D)
    up = D[2][:, :3] + [0, 0, P.g]
    tilt = np.degrees(np.arccos(up[:, 2] / np.linalg.norm(up, axis=1)))
    u = U + f_hover
    return dict(tilt=tilt.max(), ceiling=1e3 * (P.f_max - u.max()), floor=1e3 * (u.min() - P.f_min),
                change=1e3 * np.abs(np.diff(u, axis=0)).max(), speed=np.linalg.norm(D[1][:, :3], axis=1).max(),
                low=D[0][:, 2].min(), high=D[0][:, 2].max(), heavy=1e3 * (P.f_max - 1.2 * u.max()))


def heave(A, T, tb=2.0):
    return Wave([(2, A, 2 * np.pi / T, 0.0)], tb), 9.0


def figure8_heave(A, B, T, phase, tb=2.0):
    """The figure-8 of the grid with a vertical wave at twice its frequency."""
    w = 2 * np.pi / T
    return Wave([(0, A, w, 0.0), (1, A / 2, 2 * w, 0.0), (2, B, 2 * w, phase)], tb), 9.0


def loop(A, B, T, phase, tb=2.0):
    """A sideways and forward circle whose height rises and falls once per turn: a tilted circle."""
    w = 2 * np.pi / T
    return Wave([(0, A, w, 0.0), (1, A, w, np.pi / 2), (2, B, w, phase)], tb), 9.0


def show(name, item):
    m = measure(*item)
    print(f"{name:34s} tilt {m['tilt']:5.1f} | ceiling {m['ceiling']:5.1f} floor {m['floor']:5.1f} mN | change {m['change']:5.2f} of {1e3 * MpcDesign().du_max:.1f} mN | "
          f"heavy {m['heavy']:6.1f} mN | speed {m['speed']:.2f} m/s, z {m['low']:.2f} to {m['high']:.2f}")
    return m


def scan():
    """The search the candidates were taken from."""
    for T in (1.0, 1.25, 1.5):
        for A in (0.1, 0.15, 0.2, 0.25, 0.3, 0.35):
            m = measure(*heave(A, T))
            if 2 < m["ceiling"] < 12 and m["floor"] > 5:
                show(f"heave A={A} T={T}", heave(A, T))
    for T in (2.5, 3.0):
        for A in (0.1, 0.15, 0.2):
            for B in (0.15, 0.2, 0.25, 0.3):
                for phase in np.radians([0, 90, 180, 270]):
                    m = measure(*figure8_heave(A, B, T, phase))
                    if 2 < m["ceiling"] < 12 and m["floor"] > 5 and m["tilt"] < 19:
                        show(f"fig8 A={A} B={B} T={T} ph={np.degrees(phase):.0f}", figure8_heave(A, B, T, phase))
    for T in (1.5, 1.75, 2.0):
        for A in (0.05, 0.1, 0.15):
            for B in (0.2, 0.3, 0.4, 0.5):
                m = measure(*loop(A, B, T, 0.0))
                if 2 < m["ceiling"] < 12 and m["floor"] > 5 and m["tilt"] < 19:
                    show(f"loop A={A} B={B} T={T}", loop(A, B, T, 0.0))


CANDIDATES = {"heave": heave(0.35, 1.5),                                       # straight up and down
              "figure8_heave": figure8_heave(0.15, 0.3, 3.0, 0.0),             # a small figure-8 that rises and falls
              "tilted_circle": loop(0.15, 0.5, 2.0, 0.0)}                      # a circle that rises and falls once per turn


def forecast(job):
    """The linear prediction with the exact force on the vehicle (mode "force" of phase4a_predict.predict)."""
    phase4a_grid.PROPOSED.update(CANDIDATES)
    return job, predict(job)[1]


def main():
    faults = [Fault(), Fault(mass=1.1), Fault(mass=1.2)]
    with mp.Pool(3) as pool:
        out = dict(pool.imap_unordered(forecast, [(n, f, s, "force") for n in CANDIDATES for f in faults for s in (True, False)]))
    for n, item in CANDIDATES.items():
        show(n, item)
        for f in faults:
            r, base = out[n, f, True, "force"], out[n, Fault(), True, "force"]
            e = interior(r["err"])
            rows = " ".join(f"{k}:{v}" for k, v in r["rows"].items() if v) or "none"
            print(f"    {label(f):10s} active of {len(r['err'])}: {rows} (continuous: {' '.join(f'{k}:{v}' for k, v in out[n, f, False, 'force']['rows'].items() if v) or 'none'}) | first {r['first']} s, lost {r['lost']} | "
                  f"RMS {rms(e):.3f} paired {rms(e - interior(base['err'])[:len(e)]):.3f} mean z {1e3 * e[:, 2].mean():+.2f} worst {r['worst']:.1f} mm | tilt {r['tilt']:.1f} | room {r['room']:.2f}/{r['floor']:.2f} mN")


if __name__ == "__main__":
    scan() if "scan" in sys.argv else main()
