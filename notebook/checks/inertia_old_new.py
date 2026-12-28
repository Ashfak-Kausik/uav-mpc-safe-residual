"""Old and new values of every plant quantity that depends on the inertia (correction of 2026-12-28).

old: the plant analysed with the MPC's diagonal inertia. new: the plant with its full inertia matrix, as simulated.
The controller is the same in both columns. Usage: python inertia_old_new.py   (not part of run_all.py)
"""
import itertools
from concurrent.futures import ProcessPoolExecutor
import numpy as np
import params as P
from linmodel import MIX
from mpc06 import DT, channel_margins, cliff, closed_loop, loop_at_plant_input, spectral_radius
from ref08 import bisect, closed_loop_traj, plant_disc, rho, rms_int, simulate, traj_fig8
from loop10 import DEV_RIGID, S_DELTA, first_crossing, freq_resp, hinf_certified, hinf_sweep, lti

COMBOS = list(itertools.product([1.0, 1.2], [1, 4], [0.5, 1.0, 1.5], [0, 1, 2]))
WORST = dict(drag_scale=4, tau_ratio=1.5, D=0.02)


def locus_margin(I, impl="b", tau_true=P.tau_m, n=20000):
    """min over the eigenvalues of the 4x4 loop matrix of (phase margin) / (crossover): the delay margin when the
    channels are coupled. With a diagonal inertia the eigenvalues are the channels themselves."""
    ws = np.linspace(5, 60, n)
    ev = np.array([np.linalg.eigvals(loop_at_plant_input(w, tau_true=tau_true, impl=impl, I=I)) for w in ws])
    big = ev[np.arange(n), np.abs(ev).argmax(axis=1)]            # the largest locus crosses 1 last
    i = np.flatnonzero(np.abs(big) >= 1)[-1]
    return ws[i], np.degrees(np.angle(big[i])) % 360 - 180


def chunk(args):
    which, part = args
    I = P.I_full if which == "new" else P.I_diag
    out = {}
    if part == 0:
        for impl in "ab":
            m = channel_margins(8000, impl=impl, I=I)
            for ch in ("roll", "pitch", "yaw"):
                out[f"06 ({impl}) {ch} crossover [rad/s]"] = m[ch]["wc"]
                out[f"06 ({impl}) {ch} phase margin [deg]"] = m[ch]["pm"]
                out[f"06 ({impl}) {ch} gain margin"] = m[ch]["gm"]
            out[f"06 ({impl}) spectral radius"] = spectral_radius(closed_loop(impl=impl, I=I)[0])
            out[f"06 ({impl}) delay limit [ms]"] = 1e3 * cliff("D", 0.0, 0.08, impl=impl, I=I)
            out[f"06 ({impl}) upper lag limit [tau_m]"] = cliff("tau_true", 1.5 * P.tau_m, 6 * P.tau_m, impl=impl, I=I) / P.tau_m
        out["06 (b) lower lag limit [tau_m]"] = cliff("tau_true", 0.1 * P.tau_m, 0.3 * P.tau_m, impl="b", I=I) / P.tau_m
        wc, pm = locus_margin(I)
        out["06 (b) coupled loop: crossover [rad/s]"] = wc
        out["06 (b) coupled loop: phase margin [deg]"] = pm
        out["06 (b) coupled loop: PM/w_c [ms]"] = 1e3 * np.radians(pm) / wc
    if part == 1:
        for s in (0.5, 1.5, 2.0):
            out[f"07 delay limit with lag x{s} [ms]"] = 1e3 * cliff("D", 0.0, 0.04, tau_true=s * P.tau_m, I=I)
        for s in (0.5, 1.0, 1.5):
            out[f"07 delay limit, thrust measured, lag x{s} [ms]"] = 1e3 * cliff("D", 0.0, 0.04, tau_true=s * P.tau_m, I=I, thrust="measured")
        rhos = {c: rho(closed_loop_traj(mass_ratio=c[0], drag_scale=c[1], tau_ratio=c[2], D=c[3] * DT, I=I)) for c in COMBOS}
        out["07 combinations stable, of 36"] = sum(v < 1 for v in rhos.values())
        out["07 largest spectral radius of the stable ones"] = max(v for v in rhos.values() if v < 1)
        out["07 delay limit at the worst combination's mass, drag and lag [ms]"] = 1e3 * bisect(
            lambda D: rho(closed_loop_traj(drag_scale=4, tau_ratio=1.5, D=D, I=I)) - 1, 0.0, 0.04)
        scale = DEV_RIGID[6] / S_DELTA[0]
        for name, mm in (("nominal", {}), ("delay 10 ms", dict(D=.01)), ("delay 20 ms", dict(D=.02)), ("delay 22 ms", dict(D=.022)),
                         ("lag x1.5", dict(tau_ratio=1.5)), ("lag x2", dict(tau_ratio=2.0)), ("lag x2.7", dict(tau_ratio=2.7))):
            out[f"07 gain reference to tilt, {name} [rad/m]"] = hinf_certified(*lti("tilt", I=I, **mm)) * scale
    if part == 2:
        out["08 trajectory law: delay limit [ms]"] = 1e3 * bisect(lambda D: rho(closed_loop_traj(D=D, I=I)) - 1, 0.0, 0.04)
        out["08 trajectory law: lag limits, lower [tau_m]"] = bisect(lambda s: rho(closed_loop_traj(tau_ratio=s, I=I)) - 1, 0.1, 0.3)
        out["08 trajectory law: lag limits, upper [tau_m]"] = bisect(lambda s: rho(closed_loop_traj(tau_ratio=s, I=I)) - 1, 1.5, 4.0)
        f8 = traj_fig8()
        base = simulate(f8, I=I)
        out["08 figure-8 RMS, linear plant, no mismatch [mm]"] = 1e3 * rms_int(f8[0], base)
        for D in (0.01, 0.02):
            y = simulate(f8, D=D, I=I)
            out[f"08 figure-8 RMS, delay {D*1e3:.0f} ms [mm]"] = 1e3 * rms_int(f8[0], y)
            out[f"08 figure-8 path change by delay {D*1e3:.0f} ms (paired) [mm]"] = 1e3 * rms_int(base, y)
        for name, mm in (("nominal", {}), ("lag x0.3", dict(tau_ratio=.3)), ("lag x0.5", dict(tau_ratio=.5)), ("lag x0.7", dict(tau_ratio=.7)),
                         ("lag x1.3", dict(tau_ratio=1.3)), ("lag x1.5", dict(tau_ratio=1.5)), ("lag x2", dict(tau_ratio=2.)),
                         ("delay 5 ms", dict(D=.005)), ("delay 10 ms", dict(D=.01)), ("delay 15 ms", dict(D=.015)), ("delay 20 ms", dict(D=.02)),
                         ("mass x0.8", dict(mass_ratio=.8)), ("mass x0.9", dict(mass_ratio=.9)), ("mass x1.1", dict(mass_ratio=1.1)),
                         ("mass x1.2", dict(mass_ratio=1.2)), ("mass x1.3", dict(mass_ratio=1.3)),
                         *((f"drag x{s}", dict(drag_scale=s)) for s in (1, 2, 4, 8, 16))):
            out[f"10 certified gain, {name}"] = hinf_certified(*lti(I=I, **mm))
    if part == 3:
        g = {c: hinf_certified(*lti(mass_ratio=c[0], drag_scale=c[1], tau_ratio=c[2], D=c[3] * DT, I=I))
             for c in COMBOS if not (c[2] == 0.5 and c[3] == 2)}
        worst = max(g, key=g.get)
        out["10 gamma-bar (largest gain over the 32 combinations)"] = g[worst]
        out["10 ... reached at (mass, drag, lag, delay/dt)"] = str(worst)
    if part == 4:
        for name, mm in (("nominal", {}), ("delay 20 ms", dict(D=.02)), ("worst combination", WORST)):
            A, B, C = lti(I=I, **mm)
            g = hinf_certified(A, B, C)
            w = hinf_sweep(A, B, C)[1]
            U, s, Vh = np.linalg.svd(freq_resp(A, B, C, w))
            a = []
            for ph in np.linspace(0, np.pi, 24):
                u, v = np.real(np.exp(1j * ph) * U[:, 0]), np.real(np.exp(1j * ph) * Vh[0].conj())
                K = np.outer(v, u) / (np.linalg.norm(u) * np.linalg.norm(v))
                a += [first_crossing(lambda al: A + al * B @ (sg * K) @ C, hi=200) for sg in (1, -1)]
            out[f"10 small-gain bound 1/gamma, {name}"] = 1 / g
            out[f"10 exact boundary, worst rank-one K at the peak ({w:.1f} rad/s), {name}" if which == "new"
                else f"10 exact boundary, worst rank-one K, {name}"] = min(a)
            sig = np.array([np.linalg.svd(freq_resp(A, B, C, x), compute_uv=False) for x in np.linspace(1e-4, np.pi / DT, 400)])
            out[f"10 singular values over frequency: min, {name}"] = sig.min()
            out[f"10 singular values over frequency: max, {name}"] = sig.max()
    return which, part, out


if __name__ == "__main__":
    jobs = [(w, p) for p in (3, 4, 1, 2, 0) for w in ("old", "new")]
    with ProcessPoolExecutor(5) as pool:
        res = {(w, p): o for w, p, o in pool.map(chunk, jobs)}
    show = lambda v: v if isinstance(v, str) else f"{v:.4g}" if abs(v) < 1 else f"{v:.3f}"
    print(f"{'quantity':78s} {'old':>14s} {'new':>14s}")
    for p in range(5):
        for (k, o), (kn, n) in zip(res[("old", p)].items(), res[("new", p)].items()):
            print(f"{kn:78s} {show(o):>14s} {show(n):>14s}")
