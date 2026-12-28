"""Entry 08: the reference correction (resolves F-2 and F-7). Every number quoted in 08_reference_correction.md
is computed here. Linear closed loop, implementation (b), trajectory-reference MPC unless stated."""
import pathlib
import sys
import numpy as np
import params as P
from quad_sym import Report
from linmodel import NX, NU
from mpc06 import DT, N, K, U_MIN, U_MAX, DU_MAX, TILT_MAX
from ref08 import (Fx, Fflat, Fpos, NWS, LAMBDA, simulate, closed_loop_traj, rho, bisect, oracle, traj_step,
                   traj_ramp, traj_fig8, interior, rms_int, lift_thrust, lift_command, force_error)
from exactff08 import SETTINGS, exact_motion, linear_motion, planned_parts, predict_flight, simulate_known
sys.path.insert(0, str(pathlib.Path(__file__).resolve().parents[2]))
from src.plans import Circle, Figure8  # noqa: E402

rep = Report("check_08_reference_correction")

# ---------------------------------------------------------------- 0. the trajectory-reference law
rep.check("trajectory MPC: the feedback part of the unconstrained law equals the LQR gain K (Fx = K)", np.abs(Fx - K).max() < 1e-9,
          f"{np.abs(Fx - K).max():.1e}")
A0 = closed_loop_traj()
x0 = np.zeros(NX); x0[0] = 0.01; x0[7] = 0.02
Yf = simulate(np.zeros((6, 60, 4)), x0=x0)
zs = [np.r_[x0, np.zeros(A0.shape[0] - NX)]]
for _ in range(59):
    zs.append(A0 @ zs[-1])
rep.check("closed-loop matrix reproduces the simulated free response (60 steps)", np.abs(np.array(zs)[:, 0] - Yf[:, 0]).max() < 1e-12)
rd = bisect(lambda D: rho(closed_loop_traj(D=D)) - 1, 0.0, 0.04)
rl_hi = bisect(lambda s: rho(closed_loop_traj(tau_ratio=s)) - 1, 1.5, 4.0)
rl_lo = bisect(lambda s: rho(closed_loop_traj(tau_ratio=s)) - 1, 0.1, 0.3)
rep.check("trajectory law: spectral radius 0.9588; delay cliff 23.02 ms; lag cliffs 0.213 and 2.79 (entry 06 values to 0.1 ms / 0.005)",
          abs(rho(A0) - 0.9588) < 1e-4 and abs(rd - 0.02302) < 5e-5 and abs(rl_lo - 0.213) < 0.002 and abs(rl_hi - 2.792) < 0.003,
          f"{rd*1e3:.2f} ms, {rl_lo:.3f}, {rl_hi:.3f}")

# ---------------------------------------------------------------- 1. reference content: trajectory vs constant set-point
ramp, f8, step = traj_ramp(), traj_fig8(), traj_step()
k4 = int(4.0 / DT)
lag_traj = ramp[0, k4, 0] - simulate(ramp)[k4, 0]
lag_const = ramp[0, k4, 0] - simulate(ramp, law="const")[k4, 0]
rep.check("1 m/s ramp: the trajectory reference removes the steady lag (< 1 um); the constant-reference ablation lags 0.476 m",
          abs(lag_traj) < 1e-6 and abs(lag_const - 0.476) < 0.002, f"{lag_traj:.1e} m vs {lag_const:.3f} m")
acc = np.linalg.norm(f8[2, :, :2], axis=1).max()
spd = np.linalg.norm(f8[1, :, :2], axis=1).max()
rep.check("figure-8 (A = 0.28 m, period 3 s): peak speed 0.83 m/s, peak acceleration 3.38 m/s^2 = 19.0 deg of tilt",
          abs(spd - 0.829) < 0.005 and abs(acc - 3.38) < 0.02 and abs(np.degrees(np.arctan(acc / P.g)) - 19.0) < 0.15,
          f"{spd:.3f} m/s, {acc:.3f} m/s^2")
e_traj, e_const = rms_int(f8[0], simulate(f8)), rms_int(f8[0], simulate(f8, law="const"))
print(f"   figure-8 interior RMS: trajectory {e_traj*1e3:.4f} mm, constant set-point {e_const*1e3:.1f} mm")
e_diag = rms_int(f8[0], simulate(f8, I=P.I_diag))
rep.check("figure-8, no mismatch: 0.42 mm RMS (interior), all of it from the inertia simplification (0.0005 mm on a plant with diagonal inertia); set-point ablation 232 mm",
          abs(e_traj - 0.42e-3) < 1e-5 and e_diag < 1e-6 and abs(e_const - 0.232) < 0.003, f"{e_traj*1e3:.4f} mm, {e_diag*1e3:.4f} mm")
cons = []
for name, pl in (("step", step), ("ramp", ramp), ("fig8", f8)):
    for mm in (dict(), dict(mass_ratio=1.3), dict(D=0.02), dict(tau_ratio=2.0)):
        Y, U, X = simulate(pl, full=True, **mm)
        cons.append((name, str(mm), U.min(), U.max(), np.abs(np.diff(U, axis=0)).max(), np.abs(X[:, 6:8]).max()))
for cc in cons:
    print(f"   {cc[0]:5s} {cc[1]:22s} u in [{cc[2]:+.4f}, {cc[3]:+.4f}] N, max step {cc[4]:.4f} N, max tilt {np.degrees(cc[5]):5.1f} deg")
rep.check("step 0.1 m, ramp 1 m/s and figure-8, nominal and at mass +30 %, delay 20 ms, lag x2: box, rate and tilt constraints inactive",
          all(U_MIN < c[2] and c[3] < U_MAX and c[4] < DU_MAX and c[5] < TILT_MAX for c in cons))

# ---------------------------------------------------------------- 2. taxonomy: feedforward vs feedback corrections
dr_any = np.zeros((f8.shape[1], 4)); dr_any[:, 0] = 0.01 * np.sin(np.arange(f8.shape[1]) * 0.05)
xp = np.zeros(NX); xp[0] = 0.001
d1 = simulate(f8, dr=dr_any, x0=xp, D=0.02) - simulate(f8, dr=dr_any, D=0.02)
d2 = simulate(f8, x0=xp, D=0.02) - simulate(f8, D=0.02)
rep.check("feedforward correction: the response to an initial perturbation is identical with and without it (eigenvalues unchanged)",
          np.abs(d1 - d2).max() < 1e-14)


def Kc_form(form, c):
    Kc = np.zeros((4, 12))
    if form == "vel":
        Kc[0, 3] = Kc[1, 4] = c * DT
    elif form == "pos":
        Kc[0, 0] = Kc[1, 1] = Kc[2, 2] = -c
    elif form == "tilt":
        Kc[0, 7] = c; Kc[1, 6] = -c
    return Kc


def dcliff(Kc):
    return bisect(lambda D: rho(closed_loop_traj(Kc=Kc, D=D)) - 1, 0.0, 0.06)


fb = {(f, c): dcliff(Kc_form(f, c)) for f, c in (("vel", -2), ("vel", 4), ("pos", -0.5), ("pos", 1.0),
                                                ("tilt", -0.2), ("tilt", -0.1), ("tilt", 0.1), ("tilt", 0.2))}
print("   delay cliff [ms] under feedback corrections:", {k: round(v * 1e3, 2) for k, v in fb.items()})
rep.check("feedback on measured velocity (lead of -2 ... +4 periods) moves the delay cliff by < 0.1 ms",
          abs(fb[("vel", -2)] - rd) < 1e-4 and abs(fb[("vel", 4)] - rd) < 1e-4)
rep.check("feedback on position (gain -0.5 ... +1) moves it by < 0.35 ms",
          abs(fb[("pos", -0.5)] - rd) < 3.5e-4 and abs(fb[("pos", 1.0)] - rd) < 3.5e-4)
rep.check("feedback on TILT moves it strongly both ways: -0.2 m/rad -> 19.5 ms (narrows 15 %), +0.2 m/rad -> 26.9 ms (widens 17 %)",
          abs(fb[("tilt", -0.2)] - 0.01955) < 1e-4 and abs(fb[("tilt", 0.2)] - 0.02695) < 1e-4
          and fb[("tilt", -0.1)] < rd < fb[("tilt", 0.1)])

# ---------------------------------------------------------------- 3. the oracle
hold = np.zeros((6, 700, 4))
dr, y0, G, S, cols = oracle(hold, mass_ratio=1.2)
sl = slice(250, 400)
steady_off = -y0[sl, 2].mean()
print(f"   mass +20 % on hover: oracle shift {dr[sl, 2].mean()*1e3:.2f} mm, steady offset {steady_off*1e3:.2f} mm")
rep.check("(a) mass +20 % on hover (7 s): oracle = constant altitude shift = steady offset / (1 + lambda) = 105.07 / 1.01 = 104.03 mm",
          abs(dr[sl, 2].mean() - steady_off / (1 + LAMBDA)) < 1e-5 and np.std(dr[sl, 2]) < 1e-6)
hold = np.zeros((6, 300, 4))
dr, y0, *_ = oracle(ramp, drag_scale=4)
lag_d = ramp[0, k4, 0] - y0[k4, 0]
print(f"   drag x4 on the ramp: oracle lead {dr[k4, 0]*1e3:.2f} mm, steady lag {lag_d*1e3:.2f} mm")
rep.check("(a) drag x4 on the 1 m/s ramp: oracle = constant lead matching the steady lag (95 mm) to 1.5 %",
          abs(dr[k4, 0] / lag_d - 1) < 0.015)
zero_hold = all(np.abs(oracle(hold, **mm)[0]).max() == 0.0 for mm in (dict(D=0.02), dict(tau_ratio=1.5), dict(tau_ratio=0.5)))
rep.check("(b) delay 20 ms and lag x1.5 / x0.5 on a held set-point: the oracle correction is exactly zero (F-2)", zero_hold)
dr20, y020, *_ = oracle(f8, D=0.02)
si = interior(f8.shape[1])
mx20 = np.abs(dr20[si]).max()
rep.check("(b) ... and nonzero on the figure-8 (delay 20 ms)", mx20 > 1e-5, f"max |dr| {mx20*1e3:.3f} mm")
# (c) is the delay oracle a time advance by D?  Tested: no. The delay's own part is the PAIRED difference between the oracles with
# and without the delay: the plain oracle also corrects the inertia simplification, which has nothing to do with the delay.
dr00 = oracle(f8)[0]
dr10 = oracle(f8, D=0.01)[0] - dr00
paired20 = dr20 - dr00
mx10 = np.abs(dr10[si]).max()
T8 = f8.shape[1]


def best_advance(drD):
    tgt = drD[si, :2].reshape(-1)
    best = None
    for tau_ in np.arange(-0.05, 0.15, 0.001):
        idx = np.arange(T8)[si] + tau_ / DT
        adv = np.column_stack([np.interp(idx, np.arange(T8), f8[0][:, a]) - f8[0][si, a] for a in (0, 1)])
        res = np.linalg.norm(tgt - adv.reshape(-1)) / np.linalg.norm(tgt)
        if best is None or res < best[1]:
            best = (tau_, res)
    return best


ba = best_advance(paired20)
tgt = paired20[si, :2].reshape(-1)
mx00, mxp = np.abs(dr00[si]).max(), np.abs(paired20[si]).max()
plain = dr20[si, :2].reshape(-1)
Xd = np.column_stack([f8[o][si, :2].reshape(-1) for o in range(1, 6)])
c_, *_ = np.linalg.lstsq(Xd, tgt, rcond=None)
r2_joint = 1 - np.sum((tgt - Xd @ c_) ** 2) / np.sum(tgt ** 2)
cp, *_ = np.linalg.lstsq(Xd, plain, rcond=None)
r2_plain = 1 - np.sum((plain - Xd @ cp) ** 2) / np.sum(plain ** 2)
r2_single = []
for o in range(1, 6):
    x1 = f8[o][si, :2].reshape(-1, 1)
    c1, *_ = np.linalg.lstsq(x1, tgt, rcond=None)
    r2_single.append(1 - np.sum((tgt - x1 @ c1) ** 2) / np.sum(tgt ** 2))
print(f"   delay 20 ms oracle: best pure time advance {ba[0]*1e3:.1f} ms (residual {ba[1]:.3f}); R^2 vs single derivatives 1..5",
      [round(v, 3) for v in r2_single], f"; joint {r2_joint:.3f}")
rep.check("(c) the delay oracle is NOT a time advance by D: the best pure advance is ~1 ms and leaves 85 % of it unexplained",
          abs(ba[0]) <= 0.002 and ba[1] > 0.8, f"{ba[0]*1e3:.1f} ms, residual {ba[1]:.3f}")
rep.check("(c) no single derivative explains it (R^2 <= 0.56); jointly the plan's 1st-5th derivatives explain 94 % (R^2 = 0.944); unpaired only 72 %",
          max(r2_single) < 0.56 and abs(r2_joint - 0.944) < 0.005 and abs(r2_plain - 0.720) < 0.005, f"{r2_joint:.3f}, {r2_plain:.3f}")
rep.check("(c) it is linear in D (max 1.48 mm at 10 ms, 3.01 mm at 20 ms) and 5.5x smaller than a naive advance D v_max = 16.6 mm; without a delay the oracle is 0.90 mm",
          abs(mx10 - 0.00148) < 3e-5 and abs(mxp - 0.00301) < 3e-5 and abs(mxp / mx10 - 2.04) < 0.05
          and abs(0.02 * spd / mxp - 5.5) < 0.1 and abs(mx00 - 0.00090) < 1e-5)
dr30, *_ = oracle(f8, D=0.030)
grow = simulate(f8, dr=dr30, x0=xp, D=0.030) - simulate(f8, dr=dr30, D=0.030)
decay = simulate(f8, dr=dr20, x0=xp, D=0.020) - simulate(f8, dr=dr20, D=0.020)
rep.check("(d) inside the set (20 ms) a 1 mm perturbation decays under the oracle; beyond the cliff (30 ms) it grows > 100x",
          np.abs(decay[-100:]).max() < 1e-4 and np.abs(grow[-100:]).max() > 0.1)
prev, trunc = {}, {}
for name, mm in (("delay", dict(D=0.02)), ("mass", dict(mass_ratio=1.2)), ("drag", dict(drag_scale=4)), ("lag", dict(tau_ratio=1.5))):
    drm, y0m, Gm, _, cl = oracle(f8, **mm)
    c0 = len(cl) // 2; j = cl[c0]
    w = np.abs(Gm[3 * c0].reshape(f8.shape[1], 3)[:, 0])
    cum = np.cumsum(w[j:]) / w[j:].sum()
    prev[name] = (int(np.argmax(cum >= 0.95)), int(np.argmax(cum >= 0.99)), round(w[:j].sum() / w.sum(), 3))
    # performance of the oracle when it may only use errors up to L samples ahead (weights masked, not re-optimised)
    e = (f8[0][:, 0:3] - y0m).reshape(-1)
    before = rms_int(f8[0], y0m)
    tt = np.repeat(np.arange(T8), 3); cj = np.repeat(np.array(cl), 3)
    for L in (0, NWS, 50):
        z = (Gm * ((tt[None, :] - cj[:, None]) <= L)) @ e
        d = np.zeros((T8, 4))
        for ci, jj in enumerate(cl):
            d[jj, :3] = z[3 * ci:3 * ci + 3]
        trunc[(name, L)] = 1 - rms_int(f8[0], simulate(f8, dr=d, **mm)) / before
print("   oracle kernel (future samples holding 95 %, 99 % of the weight; share on past errors):", prev)
print("   fraction of the error removed with preview limited to L samples:", {k: round(v, 3) for k, v in trunc.items()})
rep.check("preview: the full oracle's kernel is long (95 % of its future weight within 130 samples = 1.3 s for delay, 37-46 for the others)",
          prev["delay"][0] == 130 and prev["mass"][0] == 46 and prev["lag"][0] == 37)
rep.check("with preview limited to the 21-step horizon window the oracle still removes 73-93 % of the error; with 0.5 s, 93-98 %",
          all(0.72 <= trunc[(n, NWS)] <= 0.93 for n in prev) and all(0.925 <= trunc[(n, 50)] <= 0.985 for n in prev))
rep.check("with NO preview (past errors only) the same correction makes tracking WORSE at every case (-63 % to -93 %)",
          all(trunc[(n, 0)] < -0.6 for n in prev))

# ---------------------------------------------------------------- 4. tests over the admissible set (figure-8)
grid = ([dict(mass_ratio=s) for s in (0.8, 0.9, 1.1, 1.2, 1.3)] + [dict(drag_scale=s) for s in (1, 2, 4, 8, 16)]
        + [dict(tau_ratio=s) for s in (0.3, 0.5, 0.7, 1.3, 1.5, 2.0)] + [dict(D=k * DT) for k in (0.5, 1, 1.5, 2)])
table = []
for mm in grid:
    drm, y0m, *_ = oracle(f8, **mm)
    before, after = rms_int(f8[0], y0m), rms_int(f8[0], simulate(f8, dr=drm, **mm))
    table.append((list(mm.items())[0], before, after))
    print(f"   {str(mm):22s} figure-8 interior RMS: nominal MPC {before*1e3:8.3f} mm -> with oracle {after*1e3:7.3f} mm")
rep.check("oracle improves tracking at every one of the 20 single-mismatch points inside the admissible set",
          all(a < b for _, b, a in table))
TB = {k: (b, a) for k, b, a in table}
rep.check("oracle cuts the error by > 90 % at every point", all(a / b < 0.1 for (b, a) in TB.values()),
          f"worst remaining fraction {max(a / b for (b, a) in TB.values()):.3f}")
rep.check("... and by >= 95 % at every point except drag x16 (94.9 %)",
          all(a / b < 0.05 for k, (b, a) in TB.items() if k != ("drag_scale", 16)) and abs(1 - TB[("drag_scale", 16)][1] / TB[("drag_scale", 16)][0] - 0.949) < 0.002)
rep.check("table spot values: mass 1.2 105.1 -> 1.03 mm; drag x16 103.6 -> 5.29 mm; lag x2 2.11 -> 0.070 mm; delay 20 ms 0.774 -> 0.024 mm",
          abs(TB[("mass_ratio", 1.2)][0] - 0.1051) < 3e-4 and abs(TB[("mass_ratio", 1.2)][1] - 0.00103) < 3e-5
          and abs(TB[("drag_scale", 16)][0] - 0.1036) < 3e-4 and abs(TB[("drag_scale", 16)][1] - 0.00529) < 5e-5
          and abs(TB[("tau_ratio", 2.0)][0] - 0.002113) < 1e-5 and abs(TB[("tau_ratio", 2.0)][1] - 0.000070) < 2e-6
          and abs(TB[("D", 0.02)][0] - 0.000774) < 5e-6 and abs(TB[("D", 0.02)][1] - 0.000024) < 2e-6)
rep.check("about half of the oracle's weight lies on past errors (0.45-0.54)", all(0.45 <= v[2] <= 0.54 for v in prev.values()))
rep.check("why the correction must never be differentiated: the 5th-order central difference weights samples by up to 2.5/dt^5 = 2.5e10",
          abs(2.5 / DT**5 - 2.5e10) < 1e3)

# ---------------------------------------------------------------- 5. what a delay costs by itself: paired runs (2026-12-28)
base_new, base_old = simulate(f8), simulate(f8, I=P.I_diag)
pair = {(n, D): rms_int(b, simulate(f8, D=D, I=I)) for n, b, I in (("full", base_new, P.I_full), ("diag", base_old, P.I_diag)) for D in (0.01, 0.02)}
rep.check("paired delay cost on the figure-8 (path with minus path without the delay): 0.34 mm at 10 ms, 0.68 mm at 20 ms, with either inertia",
          all(abs(pair[(n, 0.01)] - 0.34e-3) < 5e-6 and abs(pair[(n, 0.02)] - 0.68e-3) < 5e-6 for n in ("full", "diag")),
          ", ".join(f"{k[0]} {k[1]*1e3:.0f} ms: {v*1e3:.4f}" for k, v in pair.items()))
old = bisect(lambda D: rho(closed_loop_traj(D=D, I=P.I_diag)) - 1, 0.0, 0.04)
rep.check("superseded value (plant analysed with the diagonal inertia): delay cliff 24.6 ms", abs(old - 0.02459) < 5e-5)

# ---------------------------------------------------------------- 7. lift compensation (2026-12-28)
dT, dTd = lift_thrust(f8)
rep.check("missing thrust on the figure-8: never negative, at most 5.8 % of the weight; its analytic rate matches a difference quotient",
          dT.min() >= 0 and abs(dT.max() / (P.m * P.g) - 0.058) < 5e-4 and np.abs(np.gradient(dT, DT) - dTd)[1:-1].max() < 0.005 * np.abs(dTd).max())
lag, f, uc = np.exp(-DT / P.tau_m), 0.0, lift_command(f8)[:, 0]
delivered = [f := lag * f + (1 - lag) * (uc[k] + uc[k + 1]) / 2 for k in range(len(uc) - 1)]
rep.check("the commanded compensation, sent through the motor lag at its mid-period values, delivers dT/4 (to 0.1 % of its peak)",
          np.abs(np.array(delivered) - dT[1:] / 4).max() < 1e-3 * dT.max() / 4)
pred = {}
for c in (False, True):
    acc = force_error(f8, c)
    e = (simulate(f8, acc=acc)[:, :3] - f8[0][:, :3])[si] * 1e3
    pred[c] = (np.sqrt((e**2).sum(1).mean()), np.sqrt((e**2).mean(0)), e[:, 2].mean())
    pert = [simulate(f8, acc=acc, x0=xp, D=D) - simulate(f8, acc=acc, D=D) for D in (0.0, 0.02)]
    same = [np.abs(p - (simulate(f8, x0=xp, D=D) - simulate(f8, D=D))).max() for p, D in zip(pert, (0.0, 0.02))]
    rep.check(f"plan-driven forces {'with' if c else 'without'} compensation leave the response to a perturbation unchanged (0 and 20 ms delay)", max(same) < 1e-13)
print("   predicted figure-8 error [mm], forces and inertia:", {("with" if c else "without"): (round(float(v[0]), 2), np.round(v[1], 2).tolist(), round(float(v[2]), 2)) for c, v in pred.items()})
rep.check("prediction registered before the compensated flights: figure-8 RMS 10.6 -> 2.6 mm, vertical 10.5 -> 0.4 mm, horizontal 1.3 / 2.2 mm",
          abs(pred[False][0] - 10.62) < 0.02 and abs(pred[True][0] - 2.55) < 0.02 and abs(pred[True][1][2] - 0.39) < 0.01
          and np.abs(pred[True][1][:2] - [1.31, 2.15]).max() < 0.02)

# ---------------------------------------------------------------- 8. the exact rigid-body feedforward (2026-12-29)
Xe, Ue = exact_motion(f8)
th, a = Xe[:, 6:9], f8[2][:, :3]
ang = np.linalg.norm(th, axis=1)
b3 = np.column_stack([np.sinc(ang / np.pi) * th[:, 1], -np.sinc(ang / np.pi) * th[:, 0], np.cos(ang)])
T8 = P.m * P.g + Xe[:, 12:].sum(axis=1)
rep.check("exact motion on the figure-8: thrust along body z gives exactly the planned acceleration; largest tilt 19.0 deg (small-angle 19.7)",
          np.abs(T8[:, None] / P.m * b3 - [0, 0, P.g] - a).max() < 1e-12 and abs(np.degrees(ang.max()) - 19.0) < 0.05)
Xc, Uc = planned_parts(f8, "exact_full")
rep.check("the known tilt always points against the planned small-angle tilt (roll and pitch), so the tilt limit gains room",
          (Xc[:, 6:8] * linear_motion(f8)[0][:, 6:8]).max() <= 1e-18, f"largest {np.degrees(np.abs(Xc[:, 6:8]).max()):.2f} deg")
rng8 = np.random.default_rng(8)
dr8 = np.zeros((f8.shape[1], 4)); dr8[200:700] = rng8.normal(size=(500, 4)) * 0.01
worst8 = {}
for nm, mm in (("nominal", {}), ("delay 20 ms", dict(D=0.02)), ("worst combination", dict(drag_scale=4, tau_ratio=1.5, D=0.02))):
    resp = {s: simulate_known(f8, s, dr8, **mm) - simulate_known(f8, s, **mm) for s in SETTINGS}
    base = simulate(f8, dr=dr8, full=True, **mm)[2] - simulate(f8, full=True, **mm)[2]
    worst8[nm] = max(np.abs((r - base) / np.abs(base).max(axis=0)).max() for r in resp.values())
rep.check("all four settings answer a correction identically, without mismatch, at 20 ms and at the worst combination: same loop, "
          "so the delay limit, every loop gain and gamma-bar (entry 10) are those of the setting off", max(worst8.values()) < 1e-9, str({k: f"{v:.0e}" for k, v in worst8.items()}))
CIRC = Circle(0.5, 3.0, 3.0)
FIG8 = Figure8(0.28, 3.0, 1.5)
tilts = lambda tb: (lambda A: max(np.linalg.norm(A[:, :2], axis=1).max() / P.g, np.abs(A[:, :2]).max() / P.g,
                                  np.arctan2(np.linalg.norm(A[:, :2], axis=1), A[:, 2] + P.g).max()))(Circle(0.5, 3.0, tb).flat(np.arange(0, 20, 1e-3))[:, 2, :3])
rep.check("circle fade-in: 3.0 s is the shortest quarter second with planned tilt <= 17 deg in all three measures (2.75 s: 17.8, 3.0 s: 16.3)",
          np.degrees(tilts(2.75)) > 17 >= np.degrees(tilts(3.0)) and abs(np.degrees(tilts(3.0)) - 16.26) < 0.01)
e8 = {}
for nm, pl in (("figure8", FIG8), ("circle", CIRC)):
    at = lambda t, pl=pl: np.moveaxis(pl.flat(t), 1, 0)
    for s in SETTINGS:
        e8[nm, s] = np.sqrt((predict_flight(at, 9.0, s)[150:-100]**2).sum(1).mean()) * 1e3
print("   predicted interior RMS [mm]:", {f"{k[0]} {k[1]}": round(float(v), 3) for k, v in e8.items()})
rep.check("registered predictions: figure-8 10.8 / 2.6 / 0.42 / 0.06 mm, circle 13.9 / 3.5 / 0.23 / 0.02 mm (off, lift, exact_diag, exact_full)",
          np.abs(np.array(list(e8.values())) - [10.758, 2.590, 0.418, 0.060, 13.942, 3.497, 0.233, 0.020]).max() < 1e-3)

tilted = predict_flight(lambda t: np.moveaxis(FIG8.flat(t), 1, 0), 9.0, "exact_full", tilted_push=True)[150:-100] * 1e3
rep.check("after the flights: with a thrust error pushing along the tilted body axis the remainder is 0.0125 / 0.0358 / 0.0594 mm "
          "(plant E: 0.0130 / 0.0363 / 0.0606); the registered calculation had it vertical only",
          np.abs(np.sqrt((tilted**2).mean(0)) - [0.0125, 0.0358, 0.0594]).max() < 1e-4)

raise SystemExit(rep.finish())
