"""Entry 07: perturbation models, severities, and the admissible mismatch set (Assumption 2).
Every number quoted in 07_perturbation_models.md is computed here. Implementation (b) throughout."""
import itertools
import numpy as np
import params as P
from quad_sym import Report
from linmodel import continuous, zoh, f_hover
from mpc06 import DT, N, closed_loop, spectral_radius, cliff
from plant07 import Plant, run_closed_loop, H, D_HOVER, DZ_OVER_DXY

rep = Report("check_07_perturbations")
D = P.derived()
t_att, tau = D["t_att [s]"], P.tau_m


# ---------------------------------------------------------------- linear perturbed plants
def lin_plant(mass_ratio=1.0, drag_scale=0.0, tau_ratio=1.0):
    """Hover linearisation of the perturbed plant about ITS OWN trim (thrust m'g): the input gain becomes
    1/m', the tilt coupling stays g, drag adds -d/m' on the velocities, the lag uses the true tau."""
    A, B = continuous(tau=tau * tau_ratio, I=P.I_full)
    mp = P.m * mass_ratio
    A[5, 12:16] = 1 / mp
    d = drag_scale * D_HOVER
    A[3, 3] = A[4, 4] = -d / mp
    A[5, 5] = -d * DZ_OVER_DXY / mp
    return zoh(A, B, DT)


def rho(mass_ratio=1.0, drag_scale=0.0, tau_ratio=1.0, D=0.0):
    if mass_ratio == 1.0 and drag_scale == 0.0:
        return spectral_radius(closed_loop(tau_true=tau * tau_ratio, D=D)[0])
    return spectral_radius(closed_loop(D=D, extra=lin_plant(mass_ratio, drag_scale, tau_ratio))[0])


def gains(n=2000, **kw):
    """Frequency-sweep estimates of the peak gains from the position reference to (position, tilt)."""
    Acl, Bcl = closed_loop(tau_true=tau * kw.get("tau_ratio", 1.0), D=kw.get("D", 0.0))
    ws = np.linspace(1e-3, np.pi / DT, n)
    gp = gt = 0.0
    for w in ws:
        Hm = np.linalg.solve(np.exp(1j * w * DT) * np.eye(Acl.shape[0]) - Acl, Bcl)
        gp = max(gp, np.linalg.svd(Hm[[0, 1, 2]][:, :3], compute_uv=False)[0])
        gt = max(gt, np.linalg.svd(Hm[[6, 7]][:, :3], compute_uv=False)[0])
    return gp, gt


# ---------------------------------------------------------------- 1. motor-lag form
small = {}
for form in ("thrust", "speed"):
    pl = Plant(lag_form=form); pl.reset()
    f1 = 1.01 * f_hover
    traj = []
    for _ in range(300):
        pl.lag_step(np.full(4, f1)); traj.append(pl.f[0])
    small[form] = np.array(traj)
rel = np.abs(small["speed"] - small["thrust"]).max() / (0.01 * f_hover)
rep.check("small signal: for a 1 % thrust step the speed-form and thrust-form responses agree to within 0.3 % of the step",
          rel < 0.003, f"max difference {rel*100:.3f} % of the step")
times = {}
for f1, name in ((P.f_max, "up"), (P.f_min, "down")):
    for form in ("thrust", "speed"):
        pl = Plant(lag_form=form); pl.reset(); t = 0
        target = f_hover + 0.632 * (f1 - f_hover)
        while (pl.f[0] - target) * np.sign(f1 - f_hover) < 0:
            pl.lag_step(np.full(4, f1)); t += H
        times[(name, form)] = t
print("   63 % step times [ms]:", {k: round(v * 1e3, 1) for k, v in times.items()})
rep.check("large steps: thrust form 65 ms both ways; speed form 70 ms up to the ceiling, 50 ms down to the floor",
          abs(times[("up", "thrust")] - 0.065) < 0.0015 and abs(times[("down", "thrust")] - 0.065) < 0.0015
          and abs(times[("up", "speed")] - 0.070) < 0.0015 and abs(times[("down", "speed")] - 0.050) < 0.0015)

# ---------------------------------------------------------------- 2. severities, normalised
tw = lambda mr: 4 * P.f_max / (P.m * mr * P.g)
rep.check("hover is feasible inside the box only for mass ratios in [0.18, 1.69] (f_min <= m'g/4 <= f_max)",
          abs(4 * P.f_min / (P.m * P.g) - 0.180) < 0.001 and abs(4 * P.f_max / (P.m * P.g) - 1.687) < 0.001)
rep.check("mass +30 %: effective TWR 1.30; ceiling headroom at hover 0.0275 N = 56 % of nominal",
          abs(tw(1.3) - 1.30) < 0.005 and abs((P.f_max - 1.3 * f_hover) - 0.0275) < 2e-4
          and abs((P.f_max - 1.3 * f_hover) / (P.f_max - f_hover) - 0.56) < 0.01)
rep.check("drag: m/d = 4.1 s = 96 t_att (very slow); trim tilt 0.025 rad per m/s per unit drag scale",
          abs(P.m / D_HOVER - 4.07) < 0.02 and abs(P.m / D_HOVER / t_att - 96) < 1.5 and abs(D_HOVER / (P.m * P.g) - 0.025) < 0.001)
rep.check("tau-ratio grid in t_att and horizon units: 4 tau_m = 0.259 s = 6.1 t_att = 1.29 T_horizon",
          abs(4 * tau - 0.259) < 0.001 and abs(4 * tau / t_att - 6.11) < 0.02 and abs(4 * tau / (N * DT) - 1.29) < 0.01)

# normalisation table quoted in the entry
twr_tab = {mr: round(tw(mr), 2) for mr in (0.8, 0.9, 1.1, 1.2, 1.3)}
head_tab = {mr: round((P.f_max - mr * f_hover) / (P.f_max - f_hover), 2) for mr in (0.8, 0.9, 1.1, 1.2, 1.3)}
print("   effective TWR:", twr_tab, " ceiling headroom / nominal:", head_tab)
rep.check("mass grid -> effective TWR 2.11, 1.87, 1.53, 1.41, 1.30 and ceiling headroom 1.29, 1.15, 0.85, 0.71, 0.56 of nominal",
          list(twr_tab.values()) == [2.11, 1.87, 1.53, 1.41, 1.30] and list(head_tab.values()) == [1.29, 1.15, 0.85, 0.71, 0.56])
lag_tab = {s: (round(s * tau * 1e3), round(s * tau / t_att, 2), round(s * tau / (N * DT), 2)) for s in (0.15, 0.3, 0.5, 1.0, 1.5, 2.0, 3.0, 4.0)}
print("   lag grid (ms, /t_att, /T_horizon):", lag_tab)
rep.check("lag grid: 0.15x = 10 ms = 0.23 t_att; 1x = 65 ms = 1.53 t_att = 0.32 T_h; 4x = 259 ms = 6.11 t_att = 1.29 T_h",
          lag_tab[0.15] == (10, 0.23, 0.05) and lag_tab[1.0] == (65, 1.53, 0.32) and lag_tab[4.0] == (259, 6.11, 1.29))
cliff_b = 0.02305          # implementation (b), full inertia (entry 06, section 12); 0.02462 before 2026-12-28
del_tab = {k: round(k * DT / cliff_b, 2) for k in (0.5, 1, 1.5, 2, 3, 4, 6, 8)}
print("   delay grid as a fraction of the 23.05 ms cliff:", del_tab)
rep.check("delay grid as a fraction of its cliff: 2 dt = 0.87, 3 dt = 1.30, 8 dt = 3.47",
          del_tab[2] == 0.87 and del_tab[3] == 1.30 and del_tab[8] == 3.47)

# ---------------------------------------------------------------- 3. Assumption 2 over the single-mismatch grids (linear, impl b)
GRID = dict(
    mass_ratio=[0.8, 0.9, 1.1, 1.2, 1.3],
    drag_scale=[1, 2, 4, 8, 16],
    tau_ratio=[0.15, 0.3, 0.5, 0.7, 1.3, 1.5, 2.0, 3.0, 4.0],
    D=[k * DT for k in (0.5, 1, 1.5, 2, 3, 4, 6, 8)],
)
stab = {k: {v: rho(**{k: v}) < 1 for v in vals} for k, vals in GRID.items()}
for k, s in stab.items():
    print(f"   {k:11s} stable: {[v for v, ok in s.items() if ok]}   unstable: {[v for v, ok in s.items() if not ok]}")
rep.check("mass -20 ... +30 %: all stable", all(stab["mass_ratio"].values()))
rep.check("drag x1 ... x16: all stable", all(stab["drag_scale"].values()))
rep.check("lag: stable for 0.3 ... 2.0 tau_m; unstable at 0.15, 3 and 4 tau_m (cliffs 0.213 and 2.80)",
          [v for v, ok in stab["tau_ratio"].items() if not ok] == [0.15, 3.0, 4.0])
rep.check("delay: stable up to 2 dt; unstable from 3 dt (cliff 2.30 dt)",
          [v for v, ok in stab["D"].items() if not ok] == [k * DT for k in (3, 4, 6, 8)])

# gains from the position reference as a cliff is approached (input to entry 10)
g = {k: gains(D=k) for k in (0.0, 0.010, 0.020, 0.022)}
g_lag = {s: gains(tau_ratio=s) for s in (1.5, 2.0, 2.7)}
print("   peak gains r->(p, tilt):", {f"D={k*1e3:.0f}ms": tuple(round(x, 2) for x in v) for k, v in g.items()},
      {f"tau x{s}": tuple(round(x, 2) for x in v) for s, v in g_lag.items()})
rep.check("reference-to-position peak gain stays 1.00 up to 22 ms of delay (no position peaking)",
          all(abs(v[0] - 1.0) < 1e-3 for v in g.values()))
rep.check("reference-to-tilt peak gain [rad/m] grows toward the delay cliff: 1.78 (0) -> 1.77 (10 ms) -> 5.8 (20 ms) -> 17.8 (22 ms)",
          abs(g[0.0][1] - 1.776) < 0.01 and abs(g[0.010][1] - 1.769) < 0.01 and abs(g[0.020][1] - 5.77) < 0.05
          and abs(g[0.022][1] - 17.8) < 0.3)
rep.check("... and toward the lag cliff: 1.93 (x1.5) -> 3.40 (x2) -> 32.9 (x2.7)",
          abs(g_lag[1.5][1] - 1.935) < 0.01 and abs(g_lag[2.0][1] - 3.401) < 0.02 and abs(g_lag[2.7][1] - 32.9) < 0.5)

# ---------------------------------------------------------------- 4. combinations
combos = list(itertools.product([1.0, 1.2], [1, 4], [0.5, 1.0, 1.5], [0, 1, 2]))
res = {c: rho(mass_ratio=c[0], drag_scale=c[1], tau_ratio=c[2], D=c[3] * DT) for c in combos}
unst = sorted(c for c, v in res.items() if v >= 1)
print(f"   combinations (mass, drag, tau, delay/dt): {len(combos)} points, unstable: {unst}")
rep.check("36 combinations: mass {1, 1.2} x drag {1, 4} x lag {0.5, 1, 1.5} x delay {0, 1, 2} dt", len(combos) == 36)
rep.check("combinations: unstable exactly where a FASTER-than-modelled motor (x0.5) meets 2 dt of delay (4 of 36)",
          len(unst) == 4 and all(c[2] == 0.5 and c[3] == 2 for c in unst))
cl = {s: cliff("D", 0.0, 0.03 if s != 0.5 else 0.04, tau_true=s * tau) for s in (0.5, 1.5, 2.0)}
rep.check("combined delay cliffs: 13.5 ms with a x0.5 lag, 22.2 ms with x1.5, 15.9 ms with x2 (23.05 ms with none)",
          abs(cl[0.5] - 0.01352) < 1e-4 and abs(cl[1.5] - 0.02217) < 1e-4 and abs(cl[2.0] - 0.01587) < 1e-4,
          ", ".join(f"x{s}: {v*1e3:.2f} ms" for s, v in cl.items()))
rep.check("a +-50 % lag error narrows the delay margin by up to 41 % (x0.5: 13.5 / 23.05)", abs(1 - cl[0.5] / 0.02305 - 0.413) < 0.01)

# ---------------------------------------------------------------- 4b. mechanism: why a faster motor shortens the delay cliff more
from mpc06 import channel_margins, loop_at_plant_input
from inertia_old_new import locus_margin
mech = {}
for s in (0.5, 1.0, 1.5):
    m_ = channel_margins(20000, tau_true=s * tau)["roll"]
    mech[s] = dict(wc=m_["wc"], pm=m_["pm"], gm=m_["gm"], dm=np.radians(m_["pm"]) / m_["wc"],
                   L100=abs(loop_at_plant_input(100.0, tau_true=s * tau)[1, 1]))
print("   roll loop per lag ratio:", {s: {k: round(v, 3) for k, v in d.items()} for s, d in mech.items()})
rep.check("x0.5 (faster motor): crossover rises 25.3 -> 43.1 rad/s, GM falls 2.65 -> 1.64, PM about unchanged (35.5 -> 38.7 deg)",
          abs(mech[0.5]["wc"] - 43.0) < 0.3 and abs(mech[1.0]["wc"] - 25.2) < 0.2 and abs(mech[0.5]["gm"] - 1.64) < 0.02
          and abs(mech[0.5]["pm"] - 38.7) < 0.1 and abs(mech[1.0]["pm"] - 35.6) < 0.3)
rep.check("x1.5 (slower motor): crossover falls to 19.1 rad/s, GM rises to 3.64, PM falls to 24.9 deg",
          abs(mech[1.5]["wc"] - 19.1) < 0.2 and abs(mech[1.5]["gm"] - 3.64) < 0.03 and abs(mech[1.5]["pm"] - 24.9) < 0.3)
loc = {s: locus_margin(P.I_full, tau_true=s * tau) for s in mech}
print("   largest eigenvalue of the coupled loop, (w_c, PM):", {s: tuple(round(float(x), 2) for x in v) for s, v in loc.items()})
rep.check("PM/w_c of the coupled loop reproduces the combined cliffs: 13.5 (x0.5), 23.05 (x1), 22.2 ms (x1.5); the roll loop alone gives 15.6, 24.5, 22.7",
          all(abs(np.radians(loc[s][1]) / loc[s][0] - v) < 1e-4 for s, v in ((0.5, cl[0.5]), (1.0, cliff_b), (1.5, cl[1.5])))
          and abs(mech[0.5]["dm"] - 0.0156) < 1e-4 and abs(mech[1.0]["dm"] - 0.0245) < 1e-4 and abs(mech[1.5]["dm"] - 0.0227) < 1e-4)
ratio_obs = mech[0.5]["L100"] / mech[1.0]["L100"]
ratio_lag = abs(1 + 1j * 100 * tau) / abs(1 + 1j * 100 * 0.5 * tau)
rep.check("high-frequency loop gain at 100 rad/s rises 1.93x for x0.5, matching the plant-lag attenuation ratio |1+jwtau|/|1+jw tau/2| = 1.94",
          abs(ratio_obs - 1.93) < 0.02 and abs(ratio_obs - ratio_lag) < 0.02, f"{ratio_obs:.3f} vs {ratio_lag:.3f}")
cm = {s: cliff("D", 0.0, 0.04, tau_true=s * tau, thrust="measured") for s in (0.5, 1.0, 1.5)}
rep.check("counterfactual with MEASURED thrust: cliffs 7.2 (x0.5), 14.2 (x1), 14.5 ms (x1.5): same asymmetry, so the estimate is not the cause",
          abs(cm[0.5] - 0.00719) < 1e-4 and abs(cm[1.0] - 0.01419) < 1e-4 and abs(cm[1.5] - 0.01454) < 1e-4
          and cm[0.5] < cm[1.5])
rep.check("the on-board thrust estimate WIDENS the nominal delay cliff (23.05 vs 14.2 ms with measured thrust)",
          cliff_b - cm[1.0] > 0.008)

# ---------------------------------------------------------------- 5. nonlinear spot checks (impl b, constrained QP)
exact = True
for n in (0, 1, 2, 10, 20, 30):
    pl = Plant(D=n * H); pl.reset()
    seen = [pl.delayed(np.full(4, 1.0 + i))[0] for i in range(60)]          # command i enters at plant step i
    exact &= seen == [f_hover] * n + [1.0 + i for i in range(60 - n)]
rep.check("the injected delay is exactly D: a command that enters at a plant step acts exactly D/h steps later (0, 1, 2, 10, 20, 30 ms)", exact)
r = np.array([0.5, 0.0, 1.2, 0.0])


def nl(**kw):
    X, U, flags = run_closed_loop(Plant(**kw), r, steps=300)
    return X, set(flags)


def tail(X, n=100):
    return np.abs(X[-n:, 0:3] - r[0:3]).max()


X, fl = nl()
rep.check("nonlinear, no mismatch: converges (residual settling at 3 s: last-second error 0.2 mm)", tail(X) < 5e-4 and fl == {1}, f"{tail(X)*1e3:.2f} mm")
X, fl = nl(mass_ratio=1.2)
rep.check("nonlinear, mass +20 %: altitude settles 106 mm low, as the linear prediction (2 x 53 mm)",
          abs((r[2] - X[-1, 2]) - 0.106) < 0.002 and np.abs(X[-1, 0:2] - r[0:2]).max() < 1e-3)
X, fl = nl(drag_scale=4)
rep.check("nonlinear, drag x4: set-point reached (no steady effect), last-second error < 5 mm", tail(X) < 5e-3)
for form in ("thrust", "speed"):
    for s in (0.5, 1.5):
        X, fl = nl(tau_ratio=s, lag_form=form)
        rep.check(f"nonlinear, lag x{s} ({form} form): converges", tail(X) < 1e-3)
X, fl = nl(D=0.020)
rep.check("nonlinear, delay 20 ms (inside the set, near the cliff): converges, with tilt overshoot past the soft limit",
          tail(X) < 1e-3)
X, fl = nl(D=0.030)
rep.check("nonlinear, delay 30 ms (beyond the 23.05 ms cliff): diverges", tail(X) > 1.0)
X, fl = nl(tau_ratio=3.0)
rep.check("nonlinear, lag x3 (beyond the 2.80 cliff): does not settle within 3 s", tail(X) > 0.01)

# ---------------------------------------------------------------- 6. centre-of-mass offset (section 11), test-only faults (section 12)
from linmodel import MIX
from ref08 import Fx
from mpc06 import Ad, Bd
W = MIX @ Fx                                             # wrench of the MPC per unit of predicted state
k = {n: abs(W[r, c]) for n, r, c in (("x", 2, 0), ("v", 2, 3), ("th", 2, 7), ("w", 2, 10), ("z", 0, 2), ("vz", 0, 5))}
k_tau, k_T = -(W[2, 12:16] @ np.linalg.inv(MIX))[2], -(W[0, 12:16] @ np.linalg.inv(MIX))[0]
Iyy, w0 = P.I_diag[1, 1], P.m * P.g
terms = [1, k_tau, k["w"] * DT / Iyy, k["th"] * DT**2 / 2 / Iyy, k["v"] * P.g * DT**3 / 6 / Iyy, k["x"] * P.g * DT**4 / 24 / Iyy]
e_x = w0 * 1e-3 * sum(terms) / k["x"]
print("   offset, bracket terms:", np.round(terms, 4), f"e_x = {1e3 * e_x:.2f} mm per mm")
rep.check("offset gains: k_x 0.02419, k_v 0.01143, k_theta 0.02177, k_omega 0.002044, k_tau 3.097",
          np.allclose([k["x"], k["v"], k["th"], k["w"], k_tau], [0.02419, 0.01143, 0.02177, 0.002044, 3.097], rtol=5e-4))
rep.check("offset, by hand: 63.4 mm of steady error per mm along x (bracket 5.391)", abs(e_x - 0.0634) < 5e-5 and abs(sum(terms) - 5.391) < 1e-3)


def steady(twist, Fx=Fx):
    """Position error at which the full linear law Fx holds the wrench that cancels a twist [N m] at hover."""
    u = np.linalg.solve(MIX, np.r_[0.0, -np.array(twist), 0.0])
    return np.linalg.lstsq(Fx @ Ad[:, :3], u - Fx @ (Ad[:, 12:16] @ u + Bd @ u), rcond=None)[0]


ex, ey = steady([0, w0 * 1e-3]), steady([-w0 * 1e-3, 0])
rep.check("... and from the whole gain matrix: 63.4 mm forward per mm forward, 63.6 mm left per mm left, no height error",
          np.allclose(1e3 * ex, [63.4, 0, 0], atol=0.05) and np.allclose(1e3 * ey, [0, 63.57, 0], atol=0.05))
rep.check("twist: 0.284 mN m per mm, 4.5 % of the largest pitch torque at hover, +-2.19 mN per rotor",
          abs(w0 - 0.2845) < 1e-4 and abs(w0 * 1e-3 / (4 * abs(MIX[2, 0]) * (P.f_max - f_hover)) - 0.045) < 5e-4
          and abs(w0 * 1e-3 / (4 * abs(MIX[2, 0])) - 2.19e-3) < 5e-6)
pl = Plant(offset=(0.003, 0.0))
drop = 1 - np.diag(pl.I) / np.diag(P.I_full)
rep.check("inertia about the centre of mass at 3 mm: pitch 1.6 %, yaw 0.9 % smaller, roll unchanged", np.allclose(drop, [0, 0.0157, 0.0089], atol=1e-4))
dm = lambda I: 1e3 * np.radians(locus_margin(I)[1]) / locus_margin(I)[0]
flip = 2 * P.I_full - pl.I
rep.check("that inertia alone moves the delay limit from 23.0 to 22.7 ms at 3 mm; with the opposite sign 23.3 ms",
          abs(dm(pl.I) - 22.73) < 0.06 and abs(dm(flip) - 23.27) < 0.06, f"{dm(pl.I):.2f}, {dm(flip):.2f}")
# run_closed_loop flies the set-point MPC of entry 06, whose position gain is 1 % softer than that of the frozen trajectory MPC
# (entry 08): its steady target is free to move a little. The formula is therefore tested with that controller's own gain.
from mpc06 import CondensedQP, solve_daqp
qp6, still = CondensedQP(), np.array([0, 0, 1.0, 0])
first = lambda dx: solve_daqp(qp6, np.r_[still[:3], np.zeros(13)] + dx, np.zeros(4), still)[0][:4]
K6 = np.column_stack([(first(d) - first(-d)) / 2e-5 for d in 1e-5 * np.eye(16)])
want = 1e3 * steady([0, w0 * 1e-3], K6) - 0.5e3 * steady([-w0 * 1e-3, 0], K6)
X, U, fl = run_closed_loop(Plant(offset=(0.001, -0.0005)), still, steps=400)
got = 1e3 * (X[-1, :3] - still[:3])
rep.check("nonlinear, offset (1, -0.5) mm at hover, entry 06 controller (gain 1 % softer): settles level at (64.0, -32.1, 0) mm, as the formula says",
          np.allclose(got, want, atol=0.02) and np.allclose(got, [64.01, -32.09, 0], atol=0.01) and np.abs(X[-1, 7:9]).max() < 1e-5 and set(fl) == {1},
          f"flown {np.round(got, 2)}, formula {np.round(want, 2)} mm")
X, U, fl = run_closed_loop(Plant(offset=(0.0, 0.0)), np.array([0, 0, 1.0, 0]), steps=20)
rep.check("zero offset: the plant stays exactly at hover", np.array_equal(X[-1, :3], [0, 0, 1.0]))
lean = (k["th"] + k["v"] * P.g * DT + k["x"] * P.g * DT**2 / 2) / k["x"]
rep.check("steady wind, by hand: 9.46 mm per 1 % of the weight", abs(lean * 0.01 - 9.46e-3) < 2e-5, f"{1e3 * lean * 0.01:.3f} mm")
rep.check("vertical gains: k_z 0.9322, k_vz 0.3482, k_T 0.5998", np.allclose([k["z"], k["vz"], k_T], [0.9322, 0.3482, 0.5998], rtol=5e-4))
low = {eta: w0 * (1 / eta - 1) * (1 + k_T + k["vz"] * DT / P.m + k["z"] * DT**2 / 2 / P.m) / k["z"] for eta in (0.9, 0.8)}
rep.check("weak battery, by hand: 58.4 mm low at 90 %, 131.3 mm at 80 %", abs(low[0.9] - 0.0584) < 1e-4 and abs(low[0.8] - 0.1313) < 1e-4)
short = f_hover * (1 / 0.95 - 1)
rep.check("one rotor at 95 %: 3.7 mN short, the twist of a 0.43 mm offset on each axis",
          abs(short - 3.74e-3) < 1e-5 and abs(short * abs(MIX[2, 0]) / w0 - 0.43e-3) < 5e-6)
rep.check("wrong inertia: the delay limit is 12.8 ms at x0.7 and 30.6 ms at x1.3",
          abs(dm(0.7 * P.I_full) - 12.80) < 0.06 and abs(dm(1.3 * P.I_full) - 30.58) < 0.06, f"{dm(0.7 * P.I_full):.2f}, {dm(1.3 * P.I_full):.2f}")

raise SystemExit(rep.finish())
