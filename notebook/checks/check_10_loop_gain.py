"""Entry 10: the loop-gain bound. Every number quoted in 10_loop_gain.md is computed here.
(Runtime: a few minutes; the exact stability boundaries of the averaging estimator need large eigenvalue solves.)"""
import itertools
import numpy as np
import params as P
from quad_sym import Report
from linmodel import NX, NU
from mpc06 import DT, DEV, HEADROOM
from ref08 import oracle
from loop10 import lti, hinf_sweep, hinf_certified, freq_resp, first_crossing, S_DELTA, DEV_RIGID

rep = Report("check_10_loop_gain")
rng = np.random.default_rng(10)
EPS = 0.1

# ---------------------------------------------------------------- 1. certified H-infinity norm
A, B, C = lti()
gs, wpk = hinf_sweep(A, B, C)
gc = hinf_certified(A, B, C)
rep.check("certified H-inf (Hamiltonian bisection) agrees with the frequency-sweep lower bound: sweep <= certified <= sweep (1 + 1e-5)",
          gs <= gc * (1 + 1e-9) and gc <= gs * (1 + 1e-5), f"{gs:.6f} vs {gc:.6f}")
At, Bt, Ct = lti(read="tilt")
gt = hinf_certified(At, Bt, Ct)
rep.check("gain without mismatch from a scaled correction to the read signal = 1.069; to tilt alone 0.513 = 1.80 rad/m (entry 07: 1.78)",
          abs(gc - 1.069) < 1e-3 and abs(gt - 0.513) < 1e-3 and abs(gt * DEV_RIGID[6] / S_DELTA[0] - 1.796) < 0.01)
# window stacking: ||[G; z^-1 G; ...; z^-L G]|| = sqrt(L+1) ||G||  (delays do not change magnitudes)
n = A.shape[0]
L = 2
Aa = np.zeros((n + 2 * 16, n + 2 * 16)); Aa[:n, :n] = A
Aa[n:n + 16, :n] = C; Aa[n + 16:, n:n + 16] = np.eye(16)
Ba = np.r_[B, np.zeros((32, 4))]
Ca = np.zeros((48, n + 32)); Ca[:16, :n] = C; Ca[16:32, n:n + 16] = np.eye(16); Ca[32:, n + 16:] = np.eye(16)
gw = hinf_certified(Aa, Ba, Ca)
rep.check("a window of L+1 samples multiplies the gain by exactly sqrt(L+1) (L = 2: sqrt 3)", abs(gw / gc - np.sqrt(3)) < 1e-4, f"{gw/gc:.6f}")

# ---------------------------------------------------------------- 2. gain over the admissible set
singles = ([dict(mass_ratio=s) for s in (0.8, 0.9, 1.1, 1.2, 1.3)] + [dict(drag_scale=s) for s in (1, 2, 4, 8, 16)]
           + [dict(tau_ratio=s) for s in (0.3, 0.5, 0.7, 1.3, 1.5, 2.0)] + [dict(D=k * DT) for k in (0.5, 1, 1.5, 2)])
gam = {}
for mm in singles:
    gam[tuple(mm.items())[0]] = hinf_certified(*lti(**mm))
combos = [c for c in itertools.product([1.0, 1.2], [1, 4], [0.5, 1.0, 1.5], [0, 1, 2]) if not (c[2] == 0.5 and c[3] == 2)]
cg = {c: hinf_certified(*lti(mass_ratio=c[0], drag_scale=c[1], tau_ratio=c[2], D=c[3] * DT)) for c in combos}
worst = max(cg, key=cg.get)
print("   certified gains:", {f"{k[0]}={k[1]}": round(float(v), 3) for k, v in gam.items()})
print(f"   worst of 32 combinations: (mass, drag, lag, delay/dt) = {worst}: {cg[worst]:.3f}")
rep.check("mass and drag change the gain little (1.07-1.10); lag error and delay raise it toward their cliffs "
          "(lag x0.3: 6.54, x2: 2.79; delay 20 ms: 9.43)",
          all(1.069 <= gam[("mass_ratio", s)] <= 1.10 for s in (0.8, 0.9, 1.1, 1.2, 1.3))
          and all(1.069 <= gam[("drag_scale", s)] <= 1.08 for s in (1, 2, 4, 8, 16))
          and abs(gam[("tau_ratio", 0.3)] - 6.536) < 0.01 and abs(gam[("tau_ratio", 2.0)] - 2.785) < 0.01
          and abs(gam[("D", 0.02)] - 9.435) < 0.01)
rep.check("sup over the admissible set: 16.58, at drag x4 + lag x1.5 + 2 dt of delay", worst == (1.0, 4, 1.5, 2) and abs(cg[worst] - 16.58) < 0.01)
GBAR = cg[worst]
g_old = {n: hinf_certified(*lti(I=P.I_diag, **mm)) for n, mm in (("nominal", {}), ("delay", dict(D=0.02)), ("worst", dict(drag_scale=4, tau_ratio=1.5, D=0.02)))}
rep.check("superseded values (plant analysed with the diagonal inertia): 1.000 nominal, 6.28 at 20 ms, 13.41 at the worst combination",
          abs(g_old["nominal"] - 1) < 1e-3 and abs(g_old["delay"] - 6.284) < 0.01 and abs(g_old["worst"] - 13.41) < 0.01)

# ---------------------------------------------------------------- 3. validity and conservatism of the small-gain bound
cons = {}
for name, mm in (("nominal", dict()), ("delay 20 ms", dict(D=0.02)), ("worst", dict(drag_scale=4, tau_ratio=1.5, D=0.02))):
    A, B, C = lti(**mm)
    g = hinf_certified(A, B, C)
    _, wp = hinf_sweep(A, B, C)
    U_, s_, Vh = np.linalg.svd(freq_resp(A, B, C, wp))
    if name == "nominal":
        # Two candidates: a slow correction along each input in turn (the gain there is 1), and the peak of the gain.
        # With the diagonal inertia the gain was 1 at every frequency and direction, so there was no peak to use.
        sig = np.array([np.linalg.svd(freq_resp(A, B, C, w), compute_uv=False) for w in np.linspace(1e-4, np.pi / DT, 400)])
        G0 = np.real(freq_resp(A, B, C, 1e-4))
        pairs = [(G0[:, j], np.eye(4)[j]) for j in range(4)]
        sig_old = np.array([np.linalg.svd(freq_resp(*lti(I=P.I_diag), w), compute_uv=False) for w in np.linspace(1e-4, np.pi / DT, 400)])
    else:
        pairs = []
    if True:
        pairs += [(np.real(np.exp(1j * ph) * U_[:, 0]), np.real(np.exp(1j * ph) * Vh[0].conj())) for ph in np.linspace(0, np.pi, 24)]
    a_pair = []
    for u, v in pairs:
        if min(np.linalg.norm(u), np.linalg.norm(v)) < 1e-9:
            continue
        K = np.outer(v, u) / (np.linalg.norm(u) * np.linalg.norm(v))
        a_pair.append(min(first_crossing(lambda al: A + al * B @ (sg * K) @ C, hi=200) for sg in (1, -1)))
    a_rank1 = min(a_pair)
    if name == "nominal":
        a_nominal, a_peak = np.array(a_pair[:4]), min(a_pair[4:]) * g
    Kt = np.zeros((4, 16)); Kt[0, 7] = 1; Kt[1, 6] = -1; Kt /= np.linalg.norm(Kt, 2)
    a_tilt = min(first_crossing(lambda al: A + al * B @ (s * Kt) @ C, hi=200) for s in (1, -1))
    a_rand = []
    for _ in range(30):
        K = rng.normal(size=(4, 16)); K /= np.linalg.norm(K, 2)
        a_rand.append(first_crossing(lambda al: A + al * B @ K @ C, hi=200))
    cons[name] = (g, a_rank1, a_tilt, min(a_rand), np.median(a_rand))
    print(f"   {name:12s} 1/gamma {1/g:.3f}; exact boundary: worst rank-one {a_rank1:.3f}, tilt {a_tilt:.3f}, random min {min(a_rand):.3f} median {np.median(a_rand):.3f}")
rep.check("small-gain is valid: every exact stability boundary for unit-norm linear corrections lies at or above 1/gamma",
          all(min(v[1:4]) >= (1 / v[0]) * (1 - 1e-4) for v in cons.values()))
rep.check("no mismatch: the scaled gain is NOT 1 in every direction any more: its singular values lie between 0.932 and 1.069 over frequency",
          abs(sig.min() - 0.932) < 1e-3 and abs(sig.max() - 1.069) < 1e-3 and np.abs(sig_old - 1).max() < 1e-9,
          f"{sig.min():.4f} to {sig.max():.4f}; with the diagonal inertia 1 to {np.abs(sig_old - 1).max():.0e}")
rep.check("no mismatch: the exact boundary is 1.000 for a slow correction along each input (x, y, z, yaw); the bound 1/gamma = 0.935 is 7 % below it, 12 % at the peak",
          np.abs(a_nominal - 1).max() < 1e-3 and abs(1 / cons["nominal"][0] - 0.935) < 1e-3 and abs(a_peak - 1.12) < 0.01,
          ", ".join(f"{a:.5f}" for a in a_nominal) + f"; peak {a_peak:.3f}")
rep.check("and not loose for the worst direction elsewhere: worst rank-one boundary / (1/gamma) = 2.9 (delay 20 ms), 2.2 (worst set point)",
          abs(cons["delay 20 ms"][1] * cons["delay 20 ms"][0] - 2.89) < 0.05
          and abs(cons["worst"][1] * cons["worst"][0] - 2.18) < 0.05)

# ---------------------------------------------------------------- 4. certified Lipschitz constant of a network
def mlp(sizes):
    return [rng.normal(size=(o, i)) / np.sqrt(i) for i, o in zip(sizes[:-1], sizes[1:])]


def jac(Ws, x):
    J = np.eye(len(x)); h = x
    for i, W in enumerate(Ws):
        pre = W @ h
        if i < len(Ws) - 1:
            J = ((1 - np.tanh(pre) ** 2)[:, None] * W) @ J
            h = np.tanh(pre)
        else:
            J = W @ J
    return J


ratios, norm_ok = [], True
for _ in range(3):
    Ws = mlp([176, 64, 64, 4])
    cert = np.prod([np.linalg.norm(W, 2) for W in Ws])
    emp = max(np.linalg.norm(jac(Ws, rng.normal(size=176) * s), 2) for s in (0.1, 1, 3) for _ in range(200))
    ratios.append(cert / emp)
    Wn = [W / np.linalg.norm(W, 2) * 0.5 ** (1 / 3) for W in Ws]
    norm_ok &= abs(np.prod([np.linalg.norm(W, 2) for W in Wn]) - 0.5) < 1e-12
print("   product-of-spectral-norms bound / sampled lower bound, three random 176-64-64-4 tanh networks:", [round(float(r), 2) for r in ratios])
rep.check("certified bound (product of layer spectral norms, 1-Lipschitz tanh) is >= every sampled Jacobian norm, 2.5-3.1x above the largest",
          all(2.4 <= r <= 3.2 for r in ratios))
rep.check("spectral normalisation sets the certified constant exactly (layers scaled to 0.5^(1/3): bound = 0.5)", norm_ok)
# ensemble mean and saturation
Ws1, Ws2 = mlp([8, 16, 4]), mlp([8, 16, 4])
L1 = np.prod([np.linalg.norm(W, 2) for W in Ws1]); L2 = np.prod([np.linalg.norm(W, 2) for W in Ws2])
f = lambda W, x: W[1] @ np.tanh(W[0] @ x)
sat = lambda v, R=1.0: v if np.linalg.norm(v) <= R else v * R / np.linalg.norm(v)
ok = True
for _ in range(2000):
    a, b = rng.normal(size=8) * 3, rng.normal(size=8) * 3
    m = lambda x: sat(0.5 * (f(Ws1, x) + f(Ws2, x)))
    ok &= np.linalg.norm(m(a) - m(b)) <= 0.5 * (L1 + L2) * np.linalg.norm(a - b) + 1e-12
rep.check("ensemble mean followed by saturation onto a ball: Lipschitz <= mean of the members' constants (2000 random pairs)", ok)

# ---------------------------------------------------------------- 5. is the bound vacuous?  A realistic estimator
hold = np.zeros((6, 700, 4))
_, y0, *_ = oracle(hold, mass_ratio=1.2)
kappa = -y0[250:400, 2].mean() / abs(P.g * (1 / 1.2 - 1))
rep.check("kappa (steady altitude correction per unit vertical acceleration bias) = 0.0643 m per m/s^2", abs(kappa - 0.0643) < 2e-4)


def estimator_system(Lw, **mm):
    A, B, C = lti(**mm)
    n = A.shape[0]
    na = n + 5 * Lw
    Aa = np.zeros((na, na)); Aa[:n, :n] = A
    Ba = np.zeros((na, 1)); Ba[:n, 0] = B[:, 2]
    Aa[n, 5] = 1.0
    for i in range(1, Lw):
        Aa[n + i, n + i - 1] = 1.0
    base = n + Lw
    Aa[base:base + 4, NX:NX + NU] = np.eye(4)
    for i in range(1, Lw):
        Aa[base + 4 * i:base + 4 * (i + 1), base + 4 * (i - 1):base + 4 * i] = np.eye(4)
    K = np.zeros(na)
    K[5] += 1 / (Lw * DT); K[n + Lw - 1] -= 1 / (Lw * DT)
    for i in range(Lw):
        K[base + 4 * i:base + 4 * (i + 1)] -= 1 / (Lw * P.m)
    return A, B, Aa, Ba, kappa * K / S_DELTA[2]


table = {}
for Lw in (10, 30, 100):
    coef = np.r_[np.array([1, -1]) * DEV["v"] / (Lw * DT), -np.ones(4 * Lw) * HEADROOM / (Lw * P.m)] * kappa / S_DELTA[2]
    Lip = np.linalg.norm(coef)
    for name, mm in (("nominal", dict()), ("worst", dict(drag_scale=4, tau_ratio=1.5, D=0.02))):
        A, B, Aa, Ba, K = estimator_system(Lw, **mm)
        n = A.shape[0]
        Cvz = np.zeros((1, n)); Cvz[0, 5] = 1 / DEV["v"]
        Cf = np.zeros((4, n)); Cf[:, NX:NX + NU] = np.eye(4) / HEADROOM
        g_read = hinf_certified(A, B[:, 2:3], np.vstack([np.sqrt(2) * Cvz, np.sqrt(Lw) * Cf]))
        generic = (1 - EPS) / (Lip * g_read)
        structured = (1 - EPS) / hinf_certified(Aa, Ba, K.reshape(1, -1))
        exact = first_crossing(lambda al: Aa + al * np.outer(Ba[:, 0], K), hi=50)
        table[(Lw, name)] = (Lip, generic, structured, exact)
        print(f"   averaging {Lw*DT:.1f} s, {name:7s}: Lipschitz {Lip:6.3f}  generic alpha_sg {generic:6.3f}  structured {structured:7.3f}  exact {exact:7.3f}")
T = table
rep.check("the estimator's certified Lipschitz constant falls as 1/L: 4.60 (0.1 s), 1.57 (0.3 s), 0.50 (1 s)",
          abs(T[(10, "nominal")][0] - 4.595) < 0.01 and abs(T[(30, "nominal")][0] - 1.565) < 0.01 and abs(T[(100, "nominal")][0] - 0.503) < 0.01)
rep.check("GENERIC bound (Lipschitz x window gain) is nearly vacuous: alpha_sg 0.065-0.25 < 0.3 everywhere",
          all(v[1] < 0.3 for v in T.values()) and abs(T[(10, "worst")][1] - 0.065) < 0.003 and abs(T[(100, "nominal")][1] - 0.249) < 0.003)
rep.check("STRUCTURED bound (certified H-inf of the composed loop E G) is valid (<= exact boundary) and allows full trust (>= 1.6) everywhere",
          all(v[2] <= v[3] * (1 + 1e-4) for v in T.values()) and all(v[2] >= 1.6 for v in T.values()))
rep.check("structured bound values: 8.0 / 1.66 (0.1 s), 17.0 / 2.62 (0.3 s), 57.6 / 8.73 (1 s), nominal / worst",
          abs(T[(10, "nominal")][2] - 8.01) < 0.05 and abs(T[(10, "worst")][2] - 1.655) < 0.01
          and abs(T[(30, "nominal")][2] - 17.02) < 0.1 and abs(T[(30, "worst")][2] - 2.62) < 0.02
          and abs(T[(100, "nominal")][2] - 57.6) < 0.3 and abs(T[(100, "worst")][2] - 8.73) < 0.05)
rep.check("exact boundaries: 9.0 / 4.8 (0.1 s), 19.0 / 13.6 (0.3 s), none below 50 / 43.8 (1 s); structured is 11 % (0.1 s) and 10 % (0.3 s) below exact nominally",
          abs(T[(10, "nominal")][3] - 9.00) < 0.05 and abs(T[(10, "worst")][3] - 4.83) < 0.05 and abs(T[(30, "nominal")][3] - 19.0) < 0.1
          and abs(T[(30, "worst")][3] - 13.57) < 0.1 and T[(100, "nominal")][3] == np.inf and abs(T[(100, "worst")][3] - 43.77) < 0.3
          and abs(1 - T[(10, "nominal")][2] / T[(10, "nominal")][3] - 0.11) < 0.005 and abs(1 - T[(30, "nominal")][2] / T[(30, "nominal")][3] - 0.10) < 0.005)

# ---------------------------------------------------------------- 6. gain form: filtered and full deviation
# e = G (b + K E e), with ||K|| = k standing for alpha_bar L_N. The loop is A + B K E C, so its gains are certified directly.
# Bounds, with g_E = ||E G|| and g = ||G||:  b -> E e: g_E / (1 - g_E k)    b -> e: g / (1 - g_E k)
def gain_form(A, B, C, E, K):
    """Certified gains (b -> E e, b -> e), their two bounds."""
    g, g_E, k = hinf_certified(A, B, C), hinf_certified(A, B, E @ C), np.linalg.norm(K, 2)
    Acl = A + B @ K @ E @ C
    return hinf_certified(Acl, B, E @ C), hinf_certified(Acl, B, C), g_E / (1 - g_E * k), g / (1 - g_E * k)


rng6 = np.random.default_rng(6)          # own generator: the draws of the sections above stay as they were
ratios = {}
for name, mm in (("nominal", dict()), ("delay 20 ms", dict(D=0.02)), ("worst", dict(drag_scale=4, tau_ratio=1.5, D=0.02))):
    A, B, C = lti(**mm)
    rr = []
    for _ in range(10):
        E = 0.05 * rng6.normal(size=(2, 16))
        K = rng6.normal(size=(4, 2))
        K *= 0.5 / (hinf_certified(A, B, E @ C) * np.linalg.norm(K, 2))          # g_E k = 0.5
        f, e, bf, be = gain_form(A, B, C, E, K)
        rr.append((f / bf, e / be))
    ratios[name] = np.max(rr, axis=0)
    print(f"   gain form, {name:11s}: largest gain / bound: filtered {ratios[name][0]:.3f}, full {ratios[name][1]:.3f}")
rep.check("gain form: both bounds hold for 10 random filters and corrections at each of the three set points (g_E k = 0.5)",
          all(np.all(r <= 1 + 1e-5) for r in ratios.values()))
# Sharp case: E reads 0.2 x (scaled) and K feeds it back to the x reference with g_E k = 0.5. At low frequency the loop
# reaches both bounds: 0.2 / 0.5 = 0.4 and 1 / 0.5 = 2. The filtered bound used for the full deviation is 5 times too small.
A, B, C = lti()
E = np.zeros((1, 16)); E[0, 0] = 0.2
K = np.zeros((4, 1)); K[0, 0] = 2.5
f, e, bf, be = gain_form(A, B, C, E, K)
rep.check("gain form: with E = 0.2 x and g_E k = 0.5 the filtered gain reaches its bound, 0.400; the full gain is 2.000 against a bound of 2.139",
          abs(f - 0.4) < 1e-3 and abs(e - 2.0) < 1e-3 and abs(f / bf - 1) < 1e-3 and abs(be - 2.139) < 2e-3, f"{f:.4f}, {e:.4f}, bound {be:.4f}")
rep.check("the filtered bound does NOT bound the full deviation: exceeded 5.0 times in that case", abs(e / bf - 5.0) < 0.01, f"{e/bf:.3f}")

raise SystemExit(rep.finish())
