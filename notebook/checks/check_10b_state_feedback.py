"""Entry 10, sections 8 to 10: gamma-bar with the centre-of-mass offset, the estimator's direction, and corrections that read the state."""
import itertools

import numpy as np

import params as P
from linmodel import NU, NX
from loop10 import hinf_certified, lti
from quad_sym import Report
from ref08 import plant_disc
from state10 import FAULTS, KAPPA, S_DELTA, bound, bound_estimator, channels, delay_limit, limit, limit_estimator, loop, rate, with_estimator

rep = Report("check_10b_state_feedback")
norm = lambda **kw: hinf_certified(*loop(**kw))
WORST = dict(drag_scale=4, tau_ratio=1.5, D=0.02)

# ---------------------------------------------------------------- 8. gamma-bar with the offset
rep.check("the loop of state10 has the gains of loop10 where both exist (4 set points)",
          all(abs(norm(**mm) / hinf_certified(*lti(**mm)) - 1) < 1e-5 for mm in ({}, WORST, dict(D=0.015), dict(tau_ratio=0.3))))
q = 1e-3 / 2**0.5
alone = {o: norm(offset=o) for o in ((0.0005, 0), (0.001, 0), (0.002, 0), (0.003, 0), (q, q), (2 * q, 2 * q))}
print("   offset alone:", {tuple(np.round(1e3 * np.array(k), 2)): round(float(v), 3) for k, v in alone.items()})
rep.check("the offset alone changes the gain little: 1.072, 1.092, 1.168, 1.253 for 0.5, 1, 2, 3 mm; 1.085 and 1.146 on the diagonal",
          np.allclose(list(alone.values()), [1.0722, 1.0917, 1.1683, 1.2526, 1.0851, 1.1459], atol=2e-3))
combos = [dict(mass_ratio=m, drag_scale=d, tau_ratio=t, D=k * 0.01) for m, d, t, k in itertools.product([1.0, 1.2], [1, 4], [0.5, 1.0, 1.5], [0, 1, 2])
          if not (t == 0.5 and k == 2)]
turned = lambda r, a: (r * np.cos(a), r * np.sin(a))
g3 = [norm(offset=turned(0.003, np.pi / 4), **c) for c in combos]
rep.check("with 3 mm along the diagonal, the worst of the 32 combinations is still drag x4 + lag x1.5 + 20 ms: 20.10",
          combos[int(np.argmax(g3))] == dict(mass_ratio=1.0, **WORST) and abs(max(g3) - 20.10) < 0.01, f"{max(g3):.3f}")
around = [norm(offset=turned(0.003, a), **WORST) for a in np.arange(8) * np.pi / 4]
rep.check("and the diagonal is the worst of eight directions; along x it is 18.55", max(around) == around[1] or max(around) == around[5] or abs(max(around) - around[1]) < 0.01, f"{min(around):.2f} to {max(around):.2f}")
rep.check("along x: 18.55", abs(around[0] - 18.55) < 0.01)
rep.check("every one of these loops is stable", max(rate(loop(offset=turned(0.003, np.pi / 4), **c)[0]) for c in combos) < -0.5)

# ---------------------------------------------------------------- 9. the direction of the mass estimator
A, b, k = with_estimator(10, mass_ratio=1.2)
c = np.zeros(len(b)); c[:NX] = plant_disc(mass_ratio=1.2)[-1]
steady = lambda trust: 1e3 * np.linalg.solve(np.eye(len(b)) - A - trust * np.outer(b, k), c)[2]
print(f"   mass +20 %, steady height: no correction {steady(0):.1f} mm, as printed in section 5 {steady(-1):.1f} mm, right direction {steady(1):.1f} mm")
rep.check("mass +20 %: 105 mm low without a correction; 231 mm low with the sign of section 5; 21 mm high with the other sign",
          abs(steady(0) + 105.1) < 0.1 and abs(steady(-1) + 231.2) < 0.3 and abs(steady(1) - 21.1) < 0.2)
rep.check("the right size of the estimator is trust 0.833 = 1/1.2", abs(steady(1 / 1.2)) < 0.2, f"{steady(1 / 1.2):.2f} mm")
E = {(L, n): (limit_estimator(L, **mm), bound_estimator(L, **mm)) for L in (10, 30) for n, mm in (("nominal", {}), ("worst", WORST))}
print("   estimator, right direction (exact limit, structured bound):", {k: tuple(round(float(x), 2) for x in v) for k, v in E.items()})
rep.check("exact limits in the right direction: 29.5 / 1.87 (0.1 s), none / 3.29 (0.3 s), nominal / worst; the bounds do not depend on the direction",
          abs(E[10, "nominal"][0] - 29.5) < 0.1 and abs(E[10, "worst"][0] - 1.867) < 0.01 and E[30, "nominal"][0] == np.inf and abs(E[30, "worst"][0] - 3.288) < 0.01
          and abs(E[10, "worst"][1] - 1.654) < 0.01 and abs(E[30, "worst"][1] - 2.618) < 0.01)

# ---------------------------------------------------------------- 10. corrections that read one channel
K = channels()
lim = {(n, s, f): limit(K[n], s, **kw) for n in K for s in (1, -1) for f, kw in FAULTS.items()}
bnd = {(n, f): bound(K[n], **kw) for n in K for f, kw in FAULTS.items()}
for n in K:
    for s in (1, -1):
        print(f"   {n:8s} {'with' if s > 0 else 'against'}: " + ", ".join(f"{f} {lim[n, s, f]:.2f}" for f in FAULTS))
    print(f"   {n:8s} bound: " + ", ".join(f"{f} {bnd[n, f]:.2f}" for f in FAULTS))
ratio = {k: lim[k] / bnd[k[0], k[2]] for k in lim}
rep.check("the structured bound is below the exact limit in all 56 cases", min(ratio.values()) > 1, f"{min(ratio.values()):.2f} to {max(ratio.values()):.1f} times")
closer = [min(ratio[n, 1, f], ratio[n, -1, f]) for n in K for f in FAULTS]
rep.check("against the worse of the two signs the limit is 1.11 to 2.99 times the bound", abs(min(closer) - 1.11) < 0.01 and abs(max(closer) - 2.99) < 0.02, f"{min(closer):.2f} to {max(closer):.2f}")
rep.check("position, with the deviation: the limit is exactly 1 for every fault (a slow drift, 0 Hz)", all(abs(lim["position", 1, f] - 1) < 1e-3 for f in FAULTS))
rep.check("20 ms of delay cut the limit of tilt (against) from 8.13 to 0.60, of rate (against) from 3.24 to 0.33, of rate (with) from 1.09 to 0.63",
          np.allclose([lim["tilt", -1, "no fault"], lim["tilt", -1, "delay 20 ms"], lim["rate", -1, "no fault"], lim["rate", -1, "delay 20 ms"],
                       lim["rate", 1, "no fault"], lim["rate", 1, "delay 20 ms"]], [8.132, 0.604, 3.243, 0.333, 1.089, 0.629], atol=5e-3))
rep.check("and change the limits of position by less than 7 %, of velocity (with) by less than 7 %, of velocity (against) by 24 %",
          abs(lim["position", -1, "delay 20 ms"] / lim["position", -1, "no fault"] - 1) < 0.07 and abs(lim["velocity", 1, "delay 20 ms"] / lim["velocity", 1, "no fault"] - 1) < 0.07
          and abs(lim["velocity", -1, "delay 20 ms"] / lim["velocity", -1, "no fault"] - 0.762) < 0.01)
rep.check("mass +20 % and an offset of 1 mm change no limit by more than 0.3 %", max(abs(lim[n, s, f] / lim[n, s, "no fault"] - 1) for n in K for s in (1, -1) for f in ("mass x1.2", "offset 1 mm")) < 3e-3)
D = {(n, s): 1e3 * delay_limit(s * K[n], 0.5, tol=1e-5) for n in K for s in (1, -1)}
print("   delay limit at gain 0.5 [ms]:", {k: round(v, 2) for k, v in D.items()})
rep.check("delay limit at gain 0.5 (23.02 ms without a correction): position and velocity 22.8 to 23.2; tilt 25.8 / 20.5; rate 22.4 / 18.3 ms",
          all(22.8 < D[n, s] < 23.25 for n in ("position", "velocity") for s in (1, -1))
          and np.allclose([D["tilt", 1], D["tilt", -1], D["rate", 1], D["rate", -1]], [25.79, 20.50, 22.42, 18.29], atol=0.02))
slow = 1e3 * delay_limit(K["rate"], 0.5, tol=1e-5, tau_ratio=2.0)
rep.check("rate (with), gain 0.5, motor lag x2: unstable without any delay", slow == 0)

raise SystemExit(rep.finish())
