# Phase 3 predictions

Written 2026-12-28, before any Phase 3 code existed or any flight was run. Not edited after a flight; later additions are dated sections.

## A. Taken from the notebook

| # | Quantity | Prediction | Source |
|---|---|---|---|
| P1 | Hover error, no fault | Zero up to rounding. Hover is an exact equilibrium of plant and model, and the law has unit DC gain. | 06 s.6, 05 (< 0.01 mm once settled) |
| P2 | Steady altitude error, mass +10 % | -53 mm (low); lateral error zero | 06 s.11, decisions |
| P3 | Steady altitude error, mass +20 % | -105.07 mm (entry 07 quotes -106 from its nonlinear run) | 08 s.3a, 07 s.8 |
| P4 | Delay at which the loop goes unstable | 24.6 ms of injected delay, beyond the modelled computation period. So 10, 20 and 24 ms are stable; 25 and 30 ms are unstable. | 06 s.11, 08 s.2 |
| P5 | Solve time (PC, DAQP, solver-internal) | Median 0.05 ms; 99th percentile about 1.1 ms; worst 1.5 to 3.4 ms, only in saturated transients. Always below 10 ms. | 06 s.10, s.11 |
| P6 | No-fault tracking on the *linear* plant | Ramp: no steady lag. Figure-8: 0.0005 mm RMS. No constraint active on step, line, figure-8. | 08 s.2, s.5 |
| P7 | Tracking cost of a 20 ms delay, figure-8 | 0.68 mm RMS (10 ms: 0.34 mm; lag x1.5: 1.1 mm) | 08 s.5 |

## B. My own estimates, NOT in the notebook

These follow from the notebook's model but are not stated there. They are kept apart so that a failure of B is not read as a failure of the notebook.

**B1. Tilting costs altitude.** The model takes lift as T; the plant lifts with T cos(tilt). Holding altitude at horizontal acceleration a needs the extra thrust fraction a^2/(2 g^2). The MPC has no integral action, so a missing thrust fraction acts like a mass error: entry 06's -53 mm per 10 % is 0.525 m per unit fraction. Hence a mean sag of 0.525 m x mean(a^2)/(2 g^2):
- figure-8 (mean a^2 = 3.77 m^2/s^4): about **-10 mm**
- circle, radius 0.5 m, period 3 s (a = 2.19 m/s^2): about **-13 mm**
- hover: 0. Line: only while accelerating, 0 at constant speed.

If right, this modelling error is over ten times the millimetre-level lag and delay effects of P7.

**B2. The 1 ms simulator steps favour the loop by about 0.5 ms.** The timing chain updates the motor lag first and holds the end-of-step thrust over the whole step (entry 05). Thrust therefore arrives about h/2 early. In the simulator the delay cliff should then sit near 24.6 + 0.5 = **25.1 ms at h = 1 ms** and 24.85 ms at h = 0.5 ms. **P4 and B2 disagree at 25 ms**: P4 says unstable, B2 says barely stable at h = 1 ms and unstable at h = 0.5 ms.

## C. Linear analysis of the simulated plant (2026-12-28, after the controller was written, before any flight)

Computed with `src/loop_analysis.py`, which reproduces the notebook's cliffs (24.593 ms; lag 0.186 and 2.857) with the notebook's plant, whose inertia is **diagonal**. The simulated plant has the **full** inertia matrix (entry 03, entry 07 section 1). In the same linear analysis:

| Plant | Delay cliff |
|---|---|
| diagonal inertia, continuous time (the notebook's P4) | 24.59 ms |
| full inertia, continuous time | **23.02 ms** |
| full inertia, simulator steps, h = 1 ms | **23.53 ms** |
| full inertia, simulator steps, h = 0.5 ms | 23.27 ms |

Slowest mode, as a rate in 1/s (negative decays, positive grows), full inertia, h = 1 ms: 10 ms -4.04; 20 ms -1.70; **24 ms +0.20**; 25 ms +0.61; 30 ms +2.29.

**C1.** So P4 should fail at 24 ms: the flight should be slowly unstable there, not stable. 10 and 20 ms stay stable; 25 and 30 ms stay unstable. B2's half-step shift is still expected (0.51 ms at h = 1 ms), but it is outweighed, so B2's "25 ms barely stable" is withdrawn before the flight.

**C2. Control period** (diagonal inertia, continuous time, injected delay beyond the modelled one-period computation delay): 5 ms 25.1 ms; 10 ms 24.6 ms; 20 ms 23.9 ms.
