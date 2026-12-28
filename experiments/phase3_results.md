# Phase 3 results: the nominal MPC in MuJoCo

> **Superseded in part (2026-12-28).** This file records the first flights: no lift compensation, circle with a 1.5 s fade-in. The decisions taken on its open points, and all flights repeated, are in [phase3b_results.md](phase3b_results.md). The settings file has changed since; `lift_compensation = false` and `tb = 1.5` for the circle reproduce the numbers below.

2026-12-28. Predictions were written first, in [phase3_predictions.md](phase3_predictions.md). Settings: [configs/phase3_nominal.toml](../configs/phase3_nominal.toml). Nothing was tuned. Errors are taken at the control instants; "interior" leaves out the first 1.5 s and the last 1 s (entry 08, section 5).

**Status: stopped at a failed prediction.** The registered delay cliff (P4, 24.6 ms) is too high for the simulated plant: the loop is already unstable at 24 ms. The cause is known (section 1). The controller, the plant and the notebook have not been changed in response.

## 1. Predictions against measurements

| # | Prediction | Measured | Verdict |
|---|---|---|---|
| P1 hover error | 0 up to rounding | 0 | holds |
| P2 mass +10 % | -53 mm | -52.54 mm, lateral 0 | holds |
| P3 mass +20 % | -105.07 mm | -105.07 mm, lateral 0 | holds |
| P4 delay 10, 20 ms | stable | stable, rates -4.4 and -1.73 1/s | holds |
| **P4 delay 24 ms** | **stable (cliff 24.6 ms)** | **unstable, +0.20 1/s; cliff 23.5 ms** | **fails** |
| P4 delay 25, 30 ms | unstable | unstable, +0.60 1/s; diverged at 4.1 s | holds |
| P5 solve time | median 0.05, p99 1.1, worst 1.5 to 3.4 ms | median 0.01 to 0.02, p99 at most 0.11, worst 0.18 ms | holds as a bound; faster than predicted |
| P6 linear plant | figure-8 0.0005 mm; ramp no lag | 0.0005 mm; 0.0000 mm | holds |
| P7 delay cost, figure-8 | 10 ms 0.34, 20 ms 0.68 mm | 0.34, 0.71 mm in MuJoCo | holds |
| B1 altitude sag (own) | figure-8 -10, circle -13 mm | -10.4, -14.0 mm (interior mean) | holds |
| C1 24 ms unstable (own) | +0.20 1/s, cliff 23.53 ms | +0.20 1/s, cliff 23.54 ms | holds |

**Why P4 fails.** Entries 06 to 08 computed the cliff with a plant that has the MPC's own *diagonal* inertia. The plant of entry 07, section 1, has the *full* matrix. Its off-diagonal terms make the weakest principal moment 15.74 instead of 16.57 (in 1e-6 kg m²), 5 % less, and couple roll, pitch and yaw. The loop gain rises, the crossover moves up, and the same phase margin is used up by less delay.

| Plant | Linear cliff | MuJoCo at 24 ms | MuJoCo at 25 ms |
|---|---|---|---|
| diagonal inertia | 24.59 ms (continuous) | stable, -0.47 1/s | stable, -0.05 1/s |
| full inertia | 23.02 ms (continuous), 23.53 ms (simulator, h = 1 ms) | unstable, +0.20 1/s | unstable, +0.60 1/s |
| full inertia, h = 0.5 ms | 23.27 ms (simulator) | unstable, +0.30 1/s | unstable, +0.70 1/s |

A second, smaller effect works the other way. The simulator applies each step's end-of-step thrust over the whole step, so thrust arrives h/2 early and the cliff appears 0.51 ms too high at h = 1 ms. **The cliff to quote for the continuous plant is 23.0 ms, not 23.5 ms.**

## 2. Flights without a fault

| Flight | RMS interior | RMS whole | Max | Interior RMS x / y / z | Max tilt | Periods with active constraints |
|---|---|---|---|---|---|---|
| hover | 0 | 0 | 0 | 0 / 0 / 0 | 0 | 0 of 500 |
| 0.1 m step | 0.096 mm | 16.7 mm | 92.5 mm | 0.089 / 0.014 / 0.032 mm | 5.2° | 0 of 600 |
| 1 m/s line | 0.063 mm | 2.08 mm | 7.99 mm | 0.027 / 0.033 / 0.047 mm | 12.8° | 0 of 600 |
| circle | 15.2 mm | 17.4 mm | 46.1 mm | 2.09 / 3.56 / 14.64 mm | 27.5° | 73 of 900 |
| figure-8 | 10.9 mm | 10.9 mm | 20.8 mm | 1.28 / 2.21 / 10.64 mm | 19.7° | 0 of 900 |

- The step's whole-flight error is the jump itself: the plan moves 0.1 m at once.
- The circle (radius 0.5 m, period 3 s) is not a notebook trajectory. Its fade-in demands more than the 20° soft tilt limit, so tilt and rate constraints become active there (up to 10 tilt rows, and 2 rate rows on each side, in one solve). In steady circling the tilt is about 13° and no constraint is active.
- Every solve returned "optimal".

## 3. Where the no-fault error comes from

The same MPC flies a ladder of plants, each adding one effect. The entries are RMS distances between the two flown paths over the interior window, in mm.

| Source | Line | Circle | Figure-8 |
|---|---|---|---|
| Controller alone, on its own linear model | 0.0000 | 2.98 (fade-in constraints) | 0.0005 |
| Lift lost when tilting | 0.048 | 15.8 | **10.8** |
| Horizontal thrust direction and size | 0.030 | 6.5 | **2.4** |
| Attitude kinematics, gyroscopic term | 0.000 | 1.5 | 0.28 |
| Diagonal instead of full inertia | 0.033 | 0.35 | 0.43 |
| **All modelling** | **0.063** | **15.9** | **10.9** |
| **Numerical, h = 1 ms** | **0.0011** | **0.024** | **0.017** |
| Change when h is halved to 0.5 ms | 0.0005 | 0.012 | 0.0085 |

- **Numerical error** is measured against the continuous-time plant of `src/plant.py`. It halves with h, so it is the first-order lag splitting of entry 05, not MuJoCo's integrator.
- **Modelling error** is almost all lift lost when tilting. At horizontal acceleration a, holding altitude needs a²/2g² more thrust. The MPC has no integral action, so it sinks as if the vehicle were that much heavier.
- Sources do not add up exactly: they are vectors, and they interact.

**Against the lag and delay effects of entry 08 (figure-8, RMS):**

| Effect | Size | Relative to a 20 ms delay |
|---|---|---|
| Numerical error, h = 1 ms | 0.017 mm | 1/40 |
| Full inertia | 0.43 mm | 0.6 |
| Delay 10 / 20 ms (entry 08; MuJoCo gives 0.34 / 0.71) | 0.34 / 0.68 mm | 0.5 / 1 |
| Lag ×1.5 / ×2 (entry 08) | 1.1 / 2.1 mm | 1.6 / 3 |
| Horizontal thrust | 2.4 mm | 3.6 |
| Lift lost when tilting | 10.8 mm | 16 |

The simulator is accurate enough to resolve millimetre effects. The nominal model is not: **on a moving trajectory the nominal MPC's own modelling error is about 16 times the effect of a 20 ms delay.** Lag and delay effects can only be read as differences between paired flights, never from the tracking error itself. A learned correction would first learn the lift loss, a known formula, before it saw lag or delay.

## 4. Control period

Same weights, same 200 ms horizon, same rate limit per second. Implementation (b) throughout, so the modelled computation delay is one period and also changes.

| | 5 ms | 10 ms | 20 ms |
|---|---|---|---|
| Horizon steps / QP variables | 40 / 162 | 20 / 82 | 10 / 42 |
| Figure-8 RMS, interior | 10.34 mm | 10.94 mm | 12.21 mm |
| Circle RMS, interior | 14.44 mm | 15.21 mm | 17.11 mm |
| Line RMS, interior | 0.055 mm | 0.063 mm | 0.084 mm |
| Step RMS, interior | 0.095 mm | 0.096 mm | 0.099 mm |
| Injected-delay margin, MuJoCo | 24.25 ms | 23.54 ms | 22.56 ms |
| Same, linear, full inertia, continuous | 23.73 ms | 23.02 ms | 22.04 ms |
| Same, linear, diagonal inertia | 25.11 ms | 24.59 ms | 23.93 ms |
| DAQP iterations, figure-8: median / max | 0.063 / 0.12 ms | 0.012 / 0.03 ms | 0.004 / 0.02 ms |
| DAQP set-up, median | 3.5 ms | 0.32 ms | 0.05 ms |
| Whole Python call: median / max | 4.2 / 6.6 ms | 0.68 / 1.3 ms | 0.39 / 1.1 ms |

The period matters little for tracking, because the error is modelling error. The margins are *injected* delay on top of the modelled period, so the 20 ms loop tolerates more total delay (about 42 ms) than the 5 ms loop (about 29 ms), but slightly less injected delay.

Solve time: the notebook's clock counts only the active-set iterations. DAQP also refactorises the constant Hessian at every call, and that dominates. It could be done once. At 5 ms the whole Python call overran the period in 57 of 1800 figure-8 calls; at 10 and 20 ms it never did. (Simulated timing does not depend on this.) The predicted worst case of 1.5 to 3.4 ms was for saturated steps, which these flights do not contain. These are PC times and say nothing about the STM32.

## 5. Finding in the notebook's check code (not changed)

`notebook/checks/plant07.py`, `Plant.step_period`: the delay buffer appends the new command before it reads the oldest, so a delay of D releases it after D minus one plant step. Its "20 ms" is 19 ms, and its "1 ms" is 0. It affects only that file's nonlinear runs. The linear cliffs do not use it. The buffer in `src/closed_loop.py` is exact (tested at 0, 1, 13 and 20 ms).

## Reproduce

`python experiments/phase3_flights.py`, `phase3_errors.py`, `phase3_period.py`, `phase3_mismatch.py`, each under a minute. If a ROS installation sets `PYTHONPATH`, unset it first.
