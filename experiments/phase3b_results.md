# Phase 3b results: full inertia, exact delay, lift compensation

> **Settings changed since (2026-12-29).** To reproduce the numbers below, use `feedforward = "lift"` (after) or `"off"` (before), and `tb = 2.5` for the circle. See [phase3c_results.md](phase3c_results.md).

2026-12-28. Predictions were written first, in [phase3b_predictions.md](phase3b_predictions.md) and notebook entry 08, section 7. Settings: [configs/phase3_nominal.toml](../configs/phase3_nominal.toml). No weight was changed. "Interior" leaves out the first 1.5 s and the last 1 s.

## 1. Plant analysed with the full inertia matrix

Old and new values of every affected quantity: `python inertia_old_new.py` in `notebook/checks` (13 s). The main ones:

| Quantity | Old (diagonal) | New (full) |
|---|---|---|
| Delay limit, trajectory MPC, continuous time | 24.59 ms | **23.02 ms** |
| Delay limit, set-point MPC (b) / (a) | 24.62 / 25.37 ms | **23.05 / 24.05 ms** |
| Lag limits (trajectory MPC) | 0.186 / 2.86 | **0.213 / 2.79** |
| Delay limit with lag x0.5 / x1.5 / x2 | 15.8 / 22.7 / 16.2 ms | **13.5 / 22.2 / 15.9 ms** |
| Stable combinations | 32 of 36 | **32 of 36, the same ones** |
| Loop gain: none / 20 ms / lag x0.3 / lag x2 | 1.000 / 6.28 / 4.90 / 2.62 | **1.069 / 9.43 / 6.54 / 2.79** |
| gamma-bar (drag x4, lag x1.5, 20 ms) | 13.41 | **16.58** |
| Nominal gain over directions and frequencies | exactly 1 | **0.932 to 1.069** |
| Structured bound, worst case, windows 0.1 / 0.3 / 1 s | 1.66 / 2.62 / 8.73 | **unchanged** |

**Simulator shift, kept separate:** the simulator steps cross at 23.53 ms (h = 1 ms) and 23.27 ms (h = 0.5 ms); MuJoCo measured 23.54 ms.

## 2. Exact delay in `plant07.py`

Only the two nonlinear delay runs of check 07 use it. 20 ms: last-second error 0.30 to 0.39 mm, largest tilt 28.0 to 28.7 deg, still converges. 30 ms: diverges before and after. The old "24 ms" run is identical to the new 23 ms run.

## 3. Flights before and after lift compensation (MuJoCo, mm)

| Flight | Interior RMS: before, **after** | x / y / z before | x / y / z after | Max: before, **after** | Max tilt after | Active constraints |
|---|---|---|---|---|---|---|
| hover | 0, **0** | 0 / 0 / 0 | 0 / 0 / 0 | 0, **0** | 0 | 0 of 500 |
| step | 0.096, **0.096** | 0.09 / 0.01 / 0.03 | the same | 92.5, **92.5** | 5.2 deg | 0 of 600 |
| line | 0.063, **0.033** | 0.03 / 0.03 / 0.05 | 0.01 / 0.03 / 0.00 | 8.0, **1.7** | 12.7 deg | 0 of 600 |
| figure-8 | 10.94, **2.64** | 1.28 / 2.21 / 10.64 | 1.26 / 2.32 / 0.15 | 20.8, **6.9** | 19.6 deg | 0 of 900 |
| circle, new (2.5 s fade-in) | 15.32, **4.08** | 2.88 / 3.20 / 14.70 | 2.60 / 3.14 / 0.28 | 27.9, **9.1** | 18.8 deg | 0 of 900 |
| circle, old (1.5 s fade-in) | 15.21, **3.90** | 2.09 / 3.56 / 14.64 | 2.26 / 3.17 / 0.31 | 46.1, **10.2** | 27.3 deg | 73, **70** of 900 |

The step does not change because its plan has no derivatives, so its planned tilt is zero.

## 4. Error breakdown before and after (interior RMS, mm)

| Source | Figure-8 before | after | New circle before | after |
|---|---|---|---|---|
| Lift lost when tilting | 10.78 | **0.39** | 15.52 | **0.70** |
| Horizontal thrust | 2.42 | **2.56** | 4.23 | **4.03** |
| Attitude, gyroscopic | 0.28 | 0.28 | 0.49 | 0.49 |
| Full inertia | 0.43 | 0.43 | 0.27 | 0.27 |
| **All modelling** | **10.94** | **2.65** | **15.32** | **4.09** |
| Numerical, h = 1 ms | 0.017 | 0.019 | 0.010 | 0.009 |

What is left is almost all horizontal: the small-angle tilt reference a/g is larger than the exact angle atan(a/g), so with the compensated thrust the sideways push is too strong, by 1.6 % in steady circling and by up to about 4 % at the largest tilts. That is also known physics.

## 5. Paired cost of a delay (path with the delay minus path without, interior RMS, mm)

| | Figure-8 before | after | New circle before | after |
|---|---|---|---|---|
| 10 ms | 0.343 | **0.391** | 0.194 | **0.185** |
| 20 ms | 0.706 | **0.800** | 0.392 | **0.373** |
| Plain error with 0 / 10 / 20 ms | 10.94 / 10.89 / 10.87 | 2.64 / 2.81 / 3.02 | 15.32 / 15.32 / 15.31 | 4.08 / 4.13 / 4.17 |

Before the compensation, the plain error on the figure-8 *fell* when a delay was added. Only the paired difference shows the cost.

## 6. Predictions against measurements

| Prediction | Measured | Verdict |
|---|---|---|
| Delay limit 23.0 ms; all 32 combinations stable | 23.02 ms; 32 stable | holds |
| Gain at 20 ms about 9.6 | 9.43 | holds |
| gamma-bar about 25 (rough estimate) | 16.58 | **fails** |
| Figure-8 2.6 mm (2.0 to 3.2) | 2.64 | holds |
| New circle 4.0 mm (3.2 to 4.8), no active constraint | 4.08, none | holds |
| Mean sag -0.4 (figure-8), -0.6 mm (circle) | +0.02, +0.16 mm | sag gone; sign and size off by 0.4 to 0.8 mm |
| Step and line change by less than 0.1 mm (interior) | 0.000, 0.030 mm | holds |
| Lift-loss part below 1 mm; horizontal part 2 to 3 mm (figure-8) | 0.39; 2.56 mm | holds |
| Loop unchanged: 23.5 ms in MuJoCo, +0.20 1/s at 24 ms | 23.54 ms, +0.20 1/s | holds |
| Paired delay cost the same with compensation | 0.34 to 0.39, 0.71 to 0.80 mm | **fails** |
| Mass +10 % / +20 %: -53 / -105.07 mm | -52.54 / -105.07 mm | holds |

- **gamma-bar.** The estimate assumed that the worst combination would lose 1.3 ms of room to its delay limit. It loses 0.5 ms (22.35 to 21.83 ms). The full inertia raises the crossover by about the same share in both cases (5.3 % with the modelled motor, 4.5 % with lag x1.5), but the phase margin falls with the modelled motor (35.6 to 35.1 deg) and rises slightly with the slower one (24.9 to 25.4 deg). (Computed for lag x1.5 alone, without the drag.)
- **Paired cost.** The compensation leaves the loop unchanged, but under a delay it arrives late itself. Explanation and test: notebook entry 08, section 7, and `phase3b_delay_cost.py`. Nothing was changed in response.

## 7. Control period, with compensation

> **The solve times below are unreliable (marked 2026-12-29).** It cannot be confirmed that the CPU was idle. The same 10 ms call took 1.3 ms here and 0.68 ms in Phase 3, more than the added feedforward is known to explain. They were not remeasured: on 2026-12-29 another job was using 12 of the 16 cores. The frozen controller (`exact_full`) has not been timed on an idle CPU at all. To do: `phase3_period.py` on an idle machine. Tracking and delay margins do not depend on the processor and stand.

| | 5 ms | 10 ms | 20 ms |
|---|---|---|---|
| Figure-8 / circle RMS, interior | 2.50 / 3.92 mm | 2.64 / 4.08 mm | 2.97 / 4.44 mm |
| Delay margin: MuJoCo / continuous | 24.25 / 23.73 ms | 23.54 / 23.02 ms | 22.56 / 22.04 ms |
| DAQP solve, figure-8: median / max (unreliable) | 0.059 / 0.12 ms | 0.018 / 0.04 ms | 0.007 / 0.01 ms |
| Whole Python call, figure-8: median / max (unreliable) | 4.5 / 7.2 ms | 1.3 / 2.4 ms | 0.9 / 1.2 ms |

At 5 ms, 48 of 1800 figure-8 calls overran the period; at 10 and 20 ms none did. These counts are unreliable for the same reason.

## Reproduce

`python experiments/phase3b_compare.py` (1 min), `phase3b_delay_cost.py`, `phase3_mismatch.py`, `phase3_period.py` (1 min). If a ROS installation sets `PYTHONPATH`, unset it first.
