# Phase 3c results: the exact rigid-body feedforward

2026-12-29. Predictions were written first: [phase3c_predictions.md](phase3c_predictions.md) and notebook entry 08, section 8. Settings: [configs/phase3_nominal.toml](../configs/phase3_nominal.toml). No weight was changed. "Interior" leaves out the first 1.5 s and the last 1 s. The circle's fade-in is now 3.0 s, so its numbers do not compare directly with Phase 3b (2.5 s).

**Status: complete; the controller is frozen** ([decisions.md](../notebook/decisions.md), 2026-12-29). One registered statement (E7) failed in part. Work stopped there until the explanation in section 5 was accepted. No solve times were measured in this phase, because the CPU was not idle.

## 1. The four settings (MuJoCo, interior RMS, mm)

| | off | lift | exact_diag | exact_full |
|---|---|---|---|---|
| Hover | 0 | 0 | 0 | 0 |
| Step | 0.096 | 0.096 | 0.096 | 0.096 |
| Line | 0.063 | 0.033 | 0.033 | **0.0012** |
| Circle | 13.83 | 3.45 | 0.236 | **0.019** |
| Figure-8 | 10.94 | 2.64 | 0.428 | **0.065** |
| Maximum error, whole flight: circle / figure-8 | 20.1 / 20.8 | 5.9 / 6.9 | 0.50 / 1.01 | **0.061 / 0.143** |
| Paired delay 10 / 20 ms, circle | 0.145 / 0.290 | 0.139 / 0.279 | 0.138 / 0.277 | **0.139 / 0.278** |
| Paired delay 10 / 20 ms, figure-8 | 0.343 / 0.706 | 0.391 / 0.800 | 0.387 / 0.788 | **0.387 / 0.789** |
| Mass +10 / +20 %, mean z, hover | -52.54 / -105.07 | same | same | same |
| Mass +10 / +20 %, mean z, circle | -67.07 / -120.94 | -53.73 / -107.59 | -53.87 / -107.74 | **-53.87 / -107.74** |
| Mass +10 / +20 %, mean z, figure-8 | -63.99 / -117.59 | -53.55 / -107.13 | -53.58 / -107.16 | **-53.58 / -107.16** |

No constraint was active in any of these flights, with or without a fault. The largest real tilt is 19.0 deg on the figure-8 and 15.9 deg on the circle.

## 2. Error breakdown

Known effects are switched on in the controller one after the other, on the true continuous plant (plant E). RMS path change, mm:

| Error caused by | Line | Circle | Figure-8 |
|---|---|---|---|
| Lift lost when tilting (off to lift) | 0.053 | 13.50 | 10.75 |
| Small-angle attitude and rate, gyroscopic torque (lift to exact_diag) | 0.011 | 3.44 | 2.54 |
| Diagonal inertia (exact_diag to exact_full) | 0.033 | 0.234 | 0.420 |
| **Left: known command held over a period** | **0.0011** | **0.021** | **0.072** |
| Numerical, MuJoCo at h = 1 ms minus plant E | 0.0009 | 0.007 | 0.019 |

## 3. Half simulator step, and the no-fault error floor

| exact_full, interior RMS [mm] | Hover | Step | Line | Circle | Figure-8 |
|---|---|---|---|---|---|
| **Floor in MuJoCo, h = 1 ms (use this)** | **0** | **0.096** | **0.0012** | **0.019** | **0.065** |
| MuJoCo, h = 0.5 ms | 0 | 0.096 | 0.0011 | 0.020 | 0.068 |
| Continuous plant | 0 | 0.096 | 0.0011 | 0.021 | 0.072 |
| Simulator error: MuJoCo at h = 1 ms minus the continuous plant | 0 | 0.0008 | 0.0009 | 0.0070 | 0.019 |
| Path change from halving h | 0 | 0.0004 | 0.0004 | 0.0035 | 0.0096 |

The floor *rises* slightly as the step gets finer. The simulator applies thrust h/2 early, and that hides part of the hold, which applies the known command late. The step's floor is the tail of its own response, not a model error.

A 10 ms delay costs 0.387 mm on the figure-8 and 0.139 mm on the circle, 6 and 7 times the floor. In Phase 3 the floor was 32 times the cost of a 10 ms delay.

## 4. Predictions against measurements

| # | Prediction | Measured | Verdict |
|---|---|---|---|
| E1 | Figure-8 10.8 / 2.6 / 0.42 / 0.06 | 10.94 / 2.64 / 0.428 / 0.065 | holds |
| E1 | Circle 13.9 / 3.5 / 0.23 / 0.02 | 13.83 / 3.45 / 0.236 / 0.019 | holds |
| E1 | Line 0.056 / 0.032 / 0.031 / below 0.01; step 0.096 | 0.063 / 0.033 / 0.033 / 0.0012; 0.096 | holds |
| E2 | Paired delay, figure-8: 0.39 / 0.80 (off: 0.40 / 0.83) | 0.387 to 0.391 / 0.788 to 0.800 (off: 0.343 / 0.706) | holds |
| E2 | Paired delay, circle: 0.14 / 0.28 (off: 0.15 / 0.29) | 0.139 / 0.278 (off: 0.145 / 0.290) | holds |
| E3 | Mass: hover -52.54 / -105.07 | the same | holds |
| E3 | Mass, figure-8 -53.6 / -107.1 (off -63.8 / -117.4) | -53.58 / -107.16 (off -63.99 / -117.59) | holds |
| E3 | Mass, circle -53.9 / -107.8 (off -67.2 / -121.1) | -53.87 / -107.74 (off -67.07 / -120.94) | holds |
| E4 | Loop unchanged; +0.20 1/s at 24 ms | identical matrices; +0.201 1/s | holds |
| E5 | No active constraint | none | holds |
| E6 | Numerical error about 0.02 mm on the figure-8, halving with h | 0.019; change 0.0096 | holds |
| **E7** | **What is left is vertical** (0.00 / 0.00 / 0.06), plus numerical error | **0.013 / 0.036 / 0.061 on plant E** | **fails in part** |

## 5. Why E7 failed

The size is right (0.07 against 0.06 mm), the direction is not. Holding the known command over a period makes a small thrust error. The prediction let it push straight up; it really pushes along the body z axis, which leans with the planned tilt. With that term the calculation gives 0.0125 / 0.0358 / 0.0594 mm. A second test agrees: varying only the thrust part of the known command smoothly inside the period reduces y from 0.036 to 0.019 and z from 0.061 to 0.033; varying the torque part does not (`phase3c_residual.py`). The controller does what was derived; the prediction left out a term. Nothing was changed in response.

## Reproduce

To watch the flights: `python experiments/view_flight.py` (it also checks them against this file).

`python experiments/phase3c_compare.py 5` (100 s with 5 processes), `phase3c_residual.py`, `phase3_mismatch.py`. If a ROS installation sets `PYTHONPATH`, unset it first.
