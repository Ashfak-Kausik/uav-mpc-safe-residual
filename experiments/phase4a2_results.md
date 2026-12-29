# Phase 4A-2 results (2026-12-29)

No correction of any kind; the controller is frozen. Predictions, written before the flights: [`phase4a2_predictions.md`](phase4a2_predictions.md) and, for G1 to G8, [`phase4a_aggressive_predictions.md`](phase4a_aggressive_predictions.md).

**Status:** part 1 flown. **G4 failed in part (section 3).** Parts 2 to 4 not started.

## 1. The tilted circle

Interior RMS (without the first 1.5 s and the last 1 s), MuJoCo at 1 ms. The margin is the extra delay the linear loop at hover can still take (`phase4a_margin.py`); it does not depend on the flight.

| Fault | Paired RMS (mm) | Predicted | Paired at 0.5 ms | Largest error (mm) | Largest tilt (°) | Ceiling room (mN) | Periods at the ceiling, of 900 | Delay margin left (ms) |
|---|---|---|---|---|---|---|---|---|
| No fault (plain error) | 0.421 | **0.361** | 0.372 | 0.8 | 16.9 | 5.0 | 0 | 23.02 |
| Mass +10 % | 59.79 | 59.86 | 59.83 | 103.6 | 16.9 | 0 | 51 (54 predicted) | 23.02 |
| Mass +20 % | 194.2 | 194.6 | 194.5 | 347.1 | 17.9 | 0 | 301 (301) | 23.02 |
| Drag ×1 | 15.89 | 16.08 | 15.89 | 22.0 | 15.6 | 7.0 | 0 | 22.99 |
| Drag ×4 | 56.74 | 57.28 | 56.77 | 81.5 | 12.6 | 10.0 | 0 | 22.90 |
| Lag ×0.5 | 15.05 | 15.05 | 15.06 | 23.2 | 16.5 | 9.9 | 0 | 13.50 |
| Lag ×1.5 | 16.93 | 16.95 | 16.95 | 29.9 | 17.4 | 0 | 16 (16) | 22.14 |
| Lag ×2 | 40.76 | 40.88 | 40.89 | 98.5 | 19.6 | 0 | 40 (40) | 15.82 |
| Delay 10 ms | 5.02 | 5.02 | 5.02 | 8.3 | 17.0 | 3.5 | 0 | 13.02 |
| Delay 20 ms | 10.19 | 10.19 | 10.19 | 17.6 | 17.1 | 1.7 | 0 | 3.02 |

**No-fault floor of this flight: 0.42 mm. Simulator error at 1 ms: 0.25 mm** (MuJoCo minus the continuous plant). Both are much larger than on the gentle flights. The smallest fault effect, 5.0 mm, is 12 times the floor, so every row may be claimed.

**The ceiling costs extra.** Mass +20 % costs 3.2 times as much as +10 %, not twice.

## 2. Do the two groups still separate on this flight?

**No, not by tracking cost.** On the gentle flights of the grid there was a gap between lag and delay (at most 2.05 mm on the figure-8) and drag and mass (at least 11 mm). Here the ranges overlap:

- lag ×2 (40.8 mm) costs 2.6 times as much as drag ×1 (15.9 mm);
- lag ×0.5 and ×1.5 (15.0 and 16.9 mm) cost about the same as drag ×1;
- a 20 ms delay costs 10.2 mm, 13 times as much as on the figure-8.

**The margin axis is unchanged by construction**, because it is computed at hover: mass and drag leave almost all of it, and delay and a wrong lag can take much of it. So the statement that survives is about margin. "Lag and delay cost little tracking" holds only on the gentle flights of the grid.

**Why.** Here the thrust itself swings strongly, and a thrust that arrives late by $D$ is wrong by $D$ times its rate of change. This error goes straight into the height. On the gentle flights the thrust hardly changes.

## 3. Predictions against measurements

| # | Prediction | Measured | Result |
|---|---|---|---|
| G1 | Periods at the ceiling: 0 / 54 / 301 | 0 / 51 / 301 | holds |
| G2 | No other limit active | none | holds |
| G3 | First active period 1.38 / 1.32 s | 1.38 / 1.32 s | holds |
| G4 | RMS 0.361 / 60.0 / 194.8 mm | **0.421** / 59.9 / 194.4 mm | **fails for no fault (+17 %, limit 10 %)**; holds for both masses |
| G5 | Mean height −56.7 / −169.8 mm | −56.7 / −169.5 mm | holds |
| G6 | Largest error 104 / 348 mm | 103.6 / 347.1 mm | holds |
| G7 | Largest tilt 16.9 / 16.9 / 17.8° | 16.9 / 16.9 / 17.9° | holds |
| G8 | Control kept | kept | holds |
| H1 | Drag 16.08 / 57.28 mm, within 5 % | 15.89 / 56.74 mm | holds |
| H2 | Lag 15.05 / 16.95 / 40.88 mm, within 10 % | 15.05 / 16.93 / 40.76 mm | holds |
| H3 | Delay 5.02 / 10.19 mm, within 10 % | 5.02 / 10.19 mm | holds |
| H4 | Ceiling active only for lag ×1.5 (16) and ×2 (40) | the same, 16 and 40 periods | holds |
| H5 | No other limit active | none; tilt at most 19.6° | holds |
| H6 | Control kept | kept | holds |
| H7 | The groups no longer separate by tracking cost | they do not | holds |
| H8 | 0.5 ms changes no paired RMS by more than 2 %, and no verdict | at most 0.3 % | holds |

### G4: why the no-fault error is larger than predicted

Found AFTER the flights (`phase4a2_stepping.py`). The registered number is not changed.

- **The model of the vehicle is right.** On the continuous plant, without MuJoCo's steps, the same flight has 0.3606 mm of RMS error. The prediction was 0.361 mm.
- **The difference is the simulator's stepping.** MuJoCo applies the thrust of the end of each step during the whole step, so thrust acts about half a step too early. At 1 ms this is a "delay" of −0.5 ms. On this flight a 10 ms delay costs 5.0 mm, so −0.5 ms costs 0.25 mm.
- **Test of that explanation.** The flown path differs from the continuous one by 0.2475 mm. After taking out −0.5 ms worth of the measured delay path, 0.0074 mm is left. It halves with the step: 0.124 mm at 0.5 ms, 0.062 mm at 0.25 ms.
- **What the prediction left out.** It applied the early thrust only to the *deviation* from the planned motion, not to the planned thrust itself. On the figure-8 the same omission is worth 0.019 mm, the simulator error already recorded there.
- **What it means.** Neither the controller nor any fault result is affected: the stepping is the same in both flights of a pair and cancels to within 0.3 %. The floor of this flight is reported as flown, 0.42 mm, with its simulator error of 0.25 mm beside it.

## 4. Reproducing

```bash
R="env -u PYTHONPATH OPENBLAS_NUM_THREADS=1 .venv313/bin/python"
$R experiments/phase4a2_circle.py predict
$R experiments/phase4a2_circle.py fly
$R experiments/phase4a2_stepping.py          # G4, after the flights
```
