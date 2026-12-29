# Phase 4A-2 results (2026-12-29)

No correction of any kind; the controller is frozen. Predictions, written before the flights: [`phase4a2_predictions.md`](phase4a2_predictions.md) and, for G1 to G8, [`phase4a_aggressive_predictions.md`](phase4a_aggressive_predictions.md).

**Status:** complete. Three predictions failed in part: **G4** (section 3), **M3** and **M4** (section 4). Each is explained in numbers, each cause is in the prediction, and no conclusion changes.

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

## 2. Do the faults still separate on this flight?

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

## 4. Does the hover margin hold in flight?

Two flights of the same plan and fault, one started 1 mm off. The rate says how fast their difference dies out (negative) or grows (positive), in 1/s. MuJoCo at 1 ms; its hover limit is 23.53 ms, because its steps act 0.5 ms early (23.02 ms in continuous time).

| Delay (ms) | Hover (linear, 1 ms step) | Figure-8, no fault | Tilted circle, no fault | Tilted circle, mass +10 % | Tilted circle, mass +20 % |
|---|---|---|---|---|---|
| 18 | −2.85 | −3.14 | −2.28 | −1.98 | −0.28 |
| 20 | −1.69 | −1.67 | −1.73 | −1.07 | −1.06 |
| 22 | −0.68 | −0.66 | −0.69 | −0.47 | 0.00 (irregular) |
| 23 | −0.23 | −0.20 | −0.23 | −0.26 | +0.16 (irregular) |
| 24 | +0.20 | +0.26 | +0.19 | −0.06 | +0.24 |
| 26 | +0.98 | grows, lost at 4.4 s | grows, lost at 7.3 s | +0.43 | +0.61 |
| Periods with an active limit | – | 0 up to 23 ms | 0 up to 23 ms | about 11 % up to 23 ms | about 42 % |

- **Without an active limit: yes, the hover margin may be quoted for flight.** On both flights the rate equals the hover rate within 0.06 1/s from 20 to 24 ms, and the sign changes between 23 and 24 ms. At 0.5 ms the result is the same.
- **With the thrust ceiling active: no.** With mass +20 % on the tilted circle a disturbance no longer dies out at 22 ms, which is inside the hover limit. At 21 ms it hardly does (−0.11 and −0.02 1/s). It dies out at every delay tried up to 20 ms. So about 2 to 3 ms of the margin is gone, and even at 18 ms the last part of the disturbance dies out ten times more slowly than at hover.
- **Why.** At the ceiling a rotor cannot give more. During those moments the feedback works with less authority, and what remains of a disturbance is not removed until the rotor leaves the limit.
- **Beyond the limit the ceiling also caps the growth.** With +20 % mass, 24 and 26 ms were not lost in 20 s. This is not safety: the drone oscillates, and with +10 % mass at 26 ms one of the two flights was lost.

| # | Prediction | Measured | Result |
|---|---|---|---|
| M1 | No fault: the hover limit holds in flight, rates within 0.15 1/s | within 0.06 1/s, all signs right | holds |
| M2 | Mass +10 %: dies out to 22 ms, grows at 26 ms; −1.10 and −0.47 1/s at 20 and 22 ms | −1.07 and −0.47 1/s | holds |
| M3 | Mass +20 %: at 18 and 20 ms at most 0.6 of the hover rate; not dying out at the hover rate at 22 ms | 18 ms: 0.10; **20 ms: 0.63**; 22 ms: 0.00 1/s | **failed in part** |
| M4 | Mass +10 and +20 %: 24 and 26 ms not lost in 20 s | **+10 % at 26 ms lost at 13.8 s** (17.8 s at 0.5 ms) | **failed in part** |
| M5 | Same signs at 0.5 ms without a fault | the same | holds |

**Why M3 and M4 failed** (`phase4a2_margin.py why`, after the flights). Both causes are in the predictions, which gave as certain what is not:
- *M3.* With a limit switching on and off, the rate is not a fixed number. At 19 to 20 ms it lies anywhere between −0.42 and −1.06 1/s, depending on 1 ms of delay or on the plant step. At 0.5 ms the failed point itself gives −0.78 1/s, half the hover rate. That it dies out more slowly than at hover holds in all of them.
- *M4.* The loss of this flight depends on the start: the same flight started 1 mm off is not lost in 20 s. The prediction itself loses control at 27 ms. Deep in saturation the outcome cannot be predicted, as F10 already found for the grid.
- No conclusion rests on either number.

## 5. The centre-of-mass offset (fifth training fault)

Derivation: [entry 07, section 11](../notebook/07_perturbation_models.md). Paired interior RMS in mm; in brackets: periods with an active limit.

| Offset | Hover | Line | Circle | Figure-8 | Tilted circle | Delay margin left (ms) |
|---|---|---|---|---|---|---|
| 0.5 mm forward | 31.70 | 31.70 | 32.50 | 32.33 | 33.77 | 23.01 |
| 1 mm forward | 63.40 | 63.40 | 65.01 | 64.67 | 67.55 (ceiling 7) | 22.98 |
| 2 mm forward | 126.8 | 126.8 | 130.0 | 129.4 (tilt 12) | 136.6 (ceiling 31, tilt 76) | 22.85 |
| 3 mm forward | 190.2 | 190.2 | 198.6 (tilt 152) | 194.4 (tilt 45) | 215.0 (ceiling 138, tilt 226) | 22.62 |
| 1 mm diagonal | 63.48 | 63.49 | 65.09 | 64.79 | 67.83 (ceiling 17) | 22.95 |
| 2 mm diagonal | 127.0 | 127.0 | 130.2 | 129.6 | 139.9 (ceiling 120, tilt 8) | 22.73 |

- **It is a constant sideways offset**, towards the side of the heavier end: 63 mm for every millimetre, on every gentle flight.
- **It takes almost no margin** (0.4 ms at 3 mm).
- **It brings the tilt limit into play on gentle flights**, which mass and lag do not. The drone hangs so far beside the path that the MPC's plan back to it reaches 20°.
- The 0.5 ms step changes no paired path by more than 0.25 mm.

| # | Prediction | Measured | Result |
|---|---|---|---|
| O1 | Hover: 63.4 mm per mm forward, 63.6 to the left, no height error | 63.40; diagonal (44.83, 44.95) per mm | holds |
| O2 | Gentle flights as tabled, within 3 % | within 0.02 % | holds |
| O3 | Tilted circle as tabled, within 5 % | within 0.1 % | holds |
| O4 | Tilt limit only at circle 3 mm (152), figure-8 2 mm (12) and 3 mm (45) | the same periods | holds |
| O5 | Tilted circle: ceiling from 1 mm (7 / 31 / 137; diagonal 17 / 120), tilt from 2 mm (75 / 226) | 7 / 31 / 138; 17 / 120; tilt 76 / 226 | holds |
| O6 | No flight lost | none | holds |
| O7 | 0.5 ms changes no paired RMS by more than 1 % | at most 0.06 % | holds |

## 6. The four test-only faults (baseline, flown once)

**Never used for training, tuning or a threshold.** The severities were chosen after a quick pilot of the uncorrected MPC; no learned model existed at that time ([decisions.md](../notebook/decisions.md), 2026-12-29). Definitions: entry 07, section 12. MuJoCo at 1 ms; not repeated at 0.5 ms, because they are flown only once.

| Fault | Figure-8, paired (predicted) mm | Tilted circle, paired (predicted) mm | Largest error, tilted circle (mm) | Periods at the ceiling, tilted circle, of 900 | Delay margin left (ms) |
|---|---|---|---|---|---|
| Wind 3.5 % | 31.93 (31.86) | 38.43 (38.33) | 55 | 0 | 23.02 |
| Wind 7 % | 63.83 (63.68) | 76.70 (76.51) | 110 | 0 | 23.02 |
| Gust 7 %, 1 Hz | 21.77 (21.75) | 24.04 (24.22) | 48 | 0 | 23.02 |
| Battery 90 % | 59.60 (59.60) | 68.23 (68.33) | 124 | 106 | 26.14 |
| Battery 80 % | 134.1 (134.1) | 314.1 (314.0) | 550 | 379 | 29.52 |
| One rotor 95 % | 39.85 (39.85) | 42.63 (41.78) | 59 | 16 | 23.83 |
| One rotor 90 % | 84.13 (84.13) | 96.09 (94.37) | 176 | 110 | 24.65 |
| Inertia ×0.7 | 2.55 (2.54) | 1.34 (1.36) | 2.0 | 0 | **12.80** |
| Inertia ×1.3 | 2.61 (2.60) | 1.35 (1.37) | 2.1 | 0 | 30.58 |

| # | Prediction | Measured | Result |
|---|---|---|---|
| T1 | Wind as tabled, within 5 % | within 0.8 % | holds |
| T2 | Battery as tabled, within 5 % (80 % on the tilted circle: 10 %) | within 0.2 % | holds |
| T3 | One weak rotor as tabled, within 5 % | within 2.0 % | holds |
| T4 | Inertia at most 3 mm, more on the figure-8; within 15 % | 2.6 and 1.3 mm, within 1.4 % | holds |
| T5 | Ceiling only for battery and weak rotor, only on the tilted circle (107 / 379 / 17 / 107) | 106 / 379 / 16 / 110 | holds |
| T6 | No other limit; the gust tilts to 22.4° on the figure-8 | none; 22.4° | holds |
| T7 | No flight lost, largest error 0.55 m | none; 0.550 m | holds |
| T8 | Margins as tabled; only inertia ×0.7 costs margin | computed, not flown | – |

**Not predicted:** one rotor at 90 % also turns the drone, by up to 5° of yaw on the figure-8 and **15° on the tilted circle**, because its reaction torque is missing too. The registered table had no yaw column.

## 7. The families

**How a fault is placed.** Two numbers from the flights and one from the linear loop:
- **Steady share**: the size of the *mean* paired error over its RMS. 1 is a constant offset; near 0 the error swings about zero.
- **Error at hover**: a push or a twist gives one, a changed response cannot.
- **Margin left** (23.02 ms without a fault).

| Fault | Steady share, gentle flights | Steady share, tilted circle | Error at hover | Margin left (ms) | Family from the data | Where we put it |
|---|---|---|---|---|---|---|
| Mass | 1.00 | 0.88–0.95 | 53–158 mm | 23.0 | **steady push** | fits |
| Drag | line 0.97–1.00; circle and figure-8 0.07–0.18 | 0.26–0.31 | 0 | 22.5–23.0 | **steady push only at constant velocity**; on curves a push that turns with the motion | **fits only in part** |
| Centre-of-mass offset | 1.00 | 0.96–0.97 | 32–190 mm | 22.6–23.0 | **steady twist** | fits |
| Motor lag | 0.11–0.42 | 0.18–0.26 | 0 | 4.5–23.3 | **changed response** | fits |
| Delay | 0.11–0.39 | 0.17 | 0 | 3.0–18.0 | **changed response** | fits |
| Wind, steady (test only) | 1.00 | 0.96 | 33 and 66 mm (by hand) | 23.0 | **steady push** | fits |
| Gust, 1 Hz (test only) | 0.08 | 0.26 | not flown | 23.0 | **fast** | fits; it is regular, not random |
| Weak battery (test only) | 1.00 | 0.86–0.94 | 58 and 131 mm (by hand) | 26.1–29.5 | **steady push and changed response** | two families |
| One weak rotor (test only) | 1.00 | 0.94–0.96 | 39 mm at 95 % (by hand) | 23.8–24.7 | **steady twist**, with a small push and a small change of response | mainly twist |
| Wrong inertia (test only) | 0.11–0.12 | 0.26–0.28 | 0 (by hand) | 12.8–30.6 | **changed response** | fits |

- **Push and twist look the same in the path.** Both give a constant offset. What separates them is how the drone gets there: a push makes it lean or run at another total thrust, a twist makes the rotors work unequally while it hovers level. This comes from the derivation, not from the path.
- **Drag does not fit one family.** It is zero at hover, constant on the straight line, and turns with the velocity on curves. Unlike the changed-response faults it costs almost no margin.
- **A weak battery fits two.** It gives a constant height offset like extra mass, and it also lowers the loop gain and the thrust ceiling.
- **We have no truly random fault.** The gust is the only fast one, and it is a sine wave.

![Tracking cost against margin, all nine faults](figures/phase4a2_main.svg)

**Do the faults separate?** On gentle flights they separate by tracking cost, on the tilted circle they do not. On the figure-8 every push, twist and gust costs at least 11 mm, and every changed-response fault at most 2.6 mm. On the tilted circle lag ×2 (41 mm) costs more than drag ×1, the 3.5 % wind (38 mm) and the gust. The combinations of phase 4A are not in this figure.


## 8. Reproducing

```bash
R="env -u PYTHONPATH OPENBLAS_NUM_THREADS=1 .venv313/bin/python"
$R experiments/phase4a2_circle.py predict
$R experiments/phase4a2_circle.py fly
$R experiments/phase4a2_stepping.py          # G4, after the flights
$R experiments/phase4a2_margin.py predict    # then: fly, and why (M3 and M4, after the flights)
$R experiments/phase4a2_grid.py predict      # then: fly
$R experiments/phase4a2_heldout.py predict   # "fly" refuses to run a second time
$R experiments/phase4a2_families.py
$R experiments/phase4a2_figures.py
```
