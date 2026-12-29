# Phase 4A-2 predictions, each part written before its own flights (2026-12-29)

The controller is frozen and does not know about any fault. "Paired" is the path with the fault minus the path without it, on the same plan. "Interior" leaves out the first 1.5 s and the last 1 s.

## Part 1: the tilted circle

G1 to G8 (no fault, mass +10 % and +20 %) stay as registered in [`phase4a_aggressive_predictions.md`](phase4a_aggressive_predictions.md). The flight is now in the configuration file, with the same plan to rounding.

New here: the drag, lag and delay subset. Same method: the linear prediction with limits, the simulator's 1 ms stepping and the exact force on the vehicle (`phase4a2_circle.py predict`).

| # | Fault | Paired RMS (mm) | Mean height error (mm) | Largest tilt (°) | Ceiling room (mN) | Periods at the ceiling, of 900 | It fails if |
|---|---|---|---|---|---|---|---|
| H1 | Drag ×1 | 16.08 | +0.31 | 15.5 | 6.8 | 0 | RMS off by more than 5 % |
| H1 | Drag ×4 | 57.28 | −1.50 | 12.3 | 9.8 | 0 | same |
| H2 | Lag ×0.5 | 15.05 | +1.05 | 16.5 | 9.8 | 0 | RMS off by more than 10 % |
| H2 | Lag ×1.5 | 16.95 | −1.53 | 17.4 | 0 | 16 | same |
| H2 | Lag ×2 | 40.88 | −7.18 | 19.7 | 0 | 40 | same |
| H3 | Delay 10 ms | 5.02 | −0.30 | 17.0 | 3.4 | 0 | RMS off by more than 10 % |
| H3 | Delay 20 ms | 10.19 | −0.56 | 17.1 | 1.6 | 0 | same |

| # | Statement | It fails if |
|---|---|---|
| H4 | **The ceiling becomes active for lag ×1.5 and ×2, and for no other fault of the subset.** A slow motor makes the drone sag, and the MPC asks for more thrust just where there is none left. | another fault has an active limit, or one of these two has none, or a count is off by more than 10 periods |
| H5 | No other limit (floor, rate, tilt, altitude) is active. | any is. The closest is the tilt with lag ×2: 19.7° against a limit of 20.05° |
| H6 | Control is kept in every flight. | one is lost |
| H7 | **The two groups no longer separate by tracking cost.** Lag ×2 costs more than drag ×1 (41 against 16 mm), and lag ×0.5 and ×1.5 about the same as drag ×1. | the largest lag or delay error is below the smallest drag error |
| H8 | The 0.5 ms step changes no paired RMS by more than 2 % and no verdict. | either |

**Why lag and delay should cost so much more here.** On the gentle flights the thrust hardly changes. Here it swings between 35 and 115 mN per rotor every 2 s, at up to 5 m/s² of vertical acceleration. A thrust that arrives late by $D$ is wrong by $D$ times its rate of change, straight on the height.
