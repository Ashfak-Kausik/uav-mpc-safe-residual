# Phase 4A results: what each fault does to the frozen nominal MPC (2026-12-29)

No correction of any kind. The controller is frozen and does not know about the faults. 158 faulty points in MuJoCo, each at a 1 ms and a 0.5 ms plant step: 126 stable, 32 unstable.

- Every point: [`phase4a_points.md`](phase4a_points.md). Registered predictions, not changed since the flights: [`phase4a_predictions.md`](phase4a_predictions.md).
- **Paired error**: the path with the fault minus the path without it. All RMS values leave out the first 1.5 s and the last 1 s.
- **No-fault floor**: hover 0, line 0.0012, circle 0.019, figure-8 0.065 mm. An effect is claimed only if it is clearly larger than the floor and the simulator error (decision of 2026-12-29).

## 1. Summary

| Fault (stable points) | Paired error, line (mm) | Circle (mm) | Figure-8 (mm) | Figure-8, in floors | Hover (mm) | Delay margin left (ms) | Active limits | Smallest ceiling room (mN) |
|---|---|---|---|---|---|---|---|---|
| Mass ×0.8 to ×1.3 | 52.5–157.6 | 53.9–161.6 | 53.6–160.7 | 820–2470 | 52.5–157.6 | 23.02 | none | 17.5 |
| Drag ×1 to ×16 | 23.6–517.9 | 20.7–214.6 | 11.0–103.8 | 170–1600 | 0 | 22.54–22.99 | tilt, only line ×16 | 37.8 |
| Lag ×0.3 to ×2 | 0.031–0.112 | 0.26–0.89 | 0.65–2.05 | 10–32 | 0 | 4.50–23.26 | none | 41.9 |
| Delay 5 to 20 ms | 0.009–0.032 | 0.07–0.28 | 0.19–0.79 | 3–12 | 0 | 3.02–18.02 | none | 42.2 |
| Combinations (32 of 36) | – | – | 10.7–109.9 | 160–1690 | – | 1.83–23.00 | none | 24.2 |
| *No fault* | *0* | *0* | *0* | – | *0* | *23.02* | *none* | *42.5* |

**Unstable points** (started from a 1 mm offset, up to 30 s):

| Fault | Outcome |
|---|---|
| Lag ×3 | Lost after 10 to 21 s |
| Lag ×4 | Lost after 2.3 to 5.1 s |
| Delay 30 / 40 / 60 / 80 ms | Lost after 2.0–3.4 / 1.2–1.8 / 0.7–1.3 / 0.6–1.1 s |
| Lag ×0.15 | Not lost in 30 s. The rotor and rate limits hold it in a violent oscillation, up to 0.23 m (hover) and 0.90 m (circle) off |
| Lag ×0.5 with 20 ms (four combinations) | Rotor limits reached after 1.4 to 1.6 s. What happens then is not predictable (section 4) |

**The rotor-speed form of the lag** costs the same as the thrust form, within 0.02 mm at every severity. At ×1 the difference between the two forms is 0.001 to 0.014 mm: not above the floor on any flight, so not claimed.

![Tracking cost against stability margin](figures/phase4a_main.svg)

## 2. The three questions

### Which faults cost tracking, which cost stability margin, and which cost both?

The margin is the extra injected delay the loop can still take with the fault present, computed the same way for every point (`phase4a_margin.py`: linear loop at hover, full inertia, continuous time). Twelve hover flights just inside and just outside six of these margins settle or grow as computed.

- **Mass and drag cost tracking, and almost no margin.** On the figure-8 they cost 11 to 161 mm. Mass leaves the whole 23.02 ms, and even drag ×16 takes only 0.48 ms.
- **Delay and motor lag cost margin, and little tracking on the gentle flights of the grid.** There they cost at most 2.05 mm, but leave as little as 3.0 ms (20 ms of delay) and 4.5 ms (lag ×0.3).
- **No single fault costs much of both. The combinations do**: they take the tracking cost of their mass and drag, and the margin cost of their lag and delay.

**On gentle flights they separate by tracking cost, on the tilted circle they do not** ([`phase4a2_results.md`](phase4a2_results.md)). On every moving flight of this grid there is a gap. On the figure-8 it lies between 2.05 mm (lag ×2) and 11.0 mm (drag ×1). Three more limits of that statement:
- **Not every lag error costs margin.** Lag ×1.3 leaves 23.26 ms, slightly more than no fault, and ×1.5 leaves 22.14 ms. The large losses come from a faster motor (×0.3 to ×0.7) and from ×2.
- **For the delay fault the margin cost is partly built in.** The margin is itself measured in delay, so $D$ ms of delay uses up exactly $D$ ms of it.
- **"Little tracking on the gentle flights of the grid" is not "none".** Lag and delay errors are 3 to 32 times the floor on the figure-8, so they are real effects. Nothing here says that they stay small on a faster flight.

### Does saturation occur on these flights?

**The rotor and rate limits: never at a stable point.** The tightest is mass ×1.3 on the line, with 17.5 mN per rotor left to the ceiling (48.9 mN at hover). **The tilt limit: at one point**, drag ×16 on the line, active in 468 of 600 periods. Holding 1 m/s there needs 22.6° and the limit is 20.05°, so the drone falls steadily behind. All unstable points reach the rotor and rate limits.

These flights therefore cannot test the saturation mechanism of research question 1. A more aggressive flight, `tilted_circle`, is proposed from the plan only and its predictions are registered in [`phase4a_aggressive_predictions.md`](phase4a_aggressive_predictions.md). It was flown afterwards: [`phase4a2_results.md`](phase4a2_results.md).

### How much error is there for a correction to remove?

| Fault | Error to remove on the figure-8 | Compared with the 0.065 mm floor | On hover |
|---|---|---|---|
| Mass | 54 to 161 mm | 820 to 2470 times | the same offset |
| Drag | 11 to 104 mm | 170 to 1600 times | nothing |
| Lag | 0.65 to 2.05 mm | 10 to 32 times | nothing |
| Delay | 0.19 to 0.79 mm | 3 to 12 times | nothing |

- For mass and drag almost the whole error is there to be removed.
- For lag and delay there is at most 2 mm to gain on the gentle flights of the grid, while the margin is already reduced. This is the case where a correction that reacts to the state has the least to win and the most to lose.
- This is the most that *could* be removed. How much a correction *does* remove is a question for the oracle.

## 3. One figure per fault

![Mass](figures/phase4a_mass.svg)

![Drag](figures/phase4a_drag.svg)

![Motor lag](figures/phase4a_lag.svg)

![Injected delay](figures/phase4a_delay.svg)

## 4. Half-step simulator check

The whole grid was repeated with a 0.5 ms plant step (`phase4a_halfstep.py`), including the eight F7 points and lag ×0.15.

| Point | Paired error, 1 ms (mm) | 0.5 ms (mm) | Change of the paired path (mm) |
|---|---|---|---|
| Mass ×1.3, figure-8 | 160.742 | 160.741 | 0.004 |
| Drag ×16, line (worst stable point) | 517.932 | 517.868 | 0.067 |
| Lag ×0.3, figure-8 (next to the lower lag limit) | 1.6137 | 1.6137 | 0.003 |
| Lag ×2, figure-8 (next to the upper lag limit) | 2.0508 | 2.0517 | 0.009 |
| Rotor-speed lag ×2, figure-8 | 2.0342 | 2.0350 | 0.009 |
| Delay 20 ms, figure-8 (next to the delay limit) | 0.7891 | 0.7899 | 0.003 |
| Drag ×4 + lag ×1.5 + 20 ms (smallest margin) | 39.151 | 39.150 | 0.008 |
| Eight F7 points, mass ×1.2 + drag ×4 | 109.804–109.912 | 109.804–109.912 | 0.004–0.008 |

| Unstable point | 1 ms | 0.5 ms |
|---|---|---|
| Lag ×0.15, hover / line / circle / figure-8 | not lost; up to 229 / 253 / 900 / 514 mm | not lost; up to 246 / 257 / 969 / 557 mm |
| Lag ×3, hover / line / circle / figure-8 | lost at 21.4 / 10.2 / 17.9 / 10.0 s | 20.3 / 9.7 / 17.1 / 9.3 s |
| Delay 30 ms, hover / line / circle / figure-8 | lost at 3.36 / 2.27 / 3.38 / 1.99 s | 3.23 / 2.29 / 3.27 / 1.99 s |
| Drag ×1 + lag ×0.5 + 20 ms | lost at 3.48 s | 3.55 s |
| **Drag ×4 + lag ×0.5 + 20 ms** | **not lost in 30 s** | **lost at 7.74 s** |
| Mass ×1.2 + drag ×1 + lag ×0.5 + 20 ms | lost at 2.78 s | 2.69 s |
| Mass ×1.2 + drag ×4 + lag ×0.5 + 20 ms | lost at 12.52 s | 5.92 s |

| Conclusion | Survives? |
|---|---|
| Which points are stable (126) and unstable (32) | yes, all |
| Tracking cost of every stable point | yes: at most 1.7 % and 0.07 mm of change |
| On the gentle flights of the grid the faults separate by tracking cost | yes: the gap is about a thousand times larger than the change |
| No rotor or rate limit at a stable point; tilt limit only at drag ×16 on the line | yes |
| F7 failed in part, at the same eight points; all other predictions hold | yes |
| Lag ×3, ×4 and delay from 30 ms lose control | yes; the times move by up to 1.1 s |
| Lag ×0.15 is unstable but not lost within 30 s | yes, but on the circle it comes within 31 mm of the 1 m limit that counts as lost. It is not safe there |
| **Whether and when lag ×0.5 with 20 ms is lost cannot be predicted (F10)** | yes, and confirmed: one outcome and one time change completely with the step. No outcome or time of these four points is a result |

## 5. Predictions against measurements

| # | Prediction | Measured | Result |
|---|---|---|---|
| F1 | Mass: about 52.5 mm per 10 %, no active limit | 52.5 to 53.9 mm per 10 %, none | holds |
| F2 | Drag: 0 at hover, tens to hundreds of mm in motion | 0; 11 to 518 mm | holds |
| F3 | Drag ×16 on the line is the only stable point with an active limit | tilt, 468 of 600 periods (465 predicted) | holds |
| F4 | Lag ×0.3 to ×2: at most 2 mm (on the gentle flights of the grid) | at most 2.05 mm | holds |
| F5 | Delay to 20 ms: at most 0.8 mm (on the gentle flights of the grid) | at most 0.79 mm | holds |
| F6 | The rotor-speed form costs the same as the thrust form | within 0.02 mm | holds |
| F7 | 32 of 36 combinations stable; RMS within 3 % | verdicts right; 8 RMS values up to 3.7 % off | **failed in part** |
| F8 | Lag ×0.15 does not crash; ×3, ×4 and delay from 30 ms do | as predicted | holds |
| F9 | Time to loss of control within 20 % or 0.2 s | as predicted | holds |
| F10 | Lag ×0.5 with 20 ms: first limit at 1.4 to 1.6 s, the rest unpredictable | 1.43 to 1.58 s; outcome changes with the step | holds |
| F11 | Smallest ceiling room 17.5 mN, mass ×1.3 on the line | 17.5 mN, the same point | holds |

### F7: failed in part

- **What held.** All 36 verdicts (stable or unstable) of the combinations.
- **What failed.** The eight stable combinations of mass ×1.2 with drag ×4 have an interior RMS of 109.8 to 109.9 mm. The prediction was 113.9 to 114.0 mm, up to 3.7 % off. The registered limit was 3 %.
- **Why.** The prediction is linear about hover, where a tilt error only pushes sideways. On a flight that is already tilted, a tilt error also changes the lift. Drag makes the drone lean less than the plan needs, so it loses less lift and flies about 4.4 mm higher than predicted.
- **The added term was found AFTER the flights** (`phase4a_residual.py`). It turns the planned thrust with the vehicle's actual tilt. With it, the eight points are within 0.15 %. It explains the failure. It is not a prediction, and the registered numbers do not use it.
- **The term makes drag ×16 worse**: the RMS error of the prediction grows from 3.6 to 7.4 % on the line, from 2.1 to 6.3 % on the circle and from 1.2 to 4.9 % on the figure-8.
- **Why it makes drag ×16 worse** (`phase4a_drag16.py`, also after the flights). The registered calculation had two errors that partly cancelled. The second: it took the drag at the planned velocity and tilt, but at ×16 the drone flies slower and leans differently. With the drag at the actual velocity, tilt and rotor speeds, the prediction is within 0.8 % on the circle and 0.13 % on the figure-8.
- **Known limit.** The line at ×16 stays 3.8 % off even then. There the tilt limit is active for most of the flight, and the prediction still treats the rotation as linear.

| Interior RMS (mm) | Flown | Registered | + actual tilt | + actual tilt, thrust and drag |
|---|---|---|---|---|
| Mass ×1.2 + drag ×4, figure-8 | 109.86 | 113.98 (+3.8 %) | 110.01 (+0.1 %) | 109.89 (+0.03 %) |
| Drag ×16, line | 517.9 | 499.3 (−3.6 %) | 556.2 (+7.4 %) | 498.2 (−3.8 %) |
| Drag ×16, circle | 214.6 | 219.0 (+2.1 %) | 228.2 (+6.3 %) | 212.9 (−0.8 %) |
| Drag ×16, figure-8 | 103.7 | 105.0 (+1.2 %) | 108.9 (+4.9 %) | 103.6 (−0.1 %) |

An independent simulation by the user, with separate drag code, agrees with the flights on 13 points, including the first two rows (109.9 mm, and 519 mm against 517.9 mm here).

## 6. Solve times

Not measured. On 2026-12-29 another job was using 12 of the 16 cores during the whole phase, so `phase3_period.py` was not run. The notes that call the Phase 3b solve times unreliable stay valid, and the frozen controller has still not been timed on an idle CPU.

## 7. Reproducing

```bash
R="env -u PYTHONPATH OPENBLAS_NUM_THREADS=1 .venv313/bin/python"
$R experiments/phase4a_predict.py            # registered predictions
$R experiments/phase4a_flights.py 4 1        # the grid at 1 ms (about 4 min on 4 cores), then: 4 0.5
$R experiments/phase4a_judge.py 1            # F1 to F11
$R experiments/phase4a_residual.py           # F7, after the flights
$R experiments/phase4a_drag16.py             # drag x16, after the flights
$R experiments/phase4a_margin.py check
$R experiments/phase4a_halfstep.py
$R experiments/phase4a_tables.py
$R experiments/phase4a_figures.py
$R experiments/phase4a_aggressive.py         # candidates for the next flight, plan only
```
