# Phase 4B results: the oracle on the nonlinear plant (2026-12-29)

**The question (research question 1, first half).** If the correction were perfect, how much of each fault could be removed by moving the target only?

The controller is frozen. The corrections only shift its position target, are planned before the flight and never read the measured state. The test-only faults were not used. Definitions: [entry 08, sections 3 and 9](../notebook/08_reference_correction.md) and [decisions.md](../notebook/decisions.md), 2026-12-29. Predictions, written before the flights: [`phase4b_predictions.md`](phase4b_predictions.md). Every point: [`phase4b_points.md`](phase4b_points.md).

## Answers

**Which faults can be removed by moving the target?** All five, as long as thrust is left. On the two gentle flights the oracle leaves about 1 % of a mass or offset error (4 % for the 3 mm offset on the circle), 1 to 8 % of lag and delay, and 2 to 18 % of drag; the worst case is drag ×16 on the circle (39 %), where the tilt limit is active. The iterated oracle comes down to 0.36 mm or less everywhere else there. **What cannot be removed is missing thrust:** on the tilted circle, mass +20 % keeps at least 69 of 194 mm, mass +30 % at least 234 of 451 mm and drag ×16 at least 113 of 160 mm with every correction tried.

**Where is a constant shift already enough, so that learning adds nothing?** For mass and centre-of-mass offset on the gentle flights: all 22 points. The constant leaves 0.4 to 0.5 % (up to 2.8 % for the 3 mm offset) and beats the oracle each time. For lag and delay on the circle, and for delay on the figure-8, there is less than 1 mm to gain at all.

**Where does the oracle clearly beat the constant?** It leaves less than half the constant's error, and at least 1 mm less, at 67 of 108 points: drag on every flight (except ×16 on the tilted circle), all 30 combinations, larger lag errors on the figure-8, and on the tilted circle nearly everything: 23 of 26 faults, including mass and offset. This is where a learned correction has something to gain.

**Does a perfect correction ever make a flight worse?** No. None of the three corrections made any of the 108 faulty points worse. Saturation takes away the *benefit* (drag ×16 on the tilted circle: 160 to 155 mm) but did not turn it into harm. Two things that are not perfect do harm: a correction with the wrong sign or for a fault that is not there (section 5), and one planned with too little preview (section 7). Pushing the target harder can also cost control: two of the repeats for drag ×16 on the circle were lost. They were discarded.

**What this says about research question 1.** *"Drag changes little" is wrong:* drag costs 11 to 215 mm, and moving the target removes 82 to 98 % of it on the gentle flights (61 % for ×16 on the circle). *"Mass is corrected at any trust level"* holds only in part: the error shrinks in proportion to the trust, and on the thrust ceiling most of it can stay. That the harm under lag and delay comes from *loop gain* is **not tested yet**. A correction planned before the flight closes no loop, and it did no harm there. That fits the hypothesis but does not prove it. Phase 4C tests it.

## 1. The main table

**Position error left, interior RMS in mm: none / constant / oracle / iterated oracle.** MuJoCo at 1 ms. The interior leaves out the first 1.5 s and the last 1 s. \* = a limit (rotor, rate or tilt) was active in the interior.

| Fault | Figure-8 | Circle | Tilted circle |
|---|---|---|---|
| mass ×0.8 | 107 / 0.58 / 1.06 / 0.15 | 108 / 0.40 / 1.07 / 0.13 | 113 / 29.2 / 1.24 / 0.092 |
| mass ×0.9 | 53.6 / 0.29 / 0.53 / 0.092 | 53.9 / 0.21 / 0.53 / 0.083 | 56.5 / 14.8 / 0.65 / 0.064 |
| mass ×1.1 | 53.6 / 0.25 / 0.53 / 0.087 | 53.9 / 0.21 / 0.53 / 0.082 | 59.9\* / 19.3\* / 6.49\* / 4.40\* |
| mass ×1.2 | 107 / 0.46 / 1.06 / 0.17 | 108 / 0.44 / 1.06 / 0.18 | 194\* / 93.8\* / 73.9\* / 69.1\* |
| mass ×1.3 | 161 / 0.66 / 1.59 / 0.24 | 162 / 0.69 / 1.59 / 0.24 | 451\* / 234\* / 259\* / 244\* |
| drag ×1 | 11.0 / 10.9 / 0.45 / 0.024 | 20.7 / 20.5 / 0.37 / 0.051 | 16.1 / 15.3 / 3.33 / 0.067 |
| drag ×2 | 21.0 / 20.9 / 0.90 / 0.045 | 40.1 / 39.7 / 1.09 / 0.093 | 30.7 / 29.4 / 6.43 / 0.13 |
| drag ×4 | 38.7 / 38.4 / 1.98 / 0.076 | 75.1 / 74.4 / 3.73 / 0.14 | 56.9 / 54.9 / 12.6 / 0.23 |
| drag ×8 | 66.5 / 66.3 / 5.42 / 0.10 | 133 / 132 / 14.0 / 0.21 | 99.6 / 97.0 / 28.2\* / 3.52\* |
| drag ×16 | 104 / 104 / 18.3 / 0.12 | 215 / 211 / 84.4\* / 71.4\* | 160 / 157 / 155\* / 113\* |
| lag ×0.3 | 1.60 / 1.58 / 0.10 / 0.011 | 0.62 / 0.61 / 0.018 / 0.002 | 20.8 / 20.5 / 0.61 / 0.022 |
| lag ×0.5 | 1.13 / 1.11 / 0.071 / 0.007 | 0.44 / 0.44 / 0.015 / 0.001 | 15.2 / 14.9 / 0.50 / 0.014 |
| lag ×0.7 | 0.66 / 0.65 / 0.045 / 0.004 | 0.26 / 0.26 / 0.011 / 0.001 | 9.36 / 9.20 / 0.39 / 0.008 |
| lag ×1.3 | 0.67 / 0.66 / 0.033 / 0.004 | 0.27 / 0.27 / 0.004 / 0.000 | 9.69 / 9.52 / 0.13 / 0.006 |
| lag ×1.5 | 1.08 / 1.06 / 0.054 / 0.006 | 0.45 / 0.44 / 0.005 / 0.000 | 16.8\* / 16.5\* / 0.11 / 0.013 |
| lag ×2 | 2.06 / 2.02 / 0.11 / 0.017 | 0.90 / 0.89 / 0.013 / 0.003 | 40.7\* / 39.3\* / 0.28 / 0.051 |
| delay 5 ms | 0.22 / 0.21 / 0.016 / 0.001 | 0.074 / 0.074 / 0.006 / 0.000 | 2.30 / 2.26 / 0.21 / 0.002 |
| delay 10 ms | 0.41 / 0.40 / 0.019 / 0.002 | 0.14 / 0.14 / 0.005 / 0.000 | 4.81 / 4.73 / 0.18 / 0.005 |
| delay 15 ms | 0.61 / 0.60 / 0.025 / 0.004 | 0.21 / 0.21 / 0.004 / 0.000 | 7.36 / 7.25 / 0.14 / 0.007 |
| delay 20 ms | 0.81 / 0.80 / 0.033 / 0.005 | 0.28 / 0.28 / 0.004 / 0.000 | 9.96 / 9.81 / 0.11 / 0.009 |
| offset 0.5 mm | 32.3 / 0.14 / 0.32 / 0.061 | 32.5 / 0.14 / 0.33 / 0.060 | 33.8 / 8.85 / 0.42 / 0.022 |
| offset 1 mm | 64.7 / 0.26 / 0.65 / 0.13 | 65.0 / 0.27 / 0.66 / 0.12 | 67.5 / 17.7 / 0.74 / 0.044 |
| offset 2 mm | 129 / 0.51 / 1.30 / 0.25 | 130 / 0.55 / 1.32 / 0.21 | 137\* / 36.7\* / 2.63\* / 0.34\* |
| offset 3 mm | 194 / 1.35 / 2.39 / 0.35 | 199\* / 5.48\* / 7.77\* / 0.26\* | 215\* / 63.0\* / 12.2\* / 5.16\* |
| offset 1 mm diagonal | 64.8 / 0.27 / 0.67 / 0.14 | 65.1 / 0.27 / 0.66 / 0.14 | 67.8\* / 17.8\* / 0.77\* / 0.048\* |
| offset 2 mm diagonal | 130 / 0.53 / 1.34 / 0.23 | 130 / 0.54 / 1.32 / 0.25 | 140\* / 41.7\* / 7.48\* / 0.62\* |
| *No fault* | 0.065 / 0.065 / 0.018 / 0.000 | 0.019 / 0.019 / 0.007 / 0.000 | 0.42 / 0.42 / 0.25 / 0.002 |
| **Stable combinations, figure-8** (with lag ×0.5 to ×1.5 and 0 to 20 ms; 8 each) | | | |
| drag ×1 | 10.6–11.7 / 10.6–11.6 / 0.42–0.58 / 0.012–0.057 | – | – |
| drag ×4 | 38.4–39.1 / 38.2–38.9 / 1.84–2.39 / 0.035–0.20 | – | – |
| mass ×1.2 and drag ×1 | 106–107 / 9.6–10.6 / 1.48–1.59 / 0.11–0.29 | – | – |
| mass ×1.2 and drag ×4 | 110 / 35–36 / 4.3–4.6 / 0.14–0.30 | – | – |

- **No-fault floor** (error without any fault): 0.065 mm on the figure-8, 0.019 on the circle, 0.42 on the tilted circle. The simulator error is 0.019, 0.007 and 0.25 mm. **Nothing below these numbers is a result.** The iterated oracle goes below them because it also learns the simulator's own stepping error (section 3).
- **No reported flight lost control**, and no correction made its own fault's flight worse.
- 111 different points were flown: 26 single faults and "no fault" on three flights, and 30 combinations. Two of the 32 stable combinations are the single faults drag ×1 and ×4.

![Error left with each correction](figures/phase4b_main.svg)

## 2. What the table says

- **Mass and centre-of-mass offset: a constant shift is enough on gentle flights.** It leaves at most 0.7 mm of up to 199 mm (offset 3 mm: 1.4 and 5.5 mm). It is *better* than the oracle there, because λ makes the oracle leave 1 % of every steady offset.
- **On the tilted circle a constant is not enough even for mass and offset.** The thrust swings, so a wrong mass gives an error that swings too. The constant leaves about 26 % for a light drone and a small offset, where the oracle leaves 1 %.
- **Drag, lag and delay: a constant does nothing** (0.2 to 5 % removed). The oracle removes 82 to 96 % on the figure-8 (least for drag ×16).
- **The ceiling cannot be corrected away.** Mass +20 % on the tilted circle: 194 mm without, 74 mm with the oracle, 69 mm with the iterated one. Rotor thrust is missing, not a better target.
- **The oracle leaves 21 to 28 % of the drag error on the tilted circle although no limit, or almost none, is active.** The repeats bring drag ×1 to ×4 from 3 to 13 mm down to 0.07 to 0.23 mm. So it *can* be removed by moving the target. The linear loop just does not know how.
- **The oracle can free a limit.** Lag ×2 on the tilted circle touches the ceiling for 22 interior periods without a correction, and never with the oracle.
- **The iterated oracle is not an optimum.** For mass +30 % on the tilted circle the best constant (234 mm) beats it (244 mm).

**Lag and delay as paired results** (path with the fault and the correction, minus the path without either; mm). The iterated oracle cannot go below the floor here, because it also removes the no-fault error, and the difference counts that as a change:

| Fault | Figure-8: none / oracle | removed | Circle: none / oracle | removed | Tilted circle: none / oracle | removed |
|---|---|---|---|---|---|---|
| Lag ×0.3 | 1.61 / 0.15 | 91 % | 0.62 / 0.03 | 95 % | 20.7 / 0.60 | 97 % |
| Lag ×0.5 | 1.14 / 0.12 | 89 % | 0.44 / 0.03 | 94 % | 15.0 / 0.51 | 97 % |
| Lag ×0.7 | 0.68 / 0.10 | 86 % | 0.26 / 0.02 | 91 % | 9.21 / 0.44 | 95 % |
| Lag ×1.3 | 0.65 / 0.05 | 92 % | 0.27 / 0.02 | 93 % | 9.82 / 0.33 | 97 % |
| Lag ×1.5 | 1.06 / 0.06 | 94 % | 0.44 / 0.02 | 95 % | 16.9 / 0.34 | 98 % |
| Lag ×2 | 2.05 / 0.12 | 94 % | 0.89 / 0.02 | 97 % | 40.8 / 0.46 | 99 % |
| Delay 5 ms | 0.19 / 0.06 | 70 % | 0.07 / 0.02 | 71 % | 2.49 / 0.35 | 86 % |
| Delay 10 ms | 0.39 / 0.05 | 87 % | 0.14 / 0.02 | 86 % | 5.02 / 0.35 | 93 % |
| Delay 15 ms | 0.59 / 0.05 | 92 % | 0.21 / 0.02 | 91 % | 7.59 / 0.36 | 95 % |
| Delay 20 ms | 0.79 / 0.05 | 94 % | 0.28 / 0.02 | 93 % | 10.2 / 0.36 | 96 % |

Everything the oracle leaves in this table is at or near the floor.

## 3. How to read the small numbers and the large shifts

- **Plain errors below 1 mm on the tilted circle were flown again at 0.5 ms** (38 flights, in [`phase4b_points.md`](phase4b_points.md)). The iterated oracle then leaves about 0.12 to 0.17 mm where it left 0.002 to 0.13 mm at 1 ms (more for drag ×4 and the larger offsets). It had learned the stepping of the 1 ms simulator. **Read its errors on this flight as "about 0.1 mm or a little more", not as the 1 ms numbers.**
- **The largest shifts come at the end of the flight**, up to 1.5 m for the oracle and 3.9 m for the iterated one. The definition of entry 08 allows no correction during the last 0.5 s, so the last corrected sample has to push for all of them. This is after the interior ends. Within it the shift is about as large as the error it removes (115 mm for the 107 mm of mass +20 % on the figure-8), and larger where a limit is active (up to 0.4 m for the oracle and 1.2 m for the iterated one).
- **It is also why limits are active in many flights with an oracle**: for up to 44 periods after 8 s. On the figure-8, no limit is active in the interior for any fault or correction.
- **The repeats.** Of the 4 repeats for each of the 111 points, those that did not lower the error were discarded. For drag ×16 on the circle two repeats lost control; neither is reported.

## 4. Predictions of stage 2 against the flights

| # | Prediction | Flown | Result |
|---|---|---|---|
| Q1 | Without correction, identical to Phase 4A | identical at all 100 points with a stored value | holds |
| Q2 | Constant, as tabled | 110 of 111 points | **failed at one point**: tilted circle, delay 5 ms: 2.52 predicted, 2.26 flown |
| Q3 | Oracle, as tabled | 109 of 111 points | **failed at two points**: tilted circle, lag ×1.5: 0.36 predicted, 0.11 flown; lag ×2: 0.55 predicted, 0.28 flown |
| Q4 | Iterated oracle, as tabled | all points | holds |
| Q5 | The oracle falls short at 11 points | the same 11 | holds |
| Q6 | Periods with an active limit | all 333 | holds |
| Q7 | No reported flight lost; two repeats of drag ×16 on the circle are | the same two | holds |
| Q8 | No correction makes its own flight worse | none | holds |
| Q9 | The constant is as good as the oracle at 23 points | the same 23 | holds |
| Q10 | 0.5 ms changes no small error by more than 0.25 mm | at most 0.13 mm | holds |

**Why Q2 and Q3 failed** (`phase4b_why.py`, after the flights). The cause is in the prediction. The simulator's early thrust (G4) was added as an *independent* error, by root sum of squares. It is not independent: it is a fixed path, the same in every flight, and acts like a delay of −0.5 ms. It therefore *cancels* part of a real delay. Added as that path, taken from the two no-fault flights and with nothing fitted, the three predictions become 2.263, 0.093 and 0.283 mm, against 2.262, 0.112 and 0.281 flown. No conclusion changes: the flown errors are smaller than predicted.

**Two statements in the text of the predictions were wrong:**
- *"The largest shift comes at the start of the flight."* It comes at the **end**, at 8.49 s, in 96 of 111 flights (section 3). The number of periods was right, their place was not.
- *"11 of 110 faulty points", "the other 87".* There are 108 different faulty points, because drag ×1 and ×4 were counted twice. The other 85.

## 5. Trust, and corrections of the wrong size

Error left in mm when the oracle is multiplied by a trust factor. The last column flies the correction of the fault on a **healthy** drone.

| Flight | Fault | 0 | 0.25 | 0.5 | 0.75 | **1** | 1.25 | 1.5 | 2 | wrong sign | healthy drone |
|---|---|---|---|---|---|---|---|---|---|---|---|
| Figure-8 | mass ×1.2 | 107 | 80.6 | 54.1 | 27.6 | **1.06** | 25.5 | 52.0 | 105 | 213 | 106 |
| | drag ×4 | 38.7 | 29.2 | 19.7 | 10.3 | **1.98** | 9.19 | 18.6 | 37.7 | 76.5 | 45.5 |
| | lag ×1.5 | 1.08 | 0.81 | 0.55 | 0.29 | **0.05** | 0.25 | 0.51 | 1.05 | 2.13 | 1.09 |
| | delay 20 ms | 0.81 | 0.61 | 0.41 | 0.21 | **0.03** | 0.19 | 0.39 | 0.79 | 1.61 | 0.77 |
| | offset 1 mm | 64.7 | 48.7 | 32.7 | 16.6 | **0.65** | 15.4 | 31.4 | 63.4 | 129 | 64.0 |
| Tilted circle | mass ×1.2 | 194 | 162 | 131 | 101 | 73.9 | **51.6** | 42.9 | 76.6 | 328 | 112 |
| | drag ×4 | 56.9 | 43.7 | 30.8 | 19.0 | **12.6** | 18.5 | 30.2 | 57.0 | 111 | 64.4 |
| | lag ×1.5 | 16.8 | 12.5 | 8.30 | 4.15 | **0.11** | 4.16 | 8.31 | 16.6 | 34.8 | 15.8 |
| | delay 20 ms | 9.96 | 7.44 | 4.93 | 2.41 | **0.11** | 2.61 | 5.13 | 10.1 | 20.1 | 9.97 |
| | offset 1 mm | 67.5 | 50.8 | 34.1 | 17.4 | **0.74** | 16.0 | 32.7 | 66.2 | 134 | 66.9 |

- **The best trust on the grid 0 to 1.25 is 1 in 9 of 10 cases.** Half the trust leaves half the error.
- **The exception is mass +20 % on the tilted circle: 1.25 is better (52 against 74 mm), and 1.5 better still (43 mm).** The ceiling is active there. The drone sags in the part of the circle that needs the most thrust. At trust 1 it is still 48 mm too low on average; a larger shift lifts it in the parts where thrust is left, and at 1.5 it is 10 mm too high on average. This balances high against low; it does not recover thrust.
- **Up to twice the right size, a correction does no real harm**: 2 times leaves about the error of no correction (at most 2 % more), and much less on the ceiling. **The wrong sign doubles the error** (1.7 to 2.1 times).
- **On a healthy drone a correction does about the damage its fault did** (0.9 to 1.2 times; mass on the tilted circle 0.6). A residual that sees a fault that is not there costs as much as the fault.
- No flight lost control. These corrections are planned before the flight. What a correction does that *reads the state* is Phase 4C.

## 6. Does the realizability ratio warn before the oracle falls short?

Tilted circle, 26 faults. *Alarm*: the ratio of entry 09 is below 1 in the scored part. *Falls short*: the oracle leaves more than 10 % of the uncorrected error. Both were fixed before the first evaluation, and nothing was tuned.

| | Oracle falls short | Oracle does not |
|---|---|---|
| **Alarm** | **6 hits**: mass ×1.1, ×1.2, ×1.3, drag ×4, ×8, ×16 | **8 false alarms**: mass ×0.8, ×0.9, all six offsets |
| **No alarm** | **2 misses**: drag ×1, ×2 | **10 rightly silent**: all lag and delay |

**As an alarm for this purpose the ratio is poor.** Eight of its 14 alarms are false.

- **In all 6 hits the alarm comes before the shortfall**: the first alarm of the flight is at 0 to 1.36 s, the first error above 10 % at 1.5 to 1.83 s. The error is only judged from 1.5 s on, so the lead time itself means little.
- **The two misses are not about limits.** The oracle falls short on drag because its linear loop is wrong, with no limit active. The ratio cannot see that. The hit at drag ×4 is luck of the same kind: no limit is active in the corrected flight in the scored part.
- **The false alarms have one cause.** The ratio starts from the problem *without* the correction, at the state the drone has now. In a flight that is already corrected, taking the correction away means a sudden jump back, by about 110 mm for mass −20 %. *That* problem hits a limit. The corrected one does not. **Whenever the uncorrected problem had an active limit, the ratio was below 1, without exception.** While it had none, the alarm agreed with the limits of the corrected problem in every period.

**This matters for the hard layer (Phase 6).** A bound on trust built directly on this ratio would hold back corrections that are harmless, as for a light drone or an offset. It is an open question, and nothing was changed here.

## 7. How much plan does the oracle need?

Error left in mm. The oracle may use the plan only up to the given time after the sample it corrects.

| Flight | Fault | no correction | whole plan | 0.5 s after the corrected sample | 0.5 s after the MPC first reads that sample | nothing beyond that 0.5 s window (0.08 s) |
|---|---|---|---|---|---|---|
| Figure-8 | mass ×1.2 | 107 | 1.06 | 3.24 | 12.5 | 45.8 |
| | drag ×4 | 38.7 | 1.98 | 1.97 | 7.03 | **44.1** |
| | lag ×1.5 | 1.08 | 0.05 | 0.05 | 0.24 | **1.19** |
| | delay 20 ms | 0.81 | 0.03 | 0.05 | 0.15 | 0.46 |
| | offset 1 mm | 64.7 | 0.65 | 0.92 | 15.4 | **99.1** |
| Tilted circle | mass ×1.2 | 194 | 73.9 | 76.1 | 60.5 | 112 |
| | drag ×4 | 56.9 | 12.6 | 12.7 | 14.6 | 34.8 |
| | lag ×1.5 | 16.8 | 0.11 | 0.57 | 2.61 | 8.33 |
| | delay 20 ms | 9.96 | 0.11 | 0.13 | 0.72 | 2.98 |
| | offset 1 mm | 67.5 | 0.74 | 1.03 | 15.5 | **105** |

- **With 0.5 s of plan after the corrected sample (the definition of entry 08) almost nothing is lost:** at most 0.5 mm, and 2.3 mm for mass.
- **How the 0.5 s are counted matters.** Counted from the moment the MPC first reads the sample, about 15 mm stay for the offset on both flights. (Mass on the tilted circle even improves, from 74 to 60 mm: on the ceiling the full oracle is not the best correction, as section 5 shows.)
- **With too little plan a correction can be worse than none** (bold): four of ten cases.

## 8. Predictions of stage 3 against the flights

| # | Prediction | Flown | Result |
|---|---|---|---|
| R1 | Best trust is 1 in 9 of 10 cases; not for mass ×1.2 on the tilted circle | the same | holds |
| R2 | Errors at each trust | 60 of 60 | holds |
| R3 | Wrong size and wrong sign | 40 of 40 | holds |
| R4 | On a healthy drone | 10 of 10 | holds |
| R5 | Ratio: 5 hits, 3 misses, 4 false alarms, 14 silent | 6, 2, 8, 10 | **failed at 5 of 26 faults**: mass ×0.8, ×0.9, offset 0.5 and 1 mm (false alarms, silence predicted) and drag ×4 (hit, miss predicted) |
| R6 | Preview | 30 of 30 | holds |
| R7 | No flight lost | none of 140 | holds |

**Why R5 failed** (`phase4b_ratio_why.py`, after the flights). The forecast took "a limit is active in the corrected flight" for "ratio below 1". That is only the same thing while the problem without the correction is free of limits (0 exceptions). All alarms of the five failed faults come from periods where it is not free (305, 6, 350, 5 and 77 periods). The cause is in the prediction, not in the controller, the plant or the ratio. The conclusion that the ratio is a poor alarm for a shortfall was already in the prediction (3 misses, 4 false alarms) and gets stronger.

## 9. Limits of these results

- The faults are known exactly, constant, and present from the start. There is no wind, no sensor noise and no truly random fault.
- The interior leaves out the start and the end, where the largest shifts lie.
- The iterated oracle is a best estimate. On the ceiling it is beaten by a constant in one case.
- One vehicle, one simulator, three flights. Trust, wrong corrections and preview were flown for one severity of each fault.
