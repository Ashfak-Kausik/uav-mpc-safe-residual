# Phase 4B results: the oracle on the nonlinear plant (2026-12-29)

**The question (research question 1, first half).** If the correction were perfect, how much of each fault could be removed by moving the target only?

The controller is frozen. The corrections only shift its position target, are planned before the flight and never read the measured state. The test-only faults were not used. Definitions: [entry 08, sections 3 and 9](../notebook/08_reference_correction.md) and [decisions.md](../notebook/decisions.md), 2026-12-29. Predictions, written before the flights: [`phase4b_predictions.md`](phase4b_predictions.md). Every point: [`phase4b_points.md`](phase4b_points.md).

<!--ANSWERS-->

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

