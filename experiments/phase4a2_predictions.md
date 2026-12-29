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

## The margin in flight (written after part 1, before these flights)

**Question.** The delay limit, 23.02 ms, is computed for a drone standing still. Does it hold while flying, and with the thrust ceiling active?

**Method.** Two flights of the same plan with the same fault, one started 1 mm off. Their difference is a disturbance travelling along the flown path. If it dies out, the loop is stable there; if it grows, it is not. The rate is the slope of the logarithm of the RMS tilt difference over windows that repeat with the plan (`phase4a2_margin.py`). The prediction is the same pair in the linear prediction with limits, without MuJoCo.

**What to compare with.** MuJoCo at 1 ms makes thrust act 0.5 ms early, so its hover limit is 23.53 ms. The hover rates below are for that same step. Negative: dies out. In 1/s.

| Delay (ms) | Hover, no limit active | Figure-8, no fault | Tilted circle, no fault | Tilted circle, mass +10 % | Tilted circle, mass +20 % |
|---|---|---|---|---|---|
| 18 | −2.85 | −3.2 | −2.3 | −1.9 | −0.3 |
| 20 | −1.69 | −1.69 | −1.73 | −1.10 | −0.8 |
| 22 | −0.68 | −0.68 | −0.69 | −0.47 | +0.2, irregular |
| 23 | −0.23 | −0.22 | −0.23 | −0.24 | −0.1, irregular |
| 24 | +0.20 | +0.23 | +0.18 | −0.05 | +0.2, irregular |
| 26 | +0.98 | grows, lost at about 4.5 s | grows, lost between 7 and 12 s | +0.13, not lost in 20 s | +0.3, not lost in 20 s |

| # | Prediction | It fails if |
|---|---|---|
| M1 | **Without a fault the hover limit holds in flight**, on both flights: the disturbance dies out up to 23 ms and grows from 24 ms, at the hover rate. | a sign differs from the hover one, or a rate at 20 to 24 ms is off from the hover rate by more than 0.15 1/s |
| M2 | **Mass +10 % (ceiling touched):** dies out up to 22 ms, but more slowly than at hover; grows at 26 ms. | a sign at 18, 20, 22 or 26 ms differs, or the rate at 20 or 22 ms is off from this table by more than 0.3 1/s |
| M3 | **Mass +20 % (ceiling active for 40 % of the time):** dies out at 18 and 20 ms, at half the hover rate or less. At 22 ms, inside the hover limit, it does **not** die out at the hover rate. | 18 or 20 ms grows, or is faster than 0.6 of the hover rate; or 22 ms dies out at −0.53 1/s or faster |
| M4 | **With the ceiling active, being beyond the limit is not a quick crash:** with +10 and +20 % mass, 24 and 26 ms are not lost within 20 s. | one is lost |
| M5 | At 0.5 ms the signs without a fault are the same. | one differs |

M3 at 22 to 26 ms is the least certain: with a limit switching on and off, a small disturbance need not grow or shrink steadily.

## Part 2: the centre-of-mass offset (written before the grid flights)

**Already known.** The steady hover error was derived by hand first (entry 07, section 11). One hover run of the test suite, 0.5 mm on both axes, has confirmed it. No other offset flight has been made.

**Method.** The linear prediction with limits and exact force, plus the twist $-\mathbf r\times\mathbf F$, the inertia about the new centre and the lever terms (`phase4a2_grid.py predict`). Offsets along body x unless "diagonal". Paired interior RMS in mm; in brackets: periods with an active limit.

| Offset | Hover | Line | Circle | Figure-8 | Tilted circle | Delay margin left (ms) |
|---|---|---|---|---|---|---|
| 0.5 mm | 31.70 | 31.70 | 32.50 | 32.33 | 33.76 | 23.01 |
| 1 mm | 63.40 | 63.40 | 65.00 | 64.66 | 67.54 (ceiling 7) | 22.98 |
| 2 mm | 126.8 | 126.8 | 130.0 | 129.3 (tilt 12) | 136.6 (ceiling 31, tilt 75) | 22.85 |
| 3 mm | 190.2 | 190.2 | 198.6 (tilt 152) | 194.4 (tilt 45) | 215.1 (ceiling 137, tilt 226) | 22.62 |
| 1 mm diagonal | 63.48 | 63.48 | 65.09 | 64.78 | 67.77 (ceiling 17) | 22.95 |
| 2 mm diagonal | 127.0 | 127.0 | 130.2 | 129.6 | 139.9 (ceiling 120, tilt 2) | 22.73 |

| # | Prediction | It fails if |
|---|---|---|
| O1 | **Hover error as derived by hand**: 63.4 mm per mm forward, 63.6 mm per mm to the left, no height error. | a mean is off by more than 1 % |
| O2 | **Nearly the same offset on every gentle flight**: paired RMS as in the table. | off by more than 3 % |
| O3 | **Tilted circle** as in the table. | off by more than 5 % |
| O4 | **The tilt limit becomes active on gentle flights**: circle 3 mm, figure-8 2 and 3 mm, and nowhere else. The largest *flown* tilt hardly changes; it is the MPC's plan back to the path that reaches the limit. | another gentle flight has an active limit, one of these three has none, or a count is off by more than 25 periods |
| O5 | **On the tilted circle the ceiling is active from 1 mm, and the tilt limit from 2 mm.** | a limit listed for 2 or 3 mm along x or for the ceiling on the diagonal is missing, 0.5 mm has one, or a count above 100 is off by more than 20 % |
| O6 | **No margin is lost to speak of:** at least 22.6 ms is left, and no flight is lost. | a flight is lost |
| O7 | The 0.5 ms step changes no paired RMS by more than 1 %. | it does |

## Part 3: the four test-only faults (written before their only flights)

**No flight of these faults has been made here before this was written.** The severities come from an earlier quick pilot of the uncorrected MPC, outside this repository (decisions.md). They are flown once, at 1 ms, on the figure-8 and the tilted circle.

**Method.** As in part 2 (`phase4a2_heldout.py predict`). Paired interior RMS in mm; in brackets: periods at the ceiling, of 900.

| Fault | Figure-8 | Tilted circle | Mainly | Delay margin left (ms) |
|---|---|---|---|---|
| Wind 3.5 % | 31.86 | 38.33 | +y | 23.02 |
| Wind 7 % | 63.68 | 76.51 | +y | 23.02 |
| Gust 7 %, 1 Hz | 21.75 | 24.22 | swings along y | 23.02 |
| Battery 90 % | 59.60 | 68.33 (107) | height | 26.14 |
| Battery 80 % | 134.1 | 314.0 (379) | height | 29.52 |
| One rotor 95 % | 39.85 | 41.78 (17) | +x and +y | 23.83 |
| One rotor 90 % | 84.13 | 94.37 (107) | +x and +y | 24.65 |
| Inertia ×0.7 | 2.54 | 1.36 | – | **12.80** |
| Inertia ×1.3 | 2.60 | 1.37 | – | 30.58 |

| # | Prediction | It fails if |
|---|---|---|
| T1 | **Wind** as in the table. | an RMS is off by more than 5 % |
| T2 | **Battery** as in the table. At 80 % the tilted circle asks for more than the rotors can give, for 40 % of the flight. | off by more than 5 % (80 % on the tilted circle: 10 %) |
| T3 | **One weak rotor** as in the table. | off by more than 5 % |
| T4 | **Inertia** costs at most 3 mm, and more on the figure-8 than on the tilted circle, because the figure-8 turns more. | off by more than 15 % |
| T5 | **Ceiling:** active only for the battery and the weak rotor, and only on the tilted circle. | another flight has it, one of these four has none, or a count above 50 is off by more than 20 % |
| T6 | **No other limit** is active. The gust tilts the drone to about 22.4° on the figure-8, past the 20.05° limit of the plan ahead, but only in the present moment, which the MPC cannot change any more. | another limit is active |
| T7 | **No flight is lost**; the largest error is 0.55 m (battery 80 %, tilted circle). | one is lost |
| T8 | **Only inertia ×0.7 costs margin**, nearly half of it. A weak battery or rotor *adds* margin, because the loop gain falls. (Computed at hover; not a flight result.) | – |

T6 is the least certain: the gust comes close to the limit.
