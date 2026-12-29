# Phase 4B predictions: the oracle on the nonlinear plant

**Registered 2026-12-29, before any corrected flight in MuJoCo.** Not changed afterwards. The pass criteria are coded in [`phase4b_judge.py`](phase4b_judge.py), also written before the flights.

**Where the numbers come from.** The whole procedure (constant, oracle, 4 repeats) was run on the prediction model of Phase 4A: the linear loop with all limits and with the exact force on the vehicle (`phase4a_predict.py`, mode "force"). No MuJoCo flight was used. Command: `phase4b_main.py model`.

**One known gap is added by hand.** The model does not contain the simulator's early thrust that made G4 fail. It is worth 0.25 mm on the tilted circle, 0.019 mm on the figure-8 and 0.007 mm on the circle. The constant and the oracle cannot know it, so it is added to them (root of the sum of squares). The repeats see it in the flown path and remove it, so it is not added to the iterated oracle.

Interior RMS of the plain position error throughout, unless stated.

## Main predictions

| # | Prediction | Fails if |
|---|---|---|
| Q1 | Without correction, every flight is that of Phase 4A or 4A-2 | any stored RMS differs by more than 1e-9 mm |
| Q2 | **Constant**: as tabled | any point off by more than 10 % and 0.2 mm (hard points: 20 % and 0.2 mm) |
| Q3 | **Oracle**: as tabled | the same limits |
| Q4 | **Iterated oracle**: as tabled. Below 0.4 mm except on the hard points | off by more than 100 % and 0.3 mm (hard points: 25 % and 0.3 mm) |
| Q5 | **The oracle falls short** (leaves more than 10 % of the error) at 11 of 110 faulty points: figure-8 drag ×16; circle drag ×8 and ×16; tilted circle drag ×1 to ×16 and mass ×1.1, ×1.2, ×1.3 | any point is on the other side of 10 %. Two are close to the line: circle drag ×8 (10.4 %) and tilted circle mass ×1.1 (11.0 %) |
| Q6 | **Active limits**: periods as tabled, for none, constant and oracle | off by more than 20 % and 5 periods |
| Q7 | No reported flight loses control. Two of the 4 repeats for drag ×16 on the circle do, and are discarded | a reported flight is lost |
| Q8 | **No correction makes any flight worse** than no correction, on its own fault | any does |
| Q9 | **The constant is at least as good as the oracle** at 23 points: every mass and every offset on the figure-8 and the circle, and mass ×1.3 on the tilted circle. The oracle is better at the other 87 | any point on the other side |
| Q10 | Tilted circle, plain errors below 1 mm: the 0.5 ms step changes none by more than 0.25 mm | any does |

**Hard points** are those where a limit is active for long, or where the repeats do not converge in the model: circle drag ×16; tilted circle mass ×1.1, ×1.2, ×1.3, drag ×8, ×16, offset 3 mm and 2 mm diagonal.

## Where limits become active

- **At the start of every large correction.** The oracle may not act during the first 0.21 s, while a wrong mass already makes the drone fall. It then asks for up to 1.1 m of shift for a moment, to catch up. The rate limit and the box are active for about 5 to 15 periods. This lies before the scored part and costs nothing there.
- **For long** only on the hard points, on offsets of 2 mm and more (tilt limit), and on the tilted circle.
- **The oracle can also free a limit.** Lag ×1.5 and ×2 on the tilted circle touch the ceiling for 16 and 40 periods without a correction, and never with the oracle.
- **None at all** for any lag or delay with the oracle, on any flight.

## Where the oracle will fall short, and why

1. **The rotor ceiling: mass +10 to +30 % on the tilted circle.** No shift of the target creates thrust that the rotors do not have. The repeats barely help: 4.4, 69 and 245 mm stay.
2. **The tilt limit: drag ×16 on the circle.** 80 mm stay, 66 mm after the repeats.
3. **The linear loop is not the vehicle: drag ×1 to ×8 on the tilted circle.** 22 to 29 % stays with no limit, or almost none, active. Here the target *can* be moved well enough, but the linear loop does not say how. The repeats remove nearly all of it: 0.08 to 0.27 mm stay for ×1 to ×4.
4. **Both: drag ×16 on the tilted circle.** The oracle removes only 5 %, because it drives the rotors into the ceiling for 318 periods, where the uncorrected flight had none.
5. **λ keeps 1 % of every steady offset**: about 1 mm of 105 mm. That is why a plain constant beats the oracle for mass and offset on gentle flights.

## The registered numbers

Error in mm; the simulator's part is included as described above.

| Flight | Fault | None | Constant | Oracle | Iterated | Largest shift, oracle | Periods with an active limit: none / constant / oracle / iterated |
|---|---|---|---|---|---|---|---|
| figure8 | no fault | 0.0738 | 0.0737 | 0.02 | 0.000226 | 0 | 0 / 0 / 0 / 0 |
| figure8 | mass x0.8 | 107 | 0.589 | 1.07 | 0.15 | 804 | 0 / 0 / 10 / 10 |
| figure8 | mass x0.9 | 53.6 | 0.296 | 0.532 | 0.0921 | 403 | 0 / 0 / 4 / 7 |
| figure8 | mass x1.1 | 53.6 | 0.241 | 0.531 | 0.0868 | 393 | 0 / 0 / 5 / 7 |
| figure8 | mass x1.2 | 107 | 0.455 | 1.06 | 0.174 | 767 | 0 / 0 / 11 / 12 |
| figure8 | mass x1.3 | 161 | 0.649 | 1.59 | 0.237 | 1116 | 0 / 1 / 14 / 25 |
| figure8 | drag x1 | 11 | 10.9 | 0.451 | 0.0238 | 51 | 0 / 0 / 0 / 0 |
| figure8 | drag x2 | 21.1 | 20.9 | 0.911 | 0.0454 | 100 | 0 / 0 / 0 / 1 |
| figure8 | drag x4 | 38.7 | 38.5 | 2 | 0.0768 | 188 | 0 / 0 / 1 / 5 |
| figure8 | drag x8 | 66.6 | 66.4 | 5.44 | 0.102 | 334 | 0 / 0 / 6 / 9 |
| figure8 | drag x16 | 104 | 103 | 18.1 | 0.124 | 536 | 0 / 0 / 11 / 22 |
| figure8 | lag x0.3 | 1.58 | 1.56 | 0.0893 | 0.0109 | 12 | 0 / 0 / 0 / 0 |
| figure8 | lag x0.5 | 1.11 | 1.09 | 0.0613 | 0.00718 | 9 | 0 / 0 / 0 / 0 |
| figure8 | lag x0.7 | 0.647 | 0.637 | 0.0372 | 0.00393 | 6 | 0 / 0 / 0 / 0 |
| figure8 | lag x1.3 | 0.686 | 0.676 | 0.0419 | 0.00362 | 6 | 0 / 0 / 0 / 0 |
| figure8 | lag x1.5 | 1.09 | 1.08 | 0.0618 | 0.0059 | 11 | 0 / 0 / 0 / 0 |
| figure8 | lag x2 | 2.07 | 2.04 | 0.117 | 0.0166 | 22 | 0 / 0 / 0 / 0 |
| figure8 | delay 5 ms | 0.237 | 0.234 | 0.0243 | 0.00132 | 2 | 0 / 0 / 0 / 0 |
| figure8 | delay 10 ms | 0.429 | 0.423 | 0.0309 | 0.00256 | 3 | 0 / 0 / 0 / 0 |
| figure8 | delay 15 ms | 0.628 | 0.618 | 0.0386 | 0.00395 | 4 | 0 / 0 / 0 / 0 |
| figure8 | delay 20 ms | 0.833 | 0.82 | 0.0467 | 0.00507 | 6 | 0 / 0 / 0 / 0 |
| figure8 | offset 0.5 mm | 32.3 | 0.146 | 0.323 | 0.061 | 194 | 0 / 0 / 1 / 2 |
| figure8 | offset 1 mm | 64.7 | 0.266 | 0.647 | 0.126 | 388 | 0 / 0 / 2 / 8 |
| figure8 | offset 2 mm | 129 | 0.517 | 1.3 | 0.251 | 773 | 12 / 0 / 12 / 15 |
| figure8 | offset 3 mm | 194 | 1.37 | 2.39 | 0.35 | 1149 | 45 / 36 / 52 / 73 |
| figure8 | offset 1 mm diagonal | 64.8 | 0.279 | 0.669 | 0.136 | 386 | 0 / 0 / 5 / 8 |
| figure8 | offset 2 mm diagonal | 130 | 0.539 | 1.34 | 0.231 | 769 | 0 / 1 / 41 / 25 |
| circle | no fault | 0.0221 | 0.0218 | 0.00701 | 6.51e-06 | 0 | 0 / 0 / 0 / 0 |
| circle | mass x0.8 | 108 | 0.397 | 1.07 | 0.127 | 805 | 0 / 0 / 10 / 10 |
| circle | mass x0.9 | 53.9 | 0.209 | 0.534 | 0.0826 | 403 | 0 / 0 / 4 / 7 |
| circle | mass x1.1 | 53.9 | 0.208 | 0.531 | 0.0823 | 393 | 0 / 0 / 5 / 7 |
| circle | mass x1.2 | 108 | 0.438 | 1.06 | 0.177 | 767 | 0 / 0 / 12 / 13 |
| circle | mass x1.3 | 162 | 0.692 | 1.59 | 0.24 | 1117 | 0 / 1 / 14 / 24 |
| circle | drag x1 | 20.7 | 20.6 | 0.373 | 0.0507 | 140 | 0 / 0 / 1 / 2 |
| circle | drag x2 | 40.1 | 39.8 | 1.09 | 0.0931 | 272 | 0 / 0 / 3 / 10 |
| circle | drag x4 | 75.2 | 74.5 | 3.72 | 0.144 | 513 | 0 / 0 / 12 / 14 |
| circle | drag x8 | 133 | 131 | 13.9 | 0.197 | 911 | 0 / 0 / 14 / 19 |
| circle | drag x16 | 213 | 210 | 79.6 | 66.1 | 1461 | 0 / 0 / 672 / 715 |
| circle | lag x0.3 | 0.612 | 0.608 | 0.014 | 0.00168 | 2 | 0 / 0 / 0 / 0 |
| circle | lag x0.5 | 0.434 | 0.432 | 0.011 | 0.00111 | 1 | 0 / 0 / 0 / 0 |
| circle | lag x0.7 | 0.257 | 0.256 | 0.00861 | 0.000603 | 1 | 0 / 0 / 0 / 0 |
| circle | lag x1.3 | 0.277 | 0.276 | 0.00871 | 0.000313 | 1 | 0 / 0 / 0 / 0 |
| circle | lag x1.5 | 0.456 | 0.453 | 0.011 | 0.000419 | 1 | 0 / 0 / 0 / 0 |
| circle | lag x2 | 0.909 | 0.903 | 0.0181 | 0.00312 | 3 | 0 / 0 / 0 / 0 |
| circle | delay 5 ms | 0.0818 | 0.0812 | 0.00717 | 0.000131 | 0 | 0 / 0 / 0 / 0 |
| circle | delay 10 ms | 0.15 | 0.149 | 0.00757 | 0.000241 | 0 | 0 / 0 / 0 / 0 |
| circle | delay 15 ms | 0.22 | 0.219 | 0.00819 | 0.000343 | 1 | 0 / 0 / 0 / 0 |
| circle | delay 20 ms | 0.29 | 0.288 | 0.00896 | 0.000424 | 1 | 0 / 0 / 0 / 0 |
| circle | offset 0.5 mm | 32.5 | 0.138 | 0.328 | 0.0595 | 195 | 0 / 0 / 1 / 2 |
| circle | offset 1 mm | 65 | 0.276 | 0.655 | 0.123 | 389 | 0 / 0 / 2 / 6 |
| circle | offset 2 mm | 130 | 0.55 | 1.31 | 0.209 | 774 | 0 / 0 / 24 / 27 |
| circle | offset 3 mm | 199 | 5.48 | 7.75 | 0.264 | 1152 | 152 / 153 / 187 / 179 |
| circle | offset 1 mm diagonal | 65.1 | 0.273 | 0.655 | 0.135 | 387 | 0 / 0 / 5 / 9 |
| circle | offset 2 mm diagonal | 130 | 0.544 | 1.31 | 0.246 | 771 | 0 / 1 / 29 / 25 |
| tilted_circle | no fault | 0.439 | 0.434 | 0.25 | 0.00157 | 4 | 0 / 0 / 0 / 0 |
| tilted_circle | mass x0.8 | 113 | 29.2 | 1.24 | 0.0919 | 445 | 0 / 0 / 8 / 12 |
| tilted_circle | mass x0.9 | 56.5 | 14.8 | 0.648 | 0.0639 | 226 | 0 / 0 / 3 / 7 |
| tilted_circle | mass x1.1 | 60 | 19.4 | 6.64 | 4.39 | 214 | 54 / 54 / 36 / 49 |
| tilted_circle | mass x1.2 | 195 | 94 | 74.3 | 69.1 | 421 | 301 / 303 / 289 / 316 |
| tilted_circle | mass x1.3 | 450 | 234 | 259 | 245 | 615 | 493 / 515 / 446 / 481 |
| tilted_circle | drag x1 | 16.1 | 15.2 | 3.47 | 0.0758 | 61 | 0 / 0 / 0 / 1 |
| tilted_circle | drag x2 | 30.9 | 29.4 | 6.72 | 0.143 | 118 | 0 / 0 / 1 / 3 |
| tilted_circle | drag x4 | 57.3 | 54.9 | 13.1 | 0.265 | 221 | 0 / 0 / 2 / 7 |
| tilted_circle | drag x8 | 100 | 96.9 | 28.6 | 3.29 | 389 | 0 / 0 / 34 / 115 |
| tilted_circle | drag x16 | 160 | 156 | 152 | 107 | 618 | 0 / 0 / 328 / 463 |
| tilted_circle | lag x0.3 | 20.6 | 20.3 | 0.461 | 0.0214 | 54 | 0 / 0 / 0 / 0 |
| tilted_circle | lag x0.5 | 15 | 14.7 | 0.368 | 0.0139 | 38 | 0 / 0 / 0 / 0 |
| tilted_circle | lag x0.7 | 9.12 | 8.97 | 0.296 | 0.00776 | 23 | 0 / 0 / 0 / 0 |
| tilted_circle | lag x1.3 | 9.93 | 9.76 | 0.294 | 0.00798 | 25 | 0 / 0 / 0 / 0 |
| tilted_circle | lag x1.5 | 17.1 | 16.7 | 0.355 | 0.0153 | 40 | 16 / 16 / 0 / 0 |
| tilted_circle | lag x2 | 41 | 39.6 | 0.55 | 0.0598 | 81 | 40 / 40 / 0 / 1 |
| tilted_circle | delay 5 ms | 2.55 | 2.52 | 0.254 | 0.00285 | 7 | 0 / 0 / 0 / 0 |
| tilted_circle | delay 10 ms | 5.06 | 4.99 | 0.263 | 0.00552 | 13 | 0 / 0 / 0 / 0 |
| tilted_circle | delay 15 ms | 7.62 | 7.5 | 0.277 | 0.0081 | 20 | 0 / 0 / 0 / 0 |
| tilted_circle | delay 20 ms | 10.2 | 10.1 | 0.295 | 0.0105 | 26 | 0 / 0 / 0 / 0 |
| tilted_circle | offset 0.5 mm | 33.8 | 8.85 | 0.442 | 0.0225 | 108 | 0 / 0 / 4 / 7 |
| tilted_circle | offset 1 mm | 67.6 | 17.7 | 0.769 | 0.0447 | 216 | 7 / 8 / 13 / 15 |
| tilted_circle | offset 2 mm | 137 | 36.8 | 2.75 | 0.328 | 429 | 106 / 106 / 94 / 98 |
| tilted_circle | offset 3 mm | 215 | 63.5 | 12.5 | 5.15 | 639 | 345 / 316 / 246 / 257 |
| tilted_circle | offset 1 mm diagonal | 67.8 | 17.9 | 0.798 | 0.0477 | 215 | 17 / 18 / 24 / 25 |
| tilted_circle | offset 2 mm diagonal | 140 | 41.8 | 7.47 | 0.612 | 428 | 122 / 125 / 130 / 132 |
| figure8 | drag x1, lag x0.5 | 10.7 | 10.6 | 0.429 | 0.0349 | 47 | 0 / 0 / 0 / 0 |
| figure8 | drag x1, lag x0.5, delay 10 ms | 10.8 | 10.7 | 0.429 | 0.0315 | 48 | 0 / 0 / 0 / 0 |
| figure8 | drag x1, delay 10 ms | 11.2 | 11.1 | 0.466 | 0.0186 | 53 | 0 / 0 / 0 / 1 |
| figure8 | drag x1, delay 20 ms | 11.4 | 11.3 | 0.488 | 0.0178 | 54 | 0 / 0 / 0 / 1 |
| figure8 | drag x1, lag x1.5 | 11.4 | 11.3 | 0.504 | 0.0119 | 58 | 0 / 0 / 0 / 1 |
| figure8 | drag x1, lag x1.5, delay 10 ms | 11.6 | 11.5 | 0.536 | 0.0206 | 59 | 0 / 0 / 0 / 1 |
| figure8 | drag x1, lag x1.5, delay 20 ms | 11.8 | 11.6 | 0.581 | 0.0547 | 61 | 0 / 0 / 0 / 1 |
| figure8 | drag x4, lag x0.5 | 38.5 | 38.3 | 1.87 | 0.112 | 181 | 0 / 0 / 1 / 8 |
| figure8 | drag x4, lag x0.5, delay 10 ms | 38.6 | 38.4 | 1.89 | 0.102 | 183 | 0 / 0 / 1 / 5 |
| figure8 | drag x4, delay 10 ms | 38.9 | 38.6 | 2.05 | 0.0595 | 189 | 0 / 0 / 1 / 6 |
| figure8 | drag x4, delay 20 ms | 39 | 38.8 | 2.13 | 0.0484 | 189 | 0 / 0 / 1 / 23 |
| figure8 | drag x4, lag x1.5 | 39 | 38.8 | 2.19 | 0.0352 | 194 | 0 / 0 / 1 / 6 |
| figure8 | drag x4, lag x1.5, delay 10 ms | 39.1 | 38.9 | 2.29 | 0.0668 | 195 | 0 / 0 / 1 / 5 |
| figure8 | drag x4, lag x1.5, delay 20 ms | 39.2 | 39 | 2.41 | 0.191 | 201 | 0 / 0 / 1 / 5 |
| figure8 | mass x1.2, drag x1, lag x0.5 | 107 | 9.62 | 1.49 | 0.121 | 711 | 0 / 0 / 10 / 13 |
| figure8 | mass x1.2, drag x1, lag x0.5, delay 10 ms | 107 | 9.74 | 1.49 | 0.114 | 724 | 0 / 0 / 11 / 13 |
| figure8 | mass x1.2, drag x1 | 106 | 9.96 | 1.5 | 0.17 | 750 | 0 / 0 / 11 / 12 |
| figure8 | mass x1.2, drag x1, delay 10 ms | 106 | 10.1 | 1.51 | 0.164 | 769 | 0 / 0 / 11 / 13 |
| figure8 | mass x1.2, drag x1, delay 20 ms | 106 | 10.3 | 1.52 | 0.179 | 790 | 0 / 0 / 11 / 14 |
| figure8 | mass x1.2, drag x1, lag x1.5 | 106 | 10.4 | 1.58 | 0.275 | 778 | 0 / 0 / 12 / 15 |
| figure8 | mass x1.2, drag x1, lag x1.5, delay 10 ms | 106 | 10.5 | 1.59 | 0.288 | 798 | 0 / 0 / 12 / 17 |
| figure8 | mass x1.2, drag x1, lag x1.5, delay 20 ms | 106 | 10.7 | 1.6 | 0.294 | 817 | 0 / 0 / 12 / 17 |
| figure8 | mass x1.2, drag x4, lag x0.5 | 110 | 35.4 | 4.32 | 0.159 | 682 | 0 / 0 / 10 / 14 |
| figure8 | mass x1.2, drag x4, lag x0.5, delay 10 ms | 110 | 35.5 | 4.33 | 0.143 | 693 | 0 / 0 / 11 / 14 |
| figure8 | mass x1.2, drag x4 | 110 | 35.6 | 4.39 | 0.165 | 714 | 0 / 0 / 12 / 14 |
| figure8 | mass x1.2, drag x4, delay 10 ms | 110 | 35.7 | 4.42 | 0.159 | 730 | 0 / 0 / 12 / 14 |
| figure8 | mass x1.2, drag x4, delay 20 ms | 110 | 35.9 | 4.46 | 0.173 | 747 | 0 / 0 / 12 / 14 |
| figure8 | mass x1.2, drag x4, lag x1.5 | 110 | 35.9 | 4.51 | 0.244 | 741 | 0 / 0 / 13 / 16 |
| figure8 | mass x1.2, drag x4, lag x1.5, delay 10 ms | 110 | 36 | 4.57 | 0.247 | 758 | 0 / 0 / 12 / 17 |
| figure8 | mass x1.2, drag x4, lag x1.5, delay 20 ms | 110 | 36.1 | 4.63 | 0.299 | 777 | 0 / 0 / 13 / 19 |

---

# Stage 3: trust, wrong corrections, realizability, preview

**Registered 2026-12-29, before any flight of stage 3**, from the same model (`phase4b_extra.py model`, `phase4b_ratio.py expect`). One representative severity per fault: mass ×1.2, drag ×4, lag ×1.5, delay 20 ms, offset 1 mm. Always the plain oracle, not the iterated one. The simulator's early thrust is again added by root sum of squares to the numbers below when they are judged.

| # | Prediction | Fails if |
|---|---|---|
| R1 | **Best trust** among 0, 0.25, 0.5, 0.75, 1, 1.25: it is 1 in 9 of 10 cases. The exception is mass ×1.2 on the tilted circle, where 1.25 is better (52 against 74 mm), and 1.5 better still (43 mm) | another trust is best in any case |
| R2 | All errors as tabled | off by more than 10 % and 0.3 mm (mass on the tilted circle: 20 %) |
| R3 | **Wrong size.** 0.5 and 1.5 times leave about half of the error; 2 times is about as bad as no correction; the wrong sign doubles the error. Mass on the tilted circle is again different (0.68 / 0.22 / 0.39 / 1.69 of the error) | as R2 |
| R4 | **On a healthy drone** each correction does about as much damage as its fault did: 0.9 to 1.2 times. Mass on the tilted circle: 0.58 times | as R2 |
| R5 | **Realizability on the tilted circle**, 26 faults: 5 hits (mass ×1.1, ×1.2, ×1.3, drag ×8, ×16), **3 misses** (drag ×1, ×2, ×4), **4 false alarms** (offset 2 and 3 mm, 1 and 2 mm diagonal), 14 rightly silent | any fault in another group |
| R6 | **Preview.** With the 0.5 s of entry 08 (counted from the corrected sample) the loss is small: at most 0.3 mm extra, except mass (+2.2 mm on either flight) and lag on the tilted circle (+0.5 mm). Counted from the moment the MPC first reads the sample, it is much larger: about 15 mm stay for the offset and 12 mm for mass on the figure-8. Without any plan beyond the 0.5 s, the correction is worse than none for drag, lag and offset on the figure-8 and for the offset on the tilted circle | as R2 |
| R7 | No flight of stage 3 loses control | any does |

Errors in mm. "−1" is the wrong sign, "healthy" the correction of that fault on a drone without a fault. Preview: 50, 29 and 8 samples after the corrected one, see `phase4b_extra.py`.

| Flight | Fault | ×0 | ×0.25 | ×0.5 | ×0.75 | ×1 | ×1.25 | ×1.5 | ×2 | ×−1 | healthy | preview 50 | 29 | 8 |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| figure8 | mass x1.2 | 107 | 80.6 | 54.1 | 27.6 | 1.06 | 25.5 | 52 | 105 | 213 | 106 | 3.23 | 12.5 | 45.8 |
| figure8 | drag x4 | 38.7 | 29.3 | 19.8 | 10.3 | 2 | 9.17 | 18.6 | 37.8 | 76.7 | 45.6 | 1.99 | 7.01 | 44.2 |
| figure8 | lag x1.5 | 1.09 | 0.831 | 0.567 | 0.304 | 0.0588 | 0.234 | 0.497 | 1.03 | 2.15 | 1.07 | 0.0557 | 0.227 | 1.19 |
| figure8 | delay 20 ms | 0.832 | 0.633 | 0.433 | 0.233 | 0.0426 | 0.173 | 0.372 | 0.774 | 1.63 | 0.747 | 0.0594 | 0.141 | 0.474 |
| figure8 | offset 1 mm | 64.7 | 48.7 | 32.6 | 16.6 | 0.646 | 15.4 | 31.4 | 63.4 | 129 | 64 | 0.917 | 15.4 | 99.1 |
| tilted_circle | mass x1.2 | 195 | 163 | 132 | 102 | 74.3 | 51.9 | 43 | 76.4 | 328 | 112 | 76.5 | 60.9 | 112 |
| tilted_circle | drag x4 | 57.3 | 44 | 31.1 | 19.5 | 13.1 | 18.6 | 30.2 | 56.9 | 111 | 64.7 | 13.1 | 14.9 | 35.8 |
| tilted_circle | lag x1.5 | 17.1 | 12.8 | 8.55 | 4.4 | 0.252 | 3.91 | 8.06 | 16.4 | 35.1 | 15.6 | 0.742 | 2.35 | 8.53 |
| tilted_circle | delay 20 ms | 10.2 | 7.69 | 5.18 | 2.66 | 0.157 | 2.36 | 4.87 | 9.89 | 20.3 | 9.72 | 0.261 | 0.483 | 3.2 |
| tilted_circle | offset 1 mm | 67.6 | 50.8 | 34.1 | 17.4 | 0.727 | 16 | 32.7 | 66.1 | 134 | 66.8 | 0.953 | 15.4 | 105 |
