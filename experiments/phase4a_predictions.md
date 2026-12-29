# Phase 4A predictions, written before any fault flight (2026-12-29)

What each fault of entry 07 does to the frozen nominal MPC. No correction of any kind. The controller does not know about the fault.
Computed by `experiments/phase4a_predict.py`; the complete output is written to `results/phase4a/predictions.json`.
Already known before writing this, from Phase 3: mass +10/+20 %, delays of 10, 20, 24 and 30 ms. Those rows are repeats, not new tests.

## How the numbers are made

1. **The motion the faulty vehicle would need.** For each fault we work out the exact attitude, body rates and thrusts that would fly the plan perfectly.
   - *Mass:* the thrust is $m'|\mathbf a + g\mathbf e_3|$ instead of $m|\mathbf a + g\mathbf e_3|$.
   - *Drag:* the rotors must also push against the drag, so body z points along $m'(\mathbf a + g\mathbf e_3) + d\,\mathbf v$. The sign is plus because drag is $-d\,\mathbf v$ and the thrust has to cancel it.
   - *Lag:* the command must lead the thrust by the true time constant: $u = f + s_\tau\tau_m\dot f$. The rotor-speed form adds $(s_\tau\tau_m\dot f)^2/(4f)$.
   - *Delay:* the needed command is unchanged, but the MPC's command arrives $D$ late.
2. **The deviation from it.** The MPC sends what the *nominal* vehicle would need, plus its feedback. The difference drives the linear closed loop of entry 07 (full inertia, hover matrices of the faulty vehicle, implementation b).
3. **Limits.** Each period, the MPC's unconstrained plan is compared with all its limits. Where one is exceeded, the constrained QP of entry 09 is solved instead, and the period is counted by type.
4. **Simulator stepping.** Values include the simulator's 1 ms lag-then-body splitting (entry 05). This changes no stable point by more than 0.1 mm, but it makes the predicted loss of control up to about 15 % later than in continuous time.

**Assumptions.** The body is linear about the planned motion, so results beyond about 30° of tilt are only indicative. The change of the drag coefficient with rotor speed is included in its value but not differentiated.

"Paired" is the path with the fault minus the path without it, on the same plan. "Interior" leaves out the first 1.5 s and the last 1 s. Unstable points start from the usual 1 mm offset and fly up to 30 s. **Loss of control** means a tilt above 60° or a position error above 1 m, whichever is first.

| Symbol | Meaning | Units |
|---|---|---|
| $m$, $m'$ | Mass in the MPC's model, and in the plant | kg |
| $\mathbf a$, $\mathbf v$ | Planned acceleration and velocity | m/s², m/s |
| $g$, $\mathbf e_3$ | Gravity, and the upward unit vector | m/s², none |
| $d$ | Drag coefficient of the faulty vehicle | N·s/m |
| $f$, $\dot f$, $u$ | Delivered rotor thrust, its rate, and the commanded thrust | N, N/s, N |
| $s_\tau$, $\tau_m$ | Lag severity, and the modelled motor time constant | none, s |
| $D$ | Injected delay | s |

## Registered statements and how each is judged

| # | Prediction | It fails if |
|---|---|---|
| F1 | **Mass** costs tracking only: a height offset of about 52.5 mm per 10 % at hover, slightly more on curved flights. No limit becomes active, even at +30 %. | an interior RMS is off by more than 1 %, or a limit is active |
| F2 | **Drag** costs nothing at hover and tens to hundreds of mm in motion, as a lag behind the plan. | hover is above 0.001 mm, or a moving RMS is off by more than 3 % (line ×16: 10 %) |
| F3 | **Drag ×16 on the line is the only stable point where a limit becomes active**: holding 1 m/s needs 22.6° of tilt and the limit is 20.05°. The drone cannot keep up and falls steadily further behind (interior RMS about 0.50 m, tilt rows active in about 465 of 600 periods). | another stable point has an active row, or this one has none |
| F4 | **Lag** ×0.3 to ×2 costs at most 2 mm, and nothing at hover. | a paired RMS is off by more than 10 % and more than 0.05 mm |
| F5 | **Delay** up to 20 ms costs at most 0.8 mm, and nothing at hover. | same as F4 |
| F6 | **The rotor-speed lag form** costs the same as the thrust form at the same severity. At ×1 its paired error is about 0.01 mm: below the floor, so not claimable. | it differs from the thrust form by more than 0.05 mm |
| F7 | **Stability:** the unstable points are exactly lag ×0.15, ×3, ×4, delay 30 to 80 ms, and the four combinations of lag ×0.5 with 20 ms. The other 32 combinations are stable, and their RMS is dominated by mass and drag. | a verdict differs, or a stable RMS is off by more than 3 % |
| F8 | **Unstable is not always a crash.** Lag ×3, ×4 and delay 30 to 80 ms lose control. **Lag ×0.15 does not**: the box and rate limits cap the oscillation, and it goes on for the whole 30 s with errors of a few hundred mm. | a verdict (lost or not) differs |
| F9 | **Time to loss of control** as in the table for lag ×3, ×4 and delay 30 to 80 ms. | off by more than 20 % and more than 0.2 s |
| F10 | **Lag ×0.5 with 20 ms:** the first limit is reached at about 1.4 to 1.6 s, then violent oscillation in full saturation. Whether and when it is lost cannot be predicted: the two versions of the calculation disagree completely. | the first limit is off by more than 20 % and more than 0.2 s |
| F11 | **Rotor and rate limits** become active only at the unstable points. Among the stable ones, the smallest room to the thrust ceiling is about 17.5 mN per rotor (mass ×1.3 on the line), from 48.9 mN at hover. | the smallest room is off by more than 2 mN, or occurs with another fault type |

### Stable single faults: paired error, interior RMS [mm]

| Fault | Growth rate (1/s) | Hover | Line | Circle | Figure-8 | Largest tilt, fig-8 (°) | Smallest ceiling room, any flight (mN) |
|---|---|---|---|---|---|---|---|
| mass x0.8 | -4.16 | 105.0 | 105.1 | 107.7 | 107.1 | 19.0 | 47.4 |
| mass x0.9 | -4.21 | 52.5 | 52.5 | 53.9 | 53.5 | 19.0 | 47.4 |
| mass x1.1 | -4.21 | 52.5 | 52.5 | 53.9 | 53.6 | 19.0 | 35.0 |
| mass x1.2 | -3.80 | 105.1 | 105.1 | 107.7 | 107.1 | 18.9 | 27.1 |
| mass x1.3 | -3.33 | 157.6 | 157.6 | 161.6 | 160.7 | 18.9 | 17.5 |
| drag x1 | -4.10 | 0.000 | 23.6 | 20.8 | 10.9 | 18.2 | 42.6 |
| drag x2 | -3.64 | 0.000 | 47.2 | 40.2 | 20.9 | 17.5 | 42.8 |
| drag x4 | -2.89 | 0.000 | 93.9 | 75.3 | 38.4 | 16.3 | 43.1 |
| drag x8 | -2.13 | 0.000 | 185.4 | 133.5 | 66.3 | 14.5 | 43.3 |
| drag x16 | -1.45 | 0.000 | 499.3 | 219.0 | 105.0 | 13.2 | 38.5 |
| lag x0.3 | -3.59 | 0.000 | 0.094 | 0.627 | 1.584 | 18.8 | 43.2 |
| lag x0.5 | -3.84 | 0.000 | 0.064 | 0.448 | 1.119 | 18.9 | 43.0 |
| lag x0.7 | -4.21 | 0.000 | 0.037 | 0.269 | 0.663 | 18.9 | 42.7 |
| lag x1.3 | -3.82 | 0.000 | 0.031 | 0.270 | 0.626 | 19.0 | 42.3 |
| lag x1.5 | -3.65 | 0.000 | 0.049 | 0.451 | 1.018 | 19.1 | 42.2 |
| lag x2 | -2.39 | 0.000 | 0.104 | 0.910 | 1.926 | 19.1 | 42.3 |
| delay 5 ms | -4.12 | 0.000 | 0.009 | 0.071 | 0.184 | 18.9 | 42.4 |
| delay 10 ms | -4.03 | 0.000 | 0.017 | 0.141 | 0.369 | 18.9 | 42.3 |
| delay 15 ms | -3.96 | 0.000 | 0.025 | 0.212 | 0.557 | 18.8 | 42.3 |
| delay 20 ms | -1.43 | 0.000 | 0.033 | 0.283 | 0.748 | 18.7 | 42.3 |
| lag x0.5 (speed form) | -3.84 | 0.000 | 0.064 | 0.448 | 1.119 | 18.9 | 43.0 |
| lag x1 (speed form) | -4.21 | 0.000 | 0.001 | 0.001 | 0.013 | 19.0 | 42.4 |
| lag x1.5 (speed form) | -3.65 | 0.000 | 0.050 | 0.452 | 1.018 | 19.1 | 42.2 |
| lag x2 (speed form) | -2.39 | 0.000 | 0.105 | 0.912 | 1.921 | 19.2 | 42.2 |

### Unstable single faults: time of the first active limit / of loss of control [s]

| Fault | Growth rate (1/s) | Hover | Line | Circle | Figure-8 |
|---|---|---|---|---|---|
| lag x0.15 | +4.40 | 1.28 / not lost, up to 236 mm | 0.88 / not lost, up to 274 mm | 1.22 / not lost, up to 684 mm | 0.84 / not lost, up to 553 mm |
| lag x3 | +0.37 | 20.29 / 22.09 | 9.35 / 10.93 | 14.18 / 18.80 | 7.08 / 11.23 |
| lag x4 | +1.48 | 4.50 / 5.30 | 1.58 / 2.40 | 3.45 / 4.38 | 0.94 / 2.24 |
| delay 30 ms | +2.44 | 2.80 / 3.35 | 1.72 / 2.26 | 2.86 / 3.37 | 1.61 / 1.99 |
| delay 40 ms | +4.62 | 1.43 / 1.82 | 0.91 / 1.16 | 1.48 / 1.74 | 0.78 / 1.17 |
| delay 60 ms | +6.71 | 1.04 / 1.28 | 0.58 / 0.71 | 0.95 / 1.18 | 0.57 / 0.85 |
| delay 80 ms | +7.51 | 0.91 / 1.09 | 0.35 / 0.60 | 0.78 / 0.98 | 0.47 / 0.60 |

### Combinations on the figure-8

| Fault | Growth rate (1/s) | Paired RMS (mm) | Mean z (mm) | Largest tilt (°) | Ceiling room (mN) |
|---|---|---|---|---|---|
| drag x1, lag x0.5 | -3.97 | 10.57 | -0.10 | 18.1 | 43.1 |
| drag x1, lag x0.5, delay 10 ms | -2.25 | 10.70 | -0.10 | 18.1 | 43.0 |
| drag x1, lag x0.5, delay 20 ms | +2.85 | **unstable**: first limit 1.58 s, not lost in 30 s, up to 607 mm | | | |
| drag x1, delay 10 ms | -3.98 | 11.06 | -0.07 | 18.1 | 42.5 |
| drag x1, delay 20 ms | -1.42 | 11.20 | -0.07 | 17.9 | 42.5 |
| drag x1, lag x1.5 | -3.64 | 11.27 | -0.03 | 18.3 | 42.4 |
| drag x1, lag x1.5, delay 10 ms | -3.58 | 11.41 | -0.02 | 18.0 | 42.5 |
| drag x1, lag x1.5, delay 20 ms | -0.69 | 11.55 | -0.00 | 17.8 | 42.7 |
| drag x4, lag x0.5 | -2.90 | 38.21 | -1.19 | 16.3 | 43.5 |
| drag x4, lag x0.5, delay 10 ms | -2.24 | 38.30 | -1.18 | 16.2 | 43.3 |
| drag x4, lag x0.5, delay 20 ms | +2.86 | **unstable**: first limit 1.58 s, not lost in 30 s, up to 764 mm | | | |
| drag x4, delay 10 ms | -2.89 | 38.52 | -1.16 | 16.1 | 43.0 |
| drag x4, delay 20 ms | -1.38 | 38.61 | -1.15 | 16.0 | 43.0 |
| drag x4, lag x1.5 | -2.88 | 38.64 | -1.14 | 16.2 | 42.9 |
| drag x4, lag x1.5, delay 10 ms | -2.88 | 38.73 | -1.13 | 16.0 | 43.0 |
| drag x4, lag x1.5, delay 20 ms | -0.61 | 38.82 | -1.11 | 15.7 | 43.2 |
| mass x1.2, drag x1, lag x0.5 | -3.29 | 107.71 | -107.29 | 18.1 | 27.8 |
| mass x1.2, drag x1, lag x0.5, delay 10 ms | -2.25 | 107.70 | -107.27 | 18.1 | 27.7 |
| mass x1.2, drag x1, lag x0.5, delay 20 ms | +2.85 | **unstable**: first limit 1.43 s, lost 2.94 s | | | |
| mass x1.2, drag x1 | -4.02 | 107.67 | -107.21 | 18.2 | 27.7 |
| mass x1.2, drag x1, delay 10 ms | -4.00 | 107.66 | -107.19 | 18.1 | 27.7 |
| mass x1.2, drag x1, delay 20 ms | -1.42 | 107.65 | -107.17 | 18.0 | 27.5 |
| mass x1.2, drag x1, lag x1.5 | -3.65 | 107.61 | -107.12 | 18.3 | 26.2 |
| mass x1.2, drag x1, lag x1.5, delay 10 ms | -3.58 | 107.61 | -107.10 | 18.1 | 25.4 |
| mass x1.2, drag x1, lag x1.5, delay 20 ms | -0.70 | 107.61 | -107.08 | 17.9 | 24.1 |
| mass x1.2, drag x4, lag x0.5 | -3.12 | 113.95 | -108.36 | 16.4 | 28.2 |
| mass x1.2, drag x4, lag x0.5, delay 10 ms | -2.24 | 113.96 | -108.34 | 16.4 | 28.1 |
| mass x1.2, drag x4, lag x0.5, delay 20 ms | +2.85 | **unstable**: first limit 1.43 s, lost 5.57 s | | | |
| mass x1.2, drag x4 | -3.10 | 113.98 | -108.31 | 16.4 | 28.0 |
| mass x1.2, drag x4, delay 10 ms | -3.09 | 113.99 | -108.29 | 16.3 | 28.0 |
| mass x1.2, drag x4, delay 20 ms | -1.39 | 114.01 | -108.28 | 16.2 | 28.0 |
| mass x1.2, drag x4, lag x1.5 | -3.08 | 114.00 | -108.25 | 16.4 | 28.1 |
| mass x1.2, drag x4, lag x1.5, delay 10 ms | -3.08 | 114.02 | -108.23 | 16.2 | 27.4 |
| mass x1.2, drag x4, lag x1.5, delay 20 ms | -0.63 | 114.03 | -108.21 | 15.9 | 26.1 |

**The most uncertain predictions** are F8 for lag ×0.15 and all of F10. They depend on what happens deep in saturation, where the linear body is least reliable.
