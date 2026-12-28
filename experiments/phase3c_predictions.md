# Phase 3c predictions: the exact rigid-body feedforward

2026-12-29, written before any controller code of this phase. Derivation: notebook entry 08, section 8. Numbers: `predict_flight` in `notebook/checks/exactff08.py`. If one fails, work stops before the next step and the failure is explained.

**Circle fade-in, from the plan only.** Planned tilt in three measures (|a|/g; exact angle; largest of roll and pitch): 2.5 s 19.5 / 18.8 / 19.3 deg; 2.75 s 17.8 / 17.2 / 17.3; **3.0 s 16.3 / 15.8 / 15.3**. The shortest quarter second at or below 17 deg in all three is **3.0 s**.

**E1. Tracking** (interior RMS, mm; accepted range):

| Setting | Figure-8 | Circle, 3.0 s | Line | Step | Hover |
|---|---|---|---|---|---|
| off | 10.8 (10.2 to 11.4) | 13.9 (13.2 to 14.7) | 0.056 | 0.096 | 0 |
| lift | 2.6 (2.3 to 2.9) | 3.5 (3.1 to 3.9) | 0.032 | 0.096 | 0 |
| exact_diag | 0.42 (0.35 to 0.50) | 0.23 (0.18 to 0.30) | 0.031 | 0.096 | 0 |
| exact_full | 0.06 (0.03 to 0.15) | 0.02 (0.01 to 0.08) | below 0.01 | 0.096 | 0 |

The step has no planned derivatives, so no setting can change it.

**E2. Paired cost of a delay of 10 / 20 ms** (interior RMS, mm; accept 10 %, or 20 % for `off`):

| Setting | Figure-8 | Circle, 3.0 s |
|---|---|---|
| off | 0.40 / 0.83 | 0.15 / 0.29 |
| lift, exact_diag, exact_full | 0.39 / 0.80 | 0.14 / 0.28 |

The calculation leaves out products of deviations (thrust error times tilt). They matter for `off`, whose deviations are large: Phase 3b measured 0.34 / 0.71 there. For the three others they should not.

**E3. Mass +10 % / +20 %**, mean z error (mm; accept 1 mm):

| | Hover | Figure-8 | Circle |
|---|---|---|---|
| off | -52.54 / -105.07 | -63.8 / -117.4 | -67.2 / -121.1 |
| the three others | the same | -53.6 / -107.1 | -53.9 / -107.8 |

**E4. The feedback is unchanged:** same gain, closed-loop matrix, delay limit (23.02 ms), loop gains and gamma-bar (16.58) at all four settings; +0.20 1/s at 24 ms in MuJoCo.

**E5. No active constraint** on any no-fault flight at any setting.

**E6. Half simulator step.** The numerical error is thrust that acts h/2 early, that is a delay of -0.5 ms. From E2 that is about 0.02 mm on the figure-8 at h = 1 ms, halving with h. For `exact_full` this is no longer small against the tracking error.

**E7. What is left for `exact_full`** on the figure-8: vertical, from holding the known part of the command over a period, and the numerical error. Attitude, rate, torque and inertia errors should all be gone.
