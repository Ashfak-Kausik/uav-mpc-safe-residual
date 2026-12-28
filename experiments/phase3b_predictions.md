# Phase 3b predictions (2026-12-28), written before the runs they concern

## 1. Plant analysed with the full inertia matrix (the MPC's own model stays diagonal)
The full matrix has a smallest principal moment of 15.74e-6 kg m^2, against 16.57e-6 on the diagonal. Along that axis
the same torque gives about 5 % more angular acceleration, so the loop gain is about 5 % higher there.
- Delay limit (continuous-time plant): 24.6 -> 23.0 ms (already computed in Phase 3).
- Lag limits: the upper one falls a little, the lower one rises a little (both are gain-sensitive). Steady offsets
  (mass, drag) do not change: inertia does not act at rest.
- Gain near a limit grows roughly as 1/(distance to the limit). At 20 ms of delay: 6.28 x 4.6/3.0 = about 9.6.
  The worst combination (drag x4, lag x1.5, 20 ms) has a limit near 22.7 ms, so about 2.7 ms of room; if it loses
  about 1.3 ms, gamma-bar goes from 13.4 to about 25.
- All 32 combinations stay stable, but the worst one has little room left.
- The nominal gain is no longer exactly 1 in every direction: the predictor uses the wrong inertia, so the loop is
  no longer the exact nominal LQR loop. Expect slightly above 1 at some frequency.

## 3-5. Lift compensation and the new circle (written before the compensated controller existed)
Derivation and method: notebook entry 08, section 7. Interior RMS in mm.
- Figure-8: 10.9 -> 2.6 (accept 2.0 to 3.2); x/y/z 1.3 / 2.2 / 0.4; mean sag -10.3 -> -0.4.
- Circle with a 2.5 s fade-in: about 15.1 without -> 4.0 with (accept 3.2 to 4.8); x/y/z 2.5 / 3.1 / 0.7; mean sag -14.6 -> -0.6.
- Hover 0; step and line change by less than 0.1 mm.
- Error breakdown, figure-8: "lift lost" falls from 10.8 to below 1 mm; the horizontal thrust error becomes the largest part, 2 to 3 mm.
- No active constraint on the new circle (planned roll/pitch at most 19.34 deg, limit 20.05 deg). The margin is thin.
- Paired delay cost on the figure-8: 0.34 mm (10 ms) and 0.7 mm (20 ms), the same with and without compensation.
- Delay limit: 23.02 ms continuous, 23.5 ms in MuJoCo, growth rate at 24 ms +0.20 1/s, all unchanged.

## 4. Circle fade-in, chosen from the plan only
Planned tilt, three measures (|a|/g; atan(|a|/(g + a_z)); largest of roll and pitch): fade 1.5 s 28.3 / 26.3 / 23.3 deg;
2.25 s 21.3 / 20.4 / 21.3; **2.5 s 19.5 / 18.8 / 19.3**. The shortest quarter-second step below 20 deg in all three is 2.5 s.
