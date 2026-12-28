# Phase 4A results: what each fault does to the frozen nominal MPC (2026-12-29)

**In progress.** Flown so far: the whole grid of entry 07 at the 1 ms plant step. The half-step check is still to come, so every number is provisional.
Predictions: `phase4a_predictions.md`, registered before the flights and not changed since.

## 1. Predictions against measurements

F1 to F6 and F8 to F11 hold. **F7 failed in part.**

### F7: failed in part

- **What held.** All 36 verdicts (stable or unstable) of the combinations.
- **What failed.** The eight stable combinations of mass ×1.2 with drag ×4 have an interior RMS of 109.8 to 109.9 mm. The prediction was 113.9 to 114.0 mm, up to 3.7 % off. The registered limit was 3 %.
- **Why.** The prediction is linear about hover, where a tilt error only pushes sideways. On a flight that is already tilted, a tilt error also changes the lift. Drag makes the drone lean less than the plan needs, so it loses less lift and flies about 4.4 mm higher than predicted.
- **The added term was found AFTER the flights** (`phase4a_residual.py`). It turns the planned thrust with the vehicle's actual tilt. With it, the eight points are within 0.15 %. It explains the failure. It is not a prediction, and the registered numbers do not use it.
- **The term makes drag ×16 worse**: the RMS error of the prediction grows from 3.6 to 7.4 % on the line, from 2.1 to 6.3 % on the circle and from 1.2 to 4.9 % on the figure-8.
