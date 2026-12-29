# 07 — Perturbation Models and the Admissible Mismatch Set

*Derivation notebook, entry 07. Defines exactly how each of the four mismatches enters the simulated plant, normalises each severity against the vehicle's own limits and against the nominal controller's cliffs, and verifies Assumption 2 numerically over the resulting grids. The plant is implemented in [checks/plant07.py](checks/plant07.py), and every number is computed in [checks/check_07_perturbations.py](checks/check_07_perturbations.py). The controller is the nominal MPC of entry 06 in implementation (b), with the one-period computation delay modelled.*

> **Corrected 2026-12-28 (full inertia).** The numbers in this entry were computed for a plant with the MPC's *diagonal* inertia. The simulated plant has the *full* matrix (entry 03). The old numbers are kept where they stand; section 10 gives the corrected ones and supersedes them.

---

## Why this entry exists

The research question is how a correction behaves *under mismatch*, so the mismatches have to be defined as precisely as the controller. Three things must be fixed before any experiment.
1. **Where each mismatch enters the plant**, and in what order relative to the others.
2. **How its severity is measured.** A severity in newtons or milliseconds means nothing across vehicles. It has to be normalised against the vehicle's limits (entry 04) and against the nominal loop's cliffs (entry 06).
3. **The admissible set Θ** of Assumption 2: the mismatches for which the nominal loop is itself stable. Decision Q2 requires this to be *verified numerically*, not assumed. Outside Θ the supervisor makes no claim, and those points become stress tests.

---

## 1. The perturbed plant

The plant is the nonlinear rigid body of entries 02–03, with the **full** inertia matrix, integrated with RK4 at $h = 1$ ms (entry 05). In front of it is an actuator chain, applied in this order at every plant step:

1. **Command.** The MPC's commanded rotor thrusts, already clipped to the box $[f_{\min}, f_{\max}]$ (entry 06).
2. **Computation delay.** One control period. It is part of implementation (b), and *modelled* by the MPC (entry 06, section 11).
3. **Injected delay $D$.** A buffer that exists only in the plant, with a resolution of one plant step (1 ms).
4. **Motor lag.** Time constant $\tau_m^{\text{true}} = s_\tau\,\tau_m$, in thrust form or rotor-speed form (section 2).
5. **Mixer.** $(T, \boldsymbol\tau) = \mathbf M\mathbf f$ (entry 01).
6. **Rigid body.** The wrench acts on the body. Rotor drag (section 4) acts on the body. The mass is $m' = s_m\,m$ (section 5).

| Symbol | Meaning | Units |
|---|---|---|
| $f_{\min}$, $f_{\max}$ | Lowest and highest thrust a rotor may be commanded | N |
| $D$ | Injected delay | s |
| $\tau_m$, $\tau_m^{\text{true}}$ | Motor time constant in the MPC's model, and in the plant | s |
| $s_\tau$ | Lag severity: true time constant over modelled one; 1 means no error | none |
| $\mathbf f$ | Delivered rotor thrusts, after the lag | N |
| $\mathbf M$ | Mixer (entry 01) | 1 and m |
| $T$, $\boldsymbol\tau$ | Total thrust and body torque | N, N·m |
| $m$, $m'$ | Mass in the MPC's model, and in the plant | kg |
| $s_m$ | Mass severity: true mass over modelled one; 1 means no error | none |

The order matters. The delay sits *before* the motor lag, because a late command is still filtered by the motor once it arrives. The clip sits *before* the delay, because the firmware limits the command it sends. At zero mismatch ($s_\tau = 1$, $D = 0$, no drag, $s_m = 1$) the plant differs from the MPC's model only by the deliberate simplifications of the noise floor (entry 05): full versus diagonal inertia, nonlinear versus linear dynamics, continuous versus sampled time, and the first-order lag splitting of the timing chain. In a closed-loop step test the last-second error at 3 s is 0.2 mm. That is the step's residual settling, not a fixed noise floor: it falls below 0.01 mm one second later (checked in entry 05). The zero-mismatch noise floor depends on the trajectory. We measure it in Phase 3 on the moving experimental trajectories and do not read it off a partially settled step.

---

## 2. Motor lag: form and severity

**Decision: the primary plant uses the lag on thrust, the same form as the MPC's model. The rotor-speed form is kept as a secondary, structural variant.** Two reasons.
- **Thrust form, so "lag error" means one thing.** With the same form in plant and model, a lag-error severity measures exactly one thing: the error in $\tau_m$. Förster identified the lag in this form, from motor command to measured thrust (entry 01).
- **Speed form, because it is physically closer.** A motor is a speed-controlled machine: $\tau_m\dot\Omega = \Omega^{\text{cmd}} - \Omega$, with $f \propto \Omega^2$. RotorPy, our second simulator, uses this form. In normalised speed $\tilde\Omega = \Omega/\Omega_{\text{hover}}$ no thrust coefficient is needed: $f = f_{\text{hover}}\tilde\Omega^2$.

| Symbol | Meaning | Units |
|---|---|---|
| $\Omega$, $\Omega^{\text{cmd}}$ | Actual and commanded rotor speed | rad/s |
| $\dot\Omega$ | Rate of change of rotor speed | rad/s² |
| $\Omega_{\text{hover}}$ | Rotor speed in hover | rad/s |
| $\tilde\Omega$ | Rotor speed relative to hover, $\Omega/\Omega_{\text{hover}}$ | none |
| $f$, $f_{\text{hover}}$ | Thrust of one rotor, and its hover value | N |
| $\propto$ | "Is proportional to" | — |

**How different are they?**
- **Small signals: the same.** For a 1 percent thrust step the two responses differ by 0.06 percent of the step. This confirms entry 01's statement that they share the small-signal time constant.
- **Large steps: different, and asymmetric.**
  - From hover to the ceiling, the speed form reaches 63 percent in 70 ms, against 65 ms for the thrust form. Speed must rise by more than thrust in relative terms.
  - From hover to the floor, the speed form takes 50 ms.
  - So the speed form is slower upward and faster downward, which no time-constant error can mimic. It is a structural mismatch, used in the nonlinear tests, and in the cross-simulator check through RotorPy.

All four rotors share the same true time constant. Per-rotor spread is not part of the study.

**Severity grid:** $s_\tau \in \{0.15, 0.3, 0.5, 0.7, 1.3, 1.5, 2, 3, 4\}$. The planned ±30–50 percent errors are extended down to 0.15 and up to 4, so that both cliffs of implementation (b), at 0.186 and 2.86 (decisions.md), are observed once.

| Symbol | Meaning | Units |
|---|---|---|
| $s_\tau$ | Lag severity, $\tau_m^{\text{true}}/\tau_m$ | none |
| $t_{\text{att}}$ | Attitude time scale, 42 ms (entry 04) | s |
| $T_{\text{horizon}}$ | Length of the MPC horizon, 200 ms; not a thrust | s |

| $s_\tau$ | 0.15 | 0.3 | 0.5 | 1 | 1.5 | 2 | 3 | 4 |
|---|---|---|---|---|---|---|---|---|
| $\tau_m^{\text{true}}$ (ms) | 10 | 19 | 32 | 65 | 97 | 129 | 194 | 259 |
| $\tau_m^{\text{true}}/t_{\text{att}}$ | 0.23 | 0.46 | 0.76 | 1.53 | 2.29 | 3.06 | 4.58 | 6.11 |
| $\tau_m^{\text{true}}/T_{\text{horizon}}$ | 0.05 | 0.10 | 0.16 | 0.32 | 0.48 | 0.65 | 0.97 | 1.29 |

---

## 3. Delay: buffer and severity

The injected delay is a plant-only buffer at 1 ms resolution, so any delay that is a whole number of milliseconds is represented exactly. The analysis model uses the exact integer and fractional constructions of entry 05.

**Severity grid** (entry 05), with the cliff of implementation (b), 24.6 ms of injected delay:

| Symbol | Meaning | Units |
|---|---|---|
| $D$ | Injected delay | s |
| $\Delta t$ | Control period, 10 ms | s |

| $D/\Delta t$ | 0.5 | 1 | 1.5 | 2 | 3 | 4 | 6 | 8 |
|---|---|---|---|---|---|---|---|---|
| $D$ (ms) | 5 | 10 | 15 | 20 | 30 | 40 | 60 | 80 |
| fraction of the cliff | 0.20 | 0.41 | 0.61 | 0.81 | 1.22 | 1.62 | 2.44 | 3.25 |

The total delay the loop sees is the injected $D$ plus the modelled computation period, plus the hold (entries 05–06). In hardware experiments, the unmeasured estimation latency is added on top.

---

## 4. Rotor drag: model and severity

**Model.** $\mathbf F_{\text{drag}} = -\mathbf R\,\mathbf D\,\mathbf R^\top\mathbf v$ (entry 01), with $\mathbf D = \operatorname{diag}(d, d, d_z)$. Following Förster, the coefficients scale with the sum of the rotor speeds: $d = s_d\,d_{\text{hover}}\cdot\frac14\sum_i\sqrt{f_i/f_{\text{hover}}}$, and $d_z/d = 10.3/9.18$. Here $d_{\text{hover}} \approx 7\times10^{-3}$ N·s/m is the order-of-magnitude value at hover (entry 01). The nominal plant has **no** drag ($s_d = 0$), as entry 01 committed. The real vehicle's drag corresponds to $s_d \approx 1$.

| Symbol | Meaning | Units |
|---|---|---|
| $\mathbf F_{\text{drag}}$ | Rotor-drag force, world frame | N |
| $\mathbf R$ | Rotation matrix, body to world | none |
| $\mathbf D$ | Diagonal matrix of drag coefficients along the body axes; not the delay $D$ | N·s/m |
| $\mathbf v$ | Linear velocity, world frame | m/s |
| $d$ | Drag coefficient along body x and y | N·s/m |
| $d_z$ | Drag coefficient along body z | N·s/m |
| $d_{\text{hover}}$ | Value of $d$ at hover rotor speed | N·s/m |
| $s_d$ | Drag severity: multiple of the physical drag; 0 means none | none |
| $f_i$, $f_{\text{hover}}$ | Thrust of rotor $i$, and the hover thrust per rotor | N |
| $\sqrt{f_i/f_{\text{hover}}}$ | Speed of rotor $i$ relative to hover, since thrust goes with speed squared | none |

**Severity.** Drag is weak on this vehicle, and two normalised quantities make that plain:
- the velocity time constant $m/d = 4.1$ s, which is **96 attitude time scales**;
- the trim tilt it requires, $d/(mg) = 0.025$ rad per m/s, per unit $s_d$.

| Symbol | Meaning | Units |
|---|---|---|
| $m/d$ | Time constant with which drag alone would slow the vehicle | s |
| $d/(mg)$ | Tilt needed per unit of speed to balance drag | rad per m/s |

The grid $s_d \in \{1, 2, 4, 8, 16\}$ therefore goes far beyond the physical value, so that the drag regime is not decided by its smallness alone.

---

## 5. Mass: model and severity

**Decision: the mass error is a point mass at the centre of mass.** The inertia about the centre of mass is unchanged and the centre of mass does not move. A real payload would also change the inertia and, if mounted off-centre, move the centre of mass, adding a torque bias. Those are different mismatches and are excluded, so that "mass error" tests exactly what entry 04 analysed: a gain and bias error on the vertical channel.

**Feasibility.** Hover inside the input box needs $f_{\min} \le m'g/4 \le f_{\max}$, i.e. $0.18 \le s_m \le 1.69$.

| Symbol | Meaning | Units |
|---|---|---|
| $m'g/4$ | Hover thrust per rotor at the true mass | N |
| $s_m$ | Mass severity, $m'/m$ | none |
| $f_{\min}$, $f_{\max}$ | Lowest and highest thrust per rotor | N |

**Severity grid** $s_m \in \{0.8, 0.9, 1.1, 1.2, 1.3\}$, normalised by what the mass change does to authority:

| $s_m$ | 0.8 | 0.9 | 1.1 | 1.2 | 1.3 |
|---|---|---|---|---|---|
| effective TWR | 2.11 | 1.87 | 1.53 | 1.41 | 1.30 |
| ceiling headroom at hover / nominal | 1.29 | 1.15 | 0.85 | 0.71 | 0.56 |

A lighter vehicle crosses the authority knee (TWR 1.82, entry 04) and becomes floor-limited. At +30 percent only 56 percent of the nominal headroom above hover is left, so mass errors also probe saturation, not only the vertical offset.

---

## 6. Combinations

The grid of combinations is the product mass $\{1, 1.2\}$ × drag $\{1, 4\}$ × lag $\{0.5, 1, 1.5\}$ × delay $\{0, 1, 2\}\,\Delta t$: **36 points**. The lag levels include a motor *faster* than modelled, because that turned out to be the dangerous direction in combination (section 7).

---

## 7. Assumption 2: the admissible set Θ

**Method.** For each grid point, the linear closed loop of entry 06 (implementation b, with the controller's internal lag model) is built with the perturbed plant. Mass and drag are linearised about the perturbed plant's *own* trim: thrust $m'g$, so the input gain becomes $1/m'$ while the tilt coupling stays $g$, and drag adds $-d/m'$ on the velocities. The loop is stable if its spectral radius is below 1. Nonlinear closed-loop tests with the constrained QP then confirm representative points (section 8).

| Symbol | Meaning | Units |
|---|---|---|
| Θ | Admissible set: the mismatches for which the nominal loop is stable | — |
| $m'g$ | Trim thrust of the perturbed plant | N |
| $1/m'$ | Gain from thrust to vertical acceleration | 1/kg |
| $-d/m'$ | Damping that drag adds to the velocities | 1/s |
| spectral radius | Largest eigenvalue magnitude of the discrete closed loop; below 1 means stable | none |

**Single mismatches.**

| Mismatch | Stable (in Θ) | Unstable (outside Θ; stress tests) |
|---|---|---|
| Mass | all: −20 ... +30 % | — |
| Drag | all: ×1 ... ×16 | — |
| Lag error | 0.3 ... 2.0 $\tau_m$ | 0.15, 3, 4 $\tau_m$ (cliffs 0.186 and 2.86) |
| Delay | up to 2 $\Delta t$ (20 ms) | 3, 4, 6, 8 $\Delta t$ (cliff 2.46 $\Delta t$) |

**Combinations.** 32 of the 36 points are stable. The four unstable ones are exactly those where **a motor faster than modelled ($s_\tau = 0.5$) meets 2 $\Delta t$ of delay**, whatever the mass and drag. The combined cliffs show why:
- with $s_\tau = 0.5$ the delay cliff falls from 24.6 ms to **15.8 ms**;
- with $s_\tau = 2$ it falls to 16.2 ms;
- with $s_\tau = 1.5$ it falls to 22.7 ms.

A lag error that is harmless on its own therefore narrows the delay margin, and most in the direction one might think benign: a quicker motor.

**The mechanism (added 2026-11-12, tested rather than assumed).** The hypothesis to test was that the controller's open-loop thrust estimate lags the true thrust, which would raise the effective loop gain against a gain margin of only 2.66. The roll loop, broken at the controller output, gives:

| True motor | Crossover $\omega_c$ | Phase margin | Gain margin | $\text{PM}/\omega_c$ | Loop gain at 100 rad/s |
|---|---|---|---|---|---|
| ×0.5 (faster) | 43.0 rad/s | 38.9° | 1.64 | 15.8 ms | 0.43 |
| ×1 | 25.2 rad/s | 35.6° | 2.66 | 24.6 ms | 0.22 |
| ×1.5 (slower) | 19.1 rad/s | 24.9° | 3.64 | 22.7 ms | 0.15 |

The delay margins $\text{PM}/\omega_c$ reproduce the combined cliffs. The two directions fail for **different reasons**:
- **A faster motor keeps its phase margin but moves the crossover up**, from 25 to 43 rad/s. Each millisecond of delay costs phase in proportion to frequency, so the same ~36–39° of margin is used up by less delay.
- **A slower motor lowers the crossover but loses phase** (24.9° left). The two effects nearly cancel, which is why ×1.5 costs only 2 ms of delay margin.

**The cause of the higher gain is the plant's own motor, not the estimate.** At 100 rad/s, the loop gain rises by a factor of 1.93 for the ×0.5 motor. That is exactly the ratio of the motor's own attenuation, $|1 + j\omega\tau_m| / |1 + j\omega\tau_m/2| = 1.93$: a faster motor simply passes more of the high-frequency command through. A counterfactual settles the role of the estimate. In it, the controller reads the *true* delivered thrust instead of its estimate. Its delay cliffs are 7.5 ms (×0.5), 15.3 ms (×1) and 15.9 ms (×1.5), so the same asymmetry appears without any estimate at all. **The hypothesis is therefore refuted as stated.** The estimate is not the cause; it actually *protects* the delay margin (24.6 ms against 15.3 ms with measured thrust). It is an internal model that the injected delay does not reach, so the controller's own idea of the thrust is not corrupted by the delay.

| Symbol | Meaning | Units |
|---|---|---|
| $\omega$ | Frequency, here 100 rad/s | rad/s |
| $j$ | Imaginary unit | none |
| $\lvert 1 + j\omega\tau_m\rvert$ | Factor by which a lag of time constant $\tau_m$ attenuates a signal at $\omega$ | none |
| $\omega_c$ | Crossover frequency (table above) | rad/s |
| PM | Phase margin (table above); in radians when divided by $\omega_c$ | rad |

**The admissible set**, for this study, is the set of grid points above that are stable: all single-mismatch points except the six listed as unstable, and 32 of the 36 combinations. It is a set of verified points, not a region. Between grid points stability is plausible from the smooth trend of the spectral radius, but not certified.

**Gains toward the cliffs (input to entry 10).** The loop-gain bound of entry 10 needs the nominal closed loop's gain from a reference perturbation, and how it grows near the cliffs.
- **The gain to position is not the right indicator.** Its peak stays at 1.00 even at 24 ms of delay, because position does not peak.
- **The gain to tilt is.** Its peak, in rad per m of reference, is 1.75 at zero delay, 1.74 at 10 ms, **4.0 at 20 ms** and **31.7 at 24 ms**. Toward the upper lag cliff it is 1.86 (×1.5), 3.16 (×2) and 45.6 (×2.8).

The small-gain bound of the proposal must therefore be computed on a gain that includes the attitude states, not only the tracked outputs. That is a constraint on entry 10. All of these gains are frequency-sweep estimates.

---

## 8. Nonlinear confirmation

The constrained QP is solved at every period (implementation b), on the nonlinear plant of section 1. The test is a step of 0.5 m in x and 0.2 m in z, flown for 3 s.

| Case | Inside Θ? | Result |
|---|---|---|
| no mismatch | yes | converges; last-second error 0.2 mm (residual settling at 3 s, not a noise floor) |
| mass +20 % | yes | settles **106 mm low**, exactly the linear prediction (2 × 53 mm); lateral error below 1 mm |
| drag ×4 | yes | set-point reached, no steady effect (as predicted for set-points) |
| lag ×0.5 and ×1.5, thrust and speed form | yes | all converge |
| delay 20 ms | yes, near the cliff | converges, with tilt overshoot beyond the soft 20° limit |
| delay 30 ms | no | **diverges** |
| lag ×3 | no | **does not settle** within 3 s |

The nonlinear plant crosses its cliffs where the linear analysis says it should, to the resolution of the grid.

---

## 9. What this means for the study

- **Delay is the primary destabilizing mismatch.** Its cliff (2.46 $\Delta t$) lies inside the grid, and the gains grow steeply toward it.
- **Lag error is the benign control case on its own**, as decisions.md records. It stays in the study for two reasons: it tests the correction path (entry 10), and it **narrows the delay margin in combination**, by up to 36 percent at a ±50 percent error.
- **Mass** gives a clean, predicted offset (−53 mm per 10 percent), and probes saturation at larger errors.
- **Drag** is weak at this scale. Its grid deliberately exaggerates it.
- **Stress tests**, outside Θ: lag 0.15, 3 and 4 $\tau_m$; delay 3 to 8 $\Delta t$; and the four lag-0.5 / delay-2 $\Delta t$ combinations.

---

## 10. Correction (2026-12-28): full inertia in the linear analysis

Section 1 always gave the plant the full inertia matrix, and the nonlinear runs of section 8 used it. The *linear* analysis of section 7 did not: it used the diagonal. The corrected values follow. The reason is in entry 06, section 12: about one mixed roll-pitch axis the body is 5 percent lighter than the MPC believes.

**Θ does not change.** Every single-mismatch point keeps its verdict, and **32 of the 36 combinations are still stable**; the unstable four are the same ones (lag ×0.5 with 20 ms). The room to the cliffs shrinks.

| Quantity | Diagonal (superseded) | Full matrix (valid) |
|---|---|---|
| Delay cliff | 24.6 ms | **23.05 ms** |
| 20 ms, as a fraction of the cliff | 0.81 | **0.87** |
| 30 / 40 / 60 / 80 ms, as a fraction | 1.22 / 1.62 / 2.44 / 3.25 | **1.30 / 1.74 / 2.60 / 3.47** |
| Lag cliffs | 0.186 and 2.86 | **0.213 and 2.80** |
| Delay cliff with lag ×0.5 | 15.8 ms | **13.5 ms** |
| Delay cliff with lag ×1.5 | 22.7 ms | **22.2 ms** |
| Delay cliff with lag ×2 | 16.2 ms | **15.9 ms** |
| Largest cut of the delay cliff by a ±50 % lag error | 36 % | **41 %** |
| Delay cliff at the worst combination (drag ×4, lag ×1.5) | 22.4 ms | **21.8 ms** |
| Delay cliffs with measured thrust, lag ×0.5 / ×1 / ×1.5 | 7.5 / 15.3 / 15.9 ms | **7.2 / 14.2 / 14.5 ms** |
| Gain to tilt, no mismatch / 10 ms / 20 ms | 1.75 / 1.74 / 4.0 rad/m | **1.78 / 1.77 / 5.8 rad/m** |
| Gain to tilt at 22 ms (24 ms is now beyond the cliff) | 7.4 rad/m | **17.8 rad/m** |
| Gain to tilt, lag ×1.5 / ×2 / ×2.7 | 1.86 / 3.2 / 19.6 rad/m | **1.93 / 3.4 / 32.9 rad/m** |

**The room at the edge of Θ is small.** The worst combination has 20 ms of delay against a cliff of 21.8 ms: 1.8 ms of room. 20 ms alone has 3.0 ms.

**The mechanism of section 7 stands.** A faster motor still raises the crossover at an unchanged phase margin (roll 25.3 to 43.1 rad/s, 35.5° and 38.7°). But the roll loop alone no longer reproduces the cliffs (15.6, 24.5 and 22.7 ms). The coupled loop does: 13.5, 23.05 and 22.2 ms.

**The buffer of [checks/plant07.py](checks/plant07.py) was one plant step short** (corrected 2026-12-28). It put the new command in and read the oldest one in the same step, from a list of $D/h$ entries. A command therefore waited $D/h - 1$ steps: "20 ms" was 19 ms, and "1 ms" was none. The list now holds $D/h + 1$ entries at that moment, so $D$ is exactly $D$. Only the nonlinear delay runs of section 8 used it.

---

## 11. Centre-of-mass offset: the fifth training fault (added 2026-12-29)

**In plain words.** The four rotors push along a line through the geometric centre $O$ of the frame. If the battery sits a little too far forward, the centre of mass $C$ is no longer on that line. The rotors then lift behind the point where the weight hangs, and the nose is pulled down, all the time. It is a **steady twist**. The controller does not know about it.

**Definition.** $\mathbf r = (r_x, r_y, 0)$ is the vector from $O$ to $C$ in body axes: $r_x > 0$ is forward, $r_y > 0$ is left. The total mass stays $m$. The height of $C$ does not change.

**The tracked point stays $O$.** The plan, the measured position and velocity, and every reported error refer to $O$, as they would with motion-capture markers on the frame.

**The equations.** Newton's law holds for $C$, and the turning law is written about $C$. With $\mathbf F$ all forces that act at $O$ (thrust along body z, and drag if there is any), in body axes:

$$m\,\dot{\mathbf v}_C = \mathbf R\,\mathbf F - m g\,\mathbf e_3, \qquad \mathbf I_C\,\dot{\boldsymbol\omega} = \boldsymbol\tau - \mathbf r \times \mathbf F - \boldsymbol\omega \times (\mathbf I_C\,\boldsymbol\omega)$$

$$\dot{\mathbf v}_O = \dot{\mathbf v}_C - \mathbf R\left(\dot{\boldsymbol\omega} \times \mathbf r + \boldsymbol\omega \times (\boldsymbol\omega \times \mathbf r)\right)$$

- **The sign of the twist.** The force acts at $O$, which lies at $-\mathbf r$ as seen from $C$. So its torque about $C$ is $-\mathbf r \times \mathbf F$. For a pure thrust $T$ along body z this is $(-T r_y,\ +T r_x,\ 0)$. Check: $C$ forward gives a positive pitch torque, which is nose down (entry 00). $C$ to the left gives a negative roll torque, which lowers the left side. Both are as expected.
- **The inertia.** Parallel-axis theorem: $\mathbf I_C = \mathbf I_O - m\left(|\mathbf r|^2\mathbf 1 - \mathbf r\mathbf r^\top\right)$.

**Assumption.** The inertia about the geometric centre $O$ keeps its identified value, $\mathbf I_O = \mathbf I$, and only the reference point moves. What a real shifted battery does to $\mathbf I_O$ depends on its own mass and position, which we do not model. Taken alone, this change of inertia moves the delay limit from 23.02 to 22.73 ms at 3 mm; with the opposite sign it would be 23.27 ms. The effect is small either way.

| Symbol | Meaning | Units |
|---|---|---|
| $O$, $C$ | Geometric centre of the frame, and centre of mass | — |
| $\mathbf r$, $r_x$, $r_y$ | Vector from $O$ to $C$ in body axes, and its forward and left parts | m |
| $\mathbf v_O$, $\mathbf v_C$ | Velocity of $O$ and of $C$, world frame | m/s |
| $\mathbf F$ | Sum of the forces that act at $O$, body axes | N |
| $\boldsymbol\tau$ | Rotor torque about $O$ (entry 01) | N·m |
| $\mathbf I_O$, $\mathbf I_C$ | Inertia about $O$ and about $C$ | kg·m² |
| $\boldsymbol\omega$, $\dot{\boldsymbol\omega}$ | Body rate and its rate of change | rad/s, rad/s² |
| $T$ | Total thrust | N |

**What is kept, and how large it is.** All four effects are in the plant.

| Effect | Size | Weight |
|---|---|---|
| Steady twist $T\,\lvert\mathbf r\rvert$ | 0.284 mN·m per mm at hover, 4.5 % of the largest pitch torque available there. The rotors share it with ±2.19 mN each (offset along x) | **dominates** |
| Twist changing with thrust | the same twist times $T/(mg)$: 1.00 to 1.06 on the gentle flights, 0.52 to 1.59 on the tilted circle | matters on the tilted circle |
| Inertia about $C$ | at most 1.6 % smaller (pitch and yaw 1.6 and 0.9 % at 3 mm) | small |
| Lever, $\dot{\boldsymbol\omega}\times\mathbf r$ | at most 0.025 m/s² at 3 mm on the planned flights, 0.25 % of $g$ | small |
| Centripetal, $\boldsymbol\omega\times(\boldsymbol\omega\times\mathbf r)$ | at most 0.004 m/s² at 3 mm | negligible, kept |

### The steady error at hover, by hand

**1. At rest the drone is level.** If it stands still, the forces balance, so the thrust is vertical and equals $mg$. There is no tilt and no height error.

**2. The rotors must cancel the twist.** The pitch torque they deliver is $\tau^\star = -mg\,r_x$: nose up against a nose-down twist.

**3. The controller only gives a torque if it sees an error.** Without a limit active the MPC is the linear law $\tau_{\text{cmd}} = -(k_x\hat x + k_v\hat v + k_\theta\hat\theta + k_\omega\hat\omega + k_\tau\hat\tau)$, acting on the state it *predicts* one period ahead. It knows the torque it sends, $\hat\tau = \tau^\star$, but not that the twist cancels it. So it expects the drone to start turning:

$$\hat\omega = \frac{\tau^\star\Delta t}{I_{yy}}, \qquad \hat\theta = \frac{\tau^\star\Delta t^2}{2 I_{yy}}, \qquad \hat v = \frac{g\,\tau^\star\Delta t^3}{6 I_{yy}}, \qquad \hat x = e_x + \frac{g\,\tau^\star\Delta t^4}{24 I_{yy}}$$

It then works against its own torque. The position error has to be large enough to overrule that as well.

**4. Put it in and solve for the error**, with $\tau_{\text{cmd}} = \tau^\star$:

$$e_x = \frac{mg\,r_x}{k_x}\left(1 + k_\tau + \frac{k_\omega\Delta t}{I_{yy}} + \frac{k_\theta\Delta t^2}{2I_{yy}} + \frac{k_v\,g\,\Delta t^3}{6I_{yy}} + \frac{k_x\,g\,\Delta t^4}{24I_{yy}}\right)$$

**5. Numbers for 1 mm.** $mg\,r_x = 2.845\times10^{-4}$ N·m and $k_x = 0.02419$ N·m/m. The bracket is $1 + 3.097 + 1.227 + 0.065 + 0.001 + 0.000 = 5.391$. So $e_x = 0.01176 \times 5.391 = \mathbf{63.4}$ **mm per mm of offset**, forward for a forward offset. Along y the inertia differs slightly: **63.6 mm per mm**. The two axes add independently: 1 mm on the diagonal gives (44.8, 45.0) mm.

| Symbol | Meaning | Units |
|---|---|---|
| $\tau^\star$ | Pitch torque that cancels the twist | N·m |
| $k_x, k_v, k_\theta, k_\omega$ | Pitch torque of the MPC per unit of position, velocity, pitch and pitch rate: 0.02419, 0.01143, 0.02177, 0.002044 | N·m/m, N·s, N·m, N·m·s |
| $k_\tau$ | The same per unit of delivered pitch torque: 3.097 | none |
| $\hat x, \hat v, \hat\theta, \hat\omega, \hat\tau$ | State the MPC predicts one period ahead | m, m/s, rad, rad/s, N·m |
| $e_x$ | Steady position error of $O$ along x | m |
| $\Delta t$, $I_{yy}$ | Control period, and the MPC's pitch inertia | s, kg·m² |

**What this says.** One millimetre costs as much as 12 % of extra mass, but sideways. The loop is soft in position, because its weights allow 0.1 m of error, and most of the error (4.4 of 5.4 parts) comes from the controller resisting its own torque.

---

## 12. Four test-only faults (added 2026-12-29)

**In plain words.** These faults are kept away from everything that learns or is tuned (decisions.md, 2026-12-29). They ask one question later: what happens when something appears that nobody trained for? They act in the plant only, one at a time.

- **Wind.** A side force along world $+y$ (to the left), $\mathbf F_w = s_w\,mg\,\mathbf e_y$, on the centre of mass. *Steady* with $s_w$ = 3.5 % or 7 %. *Gust*: $s_w = 7\,\%\cdot\sin(2\pi t)$, once per second, pushing left and right in turn. It is a given force, not a moving air mass, so it does not depend on the drone's speed.
- **Weak battery.** All rotors settle at $\eta f_{\text{cmd}}$, with $\eta$ = 0.9 or 0.8. The factor is on the command, in front of the motor lag, so the flight starts from true hover and the thrust then sags. The highest thrust that can be delivered falls to $\eta f_{\max}$.
- **One weak rotor.** The same with $\eta$ = 0.95 or 0.9 on rotor 1 only, the front-left one (entry 01).
- **Wrong inertia.** The whole matrix is $s_I\mathbf I$, with $s_I$ = 0.7 or 1.3. Mass and centre of mass are unchanged.

| Symbol | Meaning | Units |
|---|---|---|
| $\mathbf F_w$, $s_w$ | Wind force, and its size in weights | N, none |
| $\mathbf e_y$ | Unit vector to the left, world frame | none |
| $\eta$ | Delivered over commanded thrust, once the lag has settled | none |
| $f_{\text{cmd}}$, $f_{\max}$ | Commanded rotor thrust, and its ceiling | N |
| $s_I$ | True inertia over the identified one | none |

**The steady errors at hover, by hand**, with the law and the gains of section 11:

- **Wind.** At rest the drone leans into the wind by $\theta \approx s_w$ rad. The controller sees a lean, wants to remove it, and predicts that the drone will move that way. The position error has to balance both: $e = s_w\left(k_\theta + k_v g\,\Delta t + \tfrac12 k_x g\,\Delta t^2\right)/k_x$, which is **9.46 mm per 1 % of the weight**: 33 mm at 3.5 % and 66 mm at 7 %. It is pushed the way the wind blows.
- **Weak battery.** The commands must be higher by $\Delta T = mg(1/\eta - 1)$, and the controller only commands more if the drone is low. With the vertical gains $k_z = 0.9322$ N/m, $k_{vz} = 0.3482$ N·s/m and $k_T = 0.5998$: $e_z = -\Delta T\left(1 + k_T + k_{vz}\Delta t/m + \tfrac12 k_z\Delta t^2/m\right)/k_z$. That is **−58.4 mm at 90 %** and **−131.3 mm at 80 %**, like 11 % and 25 % of extra mass.
- **One weak rotor.** It is a twist and a small loss of lift together. At 95 % the missing 3.7 mN twist the body like a centre of mass that is 0.43 mm too far forward and to the left, so about 27 mm on each axis, and 7 mm down.
- **Wrong inertia.** No error at hover, because nothing turns. It changes how the drone answers.

| Symbol | Meaning | Units |
|---|---|---|
| $e$, $e_z$ | Steady position error sideways, and in height | m |
| $\theta$ | Lean into the wind | rad |
| $\Delta T$ | Extra total thrust that must be commanded | N |
| $k_z$, $k_{vz}$, $k_T$ | Total thrust of the MPC per unit of height, climb rate and delivered thrust | N/m, N·s/m, none |

---

## What this entry commits us to, and what is open

**Committed.**
- **The plant's actuator chain**, in order: clipped command → modelled computation delay → injected delay buffer (1 ms resolution) → motor lag → mixer → rigid body with full inertia, rotor drag and mass.
- **Lag:** thrust form as the primary plant, matching the model and the identification; rotor-speed form as a structural variant, identical for small signals and asymmetric for large steps (70 ms up, 50 ms down, against 65 ms). Grid 0.15–4 $\tau_m$.
- **Delay:** plant-only buffer. Grid $\{0.5, \dots, 8\}\,\Delta t$, reported as a fraction of the 24.6 ms cliff (**corrected: 23.0 ms**, section 10).
- **Drag:** the Förster model, scaled with rotor speed, absent from the nominal plant. Grid ×1–×16, normalised by $m/d$ = 96 $t_{\text{att}}$ and 0.025 rad of trim tilt per m/s.
- **Mass:** a point mass at the centre of mass (inertia and centre of mass unchanged). Grid 0.8–1.3, normalised by effective TWR and headroom. Feasible range 0.18–1.69.
- **Combinations:** 36 points.
- **The admissible set Θ:** the verified-stable grid points of section 7. Stress tests are the unstable ones.

**Deferred, noted, not forgotten.**
- Per-rotor lag spread, off-centre payloads (inertia and centre-of-mass changes), and wind. *(2026-12-29: the centre-of-mass offset is now in, section 11; wind is in as a test-only fault, section 12.)*
- A certified (not swept) closed-loop gain over Θ: entry 10.
- Trajectory-tracking (ramp) versions of the drag and mass predictions, once entry 08 fixes the reference formulation.

**Open for the next entry (08, reference shaping).** Entry 08 must first resolve the critical open problem F-2: what the correct reference correction is for a mismatch with no steady-state effect. Lag error and delay are now known to be the cases that matter. It must then derive the map from predicted mismatch to reference shift through the MPC's steady-state target and, where needed, over the horizon. It must state its one-tick causality and saturation, and its relation to offset-free MPC. It must also decide whether the reference becomes a full trajectory over the horizon, which entry 06 deferred to it.

*This entry is locked. We do not proceed to 08 until the following can be explained in plain language: the order of the actuator chain and why the delay sits before the motor lag; why the primary plant's lag is on thrust while the rotor-speed form is kept as a variant; why a mass error is modelled as a point mass at the centre of mass; why drag's grid exaggerates it; why a quicker-than-modelled motor shortens the delay margin (higher crossover at an unchanged phase margin, caused by the plant's own lag attenuation, not by the thrust estimate); why the gain to tilt, not to position, is what grows near a cliff; and what the admissible set Θ is and is not (a set of verified points, not a certified region).*
