# Decisions Log

*Every design decision that later entries depend on, with its date, the alternatives considered, and the reason. A decision is changed only by a new dated entry here, never by silently editing an old one.*

---

## 2026-11-12 — Decisions Q1–Q6 (from the audit, [99_audit.md](99_audit.md), section H)

### Q1. Motor lag belongs to the nominal model; delay does not.

**Decision.** The nominal MPC model includes the identified motor lag. The delivered rotor thrusts are states, $\tau_m\dot{\mathbf f} = \mathbf f^{\text{cmd}} - \mathbf f$, and the commanded rotor thrusts are the input. The "motor-lag mismatch" is an **error in $\tau_m$** (for example ±30–50 percent). Actuation delay remains a **pure mismatch**: it exists in the plant and not in the model.

**Alternative rejected.** Keeping ideal actuators in the nominal model, so that the vehicle's own lag counts as mismatch.

**Why.** On the Crazyflie the identified motor time constant (≈ 65 ms, Förster 2015) is 1.5 times the attitude time scale $t_{\text{att}} \approx 42$ ms (entry 04). With ideal actuators, "zero mismatch" would not be physically meaningful for this vehicle. Every experiment would start on the lag axis of the mismatch study.

**Affects.** Entry 00 (actuator state), entry 01 (input = commanded thrusts, lag on thrust), entry 03 (17-state nominal model), entry 04 (equilibrium, transfer functions, lag-error prediction), entries 06 and 07.

### Q2. Hard input constraints only, soft state constraints, no terminal set.

**Decision.** The nominal MPC has hard constraints only on the input: the per-rotor box and the per-step rate limit on the commanded thrusts. State constraints (tilt, altitude) are soft. There is no terminal set; a terminal cost on the artificial steady state of the MPC-for-tracking formulation is allowed. Target Result 2 is stated in three parts:
- **(i) Feasibility, which is trivial:** holding the previous command is always admissible.
- **(ii) Input-to-state stability:** from Assumption 2 plus the small-gain bound.
- **(iii) Safety of the state limits:** from the barrier bound.

**Assumption 2 is verified numerically** for every mismatch in the set (closed-loop stability, constraint satisfaction and a finite reference-to-state gain), not assumed.

**Alternative rejected.** A robust (tube or constraint-tightening) MPC for tracking.

**Why.** Recursive feasibility of MPC for tracking (Limon et al. 2008, 2018) is a nominal-model result and does not survive plant–model mismatch automatically (audit F-1). With input-only hard constraints, feasibility holds by construction, and safety moves where it can be certified: into the barrier bound and the numerically verified Assumption 2. This also keeps Target Result 1 clean: with no hard state or terminal constraints, "no input constraint active" means "the unconstrained affine law applies" (audit F-5).

**Affects.** Entries 06, 09, 11 and 14.

### Q3. The primary nominal MPC has no disturbance model.

**Decision.** The primary nominal MPC has **no** disturbance model (no integral action). Offset-free MPC is a separate, strong baseline. A supervisor on top of an offset-free MPC is an **optional extension**. All predictions are conditional on this choice, as in the two-column table of entry 04.

**Why.** The project asks what a learned reference correction adds to a nominal controller. Without integral action, the correction has a constant-offset job to do (mass, drag), and offset-free MPC is then the natural competitor that does that job without learning. With integral action in the nominal MPC, mass and drag corrections would be mostly redundant, and the study would reduce to lag and delay.

**Affects.** Entry 04 (predictions), entries 06, 08 and 15 (baselines).

### Q4. RotorPy: override its yaw coefficient for the main check, keep one native run.

**Decision.** For the main cross-simulator check, RotorPy's torque-to-thrust ratio is overridden with our committed value, and its rotor order is mapped to ours. One additional run keeps RotorPy's native value as a robustness check. The discrepancy is recorded in entry 01.

**Why.** RotorPy's $k_m/k_\eta = 0.0339$ m is 5.7 times the value of Förster, the source it cites, and 4.8 times the firmware's. A cross-simulator check should test independent rotor and aerodynamic *models*, not an inconsistent constant.

### Q5. Vehicle: Crazyflie 2.1+ with standard propellers; mixed parameter sources.

**Decision.** The target hardware is the Crazyflie 2.1+ with standard propellers, pending purchase confirmation. The parameter sources are:
- **Bitcraze firmware, 2.1+ propellers:** maximum thrust 0.12 N per rotor, torque-to-thrust ratio 0.00699 m, mass 0.029 kg and arm 0.046 m. These give TWR ≈ 1.69.
- **Förster (2015):** the inertia (full matrix in the plant, its diagonal in the MPC) and the motor time constant.

The source of every parameter is recorded in entry 01. $f_{\max}$ and the thrust map will be **re-identified by a bench test** once the hardware arrives.

**Consequence (entry 04).** TWR < 2 means torque authority at hover is ceiling-limited: 69 percent of the floor-limited value, with a maximum coordinated tilt of 54°. Saturation and realizability limits will therefore be active more often.

**Caveat.** The inertia and motor lag were identified on the 2.0 airframe, and the thrust and torque constants are for the 2.1+. The cross-source TWR spread (1.69 to about 2.5) straddles the authority knee at TWR = 2.

> **Amendment to Q5 (2026-11-12, after the STEP 2 review).** The text above is kept as recorded; this amendment supersedes it where they differ.
> - **Thrust floor.** $f_{\min}$ is the firmware's `THRUST_MIN` = 0.012817578393224994 N per rotor (2.1+ props), not 0. It is active by default (`CONFIG_ENABLE_THRUST_BAT_COMPENSATED`, `default y`). Commands below it switch the motor off (`motors.c`), so the true per-rotor set is $\{0\}\cup[f_{\min}, f_{\max}]$, and the MPC uses the convex box $[f_{\min}, f_{\max}]$.
> - **Corrected consequence.** The authority knee is at TWR = $2 - f_{\min}/f_{\text{hover}}$ = 1.82, not 2. At TWR = 1.69 the vehicle is still ceiling-limited, but closer to the knee: torque authority is **84 percent** of the floor-limited value (not 69 percent), and the maximum downward acceleration inside the box is $g - 4f_{\min}/m$ = 8.0 m/s² (not $g$). The bench re-identification can therefore move the vehicle across the knee.
> - **`THRUST_MAX` is a firmware cap.** The value 0.12 N is chosen for thrust consistency over battery discharge, not the full-battery physical maximum. The bench test must run under the same firmware thrust configuration as flight.
> - **$\tau_m$ is added to the bench re-identification list.** At $\tau_m/t_{\text{att}} = 1.53$ it is the highest-leverage parameter, and its value comes from a single-pole fit on the 2.0.

### Q6. The notebook is the single source of truth.

**Decision.** The notebook is the single source of truth for every technical statement. The README and any proposal or paper drafts are derived documents and must not contradict it. When they disagree, the notebook wins and the derived document is corrected. The October 2026 proposal is a frozen, dated artifact. [project_details.md](project_details.md) is superseded and carries a banner; it is kept for history only.

---

## 2026-11-12 — Control period and plant step (entry 05)

**Decision.**
- **Control period** $\Delta t = 10$ ms (100 Hz). This gives $\Delta t/t_{\text{att}} = 0.236$, $\Delta t/\tau_m = 0.155$, and a sample-and-hold phase loss of 6.8° at $1/t_{\text{att}}$.
- **Plant step** $h = 1$ ms, RK4 with quaternion renormalisation.
- **Prediction model:** exact ZOH (linear) or at least one RK4 step per period (nonlinear), never forward Euler.
- **Simulation timing:** zero computation delay, as an explicit modelling assumption.

**Alternatives.**
- 50 Hz: 13.5° hold phase and only two samples per $t_{\text{att}}$. Rejected, because the MPC is itself the attitude loop.
- 200–500 Hz: little gain, against a larger optimization per second.

**Open.** Solve time at 100 Hz is unverified until Phase 3. A change of $\Delta t$ will be a dated amendment here.

## 2026-11-12 — Deployment of the nominal MPC (entry 06)

**Decision.** The nominal controller is a linear MPC in error form about hover, solved **on board** the Crazyflie's STM32F405 (Cortex-M4F, 168 MHz), at a target rate of 100 Hz. A nonlinear MPC is at most a simulation-only comparison.

**Alternative rejected.** Offboard MPC on a PC, with commands sent by radio. The radio latency would then be a real, **unmeasured delay**, and delay is one of the injected mismatches. The nominal loop tolerates only about 2.5 control periods of it (entry 06).

**Precedent (verified).**
- TinyMPC (ICRA 2024): on-board linear MPC on the Crazyflie 2.1, 12 states.
- Linder (Linköping MSc thesis, 2024): on-board DAQP outer-loop MPC on a Crazyflie 2.0 at 100 Hz.
- Wikner, Arnström and Axehill (arXiv:2603.09342, 2026): on-board DAQP inner-loop MPC on the Crazyflie 2.1 STM32F405, 12 states, N = 15, 500 Hz, worst case 1375 µs.

**Correction to the brief.** The brief attributed "12 states at 500 Hz" to Linder (2024). That result is Wikner et al. (2026); Linder's is an outer loop at 100 Hz.

**Open.** On-board solve time and memory for our larger problem (86 variables) are an estimate (entry 06, section 10) until measured on hardware.

## 2026-11-12 — Nominal MPC design (entry 06)

- **Model:** the 16-state error model (17-state quaternion model minus the redundant $q_0$), in the heading frame.
- **Thrust estimate:** the delivered thrusts are *estimated* by the controller's own lag model, because the vehicle has no thrust sensor.
- **Reference (resolves audit F-7 for the primary design):** $\mathbf r = (x, y, z, \psi)$, piecewise constant over the horizon, as in MPC for tracking. An artificial steady state $\boldsymbol\theta \in \mathbb R^4$ carries offset cost $\mathbf T = 100\,\mathbf G^\top\mathbf P\mathbf G$. A trajectory (preview) formulation is deferred to entry 08, with F-2.
- **Horizon and weights:** N = 20 (4.7 $t_{\text{att}}$, 3.1 $\tau_m$). Bryson weights; $\mathbf R = \mathbf I/(0.0489\ \text{N})^2$, from the rotor's ceiling-side headroom. Riccati terminal cost.
- **Constraints:**
  - hard: input box $[f_{\min}, f_{\max}]$ and rate limit 0.0268 N per period;
  - soft: tilt 20° and altitude ≥ 0, with one slack per family ($\rho_1 = 10^4$, $\rho_2 = 10^2$).
- **Solver:** DAQP (dual active set), with OSQP as a cross-check.

## 2026-11-12 — Re-registered predictions (after entry 06)

These supersede, for quantitative use, the provisional predictions of entry 04, which stay in entry 04 unchanged. They hold for the nominal MPC of entry 06: setpoint formulation, no disturbance model, the linear closed loop with the controller's internal lag model.

| Mismatch | Re-registered prediction |
|---|---|
| Delay | Nominal loop unstable beyond $D$ = **25.4 ms = 2.54 $\Delta t$ = 0.60 $t_{\text{att}}$** of injected delay. The effective loop delay at the cliff is $D + \Delta t/2$ = 30.4 ms. The sweep grid $\{0, \dots, 8\}\,\Delta t$ brackets it. |
| Motor-lag error | Nominal loop unstable only when the true $\tau_m$ exceeds **3.28 times** the modelled one (0.212 s = 5.0 $t_{\text{att}}$). **Within the planned ±30–50 % sweep, a lag error cannot destabilize the nominal loop.** Any "hurts" regime for lag errors must come from the correction path (entry 10), not from the nominal loop. |
| Mass | Steady altitude offset of **−49 mm for +10 %** mass (−99 mm for +20 %), linear in the error. A residual correction should remove it (helps). |
| Drag | No steady effect in hover or on set-points. On a 1 m/s ramp it adds **0.023 m** to an intrinsic setpoint-tracking lag of 0.47 m, so a residual correction for drag can only help a little, and the reference formulation (entry 08) matters twenty times more. |

## 2026-11-12 — Amendment: computation delay (entry 06, section 11)

**Decision.** The controller is implemented with a **fixed one-step computation delay, modelled**: implementation (b). The command computed from the state at $t_k$ is applied at $t_{k+1}$. The MPC predicts $\hat{\mathbf x}_{k+1|k}$ with the command in flight and optimizes from it. The hardware will run (b). On a missed deadline it applies the previous plan's second move.

**Alternative.** (a) Apply-on-solve, with the computation delay (0 to $t_{\text{solve}}$) as unmodelled jitter.

**Why (b).**
- **Budget:** injected delay plus estimation latency gets 24.6 ms under (b), against about 16.4 ms under (a). The (a) figure holds only if the estimated 9 ms worst-case on-board solve holds, and it ignores that jitter is harder on a loop than a fixed delay.
- **Cost:** under (b) the roll/pitch gain margin falls from 5.8 to 2.66 and the phase margin from 41.5° to 35.6°. A lower lag-error cliff also appears at 0.186 $\tau_m$ (12 ms), far outside any credible motor-model error.

**Amends.** Entry 05's assumption of zero computation delay in simulation. From entry 07 on, simulations and analyses include the modelled one-step delay.

**New line item.** **State-estimation latency** $D_{\text{est}}$ (on-board EKF plus positioning system) is an **unmeasured delay** and must be bench-measured. The remaining budget for injected delay is

$$D_{\text{inj}} \le D_{\text{tot}} - \Delta t/2 - D_{\text{comp}} - D_{\text{est}} = 39.6 - 5 - 10 - D_{\text{est}} = 24.6\ \text{ms} - D_{\text{est}} .$$

## 2026-11-12 — Re-registered predictions, amended for implementation (b)

The table "Re-registered predictions (after entry 06)" above is kept as recorded; it holds for implementation (a). For the implementation that will actually run, (b):

| Mismatch | Implementation (a), as registered above | Implementation (b), amended |
|---|---|---|
| Delay | cliff at 25.4 ms = 2.54 $\Delta t$ | cliff at **24.6 ms = 2.46 $\Delta t$ = 0.58 $t_{\text{att}}$** of injected delay beyond the modelled computation period; effective loop delay at the cliff 39.6 ms |
| Motor-lag error | unstable above 3.28 $\tau_m$ | unstable **above 2.86 $\tau_m$ and below 0.186 $\tau_m$** |
| Mass +10 % | −49 mm | **−53 mm** |
| Drag on a 1 m/s ramp | +23 mm on a 0.466 m lag | **+24 mm on a 0.476 m lag** |

## 2026-11-12 — Lag error is the benign control case; delay is the primary destabilizing case

**Finding.** Both lag-error cliffs (above 2.86 $\tau_m$, and below 0.186 $\tau_m$ under implementation (b)) lie far outside the planned ±30–50 percent sweep. **Motor-lag error is therefore the benign control case of the study, and actuation delay is the primary destabilizing case**: its cliff of 2.46 periods sits inside the delay grid.

**Decision.** Lag error stays in the study, because it tests the *correction path*: whether a state-dependent residual can harm a loop that is itself comfortably stable (entry 10). Its sweep is extended to **4 $\tau_m$** so that the upper cliff itself is observed once. A point at 0.15 $\tau_m$ is also added, to observe the lower cliff of implementation (b) once (entry 07).

## 2026-11-12 — Perturbation models and the admissible set (entry 07)

- **Actuator chain** of the plant, in order:
  1. clipped command
  2. modelled computation delay (one period)
  3. injected delay buffer (1 ms resolution)
  4. motor lag
  5. mixer
  6. rigid body (full inertia), with rotor drag and mass
- **Motor lag:** the thrust form is the primary plant, the same as the model and the identification, so that a lag error is purely an error in $\tau_m$. The rotor-speed form ($f \propto \Omega^2$, as in RotorPy) is a structural variant: identical for small signals, asymmetric for large steps.
- **Mass:** a point mass at the centre of mass. Inertia and centre of mass are unchanged; off-centre payloads are excluded.
- **Drag:** the Förster model scaled with rotor speed, absent from the nominal plant. Its grid goes to ×16, deliberately exaggerated.
- **Grids:**
  - lag error $\{0.15, \dots, 4\}\,\tau_m$
  - delay $\{0.5, \dots, 8\}\,\Delta t$
  - mass $\{0.8, \dots, 1.3\}$
  - drag $\{1, \dots, 16\}$
  - 36 combinations
- **Admissible set Θ (Assumption 2, verified numerically, linear loop, implementation b):** the stable grid points. Stable: all mass and drag points, lag 0.3–2.0, delay up to 2 $\Delta t$, and 32 of 36 combinations. These are verified points, not a certified region. The unstable points are the stress tests.
- **Finding (re-registered prediction).** A lag error narrows the delay margin. A motor *faster* than modelled by 50 percent cuts the delay cliff from 24.6 ms to **15.8 ms**; 1.5× slower cuts it to 22.7 ms; 2× slower, to 16.2 ms. The four unstable combinations are exactly lag ×0.5 with 2 $\Delta t$ of delay.
- **Constraint on entry 10.** Near the cliffs, the closed-loop gain grows in the attitude states, not in position: the peak gain from reference to position stays at 1.00. The loop-gain bound must be computed on a gain that includes attitude.

## 2026-11-12 — Mechanism of the lag-error / delay interaction (entry 07 addition)

The hypothesis was that the controller's open-loop thrust estimate lags the true thrust and raises the loop gain. It was **refuted as stated**.
- **A faster motor keeps its phase margin but raises the crossover** (25 → 43 rad/s), so the same phase is used up by less delay.
- **The higher gain comes from the plant's own reduced lag attenuation.** It is ×1.93 at 100 rad/s, equal to the ratio $|1+j\omega\tau_m|/|1+j\omega\tau_m/2|$.
- **A measured-thrust counterfactual shows the same asymmetry.** The estimate actually *widens* the nominal delay cliff (24.6 ms, against 15.3 ms with measured thrust).

## 2026-11-12 — Reference content (resolves F-7) and the reference correction (resolves F-2) (entry 08)

- **Reference content.**
  - The MPC tracks a planned trajectory over its horizon.
  - Full linear-flatness feedforward (velocity, tilt, body rates, delivered thrust, and commanded thrust with the motor-lag inversion) is computed from the **plan's analytic derivatives** up to fifth order.
  - The artificial steady state is dropped, since feasibility is already trivial (Q2).
  - The constant set-point MPC for tracking (entry 06) is kept as an ablation, and all baselines use the same reference treatment as the method they are compared with.
- **Correction rule.** A reference correction shifts only position and yaw over the horizon and is **never differentiated**. A finite-difference derivative would amplify it by up to $2.5/\Delta t^5$.
- **The oracle.**
  - $\Delta\mathbf r^\star = \arg\min \|\mathbf y(\mathbf r + \Delta\mathbf r) - \mathbf r\|^2 + \lambda\|\Delta\mathbf r\|^2$ over the trajectory window, with $\lambda = 0.01$: the loop is inverted only where its gain exceeds −20 dB.
  - For mass and drag it equals the proposal's steady-state offset, up to $1/(1+\lambda)$.
  - For lag error and delay it is zero on set-points and nonzero on trajectories. **This resolves F-2.**
- **Taxonomy.**
  - Feedforward corrections leave the closed-loop eigenvalues unchanged and cannot move a cliff.
  - Feedback (state-dependent) corrections can move it either way. Tilt feedback of ±0.2 m/rad moves the delay cliff by −15 / +18 percent.
  - The learned approximator of the oracle is a feedback correction. **Entry 10 must bound its state sensitivity, including attitude.**
- **Refuted hypothesis.** The delay oracle is *not* a time advance by D. It is a small multi-derivative correction, linear in D: 2.96 mm at 20 ms, 5.6× smaller than $D\,v_{\max}$.
- **Preview.**
  - About 0.5 s of plan preview recovers 95 percent or more of the oracle's benefit; the 0.21 s horizon window alone recovers 72–93 percent.
  - **A correction from past errors alone makes tracking worse** (−63 to −90 percent).
- **Re-registered.** The trajectory law's cliffs equal implementation (b)'s to within 0.03 ms (delay 24.6 ms; lag 0.186 and 2.86), so the amended predictions stand unchanged.
- **New prediction for research question 1.** On smooth trajectories inside Θ, lag error and delay cost about a millimetre of tracking: 0.68 mm RMS at 20 ms on the figure-8. Mass and drag cost tens to hundreds of millimetres. A learned correction can therefore gain little for lag and delay, while its feedback character can cost margin.

## 2026-11-23 — The realizability ratio and Target Result 1 (entry 09)

- **Definition.** $r_H$ is the ratio test over **all 420 rows** of the QP with the slacks at zero: input box, input rate, soft tilt and soft altitude. The proposal tested only box and rate, and that would make Target Result 1 false whenever a soft state row became active (audit F-5). The direction is $\delta\mathbf U = (\partial\mathbf U^{\text{aff}}/\partial\Delta\mathbf R)\,\Delta\mathbf R$, a constant matrix because the MPC is linear and time-invariant.
- **Target Result 1** is proved for the MPC we run. If no row is active at the current solve and β ≤ $r_H$, the solution is the affine law with zero slacks. The bound is sharp, and there is no "first-order" caveat: the MPC is linear.
- **Hard-layer rule.** The realizability bound is $r_H$ when the current QP solution has no active constraint. Otherwise it is $r_{\text{PWA}}$, the exact exit ratio of the current critical region from the active set's KKT sensitivity. The reason: in aggressive runs with constraints already active, $r_H$ over-stated $r_{\text{PWA}}$ in 122 of 596 evaluations (corrected from 135, see 2026-12-22).
- **Measured error.** Against the physical LP, $r_H \le r_{\text{LP}}$ always, and the gap is at most 0.032 (mean at most 0.002). The ratio test is therefore not conservative in practice.
- **Note for entry 12.** A correction requested all at once is often not fully realizable ($r_H < 1$ in half the evaluations even on a moderate figure-8). The soft layer's rate limit on increases of trust is therefore functional, not cosmetic.

## 2026-11-23 — The loop-gain bound (entry 10)

- **Loop and norm.** $G_\theta$ maps the scaled reference correction (position and yaw, horizon-constant) to the scaled signal the learned map reads: the 12 rigid-body states, *including tilt* (entry 07), and the command in flight. Its gain is the **certified H∞ norm** by Hamiltonian bisection (Boyd, Balakrishnan and Kabamba, 1989), cross-checked by a frequency sweep. A window of $L+1$ samples costs exactly $\sqrt{L+1}$ (audit F-3).
- **Gain over Θ.** 1.000 nominally; at most 1.10 under mass and drag; up to 4.90 (lag ×0.3) and 6.28 (delay 20 ms) singly. **$\bar\gamma = 13.41$** is the supremum over the 32-point combination grid (drag ×4, lag ×1.5, delay 20 ms). It is a grid value, not a proof over the continuum.
- **Small-gain validity.** For linear corrections the bound is always valid and only 1.00–2.9× conservative in the worst direction (corrected from 1.13, see 2026-12-22).
- **Network constant.** Product of layer spectral norms with spectral normalisation, so the constant is set before deployment. The ensemble mean and the saturation do not increase it. LipSDP is deferred.
- **The generic bound is nearly vacuous.** For a realistic averaging bias estimator, $\alpha_{\text{sg}} = (1-\varepsilon)/(L_\Delta\gamma)$ allows at most 0.25, where the exact boundary is 4.8 or more: 70–200× conservative, and worse for longer windows. **Architecture decision:** the learned map is a fixed LTI feature filter $E$, certified jointly with the loop as $\sup_\theta\|E G_\theta\|_\infty$, followed by a low-dimensional, spectrally normalised network. The structured bound $\alpha L_N \sup_\theta\|E G_\theta\|_\infty < 1$ is valid and allows full trust at every set point and window tested (1.66 or more).
- **The window includes past states.** The proposal's window of current state and past inputs cannot form a residual.
- **Gain form (audit F-3, F-4).** The bias $\alpha N(\mathbf w_{\text{nom}})$ is an exogenous input. The rest is a pointwise sector bound with $\bar\alpha$, the largest trust the soft layer can command, so trust may vary with time and state and needs no Lipschitz condition. The closed-loop gain from the bias is at most $\gamma_E/(1-\gamma_E\bar\alpha L_N)$ to the filtered deviation and $\bar\gamma/(1-\gamma_E\bar\alpha L_N)$ to the full deviation, with $\gamma_E = \sup_\theta\|E G_\theta\|_\infty$ (corrected from a single $\gamma/(1-\gamma\bar\alpha L_N)$, see 2026-12-23).

## 2026-12-21 — `src/` opened for the Phase 2 plant only

- **Decision.** The "no `src/` code" rule of the theory phase is lifted for the Phase 2 simulator and plant work, and for nothing else. That work rests only on entries 00 to 05, which are finished; 00 to 04 are audited. The rule still holds for the MPC, the residual and the supervisor.
- **Order of work.** The pure-Python reference plant and its standing tests come first. The MuJoCo and RotorPy interfaces follow and are checked against that plant, as entry 05 requires.

## 2026-12-22 — The MuJoCo plant: fluid drag off, wrench through body-fixed actuators (entries 01, 05)

**MuJoCo's built-in fluid drag is off in the nominal plant.**
- **Decision.** The interface sets the model's air density and viscosity to zero.
- **Why.** The Menagerie model sets both, and MuJoCo then adds its own drag: 0.0122 N at 2 m/s, 4.3 percent of the weight. That is 86 percent of the Förster rotor drag at the same speed (0.0142 N). The nominal plant has no drag (entry 02), and drag is an injected mismatch with its own model and grid (entry 07). Left on, the zero-mismatch case would not be zero, and every drag level would be wrong by an unrecorded amount.
- **Alternative rejected.** Keeping it as a more realistic plant. It has a different form (nearly quadratic in speed, from the inertia-equivalent box) and is not identified on this vehicle.

**The wrench goes through re-geared, body-fixed actuators, not through `xfrc_applied`.**
- **Decision.** The model's four actuators are re-geared to $+1$ without limits and driven with $(T, \boldsymbol\tau)$.
- **Why.** `xfrc_applied` is a world-frame wrench, so it stays fixed in the world while the body turns within a step. The position gap to the reference timing chain after 0.5 s at $h = 1$ ms is 1.77 mm with `xfrc_applied` (first order in $h$) and $5\times10^{-13}$ m with the actuators.
- **Alternative rejected.** `xfrc_applied` with $\mathbf R(\mathbf q)$ applied once per step. Its frame and force point are verified (entry 05), so it is correct, but its error is about seven times the 0.24 mm lag splitting and would dominate the noise floor.

**Still open.** The Crazyflie's M1–M4 numbering and the propeller spin directions cannot be tested in this model, because it has no rotors. Only our own rotor order is tested.

## 2026-12-22 — Checks 09 and 10 made independent of the machine (entries 09, 10)

Each check asserted a number that rounding decided, so it passed or failed depending on the CPU and the number of BLAS threads. No threshold was loosened.

**Check 10: the nominal small-gain bound is tight, 1.00 and not 1.13.**
- **Decision.** The nominal case is tested at a fixed low frequency ($10^{-4}$ rad/s) along each input, and must give 1.00.
- **Why.** The nominal scaled gain is 1 at every frequency and in every input direction, so there is no unique worst direction. The old value followed whichever direction rounding picked (1.01 to 1.20). The bound itself was and is valid.

**Check 09: weakly active constraints are resolved by the direction of the correction.**
- **Decision.** If an active constraint has a multiplier below $10^{-5}$ and the correction would release it, it is removed from the active set and the sensitivity is recomputed, until none is left. $r_{\text{PWA}}$ is then the exit distance as before.
- **Alternative rejected.** Setting $r_{\text{PWA}} = 0$ there. It is cautious but not exact: the QP follows the affine law up to the larger ratio (re-solved at 0.98 of it, agreement of order $10^{-15}$).
- **Numerical correction.** The sensitivity is solved with normalised rows instead of by least squares on the KKT matrix, whose truncation let active rows move. This changed $r_{\text{PWA}}$ in 79 of 442 evaluations, by up to 0.97, but not the count.
- **Result.** $r_H$ over-states $r_{\text{PWA}}$ in 122 of 596 evaluations, not 135, under all six BLAS settings tried. The hard-layer rule is unchanged.

**Still open, for entry 12.** $r_{\text{PWA}}$ can change abruptly when a constraint becomes active or inactive, so the soft layer must handle jumps in the trust limit.

## 2026-12-23 — Correction: two gain-form bounds, not one (entry 10)

- **What was wrong.** Entry 10, section 6, bounded the gain from the bias to "the deviation" by $\gamma/(1-\gamma\bar\alpha L_N)$ without defining $\gamma$. With the feature filter $E$ in the loop, that formula with $\gamma = \gamma_E = \sup_\theta\|E G_\theta\|_\infty$ bounds only the filtered deviation $E\mathbf e$.
- **Corrected statement.** The gain to $E\mathbf e$ is at most $\gamma_E/(1-\gamma_E\bar\alpha L_N)$. The gain to the full deviation $\mathbf e$ is at most $\bar\gamma/(1-\gamma_E\bar\alpha L_N)$, with $\bar\gamma = \sup_\theta\|G_\theta\|_\infty = 13.41$ on the grid.
- **What does not change.** The stability condition $\gamma_E\bar\alpha L_N < 1$, the trust limits, and every check result.
- **For entry 14.** A theorem that bounds the state or the tracking error must use the second bound.

## 2026-12-28 — `src/` opened for the nominal MPC (Phase 3)

- **Decision.** The nominal MPC may now be written in `src/`, together with what it needs to fly: the plans with their analytic derivatives, and the closed-loop runner on the MuJoCo interface. This extends the decision of 2026-12-21, which opened `src/` for the plant only.
- **What stays closed.** The residual and the supervisor. No code for either may enter `src/`.
- **Why now.** The controller rests on entries 05 to 08, which are finished: the timing (05), the constraints and weights (06), the perturbed plant (07), and the reference content (08, sections 1 and 2).
- **What is built.** The trajectory-tracking MPC of entry 08 with the constraints of entry 06, in implementation (b). Its design is not changed here, and a learned correction never modifies it: a correction may only shift the position and yaw entries of the reference.

## 2026-12-28 — The plant is analysed with its full inertia matrix (corrects entries 06 to 10)

- **Decision.** Every analysis of the *plant* uses the full inertia matrix. The MPC's *own model* stays diagonal, so the controller does not change.
- **Why.** Phase 3 found the loop unstable at 24 ms of injected delay, where the notebook promised stability up to 24.6 ms. The linear analysis had used the MPC's diagonal inertia for the plant. The full matrix has a smallest principal moment 5 percent lower, and it couples roll and pitch.
- **Re-registered values.** The older ones above are kept as recorded and are superseded:

| Quantity | Superseded | Valid |
|---|---|---|
| **Delay limit, trajectory MPC, continuous time** | 24.6 ms | **23.02 ms** |
| Delay limit, set-point MPC, implementation (b) / (a) | 24.6 / 25.4 ms | **23.05 / 24.05 ms** |
| Budget for injected delay plus estimation latency | 24.6 ms − $D_{\text{est}}$ | **23.0 ms − $D_{\text{est}}$** |
| Lag-error limits, implementation (b) | 0.186 and 2.86 $\tau_m$ | **0.213 and 2.80 $\tau_m$** |
| Delay limit with lag ×0.5 / ×1.5 / ×2 | 15.8 / 22.7 / 16.2 ms | **13.5 / 22.2 / 15.9 ms** |
| Nominal loop gain | 1.000 in every direction | **1.069 at most, 0.932 at least** |
| Loop gain with 20 ms of delay | 6.28 | **9.43** |
| $\bar\gamma$ | 13.41 | **16.58** (same combination) |
| $r_{\text{LP}} - r_H$, largest | 0.032 | **0.048** |

- **What stands.** Θ is the same set: 32 of the 36 combinations are stable. The structured bounds, the mass and drag predictions, Target Result 1 and the hard-layer rule do not change.
- **The simulator's shift is recorded separately.** Its steps cross at 23.53 ms for $h = 1$ ms, because thrust acts about $h/2$ early. That is never added to the limit.
- **Margins.** One-axis phase margins now overstate the delay limit (24.4 ms). The largest eigenvalue of the coupled loop gives it correctly (entry 06, section 12).

## 2026-12-28 — The delay buffer of `plant07.py` corrected (entry 07)

It released every command one plant step early, so "20 ms" was 19 ms. It is now exact and tested. Only two nonlinear runs of check 07 used it, and their verdicts did not change.

## 2026-12-28 — Lift compensation in the nominal MPC (entry 08, section 7)

- **Decision.** The nominal MPC compensates for the thrust that tilting costs, $\Delta T = m(|\mathbf a + g\,\mathbf e_3| - (a_z + g))$, with $\mathbf a$ the *planned* acceleration, sent through the same motor-lag inversion as the other feedforward terms. It sits inside the QP, so the box and the rate limit hold for the real command.
- **Principle.** **Known physics belongs in the nominal model, so that the residual only has to learn what is unknown.** Left in, this error was 16 times the effect of a 20 ms delay, and a residual would mostly have learned a known formula.
- **Only from the plan.** Never from the measured state and never from a learned value. So it is feedforward: the feedback gain, the closed-loop matrix, the delay limit, Θ and $\bar\gamma$ are unchanged.
- **It is part of the nominal design.** "The nominal MPC is never modified" means never modified *by the learned correction*, which still only shifts the reference.
- **Switch.** `lift_compensation = false` gives the controller of Phase 3.
- **Alternative rejected.** Using the measured tilt. It would be more accurate off the plan, but it is feedback and would change the loop.
- **Result.** Figure-8 10.9 to 2.6 mm, circle 15.3 to 4.1 mm.

## 2026-12-28 — The circle's fade-in is 2.5 s

Radius 0.5 m and period 3 s are kept. The fade-in goes from 1.5 to 2.5 s, the shortest quarter second for which the *planned* tilt stays below 20° (19.5° at most, against 28.3°). It was chosen from the plan, before any flight.

## 2026-12-28 — Rule for Phase 4: lag and delay are measured as paired flights

- **Rule.** The effect of a lag error or a delay is measured **only** as a paired comparison: two flights with the same plan, the same controller and the same settings, one with the fault and one without. The effect is the difference between the two flown paths, not the difference between two RMS errors.
- **Why.** These effects are below 1 mm on the figure-8, and the error without any fault is larger (2.6 mm, and 10.9 mm before lift compensation). The plain error can even mislead: without compensation it *fell* from 10.94 to 10.87 mm when 20 ms of delay was added, while the paired cost was 0.71 mm.
- **Same controller in both flights.** Lift compensation itself changes the paired cost (0.71 to 0.80 mm at 20 ms), so pairs are never formed across controllers.

## 2026-12-29 — The nominal controller is frozen

- **Decision.** The nominal controller is frozen as it stands. This was the last change before Phase 4:

| Item | Frozen value |
|---|---|
| Feedforward | `exact_full`: the exact rigid-body feedforward from the plan, with the full inertia matrix (entry 08, section 8) |
| Prediction model, terminal cost, feedback gain | the linear hover model with the diagonal inertia, unchanged |
| Weights and constraints | those of entry 06, sections 4 and 5, unchanged; the box, rate and tilt limits hold for the real command and the real tilt |
| Period and horizon | 10 ms, $N = 20$, implementation (b) |
| Circle | radius 0.5 m, period 3 s, **fade-in 3.0 s** (planned tilt 16.3° at most, chosen from the plan) |

- **Rule.** Any later change to any of these needs a new dated decision here, **and all earlier results must then be rerun**.
- **What it replaces.** The lift compensation of 2026-12-28 becomes the setting `lift`; `off` and `exact_diag` also remain, for comparison only. The circle's fade-in of 2.5 s is superseded.
- **Principle.** As on 2026-12-28: known physics belongs in the nominal model, so that the residual only has to learn what is unknown. The feedforward comes from the plan only, never from the measured state or a learned value. So the feedback gain, the closed-loop matrix, the delay limit (23.02 ms), Θ and $\bar\gamma$ (16.58) are unchanged.
- **One prediction had failed in part** (E7: what is left is not purely vertical). The prediction had left out a term; the controller was not changed. The explanation was accepted before this freeze (entry 08, section 8).
- Settings: [configs/phase3_nominal.toml](../configs/phase3_nominal.toml). Results: [phase3c_results.md](../experiments/phase3c_results.md).

## 2026-12-29 — No-fault error floor, and when an effect may be claimed

For the frozen controller, position RMS over the interior (without the first 1.5 s and the last 1 s):

| Flight | No-fault error floor (MuJoCo, $h$ = 1 ms) | Simulator error (MuJoCo minus the continuous plant) |
|---|---|---|
| Hover | 0 | 0 |
| 0.1 m step | 0.096 mm | 0.0008 mm |
| 1 m/s line | 0.0012 mm | 0.0009 mm |
| Circle, fade-in 3.0 s | 0.019 mm | 0.0070 mm |
| Figure-8 | 0.065 mm | 0.019 mm |

- **Rule.** An effect is claimed only if it is **clearly larger than both** numbers of its flight.
- **The step's floor** is the tail of its own response, not a model error.
- **Lag and delay are still measured only as paired flights** (decision of 2026-12-28). The no-fault errors quoted there, 2.6 and 10.9 mm, belong to earlier settings; the rule stands.
- For scale: a 10 ms delay costs 0.387 mm on the figure-8 and 0.139 mm on the circle.

## 2026-12-29 — `src/` opened for the fault models of entry 07 (Phase 4A)

- **Decision.** The four mismatches of entry 07 may now be written in `src/`, in the **plant only**: mass, rotor drag, motor lag (thrust form, with the rotor-speed form as a separate variant) and injected delay, alone and combined.
- **What stays closed.** The oracle correction, the residual and the supervisor. No code for any of them may enter `src/`.
- **The controller is frozen and never knows about a fault.** No fault parameter reaches `src/nominal_mpc.py`, and its files do not change in this phase.
- **Zero fault means zero change.** With no fault, the plant is the committed MuJoCo interface, and its flights are bit-identical to those of Phase 3c (tested).
- **Drag in MuJoCo.** MuJoCo's own fluid drag stays off (decision of 2026-12-22). The rotor drag of entry 07 is applied by three extra body-fixed actuators whose force is minus the drag coefficient times the velocity along each body axis. MuJoCo then evaluates it at every Runge-Kutta stage, as `plant07.py` does. They exist only when there is drag.

## 2026-12-29 — The tilted circle is the aggressive flight; how lag and delay costs are stated

- **The tilted circle is a committed flight** (`[flights.tilted_circle]` in [configs/phase3_nominal.toml](../configs/phase3_nominal.toml)): $x = 0.15\sin wt$, $y = 0.15(\cos wt - 1)$, $z = 1 + 0.5\sin wt$ m, period 2 s, 2 s fade-in, 9 s. It was chosen from the plan only. It comes within 5 mN per rotor of the thrust ceiling without a fault. The controller stays frozen.
- **Its no-fault error floor is 0.42 mm and its simulator error 0.25 mm** ($h$ = 1 ms). The claim rule of 2026-12-29 applies with these two numbers.
- **Lag ×0.15 stays "unstable, not lost"** and is left out of later comparisons of corrections.
- **Wording.** "Lag and delay cost little tracking" is always said with "on the gentle flights of the grid". On the tilted circle they cost 5 to 41 mm, as much as drag ([phase4a2_results.md](../experiments/phase4a2_results.md)).

## 2026-12-29 — What to do when a registered prediction fails

- A failed prediction is **always recorded as failed**, and its threshold is never changed afterwards.
- Work may continue without asking **only if all three hold**:
  1. a diagnostic explains the failure in numbers;
  2. the cause is in the prediction, and not in the controller, the plant or a fault model;
  3. no conclusion changes.
- Otherwise the work stops before the next step, as before. Every failure is listed in the final report.

## 2026-12-29 — Plain errors below 1 mm on the tilted circle

The simulator error of this flight at $h$ = 1 ms (0.25 mm) is more than half of its no-fault floor (0.42 mm).
- **Paired results at 1 ms are fine**: the stepping is the same in both flights and cancels to within 0.3 %.
- **Any plain error below 1 mm on this flight must also be flown at 0.5 ms**, and quoted with its simulator error.

## 2026-12-29 — The centre-of-mass offset becomes the fifth training fault (entry 07, section 11)

- **Decision.** The offset of the centre of mass from the geometric centre, deferred in entry 07, is brought into the study as a fifth fault. `src/` is opened for it, in the plant only.
- **Why.** The four faults of entry 07 contain steady pushes (mass, drag) and changed responses (lag, delay), but no **steady twist**. An off-centre battery or payload is an ordinary cause of one.
- **Grid.** 0.5, 1, 2 and 3 mm along body x, and 1 and 2 mm along the forward-left diagonal.
- **Tracked point.** The geometric centre, which is what a motion-capture system would report, stays the point that has to follow the plan.
- **What does not change.** The controller is frozen and does not know the offset. The mass fault stays a point mass at the centre of mass. The grid of the first four faults is not reopened, and the offset is not combined with them in this phase.

## 2026-12-29 — Four TEST-ONLY faults (entry 07, section 12)

- **Decision.** Four faults are added that are **never used for training, tuning or choosing a threshold**. They exist to test what happens when something new appears.

| Fault | Severities |
|---|---|
| Wind | steady side force of 3.5 % and 7 % of the weight; a 1 Hz gust of 7 % |
| Weak battery | all rotors deliver 90 % and 80 % of the commanded thrust |
| One weak rotor | 95 % and 90 % |
| Wrong inertia | ×0.7 and ×1.3 |

- **Stated openly.** These severities were chosen **after a quick pilot of the uncorrected MPC**, so they are not blind to how that controller behaves. The pilot is not part of this repository. **No learned model existed at that time**, so nothing learned can have been fitted to them.
- **Flown once** on the uncorrected MPC, on the figure-8 and the tilted circle, as the baseline. The next time they are flown is the final evaluation.
- **How they are kept apart.** They live in [src/held_out_faults.py](../src/held_out_faults.py), not in `src/faults.py`. They have their own type, which the training plant refuses. The list is handed out only for the purposes "uncorrected baseline" and "final evaluation". A test fails if any other file in `src/` or `experiments/` mentions the module.
- **`src/` scope.** Opened for these four faults in the plant only. The oracle, the residual and the supervisor stay closed.

## 2026-12-29 — Fault families, and what stays outside the study

- **Nine faults in four families**, placed from the flights ([phase4a2_results.md](../experiments/phase4a2_results.md), section 7):

| Family | Training | Test only |
|---|---|---|
| Steady push | mass; drag only at constant velocity | steady wind; weak battery |
| Steady twist | centre-of-mass offset | one weak rotor |
| Changed response | motor lag, delay | wrong inertia; weak battery as well |
| Fast or random | none | 1 Hz gust |

- **Drag fits only in part**: on curves its push turns with the motion. **A weak battery belongs to two families.** No fault of the study is truly random.
- **The statement about separation.** On gentle flights the faults separate by tracking cost, on the tilted circle they do not.
- **The margin computed at hover** may be quoted for flight only while no limit is active. With the thrust ceiling active for 40 % of the time (mass +20 % on the tilted circle), a disturbance no longer dies out at 22 ms.
- **Outside the study, to be listed as limitations:** sensor noise, ground effect, blade damage (vibration and unequal thrust maps), unequal motor lags, and hanging loads. The drone may meet all of them, and no result here says anything about them.

## 2026-12-29 — An L1 adaptive or offset-free MPC baseline is compulsory

- **Decision.** The final comparison must contain an L1 adaptive MPC or an offset-free MPC, with the same tuning budget as our method.
- **Why.** Both can remove steady pushes and twists **without learning anything**, and most of the error in this study is of that kind: 32 to 314 mm for mass, offset, wind, weak battery and weak rotor on the figure-8 and the tilted circle, against a few millimetres for the changed responses on gentle flights. A learned correction that only removes constant offsets would show nothing that these methods do not already do.
- **What it does not change.** The nominal MPC stays frozen, without a disturbance model (decision Q2). The baseline is a separate controller.

## 2026-12-29 — The record of the test-only flights is kept in git

**Decision.** `results/` stays ignored by git, with two exceptions: the raw record of the test-only faults on the uncorrected MPC. These flights were made once and may not be repeated before the final evaluation, so this is their only record.

| File | Bytes | SHA-256 |
|---|---|---|
| `results/phase4a2/heldout_fly.json` | 9574 | `ddf2dfdd740449af9d2f43350bc5d5c4fd4d18305aaaf06af370a9dfda230133` |
| `results/phase4a2/heldout_paths.npz` | 387451 | `f85380ff4bd17a51f278254a79579785ca99f6b2bf474c955e809ac3bcfc779a` |

**Rule.** The two files are never regenerated or edited. A copy with another hash is not the record.

## 2026-12-29 — `src/` opened for the oracle only (Phase 4B)

- **Decision.** The oracle correction of entry 08 may now be written in `src/` ([src/oracle.py](../src/oracle.py)). **The residual and the supervisor stay closed.** The MPC is frozen, and the correction enters only through its existing entrance, the `correction` argument, which shifts the position entries of the reference window.
- **What it is for.** Research question 1, first half: if the correction were perfect, how much of each fault could be removed by moving the target only?
- **The TEST-ONLY faults are not used anywhere in Phase 4B.** The oracle refuses any fault that is not a training fault.
- **Three corrections**, all planned before the flight they are used in, none reading the measured state:
  - *constant*: the best single position shift for the whole flight, fitted over the scored part of the flight. This is what a method that only removes a steady offset could reach.
  - *oracle*: the definition of entry 08 with $\lambda = 0.01$, from the linear loop with the true fault.
  - *iterated oracle*: the oracle, then **4 repeats, fixed in advance**. Each repeat flies the correction in MuJoCo and adds the oracle correction for the error that is left. It is our best estimate, not a proven optimum.
- **The constant gets the same 4 repeats**, so that "the oracle beats the constant" never means "it was given more help".
- **A repeat that does not lower the interior RMS is discarded.** The next one starts from the best correction so far with half the step. The best of the 5 flights is reported, so the iterated oracle can never be worse than the oracle. If a flight is lost, the next repeat tries half the correction.
- **The linear loop carries the frozen controller's exact feedforward.** Entry 08 wrote the oracle before that feedforward existed. Without it, the oracle would also "correct" an inertia error that the controller already removes. With the feedforward switched off, the oracle is that of the notebook to $10^{-12}$ (tested).
- **Alternative rejected for the iteration.** Repeating the whole regularised fit around the flown path keeps the 1 % that $\lambda$ leaves of every steady offset, however often it is repeated. Correcting the error that is left removes it.
- **The motor lag in rotor-speed form is left out.** It costs the same as the thrust form (F6). Lag ×0.15 is left out as decided on 2026-12-29.

## 2026-12-29 — Settled for Phase 4B: offset inertia, $\bar\gamma$, random faults

- **The inertia about the geometric centre stays as it is** in the centre-of-mass fault (entry 07, section 11).
- **To do before the hard layer is built:** recompute $\bar\gamma$ (16.58) with the centre-of-mass offset in the fault set. Its present value covers mass, drag, lag and delay only.
- **To decide before the hard layer is built** (found in Phase 4B, stage 3): the realizability ratio starts from the problem *without* the correction. In a flight that is already corrected, that problem can hit a limit although the corrected one does not, and the ratio is then always below 1. It gave 8 false alarms in 14. Nothing was changed.
- **Limitation:** the study has no truly random fault. The 1 Hz gust is a sine wave.

## 2026-12-30 — The realizability ratio will be redesigned before the hard layer

- **Decision.** Nothing is changed now. Before the hard layer is built, at least three versions are compared: (a) the present ratio; (b) one that starts from the *corrected* problem; (c) the share of the requested shift that is really delivered.
- **They are judged on NEW flights**, not on the 26 of Phase 4B, because those showed us the fault.

## 2026-12-30 — $\bar\gamma$ with the centre-of-mass offset: 20.10 (entry 10, section 8)

- **Corrected value.** $\bar\gamma = 20.10$: the 32 stable combinations, each with an offset of 3 mm in the worst of eight directions. The value 16.58 (2026-12-28, without the offset) is superseded. This closes the to-do of 2026-12-29.
- **Same worst combination** (drag ×4, lag ×1.5, 20 ms). The offset alone gives at most 1.25.

## 2026-12-30 — Error found: the mass estimator of entry 10 had the wrong sign (entry 10, section 9)

- **What was wrong.** $\delta z = +\kappa\hat d$ lowers the target of a heavy drone. It must be $-\kappa\hat d$.
- **What changes.** The exact limits: 29.5 / 1.87 for 0.1 s and none / 3.29 for 0.3 s (nominal / worst), instead of 9.0 / 4.83 and 19.0 / 13.6. At the worst combination the structured bound is 1.13 times below the limit, not 2.9 times.
- **What does not change.** The structured bound itself, its validity, and the decision to split the learned map into a fixed filter and a small network.

## 2026-12-30 — Corrections that read the state: a stand-in, no `src/` change (Phase 4C)

- **Decision.** The stand-in is the oracle plus $g\,S_\delta K$ times the scaled deviation from the plan, one channel at a time, and the averaging mass estimator alone. It lives in `experiments/phase4c_common.py`, as a wrapper around the frozen MPC. `src/` stays as it is; the residual and the supervisor stay closed.
- **The limits used for the flights are those of the simulator's own 1 ms steps**, because that is the plant that is flown. They differ from the exact plant by up to 18 % (tilt, against, 20 ms).
- **Harmful** means: control lost, or an error more than 10 % and more than 0.1 mm above the same flight without the part that reads the state.
- **The replay test is flown in three forms.** The same start repeats the flight bit for bit by construction. The discriminating test is whether a 1 mm difference, which grows with the live correction, dies out with the frozen one.
- **The TEST-ONLY faults are not used.**

## 2026-12-30 — One more baseline: estimate the fault sizes, no network

- **Decision.** The final comparison gets baseline 13: an online estimate of mass, drag and centre-of-mass offset, put into the known physics (the oracle's equations with estimated instead of true values). **It is planned, not built.**
- **Why.** These faults are a few unknown numbers in equations that we know. A network has to beat a method that only estimates those numbers, or it is not needed for them. Lag and delay are not estimated by this baseline.
- **It has the same tuning budget as the others.** It also reads the state, so its loop gain must be checked as in entry 10, sections 9 and 10.

---

## 2026-11-12 — Critical open problem before entry 05 and beyond: F-2

**The reference correction for a dynamic (zero-DC) mismatch is undefined.** The proposal maps the predicted mismatch to "the reference offset that cancels it at steady state". Motor-lag error and delay do not move the equilibrium (entry 04), so they have no steady-state effect, and such a map has nothing to cancel for them. It either does nothing, or, through a noisy prediction, injects a purely state-dependent signal that adds loop gain.

**Consequence.** Entry 08 must define the correct reference correction for zero-DC mismatches, for example a horizon-wise correction computed from the MPC's prediction model rather than from its steady state, **before** any realizability work (entry 09) or oracle test (Phase 4) begins. Without that definition the oracle test of research question 1 is ill-posed for lag and delay. Mass and drag are unaffected, since both have a steady-state effect.

**Two related notes.**
- **The "hurts" regime may weaken or vanish.** With the identified lag now in the nominal model (Q1), the unmodelled lag is only the error in $\tau_m$. With injection at the reference, the correction passes through the constraint-aware MPC. Both weaken the mechanism that harmed the earlier study. If the regime disappears for lag errors, that is a finding to report, and delay becomes the main test case.
- **The predictions of entry 04 are provisional** and must be **re-registered after entry 06**, once the controller's horizon, weights and crossover frequency are fixed and the margins can be computed.

> **Resolved (2026-11-12, entry 08).** The correct correction is the oracle of entry 08, a regularised least-squares reference correction along the trajectory. For zero-DC mismatches it is zero on set-points and nonzero only on moving references. See the entry-08 decision above. The predictions were re-registered after entry 06 as required.
