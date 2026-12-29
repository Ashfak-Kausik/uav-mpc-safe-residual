# 08 — The Reference Correction

*Derivation notebook, entry 08. Resolves the two open problems that every later entry depends on: what the "correct" reference correction is for each mismatch, including those with no steady-state effect (audit F-2), and what the reference supplied to the MPC contains (F-7). Implemented in [checks/ref08.py](checks/ref08.py); every number is computed in [checks/check_08_reference_correction.py](checks/check_08_reference_correction.py). The analysis uses the linear closed loop of entries 06–07 (implementation b, thrust estimate), and checks that no constraint becomes active along the test trajectories, so that the unconstrained law is the MPC.*

> **Corrected 2026-12-28 (full inertia).** The numbers in this entry were computed for a plant with the MPC's *diagonal* inertia. The simulated plant has the *full* matrix (entry 03). The old numbers are kept where they stand; section 6 gives the corrected ones and supersedes them.

---

## Why this entry exists

The proposal maps a predicted mismatch to "the reference offset that cancels it at steady state". Entries 04 and 07 showed why that is not enough. Motor-lag error and delay have no steady-state effect, so such a map has nothing to cancel, and they are exactly the mismatches that bring the loop near its stability limits. Without a definition of the right correction, the oracle test of research question 1 is ill-posed: one cannot ask whether a perfect correction helps when "perfect" is undefined. This entry gives that definition and works out what it implies.

---

## 1. Taxonomy: feedforward and feedback corrections

The single most important distinction for this project is not *what* a correction is for, but *what it depends on*.

**A note on symbols.** Four letters change meaning in this entry. $\mathbf S$ is the response matrix of the oracle (in entry 06, a matrix of the unconstrained law). $T$ in section 3 is the closed loop's reference-to-output gain, not a thrust. λ is the oracle's regularisation weight, not an eigenvalue. $\mathbf R$ is the input weight of the cost, as in entry 06.

**A feedforward correction** $\Delta r_k$ depends only on time, the planned reference, and slowly varying parameters (a mass, a drag coefficient, a delay), but **not on the measured state**. It enters the closed loop as an exogenous input. The closed loop's dynamics, and therefore its eigenvalues, are unchanged. Formally, with closed-loop state $\mathbf z_k$,

$$\mathbf z_{k+1} = \mathbf A_{\text{cl}}\,\mathbf z_k + \mathbf B_r\,(\text{plan} + \Delta r)_k ,$$

and $\mathbf A_{\text{cl}}$ does not contain $\Delta r$. So a feedforward correction **cannot create or remove a stability cliff**. It changes tracking, nothing else. The check confirms this directly: the response to an initial perturbation is identical, to machine precision, with and without an arbitrary feedforward correction.

| Symbol | Meaning | Units |
|---|---|---|
| $\mathbf z_k$ | State of the whole closed loop at step $k$: plant, thrust estimate and commands in flight | mixed |
| $\mathbf A_{\text{cl}}$ | Closed-loop matrix; its eigenvalues decide stability | mixed |
| $\mathbf B_r$ | Matrix through which the reference enters the loop | mixed |
| plan | Planned reference trajectory | m, rad |
| $\Delta r$, $\Delta r_k$ | Correction added to the reference, at step $k$ | m, rad |

**A feedback correction** depends on the measured or estimated state. Take a linear one, $\Delta r_k = \mathbf K_c\,\mathbf x_{\text{rigid},k}$, applied as a constant shift over the horizon. The MPC's input then gains a term $\mathbf F_{\text{pos}}^{\Sigma}\mathbf K_c\,\mathbf x_k$, where $\mathbf F_{\text{pos}}^{\Sigma}$ is the gain of a horizon-constant position shift. The closed-loop matrix becomes $\mathbf A_{\text{cl}}(\mathbf K_c)$. **A feedback correction adds a loop, so it moves the cliffs, in either direction.** How much depends sharply on which state it feeds back. The delay cliff of the trajectory law is 24.6 ms; under three forms of feedback correction:

| Symbol | Meaning | Units |
|---|---|---|
| $\mathbf K_c$ | Gain of the feedback correction, from state to reference shift | mixed |
| $\mathbf x_{\text{rigid},k}$ | The 12 rigid-body states at step $k$ (written $\mathbf x_k$ after that) | mixed |
| $\mathbf F_{\text{pos}}^{\Sigma}$ | Gain from a reference shift, held over the whole horizon, to the MPC's command | N/m, N/rad |
| $\mathbf A_{\text{cl}}(\mathbf K_c)$ | Closed-loop matrix, which now depends on the correction's gain | mixed |
| $c$ | Lead of the velocity correction, in control periods (table below) | none |

| Feedback correction $\Delta r = \mathbf K_c\mathbf x$ | Gain | Delay cliff |
|---|---|---|
| on measured velocity (a "lead" of $c$ periods) | $c = -2 \dots +4$ | 24.5–24.6 ms (moves < 0.1 ms) |
| on position | $-0.5 \dots +1$ | 24.4–24.9 ms (moves < 0.35 ms) |
| on **tilt** | −0.2 m/rad | **20.8 ms** (narrows 15 %) |
| on **tilt** | −0.1 m/rad | 22.6 ms |
| on **tilt** | +0.1 m/rad | 26.7 ms |
| on **tilt** | +0.2 m/rad | **29.0 ms** (widens 18 %) |

Velocity and position feedback act on the slow outer loop and hardly matter. **Tilt feedback acts on the attitude loop, where the gain is (entry 07), and moves the cliff by 15–18 percent.**

**The connection to the earlier study.** Its learned residual was fed the measured state, so it was a *feedback* correction. A feedback correction can narrow a cliff, which is the "hurts" mechanism. An accurate learned model does not protect against this, because accuracy is about the size of the correction and the cliff depends on its *state sensitivity*.

**What entry 10 must bound** is therefore the state sensitivity (Lipschitz constant) of the learned map. That must include its sensitivity to **tilt and attitude**, not only to position or velocity, measured against the tilt-inclusive closed-loop gain found in entry 07.

---

## 2. The reference content (resolves F-7)

**Decision: the MPC tracks a reference *trajectory* over its horizon.** The plan supplies, at every sample, the position and yaw and their analytic derivatives up to fifth order. The MPC builds its state and input references over the horizon by the linear, small-angle, differential flatness of the lagged hover model (entries 02–04):

| Reference | From |
|---|---|
| position, yaw | $\mathbf r$ |
| velocity, yaw rate | $\dot{\mathbf r}$ |
| roll $= -\ddot y/g$, pitch $= \ddot x/g$ | $\ddot{\mathbf r}$ |
| body rates $\omega_x = -\dddot y/g$, $\omega_y = \dddot x/g$ | $\dddot{\mathbf r}$ |
| delivered thrusts $\mathbf f = \mathbf M^{-1}(m\ddot z,\ -I_{xx}y^{(4)}/g,\ I_{yy}x^{(4)}/g,\ I_{zz}\ddot\psi)$ | $\mathbf r^{(4)}$ |
| commanded thrusts $\mathbf u_{\text{ref}} = \mathbf f + \tau_m\dot{\mathbf f}$ (inverts the motor lag) | $\mathbf r^{(5)}$ |

| Symbol | Meaning | Units |
|---|---|---|
| $\mathbf r$, $\dot{\mathbf r}$, $\dots$, $\mathbf r^{(5)}$ | Planned position and yaw, and their time derivatives up to the fifth | m, rad, per sⁿ |
| $\ddot x$, $\dddot x$, $x^{(4)}$ | Second, third and fourth time derivative of $x$ (same for y and z) | m/s², m/s³, m/s⁴ |
| $\omega_x$, $\omega_y$ | Roll and pitch rates | rad/s |
| $I_{xx}$, $I_{yy}$, $I_{zz}$ | Moments of inertia about the body axes | kg·m² |
| $\ddot\psi$ | Yaw angular acceleration | rad/s² |
| $\mathbf M^{-1}$ | Inverse mixer: wrench to rotor thrusts (entry 01) | 1 and 1/m |
| $\mathbf f$, $\dot{\mathbf f}$ | Delivered thrusts that the plan needs, as deviations from hover, and their rate | N, N/s |
| $\tau_m$ | Motor time constant | s |
| $\mathbf u_{\text{ref}}$ | Commanded thrusts that produce $\mathbf f$ through the lag | N |

The cost becomes $\sum\|\mathbf x_k - \boldsymbol\xi_k\|_{\mathbf Q}^2 + \|\mathbf u_k - \mathbf u_{\text{ref},k}\|_{\mathbf R}^2 + \|\mathbf x_N - \boldsymbol\xi_N\|_{\mathbf P}^2$. The constraints, horizon, weights and implementation (b) are as in entry 06. The artificial steady state of MPC for tracking is dropped. Its purpose was feasibility under reference changes with a terminal set, and decision Q2 already makes feasibility trivial without one.

| Symbol | Meaning | Units |
|---|---|---|
| $\mathbf x_k$, $\mathbf u_k$ | Predicted state and command, $k$ periods ahead | mixed, N |
| $\boldsymbol\xi_k$ | State reference at that step, built from the table above | mixed |
| $\mathbf u_{\text{ref},k}$ | Input reference at that step | N |
| $\mathbf Q$, $\mathbf R$, $\mathbf P$ | State, input and terminal weights of entry 06 | mixed |
| $N$ | Horizon length in control periods, 20 | none |
| $\lVert\mathbf x\rVert_{\mathbf Q}^2$ | Weighted square, $\mathbf x^\top\mathbf Q\,\mathbf x$ | none |

**Properties** (checked):
- The feedback part of the unconstrained law is exactly the LQR gain $\mathbf K$ (difference $10^{-13}$).
- The cliffs are those of entry 06 to within 0.03 ms and 0.005: delay 24.6 ms; lag 0.186 and 2.86.
- **The 1 m/s ramp is tracked with no steady lag** ($10^{-12}$ m), where the constant set-point of entry 06 lags 0.476 m.
- A figure-8 at 0.83 m/s and 19° of tilt is tracked to 0.0005 mm RMS on the nominal plant, against 232 mm with a constant set-point.

**The correction is never differentiated.** A first version derived the feedforward by finite differences of the reference samples, so a correction added to the reference was differentiated too. The fifth-order central difference weights its samples by up to $2.5/\Delta t^5 = 2.5\times10^{10}$, so any sample-to-sample roughness is amplified enormously. In that discarded version, commands reached about ±100 N against a box of ±0.05 N, and a step became a 2000° "tilt". These figures were observed in the discarded code and are not part of the standing checks; the amplification factor is. The rule is therefore:
- **feedforward is computed only from the plan's analytic derivatives;**
- **a correction $\Delta r$ shifts only the position and yaw entries of the reference over the horizon.**

This also matters for entry 09: a correction must not be able to reach the actuators through a differentiator.

**The constant set-point version** (entry 06's MPC for tracking) is kept as an **ablation**, and every baseline uses the same reference treatment as the method it is compared with.

---

## 3. The oracle (makes research question 1 well posed)

**Definition.** Over a window of the trajectory, the true closed loop, with the mismatch, maps a reference correction linearly to the output: $\mathbf y = \mathbf y_0 + \mathbf S\,\Delta\mathbf r$. Here $\mathbf y_0$ is the output without correction and $\mathbf S$ is built from the loop's impulse responses. The **oracle correction** is

$$\Delta\mathbf r^\star = \arg\min_{\Delta\mathbf r}\ \|\mathbf y_0 + \mathbf S\Delta\mathbf r - \mathbf r_{\text{des}}\|^2 + \lambda\|\Delta\mathbf r\|^2 = (\mathbf S^\top\mathbf S + \lambda\mathbf I)^{-1}\mathbf S^\top(\mathbf r_{\text{des}} - \mathbf y_0).$$

| Symbol | Meaning | Units |
|---|---|---|
| $\Delta\mathbf r$ | Position corrections at every sample of the window, stacked | m |
| $\Delta\mathbf r^\star$ | The oracle: the best such correction | m |
| $\arg\min$ | "The value that minimises" | — |
| $\mathbf y$, $\mathbf y_0$ | Position over the window with the correction, and without it | m |
| $\mathbf S$ | Response matrix: how each correction sample moves each output sample | none |
| $\mathbf r_{\text{des}}$ | Desired position over the window (the plan) | m |
| $\lambda$ | Regularisation weight, 0.01: the price of a large correction | none |
| $\mathbf I$ | Identity matrix | none |

Corrections are allowed from the first full window to 0.5 s before the end, since a correction's effect after the window would go unscored.

**The choice $\lambda = 0.01$.** Both terms are in metres, so λ is dimensionless. In the frequency domain the solution inverts the closed loop's reference-to-output gain $T$ only where $|T|^2 \gtrsim \lambda$, i.e. where $|T| \ge 0.1$ (−20 dB). Above the loop's bandwidth, where $|T| \to 0$, the oracle does not try to invert a gain it cannot use. That would demand huge corrections for negligible benefit, and would leave the realizable region that entry 09 measures. A side effect, visible below: steady corrections come out scaled by $1/(1+\lambda) = 0.99$.

| Symbol | Meaning | Units |
|---|---|---|
| $T$ | Closed loop's reference-to-output gain at a given frequency; not a thrust | none |
| $\lvert T\rvert \gtrsim 0.1$ | Region where the loop still responds enough for a correction to be worthwhile | none |
| $1/(1+\lambda)$ | Factor by which steady corrections come out small, 0.99 | none |

**(a) Mass and drag: the oracle is the steady-state offset of the proposal.**
- **Mass:** for a 20 percent mass error on a hover set-point, the oracle is a constant altitude shift of **104.03 mm**. That is exactly the steady offset (105.07 mm) divided by $1+\lambda$, to $10^{-5}$ mm.
- **Drag:** for 4× drag on the 1 m/s ramp, the oracle is a constant lead of 93.8 mm against a steady lag of 94.8 mm. That is again the offset divided by $1+\lambda$, to within 1.5 percent.

For mismatches with a steady-state effect, the proposal's map Γ is therefore the correct correction, and the oracle reduces to it.

**(b) Lag error and delay: zero on set-points, nonzero on trajectories (the resolution of F-2).** On a held set-point, the oracle for 20 ms of delay and for ×1.5 or ×0.5 lag error is **exactly zero**: these mismatches change nothing at rest, so there is nothing to correct. On the figure-8 it is not zero (up to 2.96 mm at 20 ms). **This is the resolution of F-2.** The correct correction for a zero-DC mismatch is not a steady offset. It is a time-varying correction along the trajectory, which exists only when the reference moves, and which the steady-state map of the proposal cannot represent.

**(c) Is the delay oracle a time advance of the reference by about $D$? Tested: no.**
- **Not an advance.** The best pure time advance $\mathbf r(t+\tau) - \mathbf r(t)$ fits it with $\tau = 1$ ms, not 20 ms, and leaves 85 percent of it unexplained.
- **Not a single derivative.** No single derivative of the plan explains it ($R^2 \le 0.56$). Jointly, the plan's first to fifth derivatives explain 95 percent ($R^2 = 0.948$).
- **Small, and linear in $D$.** Its peak is 1.45 mm at 10 ms and 2.96 mm at 20 ms, and it is **5.6 times smaller** than a naive advance $D\,v_{\max} = 16.6$ mm.

| Symbol | Meaning | Units |
|---|---|---|
| $D$ | Injected delay | s |
| $\tau$ | Time advance of the reference that is being fitted; not a torque or a motor constant | s |
| $\mathbf r(t+\tau) - \mathbf r(t)$ | Correction that such an advance would give | m |
| $R^2$ | Share of the oracle's variation that the fit explains; not a weight | none |
| $v_{\max}$ | Highest speed on the trajectory | m/s |

The reason: the flatness feedforward and the feedback loop already absorb most of a delay's effect on a smooth trajectory. A delay of 20 ms costs only 0.68 mm RMS on the figure-8. What remains is a small, filtered, multi-derivative correction, not a time shift. **Delay hurts this loop through its stability margin, not through its tracking error.** A learned delay correction therefore has little tracking to gain and loop-gain risk to carry, which is a direct input to the supervisor's trust policy.

**(d) A feedforward oracle cannot move a cliff.** By section 1, the oracle (a precomputed sequence) leaves the closed-loop eigenvalues unchanged:
- **Inside the admissible set** (20 ms of delay), a 1 mm perturbation added on top of the oracle-corrected run decays.
- **Beyond the cliff** (30 ms), it grows more than a hundredfold, whatever the correction.

So within Θ the oracle improves tracking, and beyond a cliff no feedforward correction can restore stability. There the nominal loop is itself unstable: Assumption 2 fails, and the supervisor has no claim to make. Its only meaningful action, zero trust, does not help either. This is precisely why Θ bounds the scope (entry 07).

**How much preview does the oracle need?** The full oracle is non-causal in both directions. About half its weight falls on *past* errors, which are measured anyway. On the future side, 95 percent of its weight lies within **1.1 s for delay** and 0.38–0.46 s for the other mismatches. That is far more than the MPC's own 0.2 s horizon window. Limiting the preview, with the same weights masked and not re-optimised, so this is a lower bound:

| Preview available | Delay 20 ms | Mass +20 % | Drag ×4 | Lag ×1.5 |
|---|---|---|---|---|
| none (past errors only) | **−88 %** (worse) | −63 % | −90 % | −83 % |
| 0.21 s (the horizon window) | 72 % | 80 % | 93 % | 87 % |
| 0.5 s | 95 % | 97 % | 98 % | 96 % |
| unlimited | 97 % | 99 % | 98 % | 97 % |

*(Fraction of the tracking error removed on the figure-8.)*

Two consequences follow.
- **A planned trajectory supplies the preview.** The whole plan is known in advance, and 0.5 s captures 95 percent or more. A learned approximator of the oracle must therefore receive at least about 0.5 s of plan preview as input.
- **A correction computed from past errors alone makes tracking worse in every case.** That is the feedback-correction danger of section 1, appearing in the oracle itself.

---

## 4. The learned correction's job

The learned residual of the proposal approximates the oracle. It predicts $\Delta\mathbf r^\star$ from three inputs: the plan preview (about 0.5 s or more), the measured state, and the recent inputs (which carry the actuator state the mismatch hides in). Two things follow, and both carry into entries 09 and 10.

1. **The oracle is feedforward; its approximator is not.** The oracle depends on the plan and on the mismatch parameters, not on the state. The approximator sees the state, so it becomes a *feedback* correction whether we like it or not. Its state sensitivity, above all to attitude (section 1), is what can narrow a cliff. **Entry 10 must bound that sensitivity**, and the hard layer must scale the correction down where the bound is violated.
2. **The oracle's size is the most any correction can usefully achieve.** For mass and drag it is large: tens to hundreds of millimetres removed. For lag error and delay it is small: about a millimetre. **Entry 09** asks whether a requested correction can be delivered by the rotors within the horizon (the realizability ratio). Its inputs are the oracle's $\Delta\mathbf r$ and the MPC's sensitivity $\mathbf F_{\text{pos}}$ of the input to a position shift over the horizon.

---

## 5. Tests over the admissible set

**Test trajectories:**
- a 0.1 m step in x (a set-point, with no plan derivatives);
- a 1 m/s ramp, entered smoothly over 1 s;
- a figure-8, $x = 0.28\sin(\omega t)$, $y = 0.14\sin(2\omega t)$, with a period of 3 s, faded in over 1.5 s. Its peak speed is 0.83 m/s and its peak acceleration 3.4 m/s², which is 19° of tilt, inside the 20° soft limit and far inside the authority limits of entry 04.

Along all three, nominally and at mass +30 %, delay 20 ms and lag ×2, the commanded thrusts stay inside the box and rate limits and the tilt inside its soft limit. So the unconstrained (linear) analysis *is* the MPC on these tests.

**The oracle's tracking gain over the nominal MPC, figure-8, every single-mismatch point inside Θ** (RMS error over the interior, excluding the first 1.5 s and the last 1 s):

| Mismatch | Nominal MPC | With oracle |
|---|---|---|
| mass 0.8 / 0.9 / 1.1 / 1.2 / 1.3 | 105 / 53 / 53 / 105 / 158 mm | 1.0 / 0.5 / 0.5 / 1.0 / 1.5 mm |
| drag ×1 / 2 / 4 / 8 / 16 | 11 / 21 / 39 / 66 / 104 mm | 0.2 / 0.4 / 0.9 / 2.1 / 5.3 mm |
| lag ×0.3 / 0.5 / 0.7 / 1.3 / 1.5 / 2.0 | 1.5 / 1.1 / 0.6 / 0.6 / 1.1 / 2.1 mm | 0.05 / 0.03 / 0.02 / 0.02 / 0.03 / 0.07 mm |
| delay 5 / 10 / 15 / 20 ms | 0.17 / 0.34 / 0.51 / 0.68 mm | 0.006 / 0.012 / 0.017 / 0.023 mm |

The oracle improves tracking at every one of the 20 points, removing more than 90 percent of the error at each (at least 95 percent at all but drag ×16). Note the scale, though. Mass and drag errors are tens to hundreds of millimetres. **Lag-error and delay errors are around a millimetre, so in absolute terms there is little to correct.** This sharpens research question 1: for lag error and delay, a learned correction can at best gain a millimetre, while its feedback character can cost a cliff.

---

## 6. Correction (2026-12-28): the plant has the full inertia matrix

The controller is unchanged. Only the plant it is analysed on is corrected (entry 06, section 12).

| Quantity | Diagonal (superseded) | Full matrix (valid) |
|---|---|---|
| Delay cliff of the trajectory law | 24.59 ms | **23.02 ms** |
| Lag cliffs | 0.186 and 2.86 | **0.213 and 2.79** |
| Cliff with tilt feedback −0.2 / −0.1 / +0.1 / +0.2 m/rad | 20.8 / 22.6 / 26.7 / 29.0 ms | **19.5 / 21.2 / 24.9 / 26.9 ms** (−15 % / +17 %) |
| Figure-8 RMS, no mismatch | 0.0005 mm | **0.42 mm** |
| Figure-8 RMS, delay 5 / 10 / 15 / 20 ms | 0.17 / 0.34 / 0.51 / 0.68 mm | **0.44 / 0.52 / 0.64 / 0.77 mm** |
| Figure-8 RMS, lag ×0.3 / 0.5 / 0.7 / 1.3 / 1.5 / 2 | 1.5 / 1.1 / 0.6 / 0.6 / 1.1 / 2.1 mm | **1.6 / 1.2 / 0.8 / 0.8 / 1.1 / 2.1 mm** |
| **Paired** path change by a delay of 10 / 20 ms | 0.34 / 0.68 mm | **0.34 / 0.68 mm** (unchanged) |
| Error left with the oracle, all lag and delay points | 0.006 to 0.07 mm | **0.010 to 0.07 mm** |
| Largest oracle correction at 20 ms, paired | 2.96 mm | **3.01 mm** |
| Future samples that hold 95 % of the delay oracle's weight | 112 (1.1 s) | **130 (1.3 s)** |
| Delay 20 ms, benefit with preview 0 / 0.21 / 0.5 s | −88 / 72 / 95 % | **−93 / 73 / 93 %** |

The mass and drag rows, the steady offsets and the zero oracle on set-points do not change. The oracle still removes more than 90 percent of the error at all 20 points.

**Two effects that must not be mixed.** The inertia simplification now costs 0.42 mm on the figure-8 without any fault. That is as large as the effect of a delay. A run with a delay therefore shows *both* effects, and its plain error no longer measures the delay. The **paired** difference does: fly the same plan with and without the delay and subtract the two paths. It gives 0.34 and 0.68 mm with either inertia.

The oracle shows the same thing. The plain 20 ms oracle also corrects the inertia error, and the plan's derivatives explain only 72 percent of it. The paired oracle (with the delay minus without) behaves exactly as section 3(c) says: not a time advance, linear in $D$, and 94 percent explained. This is why lag and delay effects are measured only as paired flights ([decisions.md](decisions.md)).

---

## 7. Lift compensation (2026-12-28): the thrust that tilting costs

*Added after Phase 3 flew the nominal MPC in MuJoCo and measured where its error comes from. The prediction below was written before the compensated controller was built.*

**The problem in plain words.** The rotors push along the body's own z axis. When the vehicle tilts, part of that push goes sideways, and less of it holds the vehicle up. The linear model of section 2 does not know this: at any tilt it believes that thrust $T$ gives vertical acceleration $T/m - g$. So on every curve the vehicle sinks, until the position error is large enough for the feedback to ask for the missing thrust. Phase 3 measured this as 10.8 mm of the 10.9 mm RMS on the figure-8. It is about 16 times the effect of a 20 ms delay.

**The missing thrust.** To follow the plan, the rotors must provide the force $m(\mathbf a + g\,\mathbf e_3)$: it accelerates the vehicle by $\mathbf a$ and carries its weight. A rotor force points along the body z axis only, so the body must point along this vector and the thrust must equal its length, $m\,|\mathbf a + g\,\mathbf e_3|$. The linear feedforward already asks for the vertical component, $m(a_z + g)$. The difference is what it misses:

$$\Delta T = m\big(|\mathbf a + g\,\mathbf e_3| - (a_z + g)\big) \;\ge\; 0 .$$

The sign: a vector is never shorter than its vertical component, so $\Delta T$ is never negative. It always adds thrust. It is zero in hover and in purely vertical motion, and grows with the square of the tilt: at 19.7° (the peak of the figure-8) it is 5.8 percent of the weight.

**Through the motor lag.** Like every other feedforward term of section 2, $\Delta T$ is a *delivered* thrust, and the rotors are *commanded* through a lag. Inverting the lag needs the rate of $\Delta T$, which the plan's third derivative gives analytically:

$$\Delta\dot T = m\left(\frac{(\mathbf a + g\,\mathbf e_3)\cdot\dot{\mathbf a}}{|\mathbf a + g\,\mathbf e_3|} - \dot a_z\right), \qquad f_c = \frac{\Delta T}{4}, \qquad u_c = \frac{\Delta T + \tau_m\,\Delta\dot T}{4} .$$

Each rotor gets the same share, so the compensation makes no torque.

| Symbol | Meaning | Units |
|---|---|---|
| $\mathbf a$, $\dot{\mathbf a}$ | **Planned** acceleration and its rate ($\ddot{\mathbf r}$, $\dddot{\mathbf r}$, position part); never measured | m/s², m/s³ |
| $a_z$, $\dot a_z$ | Their vertical components | m/s², m/s³ |
| $\mathbf e_3$ | Unit vector pointing up | none |
| $g$, $m$ | Gravity, and the mass in the MPC's model | m/s², kg |
| $T$ | Total thrust | N |
| $\Delta T$, $\Delta\dot T$ | Missing thrust on the plan, and its rate | N, N/s |
| $f_c$, $u_c$ | Delivered and commanded compensation, per rotor | N |
| $\tau_m$ | Motor time constant in the model | s |

**Where it enters the QP.** Adding $u_c$ to the command after the solve would break the box and the rate limit. Adding it only to the input reference would also be wrong: the linear model would predict that the extra thrust makes the vehicle climb, and would remove it again. The model has to know both halves, that $u_c$ is commanded *and* that it is used up by the tilt. That is a change of variable. Split the real command and the thrust estimate into two parts:

$$\mathbf u = \mathbf v + \mathbf u_c(t), \qquad \hat{\mathbf f} = \tilde{\mathbf f} + \mathbf f_c(t) .$$

The part $\mathbf f_c$ only replaces the lift that tilting costs, so it does not appear in the linear motion. The part $\tilde{\mathbf f}$ obeys the old linear model, driven by $\mathbf v$. The QP is therefore the QP of section 2 in the variable $\mathbf v$, with the same Hessian and the same gradient. Only the limits are rewritten, because they apply to the *real* command $\mathbf v + \mathbf u_c$:

- box: $u_{\min} - \mathbf u_{c,k} \le \mathbf v_k \le u_{\max} - \mathbf u_{c,k}$;
- rate: $|\mathbf v_k - \mathbf v_{k-1} + \mathbf u_{c,k} - \mathbf u_{c,k-1}| \le \delta_{\max}$, and for the first step $|\mathbf v_0 + \mathbf u_{c,0} - \mathbf u_{-1}| \le \delta_{\max}$, with $\mathbf u_{-1}$ the real command in flight;
- tilt and altitude: unchanged in form.

The prediction of implementation (b) uses the same split: $\tilde{\mathbf f}_k = \hat{\mathbf f}_k - \mathbf f_c(t_k)$ and $\mathbf v_{k-1} = \mathbf u_{k-1} - \mathbf u_c(t_k)$.

| Symbol | Meaning | Units |
|---|---|---|
| $\mathbf u$, $\mathbf u_{-1}$ | Real command, and the real command in flight, as deviations from hover | N |
| $\mathbf v$ | Part of the command that the linear model sees; the QP's variable | N |
| $\hat{\mathbf f}$, $\tilde{\mathbf f}$ | Thrust estimate, and its part in the linear model | N |
| $\mathbf u_{c,k}$, $\mathbf f_c$ | The four equal compensation commands at horizon step $k$, and delivered thrusts | N |
| $u_{\min}$, $u_{\max}$, $\delta_{\max}$ | Box and rate limit of entry 06 | N |

**Why the feedback cannot change.** $\mathbf u_c$ and $\mathbf f_c$ depend on the plan and on time, and on nothing that is measured. Where no constraint is active, the command is $\mathbf u = \mathbf K\,\tilde{\mathbf x} + (\text{terms of the plan})$, with the same $\mathbf K$ as before. By section 1 this is a feedforward term: it enters as $\mathbf B_r$ times a signal, and $\mathbf A_{\text{cl}}$ does not contain it. So the gain, the closed-loop matrix, its eigenvalues, the delay limit (23.02 ms), Θ and $\bar\gamma$ are all unchanged. The learned correction does not touch it either: $\Delta T$ is computed from the plan *before* the correction is added.

**What it assumes.**
- *The vehicle flies the planned tilt.* If it is pushed away from the plan, the compensation is that of the plan, not of the actual tilt. Using the measured tilt would be more accurate, but it would be a feedback term, and it would change the loop.
- *The mass is the model's.* With a mass error, $\Delta T$ is wrong by the same fraction.
- *It corrects the length of the thrust, not its direction.* The tilt reference is still the small-angle $\ddot x/g$ (0.344 rad = 19.7° at the peak), where the exact angle is $\arctan(\ddot x/g)$ = 19.0°. Two errors remain: a vertical one, about one fourteenth of the old one, and a *horizontal* one of 3 to 4 percent of the planned acceleration.
- *The command is held over a period*, while $u_c$ varies smoothly. That is the same small error as for every other feedforward term.

**Prediction (2026-12-28, before the first compensated flight).** The forces that the linear model gets wrong on the plan are computed from the plan and fed into the linear closed loop (`force_error` in [checks/ref08.py](checks/ref08.py)). Without compensation this reproduces what Phase 3 measured, so the method can be trusted. RMS over the interior (from 1.5 s to 1 s before the end), in mm; the full inertia is in the calculation, the attitude kinematics (about 0.3 mm) are not:

| Flight | Without: calculated | Without: measured | **With: predicted** | **With: x / y / z** |
|---|---|---|---|---|
| Figure-8 | 10.6 | 10.9 | **2.6** (accept 2.0 to 3.2) | **1.3 / 2.2 / 0.4** |
| Circle, fade-in 1.5 s | 15.3 | 15.2 | **4.7** | **3.0 / 3.5 / 0.9** |
| Circle, fade-in 2.5 s ([decisions.md](decisions.md)) | 15.1 | not yet flown | **4.0** (accept 3.2 to 4.8) | **2.5 / 3.1 / 0.7** |

- **The mean sag** goes from −10.3 to **−0.4 mm** on the figure-8, and from −14.6 to **−0.6 mm** on the new circle.
- **The horizontal error does not improve.** Without compensation the feedback already supplies the missing thrust, late and at the price of a sag. So the total thrust, and with it the sideways push, is nearly the same in both cases.
- **Hover, the step and the line** change by less than 0.1 mm.
- **The delay limit and the paired cost of a delay do not change** (0.34 and 0.68 mm on the figure-8 for 10 and 20 ms).

**Result (2026-12-28, after the flights).** Interior RMS in MuJoCo, in mm:

| Flight | Without | With: predicted | With: measured | Measured x / y / z | Mean sag, with |
|---|---|---|---|---|---|
| Figure-8 | 10.94 | 2.6 | **2.64** | 1.26 / 2.32 / 0.15 | +0.02 |
| Circle, fade-in 2.5 s | 15.32 | 4.0 | **4.08** | 2.60 / 3.14 / 0.28 | +0.16 |

The size of the error is as predicted. The small remaining sag is not: −0.4 and −0.6 mm were predicted.

**One prediction failed: the paired cost of a delay does change.** On the figure-8 it rises from 0.34 to 0.39 mm at 10 ms and from 0.71 to 0.80 mm at 20 ms. The claim confused two things. The *loop* is unchanged, and so is the delay limit (checked: identical closed-loop matrix, and +0.20 1/s at 24 ms in MuJoCo, as before). But a delay also acts on the feedforward: $\mathbf u_c$ arrives late too, and that is a new plan-driven error. Two observations support this:
- On the MPC's own linear plant, where the loop is exactly the same, the cost already differs between the two controllers.
- Most of the change is sideways. Thrust that arrives late, multiplied by the tilt, gives a sideways force that opposes the delay's own sideways error. It cancels more of it without compensation (0.67 to 0.42 mm in y) than with it (0.67 to 0.59 mm).

So a paired comparison is only valid between flights of the *same* controller. (Diagnostic: `experiments/phase3b_delay_cost.py`.)

---

## 8. The exact rigid-body feedforward (2026-12-29)

*This replaces the lift-only compensation of section 7 as the default. The derivation and the predictions were written before the controller was coded.*

**The problem in plain words.** Section 7 corrected the *length* of the planned thrust. Three small-angle errors remain, all of them known physics:
- the planned tilt is $a/g$, where the exact angle is $\arctan(a/g)$, so the sideways push is up to about 4 percent too strong;
- the planned body rate is the derivative of the small angles, which is not the body rate of a vehicle that is already tilted;
- the planned torque uses the diagonal inertia and leaves out the gyroscopic term.

The cure is to ask what the *exact* rigid body must do to fly the plan, and to give the QP the difference between that and its own linear picture.

**Step 1: thrust and attitude.** The rotors must provide the force $m\mathbf b$, with $\mathbf b = \mathbf a + g\,\mathbf e_3$ and $\mathbf a$ the planned acceleration. They push along body z only. So the body z axis must be $\mathbf b/|\mathbf b|$ and the thrust $T = m|\mathbf b|$, exactly as in section 7.

This fixes the attitude up to a turn about body z, which the planned yaw ψ fixes. "Yaw" here is the heading that the controller itself measures (entry 06, section 2): $\mathbf q = \mathbf q_z(\psi)\otimes\mathbf q_{\text{tilt}}$, with no z component in $\mathbf q_{\text{tilt}}$. A different definition of yaw would hand the controller a yaw error that does not exist. Let $\boldsymbol\beta$ be the direction of $\mathbf b$ seen from the heading frame. The shortest turn that takes the vertical to $\boldsymbol\beta$ is

$$\boldsymbol\beta = \mathbf R_z(-\psi)\,\frac{\mathbf b}{|\mathbf b|}, \qquad \mathbf q_{\text{tilt}} = \frac{\big[\,1+\beta_z,\; -\beta_y,\; \beta_x,\; 0\,\big]}{\sqrt{2(1+\beta_z)}} .$$

The signs are those of entry 00: to push towards +x ($\beta_x > 0$) the pitch must be positive, nose down; to push towards +y the roll must be negative. As a rotation vector, which is the MPC's tilt state, this is

$$(\text{roll}, \text{pitch}) = \vartheta\,\frac{(-\beta_y,\ \beta_x)}{\sqrt{\beta_x^2+\beta_y^2}}, \qquad \vartheta = \arccos\beta_z .$$

**Step 2: body rate.** Entry 03 gives $\dot{\mathbf q} = \tfrac12\,\mathbf q\otimes[0,\boldsymbol\omega]$. Multiplying from the left by the conjugate $\mathbf q^*$ isolates the rate:

$$[0,\ \boldsymbol\omega] = 2\,\mathbf q^*\otimes\dot{\mathbf q} .$$

$\dot{\mathbf q}$ follows from the planned jerk through the chain rule. One consequence is easy to miss: when the tilt *direction* turns, as on the circle, $\omega_z$ is not zero even though the heading is constant.

**Step 3: torque.** Euler's equation (entry 03), solved for the torque:

$$\boldsymbol\tau = \mathbf I\,\dot{\boldsymbol\omega} + \boldsymbol\omega\times(\mathbf I\,\boldsymbol\omega) .$$

$\mathbf I$ is the *full* inertia matrix, here and nowhere else in the controller. The prediction model, the terminal cost and the feedback gain keep the diagonal matrix.

**Step 4: rotors and motor lag.** The mixer turns $(T, \boldsymbol\tau)$ into rotor thrusts, and the lag is inverted as before:

$$\mathbf f_e = \mathbf M^{-1}\begin{bmatrix} T \\ \boldsymbol\tau \end{bmatrix}, \qquad \mathbf u_e = \mathbf f_e + \tau_m\,\dot{\mathbf f}_e .$$

$\dot{\mathbf f}_e$ needs $\dot{\boldsymbol\tau} = \mathbf I\ddot{\boldsymbol\omega} + \dot{\boldsymbol\omega}\times\mathbf I\boldsymbol\omega + \boldsymbol\omega\times\mathbf I\dot{\boldsymbol\omega}$, and so $\ddot{\boldsymbol\omega}$. That is the fifth derivative of the position, the last one the plan supplies. All derivatives are analytic.

| Symbol | Meaning | Units |
|---|---|---|
| $\mathbf a$, $\mathbf b$ | Planned acceleration; $\mathbf a + g\,\mathbf e_3$ | m/s² |
| $\boldsymbol\beta$ | Direction of $\mathbf b$ in the heading frame (unit vector) | none |
| ψ, ϑ | Planned heading; exact planned tilt angle | rad |
| $\mathbf q$, $\mathbf q_z$, $\mathbf q_{\text{tilt}}$ | Exact planned attitude, and its heading and tilt parts | none |
| $\boldsymbol\omega$ | Exact planned body rate, body axes | rad/s |
| $\mathbf I$, $\boldsymbol\tau$ | Full inertia matrix; planned torque | kg m², N m |
| $\mathbf M$, $\tau_m$ | Mixer (entry 01); motor time constant | mixed, s |
| $\mathbf x_e$, $\mathbf f_e$, $\mathbf u_e$ | Exact planned state, delivered and commanded rotor thrusts | mixed, N, N |

**Where it enters the QP.** The same change of variable as in section 7, now for the state too. Section 2 gives the *linear* picture of the plan, $\boldsymbol\xi$ and $\mathbf u_{\text{ref}}$. The known planned parts are the differences

$$\mathbf x_c = \mathbf x_e - \boldsymbol\xi, \qquad \mathbf u_c = \mathbf u_e - \mathbf u_{\text{ref}},$$

and the QP works on $\tilde{\mathbf x} = \mathbf x - \mathbf x_c$ and $\mathbf v = \mathbf u - \mathbf u_c$. Position, velocity and yaw have no difference, so $\mathbf x_c$ is nonzero only in tilt, body rate and rotor thrust. When the vehicle is exactly on the exact plan, $\tilde{\mathbf x} = \boldsymbol\xi$: the QP sees a perfect linear flight and asks for nothing. Its Hessian and gradient are untouched.

**The limits, rewritten.** They must hold for the real command and the real tilt:
- box: $u_{\min} - \mathbf u_{c,k} \le \mathbf v_k \le u_{\max} - \mathbf u_{c,k}$, now with a different value for each rotor;
- rate: as in section 7, with the real command in flight for the first step;
- **tilt (new):** $-\theta_{\max} - \theta_{c,k} \le \tilde\theta_k \le \theta_{\max} - \theta_{c,k}$ for roll and for pitch, at $k = 1 \dots N$;
- altitude: unchanged, because $\mathbf x_c$ has no position part.

The exact tilt is *smaller* than $a/g$, so $\theta_c$ always points against the planned tilt, and the tilt limit now leaves *more* room on the side the plan leans to. Section 7 compared the small-angle tilt with the limit, which was slightly too strict.

| Symbol | Meaning | Units |
|---|---|---|
| $\boldsymbol\xi$, $\mathbf u_{\text{ref}}$ | Linear picture of the plan (section 2) | mixed, N |
| $\mathbf x_c$, $\mathbf u_c$ | Known planned parts of state and command | mixed, N |
| $\tilde{\mathbf x}$, $\mathbf v$ | What the QP works on | mixed, N |
| $\theta_{c,k}$, $\theta_{\max}$ | Roll or pitch part of $\mathbf x_c$ at horizon step $k$; tilt limit | rad |

**Why the feedback cannot change.** $\mathbf x_c$ and $\mathbf u_c$ depend on the plan and on time only. With no constraint active, $\mathbf u = \mathbf K(\mathbf x - \mathbf x_c) + (\text{terms of the plan})$. A disturbance of the state is multiplied by the same $\mathbf K$. The gain, the closed-loop matrix, the delay limit, the loop gains and $\bar\gamma$ are therefore the same.

**A yaw correction is not a new plan.** The known parts use the *planned* heading. A yaw correction shifts the yaw reference as before, but leaves $\mathbf x_c$ and $\mathbf u_c$ alone. A position correction is still exactly the same as moving the plan.

**What it assumes.** The model's mass and inertia are right; the vehicle is near the plan, in heading too; and yaw changes slowly over a horizon (all plans here have constant yaw). One error remains by construction: $\mathbf u_c$ is *held* for a period, while the plan needs it to vary smoothly, and the QP does not know that. The linear part $\mathbf u_{\text{ref}}$ has no such error, because the QP's own model contains the hold.

**Four settings.** `off`, `lift` (section 7), `exact_diag` (this section with the diagonal inertia), `exact_full` (default).

**Predictions (2026-12-29, before coding).** The plant is linearised about the *exact* planned motion, and the closed loop is simulated around it (`predict_flight` in [checks/exactff08.py](checks/exactff08.py)). Where Phase 3b has measurements, the method reproduces them: figure-8 10.76 (measured 10.94) and 2.59 (2.64); circle with 2.5 s fade-in 15.41 (15.32) and 4.13 (4.08). Interior RMS in mm, with the accepted range:

| Setting | Figure-8 | x / y / z | Circle, fade-in 3.0 s | x / y / z | Line |
|---|---|---|---|---|---|
| `off` | 10.8 (10.2 to 11.4) | 1.3 / 2.2 / 10.4 | 13.9 (13.2 to 14.7) | 2.5 / 2.4 / 13.5 | 0.056 |
| `lift` | 2.6 (2.3 to 2.9) | 1.3 / 2.2 / 0.1 | 3.5 (3.1 to 3.9) | 2.5 / 2.4 / 0.0 | 0.032 |
| `exact_diag` | **0.42** (0.35 to 0.50) | 0.40 / 0.11 / 0.06 | **0.23** (0.18 to 0.30) | 0.16 / 0.16 / 0.02 | 0.031 |
| `exact_full` | **0.06** (0.03 to 0.15) | 0.00 / 0.00 / 0.06 | **0.02** (0.01 to 0.08) | 0.00 / 0.00 / 0.02 | below 0.01 |

The other predictions (delay pairs, mass, constraints, simulator step) are in [phase3c_predictions.md](../experiments/phase3c_predictions.md), and all results in [phase3c_results.md](../experiments/phase3c_results.md).

**Result (2026-12-29, after the flights).** Interior RMS in MuJoCo, in mm:

| Setting | Figure-8: predicted | Measured | Measured x / y / z | Circle: predicted | Measured | Measured x / y / z |
|---|---|---|---|---|---|---|
| `off` | 10.8 | **10.94** | 1.28 / 2.21 / 10.64 | 13.9 | **13.83** | 2.65 / 2.34 / 13.37 |
| `lift` | 2.6 | **2.64** | 1.26 / 2.32 / 0.15 | 3.5 | **3.45** | 2.47 / 2.40 / 0.18 |
| `exact_diag` | 0.42 | **0.428** | 0.41 / 0.13 / 0.05 | 0.23 | **0.236** | 0.16 / 0.17 / 0.02 |
| `exact_full` | 0.06 | **0.065** | 0.013 / 0.038 / 0.051 | 0.02 | **0.019** | 0.004 / 0.006 / 0.017 |

All sizes are within the accepted ranges.

**One statement failed: what is left is not purely vertical.** On the figure-8 there is also 0.036 mm in y on the continuous plant, where 0.002 was predicted. The reason is a term the prediction left out, not the controller. Holding $\mathbf u_c$ makes a small thrust error. The prediction let that error push straight up. In truth it pushes along the body z axis, which leans with the planned tilt, so part of it goes sideways. Two tests confirm this:
- With the true push direction, the calculation gives 0.0125 / 0.0358 / 0.0594 mm; plant E gave 0.0130 / 0.0363 / 0.0606.
- Letting only the *thrust* part of $\mathbf u_c$ vary smoothly inside the period reduces y and z together, by almost half. Doing the same with the torque part does not (`experiments/phase3c_residual.py`).

---

## 9. The oracle on the nonlinear plant (2026-12-29, Phase 4B)

*Written before the flights. The code is [src/oracle.py](../src/oracle.py), the predictions are in [phase4b_predictions.md](../experiments/phase4b_predictions.md).*

**Why the oracle can never be used on a real drone.** Four reasons, and each is enough on its own:
1. **It is told the fault.** Its response matrix $\mathbf S$ and its uncorrected path $\mathbf y_0$ are computed with the true mass, drag, lag, delay or offset. On a real drone these are exactly the unknowns.
2. **It knows the future.** The correction at one moment depends on errors that come later, more than a second later for a delay. A real drone knows its plan ahead of time, but not its errors.
3. **It is made for one flight.** One plan, one fault, one duration. Change any of them and it must be computed again.
4. **The iterated oracle has already flown the flight.** It learns from the path flown with the same fault, from the same start, without wind or noise. A real flight never repeats like that.

**What it is for.** It answers a question that must come before any learning: *if the correction were perfect, how much could be gained by moving the target?*
- **It is a yardstick.** A learned correction works through the same entrance. Where even the oracle leaves an error, no network will remove it through this entrance, and the error must be dealt with in another way.
- **It separates two causes.** The oracle does not react to the state, so it cannot change the closed loop (section 1). If it makes a flight worse, the extra feedback path cannot be the reason. What is left is the limits of the rotors and of the tilt, or the difference between the linear loop and the real vehicle.
- **It shows where learning is pointless.** Where one constant shift does as well as the oracle, an ordinary integral action does the job.
- **It is a teacher.** Its corrections are what a residual would later be trained to imitate.

**It is not a proven optimum.** It is the best correction for the *linear* loop, at the price $\lambda$. The iterated oracle improves it with the flown path, a fixed number of times. A better correction may exist, above all where limits are active.

**What changes against section 3.** Only the loop that $\mathbf y_0$ comes from. The frozen controller has the exact feedforward of section 8, and the plant gets the matching known part $\mathbf n(t)$:

$$\dot{\mathbf x} = \mathbf A_f\,\mathbf x + \mathbf B_f\,\mathbf u(t - D) + \mathbf c_f + \mathbf n(t), \qquad \mathbf n(t) = \dot{\mathbf x}_e - \mathbf A\,\mathbf x_e - \mathbf B\,\mathbf u_e .$$

$\mathbf n$ is what the linear model leaves out of the exact planned motion. It comes from the plan and is the same with and without a fault. Without a fault the plan is then flown with the known 0.06 mm of the held feedforward, not with an error that the real controller does not have. $\mathbf S$ is unchanged, because $\mathbf n$ does not depend on the correction. The definition, $\lambda$ and the corrected samples are those of section 3.

| Symbol | Meaning | Units |
|---|---|---|
| $\mathbf A_f$, $\mathbf B_f$ | Hover matrices of the vehicle with the fault (entry 07) | mixed |
| $\mathbf A$, $\mathbf B$ | The same without a fault, full inertia | mixed |
| $\mathbf c_f$ | Constant push or twist of the fault at hover thrust: mass, or centre-of-mass offset | mixed |
| $\mathbf n(t)$ | Known part of the planned motion that is not linear | mixed |
| $\mathbf x_e$, $\mathbf u_e$ | Exact planned state and command (section 8) | mixed, N |
| $D$ | Injected delay | s |

**The two other corrections.**
- **Constant.** One shift $\Delta\mathbf r_c$ for the whole flight, by least squares over the scored part, without $\lambda$: three numbers need no regularisation.
- **Iterated oracle.** With $\mathbf e_i$ the position error of flight $i$ and $\mathbf G = (\mathbf S^\top\mathbf S + \lambda\mathbf I)^{-1}\mathbf S^\top$,

$$\Delta\mathbf r_{i+1} = \Delta\mathbf r_i - s_i\,\mathbf G\,\mathbf e_i , \qquad i = 0 \dots 3 .$$

The step $s_i$ is 1. A flight whose interior error is not smaller is discarded, and the next repeat starts from the best correction with half the step. The constant is improved in the same way, as often.

---

## What this entry commits us to, and what is open

**Committed.**
- **Taxonomy.**
  - Feedforward corrections (plan and parameter dependent) leave the closed-loop eigenvalues unchanged: they cannot move a cliff.
  - Feedback corrections (state dependent) add a loop and move cliffs both ways. Tilt feedback moves the delay cliff by 15–18 percent at ±0.2 m/rad; velocity and position feedback hardly at all.
- **Reference content (F-7).**
  - The MPC tracks a planned trajectory over its horizon, with full linear-flatness feedforward computed from the plan's analytic derivatives up to fifth order, including the motor-lag inversion.
  - There is no artificial steady state.
  - A correction shifts only position and yaw over the horizon and is never differentiated.
  - **Added 2026-12-28:** the thrust lost by tilting is compensated from the plan, inside the QP (section 7). It can be switched off. **Extended 2026-12-29** to the exact rigid-body feedforward (section 8).
  - The constant set-point MPC for tracking is kept as an ablation, and baselines share the reference treatment.
- **The oracle (F-2).**
  - Definition: regularised least squares over the trajectory window, $\lambda = 0.01$ (inverting the loop only where its gain exceeds −20 dB).
  - Mass and drag: it reduces to the steady-state offset (exactly, up to $1/(1+\lambda)$).
  - Lag error and delay: it is zero on set-points and nonzero on trajectories.
  - For delay it is not a time advance but a small, multi-derivative correction, linear in $D$.
  - It is feedforward, so it cannot move a cliff.
  - Its useful preview is about 0.5 s of plan. Without preview, a correction makes tracking worse.
- **The trajectory law's cliffs** equal entry 06's (implementation b) to within 0.03 ms. They are registered in [decisions.md](decisions.md). **Corrected 2026-12-28: 23.02 ms, 0.213 and 2.79** (section 6).

**Deferred, noted, not forgotten.**
- The oracle on the nonlinear plant with the constrained QP, and on aggressive trajectories that activate constraints. That is where realizability bites: entry 09.
- The oracle for combined mismatches and outside Θ, which serve as stress tests.
- A re-optimised (rather than masked) oracle for each preview length, if the learned approximator's preview must be chosen precisely.

**Open for the next entry (09, the realizability ratio).** The oracle tells us what correction *should* be applied. Entry 09 asks what fraction of it the rotors can *deliver*, and under which conditions that fraction can be computed in closed form from the MPC's predicted inputs. It covers the validity region (unchanged active set), the piecewise-affine structure of explicit MPC, a proof of Target Result 1, and the error of the closed-form ratio against the exact linear program. The sensitivity it needs is $\mathbf F_{\text{pos}}$ of this entry.

*This entry is locked. We do not proceed to 09 until the following can be explained in plain language: why a feedforward correction cannot move a stability cliff and a feedback correction can; why tilt is the state whose feedback matters; why the MPC now tracks a trajectory with flatness feedforward, and why a correction must never be differentiated; what the oracle is, why λ = 0.01, and why it reduces to the steady offset for mass and drag but is zero on set-points for lag and delay; why the delay oracle is not a time advance; why a correction computed from past errors alone makes tracking worse; and why the learned approximator is a feedback correction even though the oracle it imitates is not.*
