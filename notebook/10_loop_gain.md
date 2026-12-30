# 10 — The Loop-Gain Bound

*Derivation notebook, entry 10. Computes the closed-loop gain from a reference correction to the signal the learned map reads, over the admissible mismatch set, with a certified H∞ norm. Certifies a Lipschitz bound for the learned map. Then checks, on a realistic estimator, whether the resulting small-gain bound on trust is vacuous. It is, in its generic form; a structured form that is not vacuous is derived and committed. Implemented in [checks/loop10.py](checks/loop10.py); every number is computed in [checks/check_10_loop_gain.py](checks/check_10_loop_gain.py). The loop is the trajectory MPC of entry 08 in implementation (b), linearised at hover.*

> **Corrected 2026-12-28 (full inertia).** The numbers in this entry were computed for a plant with the MPC's *diagonal* inertia. The simulated plant has the *full* matrix (entry 03). The old numbers are kept where they stand; section 7 gives the corrected ones and supersedes them.

> **Corrected 2026-12-30.** Two things. $\bar\gamma$ now covers the centre-of-mass offset (section 8). The mass estimator of section 5 was written with the wrong sign (section 9).

---

## Why this entry exists

Entry 08 showed that a correction computed from the current state closes a feedback loop around the MPC. Entry 09 bounded saturation, which is the first way a correction can do harm; this entry bounds the second, the loop. The proposal's claim was a small-gain condition:

$$\alpha\,L_\Delta\,\gamma < 1 ,$$

where $\alpha$ is trust, $L_\Delta$ is the Lipschitz constant of the learned map, and $\gamma$ is the gain of the closed loop from a correction back to what the map reads. Three questions have to be settled before this can be used:
1. What exactly is $\gamma$, in which norm, and over which mismatch set? (Entry 07 requires it to include tilt; audit F-3 requires the gain to the whole window the map reads.)
2. How is $L_\Delta$ certified rather than estimated?
3. Is the bound useful, or does it forbid trust that is in fact safe? The original specification demands this check.

**Symbols of the condition $\alpha\,L_\Delta\,\gamma < 1$.**

| Symbol | Meaning | Units |
|---|---|---|
| $\alpha$ | Trust: the fraction of the learned correction that is applied, 0 to 1 | none |
| $L_\Delta$ | Lipschitz constant of the learned map: the most its output can change per unit change of its input | none |
| $\gamma$ | Gain of the closed loop from a correction back to what the map reads | none |

---

## 1. The loop, and its scaling

**A note on symbols.** $L$ alone is a window length in samples; with a subscript ($L_\Delta$, $L_N$, $L_i$) it is a Lipschitz constant. $N$ is the network, not the horizon. $G_\theta$ is the closed loop, not the matrices $\mathbf G$ of entries 06 and 09. θ is the mismatch, not the pitch angle. $z$ and $s$ are transform variables.

**Signals.** The correction $\boldsymbol\delta_k \in \mathbb R^4$ shifts position and yaw over the whole horizon (entry 08). The learned map reads $\mathbf y_k = (\mathbf x_{\text{rigid},k}, \mathbf u_{k-1})$: the 12 rigid-body states (position, velocity, tilt, yaw, rates) and the command in flight. Every signal is divided by its acceptable deviation from entry 06 (Bryson scaling), and the correction by $S_\delta = (0.1, 0.1, 0.1\ \text{m}, 0.5\ \text{rad})$. Gains and Lipschitz constants are then dimensionless and measured in the same Euclidean norm, which is what makes their product meaningful.

**The loop.** With mismatch $\theta$ (mass, drag, lag, delay), the closed loop of entry 08 is an LTI system $G_\theta : \boldsymbol\delta \mapsto \mathbf y$. The correction enters through the MPC's affine dependence on the reference (the constant matrix FPOS_SUM, entry 08) into the command, and is read back through the state. No quantity is linearised beyond what entry 08 already did.

**The window (F-3).** A map that reads $L+1$ samples $(\mathbf y_k, \dots, \mathbf y_{k-L})$ sees $[G; z^{-1}G; \dots; z^{-L}G]$. A delay does not change a magnitude at any frequency, so this stacked operator has norm exactly $\sqrt{L+1}\,\|G\|_\infty$ (checked to $10^{-4}$ for $L = 2$). The window costs $\sqrt{L+1}$ in the generic bound. This matters in Section 4.

| Symbol | Meaning | Units |
|---|---|---|
| $\boldsymbol\delta_k$ | Correction at step $k$, divided by $S_\delta$ | none |
| $S_\delta$ | Scale of the correction: 0.1 m for x, y and z, 0.5 rad for yaw | m, rad |
| $\mathbf y_k$ | Signal the learned map reads at step $k$, scaled (16 numbers) | none |
| $\mathbf x_{\text{rigid},k}$ | The 12 rigid-body states | mixed |
| $\mathbf u_{k-1}$ | Command in flight | N |
| $\theta$ | Mismatch: mass, drag, lag error and delay together | mixed |
| $G_\theta$ (also $G$) | Closed loop under mismatch $\theta$, from $\boldsymbol\delta$ to $\mathbf y$ | none |
| $\mapsto$ | "Is mapped to" | — |
| $L$ | Number of past samples in the window, besides the current one | none |
| $z^{-1}$ | Delay by one sample | none |
| $[G; z^{-1}G; \dots]$ | The gains to the current and past samples, stacked | none |
| $\lVert G\rVert_\infty$ | H∞ norm: the largest gain over all frequencies and input directions | none |

---

## 2. A certified H∞ norm

A frequency sweep gives only a lower bound on $\|G\|_\infty$, so it cannot be used to certify. We use the bisection method of Boyd, Balakrishnan and Kabamba (1989) [59]. The discrete system is mapped to continuous time by the bilinear transform $z = (1+s)/(1-s)$, which maps the unit circle onto the imaginary axis and so preserves the H∞ norm. Then $\gamma > \|G\|_\infty$ holds exactly when a Hamiltonian matrix $H(\gamma)$ has no imaginary eigenvalue. Bisection on $\gamma$ returns an upper bound to relative tolerance $10^{-6}$. The eigenvalue test uses a numerical threshold. That threshold is the one place where "certified" means "certified up to floating point", and the sweep cross-checks it: the sweep lies below the certified value, within $10^{-5}$ relative.

| Symbol | Meaning | Units |
|---|---|---|
| $z$ | Discrete-time transform variable; the unit circle holds the real frequencies | none |
| $s$ | Its continuous-time counterpart after the bilinear map; the imaginary axis holds the frequencies | none |
| $\gamma$ | Trial value of the norm during the bisection | none |
| $H(\gamma)$ | Hamiltonian matrix that tests that trial value | mixed |

**Sanity checks against earlier entries.**
- **Nominal gain to the full read signal: 1.000.** At low frequency a position shift of 0.1 m produces a position change of 0.1 m, which is one deviation unit. The loop adds no amplification.
- **To tilt alone: 0.504 scaled, that is 1.76 rad per metre.** Entry 07 found 1.75. This confirms that tilt is in the read signal and correctly scaled.

## 3. The gain over the admissible set

| mismatch | certified $\|G_\theta\|_\infty$ |
|---|---|
| mass ×0.8 / 0.9 / 1.1 / 1.2 / 1.3 | 1.097 / 1.043 / 1.032 / 1.062 / 1.092 |
| drag ×1 / 2 / 4 / 8 / 16 | 1.001 / 1.002 / 1.005 / 1.009 / 1.015 |
| lag ×0.3 / 0.5 / 0.7 / 1.3 / 1.5 / 2.0 | 4.905 / 2.016 / 1.377 / 1.272 / 1.517 / 2.622 |
| delay 5 / 10 / 15 / 20 ms | 1.298 / 1.810 / 2.874 / 6.284 |
| **worst of 32 stable combinations** (drag ×4, lag ×1.5, delay 20 ms) | **13.41** |

The pattern is the one entries 06 and 07 predict. Mass and drag barely change the loop, because the MPC's feedback dominates them. Lag error and delay push the gain up as they approach their cliffs: the loop is close to instability there, so a reference perturbation rings. **We take $\bar\gamma = 13.41$ as the supremum over the admissible set.** This is a grid supremum, not a proven bound over the continuum. The gain is a continuous function of $\theta$ inside the stable set, but it rises steeply near the cliffs, so a grid point is only as good as the margin of Θ to the cliffs (entry 07).

| Symbol | Meaning | Units |
|---|---|---|
| $\lVert G_\theta\rVert_\infty$ | Certified gain for one mismatch | none |
| $\bar\gamma$ | Largest certified gain over the admissible set's grid, 13.41 | none |
| Θ | Admissible set of mismatches (entry 07) | — |

**Is the small-gain bound valid, and how loose is it?** For linear corrections $\boldsymbol\delta = \alpha K \mathbf y$ with $\|K\|_2 = 1$, the exact stability boundary $\alpha^\star$ is computed from the eigenvalues and compared with $1/\gamma$:

| Symbol | Meaning | Units |
|---|---|---|
| $K$ | Gain matrix of a linear test correction, scaled to norm 1 | none |
| $\lVert K\rVert_2$ | Largest singular value of $K$ | none |
| $\alpha^\star$ | Exact trust at which the loop loses stability | none |
| $1/\gamma$ | Trust that the small-gain bound allows for such a $K$ | none |

| set point | $1/\gamma$ | worst rank-one $K$ | tilt feedback | 30 random $K$: min / median |
|---|---|---|---|---|
| nominal | 1.000 | 1.000 | 1.986 | 1.587 / 2.206 |
| delay 20 ms | 0.159 | 0.465 | 0.859 | 0.691 / 1.390 |
| worst combination | 0.075 | 0.143 | 0.318 | 0.202 / 0.682 |

Every exact boundary lies above $1/\gamma$, so the bound is valid. Against the worst direction, a rank-one $K$ aligned with the peak singular vectors, it is tight at the nominal set point (1.00) and loose by a factor of 1.9 to 2.9 at the other two. **The H∞ part of the bound is therefore not the problem.**

**The nominal case has no unique worst direction** (corrected 2026-12-22). There the scaled gain is 1 at every frequency and in every input direction: all four singular values equal 1 to $10^{-13}$. The peak frequency and the singular vectors are then chosen by rounding. An earlier version quoted 1.13, which was one such arbitrary choice; it varied from 1.01 to 1.20 with the CPU and the number of BLAS threads. The nominal row is now computed at a fixed low frequency ($10^{-4}$ rad/s) along each input in turn, and the boundary is 1.00 for x, y, z and yaw alike.

---

## 4. A certified Lipschitz bound for the learned map

**Product of spectral norms.** For a network $W_n\sigma(\dots\sigma(W_1 x))$ with 1-Lipschitz activations (tanh, ReLU), the constant is at most $\prod_i \|W_i\|_2$. This is certified, cheap, and known to be loose. On three random 176-64-64-4 tanh networks the bound exceeds the largest sampled Jacobian norm by 2.5–3.1×.

| Symbol | Meaning | Units |
|---|---|---|
| $W_1, \dots, W_n$ | Weight matrices of the network's layers | none |
| $\sigma$ | Activation function, applied to each component; not a singular value | — |
| $x$ | Input of the network | none |
| $\lVert W_i\rVert_2$ | Spectral norm of layer $i$, its largest singular value | none |
| $\prod_i$ | Product over all layers | — |

**Spectral normalisation** (Miyato et al., 2018 [48]) divides each layer by its spectral norm during training and scales it to a chosen value. The certified constant is then *set* rather than measured; layers scaled to $0.5^{1/3}$ give exactly 0.5. This is the committed route, because the hard layer needs a number that is known before deployment.

**LipSDP** (Fazlyab et al., 2019 [49]) is tighter, but it needs an SDP solver. That is deferred: the product bound with spectral normalisation is sufficient for the argument below, and Section 5 shows the looseness that matters is elsewhere.

**Ensemble and saturation.** The deployed correction is the ensemble mean, saturated onto a ball (entry 08). The mean of maps with constants $L_i$ has constant at most $\bar L = \frac1M\sum L_i$, and projection onto a convex set is 1-Lipschitz. So the deployed map's constant is at most the members' mean (checked on 2000 random pairs).

| Symbol | Meaning | Units |
|---|---|---|
| $M$ | Number of networks in the ensemble; not the mixer | none |
| $L_i$ | Lipschitz constant of member $i$ | none |
| $\bar L$ | Their mean, which bounds the constant of the deployed map | none |

---

## 5. Is the bound vacuous? A realistic estimator

To answer this honestly, the learned map is replaced by a map whose job it would actually do: a **mass (vertical-bias) estimator**. It averages over a window of $L$ samples:

$$\hat d_k = \frac{v_{z,k} - v_{z,k-L}}{L\,\Delta t} - \frac{1}{L}\sum_{i=1}^{L}\frac{\sum_j \hat f_{j,k-i}}{m}\,(\text{about hover}),\qquad \delta z_k = \kappa\,\hat d_k .$$

The first term is the measured vertical acceleration; the second is the acceleration the thrust estimates predict. $\kappa = 0.0643$ m per m/s² is the steady altitude correction per unit of acceleration bias, computed from the oracle of entry 08. This map is linear, so its Lipschitz constant is exactly known, and so is its exact stability boundary: the loop augmented with the delay lines is an LTI system whose eigenvalues can be computed.

| Symbol | Meaning | Units |
|---|---|---|
| $\hat d_k$ | Estimated vertical acceleration bias at step $k$ (a hat means estimated) | m/s² |
| $v_{z,k}$, $v_{z,k-L}$ | Vertical velocity now and $L$ samples ago | m/s |
| $L$ | Window length in samples; $L\,\Delta t$ is its duration | none |
| $\Delta t$ | Control period | s |
| $\hat f_{j,k-i}$ | Estimated thrust of rotor $j$, $i$ samples ago, as a deviation from hover | N |
| $m$ | Mass in the MPC's model | kg |
| $\delta z_k$ | Altitude correction that the estimator requests | m |
| $\kappa$ | Altitude correction per unit of acceleration bias, 0.0643 | m per m/s² |

**Three bounds on the trust $\alpha$, with $\varepsilon = 0.1$ margin:**
- **generic:** $\alpha_{\text{sg}} = (1-\varepsilon)/(L_\Delta\,\gamma_{\text{read}})$, where $\gamma_{\text{read}}$ is the certified gain to exactly the samples the estimator reads (the $\sqrt{\cdot}$ window factor included);
- **structured:** $\alpha' = (1-\varepsilon)/\|E\,G\|_\infty$, where $E$ is the estimator as an LTI filter and $\|E G\|_\infty$ is the certified gain of the composed loop;
- **exact:** the first $\alpha$ at which the augmented loop has an eigenvalue on the unit circle.

| Symbol | Meaning | Units |
|---|---|---|
| $\varepsilon$ | Safety margin, 0.1 | none |
| $\alpha_{\text{sg}}$ | Trust allowed by the generic small-gain bound | none |
| $\gamma_{\text{read}}$ | Certified gain to exactly the samples the estimator reads | none |
| $\alpha'$ | Trust allowed by the structured bound | none |
| $E$ | The estimator written as a linear filter over the window | none |
| $E\,G$ | Loop and filter in series, treated as one system | none |

| window | $L_\Delta$ | generic (nominal / worst) | structured (nominal / worst) | exact (nominal / worst) |
|---|---|---|---|---|
| 0.1 s | 4.595 | 0.083 / 0.065 | 8.01 / 1.66 | 9.00 / 4.83 |
| 0.3 s | 1.565 | 0.145 / 0.114 | 17.0 / 2.62 | 19.0 / 13.6 |
| 1.0 s | 0.503 | 0.249 / 0.196 | 57.6 / 8.73 | none below 50 / 43.8 |

**The generic bound is nearly vacuous.** It allows at most a quarter of full trust, while full trust is safe with a wide margin. The bound is 70–200× conservative, and it gets worse as the window grows, because the window factor $\sqrt{L}$ grows while the true loop gain falls. The cause is not the H∞ norm (Section 3 showed that part is tight) and not the network bound (Section 4). It is the **product itself**. $L_\Delta$ is the worst-case gain over all input directions and all frequencies; $\gamma$ is the worst case over all output directions and frequencies. An averaging estimator has its gain at low frequency in a direction the loop barely excites there, and the product multiplies two worst cases that never occur together.

**The structured bound is not vacuous.** It allows full trust ($\alpha' \ge 1.66$) at every set point and window, it is always below the exact boundary (so valid), and nominally it is only 11 % (0.1 s) and 10 % (0.3 s) below the exact value.

**Consequence for the architecture (decision).** The learned map is split into two parts:
1. **a fixed LTI feature filter $E$** (averaging, differencing over the window), certified jointly with the loop as $\|E\,G_\theta\|_\infty$ over Θ;
2. **a low-dimensional network $N$** on the filter's outputs, with a certified, spectrally normalised constant $L_N$.

The bound becomes $\alpha\,L_N\,\sup_\theta\|E G_\theta\|_\infty < 1$. Only the network's nonlinearity is bounded crudely, and it acts on a few features instead of a 176-dimensional window.

| Symbol | Meaning | Units |
|---|---|---|
| $N$ | Low-dimensional network that acts on the filter's outputs | — |
| $L_N$ | Its certified Lipschitz constant | none |
| $\sup_\theta$ | Largest value over all mismatches in Θ | — |
| $\lVert E\,G_\theta\rVert_\infty$ | Certified gain from the correction to the filter's outputs | none |

**Consequence for the window.** The estimator needs $v_{z,k-L}$, a *past state*. The proposal's window $(\mathbf x_k, \mathbf u_{k-L..k-1})$ contains only the current state and past inputs, so it cannot form a residual (measured minus predicted acceleration) at all. **The window must include past states.**

---

## 6. Gain form, and a state-dependent trust (F-3, F-4)

Write the deployed correction as

$$\Delta\mathbf r_k = \alpha_k N(\mathbf w_{\text{nom}}) + \alpha_k\big(N(\mathbf w_k) - N(\mathbf w_{\text{nom}})\big),$$

where $\mathbf w_{\text{nom}}$ is the window along the nominal trajectory.
- The first term does not depend on the loop's response. It is a **bounded exogenous input**, the bias the correction is meant to inject, bounded by the saturation radius.
- The second term is bounded pointwise by $\bar\alpha L_N\|E\mathbf e\|$, with $\mathbf e$ the deviation from nominal and $\bar\alpha$ the largest trust the soft layer can command.

| Symbol | Meaning | Units |
|---|---|---|
| $\Delta\mathbf r_k$ | Deployed reference correction at step $k$ | m, rad |
| $\alpha_k$ | Trust at step $k$ | none |
| $N(\cdot)$ | Output of the learned map for a given window | m, rad |
| $\mathbf w_k$ | Window the map actually reads at step $k$ | mixed |
| $\mathbf w_{\text{nom}}$ | The same window along the nominal trajectory | mixed |
| $\mathbf e$ | Deviation of the read signal from its nominal value | none |
| $\bar\alpha$ | Largest trust the soft layer can command | none |
| $L_N$, $E$ | Network constant and feature filter from section 5 | none |

A pointwise sector bound is all the small-gain theorem needs. So **$\alpha_k$ may vary with time and state without any Lipschitz condition on $\alpha$ itself** (audit F-4). With $\gamma_E = \sup_\theta\|E\,G_\theta\|_\infty$ and $\bar\gamma = \sup_\theta\|G_\theta\|_\infty$, and as long as $\gamma_E\,\bar\alpha\,L_N < 1$, the closed-loop gain from the exogenous bias is then at most

$$\underbrace{\frac{\gamma_E}{1 - \gamma_E\,\bar\alpha\,L_N}}_{\text{to } E\mathbf e} \qquad\text{and}\qquad \underbrace{\frac{\bar\gamma}{1 - \gamma_E\,\bar\alpha\,L_N}}_{\text{to } \mathbf e}$$

in ISS gain form (audit F-3). The first bounds the *filtered* deviation $E\mathbf e$, which is what the network reads; the second bounds the full deviation $\mathbf e$. The hard layer certifies the condition they share, $\gamma_E\,\bar\alpha\,L_N < 1$. **It is a linearised-loop statement:** the nonlinear plant's departure from $G_\theta$ is measured with the oracle in Phase 4 and enters the theorems of entry 14 as a stated assumption.

| Symbol | Meaning | Units |
|---|---|---|
| $\gamma_E$ | Largest certified gain over Θ from the correction to the filter's outputs, $\sup_\theta\lVert E\,G_\theta\rVert_\infty$ | none |
| $\bar\gamma$ | Largest certified gain over Θ from the correction to the full read signal, $\sup_\theta\lVert G_\theta\rVert_\infty$ (13.41 on the grid; corrected to 16.58, section 7) | none |
| $E\mathbf e$ | Deviation at the filter's outputs | none |
| $\mathbf e$ | Deviation of the full read signal | none |
| $\bar\alpha\,L_N$ | Largest gain of the learned path, from the filter's outputs to the correction | none |
| $1 - \gamma_E\,\bar\alpha\,L_N$ | What is left of the stability margin; it must stay positive | none |
| ISS | Input-to-state stability: a bounded input gives a bounded deviation | — |

**Where the two bounds come from.** Let $b$ be the size of the bias. The second term adds at most $\bar\alpha L_N\|E\mathbf e\|$ to the correction, so $\|E\mathbf e\| \le \gamma_E\,(b + \bar\alpha L_N\|E\mathbf e\|)$. Solving for $\|E\mathbf e\|$ gives the first bound. Putting it into $\|\mathbf e\| \le \bar\gamma\,(b + \bar\alpha L_N\|E\mathbf e\|)$ gives the second. Sizes here are signal norms over time (ℓ₂), in the scaled units of section 1. The check script certifies both on the closed loop, for random filters at three set points, and shows that they are sharp: with a filter that reads only 0.2 times the x position and $\gamma_E\,\bar\alpha\,L_N = 0.5$, the gains reach their bounds, 0.4 and 2.0.

**Correction (2026-12-23).** An earlier version gave one bound, $\gamma/(1 - \gamma\,\bar\alpha\,L_N)$, for the gain to "the deviation", without saying which $\gamma$. With the filter in the loop, that formula with $\gamma = \gamma_E$ holds for $E\mathbf e$ only. For $\mathbf e$ the numerator is $\bar\gamma$, which can be much larger. The stability condition is unchanged.

---

## 7. Correction (2026-12-28): the plant has the full inertia matrix

The loop $G_\theta$ contains the plant, so every gain that involves roll, pitch or yaw was computed on the wrong plant. The corrected certified gains:

| Mismatch | Diagonal (superseded) | Full matrix (valid) |
|---|---|---|
| none | 1.000 | **1.069** |
| none, to tilt alone | 0.504 (1.76 rad/m) | **0.513 (1.80 rad/m)** |
| mass ×0.8 / 0.9 / 1.1 / 1.2 / 1.3 | 1.097 / 1.043 / 1.032 / 1.062 / 1.092 | **1.097 / 1.069 / 1.069 / 1.069 / 1.092** |
| drag ×1 / 2 / 4 / 8 / 16 | 1.001 / 1.002 / 1.005 / 1.009 / 1.015 | **1.070 / 1.070 / 1.070 / 1.071 / 1.073** |
| lag ×0.3 / 0.5 / 0.7 / 1.3 / 1.5 / 2.0 | 4.905 / 2.016 / 1.377 / 1.272 / 1.517 / 2.622 | **6.536 / 2.250 / 1.486 / 1.303 / 1.563 / 2.785** |
| delay 5 / 10 / 15 / 20 ms | 1.298 / 1.810 / 2.874 / 6.284 | **1.393 / 2.002 / 3.394 / 9.435** |
| **worst of the 32 stable combinations**, $\bar\gamma$ | 13.41 | **16.58** (same combination) |

**The nominal gain is no longer 1 in every direction.** With the diagonal inertia the predictor was exact, and all four singular values were 1 at every frequency. With the full matrix they lie between 0.932 and 1.069, and there is now a real peak, at 42 rad/s. A slow correction (low frequency) still has a gain of exactly 1.

**Validity and looseness of the small-gain bound.**

| Set point | $1/\gamma$: old, **new** | Worst rank-one $K$: old, **new** | Tilt feedback: old, **new** | 30 random $K$, min: old, **new** |
|---|---|---|---|---|
| nominal | 1.000, **0.935** | 1.000, **1.000** | 1.986, **1.952** | 1.587, **1.587** |
| delay 20 ms | 0.159, **0.106** | 0.465, **0.306** | 0.859, **0.604** | 0.691, **0.536** |
| worst combination | 0.075, **0.060** | 0.143, **0.132** | 0.318, **0.259** | 0.202, **0.205** |

Every exact boundary still lies above $1/\gamma$, so the bound is valid. Its looseness in the worst direction is 1.07 (nominal), 2.9 (20 ms) and 2.2 (worst combination).

**What does not change.** The structured and generic bounds of section 5, because the estimator there acts on the vertical channel only, and inertia does not enter vertical motion. The Lipschitz constants, the window factor and the architecture decision do not change either.

**Gain form (section 6).** Both bounds hold with $\bar\gamma = 16.58$ in place of 13.41. In the sharpness example the filtered gain still reaches its bound (0.400). The full gain is 2.000 against a bound of 2.139, so that bound is now 7 percent above it instead of equal to it.

---

## 8. $\bar\gamma$ with the centre-of-mass offset (2026-12-30)

The value 16.58 covered mass, drag, lag and delay. The offset became the fifth training fault later. It enters the loop in three places: the thrust twists the body, the inertia about the centre of mass is smaller, and the tracked point (the geometric centre) moves when the body turns.

| Fault set | Largest certified gain |
|---|---|
| offset alone, 0.5 / 1 / 2 / 3 mm along x | 1.072 / 1.092 / 1.168 / 1.253 |
| offset alone, 1 / 2 mm along the diagonal | 1.085 / 1.146 |
| 32 combinations, no offset (section 7) | 16.58 |
| 32 combinations, each with 3 mm along x | 18.55 |
| **32 combinations, each with 3 mm in the worst of eight directions (the diagonal)** | **$\bar\gamma$ = 20.10** |

**We take $\bar\gamma = 20.10$ from now on; 16.58 is superseded (dated correction, 2026-12-30).** The worst combination is the same as before (drag ×4, lag ×1.5, 20 ms of delay). An offset alone is harmless to the loop. It only makes a loop that is already close to its limit a little worse.

---

## 9. Correction (2026-12-30): the direction of the mass estimator

Section 5 wrote $\delta z = +\kappa\,\hat d$. For a drone that is too heavy the rotors push more than the model expects, so $\hat d < 0$, and this formula **lowers** the target of a drone that already hangs too low. The right formula is $\delta z = -\kappa\,\hat d$.

| Mass +20 %, steady height | |
|---|---|
| no correction | 105 mm too low |
| sign of section 5 | 231 mm too low |
| **right sign, full trust** | **21 mm too high** |

The 21 mm are no accident: at the new hover the thrust is that of the heavy drone, so the estimator finds 1.2 times the bias that $\kappa$ was made for. Its right size is a trust of 0.83.

| Exact limit of the trust, nominal / worst | Sign of section 5 | **Right sign** | Structured bound (any sign) |
|---|---|---|---|
| 0.1 s | 9.0 / 4.83 | **29.5 / 1.87** | 8.0 / 1.65 |
| 0.3 s | 19.0 / 13.6 | **none below 50 / 3.29** | 17.0 / 2.62 |

**What stays true.** The structured bound does not look at the sign, so it is unchanged, still below the exact limit, and still allows full trust. **What was wrong.** At the worst combination the true limit is 1.87, not 4.83. The bound is not 2.9 times too careful there but only 1.13 times. The 1 s window was not recomputed.

---

## 10. A correction that reads the state (Phase 4C)

**In plain words.** The oracle is a list of target shifts written before the flight. It never looks at the drone, so it cannot make the drone unstable. A learned correction looks at the drone. When the drone is pushed off its path, the correction changes, the target moves, the controller follows, and the drone moves again. That is a second feedback loop around the first one. It is like steering a car while a passenger also corrects the wheel, a moment later. Each may be right on their own, and together they can swing the car off the road.

**The stand-in.** We do not have a network yet, so we use the simplest map that reads the state, with one knob:

$$\Delta\mathbf r = \text{oracle} + g\,S_\delta\,K\,\frac{\text{state} - \text{planned state}}{\text{acceptable deviation}} .$$

$K$ picks one channel: position, velocity, tilt or body rate. **On the plan the second part is zero, so the correction has exactly the right size.** All harm it does comes from reading the state. $g = 1$ moves the target by 0.1 m for one acceptable deviation (0.1 m, 0.5 m/s, 0.35 rad, 2 rad/s). $g$ is the Lipschitz constant of this map. *With* means that the target moves in the direction of the deviation, *against* the opposite. A roll or pitch is counted on the axis it pushes the drone along.

**The gain at which the linear loop becomes unstable** (exact plant; the bound of section 5 below it):

| Channel | | no fault | delay 10 ms | delay 20 ms | lag ×0.5 | lag ×2 | mass ×1.2 | offset 1 mm |
|---|---|---|---|---|---|---|---|---|
| position | with | 1.00 | 1.00 | 1.00 | 1.00 | 1.00 | 1.00 | 1.00 |
| | against | 3.01 | 3.10 | 3.20 | 2.89 | 2.51 | 3.01 | 3.01 |
| | *bound* | *0.90* | *0.90* | *0.90* | *0.90* | *0.90* | *0.90* | *0.90* |
| velocity | with | 1.66 | 1.61 | 1.56 | 1.82 | 1.36 | 1.67 | 1.66 |
| | against | 6.90 | 6.18 | 5.25 | 12.1 | 2.03 | 6.90 | 6.89 |
| | *bound* | *1.44* | *1.37* | *1.27* | *1.51* | *1.03* | *1.46* | *1.41* |
| tilt | with | 1.95 | 1.96 | 1.97 | 1.99 | 1.81 | 1.95 | 1.95 |
| | against | 8.13 | 3.26 | **0.60** | 8.72 | 3.07 | 8.13 | 8.13 |
| | *bound* | *1.75* | *1.76* | *0.54* | *1.79* | *0.91* | *1.75* | *1.75* |
| body rate | with | 1.09 | 0.90 | **0.63** | 1.52 | **0.42** | 1.09 | 1.09 |
| | against | 3.24 | 1.39 | **0.33** | 1.15 | 6.92 | 3.24 | 3.24 |
| | *bound* | *0.98* | *0.55* | *0.11* | *0.73* | *0.37* | *0.98* | *0.97* |

**The injected delay at which the loop becomes unstable** (ms; 23.02 without a correction):

| Channel | | $g$ = 0 | 0.25 | 0.5 | 1 | 1.5 | 2 |
|---|---|---|---|---|---|---|---|
| position | with / against | 23.0 | 23.0 / 23.1 | 22.9 / 23.2 | 0 / 23.3 | 0 / 23.4 | 0 / 23.5 |
| velocity | with / against | 23.0 | 22.9 / 23.1 | 22.8 / 23.2 | 22.6 / 23.4 | 22.4 / 23.6 | 0 / 23.8 |
| tilt | with / against | 23.0 | 24.4 / 21.7 | 25.8 / 20.5 | 28.8 / 18.2 | 31.9 / 16.1 | 0 / 14.1 |
| body rate | with / against | 23.0 | 24.0 / 20.8 | 22.4 / 18.3 | 4.8 / 13.3 | 0 / 9.2 | 0 / 5.8 |

**What this says.**
- **Slow channels do not care about delay.** Reading position or velocity leaves the delay limit where it was. Reading position *with* the deviation has its own limit, exactly 1: the target runs away as fast as the drone follows, and both drift off. That is no oscillation, and no delay is needed for it.
- **Fast channels use up the delay margin.** Tilt and body rate are what the controller itself needs to stay stable. A correction that reads them competes with it at the same speed. With 20 ms of delay the limits fall by 13 times (tilt, against) and 10 times (body rate, against).
- **The motor lag can turn the sign around.** With a slow motor, reading the body rate *with* the deviation is dangerous (0.42) and *against* it harmless (6.9). With a fast motor it is the other way round. A network does not know which it has.
- **Mass and offset change nothing** in the loop. They are pushes, not delays.
- **The structured bound is never above the limit.** Against the worse of the two signs it is 1.1 to 3.0 times too careful, and 18.6 times for one sign it cannot see (body rate, against, lag ×2).

**How the flights test the cause.** The harmful correction is recorded and flown again as a fixed list. One trap: with the same start the simulator repeats the flight bit for bit, whatever the cause of the harm was, so that test alone proves nothing. The question is what happens to a *small difference*. With the live correction a difference of 1 mm grows. With the frozen list the loop is again that of the plain controller, and the difference must die out. The predictions are in [`phase4c_predictions.md`](../experiments/phase4c_predictions.md).

*Every number of sections 8 to 10 is computed in [checks/check_10b_state_feedback.py](checks/check_10b_state_feedback.py), with [checks/state10.py](checks/state10.py), or by its functions.*

---

## What this entry commits us to, and what is open

**Committed.**
- **Loop and norm.** $G_\theta$ maps the scaled correction to the scaled read signal (12 rigid states including tilt, plus the command in flight). Its norm is the certified H∞ norm by Hamiltonian bisection [59], cross-checked by a sweep. A window of $L+1$ samples costs exactly $\sqrt{L+1}$.
- **Gain over Θ.** Nominal 1.000; mass and drag at most 1.10; lag and delay up to 4.90 and 6.28 singly. The supremum over the 32-point combination grid is $\bar\gamma = 13.41$ (drag ×4, lag ×1.5, delay 20 ms). **Corrected 2026-12-28 (section 7): 1.069 without mismatch, at most 1.10 under mass and drag, 6.54 and 9.43 singly, and $\bar\gamma = 16.58$ at the same combination. Corrected 2026-12-30 (section 8): 20.10 with the centre-of-mass offset.**
- **Small-gain validity.** For linear corrections it is always valid, and only 1.00–2.9× conservative in the worst direction (tight at the nominal set point; **corrected: 1.07–2.9×**, section 7).
- **Network constant.** Product of spectral norms with spectral normalisation; the ensemble mean and the saturation do not increase it.
- **The generic bound is nearly vacuous** for a realistic estimator ($\alpha \le 0.25$ against a true boundary of 4.8 or more). The **structured bound** $\alpha L_N \sup_\theta\|E G_\theta\|_\infty < 1$ is valid and allows full trust everywhere tested. The learned map is therefore a fixed LTI feature filter followed by a low-dimensional, spectrally normalised network.
- **The window includes past states**, not only past inputs.
- **Gain form:** the bias is an exogenous input, trust is handled as a sector bound with $\bar\alpha$, and there is no Lipschitz condition on $\alpha$. The gain from the bias is bounded separately for the filtered deviation (numerator $\gamma_E$) and the full deviation (numerator $\bar\gamma$); both need $\gamma_E\,\bar\alpha\,L_N < 1$.

**Deferred, noted, not forgotten.**
- LipSDP for $L_N$ (needs an SDP solver; only worth it if $L_N$ turns out to be the binding factor).
- A proof that $\bar\gamma$ over the continuum of Θ is not much larger than the grid supremum. The plan: a finer grid near the worst corner, plus continuity, recorded with entry 07's margins.
- The choice of filter $E$ (which averages, which differences, which window lengths) belongs to the residual-model design of Phase 5. This entry fixes only its form and how it is certified.

**Open.**
- How much of the nonlinear plant's behaviour the linear bound covers: measured with the oracle in Phase 4, stated as an assumption in entry 14.
- How $\bar\alpha$ and the rate limit on trust (entry 09) are combined into one soft-layer rule: entry 12.

*This entry is locked. We do not proceed to 11 (the barrier bound) until the following can be explained in plain language: what $G_\theta$ maps from and to, and why every signal is scaled; why a sweep cannot certify an H∞ norm and what the Hamiltonian test does instead; why a window of $L+1$ samples costs exactly $\sqrt{L+1}$; why lag and delay raise the gain and mass and drag do not; why the generic product bound is nearly vacuous even though each factor is tight; what the structured bound computes and why it is valid; why the window must include past states; and why a pointwise bound on trust is enough and no Lipschitz condition on α is needed.*
