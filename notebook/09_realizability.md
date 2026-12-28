# 09 — The Realizability Ratio and Target Result 1

*Derivation notebook, entry 09. Defines the realizability ratio $r_H$ of the hard layer, proves Target Result 1 for the MPC actually used, states the region where the ratio is valid, and measures it against two exact references: the MPC's own piecewise-affine law, and a linear program for physical deliverability. Implemented in [checks/realiz09.py](checks/realiz09.py); every number is computed in [checks/check_09_realizability.py](checks/check_09_realizability.py). The MPC is the trajectory-tracking MPC of entry 08 with the constraints of entry 06, in implementation (b).*

> **Corrected 2026-12-28 (full inertia).** The numbers in this entry were computed for a plant with the MPC's *diagonal* inertia. The simulated plant has the *full* matrix (entry 03). The old numbers are kept where they stand; section 6 gives the corrected ones and supersedes them.

---

## Why this entry exists

Entry 08 defined what correction *should* be applied: the oracle $\Delta\mathbf r^\star$. This entry asks what fraction of a requested correction the rotors can *deliver* through the unchanged MPC without changing how the MPC behaves. That fraction is the first bound of the hard layer, the one that guards against saturation. The proposal claimed three things about it:
1. it is a cheap ratio test on the MPC's predicted inputs;
2. below it, the correction is transmitted in full (Target Result 1);
3. it is exact for the linearised MPC and approximate otherwise.

Each claim is made precise here, and the second is proved.

---

## 1. Definition

At each solve, write every inequality row of the QP (entry 06), with the slacks at zero, in the form $\mathbf G\mathbf U \le \mathbf h(\mathbf x_0, \mathbf u_{-1})$. Here $\mathbf U$ stacks the $N = 20$ predicted commands. The rows are:
- **input box:** upper and lower, $2 \times 80$ rows;
- **input rate:** upper and lower, $2 \times 80$ rows, the first one relative to the command in flight;
- **soft tilt:** $|\phi_k|, |\theta_k| \le 20°$, $2 \times 40$ rows;
- **soft altitude:** $z_k \ge 0$, 20 rows.

That is **420 rows**.

| Symbol | Meaning | Units |
|---|---|---|
| $\mathbf U$ | The 80 predicted commands (4 rotors × 20 steps), stacked, as deviations from hover | N |
| $\mathbf G$ | Matrix with one row per inequality; not the steady-state matrix of entry 06 | mixed |
| $\mathbf h$ | Bounds of those rows, which depend on the current state and command | mixed |
| $\mathbf x_0$ | State at the start of the horizon | mixed |
| $\mathbf u_{-1}$ | Command in flight | N |
| $\phi_k$, $\theta_k$, $z_k$ | Predicted roll, pitch and altitude at step $k$ | rad, rad, m |
| $N$ | Horizon length in control periods, 20 | none |

A reference correction $\Delta\mathbf R$ (the position and yaw shift over the horizon, entry 08) requests the change of the predicted inputs

$$\delta\mathbf U = \frac{\partial\mathbf U^{\text{aff}}}{\partial\Delta\mathbf R}\,\Delta\mathbf R ,$$

where $\mathbf U^{\text{aff}} = -\mathbf H_U^{-1}\mathbf f(\mathbf x_0, \text{plan} + \Delta\mathbf R)$ is the unconstrained minimiser. Because the MPC is linear and time-invariant, this sensitivity is **one constant matrix** (80 × 84), computed offline. The proposal's "sensitivity about hover" is therefore not an approximation here: it is the sensitivity at every state.

| Symbol | Meaning | Units |
|---|---|---|
| $\Delta\mathbf R$ | Reference correction: position and yaw shifts at the 21 horizon samples, stacked (84 numbers); not a weight or a rotation | m, rad |
| $\delta\mathbf U$ | Change of the predicted commands that the correction asks for | N |
| $\mathbf U^{\text{aff}}$ | Commands of the MPC if it had no constraints | N |
| $\partial\mathbf U^{\text{aff}}/\partial\Delta\mathbf R$ | Sensitivity: change of the commands per unit of correction (80 × 84) | N/m, N/rad |
| $\mathbf H_U$ | Hessian of the QP with respect to $\mathbf U$ | 1/N² |
| $\mathbf f(\cdot)$ | Linear term of the QP's cost; not the rotor thrusts | 1/N |
| plan | Planned reference over the horizon | mixed |

**The realizability ratio** is the largest fraction of the request that keeps every row satisfied:

$$r_H = \max\{\beta \in [0,1] : \mathbf G(\mathbf U^\star + \beta\,\delta\mathbf U) \le \mathbf h\} = \min\Big(1,\ \min_{i:\ \mathbf g_i^\top\delta\mathbf U > 0}\frac{h_i - \mathbf g_i^\top\mathbf U^\star}{\mathbf g_i^\top\delta\mathbf U}\Big),$$

| Symbol | Meaning | Units |
|---|---|---|
| $r_H$ | Realizability ratio: the fraction of the request that violates no row | none |
| $\beta$ | Trial fraction of the correction, from 0 to 1 | none |
| $\mathbf U^\star$ | Current solution of the QP | N |
| $\mathbf g_i^\top$, $h_i$ | Row $i$ of $\mathbf G$, and its bound | mixed |
| $h_i - \mathbf g_i^\top\mathbf U^\star$ | Room left in row $i$ | mixed |
| $\mathbf g_i^\top\delta\mathbf U$ | How much of that room the full correction uses; only rows where it is positive matter | mixed |

with $\mathbf U^\star$ the QP's current solution.
- A row already at its bound that the correction pushes further gives $r_H = 0$. A rotor at its ceiling asked for more thrust is exactly that case (checked).
- **One difference from the proposal:** it tested only the input box and rate. The soft tilt and altitude rows are rows of the same QP. If one of them becomes active, the MPC leaves its affine law just as surely, and Target Result 1 would be false (audit F-5). They must be in the test.

---

## 2. Target Result 1, and its proof

**Statement.** Consider the MPC at one solve, with state $\mathbf x_0$, command in flight $\mathbf u_{-1}$, and reference window $\mathbf F$ (plan plus any correction). Suppose that at $\mathbf F$ no row of the QP is active, i.e. the unconstrained minimiser $\mathbf U^{\text{aff}}(\mathbf F)$ satisfies all 420 rows strictly. Then, for every $\beta \in [0, r_H]$, the MPC's solution at $\mathbf F + \beta\,\Delta\mathbf F$ is the affine law $\mathbf U^{\text{aff}}(\mathbf F + \beta\,\Delta\mathbf F)$, with both slacks zero. **The correction is transmitted in full, and the applied command is affine in β.**

| Symbol | Meaning | Units |
|---|---|---|
| $\mathbf F$ | Reference window: the plan over the horizon plus any correction; not a force | mixed |
| $\Delta\mathbf F$ | Change of that window made by the requested correction | mixed |
| $\mathbf U^{\text{aff}}(\mathbf F)$ | Unconstrained commands for that window | N |
| $\beta$ | Fraction of the correction applied | none |
| $\mathbf s$ | The two slacks of the soft constraints | rad, m |
| $\rho_1$ | Linear penalty on the slacks (entry 06) | mixed |

**Proof.** The QP is strictly convex (entry 06), so a point satisfying its KKT conditions is its unique minimiser. Take the candidate $\mathbf U = \mathbf U^{\text{aff}}(\mathbf F + \beta\Delta\mathbf F)$, $\mathbf s = \mathbf 0$, with every row multiplier zero. Then:
- **Stationarity in $\mathbf U$** holds by definition of the affine minimiser.
- **Stationarity in $\mathbf s$.** The cost gradient there is $\rho_1 > 0$, balanced by the multiplier of the bound $\mathbf s \ge 0$, which is therefore $\rho_1 > 0$. That bound is active, with $\mathbf s = 0$, so complementarity holds.
- **Primal feasibility.** The candidate is $\mathbf U^\star + \beta\delta\mathbf U$, because the law is affine in the window. That is exactly the point the ratio test certifies for $\beta \le r_H$.

All KKT conditions hold, so the candidate is the solution. ∎

**How tight.** Over 40 random cases satisfying the premise:
- the constrained QP's solution equals the affine law to $10^{-9}$ at 0.25, 0.75 and 0.999 of $r_H$;
- at 1.05 $r_H$ it departs from it.

So $r_H$ is the exact boundary, not a conservative margin.

**What it covers.** The result is exact for the MPC we run, because that MPC *is* linear. The proposal said it would hold "to first order" for a nonlinear MPC; that caveat is gone. On the nonlinear plant the applied command is still exactly affine in β; what is no longer linear is the plant's response to it. In the linear closed-loop analysis, the whole loop is linear in α when the correction stays inside $r_H$ at every step. A run in which $r_H$ never fell below 1 gives $\mathbf y(0.5) = (\mathbf y(0) + \mathbf y(1))/2$ to $10^{-12}$.

---

## 3. The validity region, and the piecewise-affine structure

A linear MPC with linear constraints is a **piecewise-affine** function of its parameters (Bemporad, Morari, Dua and Pistikopoulos, 2002; README [35]). Here the parameters are the state, the command in flight, the plan window and the correction. Parameter space splits into **critical regions** (polytopes). In each, one set of constraints is active and the solution is one affine function.

The region with **no active constraint** is the set of parameters where the unconstrained law satisfies all rows. **$r_H$ is the distance, along the direction of the correction, from the current parameter to the boundary of that region**, measured in units of the requested correction. The premise "no constraint active" is the statement that the current parameter lies in that region. That is the validity region of the ratio test.

**When constraints are already active.** The MPC is then in a different critical region, with a different affine law. The exact transmission ratio is the distance to the boundary of *that* region, computed from the KKT sensitivity of the current active set: how the solution and the active multipliers move with β. We call it $r_{\text{PWA}}$. It ends where an inactive row becomes active or an active multiplier reaches zero. It is exact for the QP, but it requires the active set and a solve with it.

| Symbol | Meaning | Units |
|---|---|---|
| $r_{\text{PWA}}$ | Exact transmission ratio: the fraction up to which the QP keeps its current affine law | none |
| active row | Inequality met with equality at the current solution | — |
| multiplier | Force with which an active row holds the solution back; zero or positive at the optimum | mixed |
| critical region | Set of parameters that share one active set, and so one affine law | — |

**The degenerate case: a row active with a zero multiplier** (added 2026-12-22). Such a row is *weakly* active: the solution touches it without being held by it. The current parameter then lies on the boundary between two critical regions, one with the row active and one without, and the active set alone does not say which law applies next. A plain computation reads the sign of a multiplier that is zero up to rounding, and returns either 0 or the full distance by chance. The direction of the correction decides instead:

> **Directional rule.** If an active row has a multiplier below $10^{-5}$ and the correction would make it negative, release the row and recompute the sensitivity. Repeat until no such row is left. Then compute the exit distance as before.

Returning 0 in this case would be cautious but not exact: the QP does follow one affine law up to the larger ratio. The tolerance is not delicate. In the study below every multiplier is either below $5\times10^{-6}$ in size or above 0.4.

---

## 4. Measuring the error against the exact answers

Two exact references:
- **$r_{\text{PWA}}$**: the largest fraction transmitted without changing the MPC's active set, the exact answer to "how much passes through unchanged".
- **$r_{\text{LP}}$**: the largest fraction of the requested *position* change over the horizon that *any* admissible input sequence could deliver. This is a linear program over all input sequences and the physical answer to "how much can the rotors do". It is written around the ratio-test candidate, so $r_{\text{LP}} \ge r_H$ whenever the current solution is feasible.

| Symbol | Meaning | Units |
|---|---|---|
| $r_{\text{LP}}$ | Physical ratio: the largest fraction of the position change that any allowed input sequence can deliver | none |
| $r_{\text{PWA}}$ | Exact transmission ratio of the MPC as it is | none |
| $r_H$ | Ratio test of section 1 | none |

A first, naive formulation of the LP returned wrong optima: β ≈ 0 where the ratio test's candidate was strictly feasible, because of poor conditioning. Rewriting it in the null space of the output equality, with normalised rows, removed the problem; every LP in the study now solves.

**Scenarios.**
- **Three closed loops** with the constrained QP, each 6 s at 1 m altitude:
  - the 3 s figure-8 of entry 08;
  - a 2.2 s figure-8 at +30 % mass, peak acceleration 5.1 m/s²;
  - a 2.0 s figure-8 at +30 % mass, peak acceleration 6.2 m/s².
- **Two representative corrections**, evaluated every third step:
  - a mass-type vertical shift of 0.16 m (the size of the oracle for +30 % mass, entry 08);
  - a drag-type lateral lead of 0.05 m along the velocity.

| Scenario | Evaluations | Constraints active | $r_H < 1$ | $r_H > r_{\text{PWA}}$ | $r_{\text{LP}} - r_H$: max / mean |
|---|---|---|---|---|---|
| 3.0 s figure-8, nominal | 298 | 0 % | 50 % | 0 | 0.021 / 0.0001 |
| 2.2 s figure-8, mass ×1.3 | 298 | 69 % | 58 % | 61 | 0.030 / 0.0012 |
| 2.0 s figure-8, mass ×1.3 | 298 | 79 % | 60 % | 61 | 0.032 / 0.0020 |

What this shows:
1. **Where Result 1's premise holds, $r_H = r_{\text{PWA}}$ to $10^{-12}$** in all 452 such evaluations. There the ratio test *is* the exact answer.
2. **$r_H$ never exceeds the physical ratio and is within 0.032 of it everywhere** (mean gap at most 0.002). So the ratio test is not conservative in practice: almost all of what the rotors could deliver, the affine law asks for.
3. **When constraints are already active, $r_H$ over-states the exact transmission ratio** in 122 of 596 evaluations, sometimes by the whole range. In those cases the cheap test says "transmitted in full" while the MPC is in fact about to change its active set. **The ratio test is a certificate only when no constraint is active.**
4. **The correction is often not fully realizable** even on the moderate trajectory: $r_H < 1$ in half the evaluations. A 0.16 m altitude shift requested all at once, over the whole horizon, asks for a large immediate thrust change. This is why trust should rise gradually. The soft layer's rate limit on increases of α (proposal) is not a cosmetic choice: it keeps the requested input change small enough to be realizable.

**Check of the directional rule.** In every evaluation where a row was released (27 to 29 of the 442 with active constraints, depending on rounding), the QP was solved again at 0.98 $r_{\text{PWA}}$ and compared with the affine law. The largest difference is of order $10^{-15}$.

**Correction (2026-12-22).** An earlier version gave 135 instead of 122, for two reasons that the check now guards against. The sign of rounding-level multipliers decided 14 evaluations, so the count varied between machines. And the sensitivity came from a least-squares solve of a KKT matrix with a condition number of about $10^{12}$, which dropped real singular values and let active rows move. That did not change the count, but it changed $r_{\text{PWA}}$ in 79 evaluations, by up to 0.97. The sensitivity is now solved with normalised rows and no truncation, and the count is 122 under every BLAS setting tried.

**The rule for the hard layer (decision, [decisions.md](decisions.md)).** The realizability bound is $r_H$ when the current QP solution has **no active constraint**. The solver reports its active set, so this costs nothing to know. Otherwise the bound is $r_{\text{PWA}}$, the exact region-exit ratio of the current active set.

---

## 5. Cost

**On the PC (Python):** $r_H$ takes 0.22 ms per evaluation, $r_{\text{PWA}}$ 2.9 ms, and the LP 23 ms. $r_H$ is the cheapest by more than 5× and 50×.

**Operation count of $r_H$:**
- the box and rate rows cost $O(Nm)$: 640 multiply-accumulates;
- the tilt and altitude rows need the predicted states, $O(N^2 m)$: 9600 multiply-accumulates;
- at most 420 divisions.

| Symbol | Meaning | Units |
|---|---|---|
| $O(\cdot)$ | Order of growth of the operation count | — |
| $N$ | Horizon length, 20 | none |
| $m$ | Number of inputs, 4; not the mass | none |

**On board this is an estimate, not a measurement.** At about one multiply-accumulate per cycle at 168 MHz, it is of order 0.1 ms, against a 10 ms period. $r_{\text{PWA}}$ needs a solve with the current active set's KKT matrix. An active-set solver such as DAQP keeps a factorisation of exactly that matrix, so the cost should be of the order of one solver iteration; that is unmeasured.

**Normalisation.** $r_H$, $r_{\text{PWA}}$ and $r_{\text{LP}}$ are dimensionless fractions of the requested correction, so they transfer across vehicles without rescaling.

---

## 6. Correction (2026-12-28): the plant has the full inertia matrix

The sensitivity matrix, the 420 rows, the ratio test and the proof of Target Result 1 involve the MPC only, so **none of them changes**. What changes is the path the plant takes in the runs of section 4, and so the states at which the ratios are evaluated.

| Quantity | Diagonal (superseded) | Full matrix (valid) |
|---|---|---|
| Evaluations without an active constraint, where $r_H = r_{\text{PWA}}$ to $10^{-12}$ | 452 of 452 | **460 of 460** |
| Constraints active: 3.0 / 2.2 / 2.0 s figure-8 | 0 / 69 / 79 % | **0 / 68 / 78 %** |
| $r_H < 1$ in the three runs | 50 / 58 / 60 % | **50 / 58 / 60 %** |
| $r_H$ over-states $r_{\text{PWA}}$ | 122 of 596 | **123 of 596** (61 and 62) |
| $r_{\text{LP}} - r_H$, largest | 0.021 / 0.030 / 0.032 | **0.021 / 0.040 / 0.048** |
| $r_{\text{LP}} - r_H$, mean | 0.0001 / 0.0012 / 0.0020 | **0.0002 / 0.0032 / 0.0052** |
| Evaluations with a released (weakly active) row | 27 to 29 of 442 | **2 of 434** |

The conclusions of section 4 and the hard-layer rule stand. Weakly active rows are now rare. A likely reason, not tested, is that the full inertia breaks the exact symmetry between rotors.

---

## 7. Lift compensation (2026-12-28): what it does to the constraints and to $r_H$

Entry 08, section 7, adds a known part $\mathbf U_c$ to the command, computed from the plan. The QP then solves for $\mathbf V = \mathbf U - \mathbf U_c$. In the form of section 1, every row reads $\mathbf G\mathbf V \le \mathbf h_c$ with the *same* $\mathbf G$, and the bounds are:

- **box, upper:** $u_{\max} - \mathbf U_c$: the ceiling is closer by the compensation;
- **box, lower:** $-u_{\min} + \mathbf U_c$: the floor is further away by the same amount;
- **rate:** each bound moves by the *change* of $\mathbf U_c$ from one step to the next;
- **tilt and altitude:** the same rows and the same bounds.

| Symbol | Meaning | Units |
|---|---|---|
| $\mathbf U_c$ | Lift-compensation commands over the horizon, stacked | N |
| $\mathbf V$ | Part of the commands that the linear model sees | N |
| $\mathbf h_c$ | Bounds after the shift | mixed |
| $u_{\min}$, $u_{\max}$ | Box of entry 06, as deviations from hover | N |

**Target Result 1 is unchanged.** Its proof uses three facts: the Hessian is positive definite, the unconstrained law is affine in the window, and the bounds do not depend on β. All three still hold, since $\mathbf U_c$ depends on the plan and not on the correction. The requested change $\delta\mathbf U$ is also the same constant matrix times $\Delta\mathbf R$. (Checked in 447 cases: up to $r_H$ the constrained QP follows the affine law to $10^{-9}$.)

**$r_H$ keeps its formula, with $\mathbf h_c$ in place of $\mathbf h$.** For the box and rate rows this is exactly the room left to the *real* command $\mathbf V + \mathbf U_c$, which is what the rotors see. So:
- a correction that asks for more thrust and is limited by the ceiling gets a *smaller* $r_H$;
- one limited by the floor gets a *larger* one;
- one limited by a rate row can go either way.

**How large.** On the figure-8 the compensation takes at most 0.0045 N of the 0.0489 N of ceiling headroom (9 percent). For a sudden vertical shift of 0.16 m, up or down, $r_H$ changes by at most 0.003, and its mean stays at 0.718. The limiting row there is always a rate row, and the compensation changes slowly. For the 0.05 m lateral lead, $r_H$ stays 1. On faster trajectories the ceiling rows will matter more.

---

## 8. The exact feedforward (2026-12-29): now the tilt rows move too

Entry 08, section 8, takes a known planned part out of the *state* as well as out of the command. The rows are still $\mathbf G\mathbf V \le \mathbf h_c$ with the same $\mathbf G$. The bounds are:

- **box and rate:** as in section 7, but $\mathbf U_c$ now differs from rotor to rotor and can be slightly negative;
- **tilt:** $\theta_{\max} - \theta_{c,k}$ above and $\theta_{\max} + \theta_{c,k}$ below, for roll and pitch at each step $k$ (each still minus the free response);
- **altitude:** unchanged.

| Symbol | Meaning | Units |
|---|---|---|
| $\theta_{c,k}$ | Exact planned roll or pitch minus the small-angle one, at horizon step $k$ | rad |
| $\theta_{\max}$ | Tilt limit | rad |
| $\mathbf U_c$, $\mathbf V$, $\mathbf h_c$ | As in section 7 | N, N, mixed |

The exact tilt is smaller than the small-angle one, so $\theta_{c,k}$ points against the planned tilt. The side towards which the plan leans gains room, and the other side loses the same amount.

**Target Result 1 is unchanged.** Its three facts still hold: same positive definite Hessian; affine law in the window; bounds that do not depend on β, because $\mathbf x_c$ and $\mathbf U_c$ come from the plan and never from the correction. (Rechecked in 894 cases on two figure-8s: up to $r_H$ the constrained QP follows the affine law to $10^{-9}$ with zero slacks. The room in every row is that of the real command and the real tilt.)

**Effect on $r_H$, against setting `off`:**

| Request | Limiting rows | Mean $r_H$: off / lift / exact | Change with the exact feedforward |
|---|---|---|---|
| Figure-8, 3.0 s: 0.16 m up | rate | 0.718 / 0.718 / 0.718 | −0.003 to +0.003 |
| Figure-8, 3.0 s: 0.05 m ahead or behind | none | 1 / 1 / 1 | 0 |
| Figure-8, 2.8 s: 0.15 m ahead | rate | 0.748 / 0.746 / 0.746 | −0.004 to +0.001 |
| Figure-8, 2.8 s: 0.15 m behind | rate, tilt in 23 of 149 | 0.724 / 0.722 / **0.731** | −0.005 to **+0.078** |

Where the rate limits, the change is negligible, because the known command changes slowly (at most 0.0004 N per period, of 0.0268 N allowed). Where the tilt limits, $r_H$ *rises*: the small-angle tilt had overstated the real tilt, by up to 0.84° there, so the old bound was too strict.

---

## What this entry commits us to, and what is open

**Committed.**
- **Definition.** $r_H$ is the ratio test over all 420 QP rows (box, rate, soft tilt, soft altitude) with the slacks at zero, along $\delta\mathbf U = (\partial\mathbf U^{\text{aff}}/\partial\Delta\mathbf R)\,\Delta\mathbf R$. That sensitivity is a constant matrix, because the MPC is linear and time-invariant.
- **Target Result 1, proved for the MPC we run.** If no row is active at the current solve and β ≤ $r_H$, the constrained QP's solution is the affine law with zero slacks: the correction is transmitted in full and the command is affine in β. The bound is sharp (checked at 1.05 $r_H$). The proposal's "to first order" caveat does not apply: the MPC is linear, and only the plant's response is not.
- **Validity region.** $r_H$ is the exit distance from the critical region with no active constraint. With constraints active, the exact transmission ratio is $r_{\text{PWA}}$ of the current active set, and $r_H$ can over-state it (122 of 596 evaluations in aggressive runs). Weakly active rows are resolved by the directional rule.
- **Error against the physical LP.** $r_H$ never exceeds $r_{\text{LP}}$ and is within 0.032 of it (mean at most 0.002). **Corrected 2026-12-28: within 0.048, mean at most 0.006** (section 6).
- **Hard-layer rule.** Use $r_H$ when no constraint is active, otherwise $r_{\text{PWA}}$.

**Deferred, noted, not forgotten.**
- Measured on-board cost of $r_H$ and $r_{\text{PWA}}$ (hardware phase).
- The same measurement on the nonlinear plant, and with the oracle corrections of entry 08 instead of representative ones. Both are part of the oracle experiments of Phase 4.
- How the soft layer's rate limit on trust should be set from $r_H$: entry 12.
- **Jumps in the trust limit: entry 12.** The directional rule removes the ambiguity, not the discontinuity. $r_{\text{PWA}}$ can still change abruptly when a constraint becomes active or inactive: in the 2.0 s figure-8 it falls from 1.00 to 0.006 between two samples 30 ms apart. The soft layer must handle such jumps.

**Open for the next entry (10, the loop-gain bound).** Realizability guards against saturation; it says nothing about the second mechanism, the feedback loop that a state-dependent correction closes (entry 08). Entry 10 computes the closed-loop gain from a reference perturbation to the window the learned correction reads, *including attitude*, as entry 07 requires. It certifies a Lipschitz bound for the learned map, and checks that the resulting small-gain bound on α is not vacuous.

*This entry is locked. We do not proceed to 10 until the following can be explained in plain language: what the ratio test computes and why it must include the soft tilt and altitude rows; why the correction's input sensitivity is a constant matrix here; the proof of Target Result 1 and why it is exact for our MPC rather than first-order; what a critical region is and why $r_H$ is a distance to its boundary; why $r_H$ stops being a certificate once a constraint is active, and what replaces it; and why a correction requested all at once is less realizable than one introduced gradually.*
