# Phase 4C results: corrections that read the state

**Question.** Does a correction become harmful because it reacts to the drone's state, even when its size is right?

Everything below was predicted first, in [`phase4c_predictions.md`](phase4c_predictions.md) (commit `535cab3`), and judged by [`phase4c_judge.py`](phase4c_judge.py) without changing a criterion. Every single case is in [`phase4c_points.md`](phase4c_points.md). The theory is in [entry 10, sections 8 to 10](../notebook/10_loop_gain.md).

**Set-up in one paragraph.** The frozen MPC gets the oracle of Phase 4B plus a part that reads one state channel: gain × deviation from the plan. On the plan that part is zero, so the correction has the right size. *With* means that it moves the target in the direction of the deviation, *against* the opposite. The realistic case is the averaging mass estimator of entry 10, alone. No network, no supervisor, no tuning, no test-only fault. Interior RMS in mm, MuJoCo at 1 ms. *Harmful* means control lost, or an error more than 10 % and more than 0.1 mm above the same flight without the part that reads the state.

<!-- MAIN -->

## Stage 2: the flights

| | up to 0.9 × limit | 1.1 × limit | 1.5 × limit |
|---|---|---|---|
| Cases | 756 | 189 | 189 |
| Harmful | 163 | 169 | 189 |
| of these, no limit active in the whole flight | 101 | 70 | 16 |
| Control lost | 5 | 12 | 76 |

- **The linear limit is where it was predicted.** In hover the growth rate is right within 0.1 1/s or 10 % in 369 of 372 cases, in flight within 0.2 1/s or 25 % in 691 of 696.
- **Below the limit there is harm too, but it is small.** The loop is stable, yet it amplifies the small error that the oracle leaves. Without a mass fault and without the estimator this costs at most 3.7 mm (position with, offset 1 mm, at 0.9).
- **All five losses of control below the limit are the heavy drone on the tilted circle**, where the thrust ceiling is active from the start: position against at 0.75 and 0.9, velocity with at 0.75 and 0.9, and the estimator at 0.9.
- **Above the limit, 66 flights without a mass fault lose control**, the fastest after 1.5 s (tilt against, offset 1 mm, figure-8). Many others end in a swing that the limits hold.
- **The hover limit is not exact in flight.** One case without a mass fault clearly grows below its limit: the estimator at delay 10 ms on the figure-8 at 0.9 (linear −0.72 1/s, flown +0.33 1/s, 45 mm). Two cases of position against on the tilted circle, at 0.9, neither grow nor die out (+0.02 and +0.08 1/s).

### The replay test

All 521 harmful cases were replayed.

| Version | What is replayed | Result |
|---|---|---|
| Same start (as asked) | the recorded correction, same fault, same start | the same flight, bit for bit, 521 of 521 |
| Other start | the recorded correction, started 1 mm away | the difference dies out: at most 3.7 % of what the live loop leaves, in all 317 growing cases |
| Hover, undisturbed record | the correction recorded without the 1 mm start offset, flown with it | the harm is gone: at most 1.1 % left, in all 81 cases |

**The first version cannot answer the question.** Simulator and controller have no randomness, so the same start and the same shifts always give the same flight. By the rule "if it stays, the correction itself was wrong" it would blame the correction every time, whatever the cause. It only proves that the recording is right. The other two versions change one thing, the start, and they answer it: **the feedback loop makes the harm.** Cut the loop, and a disturbance dies out as if there were no such part.

**What this does not say.** The recorded shifts themselves are bad shifts. Flown again from the same start they do the same damage. They became bad because the loop fed on itself.

**Hard cases, reported apart** (mass ×1.2 on the tilted circle, and the estimator on the heavy drone): with the frozen correction the difference dies out there too, except in some cases of the estimator. That one is up to several times too large, so there the *size* is wrong as well.

**Flights that lost control** were compared only up to the moment of the loss. The replay goes on with zero shift, and that part is not used.

### At 0.5 ms

The points at 0.9 and 1.1 were flown again with 0.5 ms steps. The side of the limit agrees with the linear loop in 329 of 341 cases, and in hover the change of the rate in 124 of 124. Five of the 12 exceptions are position against, close to its slow limit.

<!-- TRUST -->
