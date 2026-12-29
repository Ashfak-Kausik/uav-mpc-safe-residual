# One more aggressive flight: candidates and registered predictions (2026-12-29)

**Written before the flight.** (Flown since: [`phase4a2_results.md`](phase4a2_results.md). The predictions below are unchanged.) Everything here comes from the plan and from the linear prediction with limits. Made with `phase4a_aggressive.py`, after the grid of Phase 4A was flown at 1 ms.

## Why a new flight

On the flights of the grid, no stable point reaches a rotor or rate limit. The new flight must come close to a limit without a fault and reach it with +20 % mass, with the planned tilt below 20°.

- **The rate limit cannot be the target.** It allows 26.8 mN of change per rotor and period. Every plan in the scan that meets the tilt and ceiling conditions asks for at most 2.6 mN.
- **The thrust ceiling can, but only with vertical motion.** A level flight at 20° of tilt needs only $1/\cos 20° = 1.064$ times the hover thrust. The ceiling is at 1.687 times. Accelerating upwards uses the rest directly.

## The candidates

All start and end inside 9 s, with a 2 s fade-in. $w = 2\pi/T$; heights are relative to 1 m.

- **`heave`**: $z = 0.35\sin(wt)$, $T = 1.5$ s. Straight up and down.
- **`figure8_heave`**: $x = 0.15\sin(wt)$, $y = 0.075\sin(2wt)$, $z = 0.3\sin(2wt)$, $T = 3$ s.
- **`tilted_circle`**: $x = 0.15\sin(wt)$, $y = 0.15(\cos(wt) - 1)$, $z = 0.5\sin(wt)$, $T = 2$ s.

| From the plan only | `heave` | `figure8_heave` | `tilted_circle` |
|---|---|---|---|
| Largest planned tilt | 0° | 17.8° | 16.9° |
| Smallest room to the thrust ceiling, per rotor | 2.8 mN | 8.7 mN | 5.0 mN |
| Smallest room to the thrust floor, per rotor | 11.0 mN | 17.5 mN | 22.1 mN |
| Largest thrust change per period (limit 26.8 mN) | 2.5 mN | 2.2 mN | 1.9 mN |
| Largest speed | 1.47 m/s | 1.33 m/s | 1.64 m/s |
| Height range | 0.65 to 1.35 m | 0.70 to 1.30 m | 0.50 to 1.50 m |

| Expected periods with an active limit, of 900 | `heave` | `figure8_heave` | `tilted_circle` |
|---|---|---|---|
| No fault | 0 | 0 | 0 |
| Mass +10 % | 235 (ceiling) | 126 (ceiling) | 54 (ceiling) |
| Mass +20 % | 371 (ceiling), 57 (floor) | 321 (ceiling) | 301 (ceiling) |

## Recommendation: `tilted_circle`

- It uses 90 % of the room between hover and the ceiling, and it tilts as well, so the rotors and the attitude are both at work.
- Only the ceiling becomes active. In `heave` both ends do, which mixes two effects, and there is no tilt at all.
- Its tilt keeps 3.1° of room. `figure8_heave` keeps 2.2° and stays further from the ceiling (8.7 mN).
- With +10 % mass the ceiling is only touched, and with +20 % it is active for a third of the flight. That gives a mild and a strong case on one plan.

## Registered predictions for `tilted_circle`

Method: the linear prediction of `phase4a_predictions.md` with the constrained QP and the simulator's 1 ms stepping, now with the exact force on the vehicle (`"force"` in `phase4a_predict.py`, the version that explained F7 and drag ×16). Interior: without the first 1.5 s and the last 1 s.

| # | Quantity | No fault | Mass +10 % | Mass +20 % | It fails if |
|---|---|---|---|---|---|
| G1 | Periods at the ceiling | 0 | 54 | 301 | no fault: any; +10 %: off by more than 25; +20 %: by more than 15 % |
| G2 | Any other limit active | none | none | none | any |
| G3 | First active period | – | 1.38 s | 1.32 s | off by more than 0.1 s |
| G4 | Interior RMS | 0.361 mm | 60.0 mm | 194.8 mm | no fault: off by more than 10 %; +10 %: 3 %; +20 %: 5 % |
| G5 | Mean height error | −0.04 mm | −56.7 mm | −169.8 mm | +10 %: off by more than 3 %; +20 %: 5 % |
| G6 | Largest error | 0.7 mm | 104 mm | 348 mm | +10 and +20 %: off by more than 10 % |
| G7 | Largest tilt | 16.9° | 16.9° | 17.8° | off by more than 1.5° |
| G8 | Control kept to the end | yes | yes | yes | lost |

**What to look for.** Without saturation, +20 % mass would cost about twice as much as +10 %. Here it is expected to cost 3.2 times as much. That extra error comes from the ceiling. A shifted reference cannot remove it by asking for more thrust, because there is no more thrust.
