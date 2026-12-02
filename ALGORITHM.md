# How the fuzzy parking controllers work

This document explains how the fuzzy logic controllers in this project are configured and how
they turn the vehicle's position and orientation into a steering angle. All numbers are taken
from the code (`src/fuzzy.rs`, `src/car/`, `src/truck/`).

- [1. Fuzzy logic in five steps](#1-fuzzy-logic-in-five-steps)
- [2. The inference engine](#2-the-inference-engine-srcfuzzyrs)
- [3. Garage controllers (reference)](#3-garage-controllers-reference)
- [4. Worked example](#4-worked-example)
- [5. The control loop](#5-the-control-loop)
- [6. Vehicle models](#6-vehicle-models)
- [7. The truck: steering a trailer backwards](#7-the-truck-steering-a-trailer-backwards)
- [8. Parallel parking](#8-parallel-parking)
- [9. Smooth manoeuvres: hysteresis](#9-smooth-manoeuvres-hysteresis)
- [10. How the parameters were found](#10-how-the-parameters-were-found)

---

## 1. Fuzzy logic in five steps

A conventional controller needs an equation; a fuzzy controller needs **linguistic rules** of the
kind a driver would state:

> *IF the car is **left of the garage** AND it points **left-down** THEN steer **positive big**.*

To compute with such rules, a fuzzy controller goes through five steps:

```mermaid
flowchart LR
    A["Crisp inputs<br/>x = 0, beta = 0°"] --> B["1. Fuzzification<br/>degree of membership<br/>in each term"]
    B --> C["2. Rule evaluation<br/>AND = min"]
    C --> D["3. Implication<br/>clip output term"]
    D --> E["4. Aggregation<br/>max over rules"]
    E --> F["5. Defuzzification<br/>Center of Area"]
    F --> G["Crisp output<br/>steering = 24.17°"]
```

1. **Fuzzification.** Each input variable is covered by overlapping *terms* (e.g. *left*,
   *center*, *right*). A membership function gives every term a degree between 0 and 1 for the
   current input value. A value can belong partly to two neighbouring terms. This overlap is
   what makes fuzzy control smooth.
2. **Rule evaluation.** Every rule has two conditions joined by AND. The rule's *firing
   strength* is the minimum of the two membership degrees.
3. **Implication.** The rule's output term (a fuzzy set on the steering axis) is clipped at the
   firing strength.
4. **Aggregation.** The clipped output sets of all rules are combined by taking the maximum
   point by point. The result is one irregular shape over the steering range.
5. **Defuzzification.** The *Center of Area* (centroid) of that shape is the crisp steering
   angle.

This is a **Mamdani** fuzzy inference system, the same type as in the MathWorks
[water tank example](https://de.mathworks.com/help/fuzzy/water-level-control-in-a-tank.html),
which is a good introduction to the concepts.

## 2. The inference engine (`src/fuzzy.rs`)

| Element | Implementation |
|---|---|
| Membership functions | Trapezoid `(a, b, c, d)`: 0 below `a`, rising to 1 at `b`, 1 until `c`, falling to 0 at `d`. A triangle is the trapezoid `(a, b, b, c)`. A repeated first/last value makes a *shoulder* (stays 1 to the range edge). |
| Inputs | Exactly two per system. Inputs are clamped to the variable's range. |
| Rule base | A full table: one rule per combination of input terms (5 × 7 = 35 for the parking controllers). Rule number `n = 7 · i + j + 1` for row `i`, column `j`. |
| AND | minimum |
| Implication | minimum (clipping) |
| Aggregation | maximum |
| Defuzzification | Center of Area, by the trapezoidal rule over 600 intervals of the output range |
| No rule fires | output 0 |

The engine has no GUI, clock or thread dependency, so it behaves identically on desktop and
in the browser, and every controller can be unit-tested.

## 3. Garage controllers (reference)

The garage task is the reference demo: reverse into a garage centred at `x = 5` at the bottom
of the scene. There are **two controllers with identical variables but different rule bases**:
one is used while driving forward, the other while reversing.

### Input `vehicle_position` (0 … 10, garage centre at 5)

| Term | Breakpoints |
|---|---|
| left | (0, 0, 1, 4) |
| left-center | (3, 4, 5) |
| center | (4.5, 5, 5.5) |
| right-center | (5, 6, 7) |
| right | (6, 9, 10, 10) |

The narrow *center* term (±0.5) makes the controller precise near the garage; the wide
*left* / *right* shoulders treat everything far away the same.

### Input `vehicle_orientation` (−90 … 270°, 0 = nose left, 90 = up, 180 = right, 270 = down)

| Term | Breakpoints |
|---|---|
| left-down | (−90, −90, −45, 20) |
| left | (−20, 20, 70) |
| left-up | (45, 70, 90) |
| up | (75, 90, 105) |
| right-up | (90, 110, 135) |
| right | (110, 160, 200) |
| right-down | (160, 225, 270, 270) |

### Output `steering_angle` (−30 … 30°, positive = turn right when driving forward)

| Term | Breakpoints |
|---|---|
| NegBig | (−30, −30, −15) |
| NegMed | (−30, −15, −5) |
| NegSmall | (−15, −5, 0) |
| Zero | (−5, 0, 5) |
| PosSmall | (0, 5, 15) |
| PosMed | (5, 15, 30) |
| PosBig | (15, 30, 30) |

### Forward rule base (rows: position, columns: orientation)

| position \ orientation | left-down | left | left-up | up | right-up | right | right-down |
|---|---|---|---|---|---|---|---|
| left         | PosBig | PosBig   | PosMed   | PosMed | PosSmall | NegSmall | NegBig |
| left-center  | PosBig | PosBig   | PosMed   | PosMed | PosSmall | NegSmall | NegMed |
| center       | PosMed | PosMed   | PosSmall | Zero   | NegSmall | NegMed   | NegMed |
| right-center | PosMed | PosSmall | NegSmall | NegMed | NegMed   | NegBig   | NegBig |
| right        | PosMed | PosSmall | NegSmall | NegMed | NegMed   | NegBig   | NegBig |

### Backward rule base

| position \ orientation | left-down | left | left-up | up | right-up | right | right-down |
|---|---|---|---|---|---|---|---|
| left         | NegSmall | PosSmall | PosMed   | PosMed | PosBig   | PosBig   | PosBig   |
| left-center  | NegMed   | NegSmall | PosSmall | PosMed | PosMed   | PosBig   | PosBig   |
| center       | NegMed   | NegMed   | NegSmall | Zero   | PosSmall | PosMed   | PosMed   |
| right-center | NegBig   | NegBig   | NegBig   | NegMed | NegMed   | NegSmall | NegSmall |
| right        | NegBig   | NegBig   | NegBig   | NegMed | NegMed   | NegSmall | NegSmall |

How to read the tables: the centre cell (*center*, *up*) is **Zero**. A vehicle above the
garage and pointing straight up needs no correction. Around it the rules steer so that the
vehicle first turns towards the centre line and then straightens up. While reversing, the
steering signs are reversed compared with driving forward, because the rear end leads.

## 4. Worked example

These are the reference test cases of both controllers (they are also unit tests): input
`vehicle_position = 0`, `vehicle_orientation = 0°` (far left, nose pointing left).

**Fuzzification**

| Variable | Term | Degree |
|---|---|---|
| position 0 | left (0, 0, 1, 4) | 1.0 (on the shoulder) |
| orientation 0 | left-down (−90, −90, −45, 20) | (20 − 0) / (20 − (−45)) = **0.3077** |
| orientation 0 | left (−20, 20, 70) | (0 − (−20)) / (20 − (−20)) = **0.5** |

**Rule evaluation (AND = min)**

| Rule | Condition | Strength | Forward output | Backward output |
|---|---|---|---|---|
| 1 | left AND left-down | min(1, 0.3077) = 0.3077 | PosBig | NegSmall |
| 2 | left AND left | min(1, 0.5) = 0.5 | PosBig | PosSmall |

**Forward controller:** both rules point to *PosBig*. Aggregation takes the maximum, so
*PosBig* (15, 30, 30) is clipped at 0.5. The centroid of that clipped triangle is
**24.17°**, a hard right turn that brings the nose round towards the garage. (Reference:
24.1687.)

**Backward controller:** *NegSmall* is clipped at 0.31 and *PosSmall* at 0.5. The centroid of
the combined shape lies slightly on the positive side: **1.17°**. (The reference screenshot
shows 1.136; the 3 % difference comes from the membership breakpoints, which had to be measured
from plot images.)

A second example shows several rules firing at once. Backward controller at
`position 6.5`, `orientation 60°`: rules 23, 24, 30 and 31 fire with strengths 0.2, 0.5, 0.17
and 0.17, all with *NegBig*, so the output is −24.17°.

## 5. The control loop

Every 120 ms (one *step*) the simulation does:

```mermaid
flowchart TD
    A[state: x, y, beta, direction] --> B[direction logic]
    B --> C{direction}
    C -->|forward| D[forward controller]
    C -->|backward| E[backward controller]
    D --> F["vehicle model: drive one step<br/>with that steering angle"]
    E --> F
    F --> G{arrived?}
    G -->|no| A
    G -->|yes| H[stop]
```

Only `x` and `beta` go into the fuzzy controllers. `y` (the distance from the garage) is used
only by the **direction logic**, which decides whether to reverse or pull forward:

```
while reversing:
    aligned   = 4.85 <= x <= 5.17  and  88 <= beta <= 92
    nose_down = -90 <= beta <= 0  or  180 <= beta <= 270
    if y > 1.0      -> keep reversing      (still far from the garage)
    elif aligned    -> keep reversing      (lined up: go in)
    elif nose_down  -> keep reversing
    else            -> drive forward       (close but not lined up: pull out and retry)

while driving forward:
    if y < 4.0 -> keep driving forward, else reverse again
```

So the controller never has to solve the whole task at once. Each fuzzy controller only has to
point the vehicle at the garage centre line, and the direction logic chains forward and
backward segments into a manoeuvre, as a human driver would.

## 6. Vehicle models

### Car (`car/sim.rs`, the reference model)

A kinematic single-track ("bicycle") model. The car moves `s = 0.26` per step, axles
`a = 0.3` from the centre, `dir = −1` forward / `+1` backward:

```
phi == 0:   x' = x + dir * s * cos(beta)
            y' = y - dir * s * sin(beta)
phi != 0:   r     = a * cot(phi)                  turning radius
            eta   = dir * 50 * tan(phi)           heading change per step (deg)
            beta' = wrap(beta - eta)              into (-90, 270)
            x'    = x + r * (sin(beta) - sin(beta'))
            y'    = y + r * (cos(beta) - cos(beta'))
```

The steering limit is ±30°. The nose points along `(−cos beta, sin beta)`.

### Truck (`truck/sim.rs`)

Tractor (wheelbase `L0 = 0.6`) with a semi-trailer hitched `M = 0.15` behind the tractor's
rear axle (trailer wheelbase `L1 = 1.65`). Per small distance `ds` driven by the tractor's rear
axle, with `t = tan(phi)` and hitch angle `gamma = beta_tractor − beta_trailer`:

```
d beta_tractor = t / L0 * ds
d beta_trailer = (sin(gamma) - M / L0 * t * cos(gamma)) / L1 * ds
```

One step is 0.4, integrated in 16 sub-steps. The truck turns far less sharply than the car, so
its whole scene is the reference scene scaled by 2.5 (x 0…25). The controllers still see
reference units: `vehicle_position = 5 + (x − 12.5) / 2.5`.

## 7. The truck: steering a trailer backwards

Driving **forward**, the truck is easy: the forward controller steers the tractor exactly as it
steered the car, and the trailer follows by itself.

Driving **backward**, a trailer is unstable. Any hitch angle grows by itself until the truck
jack-knifes. Feeding the backward controller's output straight into the tractor's wheels does
not work. Instead, the system uses a cascade:

```mermaid
flowchart LR
    A["trailer axle<br/>position, orientation"] --> B["backward fuzzy controller<br/>(the car's)"]
    B -->|"virtual steering phi_v"| C["target hitch angle<br/>gamma* = clamp(g · phi_v, ±max)"]
    C --> D["hitch-angle loop<br/>phi = steady(gamma*) + k · (gamma − gamma*)"]
    D -->|tractor steering| E[truck model]
    E -->|gamma| D
    E --> A
```

1. The **fuzzy controller steers the trailer** as if the trailer were the car: its inputs are
   the trailer axle's position and the trailer's orientation.
2. Its output is a *virtual* steering angle. It is turned into a **target hitch angle**
   `gamma* = clamp(g · phi_v, ±max)`.
3. A small **inner loop** computes the tractor steering that holds that hitch angle: the
   steady-state steering `atan(sin(gamma*) · L0 / (L1 + M · cos(gamma*)))` plus a proportional
   correction `k · (gamma − gamma*)`. This stabilises the trailer.

| Gains (`HitchTuning`) | g | max | k |
|---|---|---|---|
| garage and lane following | 2.0 | 45° | 1.5 |
| reversing into the parking slot | 3.24 | 52° | 1.41 |

The direction logic of section 5 is applied to the trailer axle (in reference units), so the
whole reference strategy carries over to the truck unchanged.

## 8. Parallel parking

Parallel parking is not part of the reference. It was designed for this project and reuses
the same building blocks. The manoeuvre has three phases:

```mermaid
stateDiagram-v2
    [*] --> Approach
    Approach --> Lane: on the road line, nose right
    Lane --> Park: straight on the lane at the stage point
    Park --> [*]: on the slot line, parallel, centred
```

1. **Approach:** drive onto a line along the road, well clear of the kerb, nose to the right.
   If the nose points at the kerb and there is little room, back away first.
2. **Lane:** move over to a lane next to the kerb and stop just to the right of the slot (the
   *stage point*), straight.
3. **Park:** reverse into the slot; near an end wall change direction; once on the slot's
   centre line and parallel, move to the slot centre.

### Reusing the garage controllers: a turned frame

Following a line along the road to the right is the garage task **turned by 90°**. The line
takes the place of `x = 5` and "nose right" the place of "nose up". In phases 1 and 2 the
reference controllers simply get transformed inputs:

```
vehicle_position    = 5 - (y - line_y)      (truck: divided by 2.5)
vehicle_orientation = beta - 90
```

No new rules are needed to drive along the road in either direction.

### Parallel-parking controllers (`slot_backward`, `slot_forward`)

For phase 3 each vehicle has two more fuzzy controllers with the same inference:

- `slot-offset`: lateral distance from the slot's centre line (−2…2, positive = road side).
  For the truck reversing, this is the trailer axle.
- `slot-heading`: orientation relative to "parallel, nose right" (−180…180°, negative = nose
  towards the road).
- output: `steering_angle` (same terms as above).

The terms are built from five shape parameters (`SlotShape`):

| Term | Breakpoints |
|---|---|
| far-below / below / on-line / above / far-above | (−2, −2, −far, −near), (−far, −near, 0), (−near, 0, near), (0, near, far), (near, far, 2, 2) |
| up-big / up-med / up-small / parallel / down-small / down-med / down-big | (−180, −180, −big, −med), (−big, −med, −small), (−med, −small, 0), (−small, 0, small), (0, small, med), (small, med, big), (med, big, 180, 180) |

| `SlotShape` | near | far | small | med | big |
|---|---|---|---|---|---|
| car | 0.28 | 0.46 | 5° | 42° | 56° |
| truck | 0.29 | 0.64 | 8° | 20.8° | 23.4° |

Backward rule base (the same for both vehicles). Each row aims at a heading that leads back to
the line and steers in proportion to the difference from it:

| offset \ heading | up-big | up-med | up-small | parallel | down-small | down-med | down-big |
|---|---|---|---|---|---|---|---|
| far-below | NegBig | NegBig | NegBig | NegBig | NegMed | Zero | PosSmall |
| below     | NegBig | NegBig | NegMed | NegSmall | Zero | PosSmall | PosMed |
| on-line   | NegBig | NegMed | NegSmall | Zero | PosSmall | PosMed | PosBig |
| above     | NegMed | NegSmall | Zero | PosSmall | PosMed | PosBig | PosBig |
| far-above | NegSmall | Zero | PosMed | PosBig | PosBig | PosBig | PosBig |

The forward rule base is the same table with the heading columns in reverse order (when driving
forward, the vehicle turns the other way for the same steering sign).

## 9. Smooth manoeuvres: hysteresis

A fuzzy controller steers smoothly, but the **direction logic** is a set of crisp thresholds.
Without care, a vehicle sitting right at a threshold flips direction every step: forward one
step, back one step, forward again. Three rules prevent that, for both vehicles:

| Situation | Without hysteresis | Rule |
|---|---|---|
| Backing away from the kerb (approach) | toggles at the threshold height | Start backing only when close to the kerb, then keep backing well beyond the threshold (car: start below y 1.2, stop above 2.2). |
| Reaching the stage point (lane) | nearly straight → forward 1 → straight but past it → back 1 → … | Keep a direction until the vehicle is straight; if already reversing and nearly straight (≤ 12°), carry straight on into the slot. |
| Centring in the slot (park) | flips every time the centre is crossed | Within 0.5 of the centre, keep the current direction (unless a wall is near). |

In addition, the "parked" tolerances were set to what is visually parked (car: within 0.3 of
the centre, 0.1 of the line, 4° of parallel; truck: 0.6 / 0.12 / 4°). This avoids a final
correction move by a few centimetres.

Effect on parallel parking:

| | direction changes per run | mean steps |
|---|---|---|
| car before → after | 6.0 → 2.0 | 55 → 48 |
| truck before → after | 33 → 2.4 | 215 → 87 |

## 10. How the parameters were found

- **Garage controllers:** taken from the reference. The rule tables were read from the
  specification images. The membership breakpoints were measured from the plot pixels and
  checked against the rule strengths shown in the reference test examples (section 4).
- **Parallel-parking controllers and thresholds:** found by **random local search over
  simulated runs**, not by hand. A candidate parameter set (slot shape, hitch gains, lane
  position, stage offset, wall margin) is scored on hundreds of random start poses for several
  slot widths. The score is the mean number of direction changes, plus a heavy penalty for any
  contact or failure to park. Better candidates replace the current one, and the winner is
  checked on a fresh set of start poses it was not tuned on.
- **Verification:** the survey programs in `examples/` park from thousands of random start
  poses and check for contact with the kerb and slot walls at every step and half-way through
  it. Unit tests guard the reference examples, collision-free parking and the absence of short
  back-and-forth moves.

## References

- [Autonomous Parking Using Fuzzy Inference System — MathWorks](https://www.mathworks.com/help/fuzzy/autonomous-parking-using-fuzzy-inference-system.html)
  — a tree of Sugeno systems (forward/backward steering and speed, merged by combiner systems),
  tuned with ANFIS and pattern search.
- [Yu Wang, Xiaoxi Zhu: Fuzzy Logic based Systems for Autonomous Parking – Part I (arXiv:1912.06764)](https://arxiv.org/pdf/1912.06764)
  — fuzzy controllers for wall following, steering and the choice between parallel and
  perpendicular parking on a scale-model car park.
- [Water Level Control in a Tank — MathWorks](https://de.mathworks.com/help/fuzzy/water-level-control-in-a-tank.html)
  — introductory Mamdani controller (level error and rate → valve), a good first example of
  membership functions, rules and defuzzification.
