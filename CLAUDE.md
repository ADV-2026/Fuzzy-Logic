# CLAUDE.md

Self-parking **car or truck** demo: the selected vehicle parks **backward into a garage** or
**parallel into a slot along the road** from any initial pose, driven by fuzzy logic.
Single-crate Rust app using egui/eframe, built for desktop and for the web (WASM via trunk).

`AGENTS.md` (root) is the source specification. This file is the parsed, working version of it.
If the two disagree, `AGENTS.md` wins; fix this file. The combined crate was built from the two
single projects `fuzzyauto/` (car) and `fuzzytruck/` (truck); their `AGENTS.md`, `CLAUDE.md` and
`assets/` (specification images) stay there as the reference for the controller data.

## Status

- Combined from `fuzzyauto` and `fuzzytruck` without changing any controller, rule base,
  tuning value or vehicle model. The shared fuzzy engine (`fuzzy.rs`, identical in both) exists
  once; each vehicle has its own folder with its controllers and simulation.
- **Library tested:** 73 unit tests (`cargo test`): fuzzy engine, car (garage + slot) and truck
  (garage + slot, hitch loop). Headless runs and the truck garage survey give the same results
  as the single projects (20000 poses, all parked).
- **GUI:** one app with Auto Type (Car / Truck, default Truck) and Park Type (Backward /
  Parallel, default Backward). The scene rendering is shared and parameterised per vehicle.
  Type-checked against a stand-in of the egui API (no network for the real eframe crate here),
  not yet compiled against eframe itself.

## Requirements

### Functional

| ID   | Requirement |
|------|-------------|
| F-01 | The selected vehicle parks backward into the garage from any initial position. |
| F-02 | The vehicle is controlled by fuzzy logic controllers (no hand-written geometric path planner). |
| F-03 | Initial position and angle are chosen at random at application start. |
| F-04 | The software controls two things: drive direction (forward / backward) and steering angle. |
| F-05 | Movement starts only when the user presses **Start**. |
| F-06 | **Randomize** picks a new random initial position and angle. |
| F-07 | **Auto Type** selects the vehicle: **Car** or **Truck** (tractor with semi-trailer). Default: Truck. |
| F-08 | **Park Type** selects the method: **Backward** (into the garage) or **Parallel** (into a slot along the road edge, adjustable width). Default: Backward. |
| F-09 | Parallel parking is steered by its own fuzzy controllers, per vehicle (see "Parking slot scenario"). |
| F-10 | Car and truck have separate fuzzy controllers in `src/car/` and `src/truck/`. |

### Fuzzy controllers

| ID   | Requirement |
|------|-------------|
| C-01 | Two separate garage controllers: one for forward movement, one for backward movement. |
| C-02 | Each has inputs `vehicle_position` and `vehicle_orientation`, and output `steering_angle`. |
| C-03 | Each has exactly 35 rules. |
| C-04 | Defuzzification is Center of Area for all rules, in both controllers. |
| C-05 | Both controllers use the same variables and membership functions; only the rule bases differ (see Controller data). |
| C-06 | Each controller has a reference test example (input values -> expected steering angle) in an image. Use these as unit tests. |

The garage controllers are the same data for car and truck; the parking-slot controllers have
the same rule base but different breakpoints per vehicle.

### GUI

| ID   | Requirement |
|------|-------------|
| G-01 | Large scene panel on the left showing the vehicle, with the garage at the bottom edge, around the horizontal middle. |
| G-02 | Side panel on the right with, top to bottom: Auto Type, Park Type (with slot width), separator, Vehicle Angle indicator, Steering Wheel indicator, START button, RANDOMIZE button. |
| G-03 | The motion is animated (reference: `fuzzyauto/assets/car.gif`). |

```
+------------------------------------------------+-------------------------+
|                                                | Auto Type - Car/Truck   |
|                                                | Park Type - Back/Parall |
|                                                | ----------------------- |
|                                                | Vehicle Angle           |
|            +-------+                           | Steering Wheel          |
|            |  CAR  |                           |                         |
|            +-------+                           | =   START   =           |
|                                                | = RANDOMIZE =           |
|                     | GARAGE |                 |                         |
+------------------------------------------------+-------------------------+
```

### Platform

| ID   | Requirement |
|------|-------------|
| P-01 | Single crate, egui/eframe. |
| P-02 | Runs as a native desktop application. |
| P-03 | Compiles to the WASM target and is served/built with trunk. |

## Controller data

Source: `fuzzyauto/assets/image-2026111315*.png`. Forward = images 150645925 to 151208502, backward =
151348317 to 151710002.

### Variables (identical for both controllers)

Shapes are given as breakpoints `(a, b, c)` for a triangle (0, 1, 0) and `(a, b, c, d)` for a
trapezoid (0, 1, 1, 0). A repeated first or last value is a shoulder at the range edge.

`vehicle_position`, range 0 to 10 (scene x coordinate; garage centre is x = 5)

| Term | Breakpoints |
|------|-------------|
| left | (0, 0, 1, 4) |
| left-center | (3, 4, 5) |
| center | (4.5, 5, 5.5) |
| right-center | (5, 6, 7) |
| right | (6, 9, 10, 10) |

`vehicle_orientation`, range -90 to 270 degrees (90 = up)

| Term | Breakpoints |
|------|-------------|
| left-down | (-90, -90, -45, 20) |
| left | (-20, 20, 70) |
| left-up | (45, 70, 90) |
| up | (75, 90, 105) |
| right-up | (90, 110, 135) |
| right | (110, 160, 200) |
| right-down | (160, 225, 270, 270) |

`steering_angle` (output), range -30 to 30 degrees

| Term | Breakpoints |
|------|-------------|
| NegBig | (-30, -30, -15) |
| NegMed | (-30, -15, -5) |
| NegSmall | (-15, -5, 0) |
| Zero | (-5, 0, 5) |
| PosSmall | (0, 5, 15) |
| PosMed | (5, 15, 30) |
| PosBig | (15, 30, 30) |

Measurement accuracy is about 1 unit on orientation; the feet of `up` (75, 105) are the least
certain values.

### Inference

- AND = minimum; implication = minimum (clipping); aggregation = maximum; defuzzification =
  Center of Area. Clipping (not scaling) is confirmed by the forward test example.
- Rule numbering: rule `n = 7 * position_index + orientation_index + 1`, in the term order above.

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

### Reference test examples (unit tests)

| Controller | position | orientation | Fired rules (weight) | Expected steering_angle |
|---|---|---|---|---|
| Forward  | 0 | 0 | rule 1 (0.307692), rule 2 (0.5) | 24.1687 |
| Backward | 0 | 0 | rule 1 (0.307692), rule 2 (0.5) | 1.13597 |

### Scene (first frame of `car.gif`)

- World coordinates: x 0 to 10, y -1 to 5. Garage opening at the bottom, x about 4.4 to 5.6,
  y about -0.6 to 0, centred on x = 5.
- Example start pose: position (2.5, 3.5), angle 0.
- The reference GUI also shows an "Arrived" indicator, a numeric steering readout and a Stop button.

## Control logic (from the LabVIEW block diagrams)

Source: the main diagram "Controlling a car with fuzzy logic" and the direction sub-diagram, case
"Backward Driving". Direction is a boolean: `false` = backward, `true` = forward.

### Main loop, per step

1. State carried between steps: `x`, `y`, `beta` (orientation, degrees), `direction`.
2. `new_dir = control_direction(x, y, beta, direction)`.
3. Both fuzzy controllers get the inputs `[x, beta]`. `y` is not a fuzzy input.
4. `steering = if new_dir is forward { forward_controller } else { backward_controller }`.
5. While the controller is not activated: `steering = 0`, `direction = backward`, and the pose is
   held at the initial position and angle. So every run starts in backward mode.
6. `(x, y, beta) = simulate_car(x, y, beta, steering, new_dir)`.
7. Step period in the reference: 120 ms while active (10 ms while idle).
8. `Arrived` is derived from the pose only. Best reading of the diagram: arrived when `y < 0`
   (the car has entered the garage). The comparison symbols are small; treat as likely, not certain.

### Direction logic while driving backward

```
aligned   = 4.85 <= x <= 5.17  &&  88 <= beta <= 92
nose_down = -90 <= beta <= 0   ||  180 <= beta <= 270

new_dir = if y > 1.0        { backward }   // still far from the garage: keep reversing
          else if aligned   { backward }   // lined up: reverse into the garage
          else if nose_down { backward }
          else              { forward }    // close but not lined up: pull out and retry
```

### Direction logic while driving forward

```
new_dir = if y < 4.0 { forward } else { backward }
```

### Vehicle model ("Simulate car")

Constants: `a = 0.3` (distance from vehicle centre VC to front axle), `s = 0.26` (drive distance
per step), `dir = -1` when forward, `+1` when backward. Angles in degrees; `arc = 2*pi/360`.
`(x, y)` is the vehicle centre.

Straight (`phi == 0`):

```
x' = x + dir * s * cos(arc * beta)
y' = y - dir * s * sin(arc * beta)
beta' = beta
```

Curve (`phi != 0`):

```
r    = a * cot(arc * phi)             // turning radius
eta  = dir * 50 * tan(arc * phi)      // heading change per step, degrees
b    = beta - eta
beta' = b wrapped into (-90, 270)     // +360 if b <= -90, -360 if b >= 270
x' = x + r * (sin(arc * beta) - sin(arc * beta'))
y' = y + r * (cos(arc * beta) - cos(arc * beta'))
```

Notes:

- The arc length of a curve step is `a * 50 * arc = 0.2618`, which equals the straight step `s`.
- The straight-case formula in the screenshot reads `cos(Beta)` / `sin(Beta)` with Beta in
  degrees, although it also computes `aBeta` in radians. Radians are used here; that is what makes
  it the limit of the curve case.
- The wrap branch of the `Bo` expression is cut off in the screenshot; the wrap above is assumed.

### Conventions that follow from the model

- Nose direction is `(-cos beta, sin beta)`: 0 deg = left, 90 = up, 180 = right, 270 / -90 = down.
- Positive `steering_angle` while driving forward increases beta, i.e. turns the car to the right.
- One simulation step is 0.26 world units; at the reference period of 120 ms that is about
  2.2 units per second. (The truck uses 0.4 per step; see "Truck".)

## Car

The car uses the reference model and scene above directly (`car/sim.rs`): world x 0..10,
y -1..5, garage x 4.4..5.6, back wall drawn at y = -0.95. Random start: x 1..9, y 1.5..4, any
orientation. Arrived when `y < 0`. Car 1.2 x 0.6.

### Parking slot scenario (parallel parking)

Not part of the reference; designed for this demo. The garage scenario is untouched.

#### Geometry

- Road edge (kerb) is the line `y = 0`. The slot is a recess below it, centred on x = 5,
  0.9 deep, width adjustable from 2.2 to 4.0 (default 2.6). Car: 1.2 long, 0.6 wide.
- Parked pose: centre at (5, -0.34), parallel to the road, nose to the right (beta = 180).
- Below 2.2 the single reversing move is not reliable (about 78 % at width 2.0), so the slider
  stops there.

#### Controllers `slot_backward` and `slot_forward` (`car/controllers.rs`)

Inputs: `slot-offset` = y minus the parked y (positive = road side), range -2..2, and
`slot-heading` = beta - 180 wrapped to -180..180 (negative = nose towards the road).
Output: the existing `steering-angle` variable. Same inference as the garage controllers.

| slot-offset term | Breakpoints |
|---|---|
| far-below | (-2, -2, -0.46, -0.28) |
| below | (-0.46, -0.28, 0) |
| on-line | (-0.28, 0, 0.28) |
| above | (0, 0.28, 0.46) |
| far-above | (0.28, 0.46, 2, 2) |

| slot-heading term | Breakpoints |
|---|---|
| up-big | (-180, -180, -56, -42) |
| up-med | (-56, -42, -5) |
| up-small | (-42, -5, 0) |
| parallel | (-5, 0, 5) |
| down-small | (0, 5, 42) |
| down-med | (5, 42, 56) |
| down-big | (42, 56, 180, 180) |

Backward rule base (rows: offset, columns: heading). Each row aims at a heading that leads back
to the line and steers in proportion to the difference from it.

| offset \ heading | up-big | up-med | up-small | parallel | down-small | down-med | down-big |
|---|---|---|---|---|---|---|---|
| far-below | NegBig | NegBig | NegBig | NegBig | NegMed | Zero | PosSmall |
| below     | NegBig | NegBig | NegMed | NegSmall | Zero | PosSmall | PosMed |
| on-line   | NegBig | NegMed | NegSmall | Zero | PosSmall | PosMed | PosBig |
| above     | NegMed | NegSmall | Zero | PosSmall | PosMed | PosBig | PosBig |
| far-above | NegSmall | Zero | PosMed | PosBig | PosBig | PosBig | PosBig |

The forward rule base is the same table with the heading columns reversed. The breakpoints were
found by a random search over simulated runs, not by hand.

#### Manoeuvre (direction logic, `Simulation::slot_direction`)

1. **Approach:** drive onto the line y = 1.8, nose right. If the nose points towards the kerb
   (30..150 degrees down) and y < 1.2, back away first and keep backing until y > 2.2
   (hysteresis, `back_off_y` -0.6 / `back_off_extra` 1.0); otherwise drive forward.
2. **Lane:** once within 0.4 and 20 degrees of that line, move over to the lane y = 0.58 and
   stop within one step of `stage_x` = slot right edge + 0.07, driving forward or backward along
   the lane as needed (forward limit x = 10). A direction is kept until the car is straight on
   the lane. If the car is already reversing along the lane, it carries straight on into the
   slot once within 0.3 left of `stage_x` and 12 degrees of straight (`stage_back_tol`,
   `lane_tol_deg_back`) instead of pulling forward one step first.
3. **Park:** reverse into the slot with `slot_backward`. Near an end wall of the slot the car
   changes direction (`slot_forward` when driving forward). Once on the line and parallel, it
   moves to the slot centre, keeping its direction while within 0.5 of the centre
   (`center_margin`) unless a wall is near. Arrived when |y + 0.34| <= 0.1,
   |heading| <= 4 degrees and |x - 5| <= 0.3 (was 0.06 / 0.14; the tighter values forced
   a short forward/back correction at the end of most runs).

**Smoothness tuning (2026-12-02).** The three hysteresis rules above remove the short
forward/back/forward moves the car used to make: at the back-off threshold y = 2.4 (about 2 per
run), at the stage point and while centring. Survey (seed 7, 1500 runs per width 2.2..4.0):
moves of at most 3 steps between two other moves went from about 40000 to under 3000, all of
them in slots of width 2.2 and 2.4, where shuffling is needed. With the wider parked tolerances mean steps went from 55
to 48 and direction changes per run from 6.0 to 2.0, still all parked with no contact. Unit test `slot_parking_has_no_short_reversals` guards widths 2.6..4.0.

Steering in phases 1 and 2 reuses the reference garage controllers in a frame turned by 90
degrees: following a line to the right is the garage task with the line in place of x = 5.
All thresholds are in `SlotTuning`.

## Truck (tractor with semi-trailer)

### Geometry (`truck/sim.rs`, world units)

```
tractor   1.2 x 0.6, axles 0.3 ahead of / behind its centre (wheelbase L0 = 0.6)
hitch     fifth wheel M = 0.15 behind the tractor's rear axle
trailer   2.4 x 0.66, kingpin 0.3 behind its front end,
          axle group L1 = 1.65 behind the kingpin (0.45 from the rear end)
overall   3.15 long when straight; steering limit +-30 deg
```

State: `Truck { tractor: Pose (centre of the tractor), trailer_beta }`. Hitch angle
`gamma = tractor beta - trailer beta`. The point steered while reversing is the trailer axle.

### Vehicle model (`simulate_truck`)

Kinematic single-track model, 16 sub-steps per step. Per unit distance `ds` driven forward by
the tractor's rear axle (negative when reversing), with `t = tan(phi)`:

```
d beta0 = t / L0 * ds                                    (degrees after conversion)
d beta1 = (sin(gamma) - M / L0 * t * cos(gamma)) / L1 * ds
rear axle moves ds along the tractor heading
```

Positive `phi` turns right when driving forward, as in the car model. One step is 0.4 (rear axle
distance), 120 ms as in the reference. `simulate_truck_part` simulates a fraction of a step; the
GUI uses it to animate between steps.

### Connecting the controllers

- **Scene scale.** The truck turns far less sharply than the car, so the whole reference scene is
  scaled by `WORLD_SCALE = 2.5`: world x 0..25 (garage centre 12.5), y -2.5..12.5. The
  controllers get `vehicle_position = 5 + (x - 12.5) / 2.5`; orientations are not scaled.
- **Forward:** the forward controller steers the tractor (its centre and orientation), exactly as
  it steered the car. The trailer follows by itself.
- **Backward:** reversing a trailer is unstable (it jack-knifes), so the backward controller steers
  the *trailer* as if it were the car (trailer axle position and trailer orientation). Its output
  is a virtual steering angle that is turned into a hitch angle to hold,
  `gamma_target = clamp(2.0 * phi_virtual, +-45)`. A hitch-angle loop gives the tractor steering:
  the steady-state steering for that hitch angle,
  `atan(sin(gamma_target) * L0 / (L1 + M cos(gamma_target)))`, plus `1.5 * (gamma - gamma_target)`.
  Gains in `HitchTuning` (parking slot: `HitchTuning::SLOT`, 3.24 / 52 deg / 1.41).
- **Direction logic:** the reference logic (`control_direction`, unchanged) applied to the trailer
  axle in controller units (x as above, y / 2.5).

### Garage

1.1 wide (x 11.95..13.05), back wall at y = -3.8 (truck length plus one step plus 0.25).
Arrived when the middle of the tractor's front bumper is below y = 0, i.e. the whole truck is in.
The random start pose is the reference start area scaled (tractor centre x 2.5..22.5,
y 3.75..10), any orientation, trailer straight.

### Parking slot scenario (parallel parking)

Not part of the reference; designed for this demo. Values below are for the truck.

#### Geometry

- Road edge (kerb) is the line `y = 0`. The slot is a recess below it, centred on x = 12.5,
  1.0 deep, width adjustable from 6.0 to 10.0 (default 8.0). Truck: 3.15 long, 0.66 wide.
- Parked: trailer axle and tractor centre on y = -0.5, both parallel to the road, nose to the
  right (beta = 180), the middle of the truck near x = 12.5.
- The truck parks at every width from 6.0 to 10.0 in about 87 steps (mean; at most ~150); the
  car's slot range 2.2..4.0 scaled by 2.5 would have been 5.5..10.

#### Controllers `slot_backward` and `slot_forward` (`truck/controllers.rs`)

Inputs: `slot-offset` = y minus the parked y (positive = road side), range -2..2, and
`slot-heading` = beta - 180 wrapped to -180..180 (negative = nose towards the road). Reversing
uses the trailer axle and trailer orientation (output goes through the hitch loop); driving
forward uses the tractor.
Output: the existing `steering-angle` variable. Same inference as the garage controllers.

| slot-offset term | Breakpoints |
|---|---|
| far-below | (-2, -2, -0.64, -0.29) |
| below | (-0.64, -0.29, 0) |
| on-line | (-0.29, 0, 0.29) |
| above | (0, 0.29, 0.64) |
| far-above | (0.29, 0.64, 2, 2) |

| slot-heading term | Breakpoints |
|---|---|
| up-big | (-180, -180, -23.4, -20.8) |
| up-med | (-23.4, -20.8, -8) |
| up-small | (-20.8, -8, 0) |
| parallel | (-8, 0, 8) |
| down-small | (0, 8, 20.8) |
| down-med | (8, 20.8, 23.4) |
| down-big | (20.8, 23.4, 180, 180) |

Backward rule base (rows: offset, columns: heading). Each row aims at a heading that leads back
to the line and steers in proportion to the difference from it.

| offset \ heading | up-big | up-med | up-small | parallel | down-small | down-med | down-big |
|---|---|---|---|---|---|---|---|
| far-below | NegBig | NegBig | NegBig | NegBig | NegMed | Zero | PosSmall |
| below     | NegBig | NegBig | NegMed | NegSmall | Zero | PosSmall | PosMed |
| on-line   | NegBig | NegMed | NegSmall | Zero | PosSmall | PosMed | PosBig |
| above     | NegMed | NegSmall | Zero | PosSmall | PosMed | PosBig | PosBig |
| far-above | NegSmall | Zero | PosMed | PosBig | PosBig | PosBig | PosBig |

The forward rule base is the same table with the heading columns reversed. The breakpoints (and
the thresholds in `SlotTuning` and `HitchTuning::SLOT`) were found for the truck by a random
search over simulated runs, not by hand. The car values were near 0.28, far 0.46, small 5,
med 42, big 56.

**Smoothness tuning (2026-12-02).** The first truck version made about 33 direction changes per
run, mostly 1-step moves in the lane (a limit cycle: just not straight enough at the stage
point -> forward one step -> straight but past it -> back one step, up to ~190 times) and then
4-7-step shuffles in the slot (the first reverse entered at only ~10 degrees and ended ~0.5 too
high). Changes: the same three hysteresis rules as the car (see Manoeuvre), then a new random
search (objective: fewest direction changes, every run parked, no contact; validated on fresh
start poses) gave the breakpoints above, `HitchTuning::SLOT` = gain 3.24 / max 52 deg / k 1.41,
lane y 0.99, stage offset 0.12, wall margin 0.34, parked tolerances 0.12 (y) and 0.6 (x).
Result (600 runs per width 6..10, seed 7): direction changes 32.8 -> 2.4 per run, mean steps
215 -> 87, moves of at most 3 steps between two others 0 (was ~74000), all parked, no contact
(slot survey: 13500 runs, checked half-way through each step). Unit test
`slot_parking_has_no_short_reversals` guards it.

#### Manoeuvre (direction logic, `Simulation::slot_direction`)

1. **Approach:** drive onto the line y = 4.5, nose right. If the tractor's nose points towards
   the kerb (30..150 degrees down) and the tractor is below y = 2.5, back away first and keep
   backing until it is above y = 4.5 (hysteresis, `back_off_extra` 2.0); otherwise drive
   forward. Done when the trailer axle is within 1.0 of the line and trailer and tractor within
   20 degrees of it.
2. **Lane:** move over to the lane y = 0.99 (trailer axle) and stop with the truck straight and
   the trailer axle within one step of `stage_x` = slot right edge + 0.12, driving forward or
   backward along the lane as needed (forward limit: tractor at x = 25). A direction is kept
   until the truck is straight on the lane; reversing may go up to 1.5 left of `stage_x`
   (`lane_back_room`) to straighten before driving forward again. If already reversing along
   the lane, it carries straight on into the slot once within 0.5 left of `stage_x` with
   heading and hitch angle within 12 degrees (`stage_back_tol`, `lane_tol_deg_back`).
3. **Park:** reverse into the slot with `slot_backward`. Near an end wall of the slot (one step
   plus 0.34) the truck changes direction (`slot_forward` when driving forward). Once trailer
   and tractor are on the line and parallel, it moves to the slot centre, keeping its direction
   while its middle is within 0.5 of the centre (`center_margin`). Arrived when trailer axle and
   tractor centre are within 0.12 of y = -0.5, both within 4 degrees of parallel, and the
   middle of the truck within 0.6 of x = 12.5.

Steering in phases 1 and 2 reuses the reference garage controllers in a frame turned by 90
degrees: following a line to the right is the garage task with the line in place of x = 5.
All thresholds are in `SlotTuning`.

## Open items

### From the images

1. **Backward test example does not reproduce exactly.** With the data above, input (0, 0) gives
   1.1735; the screenshot shows 1.13597 (about 3 % off). The forward example matches (24.1667 vs
   24.1687). Rule weights match in both. The backward case is tested with a tolerance of 0.05,
   the forward case with 0.01.

### Decisions not given by the specification (defaults, change on request)

1. **Stop condition.** Car: `y < 0`. Truck: the whole truck is inside the garage.
2. **Random start pose.** Car: x 1..9, y 1.5..4. Truck: the same area scaled by 2.5, trailer
   straight. Any orientation.
3. **Boundaries.** No walls; fuzzy inputs are clamped to their ranges. The view is larger than
   the scene (car x -1..11, y -1.3..9; truck x -3..28, y -4.4..23).
4. **Buttons.** Start is disabled while running. Randomize stops a run and sets a new pose for
   the selected vehicle. After arrival, Randomize is needed before Start works again.
5. **Indicators.** Vehicle Angle and Steering Wheel are dials with a numeric value. For the
   truck the angle dial shows the tractor (red) and the trailer (grey) and the hitch angle.
6. **Animation.** Fixed simulation steps (120 ms at speed 1.0); the car pose is interpolated,
   the truck step is re-simulated up to the elapsed fraction. A speed slider scales time.
7. **Trail.** Car: vehicle centre. Truck: trailer axle.
8. **Switching.** Car and truck each keep their own start pose and slot width (the scenes have
   different scales). Changing Auto Type, Park Type or slot width stops the run and restarts the
   selected vehicle from its start pose with the chosen target, so both methods can be
   compared from one pose.

## Structure

Keep the fuzzy engine and the simulations free of any egui dependency so they can be unit-tested
and are identical on desktop and web.

```
Cargo.toml          # eframe 0.31; wasm-only: wasm-bindgen-futures, js-sys, web-sys
index.html          # trunk entry point
build.cmd           # desktop + web release build
src/
  lib.rs            # library: fuzzy, car, truck (no GUI dependency)
  fuzzy.rs          # shared: membership functions, rule base, inference, CoA defuzzification
  car/
    mod.rs
    controllers.rs  # garage forward/backward + car parking-slot controllers
    sim.rs          # car model, direction logic, slot manoeuvre, control loop, Rng
  truck/
    mod.rs
    controllers.rs  # garage forward/backward + truck parking-slot controllers
    sim.rs          # truck model, hitch loop, direction logic, slot manoeuvre, control loop, Rng
  main.rs           # native entry + wasm entry (cfg target_arch = "wasm32")
  app.rs            # eframe::App: Auto/Park type selection, buttons, animation loop
  render/
    mod.rs          # shared scene (grid, garage, slot, trail), angle dial, steering wheel
    car.rs          # car scene layout + car drawing
    truck.rs        # truck scene layout + tractor/trailer drawing
examples/
  car_headless.rs, car_survey.rs, car_slot_survey.rs
  truck_headless.rs, truck_survey.rs, truck_slot_survey.rs
fuzzyauto/, fuzzytruck/   # original single projects (reference: AGENTS.md, CLAUDE.md, assets/)
```

## Commands

```
cargo test                                          # fuzzy engine, car, truck
cargo run --release                                 # desktop GUI
cargo run --release --example car_headless -- 7 3 200     # car trajectory from x, y, beta
cargo run --release --example truck_headless -- 18 8 200  # truck trajectory from tractor x, y, beta
cargo run --release --example car_survey            # car garage: 20000 random start poses
cargo run --release --example truck_survey          # truck garage: 20000 random start poses
cargo run --release --example car_slot_survey       # car parking slot, per slot width
cargo run --release --example truck_slot_survey     # truck parking slot, per slot width
rustup target add wasm32-unknown-unknown            # once
trunk serve                                         # web, dev
trunk build --release                               # web, output in dist/
```

## Conventions

- Controller data (terms, breakpoints, rules) lives in one place as plain data, mirroring the images
  one-to-one, so it can be checked against them.
- The simulation step is driven by frame delta time; nothing in `fuzzy.rs`, `car/` or `truck/` may use
  threads, blocking sleeps, or `std::time::Instant` (not available on wasm32-unknown-unknown).
- Random numbers come from the small generator in `car/sim.rs` / `truck/sim.rs` (`Rng`), which needs no crate and no
  entropy source; the application only has to seed it (for example from the current time).
- Every requirement ID above should be traceable to code or a test.
