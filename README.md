# Fuzzy Parking — self-parking car & truck with fuzzy logic

A small Rust / [egui](https://github.com/emilk/egui) application in which a **car** or a **truck with semi-trailer** parks itself from a random start position, either **backward into a garage** or **parallel into a slot** along the road. Steering is computed by
**fuzzy logic controllers** (Mamdani inference, Center-of-Area defuzzification); there is no
geometric path planner.

The application runs natively on the desktop and in the browser (WebAssembly, built with
[trunk](https://trunkrs.dev/)).

![](assets/car2.gif)

---

## Contents

- [Features](#features)
- [Quick start](#quick-start)
- [Using the application](#using-the-application)
- [How it works (short version)](#how-it-works-short-version)
- [Results](#results)
- [Project structure](#project-structure)
- [Development](#development)
- [Background and references](#background-and-references)

---

## Features

- **Two vehicles:** a car and a truck (with semi-trailer, kinematic model with hitch angle). Default: **Truck**.
- **Two parking methods:** **Backward** into a garage (default) and **Parallel** into a slot
  along the kerb, with adjustable slot width.
- **Fuzzy control throughout:** two reference controllers with 35 rules each (forward and
  backward driving), plus two parallel-parking controllers per vehicle, all with the same
  inference: AND = min, implication = min, aggregation = max, Center of Area.
- **Truck reversing** is done by steering the *trailer* with the fuzzy controller and holding
  the resulting hitch angle with a small inner loop, so the trailer does not jack-knife.
- **Smooth manoeuvres:** hysteresis in the direction logic avoids short forward/back/forward
  "shuffling" (about 2 direction changes per parallel-parking run).
- **Animated GUI:** vehicle, steered wheels, driven path, vehicle-angle dial (tractor and
  trailer), steering wheel, speed slider.
- **Desktop and web** from one code base; the simulation library has no GUI, thread or clock
  dependency.
- **Tested:** 73 unit tests, including the reference examples of the original controllers, plus
  survey programs that park from thousands of random start poses.

## Quick start

Requirements: a recent stable [Rust toolchain](https://rustup.rs/).

```bash
git clone <this repository>
cd fuzzy-logic
cargo run --release
```

### Web version

```bash
rustup target add wasm32-unknown-unknown   # once
cargo install trunk                        # once
trunk serve                                # development server, http://127.0.0.1:8080
trunk build --release                      # static files in dist/
```

On Windows, `build.cmd` builds both the desktop and the web release.

## Using the application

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

| Control | Effect |
|---|---|
| **Auto Type** | Car or Truck. Each vehicle keeps its own start position. |
| **Park Type** | Backward (garage) or Parallel (parking slot). |
| **slot width** | Width of the parking slot (Parallel only). Car 2.2–4.0, truck 6.0–10.0. |
| **START** | Starts the manoeuvre from the current start position. |
| **RANDOMIZE** | Stops a run and picks a new random start position and angle. |
| **speed** | Animation speed; 1.0 = one simulation step per 120 ms as in the reference. |

Changing Auto Type, Park Type or slot width stops the run and puts the vehicle back at its start
position, so both parking methods can be compared from the same pose. The status line shows
*Ready*, *Driving forward*, *Driving backward* or *Arrived*.

## How it works (short version)

The full description, with all membership functions, rule tables, a worked example and the
vehicle models, is in **[ALGORITHM.md](ALGORITHM.md)**.

```mermaid
flowchart LR
    S[Vehicle state<br/>x, y, beta] --> D{Direction logic<br/>forward / backward}
    D -->|forward| F[Forward FIS<br/>35 rules]
    D -->|backward| B[Backward FIS<br/>35 rules]
    F --> M[Vehicle model<br/>one step]
    B --> M
    M --> S
```

1. **Fuzzy controllers.** Inputs are the vehicle's position across the garage
   (`vehicle_position`, 0–10, garage at 5) and its orientation (`vehicle_orientation`,
   −90…270°, 90 = pointing up). The output is the steering angle (−30…30°). Each input is
   described by overlapping triangular/trapezoidal terms (*left*, *left-center*, *center* …),
   35 if-then rules map every combination to a steering term, and the result is defuzzified with
   the Center of Area method.
2. **Direction logic.** A small rule set decides between reversing (normal case) and pulling
   forward to line up again when the vehicle is close to the garage but not aligned.
3. **Vehicle model.** A kinematic bicycle model moves the car by 0.26 units per step; the truck
   uses a tractor/trailer model with hitch angle.
4. **Truck.** Forward, the controller steers the tractor. Backward, the controller steers the
   trailer "as if it were the car"; its output becomes a target hitch angle, and an inner loop
   computes the tractor steering that holds it.
5. **Parallel parking** reuses the same machinery: the reference controllers follow a line along
   the road (the garage task turned by 90°), and two extra fuzzy controllers reverse the
   vehicle into the slot and straighten it.

## Results

From the survey programs in `examples/` (random start poses, no manual tuning per run):

| Scenario | Runs | Parked | Contact with kerb / walls | Mean steps |
|---|---|---|---|---|
| Car, garage | 20 000 | 100 % | — | 53 |
| Truck, garage | 20 000 | 100 % | none (smallest clearance 0.19) | 114 |
| Car, parallel (width 2.2–4.0) | 28 500 | 100 % | none | 46–50 |
| Truck, parallel (width 6.0–10.0) | 13 500 | 100 % | none | 86–88 |

Parallel parking needs about **2 direction changes per run** for both vehicles. Contact is
checked at every step and half-way through each step.

## Project structure

```
Cargo.toml          eframe 0.31; wasm-only: wasm-bindgen-futures, js-sys, web-sys
index.html          trunk entry point
build.cmd           desktop + web release build (Windows)
src/
  lib.rs            library: fuzzy, car, truck (no GUI dependency)
  fuzzy.rs          fuzzy engine: membership functions, rules, inference, CoA
  car/
    controllers.rs  garage forward/backward FIS + car parallel-parking FIS
    sim.rs          car model, direction logic, parallel-parking manoeuvre, control loop
  truck/
    controllers.rs  garage forward/backward FIS + truck parallel-parking FIS
    sim.rs          truck model, hitch-angle loop, direction logic, manoeuvre, control loop
  main.rs           native and wasm entry points
  app.rs            eframe app: selection, buttons, animation loop
  render/           scene drawing (shared), car and truck drawing, dials
examples/           headless runs and surveys for car and truck
fuzzyauto/          original single project: car (specification, images, reference code)
fuzzytruck/         original single project: truck
AGENTS.md           specification of the combined project
CLAUDE.md           detailed working specification (requirements, data, decisions)
ALGORITHM.md        how the fuzzy controllers are configured and work
```

## Development

```bash
cargo test                                               # all unit tests
cargo run --release --example car_headless -- 7 3 200    # car trajectory from x, y, beta
cargo run --release --example truck_headless -- 18 8 200 # truck trajectory from x, y, beta
cargo run --release --example car_survey                 # car, garage, 20 000 random starts
cargo run --release --example truck_survey               # truck, garage, 20 000 random starts
cargo run --release --example car_slot_survey            # car, parallel, per slot width
cargo run --release --example truck_slot_survey          # truck, parallel, per slot width
```

Design rules: controller data lives in one place as plain data, so it can be compared with the
specification images; the simulation is deterministic (own small random generator, no clock,
no threads), so it behaves identically on desktop and web and can be tested headless.

## Background and references

- **[Fuzzy logic — Wikipedia](https://en.wikipedia.org/wiki/Fuzzy_logic)**
- **[Autonomous Parking Using Fuzzy Inference System — MathWorks](https://www.mathworks.com/help/fuzzy/autonomous-parking-using-fuzzy-inference-system.html)**
  — a related MATLAB example. It parks a car head-on into a spot, using a tree of Sugeno fuzzy
  systems trained with ANFIS: separate forward and backward steering/speed systems, merged by
  combiner systems, with range-sensor inputs. Like this project, it splits the task into
  forward and backward motion.
- **[Fuzzy Logic based Systems for Autonomous Parking – Part I: An Integrated Multi-functional System (arXiv:1912.06764)](https://arxiv.org/pdf/1912.06764)**
  — Yu Wang and Xiaoxi Zhu describe a scale-model parking system with several fuzzy
  controllers: wall following, steering-angle control, and a fuzzy decision between parallel
  parking, perpendicular parking and further search based on the measured slot size.
- **[Water Level Control in a Tank — MathWorks](https://de.mathworks.com/help/fuzzy/water-level-control-in-a-tank.html)**
  — the classic introductory fuzzy control example: two inputs (level error and its rate of
  change), a handful of if-then rules and a valve output. It's a good first read for the
  concepts (membership functions, rules, defuzzification) used in [ALGORITHM.md](ALGORITHM.md).

The garage controllers (variables, membership functions and the 2 × 35 rules) and the direction
logic follow a LabVIEW reference demo ("Controlling a car with fuzzy logic").
