//! Vehicle model, drive-direction logic and the control loop.
//!
//! The vehicle is a tractor with a semi-trailer ("Sattelzug"). The fuzzy
//! controllers and the direction logic are those of the reference car demo (see
//! "Control logic" in CLAUDE.md); what changed is the vehicle model and the way
//! the controllers are connected to it (see "Truck" in CLAUDE.md).
//!
//! Angles are in degrees. Orientation `beta`: 0 = nose left, 90 = up, 180 = right.

use super::controllers;
use crate::fuzzy::FuzzySystem;

// ---------------------------------------------------------------------------
// Reference car model (kept unchanged for comparison; not used by `Simulation`).
// ---------------------------------------------------------------------------

/// Reference car: distance from the vehicle centre to the front axle.
pub const AXLE_DISTANCE: f64 = 0.3;
/// Reference car: distance driven per simulation step (straight line).
pub const DRIVE_DISTANCE: f64 = 0.26;
/// Reference car: heading change per step is `ETA_GAIN * tan(phi)` degrees.
pub const ETA_GAIN: f64 = 50.0;
/// Duration of one simulation step in the reference, in seconds.
pub const STEP_SECONDS: f64 = 0.120;

// ---------------------------------------------------------------------------
// Truck geometry (world units; the reference car was 1.2 x 0.6).
// ---------------------------------------------------------------------------

/// Tractor body.
pub const TRACTOR_LENGTH: f64 = 1.2;
pub const TRACTOR_WIDTH: f64 = 0.6;
/// Front axle ahead of and rear axle behind the tractor centre.
pub const TRACTOR_AXLE: f64 = 0.3;
/// Tractor wheelbase (front axle to rear axle).
pub const TRACTOR_WHEELBASE: f64 = 2.0 * TRACTOR_AXLE;
/// Fifth wheel (hitch) behind the tractor's rear axle.
pub const HITCH_OFFSET: f64 = 0.15;
/// Trailer body.
pub const TRAILER_LENGTH: f64 = 2.4;
pub const TRAILER_WIDTH: f64 = 0.66;
/// Kingpin (hitch) behind the trailer's front end.
pub const KINGPIN_SETBACK: f64 = 0.3;
/// Kingpin to the centre of the trailer's axle group.
pub const TRAILER_WHEELBASE: f64 = 1.65;
/// Tractor front to trailer rear when straight.
pub const TRUCK_LENGTH: f64 =
    0.5 * TRACTOR_LENGTH + TRACTOR_AXLE + HITCH_OFFSET + TRAILER_LENGTH - KINGPIN_SETBACK;
/// Steering range of the tractor's front wheels, degrees.
pub const MAX_STEERING: f64 = 30.0;

/// Distance driven by the tractor's rear axle per simulation step.
pub const TRUCK_STEP: f64 = 0.4;
/// Integration sub-steps per simulation step.
const SUBSTEPS: usize = 16;

// ---------------------------------------------------------------------------
// Scene. The reference scene (x 0..10, y -1..5) scaled by `WORLD_SCALE`, because
// the truck needs far more room to manoeuvre than the car.
// ---------------------------------------------------------------------------

/// World units per unit of the controllers' `vehicle_position` (0..10).
pub const WORLD_SCALE: f64 = 2.5;
/// Centre line of the garage and of the parking slot.
pub const CENTER_X: f64 = 5.0 * WORLD_SCALE;
/// World extents of the scene.
pub const WORLD_X: (f64, f64) = (0.0, 10.0 * WORLD_SCALE);
pub const WORLD_Y: (f64, f64) = (-WORLD_SCALE, 5.0 * WORLD_SCALE);
/// Garage: x extent of the opening and y of its back wall. Deep enough for the
/// whole truck plus one step of overrun.
pub const GARAGE_X: (f64, f64) = (CENTER_X - 0.55, CENTER_X + 0.55);
pub const GARAGE_BACK_Y: f64 = -(TRUCK_LENGTH + TRUCK_STEP + 0.25);

/// Parking slot (parallel parking): a recess in the road edge `y = 0`, centred on
/// `SLOT_CENTER_X`, `SLOT_DEPTH` deep. Its width along the road is adjustable.
pub const SLOT_CENTER_X: f64 = CENTER_X;
pub const SLOT_DEPTH: f64 = 1.0;
pub const SLOT_WIDTH_RANGE: (f64, f64) = (6.0, 10.0);
pub const SLOT_WIDTH_DEFAULT: f64 = 8.0;
/// Steering angles smaller than this are treated as driving straight.
const STRAIGHT_EPS: f64 = 1e-6;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Direction {
    Forward,
    Backward,
}

impl Direction {
    /// Sign used by the vehicle model: forward = -1, backward = +1.
    fn sign(self) -> f64 {
        match self {
            Direction::Forward => -1.0,
            Direction::Backward => 1.0,
        }
    }
}

/// Where the truck has to park.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum Scenario {
    /// Reverse into the garage at the bottom of the scene (the reference demo).
    Garage,
    /// Reverse into a slot along the road edge and stop parallel to it.
    ParkingSlot { width: f64 },
}

/// Stage of the parallel-parking manoeuvre.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Phase {
    /// Get onto the road, well clear of the kerb, nose to the right.
    Approach,
    /// Move over to the lane next to the kerb and stop just ahead of the slot.
    Lane,
    /// Reverse into the slot and straighten up.
    Park,
}

/// A position and an orientation in degrees.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Pose {
    pub x: f64,
    pub y: f64,
    pub beta: f64,
}

impl Pose {
    pub const fn new(x: f64, y: f64, beta: f64) -> Self {
        Self { x, y, beta }
    }

    /// Random pose in the reference start area (x in 1..9, y in 1.5..4, any
    /// orientation), in controller units. `uniform` must return values in 0..1.
    pub fn random(mut uniform: impl FnMut() -> f64) -> Self {
        Self {
            x: 1.0 + 8.0 * uniform(),
            y: 1.5 + 2.5 * uniform(),
            beta: wrap_beta(-90.0 + 360.0 * uniform()),
        }
    }

    /// Unit vector in which the nose points.
    pub fn heading(&self) -> (f64, f64) {
        heading(self.beta)
    }

    /// Point `forward` ahead of and `left` to the left of this pose.
    pub fn at(&self, forward: f64, left: f64) -> (f64, f64) {
        let (fx, fy) = self.heading();
        (
            self.x + forward * fx - left * fy,
            self.y + forward * fy + left * fx,
        )
    }
}

/// Unit vector of orientation `beta`.
pub fn heading(beta: f64) -> (f64, f64) {
    let b = beta.to_radians();
    (-b.cos(), b.sin())
}

/// Wrap an orientation into the controller's range (-90, 270).
pub fn wrap_beta(beta: f64) -> f64 {
    let mut b = beta;
    while b <= -90.0 {
        b += 360.0;
    }
    while b >= 270.0 {
        b -= 360.0;
    }
    b
}

/// Wrap an angle difference into (-180, 180].
pub fn wrap_180(angle: f64) -> f64 {
    let mut a = angle % 360.0;
    if a > 180.0 {
        a -= 360.0;
    } else if a <= -180.0 {
        a += 360.0;
    }
    a
}

/// World x -> the controllers' `vehicle_position` (garage centre = 5).
pub fn to_controller_x(x: f64) -> f64 {
    5.0 + (x - CENTER_X) / WORLD_SCALE
}

/// Decide the drive direction for the next step (F-04), garage scenario.
/// The pose is in controller units (the reference scene, x 0..10, y -1..5).
pub fn control_direction(pose: Pose, current: Direction) -> Direction {
    match current {
        Direction::Forward => {
            if pose.y < 4.0 {
                Direction::Forward
            } else {
                Direction::Backward
            }
        }
        Direction::Backward => {
            let aligned = (4.85..=5.17).contains(&pose.x) && (88.0..=92.0).contains(&pose.beta);
            let nose_down =
                (-90.0..=0.0).contains(&pose.beta) || (180.0..=270.0).contains(&pose.beta);
            if pose.y > 1.0 || aligned || nose_down {
                Direction::Backward
            } else {
                Direction::Forward
            }
        }
    }
}

/// Reference car: advance by one step with steering angle `phi` (degrees).
pub fn simulate_car(pose: Pose, phi: f64, direction: Direction) -> Pose {
    let dir = direction.sign();
    let bi = pose.beta.to_radians();
    if phi.abs() < STRAIGHT_EPS {
        return Pose {
            x: pose.x + dir * DRIVE_DISTANCE * bi.cos(),
            y: pose.y - dir * DRIVE_DISTANCE * bi.sin(),
            beta: pose.beta,
        };
    }
    let t = phi.to_radians().tan();
    let r = AXLE_DISTANCE / t; // a * cot(phi)
    let eta = dir * ETA_GAIN * t;
    let beta = wrap_beta(pose.beta - eta);
    let bo = beta.to_radians();
    Pose {
        x: pose.x + r * (bi.sin() - bo.sin()),
        y: pose.y + r * (bi.cos() - bo.cos()),
        beta,
    }
}

// ---------------------------------------------------------------------------
// Truck
// ---------------------------------------------------------------------------

/// Tractor pose (centre of the tractor body) and trailer orientation.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Truck {
    pub tractor: Pose,
    pub trailer_beta: f64,
}

impl Truck {
    /// Tractor at `tractor`, trailer straight behind it.
    pub const fn straight(tractor: Pose) -> Self {
        Self {
            tractor,
            trailer_beta: tractor.beta,
        }
    }

    /// Random start (F-03, F-06): the reference start area scaled to the truck's
    /// scene, any orientation, trailer straight. `uniform` returns values in 0..1.
    pub fn random(uniform: impl FnMut() -> f64) -> Self {
        let p = Pose::random(uniform);
        Self::straight(Pose::new(
            CENTER_X + (p.x - 5.0) * WORLD_SCALE,
            p.y * WORLD_SCALE,
            p.beta,
        ))
    }

    /// Hitch angle: tractor orientation minus trailer orientation, -180..180.
    pub fn hitch_angle(&self) -> f64 {
        wrap_180(self.tractor.beta - self.trailer_beta)
    }

    /// Fifth wheel / kingpin.
    pub fn hitch(&self) -> (f64, f64) {
        self.tractor.at(-(TRACTOR_AXLE + HITCH_OFFSET), 0.0)
    }

    /// Centre of the trailer's axle group, with the trailer orientation. This is
    /// the point the controllers steer when reversing.
    pub fn trailer_axle(&self) -> Pose {
        let (hx, hy) = self.hitch();
        Pose::new(hx, hy, self.trailer_beta).with_offset(-TRAILER_WHEELBASE)
    }

    /// Centre of the trailer body, with the trailer orientation.
    pub fn trailer_centre(&self) -> Pose {
        let (hx, hy) = self.hitch();
        Pose::new(hx, hy, self.trailer_beta).with_offset(-(0.5 * TRAILER_LENGTH - KINGPIN_SETBACK))
    }

    /// Middle of the tractor's front bumper.
    pub fn front(&self) -> (f64, f64) {
        self.tractor.at(0.5 * TRACTOR_LENGTH, 0.0)
    }

    /// Middle of the trailer's rear end.
    pub fn rear(&self) -> (f64, f64) {
        self.trailer_centre().at(-0.5 * TRAILER_LENGTH, 0.0)
    }

    /// Points on the outline of both bodies (corners and edge midpoints).
    pub fn outline(&self) -> Vec<(f64, f64)> {
        let mut points = body_outline(self.tractor, TRACTOR_LENGTH, TRACTOR_WIDTH).to_vec();
        points.extend(body_outline(
            self.trailer_centre(),
            TRAILER_LENGTH,
            TRAILER_WIDTH,
        ));
        points
    }
}

impl Pose {
    /// The same orientation, moved `d` along it.
    fn with_offset(self, d: f64) -> Pose {
        let (x, y) = self.at(d, 0.0);
        Pose::new(x, y, self.beta)
    }
}

/// Advance the truck by `fraction` of a step (0..1) with steering angle `phi`.
///
/// Kinematic single-track model, integrated in sub-steps: the tractor's rear
/// axle moves along its heading and the tractor turns with `tan(phi) / L0`; the
/// trailer, pulled at the hitch `M` behind that axle, turns with
/// `(sin g - M / L0 * tan(phi) * cos g) / L1` (`g` = hitch angle), per unit of
/// distance driven forward. Positive `phi` turns right when driving forward,
/// as in the reference.
pub fn simulate_truck_part(truck: Truck, phi: f64, direction: Direction, fraction: f64) -> Truck {
    let distance = -direction.sign() * TRUCK_STEP * fraction.clamp(0.0, 1.0);
    let ds = distance / SUBSTEPS as f64;
    let t = phi.clamp(-MAX_STEERING, MAX_STEERING).to_radians().tan();
    let (l0, l1, m) = (TRACTOR_WHEELBASE, TRAILER_WHEELBASE, HITCH_OFFSET);

    let mut b0 = truck.tractor.beta;
    let mut b1 = truck.trailer_beta;
    let (mut rx, mut ry) = truck.tractor.at(-TRACTOR_AXLE, 0.0);
    for _ in 0..SUBSTEPS {
        let d0 = (t / l0 * ds).to_degrees();
        let mid = b0 + 0.5 * d0;
        let g = (mid - b1).to_radians();
        let d1 = ((g.sin() - m / l0 * t * g.cos()) / l1 * ds).to_degrees();
        let (hx, hy) = heading(mid);
        rx += ds * hx;
        ry += ds * hy;
        b0 += d0;
        b1 += d1;
    }
    let rear_axle = Pose::new(rx, ry, wrap_beta(b0));
    Truck {
        tractor: rear_axle.with_offset(TRACTOR_AXLE),
        trailer_beta: wrap_beta(b1),
    }
}

/// Advance the truck by one step.
pub fn simulate_truck(truck: Truck, phi: f64, direction: Direction) -> Truck {
    simulate_truck_part(truck, phi, direction, 1.0)
}

/// Gains of the hitch-angle loop used while reversing.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct HitchTuning {
    /// Hitch angle asked for per degree of the controller's (virtual) steering.
    pub gain: f64,
    /// The hitch angle asked for is limited to this (jack-knife guard), degrees.
    pub max_angle: f64,
    /// Extra steering per degree of hitch-angle error.
    pub k: f64,
}

impl Default for HitchTuning {
    fn default() -> Self {
        Self {
            gain: 2.0,
            max_angle: 45.0,
            k: 1.5,
        }
    }
}

impl HitchTuning {
    /// Used while reversing into the parking slot.
    pub const SLOT: Self = Self {
        gain: 3.24,
        max_angle: 52.0,
        k: 1.41,
    };

    /// Hitch angle wanted for a steering angle the fuzzy controller asked for as if
    /// the trailer were the car.
    pub fn target(&self, virtual_steering: f64) -> f64 {
        (self.gain * virtual_steering).clamp(-self.max_angle, self.max_angle)
    }

    /// Tractor steering that holds the hitch angle at `target` while reversing:
    /// the steady-state steering for that angle plus a correction.
    pub fn steering(&self, hitch_angle: f64, target: f64) -> f64 {
        let g = target.to_radians();
        let steady = (g.sin() * TRACTOR_WHEELBASE / (TRAILER_WHEELBASE + HITCH_OFFSET * g.cos()))
            .atan()
            .to_degrees();
        (steady + self.k * (hitch_angle - target)).clamp(-MAX_STEERING, MAX_STEERING)
    }
}

/// Thresholds of the parallel-parking direction logic (world units).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SlotTuning {
    /// The truck starts reversing into the slot when its trailer axle is this far
    /// to the right of the slot's right edge.
    pub stage_offset: f64,
    /// Forward driving along the lane ends here at the latest (tractor centre).
    pub x_max: f64,
    /// When already reversing along the lane, parking may start this far left of
    /// `stage_x`, with heading and hitch angle within `lane_tol_deg_back`.
    pub stage_back_tol: f64,
    pub lane_tol_deg_back: f64,
    /// While straightening up by reversing along the lane, the truck may go this
    /// far left of `stage_x` before it drives forward again.
    pub lane_back_room: f64,
    /// Straight in the slot, the truck keeps its direction while its middle is
    /// within this distance of the slot centre (hysteresis for the final centring).
    pub center_margin: f64,
    /// "On the lane": |y - lane_y|, |heading| and |hitch angle| below these.
    pub lane_tol_y: f64,
    pub lane_tol_deg: f64,
    /// "Parked": |y - park_y|, |heading| (both bodies) and |x - SLOT_CENTER_X|
    /// (middle of the truck) below these.
    pub park_tol_y: f64,
    pub park_tol_deg: f64,
    pub park_tol_x: f64,
    /// Clearance kept to the slot's end walls when shuffling inside it.
    pub wall_margin: f64,
    /// y of the line the truck first drives onto, well clear of the kerb.
    pub road_y: f64,
    /// The truck moves over to the lane once it is this close to the road line.
    pub road_tol_y: f64,
    pub road_tol_deg: f64,
    /// While approaching, the truck backs away from the kerb if the tractor's nose
    /// points down by at least `nose_down_deg` and it is lower than
    /// `road_y + back_off_y`.
    pub nose_down_deg: f64,
    pub back_off_y: f64,
    /// Once backing away, it continues up to `back_off_extra` higher.
    pub back_off_extra: f64,
    /// y of the lane next to the kerb from which the truck reverses into the slot.
    pub lane_y: f64,
    /// y of the truck's centre line when parked in the slot.
    pub park_y: f64,
}

impl Default for SlotTuning {
    fn default() -> Self {
        Self {
            stage_offset: 0.12,
            stage_back_tol: 0.5,
            lane_tol_deg_back: 12.0,
            lane_back_room: 1.5,
            center_margin: 0.5,
            x_max: WORLD_X.1,
            lane_tol_y: 0.1,
            lane_tol_deg: 4.0,
            park_tol_y: 0.12,
            park_tol_deg: 4.0,
            park_tol_x: 0.6,
            wall_margin: 0.34,
            road_y: 4.5,
            road_tol_y: 1.0,
            road_tol_deg: 20.0,
            nose_down_deg: 30.0,
            back_off_y: -2.0,
            back_off_extra: 2.0,
            lane_y: 0.99,
            park_y: -0.5,
        }
    }
}

/// Points on the outline of a rectangular body (corners and edge midpoints).
pub fn body_outline(centre: Pose, length: f64, width: f64) -> [(f64, f64); 8] {
    let (hl, hw) = (0.5 * length, 0.5 * width);
    [
        centre.at(hl, hw),
        centre.at(hl, 0.0),
        centre.at(hl, -hw),
        centre.at(0.0, -hw),
        centre.at(-hl, -hw),
        centre.at(-hl, 0.0),
        centre.at(-hl, hw),
        centre.at(0.0, hw),
    ]
}

/// True if the truck overlaps the kerb or a wall of the parking slot.
/// The garage scenario has no obstacles (as in the reference).
pub fn collides(truck: &Truck, scenario: Scenario) -> bool {
    let Scenario::ParkingSlot { width } = scenario else {
        return false;
    };
    let half = 0.5 * width;
    truck.outline().iter().any(|&(x, y)| {
        let on_road = y >= 0.0;
        let in_slot = (x - SLOT_CENTER_X).abs() <= half && y >= -SLOT_DEPTH;
        !(on_road || in_slot)
    })
}

/// The complete control loop: direction logic, fuzzy steering, vehicle model.
#[derive(Debug, Clone)]
pub struct Simulation {
    pub truck: Truck,
    pub direction: Direction,
    /// Steering angle applied in the most recent step, degrees.
    pub steering: f64,
    /// Number of steps taken since the last reset.
    pub steps: u32,
    /// Stage of the manoeuvre (parking slot scenario only).
    pub phase: Phase,
    pub tuning: SlotTuning,
    /// Hitch loop for the garage scenario and for following a line along the road.
    pub hitch: HitchTuning,
    /// Hitch loop while reversing into the parking slot (gentler).
    pub slot_hitch: HitchTuning,
    scenario: Scenario,
    forward: FuzzySystem,
    backward: FuzzySystem,
    slot_forward: FuzzySystem,
    slot_backward: FuzzySystem,
}

impl Simulation {
    /// Garage scenario, as in the reference.
    pub fn new(start: Truck) -> Self {
        Self::with_scenario(start, Scenario::Garage)
    }

    pub fn with_scenario(start: Truck, scenario: Scenario) -> Self {
        let mut sim = Self {
            truck: start,
            direction: Direction::Backward,
            steering: 0.0,
            steps: 0,
            phase: Phase::Approach,
            tuning: SlotTuning::default(),
            hitch: HitchTuning::default(),
            slot_hitch: HitchTuning::SLOT,
            scenario,
            forward: controllers::forward(),
            backward: controllers::backward(),
            slot_forward: controllers::slot_forward(),
            slot_backward: controllers::slot_backward(),
        };
        sim.reset(start);
        sim
    }

    pub fn scenario(&self) -> Scenario {
        self.scenario
    }

    /// Replace the membership functions of the parallel-parking controllers.
    pub fn set_slot_shape(&mut self, shape: controllers::SlotShape) {
        self.slot_forward = controllers::slot_forward_with(shape);
        self.slot_backward = controllers::slot_backward_with(shape);
    }

    /// Change the scenario. The caller should `reset` afterwards.
    pub fn set_scenario(&mut self, scenario: Scenario) {
        self.scenario = match scenario {
            Scenario::Garage => Scenario::Garage,
            Scenario::ParkingSlot { width } => Scenario::ParkingSlot {
                width: width.clamp(SLOT_WIDTH_RANGE.0, SLOT_WIDTH_RANGE.1),
            },
        };
    }

    /// Put the truck at a new start pose.
    /// A garage run starts in backward mode (as in the reference); a parking-slot
    /// run starts by driving forward onto the lane.
    pub fn reset(&mut self, start: Truck) {
        self.truck = start;
        self.direction = match self.scenario {
            Scenario::Garage => Direction::Backward,
            Scenario::ParkingSlot { .. } => Direction::Forward,
        };
        self.phase = Phase::Approach;
        self.steering = 0.0;
        self.steps = 0;
    }

    /// The truck is parked.
    pub fn arrived(&self) -> bool {
        match self.scenario {
            // The whole truck, tractor front included, is inside the garage.
            Scenario::Garage => self.truck.front().1 < 0.0,
            Scenario::ParkingSlot { .. } => {
                self.slot_aligned()
                    && (self.truck_middle_x() - SLOT_CENTER_X).abs() <= self.tuning.park_tol_x
            }
        }
    }

    /// The truck currently overlaps the kerb or a slot wall.
    pub fn collides(&self) -> bool {
        collides(&self.truck, self.scenario)
    }

    /// x of the middle between tractor front and trailer rear.
    fn truck_middle_x(&self) -> f64 {
        0.5 * (self.truck.front().0 + self.truck.rear().0)
    }

    /// Orientation relative to the parked orientation of the slot scenario (nose
    /// right).
    fn road_heading(beta: f64) -> f64 {
        wrap_180(beta - 180.0)
    }

    /// Trailer and tractor on the slot's centre line and parallel to the road.
    fn slot_aligned(&self) -> bool {
        let t = self.tuning;
        let axle = self.truck.trailer_axle();
        (axle.y - t.park_y).abs() <= t.park_tol_y
            && (self.truck.tractor.y - t.park_y).abs() <= t.park_tol_y
            && Self::road_heading(axle.beta).abs() <= t.park_tol_deg
            && Self::road_heading(self.truck.tractor.beta).abs() <= t.park_tol_deg
    }

    /// On the lane, parallel to the road and straight.
    fn lane_aligned(&self) -> bool {
        let t = self.tuning;
        let axle = self.truck.trailer_axle();
        (axle.y - t.lane_y).abs() <= t.lane_tol_y
            && Self::road_heading(axle.beta).abs() <= t.lane_tol_deg
            && self.truck.hitch_angle().abs() <= t.lane_tol_deg
    }

    /// Steering for reversing: the fuzzy controller steers the trailer as if it
    /// were the car; the hitch loop turns that into tractor steering.
    fn reverse_steering(&self, virtual_steering: f64) -> f64 {
        let hitch = if self.phase == Phase::Park && self.scenario != Scenario::Garage {
            &self.slot_hitch
        } else {
            &self.hitch
        };
        hitch.steering(self.truck.hitch_angle(), hitch.target(virtual_steering))
    }

    /// Steering angle the active controller asks for (F-02).
    pub fn steering_for(&self, direction: Direction) -> f64 {
        let tractor = self.truck.tractor;
        let axle = self.truck.trailer_axle();
        match (self.scenario, self.phase) {
            (Scenario::Garage, _) => match direction {
                // Forward the tractor leads and the trailer follows by itself.
                Direction::Forward => self
                    .forward
                    .evaluate(to_controller_x(tractor.x), tractor.beta),
                Direction::Backward => self
                    .reverse_steering(self.backward.evaluate(to_controller_x(axle.x), axle.beta)),
            },
            (Scenario::ParkingSlot { .. }, phase @ (Phase::Approach | Phase::Lane)) => {
                // Following a line along the road to the right is the garage task
                // turned by 90 degrees: the line takes the place of x = 5 and "nose
                // right" the place of "nose up". The reference controllers are
                // reused in that turned frame.
                let line_y = if phase == Phase::Approach {
                    self.tuning.road_y
                } else {
                    self.tuning.lane_y
                };
                let turned =
                    |p: Pose| (5.0 - (p.y - line_y) / WORLD_SCALE, wrap_beta(p.beta - 90.0));
                match direction {
                    Direction::Forward => {
                        let (x, b) = turned(tractor);
                        self.forward.evaluate(x, b)
                    }
                    Direction::Backward => {
                        let (x, b) = turned(axle);
                        self.reverse_steering(self.backward.evaluate(x, b))
                    }
                }
            }
            (Scenario::ParkingSlot { .. }, Phase::Park) => {
                let park_y = self.tuning.park_y;
                match direction {
                    Direction::Forward => self
                        .slot_forward
                        .evaluate(tractor.y - park_y, Self::road_heading(tractor.beta)),
                    Direction::Backward => self.reverse_steering(
                        self.slot_backward
                            .evaluate(axle.y - park_y, Self::road_heading(axle.beta)),
                    ),
                }
            }
        }
    }

    /// Direction logic of the garage scenario: the reference logic applied to the
    /// trailer axle, in controller units.
    fn garage_direction(&self) -> Direction {
        let axle = self.truck.trailer_axle();
        let pose = Pose::new(to_controller_x(axle.x), axle.y / WORLD_SCALE, axle.beta);
        control_direction(pose, self.direction)
    }

    /// Direction logic of the parking-slot scenario; may also advance the phase.
    fn slot_direction(&mut self, width: f64) -> Direction {
        let t = self.tuning;
        let axle = self.truck.trailer_axle();
        let tractor = self.truck.tractor;
        let half = 0.5 * width;
        let stage_x = SLOT_CENTER_X + half + t.stage_offset;

        if self.phase == Phase::Approach {
            let on_road = (axle.y - t.road_y).abs() <= t.road_tol_y
                && Self::road_heading(axle.beta).abs() <= t.road_tol_deg
                && Self::road_heading(tractor.beta).abs() <= t.road_tol_deg;
            if on_road {
                self.phase = Phase::Lane;
                return Direction::Forward;
            }
            // Nose towards the kerb and not much room: back away from it. Otherwise
            // drive forward; the forward controller turns the truck round if needed.
            let heading = Self::road_heading(tractor.beta);
            let nose_down = (t.nose_down_deg..=180.0 - t.nose_down_deg).contains(&heading);
            // Once backing away, keep at it until the tractor is `back_off_extra`
            // higher, so that the truck does not toggle between the directions.
            let back = match self.direction {
                Direction::Backward => tractor.y < t.road_y + t.back_off_y + t.back_off_extra,
                Direction::Forward => nose_down && tractor.y < t.road_y + t.back_off_y,
            };
            return if back {
                Direction::Backward
            } else {
                Direction::Forward
            };
        }

        if self.phase == Phase::Lane {
            let aligned = self.lane_aligned();
            let x = axle.x;
            // Reversing into the slot starts from the lane, within one step of `stage_x`.
            let at_stage = x >= stage_x - 0.02 && x < stage_x + TRUCK_STEP;
            // Already reversing along the lane: carry straight on into the slot if
            // the truck is nearly straight and only a little past `stage_x`, instead
            // of pulling forward one step first.
            let reversing_in = self.direction == Direction::Backward
                && x >= stage_x - t.stage_back_tol
                && x < stage_x + TRUCK_STEP
                && (axle.y - t.lane_y).abs() <= t.lane_tol_y
                && Self::road_heading(axle.beta).abs() <= t.lane_tol_deg_back
                && self.truck.hitch_angle().abs() <= t.lane_tol_deg_back;
            if (aligned && at_stage) || reversing_in {
                self.phase = Phase::Park;
                return Direction::Backward;
            }
            // Otherwise keep the current direction until the truck is straight on
            // the lane (or runs out of room), so that it does not shuffle back and
            // forth while straightening up.
            return match self.direction {
                Direction::Forward => {
                    if (aligned && x >= stage_x) || tractor.x >= t.x_max {
                        // Too far ahead: reverse along the lane.
                        Direction::Backward
                    } else {
                        Direction::Forward
                    }
                }
                Direction::Backward => {
                    if x < stage_x - 0.02 && (aligned || x < stage_x - t.lane_back_room) {
                        Direction::Forward
                    } else if Self::road_heading(axle.beta).abs() > 90.0 {
                        // Nose to the left: turn round driving forward.
                        Direction::Forward
                    } else {
                        Direction::Backward
                    }
                }
            };
        }

        // Phase::Park
        let reach = TRUCK_STEP + t.wall_margin;
        let rear_blocked = self.truck.rear().0 - reach < SLOT_CENTER_X - half;
        let front_blocked = self.truck.front().0 + reach > SLOT_CENTER_X + half;
        if self.slot_aligned() {
            // Straight in the slot: move to its centre. Within `center_margin` of
            // the centre keep the current direction (unless a wall is near), so the
            // truck settles while driving smoothly instead of toggling every step.
            let dx = self.truck_middle_x() - SLOT_CENTER_X;
            return if dx > t.center_margin {
                Direction::Backward
            } else if dx < -t.center_margin {
                Direction::Forward
            } else {
                match self.direction {
                    Direction::Backward if rear_blocked => Direction::Forward,
                    Direction::Forward if front_blocked => Direction::Backward,
                    d => d,
                }
            };
        }
        match self.direction {
            Direction::Backward if rear_blocked => Direction::Forward,
            Direction::Forward if front_blocked => Direction::Backward,
            d => d,
        }
    }

    /// Advance by one step. Does nothing once the truck has arrived.
    pub fn step(&mut self) {
        if self.arrived() {
            return;
        }
        self.direction = match self.scenario {
            Scenario::Garage => self.garage_direction(),
            Scenario::ParkingSlot { width } => self.slot_direction(width),
        };
        self.steering = self.steering_for(self.direction);
        self.truck = simulate_truck(self.truck, self.steering, self.direction);
        self.steps += 1;
    }
}

/// Small deterministic generator (SplitMix64) so that no external crate and no
/// platform entropy source is needed; seed it from the clock in the application.
#[derive(Debug, Clone)]
pub struct Rng(u64);

impl Rng {
    pub fn new(seed: u64) -> Self {
        Self(seed)
    }

    /// Uniform value in 0..1.
    pub fn uniform(&mut self) -> f64 {
        self.0 = self.0.wrapping_add(0x9E37_79B9_7F4A_7C15);
        let mut z = self.0;
        z = (z ^ (z >> 30)).wrapping_mul(0xBF58_476D_1CE4_E5B9);
        z = (z ^ (z >> 27)).wrapping_mul(0x94D0_49BB_1331_11EB);
        z ^= z >> 31;
        (z >> 11) as f64 / (1u64 << 53) as f64
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use Direction::{Backward, Forward};

    fn close(a: f64, b: f64) -> bool {
        (a - b).abs() < 1e-9
    }

    fn near(a: f64, b: f64, tol: f64) -> bool {
        (a - b).abs() < tol
    }

    // ----- Reference car model (unchanged) -----

    #[test]
    fn straight_forward_follows_the_nose() {
        // 90 deg = up, 0 deg = left, 180 deg = right.
        let p = simulate_car(Pose::new(5.0, 2.0, 90.0), 0.0, Forward);
        assert!(close(p.x, 5.0) && close(p.y, 2.0 + DRIVE_DISTANCE) && close(p.beta, 90.0));
        let p = simulate_car(Pose::new(5.0, 2.0, 0.0), 0.0, Forward);
        assert!(close(p.x, 5.0 - DRIVE_DISTANCE) && close(p.y, 2.0));
        let p = simulate_car(Pose::new(5.0, 2.0, 180.0), 0.0, Forward);
        assert!(close(p.x, 5.0 + DRIVE_DISTANCE) && close(p.y, 2.0));
    }

    #[test]
    fn straight_backward_is_the_opposite() {
        let p = simulate_car(Pose::new(5.0, 2.0, 90.0), 0.0, Backward);
        assert!(close(p.x, 5.0) && close(p.y, 2.0 - DRIVE_DISTANCE));
    }

    #[test]
    fn positive_steering_turns_right_when_driving_forward() {
        let p = simulate_car(Pose::new(5.0, 2.0, 90.0), 15.0, Forward);
        assert!(p.beta > 90.0, "beta grows towards 180 (right)");
        assert!(p.x > 5.0 && p.y > 2.0);
        let expected = 90.0 + ETA_GAIN * 15f64.to_radians().tan();
        assert!(close(p.beta, expected));
    }

    #[test]
    fn orientation_wraps_into_range() {
        assert!(close(wrap_beta(280.0), -80.0));
        assert!(close(wrap_beta(-100.0), 260.0));
        assert!(close(wrap_beta(270.0), -90.0));
        assert!(close(wrap_beta(90.0), 90.0));
        let t = simulate_truck(Truck::straight(Pose::new(5.0, 2.0, 265.0)), 30.0, Forward);
        assert!(t.tractor.beta > -90.0 && t.tractor.beta < 270.0);
    }

    #[test]
    fn direction_logic_backward_case() {
        // Far from the garage: keep reversing whatever the pose.
        assert_eq!(
            control_direction(Pose::new(2.0, 1.5, 30.0), Backward),
            Backward
        );
        // Close and lined up: reverse into the garage.
        assert_eq!(
            control_direction(Pose::new(5.0, 0.8, 90.0), Backward),
            Backward
        );
        assert_eq!(
            control_direction(Pose::new(4.85, 0.8, 88.0), Backward),
            Backward
        );
        // Close, nose pointing down: keep reversing.
        assert_eq!(
            control_direction(Pose::new(3.0, 0.8, -30.0), Backward),
            Backward
        );
        assert_eq!(
            control_direction(Pose::new(3.0, 0.8, 200.0), Backward),
            Backward
        );
        // Close but not lined up: pull out.
        assert_eq!(
            control_direction(Pose::new(4.5, 0.8, 90.0), Backward),
            Forward
        );
        assert_eq!(
            control_direction(Pose::new(5.0, 0.8, 80.0), Backward),
            Forward
        );
        assert_eq!(
            control_direction(Pose::new(5.0, 1.0, 95.0), Backward),
            Forward
        );
    }

    #[test]
    fn direction_logic_forward_case() {
        assert_eq!(
            control_direction(Pose::new(1.0, 3.9, 10.0), Forward),
            Forward
        );
        assert_eq!(
            control_direction(Pose::new(1.0, 4.0, 10.0), Forward),
            Backward
        );
    }

    // ----- Truck model -----

    #[test]
    fn truck_geometry() {
        let t = Truck::straight(Pose::new(10.0, 5.0, 90.0));
        let (hx, hy) = t.hitch();
        assert!(close(hx, 10.0) && close(hy, 5.0 - TRACTOR_AXLE - HITCH_OFFSET));
        let a = t.trailer_axle();
        assert!(close(a.x, 10.0) && close(a.y, hy - TRAILER_WHEELBASE) && close(a.beta, 90.0));
        assert!(close(t.front().1 - t.rear().1, TRUCK_LENGTH));
        assert!(close(t.hitch_angle(), 0.0));
        assert_eq!(t.outline().len(), 16);
    }

    #[test]
    fn straight_truck_drives_straight_both_ways() {
        let t = Truck::straight(Pose::new(10.0, 5.0, 90.0));
        let f = simulate_truck(t, 0.0, Forward);
        assert!(near(f.tractor.y, 5.0 + TRUCK_STEP, 1e-9) && close(f.tractor.x, 10.0));
        assert!(close(f.trailer_beta, 90.0));
        let b = simulate_truck(t, 0.0, Backward);
        assert!(near(b.tractor.y, 5.0 - TRUCK_STEP, 1e-9) && close(b.trailer_beta, 90.0));
        let t = Truck::straight(Pose::new(10.0, 5.0, 0.0));
        let f = simulate_truck(t, 0.0, Forward);
        assert!(near(f.tractor.x, 10.0 - TRUCK_STEP, 1e-9) && close(f.tractor.y, 5.0));
    }

    #[test]
    fn positive_steering_turns_the_tractor_right_when_driving_forward() {
        let t = simulate_truck(Truck::straight(Pose::new(10.0, 5.0, 90.0)), 15.0, Forward);
        assert!(t.tractor.beta > 90.0 && t.tractor.x > 10.0);
        // Rear axle on a circle: heading change = distance * tan(phi) / wheelbase.
        let expected =
            90.0 + (TRUCK_STEP * 15f64.to_radians().tan() / TRACTOR_WHEELBASE).to_degrees();
        assert!(near(t.tractor.beta, expected, 1e-9));
        // The trailer lags behind: the hitch angle opens to the right.
        assert!(t.hitch_angle() > 0.0 && t.trailer_beta > 90.0 - 1e-9);
    }

    #[test]
    fn trailer_follows_when_driving_forward() {
        // Pulling a bent truck forward in a straight line straightens it.
        let mut t = Truck {
            tractor: Pose::new(10.0, 5.0, 90.0),
            trailer_beta: 50.0,
        };
        for _ in 0..30 {
            t = simulate_truck(t, 0.0, Forward);
        }
        assert!(t.hitch_angle().abs() < 2.0, "hitch {}", t.hitch_angle());
    }

    #[test]
    fn reversing_straight_folds_the_truck() {
        // Reversing with the wheels straight is unstable: a small hitch angle
        // grows (jack-knife). This is why reversing needs the hitch loop.
        let mut t = Truck {
            tractor: Pose::new(10.0, 8.0, 92.0),
            trailer_beta: 90.0,
        };
        for _ in 0..10 {
            t = simulate_truck(t, 0.0, Backward);
        }
        assert!(t.hitch_angle() > 10.0, "hitch {}", t.hitch_angle());
    }

    #[test]
    fn hitch_loop_holds_the_requested_angle_while_reversing() {
        let hitch = HitchTuning::default();
        for target in [-30.0, -10.0, 0.0, 20.0, 40.0] {
            let mut t = Truck {
                tractor: Pose::new(10.0, 8.0, 95.0),
                trailer_beta: 90.0,
            };
            for _ in 0..30 {
                let phi = hitch.steering(t.hitch_angle(), target);
                t = simulate_truck(t, phi, Backward);
            }
            assert!(
                near(t.hitch_angle(), target, 1.0),
                "target {target}: {}",
                t.hitch_angle()
            );
        }
    }

    #[test]
    fn partial_steps_end_at_the_full_step() {
        let t = Truck {
            tractor: Pose::new(10.0, 5.0, 70.0),
            trailer_beta: 85.0,
        };
        let full = simulate_truck(t, 12.0, Backward);
        let part = simulate_truck_part(t, 12.0, Backward, 1.0);
        assert_eq!(full, part);
        assert_eq!(simulate_truck_part(t, 12.0, Backward, 0.0), t);
    }

    #[test]
    fn random_truck_is_inside_the_start_area() {
        let mut rng = Rng::new(7);
        for _ in 0..1000 {
            let t = Truck::random(|| rng.uniform());
            let p = t.tractor;
            assert!((WORLD_SCALE..=9.0 * WORLD_SCALE).contains(&p.x));
            assert!((1.5 * WORLD_SCALE..=4.0 * WORLD_SCALE).contains(&p.y));
            assert!(p.beta > -90.0 && p.beta < 270.0);
            assert!(close(t.hitch_angle(), 0.0));
            // The whole truck starts above the garage.
            assert!(t.outline().iter().all(|&(_, y)| y > 0.0));
        }
    }

    // ----- Garage -----

    #[test]
    fn a_run_starts_backward_and_stops_when_arrived() {
        let start = Truck::straight(Pose::new(CENTER_X, 0.5, 90.0));
        let mut sim = Simulation::new(start);
        assert_eq!(sim.direction, Backward);
        while !sim.arrived() {
            assert!(sim.steps < 5);
            sim.step();
        }
        let (truck, steps) = (sim.truck, sim.steps);
        sim.step();
        assert_eq!(sim.truck, truck);
        assert_eq!(sim.steps, steps);
    }

    /// Run until arrival; None if the step limit is hit. Checks on the way that
    /// nothing below the road edge is outside the garage walls.
    fn park(start: Truck, max_steps: u32) -> Option<Simulation> {
        let mut sim = Simulation::new(start);
        while !sim.arrived() {
            if sim.steps >= max_steps {
                return None;
            }
            sim.step();
            let inside =
                sim.truck.outline().iter().all(|&(x, y)| {
                    y >= 0.0 || (x > GARAGE_X.0 && x < GARAGE_X.1 && y > GARAGE_BACK_Y)
                });
            assert!(
                inside,
                "touches the garage at {:?} from {start:?}",
                sim.truck
            );
        }
        Some(sim)
    }

    #[test]
    fn parks_from_the_reference_start_pose() {
        // Start pose shown in car.gif: (2.5, 3.5), angle 0, scaled to the truck.
        let start = Truck::straight(Pose::new(
            CENTER_X - 2.5 * WORLD_SCALE,
            3.5 * WORLD_SCALE,
            0.0,
        ));
        let sim = park(start, 2000).expect("did not arrive");
        assert!(near(sim.truck.trailer_axle().x, CENTER_X, 0.2));
    }

    #[test]
    fn parks_from_random_start_poses() {
        // F-01: any start pose ends in the garage, centred and upright.
        let mut rng = Rng::new(2026);
        for _ in 0..300 {
            let start = Truck::random(|| rng.uniform());
            let sim = park(start, 2000).unwrap_or_else(|| panic!("no arrival from {start:?}"));
            let axle = sim.truck.trailer_axle();
            assert!(near(axle.x, CENTER_X, 0.1), "x = {} from {start:?}", axle.x);
            assert!(
                near(axle.beta, 90.0, 5.0),
                "trailer {} from {start:?}",
                axle.beta
            );
            assert!(near(sim.truck.tractor.beta, 90.0, 5.0));
        }
    }

    // ----- Parking slot (parallel parking) -----

    fn slot(width: f64) -> Scenario {
        Scenario::ParkingSlot { width }
    }

    #[test]
    fn scenario_change_keeps_garage_behaviour() {
        let start = Truck::random(|| 0.3);
        let mut a = Simulation::new(start);
        let mut b = Simulation::with_scenario(start, slot(8.0));
        b.set_scenario(Scenario::Garage);
        b.reset(start);
        for _ in 0..400 {
            a.step();
            b.step();
        }
        assert_eq!(a.truck, b.truck);
        assert!(a.arrived());
    }

    #[test]
    fn slot_width_is_clamped_to_the_supported_range() {
        let mut sim = Simulation::new(Truck::random(|| 0.5));
        sim.set_scenario(slot(0.5));
        assert_eq!(sim.scenario(), slot(SLOT_WIDTH_RANGE.0));
        sim.set_scenario(slot(99.0));
        assert_eq!(sim.scenario(), slot(SLOT_WIDTH_RANGE.1));
    }

    #[test]
    fn collision_check_knows_kerb_and_slot() {
        let s = slot(8.0);
        let truck = |x: f64, y: f64| Truck::straight(Pose::new(x, y, 180.0));
        // On the road, next to the kerb.
        assert!(!collides(&truck(5.0, 0.5), s));
        // Across the kerb outside the slot.
        assert!(collides(&truck(5.0, 0.2), s));
        // Parked in the slot.
        assert!(!collides(&truck(CENTER_X + 1.2, -0.5), s));
        // Against the slot's end wall.
        assert!(collides(&truck(CENTER_X + 3.8, -0.5), s));
        // Through the slot's back.
        assert!(collides(&truck(CENTER_X + 1.2, -0.8), s));
        // The garage scenario has no obstacles.
        assert!(!collides(&truck(5.0, -0.5), Scenario::Garage));
    }

    #[test]
    fn slot_run_starts_forward_in_the_approach_phase() {
        let sim = Simulation::with_scenario(Truck::random(|| 0.5), slot(8.0));
        assert_eq!(sim.direction, Forward);
        assert_eq!(sim.phase, Phase::Approach);
        assert!(!sim.arrived());
    }

    #[test]
    fn parallel_parks_from_random_start_poses_without_touching_the_kerb() {
        for width in [
            SLOT_WIDTH_RANGE.0,
            7.0,
            SLOT_WIDTH_DEFAULT,
            SLOT_WIDTH_RANGE.1,
        ] {
            let mut rng = Rng::new(2026);
            for _ in 0..60 {
                let start = Truck::random(|| rng.uniform());
                let mut sim = Simulation::with_scenario(start, slot(width));
                while !sim.arrived() {
                    assert!(sim.steps < 1000, "no arrival from {start:?}, width {width}");
                    let before = sim.truck;
                    sim.step();
                    let mid = simulate_truck_part(before, sim.steering, sim.direction, 0.5);
                    assert!(
                        !sim.collides() && !collides(&mid, sim.scenario()),
                        "collision from {start:?}, width {width}"
                    );
                }
                // Parked: both bodies on the slot's centre line, parallel, nose right.
                let t = sim.tuning;
                let axle = sim.truck.trailer_axle();
                assert!(near(axle.y, t.park_y, t.park_tol_y + 1e-9));
                assert!(near(sim.truck.tractor.y, t.park_y, t.park_tol_y + 1e-9));
                assert!(wrap_180(axle.beta - 180.0).abs() <= t.park_tol_deg);
                assert!(wrap_180(sim.truck.tractor.beta - 180.0).abs() <= t.park_tol_deg);
                let half = 0.5 * width;
                assert!(sim.truck.rear().0 > SLOT_CENTER_X - half);
                assert!(sim.truck.front().0 < SLOT_CENTER_X + half);
            }
        }
    }

    /// Parallel parking: no short forward/back/forward moves (a direction kept
    /// for at most 3 steps between two other moves).
    #[test]
    fn slot_parking_has_no_short_reversals() {
        let mut rng = Rng::new(11);
        for width in [SLOT_WIDTH_RANGE.0, SLOT_WIDTH_DEFAULT, SLOT_WIDTH_RANGE.1] {
            for _ in 0..150 {
                let start = Truck::random(|| rng.uniform());
                let mut sim = Simulation::with_scenario(start, Scenario::ParkingSlot { width });
                let mut runs: Vec<u32> = vec![];
                let mut last = None;
                while !sim.arrived() && sim.steps < 1500 {
                    sim.step();
                    if last == Some(sim.direction) {
                        *runs.last_mut().unwrap() += 1;
                    } else {
                        runs.push(1);
                        last = Some(sim.direction);
                    }
                }
                assert!(sim.arrived(), "{start:?} width {width}");
                let n = runs.len();
                for (k, &len) in runs.iter().enumerate() {
                    if k > 0 && k + 1 < n {
                        assert!(len > 3, "short move from {start:?} width {width}: {runs:?}");
                    }
                }
            }
        }
    }
}
