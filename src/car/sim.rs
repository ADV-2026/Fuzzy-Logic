//! Vehicle model, drive-direction logic and the control loop.
//!
//! Mirrors the reference block diagrams; see "Control logic" in CLAUDE.md.
//! Angles are in degrees. Orientation `beta`: 0 = nose left, 90 = up, 180 = right.

use super::controllers;
use crate::fuzzy::FuzzySystem;

/// Distance from the vehicle centre to the front axle.
pub const AXLE_DISTANCE: f64 = 0.3;
/// Distance driven per simulation step (straight line).
pub const DRIVE_DISTANCE: f64 = 0.26;
/// Heading change per step is `ETA_GAIN * tan(phi)` degrees.
pub const ETA_GAIN: f64 = 50.0;
/// Duration of one simulation step in the reference, in seconds.
pub const STEP_SECONDS: f64 = 0.120;

/// World extents of the scene.
pub const WORLD_X: (f64, f64) = (0.0, 10.0);
pub const WORLD_Y: (f64, f64) = (-1.0, 5.0);
/// Garage: x extent of the opening and y of its back wall. The back wall is drawn
/// deeper than in the reference (-0.6) so that the parked car fits inside.
pub const GARAGE_X: (f64, f64) = (4.4, 5.6);
pub const GARAGE_BACK_Y: f64 = -0.95;

/// Car body used for drawing and for the collision check, in world units.
pub const CAR_LENGTH: f64 = 1.2;
pub const CAR_WIDTH: f64 = 0.6;

/// Parking slot (parallel parking): a recess in the road edge `y = 0`, centred on
/// `SLOT_CENTER_X`, `SLOT_DEPTH` deep. Its width along the road is adjustable.
pub const SLOT_CENTER_X: f64 = 5.0;
pub const SLOT_DEPTH: f64 = 0.9;
pub const SLOT_WIDTH_RANGE: (f64, f64) = (2.2, 4.0);
pub const SLOT_WIDTH_DEFAULT: f64 = 2.6;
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

/// Where the car has to park.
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

/// Position of the vehicle centre and orientation in degrees.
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

    /// Random start pose (F-03, F-06): x in 1..9, y in 1.5..4, any orientation.
    /// `uniform` must return values in 0..1.
    pub fn random(mut uniform: impl FnMut() -> f64) -> Self {
        Self {
            x: 1.0 + 8.0 * uniform(),
            y: 1.5 + 2.5 * uniform(),
            beta: wrap_beta(-90.0 + 360.0 * uniform()),
        }
    }

    /// Unit vector in which the nose points.
    pub fn heading(&self) -> (f64, f64) {
        let b = self.beta.to_radians();
        (-b.cos(), b.sin())
    }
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

/// Decide the drive direction for the next step (F-04), garage scenario.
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

/// Advance the vehicle by one step with steering angle `phi` (degrees).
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

/// Thresholds of the parallel-parking direction logic.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SlotTuning {
    /// The car starts reversing into the slot when its centre is this far to the
    /// right of the slot's right edge.
    pub stage_offset: f64,
    /// Width of the start window for reversing into the slot, right of `stage_x`.
    pub stage_window: f64,
    /// While straightening up by reversing along the lane, the car may go this
    /// far left of `stage_x` before it drives forward again.
    pub lane_back_room: f64,
    /// When already reversing along the lane, parking may start this far left of
    /// `stage_x`, with the heading within `lane_tol_deg_back`.
    pub stage_back_tol: f64,
    pub lane_tol_deg_back: f64,
    /// Forward driving along the lane ends here at the latest.
    pub x_max: f64,
    /// "On the lane": |y - LANE_Y| and |heading| below these.
    pub lane_tol_y: f64,
    pub lane_tol_deg: f64,
    /// "Parked": |y - SLOT_PARK_Y|, |heading| and |x - SLOT_CENTER_X| below these.
    pub park_tol_y: f64,
    pub park_tol_deg: f64,
    pub park_tol_x: f64,
    /// Straight in the slot, the car keeps its direction while within this
    /// distance of the slot centre (hysteresis for the final centring).
    pub center_margin: f64,
    /// Clearance kept to the slot's end walls when shuffling inside it.
    pub wall_margin: f64,
    /// y of the line the car first drives onto, well clear of the kerb.
    pub road_y: f64,
    /// The car moves over to the lane once it is this close to the road line.
    pub road_tol_y: f64,
    pub road_tol_deg: f64,
    /// While approaching, the car backs away from the kerb if its nose points
    /// down by at least `nose_down_deg` and it is lower than `road_y + back_off_y`.
    pub nose_down_deg: f64,
    pub back_off_y: f64,
    /// Once backing away, the car continues up to `back_off_extra` higher.
    pub back_off_extra: f64,
    /// y of the lane next to the kerb from which the car reverses into the slot.
    pub lane_y: f64,
    /// y of the vehicle centre when parked in the slot.
    pub park_y: f64,
}

impl Default for SlotTuning {
    fn default() -> Self {
        Self {
            stage_offset: 0.07,
            stage_window: DRIVE_DISTANCE,
            lane_back_room: 0.0,
            stage_back_tol: 0.3,
            lane_tol_deg_back: 12.0,
            x_max: 10.0,
            lane_tol_y: 0.08,
            lane_tol_deg: 4.0,
            park_tol_y: 0.1,
            park_tol_deg: 4.0,
            park_tol_x: 0.3,
            wall_margin: 0.05,
            center_margin: 0.5,
            road_y: 1.8,
            road_tol_y: 0.4,
            road_tol_deg: 20.0,
            nose_down_deg: 30.0,
            back_off_y: -0.6,
            back_off_extra: 1.0,
            lane_y: 0.58,
            park_y: -0.34,
        }
    }
}

/// Points on the outline of the car body (corners and edge midpoints).
pub fn body_outline(pose: Pose) -> [(f64, f64); 8] {
    let (fx, fy) = pose.heading();
    let (lx, ly) = (-fy, fx);
    let (hl, hw) = (0.5 * CAR_LENGTH, 0.5 * CAR_WIDTH);
    let at = |f: f64, l: f64| (pose.x + f * fx + l * lx, pose.y + f * fy + l * ly);
    [
        at(hl, hw),
        at(hl, 0.0),
        at(hl, -hw),
        at(0.0, -hw),
        at(-hl, -hw),
        at(-hl, 0.0),
        at(-hl, hw),
        at(0.0, hw),
    ]
}

/// True if the car body overlaps the kerb or a wall of the parking slot.
/// The garage scenario has no obstacles (as in the reference).
pub fn collides(pose: Pose, scenario: Scenario) -> bool {
    let Scenario::ParkingSlot { width } = scenario else {
        return false;
    };
    let half = 0.5 * width;
    body_outline(pose).iter().any(|&(x, y)| {
        let on_road = y >= 0.0;
        let in_slot = (x - SLOT_CENTER_X).abs() <= half && y >= -SLOT_DEPTH;
        !(on_road || in_slot)
    })
}

/// The complete control loop: direction logic, fuzzy steering, vehicle model.
#[derive(Debug, Clone)]
pub struct Simulation {
    pub pose: Pose,
    pub direction: Direction,
    /// Steering angle applied in the most recent step, degrees.
    pub steering: f64,
    /// Number of steps taken since the last reset.
    pub steps: u32,
    /// Stage of the manoeuvre (parking slot scenario only).
    pub phase: Phase,
    pub tuning: SlotTuning,
    scenario: Scenario,
    forward: FuzzySystem,
    backward: FuzzySystem,
    slot_forward: FuzzySystem,
    slot_backward: FuzzySystem,
}

impl Simulation {
    /// Garage scenario, as in the reference.
    pub fn new(start: Pose) -> Self {
        Self::with_scenario(start, Scenario::Garage)
    }

    pub fn with_scenario(start: Pose, scenario: Scenario) -> Self {
        let mut sim = Self {
            pose: start,
            direction: Direction::Backward,
            steering: 0.0,
            steps: 0,
            phase: Phase::Approach,
            tuning: SlotTuning::default(),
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

    /// Put the car at a new start pose.
    /// A garage run starts in backward mode (as in the reference); a parking-slot
    /// run starts by driving forward onto the lane.
    pub fn reset(&mut self, start: Pose) {
        self.pose = start;
        self.direction = match self.scenario {
            Scenario::Garage => Direction::Backward,
            Scenario::ParkingSlot { .. } => Direction::Forward,
        };
        self.phase = Phase::Approach;
        self.steering = 0.0;
        self.steps = 0;
    }

    /// The car is parked.
    pub fn arrived(&self) -> bool {
        match self.scenario {
            Scenario::Garage => self.pose.y < 0.0,
            Scenario::ParkingSlot { .. } => {
                self.slot_aligned() && (self.pose.x - SLOT_CENTER_X).abs() <= self.tuning.park_tol_x
            }
        }
    }

    /// The car body currently overlaps the kerb or a slot wall.
    pub fn collides(&self) -> bool {
        collides(self.pose, self.scenario)
    }

    /// Heading relative to the parked heading of the slot scenario (nose right).
    fn road_heading(&self) -> f64 {
        wrap_180(self.pose.beta - 180.0)
    }

    /// On the slot's centre line and parallel to the road.
    fn slot_aligned(&self) -> bool {
        (self.pose.y - self.tuning.park_y).abs() <= self.tuning.park_tol_y
            && self.road_heading().abs() <= self.tuning.park_tol_deg
    }

    /// On the lane and parallel to the road.
    fn lane_aligned(&self) -> bool {
        (self.pose.y - self.tuning.lane_y).abs() <= self.tuning.lane_tol_y
            && self.road_heading().abs() <= self.tuning.lane_tol_deg
    }

    /// Steering angle the active controller asks for at `pose` (F-02).
    pub fn steering_for(&self, pose: Pose, direction: Direction) -> f64 {
        match (self.scenario, self.phase) {
            (Scenario::Garage, _) => {
                let controller = match direction {
                    Direction::Forward => &self.forward,
                    Direction::Backward => &self.backward,
                };
                controller.evaluate(pose.x, pose.beta)
            }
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
                let controller = match direction {
                    Direction::Forward => &self.forward,
                    Direction::Backward => &self.backward,
                };
                controller.evaluate(5.0 - (pose.y - line_y), wrap_beta(pose.beta - 90.0))
            }
            (Scenario::ParkingSlot { .. }, Phase::Park) => {
                let controller = match direction {
                    Direction::Forward => &self.slot_forward,
                    Direction::Backward => &self.slot_backward,
                };
                controller.evaluate(pose.y - self.tuning.park_y, wrap_180(pose.beta - 180.0))
            }
        }
    }

    /// Direction logic of the parking-slot scenario; may also advance the phase.
    fn slot_direction(&mut self, width: f64) -> Direction {
        let t = self.tuning;
        let x = self.pose.x;
        let half = 0.5 * width;
        let stage_x = SLOT_CENTER_X + half + t.stage_offset;

        if self.phase == Phase::Approach {
            let on_road = (self.pose.y - t.road_y).abs() <= t.road_tol_y
                && self.road_heading().abs() <= t.road_tol_deg;
            if on_road {
                self.phase = Phase::Lane;
                return Direction::Forward;
            }
            // Nose towards the kerb and not much room: back away from it. Otherwise
            // drive forward; the forward controller turns the car round if needed.
            let heading = self.road_heading();
            let nose_down = (t.nose_down_deg..=180.0 - t.nose_down_deg).contains(&heading);
            // Once backing away, keep at it until the car is `back_off_extra` higher,
            // so that it does not toggle between the directions at the threshold.
            let back = match self.direction {
                Direction::Backward => self.pose.y < t.road_y + t.back_off_y + t.back_off_extra,
                Direction::Forward => nose_down && self.pose.y < t.road_y + t.back_off_y,
            };
            return if back {
                Direction::Backward
            } else {
                Direction::Forward
            };
        }

        if self.phase == Phase::Lane {
            let aligned = self.lane_aligned();
            // Reversing into the slot starts from the lane, within `stage_window`
            // to the right of `stage_x`.
            let at_stage = x >= stage_x - 0.02 && x < stage_x + t.stage_window;
            // Already reversing along the lane: carry straight on into the slot if
            // the car is nearly straight and only a little past `stage_x`, instead
            // of pulling forward one step first.
            let reversing_in = self.direction == Direction::Backward
                && x >= stage_x - t.stage_back_tol
                && x < stage_x + t.stage_window
                && (self.pose.y - t.lane_y).abs() <= t.lane_tol_y
                && self.road_heading().abs() <= t.lane_tol_deg_back;
            if (aligned && at_stage) || reversing_in {
                self.phase = Phase::Park;
                return Direction::Backward;
            }
            // Otherwise keep the current direction until the car is straight on the
            // lane (or runs out of room), so that it does not shuffle back and forth
            // while straightening up.
            let dir = match self.direction {
                Direction::Forward => {
                    if (aligned && x >= stage_x) || x >= t.x_max {
                        // Too far ahead: reverse along the lane.
                        Direction::Backward
                    } else {
                        Direction::Forward
                    }
                }
                Direction::Backward => {
                    if x < stage_x - 0.02 && (aligned || x < stage_x - t.lane_back_room) {
                        Direction::Forward
                    } else if self.road_heading().abs() > 90.0 {
                        // Nose to the left: turn round driving forward.
                        Direction::Forward
                    } else {
                        Direction::Backward
                    }
                }
            };
            return dir;
        }

        // Phase::Park
        let reach = 0.5 * CAR_LENGTH + DRIVE_DISTANCE + t.wall_margin;
        let rear_blocked = x - reach < SLOT_CENTER_X - half;
        let front_blocked = x + reach > SLOT_CENTER_X + half;
        if self.slot_aligned() {
            // Straight in the slot: move to its centre. Within `center_margin` of
            // the centre keep the current direction (unless a wall is near), so the
            // car settles while driving smoothly instead of toggling every step.
            let dx = x - SLOT_CENTER_X;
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

    /// Advance by one step. Does nothing once the car has arrived.
    pub fn step(&mut self) {
        if self.arrived() {
            return;
        }
        self.direction = match self.scenario {
            Scenario::Garage => control_direction(self.pose, self.direction),
            Scenario::ParkingSlot { width } => self.slot_direction(width),
        };
        self.steering = self.steering_for(self.pose, self.direction);
        self.pose = simulate_car(self.pose, self.steering, self.direction);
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
    fn curve_step_approaches_the_straight_step() {
        let start = Pose::new(3.0, 2.0, 40.0);
        for dir in [Forward, Backward] {
            let s = simulate_car(start, 0.0, dir);
            let c = simulate_car(start, 0.001, dir);
            // Arc length 0.2618 vs straight 0.26.
            assert!((s.x - c.x).abs() < 0.003 && (s.y - c.y).abs() < 0.003);
            assert!((c.beta - start.beta).abs() < 0.001);
        }
    }

    #[test]
    fn curve_step_has_constant_arc_length() {
        let arc = AXLE_DISTANCE * ETA_GAIN.to_radians();
        for phi in [-30.0, -10.0, 5.0, 30.0] {
            let a = Pose::new(5.0, 2.0, 100.0);
            let b = simulate_car(a, phi, Backward);
            let chord = ((a.x - b.x).powi(2) + (a.y - b.y).powi(2)).sqrt();
            assert!(
                chord <= arc + 1e-12 && chord > 0.95 * arc,
                "phi {phi}: chord {chord}"
            );
        }
    }

    #[test]
    fn orientation_wraps_into_range() {
        assert!(close(wrap_beta(280.0), -80.0));
        assert!(close(wrap_beta(-100.0), 260.0));
        assert!(close(wrap_beta(270.0), -90.0));
        assert!(close(wrap_beta(90.0), 90.0));
        let p = simulate_car(Pose::new(5.0, 2.0, 265.0), 30.0, Forward);
        assert!(p.beta > -90.0 && p.beta < 270.0);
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

    #[test]
    fn a_run_starts_backward_and_stops_when_arrived() {
        let mut sim = Simulation::new(Pose::new(5.0, 0.2, 90.0));
        assert_eq!(sim.direction, Backward);
        sim.step();
        assert!(sim.arrived());
        let (pose, steps) = (sim.pose, sim.steps);
        sim.step();
        assert_eq!(sim.pose, pose);
        assert_eq!(sim.steps, steps);
    }

    #[test]
    fn random_pose_is_inside_the_start_area() {
        let mut rng = Rng::new(7);
        for _ in 0..1000 {
            let p = Pose::random(|| rng.uniform());
            assert!((1.0..=9.0).contains(&p.x) && (1.5..=4.0).contains(&p.y));
            assert!(p.beta > -90.0 && p.beta < 270.0);
        }
    }

    /// Run until arrival; returns the final pose, or None if the step limit is hit.
    fn park(start: Pose, max_steps: u32) -> Option<Simulation> {
        let mut sim = Simulation::new(start);
        while !sim.arrived() {
            if sim.steps >= max_steps {
                return None;
            }
            sim.step();
        }
        Some(sim)
    }

    #[test]
    fn parks_from_the_reference_start_pose() {
        // Start pose shown in car.gif: (2.5, 3.5), angle 0.
        let sim = park(Pose::new(2.5, 3.5, 0.0), 2000).expect("did not arrive");
        assert!(
            sim.pose.x > GARAGE_X.0 && sim.pose.x < GARAGE_X.1,
            "x = {}",
            sim.pose.x
        );
    }

    #[test]
    fn parks_from_random_start_poses() {
        // F-01: any start pose ends in the garage, centred and upright.
        let mut rng = Rng::new(2026);
        for _ in 0..500 {
            let start = Pose::random(|| rng.uniform());
            let sim = park(start, 2000).unwrap_or_else(|| panic!("no arrival from {start:?}"));
            assert!(
                (sim.pose.x - 5.0).abs() < 0.1,
                "x = {} from {start:?}",
                sim.pose.x
            );
            assert!(
                (sim.pose.beta - 90.0).abs() < 5.0,
                "beta = {} from {start:?}",
                sim.pose.beta
            );
        }
    }

    // ----- Parking slot (parallel parking) -----

    fn slot(width: f64) -> Scenario {
        Scenario::ParkingSlot { width }
    }

    #[test]
    fn scenario_change_keeps_garage_behaviour() {
        let start = Pose::new(2.5, 3.5, 0.0);
        let mut a = Simulation::new(start);
        let mut b = Simulation::with_scenario(start, slot(3.0));
        b.set_scenario(Scenario::Garage);
        b.reset(start);
        for _ in 0..200 {
            a.step();
            b.step();
        }
        assert_eq!(a.pose, b.pose);
        assert!(a.arrived());
    }

    #[test]
    fn slot_width_is_clamped_to_the_supported_range() {
        let mut sim = Simulation::new(Pose::new(5.0, 3.0, 90.0));
        sim.set_scenario(slot(0.5));
        assert_eq!(sim.scenario(), slot(SLOT_WIDTH_RANGE.0));
        sim.set_scenario(slot(99.0));
        assert_eq!(sim.scenario(), slot(SLOT_WIDTH_RANGE.1));
    }

    #[test]
    fn collision_check_knows_kerb_and_slot() {
        let s = slot(2.6);
        // On the road, next to the kerb.
        assert!(!collides(Pose::new(2.0, 0.4, 180.0), s));
        // Across the kerb outside the slot.
        assert!(collides(Pose::new(2.0, 0.2, 180.0), s));
        // Parked in the slot.
        assert!(!collides(Pose::new(5.0, -0.4, 180.0), s));
        // Against the slot's end wall.
        assert!(collides(Pose::new(5.9, -0.4, 180.0), s));
        // Through the slot's back.
        assert!(collides(Pose::new(5.0, -0.7, 180.0), s));
        // The garage scenario has no obstacles.
        assert!(!collides(Pose::new(2.0, -0.5, 180.0), Scenario::Garage));
    }

    #[test]
    fn slot_run_starts_forward_in_the_approach_phase() {
        let sim = Simulation::with_scenario(Pose::new(3.0, 3.0, 90.0), slot(2.6));
        assert_eq!(sim.direction, Forward);
        assert_eq!(sim.phase, Phase::Approach);
        assert!(!sim.arrived());
    }

    #[test]
    fn parallel_parks_from_random_start_poses_without_touching_the_kerb() {
        for width in [SLOT_WIDTH_RANGE.0, 2.6, 3.3, SLOT_WIDTH_RANGE.1] {
            let mut rng = Rng::new(2026);
            for _ in 0..150 {
                let start = Pose::random(|| rng.uniform());
                let mut sim = Simulation::with_scenario(start, slot(width));
                while !sim.arrived() {
                    assert!(sim.steps < 500, "no arrival from {start:?}, width {width}");
                    sim.step();
                    assert!(!sim.collides(), "collision from {start:?}, width {width}");
                }
                // Parked: centred in the slot, parallel to the road, nose right.
                let t = sim.tuning;
                assert!((sim.pose.x - SLOT_CENTER_X).abs() <= t.park_tol_x);
                assert!((sim.pose.y - t.park_y).abs() <= t.park_tol_y);
                assert!(wrap_180(sim.pose.beta - 180.0).abs() <= t.park_tol_deg);
                assert!(sim.pose.y < 0.0 && sim.pose.y > -SLOT_DEPTH);
            }
        }
    }

    /// Parallel parking in a slot of default width or wider: no short
    /// forward/back/forward moves (a direction kept for at most 2 steps between
    /// two other moves), e.g. at the back-off threshold or while centring.
    #[test]
    fn slot_parking_has_no_short_reversals() {
        let mut rng = Rng::new(11);
        for width in [SLOT_WIDTH_DEFAULT, 3.2, SLOT_WIDTH_RANGE.1] {
            for _ in 0..300 {
                let start = Pose::random(|| rng.uniform());
                let mut sim = Simulation::with_scenario(start, Scenario::ParkingSlot { width });
                let mut runs: Vec<u32> = vec![];
                let mut last = None;
                while !sim.arrived() && sim.steps < 1000 {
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
                        assert!(len > 2, "short move from {start:?} width {width}: {runs:?}");
                    }
                }
            }
        }
    }
}
