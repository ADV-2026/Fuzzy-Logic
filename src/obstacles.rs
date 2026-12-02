//! Random wall obstacles and the fuzzy obstacle-avoidance controller, shared by
//! car and truck.
//!
//! Everything here is given in *reference units* (the car's scene, x 0..10) and
//! scaled by the caller's world scale (1 for the car, 2.5 for the truck).
//!
//! Avoidance is a third fuzzy controller next to the parking controllers. It
//! looks at the nearest wall ahead in the driving direction (clearance and
//! bearing) and gives a steering correction and a weight; the vehicle blends its
//! parking steering with the correction by that weight. A separate rule in the
//! simulations changes the driving direction when a wall is too close ahead.

use crate::fuzzy::{FuzzySystem, Membership, Term, Variable};

/// Wall thickness, reference units.
pub const WALL_THICKNESS: f64 = 0.14;
/// Largest number of walls the GUI offers.
pub const MAX_OBSTACLES: usize = 10;
/// Clearance (reference units) below which a wall straight ahead blocks the
/// driving direction.
pub const STOP_CLEARANCE: f64 = 0.3;
/// Bearing range (degrees either side of the motion) in which a wall can block.
pub const STOP_BEARING: f64 = 55.0;
/// After changing direction because of a wall, keep the new direction for at
/// least this many steps (hysteresis).
pub const ESCAPE_STEPS: u32 = 6;
/// Safety margin of the one-step look-ahead (reference units): a step that would
/// bring the body closer than this to a wall or the kerb is not taken.
pub const GUARD_MARGIN: f64 = 0.08;
/// Steering angles the look-ahead tries when the planned one is not safe.
pub const GUARD_STEERING: [f64; 9] = [0.0, -7.5, 7.5, -15.0, 15.0, -22.5, 22.5, -30.0, 30.0];

/// One-step look-ahead (safety layer): keep `steering` if `safe(steering)`,
/// else the safe candidate closest to it. `None` if no candidate is safe.
pub fn guard(steering: f64, safe: impl Fn(f64) -> bool) -> Option<f64> {
    if safe(steering) {
        return Some(steering);
    }
    let mut candidates = GUARD_STEERING;
    candidates.sort_by(|a, b| (a - steering).abs().total_cmp(&(b - steering).abs()));
    candidates.into_iter().find(|&phi| safe(phi))
}

/// A straight wall from `a` to `b` (world units of the vehicle's scene).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Wall {
    pub a: (f64, f64),
    pub b: (f64, f64),
}

/// Rectangle kept free of walls (world units).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Keep {
    pub x0: f64,
    pub x1: f64,
    pub y0: f64,
    pub y1: f64,
}

/// Closest point of segment `a`-`b` to `p`, and its distance.
pub fn closest_on_segment(p: (f64, f64), a: (f64, f64), b: (f64, f64)) -> ((f64, f64), f64) {
    let (dx, dy) = (b.0 - a.0, b.1 - a.1);
    let len2 = dx * dx + dy * dy;
    let t = if len2 > 0.0 {
        (((p.0 - a.0) * dx + (p.1 - a.1) * dy) / len2).clamp(0.0, 1.0)
    } else {
        0.0
    };
    let q = (a.0 + t * dx, a.1 + t * dy);
    (q, ((p.0 - q.0).powi(2) + (p.1 - q.1).powi(2)).sqrt())
}

fn cross(o: (f64, f64), a: (f64, f64), b: (f64, f64)) -> f64 {
    (a.0 - o.0) * (b.1 - o.1) - (a.1 - o.1) * (b.0 - o.0)
}

/// Distance between two segments (0 if they cross).
pub fn segment_distance(p1: (f64, f64), p2: (f64, f64), q1: (f64, f64), q2: (f64, f64)) -> f64 {
    let d1 = cross(q1, q2, p1);
    let d2 = cross(q1, q2, p2);
    let d3 = cross(p1, p2, q1);
    let d4 = cross(p1, p2, q2);
    if d1 * d2 < 0.0 && d3 * d4 < 0.0 {
        return 0.0;
    }
    [
        closest_on_segment(p1, q1, q2).1,
        closest_on_segment(p2, q1, q2).1,
        closest_on_segment(q1, p1, p2).1,
        closest_on_segment(q2, p1, p2).1,
    ]
    .into_iter()
    .fold(f64::MAX, f64::min)
}

/// Point inside a convex polygon given in order (either orientation).
fn inside_convex(p: (f64, f64), poly: &[(f64, f64)]) -> bool {
    let n = poly.len();
    let mut sign = 0.0;
    for i in 0..n {
        let c = cross(poly[i], poly[(i + 1) % n], p);
        if c != 0.0 {
            if sign == 0.0 {
                sign = c.signum();
            } else if c.signum() != sign {
                return false;
            }
        }
    }
    true
}

/// The walls of one scene.
#[derive(Debug, Clone, PartialEq)]
pub struct Obstacles {
    pub walls: Vec<Wall>,
    /// Wall thickness in world units.
    pub thickness: f64,
}

impl Obstacles {
    pub fn none(scale: f64) -> Self {
        Self {
            walls: Vec::new(),
            thickness: WALL_THICKNESS * scale,
        }
    }

    pub fn is_empty(&self) -> bool {
        self.walls.is_empty()
    }

    /// `count` random walls in the scene of a vehicle with world `scale`. No wall
    /// touches a `keep` rectangle or comes within `clearance` (world units) of
    /// the `body` outlines (the start pose). `uniform` must return values in 0..1.
    /// Fewer walls are returned if they do not fit.
    pub fn generate(
        count: usize,
        mut uniform: impl FnMut() -> f64,
        scale: f64,
        keep: &[Keep],
        body: &[&[(f64, f64)]],
        clearance: f64,
    ) -> Self {
        let mut obstacles = Self::none(scale);
        let margin = 0.5 * obstacles.thickness;
        let mut attempts = 0;
        while obstacles.walls.len() < count.min(MAX_OBSTACLES) && attempts < 400 {
            attempts += 1;
            // Centre, length and orientation in reference units; half of the
            // walls run along the axes, the others at any angle.
            let cx = 0.4 + 9.2 * uniform();
            let cy = 0.4 + 8.4 * uniform();
            let len = 0.8 + 1.4 * uniform();
            let angle = if uniform() < 0.5 {
                if uniform() < 0.5 {
                    0.0
                } else {
                    90.0
                }
            } else {
                180.0 * uniform()
            }
            .to_radians();
            let (hx, hy) = (0.5 * len * angle.cos(), 0.5 * len * angle.sin());
            let wall = Wall {
                a: ((cx - hx) * scale, (cy - hy) * scale),
                b: ((cx + hx) * scale, (cy + hy) * scale),
            };
            let blocks_keep = keep.iter().any(|k| {
                let corners = [(k.x0, k.y0), (k.x1, k.y0), (k.x1, k.y1), (k.x0, k.y1)];
                inside_convex(wall.a, &corners)
                    || inside_convex(wall.b, &corners)
                    || (0..4).any(|i| {
                        segment_distance(wall.a, wall.b, corners[i], corners[(i + 1) % 4])
                            <= margin
                    })
            });
            let near_body = body.iter().any(|poly| {
                (0..poly.len()).any(|i| {
                    segment_distance(wall.a, wall.b, poly[i], poly[(i + 1) % poly.len()])
                        <= margin + clearance
                })
            });
            // Keep some room between walls, so no closed pockets appear.
            let near_wall = obstacles.walls.iter().any(|w| {
                segment_distance(wall.a, wall.b, w.a, w.b) <= 1.3 * scale
            });
            if !(blocks_keep || near_body || near_wall) {
                obstacles.walls.push(wall);
            }
        }
        obstacles
    }

    /// Smallest distance from a closed outline (points in order) to a wall
    /// surface; negative or zero when touching. `f64::MAX` without walls.
    pub fn clearance(&self, poly: &[(f64, f64)]) -> f64 {
        let r = 0.5 * self.thickness;
        let mut best = f64::MAX;
        for w in &self.walls {
            if inside_convex(w.a, poly) {
                return 0.0;
            }
            for i in 0..poly.len() {
                let d = segment_distance(w.a, w.b, poly[i], poly[(i + 1) % poly.len()]) - r;
                best = best.min(d);
            }
        }
        best
    }

    /// A closed convex outline (points in order) touches a wall.
    pub fn hits(&self, poly: &[(f64, f64)]) -> bool {
        let r = 0.5 * self.thickness;
        self.walls.iter().any(|w| {
            inside_convex(w.a, poly)
                || (0..poly.len())
                    .any(|i| segment_distance(w.a, w.b, poly[i], poly[(i + 1) % poly.len()]) <= r)
        })
    }

    /// Nearest wall ahead of a vehicle end: `lead` points (the corners and the
    /// middle of the end that leads in the driving direction), unit vector
    /// `motion`. Returns the clearance (world units, from the wall surface) and
    /// the bearing of the wall relative to the motion in degrees (positive = to
    /// the left), for walls within 100 degrees of the motion.
    pub fn sense(&self, lead: &[(f64, f64)], motion: (f64, f64)) -> Option<(f64, f64)> {
        let r = 0.5 * self.thickness;
        let mut best: Option<(f64, f64)> = None;
        for w in &self.walls {
            for &p in lead {
                let (q, d) = closest_on_segment(p, w.a, w.b);
                let (vx, vy) = (q.0 - p.0, q.1 - p.1);
                let along = vx * motion.0 + vy * motion.1;
                let left = -vx * motion.1 + vy * motion.0;
                let bearing = left.atan2(along).to_degrees();
                if bearing.abs() > 100.0 {
                    continue;
                }
                let clearance = (d - r).max(0.0);
                if best.is_none_or(|(c, _)| clearance < c) {
                    best = Some((clearance, bearing));
                }
            }
        }
        best
    }
}

/// Fuzzy obstacle-avoidance controller. Inputs: `clearance` (reference units)
/// and `bearing` of the nearest wall ahead (degrees, positive = left of the
/// motion). Outputs: a turn of the motion direction (degrees of steering,
/// positive = turn left) and a blending weight 0..1.
#[derive(Debug, Clone)]
pub struct Avoider {
    turn: FuzzySystem,
    weight: FuzzySystem,
}

impl Default for Avoider {
    fn default() -> Self {
        Self::new()
    }
}

fn clearance_var() -> Variable {
    Variable {
        name: "obstacle-clearance",
        min: 0.0,
        max: 3.0,
        terms: vec![
            Term {
                name: "touching",
                mf: Membership::trapezoid(0.0, 0.0, 0.12, 0.4),
            },
            Term {
                name: "near",
                mf: Membership::triangle(0.12, 0.4, 0.9),
            },
            Term {
                name: "medium",
                mf: Membership::triangle(0.35, 0.9, 1.7),
            },
            Term {
                name: "far",
                mf: Membership::trapezoid(0.9, 1.7, 3.0, 3.0),
            },
        ],
    }
}

fn bearing_var() -> Variable {
    Variable {
        name: "obstacle-bearing",
        min: -100.0,
        max: 100.0,
        terms: vec![
            Term {
                name: "right",
                mf: Membership::trapezoid(-100.0, -100.0, -60.0, -25.0),
            },
            Term {
                name: "ahead-right",
                mf: Membership::triangle(-60.0, -15.0, 2.0),
            },
            Term {
                name: "ahead-left",
                mf: Membership::triangle(-2.0, 15.0, 60.0),
            },
            Term {
                name: "left",
                mf: Membership::trapezoid(25.0, 60.0, 100.0, 100.0),
            },
        ],
    }
}

fn turn_var() -> Variable {
    let t = |name, a, b, c| Term {
        name,
        mf: Membership::triangle(a, b, c),
    };
    Variable {
        name: "avoid-turn",
        min: -30.0,
        max: 30.0,
        terms: vec![
            t("RightBig", -30.0, -30.0, -15.0),
            t("RightMed", -30.0, -15.0, -5.0),
            t("RightSmall", -15.0, -5.0, 0.0),
            t("Zero", -5.0, 0.0, 5.0),
            t("LeftSmall", 0.0, 5.0, 15.0),
            t("LeftMed", 5.0, 15.0, 30.0),
            t("LeftBig", 15.0, 30.0, 30.0),
        ],
    }
}

fn weight_var() -> Variable {
    let t = |name, a, b, c| Term {
        name,
        mf: Membership::triangle(a, b, c),
    };
    Variable {
        name: "avoid-weight",
        min: 0.0,
        max: 1.0,
        terms: vec![
            t("None", 0.0, 0.0, 0.25),
            t("Low", 0.0, 0.25, 0.5),
            t("Medium", 0.25, 0.55, 0.85),
            t("High", 0.6, 1.0, 1.0),
        ],
    }
}

impl Avoider {
    pub fn new() -> Self {
        // Output terms of avoid-turn.
        const RB: usize = 0;
        const RM: usize = 1;
        const RS: usize = 2;
        const Z: usize = 3;
        const LS: usize = 4;
        const LM: usize = 5;
        const LB: usize = 6;
        // Rows: clearance touching / near / medium / far.
        // Columns: bearing right / ahead-right / ahead-left / left.
        // Turn away from the wall: a wall on the left -> turn right.
        let turn = FuzzySystem::from_table(
            [clearance_var(), bearing_var()],
            turn_var(),
            &[
                &[LB, LB, RB, RB],
                &[LM, LB, RB, RM],
                &[LS, LM, RM, RS],
                &[Z, Z, Z, Z],
            ],
        );
        // Output terms of avoid-weight.
        const NONE: usize = 0;
        const LOW: usize = 1;
        const MED: usize = 2;
        const HIGH: usize = 3;
        let weight = FuzzySystem::from_table(
            [clearance_var(), bearing_var()],
            weight_var(),
            &[
                &[HIGH, HIGH, HIGH, HIGH],
                &[MED, HIGH, HIGH, MED],
                &[LOW, MED, MED, LOW],
                &[NONE, NONE, NONE, NONE],
            ],
        );
        Self { turn, weight }
    }

    /// Turn (degrees of steering, positive = turn the motion left) and weight for
    /// a wall at `clearance` (reference units) and `bearing` (degrees).
    pub fn evaluate(&self, clearance: f64, bearing: f64) -> (f64, f64) {
        (
            self.turn.evaluate(clearance, bearing),
            self.weight.evaluate(clearance, bearing).clamp(0.0, 1.0),
        )
    }

    /// Blend a vehicle's steering with the avoidance turn.
    ///
    /// `forward`: positive steering turns the motion right when driving forward
    /// and left when reversing (the vehicle models' convention).
    pub fn blend(&self, steering: f64, sensed: Option<(f64, f64)>, scale: f64, forward: bool) -> f64 {
        let Some((clearance, bearing)) = sensed else {
            return steering;
        };
        let (turn, w) = self.evaluate(clearance / scale, bearing);
        let phi = if forward { -turn } else { turn };
        ((1.0 - w) * steering + w * phi).clamp(-30.0, 30.0)
    }
}

/// Wall straight ahead closer than `STOP_CLEARANCE` (reference units).
pub fn blocked(sensed: Option<(f64, f64)>, scale: f64) -> bool {
    sensed.is_some_and(|(c, b)| c / scale < STOP_CLEARANCE && b.abs() < STOP_BEARING)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn avoider_turns_away_from_walls() {
        let av = Avoider::new();
        // Wall ahead-left, close: turn right strongly with a high weight.
        let (turn, w) = av.evaluate(0.2, 15.0);
        assert!(turn < -15.0 && w > 0.7, "{turn} {w}");
        // Wall ahead-right: turn left.
        let (turn, _) = av.evaluate(0.2, -15.0);
        assert!(turn > 15.0);
        // Far away: no influence.
        let (_, w) = av.evaluate(2.8, 0.0);
        assert!(w < 0.15);
    }

    #[test]
    fn segment_geometry() {
        assert_eq!(segment_distance((0.0, 0.0), (2.0, 2.0), (0.0, 2.0), (2.0, 0.0)), 0.0);
        let d = segment_distance((0.0, 0.0), (1.0, 0.0), (0.0, 1.0), (1.0, 1.0));
        assert!((d - 1.0).abs() < 1e-12);
        let ((x, y), d) = closest_on_segment((0.5, 1.0), (0.0, 0.0), (1.0, 0.0));
        assert!((x - 0.5).abs() < 1e-12 && y.abs() < 1e-12 && (d - 1.0).abs() < 1e-12);
    }

    #[test]
    fn generated_walls_respect_keep_areas_and_start_body() {
        let mut seed = 1u64;
        let mut uniform = || {
            seed = seed.wrapping_mul(6364136223846793005).wrapping_add(1442695040888963407);
            (seed >> 11) as f64 / (1u64 << 53) as f64
        };
        let keep = [Keep { x0: 3.0, x1: 7.0, y0: -1.0, y1: 3.0 }];
        let body = [(4.0, 5.0), (5.0, 5.0), (5.0, 5.5), (4.0, 5.5)];
        for _ in 0..50 {
            let obs = Obstacles::generate(8, &mut uniform, 1.0, &keep, &[&body], 0.7);
            assert!(!obs.hits(&body));
            for w in &obs.walls {
                let corners = [(3.0, -1.0), (7.0, -1.0), (7.0, 3.0), (3.0, 3.0)];
                assert!(!inside_convex(w.a, &corners) && !inside_convex(w.b, &corners));
                assert!((0..4).all(|i| segment_distance(w.a, w.b, corners[i], corners[(i + 1) % 4]) > 0.0));
                let near = (0..4).map(|i| segment_distance(w.a, w.b, body[i], body[(i + 1) % 4])).fold(f64::MAX, f64::min);
                assert!(near > 0.7);
            }
        }
    }

    /// Both vehicles, both targets, 4 random walls: never touch a wall or the
    /// kerb (the look-ahead), and park in nearly every run.
    #[test]
    fn vehicles_park_among_walls_without_contact() {
        use crate::{car, truck};
        let mut rng = car::sim::Rng::new(77);
        for slot in [false, true] {
            let (mut car_ok, mut truck_ok) = (0, 0);
            for _ in 0..60 {
                let scenario = if slot {
                    car::sim::Scenario::ParkingSlot { width: car::sim::SLOT_WIDTH_DEFAULT }
                } else {
                    car::sim::Scenario::Garage
                };
                let start = car::sim::Pose::random(|| rng.uniform());
                let mut sim = car::sim::Simulation::with_scenario(start, scenario);
                sim.obstacles = sim.random_obstacles(4, || rng.uniform());
                while !sim.arrived() && sim.steps < 1500 {
                    sim.step();
                    assert!(!sim.collides(), "car contact from {start:?}");
                }
                car_ok += sim.arrived() as u32;

                let scenario = if slot {
                    truck::sim::Scenario::ParkingSlot { width: truck::sim::SLOT_WIDTH_DEFAULT }
                } else {
                    truck::sim::Scenario::Garage
                };
                let start = truck::sim::Truck::random(|| rng.uniform());
                let mut sim = truck::sim::Simulation::with_scenario(start, scenario);
                sim.obstacles = sim.random_obstacles(4, || rng.uniform());
                while !sim.arrived() && sim.steps < 3000 {
                    sim.step();
                    assert!(!sim.collides(), "truck contact from {start:?}");
                }
                truck_ok += sim.arrived() as u32;
            }
            assert!(car_ok >= 57 && truck_ok >= 57, "slot {slot}: car {car_ok} truck {truck_ok}");
        }
    }
}
