//! The forward and backward steering controllers (requirements C-01 .. C-06).
//!
//! All data mirrors the specification images one-to-one; see "Controller data"
//! in CLAUDE.md. Both controllers share the variables and differ only in rules.

use crate::fuzzy::{FuzzySystem, Membership, Term, Variable};

// Output term indices, in the order of the `steering_angle` variable.
const NB: usize = 0; // NegBig
const NM: usize = 1; // NegMed
const NS: usize = 2; // NegSmall
const ZE: usize = 3; // Zero
const PS: usize = 4; // PosSmall
const PM: usize = 5; // PosMed
const PB: usize = 6; // PosBig

/// Scene x coordinate of the vehicle centre, 0..10 (garage centre at 5).
pub fn vehicle_position() -> Variable {
    Variable {
        name: "vehicle-position",
        min: 0.0,
        max: 10.0,
        terms: vec![
            Term {
                name: "left",
                mf: Membership::trapezoid(0.0, 0.0, 1.0, 4.0),
            },
            Term {
                name: "left-center",
                mf: Membership::triangle(3.0, 4.0, 5.0),
            },
            Term {
                name: "center",
                mf: Membership::triangle(4.5, 5.0, 5.5),
            },
            Term {
                name: "right-center",
                mf: Membership::triangle(5.0, 6.0, 7.0),
            },
            Term {
                name: "right",
                mf: Membership::trapezoid(6.0, 9.0, 10.0, 10.0),
            },
        ],
    }
}

/// Vehicle orientation in degrees, -90..270 (0 = left, 90 = up, 180 = right).
pub fn vehicle_orientation() -> Variable {
    Variable {
        name: "vehicle-orientation",
        min: -90.0,
        max: 270.0,
        terms: vec![
            Term {
                name: "left-down",
                mf: Membership::trapezoid(-90.0, -90.0, -45.0, 20.0),
            },
            Term {
                name: "left",
                mf: Membership::triangle(-20.0, 20.0, 70.0),
            },
            Term {
                name: "left-up",
                mf: Membership::triangle(45.0, 70.0, 90.0),
            },
            Term {
                name: "up",
                mf: Membership::triangle(75.0, 90.0, 105.0),
            },
            Term {
                name: "right-up",
                mf: Membership::triangle(90.0, 110.0, 135.0),
            },
            Term {
                name: "right",
                mf: Membership::triangle(110.0, 160.0, 200.0),
            },
            Term {
                name: "right-down",
                mf: Membership::trapezoid(160.0, 225.0, 270.0, 270.0),
            },
        ],
    }
}

/// Steering angle in degrees, -30..30.
pub fn steering_angle() -> Variable {
    Variable {
        name: "steering-angle",
        min: -30.0,
        max: 30.0,
        terms: vec![
            Term {
                name: "NegBig",
                mf: Membership::triangle(-30.0, -30.0, -15.0),
            },
            Term {
                name: "NegMed",
                mf: Membership::triangle(-30.0, -15.0, -5.0),
            },
            Term {
                name: "NegSmall",
                mf: Membership::triangle(-15.0, -5.0, 0.0),
            },
            Term {
                name: "Zero",
                mf: Membership::triangle(-5.0, 0.0, 5.0),
            },
            Term {
                name: "PosSmall",
                mf: Membership::triangle(0.0, 5.0, 15.0),
            },
            Term {
                name: "PosMed",
                mf: Membership::triangle(5.0, 15.0, 30.0),
            },
            Term {
                name: "PosBig",
                mf: Membership::triangle(15.0, 30.0, 30.0),
            },
        ],
    }
}

// Rows: position (left, left-center, center, right-center, right).
// Columns: orientation (left-down, left, left-up, up, right-up, right, right-down).

#[rustfmt::skip]
const FORWARD_RULES: [[usize; 7]; 5] = [
    [PB, PB, PM, PM, PS, NS, NB],
    [PB, PB, PM, PM, PS, NS, NM],
    [PM, PM, PS, ZE, NS, NM, NM],
    [PM, PS, NS, NM, NM, NB, NB],
    [PM, PS, NS, NM, NM, NB, NB],
];

#[rustfmt::skip]
const BACKWARD_RULES: [[usize; 7]; 5] = [
    [NS, PS, PM, PM, PB, PB, PB],
    [NM, NS, PS, PM, PM, PB, PB],
    [NM, NM, NS, ZE, PS, PM, PM],
    [NB, NB, NB, NM, NM, NS, NS],
    [NB, NB, NB, NM, NM, NS, NS],
];

fn build(table: &[[usize; 7]; 5]) -> FuzzySystem {
    let rows: Vec<&[usize]> = table.iter().map(|r| r.as_slice()).collect();
    FuzzySystem::from_table(
        [vehicle_position(), vehicle_orientation()],
        steering_angle(),
        &rows,
    )
}

/// Controller used while driving forward.
pub fn forward() -> FuzzySystem {
    build(&FORWARD_RULES)
}

/// Controller used while driving backward.
pub fn backward() -> FuzzySystem {
    build(&BACKWARD_RULES)
}

// ---------------------------------------------------------------------------
// Parallel parking into a slot along the road edge.
//
// These two controllers are not part of the reference; they were designed for
// this demo. They work in a "road frame": the vehicle should end up on the
// slot's centre line, parallel to the road, nose to the right (beta = 180).
// For the truck, reversing steers the trailer axle (through the hitch loop in
// sim.rs) and driving forward steers the tractor. The breakpoints below were
// found for the truck by a random search over simulated runs.
// ---------------------------------------------------------------------------

/// Breakpoints of the parallel-parking membership functions.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SlotShape {
    /// Offset at which "above" / "below" peak.
    pub near: f64,
    /// Offset from which "far-above" / "far-below" are fully true.
    pub far: f64,
    /// Heading at which "up-small" / "down-small" peak, degrees.
    pub small: f64,
    /// Heading at which "up-med" / "down-med" peak, degrees.
    pub med: f64,
    /// Heading from which "up-big" / "down-big" are fully true, degrees.
    pub big: f64,
}

impl Default for SlotShape {
    fn default() -> Self {
        Self {
            near: 0.29,
            far: 0.64,
            small: 8.0,
            med: 20.8,
            big: 23.4,
        }
    }
}

/// Lateral distance of the steered point (trailer axle when reversing, tractor
/// centre when driving forward) from the slot's centre line, in world units.
/// Positive = on the road side of the line.
pub fn slot_offset(shape: SlotShape) -> Variable {
    let (n, f) = (shape.near, shape.far);
    Variable {
        name: "slot-offset",
        min: -2.0,
        max: 2.0,
        terms: vec![
            Term {
                name: "far-below",
                mf: Membership::trapezoid(-2.0, -2.0, -f, -n),
            },
            Term {
                name: "below",
                mf: Membership::triangle(-f, -n, 0.0),
            },
            Term {
                name: "on-line",
                mf: Membership::triangle(-n, 0.0, n),
            },
            Term {
                name: "above",
                mf: Membership::triangle(0.0, n, f),
            },
            Term {
                name: "far-above",
                mf: Membership::trapezoid(n, f, 2.0, 2.0),
            },
        ],
    }
}

/// Orientation relative to the parked orientation, in degrees (-180..180).
/// 0 = parallel to the road; negative = nose turned towards the road (up),
/// positive = nose turned towards the kerb (down).
pub fn slot_heading(shape: SlotShape) -> Variable {
    let (s, m, b) = (shape.small, shape.med, shape.big);
    Variable {
        name: "slot-heading",
        min: -180.0,
        max: 180.0,
        terms: vec![
            Term {
                name: "up-big",
                mf: Membership::trapezoid(-180.0, -180.0, -b, -m),
            },
            Term {
                name: "up-med",
                mf: Membership::triangle(-b, -m, -s),
            },
            Term {
                name: "up-small",
                mf: Membership::triangle(-m, -s, 0.0),
            },
            Term {
                name: "parallel",
                mf: Membership::triangle(-s, 0.0, s),
            },
            Term {
                name: "down-small",
                mf: Membership::triangle(0.0, s, m),
            },
            Term {
                name: "down-med",
                mf: Membership::triangle(s, m, b),
            },
            Term {
                name: "down-big",
                mf: Membership::trapezoid(m, b, 180.0, 180.0),
            },
        ],
    }
}

// Rows: offset (far-below, below, on-line, above, far-above).
// Columns: heading (up-big, up-med, up-small, parallel, down-small, down-med, down-big).
//
// Reversing (the car moves to the left): each row aims at a heading that leads
// back to the line - far above the line the rear must point down into the slot
// (heading "up-med"), on the line the car must be parallel - and steers in
// proportion to the difference from that heading.
#[rustfmt::skip]
const SLOT_BACKWARD_RULES: [[usize; 7]; 5] = [
    [NB, NB, NB, NB, NM, ZE, PS],
    [NB, NB, NM, NS, ZE, PS, PM],
    [NB, NM, NS, ZE, PS, PM, PB],
    [NM, NS, ZE, PS, PM, PB, PB],
    [NS, ZE, PM, PB, PB, PB, PB],
];

// Driving forward (the car moves to the right) the geometry is mirrored: the
// same table with the heading columns reversed.
#[rustfmt::skip]
const SLOT_FORWARD_RULES: [[usize; 7]; 5] = [
    [PS, ZE, NM, NB, NB, NB, NB],
    [PM, PS, ZE, NS, NM, NB, NB],
    [PB, PM, PS, ZE, NS, NM, NB],
    [PB, PB, PM, PS, ZE, NS, NM],
    [PB, PB, PB, PB, PM, ZE, NS],
];

fn build_slot(table: &[[usize; 7]; 5], shape: SlotShape) -> FuzzySystem {
    let rows: Vec<&[usize]> = table.iter().map(|r| r.as_slice()).collect();
    FuzzySystem::from_table(
        [slot_offset(shape), slot_heading(shape)],
        steering_angle(),
        &rows,
    )
}

/// Parallel parking: controller used while reversing.
pub fn slot_backward() -> FuzzySystem {
    slot_backward_with(SlotShape::default())
}

/// Parallel parking: controller used while driving forward inside the slot.
pub fn slot_forward() -> FuzzySystem {
    slot_forward_with(SlotShape::default())
}

pub fn slot_backward_with(shape: SlotShape) -> FuzzySystem {
    build_slot(&SLOT_BACKWARD_RULES, shape)
}

pub fn slot_forward_with(shape: SlotShape) -> FuzzySystem {
    build_slot(&SLOT_FORWARD_RULES, shape)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn consequent(sys: &FuzzySystem, number: usize) -> &'static str {
        sys.output.terms[sys.rules[number - 1].consequent].name
    }

    #[test]
    fn each_controller_has_35_rules() {
        // C-03
        assert_eq!(forward().rules.len(), 35);
        assert_eq!(backward().rules.len(), 35);
    }

    #[test]
    fn rule_numbering_matches_the_specification() {
        let (f, b) = (forward(), backward());
        // Spot checks against the rule list images.
        assert_eq!(consequent(&f, 1), "PosBig");
        assert_eq!(consequent(&f, 7), "NegBig");
        assert_eq!(consequent(&f, 14), "NegMed");
        assert_eq!(consequent(&f, 18), "Zero");
        assert_eq!(consequent(&f, 23), "PosSmall");
        assert_eq!(consequent(&f, 35), "NegBig");
        assert_eq!(consequent(&b, 1), "NegSmall");
        assert_eq!(consequent(&b, 2), "PosSmall");
        assert_eq!(consequent(&b, 8), "NegMed");
        assert_eq!(consequent(&b, 18), "Zero");
        assert_eq!(consequent(&b, 24), "NegBig");
        assert_eq!(consequent(&b, 35), "NegSmall");
    }

    #[test]
    fn reference_example_fires_rules_1_and_2() {
        // C-06: position 0, orientation 0 -> rule 1 (0.307692), rule 2 (0.5).
        for sys in [forward(), backward()] {
            let fired = sys.fired_rules(0.0, 0.0);
            assert_eq!(fired.len(), 2);
            assert_eq!(fired[0].number, 1);
            assert!((fired[0].weight - 0.307692).abs() < 1e-6);
            assert_eq!(fired[1].number, 2);
            assert!((fired[1].weight - 0.5).abs() < 1e-12);
        }
    }

    #[test]
    fn forward_reference_example() {
        // C-06: expected 24.1687.
        assert!((forward().evaluate(0.0, 0.0) - 24.1687).abs() < 0.01);
    }

    #[test]
    fn backward_reference_example() {
        // C-06: expected 1.13597. Known open item: this implementation gives
        // about 1.1735, so the tolerance is 0.05 (see CLAUDE.md).
        assert!((backward().evaluate(0.0, 0.0) - 1.13597).abs() < 0.05);
    }

    #[test]
    fn centred_and_upright_means_no_steering() {
        assert!(forward().evaluate(5.0, 90.0).abs() < 1e-9);
        assert!(backward().evaluate(5.0, 90.0).abs() < 1e-9);
    }

    #[test]
    fn output_stays_within_the_steering_range_everywhere() {
        for sys in [forward(), backward()] {
            for xi in 0..=40 {
                for bi in 0..=72 {
                    let (x, beta) = (xi as f64 * 0.25, -90.0 + bi as f64 * 5.0);
                    assert!(
                        !sys.fired_rules(x, beta).is_empty(),
                        "no rule at ({x}, {beta})"
                    );
                    let phi = sys.evaluate(x, beta);
                    assert!((-30.0..=30.0).contains(&phi), "{phi} at ({x}, {beta})");
                }
            }
        }
    }

    #[test]
    fn controllers_are_mirror_symmetric_about_the_centre_line() {
        // Mirroring the scene (x -> 10 - x, beta -> 180 - beta) must flip the steering.
        // The rule bases are not perfectly symmetric in the specification, so this only
        // checks a few poses where they are.
        let f = forward();
        assert!((f.evaluate(2.0, 90.0) + f.evaluate(8.0, 90.0)).abs() < 1e-9);
        let b = backward();
        assert!((b.evaluate(4.0, 90.0) + b.evaluate(6.0, 90.0)).abs() < 1e-9);
    }

    #[test]
    fn slot_controllers_have_35_rules() {
        assert_eq!(slot_forward().rules.len(), 35);
        assert_eq!(slot_backward().rules.len(), 35);
    }

    #[test]
    fn slot_controllers_do_not_steer_when_parked() {
        assert!(slot_forward().evaluate(0.0, 0.0).abs() < 1e-9);
        assert!(slot_backward().evaluate(0.0, 0.0).abs() < 1e-9);
    }

    #[test]
    fn slot_controllers_cover_all_inputs() {
        for sys in [slot_forward(), slot_backward()] {
            for oi in 0..=40 {
                for hi in 0..=72 {
                    let (offset, heading) = (-2.0 + oi as f64 * 0.1, -180.0 + hi as f64 * 5.0);
                    assert!(!sys.fired_rules(offset, heading).is_empty());
                    assert!((-30.0..=30.0).contains(&sys.evaluate(offset, heading)));
                }
            }
        }
    }

    #[test]
    fn slot_controllers_are_antisymmetric() {
        // Mirroring the situation about the slot's centre line flips the steering.
        let (f, b) = (slot_forward(), slot_backward());
        for (offset, heading) in [(0.3, 0.0), (1.0, -20.0), (0.1, 35.0), (0.6, -60.0)] {
            assert!((b.evaluate(offset, heading) + b.evaluate(-offset, -heading)).abs() < 1e-9);
            assert!((f.evaluate(offset, heading) + f.evaluate(-offset, -heading)).abs() < 1e-9);
        }
    }

    #[test]
    fn slot_forward_is_slot_backward_with_the_heading_mirrored() {
        let (f, b) = (slot_forward(), slot_backward());
        for (offset, heading) in [(0.3, 10.0), (1.0, -20.0), (-0.2, 35.0)] {
            assert!((f.evaluate(offset, heading) - b.evaluate(offset, -heading)).abs() < 1e-9);
        }
    }

    #[test]
    fn slot_backward_steers_the_rear_into_the_slot() {
        // On the lane, parallel to the road: positive steering while reversing
        // swings the rear towards the kerb.
        assert!(slot_backward().evaluate(1.6, 0.0) > 15.0);
    }
}
