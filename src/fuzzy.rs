//! Minimal Mamdani fuzzy inference engine.
//!
//! AND = minimum, implication = minimum (clipping), aggregation = maximum,
//! defuzzification = Center of Area (requirement C-04).

/// Trapezoidal membership function with breakpoints `a <= b <= c <= d`:
/// 0 at `a`, 1 from `b` to `c`, 0 at `d`. A triangle has `b == c`.
/// `a == b` or `c == d` gives a shoulder (membership 1 right up to that edge).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Membership {
    pub a: f64,
    pub b: f64,
    pub c: f64,
    pub d: f64,
}

impl Membership {
    pub const fn trapezoid(a: f64, b: f64, c: f64, d: f64) -> Self {
        Self { a, b, c, d }
    }

    pub const fn triangle(a: f64, b: f64, c: f64) -> Self {
        Self { a, b, c: b, d: c }
    }

    /// Degree of membership of `x`, in 0..=1.
    pub fn degree(&self, x: f64) -> f64 {
        if x < self.a || x > self.d {
            0.0
        } else if x < self.b {
            (x - self.a) / (self.b - self.a)
        } else if x <= self.c {
            1.0
        } else {
            (self.d - x) / (self.d - self.c)
        }
    }
}

/// A named linguistic term of a variable.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Term {
    pub name: &'static str,
    pub mf: Membership,
}

/// A linguistic variable: a range and its terms.
#[derive(Debug, Clone, PartialEq)]
pub struct Variable {
    pub name: &'static str,
    pub min: f64,
    pub max: f64,
    pub terms: Vec<Term>,
}

impl Variable {
    /// Clamp a crisp value into the variable's range.
    pub fn clamp(&self, x: f64) -> f64 {
        x.clamp(self.min, self.max)
    }

    /// Membership degree of `x` (clamped to the range) in every term.
    pub fn fuzzify(&self, x: f64) -> Vec<f64> {
        let x = self.clamp(x);
        self.terms.iter().map(|t| t.mf.degree(x)).collect()
    }
}

/// `IF input0 IS a AND input1 IS b THEN output IS consequent` (term indices).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Rule {
    pub antecedents: [usize; 2],
    pub consequent: usize,
}

/// A rule that fired for a given input, with its weight (truth value).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct FiredRule {
    /// 1-based rule number, as in the specification.
    pub number: usize,
    pub weight: f64,
}

/// Two-input, one-output fuzzy system.
#[derive(Debug, Clone, PartialEq)]
pub struct FuzzySystem {
    pub inputs: [Variable; 2],
    pub output: Variable,
    pub rules: Vec<Rule>,
}

/// Number of intervals used to integrate the aggregated output set.
const COA_INTERVALS: usize = 600;

impl FuzzySystem {
    /// Build a system whose rule base is a full table:
    /// `table[i][j]` is the output term for `input0 IS term i AND input1 IS term j`.
    /// Rules are numbered row by row, matching the specification.
    pub fn from_table(inputs: [Variable; 2], output: Variable, table: &[&[usize]]) -> Self {
        assert_eq!(
            table.len(),
            inputs[0].terms.len(),
            "one row per term of input 0"
        );
        let mut rules = Vec::new();
        for (i, row) in table.iter().enumerate() {
            assert_eq!(
                row.len(),
                inputs[1].terms.len(),
                "one column per term of input 1"
            );
            for (j, &consequent) in row.iter().enumerate() {
                assert!(consequent < output.terms.len(), "unknown output term");
                rules.push(Rule {
                    antecedents: [i, j],
                    consequent,
                });
            }
        }
        Self {
            inputs,
            output,
            rules,
        }
    }

    /// Weight of every rule for the given crisp inputs (AND = minimum).
    fn weights(&self, x0: f64, x1: f64) -> Vec<f64> {
        let m0 = self.inputs[0].fuzzify(x0);
        let m1 = self.inputs[1].fuzzify(x1);
        self.rules
            .iter()
            .map(|r| m0[r.antecedents[0]].min(m1[r.antecedents[1]]))
            .collect()
    }

    /// Rules with a non-zero weight for the given inputs.
    pub fn fired_rules(&self, x0: f64, x1: f64) -> Vec<FiredRule> {
        self.weights(x0, x1)
            .into_iter()
            .enumerate()
            .filter(|&(_, w)| w > 0.0)
            .map(|(i, weight)| FiredRule {
                number: i + 1,
                weight,
            })
            .collect()
    }

    /// Crisp output for the given crisp inputs.
    ///
    /// Returns 0 if no rule fires.
    pub fn evaluate(&self, x0: f64, x1: f64) -> f64 {
        // Aggregate per output term: the clipping level is the strongest rule.
        let mut level = vec![0.0_f64; self.output.terms.len()];
        for (rule, w) in self.rules.iter().zip(self.weights(x0, x1)) {
            level[rule.consequent] = level[rule.consequent].max(w);
        }

        let aggregated = |x: f64| {
            self.output
                .terms
                .iter()
                .zip(&level)
                .map(|(t, &l)| t.mf.degree(x).min(l))
                .fold(0.0, f64::max)
        };

        // Center of Area by the trapezoidal rule over the output range.
        let (min, max) = (self.output.min, self.output.max);
        let h = (max - min) / COA_INTERVALS as f64;
        let (mut area, mut moment) = (0.0, 0.0);
        for i in 0..=COA_INTERVALS {
            let x = min + h * i as f64;
            let w = if i == 0 || i == COA_INTERVALS {
                0.5
            } else {
                1.0
            };
            let mu = aggregated(x) * w;
            area += mu;
            moment += mu * x;
        }
        if area > 0.0 {
            moment / area
        } else {
            0.0
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn triangle_degrees() {
        let t = Membership::triangle(3.0, 4.0, 5.0);
        assert_eq!(t.degree(2.9), 0.0);
        assert_eq!(t.degree(3.0), 0.0);
        assert!((t.degree(3.5) - 0.5).abs() < 1e-12);
        assert_eq!(t.degree(4.0), 1.0);
        assert!((t.degree(4.75) - 0.25).abs() < 1e-12);
        assert_eq!(t.degree(5.0), 0.0);
    }

    #[test]
    fn shoulders_are_one_at_the_edge() {
        let left = Membership::trapezoid(0.0, 0.0, 1.0, 4.0);
        assert_eq!(left.degree(0.0), 1.0);
        assert_eq!(left.degree(1.0), 1.0);
        assert!((left.degree(2.5) - 0.5).abs() < 1e-12);
        let right = Membership::trapezoid(6.0, 9.0, 10.0, 10.0);
        assert_eq!(right.degree(10.0), 1.0);
        assert_eq!(right.degree(6.0), 0.0);
    }

    #[test]
    fn inputs_are_clamped_to_the_range() {
        let v = Variable {
            name: "v",
            min: 0.0,
            max: 10.0,
            terms: vec![Term {
                name: "left",
                mf: Membership::trapezoid(0.0, 0.0, 1.0, 4.0),
            }],
        };
        assert_eq!(v.fuzzify(-3.0), vec![1.0]);
    }

    #[test]
    fn single_symmetric_term_defuzzifies_to_its_centre() {
        let input = |name| Variable {
            name,
            min: 0.0,
            max: 1.0,
            terms: vec![Term {
                name: "any",
                mf: Membership::trapezoid(0.0, 0.0, 1.0, 1.0),
            }],
        };
        let output = Variable {
            name: "out",
            min: -10.0,
            max: 10.0,
            terms: vec![Term {
                name: "mid",
                mf: Membership::triangle(2.0, 4.0, 6.0),
            }],
        };
        let sys = FuzzySystem::from_table([input("a"), input("b")], output, &[&[0]]);
        assert!((sys.evaluate(0.5, 0.5) - 4.0).abs() < 1e-9);
    }
}
