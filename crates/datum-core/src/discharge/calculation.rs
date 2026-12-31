//! Arithmetic on the ranges that the individual measurements establish.

use super::{
    indeterminate_obligation, shown_between, trim, ObligationResult, Status, NEAR_BOUNDARY_EPSILON,
    PHYSICAL_RELATIVE_EPSILON,
};
use crate::ir::{Calculation, CompareOp, Measurement, Metric, Obligation, Term};

/// Bounds in canonical units, before applying the determinism band.
#[derive(Clone, Debug, PartialEq)]
pub struct Reading {
    pub name: String,
    pub metric: Metric,
    pub range: Option<[f64; 2]>,
    pub note: String,
}

#[derive(Clone, Debug, PartialEq)]
pub struct Computed {
    pub readings: Vec<Reading>,
    pub op: CompareOp,
    pub limit_range: Option<[f64; 2]>,
    pub basis: Option<crate::basis::Basis>,
    pub open: Option<crate::basis::OpenPoint>,
    /// Joint index and driver coordinate in mm or radians, as the source counts it.
    pub at: Option<(usize, f64)>,
}

pub(super) fn hull(a: Option<[f64; 2]>, b: Option<[f64; 2]>) -> Option<[f64; 2]> {
    let ([x, y], [u, v]) = (a?, b?);
    Some([x.min(u), y.max(v)])
}

impl Reading {
    pub(super) fn of(call: &Measurement, result: ObligationResult) -> Self {
        let range = result
            .range
            .filter(|&[lo, hi]| lo.is_finite() && lo >= 0. && hi >= lo);
        let note = if range.is_none() || result.detail.starts_with(';') {
            result.detail
        } else {
            String::new()
        };
        Self {
            name: call.name.clone(),
            metric: call.predicate.metric,
            range,
            note,
        }
    }

    pub(super) fn text(&self) -> String {
        let value = match self.range {
            Some([lo, hi]) if hi.is_infinite() => {
                format!("at least {}{}", trim(lo), self.metric.unit())
            }
            Some(range) => format!("{}{}", shown_between(range, trim), self.metric.unit()),
            None => "unknown".into(),
        };
        let mut text = format!("{} = {value}", self.name);
        if !self.note.is_empty() {
            text.push_str(&format!(" ({})", self.note.trim_start_matches("; ")));
        }
        text
    }

    fn quantity(&self) -> Band {
        let [lo, hi] = self.range.unwrap_or([0., f64::INFINITY]);
        let value = super::shown_as_one((lo, hi));
        let (low, high) = if self.metric.is_physical() {
            let factor = (1. - PHYSICAL_RELATIVE_EPSILON).next_down();
            (lo * factor, hi / factor)
        } else {
            (lo - NEAR_BOUNDARY_EPSILON, hi + NEAR_BOUNDARY_EPSILON)
        };
        Band {
            low: low.next_down().max(0.),
            high: high.next_up(),
            value,
        }
    }
}

#[derive(Clone, Copy, Debug)]
struct Band {
    low: f64,
    high: f64,
    /// For display only, where the measured values can each be told as one number.
    value: Option<f64>,
}

impl Band {
    fn number(v: f64) -> Self {
        Self {
            low: v,
            high: v,
            value: Some(v),
        }
    }

    fn sign(self) -> Option<bool> {
        if self.low >= 0. {
            Some(true)
        } else if self.high <= 0. {
            Some(false)
        } else {
            None
        }
    }

    fn apply(self, op: Term, rhs: Self) -> Result<Self, &'static str> {
        if op == Term::Div && rhs.low <= 0. && rhs.high >= 0. {
            return Err("the divisor's range includes zero");
        }
        let zero = |x: Self| x.low == 0. && x.high == 0.;
        if op == Term::Mul && (zero(self) || zero(rhs)) || op == Term::Div && zero(self) {
            return Ok(Self {
                low: 0.,
                high: 0.,
                value: Some(0.),
            });
        }
        let operation: fn(f64, f64) -> f64 = match op {
            Term::Add => |a, b| a + b,
            Term::Sub => |a, b| a - b,
            Term::Mul => |a, b| if a == 0. || b == 0. { 0. } else { a * b },
            Term::Div => |a, b| a / b,
            _ => return Err("unknown arithmetic operation"),
        };
        let mut low = f64::INFINITY;
        let mut high = f64::NEG_INFINITY;
        for a in [self.low, self.high] {
            for b in [rhs.low, rhs.high] {
                let v = operation(a, b);
                if !v.is_nan() {
                    low = low.min(v);
                    high = high.max(v);
                }
            }
        }
        if low > high {
            return Err("the calculation has no finite bound");
        }
        let value = self.value.zip(rhs.value).map(|(a, b)| operation(a, b));
        if value.is_some_and(|v| !v.is_finite()) {
            return Err("the calculation is outside the number range");
        }
        Ok(Self {
            low: low.next_down(),
            high: high.next_up(),
            value,
        })
    }

    fn compare(self, op: CompareOp, rhs: Self) -> Status {
        use CompareOp::*;
        let (a, b) = if matches!(op, Gt | Ge) {
            (rhs, self)
        } else {
            (self, rhs)
        };
        let disjoint = a.high < b.low || a.low > b.high;
        let (pass, fail) = match op {
            Eq => (
                a.low == a.high && a.low == b.low && b.low == b.high,
                disjoint,
            ),
            Lt | Gt => (a.high < b.low, a.low >= b.high),
            Le | Ge => (a.high <= b.low, a.low > b.high),
        };
        if pass {
            Status::Pass
        } else if fail {
            Status::Fail
        } else {
            Status::Indeterminate
        }
    }

    fn text(self) -> String {
        match self.value {
            Some(v) => trim(v),
            None => format!("[{}, {}]", trim(self.low), trim(self.high)),
        }
    }
}

fn evaluate(terms: &[Term], readings: &[Reading]) -> Result<Band, &'static str> {
    let mut stack = Vec::new();
    let missing = "missing operand in the measured calculation";
    for &term in terms {
        let next = match term {
            Term::Call(i) => readings.get(i).ok_or(missing)?.quantity(),
            Term::Number(v) if v.is_finite() => Band::number(v),
            Term::Number(_) => return Err("a constant is outside the number range"),
            _ => {
                let rhs = stack.pop().ok_or(missing)?;
                let lhs: Band = stack.pop().ok_or(missing)?;
                lhs.apply(term, rhs)?
            }
        };
        stack.push(next);
    }
    match stack.as_slice() {
        [one] => Ok(*one),
        _ => Err(missing),
    }
}

impl Measurement {
    /// Which direction of a comparison each call has to satisfy, for choosing its geometry.
    /// A measurement is nonnegative. Subtraction and a negative factor reverse the direction.
    pub(crate) fn orient(calls: &mut [Self], terms: &[Term], op: CompareOp, known: &[Reading]) {
        use Term::*;
        let mut stack: Vec<(usize, Option<Band>)> = Vec::new();
        let mut children = vec![None; terms.len()];
        for (i, &term) in terms.iter().enumerate() {
            let band = match term {
                Number(n) => Some(Band::number(n)),
                Call(k) => Some(known.get(k).map(Reading::quantity).unwrap_or(Band {
                    low: 0.,
                    high: f64::INFINITY,
                    value: None,
                })),
                _ => {
                    let (Some((b, right)), Some((a, left))) = (stack.pop(), stack.pop()) else {
                        return;
                    };
                    children[i] = Some((
                        (a, left.and_then(Band::sign)),
                        (b, right.and_then(Band::sign)),
                    ));
                    left.zip(right).and_then(|(l, r)| l.apply(term, r).ok())
                }
            };
            stack.push((i, band));
        }
        let mut direction = vec![op; terms.len()];
        for (i, &term) in terms.iter().enumerate().rev() {
            let op = direction[i];
            if let Call(k) = term {
                if let Some(call) = calls.get_mut(k) {
                    call.predicate.op = op;
                }
            } else if let Some(((a, x), (b, y))) = children[i] {
                let by = |sign| match sign {
                    Some(true) => op,
                    Some(false) => op.flipped(),
                    None => CompareOp::Eq,
                };
                direction[a] = if matches!(term, Mul | Div) { by(y) } else { op };
                direction[b] = match term {
                    Sub => op.flipped(),
                    Mul => by(x),
                    Div => by(x).flipped(),
                    _ => op,
                };
            }
        }
    }
}

impl Calculation {
    pub(super) fn needs_sign(&self, p: &crate::ir::ObligationPredicate) -> bool {
        self.op != CompareOp::Eq && p.op == CompareOp::Eq && !p.metric.is_physical()
    }

    /// The limit in a single measurement's own units, including a scaled physical property.
    pub(super) fn single_limit(&self) -> Option<f64> {
        let [call] = self.calls.as_slice() else {
            return None;
        };
        let (terms, limit) = match (&self.left[..], &self.right[..]) {
            (terms, [Term::Number(v)]) | ([Term::Number(v)], terms) => (terms, *v),
            _ => return None,
        };
        if matches!(terms, [Term::Call(0)]) {
            return Some(limit);
        }
        if !call.predicate.metric.is_physical() {
            return None;
        }
        let mut factors = terms.to_vec();
        for (i, factor) in factors.iter_mut().enumerate() {
            match *factor {
                Term::Call(0) => *factor = Term::Number(1.),
                Term::Mul | Term::Number(_) => {}
                Term::Div if matches!(terms.get(i.checked_sub(1)?), Some(Term::Number(_))) => {}
                _ => return None,
            }
        }
        let scale = evaluate(&factors, &[]).ok()?.value?;
        (scale != 0. && (limit / scale).is_finite()).then(|| limit / scale)
    }

    pub(super) fn gap_limit(&self) -> Option<(CompareOp, f64)> {
        let [call] = self.calls.as_slice() else {
            return None;
        };
        if call.predicate.metric != Metric::Clearance {
            return None;
        }
        Some((call.predicate.op, self.single_limit()?))
    }

    pub(super) fn evaluate(
        &self,
        obligation: &Obligation,
        readings: Vec<Reading>,
    ) -> ObligationResult {
        let mut r = indeterminate_obligation(obligation, "");
        let values = readings
            .iter()
            .map(Reading::text)
            .collect::<Vec<_>>()
            .join(", ");
        let op = self.op;
        let mut limit_range = None;
        match (
            evaluate(&self.left, &readings),
            evaluate(&self.right, &readings),
        ) {
            (Ok(lhs), Ok(rhs)) => {
                r.status = lhs.compare(op, rhs);
                r.range = Some([lhs.low, lhs.high]);
                limit_range = Some([rhs.low, rhs.high]);
                r.measured = lhs.value;
                r.threshold = rhs.value;
                let why = if r.status == Status::Indeterminate {
                    " (the measurement bands overlap)"
                } else {
                    ""
                };
                r.detail = format!(
                    "{values}, result {} {} {}{why}",
                    lhs.text(),
                    op.symbol(),
                    rhs.text()
                );
            }
            (Err(why), _) | (_, Err(why)) => {
                r.detail = format!("{values}, result indeterminate ({why})")
            }
        }
        r.computed = Some(Box::new(Computed {
            readings,
            op,
            limit_range,
            basis: None,
            open: None,
            at: None,
        }));
        r
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn calculation_measured_factor_selects_the_same_view() {
        let c = crate::pipeline::compile(
            "fn main() {
            process fdm;
            let a=box(2mm,2mm,2mm);
            let wall=move(box(40mm,5mm,30mm),5mm,0mm,0mm);
            let mm3=1mm * 1mm * 1mm;
            obligation(clearance(a,wall) * (volume(wall)/mm3 - 5999) >= 1mm,fdm);
            emit union(a,wall);
        }",
        );
        let d = c.design.expect("design");
        let calc = d.obligations[0].calculation.as_ref().expect("calculation");
        let mut calls = calc.calls.clone();
        assert!(calc.needs_sign(&calls[0].predicate));
        // 40 x 5 x 30 = 6000. Subtracting 5999 still leaves a positive multiplier.
        let readings = calls
            .iter()
            .map(|m| Reading {
                name: m.name.clone(),
                metric: m.predicate.metric,
                range: (m.predicate.metric == Metric::Volume).then_some([6000.; 2]),
                note: String::new(),
            })
            .collect::<Vec<_>>();
        Measurement::orient(&mut calls, &calc.left, calc.op, &readings);
        assert!(super::super::on_view(&calls[0].predicate));
    }

    #[test]
    fn calculation_outward_rounding_and_unknowns() {
        let n = |v| Band {
            low: v,
            high: v,
            value: Some(v),
        };
        // At 2^53 the next float is 2 away. The exact sum is between those two.
        let x = 9_007_199_254_740_992.;
        let sum = n(x).apply(Term::Add, n(1.)).expect("sum");
        assert!(sum.low <= x && sum.high >= x + 2.);
        let unknown = Band {
            low: 0.,
            high: f64::INFINITY,
            value: None,
        };
        assert_eq!(
            n(0.)
                .apply(Term::Mul, unknown)
                .expect("product")
                .compare(CompareOp::Eq, n(0.)),
            Status::Pass
        );
        assert!(n(0.).apply(Term::Div, unknown).is_err());
    }
}
