use std::ops::{Add, Div, Mul, Neg, Sub};

/// A closed interval in canonical units.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Interval {
    pub lo: f64,
    pub hi: f64,
}

impl Interval {
    pub(crate) const fn point(x: f64) -> Self {
        Self { lo: x, hi: x }
    }

    pub(super) fn contains_zero(self) -> bool {
        self.lo <= 0.0 && self.hi >= 0.0
    }

    pub(crate) fn finite(self) -> bool {
        self.lo.is_finite() && self.hi.is_finite() && self.lo <= self.hi
    }

    pub(crate) fn hull(self, other: Self) -> Self {
        Self {
            lo: self.lo.min(other.lo),
            hi: self.hi.max(other.hi),
        }
    }

    pub(super) fn square(self) -> Self {
        let mut result = self * self;
        if self.contains_zero() {
            result.lo = 0.;
        }
        result
    }

    pub(crate) fn abs_max(self) -> f64 {
        self.lo.abs().max(self.hi.abs())
    }

    pub(super) fn sqrt(self) -> Self {
        Self {
            lo: self.lo.sqrt().next_down().max(0.0),
            hi: self.hi.sqrt().next_up(),
        }
    }

    pub(super) fn hypot(self, b: Self) -> Self {
        let abs_min = |x: Self| {
            if x.contains_zero() {
                0.0
            } else {
                x.lo.abs().min(x.hi.abs())
            }
        };
        let norm = |x: f64, y: f64| {
            let large = x.max(y);
            if large == 0.0 {
                return Self::point(0.0);
            }
            let ratio = Self::point(x.min(y)) / Self::point(large);
            Self::point(large) * (Self::point(1.0) + ratio.square()).sqrt()
        };
        Self {
            lo: norm(abs_min(self), abs_min(b)).lo.max(0.0),
            hi: norm(self.abs_max(), b.abs_max()).hi,
        }
    }

    pub(super) fn sin_cos(self) -> [Self; 2] {
        let full = Self { lo: -1.0, hi: 1.0 };
        let quarter = std::f64::consts::FRAC_PI_2;
        let turns = self
            / Self {
                lo: quarter,
                hi: quarter.next_up(),
            };
        if self.abs_max() >= 1e6 || turns.hi - turns.lo >= 4.0 {
            return [full; 2];
        }
        let [s, c] = trig(self.lo);
        let [t, d] = trig(self.hi);
        let (mut sin, mut cos) = (s.hull(t), c.hull(d));
        for k in turns.lo.ceil() as i32..=turns.hi.floor() as i32 {
            match k.rem_euclid(4) {
                0 => cos.hi = 1.0,
                1 => sin.hi = 1.0,
                2 => cos.lo = -1.0,
                _ => sin.lo = -1.0,
            }
        }
        let pi = std::f64::consts::PI;
        if self.lo >= 0. && self.hi <= pi {
            sin.lo = sin.lo.max(0.);
        }
        if self.hi <= 0. && self.lo >= -pi {
            sin.hi = sin.hi.min(0.);
        }
        [sin, cos]
    }

    /// The caller excludes the origin and the cut on the negative x axis.
    pub(super) fn atan2(self, x: Self) -> Self {
        direction(self.lo, x.lo)
            .hull(direction(self.hi, x.lo))
            .hull(direction(self.lo, x.hi))
            .hull(direction(self.hi, x.hi))
    }

    fn rounded(value: f64, residual: f64) -> Self {
        if !value.is_finite() {
            return Self::WHOLE;
        }
        Self {
            lo: if residual >= 0. {
                value
            } else {
                value.next_down()
            },
            hi: if residual <= 0. {
                value
            } else {
                value.next_up()
            },
        }
    }

    fn signed_corners(self, b: Self, op: fn(f64, f64) -> Self) -> Self {
        let mut product = op(self.lo, b.lo)
            .hull(op(self.lo, b.hi))
            .hull(op(self.hi, b.lo))
            .hull(op(self.hi, b.hi));
        if (self.lo >= 0. && b.lo >= 0.) || (self.hi <= 0. && b.hi <= 0.) {
            product.lo = product.lo.max(0.);
        }
        if (self.hi <= 0. && b.lo >= 0.) || (self.lo >= 0. && b.hi <= 0.) {
            product.hi = product.hi.min(0.);
        }
        product
    }

    const WHOLE: Self = Self {
        lo: f64::NEG_INFINITY,
        hi: f64::INFINITY,
    };
}

fn trig(x: f64) -> [Interval; 2] {
    crate::position::trig_at(x).map(|(lo, hi)| Interval { lo, hi })
}

/// Enclose the angle from its residual against the proposed direction.
/// For a positive dot product, |angle error| ≤ |cross / dot| in radians
/// within the same half-plane.
fn direction(y: f64, x: f64) -> Interval {
    let angle = y.atan2(x);
    let scale = Interval::point(y.abs().max(x.abs()));
    let (x, y) = (Interval::point(x) / scale, Interval::point(y) / scale);
    let [s, c] = trig(angle);
    let dot = x * c + y * s;
    if dot.lo <= 0.0 {
        return Interval::WHOLE;
    }
    let radius = ((y * c - x * s) / dot).abs_max();
    Interval::point(angle)
        + Interval {
            lo: -radius,
            hi: radius,
        }
}

impl Neg for Interval {
    type Output = Self;
    fn neg(self) -> Self {
        Self {
            lo: -self.hi,
            hi: -self.lo,
        }
    }
}

impl Add for Interval {
    type Output = Self;
    fn add(self, b: Self) -> Self {
        let sum = |x: f64, y: f64| {
            let v = x + y;
            let part = v - x;
            Self::rounded(v, (x - (v - part)) + (y - part))
        };
        Self {
            lo: sum(self.lo, b.lo).lo,
            hi: sum(self.hi, b.hi).hi,
        }
    }
}

impl Sub for Interval {
    type Output = Self;
    fn sub(self, b: Self) -> Self {
        self + -b
    }
}

impl Mul for Interval {
    type Output = Self;
    fn mul(self, b: Self) -> Self {
        self.signed_corners(b, |x, y| {
            let v = x * y;
            // Where the fused residual could underflow, round out both ways.
            if v.abs() < f64::MIN_POSITIVE / (f64::EPSILON * f64::EPSILON) && x != 0. && y != 0. {
                return Self {
                    lo: v.next_down(),
                    hi: v.next_up(),
                };
            }
            Self::rounded(v, x.mul_add(y, -v))
        })
    }
}

impl Div for Interval {
    type Output = Self;
    fn div(self, b: Self) -> Self {
        if b.contains_zero() {
            Self::WHOLE
        } else {
            self.signed_corners(b, |x, y| {
                let v = x / y;
                Self {
                    lo: v.next_down(),
                    hi: v.next_up(),
                }
            })
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn arithmetic_rounds_both_ends_out() {
        // 1/10 lies strictly between adjacent binary64 numbers.
        let tenth = Interval::point(1.0) / Interval::point(10.0);
        assert!(tenth.lo < 0.1 && tenth.hi >= 0.1);
        let x = Interval { lo: -1.0, hi: 2.0 };
        let product = x * Interval { lo: -3.0, hi: 1.0 };
        assert!(product.lo <= -6.0 && product.hi >= 3.0);
        let square = x.square();
        assert_eq!(square.lo, 0.0);
        assert!(square.hi >= 4.0 && square.hi <= 4.0 + 1e-14);
        let displaced = -x + Interval::point(2.0);
        assert!(displaced.lo <= 0.0 && displaced.hi >= 3.0);
    }
}
