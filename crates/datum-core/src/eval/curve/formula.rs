use super::interval::Interval;
use crate::param::{ExprError, ExprId, Func, Node};
use crate::units::{Quantity, ASIN_ACOS_SLACK, TAN_POLE_EPS};

/// Value and signed derivative in canonical output units and output per input unit.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(super) struct Dual {
    pub value: Interval,
    pub slope: Interval,
}

#[derive(Clone, Debug, PartialEq)]
pub(super) enum Formula {
    Shared(Node),
    Atan2(ExprId, ExprId),
    Hypot(ExprId, ExprId),
}

impl Formula {
    pub(super) fn value(&self, x: f64, values: &[Quantity]) -> Result<Quantity, ExprError> {
        let arg = |i: &ExprId| {
            values
                .get(i.index())
                .copied()
                .ok_or(ExprError::UnknownNode(*i))
        };
        match self {
            Self::Shared(n) => n.compute(|_, dim| Some(Quantity::new(x, dim)), arg),
            Self::Atan2(a, b) | Self::Hypot(a, b) => {
                let name = if matches!(self, Self::Atan2(..)) {
                    "atan2"
                } else {
                    "hypot"
                };
                crate::param::expr::apply_call(name, &[arg(a)?, arg(b)?])
            }
        }
    }

    pub(super) fn bounds(&self, x: Interval, ranges: &[Dual]) -> Result<Dual, &'static str> {
        let get = |i: &ExprId| {
            ranges
                .get(i.index())
                .copied()
                .ok_or("missing curve operand")
        };
        let b = match self {
            Self::Atan2(y, x) => get(y)?.atan2(get(x)?)?,
            Self::Hypot(a, b) => get(a)?.hypot(get(b)?),
            Self::Shared(n) => match n {
                Node::Param { .. } => Dual {
                    value: x,
                    slope: Interval::point(1.0),
                },
                Node::Const(q) => Dual {
                    value: Interval::point(q.value),
                    slope: Interval::point(0.0),
                },
                Node::Neg(a) => {
                    let a = get(a)?;
                    Dual {
                        value: -a.value,
                        slope: -a.slope,
                    }
                }
                Node::Add(a, b) | Node::Sub(a, b) => {
                    let (a, b) = (get(a)?, get(b)?);
                    if matches!(n, Node::Add(..)) {
                        Dual {
                            value: a.value + b.value,
                            slope: a.slope + b.slope,
                        }
                    } else {
                        Dual {
                            value: a.value - b.value,
                            slope: a.slope - b.slope,
                        }
                    }
                }
                Node::Mul(i, j) => {
                    let (a, b) = (get(i)?, get(j)?);
                    Dual {
                        value: if i == j {
                            a.value.square()
                        } else {
                            a.value * b.value
                        },
                        slope: a.slope * b.value + a.value * b.slope,
                    }
                }
                Node::Div(i, j) => {
                    let (a, b) = (get(i)?, get(j)?);
                    if b.value.contains_zero() {
                        return Err("divisor may be zero");
                    }
                    let value = a.value / b.value;
                    Dual {
                        value,
                        slope: (a.slope - value * b.slope) / b.value,
                    }
                }
                Node::Call { func, args } => match args.as_slice() {
                    [i] => get(i)?.unary(*func)?,
                    [i, j] => get(i)?.extreme(get(j)?, *func),
                    _ => return Err("wrong operand count in curve"),
                },
            },
        };
        if !b.value.finite() {
            Err("curve value has no finite bound")
        } else if !b.slope.finite() {
            Err("curve slope has no finite bound")
        } else {
            Ok(b)
        }
    }
}

impl Dual {
    fn unary(self, f: Func) -> Result<Self, &'static str> {
        let x = self.value;
        let one = Interval::point(1.0);
        let (value, factor) = match f {
            Func::Sin | Func::Cos | Func::Tan => {
                let [s, c] = x.sin_cos();
                match f {
                    Func::Sin => (s, c),
                    Func::Cos => (c, -s),
                    _ => {
                        if c.lo < TAN_POLE_EPS && c.hi > -TAN_POLE_EPS {
                            return Err("tan may reach a pole");
                        }
                        (s / c, one / c.square())
                    }
                }
            }
            Func::Asin | Func::Acos => {
                if x.abs_max() > 1.0 + ASIN_ACOS_SLACK {
                    return Err("asin or acos may be outside [-1, 1]");
                }
                let clamped = Interval {
                    lo: x.lo.clamp(-1.0, 1.0),
                    hi: x.hi.clamp(-1.0, 1.0),
                };
                let adjacent = one - clamped.square();
                if adjacent.lo <= 0.0 {
                    return Err("unbounded slope of asin or acos at ±1");
                }
                let side = adjacent.sqrt();
                if f == Func::Asin {
                    (clamped.atan2(side), one / side)
                } else {
                    (side.atan2(clamped), -one / side)
                }
            }
            Func::Sqrt => {
                if x.lo < 0.0 {
                    return Err("sqrt may have a negative argument");
                }
                if x.lo == 0.0 {
                    return Err("unbounded slope of sqrt at zero");
                }
                let y = x.sqrt();
                (y, Interval::point(0.5) / y)
            }
            _ => return Err("expected a unary math function"),
        };
        Ok(Self {
            value,
            slope: factor * self.slope,
        })
    }

    fn extreme(self, b: Self, f: Func) -> Self {
        let (a, b) = if self.value.lo > b.value.lo {
            (b, self)
        } else {
            (self, b)
        };
        let min = f == Func::Min;
        if a.value.hi < b.value.lo {
            return if min { a } else { b };
        }
        let pick = if min { f64::min } else { f64::max };
        Self {
            value: Interval {
                lo: pick(a.value.lo, b.value.lo),
                hi: pick(a.value.hi, b.value.hi),
            },
            slope: a.slope.hull(b.slope),
        }
    }

    fn hypot(self, b: Self) -> Self {
        let value = self.value.hypot(b.value);
        let slope = if value.contains_zero() {
            let r = self.slope.hypot(b.slope).hi;
            Interval { lo: -r, hi: r }
        } else {
            (self.value / value) * self.slope + (b.value / value) * b.slope
        };
        Self { value, slope }
    }

    fn atan2(self, x: Self) -> Result<Self, &'static str> {
        let y = self;
        if y.value.contains_zero() && x.value.lo <= 0.0 {
            return Err("atan2 may reach the origin or jump across the negative x axis");
        }
        let radius = x.value.hypot(y.value);
        let slope = ((x.value / radius) * y.slope - (y.value / radius) * x.slope) / radius;
        Ok(Self {
            value: y.value.atan2(x.value),
            slope,
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::units::Dimension;

    #[test]
    fn arithmetic_expression_at_a_point_and_over_an_interval() {
        let x = Formula::Shared(Node::Param {
            name: "x".into(),
            dim: Dimension::Length,
        });
        let two = Formula::Shared(Node::Const(Quantity::count(2.0)));
        let mul = Formula::Shared(Node::Mul(ExprId(0), ExprId(1)));
        let mut values = Vec::new();
        let mut bounds = Vec::new();
        for f in [x, two, mul] {
            values.push(f.value(1.25, &values).expect("point"));
            bounds.push(
                f.bounds(Interval { lo: 1.0, hi: 3.0 }, &bounds)
                    .expect("bounds"),
            );
        }
        assert_eq!(values[2], Quantity::mm(2.5));
        assert!(bounds[2].value.lo <= 2.0 && bounds[2].value.hi >= 6.0);
        assert!(bounds[2].slope.lo <= 2.0 && bounds[2].slope.hi >= 2.0);
        assert!(bounds[2].slope.hi < 2.00001);
    }

    #[test]
    fn cosine_covers_the_turn_and_both_slope_signs() {
        let c = Formula::Shared(Node::Call {
            func: crate::param::Func::Cos,
            args: vec![ExprId(0)],
        });
        let x = Interval {
            lo: 0.0,
            hi: std::f64::consts::TAU,
        };
        let b = c
            .bounds(
                x,
                &[Dual {
                    value: x,
                    slope: Interval::point(1.0),
                }],
            )
            .expect("cos");
        assert!(b.value.lo <= -1.0 && b.value.hi >= 1.0);
        assert!(b.slope.lo <= -1.0 && b.slope.hi >= 1.0);
    }
}
