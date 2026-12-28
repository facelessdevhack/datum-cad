//! Requirements about the place of a part: one `point_distance`, `frame_angle` or `backtrack`
//! against a constant.

use super::*;
use crate::ir::{DriveAt, PositionId, PositionSpec};

pub(super) fn is_word(name: &str) -> bool {
    matches!(name, "point_distance" | "frame_angle" | "backtrack")
}

const ONE_WORD: &str = "a position requirement compares one `point_distance`, `frame_angle` or \
     `backtrack` with a constant: a Length, for `frame_angle` an Angle";

/// A place as the source writes it, one that is made on the spot by the face it stands for.
fn place_name(e: &Expr) -> String {
    match e {
        Expr::Call { callee, args, .. } => match (callee.as_ref(), args.first()) {
            (Expr::Ident { name, .. }, Some(face)) if name == "provide" => {
                describe_expr(&face.value)
            }
            _ => describe_expr(e),
        },
        _ => describe_expr(e),
    }
}

/// The word, its arguments and place, the comparison, and what it is compared with.
type Compared<'e> = (&'e str, &'e [Arg], Span, CompareOp, &'e Expr);

impl Evaluator<'_> {
    /// (A user's own function of that name wins in the entry module.)
    pub(super) fn is_position_word(&self, name: &str) -> bool {
        is_word(name) && (!self.module.is_empty() || !self.fns.contains_key(name))
    }

    pub(super) fn normalize_position(
        &mut self,
        pred: &Expr,
        scope: &mut Scope,
    ) -> EvalOut<ObligationPredicate> {
        let Some((name, args, span, op, threshold)) = self.one_word(pred) else {
            self.fatal(ONE_WORD, pred.span(), "E0313");
            return Err(Abort);
        };
        let back = name == "backtrack";
        if op == CompareOp::Eq {
            let message = "a solved position is never exact: write `<=` and a tolerance";
            self.fatal(message, pred.span(), "E0313");
            return Err(Abort);
        }
        if back && matches!(op, CompareOp::Ge | CompareOp::Gt) {
            let message = "`backtrack` is compared with `<=` or `<`";
            self.fatal(message, pred.span(), "E0313");
            return Err(Abort);
        }
        use crate::units::Dimension;
        let dim = if name == "frame_angle" {
            Dimension::Angle
        } else {
            Dimension::Length
        };
        let threshold = self.obligation_constant(threshold, scope)?;
        let Some(threshold) = threshold.filter(|q| q.dim == dim && q.value.is_finite()) else {
            self.fatal(ONE_WORD, pred.span(), "E0313");
            return Err(Abort);
        };
        let places = if back { 3 } else { 2 };
        let mut on = Vec::with_capacity(places);
        let mut names = Vec::with_capacity(places);
        let mut at = Vec::new();
        for (i, a) in args.iter().enumerate() {
            let value = self.eval_expr(&a.value, scope)?;
            let span = a.value.span();
            if i < places {
                names.push(place_name(&a.value));
                on.push(self.position_place(name, (&value, span), names.last())?);
            } else {
                at.push(self.drive_at((&value, span))?);
            }
        }
        let (&[a, b, ..], point) = (on.as_slice(), on.get(2).copied()) else {
            self.fatal(ONE_WORD, pred.span(), "E0313");
            return Err(Abort);
        };
        let shape = |i: usize| self.design.interfaces[i].face.shape;
        let (sa, sb) = (shape(a), shape(b));
        self.spend(span)?;
        let id = PositionId(self.design.positions.len());
        self.design.positions.push(PositionSpec {
            places: [a, b],
            point,
            at,
            names,
            span,
        });
        Ok(ObligationPredicate {
            metric: match name {
                "point_distance" => Metric::PointDistance(id),
                "frame_angle" => Metric::FrameAngle(id),
                _ => Metric::Backtrack(id),
            },
            a: sa,
            b: sb,
            op,
            threshold,
            span: pred.span(),
            reference: None,
        })
    }

    /// The one word on one side of the comparison, with the other side.
    fn one_word<'e>(&self, pred: &'e Expr) -> Option<Compared<'e>> {
        let Expr::Binary { op, lhs, rhs, .. } = pred else {
            return None;
        };
        let (here, there) = match op {
            BinOp::Ge => (CompareOp::Ge, CompareOp::Le),
            BinOp::Gt => (CompareOp::Gt, CompareOp::Lt),
            BinOp::Le => (CompareOp::Le, CompareOp::Ge),
            BinOp::Lt => (CompareOp::Lt, CompareOp::Gt),
            BinOp::Eq => (CompareOp::Eq, CompareOp::Eq),
            _ => return None,
        };
        [(lhs, rhs, here), (rhs, lhs, there)]
            .into_iter()
            .find_map(|(word, limit, op)| {
                let Expr::Call { callee, args, span } = word.as_ref() else {
                    return None;
                };
                let Expr::Ident { name, .. } = callee.as_ref() else {
                    return None;
                };
                let alone = !mentions_call(limit, |n| self.is_position_word(n), true);
                (self.is_position_word(name) && alone && !args.iter().any(Arg::is_named))
                    .then_some((name.as_str(), args.as_slice(), *span, op, limit.as_ref()))
            })
    }

    fn position_place(
        &mut self,
        word: &str,
        (value, span): (&Value, Span),
        name: Option<&String>,
    ) -> EvalOut<usize> {
        if let Value::Interface(i) = value {
            let of = self.design.interfaces.get(*i);
            if of.is_some_and(|i| i.frame.is_some()) {
                return Ok(*i);
            }
        }
        let name = name.map_or("it", String::as_str);
        self.fatal(
            format!(
                "`{name}` has no place of its own: `{word}` needs `provide(face, signature, \
                 locator)` on the finished part"
            ),
            span,
            "E0787",
        );
        Err(Abort)
    }

    /// The side that a `rail_along` between `track` and `carriage` has on the track.
    fn path_side(&self, track: ShapeId, carriage: usize) -> Option<usize> {
        self.design.connectors.iter().find_map(|c| {
            let joint = self.design.mech_joints.get(c.kind.mech_joint()?)?;
            let crate::ir::MechKind::PathRail { rail } = joint.kind else {
                return None;
            };
            let rail = self.design.path_rails.get(rail)?;
            (rail.track == track && c.b == carriage).then_some(c.a)
        })
    }

    fn drive_at(&mut self, (value, span): (&Value, Span)) -> EvalOut<DriveAt> {
        if let Value::Tuple(of) = value {
            if let [a, Value::Interface(b), Value::Number(value, _)] = of.as_slice() {
                let first = match a {
                    Value::Interface(a) => Some(*a),
                    a => a.as_shape().and_then(|t| self.path_side(t, *b)),
                };
                if let Some(a) = first {
                    return Ok(DriveAt {
                        sides: [a, *b],
                        value: *value,
                        span,
                    });
                }
            }
        }
        self.fatal(
            "a drive position names the two sides of a joint as they are given to it: what \
             `provide(...)` returned for each, then where the joint stands",
            span,
            "E0788",
        );
        Err(Abort)
    }
}
