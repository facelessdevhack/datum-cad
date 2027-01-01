use super::*;
use crate::ir::MotionRef;
use crate::mechanism::couple::{Couple, Law};
use crate::units::Dimension;

impl Evaluator<'_> {
    pub(super) fn finish_couples(&mut self) -> EvalOut<()> {
        let Some(first) = self.design.couples.first() else {
            return Ok(());
        };
        let n = self.design.couples.len() as u64;
        self.spend_n(n * u64::from(n.ilog2() + 1), first.span)?;
        if let Err(d) = crate::mechanism::couple::order(&mut self.design, &mut self.fuel) {
            self.diagnostics.push(d);
            self.aborted = true;
            return Err(Abort);
        }
        Ok(())
    }

    fn motion_arg(&mut self, (v, at): &(Value, Span)) -> EvalOut<MotionRef> {
        match v {
            Value::JointRef(j) => self.joint_motion_ref(*j, None, *at),
            Value::MotionRef(m) => Ok(*m),
            _ => {
                self.fatal("`couple` needs a joint or motion", *at, "E0645");
                Err(Abort)
            }
        }
    }

    pub(super) fn eval_couple(
        &mut self,
        args: &[Arg],
        span: Span,
        scope: &mut Scope,
    ) -> EvalOut<Value> {
        let argv = self.eval_positional_args("couple", args, scope)?;
        let [a, b, (law, at)] = argv.as_slice() else {
            self.fatal(
                "`couple` needs two motions and a ratio, table or function",
                span,
                "E0645",
            );
            return Err(Abort);
        };
        let leader = self.motion_arg(a)?;
        let follower = self.motion_arg(b)?;
        let angles =
            [leader, follower].map(|m| self.design.mech_joints[m.joint].kind.angular(m.component));
        let [x, y] = angles.map(|turns| {
            if turns {
                Dimension::Angle
            } else {
                Dimension::Length
            }
        });
        let units = |me: &mut Self| {
            let (x, y) = (x.type_name(), y.type_name());
            me.fatal(
                format!("`couple` needs {y}/{x} or a table of ({x}, {y}) points"),
                *at,
                "E0645",
            );
            Abort
        };
        let law = match law {
            Value::Number(q, _)
                if Some(q.dim) == y.combine_div(x) || x == y && q.dim.is_scalar_like() =>
            {
                Law::Ratio(q.value)
            }
            Value::Function(_) => {
                let curve = self.curve_argument(law, *at, Some((x, y))).map_err(|d| {
                    self.diagnostics.push(d);
                    self.aborted = true;
                    Abort
                })?;
                Law::Formula(std::sync::Arc::new(curve))
            }
            Value::List(items) => {
                self.spend_n(items.len() as u64, *at)?;
                let mut points = Vec::with_capacity(items.len());
                for item in items {
                    let Value::Tuple(point) = item else {
                        return Err(units(self));
                    };
                    let [Value::Number(a, _), Value::Number(b, _)] = point.as_slice() else {
                        return Err(units(self));
                    };
                    if (a.dim, b.dim) != (x, y) {
                        return Err(units(self));
                    }
                    points.push((a.value, b.value));
                }
                Law::Table(points)
            }
            _ => return Err(units(self)),
        };
        let names = [0, 1].map(|i| {
            args.get(i).map_or_else(
                || format!("motion {}", i + 1),
                |arg| describe_expr(&arg.value),
            )
        });
        self.design.couples.push(Couple {
            leader,
            follower,
            law,
            names,
            span,
        });
        Ok(Value::Unit)
    }
}
