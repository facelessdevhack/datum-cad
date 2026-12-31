//! An owned expression for a numeric design function. Inputs and outputs are in
//! canonical units. Point evaluation and interval evaluation share one graph.

use super::{dimension_of_type, Abort, CmpOp, Cond, EvalOut, Evaluator, Scope, Value};
use crate::ast::{BinOp, Expr, FnDecl, Program};
use crate::diag::Diagnostic;
use crate::param::{ExprId, Func, Node, Sym};
use crate::span::Span;
use crate::units::{Dimension, Quantity};

mod branch;
mod formula;
mod interval;
use branch::Cut;
use formula::{Dual, Formula};
pub use interval::Interval;

const MAX_NODES: usize = 10_000;
type Number = (Quantity, Sym<ExprId>);

#[derive(Clone, Debug, PartialEq)]
pub struct Curve {
    input: Dimension,
    output: Dimension,
    span: Span,
    pieces: Vec<Piece>,
}

/// Canonical units. Between two inputs, allow for the accumulated residual at
/// joins in addition to the signed slope times the input displacement.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Bounds {
    pub value: Interval,
    pub slope: Interval,
    pub join_error: f64,
}

#[derive(Clone, Debug, PartialEq)]
struct Piece {
    graph: Graph,
    result: ExprId,
    jump: f64,
}

#[derive(Clone, Debug, PartialEq)]
pub(super) struct Graph {
    nodes: Vec<(Formula, Span)>,
    left: Cut,
    right: Cut,
    room: usize,
}

fn error(message: impl Into<String>, span: Span) -> Diagnostic {
    Diagnostic::error(message, span).with_code("E0665")
}

impl Curve {
    /// Compile a function in a resolved, type-checked program.
    pub fn compile(program: &Program, name: &str, fuel: &mut u64) -> Result<Self, Diagnostic> {
        let mut ev = Evaluator::new(program, *fuel);
        let span = ev.fns.get(name).map_or(Span::new(0, 0), |f| f.name.span);
        let expr = Expr::Ident {
            name: name.into(),
            span,
        };
        let result = match ev.eval_at(&expr, &mut Scope::new(), true) {
            Ok(arg) => ev.curve_argument(&arg, span),
            Err(_) => Err(ev
                .diagnostics
                .pop()
                .unwrap_or_else(|| error("missing curve function", span))),
        };
        *fuel = ev.fuel;
        result
    }

    pub fn input(&self) -> Dimension {
        self.input
    }
    pub fn output(&self) -> Dimension {
        self.output
    }

    pub fn value(&self, x: f64, fuel: &mut u64) -> Result<f64, Diagnostic> {
        if !x.is_finite() {
            return Err(error("curve input must be finite", self.span));
        }
        let i = self.pieces.partition_point(|p| !p.graph.right.includes(x));
        self.pieces
            .get(i)
            .ok_or_else(|| error("missing curve branch", self.span))?
            .value(x, fuel)
    }

    /// Enclose values and signed slopes throughout the closed input interval.
    pub fn bounds(&self, a: f64, b: f64, fuel: &mut u64) -> Result<Bounds, Diagnostic> {
        let x = Interval { lo: a, hi: b };
        if !x.finite() {
            return Err(error("curve needs finite ordered endpoints", self.span));
        }
        let first = self.pieces.partition_point(|p| p.graph.right.x < a);
        let mut out: Option<Bounds> = None;
        for piece in self.pieces.iter().skip(first) {
            let g = &piece.graph;
            if g.left.x > b {
                break;
            }
            let part = Interval {
                lo: a.max(g.left.x),
                hi: b.min(g.right.x),
            };
            let Dual { value, slope } =
                g.run(piece.result, fuel, |node, values| node.bounds(part, values))?;
            out = Some(match out {
                Some(prev) => Bounds {
                    value: prev.value.hull(value),
                    slope: prev.slope.hull(slope),
                    join_error: if piece.jump == 0.0 {
                        prev.join_error
                    } else {
                        (prev.join_error + piece.jump).next_up()
                    },
                },
                None => Bounds {
                    value,
                    slope,
                    join_error: 0.0,
                },
            });
        }
        out.ok_or_else(|| error("missing curve branch", self.span))
    }
}

impl Piece {
    fn value(&self, x: f64, fuel: &mut u64) -> Result<f64, Diagnostic> {
        let q = self.graph.run(self.result, fuel, |node, values| {
            node.value(x, values).map_err(|e| e.to_string())
        })?;
        Ok(q.value)
    }
}

impl Graph {
    fn run<T: Copy, E: Into<String>>(
        &self,
        result: ExprId,
        fuel: &mut u64,
        mut compute: impl FnMut(&Formula, &[T]) -> Result<T, E>,
    ) -> Result<T, Diagnostic> {
        let mut values = Vec::new();
        for (node, at) in &self.nodes {
            *fuel = fuel.checked_sub(1).ok_or_else(|| {
                Diagnostic::error("evaluation budget exceeded in curve", *at).with_code("E0300")
            })?;
            values.push(compute(node, &values).map_err(|e| error(e, *at))?);
        }
        values
            .get(result.index())
            .copied()
            .ok_or_else(|| error("missing curve result", self.left.span))
    }
}

impl Evaluator<'_> {
    pub(super) fn refuse_curve<T>(&mut self, message: impl Into<String>, span: Span) -> EvalOut<T> {
        self.fatal(message, span, "E0665");
        Err(Abort)
    }

    fn curve_node(&mut self, node: Formula, span: Span) -> EvalOut<ExprId> {
        self.spend(span)?;
        let Some(graph) = &mut self.curve else {
            return self.refuse_curve("missing curve expression", span);
        };
        if graph.nodes.len() >= graph.room {
            return self.refuse_curve("curve expression exceeds 10000 nodes", span);
        }
        let id = ExprId(graph.nodes.len() as u32);
        graph.nodes.push((node, span));
        Ok(id)
    }

    fn operand(&mut self, (q, sym): Number, span: Span) -> EvalOut<ExprId> {
        match sym {
            Sym::Tracked(id) => Ok(id),
            Sym::Const if q.value.is_finite() => {
                self.curve_node(Formula::Shared(Node::Const(q)), span)
            }
            _ => self.refuse_curve("cannot represent this number in a curve", span),
        }
    }

    fn symbolic(&mut self, node: Formula, dim: Dimension, span: Span) -> EvalOut<Value> {
        let id = self.curve_node(node, span)?;
        // Only the dimension is read for a tracked operand in a curve.
        Ok(Value::Number(Quantity::new(0.0, dim), Sym::Tracked(id)))
    }

    pub(super) fn curve_math(
        &mut self,
        name: &str,
        argv: &[(Value, Span)],
        span: Span,
    ) -> EvalOut<Value> {
        let mut args = Vec::new();
        for (v, at) in argv {
            let Value::Number(q, sym) = v else {
                return self.refuse_curve("expected a number", *at);
            };
            args.push((self.operand((*q, *sym), *at)?, q.dim));
        }
        let (formula, dim) = match (name, args.as_slice()) {
            ("atan2", [(y, _), (x, _)]) => (Formula::Atan2(*y, *x), Some(Dimension::Angle)),
            ("hypot", [(i, a), (j, b)]) => (Formula::Hypot(*i, *j), a.add_sub(*b)),
            _ => {
                let Some(func) = Func::from_builtin(name) else {
                    return self.refuse_curve("unsupported math function", span);
                };
                let dim = match (func, args.as_slice()) {
                    (Func::Sin | Func::Cos | Func::Tan, [_]) => Some(Dimension::Dimensionless),
                    (Func::Asin | Func::Acos, [_]) => Some(Dimension::Angle),
                    (Func::Sqrt, [(_, d)]) => d.sqrt(),
                    (Func::Min | Func::Max, [(_, a), (_, b)]) => a.add_sub(*b),
                    _ => None,
                };
                (
                    Formula::Shared(Node::Call {
                        func,
                        args: args.into_iter().map(|(i, _)| i).collect(),
                    }),
                    dim,
                )
            }
        };
        let Some(dim) = dim else {
            return self.refuse_curve("invalid arguments to curve math function", span);
        };
        self.symbolic(formula, dim, span)
    }

    pub(super) fn curve_neg(&mut self, a: ExprId, dim: Dimension, span: Span) -> EvalOut<Value> {
        self.symbolic(Formula::Shared(Node::Neg(a)), dim, span)
    }

    pub(super) fn curve_binary(
        &mut self,
        op: BinOp,
        a: Number,
        b: Number,
        span: Span,
    ) -> EvalOut<Value> {
        let (x, y) = (a.0.dim, b.0.dim);
        let (node, dim) = match op {
            BinOp::Add => (Node::Add as fn(ExprId, ExprId) -> Node, x.add_sub(y)),
            BinOp::Sub => (Node::Sub as _, x.add_sub(y)),
            BinOp::Mul => (Node::Mul as _, x.combine_mul(y)),
            BinOp::Div => (Node::Div as _, x.combine_div(y)),
            _ => return self.eval_comparison(op, a, b, span),
        };
        let Some(dim) = dim else {
            return self.refuse_curve("incompatible dimensions in curve", span);
        };
        let n = node(self.operand(a, span)?, self.operand(b, span)?);
        self.symbolic(Formula::Shared(n), dim, span)
    }

    pub(super) fn curve_comparison(
        &mut self,
        op: CmpOp,
        a: Number,
        b: Number,
        span: Span,
    ) -> EvalOut<Value> {
        let cond = Cond {
            op,
            lhs: self.operand(a, span)?,
            rhs: self.operand(b, span)?,
        };
        Ok(Value::Bool(false, Sym::Tracked(cond)))
    }
}

impl<'a> Evaluator<'a> {
    fn curve_argument(&mut self, arg: &Value, span: Span) -> Result<Curve, Diagnostic> {
        let Value::Function(name) = arg else {
            return Err(error("expected a function name", span));
        };
        let f = self
            .fns
            .get(name)
            .copied()
            .ok_or_else(|| error(format!("unknown curve function `{name}`"), span))?;
        self.compile_curve(f)
    }

    fn compile_curve(&mut self, f: &'a FnDecl) -> Result<Curve, Diagnostic> {
        let signature = match f.params.as_slice() {
            [p] => dimension_of_type(&p.ty)
                .zip(f.ret.as_ref().and_then(dimension_of_type))
                .map(|(i, o)| (p, i, o)),
            _ => None,
        };
        let Some((p, input, output)) = signature else {
            return Err(error(
                "a curve needs one number in and one number out",
                f.span,
            ));
        };
        let mut left = Cut::end(f64::NEG_INFINITY, f.span);
        let mut pieces: Vec<Piece> = Vec::new();
        let mut room = MAX_NODES;
        for _ in 0..MAX_NODES {
            self.curve = Some(Graph {
                nodes: Vec::new(),
                left,
                right: Cut::end(f64::INFINITY, f.span),
                room,
            });
            let mut piece = self.compile_piece(f, &p.name, input, output).map_err(|_| {
                self.diagnostics
                    .pop()
                    .unwrap_or_else(|| error("could not compile curve", f.span))
            })?;
            if let Some(previous) = pieces.last() {
                let l = previous.value(left.x, &mut self.fuel)?;
                let r = piece.value(left.x, &mut self.fuel)?;
                piece.jump = (l - r).abs();
                if piece.jump > 1e-9 {
                    return Err(Diagnostic::error(
                        format!(
                            "curve has a jump of {} at input {} ({} to {})",
                            piece.jump, left.x, l, r
                        ),
                        left.span,
                    )
                    .with_code("E0666"));
                }
            }
            room -= piece.graph.nodes.len();
            left = piece.graph.right;
            pieces.push(piece);
            if left.x == f64::INFINITY {
                return Ok(Curve {
                    input,
                    output,
                    span: f.span,
                    pieces,
                });
            }
        }
        Err(error("curve expression exceeds 10000 nodes", f.span))
    }

    fn compile_piece(
        &mut self,
        f: &'a FnDecl,
        name: &super::Spanned<String>,
        input: Dimension,
        output: Dimension,
    ) -> EvalOut<Piece> {
        let mut scope = Scope::new();
        let x = self.symbolic(
            Formula::Shared(Node::Param {
                name: name.node.clone(),
                dim: input,
            }),
            input,
            name.span,
        )?;
        scope.bind(name.node.clone(), x);
        let call = self.call_chain(f, f.span);
        let Value::Number(q, sym) = self.run_fn_body(f, scope, &call)? else {
            return self.refuse_curve("curve must return one number", f.span);
        };
        if output.add_sub(q.dim).is_none() {
            return self.refuse_curve("curve result has the wrong dimension", f.span);
        }
        let result = self.operand((q, sym), f.span)?;
        let Some(graph) = self.curve.take() else {
            return self.refuse_curve("missing curve expression", f.span);
        };
        Ok(Piece {
            graph,
            result,
            jump: 0.0,
        })
    }
}
