use super::{CmpOp, Cond, EvalOut, Evaluator, ExprId, Formula, Graph, Node, Quantity, Span};

/// Everything to the left of x, including x only for a closed cut.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(super) struct Cut {
    pub(super) x: f64,
    pub(super) span: Span,
    closed: bool,
}

impl Cut {
    pub(super) fn end(x: f64, span: Span) -> Self {
        Self {
            x,
            span,
            closed: true,
        }
    }

    pub(super) fn includes(self, x: f64) -> bool {
        x < self.x || (x == self.x && self.closed)
    }

    fn before(self, other: Self) -> bool {
        self.x < other.x || (self.x == other.x && !self.closed && other.closed)
    }
}

impl Graph {
    /// Compile the leftmost remaining interval. Each comparison can shorten it.
    fn on_left(&mut self, cut: Cut) -> bool {
        if !self.left.before(cut) {
            return false;
        }
        if cut.before(self.right) {
            self.right = cut;
        }
        true
    }

    fn branch(&mut self, cond: Cond, span: Span) -> Option<bool> {
        let node = |i: ExprId| match self.nodes.get(i.index())? {
            (Formula::Shared(n), _) => Some(n),
            _ => None,
        };
        let (dim, c, reversed) = match (node(cond.lhs)?, node(cond.rhs)?) {
            (Node::Param { dim, .. }, Node::Const(c)) => (*dim, *c, false),
            (Node::Const(c), Node::Param { dim, .. }) => (*dim, *c, true),
            _ => return None,
        };
        if cond.op == CmpOp::Eq {
            let at = |x| crate::units::quantity_approx_eq(Quantity::new(x, dim), c);
            let low = band_edge(c.value, -f64::MAX, at);
            let high = band_edge(c.value, f64::MAX, at);
            return Some(
                !self.on_left(Cut {
                    x: low,
                    closed: false,
                    span,
                }) && self.on_left(Cut::end(high, span)),
            );
        }
        let yes_left = matches!(cond.op, CmpOp::Lt | CmpOp::Le) != reversed;
        let closed = matches!(cond.op, CmpOp::Le | CmpOp::Gt) != reversed;
        Some(
            self.on_left(Cut {
                x: c.value,
                span,
                closed,
            }) == yes_left,
        )
    }
}

/// Find the last representable value in datum's equality band on one side.
fn band_edge(inside: f64, outside: f64, holds: impl Fn(f64) -> bool) -> f64 {
    let order = |x: f64| {
        let bits = x.to_bits() as i64;
        if bits < 0 {
            bits ^ i64::MAX
        } else {
            bits
        }
    };
    let value = |i: i64| f64::from_bits(if i < 0 { i ^ i64::MAX } else { i } as u64);
    if holds(outside) {
        return outside;
    }
    let (mut a, mut b) = (order(inside), order(outside));
    for _ in 0..64 {
        if a.abs_diff(b) <= 1 {
            break;
        }
        let mid = a.midpoint(b);
        if holds(value(mid)) {
            a = mid;
        } else {
            b = mid;
        }
    }
    value(a)
}

impl Evaluator<'_> {
    pub(in crate::eval) fn curve_branch(&mut self, cond: Cond, span: Span) -> EvalOut<bool> {
        if cond.op == CmpOp::Eq {
            self.spend_n(128, span)?;
        }
        match self.curve.as_mut().and_then(|g| g.branch(cond, span)) {
            Some(take) => Ok(take),
            None => self.refuse_curve(
                "curve needs an `if` comparing its input with a constant border",
                span,
            ),
        }
    }
}
