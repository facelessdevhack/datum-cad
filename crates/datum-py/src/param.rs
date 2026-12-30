//! Symbolic expression tracking and parameter recording for Python designs.
//!
//! Mirrors `datum_core::param::ParamState` over the public types of
//! `datum_core::param` (`ExprArena`, `ExprId`, `Sym`, `Cond`, `Guard`, `ParamDecl`,
//! `Binding`, `ParamRecord`, `Slot`). Every operation recomputes its value through
//! `ExprArena` and verifies bit-for-bit equality against the concrete `Quantity`,
//! upholding datum's "expressions are never wrong" invariant.

use std::collections::{BTreeMap, BTreeSet};

use datum_core::ir::{Design, MateFrame, ShapeId, ShapeKind};
use datum_core::param::slots::{Coord, InterfaceField, ShapeField, Slot};
use datum_core::param::{
    Binding, CmpOp, Cond, ExprArena, ExprId, Func, Guard, GuardKind, ParamDecl, ParamKind,
    ParamOrigin, ParamRecord, Sym,
};
use datum_core::span::Span;
use datum_core::units::{Dimension, Quantity};

/// An arithmetic / math operation tracked by [`ParamTracker::combine`].
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum TrackOp {
    Add,
    Sub,
    Mul,
    Div,
    Neg,
    Call(Func),
}

/// Tracks symbolic expressions, parameter declarations, slot bindings, and control-flow
/// guards during one Python design evaluation.
#[derive(Clone, Debug)]
pub struct ParamTracker {
    pub function: String,
    pub arena: ExprArena,
    pub params: Vec<ParamDecl>,
    pub guards: Vec<Guard>,
    guard_keys: BTreeSet<(GuardKind, Option<Cond>, bool, Span)>,
    pub bindings: Vec<Binding>,
    syms: BTreeMap<Slot, Sym<ExprId>>,
    pub dropped: u64,
}

impl ParamTracker {
    pub fn new(function: impl Into<String>) -> Self {
        ParamTracker {
            function: function.into(),
            arena: ExprArena::new(),
            params: Vec::new(),
            guards: Vec::new(),
            guard_keys: BTreeSet::new(),
            bindings: Vec::new(),
            syms: BTreeMap::new(),
            dropped: 0,
        }
    }

    /// Declare a FREE parameter and return its tracked [`Sym<ExprId>`].
    pub fn declare_free(
        &mut self,
        name: &str,
        value: Quantity,
        default: Option<Quantity>,
        origin: ParamOrigin,
        description: Option<String>,
        declared_at: Option<Span>,
    ) -> Sym<ExprId> {
        let sym = match self.arena.param(name, value) {
            Ok(id) => Sym::Tracked(id),
            Err(_) => {
                self.dropped += 1;
                Sym::Untracked
            }
        };
        let kind = match sym {
            Sym::Tracked(leaf) => ParamKind::Free { leaf },
            _ => ParamKind::Derived {
                expr: Sym::Untracked,
            },
        };
        // Avoid duplicate parameter declarations if the same param is requested again.
        if !self.params.iter().any(|p| p.name == name) {
            self.params.push(ParamDecl {
                name: name.to_string(),
                dim: value.dim,
                value,
                default,
                kind,
                structural: false,
                origin,
                description,
                group: None,
                declared_at,
            });
        }
        sym
    }

    /// Declare a DERIVED parameter computed from earlier parameters.
    #[allow(dead_code)]
    pub fn declare_derived(
        &mut self,
        name: &str,
        value: Quantity,
        expr: Sym<ExprId>,
        description: Option<String>,
        declared_at: Option<Span>,
    ) {
        if !self.params.iter().any(|p| p.name == name) {
            self.params.push(ParamDecl {
                name: name.to_string(),
                dim: value.dim,
                value,
                default: None,
                kind: ParamKind::Derived { expr },
                structural: false,
                origin: ParamOrigin::Derived,
                description,
                group: None,
                declared_at,
            });
        }
    }

    /// Record a binding for IR slot `slot`.
    pub fn bind(&mut self, slot: Slot, sym: Sym<ExprId>, span: Span) {
        let stored = match sym {
            Sym::WithLetters(_) => Sym::Untracked,
            other => other,
        };
        self.syms.entry(slot.clone()).or_insert(stored);
        self.bindings.push(Binding {
            slot,
            sym: stored,
            span,
        });
    }

    /// Look up the first tracking recorded for `slot`.
    pub fn sym_of(&self, slot: &Slot) -> Option<Sym<ExprId>> {
        self.syms.get(slot).copied()
    }

    fn operand(&mut self, q: Quantity, s: Sym<ExprId>) -> Option<ExprId> {
        match s {
            Sym::Untracked => None,
            Sym::Const | Sym::Written(_) => self.arena.constant(q).ok(),
            Sym::Tracked(id) | Sym::WithLetters(id) => match self.arena.value(id) {
                Some(v) if same_quantity(v, q) => Some(id),
                _ => {
                    self.dropped += 1;
                    None
                }
            },
        }
    }

    /// Combine tracked operands via `op`, checking bit-for-bit agreement with `result`.
    pub fn combine(
        &mut self,
        op: TrackOp,
        args: &[(Quantity, Sym<ExprId>)],
        result: Quantity,
    ) -> Sym<ExprId> {
        if let Some(joined) = join_syms(args.iter().map(|(_, s)| *s)) {
            return joined;
        }
        let mut ids = Vec::with_capacity(args.len());
        for &(q, s) in args {
            match self.operand(q, s) {
                Some(id) => ids.push(id),
                None => return Sym::Untracked,
            }
        }
        let built = match (op, ids.as_slice()) {
            (TrackOp::Add, [a, b]) => self.arena.add(*a, *b),
            (TrackOp::Sub, [a, b]) => self.arena.sub(*a, *b),
            (TrackOp::Mul, [a, b]) => self.arena.mul(*a, *b),
            (TrackOp::Div, [a, b]) => self.arena.div(*a, *b),
            (TrackOp::Neg, [a]) => self.arena.neg(*a),
            (TrackOp::Call(f), slice) if slice.len() == f.arity() => self.arena.call(f, slice),
            _ => return Sym::Untracked,
        };
        match built {
            Ok(id)
                if self
                    .arena
                    .value(id)
                    .is_some_and(|v| same_quantity(v, result)) =>
            {
                Sym::Tracked(id)
            }
            _ => {
                self.dropped += 1;
                Sym::Untracked
            }
        }
    }

    /// Build a tracked [`Cond`] for `a op b` given its evaluated `outcome`.
    pub fn condition(
        &mut self,
        op: CmpOp,
        a: (Quantity, Sym<ExprId>),
        b: (Quantity, Sym<ExprId>),
        outcome: bool,
    ) -> Sym<Cond> {
        if let Some(s) = join_syms([a.1, b.1]) {
            return match s {
                Sym::Const => Sym::Const,
                _ => Sym::Untracked,
            };
        }
        let (Some(lhs), Some(rhs)) = (self.operand(a.0, a.1), self.operand(b.0, b.1)) else {
            return Sym::Untracked;
        };
        let cond = Cond { op, lhs, rhs };
        let recorded_ok = self
            .arena
            .value(lhs)
            .zip(self.arena.value(rhs))
            .and_then(|(va, vb)| op.holds(va, vb))
            == Some(outcome);
        if recorded_ok {
            Sym::Tracked(cond)
        } else {
            self.dropped += 1;
            Sym::Untracked
        }
    }

    /// Record a parameter-dependent decision as a [`Guard`].
    pub fn record_guard(
        &mut self,
        kind: GuardKind,
        cond: Sym<Cond>,
        outcome: bool,
        span: Span,
    ) -> bool {
        let cond = match cond {
            Sym::Const | Sym::Written(_) => return false,
            Sym::Untracked => None,
            Sym::Tracked(c) | Sym::WithLetters(c) => Some(c),
        };
        if !self.guard_keys.insert((kind, cond, outcome, span)) {
            return false;
        }
        self.guards.push(Guard {
            kind,
            cond,
            text_width: false,
            outcome,
            span,
        });
        true
    }

    /// Pin a structural number (e.g. a loop bound or count) with `expr === value`.
    pub fn pin(&mut self, kind: GuardKind, q: Quantity, s: Sym<ExprId>, span: Span) -> bool {
        let cond = match s {
            Sym::Const | Sym::Written(_) => return false,
            Sym::Untracked | Sym::WithLetters(_) => Sym::Untracked,
            Sym::Tracked(_) => match (self.operand(q, s), self.arena.constant(q).ok()) {
                (Some(lhs), Some(rhs)) => Sym::Tracked(Cond {
                    op: CmpOp::Exact,
                    lhs,
                    rhs,
                }),
                _ => Sym::Untracked,
            },
        };
        self.record_guard(kind, cond, true, span)
    }

    /// Render a `Sym<ExprId>` human-readably.
    pub fn display_sym(&self, sym: Sym<ExprId>) -> Option<String> {
        match sym {
            Sym::Tracked(id) | Sym::WithLetters(id) => Some(self.arena.display(id)),
            _ => None,
        }
    }

    /// Bind the 12 mate-frame slots (`FrameOrigin` + `FrameRotation`) of interface
    /// `iface_idx`, replaying any `Translate` transforms on `locator` symbolically so
    /// located frames track parameters through `move(...)`!
    pub fn bind_located_frame(
        &mut self,
        design: &Design,
        iface_idx: usize,
        locator: ShapeId,
        frame: &MateFrame,
        span: Span,
    ) {
        // Attempt symbolic translation replay along pure-translation chains (covers the
        // common locator case `move(cylinder(...), x, y, z)`). Fall back cleanly to
        // `Const` (when every transform on the locator is constant) or `Untracked`
        // (when a rotation depends on a parameter).
        let (origin_syms, rot_syms) = self.trace_locator_frame(design, locator, frame);
        let coords = [Coord::X, Coord::Y, Coord::Z];
        for (i, coord) in coords.into_iter().enumerate() {
            self.bind(
                Slot::Interface {
                    interface: iface_idx,
                    field: InterfaceField::FrameOrigin(coord),
                },
                origin_syms[i],
                span,
            );
        }
        for row in 0..3u8 {
            for col in 0..3u8 {
                self.bind(
                    Slot::Interface {
                        interface: iface_idx,
                        field: InterfaceField::FrameRotation { row, col },
                    },
                    rot_syms[row as usize][col as usize],
                    span,
                );
            }
        }
    }

    fn trace_locator_frame(
        &mut self,
        design: &Design,
        locator: ShapeId,
        frame: &MateFrame,
    ) -> ([Sym<ExprId>; 3], [[Sym<ExprId>; 3]; 3]) {
        let mut ox = (Quantity::mm(0.0), Sym::Const);
        let mut oy = (Quantity::mm(0.0), Sym::Const);
        let mut oz = (Quantity::mm(0.0), Sym::Const);
        let mut cur = locator;
        let mut has_rotation = false;
        let mut rot_const = true;

        for _ in 0..=design.shapes.len() {
            let Some(shape) = design.shapes.get(cur.0) else {
                break;
            };
            match &shape.kind {
                ShapeKind::Translate { dx, dy, dz } => {
                    let sdx = self
                        .sym_of(&Slot::Shape {
                            shape: cur,
                            field: ShapeField::Dx,
                        })
                        .unwrap_or(Sym::Const);
                    let sdy = self
                        .sym_of(&Slot::Shape {
                            shape: cur,
                            field: ShapeField::Dy,
                        })
                        .unwrap_or(Sym::Const);
                    let sdz = self
                        .sym_of(&Slot::Shape {
                            shape: cur,
                            field: ShapeField::Dz,
                        })
                        .unwrap_or(Sym::Const);
                    ox = self.add_length(ox, (*dx, sdx));
                    oy = self.add_length(oy, (*dy, sdy));
                    oz = self.add_length(oz, (*dz, sdz));
                    if let Some(&next) = shape.inputs.first() {
                        cur = next;
                        continue;
                    }
                    break;
                }
                ShapeKind::Rotate { .. } => {
                    has_rotation = true;
                    let fields = [
                        ShapeField::Ax,
                        ShapeField::Ay,
                        ShapeField::Az,
                        ShapeField::Angle,
                    ];
                    if fields.iter().any(|&field| {
                        !matches!(
                            self.sym_of(&Slot::Shape { shape: cur, field }),
                            None | Some(Sym::Const)
                        )
                    }) {
                        rot_const = false;
                    }
                    if let Some(&next) = shape.inputs.first() {
                        cur = next;
                        continue;
                    }
                    break;
                }
                ShapeKind::Cut
                | ShapeKind::CutOpt
                | ShapeKind::Intersect
                | ShapeKind::Fuse
                | ShapeKind::BoreHole { .. }
                | ShapeKind::Fillet { .. }
                | ShapeKind::Chamfer { .. }
                | ShapeKind::FilletIn { .. }
                | ShapeKind::ChamferIn { .. }
                | ShapeKind::FilletEdges { .. }
                | ShapeKind::ChamferEdges { .. }
                | ShapeKind::Shell { .. } => {
                    if let Some(&next) = shape.inputs.first() {
                        cur = next;
                        continue;
                    }
                    break;
                }
                _ => break,
            }
        }

        if has_rotation {
            let s = if rot_const {
                Sym::Const
            } else {
                Sym::Untracked
            };
            return ([s, s, s], [[s; 3]; 3]);
        }

        let check_origin = |tracked: (Quantity, Sym<ExprId>), expected: f64| -> Sym<ExprId> {
            let target = Quantity::mm(expected);
            match tracked.1 {
                Sym::Tracked(id)
                    if self
                        .arena
                        .value(id)
                        .is_some_and(|v| same_quantity(v, target)) =>
                {
                    Sym::Tracked(id)
                }
                Sym::Const if same_quantity(tracked.0, target) => Sym::Const,
                _ => Sym::Untracked,
            }
        };

        let origin_syms = [
            check_origin(ox, frame.origin[0]),
            check_origin(oy, frame.origin[1]),
            check_origin(oz, frame.origin[2]),
        ];
        (origin_syms, [[Sym::Const; 3]; 3])
    }

    fn add_length(
        &mut self,
        a: (Quantity, Sym<ExprId>),
        b: (Quantity, Sym<ExprId>),
    ) -> (Quantity, Sym<ExprId>) {
        if a.1 == Sym::Const && a.0.value == 0.0 {
            return b;
        }
        if b.1 == Sym::Const && b.0.value == 0.0 {
            return a;
        }
        match a.0.checked_add(b.0) {
            Ok(q) => {
                let sym = self.combine(TrackOp::Add, &[a, b], q);
                (q, sym)
            }
            Err(_) => (
                Quantity::new(a.0.value + b.0.value, Dimension::Length),
                Sym::Untracked,
            ),
        }
    }

    /// Finalize into a [`ParamRecord`], computing structural parameter flags from
    /// structural guards and ensuring every IR slot has a binding.
    pub fn finish(&self, design: &Design) -> ParamRecord {
        let mut seen = vec![false; self.arena.len()];
        let mut stack: Vec<ExprId> = self
            .guards
            .iter()
            .filter(|g| g.kind.is_structural())
            .filter_map(|g| g.cond)
            .flat_map(|c| [c.lhs, c.rhs])
            .collect();
        while let Some(id) = stack.pop() {
            match seen.get_mut(id.index()) {
                Some(s) if !*s => *s = true,
                _ => continue,
            }
            if let Some(n) = self.arena.get(id) {
                n.node.for_each_operand(|c| stack.push(c));
            }
        }
        let reached = |id: ExprId| seen.get(id.index()).copied().unwrap_or(false);
        let params = self
            .params
            .iter()
            .cloned()
            .map(|mut p| {
                p.structural = match p.kind {
                    ParamKind::Free { leaf } => reached(leaf),
                    ParamKind::Derived {
                        expr: Sym::Tracked(e),
                    } => reached(e),
                    ParamKind::Derived { .. } => false,
                };
                p
            })
            .collect();

        // Fill any IR slot not yet explicitly bound as `Const` so coverage is always
        // complete (e.g. tabulated standard-part dimensions).
        let mut bindings = self.bindings.clone();
        let bound: BTreeSet<Slot> = bindings.iter().map(|b| b.slot.clone()).collect();
        for (slot, _) in datum_core::param::ir_numbers(design) {
            if !bound.contains(&slot) {
                bindings.push(Binding {
                    slot,
                    sym: Sym::Const,
                    span: Span::new(0, 0),
                });
            }
        }

        ParamRecord {
            function: self.function.clone(),
            arena: self.arena.clone(),
            params,
            guards: self.guards.clone(),
            bindings,
            texts: Vec::new(),
            dropped: self.dropped,
        }
    }
}

fn same_quantity(a: Quantity, b: Quantity) -> bool {
    a.dim == b.dim && a.value.to_bits() == b.value.to_bits()
}

fn join_syms<T>(syms: impl IntoIterator<Item = Sym<T>>) -> Option<Sym<T>> {
    let mut all_const = true;
    for s in syms {
        match s {
            Sym::Untracked => return Some(Sym::Untracked),
            Sym::Const | Sym::Written(_) => {}
            Sym::Tracked(_) | Sym::WithLetters(_) => all_const = false,
        }
    }
    all_const.then_some(Sym::Const)
}
