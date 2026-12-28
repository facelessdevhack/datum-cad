//! What of a design is bought, not made: what a `reference(…)` marks, and an import.
//!
//! That is no property of a shape but of an OCCURRENCE of it. The same box may stand in a group that is marked and,
//! moved, in a part that the design makes. So the answer lies on the way from what is emitted down to the body: a
//! mark on that way buys all that is below it, wherever the group is moved. Everybody who looks into a part follows
//! that [`Way`] (mostly through [`occurrences`]); [`Design::is_reference`] and [`Design::is_environment`] are asked
//! of the members of an assembly only, never of a shape that was found inside of one.

use std::collections::{BTreeMap, BTreeSet};

use crate::assembly::{AssemblyGraph, SubPart};
use crate::ir::{ConnectorKind, Design, Shape, ShapeId, ShapeKind};
use crate::span::Span;

/// What was passed on the way from what is emitted to a shape.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
pub(crate) struct Way {
    pub bought: bool,
    /// Whether an import counts as bought here. (What a mirror or a pattern makes of one is another part.)
    pub imports: bool,
    /// Only `union`s so far: what comes next is a member of the assembly, or a group of members.
    pub outside: bool,
}

impl Way {
    /// The way to a member of an assembly, or to the assembly itself.
    pub fn to_a_member(imports: bool) -> Self {
        Way {
            bought: false,
            imports,
            outside: true,
        }
    }

    /// The way on to what `shape` is made from.
    pub fn through(self, design: &Design, shape: &Shape) -> Self {
        let by_group = self.outside && design.bought_by_group.contains(&shape.id);
        let import = self.imports && matches!(shape.kind, ShapeKind::ImportedSolid { .. });
        Way {
            bought: self.bought || by_group || import || design.references.contains(&shape.id),
            imports: self.imports && !makes_another(&shape.kind),
            outside: self.outside && matches!(shape.kind, ShapeKind::Union),
        }
    }

    /// Whether all of `shape`, found on this way, is bought.
    pub fn buys(self, design: &Design, shape: ShapeId) -> bool {
        occurrences(design, &[shape], self).all(|found| found.bought)
    }
}

/// Whether a step of this `kind` makes another part of a part, and does not only move it.
pub(crate) fn makes_another(kind: &ShapeKind) -> bool {
    matches!(
        kind,
        ShapeKind::Mirror { .. }
            | ShapeKind::LinearPattern { .. }
            | ShapeKind::CircularPattern { .. }
    )
}

/// A body where it stands, or a group that is bought as a whole there.
pub(crate) struct Occurrence {
    pub shape: ShapeId,
    pub bought: bool,
}

/// All that the shapes `of`, found on this `way`, are put together from, in the order of the source. (A shape
/// that is there twice on the same kind of way is told once.)
pub(crate) fn occurrences<'d>(
    design: &'d Design,
    of: &[ShapeId],
    way: Way,
) -> impl Iterator<Item = Occurrence> + 'd {
    let mut open: Vec<(ShapeId, Way)> = of.iter().rev().map(|&shape| (shape, way)).collect();
    let mut seen = BTreeSet::new();
    std::iter::from_fn(move || {
        while let Some((id, way)) = open.pop() {
            if !seen.insert((id, way)) {
                continue;
            }
            let Some(shape) = design.shapes.get(id.0) else {
                let bought = false;
                return Some(Occurrence { shape: id, bought });
            };
            let way = way.through(design, shape);
            if way.bought || shape.grouped().is_empty() {
                let bought = way.bought;
                return Some(Occurrence { shape: id, bought });
            }
            open.extend(shape.grouped().iter().rev().map(|&input| (input, way)));
        }
        None
    })
}

/// An `attach` that would hold what is not bought.
pub(crate) enum AttachFault {
    /// It is on a copy, moved out of its marked group, which is made.
    OnAMadePart(Span),
    /// The made `part` is in the same member of the assembly as what is attached, and nothing fastens it.
    Unfastened {
        attach: Span,
        part: ShapeId,
        name: Option<String>,
    },
}

/// The first such `attach` in the deliverables `roots`.
///
/// The assembly's graph knows its members only, so a connector to a member holds all of it. A member that
/// is not bought as a whole and has an `attach` on it is therefore taken apart into its bodies: each made
/// one needs connectors that [`fastens`] it, directly or over others, to what is attached or to the ground.
pub(crate) fn attach_fault(design: &Design, roots: &[ShapeId]) -> Option<AttachFault> {
    let attaches = |c: &crate::ir::Connector| c.kind == ConnectorKind::Attach;
    if !design.connectors.iter().any(attaches) {
        return None;
    }
    let shapes = crate::seating::connector_shapes(design);
    roots
        .iter()
        .find_map(|&root| attach_fault_in(design, root, &shapes))
}

/// Whether a connector of this `kind` fastens a made part by itself.
fn fastens(kind: ConnectorKind) -> bool {
    use ConnectorKind as K;
    match kind {
        K::Bolted { .. }
        | K::BoltedWithWasher { .. }
        | K::Bayonet { .. }
        | K::Glued
        | K::PanelMount
        | K::Ball { .. }
        | K::Hinge { .. }
        | K::Peg { .. }
        | K::Lock { .. }
        | K::Ride { .. }
        | K::Screw { .. }
        | K::Flexure { .. }
        | K::Pivot { .. }
        | K::Slide { .. }
        | K::Rail { .. }
        | K::PathRail { .. } => true,
        K::Coaxial
        | K::FaceMate
        | K::GearMesh
        | K::Nested
        | K::Rest { .. }
        | K::Attach
        | K::Dovetail { .. } => false,
    }
}

/// A body of a member.
struct Body {
    shape: ShapeId,
    bought: bool,
    name: Option<String>,
}

/// The bodies of `member`: the parts of the `union` that it is, however it was moved. A body that stands in
/// it twice is told once.
fn bodies(design: &Design, member: ShapeId) -> Vec<Body> {
    let mut found = Vec::new();
    let mut seen = BTreeSet::new();
    let mut open = vec![(member, Way::to_a_member(true), None)];
    while let Some((shape, way, name)) = open.pop() {
        if !seen.insert((shape, way)) {
            continue;
        }
        let (mut at, mut there) = (shape, way);
        while let Some(moved) = design.shapes.get(at.0).filter(|s| {
            matches!(
                s.kind,
                ShapeKind::Translate { .. } | ShapeKind::Rotate { .. } | ShapeKind::Mirror { .. }
            )
        }) {
            let Some(&of) = moved.grouped().first() else {
                break;
            };
            (at, there) = (of, there.through(design, moved));
        }
        let union = design
            .shapes
            .get(at.0)
            .filter(|s| matches!(s.kind, ShapeKind::Union) && !there.through(design, s).bought);
        if let Some(union) = union {
            // (A `union` whose parts were put into their seats has the names of the one it stands for.)
            let as_written = design.seated.get(&at).copied();
            let names = design
                .union_member_names(at)
                .or_else(|| design.union_member_names(as_written?))
                .unwrap_or_default();
            let there = there.through(design, union);
            for (i, &input) in union.inputs.iter().enumerate().rev() {
                open.push((input, there, names.get(i).cloned().flatten()));
            }
        } else {
            let bought = way.buys(design, shape);
            found.push(Body {
                shape,
                bought,
                name,
            });
        }
    }
    found
}

fn attach_fault_in(design: &Design, root: ShapeId, shapes: &[[ShapeId; 2]]) -> Option<AttachFault> {
    let graph = crate::assembly::build_graph_for(design, root);
    let kind = |connector: usize| design.connectors[connector].kind;
    // The members that an `attach` is on and that are not bought as a whole.
    let mut apart: BTreeMap<usize, Vec<Body>> = BTreeMap::new();
    let mut attached = Vec::new();
    for e in &graph.edges {
        let member = graph.parts[e.b].shape;
        if kind(e.connector) == ConnectorKind::Attach && !design.is_reference(member) {
            apart.entry(e.b).or_insert_with(|| bodies(design, member));
            attached.push((e.b, e.connector));
        }
    }
    if attached.is_empty() {
        return None;
    }
    // Which body of each of these holds the two sides of every connector.
    let holders: BTreeMap<usize, Vec<[Option<usize>; 2]>> = apart
        .iter()
        .map(|(&member, bodies)| {
            let parts = bodies.iter().enumerate();
            let parts = parts.map(|(index, b)| SubPart {
                shape: b.shape,
                index,
            });
            let alone = AssemblyGraph {
                parts: parts.collect(),
                groups: graph.groups.clone(),
                ..Default::default()
            };
            let alone = crate::seating::connect(design, &[root], alone);
            let owners = crate::seating::owners(design, &alone, shapes.as_flattened());
            let sides = owners.as_chunks::<2>().0.iter();
            (member, sides.map(|s| s.map(|o| o.member())).collect())
        })
        .collect();
    // One node for each body of those members, one for each other member.
    let mut first = Vec::with_capacity(graph.parts.len());
    let mut made = Vec::new();
    for member in 0..graph.parts.len() {
        first.push(made.len());
        match apart.get(&member) {
            Some(bodies) => made.extend(bodies.iter().map(|b| !b.bought)),
            None => made.push(false),
        }
    }
    let mut held = Vec::new();
    for &(member, connector) in &attached {
        let body = holders[&member][connector][1].and_then(|i| apart[&member].get(i));
        if body.is_some_and(|b| b.bought) {
            let bought = apart[&member].iter().enumerate().filter(|(_, b)| b.bought);
            held.extend(bought.map(|(i, _)| first[member] + i));
        } else {
            // (What is attached by its group's mark is made where it was moved out of the group.)
            let on = design.interfaces.get(design.connectors[connector].b);
            if on.is_some_and(|on| !design.is_reference(on.face.shape)) {
                let span = design.connectors[connector].span;
                return Some(AttachFault::OnAMadePart(span));
            }
        }
    }
    if !apart.contains_key(&0) {
        held.extend(first.first().copied());
    }
    let node = |member: usize, connector: usize, side: usize| match holders.get(&member) {
        Some(sides) => sides[connector][side].map(|i| first[member] + i),
        None => Some(first[member]),
    };
    let mut links: Vec<Vec<usize>> = vec![Vec::new(); made.len()];
    let mut link = |a: usize, b: usize, connector: usize| {
        if fastens(kind(connector)) || !(made[a] || made[b]) {
            links[a].push(b);
            links[b].push(a);
        }
    };
    let mut between = BTreeSet::new();
    for e in &graph.edges {
        between.insert(e.connector);
        if let (Some(a), Some(b)) = (node(e.a, e.connector, 0), node(e.b, e.connector, 1)) {
            link(a, b, e.connector);
        }
    }
    // (A connector inside of one member is no edge of the graph.)
    for (&member, sides) in &holders {
        for (connector, side) in sides.iter().enumerate() {
            if let ([Some(a), Some(b)], false) = (*side, between.contains(&connector)) {
                link(first[member] + a, first[member] + b, connector);
            }
        }
    }
    let mut reached = vec![false; made.len()];
    while let Some(at) = held.pop() {
        if !std::mem::replace(&mut reached[at], true) {
            held.extend(links[at].iter().copied());
        }
    }
    attached.iter().find_map(|&(member, connector)| {
        let mut bodies = apart[&member].iter().enumerate();
        let (_, body) = bodies.find(|(i, b)| !b.bought && !reached[first[member] + i])?;
        let as_written = design.seated.get(&body.shape).copied();
        let name = body
            .name
            .clone()
            .or_else(|| crate::assembly::source_name(design, as_written.unwrap_or(body.shape)));
        Some(AttachFault::Unfastened {
            attach: design.connectors[connector].span,
            part: body.shape,
            name,
        })
    })
}
