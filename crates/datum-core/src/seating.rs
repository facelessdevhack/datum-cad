//! Which part a connector seats, and whether it does.
//!
//! An interface is provided on a shape; a connector joins MEMBERS of a deliverable. The rule that
//! leads from one to the other is [`owners`], and every reader of the connector graph asks it
//! (through [`crate::assembly::build_graph`], or directly for a spring seat or a ride's track).
//!
//! The order of the members never decides. One shape can be in the construction of several
//! members, and each is related to it in one of these ways, the closest first:
//!
//!  1. it IS the shape;
//!  2. it is MADE from it: the shape is fused into it, or was cut, filleted, … in place;
//!  3. it is a MOVED copy (`move`, `rotate`) of 1 or 2;
//!  4. it holds COPIES of it (`mirror`, a pattern), which have no single frame;
//!  5. it was only cut WITH it: the shape is a tool of a `cut` (a jig cut with the lid).
//!
//! The closest member is the owner. Where two are equally close, the connector could mean either,
//! and that is an error (`E0336`), never a choice.
//!
//! [`diagnostics`] then rejects each connector that no solve follows although it would move a part:
//! one on a whole group (`E0337`), one between parts that are fused, moved or cut as one, and one
//! between parts that nothing joins to the first part of the assembly (`E0338`). Parts that were
//! built in their seats are right as they are.

use std::collections::{BTreeMap, BTreeSet};

use crate::assembly::{AssemblyEdge, AssemblyGraph, SolveResult, SubPart, Transform};
use crate::diag::{Diagnostic, Label};
use crate::ir::{Connector, Design, Shape, ShapeId, ShapeKind};

/// The member of a deliverable that a shape belongs to ([`owners`]).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Owner {
    /// It is in no member's construction.
    Missing,
    /// The one member that is closest to it.
    Member(usize),
    /// These two members (the first two, in member order) are equally close to it.
    Several(usize, usize),
    /// It is a `union` whose parts are members themselves, so it is no single member.
    Group,
}

impl Owner {
    pub fn member(self) -> Option<usize> {
        match self {
            Owner::Member(m) => Some(m),
            _ => None,
        }
    }
}

/// How one operand of a shape goes into it.
#[derive(Clone, Copy, PartialEq, Eq)]
enum Step {
    Made,
    Moved,
    Copied,
    Tool,
}

fn step(shape: &Shape, operand: usize) -> Step {
    match shape.kind {
        ShapeKind::Translate { .. } | ShapeKind::Rotate { .. } => Step::Moved,
        ShapeKind::Mirror { .. }
        | ShapeKind::LinearPattern { .. }
        | ShapeKind::CircularPattern { .. } => Step::Copied,
        ShapeKind::Cut
        | ShapeKind::CutOpt
        | ShapeKind::PocketToFit { .. }
        | ShapeKind::InsertionBevel { .. }
        | ShapeKind::InsertionChannel { .. }
            if operand > 0 =>
        {
            Step::Tool
        }
        _ => Step::Made,
    }
}

/// How a member is related to a shape in its construction: how often the shape is cut away on the
/// way (a jig cut with a plate is farther from the plate's own hole cutter than the plate), then
/// itself / made / moved / copied. Smaller is closer.
type Kinship = usize;

const KINDS: usize = 4;
/// More cuts within cuts than this count as this many.
const MAX_TOOLS: usize = 3;
const KINSHIPS: usize = KINDS * (MAX_TOOLS + 1);

fn along(kinship: Kinship, step: Step) -> Kinship {
    let (tools, kind) = (kinship / KINDS, kinship % KINDS);
    let (tools, kind) = match step {
        Step::Made => (tools, kind.max(1)),
        Step::Moved => (tools, kind.max(2)),
        Step::Copied => (tools, kind.max(3)),
        Step::Tool => ((tools + 1).min(MAX_TOOLS), kind.max(1)),
    };
    tools * KINDS + kind
}

/// Per kinship the first two members related to a shape that way: enough to tell one from several.
type Related = [[Option<usize>; 2]; KINSHIPS];

fn relate(related: &mut Related, kinship: Kinship, member: usize) {
    let Some([first, second]) = related.get_mut(kinship) else {
        return;
    };
    match *first {
        None => *first = Some(member),
        Some(f) if f == member => {}
        Some(f) if member < f => (*first, *second) = (Some(member), Some(f)),
        Some(_) if second.is_none_or(|s| member < s) => *second = Some(member),
        Some(_) => {}
    }
}

/// The owner of each shape of `of` among `members` (leaf members, see
/// [`crate::assembly::leaf_members`]): the rule of the module docs. One pass over the design; a
/// shape's operands always have smaller ids.
pub fn owners(design: &Design, members: &[ShapeId], of: &[ShapeId]) -> Vec<Owner> {
    // Only shapes that have one of `of` in their construction are followed.
    let mut slot: Vec<Option<usize>> = vec![None; design.shapes.len()];
    let mut related: Vec<Related> = Vec::new();
    let mut follow = |slot: &mut Option<usize>| {
        if slot.is_none() {
            *slot = Some(related.len());
            related.push([[None; 2]; KINSHIPS]);
        }
    };
    for s in of {
        if let Some(slot) = slot.get_mut(s.0) {
            follow(slot);
        }
    }
    for (id, shape) in design.shapes.iter().enumerate() {
        if shape.inputs.iter().any(|i| i.0 < id && slot[i.0].is_some()) {
            follow(&mut slot[id]);
        }
    }
    let slot_of = |s: ShapeId| slot.get(s.0).copied().flatten();
    for (m, &member) in members.iter().enumerate() {
        if let Some(at) = slot_of(member) {
            relate(&mut related[at], 0, m);
        }
    }
    for (id, shape) in design.shapes.iter().enumerate().rev() {
        let Some(from) = slot[id] else { continue };
        let here = related[from];
        for (operand, input) in shape.inputs.iter().enumerate() {
            let Some(to) = slot_of(*input).filter(|_| input.0 < id) else {
                continue;
            };
            let step = step(shape, operand);
            for (kinship, found) in here.iter().enumerate() {
                for &m in found.iter().flatten() {
                    relate(&mut related[to], along(kinship, step), m);
                }
            }
        }
    }
    of.iter()
        .map(|&s| {
            if is_group(design, members, s) {
                return Owner::Group;
            }
            let closest = slot_of(s).and_then(|at| related[at].iter().find(|r| r[0].is_some()));
            match closest {
                Some([Some(a), Some(b)]) => Owner::Several(*a, *b),
                Some([Some(m), None]) => Owner::Member(*m),
                _ => Owner::Missing,
            }
        })
        .collect()
}

/// Whether `shape` is a `union` that the member list takes apart: all its parts are members.
fn is_group(design: &Design, members: &[ShapeId], shape: ShapeId) -> bool {
    matches!(
        design.shapes.get(shape.0).map(|s| &s.kind),
        Some(ShapeKind::Union)
    ) && {
        let parts = crate::assembly::leaf_members(design, shape);
        !parts.is_empty() && parts.iter().all(|p| members.contains(p))
    }
}

/// Which shapes are in the construction of one of `roots` (the roots included), by shape id.
pub fn construction_of(design: &Design, roots: &[ShapeId]) -> Vec<bool> {
    let mut found = vec![false; design.shapes.len()];
    let mut open = roots.to_vec();
    while let Some(id) = open.pop() {
        match found.get_mut(id.0) {
            Some(seen) if !*seen => *seen = true,
            _ => continue,
        }
        if let Some(shape) = design.shapes.get(id.0) {
            open.extend(shape.inputs.iter().copied());
        }
    }
    found
}

/// The two interface shapes of every connector, in connector order.
pub(crate) fn connector_shapes(design: &Design) -> Vec<[ShapeId; 2]> {
    let of = |i: usize| match design.interfaces.get(i) {
        Some(i) => i.face.shape,
        // No shape has this id: the connector belongs to no member.
        None => ShapeId(usize::MAX),
    };
    design
        .connectors
        .iter()
        .map(|c| [of(c.a), of(c.b)])
        .collect()
}

/// The errors of the connectors that do not do what they say in one of the deliverables `roots`:
/// see the module docs. Each connector is named once for each code. `solved` has the pose of each
/// deliverable's graph, so that none is solved twice.
pub(crate) fn diagnostics(
    design: &Design,
    roots: &[ShapeId],
    solved: &[(&AssemblyGraph, SolveResult)],
) -> Vec<Diagnostic> {
    let mut diags: Vec<Diagnostic> = Vec::new();
    if design.connectors.is_empty() {
        return diags;
    }
    let groups = joined_groups(design);
    let mut seen = BTreeSet::new();
    for &root in roots.iter().filter(|r| seen.insert(**r)) {
        for d in of_deliverable(design, root, &groups, solved) {
            if !diags.iter().any(|o| o.code == d.code && o.span == d.span) {
                diags.push(d);
            }
        }
    }
    diags
}

fn interface_name(design: &Design, interface: usize) -> &str {
    design
        .interfaces
        .get(interface)
        .map_or("", |i| i.face.name.as_str())
}

/// `E0336` and `E0337`: the connectors between the parts of one group with an interface that belongs
/// to two of them alike, or to several as a whole. A connector on several as a whole is right where
/// they stand in its seat already ([`group_off_seat`]); `pose` says where each part stands.
/// `unsolved` is the group where nothing places its parts: there a connector that could mean two of
/// them is right as well, if its two sides meet as they were built.
fn unclear_owners(
    design: &Design,
    graph: &AssemblyGraph,
    unsolved: Option<ShapeId>,
    pose: &dyn Fn(ShapeId) -> Transform,
) -> Vec<Diagnostic> {
    let members: Vec<ShapeId> = graph.parts.iter().map(|p| p.shape).collect();
    let shapes = connector_shapes(design);
    let found = owners(design, &members, shapes.as_flattened());
    let mut diags = Vec::new();
    let connectors = design.connectors.iter().enumerate();
    for ((ci, conn), sides) in connectors.zip(found.as_chunks::<2>().0) {
        let clear = |o: &Owner| matches!(o, Owner::Member(_));
        if sides.contains(&Owner::Missing) || sides.iter().all(clear) {
            continue;
        }
        let several = |o: &Owner| matches!(o, Owner::Several(..));
        let off = if sides.iter().any(several) {
            if unsolved.is_some_and(|group| meet_as_built(design, group, conn)) {
                continue;
            }
            None
        } else {
            match group_off_seat(design, graph, ci, *sides, pose) {
                Seat::Right => continue,
                Seat::Off(off) => Some(off),
                Seat::Unknown => None,
            }
        };
        for (interface, owner) in [conn.a, conn.b].into_iter().zip(sides) {
            let name = interface_name(design, interface);
            let what = conn.kind.name();
            let (message, code) = match *owner {
                Owner::Several(a, b) => {
                    let names = crate::assembly::member_display_names(design, graph);
                    let [a, b] = [a, b].map(|m| crate::assembly::member_in_words(&names, m));
                    (
                        format!(
                            "this {what} does not say which part it seats: the shape that provides \
                             `{name}` is in {a} and in {b} in the same way. Provide the interface \
                             on the one part that is meant (on its final solid)"
                        ),
                        "E0336",
                    )
                }
                Owner::Group => {
                    let group = design
                        .interfaces
                        .get(interface)
                        .and_then(|i| crate::assembly::source_name(design, i.face.shape));
                    let group = match group {
                        Some(g) => format!("the group `{g}`"),
                        None => "a group".to_string(),
                    };
                    let stays = match &off {
                        Some(off) => format!(
                            ": the group would stay where it was built, {off} from its seat"
                        ),
                        None => String::new(),
                    };
                    (
                        format!(
                            "this {what} joins {group} of several parts by its interface `{name}`, \
                             and a connector seats one part, not a group{stays}. Provide the \
                             interface on one of its parts and connect the others to that one, or \
                             make one body of them with `fuse`"
                        ),
                        "E0337",
                    )
                }
                Owner::Missing | Owner::Member(_) => continue,
            };
            let mut d = Diagnostic::error(message, conn.span).with_code(code);
            if let Some(i) = design.interfaces.get(interface) {
                d = d.with_label(Label::new(i.span, "its interface is provided here"));
            }
            diags.push(d);
        }
    }
    diags
}

/// Where a group stands to the seat its connector gives it.
enum Seat {
    Right,
    /// This far from it, in words.
    Off(String),
    /// Its parts do not stand to each other as they were built, or the seat cannot be derived.
    Unknown,
}

/// Where connector `ci`, with a group as one of its `sides` or as both, would put it: the two
/// sides are solved like the parts of an assembly of their own, a group as the one body it was
/// built as.
fn group_off_seat(
    design: &Design,
    graph: &AssemblyGraph,
    ci: usize,
    sides: [Owner; 2],
    pose: &dyn Fn(ShapeId) -> Transform,
) -> Seat {
    let Some(conn) = design.connectors.get(ci) else {
        return Seat::Unknown;
    };
    // Each side's shape and where it stands.
    let body = |interface: usize, owner: Owner| match owner {
        Owner::Member(m) => graph.parts.get(m).map(|p| (p.shape, pose(p.shape))),
        Owner::Group => {
            let group = design.interfaces.get(interface)?.face.shape;
            let mut parts = crate::assembly::leaf_members(design, group).into_iter();
            let at = pose(parts.next()?);
            parts
                .all(|p| apart(&at, &pose(p), [0.0; 3]).is_none())
                .then_some((group, at))
        }
        Owner::Missing | Owner::Several(..) => None,
    };
    let (Some(a), Some(b)) = (body(conn.a, sides[0]), body(conn.b, sides[1])) else {
        return Seat::Unknown;
    };
    // The part comes first, so that the group is what is placed.
    let group_first = sides[0] == Owner::Group;
    let (from, to) = if group_first { (b, a) } else { (a, b) };
    let edge = AssemblyEdge {
        a: usize::from(group_first),
        b: usize::from(!group_first),
        connector: ci,
    };
    let pair = AssemblyGraph {
        parts: [from.0, to.0]
            .into_iter()
            .enumerate()
            .map(|(index, shape)| SubPart { shape, index })
            .collect(),
        edges: vec![edge],
        dangling: Vec::new(),
    };
    let solved = crate::assembly::solve(design, &pair);
    let underivable = crate::assembly::connector_frame_diagnostics(design, &pair, &solved)
        .iter()
        .any(|d| d.code.as_deref() == Some("E0364"));
    let Some(seat) = solved.placement(1).filter(|_| !underivable) else {
        return Seat::Unknown;
    };
    match distance(design, &edge, 1, to.0, &from.1.compose(&seat), &to.1) {
        Some(off) => Seat::Off(off),
        None => Seat::Right,
    }
}

/// Whether the two mate frames of `conn` lie in each other where `group` has them, nothing placed.
fn meet_as_built(design: &Design, group: ShapeId, conn: &Connector) -> bool {
    let frame = |i: usize| {
        let found = crate::assembly::interface_member_frame(design, i, group);
        found.ok().flatten()
    };
    let (Some(a), Some(b)) = (frame(conn.a), frame(conn.b)) else {
        return false;
    };
    let wanted = a.compose(&crate::assembly::located_twist(design, conn, &[]));
    crate::assembly::connector_is_located(design, conn) && apart(&wanted, &b, [0.0; 3]).is_none()
}

/// The errors of one deliverable.
///
/// `E0338`: the connectors that would move a part from where it was built, between parts that no
/// solve places, because they are in a group that is no assembly, or because nothing joins them to
/// the first part. Also `E0364` / `E0365` / `E0776` between such parts, which the check of the
/// assembly itself cannot see. Silent where every part stands where its connectors would put it.
fn of_deliverable(
    design: &Design,
    root: ShapeId,
    joined: &BTreeMap<ShapeId, AssemblyGraph>,
    solved: &[(&AssemblyGraph, SolveResult)],
) -> Vec<Diagnostic> {
    let mut groups = groups_in(design, root);
    groups.retain(|g| joined.contains_key(g));
    let mut diags: Vec<Diagnostic> = Vec::new();
    if groups.is_empty() {
        return diags;
    }
    let top = crate::assembly::build_graph_for(design, root);
    let solved = match solved.iter().find(|(g, _)| **g == top) {
        Some((_, solved)) => solved,
        None => &crate::assembly::solve(design, &top),
    };
    let placed: BTreeMap<ShapeId, Option<Transform>> = top
        .parts
        .iter()
        .map(|p| (p.shape, solved.placement(p.index)))
        .collect();
    let pose = |s: ShapeId| {
        let at = placed.get(&s).copied().flatten();
        at.unwrap_or(Transform::IDENTITY)
    };
    let mut named = BTreeSet::new();
    for (group, graph) in groups.iter().filter_map(|g| joined.get_key_value(g)) {
        let unsolved = (graph.parts != top.parts).then_some(*group);
        diags.extend(unclear_owners(design, graph, unsolved, &pose));
        for joined in joined_parts(graph) {
            let solved_here = |p: &SubPart| matches!(placed.get(&p.shape), Some(Some(_)));
            if joined.parts.iter().all(solved_here) {
                continue;
            }
            let (seats, parent) = crate::assembly::solve_with_parents(design, &joined);
            for (m, edge) in parent.iter().enumerate() {
                let Some(edge) = edge.and_then(|e| joined.edges.get(e)) else {
                    continue;
                };
                let from = if edge.b == m { edge.a } else { edge.b };
                let (Some(seat_from), Some(seat)) = (seats.placement(from), seats.placement(m))
                else {
                    continue;
                };
                let (Some(part), Some(base)) = (joined.parts.get(m), joined.parts.get(from)) else {
                    continue;
                };
                let wanted = pose(base.shape).compose(&seat_from.inverse().compose(&seat));
                let Some(off) = distance(design, edge, m, part.shape, &wanted, &pose(part.shape))
                else {
                    continue;
                };
                if named.insert(edge.connector) {
                    let on_top = [base, part].map(|p| placed.contains_key(&p.shape));
                    let first = top.parts.first().filter(|_| on_top == [true; 2]);
                    diags.push(would_move(design, edge, m, &joined, &off, first));
                }
            }
            for d in crate::assembly::connector_frame_diagnostics(design, &joined, &seats) {
                let frames = matches!(d.code.as_deref(), Some("E0364" | "E0365" | "E0776"));
                if frames && !diags.contains(&d) {
                    diags.push(d);
                }
            }
        }
    }
    diags
}

/// How far a part stands from its seat ([`apart`]), measured at the interface the connector holds
/// it by.
fn distance(
    design: &Design,
    edge: &AssemblyEdge,
    member: usize,
    shape: ShapeId,
    seat: &Transform,
    built: &Transform,
) -> Option<String> {
    let conn = design.connectors.get(edge.connector)?;
    let interface = if edge.b == member { conn.b } else { conn.a };
    let at = crate::assembly::interface_member_frame(design, interface, shape)
        .ok()
        .flatten()
        .map_or([0.0; 3], |f| f.trans);
    apart(seat, built, at)
}

/// How far two poses of a body are from each other at its point `at`, in words; `None` where they
/// are the same within the tolerances of `E0365`.
fn apart(seat: &Transform, built: &Transform, at: [f64; 3]) -> Option<String> {
    let (p, q) = (seat.apply(at), built.apply(at));
    let off = (0..3).map(|i| (p[i] - q[i]).powi(2)).sum::<f64>().sqrt();
    let turn = built
        .inverse()
        .compose(seat)
        .axis_angle()
        .map_or(0.0, |(_, a)| a.abs());
    let moved = format!("{}mm", crate::joint::num(off));
    let turned = format!("{}°", crate::joint::num(turn.to_degrees()));
    match (off > 1e-3, turn > 1e-6) {
        (true, true) => Some(format!("{moved} and {turned}")),
        (true, false) => Some(moved),
        (false, true) => Some(turned),
        (false, false) => None,
    }
}

fn would_move(
    design: &Design,
    edge: &AssemblyEdge,
    member: usize,
    graph: &AssemblyGraph,
    off: &str,
    first: Option<&SubPart>,
) -> Diagnostic {
    let Some(conn) = design.connectors.get(edge.connector) else {
        return Diagnostic::error(
            "a connector of this design does not exist",
            crate::span::Span::new(0, 0),
        )
        .with_code("E0338");
    };
    let what = conn.kind.name();
    let part = |m: usize| {
        let interface = if edge.b == m { conn.b } else { conn.a };
        let name = graph
            .parts
            .get(m)
            .and_then(|p| crate::assembly::source_name(design, p.shape));
        match name {
            Some(n) => format!("`{n}`"),
            None => format!("the part of `{}`", interface_name(design, interface)),
        }
    };
    let (a, b, moved) = (part(edge.a), part(edge.b), part(member));
    let message = match first {
        Some(first) => {
            let first = match crate::assembly::source_name(design, first.shape) {
                Some(n) => format!("`{n}`"),
                None => "the first part".to_string(),
            };
            format!(
                "this {what} joins {a} and {b}, but nothing joins either of them to {first}, from \
                 which the parts of the assembly are placed: {moved} would stay where it was built, \
                 {off} from its seat. Connect one of the two to {first} (or to a part that is \
                 connected to it), or list one of them first"
            )
        }
        None => format!(
            "this {what} joins {a} and {b}, which are fused, moved or cut as one group, and only \
             an `assembly` places parts by their connectors: {moved} would stay where it was \
             built, {off} from its seat. Write `emit assembly(…)` with the parts, or build {moved} \
             where the connector puts it"
        ),
    };
    let mut d = Diagnostic::error(message, conn.span).with_code("E0338");
    if let Some(shape) = graph
        .parts
        .get(member)
        .and_then(|p| design.shapes.get(p.shape.0))
    {
        d = d.with_label(Label::new(shape.span, "it stays here, where it was built"));
    }
    d
}

/// Every group of parts in the construction of `root`: a `union` or a `fuse`. A `union` among the
/// parts of another group is taken apart like the members of an assembly, so it is none of its own.
/// The assembly itself, where `root` is one, is the first.
fn groups_in(design: &Design, root: ShapeId) -> Vec<ShapeId> {
    let mut groups = Vec::new();
    let mut seen = vec![false; design.shapes.len()];
    let mut open = vec![root];
    while let Some(id) = open.pop() {
        match seen.get_mut(id.0) {
            Some(seen) if !*seen => *seen = true,
            _ => continue,
        }
        let Some(shape) = design.shapes.get(id.0) else {
            continue;
        };
        if matches!(shape.kind, ShapeKind::Union | ShapeKind::Fuse) {
            groups.push(id);
            open.extend(crate::assembly::parts_of(design, &shape.inputs));
        } else {
            open.extend(shape.inputs.iter().copied());
        }
    }
    groups
}

/// The connector graph of every `union` and `fuse` of the design whose parts a connector joins: its
/// two sides are in the group, and not both in one part of it.
fn joined_groups(design: &Design) -> BTreeMap<ShapeId, AssemblyGraph> {
    let n = design.shapes.len();
    let mut built_from_it: Vec<Vec<usize>> = vec![Vec::new(); n];
    for (id, shape) in design.shapes.iter().enumerate() {
        for input in shape.inputs.iter().filter(|i| i.0 < id) {
            built_from_it[input.0].push(id);
        }
    }
    let mut parts: BTreeMap<usize, Vec<ShapeId>> = BTreeMap::new();
    let mut joined = BTreeSet::new();
    // Bit 0: the first interface's shape is in it; bit 1: the second's.
    let mut holds = vec![0u8; n];
    for sides in connector_shapes(design) {
        let mut marked = Vec::new();
        for (bit, side) in [1, 2].into_iter().zip(sides) {
            let mut open = vec![side.0];
            while let Some(id) = open.pop() {
                match holds.get_mut(id) {
                    Some(h) if *h & bit == 0 => {
                        if *h == 0 {
                            marked.push(id);
                        }
                        *h |= bit;
                    }
                    _ => continue,
                }
                open.extend(built_from_it[id].iter().copied());
            }
        }
        for &id in marked.iter().filter(|&&id| holds[id] == 3) {
            let shape = &design.shapes[id];
            if joined.contains(&ShapeId(id))
                || !matches!(shape.kind, ShapeKind::Union | ShapeKind::Fuse)
            {
                continue;
            }
            let parts = parts
                .entry(id)
                .or_insert_with(|| crate::assembly::parts_of(design, &shape.inputs));
            let mut with_a_side = parts
                .iter()
                .filter_map(|p| holds.get(p.0).copied().filter(|h| *h != 0));
            let in_one_part = with_a_side.next() == Some(3) && with_a_side.next().is_none();
            if !in_one_part {
                joined.insert(ShapeId(id));
            }
        }
        for id in marked {
            holds[id] = 0;
        }
    }
    joined
        .into_iter()
        .filter_map(|g| {
            let parts = parts.remove(&g.0)?;
            Some((g, crate::assembly::graph_over(design, parts)))
        })
        .collect()
}

/// The parts of `graph` that its connectors join to each other, one graph for each such set of two
/// or more, the parts in the same order.
fn joined_parts(graph: &AssemblyGraph) -> Vec<AssemblyGraph> {
    let n = graph.parts.len();
    let mut set: Vec<usize> = (0..n).collect();
    // Each part takes the smallest number among those it is joined to, until nothing changes.
    let mut changed = true;
    while changed {
        changed = false;
        for e in &graph.edges {
            let (a, b) = (set[e.a], set[e.b]);
            if a != b {
                set[e.a] = a.min(b);
                set[e.b] = a.min(b);
                changed = true;
            }
        }
    }
    (0..n)
        .filter_map(|first| {
            let members: Vec<usize> = (0..n).filter(|&m| set[m] == first).collect();
            if members.len() < 2 {
                return None;
            }
            let index = |m: usize| members.iter().position(|&x| x == m);
            Some(AssemblyGraph {
                parts: members
                    .iter()
                    .enumerate()
                    .map(|(index, &m)| SubPart {
                        shape: graph.parts[m].shape,
                        index,
                    })
                    .collect(),
                edges: graph
                    .edges
                    .iter()
                    .filter_map(|e| {
                        Some(AssemblyEdge {
                            a: index(e.a)?,
                            b: index(e.b)?,
                            connector: e.connector,
                        })
                    })
                    .collect(),
                dangling: Vec::new(),
            })
        })
        .collect()
}
