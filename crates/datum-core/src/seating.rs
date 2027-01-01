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
//!  4. the shape is a `union`, and its PARTS are members by themselves;
//!  5. it holds COPIES of it (`mirror`, a pattern), which have no single frame;
//!  6. it was only cut WITH it, or takes its OUTLINE from it: the shape is a tool of a `cut` (a jig
//!     cut with the lid), or the part that a channel is made for.
//!
//! The closest member is the owner. Where two are equally close, the connector could mean either:
//! if they stand to each other as they were built (the halves of a body that was split after its
//! holes were cut), each puts the other part in the same place, and one is taken ([`settle`]); else
//! that is an error (`E0336`), never a choice. There is nothing to choose where both sides are in
//! the same members and each of these joins the two parts in a group inside it, in which they stand to
//! each other alike (placed copies of a glued pair): the connector holds inside each
//! ([`holds_inside_each`]). A `union` that the assembly takes apart is no
//! member, but a group of them, and no copy of it takes its connector.
//!
//! A group INSIDE a part (a `fuse`, or a `union` that is moved, cut, … as one) is placed by its own
//! connectors and by nothing else: its first part stays where it was built, the parts that a connector
//! joins to it, over any number of parts, stand in their seats, all others stay as they were built.
//! What an assembly does with one of these shapes as a member of its own does not reach in there. The
//! seats are known when the design is evaluated ([`seats`]), and another evaluation builds each such
//! group with its parts moved there ([`Design::seat_operands`]), one more for each group that is inside
//! another one (`E0335`). So to everything that reads the design they are moves like those of the
//! author, and there is one answer to where a part stands; only [`Design::seated`] tells them apart:
//! such a part is still the part ([`step`]).
//!
//! [`diagnostics`] then rejects each connector that nothing follows although it would move a part: one
//! on a whole group (`E0337`), and one between parts that nothing joins to the first part of their
//! assembly or group (`E0338`). Parts that were built in their seats are right as they are, and a group
//! inside a part has nothing to do with a connector that is followed elsewhere
//! ([`Joined::followed_elsewhere`]).

use std::collections::{BTreeMap, BTreeSet};

use crate::assembly::{AssemblyEdge, AssemblyGraph, SolveResult, SubPart, Transform};
use crate::diag::{Diagnostic, Label};
use crate::ir::{Connector, ConnectorKind, Design, Shape, ShapeId, ShapeKind};
use crate::span::Span;
use crate::units::Quantity;

/// The member of a deliverable that a shape belongs to ([`owners`]).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Owner {
    /// It is in no member's construction.
    Missing,
    /// The one member that is closest to it.
    Member(usize),
    /// These two members (the first two, in member order) are equally close to it.
    Several(usize, usize),
    /// It is a `union` that the member list takes apart, or whose parts are members by themselves
    /// while no member is closer to it: no single member.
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
pub(crate) enum Step {
    /// The shape is made from it: it is its material, added to or cut, where it was built.
    Made,
    Moved,
    Copied,
    /// It gives the shape no material: it is cut WITH it, or takes its size, its outline or a choice
    /// of edges from it.
    Tool,
}

/// Every kind is named here, so that nobody adds one without a word on its operands. A part in its seat
/// inside a group is that part, although it was moved there.
pub(crate) fn step(design: &Design, shape: &Shape, operand: usize) -> Step {
    match &shape.kind {
        _ if design.seated.contains_key(&shape.id) => Step::Made,
        ShapeKind::Translate { .. } | ShapeKind::Rotate { .. } => Step::Moved,
        ShapeKind::Mirror { .. } => Step::Copied,
        // (The second operand is the axis.)
        ShapeKind::LinearPattern { .. } | ShapeKind::CircularPattern { .. } => match operand {
            0 => Step::Copied,
            _ => Step::Tool,
        },
        // Their material is that of all operands.
        ShapeKind::Union | ShapeKind::Fuse | ShapeKind::Intersect | ShapeKind::Stitch => Step::Made,
        // The first operand is the body, the second what it is cut with.
        ShapeKind::Cut | ShapeKind::CutOpt
        // … the axis of the bore
        | ShapeKind::BoreHole { .. }
        // … the region that says which edges are meant
        | ShapeKind::FilletIn { .. }
        | ShapeKind::ChamferIn { .. }
        // … the foreign part that the pocket, the bevel or the channel is made FOR.
        | ShapeKind::PocketToFit { .. }
        | ShapeKind::InsertionBevel { .. }
        | ShapeKind::InsertionChannel { .. } => match operand {
            0 => Step::Made,
            _ => Step::Tool,
        },
        // One operand, the body or the surface.
        ShapeKind::Fillet { .. }
        | ShapeKind::FilletEdges { .. }
        | ShapeKind::Chamfer { .. }
        | ShapeKind::ChamferEdges { .. }
        | ShapeKind::Shell { .. }
        | ShapeKind::TrimSurface { .. }
        | ShapeKind::Thicken { .. }
        // Nothing is known of this one.
        | ShapeKind::Opaque => Step::Made,
        // The space that the operand moves through. The part itself is somewhere else.
        ShapeKind::SweptVolume { .. } => Step::Tool,
        // Made from numbers and profiles; an operand is the axis they stand on.
        ShapeKind::Axis
        | ShapeKind::SurfacePatch { .. }
        | ShapeKind::Cylinder { .. }
        | ShapeKind::Cone { .. }
        | ShapeKind::Box { .. }
        | ShapeKind::Revolve { .. }
        | ShapeKind::Sphere { .. }
        | ShapeKind::RevolveProfile { .. }
        | ShapeKind::Extrude { .. }
        | ShapeKind::Sweep { .. }
        | ShapeKind::SweepSections { .. }
        | ShapeKind::Loft { .. }
        | ShapeKind::PlacedLoft { .. }
        | ShapeKind::Gear { .. }
        | ShapeKind::RingGear { .. }
        | ShapeKind::Worm { .. }
        | ShapeKind::BevelGear { .. }
        | ShapeKind::ImportedSolid { .. }
        | ShapeKind::ImportedAssembly { .. } => Step::Tool,
    }
}

/// The operands of a shape, and how each goes into it. A `union` whose parts were put into their seats
/// is also made from the `union` that it stands for, which is none of its inputs.
pub(crate) fn operands<'d>(
    design: &'d Design,
    shape: &'d Shape,
) -> impl Iterator<Item = (Step, ShapeId)> + 'd {
    let inputs = shape.inputs.iter().enumerate();
    let own = inputs.map(|(operand, &input)| (step(design, shape, operand), input));
    let group = design.seated.get(&shape.id).copied();
    let group = group.filter(|_| matches!(shape.kind, ShapeKind::Union));
    own.chain(group.map(|of| (Step::Made, of)))
        .filter(|(_, input)| input.0 < shape.id.0)
}

/// How a member is related to a shape in its construction: how often the shape is cut away on the
/// way (a jig cut with a plate is farther from the plate's own hole cutter than the plate), then one
/// of the kinds below. Smaller is closer.
pub(crate) type Kinship = usize;

pub(crate) const ITSELF: Kinship = 0;
const MADE: Kinship = 1;
const MOVED: Kinship = 2;
/// The shape is a `union` whose parts are members by themselves. No member is related so.
const IN_PARTS: Kinship = 3;
const COPIED: Kinship = 4;
const KINDS: usize = 5;
/// More cuts within cuts than this count as this many.
const MAX_TOOLS: usize = 3;
const KINSHIPS: usize = KINDS * (MAX_TOOLS + 1);

pub(crate) fn along(kinship: Kinship, step: Step) -> Kinship {
    let (tools, kind) = (kinship / KINDS, kinship % KINDS);
    let (tools, kind) = match step {
        Step::Made => (tools, kind.max(MADE)),
        Step::Moved => (tools, kind.max(MOVED)),
        Step::Copied => (tools, kind.max(COPIED)),
        Step::Tool => ((tools + 1).min(MAX_TOOLS), kind.max(MADE)),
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

/// The owner of a shape, and how closely it is related to it (`usize::MAX` where there is none).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
struct Held {
    by: Owner,
    kinship: Kinship,
}

/// A `union` whose parts are members by themselves.
const IN_ITS_PARTS: Held = Held {
    by: Owner::Group,
    kinship: IN_PARTS,
};

/// The owner of each shape of `of` among the members of `graph`: the rule of the module docs. (The
/// edges of the graph are not read, they are made from this: [`connect`].)
pub fn owners(design: &Design, graph: &AssemblyGraph, of: &[ShapeId]) -> Vec<Owner> {
    let held = holders(design, graph, of);
    held.into_iter().map(|h| h.by).collect()
}

/// [`owners`], and how close each is. One pass over the design; a shape's operands always have
/// smaller ids.
fn holders(design: &Design, graph: &AssemblyGraph, of: &[ShapeId]) -> Vec<Held> {
    let members: Vec<ShapeId> = graph.parts.iter().map(|p| p.shape).collect();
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
        if operands(design, shape).any(|(_, i)| slot[i.0].is_some()) {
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
        for (step, input) in operands(design, shape) {
            let Some(to) = slot_of(input) else {
                continue;
            };
            for (kinship, found) in here.iter().enumerate() {
                for &m in found.iter().flatten() {
                    relate(&mut related[to], along(kinship, step), m);
                }
            }
        }
    }
    of.iter()
        .map(|&s| {
            // `groups` is in the order of the ids.
            if graph.groups.binary_search(&s).is_ok() {
                return Held {
                    by: Owner::Group,
                    kinship: ITSELF,
                };
            }
            let mut closest = slot_of(s)
                .into_iter()
                .flat_map(|at| related[at].iter().enumerate())
                .filter_map(|(kinship, found)| {
                    let by = match *found {
                        [Some(a), Some(b)] => Owner::Several(a, b),
                        [Some(m), None] => Owner::Member(m),
                        [None, _] => return None,
                    };
                    Some(Held { by, kinship })
                });
            let settled = graph.settled.iter().find(|(of, _)| *of == s);
            match (closest.next(), settled) {
                (Some(Held { kinship, .. }), Some(&(_, m))) => Held {
                    by: Owner::Member(m),
                    kinship,
                },
                (Some(held), None) if held.kinship < IN_PARTS => held,
                _ if parts_are_members(design, &members, s) => IN_ITS_PARTS,
                (Some(held), None) => held,
                (None, _) => Held {
                    by: Owner::Missing,
                    kinship: usize::MAX,
                },
            }
        })
        .collect()
}

/// Whether `shape` is a `union` and all its parts are members.
fn parts_are_members(design: &Design, members: &[ShapeId], shape: ShapeId) -> bool {
    is_union(design, shape) && {
        let parts = crate::assembly::leaf_members(design, shape);
        !parts.is_empty() && parts.iter().all(|p| members.contains(p))
    }
}

fn is_group(shape: &Shape) -> bool {
    matches!(shape.kind, ShapeKind::Union | ShapeKind::Fuse)
}

/// The parts of a group, none of any other shape. (Those in it that are seated are what was moved there.)
pub(crate) fn parts_of_group(design: &Design, shape: &Shape) -> Vec<ShapeId> {
    match is_group(shape) {
        true => crate::assembly::parts_of(design, &shape.inputs),
        false => Vec::new(),
    }
}

pub(crate) fn is_union(design: &Design, shape: ShapeId) -> bool {
    let shape = design.shapes.get(shape.0);
    shape.is_some_and(|s| matches!(s.kind, ShapeKind::Union))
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
            open.extend(operands(design, shape).map(|(_, input)| input));
        }
    }
    found
}

/// Where the gears of a `gear_drive` are in an assembly.
#[derive(Clone, Debug, PartialEq)]
pub struct GearSeat {
    /// Index into [`Design::gear_drives`].
    pub drive: usize,
    /// Per gear the member that has its teeth, and the gear's own frame on it (or why that cannot be told).
    pub on: [Option<Seated>; 2],
}

impl GearSeat {
    /// The members of both, where the assembly has both.
    pub fn members(&self) -> Option<[usize; 2]> {
        match &self.on {
            [Some(a), Some(b)] => Some([a.0, b.0]),
            _ => None,
        }
    }
}

/// The member that has the teeth, and the frame that they were drawn in on it (or why that cannot be told).
pub type Seated = (usize, Result<Transform, String>);

/// The part of `graph` that is made with the solid `of`, and in it the gear or rack `teeth` that this was made with.
pub(crate) fn seat_of(
    design: &Design,
    graph: &AssemblyGraph,
    of: ShapeId,
    teeth: ShapeId,
) -> Option<Seated> {
    let rack = design.rack_drives.iter().any(|d| d.rack == teeth);
    let what = if rack { "rack" } else { "gear" };
    // (A group is no member, its parts are.)
    let found = closest_kin(design, graph, of).map(|found| (of, found));
    let (of, (kinship, members)) = found.or_else(|| {
        let part = part_with(design, of, teeth)?;
        Some((part, closest_kin(design, graph, part)?))
    })?;
    let member = *members.first()?;
    let shape = graph.parts.get(member)?.shape;
    let frame = if members.len() > 1 {
        Err(format!("several parts of the assembly are made from this {what} alike: name the one that is meant"))
    } else if kinship > MOVED || !is_made_with(design, of, teeth) {
        Err(format!(
            "its part only has a mirror image, a pattern or the cut of this {what}, not its teeth"
        ))
    } else {
        crate::assembly::path_transform(design, shape, of)
            .and_then(|on| Ok(on.compose(&crate::assembly::path_transform(design, of, teeth)?)))
            .map_err(|why| {
                format!(
                    "where the teeth of a {what} stand in its part cannot be told: {why}. (Turned copies of a gear, \
                     cut to one another, stand at two places, and their teeth are thinner than the drawn ones: \
                     take one gear.)"
                )
            })
    };
    Some((member, frame))
}

/// The [`GearSeat`] of every `gear_drive` of which `graph` has a gear.
pub(crate) fn gear_seats(design: &Design, graph: &AssemblyGraph) -> Vec<GearSeat> {
    let drives = design.gear_drives.iter().enumerate();
    let all = drives.map(|(drive, d)| GearSeat {
        drive,
        on: d
            .gears
            .map(|gear| seat_of(design, graph, gear.operand, gear.shape)),
    });
    all.filter(|s| s.on.iter().any(Option::is_some)).collect()
}

/// The part of the group `of` that is made with `shape`. `None`: `of` is no group.
fn part_with(design: &Design, of: ShapeId, shape: ShapeId) -> Option<ShapeId> {
    let mut at = of;
    // (Its operands have smaller ids.)
    while is_union(design, at) {
        let inputs = design.shapes[at.0].inputs.iter();
        at = *inputs
            .into_iter()
            .find(|&&i| construction_of(design, &[i])[shape.0])?;
    }
    (at != of).then_some(at)
}

/// Per shape the kinships it has to `shape`, one bit for each.
fn kin_of(design: &Design, shape: ShapeId) -> Vec<u32> {
    // (Its operands have smaller ids.)
    let mut kin = vec![0u32; design.shapes.len()];
    for (id, made) in design.shapes.iter().enumerate().skip(shape.0) {
        let mut found = u32::from(id == shape.0) << ITSELF;
        for (step, input) in operands(design, made) {
            let of_input = (0..KINSHIPS).filter(|k| kin[input.0] >> k & 1 == 1);
            found |= of_input.fold(0, |all, k| all | 1 << along(k, step));
        }
        kin[id] = found;
    }
    kin
}

/// Whether `shape` is `root` or a part of it, at most moved: no tool that it was cut with, no copy.
pub(crate) fn is_made_with(design: &Design, root: ShapeId, shape: ShapeId) -> bool {
    let kin = kin_of(design, shape).get(root.0).copied().unwrap_or(0);
    kin != 0 && kin.trailing_zeros() as Kinship <= MOVED
}

/// All members of `graph` that are related to `shape` in the closest way, in member order.
fn closest_members(design: &Design, graph: &AssemblyGraph, shape: ShapeId) -> Vec<usize> {
    closest_kin(design, graph, shape).map_or(Vec::new(), |found| found.1)
}

/// [`closest_members`] with how closely they are related; `None` where no member is.
fn closest_kin(
    design: &Design,
    graph: &AssemblyGraph,
    shape: ShapeId,
) -> Option<(Kinship, Vec<usize>)> {
    let kin = kin_of(design, shape);
    let closest = |p: &SubPart| {
        let kin = kin.get(p.shape.0).copied().filter(|k| *k != 0)?;
        Some((kin.trailing_zeros(), p.index))
    };
    let found: Vec<(u32, usize)> = graph.parts.iter().filter_map(closest).collect();
    let least = found.iter().map(|(k, _)| *k).min();
    let is_least = found.into_iter().filter(|(k, _)| Some(*k) == least);
    let members = is_least.map(|(_, m)| m).collect();
    Some((least? as Kinship, members))
}

/// The connector graph over the parts of `graph`, which has these only (all of the `roots`): who owns the
/// two sides of each connector, and so what it joins.
pub(crate) fn connect(
    design: &Design,
    roots: &[ShapeId],
    mut graph: AssemblyGraph,
) -> AssemblyGraph {
    let shapes = connector_shapes(design, &graph);
    let mut sides = connector_sides(design, &graph, &shapes);
    graph.settled = settle(design, &graph, &sides, &shapes);
    if !graph.settled.is_empty() {
        sides = connector_sides(design, &graph, &shapes);
    }
    for (connector, held) in sides.iter().enumerate() {
        if let Some(edges) = attached_to_a_group(design, roots, &graph, connector, &shapes, held) {
            graph.edges.extend(edges);
            continue;
        }
        match joins(held.map(|h| h.by), connector) {
            Some(edge) => graph.edges.push(edge),
            // A self-loop or an interface with no single owner positions nothing ([`diagnostics`]).
            None => graph.dangling.push(connector),
        }
    }
    graph
}

fn joins(sides: [Owner; 2], connector: usize) -> Option<AssemblyEdge> {
    let [a, b] = [sides[0].member()?, sides[1].member()?];
    (a != b).then_some(AssemblyEdge { a, b, connector })
}

/// The edges of an `attach` to a marked group that the member list takes apart: it fixes every part of it
/// to the part, but for one that the assembly (of these `roots`) also has by itself: that one is made.
fn attached_to_a_group(
    design: &Design,
    roots: &[ShapeId],
    graph: &AssemblyGraph,
    connector: usize,
    shapes: &[[ShapeId; 2]],
    held: &[Held; 2],
) -> Option<Vec<AssemblyEdge>> {
    let kind = design.connectors.get(connector).map(|c| c.kind);
    let group = shapes.get(connector)?[1];
    if kind != Some(ConnectorKind::Attach) || !graph.groups.contains(&group) {
        return None;
    }
    let a = held[0].by.member()?;
    let as_built = |m: ShapeId| design.seated.get(&m).copied().unwrap_or(m);
    let bought = |shape| design.is_reference(shape);
    let bought = crate::part_plan::reference_only(design, roots.iter().copied(), bought);
    let bought: BTreeSet<ShapeId> = bought.into_iter().map(as_built).collect();
    let members = crate::assembly::leaf_members(design, group).into_iter();
    let members = members.map(as_built).filter(|part| bought.contains(part));
    let members: BTreeSet<ShapeId> = members.collect();
    let parts = graph.parts.iter().enumerate();
    let of_group = parts.filter(|(b, p)| *b != a && members.contains(&p.shape));
    Some(
        of_group
            .map(|(b, _)| AssemblyEdge { a, b, connector })
            .collect(),
    )
}

/// Which of several equally close members is taken for an interface shape, for those shapes where the
/// choice makes no difference:
///
///  - other connectors join all of these members to each other as they were built, also when the
///    joints of a mechanism move; or
///  - they stand as they were built, and so does all that is joined to them there, in its seat.
///
/// The one that is taken is the first of the list, or the first that the assembly places.
fn settle(
    design: &Design,
    graph: &AssemblyGraph,
    sides: &[[Held; 2]],
    shapes: &[[ShapeId; 2]],
) -> Vec<(ShapeId, usize)> {
    let mut open: BTreeMap<ShapeId, Vec<usize>> = BTreeMap::new();
    for (held, &shape) in sides.as_flattened().iter().zip(shapes.as_flattened()) {
        if matches!(held.by, Owner::Several(..)) {
            open.entry(shape)
                .or_insert_with(|| closest_members(design, graph, shape));
        }
    }
    // Where the members have the shape has to be the same as well.
    open.retain(|&shape, among| {
        let place = |&m: &usize| {
            let member = graph.parts.get(m)?.shape;
            crate::assembly::path_transform(design, member, shape).ok()
        };
        let first = among.first().and_then(place);
        let same = |p: Transform| first.is_some_and(|f| apart(&f, &p, [0.0; 3]).is_none());
        among.iter().all(|m| place(m).is_some_and(same))
    });
    if open.is_empty() {
        return Vec::new();
    }
    let owner = |taken: &BTreeMap<ShapeId, usize>, held: &Held, shape: &ShapeId| {
        let taken = taken.get(shape).map(|&m| Owner::Member(m));
        taken.unwrap_or(held.by)
    };
    let edges = |taken: &BTreeMap<ShapeId, usize>| -> Vec<AssemblyEdge> {
        let sides = sides.iter().zip(shapes).enumerate();
        let edge = |(connector, (held, on)): (usize, (&[Held; 2], &[ShapeId; 2]))| {
            let owners = [0, 1].map(|i| owner(taken, &held[i], &on[i]));
            joins(owners, connector)
        };
        sides.filter_map(edge).collect()
    };
    // Every joint in its pose, and half a millimetre or half a radian further.
    let as_modeled = crate::mechanism::full_coords(design, &[]);
    let moved = as_modeled
        .iter()
        .map(|joint| joint.iter().map(|q| q + 0.5).collect());
    let coords: [Vec<Vec<f64>>; 2] = [moved.collect(), as_modeled];
    // What is taken joins parts, which can hold the members that have another shape together.
    let mut taken = BTreeMap::new();
    let mut standing;
    loop {
        let with_these = AssemblyGraph {
            settled: taken.iter().map(|(&s, &m)| (s, m)).collect(),
            edges: edges(&taken),
            ..graph.clone()
        };
        let [moved, modeled] =
            [&coords[0], &coords[1]].map(|c| Standing::new(design, &with_these, c));
        let together = |among: &[usize]| {
            let first = among.first().copied().unwrap_or(0);
            among
                .iter()
                .all(|&m| moved.together(first, m) && modeled.together(first, m))
        };
        let before = taken.len();
        for (&shape, among) in open.iter().filter(|(_, among)| together(among)) {
            taken.entry(shape).or_insert(among[0]);
        }
        standing = modeled;
        if taken.len() == before {
            break;
        }
    }
    // The others, if nothing moves whichever is taken.
    let mut choice = taken.clone();
    for (&shape, among) in &open {
        let placed = among.iter().find(|&&m| standing.is_placed(m));
        if let Some(&m) = placed.or(among.first()) {
            choice.entry(shape).or_insert(m);
        }
    }
    let mut idle = vec![true; sides.len()];
    for edge in edges(&choice) {
        let part = |m: usize| graph.parts.get(m).map(|p| p.shape);
        let (Some(a), Some(b)) = (part(edge.a), part(edge.b)) else {
            continue;
        };
        let pair = pair_of([a, b], AssemblyEdge { a: 0, b: 1, ..edge });
        let seat = crate::assembly::solve(design, &pair).placement(1);
        idle[edge.connector] = seat.as_ref().is_some_and(stands_as_built)
            && standing.is_as_built(edge.a)
            && standing.is_as_built(edge.b);
    }
    for (&shape, among) in &open {
        let mut on_it = shapes
            .iter()
            .zip(&idle)
            .filter(|(on, _)| on.contains(&shape));
        if among.iter().all(|&m| standing.is_as_built(m)) && on_it.all(|(_, idle)| *idle) {
            if let Some(&m) = choice.get(&shape) {
                taken.entry(shape).or_insert(m);
            }
        }
    }
    taken.into_iter().collect()
}

/// Two parts and the connector that joins them.
fn pair_of(parts: [ShapeId; 2], edge: AssemblyEdge) -> AssemblyGraph {
    let parts = parts.into_iter().enumerate();
    AssemblyGraph {
        parts: parts
            .map(|(index, shape)| SubPart { shape, index })
            .collect(),
        edges: vec![edge],
        ..Default::default()
    }
}

/// Where the parts of a graph stand to each other.
struct Standing {
    /// The first of the parts that each one is joined to, and its pose to that one.
    of: Vec<(usize, Transform)>,
}

impl Standing {
    fn new(design: &Design, graph: &AssemblyGraph, coords: &[Vec<f64>]) -> Self {
        let mut of: Vec<(usize, Transform)> = (0..graph.parts.len())
            .map(|m| (m, Transform::IDENTITY))
            .collect();
        for (members, joined) in joined_parts(graph) {
            let solved = crate::assembly::walk_with(design, &joined, coords).0;
            for (i, &m) in members.iter().enumerate() {
                if let Some(pose) = solved.placement(i) {
                    of[m] = (members[0], pose);
                }
            }
        }
        Self { of }
    }

    /// Whether the two parts are joined, and stand to each other as they were built.
    fn together(&self, a: usize, b: usize) -> bool {
        match (self.of.get(a), self.of.get(b)) {
            (Some((x, p)), Some((y, q))) => x == y && apart(p, q, [0.0; 3]).is_none(),
            _ => false,
        }
    }

    /// Whether the assembly places the part: it is joined to the first one, or is that one.
    fn is_placed(&self, m: usize) -> bool {
        self.of.get(m).is_some_and(|(first, _)| *first == 0)
    }

    /// Whether the part stands where it was built.
    fn is_as_built(&self, m: usize) -> bool {
        !self.is_placed(m) || self.of.get(m).is_some_and(|(_, p)| stands_as_built(p))
    }
}

/// The holders of the two sides of every connector, which are on these `shapes`. A member that shows
/// both sides to each other as they were built (a view of the assembly) never takes the connector of
/// a `union` whose parts are members by themselves: these are what is joined. (Unless the `union` is
/// joined to one of its own parts, which it always shows as built.)
fn connector_sides(
    design: &Design,
    graph: &AssemblyGraph,
    shapes: &[[ShapeId; 2]],
) -> Vec<[Held; 2]> {
    let mut sides = holders(design, graph, shapes.as_flattened());
    let members: Vec<ShapeId> = graph.parts.iter().map(|p| p.shape).collect();
    for (held, on) in sides.as_chunks_mut::<2>().0.iter_mut().zip(shapes) {
        for (side, [this, other]) in held.iter_mut().zip([[on[0], on[1]], [on[1], on[0]]]) {
            let Owner::Member(m) = side.by else { continue };
            let is_view = || {
                let member = members.get(m).copied()?;
                let place = |s| crate::assembly::path_transform(design, member, s).ok();
                Some(apart(&place(this)?, &place(other)?, [0.0; 3]).is_none())
            };
            let has =
                |a: ShapeId, b: ShapeId| construction_of(design, &[a]).get(b.0) == Some(&true);
            if parts_are_members(design, &members, this)
                && is_view() == Some(true)
                && !has(this, other)
                && !has(other, this)
            {
                *side = IN_ITS_PARTS;
            }
        }
    }
    let mut sides = sides.as_chunks::<2>().0.to_vec();
    // Two interfaces of which one member was taken for both, although they do not meet in it: these
    // two are meant to be joined, and nothing tells how.
    for ((held, on), conn) in sides.iter_mut().zip(shapes).zip(&design.connectors) {
        let settled = |s: &ShapeId| graph.settled.iter().any(|(of, _)| of == s);
        let one = held[0].by.member().filter(|_| held[0].by == held[1].by);
        let Some(&one) = one.and_then(|m| members.get(m)) else {
            continue;
        };
        if on.iter().all(settled) && !meet_as_built(design, one, conn) {
            for (side, &shape) in held.iter_mut().zip(on) {
                if let [a, b, ..] = closest_members(design, graph, shape)[..] {
                    side.by = Owner::Several(a, b);
                }
            }
        }
    }
    sides
}

/// The two interface shapes of every connector in the deliverable of `graph`, in connector order.
pub(crate) fn connector_shapes(design: &Design, graph: &AssemblyGraph) -> Vec<[ShapeId; 2]> {
    let of = |i: usize| graph.shape_of(design, i);
    design
        .connectors
        .iter()
        .map(|c| [of(c.a), of(c.b)])
        .collect()
}

/// Whether the two sides of connector `ci` are two parts of the group `id`.
fn joins_parts(groups: &BTreeMap<ShapeId, Group>, id: ShapeId, ci: usize) -> bool {
    let sides = groups.get(&id).and_then(|g| g.sides.get(ci));
    sides.is_some_and(
        |s| matches!([s[0].by, s[1].by], [Owner::Member(a), Owner::Member(b)] if a != b),
    )
}

/// Which shapes in the material of some shapes join the two sides of a connector.
struct Made {
    /// The shapes that are such a group, or are made from one.
    has: BTreeSet<ShapeId>,
    /// The groups whose parts it joins.
    joining: Vec<ShapeId>,
}

/// Where connector `ci` is made in the material of `from` (they included). A group is taken apart
/// with the `union`s in it, one of which may be what joins the two sides.
fn made_in(
    design: &Design,
    groups: &BTreeMap<ShapeId, Group>,
    ci: usize,
    from: &[ShapeId],
) -> Made {
    // Per shape whether it joins them itself, and the shapes it holds.
    let mut within: BTreeMap<ShapeId, (bool, BTreeSet<ShapeId>)> = BTreeMap::new();
    let mut joining = Vec::new();
    let mut open = from.to_vec();
    while let Some(id) = open.pop() {
        let Some(shape) = design.shapes.get(id.0) else {
            continue;
        };
        if within.contains_key(&id) {
            continue;
        }
        let mut here = false;
        let mut parts = BTreeSet::new();
        if is_group(shape) {
            let mut unions = vec![id];
            let mut taken_apart = BTreeSet::new();
            // (Not the group that a seated one stands for: it is the same one.)
            let mut inner = shape.inputs.clone();
            while let Some(part) = inner.pop() {
                match design.shapes.get(part.0) {
                    Some(union) if matches!(union.kind, ShapeKind::Union) => {
                        if taken_apart.insert(part) {
                            unions.push(part);
                            inner.extend(&union.inputs);
                        }
                    }
                    _ => drop(parts.insert(part)),
                }
            }
            for union in unions {
                if joins_parts(groups, union, ci) {
                    joining.push(union);
                    here = true;
                }
            }
        } else {
            let material = operands(design, shape).filter(|(step, _)| *step != Step::Tool);
            parts.extend(material.map(|(_, input)| input));
        }
        open.extend(&parts);
        within.insert(id, (here, parts));
    }
    // (A shape's operands have smaller ids.)
    let mut has = BTreeSet::new();
    for (id, (here, parts)) in within {
        if here || parts.iter().any(|p| has.contains(p)) {
            has.insert(id);
        }
    }
    Made { has, joining }
}

/// Whether connector `ci` of `graph` joins no two of its members, but two parts inside each of those
/// it could mean: both sides (`sides`, on the shapes `on`) are material of the same members, the
/// material of each of these has one of the `groups` in which the two sides are two parts, and the
/// two stand to each other the same way in all of these groups.
fn holds_inside_each(
    design: &Design,
    groups: &BTreeMap<ShapeId, Group>,
    graph: &AssemblyGraph,
    ci: usize,
    sides: &[Held; 2],
    on: &[ShapeId; 2],
) -> bool {
    // (A kinship of `KINDS` or more goes through a tool.)
    let is_material = |h: &Held| matches!(h.by, Owner::Several(..)) && h.kinship < KINDS;
    if !sides.iter().all(is_material) {
        return false;
    }
    let [members, others] = on.map(|shape| closest_members(design, graph, shape));
    if members != others {
        return false;
    }
    let members = members.iter().filter_map(|&m| graph.parts.get(m));
    let members: Vec<ShapeId> = members.map(|p| p.shape).collect();
    let made = made_in(design, groups, ci, &members);
    let has_it = |m: &ShapeId| made.has.contains(m);
    members.iter().all(has_it) && stands_alike(design, ci, &made.joining)
}

/// Whether the two sides of connector `ci` stand to each other the same way in all of the groups
/// `joining` them. (No, where that cannot be told of two different ones.)
fn stands_alike(design: &Design, ci: usize, joining: &[ShapeId]) -> bool {
    let [first, rest @ ..] = joining else {
        return true;
    };
    if rest.is_empty() {
        return true;
    }
    let Some(conn) = design.connectors.get(ci) else {
        return false;
    };
    // The second side's frame as the first side's has it.
    let between = |group: ShapeId| {
        let frame = |i| {
            let found = crate::assembly::interface_member_frame(design, i, group);
            found.ok().flatten()
        };
        Some(frame(conn.a)?.inverse().compose(&frame(conn.b)?))
    };
    let Some(wanted) = between(*first) else {
        return false;
    };
    let alike = |&group: &ShapeId| {
        between(group).is_some_and(|here| apart(&wanted, &here, [0.0; 3]).is_none())
    };
    rest.iter().all(alike)
}

/// The errors of the connectors that do not do what they say in one of the deliverables `roots`:
/// see the module docs. Each connector is named once for each code. `solved` has the pose of each
/// deliverable's graph, so that none is solved twice. The second list is for the connectors that join
/// a part to itself ([`on_one_part`]), which an error of the connector's own kind may say better.
pub(crate) fn diagnostics(
    design: &Design,
    roots: &[ShapeId],
    solved: &[(&AssemblyGraph, SolveResult)],
) -> [Vec<Diagnostic>; 2] {
    let mut found = [Vec::new(), Vec::new()];
    if design.connectors.is_empty() {
        return found;
    }
    let joined = Joined::below(design, roots);
    let mut seen = BTreeSet::new();
    for &root in roots.iter().filter(|r| seen.insert(**r)) {
        let here = [
            of_deliverable(design, root, &joined, solved),
            on_one_part(design, root, &joined),
        ];
        for (diags, here) in found.iter_mut().zip(here) {
            for d in here {
                let known = |o: &Diagnostic| o.code == d.code && o.span == d.span;
                if !diags.iter().any(known) {
                    diags.push(d);
                }
            }
        }
    }
    found
}

/// `E0339`: the connectors with both sides on one part of the deliverable `root`, which join no two parts
/// anywhere, in no deliverable and in no group inside a part. (Not one between two points of a body that
/// was split into several parts and that meet: whichever part was taken for them, it is in its seat.)
fn on_one_part(design: &Design, root: ShapeId, joined: &Joined) -> Vec<Diagnostic> {
    let graph = crate::assembly::build_graph_for(design, root);
    let shapes = connector_shapes(design, &graph);
    let sides = connector_sides(design, &graph, &shapes);
    let names = crate::assembly::member_display_names(design, &graph);
    let mut diags = Vec::new();
    for (ci, (conn, held)) in design.connectors.iter().zip(sides).enumerate() {
        let [Owner::Member(a), Owner::Member(b)] = held.map(|h| h.by) else {
            continue;
        };
        let of_split = |s: &ShapeId| graph.settled.iter().any(|(of, _)| of == s);
        if a != b || joined.between.contains(&ci) || shapes[ci].iter().all(of_split) {
            continue;
        }
        let part = match graph.parts.len() {
            1 => "the one part of this deliverable".to_string(),
            _ => crate::assembly::member_in_words(&names, a),
        };
        let [first, second] = [conn.a, conn.b].map(|i| interface_name(design, i));
        let mut d = Diagnostic::error(
            format!(
                "this {} joins {part} to itself: its interfaces `{first}` and `{second}` are both on \
                 that part, so it holds nothing in place. One of them was probably meant to be on \
                 the other part: provide it there",
                conn.kind.name()
            ),
            conn.span,
        )
        .with_code("E0339");
        for (interface, name) in [(conn.a, first), (conn.b, second)] {
            if let Some(i) = design.interfaces.get(interface) {
                d = d.with_label(Label::new(i.span, format!("`{name}` is provided here")));
            }
        }
        diags.push(d);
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
/// `unsolved` is the group if it is one inside a part: there a connector that could mean two of
/// them is right as well, if its two sides meet as they were built. The connectors in `elsewhere`
/// have nothing to do with this group.
fn unclear_owners(
    design: &Design,
    group: &Group,
    unsolved: Option<ShapeId>,
    elsewhere: &BTreeSet<usize>,
    pose: &dyn Fn(ShapeId) -> Transform,
) -> Vec<Diagnostic> {
    let graph = &group.graph;
    let mut diags = Vec::new();
    let connectors = design.connectors.iter().enumerate();
    for ((ci, conn), held) in connectors.zip(&group.sides) {
        let sides = held.map(|h| h.by);
        if sides.contains(&Owner::Missing) || elsewhere.contains(&ci) {
            continue;
        }
        if sides.iter().all(|o| matches!(o, Owner::Member(_))) {
            continue;
        }
        let several = |o: &Owner| matches!(o, Owner::Several(..));
        let mut off = None;
        if sides.iter().any(several) {
            if unsolved.is_some_and(|group| meet_as_built(design, group, conn)) {
                continue;
            }
        } else {
            match group_off_seat(design, graph, ci, sides, pose) {
                Seat::Right => continue,
                Seat::Off(off_by) => off = Some(off_by),
                Seat::Unknown => {}
            }
        }
        for (interface, owner) in [conn.a, conn.b].into_iter().zip(sides) {
            let name = interface_name(design, interface);
            let what = conn.kind.name();
            let (message, code) = match owner {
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
                        None if is_torn(design, interface, pose) => ". Connectors of their own \
                            move its parts, so where this interface is on the group cannot be told"
                            .to_string(),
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

/// Whether the interface was provided on a `union` and a part of that does not stand where it was built.
fn is_torn(design: &Design, interface: usize, pose: &dyn Fn(ShapeId) -> Transform) -> bool {
    let Some(shape) = design.interfaces.get(interface).map(|i| i.face.shape) else {
        return false;
    };
    let mut parts = crate::assembly::leaf_members(design, shape).into_iter();
    is_union(design, shape) && !parts.all(|p| stands_as_built(&pose(p)))
}

/// Whether a part with this pose is where it was built.
fn stands_as_built(pose: &Transform) -> bool {
    apart(pose, &Transform::IDENTITY, [0.0; 3]).is_none()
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
    let pair = pair_of([from.0, to.0], edge);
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
/// `E0338`: the connectors that would move a part from where it was built, between parts that nothing
/// places, because no connector joins them to the first part of their assembly, or of the group
/// inside a part that they are in. Also `E0364` / `E0365` / `E0776` between the parts of such a
/// group, which the check of the assembly itself cannot see. Silent where every part stands where its
/// connectors would put it, and about connectors that are followed elsewhere.
fn of_deliverable(
    design: &Design,
    root: ShapeId,
    joined: &Joined,
    solved: &[(&AssemblyGraph, SolveResult)],
) -> Vec<Diagnostic> {
    let mut groups = groups_in(design, root);
    groups.retain(|g| joined.groups.contains_key(g));
    let mut diags: Vec<Diagnostic> = Vec::new();
    let mut named = BTreeSet::new();
    for (&id, group) in groups.iter().filter_map(|g| joined.groups.get_key_value(g)) {
        let parts = &group.graph.parts;
        // The assembly itself is the one group that a solve places when it is built. In a group
        // inside a part each one stands where the design has it.
        let is_assembly = id == root && is_union(design, root);
        let solved = is_assembly.then(|| {
            let known = solved.iter().find(|(g, _)| **g == group.graph);
            let known = known.map(|(_, solved)| solved.clone());
            known.unwrap_or_else(|| crate::assembly::solve(design, &group.graph))
        });
        let seated = seated_in(design, id);
        let pose = |s: ShapeId| {
            let part = parts.iter().find(|p| p.shape == s);
            let solved = solved.as_ref().zip(part);
            let placed = solved.and_then(|(solved, part)| solved.placement(part.index));
            let at = placed.or_else(|| seated.get(&s).copied());
            at.unwrap_or(Transform::IDENTITY)
        };
        let unsolved = (!is_assembly).then_some(id);
        let mut elsewhere = match is_assembly {
            true => BTreeSet::new(),
            false => joined.followed_elsewhere(design, id, group),
        };
        let inside = joined.inside.range((id, 0)..=(id, usize::MAX));
        elsewhere.extend(inside.map(|&(_, connector)| connector));
        diags.extend(unclear_owners(design, group, unsolved, &elsewhere, &pose));
        for (members, joined) in group.joined(&elsewhere) {
            // (Those that are joined to the first part.)
            let is_placed = members.first() == Some(&0);
            if is_placed && is_assembly {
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
                    let first = parts.first().filter(|_| !is_placed);
                    diags.push(would_move(
                        design,
                        edge,
                        m,
                        &joined,
                        &off,
                        (first, is_assembly),
                    ));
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
pub(crate) fn apart(seat: &Transform, built: &Transform, at: [f64; 3]) -> Option<String> {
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

/// `E0338` for the part that `edge` would move. `first` is the first part of its assembly, or of its group,
/// if nothing joins it to that one.
fn would_move(
    design: &Design,
    edge: &AssemblyEdge,
    member: usize,
    graph: &AssemblyGraph,
    off: &str,
    (first, is_assembly): (Option<&SubPart>, bool),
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
    let first = first.map(
        |first| match crate::assembly::source_name(design, first.shape) {
            Some(n) => format!("`{n}`"),
            None => "the first part".to_string(),
        },
    );
    let message = match first {
        Some(first) if is_assembly => format!(
            "this {what} joins {a} and {b}, but nothing joins either of them to {first}, from \
             which the parts of the assembly are placed: {moved} would stay where it was built, \
             {off} from its seat. Connect one of the two to {first} (or to a part that is \
             connected to it), or list one of them first"
        ),
        Some(first) => format!(
            "this {what} joins {a} and {b}, which are fused, moved or cut as one group, but nothing \
             joins either of them to {first}, from which the parts of that group are placed: \
             {moved} would stay where it was built, {off} from its seat. Connect one of the two to \
             {first} (or to a part that is connected to it), list one of them first, or build \
             {moved} where the connector puts it"
        ),
        None => format!(
            "this {what} joins {a} and {b}, which are fused, moved or cut as one group, and no place \
             for {moved} was found there that agrees with it: it would stay {off} from its seat. \
             Build {moved} where the connector puts it"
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

/// Where the parts of the groups inside parts stand that their own connectors move: by group and by
/// part, and where that group is written. The shapes are those of an evaluation without any seats.
#[derive(Clone, Debug, Default, PartialEq)]
pub(crate) struct Seats(BTreeMap<ShapeId, (Span, BTreeMap<ShapeId, Transform>)>);

impl Seats {
    pub(crate) fn is_empty(&self) -> bool {
        self.0.is_empty()
    }
}

/// The parts of the `group` that stand in a seat in it, and where that is, by the shapes that were built.
pub(crate) fn seated_in(design: &Design, group: ShapeId) -> BTreeMap<ShapeId, Transform> {
    let inputs = design.shapes.get(group.0).map(|s| &s.inputs[..]);
    let parts = crate::assembly::parts_of(design, inputs.unwrap_or_default());
    let seat = |part: &ShapeId| {
        let built = *design.seated.get(part)?;
        let at = crate::assembly::path_transform(design, *part, built);
        Some((built, at.ok()?))
    };
    parts.iter().filter_map(seat).collect()
}

/// The seats of the groups inside parts and where the last group is written that has a part off its seat, `None` where
/// every part of them stands in its seat: the rule of the module docs. The heights of the stacks in these groups are
/// measured on the way ([`crate::stack_height`]), of each once the groups inside its parts have their seats.
pub(crate) fn seats(design: &mut Design, roots: &[ShapeId]) -> Option<(Seats, Span)> {
    if design.connectors.is_empty() {
        return None;
    }
    let mut inside = BTreeSet::new();
    for shape in design.shapes.iter().filter(|s| s.kind != ShapeKind::Union) {
        match shape.kind {
            ShapeKind::Fuse => drop(inside.insert(shape.id)),
            _ => inside.extend(shape.inputs.iter().filter(|i| is_union(design, **i))),
        }
    }
    if inside.is_disjoint(&joined_ids(design)) {
        return None;
    }
    let joined = Joined::new(design, roots);
    let mut seats = Seats::default();
    let mut open = None;
    let mut unsettled: Vec<ShapeId> = Vec::new();
    for (&id, group) in joined.groups.iter().filter(|(id, _)| inside.contains(id)) {
        let elsewhere = joined.followed_elsewhere(design, id, group);
        let joined = group.joined(&elsewhere).into_iter();
        // (Only the parts that are joined to the first one, and none whose places no solve can tell.)
        let placed = joined.filter(|(members, graph)| {
            let trains = || crate::assembly::gear_train_diagnostics(design, graph);
            members.first() == Some(&0) && trains().is_empty()
        });
        let placed: Vec<AssemblyGraph> = placed.map(|(_, graph)| graph).collect();
        let parts = placed.iter().flat_map(|graph| &graph.parts);
        let parts: Vec<ShapeId> = parts.map(|part| part.shape).collect();
        let made_of = construction_of(design, &parts);
        let is_built = !unsettled.iter().any(|group| made_of[group.0]);
        if is_built {
            crate::stack_height::settle(design, placed.clone());
            let unknown = |graph| crate::stack_height::diagnostics(design, graph);
            let unknown: Vec<Diagnostic> = placed.iter().flat_map(unknown).collect();
            if !unknown.is_empty() {
                let stands_for = design.seated.get(&id).copied().unwrap_or(id);
                crate::stack_height::leave_open(design, stands_for, unknown);
            }
        }
        let mut wanted = BTreeMap::new();
        for graph in placed {
            let solved = crate::assembly::solve(design, &graph);
            for part in &graph.parts {
                let at = solved.placement(part.index);
                let at = at.filter(|at| at.is_finite() && !stands_as_built(at));
                wanted.extend(at.map(|at| (part.shape, at)));
            }
        }
        let there = seated_in(design, id);
        let differs = |part: &ShapeId| {
            let [there, wanted] = [&there, &wanted].map(|all| all.get(part).copied());
            let [there, wanted] = [there, wanted].map(|at| at.unwrap_or(Transform::IDENTITY));
            apart(&wanted, &there, [0.0; 3]).is_some()
        };
        if there.keys().chain(wanted.keys()).any(differs) {
            open = Some(design.shapes[id.0].span);
            unsettled.push(id);
        }
        if !wanted.is_empty() {
            let stands_for = design.seated.get(&id).copied().unwrap_or(id);
            let by_part = wanted
                .into_iter()
                .map(|(s, at)| (design.unseated_id(s), at));
            let seats_of_it = (design.shapes[id.0].span, by_part.collect());
            seats.0.insert(design.unseated_id(stands_for), seats_of_it);
        }
    }
    Some((seats, open?))
}

impl Design {
    /// The id that `shape` has where nothing is moved into a seat.
    pub(crate) fn unseated_id(&self, shape: ShapeId) -> ShapeId {
        ShapeId(shape.0 - self.seated.range(..shape).count())
    }

    /// Give a new part of this `kind` its operands with their parts in the seats that this evaluation
    /// has for them ([`Design::seats`]): those of a `fuse`, which is one group, and those of each
    /// `union` that another part is made from. A `union` itself stays as it is: it may be an assembly.
    pub(crate) fn seat_operands(
        &mut self,
        kind: &mut ShapeKind,
        span: Span,
        inputs: &mut [ShapeId],
    ) {
        if *kind == ShapeKind::Union {
            return;
        }
        let new = self.unseated_id(ShapeId(self.shapes.len()));
        let mut made = BTreeMap::new();
        for input in inputs {
            let (group, written) = match kind {
                ShapeKind::Fuse => (new, span),
                _ if is_union(self, *input) => {
                    made.clear();
                    (self.unseated_id(*input), self.shapes[input.0].span)
                }
                _ => continue,
            };
            let seats = self.seats.0.get(&group).filter(|(at, _)| *at == written);
            let Some((_, seats)) = seats.cloned() else {
                continue;
            };
            let seated = self.seat(*input, &seats, &mut made);
            for named in sub_shapes(kind).into_iter().filter(|s| *s == input) {
                *named = seated;
            }
            *input = seated;
        }
    }

    /// The `shape` of a group with its parts in these `seats`. `made` is what the group has of it so far:
    /// a part that it has twice is one part. (Unions may be inside one another to any depth, so the
    /// walk is a list: the parts of a `union` in their order, and then it.)
    fn seat(
        &mut self,
        shape: ShapeId,
        seats: &BTreeMap<ShapeId, Transform>,
        made: &mut BTreeMap<ShapeId, ShapeId>,
    ) -> ShapeId {
        let mut open = vec![shape];
        while let Some(&id) = open.last() {
            if made.contains_key(&id) {
                open.pop();
                continue;
            }
            let before = open.len();
            if is_union(self, id) {
                // (The inputs of a shape come before it, so this ends.)
                let inputs = self.shapes[id.0].inputs.iter().rev();
                open.extend(inputs.filter(|x| **x < id && !made.contains_key(x)));
            }
            if open.len() == before {
                let seated = self.seat_anew(id, seats, made);
                made.insert(id, seated);
            }
        }
        made.get(&shape).copied().unwrap_or(shape)
    }

    /// [`Self::seat`] of a shape whose own parts are all `made`.
    fn seat_anew(
        &mut self,
        shape: ShapeId,
        seats: &BTreeMap<ShapeId, Transform>,
        made: &BTreeMap<ShapeId, ShapeId>,
    ) -> ShapeId {
        let Shape { span, inputs, .. } = self.shapes[shape.0].clone();
        if !is_union(self, shape) {
            return match seats.get(&self.unseated_id(shape)) {
                Some(at) => self.moved_to(shape, at, span),
                None => shape,
            };
        }
        let seated = |part: &ShapeId| made.get(part).copied().unwrap_or(*part);
        let parts: Vec<ShapeId> = inputs.iter().map(seated).collect();
        if parts == inputs {
            return shape;
        }
        let group = self.add_shape(ShapeKind::Union, span, parts);
        self.seated.insert(group, shape);
        if let Some(names) = self.union_names.get(&shape).cloned() {
            self.union_names.insert(group, names);
        }
        if self.references.contains(&shape) {
            self.references.push(group);
        }
        group
    }

    /// The part `shape` at this place: turned about the origin, then moved.
    fn moved_to(&mut self, shape: ShapeId, at: &Transform, span: Span) -> ShapeId {
        let mut part = shape;
        // (What is no rotation the lowering refuses.)
        let ([ax, ay, az], angle) = at.axis_angle().unwrap_or(([0.0, 0.0, 1.0], f64::NAN));
        if angle != 0.0 {
            let [ax, ay, az] = [ax, ay, az].map(Quantity::ratio);
            let angle = Quantity::rad(angle);
            part = self.add_shape(ShapeKind::Rotate { ax, ay, az, angle }, span, vec![part]);
            self.seated.insert(part, shape);
        }
        if at.trans != [0.0; 3] {
            let [dx, dy, dz] = at.trans.map(Quantity::mm);
            part = self.add_shape(ShapeKind::Translate { dx, dy, dz }, span, vec![part]);
            self.seated.insert(part, shape);
        }
        part
    }
}

/// The shapes that the edges and faces in a `kind` are named on.
pub(crate) fn sub_shapes(kind: &mut ShapeKind) -> Vec<&mut ShapeId> {
    match kind {
        ShapeKind::Shell { open, .. } => open.iter_mut().map(|r| &mut r.shape).collect(),
        ShapeKind::FilletEdges { edges: r, .. }
        | ShapeKind::ChamferEdges { edges: r, .. }
        | ShapeKind::InsertionBevel { mouth: r, .. }
        | ShapeKind::InsertionChannel { entry: r, .. } => vec![&mut r.shape],
        _ => Vec::new(),
    }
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
        if is_group(shape) {
            groups.push(id);
            open.extend(crate::assembly::parts_of(design, &shape.inputs));
        } else {
            open.extend(shape.inputs.iter().copied());
        }
    }
    groups
}

/// A `union` or `fuse` whose parts a connector joins.
struct Group {
    graph: AssemblyGraph,
    /// Which part holds each side of every connector, in connector order.
    sides: Vec<[Held; 2]>,
}

impl Group {
    /// The parts that connectors join to each other, without the connectors in `elsewhere`.
    fn joined(&self, elsewhere: &BTreeSet<usize>) -> Vec<(Vec<usize>, AssemblyGraph)> {
        let mut graph = self.graph.clone();
        graph.edges.retain(|e| !elsewhere.contains(&e.connector));
        joined_parts(&graph)
    }
}

/// The groups whose parts a connector joins.
pub(crate) struct Joined {
    /// All of the design, or of its deliverables ([`Self::below`]).
    groups: BTreeMap<ShapeId, Group>,
    /// For each connector the groups of the deliverables in which it joins two parts, and these; or all that
    /// it could join, where that is not clear (`E0336`).
    by: BTreeMap<usize, BTreeMap<ShapeId, Vec<ShapeId>>>,
    /// The groups of the deliverables and the connectors that hold inside each of their parts
    /// ([`holds_inside_each`]); such a connector joins nothing in the group itself.
    inside: BTreeSet<(ShapeId, usize)>,
    /// The connectors whose sides some group of the deliverables has, but not both in one part.
    between: BTreeSet<usize>,
}

impl Joined {
    /// The parts of the `union` with this `id` inside of a part, and only the connectors that hold something to
    /// each other there: those that are followed in it, and whose sides meet where the parts stand (not asked
    /// of a joint that moves: its pose is the solver's).
    pub(crate) fn holding_in(&self, design: &Design, id: ShapeId) -> AssemblyGraph {
        let Some(group) = self.groups.get(&id) else {
            let mut alone = crate::assembly::build_graph_for(design, id);
            alone.edges.clear();
            alone.dangling.clear();
            return alone;
        };
        let elsewhere = self.followed_elsewhere(design, id, group);
        let meets = |c: &Connector| {
            let turns = matches!(
                c.kind,
                ConnectorKind::Ride { .. }
                    | ConnectorKind::Ball { .. }
                    | ConnectorKind::Hinge { .. }
            );
            let moves = turns || c.kind.mech_joint().is_some();
            let is_located = crate::assembly::connector_is_located(design, c);
            moves || !is_located || meet_as_built(design, id, c)
        };
        let holds = |connector: &usize| {
            !elsewhere.contains(connector) && design.connectors.get(*connector).is_some_and(meets)
        };
        let mut graph = group.graph.clone();
        graph.edges.retain(|e| holds(&e.connector));
        graph.dangling.retain(holds);
        graph
    }

    /// Whether a connector joins two parts of the `union` with this `id`.
    pub(crate) fn is_joined(&self, id: ShapeId) -> bool {
        self.groups.contains_key(&id)
    }

    fn new(design: &Design, roots: &[ShapeId]) -> Self {
        Self::of(design, roots, |_| true)
    }

    /// Without the groups that none of these deliverables is made from.
    pub(crate) fn below(design: &Design, roots: &[ShapeId]) -> Self {
        let has = construction_of(design, roots);
        Self::of(design, roots, |id| has.get(id.0) == Some(&true))
    }

    fn of(design: &Design, roots: &[ShapeId], is_asked: impl Fn(&ShapeId) -> bool) -> Self {
        let groups = joined_groups(design, is_asked);
        let mut by: BTreeMap<usize, BTreeMap<ShapeId, Vec<ShapeId>>> = BTreeMap::new();
        let mut between = BTreeSet::new();
        let mut inside = BTreeSet::new();
        let mut seen = BTreeSet::new();
        for &root in roots.iter().filter(|r| seen.insert(**r)) {
            for id in groups_in(design, root) {
                let Some(Group { graph, sides }) = groups.get(&id) else {
                    continue;
                };
                let shapes = connector_shapes(design, graph);
                for (connector, (held, on)) in sides.iter().zip(&shapes).enumerate() {
                    let [this, other] = held.map(|h| h.by);
                    let is_one = this == other && this.member().is_some();
                    if !is_one && ![this, other].contains(&Owner::Missing) {
                        between.insert(connector);
                    }
                    if holds_inside_each(design, &groups, graph, connector, held, on) {
                        inside.insert((id, connector));
                        continue;
                    }
                    let holders = |side: usize| match held[side].by {
                        Owner::Member(m) => vec![m],
                        Owner::Several(..) => closest_members(design, graph, on[side]),
                        Owner::Missing | Owner::Group => Vec::new(),
                    };
                    let (a, b) = (holders(0), holders(1));
                    if a.is_empty() || b.is_empty() || a.len() == 1 && a == b {
                        continue;
                    }
                    let parts = a.iter().chain(&b).filter_map(|&m| graph.parts.get(m));
                    let there = by.entry(connector).or_default();
                    there.insert(id, parts.map(|p| p.shape).collect());
                }
            }
        }
        Self {
            groups,
            by,
            inside,
            between,
        }
    }

    /// The connectors that `group`, inside a member with all its parts as they were built, has
    /// nothing to do with, because they join two parts of another group (mostly the assembly):
    ///
    ///  - one of these is made from `group` as a whole, and `group` is one body (a `fuse`), or holds a
    ///    side of the connector only as a copy, or is a side of it: the connector places that body,
    ///    not what is in it;
    ///  - or `group` holds a side only as a copy that its author placed, and the other group holds
    ///    that side closer and the other one no farther.
    ///
    /// That other group is checked itself, so that a connector which nothing follows is an error
    /// there. A group of the two parts themselves is a second picture of the same assembly (a section
    /// view), and the connector holds in it.
    fn followed_elsewhere(&self, design: &Design, id: ShapeId, group: &Group) -> BTreeSet<usize> {
        let is_fuse = design
            .shapes
            .get(id.0)
            .is_some_and(|s| matches!(s.kind, ShapeKind::Fuse));
        let stands_for = design.seated.get(&id).copied().unwrap_or(id);
        let closeness = |g: &Group, connector: usize| {
            let sides = g.sides.get(connector)?;
            Some(sides.map(|h| h.kinship.max(MADE)))
        };
        // Which shapes are made from the group; a shape's operands always have smaller ids.
        let mut from_it = vec![false; design.shapes.len()];
        for (i, shape) in design.shapes.iter().enumerate().skip(id.0) {
            let made = |o: &ShapeId| o.0 < i && from_it[o.0];
            from_it[i] = i == id.0 || shape.inputs.iter().any(made);
        }
        let holds_it = |part: &ShapeId| from_it.get(part.0) == Some(&true);
        let shapes = connector_shapes(design, &group.graph);
        let mut elsewhere = BTreeSet::new();
        for (&connector, joins) in &self.by {
            let Some(here) = closeness(group, connector) else {
                continue;
            };
            let is_copy = here.iter().any(|&k| k > MADE);
            let is_side = shapes
                .get(connector)
                .is_some_and(|s| s.contains(&stands_for));
            let followed = |(other, parts): (&ShapeId, &Vec<ShapeId>)| {
                let closer = || {
                    let there = self.groups.get(other).and_then(|g| closeness(g, connector));
                    there.is_some_and(|t| t != here && t[0] <= here[0] && t[1] <= here[1])
                };
                *other != id
                    && ((is_fuse || is_copy || is_side) && parts.iter().any(holds_it)
                        || is_copy && closer())
            };
            if joins.iter().any(followed) {
                elsewhere.insert(connector);
            }
        }
        elsewhere
    }
}

/// Every `union` and `fuse` of the design whose parts a connector joins: its two sides are in the
/// group, and not both in one part of it.
fn joined_ids(design: &Design) -> BTreeSet<ShapeId> {
    // (What holds a group of which an interface is on a part here holds that part as well.)
    let shapes = connector_shapes(design, &AssemblyGraph::default());
    let n = design.shapes.len();
    let mut built_from_it: Vec<Vec<usize>> = vec![Vec::new(); n];
    for (id, shape) in design.shapes.iter().enumerate() {
        for (_, input) in operands(design, shape) {
            built_from_it[input.0].push(id);
        }
    }
    let mut parts: BTreeMap<usize, Vec<ShapeId>> = BTreeMap::new();
    let mut joined = BTreeSet::new();
    // Bit 0: the first interface's shape is in it; bit 1: the second's.
    let mut holds = vec![0u8; n];
    for sides in &shapes {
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
            if joined.contains(&ShapeId(id)) || !is_group(shape) {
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
}

/// The groups of [`joined_ids`], and who holds the connectors in each.
fn joined_groups(design: &Design, is_asked: impl Fn(&ShapeId) -> bool) -> BTreeMap<ShapeId, Group> {
    let of_group = |id: ShapeId| {
        let shape = design.shapes.get(id.0)?;
        let graph = match shape.kind {
            ShapeKind::Union => crate::assembly::build_graph_for(design, id),
            _ => crate::assembly::graph_over(design, &shape.inputs),
        };
        let sides = connector_sides(design, &graph, &connector_shapes(design, &graph));
        Some((id, Group { graph, sides }))
    };
    let ids = joined_ids(design).into_iter();
    ids.filter(is_asked).filter_map(of_group).collect()
}

/// The parts of `graph` that its connectors join to each other, one graph for each such set of two
/// or more, the parts in the same order, and which these are.
fn joined_parts(graph: &AssemblyGraph) -> Vec<(Vec<usize>, AssemblyGraph)> {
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
            let joined = AssemblyGraph {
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
                groups: graph.groups.clone(),
                settled: graph
                    .settled
                    .iter()
                    .filter_map(|&(shape, m)| Some((shape, index(m)?)))
                    .collect(),
                ..Default::default()
            };
            Some((members, joined))
        })
        .collect()
}
