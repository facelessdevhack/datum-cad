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
//! that is an error (`E0336`), never a choice. A `union` that the assembly takes apart is no
//! member, but a group of them, and no copy of it takes its connector.
//!
//! [`diagnostics`] then rejects each connector that no solve follows although it would move a part:
//! one on a whole group (`E0337`), one between parts that are fused, moved or cut as one, and one
//! between parts that nothing joins to the first part of the assembly (`E0338`). Parts that were
//! built in their seats are right as they are, and a group inside a member has nothing to do with a
//! connector that is followed elsewhere ([`Joined::followed_elsewhere`]).

use std::collections::{BTreeMap, BTreeSet};

use crate::assembly::{AssemblyEdge, AssemblyGraph, SolveResult, SubPart, Transform};
use crate::diag::{Diagnostic, Label};
use crate::ir::{Connector, Design, ShapeId, ShapeKind};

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
enum Step {
    /// The shape is made from it: it is its material, added to or cut, where it was built.
    Made,
    Moved,
    Copied,
    /// It gives the shape no material: it is cut WITH it, or takes its size, its outline or a choice
    /// of edges from it.
    Tool,
}

/// Every kind is named here, so that nobody adds one without a word on its operands.
fn step(kind: &ShapeKind, operand: usize) -> Step {
    match kind {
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
        | ShapeKind::ImportedSolid { .. }
        | ShapeKind::ImportedAssembly { .. } => Step::Tool,
    }
}

/// How a member is related to a shape in its construction: how often the shape is cut away on the
/// way (a jig cut with a plate is farther from the plate's own hole cutter than the plate), then one
/// of the kinds below. Smaller is closer.
type Kinship = usize;

const ITSELF: Kinship = 0;
const MADE: Kinship = 1;
const MOVED: Kinship = 2;
/// The shape is a `union` whose parts are members by themselves. No member is related so.
const IN_PARTS: Kinship = 3;
const COPIED: Kinship = 4;
const KINDS: usize = 5;
/// More cuts within cuts than this count as this many.
const MAX_TOOLS: usize = 3;
const KINSHIPS: usize = KINDS * (MAX_TOOLS + 1);

fn along(kinship: Kinship, step: Step) -> Kinship {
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
            let step = step(&shape.kind, operand);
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

fn is_union(design: &Design, shape: ShapeId) -> bool {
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
            open.extend(shape.inputs.iter().copied());
        }
    }
    found
}

/// All members of `graph` that are related to `shape` in the closest way, in member order.
fn closest_members(design: &Design, graph: &AssemblyGraph, shape: ShapeId) -> Vec<usize> {
    // Per shape the kinships it has to `shape`, one bit for each; its operands have smaller ids.
    let mut kin = vec![0u32; design.shapes.len()];
    for (id, made) in design.shapes.iter().enumerate().skip(shape.0) {
        let mut found = u32::from(id == shape.0) << ITSELF;
        for (operand, input) in made.inputs.iter().enumerate().filter(|(_, i)| i.0 < id) {
            let step = step(&made.kind, operand);
            let of_input = (0..KINSHIPS).filter(|k| kin[input.0] >> k & 1 == 1);
            found |= of_input.fold(0, |all, k| all | 1 << along(k, step));
        }
        kin[id] = found;
    }
    let closest = |p: &SubPart| {
        let kin = kin.get(p.shape.0).copied().filter(|k| *k != 0)?;
        Some((kin.trailing_zeros(), p.index))
    };
    let found: Vec<(u32, usize)> = graph.parts.iter().filter_map(closest).collect();
    let least = found.iter().map(|(k, _)| *k).min();
    let is_least = found.into_iter().filter(|(k, _)| Some(*k) == least);
    is_least.map(|(_, m)| m).collect()
}

/// The connector graph over the parts of `graph`, which has these only: who owns the two sides of
/// each connector, and so what it joins.
pub(crate) fn connect(design: &Design, mut graph: AssemblyGraph) -> AssemblyGraph {
    let shapes = connector_shapes(design);
    let mut sides = connector_sides(design, &graph, &shapes);
    graph.settled = settle(design, &graph, &sides, &shapes);
    if !graph.settled.is_empty() {
        sides = connector_sides(design, &graph, &shapes);
    }
    for (connector, held) in sides.iter().enumerate() {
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

/// The two interface shapes of every connector, in connector order.
fn connector_shapes(design: &Design) -> Vec<[ShapeId; 2]> {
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
    let joined = Joined::new(design, roots);
    let mut seen = BTreeSet::new();
    for &root in roots.iter().filter(|r| seen.insert(**r)) {
        for d in of_deliverable(design, root, &joined, solved) {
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
/// they stand in its seat already ([`group_off_seat`]); `pose` says where each part stands. One on a
/// copy of several ([`is_torn`]) seats the copy, if it still is one.
/// `unsolved` is the group where nothing places its parts: there a connector that could mean two of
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
        let mut sides = held.map(|h| h.by);
        if sides.contains(&Owner::Missing) || elsewhere.contains(&ci) {
            continue;
        }
        let torn = [conn.a, conn.b].map(|i| is_torn(design, i, pose));
        let clear = |o: &Owner| matches!(o, Owner::Member(_));
        if sides.iter().all(clear) && (torn == [false; 2] || sides[0] == sides[1]) {
            continue;
        }
        let several = |o: &Owner| matches!(o, Owner::Several(..));
        let mut off = None;
        if sides.iter().any(several) {
            if unsolved.is_some_and(|group| meet_as_built(design, group, conn)) {
                continue;
            }
        } else if sides.iter().all(clear) {
            for (side, torn) in sides.iter_mut().zip(torn) {
                if torn {
                    *side = Owner::Group;
                }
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
                        None if torn.contains(&true) => ". The assembly moves its parts by \
                            connectors of their own, so where this interface is on the group cannot \
                            be told"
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

/// Whether the interface was provided on a `union` and the assembly moves a part of it from where it
/// was built. It does so in every copy of that `union` as well, so the place of the interface on the
/// copy is not the one it was given.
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
/// `E0338`: the connectors that would move a part from where it was built, between parts that no
/// solve places, because they are in a group that is no assembly, or because nothing joins them to
/// the first part. Also `E0364` / `E0365` / `E0776` between such parts, which the check of the
/// assembly itself cannot see. Silent where every part stands where its connectors would put it, and
/// about connectors that are followed elsewhere.
fn of_deliverable(
    design: &Design,
    root: ShapeId,
    joined: &Joined,
    solved: &[(&AssemblyGraph, SolveResult)],
) -> Vec<Diagnostic> {
    let mut groups = groups_in(design, root);
    groups.retain(|g| joined.groups.contains_key(g));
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
    for (&id, group) in groups.iter().filter_map(|g| joined.groups.get_key_value(g)) {
        let unsolved = (group.graph.parts != top.parts).then_some(id);
        // (A group with a part that the assembly moves is no longer what its author built.)
        let mut parts = group.graph.parts.iter();
        let as_built = unsolved.is_some() && parts.all(|p| stands_as_built(&pose(p.shape)));
        let elsewhere = match as_built {
            true => joined.followed_elsewhere(design, id, group),
            false => BTreeSet::new(),
        };
        diags.extend(unclear_owners(design, group, unsolved, &elsewhere, &pose));
        let mut graph = group.graph.clone();
        graph.edges.retain(|e| !elsewhere.contains(&e.connector));
        for (_, joined) in joined_parts(&graph) {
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

/// A `union` or `fuse` whose parts a connector joins.
struct Group {
    graph: AssemblyGraph,
    /// Which part holds each side of every connector, in connector order.
    sides: Vec<[Held; 2]>,
}

/// The groups whose parts a connector joins.
struct Joined {
    /// The interface shapes of every connector ([`connector_shapes`]).
    shapes: Vec<[ShapeId; 2]>,
    /// All of the design.
    groups: BTreeMap<ShapeId, Group>,
    /// For each connector the groups of the deliverables in which it joins two parts, and these.
    by: BTreeMap<usize, BTreeMap<ShapeId, [ShapeId; 2]>>,
}

impl Joined {
    fn new(design: &Design, roots: &[ShapeId]) -> Self {
        let shapes = connector_shapes(design);
        let groups = joined_groups(design, &shapes);
        let mut by: BTreeMap<usize, BTreeMap<ShapeId, [ShapeId; 2]>> = BTreeMap::new();
        let mut seen = BTreeSet::new();
        for &root in roots.iter().filter(|r| seen.insert(**r)) {
            for id in groups_in(design, root) {
                let Some(graph) = groups.get(&id).map(|g| &g.graph) else {
                    continue;
                };
                for e in &graph.edges {
                    if let (Some(a), Some(b)) = (graph.parts.get(e.a), graph.parts.get(e.b)) {
                        let there = by.entry(e.connector).or_default();
                        there.insert(id, [a.shape, b.shape]);
                    }
                }
            }
        }
        Self { shapes, groups, by }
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
        let mut elsewhere = BTreeSet::new();
        for (&connector, joins) in &self.by {
            let Some(here) = closeness(group, connector) else {
                continue;
            };
            let is_copy = here.iter().any(|&k| k > MADE);
            let is_side = self.shapes.get(connector).is_some_and(|s| s.contains(&id));
            let followed = |(other, parts): (&ShapeId, &[ShapeId; 2])| {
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
fn joined_groups(design: &Design, shapes: &[[ShapeId; 2]]) -> BTreeMap<ShapeId, Group> {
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
    for sides in shapes {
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
    let of_group = |id: ShapeId| {
        let shape = design.shapes.get(id.0)?;
        let graph = match shape.kind {
            ShapeKind::Union => crate::assembly::build_graph_for(design, id),
            _ => crate::assembly::graph_over(design, &shape.inputs),
        };
        let sides = connector_sides(design, &graph, shapes);
        Some((id, Group { graph, sides }))
    };
    joined.into_iter().filter_map(of_group).collect()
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
