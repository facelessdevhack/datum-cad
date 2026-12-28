//! The bodies of an assembly, each listed once with its place.
//!
//! The graph of an assembly ([`crate::assembly`]) joins its MEMBERS. One of them can be several bodies: a
//! `union` that is moved or turned as a whole, or a pattern. A [`Machine`] lists the bodies as `assembly(…)`
//! would have them if each were written there by itself, and [`Machine::joints`] says which of them each
//! connector is on. A `fuse`, a `cut` … is one body, and so is what is bought as a whole.
//!
//! All places are in mm, in the coordinates of a member's shape: where the member stands in the machine is the
//! solver's ([`crate::assembly::solve`]).

use std::collections::{BTreeMap, BTreeSet};
use std::ops::Range;

use crate::assembly::{
    interface_member_frame, leaf_members, path_transform, AssemblyGraph, Transform,
};
use crate::bodies::Nearest;
use crate::bought::Way;
use crate::ir::{ConnectorKind, Design, ShapeId, ShapeKind};
use crate::seating::{connector_shapes, owners, Joined, Owner};
use crate::tree_walk::step;

/// The most bodies of one assembly that are told apart.
pub(crate) const MAX_BODIES: usize = 2_000;

/// One body where it stands, or a group as if it were one.
#[derive(Clone)]
pub(crate) struct Body {
    pub shape: ShapeId,
    /// The member of the graph that it is, or is in.
    pub member: usize,
    /// The innermost group round it.
    pub group: Option<usize>,
    /// Which copy it is, from 1, where that group is a pattern.
    copy: Option<usize>,
    /// From its coordinates to those of the group's `union` or pattern ([`Group::of`]).
    local: Transform,
    /// From its coordinates to those of the member.
    pub at: Transform,
    pub bought: bool,
}

/// Several bodies that are moved as one.
pub(crate) struct Group {
    pub whole: Body,
    /// Its `union`, or its pattern.
    of: ShapeId,
    /// From the coordinates of [`Group::of`] to those of the whole.
    moved: Transform,
    /// The shapes that are all of the group, or a `union` in it that was taken apart with it, each with the way
    /// from its coordinates to those of the member.
    pub shapes: Vec<(ShapeId, Transform)>,
    /// By the parts of the `union`'s own graph (one that is bought as a whole is several of these), or by the
    /// copies of the pattern.
    parts: Vec<Part>,
    bodies: Range<usize>,
}

/// What a member, or a part of a group, is on the list.
#[derive(Clone, Copy)]
enum Part {
    Body(usize),
    Group(usize),
}

/// An assembly, taken apart.
pub(crate) struct Machine {
    /// In the order of the source.
    pub bodies: Vec<Body>,
    /// Each before the groups in it.
    pub groups: Vec<Group>,
    members: Vec<Part>,
    /// There are more bodies than [`MAX_BODIES`]: listed are the members, and what one is made of is not known.
    pub too_many: bool,
}

/// A connector, and the bodies that each of its sides may be on: several where that is on a group as a whole.
pub(crate) struct Joint {
    pub connector: usize,
    pub sides: [Vec<usize>; 2],
}

/// What a shape places as one, although it is several bodies.
struct Moved {
    of: ShapeId,
    /// From its coordinates to those of the shape.
    moved: Transform,
    way: Way,
    /// Of a pattern.
    copies: Option<f64>,
    /// The shapes on the way to it and itself, each with the way from its coordinates to those of the first.
    shapes: Vec<(ShapeId, Transform)>,
}

/// The `union` or the pattern that `shape` moves as a whole.
fn moved_group(design: &Design, shape: ShapeId, way: Way) -> Option<Moved> {
    let (mut id, mut moved, mut way) = (shape, Transform::IDENTITY, way);
    let mut shapes = Vec::new();
    loop {
        let shape = design.shapes.get(id.0)?;
        way = way.through(design, shape);
        shapes.push((id, moved));
        let copies = match shape.kind {
            ShapeKind::Union => None,
            ShapeKind::LinearPattern { count, .. } | ShapeKind::CircularPattern { count, .. }
                if count.value.round() > 1.0 =>
            {
                Some(count.value.round())
            }
            ShapeKind::Translate { .. }
            | ShapeKind::Rotate { .. }
            | ShapeKind::Mirror { .. }
            | ShapeKind::LinearPattern { .. }
            | ShapeKind::CircularPattern { .. } => {
                moved = moved.compose(&step(shape, 0)?);
                id = *shape.inputs.first()?;
                continue;
            }
            _ => return None,
        };
        return (!way.bought).then_some(Moved {
            of: id,
            moved,
            way,
            copies,
            shapes,
        });
    }
}

/// Whether the member `shape` is several bodies.
pub(crate) fn is_group(design: &Design, shape: ShapeId) -> bool {
    moved_group(design, shape, Way::to_a_member(true)).is_some()
}

/// The parts of the `union` `id`, found on this `way`, and the ways to them, and the `union`s that they were found
/// in: those of a `union` in it are parts of it as well, but one that is bought as a whole is one part.
fn parts_of(design: &Design, id: ShapeId, way: Way) -> (Vec<(ShapeId, Way)>, BTreeSet<ShapeId>) {
    let (mut found, mut seen, mut open) = (Vec::new(), BTreeSet::new(), vec![(id, way)]);
    while let Some((id, way)) = open.pop() {
        let union = design.shapes.get(id.0);
        let union = union.filter(|s| matches!(s.kind, ShapeKind::Union));
        match union.map(|s| (s, way.through(design, s))) {
            Some((union, inside)) if !inside.bought => {
                if seen.insert(id) {
                    open.extend(union.inputs.iter().rev().map(|&input| (input, inside)));
                }
            }
            _ => found.push((id, way)),
        }
    }
    (found, seen)
}

fn as_built(design: &Design, shape: ShapeId) -> ShapeId {
    design.seated.get(&shape).copied().unwrap_or(shape)
}

/// What is still to be listed.
enum Next {
    /// A body or a group, the way to it, and which parts of its group (or which member) it is.
    One(Box<Body>, Way, Vec<usize>),
    /// The end of a group.
    End(usize),
}

impl Machine {
    pub(crate) fn new(design: &Design, graph: &AssemblyGraph) -> Self {
        let way = Way::to_a_member(true);
        let member = |p: &crate::assembly::SubPart| Body {
            shape: p.shape,
            member: p.index,
            group: None,
            copy: None,
            local: Transform::IDENTITY,
            at: Transform::IDENTITY,
            bought: way.buys(design, p.shape),
        };
        let members: Vec<Body> = graph.parts.iter().map(member).collect();
        Self::list(design, &members, way).unwrap_or_else(|| Machine {
            members: (0..members.len()).map(Part::Body).collect(),
            bodies: members,
            groups: Vec::new(),
            too_many: true,
        })
    }

    /// `None`: more than [`MAX_BODIES`].
    fn list(design: &Design, members: &[Body], way: Way) -> Option<Self> {
        let mut machine = Machine {
            bodies: Vec::new(),
            groups: Vec::new(),
            members: vec![Part::Body(usize::MAX); members.len()],
            too_many: false,
        };
        // The next one is the last.
        let one = |(i, member): (usize, &Body)| Next::One(Box::new(member.clone()), way, vec![i]);
        let mut open: Vec<Next> = members.iter().enumerate().rev().map(one).collect();
        // The bodies, and what is still to be listed: a body, or more than one.
        let mut total = members.len();
        while let Some(next) = open.pop() {
            if total > MAX_BODIES {
                return None;
            }
            let (whole, way, slots) = match next {
                Next::One(body, way, slots) => (body, way, slots),
                Next::End(group) => {
                    machine.groups[group].bodies.end = machine.bodies.len();
                    continue;
                }
            };
            let group = machine.groups.len();
            let moved = moved_group(design, whole.shape, way);
            let of_it = match whole.group {
                Some(group) => &mut machine.groups[group].parts,
                None => &mut machine.members,
            };
            for slot in slots {
                of_it[slot] = match moved {
                    Some(_) => Part::Group(group),
                    None => Part::Body(machine.bodies.len()),
                };
            }
            let Some(Moved {
                of,
                moved,
                way,
                copies,
                mut shapes,
            }) = moved
            else {
                machine.bodies.push(*whole);
                continue;
            };
            let here = whole.at.compose(&moved);
            let part = |shape, copy, local: Transform, way: Way| {
                Box::new(Body {
                    shape,
                    member: whole.member,
                    group: Some(group),
                    copy,
                    local,
                    at: here.compose(&local),
                    bought: way.buys(design, shape),
                })
            };
            let mut parts = Vec::new();
            let mut count = 0;
            if let Some(copies) = copies {
                if copies > MAX_BODIES as f64 {
                    return None;
                }
                let pattern = design.shapes.get(of.0)?;
                let of_it = *pattern.inputs.first()?;
                count = copies as usize;
                for k in 0..count {
                    let copy = part(of_it, Some(k + 1), step(pattern, k)?, way);
                    parts.push(Next::One(copy, way, vec![k]));
                }
            } else {
                // The parts of its graph that are not listed yet.
                let mut left: BTreeMap<ShapeId, Vec<usize>> = BTreeMap::new();
                for leaf in leaf_members(design, of) {
                    let slots = left.entry(as_built(design, leaf)).or_default();
                    slots.push(count);
                    count += 1;
                }
                let (listed, unions) = parts_of(design, of, way);
                let inner = unions.into_iter().filter(|&union| union != of);
                shapes.extend(inner.map(|union| (union, moved)));
                for (shape, way) in listed {
                    let leaves = leaf_members(design, shape).into_iter();
                    let slots = leaves.filter_map(|leaf| left.remove(&as_built(design, leaf)));
                    let slots: Vec<usize> = slots.flatten().collect();
                    if !slots.is_empty() {
                        let built = as_built(design, shape);
                        let seat = path_transform(design, shape, built);
                        let seat = seat.unwrap_or(Transform::IDENTITY);
                        parts.push(Next::One(part(built, None, seat, way), way, slots));
                    }
                }
            }
            total = total + parts.len() - 1;
            for (_, at) in &mut shapes {
                *at = whole.at.compose(at);
            }
            let start = machine.bodies.len();
            machine.groups.push(Group {
                whole: *whole,
                of,
                moved,
                shapes,
                parts: vec![Part::Body(usize::MAX); count],
                bodies: start..start,
            });
            open.push(Next::End(group));
            open.extend(parts.into_iter().rev());
        }
        (total <= MAX_BODIES).then_some(machine)
    }

    fn bodies_in(&self, part: Part) -> Range<usize> {
        match part {
            Part::Body(body) => body..body + 1,
            Part::Group(group) => self.groups[group].bodies.clone(),
        }
    }

    /// The bodies that the member of the graph is.
    pub(crate) fn bodies_of(&self, member: usize) -> Range<usize> {
        self.members
            .get(member)
            .map_or(0..0, |&part| self.bodies_in(part))
    }

    /// The groups round `body`, the innermost first.
    pub(crate) fn groups_round(&self, body: usize) -> impl Iterator<Item = &Group> + '_ {
        let up = |of: &Body| of.group.and_then(|group| self.groups.get(group));
        let first = self.bodies.get(body).and_then(up);
        std::iter::successors(first, move |group| up(&group.whole))
    }

    /// Which copy of a pattern `body` is in, the innermost one, counted from 1.
    pub(crate) fn copy_of(&self, body: usize) -> Option<usize> {
        let own = self.bodies.get(body)?.copy;
        own.or_else(|| self.groups_round(body).find_map(|group| group.whole.copy))
    }

    /// The frame of an interface that is on `body` or on a group round it, in the body's coordinates. It is
    /// taken at the nearest group that has it, so a mirror or another copy round that one is not on the way.
    pub(crate) fn frame(
        &self,
        design: &Design,
        body: usize,
        interface: usize,
    ) -> Option<Transform> {
        let found = |shape, to: &Transform| {
            let there = interface_member_frame(design, interface, shape).ok()?;
            Some(there.map(|f| to.inverse().compose(&f)))
        };
        let (mut one, mut to) = (self.bodies.get(body)?, Transform::IDENTITY);
        loop {
            if let Some(frame) = found(one.shape, &to) {
                return frame;
            }
            let group = self.groups.get(one.group?)?;
            to = one.local.compose(&to);
            if let Some(frame) = found(group.of, &to) {
                return frame;
            }
            to = group.moved.compose(&to);
            one = &group.whole;
        }
    }

    /// What the connectors of the assembly `graph` over `roots` join, and those that hold in a group of it.
    pub(crate) fn joints(
        &self,
        design: &Design,
        roots: &[ShapeId],
        graph: &AssemblyGraph,
    ) -> Vec<Joint> {
        let joined = Joined::new(design, roots);
        let shapes = connector_shapes(design);
        let inside = |graph: AssemblyGraph| Inside {
            owners: owners(design, &graph, shapes.as_flattened()),
            graph,
        };
        let assembly = inside(graph.clone());
        let mut unions = BTreeMap::new();
        for group in self.groups.iter().filter(|g| !g.is_pattern(design)) {
            let union = unions.entry(group.of);
            union.or_insert_with(|| inside(joined.holding_in(design, group.of)));
        }
        let of_groups = self.groups.iter().filter_map(|group| {
            let inside = unions.get(&group.of)?;
            Some((inside, &group.parts))
        });
        let mut joints = Vec::new();
        for (inside, parts) in std::iter::once((&assembly, &self.members)).chain(of_groups) {
            let Inside { graph, owners } = inside;
            // (One with a side on several parts as a whole is no edge there.)
            let on_groups = graph.dangling.iter().filter(|&&c| {
                let known = |o: &Owner| matches!(o, Owner::Member(_) | Owner::Group);
                let sides = &owners[2 * c..2 * c + 2];
                sides.contains(&Owner::Group) && sides.iter().all(known)
            });
            let connectors = graph.edges.iter().map(|e| &e.connector).chain(on_groups);
            let connectors: BTreeSet<usize> = connectors.copied().collect();
            for connector in connectors {
                let on = |side: usize| {
                    let shape = shapes[connector][side];
                    let of_side = 2 * connector + side;
                    self.holders(design, (inside, parts), &unions, (of_side, shape))
                };
                let sides = [on(0), on(1)];
                joints.push(Joint { connector, sides });
            }
        }
        joints
    }

    /// The bodies that may have this side of a connector (its number among all sides, and its shape), of those that
    /// `parts` are, the parts of the graph `inside`.
    fn holders<'a>(
        &'a self,
        design: &Design,
        (mut inside, mut parts): (&'a Inside, &'a Vec<Part>),
        unions: &'a BTreeMap<ShapeId, Inside>,
        (side, shape): (usize, ShapeId),
    ) -> Vec<usize> {
        let mut found = BTreeSet::new();
        loop {
            match inside.owners[side] {
                Owner::Member(part) => {
                    let part = parts[part];
                    let group = match part {
                        Part::Body(_) => None,
                        Part::Group(group) => self.groups.get(group),
                    };
                    // (The copies of a pattern have no graph: any of them may have it.)
                    let next = group.and_then(|g| Some((unions.get(&g.of)?, &g.parts)));
                    let Some(next) = next else {
                        found.extend(self.bodies_in(part));
                        break;
                    };
                    (inside, parts) = next;
                }
                Owner::Group => {
                    let group = leaf_members(design, shape).into_iter();
                    let built: BTreeSet<ShapeId> = group.map(|s| as_built(design, s)).collect();
                    let of_it = inside.graph.parts.iter().zip(parts);
                    let of_it = of_it.filter(|(p, _)| built.contains(&p.shape));
                    found.extend(of_it.flat_map(|(_, &part)| self.bodies_in(part)));
                    break;
                }
                Owner::Missing | Owner::Several(..) => {
                    found.extend(parts.iter().flat_map(|&part| self.bodies_in(part)));
                    break;
                }
            }
        }
        found.into_iter().collect()
    }

    /// Whether all that connector `attach` is on is made.
    pub(crate) fn is_on_a_made_body(&self, joints: &[Joint], attach: usize) -> bool {
        let mut on = joints.iter().filter(|j| j.connector == attach);
        on.any(|j| !j.sides[1].iter().any(|&b| self.bodies[b].bought))
    }

    /// Ask `nearest` for the body that an interface on a group as a whole is on. (An `attach` on one fixes all
    /// that is bought in it.)
    pub(crate) fn settle(&self, design: &Design, joints: &mut [Joint], nearest: &mut Nearest) {
        for joint in joints {
            let connector = &design.connectors[joint.connector];
            let asked = if joint.is_attach(design) { 1 } else { 2 };
            let sides = joint.sides.iter_mut().zip([connector.a, connector.b]);
            for (side, interface) in sides.take(asked).filter(|(s, _)| s.len() > 1) {
                let point = |&b: &usize| {
                    let frame = self.frame(design, b, interface)?;
                    Some((self.bodies[b].shape, frame.trans))
                };
                let points: Option<Vec<_>> = side.iter().map(point).collect();
                let is_on = points.and_then(|points| nearest(&points));
                if let Some(&body) = is_on.and_then(|i| side.get(i)) {
                    *side = vec![body];
                }
            }
        }
    }
}

impl Group {
    fn is_pattern(&self, design: &Design) -> bool {
        !crate::seating::is_union(design, self.of)
    }
}

impl Joint {
    pub(crate) fn is_attach(&self, design: &Design) -> bool {
        design.connectors[self.connector].kind == ConnectorKind::Attach
    }

    /// Whether nobody can tell which body a side of it is on. (An `attach` fixes all that is bought
    /// on its second side.)
    pub(crate) fn is_open(&self, design: &Design) -> bool {
        self.sides[0].len() > 1 || self.sides[1].len() > 1 && !self.is_attach(design)
    }
}

/// What the connectors do in a group: its graph, and who has both sides of each connector there.
struct Inside {
    graph: AssemblyGraph,
    owners: Vec<Owner>,
}
