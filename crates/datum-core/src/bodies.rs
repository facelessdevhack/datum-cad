//! The bodies of an assembly, and which of them the connectors hold.
//!
//! The graph of an assembly ([`crate::assembly`]) joins its MEMBERS. One of them can be several bodies: a
//! `union` that is moved or turned as a whole. Such a group is placed as one, so a connector to one body of
//! it holds all of them there. [`loose_bodies`] gives the same connectors to the bodies, and asks of each
//! made one what [`loose_parts_with_preload`] asks of a member: a group gets the answer that its bodies
//! would get if `assembly(…)` listed them one by one. A `fuse`, a `cut`, a pattern … is one body, and so is
//! what is bought as a whole.

use std::collections::{BTreeMap, BTreeSet};

use crate::assembly::{
    interface_member_frame, leaf_members, loose_parts_with_preload, member_display_names,
    path_transform, source_name, AssemblyEdge, AssemblyGraph, ClaimKind, LoosePart, LooseReason,
    LooseReport, RetentionClaim, SolveResult, SubPart, Transform,
};
use crate::bought::Way;
use crate::geom::GeometryBackend;
use crate::ir::{ConnectorKind, Design, DofSet, ShapeId, ShapeKind};
use crate::seating::{connector_shapes, owners, Joined, Owner};
use crate::spring_statics::VerifiedStop;

/// The most bodies of one assembly that are told apart.
const MAX_BODIES: usize = 2_000;

/// The ball (mm) that stands for a point, and by how much nearer a point is to the body that it is on.
const POINT_MM: f64 = 0.05;
const NEARER_MM: f64 = 0.01;

/// Which of these bodies a point is on, each with that point in its own coordinates (mm). Asked where an
/// interface is on a group as a whole, whose bodies the source does not tell apart.
pub type Nearest<'a> = dyn FnMut(&[(ShapeId, [f64; 3])]) -> Option<usize> + 'a;

/// [`Nearest`], measured.
pub fn nearest(
    design: &Design,
    bodies: &[(ShapeId, [f64; 3])],
    backend: &mut impl GeometryBackend,
) -> Option<usize> {
    let mut away = Vec::new();
    for (i, &(shape, [x, y, z])) in bodies.iter().enumerate() {
        let (body, _) = crate::geom::lower_shape_to(design, backend, shape).ok()?;
        let point = backend.sphere(POINT_MM).ok()?;
        let point = backend.translate(point, x, y, z).ok()?;
        away.push((backend.separation(body, point).ok()?.max(0.0), i));
    }
    away.sort_by(|a, b| a.0.total_cmp(&b.0));
    match away[..] {
        [(near, i), (next, _), ..] if next - near > NEARER_MM => Some(i),
        _ => None,
    }
}

/// The assembly among the groups: the `union` that no shape stands for.
const ASSEMBLY: ShapeId = ShapeId(usize::MAX);

/// The assembly, a body of it, or a group that is moved as a whole.
struct Node {
    member: usize,
    shape: ShapeId,
    /// Where it stands in its member, and the way there.
    at: Transform,
    way: Way,
    bought: bool,
    /// Of a group: its `union`, and the nodes of the parts of that one's graph.
    parts: Option<(ShapeId, Vec<usize>)>,
}

/// What the connectors do in a group: its graph, and who has both sides of each connector there.
struct Inside {
    graph: AssemblyGraph,
    owners: Vec<Owner>,
}

/// A connector and the bodies that may hold its sides: several where one is on a group as a whole.
struct Joint {
    connector: usize,
    sides: [Vec<usize>; 2],
}

pub(crate) struct Bodies<'d> {
    design: &'d Design,
    /// The assembly, its members in their order, then what is in them.
    nodes: Vec<Node>,
    groups: BTreeMap<ShapeId, Inside>,
    joints: Vec<Joint>,
}

/// The `union` that `shape` moves as a whole, where that stands, and the way into it.
fn moved_group(design: &Design, shape: ShapeId, way: Way) -> Option<(ShapeId, Transform, Way)> {
    let (mut id, mut at, mut way) = (shape, Transform::IDENTITY, way);
    loop {
        let shape = design.shapes.get(id.0)?;
        way = way.through(design, shape);
        match shape.kind {
            ShapeKind::Union => return (!way.bought).then_some((id, at, way)),
            ShapeKind::Translate { .. } | ShapeKind::Rotate { .. } | ShapeKind::Mirror { .. } => {
                at = at.compose(&crate::tree_walk::step(shape, 0)?);
                id = *shape.inputs.first()?;
            }
            _ => return None,
        }
    }
}

/// The parts of the `union` `id`, found on this `way`, and the ways to them: those of a `union` in it are
/// parts of it as well, but one that is bought as a whole is one part.
fn parts_of(design: &Design, id: ShapeId, way: Way) -> Vec<(ShapeId, Way)> {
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
    found
}

fn as_built(design: &Design, shape: ShapeId) -> ShapeId {
    design.seated.get(&shape).copied().unwrap_or(shape)
}

impl<'d> Bodies<'d> {
    /// `None`: more than [`MAX_BODIES`].
    pub(crate) fn new(
        design: &'d Design,
        roots: &[ShapeId],
        graph: &AssemblyGraph,
    ) -> Option<Self> {
        let joined = Joined::new(design, roots);
        let shapes = connector_shapes(design);
        let inside = |graph: AssemblyGraph| Inside {
            owners: owners(design, &graph, shapes.as_flattened()),
            graph,
        };
        let node = |member, shape, at, way: Way| Node {
            member,
            shape,
            at,
            way,
            bought: way.buys(design, shape),
            parts: None,
        };
        let way = Way::to_a_member(true);
        let mut nodes = vec![node(0, ASSEMBLY, Transform::IDENTITY, way)];
        let members = graph.parts.iter();
        nodes.extend(members.map(|p| node(p.index, p.shape, Transform::IDENTITY, way)));
        nodes[0].parts = Some((ASSEMBLY, (1..nodes.len()).collect()));
        let mut groups = BTreeMap::from([(ASSEMBLY, inside(graph.clone()))]);
        let mut next = 1;
        while let Some(of) = nodes.get(next) {
            let (member, group) = (of.member, moved_group(design, of.shape, of.way));
            if let Some((id, moved, way)) = group {
                let here = of.at.compose(&moved);
                let group = groups.entry(id);
                let group = group.or_insert_with(|| inside(joined.holding_in(design, id)));
                let index = group.graph.parts.iter().map(|p| (p.shape, p.index));
                let index: BTreeMap<ShapeId, usize> = index.collect();
                let mut slots = vec![usize::MAX; index.len()];
                for (part, way) in parts_of(design, id, way) {
                    let new = nodes.len();
                    let mut is_new = false;
                    for leaf in leaf_members(design, part) {
                        let slot = index.get(&as_built(design, leaf));
                        if let Some(slot @ &mut usize::MAX) = slot.map(|&i| &mut slots[i]) {
                            *slot = new;
                            is_new = true;
                        }
                    }
                    if is_new {
                        let built = as_built(design, part);
                        let seat = path_transform(design, part, built);
                        let at = here.compose(&seat.unwrap_or(Transform::IDENTITY));
                        nodes.push(node(member, built, at, way));
                    }
                }
                nodes[next].parts = Some((id, slots));
            }
            next += 1;
            if nodes.len() > MAX_BODIES {
                return None;
            }
        }
        let mut bodies = Bodies {
            design,
            nodes,
            groups,
            joints: Vec::new(),
        };
        for (at, node) in bodies.nodes.iter().enumerate() {
            let inside = node
                .parts
                .as_ref()
                .and_then(|(id, _)| bodies.groups.get(id));
            let Some(Inside { graph, owners }) = inside else {
                continue;
            };
            // (One with a side on several parts as a whole is no edge there.)
            let on_groups = graph.dangling.iter().filter(|&&c| {
                let known = |o: &Owner| matches!(o, Owner::Member(_) | Owner::Group);
                let sides = &owners[2 * c..2 * c + 2];
                sides.contains(&Owner::Group) && sides.iter().all(known)
            });
            let connectors = graph.edges.iter().map(|e| &e.connector).chain(on_groups);
            let connectors: BTreeSet<usize> = connectors.copied().collect();
            let joints = connectors.into_iter().map(|connector| Joint {
                connector,
                sides: [0, 1].map(|side| bodies.holders(at, connector, side, &shapes)),
            });
            let joints: Vec<Joint> = joints.collect();
            bodies.joints.extend(joints);
        }
        Some(bodies)
    }

    /// The bodies below the node `at` that may have this side of a connector.
    fn holders(
        &self,
        mut at: usize,
        connector: usize,
        side: usize,
        shapes: &[[ShapeId; 2]],
    ) -> Vec<usize> {
        while let Some((id, parts)) = self.nodes.get(at).and_then(|n| n.parts.as_ref()) {
            let inside = &self.groups[id];
            match inside.owners[2 * connector + side] {
                Owner::Member(part) => at = parts[part],
                Owner::Group => {
                    let group = leaf_members(self.design, shapes[connector][side]);
                    let built = group.into_iter().map(|s| as_built(self.design, s));
                    let built: BTreeSet<ShapeId> = built.collect();
                    let of_it = inside.graph.parts.iter().zip(parts);
                    let of_it = of_it.filter(|(p, _)| built.contains(&p.shape));
                    let of_it: BTreeSet<usize> = of_it.map(|(_, &node)| node).collect();
                    return of_it.into_iter().flat_map(|n| self.below(n)).collect();
                }
                Owner::Missing | Owner::Several(..) => break,
            }
        }
        self.below(at)
    }

    /// The bodies below the node `at`, or itself.
    fn below(&self, at: usize) -> Vec<usize> {
        let (mut found, mut open) = (Vec::new(), vec![at]);
        while let Some(at) = open.pop() {
            match self.nodes.get(at).map(|n| &n.parts) {
                Some(Some((_, parts))) => open.extend(parts.iter().rev()),
                Some(None) => found.push(at),
                None => {}
            }
        }
        found
    }

    fn is_attach(&self, joint: &Joint) -> bool {
        self.design.connectors[joint.connector].kind == ConnectorKind::Attach
    }

    /// Whether all that connector `attach` is on in the assembly is made.
    pub(crate) fn is_on_a_made_body(&self, attach: usize) -> bool {
        let mut on = self.joints.iter().filter(|j| j.connector == attach);
        on.any(|j| !j.sides[1].iter().any(|&b| self.nodes[b].bought))
    }

    /// The frame of an interface that is on `body` or on a group round it, in the body's coordinates.
    fn frame(&self, body: &Node, interface: usize) -> Option<Transform> {
        match interface_member_frame(self.design, interface, body.shape) {
            Ok(own) => own,
            Err(_) => {
                let member = self.nodes[body.member + 1].shape;
                let there = interface_member_frame(self.design, interface, member);
                Some(body.at.inverse().compose(&there.ok()??))
            }
        }
    }

    /// Ask `nearest` for the body that an interface on a group as a whole is on. (An `attach` on one fixes all
    /// that is bought in it.)
    fn settle(&mut self, nearest: &mut Nearest) {
        let mut joints = std::mem::take(&mut self.joints);
        for joint in &mut joints {
            let connector = &self.design.connectors[joint.connector];
            let asked = if self.is_attach(joint) { 1 } else { 2 };
            let sides = joint.sides.iter_mut().zip([connector.a, connector.b]);
            for (side, interface) in sides.take(asked).filter(|(s, _)| s.len() > 1) {
                let point = |&b: &usize| {
                    let body = &self.nodes[b];
                    Some((body.shape, self.frame(body, interface)?.trans))
                };
                let points: Option<Vec<_>> = side.iter().map(point).collect();
                let is_on = points.and_then(|points| nearest(&points));
                if let Some(&body) = is_on.and_then(|i| side.get(i)) {
                    *side = vec![body];
                }
            }
        }
        self.joints = joints;
    }

    /// The bodies that hang on nothing, and the made ones that their connectors leave free, if the joints that
    /// `counts` accepts are what holds them: [`LoosePart::member`] is the node here.
    fn judge(
        &self,
        solved: &SolveResult,
        stops: &[VerifiedStop],
        counts: impl Fn(&Joint) -> bool,
    ) -> Vec<LoosePart> {
        let is_made = |b: usize| self.nodes[b].parts.is_none() && !self.nodes[b].bought;
        let (mut fastened, mut attached) = (Vec::new(), Vec::new());
        let mut on = vec![Vec::new(); self.nodes.len()];
        for joint in self.joints.iter().filter(|j| counts(j)) {
            let pairs = joint.sides[0].iter();
            let pairs = pairs.flat_map(|&a| joint.sides[1].iter().map(move |&b| (a, b)));
            for (a, b) in pairs.filter(|(a, b)| a != b) {
                if !self.is_attach(joint) {
                    fastened.push((a, b, joint.connector));
                    on[b].push(a);
                } else if self.nodes[b].bought {
                    attached.push((a, b));
                } else {
                    continue;
                }
                on[a].push(b);
            }
        }
        // They hang on the body that holds the most of them, and of the members: one of the ground, or, where
        // that is attached to another one, that one, so that the order of the members says nothing.
        let ground = self.below(1).into_iter();
        let (mut root, mut held, mut most) = (0, vec![false; on.len()], None);
        for from in ground.chain(attached.iter().map(|&(a, _)| a)) {
            let with_it = reached(&on, from);
            let held_here = (0..on.len()).filter(|&b| with_it[b]);
            let members: BTreeSet<usize> =
                held_here.clone().map(|b| self.nodes[b].member).collect();
            let count = members.len() + held_here.filter(|&b| is_made(b)).count();
            if most.is_none_or(|most| count > most) {
                (root, held, most) = (from, with_it, Some(count));
            }
        }
        // (The root comes first, in the place of the assembly.)
        let index = |b: usize| match b {
            0 => root,
            b if b == root => 0,
            b => b,
        };
        // The connectors once more, each on the bodies that it joins.
        let mut design = Design::default();
        let mut edges = Vec::new();
        for &(a, b, connector) in &fastened {
            let mut joint = self.design.connectors[connector].clone();
            for (body, interface) in [(a, &mut joint.a), (b, &mut joint.b)] {
                let body = &self.nodes[body];
                let mut own = self.design.interfaces[*interface].clone();
                own.frame = self.frame(body, *interface).map(|f| f.to_frame());
                own.face.shape = body.shape;
                *interface = design.interfaces.len();
                design.interfaces.push(own);
            }
            edges.push((a, b, design.connectors.len()));
            design.connectors.push(joint);
        }
        // An `attach` is an edge without a connector: what is attached hangs on it, and nothing else is held.
        edges.extend(attached.iter().map(|&(a, b)| (a, b, usize::MAX)));
        let place = |i: usize| {
            let body = &self.nodes[index(i)];
            let member = solved.placement(body.member).filter(|_| held[index(i)])?;
            Some(member.compose(&body.at))
        };
        let part = |index_: usize| SubPart {
            shape: self.nodes[index(index_)].shape,
            index: index_,
        };
        let edge = |(a, b, connector)| AssemblyEdge {
            a: index(a),
            b: index(b),
            connector,
        };
        let graph = AssemblyGraph {
            parts: (0..on.len()).map(part).collect(),
            edges: edges.into_iter().map(edge).collect(),
            ..Default::default()
        };
        let placed = SolveResult {
            placements: (0..on.len()).map(place).collect(),
            ..Default::default()
        };
        // (A stop holds the body that its interface is on.)
        let stops = stops.iter().flat_map(|stop| {
            let hit = self.design.spring_stops.get(stop.state.site.0);
            let bodies = self.below(stop.state.members[1] + 1).into_iter();
            let bodies = bodies.filter(move |&b| {
                let on = |i| interface_member_frame(self.design, i, self.nodes[b].shape).is_ok();
                hit.is_some_and(|s| on(s.hit.interface))
            });
            bodies.map(|b| {
                let mut stop = stop.clone();
                stop.state.members[1] = index(b);
                stop
            })
        });
        let stops: Vec<VerifiedStop> = stops.collect();
        let mut loose = loose_parts_with_preload(&design, &graph, &placed, &stops).loose;
        for l in &mut loose {
            l.member = index(l.member);
            for claim in &mut l.claims {
                claim.connector = fastened[claim.connector].2;
            }
        }
        // (What is bought is named where nothing of its member hangs on the root.)
        loose.retain(|l| {
            let of_it = self.below(self.nodes[l.member].member + 1);
            is_made(l.member) || of_it.first() == Some(&l.member) && of_it.iter().all(|&b| !held[b])
        });
        loose
    }
}

/// What hangs on the node `root`, over any number of others: `on` has for each one what hangs on it.
fn reached(on: &[Vec<usize>], root: usize) -> Vec<bool> {
    let mut found = vec![false; on.len()];
    let mut open = vec![root];
    while let Some(at) = open.pop() {
        if !std::mem::replace(&mut found[at], true) {
            open.extend(&on[at]);
        }
    }
    found
}

/// The bodies of the assembly `graph`, placed as in `solved`, that no connector holds although their member
/// seems to be held: the made ones, and one of a member that is bought and hangs on nothing that is held. `members` is what is known of the members, before
/// their retention is proven: what is said there is not said again. `nearest` is asked where an interface is
/// on a group as a whole.
pub fn loose_bodies(
    design: &Design,
    graph: &AssemblyGraph,
    solved: &SolveResult,
    stops: &[VerifiedStop],
    members: &LooseReport,
    nearest: &mut Nearest,
) -> Vec<LoosePart> {
    let is_group = |p: &SubPart| moved_group(design, p.shape, Way::to_a_member(true)).is_some();
    let is_attach = |e: &AssemblyEdge| {
        let connector = design.connectors.get(e.connector);
        connector.is_some_and(|c| c.kind == ConnectorKind::Attach)
    };
    // (A group that is emitted by itself, not in an `assembly(…)`, is one print.)
    let root = crate::history::assembly_root(design);
    let is_print = |p: &SubPart| root == Some(p.shape);
    let asked = graph.parts.iter().any(is_group) || graph.edges.iter().any(is_attach);
    if !asked || graph.parts.iter().any(is_print) {
        return Vec::new();
    }
    let told = |member, shape, reason, detail| LoosePart {
        member,
        shape,
        reason,
        residual: DofSet::EMPTY,
        detail: Some(detail),
        claims: Vec::new(),
    };
    let Some(mut bodies) = Bodies::new(design, root.as_slice(), graph) else {
        let many =
            format!("it is in an assembly of more than {MAX_BODIES} bodies, too many to look at");
        let ground = graph.parts[0].shape;
        return vec![told(0, ground, LooseReason::PendingRetention, many)];
    };
    bodies.settle(nearest);
    // An interface on a group as a whole whose body nobody can tell holds all of them, or none.
    let is_open = |j: &Joint| j.sides[0].len() > 1 || j.sides[1].len() > 1 && !bodies.is_attach(j);
    let loose = bodies.judge(solved, stops, |_| true);
    let mut open = Vec::new();
    if bodies.joints.iter().any(is_open) {
        open = bodies.judge(solved, stops, |j| !is_open(j));
        open.retain(|l| loose.iter().all(|k| k.member != l.member));
    }
    let names = member_display_names(design, graph);
    let mut found = Vec::new();
    for (i, l) in loose.iter().chain(&open).enumerate() {
        let body = &bodies.nodes[l.member];
        let known = members.loose.iter().find(|m| m.member == body.member);
        if known.is_some_and(|m| m.reason != LooseReason::PendingRetention) {
            continue;
        }
        let mut name = format!("`{}`", names[body.member]);
        if graph.parts[body.member].shape != body.shape {
            let own = source_name(design, body.shape).unwrap_or_else(|| "a body".to_string());
            name = format!("`{own}` in the group {name}");
        }
        // (A hub or a carriage is held by its joint: what stops it at the ends is asked of members.)
        let is_told = |c: &RetentionClaim| {
            let said = known.map_or(&[][..], |m| &m.claims);
            matches!(c.kind, ClaimKind::Axial | ClaimKind::Travel)
                || (said.iter()).any(|k| (k.connector, k.kind) == (c.connector, c.kind))
        };
        let (reason, detail) = match l.reason {
            _ if i >= loose.len() => (
                LooseReason::PendingRetention,
                format!(
                    "whether a connector holds {name} cannot be told: one is on a group as a whole, and \
                     not on the part of it that is meant. Provide its interface on that part"
                ),
            ),
            LooseReason::PendingRetention if l.claims.iter().all(is_told) => continue,
            LooseReason::PendingRetention => (
                l.reason,
                format!(
                    "{name} only sits in a nest or a dovetail, and whether that holds it is not measured \
                     beside a group that is moved as a whole: give it a connector that does, or list the \
                     parts of the group in `assembly(…)` one by one"
                ),
            ),
            LooseReason::ResidualFreedom if l.residual != DofSet::ALL => {
                let free = l.detail.clone();
                let free = free.unwrap_or_else(|| l.residual.describe());
                (l.reason, format!("{name}: {free}"))
            }
            _ => (
                LooseReason::NoGroundPath,
                format!(
                    "no connector holds {name}: one to a part beside it holds only that part, and an \
                     `attach` only what is bought. Give it a connector of its own (`glue`, `screw`, two \
                     `bolt`s, …) to a part that is held, or make one body of the two with `fuse`"
                ),
            ),
        };
        found.push(told(body.member, body.shape, reason, detail));
    }
    found.sort_by_key(|l| l.member);
    found
}
