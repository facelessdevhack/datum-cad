//! The bodies of an assembly, and which of them the connectors hold.
//!
//! The graph of an assembly ([`crate::assembly`]) joins its MEMBERS. One of them can be several bodies: a
//! `union` that is moved or turned as a whole, or a pattern. Such a group is placed as one, so a connector to
//! one body of it holds all of them there. [`loose_bodies`] gives the same connectors to the bodies, and asks of each
//! made one what [`loose_parts_with_preload`] asks of a member: a group gets the answer that its bodies
//! would get if `assembly(…)` listed them one by one; of a pattern that is each copy. A `fuse`, a `cut` … is one
//! body, and so is what is bought as a whole.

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
pub(crate) const MAX_BODIES: usize = 2_000;

/// The most sides that an assembly with something loose in it is looked at from.
const MAX_ROOTS: usize = 16;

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
    /// The group that it is a part of.
    parent: usize,
    /// From its coordinates to those of the parent's `union` or pattern.
    local: Transform,
    /// Of a group: from the coordinates of its `union` or pattern to its own.
    moved: Transform,
    /// Where it stands in its member, and the way there.
    at: Transform,
    way: Way,
    bought: bool,
    /// Of a group: its `union` or pattern, and the nodes of the parts.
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

/// What a shape places as one, although it is several bodies.
struct Group {
    /// The `union`, or the pattern.
    id: ShapeId,
    /// From its coordinates to those of the shape.
    moved: Transform,
    way: Way,
    /// Of a pattern: how many copies it has.
    copies: Option<f64>,
}

/// The `union` or the pattern that `shape` moves as a whole.
fn moved_group(design: &Design, shape: ShapeId, way: Way) -> Option<Group> {
    let (mut id, mut moved, mut way) = (shape, Transform::IDENTITY, way);
    loop {
        let shape = design.shapes.get(id.0)?;
        way = way.through(design, shape);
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
                moved = moved.compose(&crate::tree_walk::step(shape, 0)?);
                id = *shape.inputs.first()?;
                continue;
            }
            _ => return None,
        };
        return (!way.bought).then_some(Group {
            id,
            moved,
            way,
            copies,
        });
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
        let node = |member, parent, shape, local, at, way: Way| Node {
            member,
            shape,
            parent,
            local,
            moved: Transform::IDENTITY,
            at,
            way,
            bought: way.buys(design, shape),
            parts: None,
        };
        let (way, here) = (Way::to_a_member(true), Transform::IDENTITY);
        let mut nodes = vec![node(0, 0, ASSEMBLY, here, here, way)];
        let members = graph.parts.iter();
        nodes.extend(members.map(|p| node(p.index, 0, p.shape, here, here, way)));
        nodes[0].parts = Some((ASSEMBLY, (1..nodes.len()).collect()));
        let mut groups = BTreeMap::from([(ASSEMBLY, inside(graph.clone()))]);
        let (mut next, mut taken_apart) = (1, 0);
        while let Some(of) = nodes.get(next) {
            let (member, outer) = (of.member, of.at);
            if let Some(found) = moved_group(design, of.shape, of.way) {
                let Group {
                    id,
                    moved,
                    way,
                    copies,
                } = found;
                let here = outer.compose(&moved);
                let slots = if let Some(copies) = copies {
                    if copies > MAX_BODIES as f64 {
                        return None;
                    }
                    let pattern = design.shapes.get(id.0)?;
                    let of_it = *pattern.inputs.first()?;
                    let mut slots = Vec::new();
                    for k in 0..copies as usize {
                        let local = crate::tree_walk::step(pattern, k)?;
                        slots.push(nodes.len());
                        let at = here.compose(&local);
                        nodes.push(node(member, next, of_it, local, at, way));
                    }
                    slots
                } else {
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
                            let seat = seat.unwrap_or(Transform::IDENTITY);
                            let at = here.compose(&seat);
                            nodes.push(node(member, next, built, seat, at, way));
                        }
                    }
                    slots
                };
                nodes[next].moved = moved;
                nodes[next].parts = Some((id, slots));
                taken_apart += 1;
            }
            next += 1;
            // (All but the assembly and the groups are a body, or more than one.)
            if nodes.len() - 1 - taken_apart > MAX_BODIES {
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
            // (The copies of a pattern have no graph: any of them may have it.)
            let Some(inside) = self.groups.get(id) else {
                break;
            };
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
        let (mut found, mut seen, mut open) = (Vec::new(), BTreeSet::new(), vec![at]);
        while let Some(at) = open.pop() {
            match self.nodes.get(at).map(|n| &n.parts) {
                Some(Some((_, parts))) => open.extend(parts.iter().rev()),
                // (A part that is bought as a whole is several parts of the group's graph.)
                Some(None) if seen.insert(at) => found.push(at),
                Some(None) => {}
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

    /// Which copy of a pattern `body` is in, the innermost one, counted from 1.
    fn copy_of(&self, mut body: usize) -> Option<usize> {
        while let Some(parent) = self.nodes.get(body).map(|n| n.parent).filter(|&p| p > 0) {
            let (id, parts) = self.nodes.get(parent)?.parts.as_ref()?;
            if !self.groups.contains_key(id) {
                return parts.iter().position(|&p| p == body).map(|k| k + 1);
            }
            body = parent;
        }
        None
    }

    /// The frame of an interface that is on `body` or on a group round it, in the body's coordinates. It is
    /// taken at the nearest group that has it, so a mirror or another copy round that one is not on the way.
    fn frame(&self, body: usize, interface: usize) -> Option<Transform> {
        let (mut at, mut to) = (body, Transform::IDENTITY);
        loop {
            let node = self.nodes.get(at)?;
            let found = |shape, to: &Transform| {
                let there = interface_member_frame(self.design, interface, shape).ok()?;
                Some(there.map(|f| to.inverse().compose(&f)))
            };
            if let Some(frame) = found(node.shape, &to) {
                return frame;
            }
            if node.parent == 0 {
                return None;
            }
            let up = self.nodes.get(node.parent)?;
            to = node.local.compose(&to);
            if let Some(frame) = found(up.parts.as_ref()?.0, &to) {
                return frame;
            }
            to = up.moved.compose(&to);
            at = node.parent;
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
                let point =
                    |&b: &usize| Some((self.nodes[b].shape, self.frame(b, interface)?.trans));
                let points: Option<Vec<_>> = side.iter().map(point).collect();
                let is_on = points.and_then(|points| nearest(&points));
                if let Some(&body) = is_on.and_then(|i| side.get(i)) {
                    *side = vec![body];
                }
            }
        }
        self.joints = joints;
    }

    /// Whether nobody can tell which body a side of the joint is on. (An `attach` fixes all that is bought
    /// on its second side.)
    fn is_open(&self, joint: &Joint) -> bool {
        joint.sides[0].len() > 1 || joint.sides[1].len() > 1 && !self.is_attach(joint)
    }

    /// The bodies to take for the one that the others hang on, the preferred one first. It is one from which all
    /// that are asked for are reached (`on`, else `may`: what hangs on each node, without and with the unclear
    /// joints), whatever the order of the list: [`Bodies::ground`] if that is such a one, and after it those
    /// that an `attach` holds from, which hold more than they are held by. Where there is none, the ground.
    fn roots(&self, on: &[Vec<usize>], may: &[Vec<usize>]) -> Vec<usize> {
        let ground = self.ground();
        let bodies = self.below(0);
        // Asked for are the made ones, and one of each member that is all bought. (A bought part that is moved
        // with a made one is not named where it hangs on nothing.)
        let made: Vec<usize> = bodies
            .iter()
            .copied()
            .filter(|&b| !self.nodes[b].bought)
            .collect();
        let with_made: BTreeSet<usize> = made.iter().map(|&b| self.nodes[b].member).collect();
        let mut bought = BTreeMap::<usize, Vec<usize>>::new();
        for &b in &bodies {
            if !with_made.contains(&self.nodes[b].member) {
                bought.entry(self.nodes[b].member).or_default().push(b);
            }
        }
        let carriers = |ones: &[bool]| {
            let from = self
                .joints
                .iter()
                .filter(|j| self.is_attach(j) && !self.is_open(j));
            let from: BTreeSet<usize> = from.filter_map(|j| j.sides[0].first().copied()).collect();
            let from = bodies.iter().filter(|&&b| ones[b] && from.contains(&b));
            from.copied().take(MAX_ROOTS).collect::<Vec<_>>()
        };
        let from_one = |on: &[Vec<usize>]| {
            // The last start of a walk over the made ones is the only one that can reach all of them. (What
            // reaches them all from a bought one does so over a made one.)
            let mut seen = vec![false; on.len()];
            let mut last = None;
            for &b in &made {
                if !seen[b] {
                    reach(on, b, &mut seen);
                    last = Some(b);
                }
            }
            let last = last?;
            let from = reached(on, last);
            let all = made.iter().all(|&b| from[b])
                && bought.values().all(|of| of.iter().any(|&b| from[b]));
            if !all {
                return None;
            }
            // All that reach it reach all.
            let mut back = vec![Vec::new(); on.len()];
            for (a, hanging) in on.iter().enumerate() {
                for &b in hanging {
                    back[b].push(a);
                }
            }
            let ones = reached(&back, last);
            let mut roots = carriers(&ones);
            if ones[ground] {
                roots.retain(|&b| b != ground);
                roots.insert(0, ground);
            } else if roots.is_empty() {
                roots.push(last);
            }
            Some(roots)
        };
        let found = from_one(on).or_else(|| from_one(may));
        found.unwrap_or_else(|| vec![ground])
    }

    /// The first body, as in a list of the parts. An `attach` holds nothing
    /// to what it fixes, so a bought part that only attaches are on is passed over: a part with a bought one on
    /// it is the same whichever of the two is listed first. So is a bought one that no connector is on, but not one
    /// that is listed first by itself: that one is what the list is built on.
    fn ground(&self) -> usize {
        let bodies = self.below(0);
        let passed = |b: usize| {
            let (mut attached, mut fastened) = (false, false);
            for joint in &self.joints {
                let on = [0, 1].map(|side| joint.sides[side].contains(&b));
                attached |= self.is_attach(joint) && on[1];
                fastened |= on[0] || on[1] && !self.is_attach(joint);
            }
            let is_first =
                || bodies.first() == Some(&b) && self.below(self.nodes[b].member + 1).len() == 1;
            self.nodes[b].bought && !fastened && (attached || !is_first())
        };
        let first = bodies.iter().find(|&&b| !passed(b));
        first.or(bodies.first()).copied().unwrap_or(1)
    }

    /// The bodies that hang on nothing, and those that their connectors leave free: [`LoosePart::member`] is
    /// the node here. With each one, whether a joint that is not clear may hold it.
    fn judge(&self, solved: &SolveResult, stops: &[VerifiedStop]) -> Vec<(LoosePart, bool)> {
        let (mut fastened, mut attached) = (Vec::new(), Vec::new());
        let mut on = vec![Vec::new(); self.nodes.len()];
        for joint in self.joints.iter().filter(|j| !self.is_open(j)) {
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
        // What would hang on the root if each unclear joint were on any of its bodies: one node for each
        // direction stands for all the pairs.
        let mut may = on.clone();
        for joint in self.joints.iter().filter(|j| self.is_open(j)) {
            let back = (!self.is_attach(joint)).then_some([1, 0]);
            for [from, to] in std::iter::once([0, 1]).chain(back) {
                let hub = may.len();
                may.push(joint.sides[to].clone());
                for &body in &joint.sides[from] {
                    may[body].push(hub);
                }
            }
        }
        // Which of two parts holds the other can depend on the side that it is looked at from: the answer of
        // one that finds nothing is the answer.
        let mut first = None;
        for root in self.roots(&on, &may) {
            let told = self.judge_from(root, solved, stops, [&on, &may], &fastened, &attached);
            if told.is_empty() {
                return told;
            }
            first.get_or_insert(told);
        }
        first.unwrap_or_default()
    }

    /// [`Bodies::judge`], with what hangs on each node, and the pairs that the clear joints join.
    fn judge_from(
        &self,
        root: usize,
        solved: &SolveResult,
        stops: &[VerifiedStop],
        [on, may]: [&[Vec<usize>]; 2],
        fastened: &[(usize, usize, usize)],
        attached: &[(usize, usize)],
    ) -> Vec<(LoosePart, bool)> {
        let is_made = |b: usize| self.nodes[b].parts.is_none() && !self.nodes[b].bought;
        let held = reached(on, root);
        let may_be_held = reached(may, root);
        // The bodies that an unclear joint may be on, with something held on its other side.
        let mut beside = BTreeSet::new();
        for joint in self.joints.iter().filter(|j| self.is_open(j)) {
            for (side, other) in [(0, 1), (1, 0)] {
                if joint.sides[other].iter().any(|&b| may_be_held[b]) {
                    beside.extend(joint.sides[side].iter().copied());
                }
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
        for &(a, b, connector) in fastened {
            let mut joint = self.design.connectors[connector].clone();
            for (body, interface) in [(a, &mut joint.a), (b, &mut joint.b)] {
                let mut own = self.design.interfaces[*interface].clone();
                own.frame = self.frame(body, *interface).map(|f| f.to_frame());
                own.face.shape = self.nodes[body].shape;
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
        // What is bought is named where something leaves it free although it hangs on the root (an `attach`
        // fixes it), or where nothing of its member hangs on the root.
        let fixed = |b: usize| {
            let mut without = vec![false; on.len()];
            without[b] = true;
            reach(on, root, &mut without);
            attached
                .iter()
                .any(|&(a, to)| to == b && a != b && without[a])
        };
        let (mut first, mut held_members) = (BTreeMap::new(), BTreeSet::new());
        for (b, node) in self.nodes.iter().enumerate().skip(1) {
            if node.parts.is_none() && held[b] {
                held_members.insert(node.member);
            }
        }
        for member in 1..=self.nodes[0].parts.as_ref().map_or(0, |p| p.1.len()) {
            if let Some(&body) = self.below(member).first() {
                first.insert(body, member - 1);
            }
        }
        loose.retain(|l| {
            let b = l.member;
            is_made(b)
                || match l.reason {
                    LooseReason::NoGroundPath => {
                        first.get(&b).is_some_and(|m| !held_members.contains(m))
                    }
                    _ => b == root || !fixed(b),
                }
        });
        let unclear = |b: usize| match held[b] {
            true => beside.contains(&b),
            false => may_be_held[b],
        };
        let told = loose.into_iter().map(|l| {
            let may = unclear(l.member);
            (l, may)
        });
        told.collect()
    }
}

/// What hangs on the node `root`, over any number of others: `on` has for each one what hangs on it.
fn reached(on: &[Vec<usize>], root: usize) -> Vec<bool> {
    let mut found = vec![false; on.len()];
    reach(on, root, &mut found);
    found
}

/// Mark what hangs on `root` and is not in `found` yet, and `root`.
fn reach(on: &[Vec<usize>], root: usize, found: &mut [bool]) {
    let mut open = vec![root];
    while let Some(at) = open.pop() {
        if !std::mem::replace(&mut found[at], true) {
            open.extend(&on[at]);
        }
    }
}

/// The bodies of the assembly `graph`, placed as in `solved`, that no connector holds although their member
/// seems to be held: the made ones, a bought one that its connectors leave free, and one of a member that is bought
/// and hangs on nothing that is held. `members` is what is known of the members, before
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
    let names = member_display_names(design, graph);
    let mut found = Vec::new();
    for (l, unclear) in bodies.judge(solved, stops) {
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
        if let Some(copy) = bodies.copy_of(l.member) {
            name = format!("{name} (copy {copy})");
        }
        // (A hub or a carriage is held by its joint: what stops it at the ends is asked of members.)
        let is_told = |c: &RetentionClaim| {
            let said = known.map_or(&[][..], |m| &m.claims);
            matches!(c.kind, ClaimKind::Axial | ClaimKind::Travel)
                || (said.iter()).any(|k| (k.connector, k.kind) == (c.connector, c.kind))
        };
        let (reason, detail) = match l.reason {
            _ if unclear => (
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
