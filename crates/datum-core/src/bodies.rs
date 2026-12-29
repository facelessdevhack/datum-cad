//! Which bodies of an assembly the connectors hold.
//!
//! The graph of an assembly joins its members, and a group that is moved as a whole is one of these: a connector
//! to one body of it holds all of them there. [`loose_bodies`] gives the same connectors to the bodies of the
//! [`Machine`], and asks of each made one what [`loose_parts_with_preload`] asks of a member: a group gets the
//! answer that its bodies would get if `assembly(…)` listed them one by one; of a pattern that is each copy.

use std::collections::{BTreeMap, BTreeSet};
use std::sync::OnceLock;

use crate::assembly::{
    interface_member_frame, loose_parts_with_preload, member_display_names, source_name,
    AssemblyEdge, AssemblyGraph, ClaimKind, LoosePart, LooseReason, LooseReport, RetentionClaim,
    SolveResult, SubPart,
};
use crate::diag::Diagnostic;
use crate::geom::GeometryBackend;
use crate::ir::{ConnectorKind, Design, DofSet, ShapeId};
use crate::spring_statics::VerifiedStop;
use crate::taken_apart::{is_group, Joint, Machine, MAX_BODIES};

/// The most sides that an assembly with something loose in it is looked at from.
const MAX_ROOTS: usize = 16;

/// The ball (mm) that stands for a point, and by how much nearer a point is to the body that it is on.
const POINT_MM: f64 = 0.05;
const NEARER_MM: f64 = 0.01;

/// Which of these bodies a point is on, each with that point in its own coordinates (mm). Asked where an
/// interface is on a group as a whole, whose bodies the source does not tell apart.
pub type Nearest<'a> = dyn FnMut(&[(ShapeId, [f64; 3])]) -> Option<usize> + 'a;

/// How far (mm) each of these bodies is from its point, given in the body's own coordinates (mm).
pub fn away(
    design: &Design,
    bodies: &[(ShapeId, [f64; 3])],
    backend: &mut impl GeometryBackend,
) -> Vec<Option<f64>> {
    let mut one = |&(shape, [x, y, z]): &(ShapeId, [f64; 3])| {
        let (body, _) = crate::geom::lower_shape_to(design, backend, shape).ok()?;
        let point = backend.sphere(POINT_MM).ok()?;
        let point = backend.translate(point, x, y, z).ok()?;
        Some(backend.separation(body, point).ok()?.max(0.0))
    };
    bodies.iter().map(&mut one).collect()
}

/// Those that are as near as the nearest one; none where one of them is not measured.
pub(crate) fn all_nearest(away: &[Option<f64>]) -> Vec<usize> {
    let Some(away) = away.iter().copied().collect::<Option<Vec<f64>>>() else {
        return Vec::new();
    };
    let least = away.iter().copied().reduce(f64::min).unwrap_or(0.0);
    let is_near = |i: &usize| away[*i] - least <= NEARER_MM;
    (0..away.len()).filter(is_near).collect()
}

/// [`Nearest`], measured.
pub fn nearest(
    design: &Design,
    bodies: &[(ShapeId, [f64; 3])],
    backend: &mut impl GeometryBackend,
) -> Option<usize> {
    match all_nearest(&away(design, bodies, backend))[..] {
        [one] => Some(one),
        _ => None,
    }
}

/// [`away`] with a kernel of its own.
pub type Away = fn(&Design, &[(ShapeId, [f64; 3])]) -> Vec<Option<f64>>;

static AWAY: OnceLock<Away> = OnceLock::new();

/// Name the kernel that tells for every design from now on which part of a group a connector on the group as
/// a whole is on. A second one is ignored. Without one a group with such a connector is not taken apart.
pub fn measure_with(kernel: Away) {
    let _ = AWAY.set(kernel);
}

/// [`away`] by the kernel that is named ([`measure_with`]).
pub(crate) fn measured_away(design: &Design, bodies: &[(ShapeId, [f64; 3])]) -> Vec<Option<f64>> {
    let kernel = AWAY.get().filter(|_| !bodies.is_empty());
    kernel.map_or(vec![None; bodies.len()], |away| away(design, bodies))
}

/// `E0921`: a group of the deliverable `root` that is moved as a whole, with something in it that moves or springs, for
/// a command that makes one part of the group and would lose that.
pub fn moving_in_a_group(design: &Design, root: ShapeId) -> Option<Diagnostic> {
    let (group, what, span) = crate::taken_apart::moving_inside(design, root)?;
    let message = format!(
        "the group `{group}` is moved as a whole, so it would be exported as one part, without the {what} between \
         its parts: list these in `assembly(…)` one by one"
    );
    Some(Diagnostic::error(message, span).with_code("E0921"))
}

/// The bodies of an assembly and what is on them.
struct Held<'d> {
    design: &'d Design,
    machine: &'d Machine,
    joints: Vec<Joint>,
}

impl Held<'_> {
    /// The bodies to take for the one that the others hang on, the preferred one first. It is one from which all
    /// that are asked for are reached (`on`, else `may`: what hangs on each node, without and with the unclear
    /// joints), whatever the order of the list: [`Held::ground`] if that is such a one, and after it those
    /// that an `attach` holds from, which hold more than they are held by. Where there is none, the ground.
    fn roots(&self, on: &[Vec<usize>], may: &[Vec<usize>]) -> Vec<usize> {
        let ground = self.ground();
        let listed = &self.machine.bodies;
        // Asked for are the made ones, and one of each member that is all bought. (A bought part that is moved
        // with a made one is not named where it hangs on nothing.)
        let made: Vec<usize> = (0..listed.len()).filter(|&b| !listed[b].bought).collect();
        let with_made: BTreeSet<usize> = made.iter().map(|&b| listed[b].member).collect();
        let mut bought = BTreeMap::<usize, Vec<usize>>::new();
        for (b, body) in listed.iter().enumerate() {
            if !with_made.contains(&body.member) {
                bought.entry(body.member).or_default().push(b);
            }
        }
        let carriers = |ones: &[bool]| {
            let from = self
                .joints
                .iter()
                .filter(|j| j.is_attach(self.design) && !j.is_open(self.design));
            let from: BTreeSet<usize> = from.filter_map(|j| j.sides[0].first().copied()).collect();
            let from = (0..listed.len()).filter(|&b| ones[b] && from.contains(&b));
            from.take(MAX_ROOTS).collect::<Vec<_>>()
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
        let listed = &self.machine.bodies;
        let passed = |b: usize| {
            let (mut attached, mut fastened) = (false, false);
            for joint in &self.joints {
                let on = [0, 1].map(|side| joint.sides[side].contains(&b));
                attached |= joint.is_attach(self.design) && on[1];
                fastened |= on[0] || on[1] && !joint.is_attach(self.design);
            }
            let is_first = || b == 0 && self.machine.bodies_of(listed[b].member).len() == 1;
            listed[b].bought && !fastened && (attached || !is_first())
        };
        (0..listed.len()).find(|&b| !passed(b)).unwrap_or(0)
    }

    /// The bodies that hang on nothing, and those that their connectors leave free: [`LoosePart::member`] is
    /// the body here. With each one, whether a joint that is not clear may hold it.
    fn judge(&self, solved: &SolveResult, stops: &[VerifiedStop]) -> Vec<(LoosePart, bool)> {
        let (mut fastened, mut attached) = (Vec::new(), Vec::new());
        let mut on = vec![Vec::new(); self.machine.bodies.len()];
        for joint in self.joints.iter().filter(|j| !j.is_open(self.design)) {
            let pairs = joint.sides[0].iter();
            let pairs = pairs.flat_map(|&a| joint.sides[1].iter().map(move |&b| (a, b)));
            for (a, b) in pairs.filter(|(a, b)| a != b) {
                if !joint.is_attach(self.design) {
                    fastened.push((a, b, joint.connector));
                    on[b].push(a);
                } else if self.machine.bodies[b].bought {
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
        for joint in self.joints.iter().filter(|j| j.is_open(self.design)) {
            let back = (!joint.is_attach(self.design)).then_some([1, 0]);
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

    /// [`Held::judge`], with what hangs on each node, and the pairs that the clear joints join.
    fn judge_from(
        &self,
        root: usize,
        solved: &SolveResult,
        stops: &[VerifiedStop],
        [on, may]: [&[Vec<usize>]; 2],
        fastened: &[(usize, usize, usize)],
        attached: &[(usize, usize)],
    ) -> Vec<(LoosePart, bool)> {
        let listed = &self.machine.bodies;
        let held = reached(on, root);
        let may_be_held = reached(may, root);
        // The bodies that an unclear joint may be on, with something held on its other side.
        let mut beside = BTreeSet::new();
        for joint in self.joints.iter().filter(|j| j.is_open(self.design)) {
            for (side, other) in [(0, 1), (1, 0)] {
                if joint.sides[other].iter().any(|&b| may_be_held[b]) {
                    beside.extend(joint.sides[side].iter().copied());
                }
            }
        }
        // The number of a body in the graph that is judged, where the root is the first, and the body of a number.
        let number = |b: usize| match b {
            b if b == root => 0,
            b if b < root => b + 1,
            b => b,
        };
        let body_of = |i: usize| match i {
            0 => root,
            i if i <= root => i - 1,
            i => i,
        };
        // The connectors once more, each on the bodies that it joins.
        let mut design = Design::default();
        let mut edges = Vec::new();
        for &(a, b, connector) in fastened {
            let mut joint = self.design.connectors[connector].clone();
            for (body, interface) in [(a, &mut joint.a), (b, &mut joint.b)] {
                let mut own = self.design.interfaces[*interface].clone();
                let frame = self.machine.frame(self.design, body, *interface);
                own.frame = frame.map(|f| f.to_frame());
                own.face.shape = listed[body].shape;
                *interface = design.interfaces.len();
                design.interfaces.push(own);
            }
            edges.push((a, b, design.connectors.len()));
            design.connectors.push(joint);
        }
        // An `attach` is an edge without a connector: what is attached hangs on it, and nothing else is held.
        edges.extend(attached.iter().map(|&(a, b)| (a, b, usize::MAX)));
        let place = |i: usize| {
            let body = &listed[body_of(i)];
            let member = solved.placement(body.member).filter(|_| held[body_of(i)])?;
            Some(member.compose(&body.at))
        };
        let part = |index: usize| SubPart {
            shape: listed[body_of(index)].shape,
            index,
        };
        let edge = |(a, b, connector)| AssemblyEdge {
            a: number(a),
            b: number(b),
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
            let bodies = self.machine.bodies_of(stop.state.members[1]);
            let bodies = bodies.filter(move |&b| {
                let on = |i| interface_member_frame(self.design, i, listed[b].shape).is_ok();
                hit.is_some_and(|s| on(s.hit.interface))
            });
            bodies.map(|b| {
                let mut stop = stop.clone();
                stop.state.members[1] = number(b);
                stop
            })
        });
        let stops: Vec<VerifiedStop> = stops.collect();
        let mut loose = loose_parts_with_preload(&design, &graph, &placed, &stops).loose;
        for l in &mut loose {
            l.member = body_of(l.member);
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
        for (b, body) in listed.iter().enumerate() {
            if held[b] {
                held_members.insert(body.member);
            }
            first.entry(body.member).or_insert(b);
        }
        loose.retain(|l| {
            let b = l.member;
            let member = listed[b].member;
            !listed[b].bought
                || match l.reason {
                    LooseReason::NoGroundPath => {
                        first.get(&member) == Some(&b) && !held_members.contains(&member)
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

/// What hangs on the body `root`, over any number of others: `on` has for each one what hangs on it.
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
    let is_attach = |e: &AssemblyEdge| {
        let connector = design.connectors.get(e.connector);
        connector.is_some_and(|c| c.kind == ConnectorKind::Attach)
    };
    // (A group that is emitted by itself, not in an `assembly(…)`, is one print.)
    let root = crate::history::assembly_root(design);
    let is_print = |p: &SubPart| root == Some(p.shape);
    let asked =
        graph.parts.iter().any(|p| is_group(design, p.shape)) || graph.edges.iter().any(is_attach);
    let told = |member, shape, reason, detail| LoosePart {
        member,
        shape,
        reason,
        residual: DofSet::EMPTY,
        detail: Some(detail),
        claims: Vec::new(),
    };
    let names = member_display_names(design, graph);
    let unseen = root.and_then(|root| design.unseen.get(&root));
    let unseen = unseen.into_iter().flatten().filter_map(|(shape, why)| {
        let member = graph.parts.iter().position(|p| p.shape == *shape)?;
        let detail = format!("the group `{}`: {why}", names[member]);
        Some(told(member, *shape, LooseReason::NotLookedInto, detail))
    });
    let unseen: Vec<LoosePart> = unseen.collect();
    if !asked || graph.parts.iter().any(is_print) {
        return unseen;
    }
    let machine = Machine::new(design, graph);
    if machine.too_many {
        let many =
            format!("it is in an assembly of more than {MAX_BODIES} bodies, too many to look at");
        let ground = graph.parts[0].shape;
        return vec![told(0, ground, LooseReason::PendingRetention, many)];
    }
    // (Groups without a part are no bodies.)
    if machine.bodies.is_empty() {
        return unseen;
    }
    let mut joints = machine.joints(design, root.as_slice(), graph);
    machine.settle(design, &mut joints, nearest);
    let held = Held {
        design,
        machine: &machine,
        joints,
    };
    let mut found = Vec::new();
    for (l, unclear) in held.judge(solved, stops) {
        let body = &machine.bodies[l.member];
        let known = members.loose.iter().find(|m| m.member == body.member);
        if known.is_some_and(|m| m.reason != LooseReason::PendingRetention) {
            continue;
        }
        let mut name = format!("`{}`", names[body.member]);
        if graph.parts[body.member].shape != body.shape {
            let own = source_name(design, body.shape).unwrap_or_else(|| "a body".to_string());
            name = format!("`{own}` in the group {name}");
        }
        if let Some(copy) = machine.copy_of(l.member) {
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
        let depth = machine.groups_round(l.member).count();
        found.push((depth, told(body.member, body.shape, reason, detail)));
    }
    found.sort_by_key(|(depth, l)| (l.member, *depth));
    let found = found.into_iter().map(|(_, l)| l);
    // (That a nest in it is not proven is a part of what is not looked into.)
    let is_new = |l: &LoosePart| {
        l.reason != LooseReason::PendingRetention || unseen.iter().all(|u| u.member != l.member)
    };
    let found: Vec<LoosePart> = found.filter(is_new).collect();
    unseen.into_iter().chain(found).collect()
}
