//! The design whose assemblies list the parts of their moved groups one by one.
//!
//! A `move` says where a thing stands, not what it is: `assembly(wall, move(union(base, lid), …))` is the
//! machine `assembly(wall, base, lid)` that stands somewhere else. [`listed`] makes that design. The parts keep
//! their shapes; where each one stands is told beside them ([`Design::stands`]), and the solver starts there. A
//! `union` of the parts is in the place of the moved shape and has all that the design keeps by the id of that.
//!
//! What a group is that is not taken apart is in [`Why`], and what is not looked into there in
//! [`Design::unseen`].

use std::collections::{BTreeMap, BTreeSet};

use super::{as_built, is_group, Group, Joint, Machine, Part};
use crate::assembly::{
    connector_is_located, leaf_members, member_display_names, path_transform, AssemblyGraph,
    OnPart, SolveResult, Stand, Transform,
};
use crate::diag::{Diagnostic, Label};
use crate::eval::EmittedDeliverable;
use crate::ir::{
    Connector, ConnectorKind, Design, FaceRef, Interface, Manufacturing, Metric, Obligation,
    ObservedManufacturing, PartSpec, ShapeId, ShapeKind, Signature,
};
use crate::seating::{apart, is_union};
use crate::span::Span;

/// A design with its deliverables.
#[derive(Clone, Debug)]
pub struct Listed {
    pub design: Design,
    pub emits: Vec<EmittedDeliverable>,
    /// The names of the members of the source that were taken apart, and where they are made. (Without any
    /// the design only tells more of what is not looked into.)
    pub apart: Vec<(String, Span)>,
    /// The parts of these groups, in all deliverables.
    pub(crate) parts: BTreeSet<ShapeId>,
    /// The groups of the source, and the assemblies with them, that no deliverable has any more: others stand for them.
    pub(crate) replaced: BTreeSet<ShapeId>,
    /// `E0707`: two deliverables make a part of these in different ways. How the parts are made is not told then.
    pub(crate) clash: Option<Diagnostic>,
}

impl Listed {
    /// `W0418`, for a command that reads the source.
    pub fn not_looked_into(&self) -> Option<Diagnostic> {
        let (first, more) = self.apart.split_first()?;
        let these = match more.len() {
            0 => format!("the group `{}` is one part here", first.0),
            n => format!(
                "the group `{}` and {n} more are one part each here",
                first.0
            ),
        };
        let message = format!(
            "{these}: its parts, and what joins them, are not looked into. `datum assembly` takes them one by \
             one; list them in `assembly(…)` by themselves to have them so here, too"
        );
        Some(Diagnostic::warning(message, first.1).with_code("W0418"))
    }
}

/// The source of a listed design.
#[derive(Clone, Debug, PartialEq)]
pub struct Written {
    pub(crate) design: Design,
    /// By what stands for it in the listed design, the shape of the source.
    pub(crate) from: BTreeMap<ShapeId, ShapeId>,
}

impl Written {
    /// By requirement of `design`, a listed one with these deliverables, whether it is measured on the source: all but
    /// those about the parts of moved groups, and nothing in or beside such parts. What is inside of a part is told
    /// by the moves between it and the deliverable, which only the source has.
    pub(crate) fn measures(&self, design: &Design, roots: &[ShapeId]) -> Vec<bool> {
        let leaves = |shape| {
            let leaves = leaf_members(design, shape).into_iter();
            leaves.map(|leaf| as_built(design, leaf))
        };
        let members: BTreeSet<ShapeId> = roots.iter().flat_map(|&root| leaves(root)).collect();
        let moved = design.stands.keys().filter(|(r, _)| roots.contains(r));
        let moved: BTreeSet<ShapeId> = moved.map(|(_, part)| *part).collect();
        let made_from = moved.iter().flat_map(|part| &design.shapes[part.0].inputs);
        let made_from: Vec<ShapeId> = made_from.copied().collect();
        let is_inside = crate::seating::construction_of(design, &made_from);
        let on_source = |o: &Obligation| {
            let geometry = o.measurements().filter(|p| {
                let apart = [
                    Metric::Clearance,
                    Metric::Interference,
                    Metric::InterferenceWithin,
                ];
                apart.contains(&p.metric) || p.metric.is_physical()
            });
            let mut geometry = geometry.peekable();
            geometry.peek().is_some()
                && geometry.all(|p| {
                    let of: Vec<ShapeId> = [p.a, p.b].into_iter().flat_map(leaves).collect();
                    let is_part = |leaf: &ShapeId| members.contains(leaf) && !is_inside[leaf.0];
                    !of.iter().all(is_part) || of.iter().all(|leaf| !moved.contains(leaf))
                })
        };
        design.obligations.iter().map(on_source).collect()
    }

    /// The source with these `obligations` of the listed design.
    pub(crate) fn with(&self, obligations: Vec<Obligation>) -> Design {
        let mut design = self.design.clone();
        design.obligations = obligations;
        for predicate in design
            .obligations
            .iter_mut()
            .flat_map(|o| o.measurements_mut())
        {
            predicate.a = self.shape(predicate.a);
            predicate.b = self.shape(predicate.b);
        }
        design
    }

    pub(crate) fn shape(&self, listed: ShapeId) -> ShapeId {
        self.from.get(&listed).copied().unwrap_or(listed)
    }
}

/// Why a group stays one member.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Why {
    Copied,
    Mirrored,
    Turned,
    NoLocator,
    Unclear,
    Deep,
    Named,
    Differs,
}

impl Why {
    /// The reason, and what to do.
    fn words(self) -> [&'static str; 2] {
        match self {
            Why::Copied => [
                "its parts are in the machine more than once",
                "build each copy by a call of the function that makes the group",
            ],
            Why::Mirrored => ["it is mirrored", "list its parts in `assembly(…)`"],
            Why::Turned => [
                "it is turned, and one of its connectors has no locator",
                "list its parts in `assembly(…)`, or give both sides of that one a locator",
            ],
            Why::NoLocator => [
                "a connector without a locator joins it to another part",
                "list its parts in `assembly(…)`, or give both sides of that one a locator",
            ],
            Why::Unclear => [
                "a connector is on the group as a whole, and which of its parts is meant cannot be told",
                "provide its interface on that part",
            ],
            Why::Deep => [
                "more than 64 groups are inside one another there",
                "put the parts into fewer of them",
            ],
            Why::Named => [
                "the design takes it for one part somewhere else",
                "list its parts in `assembly(…)`",
            ],
            Why::Differs => [
                "its connectors do not put its parts where they are drawn, or mean other parts than those of the \
                 group",
                "list its parts in `assembly(…)`",
            ],
        }
    }
}

/// No assembly with more groups than this inside one another is taken apart.
const MAX_DEEP: usize = 64;
/// How often the design is made anew because a group does not stand in it as in the source, before all stay whole.
const MAX_TRIES: usize = 4;

/// The groups of one deliverable that stay whole, by the shape that moves them.
type Whole = BTreeMap<ShapeId, Why>;

/// The design whose deliverables list the parts of the moved groups in them; `None` where it would be `design`.
pub(crate) fn listed(design: &Design, emits: &[EmittedDeliverable]) -> Option<Listed> {
    let mut seen = BTreeSet::new();
    let roots = emits.iter().filter_map(|e| e.shape);
    let has_one = |root: &ShapeId| {
        let mut members = leaf_members(design, *root).into_iter();
        members.any(|m| is_group(design, m))
    };
    let roots = roots.filter(|root| seen.insert(*root) && has_one(root));
    let assemblies: Vec<Assembly> = roots
        .filter_map(|root| Assembly::new(design, root))
        .collect();
    if assemblies.is_empty() {
        return None;
    }
    let mut whole = vec![Whole::new(); assemblies.len()];
    // A group stays whole in all deliverables, or in none.
    let mut is_alike = false;
    let mut tries = 0;
    loop {
        if is_alike {
            let all: Whole = whole.iter().flatten().map(|(&g, &why)| (g, why)).collect();
            whole.fill(all);
        }
        let before: usize = whole.iter().map(Whole::len).sum();
        for (assembly, whole) in assemblies.iter().zip(&mut whole) {
            assembly.keep_whole(design, whole);
        }
        if whole.iter().map(Whole::len).sum::<usize>() > before {
            continue;
        }
        let mut made = Maker::new(design, &assemblies);
        for (assembly, whole) in assemblies.iter().zip(&whole) {
            made.list(assembly, whole);
        }
        if !is_alike && made.is_named_in_two_forms() {
            is_alike = true;
            continue;
        }
        let (mut listed, assigned, differs) = made.finish(emits, &whole);
        if differs.iter().all(BTreeSet::is_empty) {
            listed.make_the_parts(design, emits, &assigned);
            let tells = !listed.apart.is_empty() || !listed.design.unseen.is_empty();
            return tells.then_some(listed);
        }
        tries += 1;
        for ((assembly, whole), differs) in assemblies.iter().zip(&mut whole).zip(differs) {
            whole.extend(differs.into_iter().map(|group| (group, Why::Differs)));
            let outer = (assembly.machine.groups.iter()).filter(|g| g.whole.group.is_none());
            for group in outer.filter(|_| tries == MAX_TRIES) {
                whole.entry(group.whole.shape).or_insert(Why::Differs);
            }
        }
    }
}

/// Something that moves or springs between two parts of one moved group of the deliverable `root`, for a command
/// that makes one body of the group: the name of the group, what it is, and where that is written.
pub(crate) fn moving_inside(
    design: &Design,
    root: ShapeId,
) -> Option<(String, &'static str, Span)> {
    let assembly = Assembly::new(design, root)?;
    let name = |member: usize| member_display_names(design, &assembly.graph)[member].clone();
    if let Some(group) = assembly.machine.groups.first().filter(|_| assembly.is_deep) {
        let span = design.shapes[group.whole.shape.0].span;
        return Some((name(group.whole.member), "what moves", span));
    }
    let bodies = &assembly.machine.bodies;
    let member = |side: &Vec<usize>| {
        let mut members = side.iter().map(|&b| bodies[b].member);
        let first = members.next()?;
        members.all(|m| m == first).then_some(first)
    };
    for joint in &assembly.joints {
        let connector = &design.connectors[joint.connector];
        let [a, b] = [0, 1].map(|side| member(&joint.sides[side]));
        let moves = !is_rigid(connector) && connector.kind != ConnectorKind::GearMesh;
        if let (Some(member), true, true) = (a, a == b, moves) {
            return Some((name(member), connector.kind.name(), connector.span));
        }
    }
    for site in &design.spring_sites {
        let crate::spring::SpringEnd::Located(a) = site.a;
        let on = |i: usize| design.interfaces.get(i).map(|i| i.face.shape);
        let (Some(a), Some(b)) = (on(a.interface), on(site.b.interface)) else {
            continue;
        };
        let sides = [a, b];
        let [a, b] = crate::seating::owners(design, &assembly.graph, &sides)[..] else {
            continue;
        };
        let part = a.member().filter(|_| a == b);
        if let Some(part) = part.filter(|&m| is_group(design, assembly.graph.parts[m].shape)) {
            return Some((name(part), "spring", site.span));
        }
    }
    None
}

/// One deliverable with moved groups, as the source has it.
struct Assembly {
    root: ShapeId,
    graph: AssemblyGraph,
    solved: SolveResult,
    machine: Machine,
    /// Those of [`Machine::joints`], a side on a group as a whole on the part that is meant where that is known.
    joints: Vec<Joint>,
    /// The interfaces on a moved group as a whole, each with the group and the bodies that may be meant.
    on_groups: BTreeMap<usize, (usize, Vec<usize>)>,
    /// Beyond [`MAX_DEEP`]: nothing of the above is asked for.
    is_deep: bool,
}

/// The coordinates `from` in the coordinates `to`, both told in the same third ones.
fn from_to(from: &Transform, to: &Transform) -> Transform {
    to.inverse().compose(from)
}

fn is_mirrored(t: &Transform) -> bool {
    let [a, b, c] = t.rot;
    let cross = [
        b[1] * c[2] - b[2] * c[1],
        b[2] * c[0] - b[0] * c[2],
        b[0] * c[1] - b[1] * c[0],
    ];
    (0..3).map(|i| a[i] * cross[i]).sum::<f64>() < 0.0
}

/// Whether the two sides stay where they are to each other.
fn is_rigid(connector: &Connector) -> bool {
    let kind = connector.kind;
    connector.intended_free.is_empty() && kind.mech_joint().is_none() && kind.ride().is_none()
}

impl Assembly {
    /// `None`: nothing of it is listed, and there is nothing to say of that.
    fn new(design: &Design, root: ShapeId) -> Option<Self> {
        let graph = crate::assembly::build_graph_for(design, root);
        let machine = Machine::new(design, &graph);
        if machine.too_many || machine.bodies.is_empty() {
            return None;
        }
        // (A group comes before those in it.)
        let mut deep: Vec<usize> = Vec::new();
        for group in &machine.groups {
            deep.push(group.whole.group.map_or(1, |round| deep[round] + 1));
        }
        let is_deep = deep.iter().any(|&deep| deep > MAX_DEEP);
        if is_deep && design.connectors.is_empty() {
            return None;
        }
        let joints = match is_deep {
            true => Vec::new(),
            false => machine.joints(design, &[root], &graph),
        };
        // (A group that is emitted by itself is one print, but not one whose parts are screwed to each other.)
        let joins = |j: &Joint| j.sides[0].iter().any(|b| !j.sides[1].contains(b));
        let is_print = graph.parts.iter().any(|p| p.shape == root);
        if is_print && !is_deep && !joints.iter().any(joins) {
            return None;
        }
        let mut assembly = Assembly {
            root,
            solved: crate::assembly::solve(design, &graph),
            graph,
            joints,
            on_groups: BTreeMap::new(),
            machine,
            is_deep,
        };
        if !is_deep {
            let mut whole = Whole::new();
            assembly.keep_whole_by_shape(design, &mut whole);
            assembly.tell_the_part(design, &assembly.listed(&whole));
        }
        Some(assembly)
    }

    /// Find the part that is meant by each interface on one of these groups as a whole.
    fn tell_the_part(&mut self, design: &Design, listed: &[bool]) {
        let machine = &self.machine;
        let mut stiff = Sets::new(machine.bodies.len());
        for joint in &self.joints {
            if let ([a], [b]) = (&joint.sides[0][..], &joint.sides[1][..]) {
                if is_rigid(&design.connectors[joint.connector]) {
                    stiff.join(*a, *b);
                }
            }
        }
        // By shape that moves a group or is a `union` in it: the group, and the way to the member's coordinates.
        let mut groups: BTreeMap<ShapeId, (usize, Transform)> = BTreeMap::new();
        for (g, group) in machine
            .groups
            .iter()
            .enumerate()
            .filter(|(g, _)| listed[*g])
        {
            for (shape, way) in &machine.layouts[group.layout].shapes {
                groups.insert(*shape, (g, group.whole.at.compose(way)));
            }
        }
        let mut on_groups = BTreeMap::new();
        let mut points = Vec::new();
        let used = used_interfaces(design);
        let interfaces = design.interfaces.iter().enumerate();
        for (i, interface) in interfaces.filter(|(i, _)| used.contains(i)) {
            let shape = interface.face.shape;
            if let (Some((g, at)), Some(frame)) = (groups.get(&shape), interface.frame) {
                let bodies = machine.bodies_of_shape(design, *g, shape);
                let point = at.apply(frame.origin);
                points.extend(bodies.iter().filter(|_| bodies.len() > 1).map(|&b| {
                    let body = &machine.bodies[b];
                    (body.shape, body.at.inverse().apply(point))
                }));
                on_groups.insert(i, (*g, bodies));
            }
        }
        let away = crate::bodies::measured_away(design, &points);
        let mut away = &away[..];
        for (_, bodies) in on_groups
            .values_mut()
            .filter(|(_, bodies)| bodies.len() > 1)
        {
            let (own, others) = away.split_at(bodies.len());
            away = others;
            let near = crate::bodies::all_nearest(own);
            let near: Vec<usize> = near.into_iter().map(|n| bodies[n]).collect();
            let first = near.first().copied();
            // (On several that are one to each other it holds all of them. An `attach` to a group that is all
            // bought does so, too.)
            let is_one = |first: &usize| near.iter().all(|&b| stiff.are_one(*first, b));
            if let Some(first) = first.filter(is_one) {
                *bodies = vec![first];
            } else if bodies.iter().all(|&b| machine.bodies[b].bought) {
                *bodies = vec![first.unwrap_or(bodies[0])];
            }
        }
        for joint in &mut self.joints {
            let connector = &design.connectors[joint.connector];
            let sides = joint.sides.iter_mut().zip([connector.a, connector.b]);
            for (side, interface) in sides.filter(|(side, _)| side.len() > 1) {
                if let Some((_, bodies)) = on_groups.get(&interface) {
                    side.clone_from(bodies);
                }
            }
        }
        self.on_groups = on_groups;
    }

    /// By group whether it and all round it are taken apart.
    fn listed(&self, whole: &Whole) -> Vec<bool> {
        let mut listed: Vec<bool> = Vec::new();
        for Group { whole: group, .. } in &self.machine.groups {
            // (A group comes before those in it.)
            let round = group.group.is_none_or(|round| listed[round]);
            listed.push(round && !whole.contains_key(&group.shape));
        }
        listed
    }

    /// The groups round `body`, the innermost first, by their numbers.
    fn round(&self, body: usize) -> impl Iterator<Item = usize> + '_ {
        let first = self.machine.bodies[body].group;
        std::iter::successors(first, |&g| self.machine.groups[g].whole.group)
    }

    /// Put the groups that this deliverable cannot list into `whole`.
    fn keep_whole(&self, design: &Design, whole: &mut Whole) {
        let machine = &self.machine;
        if self.is_deep {
            let outer =
                (0..machine.groups.len()).filter(|&g| machine.groups[g].whole.group.is_none());
            return self.keep(whole, outer, Why::Deep);
        }
        self.keep_whole_by_shape(design, whole);
        for joint in &self.joints {
            let connector = &design.connectors[joint.connector];
            let [a, b] = [0, 1].map(|side| -> BTreeSet<usize> {
                let bodies = joint.sides[side].iter();
                bodies.flat_map(|&body| self.round(body)).collect()
            });
            let round_one = a.symmetric_difference(&b).copied();
            if !connector_is_located(design, connector) {
                self.keep(whole, round_one, Why::NoLocator);
                let turned = |g: &usize| {
                    let group = &machine.groups[*g];
                    let member = self.solved.placement(group.whole.member);
                    let own = machine.layouts[group.layout].moved;
                    let at = member.unwrap_or(Transform::IDENTITY);
                    let at = at.compose(&group.whole.at).compose(&own);
                    !at.rotation_is_identity()
                };
                let round_both = a.intersection(&b).last().copied();
                self.keep(whole, round_both.filter(turned).into_iter(), Why::Turned);
            } else {
                // (All of a group that is whole already is one part.)
                let listed = self.listed(whole);
                let part = |&body: &usize| {
                    let whole = self.round(body).filter(|&g| !listed[g]).last();
                    whole.map_or((false, body), |group| (true, group))
                };
                let parts = |side: usize| -> BTreeSet<(bool, usize)> {
                    joint.sides[side].iter().map(part).collect()
                };
                if parts(0).len() > 1 || parts(1).len() > 1 && !joint.is_attach(design) {
                    self.keep(whole, round_one, Why::Unclear);
                }
            }
        }
        let open = self.on_groups.values().filter(|(_, on)| on.len() != 1);
        self.keep(whole, open.map(|(group, _)| *group), Why::Unclear);
    }

    /// [`Self::keep_whole`], as far as the shapes say it.
    fn keep_whole_by_shape(&self, design: &Design, whole: &mut Whole) {
        let machine = &self.machine;
        let mut times: BTreeMap<ShapeId, usize> = BTreeMap::new();
        let leaves = |shape| leaf_members(design, shape).into_iter();
        for body in &machine.bodies {
            for leaf in leaves(body.shape) {
                *times.entry(as_built(design, leaf)).or_default() += 1;
            }
        }
        for group in &machine.groups {
            *times.entry(group.whole.shape).or_default() += 1;
        }
        let is_twice = |shape: ShapeId| {
            let mut all = leaves(shape).map(|leaf| as_built(design, leaf));
            times.get(&shape).is_some_and(|n| *n > 1)
                || all.any(|leaf| times.get(&leaf).is_some_and(|n| *n > 1))
        };
        let mut parts: Vec<Vec<ShapeId>> = vec![Vec::new(); machine.groups.len()];
        let all = machine.groups.iter().map(|g| &g.whole);
        for one in machine.bodies.iter().chain(all) {
            if let Some(group) = one.group {
                parts[group].push(one.shape);
            }
        }
        let named: BTreeSet<ShapeId> = named_as_parts(design).collect();
        let mut listed: Vec<bool> = Vec::new();
        for (group, parts) in machine.groups.iter().zip(&parts) {
            let round = group.whole.group.is_none_or(|round| listed[round]);
            listed.push(round && !whole.contains_key(&group.whole.shape));
            let Some(is_listed @ true) = listed.last_mut() else {
                continue;
            };
            let layout = &machine.layouts[group.layout];
            let is_named = || layout.shapes.iter().any(|(s, _)| named.contains(s));
            let why = if !is_union(design, layout.of) || parts.iter().copied().any(is_twice) {
                Why::Copied
            } else if is_mirrored(&layout.moved) {
                Why::Mirrored
            } else if is_named() || group.bodies.len() < 2 {
                // (What is one part stays the member that it is.)
                Why::Named
            } else {
                continue;
            };
            whole.insert(group.whole.shape, why);
            *is_listed = false;
        }
    }

    /// (An outer group comes before those in it, and is enough.)
    fn keep(&self, whole: &mut Whole, groups: impl Iterator<Item = usize>, why: Why) {
        let mut groups = groups.peekable();
        if groups.peek().is_none() {
            return;
        }
        let mut listed = self.listed(whole);
        for group in groups {
            let one = &self.machine.groups[group].whole;
            let round = one.group.is_none_or(|round| listed[round]);
            if std::mem::replace(&mut listed[group], false) && round {
                whole.insert(one.shape, why);
            }
        }
    }

    /// What is not looked into, by the group that is one member of the listed assembly, in words.
    fn unseen(&self, design: &Design, whole: &Whole) -> Vec<(ShapeId, String)> {
        let mut found = Vec::new();
        let listed = self.listed(whole);
        for (g, group) in self.machine.groups.iter().enumerate() {
            let Some(why) = whole.get(&group.whole.shape) else {
                continue;
            };
            if group.whole.group.is_some_and(|round| !listed[round]) {
                continue;
            }
            let bodies = &self.machine.groups[g].bodies;
            let is_in = |side: &Vec<usize>| side.iter().all(|b| bodies.contains(b));
            let mut kinds: Vec<&str> = Vec::new();
            for joint in &self.joints {
                let kind = design.connectors[joint.connector].kind;
                let glued = matches!(
                    kind,
                    ConnectorKind::Glued | ConnectorKind::FaceMate | ConnectorKind::Attach
                );
                if !glued && joint.sides.iter().all(is_in) && !kinds.contains(&kind.name()) {
                    kinds.push(kind.name());
                }
            }
            if kinds.is_empty() && *why != Why::Deep {
                continue;
            }
            let [why, what] = why.words();
            let kinds = match kinds.is_empty() {
                true => String::new(),
                false => format!(" ({})", kinds.join(", ")),
            };
            let words = format!(
                "what its parts are joined by{kinds} is not looked into, nor whether they fit and can be put \
                 together: {why}. To have it checked, {what}"
            );
            found.push((group.whole.shape, words));
        }
        found
    }
}

/// The interfaces that something asks for the part they are on.
fn used_interfaces(design: &Design) -> BTreeSet<usize> {
    let connectors = design.connectors.iter().flat_map(|c| [c.a, c.b]);
    let springs = design.spring_sites.iter().flat_map(|site| site.frames());
    let springs = springs.map(|(_, frame)| frame.interface);
    let stops = design.spring_stops.iter();
    let stops = stops.flat_map(|stop| [stop.support.interface, stop.hit.interface]);
    let loads = design.applied_loads.iter().map(|load| load.site.interface);
    let positions = design.positions.iter().flat_map(|position| {
        let drives = position.at.iter().flat_map(|at| at.sides);
        position
            .places
            .into_iter()
            .chain(position.point)
            .chain(drives)
    });
    let metrics = design
        .obligations
        .iter()
        .filter_map(|o| o.predicate.as_ref());
    let drives = metrics.flat_map(|p| match p.metric {
        Metric::DriveForce(a, b) | Metric::DriveTorque(a, b) => vec![a, b],
        _ => Vec::new(),
    });
    let rides = design.rides.iter().map(|ride| ride.track_interface);
    let used = connectors.chain(springs).chain(stops).chain(loads);
    used.chain(positions).chain(drives).chain(rides).collect()
}

/// The shapes that the design takes for one part each, by itself and not by an interface on it.
fn named_as_parts(design: &Design) -> impl Iterator<Item = ShapeId> + '_ {
    design.rides.iter().flat_map(|ride| {
        let idler = ride.tensioner.as_ref().and_then(|t| t.idler);
        let wheels = ride.wheels.iter().map(|w| w.part);
        let links = ride.links.iter().copied();
        links.chain(wheels).chain(idler).chain([ride.track])
    })
}

/// What the source calls the members of its assemblies, and else those of its unions, by the last one that names it.
fn called(design: &Design) -> BTreeMap<ShapeId, String> {
    let mut called = BTreeMap::new();
    for &union in design.union_names.keys() {
        let names = design.union_member_names(union).unwrap_or_default();
        // (Of a part that a union has twice the first name.)
        let parts = design.shapes[union.0].inputs.iter().zip(names).rev();
        called.extend(parts.filter_map(|(&part, name)| Some((part, name?))));
    }
    called.extend(design.member_names.iter().cloned());
    called
}

/// Sets of bodies that are joined to each other.
struct Sets(Vec<usize>);

impl Sets {
    fn new(n: usize) -> Self {
        Sets((0..n).collect())
    }

    fn of(&self, mut one: usize) -> usize {
        while self.0[one] != one {
            one = self.0[one];
        }
        one
    }

    fn join(&mut self, a: usize, b: usize) {
        let [a, b] = [a, b].map(|x| self.of(x));
        self.0[a.max(b)] = a.min(b);
    }

    fn are_one(&self, a: usize, b: usize) -> bool {
        self.of(a) == self.of(b)
    }
}

/// A member of a listed assembly that the source has in a group.
struct Member {
    shape: ShapeId,
    stand: Stand,
    /// The bodies of the source that it is, or that are in it.
    bodies: std::ops::Range<usize>,
}

/// Makes the listed design.
struct Maker<'d> {
    source: &'d Design,
    assemblies: &'d [Assembly],
    design: Design,
    /// By assembly what stands for a shape of the source.
    made: Vec<BTreeMap<ShapeId, ShapeId>>,
    /// The same by the shape and what stands for its parts, for all assemblies.
    known: BTreeMap<(ShapeId, Vec<ShapeId>), ShapeId>,
    /// The same for the shapes that only move a group on the way to the outermost of them.
    on_the_way: BTreeMap<ShapeId, ShapeId>,
    /// By assembly.
    members: Vec<Vec<Member>>,
    /// How many groups the assemblies so far have.
    groups: usize,
    /// [`Listed::apart`].
    apart: Vec<(String, Span)>,
    /// What the source calls the members of its assemblies and unions ([`crate::assembly::source_name`]).
    called: BTreeMap<ShapeId, String>,
    assigned: Vec<Assigned>,
    /// The shapes for which a new one stands somewhere.
    replaced: BTreeSet<ShapeId>,
    /// An interface is on a part in one deliverable, and in another one on a group with that part.
    is_in_two_forms: bool,
}

/// How a group of the source is made ([`Design::settings_of`]) holds in the listed design for the `union` that stands
/// for it.
struct Assigned {
    to: ShapeId,
    from: ShapeId,
    /// From the coordinates of the parts to those of the group.
    turn: Transform,
}

impl Assigned {
    /// By what is assigned in this design, which has all shapes of the source.
    fn spec(&self, design: &Design) -> Option<PartSpec> {
        let settings = design.settings_of(self.from)?;
        Some(settings.turned(&self.turn.inverse()))
    }
}

impl Listed {
    /// Let every part be made as its deliverable says, and the groups round it there, by what held at the `emit`;
    /// and find those that two deliverables make in different ways.
    fn make_the_parts(
        &mut self,
        source: &Design,
        emits: &[EmittedDeliverable],
        assigned: &[Assigned],
    ) {
        let is_plain = source.manufacturing.parts.is_empty()
            && source.emitted_with.is_empty()
            && source.emitted_manufacturing.is_empty();
        if is_plain || self.apart.is_empty() {
            return;
        }
        let of_source = source.manufacturing_resolver();
        let mut first: BTreeMap<ShapeId, (ObservedManufacturing, Span)> = BTreeMap::new();
        for (written, emit) in emits.iter().zip(&self.emits) {
            let (Some(from), Some(root)) = (written.shape, emit.shape) else {
                continue;
            };
            let graph = crate::assembly::build_graph_for(&self.design, root);
            let nuts = crate::fitted::pieces(&self.design, &graph);
            let nuts = nuts.filter_map(|(.., piece)| piece.made());
            let made: Vec<ShapeId> = graph.parts.iter().map(|p| p.shape).chain(nuts).collect();
            let made: Vec<(ShapeId, ObservedManufacturing)> = if graph.stands.is_empty() {
                let made = made.into_iter();
                made.map(|part| (part, of_source.observation(part)))
                    .collect()
            } else {
                let then = source.emitted_with.get(&from).map(|then| {
                    let mut then = Manufacturing::clone(then);
                    then.assemblies = std::mem::take(&mut self.design.manufacturing.assemblies);
                    let end = std::mem::replace(&mut self.design.manufacturing, then);
                    let to = assigned.iter();
                    let to = to.filter_map(|a| Some((a.to, a.spec(&self.design)?)));
                    let to: Vec<(ShapeId, PartSpec)> = to.collect();
                    self.design.manufacturing.parts.extend(to);
                    end
                });
                let made = {
                    let here = self.design.emitted_assembly_resolver(root);
                    let made = made.into_iter();
                    made.map(|part| (part, here.in_force(part))).collect()
                };
                if let Some(end) = then {
                    let then = std::mem::replace(&mut self.design.manufacturing, end);
                    self.design.manufacturing.assemblies = then.assemblies;
                }
                made
            };
            for (part, made) in made {
                let (before, at) = *first.entry(part).or_insert((made, written.span));
                if before.manufacturing != made.manufacturing {
                    let clash = Diagnostic::error(
                        "two emits make the same part with different manufacturing settings; build a separate \
                         part for each",
                        written.span,
                    );
                    let clash = clash.with_label(Label::new(at, "first emitted here"));
                    self.clash = Some(clash.with_code("E0707"));
                    return;
                }
            }
        }
        let resolver = self.design.manufacturing_resolver();
        let made = first.into_iter().map(|(part, (made, _))| (part, made));
        let others: Vec<(ShapeId, ObservedManufacturing)> = made
            .filter(|(part, made)| resolver.observation(*part) != *made)
            .collect();
        self.design.emitted_manufacturing.extend(others);
    }
}

impl<'d> Maker<'d> {
    fn new(source: &'d Design, assemblies: &'d [Assembly]) -> Self {
        Maker {
            source,
            assemblies,
            design: source.clone(),
            made: Vec::new(),
            known: BTreeMap::new(),
            on_the_way: BTreeMap::new(),
            members: Vec::new(),
            groups: 0,
            apart: Vec::new(),
            called: called(source),
            assigned: Vec::new(),
            replaced: BTreeSet::new(),
            is_in_two_forms: false,
        }
    }

    /// The members that the groups of `assembly` are taken apart into.
    fn members_of(&mut self, assembly: &Assembly, listed: &[bool]) -> Vec<Member> {
        let machine = &assembly.machine;
        let first = self.groups;
        self.groups += machine.groups.len();
        let mut members = Vec::new();
        let mut body = 0;
        while body < machine.bodies.len() {
            let round: Vec<usize> = assembly.round(body).collect();
            // The outermost group that stays whole, else the body.
            let one = round.iter().rposition(|&g| !listed[g]);
            let (one, bodies, round) = match one {
                Some(i) => {
                    let group = &machine.groups[round[i]];
                    (&group.whole, group.bodies.clone(), &round[i + 1..])
                }
                None => (&machine.bodies[body], body..body + 1, &round[..]),
            };
            body = bodies.end.max(body + 1);
            if round.is_empty() {
                continue;
            }
            for leaf in leaf_members(self.source, one.shape) {
                let shape = as_built(self.source, leaf);
                let inside = path_transform(self.source, leaf, shape);
                let at = one.at.compose(&inside.unwrap_or(Transform::IDENTITY));
                let stand = Stand {
                    at,
                    name: String::new(),
                    groups: round.iter().map(|&g| first + g).collect(),
                };
                members.push(Member {
                    shape,
                    stand,
                    bodies: bodies.clone(),
                });
            }
        }
        members
    }

    /// Put the listed form of `assembly` into the design. (In the order of [`Self::assemblies`].)
    fn list(&mut self, assembly: &Assembly, whole: &Whole) {
        let machine = &assembly.machine;
        let listed = assembly.listed(whole);
        let members = self.members_of(assembly, &listed);
        let made = match members.is_empty() {
            true => BTreeMap::from([(assembly.root, assembly.root)]),
            false => self.taken_apart(assembly, &listed),
        };
        let root = made[&assembly.root];
        self.made.push(made);
        let unseen = assembly.unseen(self.source, whole);
        if !unseen.is_empty() {
            self.design.unseen.insert(root, unseen);
        }
        let names = member_display_names(self.source, &assembly.graph);
        for (g, group) in machine.groups.iter().enumerate() {
            let whole = &group.whole;
            if whole.group.is_none() && listed[g] {
                let span = self.source.shapes[whole.shape.0].span;
                self.apart.push((names[whole.member].clone(), span));
            }
        }
        for member in &members {
            let stand = Stand {
                name: self.whole_name((assembly, whole), &names, member),
                ..member.stand.clone()
            };
            self.design.stands.insert((root, member.shape), stand);
        }
        for (&i, (group, on)) in &assembly.on_groups {
            let Some(&body) = on.first().filter(|_| listed[*group]) else {
                continue;
            };
            let Some(member) = members.iter().find(|m| m.bodies.contains(&body)) else {
                continue;
            };
            let interface = &self.source.interfaces[i];
            let shapes = &machine.layouts[machine.groups[*group].layout].shapes;
            let way = shapes.iter().find(|(s, _)| *s == interface.face.shape);
            if let (Some((_, way)), Some(frame)) = (way, &interface.frame) {
                let at = machine.groups[*group].whole.at.compose(way);
                let at = at.compose(&Transform::from_frame(frame));
                let there = &mut self.design.interfaces[i];
                let is_known = self.design.on_parts.contains_key(&i);
                self.is_in_two_forms |= is_known && there.face.shape != member.shape;
                there.face.shape = member.shape;
                there.frame = Some(from_to(&at, &member.stand.at).to_frame());
                let on = self.design.on_parts.entry(i).or_insert_with(|| OnPart {
                    roots: BTreeSet::new(),
                    else_on: Some((interface.face.shape, *frame)),
                });
                on.roots.insert(root);
            }
        }
        self.attach_bought(assembly, &members, root);
        self.members.push(members);
    }

    /// `group/part`, with every group that was taken apart round it.
    fn whole_name(
        &self,
        (assembly, whole): (&Assembly, &Whole),
        names: &[String],
        member: &Member,
    ) -> String {
        let machine = &assembly.machine;
        let mut round: Vec<&Group> = machine.groups_round(member.bodies.start).collect();
        round.reverse();
        let shape_of = |group: &&Group| group.whole.shape;
        let whole = round.iter().position(|g| whole.contains_key(&shape_of(g)));
        round.truncate(whole.unwrap_or(round.len()));
        let mut name = String::new();
        for (i, group) in round.iter().enumerate() {
            let is_emitted = group.whole.shape == assembly.root;
            let own = match i {
                0 if is_emitted => continue,
                0 => names[group.whole.member].clone(),
                _ => self.own_name(group.whole.shape, i),
            };
            name = format!("{name}{own}/");
        }
        let start = round.last().map_or(0, |g| g.bodies.start);
        let own = self.own_name(member.shape, member.bodies.start - start);
        format!("{name}{own}")
    }

    fn own_name(&self, shape: ShapeId, number: usize) -> String {
        let own = self.called.get(&shape).cloned();
        own.or_else(|| self.source.part_name(shape).map(str::to_string))
            .unwrap_or_else(|| format!("part-{number}"))
    }

    /// The bought parts of a group that nothing joins go with it: they are attached to the first made one, in this
    /// deliverable.
    fn attach_bought(&mut self, assembly: &Assembly, members: &[Member], root: ShapeId) {
        let is_made = |m: &Member| {
            let mut bodies = assembly.machine.bodies[m.bodies.clone()].iter();
            bodies.any(|b| !b.bought)
        };
        if members.iter().all(is_made) {
            return;
        }
        let mut joined: BTreeSet<ShapeId> = BTreeSet::new();
        for joint in &assembly.joints {
            for side in 0..2 {
                let on = |b: &usize| {
                    let of = members.iter().filter(|m| m.bodies.contains(b));
                    let of: Vec<ShapeId> = of.map(|m| m.shape).collect();
                    those_meant(self.source, joint.connector, side, of)
                };
                joined.extend(joint.sides[side].iter().flat_map(on));
            }
        }
        let is_joined = |m: &Member| joined.contains(&m.shape);
        // The first of each group.
        let [mut made, mut held] = [(); 2].map(|()| BTreeMap::<usize, usize>::new());
        for (i, member) in members.iter().enumerate() {
            for &group in &member.stand.groups {
                if is_made(member) {
                    made.entry(group).or_insert(i);
                } else if is_joined(member) {
                    held.entry(group).or_insert(i);
                }
            }
        }
        for member in members.iter().filter(|m| !is_made(m) && !is_joined(m)) {
            let groups = &member.stand.groups;
            let beside =
                |of: &BTreeMap<usize, usize>| groups.iter().find_map(|g| of.get(g).copied());
            let Some(to) = beside(&made).or_else(|| beside(&held)) else {
                continue;
            };
            let span = self.source.shapes[member.shape.0].span;
            let frames = [
                (
                    members[to].shape,
                    from_to(&member.stand.at, &members[to].stand.at),
                ),
                (member.shape, Transform::IDENTITY),
            ];
            let [a, b] = frames.map(|(shape, frame)| {
                self.design.interfaces.push(Interface {
                    face: FaceRef {
                        shape,
                        name: "its group".into(),
                    },
                    signature: Signature::Generic {
                        struct_name: "its group".into(),
                        fields: BTreeMap::new(),
                    },
                    span,
                    frame: Some(frame.to_frame()),
                    locator: None,
                });
                let interface = self.design.interfaces.len() - 1;
                let on = OnPart {
                    roots: BTreeSet::from([root]),
                    else_on: None,
                };
                self.design.on_parts.insert(interface, on);
                interface
            });
            let attach = Connector::new(ConnectorKind::Attach, a, b, span);
            self.design.add_connector(attach);
        }
    }

    /// Whether something that is there once names a group that one deliverable has whole, and another one in parts.
    fn is_named_in_two_forms(&self) -> bool {
        let mut one = BTreeMap::new();
        let mut in_two = BTreeSet::new();
        for (&shape, &made) in self.made.iter().flatten() {
            if *one.entry(shape).or_insert(made) != made {
                in_two.insert(shape);
            }
        }
        let mut is_named = self.is_in_two_forms;
        if !in_two.is_empty() {
            let named = |shape: &mut ShapeId| is_named |= in_two.contains(shape);
            rename(&mut self.source.clone(), named);
        }
        is_named
    }

    /// The `union` that stands for the emitted shape, with the parts of its listed groups in it, and what stands for
    /// each shape on the way to them.
    fn taken_apart(&mut self, assembly: &Assembly, listed: &[bool]) -> BTreeMap<ShapeId, ShapeId> {
        let mut made = BTreeMap::new();
        let machine = &assembly.machine;
        let mut chains: BTreeMap<ShapeId, usize> = BTreeMap::new();
        for (g, group) in machine.groups.iter().enumerate() {
            if listed[g] {
                chains.insert(group.whole.shape, g);
            }
        }
        // (A list, since groups may be in groups to any depth: the parts of a group first, and then it.)
        let mut open = vec![assembly.root];
        while let Some(&shape) = open.last() {
            if made.contains_key(&shape) {
                open.pop();
                continue;
            }
            let group = chains.get(&shape).map(|&g| &machine.groups[g]);
            let union = match group {
                Some(group) => machine.layouts[group.layout].of,
                None => shape,
            };
            if !is_union(self.source, union) {
                made.insert(shape, shape);
                continue;
            }
            // (What the source has in its seat is taken as it was built: the solver puts it there.)
            let inputs = self.source.shapes[union.0].inputs.iter();
            let inputs: Vec<ShapeId> = inputs.map(|&i| as_built(self.source, i)).collect();
            let before = open.len();
            let missing = inputs.iter().rev().filter(|i| !made.contains_key(i));
            open.extend(missing);
            if open.len() > before {
                continue;
            }
            let parts: Vec<ShapeId> = inputs.iter().map(|i| made[i]).collect();
            let known = (shape, parts.clone());
            if let Some(&stands_for) = self.known.get(&known) {
                made.insert(shape, stands_for);
                continue;
            }
            let stands_for = match group {
                None if parts == inputs => shape,
                None => self.stand_for(&[shape], parts, Transform::IDENTITY),
                Some(group) => {
                    let layout = &machine.layouts[group.layout];
                    let chain: Vec<ShapeId> = self.chain(shape, union);
                    let way = layout.shapes.iter().find(|(x, _)| *x == shape);
                    let turn =
                        way.map_or(Transform::IDENTITY, |(_, way)| from_to(&layout.moved, way));
                    let made = self.stand_for(&chain, parts, turn);
                    for &shape in chain.iter().filter(|&&s| s != union) {
                        self.on_the_way.entry(shape).or_insert(made);
                    }
                    made
                }
            };
            self.known.insert(known, stands_for);
            made.insert(shape, stands_for);
        }
        made
    }

    /// The shapes from `outer` down to the `union` that it moves.
    fn chain(&self, outer: ShapeId, union: ShapeId) -> Vec<ShapeId> {
        let mut chain = vec![outer];
        while let Some(&last) = chain.last().filter(|&&last| last != union) {
            match self.source.shapes[last.0].inputs.first() {
                Some(&next) => chain.push(next),
                None => break,
            }
        }
        chain
    }

    /// A new `union` of `parts` in the place of the shapes of a `chain`, each a move of the next one, with all that
    /// the design keeps by their ids. `turn`: from the coordinates of the parts to those of the first of the chain.
    fn stand_for(&mut self, chain: &[ShapeId], parts: Vec<ShapeId>, turn: Transform) -> ShapeId {
        let span = chain
            .first()
            .map_or(Span::new(0, 0), |s| self.source.shapes[s.0].span);
        let made = self.design.add_shape(ShapeKind::Union, span, parts);
        self.replaced.extend(chain);
        // (How a group is made holds for its parts where they have nothing of their own.)
        let assigned = chain.first().map(|&outer| Assigned {
            to: made,
            from: outer,
            turn,
        });
        if let Some((assigned, spec)) = assigned.and_then(|a| a.spec(self.source).map(|s| (a, s))) {
            self.design.manufacturing.parts.insert(made, spec);
            self.assigned.push(assigned);
        }
        for &shape in chain.iter().rev() {
            let source = self.source;
            let design = &mut self.design;
            if source.manufacturing.assemblies.contains(&shape) {
                design.manufacturing.assemblies.insert(made);
            }
            if let Some(args) = source.assembly_sources.get(&shape) {
                design.assembly_sources.insert(made, args.clone());
            }
            if let Some(sites) = source.assembly_springs.get(&shape) {
                design.assembly_springs.insert(made, sites.clone());
            }
            if let Some(order) = source.stated_orders.iter().find(|o| o.root == shape) {
                let mut copy = order.clone();
                copy.root = made;
                let shapes = copy
                    .members
                    .iter_mut()
                    .flat_map(|step| match &mut step.member {
                        crate::ir::StepMember::Part(id) => std::slice::from_mut(id),
                        crate::ir::StepMember::Chain(links) => links.as_mut_slice(),
                    });
                for (id, &input) in shapes.zip(&design.shapes[made.0].inputs) {
                    *id = input;
                }
                design.stated_orders.push(copy);
            }
            if let Some(names) = source.union_names.get(&shape) {
                design.union_names.insert(made, names.clone());
            }
            if let Some(name) = source.part_names.get(&shape) {
                design.part_names.insert(made, name.clone());
            }
            for names in [&mut design.member_names, &mut design.spread_names] {
                let own = names.iter().rfind(|(s, _)| *s == shape).cloned();
                names.extend(own.map(|(_, name)| (made, name)));
            }
            if let Some(&number) = source.emit_numbers.get(&shape) {
                design.emit_numbers.insert(made, number);
            }
            if source.references.contains(&shape) {
                design.references.push(made);
            }
            if source.named_shapes.contains(&shape) {
                design.named_shapes.insert(made);
            }
        }
        made
    }

    /// The design, and the groups that do not stand or are not joined in it as in the source.
    fn finish(
        mut self,
        emits: &[EmittedDeliverable],
        whole: &[Whole],
    ) -> (Listed, Vec<Assigned>, Vec<BTreeSet<ShapeId>>) {
        let mut emits = emits.to_vec();
        if !self.apart.is_empty() {
            let is_new = |(_, made): &(&ShapeId, &ShapeId)| made.0 >= self.source.shapes.len();
            let made = || self.made.iter().flatten();
            let all = self.on_the_way.iter().chain(made()).filter(is_new);
            let stands_for: BTreeMap<ShapeId, ShapeId> = all.map(|(&s, &made)| (s, made)).collect();
            // (A group that is emitted by itself is one print, also where an assembly has its parts.)
            let taken = self.assemblies.iter().zip(&self.made);
            let taken = taken.map(|(assembly, made)| (assembly.root, made[&assembly.root]));
            let taken: BTreeMap<ShapeId, ShapeId> = taken.collect();
            let listed = |root: ShapeId| taken.get(&root).copied().unwrap_or(root);
            for shape in emits.iter_mut().filter_map(|e| e.shape.as_mut()) {
                *shape = listed(*shape);
            }
            let inferred = crate::history::assembly_root(self.source);
            self.design.scope_root = inferred.map(listed);
            rename(&mut self.design, |shape| {
                *shape = stands_for.get(shape).copied().unwrap_or(*shape);
            });
            let made = made().filter(is_new);
            self.design.written = Some(std::sync::Arc::new(Written {
                design: self.source.clone(),
                from: made.map(|(&shape, &made)| (made, shape)).collect(),
            }));
            let roots: Vec<ShapeId> = emits.iter().filter_map(|e| e.shape).collect();
            self.design.bought_by_group = crate::part_plan::bought_by_group(&self.design, &roots);
            // (What another deliverable has by itself is made, and nothing holds it for free.)
            let made: Vec<usize> = (self.design.connectors.iter())
                .filter(|c| self.design.is_made_for_a_group(c))
                .filter(|c| {
                    let on = self.design.interfaces[c.b].face.shape;
                    !self.design.is_reference(on)
                })
                .flat_map(|c| [c.a, c.b])
                .collect();
            for interface in made {
                let on = self.design.on_parts.get_mut(&interface);
                on.into_iter().for_each(|on| on.roots.clear());
            }
        }
        let mut differs = Vec::new();
        let made = self.made.iter().zip(whole);
        for ((assembly, members), (made, whole)) in
            self.assemblies.iter().zip(&self.members).zip(made)
        {
            if members.is_empty() {
                differs.push(BTreeSet::new());
                continue;
            }
            let root = made[&assembly.root];
            let graph = crate::assembly::build_graph_for(&self.design, root);
            crate::stack_height::settle(&mut self.design, vec![graph.clone()]);
            differs.push(assembly.differs(self.source, whole, &self.design, &graph, members));
        }
        let parts = self.members.iter().flatten().map(|m| m.shape);
        let mut replaced: BTreeSet<ShapeId> = self.replaced;
        let mut open: Vec<ShapeId> = emits.iter().filter_map(|e| e.shape).collect();
        let mut seen = BTreeSet::new();
        while let Some(shape) = open.pop() {
            replaced.remove(&shape);
            if seen.insert(shape) && is_union(&self.design, shape) {
                open.extend(&self.design.shapes[shape.0].inputs);
            }
        }
        let listed = Listed {
            parts: parts.collect(),
            replaced,
            clash: None,
            design: self.design,
            emits,
            apart: self.apart,
        };
        (listed, self.assigned, differs)
    }
}

/// Of the `parts` that are one body, those that a side of a connector is on: the one with the shape of its interface, or
/// all of them.
fn those_meant(
    design: &Design,
    connector: usize,
    side: usize,
    mut parts: Vec<ShapeId>,
) -> Vec<ShapeId> {
    if parts.len() > 1 {
        let connector = &design.connectors[connector];
        let interface = [connector.a, connector.b][side];
        let on = design.interfaces[interface].face.shape;
        let has = |part: &ShapeId| crate::seating::construction_of(design, &[*part])[on.0];
        if parts.iter().any(has) {
            parts.retain(has);
        }
    }
    parts
}

/// Let `new` have what names a shape by its id.
fn rename(design: &mut Design, mut new: impl FnMut(&mut ShapeId)) {
    let predicates = design.obligations.iter_mut();
    for predicate in predicates.flat_map(|o| o.measurements_mut()) {
        new(&mut predicate.a);
        new(&mut predicate.b);
        predicate
            .reference
            .iter_mut()
            .for_each(|r| new(&mut r.part));
    }
    // (One that is not on an assembly takes all of its part for one body, and has its regions where that stands.)
    let cases = design.fem_cases.iter_mut();
    let cases = cases.filter(|case| case.assembly.is_some());
    cases.for_each(|case| new(&mut case.part));
    let gears = design.gear_drives.iter_mut().flat_map(|d| &mut d.gears);
    gears.for_each(|gear| new(&mut gear.operand));
    let mut places = std::mem::take(&mut design.places);
    for place in &mut places {
        new(&mut place.shape);
        let members = place.members.iter().flat_map(|&member| {
            let mut member = member;
            new(&mut member);
            let built = leaf_members(design, member).into_iter();
            built.map(|m| as_built(design, m)).collect::<Vec<_>>()
        });
        place.members = members.collect();
    }
    design.places = places;
}

impl Assembly {
    /// The groups with a part that stands otherwise to the others in the listed `design` than in the source,
    /// though nothing moves it there, or with a connector that joins other parts there.
    fn differs(
        &self,
        source: &Design,
        whole: &Whole,
        design: &Design,
        graph: &AssemblyGraph,
        members: &[Member],
    ) -> BTreeSet<ShapeId> {
        let machine = &self.machine;
        // By body the shapes of the members that it is.
        let mut shapes: Vec<Vec<ShapeId>> = Vec::new();
        for (b, body) in machine.bodies.iter().enumerate() {
            let in_group: Vec<ShapeId> = (members.iter())
                .filter(|m| m.bodies.contains(&b))
                .map(|m| m.shape)
                .collect();
            shapes.push(match in_group.is_empty() {
                true => {
                    let own = self.graph.parts[body.member].shape;
                    vec![own]
                }
                false => in_group,
            });
        }
        let mut wanted: BTreeSet<(usize, ShapeId, ShapeId)> = BTreeSet::new();
        let mut told: BTreeSet<usize> = (0..source.connectors.len()).collect();
        for joint in &self.joints {
            let is_attach = joint.is_attach(source);
            let sides = [0, 1].map(|side| -> BTreeSet<ShapeId> {
                let fixed = |b: &&usize| !(is_attach && side == 1) || machine.bodies[**b].bought;
                let bodies = joint.sides[side].iter().filter(fixed);
                let on = |&b: &usize| those_meant(source, joint.connector, side, shapes[b].clone());
                bodies.flat_map(on).collect()
            });
            let [on_a, on_b] = &sides;
            // (One on several members as a whole joins nothing, in the source as well.)
            if on_a.len() > 1 || on_b.len() > 1 && !is_attach {
                told.remove(&joint.connector);
                continue;
            }
            for (&a, &b) in on_a.iter().flat_map(|a| on_b.iter().map(move |b| (a, b))) {
                if a != b {
                    wanted.insert((joint.connector, a, b));
                }
            }
        }
        let own = |e: &&crate::assembly::AssemblyEdge| told.contains(&e.connector);
        let is: BTreeSet<(usize, ShapeId, ShapeId)> = (graph.edges.iter().filter(own))
            .map(|e| (e.connector, graph.parts[e.a].shape, graph.parts[e.b].shape))
            .collect();
        let mut wrong: BTreeSet<ShapeId> = BTreeSet::new();
        for (_, a, b) in wanted.difference(&is) {
            wrong.extend([*a, *b]);
        }
        // (A connector that a ride keeps from its seat, that of an idler, is no joint of the source's group. Its
        // parts are asked where they stand.)
        let groups = |shape: &ShapeId| {
            let of = members.iter().filter(move |m| m.shape == *shape);
            of.flat_map(|m| &m.stand.groups).collect::<BTreeSet<_>>()
        };
        for (_, a, b) in is.difference(&wanted) {
            if groups(a).is_disjoint(&groups(b)) {
                wrong.extend([*a, *b]);
            }
        }
        let solved = crate::assembly::solve(design, graph);
        let mut stiff = Sets::new(graph.parts.len());
        for edge in &graph.edges {
            if is_rigid(&design.connectors[edge.connector]) {
                stiff.join(edge.a, edge.b);
            }
        }
        // By group and set of parts that are one to each other: how the first one stands to where it was drawn.
        let mut first: BTreeMap<(usize, usize), Transform> = BTreeMap::new();
        for part in &graph.parts {
            let (Some(stand), Some(is)) =
                (graph.stands.get(&part.index), solved.placement(part.index))
            else {
                continue;
            };
            let Some(&group) = stand.groups.last() else {
                continue;
            };
            let moved = is.compose(&stand.at.inverse());
            let set = (group, stiff.of(part.index));
            let as_first = first.entry(set).or_insert(moved).compose(&stand.at);
            if apart(&as_first, &is, [0.0; 3]).is_some() {
                wrong.insert(part.shape);
            }
        }
        // The outermost listed groups of these parts. (Where it is about none in a group, it is about all.)
        let shape = |group: usize| machine.groups[group].whole.shape;
        let outermost = |b: usize| self.round(b).last().map(shape);
        let groups_of = |wrong: &BTreeSet<ShapeId>| -> BTreeSet<ShapeId> {
            let bodies = (0..machine.bodies.len()).filter(|&b| {
                let mut own = shapes[b].iter();
                own.any(|s| wrong.contains(s))
            });
            let groups = bodies.filter_map(outermost);
            groups.filter(|g| !whole.contains_key(g)).collect()
        };
        let found = groups_of(&wrong);
        match found.is_empty() && !wrong.is_empty() {
            true => groups_of(&shapes.iter().flatten().copied().collect()),
            false => found,
        }
    }
}

impl Machine {
    /// The bodies of `group` that `shape`, which moves it or is a `union` in it, holds.
    fn bodies_of_shape(&self, design: &Design, group: usize, shape: ShapeId) -> Vec<usize> {
        let layout = &self.layouts[self.groups[group].layout];
        let all = self.groups[group].bodies.clone();
        if !is_union(design, shape) || shape == layout.of {
            return all.collect();
        }
        let leaves = leaf_members(design, shape).into_iter();
        let leaves: BTreeSet<ShapeId> = leaves.map(|leaf| as_built(design, leaf)).collect();
        let parts = self.groups[group].parts.iter();
        let bodies = parts.flat_map(|&part| {
            let shape = match part {
                Part::Body(body) => self.bodies[body].shape,
                Part::Group(group) => self.groups[group].whole.shape,
            };
            let own = leaf_members(design, shape).into_iter();
            let is_in = own
                .map(|leaf| as_built(design, leaf))
                .any(|s| leaves.contains(&s));
            is_in.then(|| self.bodies_in(part)).into_iter().flatten()
        });
        let bodies: BTreeSet<usize> = bodies.collect();
        bodies.into_iter().collect()
    }
}
