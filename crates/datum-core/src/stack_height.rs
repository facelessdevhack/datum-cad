//! Where the parts stand that bolts and face mates without locators stack on each other along `+Z`.
//!
//! The parts that such mates join are one STACK. The one that the walk from the ground reaches first stays
//! as it is drawn. From there each part comes to stand on the parts it is mated with and on what lies on
//! those already, or under them where it is drawn below them, with flat faces that touch ([`stand`]).
//!
//! Where the construction says all heights of a stack ([`crate::history::shape_z_interval`]) they are
//! read from it. The rest is measured once, in the evaluation ([`settle`]), by the kernel that the program
//! names ([`measure_with`]), and kept in [`Design::stacks`]: every solve of the design reads it there.
//!
//! Heights are in mm along `+Z`, of a part against where it is drawn, in the frame of the stack's first part.

use std::collections::{BTreeMap, BTreeSet, VecDeque};
use std::sync::OnceLock;

use crate::assembly::{member_name, AssemblyEdge, AssemblyGraph};
use crate::diag::{Diagnostic, Severity};
use crate::geom::GeometryBackend;
use crate::ir::{Connector, ConnectorKind, Design, ShapeId};
use crate::span::Span;

mod kernel;

/// Why nothing is said of a part without a place.
pub(crate) const NO_PLACE: &str =
    "where one of the parts stands in the assembly cannot be told (`E0369`)";

/// Two heights (mm) that differ by no more are one.
const NEAR: f64 = 1e-6;

/// Where a part stands, or why that is not known; `Err(None)` where that is so only of a part it stands on.
type Place = Result<f64, Option<String>>;

/// One stack of a design, whatever the order in which its parts and mates are written. The shapes are those of
/// an evaluation without seats ([`Design::unseated_id`]).
#[derive(Clone, Debug, PartialEq, Eq, PartialOrd, Ord)]
struct StackId {
    first: ShapeId,
    parts: BTreeSet<ShapeId>,
    mates: BTreeSet<usize>,
}

/// The heights of the stacks that no construction says.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Stacks {
    measured: BTreeMap<StackId, BTreeMap<ShapeId, Place>>,
    /// The groups inside parts that have a part without a place, and why.
    open_groups: BTreeMap<ShapeId, Vec<Diagnostic>>,
}

impl Stacks {
    pub(crate) fn is_empty(&self) -> bool {
        self.measured.is_empty() && self.open_groups.is_empty()
    }
}

/// Measures the stacks of these graphs that the design does not know ([`measure`]).
pub type Kernel = fn(&mut Design, &[AssemblyGraph]);

static KERNEL: OnceLock<Kernel> = OnceLock::new();

/// Name the kernel for every design that this process evaluates from now on. A second one is ignored.
pub fn measure_with(kernel: Kernel) {
    let _ = KERNEL.set(kernel);
}

/// The members of a graph that mates without locators join.
struct Stack {
    first: usize,
    parts: BTreeSet<usize>,
    /// The two sides of each mate as it is written, and its connector.
    mates: Vec<(usize, usize, usize)>,
}

impl Stack {
    /// What `part` is mated with.
    fn mated(&self, part: usize) -> BTreeSet<usize> {
        let other = |&(a, b, _): &(usize, usize, usize)| match part {
            _ if a == part => Some(b),
            _ if b == part => Some(a),
            _ => None,
        };
        self.mates.iter().filter_map(other).collect()
    }

    fn id(&self, design: &Design, graph: &AssemblyGraph) -> StackId {
        let shape = |m: &usize| design.unseated_id(graph.parts[*m].shape);
        StackId {
            first: shape(&self.first),
            parts: self.parts.iter().map(shape).collect(),
            mates: self.mates.iter().map(|(_, _, c)| *c).collect(),
        }
    }
}

/// Whether the solver stacks the two sides of `conn`.
fn stacks_its_parts(design: &Design, conn: &Connector) -> bool {
    matches!(
        conn.kind,
        ConnectorKind::Bolted { .. }
            | ConnectorKind::BoltedWithWasher { .. }
            | ConnectorKind::FaceMate
    ) && !crate::assembly::connector_is_located(design, conn)
}

/// The stacks of `graph`, each with the part first that the walk from the ground reaches first.
fn stacks(design: &Design, graph: &AssemblyGraph) -> Vec<Stack> {
    let n = graph.parts.len();
    let is_mate = |e: &&AssemblyEdge| {
        let conn = design.connectors.get(e.connector);
        e.a < n && e.b < n && conn.is_some_and(|c| stacks_its_parts(design, c))
    };
    let mates = graph.edges.iter().filter(is_mate);
    let mates: Vec<_> = mates.map(|e| (e.a, e.b, e.connector)).collect();
    // (A solve asks this of every pose of a machine.)
    if mates.is_empty() {
        return Vec::new();
    }
    let mut next_to = vec![Vec::new(); n];
    for e in graph.edges.iter().filter(|e| e.a < n && e.b < n) {
        next_to[e.a].push(e.b);
        next_to[e.b].push(e.a);
    }
    let mut mated = vec![Vec::new(); n];
    for &(a, b, _) in &mates {
        mated[a].push(b);
        mated[b].push(a);
    }
    let mut seen = vec![false; n];
    let mut reach = |start: usize, next_to: &[Vec<usize>]| {
        let mut reached = Vec::new();
        let mut open = VecDeque::from([start]);
        while let Some(m) = open.pop_front() {
            if !std::mem::replace(&mut seen[m], true) {
                reached.push(m);
                open.extend(next_to[m].iter().filter(|o| !seen[**o]));
            }
        }
        reached
    };
    let walk: Vec<usize> = (0..n).flat_map(|m| reach(m, &next_to)).collect();
    seen.fill(false);
    let mut reach = |start: usize| {
        let mut parts = BTreeSet::new();
        let mut open = vec![start];
        while let Some(m) = open.pop() {
            if !std::mem::replace(&mut seen[m], true) {
                parts.insert(m);
                open.extend(&mated[m]);
            }
        }
        parts
    };
    let of = |first: usize| {
        let parts = reach(first);
        let own = mates.iter().filter(|(a, _, _)| parts.contains(a));
        let mates = own.copied().collect();
        (parts.len() > 1).then_some(Stack {
            first,
            parts,
            mates,
        })
    };
    walk.into_iter().filter_map(of).collect()
}

/// Where a part comes to stand on a pile, or under it.
struct Rest {
    z: f64,
    /// The parts of the pile that it touches.
    on: Vec<usize>,
}

/// A part of a pile and where it stands.
type Standing = (ShapeId, f64);

/// What tells how parts lie on each other.
trait Look {
    fn extent(&mut self, part: ShapeId) -> Result<Extent, String>;

    /// Where `part` comes to stand on the `pile`, or `under` it. It is mated with the first one of that; the
    /// `others` stand, too.
    fn rest(
        &mut self,
        pile: &[Standing],
        others: &[Standing],
        part: ShapeId,
        under: bool,
    ) -> Result<Rest, String>;
}

/// The heights that the construction says.
struct Said<'d>(&'d Design);

impl Look for Said<'_> {
    fn extent(&mut self, part: ShapeId) -> Result<Extent, String> {
        let said = crate::history::shape_z_interval(self.0, part);
        let said = said.map(|(foot, top)| [foot, top]);
        said.ok_or_else(|| "it was not measured".into())
    }

    fn rest(
        &mut self,
        pile: &[Standing],
        _: &[Standing],
        part: ShapeId,
        under: bool,
    ) -> Result<Rest, String> {
        let [foot, top] = self.extent(part)?;
        let mut faces = Vec::new();
        for &(other, z) in pile {
            let [least, most] = self.extent(other)?;
            faces.push(Some(z + if under { least - top } else { most - foot }));
        }
        resting(&faces, under).ok_or_else(|| "there is nothing to stand on".into())
    }
}

/// By part of a pile the height at which another one would touch it: the first that is met on the way.
fn resting(faces: &[Option<f64>], under: bool) -> Option<Rest> {
    let met = faces.iter().flatten().copied();
    let z = met.reduce(if under { f64::min } else { f64::max })?;
    let touches = |i: &usize| faces[*i].is_some_and(|at| (at - z).abs() <= NEAR);
    let on = (0..faces.len()).filter(touches).collect();
    Some(Rest { z, on })
}

/// Where the parts of a stack stand so far.
#[derive(Default)]
struct Standings {
    place: BTreeMap<usize, Place>,
    /// Which parts each one lies on.
    on: BTreeMap<usize, BTreeSet<usize>>,
}

impl Standings {
    /// `part` and what lies on it, or with `under` what it lies on, over any number of parts.
    fn pile(&self, part: usize, under: bool) -> Vec<usize> {
        let mut pile = vec![part];
        let mut at = 0;
        while let Some(&next) = pile.get(at) {
            let lies = |a: &usize, b: usize| self.on.get(a).is_some_and(|on| on.contains(&b));
            let is_more = |m: &&usize| match under {
                true => lies(&next, **m),
                false => lies(m, next),
            };
            let more = self.place.keys().filter(is_more);
            let more: Vec<usize> = more.filter(|m| !pile.contains(m)).copied().collect();
            pile.extend(more);
            at += 1;
        }
        pile
    }
}

/// The lowest and the highest `z` (mm) of a part as it is drawn.
type Extent = [f64; 2];

fn is_below(a: Extent, b: Extent) -> bool {
    a[1] <= b[0] + NEAR
}

/// Where each part of a stack stands. From the first one outwards: a part that is drawn below the one it is mated
/// with comes under it, any other on it. Of two that are equally far from the first one the one goes first that is
/// drawn wholly below the other (under the first part: above it), and where neither is, the one that a mate between
/// them names first. Parts between which nothing decides do not see each other.
fn stand(graph: &AssemblyGraph, stack: &Stack, look: &mut impl Look) -> BTreeMap<usize, Place> {
    let shape = |m: usize| graph.parts[m].shape;
    let mut stands = Standings::default();
    stands.place.insert(stack.first, Ok(0.0));
    loop {
        // The parts that are mated with one that stands: how each is drawn, and whether that is below all of these.
        let mut next: BTreeMap<usize, Result<(Extent, bool), String>> = BTreeMap::new();
        for &m in &stack.parts {
            if stands.place.contains_key(&m) {
                continue;
            }
            let mates = stack.mated(m).into_iter();
            let mates: Vec<usize> = mates.filter(|o| stands.place.contains_key(o)).collect();
            if !mates.is_empty() {
                let mut extent = |m: usize| look.extent(shape(m));
                let drawn = extent(m).and_then(|own| {
                    let below = mates.iter().map(|o| Ok(is_below(own, extent(*o)?)));
                    let below = below.collect::<Result<Vec<bool>, String>>()?;
                    Ok((own, below.into_iter().all(|is_below| is_below)))
                });
                next.insert(m, drawn);
            }
        }
        if next.is_empty() {
            break;
        }
        while !next.is_empty() {
            let names = |x, y| stack.mates.iter().any(|m| (m.0, m.1) == (x, y));
            let is_before = |a: usize, b: usize| {
                let (Ok((x, under)), Ok((y, too))) = (&next[&a], &next[&b]) else {
                    return false;
                };
                // (Under the first part the upper one of the two goes first.)
                let [(lower, below), (upper, above)] = match under {
                    true => [(b, *y), (a, *x)],
                    false => [(a, *x), (b, *y)],
                };
                let is_named = names(lower, upper) && !names(upper, lower);
                under == too && (is_below(below, above) || !is_below(above, below) && is_named)
            };
            let is_free = |m: &usize| !next.keys().any(|o| is_before(*o, *m));
            let mut now: Vec<usize> = next.keys().copied().filter(is_free).collect();
            if now.is_empty() {
                now.extend(next.keys());
            }
            let mut found = Vec::new();
            for m in now {
                if let Some(drawn) = next.remove(&m) {
                    let place = drawn.map_err(Some);
                    let place = place.and_then(|_| lay(graph, stack, &stands, m, look));
                    found.push((m, place));
                }
            }
            for (m, place) in found {
                let on = stands.on.entry(m).or_default();
                match &place {
                    Ok((_, touched, false)) => on.extend(touched),
                    Ok((_, touched, true)) => {
                        for upper in touched {
                            stands.on.entry(*upper).or_default().insert(m);
                        }
                    }
                    // (What goes later on one of its mates may lie on it.)
                    Err(_) => on.extend(stack.mated(m)),
                }
                stands.place.insert(m, place.map(|(z, ..)| z));
            }
        }
    }
    stands.place
}

/// Where `part` stands on the parts it is mated with and on what lies on those, which of them it touches, and whether
/// it is under them. With several mates it goes no farther than the first of them lets it: what it runs into there
/// is a collision.
fn lay(
    graph: &AssemblyGraph,
    stack: &Stack,
    stands: &Standings,
    part: usize,
    look: &mut impl Look,
) -> Result<(f64, Vec<usize>, bool), Option<String>> {
    let shape = |m: usize| graph.parts[m].shape;
    let mut first: Option<(f64, Vec<usize>, bool)> = None;
    for mate in stack.mated(part) {
        if !stands.place.contains_key(&mate) {
            continue;
        }
        let extents = look
            .extent(shape(part))
            .and_then(|own| Ok((own, look.extent(shape(mate))?)));
        let under = extents
            .map(|(own, there)| is_below(own, there))
            .map_err(Some)?;
        let pile = stands.pile(mate, under);
        let standing = |m: &usize| Some((shape(*m), *stands.place.get(m)?.as_ref().ok()?));
        let on: Option<Vec<Standing>> = pile.iter().map(standing).collect();
        let others = stands.place.keys().filter(|m| !pile.contains(m));
        let others: Vec<Standing> = others.filter_map(standing).collect();
        let rest = look.rest(&on.ok_or(None)?, &others, shape(part), under);
        let rest = rest.map_err(Some)?;
        let is_first = |f: &(f64, Vec<usize>, bool)| match f.2 == under {
            true => (rest.z < f.0) != under,
            // (Drawn between two of them, it stands on the lower one.)
            false => f.2,
        };
        if first.as_ref().is_none_or(is_first) {
            let touched = rest.on.iter().map(|i| pile[*i]).collect();
            first = Some((rest.z, touched, under));
        }
    }
    first.ok_or(None)
}

/// Where the parts of a graph stand in their stacks, by member; empty where it has none.
#[derive(Default)]
pub(crate) struct Heights {
    z: Vec<f64>,
    /// The members without a place, a mate of each, and why. They count as they are drawn.
    open: BTreeMap<usize, (usize, Option<String>)>,
}

impl Heights {
    pub(crate) fn of(design: &Design, graph: &AssemblyGraph) -> Self {
        let mut heights = Heights::default();
        for stack in stacks(design, graph) {
            heights.z.resize(graph.parts.len(), 0.0);
            let measured = design.stacks.measured.get(&stack.id(design, graph));
            let places = match measured {
                Some(places) => {
                    let place = |m: &usize| {
                        let known = places.get(&design.unseated_id(graph.parts[*m].shape));
                        (*m, known.cloned().unwrap_or(Err(None)))
                    };
                    stack.parts.iter().map(place).collect()
                }
                None => stand(graph, &stack, &mut Said(design)),
            };
            for (m, place) in places {
                match place {
                    Ok(z) => heights.z[m] = z,
                    Err(why) => {
                        let mate = stack.mates.iter().find(|(a, b, _)| [*a, *b].contains(&m));
                        let mate = mate.map_or(usize::MAX, |(_, _, c)| *c);
                        heights.open.insert(m, (mate, why));
                    }
                }
            }
        }
        heights
    }

    /// How far `upper` is raised over `lower`, against how the two are drawn.
    pub(crate) fn over(&self, lower: usize, upper: usize) -> f64 {
        let z = |m: usize| self.z.get(m).copied().unwrap_or(0.0);
        z(upper) - z(lower)
    }
}

/// Every assembly of the design that has a stack: what is emitted (`roots`), and each `union`.
fn assemblies(design: &Design, roots: &[ShapeId]) -> Vec<AssemblyGraph> {
    if !design
        .connectors
        .iter()
        .any(|c| stacks_its_parts(design, c))
    {
        return Vec::new();
    }
    let unions = (0..design.shapes.len()).map(ShapeId);
    let unions = unions.filter(|s| crate::seating::is_union(design, *s));
    let of = |s: ShapeId| crate::assembly::build_graph_for(design, s);
    roots.iter().copied().chain(unions).map(of).collect()
}

/// Measure what the assemblies of the design need and its construction does not say. The groups inside its
/// parts have been settled.
pub(crate) fn settle_assemblies(design: &mut Design, roots: &[ShapeId]) {
    let graphs = assemblies(design, roots);
    settle(design, graphs);
}

/// Measure the stacks of these `graphs` that are not known; without a kernel they stay so.
pub(crate) fn settle(design: &mut Design, mut graphs: Vec<AssemblyGraph>) {
    graphs.retain(|graph| {
        let is_open = |stack: Stack| {
            let is_new = !(design.stacks.measured).contains_key(&stack.id(design, graph));
            is_new
                && stand(graph, &stack, &mut Said(design))
                    .values()
                    .any(Result::is_err)
        };
        stacks(design, graph).into_iter().any(is_open)
    });
    if graphs.is_empty() {
        return;
    }
    if let Some(kernel) = KERNEL.get() {
        kernel(design, &graphs);
    }
}

/// Measure every stack of `graphs` whose heights the construction does not say.
pub fn measure(design: &mut Design, graphs: &[AssemblyGraph], backend: &mut impl GeometryBackend) {
    let mut found = Vec::new();
    {
        let mut look = kernel::Measured::new(design, backend);
        let mut done = BTreeSet::new();
        for graph in graphs {
            for stack in stacks(design, graph) {
                let id = stack.id(design, graph);
                if design.stacks.measured.contains_key(&id) || !done.insert(id.clone()) {
                    continue;
                }
                let said = stand(graph, &stack, &mut Said(design));
                if said.values().all(Result::is_ok) {
                    continue;
                }
                let places = stand(graph, &stack, &mut look).into_iter();
                let shape = |m: usize| design.unseated_id(graph.parts[m].shape);
                found.push((id, places.map(|(m, z)| (shape(m), z)).collect()));
            }
        }
    }
    design.stacks.measured.extend(found);
}

/// Say that `group`, inside a part, has a part without a place.
pub(crate) fn leave_open(design: &mut Design, group: ShapeId, why: Vec<Diagnostic>) {
    let group = design.unseated_id(group);
    design.stacks.open_groups.insert(group, why);
}

/// Why something in the construction of `part` has no place: a part of a group inside it.
pub(crate) fn open_inside(design: &Design, part: ShapeId) -> Vec<Diagnostic> {
    if design.stacks.open_groups.is_empty() {
        return Vec::new();
    }
    let made_of = crate::seating::construction_of(design, &[part]);
    let is_in = |group: &ShapeId| {
        let of = |s: usize| made_of[s] && design.unseated_id(ShapeId(s)) == *group;
        (0..made_of.len()).any(of)
    };
    let open = design.stacks.open_groups.iter().filter(|(g, _)| is_in(g));
    open.flat_map(|(_, why)| why.iter().cloned()).collect()
}

/// Why parts of `graph` have no place, one for each place that is not known by itself, and the repair.
pub fn diagnostics(design: &Design, graph: &AssemblyGraph) -> Vec<Diagnostic> {
    let open = Heights::of(design, graph).open;
    let tell = |(m, (mate, why)): (usize, (usize, Option<String>))| {
        let conn = design.connectors.get(mate);
        Some(
            Diagnostic::error(
                format!(
                    "where {} stands in its assembly cannot be told: {}. Give both sides of the mate a \
                     locator, so that the design says which two faces touch",
                    member_name(design, graph, m),
                    why?,
                ),
                conn.map_or(Span::new(0, 0), |c| c.span),
            )
            .with_code("E0369"),
        )
    };
    let inside = graph
        .parts
        .iter()
        .flat_map(|p| open_inside(design, p.shape));
    let mut told: Vec<Diagnostic> = open.into_iter().filter_map(tell).collect();
    for d in inside {
        if !told.contains(&d) {
            told.push(d);
        }
    }
    told
}

/// [`diagnostics`] of the assemblies `graphs`, each once, as the warnings (`W0370`) of a command that does not
/// need the places.
pub(crate) fn warnings(design: &Design, graphs: &[AssemblyGraph]) -> Vec<Diagnostic> {
    let mut told: Vec<Diagnostic> = Vec::new();
    for mut d in graphs.iter().flat_map(|g| diagnostics(design, g)) {
        d.severity = Severity::Warning;
        let d = d.with_code("W0370");
        if !told.contains(&d) {
            told.push(d);
        }
    }
    told
}

/// `design` with the assembly `root` without the parts that have no place, and these parts; `None` where each part
/// has one, or none. What is measured of the others there holds for the whole assembly.
pub fn placed_only(design: &Design, root: ShapeId) -> Option<(Design, BTreeSet<ShapeId>)> {
    let graph = crate::assembly::build_graph_for(design, root);
    let open = unplaced(design, &graph);
    if open.is_empty() || open.len() == graph.parts.len() {
        return None;
    }
    let left: BTreeSet<ShapeId> = open.iter().map(|m| graph.parts[*m].shape).collect();
    let mut placed = design.clone();
    let mut gone = left.clone();
    // (The parts of a `union` have smaller ids.)
    for union in crate::assembly::unions_of(design, root) {
        let stands_for = |part: &ShapeId| design.seated.get(part).unwrap_or(part).to_owned();
        let inputs = &mut placed.shapes[union.0].inputs;
        inputs.retain(|part| !gone.contains(&stands_for(part)));
        if inputs.is_empty() {
            gone.insert(union);
        }
    }
    let known = Heights::of(design, &graph);
    let smaller = crate::assembly::build_graph_for(&placed, root);
    let member = |m: usize| {
        graph
            .parts
            .iter()
            .position(|p| p.shape == smaller.parts[m].shape)
    };
    for stack in stacks(&placed, &smaller) {
        let place = |m: &usize| {
            let height = member(*m)
                .zip(member(stack.first))
                .map(|(m, first)| known.over(first, m));
            (
                design.unseated_id(smaller.parts[*m].shape),
                height.ok_or(None),
            )
        };
        let places = stack.parts.iter().map(place).collect();
        let id = stack.id(&placed, &smaller);
        placed.stacks.measured.insert(id, places);
    }
    Some((placed, left))
}

/// The members of `graph` whose place is not known, or that are placed by one of these.
pub fn unplaced(design: &Design, graph: &AssemblyGraph) -> BTreeSet<usize> {
    let mut open: BTreeSet<usize> = Heights::of(design, graph).open.into_keys().collect();
    let of_group = |m: &usize| !open_inside(design, graph.parts[*m].shape).is_empty();
    open.extend((0..graph.parts.len()).filter(of_group));
    if open.is_empty() {
        return open;
    }
    let (_, parents) = crate::assembly::solve_with_parents(design, graph);
    let roots: Vec<usize> = open.iter().copied().collect();
    let placed_by = |m: usize| crate::assembly::walk_subtree(graph, &parents, m);
    open.extend(roots.into_iter().flat_map(placed_by));
    open
}
