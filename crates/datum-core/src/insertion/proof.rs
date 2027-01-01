//! What can never go in, whatever the order and the way: the reason behind a "no order" that is more than
//! "none was found".
//!
//! A [`Proof`] rests on what was measured, or on a rule of the language, and never on what was tried. What it may
//! read of the machine is in one place: [`Finished`]. An [`super::OrderOutcome::Blocked`] cannot be made without one, and
//! nothing outside of this file makes one.

use super::overlap::{collide, in_words, NAMED};
use super::spots::seats::{seats, Rod, Seats};
use super::spots::{groups, told, too_few, Loose};
use super::{
    along_the_mates, InsertionOrder, JointMotion, LocatedGeom, Shares, SweepFrom, SweepSpec,
    TwistSpec, MOTION_CLEARANCE_ALLOWANCE,
};
use crate::assembly::{member_display_names, member_in_words, AssemblyGraph};
use crate::assembly_collision::{
    box_separation, colliding_as_judged, member_box, PRESS_FIT_ALLOWANCE,
};
use crate::diag::{Diagnostic, Severity};
use crate::discharge::Status;
use crate::fitted::room::Room;
use crate::fitted::{self, Fitted, GoesWith, Piece};
use crate::geom::{BBox, GeometryBackend, Handle, Placements};
use crate::ir::{Design, ShapeId};
use crate::mechanism::turning::{Standing, Turns};
use crate::mounting::{and_list, fmt};

mod apart;
mod finished;
mod pairs;

use apart::{Apart, Body, Work};
use finished::{has_a_leaf, is_bought, is_put_in, is_stiff, Finished};
use std::collections::{BTreeMap, BTreeSet};

/// That there is no order, whatever is tried.
#[derive(Clone, Debug, PartialEq)]
pub struct Proof {
    reason: &'static str,
    said: String,
}

impl Proof {
    /// What [`Self::reason`] may be.
    const REASONS: [&'static str; 8] = [
        "bolt-does-not-fit",
        "tool-blocked",
        "joint-blocked",
        "chain-blocked",
        "parts-collide",
        "spring-refused",
        "stroke-blocked",
        "never-apart",
    ];

    /// One word for what is proven.
    pub fn reason(&self) -> &'static str {
        self.reason
    }

    /// What is proven, in words.
    pub fn said(&self) -> &str {
        &self.said
    }

    /// A proof that was found before, as a cache has kept its two parts. `None`: there is no such reason.
    pub fn recorded(reason: &str, said: String) -> Option<Proof> {
        let reason = Self::REASONS.into_iter().find(|r| *r == reason)?;
        Some(Proof { reason, said })
    }
}

impl From<Why> for Proof {
    fn from(why: Why) -> Proof {
        let [bolts, tool, joint, chain, overlap, fault, stroke, never] = Self::REASONS;
        let reason = match &why {
            Why::Bolts => bolts,
            Why::Tool { .. } => tool,
            Why::Joint { .. } => joint,
            Why::Chain => chain,
            Why::Overlap { .. } => overlap,
            Why::Fault { .. } => fault,
            Why::Stroke { .. } => stroke,
            Why::Never { .. } => never,
        };
        let said = why.said();
        Proof { reason, said }
    }
}

/// Why there is no order.
#[derive(Clone, Debug, PartialEq)]
enum Why {
    /// Bolts that never go in: they do not fit the parts they hold themselves.
    Bolts,
    /// The parts that the bolt holds stand where its tool has to be.
    Tool { bolt: String, by: String },
    /// A joint goes together in one way, and one of its own two parts is in the way of that.
    Joint {
        goes: String,
        by: String,
        how: &'static str,
    },
    /// A ride's chain goes into its track in one way, and cannot.
    Chain,
    /// Bodies stand in each other: which, in words.
    Overlap { said: String },
    /// An error of a spring where it stands.
    Fault { code: String },
    /// One of the seats of a coil is in the way of the coil where that is pressed together between them.
    Stroke { spring: usize, by: String },
    /// Two parts that no motion takes apart.
    Never {
        one: String,
        other: String,
        why: Apart,
    },
}

impl Why {
    fn said(&self) -> String {
        match self {
            Why::Bolts => "no order changes that, for it is measured on the bolts and the parts \
                 they hold alone"
                .into(),
            Why::Tool { bolt, by } => format!(
                "{by} is there in every order when `{bolt}` goes in, for the bolt holds it, and the tool \
                 comes along the bolt's axis"
            ),
            Why::Joint { goes, by, how } => format!(
                "the joint between {goes} and {by} goes together {how} only, and {by} itself is in the \
                 way of that"
            ),
            Why::Chain => "the chain goes into its track in the prescribed way only, and what is in \
                 the way of that is the chain or the track itself"
                .into(),
            Why::Overlap { said } => said.clone(),
            Why::Fault { code } => format!(
                "the spring itself is refused where it stands ({code}), in whatever order it is mounted"
            ),
            Why::Stroke { spring, by } => format!(
                "spring #{spring} is pressed together between its two seats along its axis only, and {by}, one \
                 of them, is itself in the way of the coil on that stroke"
            ),
            Why::Never { one, other, why } => match why {
                Apart::ClosedIn { disc } => format!(
                    "{one} never gets out of {other}, nor into it, however it is turned: a disc of {} mm in \
                     it is wider than every opening round it",
                    fmt(down(*disc))
                ),
                Apart::Threaded { hole, ends } => format!(
                    "{one} and {other} never come apart, however they are turned: {other} goes through a hole \
                     of {one} that is at most {} mm across, and is at least {} mm wide on both sides of it",
                    fmt(up(*hole)),
                    fmt(down(*ends))
                ),
            },
        }
    }
}

/// That parts collide where they stand.
#[derive(Clone, Debug, PartialEq)]
pub(super) enum Collision {
    /// In every finished machine.
    Always(Proof),
    /// As the collision check sees them, in words. (A printed screw may be turned to an angle at which they do not,
    /// or a leaf bends.)
    Seen(String),
}

/// That those of the `pairs` which have one of the `stuck` parts collide: [`colliding_pairs`] tells of the pairs.
/// `placements`: the members as they were lowered, and how they stand to each other.
///
/// [`colliding_pairs`]: crate::assembly_collision::colliding_pairs
pub(super) fn who_collides(
    design: &Design,
    graph: &AssemblyGraph,
    placements: (&Placements, &Standing),
    (pairs, stuck): (&[(usize, usize)], &[usize]),
    backend: &mut impl GeometryBackend,
) -> Option<Collision> {
    let of_these = |(a, b): &&(usize, usize)| stuck.contains(a) || stuck.contains(b);
    let pairs: Vec<_> = pairs.iter().filter(of_these).copied().collect();
    if pairs.is_empty() {
        return None;
    }
    Finished::of(design, graph, placements, backend).collision(&pairs, backend)
}

/// To a tenth of a millimetre, on the safe side.
fn up(x: f64) -> f64 {
    (x * 10.0).ceil() / 10.0
}

fn down(x: f64) -> f64 {
    (x * 10.0).floor() / 10.0
}

/// The proof in an error of a spring where it stands, but for those that are about its way in (E0840) or about
/// drawing it (E0845).
pub(super) fn of_a_fault(d: &Diagnostic) -> Option<Proof> {
    let code = d.code.clone().filter(|_| d.severity == Severity::Error)?;
    let own = !matches!(code.as_str(), "E0840" | "E0845");
    own.then(|| Why::Fault { code }.into())
}

/// The proof that a coil of the `scene` cannot be pressed together past its own two seats.
pub(super) fn of_a_stroke(
    design: &Design,
    graph: &AssemblyGraph,
    scene: &crate::spring_mount::Scene<'_>,
    backend: &mut impl GeometryBackend,
) -> Option<Proof> {
    let turned = crate::mechanism::screwed_members(design, graph);
    let known = |m: usize| {
        let shape = graph.parts[m].shape;
        is_stiff(design, graph, m)
            && !has_a_thread(design, shape)
            && !turned.iter().any(|t| t.0 == m)
    };
    let (spring, m) = scene.blocked_stroke(&known, STANDS_IN, backend)?;
    let by = member_in_words(&member_display_names(design, graph), m);
    Some(Why::Stroke { spring, by }.into())
}

/// The proof in bolts that do not fit the parts they hold, of these connectors. Each was measured from where its head
/// rests, so one of them has to have its head on a part that is there as it is drawn: not on the lid of a bought box,
/// nor on a leaf that bends out of its way, nor on a printed screw, whose holes are filled at the angles between them.
pub(super) fn of_the_bolts(
    design: &Design,
    graph: &AssemblyGraph,
    connectors: impl IntoIterator<Item = usize>,
) -> Option<Proof> {
    let never = never_fit(design, graph, connectors);
    (!never.is_empty()).then(|| Why::Bolts.into())
}

/// Those of these connectors whose bolt [`of_the_bolts`] is a proof about.
pub(super) fn never_fit(
    design: &Design,
    graph: &AssemblyGraph,
    connectors: impl IntoIterator<Item = usize>,
) -> BTreeSet<usize> {
    let turns = Turns::of(design, graph, &crate::assembly::solve(design, graph));
    let rests = |&c: &usize| {
        let connector = design.connectors.get(c);
        // (Without a place of its own its head may be on either part.)
        let located = connector.is_some_and(|c| crate::assembly::connector_is_located(design, c));
        let mut edges = graph.edges.iter().filter(|e| e.connector == c);
        edges.any(|e| {
            is_stiff(design, graph, e.b)
                && !has_a_leaf(design, graph, e.a)
                && !turns.are_apart([e.a; 2], [e.b; 2])
                && (located || is_stiff(design, graph, e.a))
        })
    };
    connectors.into_iter().filter(rests).collect()
}

/// The proof that one of the chains that were not found to go together (`checked`) does not even in its own track with
/// nothing else there: the steps of a chain are prescribed.
pub(super) fn of_a_chain(
    design: &Design,
    (graph, solved): (&AssemblyGraph, &crate::assembly::SolveResult),
    placements: &Placements,
    checked: &[crate::ride_assembly::ChainAssembly],
    backend: &mut impl GeometryBackend,
) -> Option<Proof> {
    use crate::ride_assembly::{check_alone, own_members};
    let setups = crate::ride::setups(design, graph);
    let failed = checked.iter().filter(|ca| ca.status() == Status::Fail);
    let mut failed = failed.filter_map(|ca| setups.get(ca.ride)?.as_ref().ok());
    let is_blocked = failed.any(|own| {
        let mut members = own_members(design, graph, solved, own).into_iter();
        members.all(|m| is_stiff(design, graph, m))
            && check_alone(design, graph, solved, placements, own, backend).status() == Status::Fail
    });
    is_blocked.then(|| Why::Chain.into())
}

impl LocatedGeom<'_> {
    /// The proof that some bolt or some joint cannot be put together past its own two parts, in whatever order, and
    /// the connectors of all bolts of which that is so.
    pub(super) fn proof(
        &self,
        backend: &mut impl GeometryBackend,
    ) -> (Option<Proof>, BTreeSet<usize>) {
        let (found, hopeless) = self.proof_of_bolts(backend);
        let names = member_display_names(self.design, self.graph);
        // (The links of a chain are snapped together in line, not as they stand in the closed chain.)
        let setups = crate::ride::setups(self.design, self.graph);
        let links: BTreeSet<usize> = setups
            .iter()
            .flatten()
            .flat_map(|s| &s.links)
            .copied()
            .collect();
        let mut others = (1..self.graph.parts.len()).filter(|m| !links.contains(m));
        let joints = || others.find_map(|m| self.joint_proof(backend, m, &names));
        (found.or_else(joints), hopeless)
    }

    /// The part of [`Self::proof`] about bolts.
    pub(super) fn proof_of_bolts(
        &self,
        backend: &mut impl GeometryBackend,
    ) -> (Option<Proof>, BTreeSet<usize>) {
        let (design, graph) = (self.design, self.graph);
        let bolts = || self.pieces().filter_map(|h| Some((h, self.item(h)?)));
        let short = bolts().filter(|(_, i)| i.short.is_some());
        let mut hopeless = never_fit(design, graph, short.map(|(_, i)| i.connector));
        let mut found = (!hopeless.is_empty()).then(|| Why::Bolts.into());
        let names = member_display_names(design, graph);
        let finished = Finished::of(design, graph, (&self.seated.0, &self.seated.1), backend);
        for (h, item) in bolts().filter(|(_, i)| is_put_in(design, graph, i.members)) {
            let Some(tool) = item.own_tool() else {
                continue;
            };
            for m in item
                .members
                .into_iter()
                .filter(|&m| !is_bought(design, graph, m))
            {
                let Some(there) = finished.there(m, item.members) else {
                    continue;
                };
                let room = SweepSpec {
                    stat: there,
                    sbox: member_box(backend, there),
                    shares: Shares::AtMost(PRESS_FIT_ALLOWANCE),
                    ..self.in_place(h, tool, h)
                };
                if self.swept(backend, &room) == Status::Fail {
                    hopeless.insert(item.connector);
                    let tool = || Why::Tool {
                        bolt: item.name.clone(),
                        by: member_in_words(&names, m),
                    };
                    found.get_or_insert_with(|| tool().into());
                    break;
                }
            }
        }
        (found, hopeless)
    }

    pub(super) fn joint_release(&self, m: usize, present: &[bool]) -> Option<f64> {
        if self.slid[m] {
            return self.cands[m].first().map(|c| c.retraction);
        }
        self.graph
            .edges
            .iter()
            .filter(|e| (e.a == m || e.b == m) && present[e.a] && present[e.b])
            .filter_map(|e| self.design.connectors[e.connector].kind.joint())
            .filter_map(|j| self.design.joints.get(j))
            .map(release_distance)
            .reduce(f64::max)
    }

    /// The way that the joint of `m` prescribes, past the other part of the joint alone: the turn, and the push for as
    /// long as one is in the other.
    fn joint_proof(
        &self,
        backend: &mut impl GeometryBackend,
        m: usize,
        names: &[String],
    ) -> Option<Proof> {
        if matches!(self.motions[m], JointMotion::Straight) {
            return None;
        }
        let parents = crate::assembly::parent_edges(self.graph);
        let edge = self.graph.edges.get(parents[m]?)?;
        let other = if edge.a == m { edge.b } else { edge.a };
        let kind = self.design.connectors.get(edge.connector)?.kind;
        let joint = self.design.joints.get(kind.joint()?)?;
        let mover = self.mover(backend, m);
        let known = |m: usize| {
            let shape = self.graph.parts[m].shape;
            is_stiff(self.design, self.graph, m) && !has_a_thread(self.design, shape)
        };
        if mover.taint || ![m, other].into_iter().all(known) {
            return None;
        }
        let blocked = |how| -> Proof {
            let (goes, by) = (member_in_words(names, m), member_in_words(names, other));
            Why::Joint { goes, by, how }.into()
        };
        let (still, still_box) = self.static_of(&mover, m, (m, 0), other);
        let turned = mover.twist.map(|twist| TwistSpec {
            body: self.handles[m],
            body_box: self.sboxes[m],
            stat: still,
            sbox: still_box,
            twist,
        });
        if turned.is_some_and(|t| t.status(backend) == Status::Fail) {
            return Some(blocked("by a turn and a straight push"));
        }
        if joint.tongue().is_some() {
            return None;
        }
        // (Until the ball or the pin is out of the lips.)
        let travel = release_distance(joint);
        let (body, body_box) = self.moving_of(&mover, m, (m, 0), other);
        let push = SweepSpec {
            from: SweepFrom::Seat(body),
            mbox: body_box,
            axis: self.cands[m].first()?.axis,
            travel,
            samples: super::sample_count(travel),
            stat: still,
            sbox: still_box,
            shares: self.shares(m, other),
        };
        (self.swept(backend, &push) == Status::Fail).then(|| blocked("by a straight push"))
    }
}

/// Axial travel in mm to bring the trailing edge past the retaining lip.
fn release_distance(joint: &crate::joint::JointSpec) -> f64 {
    joint
        .tongue()
        .map_or(joint.dims.lip_top + 0.5 * joint.dims.d, |t| {
            t.dims.tongue_top
        })
}

/// The last word on an `order` that was not found: the proof that there is none, where it has none yet and two bodies
/// collide where they stand or two parts never come apart; else what was not found. And which bolts stand in a part.
pub(super) fn explained(
    design: &Design,
    graph: &AssemblyGraph,
    mut order: InsertionOrder,
    backend: &mut impl GeometryBackend,
) -> InsertionOrder {
    if !order.is_stuck() {
        return order;
    }
    let started = std::time::Instant::now();
    let mut proof = None;
    if let Ok(placed) = crate::geom::lower_with_placements_with_warnings(design, backend) {
        let stood = (&placed.placements, &placed.standing);
        let finished = Finished::of(design, graph, stood, backend);
        let stuck: BTreeSet<usize> = (order.stuck_hardware.iter().map(|s| s.connector)).collect();
        let inside = bolts_in_parts(&finished, &stuck, backend);
        let hopeless = inside.iter().flat_map(|i| &i.connectors);
        order.hopeless_hardware.extend(hopeless);
        if order.proof().is_none() {
            let inside = inside.into_iter().next().map(|i| i.why);
            proof = of_the_bodies(&finished, &order.blocked, inside, backend);
        }
    }
    crate::ride_assembly::note("insertion order: whether there can be one", started);
    match proof {
        Some(proof) => order.proven(proof),
        None => order,
    }
    .told(design, graph)
}

/// `inside`: that a bolt stands in a part.
fn of_the_bodies(
    finished: &Finished,
    stuck: &[usize],
    inside: Option<Why>,
    backend: &mut impl GeometryBackend,
) -> Option<Proof> {
    let (design, graph) = (finished.design, finished.graph);
    let names = member_display_names(design, graph);
    let called = |m: usize| member_in_words(&names, m);
    // (The search along the mates has asked that itself.)
    if !along_the_mates(design, graph) || !design.spring_sites.is_empty() {
        let everyone = vec![true; graph.parts.len()];
        let pairs = colliding_as_judged(
            design,
            graph,
            (&finished.judged, &finished.standing),
            &everyone,
            backend,
        );
        let of_these = |(a, b): &(usize, usize)| stuck.contains(a) || stuck.contains(b);
        let pairs: Vec<_> = (pairs.iter().map(|p| (p.a, p.b)).filter(of_these)).collect();
        if let Some(Collision::Always(proof)) = finished.collision(&pairs, backend) {
            return Some(proof);
        }
    }
    if let Some(why) = inside {
        return Some(why.into());
    }
    let solids = finished.solids();
    let rigid = finished.rigid();
    let boxes: Vec<_> = (rigid.iter().zip(&solids))
        .map(|(rigid, solid)| backend.measure_bbox((*solid).filter(|_| *rigid)?).ok())
        .collect();
    let coaxial = crate::assembly_collision::CoaxialPairs::new(design, graph);
    let work = Work::default();
    let mut bodies = Bodies::default();
    let mut asked = pairs::near(&boxes, stuck, &work);
    asked.find_map(|[a, b]| {
        let solid = |m: usize, to: usize| finished.least.solid(m, [to; 2], solids[m]);
        let both = [(a, solid(a, b)?), (b, solid(b, a)?)];
        let (first, why) = bodies.never_apart(backend, both, coaxial.contains(a, b), &work)?;
        let (one, other) = if first { (a, b) } else { (b, a) };
        let never = Why::Never {
            one: called(one),
            other: called(other),
            why,
        };
        Some(never.into())
    })
}

/// The bodies that were asked about, each read once for every volume that it may share on a way.
#[derive(Default)]
struct Bodies<'w>(BTreeMap<(usize, u64), Option<Body<'w>>>);

impl<'w> Bodies<'w> {
    /// Two bodies (their member, its solid) of one solid each that no motion takes apart, and whether the first is
    /// the first of [`Apart`]. `coaxial`: they have a seat in each other, and may share more on the way out of it.
    fn never_apart(
        &mut self,
        backend: &mut impl GeometryBackend,
        both: [(usize, Handle); 2],
        coaxial: bool,
        work: &'w Work,
    ) -> Option<(bool, Apart)> {
        let mut look = |backend: &mut _, shared: f64| {
            for (m, solid) in both {
                let read = || {
                    let mesh = GeometryBackend::collision_mesh(backend, solid)?;
                    Some(Body::new(mesh, shared, work))
                };
                self.0.entry((m, shared.to_bits())).or_insert_with(read);
            }
            let [one, other] = both.map(|(m, _)| self.0.get(&(m, shared.to_bits())));
            apart::never(one?.as_ref()?, other?.as_ref()?)
        };
        let allowed = if coaxial {
            PRESS_FIT_ALLOWANCE
        } else {
            MOTION_CLEARANCE_ALLOWANCE
        };
        let found = look(backend, allowed)?;
        // (Asked only now: they take longer.)
        for (_, solid) in both {
            if !backend.valid_single_solid(solid).ok()? {
                return None;
            }
        }
        let shared = backend.common_volume(both[0].1, both[1].1).ok()?;
        match shared {
            s if s <= 1e-6 => Some(found),
            // (What they share at their places they may share on the way.)
            s if s <= PRESS_FIT_ALLOWANCE => look(backend, allowed + s),
            _ => None,
        }
    }
}

/// Whether the part `shape` has a printed thread: the view that is checked has more material there than the part.
fn has_a_thread(design: &Design, shape: ShapeId) -> bool {
    let mut threads = design.threads.iter();
    threads.any(|t| crate::joint::part_contains(design, shape, t.shape))
}

/// So much (mm³) of a bolt in a part is more than any film between the two.
const STANDS_IN: f64 = 2.0 * PRESS_FIT_ALLOWANCE;

/// The core of a thread is at least so much of it wide.
const CORE: f64 = 0.75;

/// So many common volumes are measured at most of the bolts that have several places.
const MAX_MEASURED: usize = 4000;

/// Bolts of which one stands in a part in every finished machine.
struct Inside {
    /// Theirs.
    connectors: Vec<usize>,
    why: Why,
}

impl Inside {
    /// One with a place of its own: `what` of it stands in the part `m`.
    fn one(finished: &Finished, bolt: &Fitted, what: &str, m: usize) -> Inside {
        let names = member_display_names(finished.design, finished.graph);
        let why = match bolt.joins.contains(&m) {
            true => Why::Bolts,
            false => Why::Overlap {
                said: collide(&format!("{what} and {}", member_in_words(&names, m))),
            },
        };
        Inside {
            connectors: vec![bolt.connector],
            why,
        }
    }
}

/// The bolts with a washer or a nut that stand in a part: with the head, or with more of the shank than a thread is deep.
/// In the two parts that a bolt holds itself that is asked of the `stuck` ones (their connectors): they have no hole for
/// it, and in the one under its head there is no thread either.
fn bolts_in_parts(
    finished: &Finished,
    stuck: &BTreeSet<usize>,
    backend: &mut impl GeometryBackend,
) -> Vec<Inside> {
    let (design, graph) = (finished.design, finished.graph);
    let mut pieces = fitted::list(design, graph, &[]);
    pieces.retain(|f| !f.piece.is_panel_nut());
    if pieces.is_empty() {
        return Vec::new();
    }
    let solids = finished.standing.as_drawn(&finished.solids());
    let lines: Vec<Fitted> = (pieces.iter().filter(|f| f.piece.is_on_a_line()))
        .cloned()
        .collect();
    let mut found = with_a_place(finished, (&lines, stuck), &solids, backend);
    found.extend(nuts(finished, &pieces, &solids, backend));
    if pieces
        .iter()
        .any(|f| matches!(f.goes_with, GoesWith::Somewhere(_)))
    {
        found.extend(wherever_they_are(finished, &solids, backend));
    }
    found
}

type Solid = (Handle, Option<BBox>);

/// How much (mm³) of `body` stands in `part`. `None`: that could not be measured.
fn shared(backend: &mut impl GeometryBackend, body: Solid, part: Solid) -> Option<f64> {
    if are_apart(body.1, part.1) {
        return Some(0.0);
    }
    backend.common_volume(body.0, part.0).ok()
}

fn are_apart(a: Option<BBox>, b: Option<BBox>) -> bool {
    let boxes = a.zip(b);
    boxes.is_some_and(|(a, b)| box_separation(&a, &b).is_some())
}

/// [`bolts_in_parts`] of those with a locator.
fn with_a_place(
    finished: &Finished,
    (pieces, stuck): (&[Fitted], &BTreeSet<usize>),
    solids: &[Option<Handle>],
    backend: &mut impl GeometryBackend,
) -> Vec<Inside> {
    let (design, graph) = (finished.design, finished.graph);
    let fits_nowhere = never_fit(design, graph, stuck.iter().copied());
    let mut found = Vec::new();
    for piece in pieces.iter().filter(|f| f.goes_with.fixed().is_some()) {
        let bolt = (piece.clone()).placed(design, (graph, &finished.solved), solids, backend);
        let part = (piece.piece.bought()).and_then(|i| design.standard_parts.get(i));
        let (Some(part), Some(pose), Ok(body)) = (part, bolt.pose, bolt.solid) else {
            continue;
        };
        let size = |of: &str| part.dimensions.get(of).map(|q| q.value);
        let mut shank = |wide: f64| {
            let rod = backend.cylinder(wide, size("length")?).ok()?;
            crate::mechanism::place(backend, rod, &pose).ok()
        };
        // (A washer has no thread: all of it counts.)
        let threaded = match (piece.piece, size("nominal")) {
            (Piece::Screw(_), Some(wide)) => match (shank(wide), shank(CORE * wide)) {
                (Some(shank), Some(core)) => Some([shank, core]),
                _ => continue,
            },
            (Piece::Screw(_), None) => continue,
            _ => None,
        };
        let put_in = is_put_in(design, graph, piece.joins);
        // The whole of it, then the two rods.
        let mut own = vec![(body, member_box(backend, body))];
        own.extend(threaded.iter().flatten().map(|rod| (*rod, None)));
        let mut seen = BTreeMap::new();
        for m in 0..solids.len() {
            let there = finished.there(m, piece.joins);
            let asked = match piece.joins.contains(&m) {
                true => put_in && fits_nowhere.contains(&piece.connector),
                false => put_in || !is_bought(design, graph, m),
            };
            let Some(part) = there.filter(|_| asked) else {
                continue;
            };
            let part = (part, member_box(backend, part));
            let own = finished.pieces(piece.joins, m, &own, &mut seen, backend);
            let mut inside = |k: usize| shared(backend, own[k]?, part);
            let Some(whole) = inside(0).filter(|&v| v > STANDS_IN) else {
                continue;
            };
            let thread = match threaded.is_some() && m != piece.joins[1] {
                true => inside(1).zip(inside(2)).map(|(shank, core)| shank - core),
                false => Some(0.0),
            };
            if thread.is_some_and(|thread| whole - thread > STANDS_IN) {
                let what = format!("`{}`", piece.name);
                found.push(Inside::one(finished, piece, &what, m));
                break;
            }
        }
    }
    found
}

/// [`bolts_in_parts`] of the nuts of those with a locator, in parts that they do not hold: as round as it is whatever way
/// it is turned, on each face that it may bear on.
fn nuts(
    finished: &Finished,
    pieces: &[Fitted],
    solids: &[Option<Handle>],
    backend: &mut impl GeometryBackend,
) -> Vec<Inside> {
    let (design, graph) = (finished.design, finished.graph);
    let has_a_place = |f: &Fitted| {
        matches!(f.piece, Piece::Holder(_))
            && f.goes_with.fixed().is_some()
            && is_put_in(design, graph, f.joins)
    };
    if !pieces.iter().any(has_a_place) {
        return Vec::new();
    }
    let names = member_display_names(design, graph);
    let room = Room::of(design, (graph, &finished.solved), solids, backend);
    let mut found = Vec::new();
    let nuts = room.bodies.iter().filter(|b| has_a_place(&b.fitted));
    for nut in nuts.filter(|b| b.open.is_none()) {
        let places: Option<Vec<Handle>> = nut.places.iter().map(|p| p.surely).collect();
        let Some(places) = places.filter(|p| !p.is_empty()) else {
            continue;
        };
        let of: Vec<Solid> = (places.into_iter())
            .map(|p| (p, member_box(backend, p)))
            .collect();
        let on = nut.fitted.joins;
        let mut seen = BTreeMap::new();
        let within = (0..solids.len()).find_map(|m| {
            let part = finished.there(m, on).filter(|_| !on.contains(&m))?;
            let part = (part, member_box(backend, part));
            let of = finished.pieces(on, m, &of, &mut seen, backend);
            let mut stands = |b: &Option<Solid>| {
                let inside = b.and_then(|b| shared(backend, b, part));
                inside.is_some_and(|v| v > STANDS_IN)
            };
            of.iter().all(&mut stands).then_some(m)
        });
        if let Some(m) = within {
            let what = nut.told(None, &names[nut.part(None)]);
            found.push(Inside::one(finished, &nut.fitted, &what, m));
        }
    }
    found
}

/// [`bolts_in_parts`] of those without a locator, in parts that they do not hold: at the places that each may have, where
/// these are all there are. One that stands in a part at all of them, or several that have too few others.
fn wherever_they_are(
    finished: &Finished,
    solids: &[Option<Handle>],
    backend: &mut impl GeometryBackend,
) -> Vec<Inside> {
    let (design, graph) = (finished.design, finished.graph);
    let names = member_display_names(design, graph);
    let settled = super::spots::settle(design, graph, &finished.solved, solids, false, backend);
    let mut left = MAX_MEASURED;
    let mut in_a_part = |bolt: &Loose, rod: &Rod| {
        let [shank, others @ ..] = rod.pieces;
        let [r, from, to] = shank;
        let pieces = std::iter::once([CORE * r, from, to]).chain(others);
        // (What of it is there wherever in its play it stands.)
        let pieces = pieces.map(|[r, from, to]| [r - rod.play, from, to]);
        let bodies: Vec<Solid> = pieces
            .filter(|[r, from, to]| *r > 0.0 && to > from)
            .filter_map(|[r, from, to]| {
                let body = backend.cylinder(2.0 * r, to - from).ok()?;
                let body = backend.translate(body, rod.at[0], rod.at[1], from).ok()?;
                Some((body, member_box(backend, body)))
            })
            .collect();
        let (on, mut seen) = (bolt.members, BTreeMap::new());
        (0..solids.len()).find_map(|m| {
            let part = finished.there(m, on).filter(|_| !on.contains(&m))?;
            let part = (part, member_box(backend, part));
            let bodies = finished.pieces(on, m, &bodies, &mut seen, backend);
            let near = (bodies.iter().flatten()).filter(|b| !are_apart(b.1, part.1));
            let mut near = near.take_while(|_| {
                let may = left > 0;
                left = left.saturating_sub(1);
                may
            });
            let inside = |v: f64| v > STANDS_IN;
            let stands = near.any(|&b| shared(backend, b, part).is_some_and(inside));
            stands.then_some(m)
        })
    };
    // (Their places are read off both of their parts.)
    let made = never_fit(design, graph, settled.bolts.iter().map(|b| b.connector));
    let known = |b: &&Loose| b.complete && !b.rods.is_empty() && made.contains(&b.connector);
    let mut bolts: Vec<(Loose, Vec<Option<usize>>)> = Vec::new();
    for bolt in settled.bolts.iter().filter(known) {
        let is_same = |o: &&(Loose, _)| o.0.like == bolt.like && o.0.rods == bolt.rods;
        let by = match bolts.iter().find(is_same) {
            Some((_, by)) => by.clone(),
            None => bolt.rods.iter().map(|rod| in_a_part(bolt, rod)).collect(),
        };
        bolts.push((bolt.clone(), by));
    }
    let what_is_there = |of: &[&(Loose, Vec<Option<usize>>)]| {
        let mut by: Vec<(usize, Vec<[f64; 2]>)> = Vec::new();
        let each = of.iter().flat_map(|(bolt, by)| bolt.rods.iter().zip(by));
        for (rod, m) in each.filter_map(|(rod, m)| Some((rod, (*m)?))) {
            match by.iter_mut().find(|(o, _)| *o == m) {
                Some((_, at)) if at.contains(&rod.at) => {}
                Some((_, at)) => at.push(rod.at),
                None => by.push((m, vec![rod.at])),
            }
        }
        by
    };
    let (nowhere, others): (Vec<_>, Vec<_>) =
        (bolts.iter()).partition(|(_, by)| by.iter().all(|m| m.is_some()));
    let mut found: Vec<Inside> = Vec::new();
    for one in nowhere {
        let bolt = format!("`{}`", one.0.name);
        let by = what_is_there(&[one]);
        let said = match &by[..] {
            [(m, _)] => collide(&format!("{bolt} and {}", member_in_words(&names, *m))),
            _ => format!(
                "wherever {bolt} is in the finished assembly, it collides {}",
                at_each(&names, &by)
            ),
        };
        found.push(Inside {
            connectors: vec![one.0.connector],
            why: Why::Overlap { said },
        });
    }
    if (others.iter()).all(|(_, by)| by.iter().all(|m| m.is_none())) {
        return found;
    }
    let clear = others.iter().map(|(bolt, by)| {
        let mut bolt = bolt.clone();
        let mut by = by.iter();
        bolt.rods.retain(|_| by.next().is_some_and(|m| m.is_none()));
        bolt
    });
    let clear: Vec<Loose> = clear.collect();
    let (groups, of_group) = groups(&clear, &[]);
    if let Seats::TooFew {
        groups: few,
        places,
        beside,
    } = seats(&groups)
    {
        let of = few.iter().flat_map(|&g| of_group[g].iter().copied());
        let of: Vec<&(Loose, _)> = of.map(|i| others[i]).collect();
        let by = what_is_there(&of);
        // (Else they are too many for the parts that they hold.)
        if !by.is_empty() {
            let of_them: Vec<String> = of.iter().map(|b| b.0.name.clone()).collect();
            let places: Vec<[f64; 2]> = places.iter().map(|&(g, k)| groups[g].rods[k].at).collect();
            let said = format!(
                "{}, for in the finished assembly they collide {}",
                too_few(&of_them, &places, beside),
                at_each(&names, &by)
            );
            found.push(Inside {
                connectors: of.iter().map(|b| b.0.connector).collect(),
                why: Why::Overlap { said },
            });
        }
    }
    found
}

/// With which parts, each at which places.
fn at_each(names: &[String], by: &[(usize, Vec<[f64; 2]>)]) -> String {
    let with = |(m, at): &(usize, Vec<[f64; 2]>)| {
        format!("with {} at {}", member_in_words(names, *m), told(at))
    };
    let mut all: Vec<String> = by.iter().take(NAMED).map(with).collect();
    match by.len().saturating_sub(NAMED) {
        0 => {}
        1 => all.push("with one more part".to_string()),
        more => all.push(format!("with {more} more parts")),
    }
    and_list(&all)
}
