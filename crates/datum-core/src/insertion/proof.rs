//! What can never go in, whatever the order and the way: the reason behind a "no order" that is more than
//! "none was found".
//!
//! A [`Proof`] rests on what was measured, or on a rule of the language, and never on what was tried. It adds
//! its sentence to an [`OrderOutcome::Blocked`], and changes nothing else of it.

use super::overlap::{collide, who_collides};
use super::{
    along_the_mates, InsertionOrder, JointMotion, LocatedGeom, OrderOutcome, SweepFrom, SweepSpec,
    TwistSpec, MOTION_CLEARANCE_ALLOWANCE,
};
use crate::assembly::{member_display_names, member_in_words, AssemblyGraph, SolveResult};
use crate::assembly_collision::{colliding_pairs, spring_hardware, PRESS_FIT_ALLOWANCE};
use crate::diag::{Diagnostic, Severity};
use crate::discharge::Status;
use crate::geom::{placement_of, GeometryBackend, Handle};
use crate::ir::{ConnectorKind, Design};
use crate::mounting::fmt;

mod apart;

use apart::{Apart, Body, Work};

/// Why there is no order. The names are those of the report.
#[derive(Clone, Debug, PartialEq)]
pub(super) enum Proof {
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
    /// Two parts that no motion takes apart.
    Never {
        one: String,
        other: String,
        why: Apart,
    },
}

impl Proof {
    fn said(&self) -> String {
        match self {
            Proof::Bolts => "no order changes that, for it is measured on the bolts and the parts \
                 they hold alone"
                .into(),
            Proof::Tool { bolt, by } => format!(
                "{by} is there in every order when `{bolt}` goes in, for the bolt holds it, and the tool \
                 comes along the bolt's axis"
            ),
            Proof::Joint { goes, by, how } => format!(
                "the joint between {goes} and {by} goes together {how} only, and {by} itself is in the \
                 way of that"
            ),
            Proof::Chain => "the chain goes into its track in the prescribed way only, and what is in \
                 the way of that is the chain or the track itself"
                .into(),
            Proof::Overlap { said } => said.clone(),
            Proof::Fault { code } => format!(
                "the spring itself is refused where it stands ({code}), in whatever order it is mounted"
            ),
            Proof::Never { one, other, why } => match why {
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

    /// `detail` with the proof after it.
    pub(super) fn added_to(&self, detail: &str) -> String {
        format!("{detail}; proven: {}", self.said())
    }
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
    own.then_some(Proof::Fault { code })
}

/// Whether what keeps a ride's chain out of its track is the chain or the track itself. `alone`: no hardware is on
/// them.
pub(super) fn of_a_chain(
    design: &Design,
    graph: &AssemblyGraph,
    checked: &[crate::ride_assembly::ChainAssembly],
    alone: bool,
) -> Option<Proof> {
    if !alone {
        return None;
    }
    let setups = crate::ride::setups(design, graph);
    let failed = checked.iter().any(|ca| {
        let (Some(t), Some(Ok(own))) = (&ca.thread, setups.get(ca.ride)) else {
            return false;
        };
        let is_own = |m: &usize| *m == own.track_member || own.links.contains(m);
        let bends = t
            .ranges
            .as_ref()
            .and_then(|r| r.as_ref().ok())
            .is_some_and(|r| {
                let mut all = r.ranges.iter().flat_map(|r| &r.measures);
                all.any(|(_, d)| d.verdict == crate::route::Verdict::Fail)
            });
        let hits = t
            .pairs
            .iter()
            .any(|(_, p)| p.status == Status::Fail && is_own(&p.a) && is_own(&p.b));
        bends || hits
    });
    failed.then_some(Proof::Chain)
}

impl LocatedGeom<'_> {
    /// The proof that some bolt or some joint cannot be put together past its own two parts, in whatever order.
    pub(super) fn proof(&self, backend: &mut impl GeometryBackend) -> Option<Proof> {
        let bolts: Vec<usize> = self.hardware().collect();
        let short = |h: &usize| self.item(*h).is_some_and(|i| i.short.is_some());
        if bolts.iter().any(short) {
            return Some(Proof::Bolts);
        }
        let names = member_display_names(self.design, self.graph);
        for h in bolts.into_iter().filter(|&h| !self.by_tool_alone(h)) {
            let Some(item) = self.item(h) else { continue };
            for m in item.members {
                let tool = self.tool_spec(h, m);
                if tool.is_some_and(|spec| self.swept(backend, &spec) == Status::Fail) {
                    return Some(Proof::Tool {
                        bolt: item.name.clone(),
                        by: member_in_words(&names, m),
                    });
                }
            }
        }
        (1..self.graph.parts.len()).find_map(|m| self.joint_proof(backend, m, &names))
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
        if mover.taint
            || [m, other]
                .into_iter()
                .any(|m| has_a_thread(self.design, self.graph, m))
        {
            return None;
        }
        let blocked = |how| Proof::Joint {
            goes: member_in_words(names, m),
            by: member_in_words(names, other),
            how,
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
        let travel = joint.dims.lip_top + 0.5 * joint.dims.d;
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

/// `order`, with the proof that there is none where one is found: two bodies that collide where they stand, or two
/// parts that never come apart.
pub(super) fn explained(
    design: &Design,
    graph: &AssemblyGraph,
    solved: &SolveResult,
    order: InsertionOrder,
    backend: &mut impl GeometryBackend,
) -> InsertionOrder {
    if order.outcome != OrderOutcome::Blocked || order.detail.contains("; proven: ") {
        return order;
    }
    let started = std::time::Instant::now();
    let found = of_the_bodies(design, graph, solved, &order, backend);
    crate::ride_assembly::note("insertion order: whether there can be one", started);
    match found {
        Some(proof) => InsertionOrder {
            detail: proof.added_to(&order.detail),
            ..order
        },
        None => order,
    }
}

fn of_the_bodies(
    design: &Design,
    graph: &AssemblyGraph,
    solved: &SolveResult,
    order: &InsertionOrder,
    backend: &mut impl GeometryBackend,
) -> Option<Proof> {
    let (stuck, told) = (&order.blocked, &order.detail);
    let names = member_display_names(design, graph);
    let called = |m: usize| member_in_words(&names, m);
    let placed = crate::geom::lower_with_placements_with_warnings(design, backend).ok()?;
    let placed = placed.placements;
    // (The search along the mates has asked that itself.)
    if !along_the_mates(design) || !design.spring_sites.is_empty() {
        let everyone = vec![true; graph.parts.len()];
        let pairs = colliding_pairs(design, graph, &placed, &everyone, backend);
        let pairs: Vec<_> = pairs.iter().map(|p| (p.a, p.b)).collect();
        if let Some(said) = who_collides(&names, &pairs, stuck) {
            // (The search with springs may have said it.)
            return (!told.contains(&said)).then_some(Proof::Overlap { said });
        }
    }
    let solids: Vec<Option<Handle>> = (graph.parts.iter())
        .map(|p| placement_of(&placed, p.shape))
        .collect();
    if let Some((bolt, m)) = bolt_in_a_part(design, graph, solved, &solids, backend) {
        let said = collide(&format!("`{bolt}` and {}", called(m)));
        return Some(Proof::Overlap { said });
    }
    let rigid = |m: usize| is_rigid(design, graph, m);
    let coaxial = crate::assembly_collision::CoaxialPairs::new(design, graph);
    let mut pairs = Vec::new();
    for &a in stuck.iter().filter(|&&m| rigid(m)) {
        for b in (0..graph.parts.len()).filter(|&b| b != a && rigid(b)) {
            // (Two that are both stuck are asked once.)
            if !stuck.contains(&b) || a < b {
                pairs.push([a, b]);
            }
        }
    }
    let mut boxed = |m: usize| backend.measure_bbox(solids[m]?).ok();
    pairs.retain(|pair| {
        let [Some(one), Some(other)] = pair.map(&mut boxed) else {
            return false;
        };
        (0..3).all(|k| one.min[k] < other.max[k] && other.min[k] < one.max[k])
    });
    let work = Work::default();
    let mut asked = pairs.into_iter().take_while(|_| work.is_left());
    asked.find_map(|[a, b]| {
        let both = [solids[a]?, solids[b]?];
        let (first, why) = never_apart(backend, both, coaxial.contains(a, b), &work)?;
        let (one, other) = if first { (a, b) } else { (b, a) };
        Some(Proof::Never {
            one: called(one),
            other: called(other),
            why,
        })
    })
}

/// Two bodies of one solid each that no motion takes apart, and whether the first is the first of [`Apart`].
/// `coaxial`: they have a seat in each other, and may share more on the way out of it.
fn never_apart(
    backend: &mut impl GeometryBackend,
    solids: [Handle; 2],
    coaxial: bool,
    work: &Work,
) -> Option<(bool, Apart)> {
    let mut meshes = Vec::new();
    for h in solids {
        meshes.push(backend.collision_mesh(h)?);
    }
    let look = |shared: f64| {
        let [one, other] = [0, 1].map(|i| Body::new(meshes[i].clone(), shared, work));
        apart::never(&one, &other)
    };
    let allowed = if coaxial {
        PRESS_FIT_ALLOWANCE
    } else {
        MOTION_CLEARANCE_ALLOWANCE
    };
    let found = look(allowed)?;
    // (Asked only now: they take longer.)
    for h in solids {
        if !backend.valid_single_solid(h).ok()? {
            return None;
        }
    }
    let shared = backend.common_volume(solids[0], solids[1]).ok()?;
    match shared {
        s if s <= 1e-6 => Some(found),
        // (What they share at their places they may share on the way.)
        s if s <= PRESS_FIT_ALLOWANCE => look(allowed + s),
        _ => None,
    }
}

/// Whether member `m` is made for this machine as one rigid body, and stands in it as it is made. (Nobody knows of a
/// bought part whether it bends, or comes in pieces; and the machine is not built in the place it stands in.)
fn is_rigid(design: &Design, graph: &AssemblyGraph, m: usize) -> bool {
    let shape = graph.parts[m].shape;
    let bends = graph
        .edges
        .iter()
        .filter(|e| e.a == m || e.b == m)
        .any(|e| {
            let kind = design.connectors.get(e.connector).map(|c| c.kind);
            kind.is_none_or(|k| {
                // (A screwed part stands in the view as all it sweeps in a turn.)
                matches!(
                    k,
                    ConnectorKind::Ball { .. }
                        | ConnectorKind::Hinge { .. }
                        | ConnectorKind::Peg { .. }
                        | ConnectorKind::Lock { .. }
                        | ConnectorKind::Ride { .. }
                        | ConnectorKind::Flexure { .. }
                        | ConnectorKind::Bayonet { .. }
                        | ConnectorKind::Screw { .. }
                )
            })
        });
    !(bends
        || design.is_reference(shape)
        || design.is_environment(shape)
        || design.printed_leaves.contains_key(&shape)
        || has_a_thread(design, graph, m))
}

/// Whether member `m` has a printed thread: the view that is checked has more material there than the part.
fn has_a_thread(design: &Design, graph: &AssemblyGraph, m: usize) -> bool {
    let part = graph.parts[m].shape;
    let mut threads = design.threads.iter();
    threads.any(|t| crate::joint::part_contains(design, part, t.shape))
}

/// A bolt with a place of its own that stands in a part which it does not hold: with its head, or with more of its
/// shank than a thread is deep.
fn bolt_in_a_part(
    design: &Design,
    graph: &AssemblyGraph,
    solved: &SolveResult,
    solids: &[Option<Handle>],
    backend: &mut impl GeometryBackend,
) -> Option<(String, usize)> {
    /// The core of a thread is at least so much of it wide.
    const CORE: f64 = 0.75;
    for bolt in spring_hardware(design, graph, solved, solids, backend) {
        let connector = design.connectors.get(bolt.connector)?;
        let located = crate::assembly::connector_is_located(design, connector);
        let part = connector
            .fastener()
            .and_then(|i| design.standard_parts.get(i));
        let (Some(part), Some(pose), Ok(body), true) = (part, bolt.pose, bolt.handle, located)
        else {
            continue;
        };
        let size = |of: &str| part.dimensions.get(of).map(|q| q.value);
        let Some((wide, long)) = size("nominal").zip(size("length")) else {
            continue;
        };
        let mut shank = |wide: f64| {
            let rod = backend.cylinder(wide, long).ok()?;
            crate::mechanism::place(backend, rod, &pose).ok()
        };
        let (Some(shank), Some(core)) = (shank(wide), shank(CORE * wide)) else {
            continue;
        };
        for (m, solid) in solids.iter().enumerate() {
            let Some(solid) = solid.filter(|_| !bolt.members.contains(&m)) else {
                continue;
            };
            let shared =
                |backend: &mut _, h| GeometryBackend::common_volume(backend, h, solid).ok();
            let whole = shared(backend, body);
            if whole.is_none_or(|v| v <= 2.0 * PRESS_FIT_ALLOWANCE) {
                continue;
            }
            let rest = [shared(backend, shank), shared(backend, core)];
            if let (Some(whole), [Some(shank), Some(core)]) = (whole, rest) {
                if whole - shank + core > 2.0 * PRESS_FIT_ALLOWANCE {
                    return Some((bolt.name, m));
                }
            }
        }
    }
    None
}
