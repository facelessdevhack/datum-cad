//! What can never go in, whatever the order and the way: the reason behind a "no order" that is more than
//! "none was found".
//!
//! A [`Proof`] rests on what was measured, or on a rule of the language, and never on what was tried. It adds
//! its sentence to an [`OrderOutcome::Blocked`], and changes nothing else of it.

use super::{
    InsertionOrder, JointMotion, LocatedGeom, OrderOutcome, SweepFrom, SweepSpec, TwistSpec,
};
use crate::assembly::{member_display_names, member_in_words, AssemblyGraph, SolveResult};
use crate::assembly_collision::{colliding_pair, spring_hardware, PRESS_FIT_ALLOWANCE};
use crate::diag::{Diagnostic, Severity};
use crate::discharge::Status;
use crate::geom::{placement_of, GeometryBackend, Handle};
use crate::ir::Design;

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
    /// Two bodies stand in the same place.
    Overlap { what: String, by: String },
    /// An error of a spring where it stands.
    Fault { code: String },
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
            Proof::Overlap { what, by } => {
                format!("{what} and {by} collide where they stand in the finished assembly")
            }
            Proof::Fault { code } => format!(
                "the spring itself is refused where it stands ({code}), in whatever order it is mounted"
            ),
        }
    }

    /// `detail` with the proof after it.
    pub(super) fn added_to(&self, detail: &str) -> String {
        format!("{detail}; proven: {}", self.said())
    }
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

/// `order`, with the proof that there is none where one is found: two bodies that collide where they stand.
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
    let mark = backend.arena_mark();
    let started = std::time::Instant::now();
    let found = of_the_bodies(design, graph, solved, &order.blocked, backend);
    let _ = backend.arena_truncate(mark);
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
    stuck: &[usize],
    backend: &mut impl GeometryBackend,
) -> Option<Proof> {
    let names = member_display_names(design, graph);
    let called = |m: usize| member_in_words(&names, m);
    if let Some([a, b]) = colliding_pair(design, graph, stuck, backend) {
        return Some(Proof::Overlap {
            what: called(a),
            by: called(b),
        });
    }
    let placed = crate::geom::lower_with_placements_with_warnings(design, backend).ok()?;
    let placed = placed.placements;
    let solids: Vec<Option<Handle>> = (graph.parts.iter())
        .map(|p| placement_of(&placed, p.shape))
        .collect();
    if let Some((bolt, m)) = bolt_in_a_part(design, graph, solved, &solids, backend) {
        return Some(Proof::Overlap {
            what: format!("`{bolt}`"),
            by: called(m),
        });
    }
    None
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
