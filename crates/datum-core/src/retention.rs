//! NEST RETENTION — proving a form-fit part cannot fall out (or turn) with real
//! geometry.
//!
//! A `nest(pocket, part)` locates a part (in-plane translation, tilt) but does NOT
//! hold it against lifting OUT of its pocket, nor — for a round pocket — against
//! spinning about its axis. The kernel-free DOF check ([`crate::assembly::loose_parts`])
//! therefore leaves such a part [`LooseReason::PendingRetention`] with explicit
//! [`RetentionClaim`]s. This module discharges them against the SOLVED geometry:
//!
//!  - **Lift.** The part must run into something on its way out while the finished pocket, with all else that
//!    is held without the part, still keeps it from going to the side, wherever its play there lets it be
//!    ([`nest`]). A way out that is certified, up or straight to the side, is a FAIL; everything between is
//!    INDETERMINATE. A dovetail's slide back out is asked the same.
//!  - **Spin.** It holds if the part is ROUND about that axis (turning it changes nothing), or if the pocket
//!    stops its turn as far as the part is lifted up to what holds it there.
//!
//! **Which parts count (no false pass).** For a nest ALL that its proof rests on, the pocket and the stop, must hold:
//!  - never a member that already overlaps the seated part beyond [`MOTION_CLEARANCE_ALLOWANCE`] as a stop (a
//!    modeled interference would otherwise read as "blocked" all along the way);
//!  - only a member that is the GROUND or still reaches ground through the connector graph with the
//!    claimant REMOVED (a cover bolted only to the part itself moves with it), and is itself
//!    constrained — a pending part has every claim of its own proven, and what is fixed to it stands
//!    only then. Without those that are not, the claim is asked again;
//!  - parts that only hold each other hold only where they do not leave as one: a stop that leaves the
//!    other way or across, and has a seat that the claimant presses it into (a rivet of two halves).
//!
//! **A track on its carriage.** A `rail_along`'s track that travels over a carriage holding without
//! it ([`travel`]) hangs on that carriage alone: the stop and the capture hold the two together,
//! so the track is retained only where the carriage's rigid body is (else INDETERMINATE).
//!
//! **An unproven blocker.** A blocker whose own claim is INDETERMINATE (a carriage whose stop
//! is not proven to hold it, a part that hangs on one) counts as no blocker, but the claim it
//! alone would hold is INDETERMINATE with it, not a FAIL: the fixpoint is run a second time with
//! every unproven measurement decided in the parts' favour, and only what no member of THAT set
//! blocks is loose. Two parts that only block each other and leave the same way are in neither set.
//!
//! **Lattice.** Every measurement is decided on [`Status`]; any unmeasured sample
//! (the dependency-free stub has no kernel, a near-boundary value, a failed
//! transform) taints the claim INDETERMINATE — never a pass. A claim with no
//! blocker that qualifies or may (above) and no taint is a confident FAIL → the part is loose
//! (`E0366`).
//! Every way is certified between its samples ([`slide_off`]).
//!
//! Determinism: members are scanned in member order, samples in a fixed order, the
//! fixpoint in member order; everything is a `Vec`.

use crate::assembly::{
    reach_avoiding, AssemblyEdge, AssemblyGraph, ClaimKind, LoosePart, LooseReason, LooseReport,
    RetentionClaim, SolveResult, Transform,
};
use crate::assembly_collision::PRESS_FIT_ALLOWANCE;
use crate::basis::Basis;
use crate::diag::Diagnostic;
use crate::discharge::{Status, NEAR_BOUNDARY_EPSILON};
use crate::geom::{
    lower_with_placements_with_warnings, placement_of, BBox, GeometryBackend, Handle,
};
use crate::insertion::MOTION_CLEARANCE_ALLOWANCE;
use crate::ir::{ConnectorKind as Kind, Design, ShapeId, ShapeKind};
use crate::mechanism::turning::{Between, Standing};
use crate::span::Span;
use std::collections::{BTreeMap, BTreeSet};

mod body;
mod bore;
mod cage;
mod follow;
mod groove;
mod link;
pub(crate) mod meshed;
pub use link::{test_links, test_links_on, LinkTest};
mod nest;
mod plan_view;
mod slid;
mod slide_off;
mod travel;
mod turns;
mod wall;
mod way_round;

use body::Body;
pub use slid::{Passes, Room, Slid};

/// The lift-off before the first sample (mm): moves the part off its pocket floor so
/// the seat contact itself is never read as a block.
const LIFT_EPSILON_MM: f64 = 0.05;
/// The extra travel beyond the assembly's extent along the lift axis (mm).
const CLEAR_MARGIN_MM: f64 = 1.0;

/// The verdict on one retention claim.
#[derive(Clone, Debug, PartialEq)]
pub struct ClaimResult {
    pub basis: Basis,
    /// The member the claim is about.
    pub member: usize,
    /// The claim itself.
    pub claim: RetentionClaim,
    /// Pass (retained), Fail (free — loose), Indeterminate (unmeasured).
    pub status: Status,
    /// The members found in the way (lift) / form-locking it (spin), in member
    /// order — whether or not they qualified.
    pub blockers: Vec<usize>,
    /// The blocker that holds it, where one does.
    pub holder: Option<usize>,
    /// Every member of the chosen set of stops.
    pub supports: Vec<usize>,
    /// What was measured on its way.
    pub slid: Slid,
    /// A human detail line.
    pub detail: String,
}

/// Every claim's verdict, in loose-report order.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct RetentionReport {
    /// One result per claim.
    pub results: Vec<ClaimResult>,
    /// Every `rest`'s contact proof, in edge order ([`rest_contact`]).
    pub rests: Vec<RestContact>,
    /// The screwed parts the retention view could not reduce to their turn core
    /// (`W0771`): never counted as a stop, and a claim they make or would hold is not
    /// proven (INDETERMINATE).
    pub untraced: Vec<crate::mechanism::UntracedTurn>,
}

/// How close (mm) a part only set down on a `rest` must come to its support: the contact
/// tolerance of the collision meshes.
pub const REST_CONTACT_MM: f64 = crate::collide::CONTACT_TOLERANCE_MM;

/// Whether a `rest` really sets its part DOWN on its support: a rest holds the part by its
/// weight only, and the locators' frames say nothing about where the solids are (a locator
/// drawn above the support's face leaves the part floating). The solved bodies must touch.
#[derive(Clone, Debug, PartialEq)]
pub struct RestContact {
    pub basis: Basis,
    /// The `rest` connector.
    pub connector: usize,
    /// The support's member.
    pub support: usize,
    /// The member set down on it.
    pub member: usize,
    /// That member's shape (for its loose entry).
    pub shape: crate::ir::ShapeId,
    /// Pass (it touches), Fail (a measured gap), Indeterminate (not measured).
    pub status: Status,
    /// The measured separation (mm).
    pub gap: Option<f64>,
    /// A human detail line.
    pub detail: String,
}

/// The raw measurement of one claim before the constrained-blocker fixpoint.
#[derive(Clone)]
struct Probe {
    member: usize,
    claim: RetentionClaim,
    /// Spin only: the part is axisymmetric about the axis (the claim holds outright).
    symmetric: bool,
    /// Members confidently in the way / form-locking.
    hits: Vec<usize>,
    /// What holds it: any one of these, and of that all parts, the one to name first. `None`: any of
    /// [`Self::hits`] by itself.
    ways: Option<Vec<Vec<usize>>>,
    /// The parts it was asked without: they do not hold it, whatever they do.
    without: Vec<usize>,
    /// The parts that stood so far (mm) from where they are drawn.
    moved: Vec<(usize, [f64; 3])>,
    /// Where others were moved: the part that stops it, and after how much (mm) it touches that as it is drawn.
    touches: Option<(usize, f64)>,
    /// Some measurement could not be made.
    tainted: bool,
    /// Why the claim is not proven although something is in the way (it is then tainted):
    /// the detail line of its INDETERMINATE verdict.
    unproven: Option<String>,
    /// A run-off claim's own detail when it holds (the stop, where, the capture), or why it
    /// holds outright (a closed path; its track's side names the carriage as what holds it).
    held: Option<String>,
    /// What was measured on the way.
    slid: Slid,
    /// The parts that were there at their modeled angle only.
    at_their_angle: Vec<crate::mechanism::UntracedTurn>,
    /// Of a claim that nothing holds: what a printed screw turns and may hold it all the same.
    may_be_held: Option<String>,
}

impl Probe {
    /// Nothing measured yet.
    fn new(member: usize, claim: &RetentionClaim) -> Probe {
        Probe {
            member,
            claim: *claim,
            symmetric: false,
            hits: Vec::new(),
            ways: None,
            without: Vec::new(),
            moved: Vec::new(),
            touches: None,
            tainted: false,
            unproven: None,
            held: None,
            slid: Slid::default(),
            at_their_angle: Vec::new(),
            may_be_held: None,
        }
    }

    /// The last of [`Self::ways`] of which `holds` says that every part does (the one its proof came to).
    fn held_by(&self, holds: impl Fn(usize) -> bool) -> Option<Vec<usize>> {
        let Some(ways) = &self.ways else {
            let hit = self.hits.iter().copied().find(|&b| holds(b));
            return hit.map(|b| vec![b]);
        };
        let whole = |way: &&Vec<usize>| way.iter().all(|&b| holds(b));
        ways.iter().rev().find(whole).cloned()
    }

    /// Asked for all that holds it together, and nothing was found.
    fn is_open(&self) -> bool {
        self.ways.as_ref().is_some_and(Vec::is_empty)
    }

    /// Of one claim that was asked with the others in some places: held where it is held in all of them. Of two bodies
    /// that move from place to place not every pair of places was looked at.
    fn in_all(places: Vec<Probe>, cluster: &[usize]) -> Option<Probe> {
        let ends = places.first().zip(places.last());
        let (first, last) = ends.map(|(a, b)| (a.moved.clone(), b.moved.clone()))?;
        let far = |p: &Probe| p.slid.held.unwrap_or(f64::INFINITY);
        let worst = places.iter().find(|p| p.is_open());
        let worst = worst.or(places.iter().max_by(|a, b| far(a).total_cmp(&far(b))));
        let mut worst = worst?.clone();
        let touches = places.iter().filter_map(|p| p.touches);
        worst.touches = touches.max_by(|a, b| a.1.total_cmp(&b.1));
        let mut way: Vec<usize> = Vec::new();
        for m in std::iter::once(&worst).chain(&places) {
            way.extend(m.ways.iter().flatten().flatten());
        }
        let moves = |m: &&usize| first.iter().zip(&last).any(|(a, b)| a.0 == **m && a != b);
        let bodies: BTreeSet<usize> = way.iter().filter(moves).map(|&m| cluster[m]).collect();
        let shown = !worst.is_open() && bodies.len() < 2;
        worst.ways = worst
            .ways
            .map(|_| if shown { vec![way] } else { Vec::new() });
        worst.moved = last;
        Some(worst)
    }
}

/// PROVE (or disprove) every [`LooseReason::PendingRetention`] claim in `loose`
/// against the solved geometry. Generic over any [`GeometryBackend`]; with the
/// stub every claim is `Indeterminate` (never a silent pass). See the module docs.
pub fn prove_retention(
    design: &Design,
    graph: &AssemblyGraph,
    _solved: &SolveResult,
    loose: &LooseReport,
    backend: &mut impl GeometryBackend,
) -> RetentionReport {
    let mut report = measured_retention(design, graph, _solved, loose, backend);
    let assume = |connector: usize, status: &mut Status, basis: &mut Basis, detail: &mut String| {
        if *status != Status::Indeterminate {
            return;
        }
        let Some(reason) = assumption(design, connector) else {
            return;
        };
        *status = Status::Pass;
        *basis = Basis::Assumed;
        *detail = format!("assumed because {reason}");
    };
    for r in &mut report.results {
        assume(
            r.claim.connector,
            &mut r.status,
            &mut r.basis,
            &mut r.detail,
        );
    }
    for r in &mut report.rests {
        assume(r.connector, &mut r.status, &mut r.basis, &mut r.detail);
    }
    if design.conditional_holds() {
        let support = report.support(design, graph);
        for r in &mut report.results {
            r.basis = r
                .basis
                .and(support.members[r.member])
                .and(support.members[r.claim.partner]);
            for &h in &r.supports {
                r.basis = r.basis.and(support.members[h]);
            }
        }
        for r in &mut report.rests {
            r.basis = r.basis.and(support.members[r.support]);
        }
    }
    report
}

impl Design {
    pub fn conditional_holds(&self) -> bool {
        !self.couples.is_empty()
            || self.mech_joints.iter().any(|m| {
                m.assumption.is_some() || matches!(m.kind, crate::ir::MechKind::Motions(_))
            })
    }
}

/// The basis of a member's path to ground and of any stops that hold it.
pub struct Support {
    pub members: Vec<Basis>,
    pub joints: Vec<Basis>,
}

impl Support {
    pub fn bodies(&self, parts: impl IntoIterator<Item = usize>) -> Basis {
        parts
            .into_iter()
            .filter_map(|m| self.members.get(m))
            .copied()
            .max()
            .unwrap_or_default()
    }

    /// The members whose positions the measurement reads.
    pub fn measurement(
        &self,
        design: &Design,
        graph: &AssemblyGraph,
        p: &crate::ir::ObligationPredicate,
    ) -> Basis {
        let member = |s| crate::assembly::member_of(design, graph, s);
        if let Some(spec) = p.metric.position().and_then(|i| design.positions.get(i.0)) {
            return self.bodies(
                spec.places
                    .iter()
                    .chain(&spec.point)
                    .filter_map(|&side| member(design.interfaces.get(side)?.face.shape)),
            );
        }
        if p.metric.is_physical() {
            return Basis::Proven;
        }
        self.bodies([p.a, p.b].into_iter().filter_map(member))
    }

    pub fn reaction(
        &self,
        design: &Design,
        graph: &AssemblyGraph,
        site: crate::spring_statics::StopSiteId,
    ) -> Basis {
        let Some(stop) = design.spring_stops.get(site.0) else {
            return self.overall();
        };
        let owner = |seat: crate::spring::PartFrame| {
            let shape = design.interfaces.get(seat.interface)?.face.shape;
            crate::assembly::member_of(design, graph, shape)
        };
        let (Some(a), Some(b)) = (owner(stop.support), owner(stop.hit)) else {
            return Basis::Proven;
        };
        let ends = design.spring_sites.iter().flat_map(|spring| {
            let crate::spring::SpringEnd::Located(first) = spring.a;
            [first, spring.b]
        });
        let loads = design.applied_loads.iter().map(|load| load.site);
        self.bodies(
            [a, b]
                .into_iter()
                .chain(ends.chain(loads).filter_map(owner)),
        )
    }

    pub fn connector(&self, graph: &AssemblyGraph, ci: usize) -> Basis {
        graph
            .edges
            .iter()
            .find(|e| e.connector == ci)
            .map_or(Basis::Proven, |e| self.members[e.a].and(self.members[e.b]))
    }

    pub fn laws<'a>(
        &self,
        design: &'a Design,
        graph: &AssemblyGraph,
        sweep: &'a crate::motion_check::Sweep,
    ) -> impl Iterator<Item = &'a crate::mechanism::couple::Couple> {
        crate::mechanism::couple::in_assembly(design, graph).filter(move |call| {
            [call.leader, call.follower]
                .iter()
                .any(|m| *m == sweep.driver() || sweep.moved_with.contains(&m.slot(design)))
        })
    }

    pub fn motion(
        &self,
        design: &Design,
        graph: &AssemblyGraph,
        sweep: &crate::motion_check::Sweep,
    ) -> Basis {
        if self.laws(design, graph, sweep).next().is_some() {
            return Basis::Assumed;
        }
        let member = |m| self.members.get(m).copied().unwrap_or_default();
        let mut basis = Basis::Proven;
        for e in &graph.edges {
            if let Some(j) = design.connectors[e.connector].kind.mech_joint() {
                if j == sweep.joint
                    || sweep
                        .moved_with
                        .iter()
                        .any(|&slot| design.motion_ref(slot).joint == j)
                {
                    basis = basis.and(self.joints[j]).and(member(e.a)).and(member(e.b));
                }
            }
        }
        let pairs = sweep
            .pairs
            .iter()
            .map(|p| (p.a, p.b))
            .chain(sweep.gaps.iter().map(|g| (g.a, g.b)));
        pairs.fold(basis, |b, (a, c)| b.and(member(a)).and(member(c)))
    }

    pub fn overall(&self) -> Basis {
        self.members
            .iter()
            .chain(&self.joints)
            .copied()
            .max()
            .unwrap_or_default()
    }
}

impl RetentionReport {
    pub fn support(&self, design: &Design, graph: &AssemblyGraph) -> Support {
        let mut joints = vec![Basis::Proven; design.mech_joints.len()];
        for e in &graph.edges {
            let kind = design.connectors[e.connector].kind;
            if let Some(j) = kind.mech_joint() {
                if matches!(kind, Kind::Motions { .. }) {
                    joints[j] = if assumption(design, e.connector).is_some() {
                        Basis::Assumed
                    } else {
                        Basis::Tested
                    };
                } else if assumption(design, e.connector).is_some()
                    && !self
                        .results
                        .iter()
                        .any(|r| r.claim.connector == e.connector)
                    && !self.rests.iter().any(|r| r.connector == e.connector)
                {
                    joints[j] = Basis::Assumed;
                }
            }
        }
        for call in crate::mechanism::couple::in_assembly(design, graph) {
            joints[call.follower.joint] = Basis::Assumed;
        }
        let claims = self.results.iter().map(|r| (r.claim.connector, r.basis));
        let rests = self.rests.iter().map(|r| (r.connector, r.basis));
        for (c, basis) in claims.chain(rests) {
            if let Some(j) = design
                .connectors
                .get(c)
                .and_then(|conn| conn.kind.mech_joint())
            {
                joints[j] = joints[j].and(basis);
            }
        }
        let n = graph.parts.len();
        let mut required = vec![Basis::Proven; n];
        if n == 0 || joints.iter().all(|b| *b == Basis::Proven) {
            return Support {
                members: required,
                joints,
            };
        }
        // A complete alternative may also connect two parts of a moving group.
        let mut fixed = vec![None; n];
        for level in [Basis::Proven, Basis::Tested, Basis::Assumed] {
            let group = connector_clusters(design, graph, |c| {
                c.removed_dof() == crate::ir::DofSet::ALL
                    && c.kind.mech_joint().is_none_or(|j| joints[j] <= level)
            });
            for m in 0..n {
                if group[m] == group[0] {
                    fixed[m].get_or_insert(level);
                }
            }
            for e in &graph.edges {
                if let Kind::Motions { joint, .. } = design.connectors[e.connector].kind {
                    if group[e.a] == group[e.b] {
                        joints[joint] = joints[joint].min(level);
                    }
                }
            }
        }
        let mut uses = vec![Vec::new(); n];
        for m in 1..n {
            if let Some(basis) = fixed[m] {
                required[m] = basis;
                continue;
            }
            let seen = reach_avoiding(graph, m);
            for e in graph.edges.iter().filter(|e| e.a == m || e.b == m) {
                let partner = if e.a == m { e.b } else { e.a };
                if seen[partner] {
                    uses[m].push(partner);
                    if let Some(j) = design.connectors[e.connector].kind.mech_joint() {
                        required[m] = required[m].and(joints[j]);
                    }
                }
            }
        }
        for r in &self.results {
            if fixed[r.member].is_none() {
                uses[r.member].push(r.claim.partner);
                uses[r.member].extend_from_slice(&r.supports);
                required[r.member] = required[r.member].and(r.basis);
            }
        }
        let mut members = required;
        for _ in 0..=2 * n {
            let mut changed = false;
            for m in 1..n {
                let basis = uses[m]
                    .iter()
                    .fold(members[m], |b, &other| b.and(members[other]));
                changed |= basis != members[m];
                members[m] = basis;
            }
            if !changed {
                break;
            }
        }
        Support { members, joints }
    }
}

pub fn assumption(design: &Design, connector: usize) -> Option<&str> {
    let j = design.connectors.get(connector)?.kind.mech_joint()?;
    design.mech_joints.get(j)?.assumption.as_deref()
}

fn measured_retention(
    design: &Design,
    graph: &AssemblyGraph,
    _solved: &SolveResult,
    loose: &LooseReport,
    backend: &mut impl GeometryBackend,
) -> RetentionReport {
    let pending: Vec<&LoosePart> = loose
        .loose
        .iter()
        .filter(|l| l.reason == LooseReason::PendingRetention)
        .collect();
    // Every `rest` (support member, member set down): its contact is proven whether or not
    // a claim is pending.
    let rest_edges: Vec<(usize, usize, usize)> = graph
        .edges
        .iter()
        .filter(|e| {
            design
                .connectors
                .get(e.connector)
                .is_some_and(|c| matches!(c.kind, crate::ir::ConnectorKind::Rest { .. }))
        })
        .map(|e| {
            // The part is the second operand; a ground part sets its support down instead.
            let (support, member) = if e.b == 0 { (e.b, e.a) } else { (e.a, e.b) };
            (e.connector, support, member)
        })
        .collect();
    if pending.is_empty() && rest_edges.is_empty() {
        return RetentionReport::default();
    }
    let shape_of = |m: usize| {
        graph
            .parts
            .get(m)
            .map(|p| p.shape)
            .unwrap_or(crate::ir::ShapeId(0))
    };
    let indeterminate_all = |why: &str| RetentionReport {
        results: pending
            .iter()
            .flat_map(|l| {
                l.claims.iter().map(move |c| ClaimResult {
                    basis: Basis::Proven,
                    member: l.member,
                    claim: *c,
                    status: Status::Indeterminate,
                    blockers: Vec::new(),
                    holder: None,
                    supports: Vec::new(),
                    slid: Slid::default(),
                    detail: why.to_string(),
                })
            })
            .collect(),
        rests: rest_edges
            .iter()
            .map(|&(connector, support, member)| RestContact {
                basis: Basis::Proven,
                connector,
                support,
                member,
                shape: shape_of(member),
                status: Status::Indeterminate,
                gap: None,
                detail: why.to_string(),
            })
            .collect(),
        untraced: Vec::new(),
    };
    let claims: Vec<Asked> = pending
        .iter()
        .flat_map(|l| {
            l.claims.iter().map(move |c| Asked {
                member: l.member,
                claim: *c,
                without: Vec::new(),
                moved: Vec::new(),
            })
        })
        .collect();
    let Measured {
        rests,
        untraced,
        mut probes,
    } = match measure_memoized(design, graph, _solved, &rest_edges, &claims, backend) {
        Ok(m) => m,
        Err(why) => return indeterminate_all(&why),
    };
    if pending.is_empty() {
        return RetentionReport {
            results: Vec::new(),
            rests,
            untraced,
        };
    }
    let n = graph.parts.len();

    // RIGID CLUSTERS: parts screwed / glued / attached together move as one body. A hub
    // or carriage (an `Axial` claim) moves with its own cluster and is captured only by its
    // joint partner's cluster (the fork that holds the pin, the legs and the head that
    // hold a slide) — never by a part that merely moves with the mechanism.
    let cluster = rigid_clusters(design, graph);

    // A part set down on a `rest` that it is not shown to touch (a hinged lid on a pivot plus a
    // floating rest) never holds anything: that its slide-off claims hold does not show where it is.
    // A part fixed to an unrested one is not shown where it stands either — unless that
    // body is fixed to ground, which is.
    let mut unrested = vec![false; n];
    let mut floating = vec![false; n];
    for r in rests.iter().filter(|r| r.status != Status::Pass) {
        if r.status == Status::Indeterminate && assumption(design, r.connector).is_some() {
            continue;
        }
        let Some(&c) = cluster.get(r.member) else {
            continue;
        };
        let grounded = cluster.first() == Some(&c);
        for m in 0..n {
            if m == r.member || (!grounded && cluster.get(m) == Some(&c)) {
                unrested[m] = true;
                floating[m] |= r.status == Status::Fail;
            }
        }
    }

    // Ground reachability with each claimant removed (a blocker must not depend on it).
    let reach_without: Vec<Vec<bool>> = (0..n).map(|m| reach_avoiding(graph, m)).collect();
    // A `rail_along`'s TRACK hangs on its carriage alone (its claim is made there only then): the
    // first member of the carriage's rigid body that is not held, which leaves the track unheld
    // with it, stopped and captured on that carriage or not.
    let unheld_carriage = |probe: &Probe, held: &[bool]| -> Option<usize> {
        let track = probe.claim.kind == ClaimKind::Travel
            && graph
                .edges
                .iter()
                .any(|e| e.connector == probe.claim.connector && e.a == probe.member);
        let body = *cluster.get(probe.claim.partner).filter(|_| track)?;
        // (A body fixed to ground holds whatever else its parts still owe.)
        if cluster.first() == Some(&body) {
            return None;
        }
        (0..n).find(|&m| cluster[m] == body && !held.get(m).copied().unwrap_or(false))
    };
    let counts_at_its_angle = |probe: &Probe, b: usize, held: &[bool]| {
        // An axial (travel) claim's hits are its partner's cluster by construction, and hold it
        // wherever that partner stands.
        if matches!(probe.claim.kind, ClaimKind::Axial | ClaimKind::Travel) {
            return b != probe.member && unheld_carriage(probe, held).is_none();
        }
        b != probe.member
            && held.get(b).copied().unwrap_or(false)
            && reach_without[probe.member].get(b).copied().unwrap_or(false)
    };
    // Whether part `b` counts for a claim, where the parts `held` are held: for certain (`proven`), or
    // because they are not shown to come off. A screwed part the view could not turn (W0771) is at its
    // modeled angle only: for certain it stops nothing, and nothing stops it.
    let counts = |probe: &Probe, b: usize, proven: bool, held: &[bool]| {
        let turns = |m: usize| probe.at_their_angle.iter().any(|u| u.member == m);
        !(proven && (turns(b) || turns(probe.member))) && counts_at_its_angle(probe, b, held)
    };
    let unrested_stop = |probe: &Probe, b: usize| {
        !matches!(probe.claim.kind, ClaimKind::Axial | ClaimKind::Travel) && unrested[b]
    };
    let nowhere = |proven: bool| if proven { &unrested } else { &floating };
    let flagged = |m: usize| loose.loose.iter().any(|l| l.member == m);
    let flagged: Vec<bool> = (0..n).map(flagged).collect();
    let is_loose = |m: usize| flagged[m] && !pending.iter().any(|l| l.member == m);
    let is_loose: Vec<bool> = (0..n).map(is_loose).collect();
    // The parts that part `m` is joined to. One without a claim of its own hangs on those that fix it: not
    // on one in a nest, but where there is nothing else (then a spring keeps it closed), nor on one that is
    // set down on it.
    let is_nest = |e: &AssemblyEdge| {
        let kind = design.connectors.get(e.connector).map(|c| c.kind);
        kind.is_none_or(|kind| matches!(kind, Kind::Nested | Kind::Dovetail { .. }))
    };
    let joined = |m: usize| -> Vec<usize> {
        let its = |e: &&AssemblyEdge| (e.a == m || e.b == m) && e.a < n && e.b < n;
        let nests = graph.edges.iter().filter(its).all(is_nest);
        let fixes = |e: &&AssemblyEdge| {
            let set_down = rest_edges.iter().find(|r| r.0 == e.connector);
            set_down.is_none_or(|r| r.2 == m) && (!is_nest(e) || nests)
        };
        let its = graph.edges.iter().filter(its);
        its.filter(|e| flagged[m] || fixes(e))
            .map(|e| e.a + e.b - m)
            .collect()
    };
    let joined: Vec<Vec<usize>> = (0..n).map(joined).collect();
    // What stands, from the parts `held` on: what is joined to one of them, where its own claims hold.
    let settle = |probes: &[Probe], proven: bool, held: &mut Vec<bool>, leans: Leans| {
        let probes: Vec<Probe> = (probes.iter().cloned())
            .map(|p| Probe {
                symmetric: p.symmetric
                    || (p.tainted && (!proven || assumption(design, p.claim.connector).is_some())),
                ..p
            })
            .collect();
        loop {
            let before = held.clone();
            let next = (0..n).filter(|&m| !held[m] && !nowhere(proven)[m] && !is_loose[m]);
            let next = next.filter(|&m| joined[m].iter().any(|&b| held[b]));
            let (open, fixed): (Vec<usize>, Vec<usize>) = next.partition(|&m| flagged[m]);
            fixed.into_iter().for_each(|m| held[m] = true);
            retention_fixpoint(&open, &probes, held, |p, b, held| {
                counts(p, b, proven, held) || leans(p, b)
            });
            if *held == before {
                return;
            }
        }
    };
    let along = |a: [f64; 3], b: [f64; 3]| (0..3).map(|k| a[k] * b[k]).sum::<f64>();
    // The bodies that go with part `b` along `axis`: those it is on a pin with, along that; and whether nothing else
    // lets them move.
    let goes_with = |b: usize, axis: [f64; 3]| {
        let (mut body, mut straight, mut k) = (vec![cluster[b]], true, 0);
        while let Some(&at) = body.get(k) {
            let its = pending.iter().filter(|l| cluster[l.member] == at);
            let its = its.flat_map(|l| &l.claims);
            for c in its.filter(|c| matches!(c.kind, ClaimKind::Axial | ClaimKind::Travel)) {
                let to = along(c.axis, axis);
                straight &= c.kind == ClaimKind::Axial && to.abs() > 1.0 - 1e-9;
                if !body.contains(&cluster[c.partner]) {
                    body.push(cluster[c.partner]);
                }
            }
            k += 1;
        }
        (body, straight)
    };
    // Whether part `b`, which only holds if the claimant does, stops it all the same: not where the two
    // leave as one, but where `b` (and what goes with it) leaves the other way or across it only, and has a
    // seat that the claimant presses it into.
    let presses = |p: &Probe, b: usize, proven: bool, seats: &[Probe]| {
        let (body, straight) = goes_with(b, p.claim.axis);
        let sits = |q: &Probe| {
            body.contains(&cluster[q.member]) && along(q.claim.axis, p.claim.axis) > -1e-9
        };
        match straight && p.claim.kind == ClaimKind::Lift {
            true => seats.iter().any(sits),
            false => !proven,
        }
    };
    let backend = std::cell::RefCell::new(backend);
    let measured = |asked: &[Asked]| {
        let backend = &mut **backend.borrow_mut();
        measure_memoized(design, graph, _solved, &rest_edges, asked, backend).map(|m| m.probes)
    };
    // Whether a claim holds with the parts `held` and with what else it may lean on.
    let holds = |p: &Probe, proven: bool, held: &[bool], leans: Leans| {
        let there = |b| counts(p, b, proven, held) || leans(p, b);
        (!proven && p.tainted) || p.held_by(there).is_some()
    };
    let asked = |p: &Probe, proven: bool, held: &[bool], leans: Leans| Asked {
        member: p.member,
        claim: p.claim,
        without: (0..n)
            .filter(|&b| b != p.member && reach_without[p.member][b])
            .filter(|&b| !counts(p, b, proven, held) && !leans(p, b))
            .collect(),
        moved: Vec::new(),
    };
    // (One that nothing holds as the machine is drawn is not asked again.)
    let some_way = |p: &Probe| p.ways.as_ref().is_some_and(|ways| !ways.is_empty());
    let some_way: Vec<bool> = probes.iter().map(some_way).collect();
    // From the parts `held` on, all that holds. A stop that does not count can hide one that does: a claim that
    // does not hold is asked again without all of them, with the others in all `places`.
    let grow =
        |probes: &mut [Probe], proven, held: &mut Vec<bool>, leans: Leans, places: Places| {
            // (Only one more part that holds changes what is asked.)
            for _ in 0..n + 2 {
                settle(probes, proven, held, leans);
                let again: Vec<(usize, Vec<Asked>)> = (probes.iter().enumerate())
                    .filter(|(k, p)| some_way[*k] && !holds(p, proven, held, leans))
                    .map(|(k, p)| (k, places(asked(p, proven, held, leans))))
                    .filter(|(k, asked)| !asked.last().is_none_or(|last| last.is_of(&probes[*k])))
                    .collect();
                if again.is_empty() {
                    break;
                }
                // (One that is not held where the others are at the end of their ways is not asked in the other places.)
                let ends = again.iter().flat_map(|a| a.1.last().cloned());
                let ends = measured(&ends.collect::<Vec<_>>())?;
                let first = |(a, end): (&(usize, Vec<Asked>), &Probe)| {
                    (
                        a.0,
                        a.1[if end.is_open() { a.1.len() - 1 } else { 0 }..].to_vec(),
                    )
                };
                let again: Vec<(usize, Vec<Asked>)> = again.iter().zip(&ends).map(first).collect();
                let all: Vec<Asked> = again.iter().flat_map(|a| a.1.clone()).collect();
                let mut all = measured(&all)?.into_iter();
                for (k, asked) in again {
                    let new: Vec<Probe> = all.by_ref().take(asked.len()).collect();
                    let Some(new) = Probe::in_all(new, &cluster) else {
                        continue;
                    };
                    let mut ways = probes[k].ways.take().unwrap_or_default();
                    ways.extend(new.ways.iter().flatten().cloned());
                    probes[k] = Probe {
                        ways: Some(ways),
                        ..new
                    };
                }
            }
            Ok::<(), String>(())
        };
    let alone: Leans = &|_, _| false;
    let as_drawn: Places = &|asked| vec![asked];
    // Parts that hold only if they all do: the most of them of which each is held by the others.
    let circle = |probes: &mut [Probe], proven: bool, held: &mut Vec<bool>| {
        let mut all: Vec<bool> = (0..n)
            .map(|m| !nowhere(proven)[m] && !is_loose[m])
            .collect();
        let open = (probes.iter().zip(&some_way))
            .filter(|(p, some_way)| **some_way && all[p.member] && !held[p.member]);
        let (lifts, turns): (Vec<_>, Vec<_>) = open
            .map(|(p, _)| p)
            .filter(|p| p.claim.kind == ClaimKind::Lift || !holds(p, proven, held, alone))
            .map(|p| asked(p, proven, held, alone))
            .partition(|asked| asked.claim.kind == ClaimKind::Lift);
        let as_one = |a: &Asked| {
            let mut all = lifts.iter();
            all.all(|b| along(a.claim.axis, b.claim.axis) > 1.0 - 1e-9)
        };
        if turns.is_empty() && lifts.iter().all(as_one) {
            return Ok(());
        }
        // How far each goes back into its seat.
        let back = |mut asked: Asked| {
            asked.claim.axis = asked.claim.axis.map(|a| -a);
            // (Asked as if something were moved: also where it touches.)
            asked.moved.push((asked.member, [0.0; 3]));
            asked
        };
        let seats: Vec<Asked> = lifts.into_iter().map(back).collect();
        let mut seats = if seats.is_empty() {
            Vec::new()
        } else {
            measured(&seats)?
        };
        seats.retain(|p| holds(p, proven, held, alone));
        // From where to where (mm, in the world) part `b` gets where the claimant `by` pushes it along `axis`, if
        // each claim lets its part `out` so far; `None`: not shown.
        let reaches = |probes: &[Probe], out: &[Out], by: usize, b: usize, axis: [f64; 3]| {
            let (body, straight) = goes_with(b, axis);
            let its = || {
                let its = probes.iter().zip(out);
                its.filter(|(q, _)| body.contains(&cluster[q.member]))
            };
            let on_pins = its().filter(|(q, _)| q.claim.kind == ClaimKind::Axial);
            let on_pins = on_pins.filter(|(q, _)| along(q.claim.axis, axis) > 0.0);
            let play: Option<f64> = on_pins.map(|(q, _)| q.slid.held).sum();
            let play = play.filter(|_| straight)?;
            let lifts =
                its().filter(|(q, _)| q.claim.kind == ClaimKind::Lift && held[q.claim.partner]);
            let ends = lifts.filter_map(|(q, out)| {
                let to = along(q.claim.axis, axis);
                if to > 1.0 - 1e-9 {
                    return Some((q, [out.most; 2]));
                }
                let of =
                    |p: &&Probe| (p.member, p.claim.connector) == (q.member, q.claim.connector);
                let back = -seats.iter().find(of)?.touches?.1;
                if to < 1e-9 - 1.0 {
                    return Some((q, [back; 2]));
                }
                // (Where the claimant itself stops it, no farther than until they touch.)
                let touch = out.touches.filter(|t| cluster[t.0] == cluster[by]);
                Some((q, [back, touch.map_or(out.most, |touch| touch.1)]))
            });
            // (Of two seats each lets it no farther than it does.)
            let (q, ends) =
                ends.min_by(|(_, a), (_, b)| (a[1] - a[0]).total_cmp(&(b[1] - b[0])))?;
            Some(ends.map(|end| [0, 1, 2].map(|k| end * q.claim.axis[k] + play * axis[k])))
        };
        let far = |[from, to]: &[[f64; 3]; 2]| {
            let d = [0, 1, 2].map(|k| to[k] - from[k]);
            along(d, d).sqrt()
        };
        let mut out = vec![Out::default(); probes.len()];
        let mut farther = 0;
        // (Each round but the last leaves a part out, or lets some get farther: that not more often than there are
        // parts in a row, then those are left out.)
        for _ in 0..2 * n + 3 {
            let mut now = probes.to_vec();
            let open = |p: &&mut Probe| proven && !held[p.member] && p.ways.is_some();
            for p in now.iter_mut().filter(open) {
                // (Where the others may get to, nothing was asked yet.)
                (p.ways, p.without) = (Some(Vec::new()), vec![p.member]);
            }
            let drawn = now.clone();
            let places = |mut asked: Asked| {
                if !proven {
                    return vec![asked];
                }
                let (home, axis) = (asked.claim.partner, asked.claim.axis);
                let mut ways = Vec::new();
                for b in (0..n).filter(|&b| b != asked.member && reach_without[asked.member][b]) {
                    let way = match (held[home], held[b]) {
                        (true, true) => continue,
                        (true, false) => reaches(&drawn, &out, asked.member, b, axis),
                        // In a pocket of a part that moves: what moves with that.
                        (false, _) => (cluster[b] == cluster[home]).then_some([[0.0; 3]; 2]),
                    };
                    match way.filter(|way| far(way) <= ACROSS_MM.0) {
                        Some(way) => ways.push((b, way)),
                        None => asked.without.push(b),
                    }
                }
                asked.without.sort_unstable();
                asked.without.dedup();
                ways.retain(|(b, way)| *way != [[0.0; 3]; 2] && !asked.without.contains(b));
                let most = ways.iter().map(|(_, way)| far(way)).fold(0.0, f64::max);
                let steps = (most / ACROSS_MM.1).ceil().max(0.0);
                let place = |k: usize| {
                    let part = if steps > 0.0 { k as f64 / steps } else { 0.0 };
                    let at = |[from, to]: [[f64; 3]; 2]| {
                        [0, 1, 2].map(|k| from[k] + part * (to[k] - from[k]))
                    };
                    Asked {
                        moved: ways.iter().map(|&(b, way)| (b, at(way))).collect(),
                        ..asked.clone()
                    }
                };
                (0..=steps as usize).map(place).collect()
            };
            let mut got = held.clone();
            let leans =
                |p: &Probe, b: usize| counts(p, b, proven, &all) && presses(p, b, proven, &seats);
            grow(&mut now, proven, &mut got, &leans, &places)?;
            let mut left_out: Vec<usize> = (0..n).filter(|&m| all[m] && !got[m]).collect();
            if left_out.is_empty() && proven {
                let lifts =
                    (now.iter().zip(&mut out)).filter(|(p, _)| p.claim.kind == ClaimKind::Lift);
                for (p, out) in lifts.filter(|(p, _)| got[p.member] && !held[p.member]) {
                    let most = p.slid.held.unwrap_or(f64::INFINITY);
                    let at = |touches: Option<(usize, f64)>| touches.map_or(0.0, |t| t.1);
                    if most > out.most || at(p.touches) > at(out.touches) + SAME_MM {
                        let most = out.most.max(most + SAME_MM);
                        *out = Out {
                            most,
                            touches: p.touches,
                        };
                        left_out.push(p.member);
                    }
                }
                farther += usize::from(!left_out.is_empty());
                if !left_out.is_empty() && farther <= n + 1 {
                    continue;
                }
            }
            if left_out.is_empty() {
                for (p, new) in probes.iter_mut().zip(now).filter(|(p, _)| got[p.member]) {
                    let mut ways = p.ways.take();
                    ways.iter_mut()
                        .for_each(|ways| ways.extend(new.ways.iter().flatten().cloned()));
                    *p = Probe { ways, ..new };
                }
                *held = got;
                break;
            }
            left_out.into_iter().for_each(|m| all[m] = false);
        }
        Ok::<(), String>(())
    };
    // Twice the same, each from the ground up: what holds for certain, and what is not shown to come off.
    // What is in neither is loose however the rest comes out; a part that is in the second one only holds
    // nothing, and does not leave what it stops free either: that claim is undecided with it.
    let mut held: Vec<bool> = (0..n).map(|m| m == 0).collect();
    let mut retained = Vec::new();
    for proven in [true, false] {
        // (Each round but the last finds one more part that holds.)
        for _ in 0..=n {
            let mut found = grow(&mut probes, proven, &mut held, alone, as_drawn);
            let before = held.clone();
            if found.is_ok() {
                found = circle(&mut probes, proven, &mut held);
            }
            if let Err(why) = found {
                return indeterminate_all(&why);
            }
            if held == before {
                break;
            }
        }
        if proven {
            retained = held.clone();
        }
    }
    let possible = held;

    let results = probes
        .iter()
        .map(|p| {
            let supports = p.held_by(|b| counts(p,b,true,&retained)).unwrap_or_default();
            let holding = supports.first().copied();
            // A part in the way that is not proven retained, but not loose either.
            let may = p.held_by(|b| counts(p, b, false, &possible)).unwrap_or_default();
            let unproven_stop = may.into_iter().find(|&b| !counts(p, b, true, &retained));
            let (status, detail) = if let (true, Some(why)) = (p.symmetric, &p.held) {
                (Status::Pass, why.clone())
            } else if p.symmetric {
                (
                    Status::Pass,
                    "axisymmetric about the nest axis — turning it changes nothing".to_string(),
                )
            } else if let (Some(_), Some(why)) = (holding, &p.held) {
                (Status::Pass, why.clone())
            } else if let Some(b) = holding {
                let what = match p.claim.kind {
                    ClaimKind::Lift => "retained by",
                    ClaimKind::Axial | ClaimKind::Travel => "stopped by",
                    ClaimKind::Spin => "form-locked against spin by",
                };
                (Status::Pass, format!("{what} part #{b}"))
            } else if let (Some(why), Some(c)) = (&p.held, unheld_carriage(p, &retained)) {
                // (Never a failure of the track's own: what is wrong is the carriage's to say.)
                (
                    Status::Indeterminate,
                    format!(
                        "{why}; but it hangs on that carriage, and part #{c} there is not proven held \
                         itself; not reported retained"
                    ),
                )
            } else if let Some(note) = p
                .hits
                .iter()
                .find(|&&b| counts_at_its_angle(p, b, &retained))
                .and_then(|&b| crate::mechanism::untraced_note(&p.at_their_angle, &[p.member, b]))
            {
                (
                    Status::Indeterminate,
                    format!("{note}, so it proves no stop at every angle; not reported retained"),
                )
            } else if let Some(&b) = p
                .hits
                .iter()
                .filter(|&&b| b != p.member && unrested_stop(p, b))
                .filter(|&&b| !floating[b] || unproven_stop.is_none())
                .min_by_key(|&&b| floating[b])
            {
                // Floating (E0786): it is not there, so it holds nothing. Unmeasured (W0786):
                // it may rest as modeled, so the claim is undecided, never a failure. A probe
                // that could not measure every sample may have missed a real stop: undecided.
                let status = if floating[b] && !p.tainted {
                    Status::Fail
                } else {
                    Status::Indeterminate
                };
                (
                    status,
                    format!(
                        "part #{b} is in the way, but its `rest` contact is not proven, so it is \
                         not shown where it stands and holds nothing"
                    ),
                )
            } else if let (true, Some(why)) = (p.tainted, &p.unproven) {
                (Status::Indeterminate, why.clone())
            } else if p.tainted {
                (
                    Status::Indeterminate,
                    "could not be confidently measured (no kernel, a near-boundary overlap, or \
                     an unbuildable probe); not reported retained"
                        .to_string(),
                )
            } else if let Some(b) = unproven_stop {
                (
                    Status::Indeterminate,
                    format!(
                        "part #{b} is in the way, but its own retention is not proven, so it is not \
                         shown to hold this one; not reported retained"
                    ),
                )
            } else if let Some(why) = &p.may_be_held {
                let why = format!("{why}: it is not shown to hold this one; not reported retained");
                (Status::Indeterminate, why)
            } else {
                let why = match p.claim.kind {
                    ClaimKind::Lift if p.hits.is_empty() => {
                        let why = "nothing blocks it from lifting out".to_string();
                        p.unproven.clone().unwrap_or(why)
                    }
                    ClaimKind::Lift => format!(
                        "only parts {} are in the way, and none of them is constrained \
                         independently of it",
                        list(&p.hits)
                    ),
                    ClaimKind::Spin => "it is free to spin in its nest (not axisymmetric, and \
                                         nothing constrained form-locks it)"
                        .to_string(),
                    ClaimKind::Axial if p.hits.is_empty() => {
                        p.unproven.clone().unwrap_or_else(|| slide_off::FREE.to_string())
                    }
                    ClaimKind::Axial => format!(
                        "only parts {} are in the way, and none of them is held independently \
                         of it",
                        list(&p.hits)
                    ),
                    ClaimKind::Travel => p.unproven.clone().unwrap_or_else(|| {
                        "nothing stops it from running off the end of its path this way".into()
                    }),
                };
                (Status::Fail, why)
            };
            ClaimResult {
                basis: Basis::Proven,
                member: p.member,
                claim: p.claim,
                status,
                blockers: p.hits.clone(),
                holder: holding.filter(|_| status == Status::Pass && !p.symmetric),
                supports: if p.symmetric { Vec::new() } else { supports },
                slid: p.slid.clone(),
                detail,
            }
        })
        .collect();
    RetentionReport {
        results,
        rests,
        untraced,
    }
}

/// A claim of a member, and how the others are when it is asked.
#[derive(Clone)]
struct Asked {
    member: usize,
    claim: RetentionClaim,
    /// The parts that shall not count for it, in member order.
    without: Vec<usize>,
    /// The parts that stand so far (mm, in the world) from where they are drawn.
    moved: Vec<(usize, [f64; 3])>,
}

impl Asked {
    fn is_of(&self, p: &Probe) -> bool {
        (self.member, self.claim) == (p.member, p.claim)
            && (&self.without, &self.moved) == (&p.without, &p.moved)
    }
}

/// How far (mm) a part that leaves across a claimant may get for its stop to be looked at, and how near to each other
/// it is looked at.
const ACROSS_MM: (f64, f64) = (4.0, 0.25);

/// Whether a part counts for a claim although it is not held yet.
type Leans<'a> = &'a dyn Fn(&Probe, usize) -> bool;

/// How far (mm) a claimant is let out by what holds it: at most, and into which part as it is drawn.
#[derive(Clone, Default)]
struct Out {
    most: f64,
    touches: Option<(usize, f64)>,
}

/// Two ways as long as each other (mm).
const SAME_MM: f64 = 1e-5;

/// The places of the others in which a claim is asked.
type Places<'a> = &'a dyn Fn(Asked) -> Vec<Asked>;

/// What [`prove_retention`] measures on the geometry: every `rest`'s contact, the screwed
/// parts the view could not turn, and each claim's probe (in claim order).
#[derive(Clone)]
struct Measured {
    rests: Vec<RestContact>,
    untraced: Vec<crate::mechanism::UntracedTurn>,
    probes: Vec<Probe>,
}

/// The last retention view measured on this thread: its design, graph and solve, the
/// backend type, and what was measured (`rests` / `untraced` in full, the probes of the
/// claims asked so far).
struct Memo {
    backend: &'static str,
    design: Design,
    graph: AssemblyGraph,
    solved: SolveResult,
    rests: Vec<RestContact>,
    untraced: Vec<crate::mechanism::UntracedTurn>,
    probes: Vec<Probe>,
}

thread_local! {
    static MEMO: std::cell::RefCell<Option<Memo>> = const { std::cell::RefCell::new(None) };
}

/// A thread's retention memo, handed to another thread ([`take_thread_memo`] /
/// [`adopt_thread_memo`]): the motion check's side lane measures the spring scene's
/// retention, and the thread that runs the assembly's own retention proofs reuses it. The
/// memo holds what was measured of a view, its graph and solve on a backend type — plain
/// values, the same whichever thread or backend instance measured them.
pub(crate) struct ThreadMemo(Memo);

/// This thread's retention memo, taken out (`None` when it has none).
pub(crate) fn take_thread_memo() -> Option<ThreadMemo> {
    MEMO.with(|memo| memo.borrow_mut().take()).map(ThreadMemo)
}

/// Make `memo` this thread's retention memo (in place of its own): the last retention view
/// measured for this thread, as if measured here.
pub(crate) fn adopt_thread_memo(memo: ThreadMemo) {
    MEMO.with(|slot| *slot.borrow_mut() = Some(memo.0));
}

/// [`measure`], memoized: a check run proves retention on the same retention view more
/// than once (the spring scene of the motion check, then the assembly's own proof, which
/// differ only in which claims are pending). Every measurement is a function of the view,
/// its graph and solve, the backend and the claim alone — never of the other claims or of
/// which parts are flagged — so a claim measured before is reused, and only the new ones
/// are measured. Results are exactly those of measuring again.
fn measure_memoized<B: GeometryBackend>(
    design: &Design,
    graph: &AssemblyGraph,
    solved: &SolveResult,
    rest_edges: &[(usize, usize, usize)],
    claims: &[Asked],
    backend: &mut B,
) -> Result<Measured, String> {
    let kind = std::any::type_name::<B>();
    let is_of = |m: &Memo| {
        m.backend == kind && m.graph == *graph && m.solved == *solved && m.design == *design
    };
    let known = |new: Option<Measured>| {
        MEMO.with(|memo| {
            let mut memo = memo.borrow_mut();
            if let Some(new) = new {
                match memo.as_mut().filter(|m| is_of(m)) {
                    Some(m) => m.probes.extend(new.probes),
                    None => {
                        *memo = Some(Memo {
                            backend: kind,
                            design: design.clone(),
                            graph: graph.clone(),
                            solved: solved.clone(),
                            rests: new.rests,
                            untraced: new.untraced,
                            probes: new.probes,
                        });
                    }
                }
            }
            let Some(m) = memo.as_ref().filter(|m| is_of(m)) else {
                return Err(claims.to_vec());
            };
            let found = |asked: &Asked| m.probes.iter().find(|p| asked.is_of(p));
            let new = claims.iter().filter(|asked| found(asked).is_none());
            let new: Vec<Asked> = new.cloned().collect();
            match new.is_empty() {
                true => Ok(Measured {
                    rests: m.rests.clone(),
                    untraced: m.untraced.clone(),
                    probes: claims.iter().filter_map(found).cloned().collect(),
                }),
                false => Err(new),
            }
        })
    };
    let missing = match known(None) {
        Ok(hit) => {
            if crate::ride_assembly::profiling() {
                let reused = claims.len();
                eprintln!("[assembly-profile]   retention: {reused} claims reused");
            }
            return Ok(hit);
        }
        Err(missing) => missing,
    };
    let new = measure(design, graph, solved, rest_edges, &missing, backend)?;
    // (Asked for once, so that nothing is missing now.)
    known(Some(new)).map_err(|_| "a claim was not measured".to_string())
}

/// How far the parts of a machine with gears get on the pins of its trains, as they stand in `solved`. `untraced`: those that
/// are not there at every angle.
pub(crate) fn rooms_in_trains(
    (design, graph, solved): (&Design, &AssemblyGraph, &SolveResult),
    (handles, untraced): (&[Option<Handle>], &[crate::mechanism::UntracedTurn]),
    backend: &mut impl GeometryBackend,
) -> meshed::Rooms {
    let loose = crate::assembly::loose_parts(design, graph, solved);
    let claims = loose.loose.iter();
    let claims = claims.flat_map(|l| l.claims.iter().map(move |c| (l.member, c)));
    let claims = meshed::claims(graph, claims);
    let boxed = |h: &Option<Handle>| h.and_then(|h| backend.measure_bbox(h).ok());
    let bboxes: Vec<Option<BBox>> = handles.iter().map(boxed).collect();
    let (cluster, guided) = (rigid_clusters(design, graph), BTreeMap::new());
    let scene = slide_off::Scene {
        design,
        graph,
        solved,
        handles,
        bboxes: &bboxes,
        untraced,
        cluster: &cluster,
        names: crate::assembly::member_display_names(design, graph),
        guided: &guided,
    };
    let mut shared = slide_off::AxialShared::of(&claims);
    meshed::trains(&scene, backend, &mut shared, &claims).rooms
}

/// Lower the view and measure every rest contact and every claim's probe (`Err`: the
/// geometry could not be built, the reason).
fn measure<B: GeometryBackend>(
    design: &Design,
    graph: &AssemblyGraph,
    _solved: &SolveResult,
    rest_edges: &[(usize, usize, usize)],
    claims: &[Asked],
    backend: &mut B,
) -> Result<Measured, String> {
    let n = graph.parts.len();
    let shape_of = |m: usize| {
        graph
            .parts
            .get(m)
            .map(|p| p.shape)
            .unwrap_or(crate::ir::ShapeId(0))
    };
    // A screwed part the view could not reduce to its turn core (W0771) stands at its
    // modeled angle: never a stop, and no claim of its own passes.
    let lowered = lower_with_placements_with_warnings(design, backend);
    let (mut placements, mut standing, untraced) = match lowered {
        Ok(l) => (l.placements, l.standing, l.untraced),
        Err(d) => {
            return Err(d
                .first()
                .map(|d| format!("geometry could not be built: {}", d.message))
                .unwrap_or_else(|| "geometry could not be built".into()));
        }
    };
    if !design.printed_leaves.is_empty() {
        let mut bend = |placements: &mut crate::geom::Placements| {
            crate::spring_pose::printed::apply_working_members(
                design, graph, _solved, placements, false, backend,
            )
        };
        let as_lowered = placements.clone();
        bend(&mut placements).map_err(|d| d.message)?;
        let mut wrong = None;
        standing.redraw(&as_lowered, &mut |own| wrong = bend(own).err());
        if let Some(d) = wrong {
            return Err(d.message);
        }
    }
    let handles: Vec<Option<Handle>> = graph
        .parts
        .iter()
        .map(|p| placement_of(&placements, p.shape))
        .collect();
    let bboxes: Vec<Option<BBox>> = handles
        .iter()
        .map(|h| h.and_then(|h| backend.measure_bbox(h).ok()))
        .collect();
    let mut rests: Vec<RestContact> = rest_edges
        .iter()
        .map(|&(connector, support, member)| {
            rest_contact(
                design,
                graph,
                backend,
                [support, member].map(|m| {
                    let other = support + member - m;
                    let placed = handles.get(m).copied().flatten();
                    standing.solid(m, [other; 2], placed).or(placed)
                }),
                (&untraced, &standing),
                connector,
                support,
                member,
                shape_of(member),
            )
        })
        .collect();
    confirm_rest_gaps(design, graph, backend, &mut rests);
    let cluster = rigid_clusters(design, graph);
    let in_trains = meshed::claims(graph, claims.iter().map(|c| (c.member, &c.claim)));
    let mut shared = slide_off::AxialShared::of(&in_trains);
    let names = crate::assembly::member_display_names(design, graph);
    // What turns with a printed screw stands to a claim between two that turn with it as it is drawn. The machine for each
    // claim, by its two members.
    let mut views: BTreeMap<[usize; 2], (Between, Vec<Option<BBox>>)> = BTreeMap::new();
    let asked = claims
        .iter()
        .map(|asked| [asked.member, asked.claim.partner]);
    for of in asked.collect::<BTreeSet<_>>() {
        let (at, on_the_view) = (
            (design, graph, _solved),
            (&handles[..], &untraced[..], &names[..]),
        );
        let view = standing.between(at, of, on_the_view, backend);
        let boxed = |h: &Option<Handle>| h.and_then(|h| backend.measure_bbox(h).ok());
        let bboxes = match standing.is_trivial() {
            true => bboxes.clone(),
            false => view.solids.iter().map(boxed).collect(),
        };
        views.insert(of, (view, bboxes));
    }
    let guided = BTreeMap::new();
    let scene_of = |of: [usize; 2]| slide_off::Scene {
        design,
        graph,
        solved: _solved,
        handles: &views[&of].0.solids,
        bboxes: &views[&of].1,
        untraced: &views[&of].0.at_their_angle,
        cluster: &cluster,
        names: names.clone(),
        guided: &guided,
    };
    // (What is not there at every angle may be in the way as it is drawn.)
    let drawn: Vec<Option<BBox>> = match standing.is_trivial() {
        true => bboxes.clone(),
        false => (standing.as_drawn(&handles).into_iter())
            .map(|h| backend.measure_bbox(h?).ok())
            .collect(),
    };
    let mut travel_shared = travel::TravelShared::default();
    let t_claims = std::time::Instant::now();
    let mut probes: Vec<Probe> = Vec::new();
    for asked in claims {
        let (member, claim, without) = (asked.member, &asked.claim, &asked.without);
        let t_claim = std::time::Instant::now();
        let scene = scene_of([member, claim.partner]);
        let (mut handles, mut bboxes) = (scene.handles.to_vec(), scene.bboxes.to_vec());
        let mut moved = asked.moved.clone();
        moved.retain(|(_, by)| *by != [0.0; 3]);
        for &(m, [x, y, z]) in &moved {
            handles[m] = handles[m].and_then(|h| backend.translate(h, x, y, z).ok());
            bboxes[m] = handles[m].and_then(|h| backend.measure_bbox(h).ok());
        }
        let mut elsewhere = slide_off::AxialShared::of(&in_trains);
        let (scene, shared) = match moved.is_empty() {
            true => (scene, &mut shared),
            false => (
                slide_off::Scene {
                    handles: &handles,
                    bboxes: &bboxes,
                    ..scene
                },
                &mut elsewhere,
            ),
        };
        let (handles, bboxes, untraced) = (scene.handles, scene.bboxes, scene.untraced);
        let mut probe = match claim.kind {
            ClaimKind::Axial => slide_off::probe_axial(&scene, backend, shared, member, claim),
            ClaimKind::Lift | ClaimKind::Spin => {
                let apart = reach_avoiding(graph, member);
                let mut own = scene.body(member);
                own.retain(|&m| m == member || !apart[m]);
                let theirs: Vec<usize> = (0..n)
                    .filter(|&m| apart[m] && m != member)
                    .filter(|m| without.binary_search(m).is_err() && !scene.is_untraced(*m))
                    .collect();
                let round = |m: usize| {
                    let pose = graph.parts.get(m).zip(_solved.placement(m));
                    pose.is_some_and(|(part, pose)| {
                        let home = pose.inverse();
                        let line = (home.apply(claim.point), home.apply_dir(claim.axis));
                        round_by_construction(design, graph, part.shape, line)
                    })
                };
                let nest = nest::Nest {
                    claim: (member, claim),
                    own: &own,
                    theirs: &theirs,
                    left_out: without,
                    round: &round,
                };
                nest::probe(&scene, backend, shared, &nest)
            }
            ClaimKind::Travel => {
                let theirs: Vec<usize> = (0..n)
                    .filter(|&m| {
                        cluster[m] == cluster[claim.partner] && cluster[m] != cluster[member]
                    })
                    .collect();
                let own: Vec<usize> = (0..n).filter(|&m| cluster[m] == cluster[member]).collect();
                travel::probe_travel(
                    design,
                    graph,
                    _solved,
                    backend,
                    (handles, bboxes),
                    (member, claim),
                    (&own, &theirs),
                    &mut travel_shared,
                    untraced,
                )
            }
        };
        // (Of those that are there at their modeled angle only, the ones that may be in its way.)
        let own = (0..n).filter(|&m| cluster[m] == cluster[member]);
        let own: Option<Vec<BBox>> = own.map(|m| bboxes[m]).collect();
        let own =
            own.map(|own| crate::insertion::box_union(&own, &(0..own.len()).collect::<Vec<_>>()));
        let near = |u: &crate::mechanism::UntracedTurn| {
            let (Some(own), Some(other)) = (own, drawn[u.member]) else {
                return true;
            };
            let size = (0..3).map(|k| own.max[k] - own.min[k]).sum::<f64>();
            let far = probe.slid.off.or(probe.slid.tested).unwrap_or(size);
            let [x, y, z] = probe.slid.aside.unwrap_or(claim.axis).map(|a| a * far);
            let there = crate::motion_check::moved_box(&own, &Transform::translation(x, y, z));
            boxes_overlap(&crate::insertion::box_union(&[own, there], &[0, 1]), &other)
        };
        let thinned = &views[&[member, claim.partner]].0.thinned;
        let turned = untraced.iter().filter(|u| !u.own).chain(thinned);
        probe.may_be_held = turned.filter(|u| near(u)).map(|u| u.note()).next();
        probe.at_their_angle = untraced.to_vec();
        (probe.without, probe.moved) = (without.clone(), asked.moved.clone());
        let stop = probe.ways.iter().flatten().flatten().next().copied();
        if let (Some(stop), Some(to), false) = (stop, probe.slid.held, asked.moved.is_empty()) {
            let own: Vec<usize> = (0..n).filter(|&m| cluster[m] == cluster[member]).collect();
            let at = slide_off::touches(&scene, backend, (&own, stop), claim.axis, (to, 20));
            probe.touches = Some((stop, at));
        }
        if t_claim.elapsed().as_secs_f64() > 1.0 {
            use std::sync::atomic::Ordering::Relaxed;
            crate::ride_assembly::note(
                &format!(
                    "  retention claim part #{member} {:?} (partner #{}, axis {:?}): hits {:?}, tainted {}; sweep kernel {} booleans {:.1} s, {} clear windows {:.1} s for {} samples, at rest {} booleans {:.1} s so far",
                    claim.kind,
                    claim.partner,
                    claim.axis,
                    probe.hits,
                    probe.tainted,
                    SWEEP_KERNEL.load(Relaxed),
                    SWEEP_KERNEL_MICROS.load(Relaxed) as f64 * 1e-6,
                    SWEEP_WINDOWS.load(Relaxed),
                    SWEEP_WINDOW_MICROS.load(Relaxed) as f64 * 1e-6,
                    SWEEP_WINDOW_SAMPLES.load(Relaxed),
                    REST_KERNEL.load(Relaxed),
                    REST_KERNEL_MICROS.load(Relaxed) as f64 * 1e-6
                ),
                t_claim,
            );
        }
        probes.push(probe);
    }
    if crate::ride_assembly::profiling() {
        use std::sync::atomic::Ordering::Relaxed;
        eprintln!(
            "[assembly-profile]   retention: {} claims measured: {:.3} s; so far sweep kernel {} booleans {:.1} s, {} clear windows {:.1} s for {} samples, at rest {} booleans {:.1} s",
            claims.len(),
            t_claims.elapsed().as_secs_f64(),
            SWEEP_KERNEL.load(Relaxed),
            SWEEP_KERNEL_MICROS.load(Relaxed) as f64 * 1e-6,
            SWEEP_WINDOWS.load(Relaxed),
            SWEEP_WINDOW_MICROS.load(Relaxed) as f64 * 1e-6,
            SWEEP_WINDOW_SAMPLES.load(Relaxed),
            REST_KERNEL.load(Relaxed),
            REST_KERNEL_MICROS.load(Relaxed) as f64 * 1e-6
        );
    }
    Ok(Measured {
        rests,
        untraced,
        probes,
    })
}

/// The deterministic constrained-blocker fixpoint: at most `retained.len()` rounds, in
/// member order, each admitting a pending member whose every probe holds (symmetric,
/// or blocked by a qualifying member). A member with NO probes proves nothing and is
/// never admitted — a vacuous `all()` would otherwise let it certify others as their
/// blocker while itself staying pending forever.
fn retention_fixpoint(
    pending: &[usize],
    probes: &[Probe],
    retained: &mut [bool],
    qualifies: impl Fn(&Probe, usize, &[bool]) -> bool,
) {
    for _ in 0..retained.len() {
        let mut changed = false;
        for &m in pending {
            if retained.get(m).copied().unwrap_or(true) {
                continue;
            }
            let mut mine = probes.iter().filter(|p| p.member == m).peekable();
            let all_hold = mine.peek().is_some()
                && mine.all(|p| p.symmetric || p.held_by(|b| qualifies(p, b, retained)).is_some());
            if all_hold {
                retained[m] = true;
                changed = true;
            }
        }
        if !changed {
            break;
        }
    }
}

/// Fold a [`RetentionReport`] into the loose report: a member whose every claim
/// PASSED is removed (it is constrained); a member with a FAILED claim becomes
/// [`LooseReason::Unretained`] (a nest's lift / spin) or [`LooseReason::SlidesOff`] (a
/// pivot's / slide's / rail's slide-off), by its first failed claim; anything else stays
/// pending (indeterminate).
pub fn apply_retention(loose: &mut LooseReport, report: &RetentionReport) {
    loose.loose.retain_mut(|lp| {
        if lp.reason != LooseReason::PendingRetention {
            return true;
        }
        let mine: Vec<&ClaimResult> = report
            .results
            .iter()
            .filter(|r| r.member == lp.member)
            .collect();
        if mine.is_empty() {
            return true;
        }
        if let Some(fail) = mine.iter().find(|r| r.status == Status::Fail) {
            lp.reason = if matches!(fail.claim.kind, ClaimKind::Axial | ClaimKind::Travel) {
                LooseReason::SlidesOff
            } else {
                LooseReason::Unretained
            };
            lp.detail = Some(fail.detail.clone());
            return true;
        }
        // Every claim passed: constrained, drop it; else it stays pending.
        !mine.iter().all(|r| r.status == Status::Pass)
    });
    // A part set down on a `rest` it does not touch is loose (nothing holds it where it is
    // drawn); one whose contact was not measured is not proven constrained (pending).
    for r in report.rests.iter().filter(|r| r.status != Status::Pass) {
        let detail = format!(
            "it is not shown to be set down on its `rest` support (part #{}): {}",
            r.support, r.detail
        );
        match loose.loose.iter_mut().find(|l| l.member == r.member) {
            Some(lp) => {
                if r.status == Status::Fail && lp.reason == LooseReason::PendingRetention {
                    lp.reason = LooseReason::ResidualFreedom;
                    lp.detail = Some(detail);
                }
            }
            None => loose.loose.push(LoosePart {
                member: r.member,
                shape: r.shape,
                reason: if r.status == Status::Fail {
                    LooseReason::ResidualFreedom
                } else {
                    LooseReason::PendingRetention
                },
                residual: crate::ir::DofSet::EMPTY,
                detail: Some(detail),
                claims: Vec::new(),
            }),
        }
    }
    loose.loose.sort_by_key(|l| l.member);
}

/// One `E0366` per FAILED claim, at its connector, naming the free motion in world
/// terms: a `nest`'s lift / spin claim says the part is not retained in its nest; a
/// pivot's / slide's / rail's slide-off claim says the part can slide off its pin / guide
/// along the axis and names that connector and its partner. Then one `E0786` per `rest` its
/// part is measured not to touch, one `W0786` per `rest` whose contact was not measured, and
/// one `W0771` per screwed part the retention view could not reduce to its turn core.
pub fn retention_diagnostics(design: &Design, report: &RetentionReport) -> Vec<Diagnostic> {
    let rest_span = |c: usize| {
        design
            .connectors
            .get(c)
            .map(|c| c.span)
            .unwrap_or(Span::new(0, 0))
    };
    let rests = report
        .rests
        .iter()
        .filter(|r| r.status != Status::Pass)
        .map(|r| {
            if r.status == Status::Fail {
                Diagnostic::error(
                    format!(
                    "this `rest` does not set part #{} down on part #{}: {}. A part only set down \
                     must touch what it rests on (within {}mm). Put the support's locator on the \
                     support's face (its +Z out of it) and the part's on the face it stands on",
                    r.member,
                    r.support,
                    r.detail,
                    crate::ir::format_value(REST_CONTACT_MM)
                ),
                    rest_span(r.connector),
                )
                .with_code("E0786")
            } else {
                Diagnostic::warning(
                    format!(
                        "the contact of this `rest` (part #{} on part #{}) is not proven: {}",
                        r.member, r.support, r.detail
                    ),
                    rest_span(r.connector),
                )
                .with_code("W0786")
            }
        });
    let claims: Vec<Diagnostic> = report
        .results
        .iter()
        .filter(|r| r.status == Status::Fail)
        .map(|r| {
            let conn = design.connectors.get(r.claim.connector);
            let span = conn.map(|c| c.span).unwrap_or(Span::new(0, 0));
            let [x, y, z] = r.claim.axis;
            let message = match r.claim.kind {
                ClaimKind::Axial => format!(
                    "part #{} can slide off its pin / guide: its `{}` with part #{} leaves it \
                     free to slide along ({x:.3}, {y:.3}, {z:.3}) — {}. Stop it on that side: a \
                     head, shoulder or collar on the pin / guide, or a member held independently \
                     of it (a cap fixed to the frame)",
                    r.member,
                    conn.map(|c| c.kind.name()).unwrap_or("joint"),
                    r.claim.partner,
                    r.detail
                ),
                ClaimKind::Travel => format!(
                    "part #{} can run off the end of its path: its `rail_along` with part #{} \
                     leaves it free to travel on along ({x:.3}, {y:.3}, {z:.3}) — {}. Stop it on \
                     that side before the carriage's frame leaves the path: an end wall or a stop \
                     on the track (mounted after the two are threaded together), or keep the path \
                     closed",
                    r.member, r.claim.partner, r.detail
                ),
                ClaimKind::Lift if r.slid.aside.is_some() => {
                    let [x, y, z] = r.slid.aside.unwrap_or_default();
                    format!(
                        "part #{} is not retained in its nest: it is free to move to the side along \
                         ({x:.3}, {y:.3}, {z:.3}) — {}. Give its pocket a wall on that side, or bond it \
                         with `glue(...)`",
                        r.member, r.detail
                    )
                }
                ClaimKind::Lift if crate::assembly::claim_is_dovetail(design, &r.claim) => format!(
                    "part #{} is not held in its dovetail: it slides back out along \
                     ({x:.3}, {y:.3}, {z:.3}) — {}. A dovetail holds everything but that slide: \
                     screw or bolt the two halves together (`screw(…)` / `bolt(…)`), or close \
                     something constrained over it",
                    r.member, r.detail
                ),
                ClaimKind::Lift | ClaimKind::Spin => {
                    let motion = if r.claim.kind == ClaimKind::Lift {
                        format!("lifting out along ({x:.3}, {y:.3}, {z:.3})")
                    } else {
                        format!("spinning about ({x:.3}, {y:.3}, {z:.3})")
                    };
                    format!(
                        "part #{} is not retained in its nest: it is free against {motion} — {}. \
                         Close something constrained over it (a bolted cover), or bond it with \
                         `glue(...)`",
                        r.member, r.detail
                    )
                }
            };
            Diagnostic::error(message, span).with_code("E0366")
        })
        .collect();
    let turns = report.untraced.iter().map(|u| u.warning(design));
    claims.into_iter().chain(rests).chain(turns).collect()
}

/// Whether member `m` is its REAL geometry in `design`: always outside an assembly view; on
/// one ([`crate::mechanism::retention_view`] / `check_view`) only when it is no screwed part
/// and holds no printed thread (the views thin / widen exactly those).
fn exact_in_view(design: &Design, graph: &AssemblyGraph, m: usize) -> bool {
    if !design.check_view {
        return true;
    }
    if crate::mechanism::screwed_members(design, graph)
        .iter()
        .any(|&(member, _, _)| member == m)
    {
        return false;
    }
    let Some(part) = graph.parts.get(m) else {
        return false;
    };
    let mut seen = vec![false; design.shapes.len()];
    let mut stack = vec![part.shape];
    while let Some(id) = stack.pop() {
        let Some(slot) = seen.get_mut(id.0) else {
            return false;
        };
        if *slot {
            continue;
        }
        *slot = true;
        if design.threads.iter().any(|t| t.shape == id) {
            return false;
        }
        if let Some(s) = design.shapes.get(id.0) {
            stack.extend(s.inputs.iter().copied());
        }
    }
    true
}

/// The contact proof of one `rest` ([`RestContact`]): the kernel SEPARATION of the solved
/// support and part. Within [`REST_CONTACT_MM`] it touches (on a subset view the real parts
/// are closer still) — unless one of them is a screwed part the view could not turn
/// (`W0771`, `untraced`): it is measured at its modeled angle only, and at another angle it
/// may float, so that contact is indeterminate. A larger gap is a FAIL when both are their
/// real geometry, else indeterminate (the view may have thinned what touches); unmeasured is
/// indeterminate.
#[allow(clippy::too_many_arguments)]
fn rest_contact(
    design: &Design,
    graph: &AssemblyGraph,
    backend: &mut impl GeometryBackend,
    both: [Option<Handle>; 2],
    (untraced, standing): (&[crate::mechanism::UntracedTurn], &Standing),
    connector: usize,
    support: usize,
    member: usize,
    shape: crate::ir::ShapeId,
) -> RestContact {
    let mut out = RestContact {
        basis: Basis::Proven,
        connector,
        support,
        member,
        shape,
        status: Status::Indeterminate,
        gap: None,
        detail: String::new(),
    };
    let [Some(a), Some(b)] = both else {
        out.detail = "a part could not be built, so the contact was not measured".into();
        return out;
    };
    let gap = match backend.separation(a, b) {
        Ok(g) if g.is_finite() => g.max(0.0),
        Ok(_) => {
            out.detail = "the separation measured is not finite".into();
            return out;
        }
        Err(e) => {
            out.detail = format!("the separation could not be measured: {}", e.message);
            return out;
        }
    };
    out.gap = Some(gap);
    let shown = crate::ir::format_value(round4(gap));
    let at_its_angle = standing.note(untraced, [support, member]);
    let is_real = |m: usize| {
        exact_in_view(design, graph, m)
            && !(standing.turns.is_round(m) && standing.turns.are_apart([support; 2], [member; 2]))
    };
    if let (true, Some(note)) = (gap <= REST_CONTACT_MM, &at_its_angle) {
        out.detail =
            format!("a {shown}mm gap, but {note}, so it is not shown to touch at every angle");
    } else if gap <= REST_CONTACT_MM {
        out.status = Status::Pass;
        out.detail = format!("it touches its support (gap {shown}mm)");
    } else if is_real(support) && is_real(member) {
        out.status = Status::Fail;
        out.detail = format!("it floats {shown}mm away from its support (measured separation)");
    } else {
        out.detail = format!(
            "a {shown}mm gap on the check geometry, which thins printed threads and screwed parts \
             — the real parts may touch"
        );
    }
    out
}

/// A gap measured on the SUBSET view (the retention view thins printed threads and screwed
/// parts) proves nothing about the real parts: measure those rests again on the SUPERSET
/// check view ([`crate::mechanism::check_view`] — threads at their major cylinders, screwed
/// parts as their turn envelopes); a gap there is a real gap at least as large (FAIL). Built
/// only when such a rest exists; otherwise the rest stays indeterminate.
fn confirm_rest_gaps(
    design: &Design,
    graph: &AssemblyGraph,
    backend: &mut impl GeometryBackend,
    rests: &mut [RestContact],
) {
    let unsure = |r: &RestContact| {
        r.status == Status::Indeterminate && r.gap.is_some_and(|g| g > REST_CONTACT_MM)
    };
    if !design.view_subset || !rests.iter().any(unsure) {
        return;
    }
    let sup = crate::mechanism::check_view(design);
    let Ok(lowered) = lower_with_placements_with_warnings(&sup, backend) else {
        return;
    };
    let placements = lowered.placements;
    let handle = |m: usize, other: usize| {
        let part = graph.parts.get(m)?;
        let placed = placement_of(&placements, part.shape);
        lowered.standing.solid(m, [other; 2], placed)
    };
    for r in rests.iter_mut().filter(|r| unsure(r)) {
        // A screwed part the view could not grow to its turn envelope (W0771) is no
        // superset there: its gap proves nothing about the real one.
        if (lowered
            .standing
            .note(&lowered.untraced, [r.support, r.member]))
        .is_some()
        {
            continue;
        }
        let (Some(a), Some(b)) = (handle(r.support, r.member), handle(r.member, r.support)) else {
            continue;
        };
        if let Ok(g) = backend.separation(a, b) {
            if g.is_finite() && g > REST_CONTACT_MM {
                r.status = Status::Fail;
                r.gap = Some(g);
                r.detail = format!(
                    "it floats {}mm away from its support (measured separation on geometry that \
                     only grows printed threads and screwed parts: the real gap is no smaller)",
                    crate::ir::format_value(round4(g))
                );
            }
        }
    }
}

/// `v` rounded to 4 decimals (display only).
fn round4(v: f64) -> f64 {
    (v * 1e4).round() / 1e4
}

/// The members joined by RIGID connectors (a printed screw, a bond, an attached reference,
/// a bolt, a panel mount, a locked bayonet / peg / collar) as cluster ids (the smallest
/// member of each cluster). Deterministic union-find in member order.
pub fn rigid_clusters(design: &Design, graph: &AssemblyGraph) -> Vec<usize> {
    rigid_clusters_where(design, graph, |_| true)
}

pub(crate) fn rigid_clusters_present(
    design: &Design,
    graph: &AssemblyGraph,
    present: &[bool],
) -> Vec<usize> {
    rigid_clusters_where(design, graph, |e| present[e.a] && present[e.b])
}

pub(crate) fn rigid_clusters_where(
    design: &Design,
    graph: &AssemblyGraph,
    edge_is_present: impl Fn(&crate::assembly::AssemblyEdge) -> bool,
) -> Vec<usize> {
    connector_clusters_where(design, graph, edge_is_present, |c| is_rigid(c.kind))
}

/// Whether a connector of this kind is rigid ([`rigid_clusters`]).
pub(crate) fn is_rigid(kind: crate::ir::ConnectorKind) -> bool {
    use crate::ir::ConnectorKind as K;
    if matches!(kind, K::Motions { .. }) {
        return kind.table().motions().is_empty();
    }
    matches!(
        kind,
        K::Screw { .. }
            | K::Glued
            | K::Attach
            | K::Bolted { .. }
            | K::BoltedWithWasher { .. }
            | K::PanelMount
            | K::Bayonet { .. }
            | K::Peg { .. }
            | K::Lock { .. }
    )
}

/// Conservative six-DOF paths for transferring preload between members.
pub(crate) fn bilateral_clusters(design: &Design, graph: &AssemblyGraph) -> Vec<usize> {
    use crate::ir::DofSet;
    connector_clusters(design, graph, |c| {
        c.removed_dof() == DofSet::ALL
            && c.intended_free == DofSet::EMPTY
            && c.kind.ride().is_none()
    })
}

pub(crate) fn connector_clusters(
    design: &Design,
    graph: &AssemblyGraph,
    includes: impl Fn(&crate::ir::Connector) -> bool,
) -> Vec<usize> {
    connector_clusters_where(design, graph, |_| true, includes)
}

fn connector_clusters_where(
    design: &Design,
    graph: &AssemblyGraph,
    edge_is_present: impl Fn(&crate::assembly::AssemblyEdge) -> bool,
    includes: impl Fn(&crate::ir::Connector) -> bool,
) -> Vec<usize> {
    let n = graph.parts.len();
    let mut parent: Vec<usize> = (0..n).collect();
    fn find(p: &mut [usize], mut x: usize) -> usize {
        while p[x] != x {
            p[x] = p[p[x]];
            x = p[x];
        }
        x
    }
    for e in graph.edges.iter().filter(|e| edge_is_present(e)) {
        let rigid = design.connectors.get(e.connector).is_some_and(&includes);
        if rigid && e.a < n && e.b < n {
            let (ra, rb) = (find(&mut parent, e.a), find(&mut parent, e.b));
            let (lo, hi) = (ra.min(rb), ra.max(rb));
            parent[hi] = lo;
        }
    }
    (0..n).map(|m| find(&mut parent, m)).collect()
}

/// Finished slide or rail engagement in both directions, for axial mounting: the guide in
/// the carriage's bore ([`bore::Rod`]), else — a `rail` only, whose carriage cannot
/// turn — its tenon captured in a groove ([`groove_engagement`]).
///
/// Read from the connector's own two parts only: while the machine is put together the other
/// parts of a guide may not be in yet, and what they would hold is not held.
pub(crate) fn finished_guide_engagement(
    design: &Design,
    graph: &AssemblyGraph,
    solved: &SolveResult,
    backend: &mut impl GeometryBackend,
    (handles, bounds): (&[Option<Handle>], &[Option<BBox>]),
    connector: usize,
) -> Option<(f64, f64)> {
    let e = graph.edges.iter().find(|e| e.connector == connector)?;
    let guide = Body::of([e.a], handles, bounds)?;
    let carriage = Body::of([e.b], handles, bounds)?;
    let both = (&guide, &carriage);
    bore::Rod::of_joint(design, graph, solved, backend, bounds, connector, both)
        .and_then(|rod| rod.reach_in_bore())
        .or_else(|| groove_engagement(design, graph, solved, backend, bounds, connector, both))
}

/// Radial rays per section of [`groove_engagement`] (from a candidate centre, and from the
/// rail's axis to find the candidates).
const GROOVE_RAYS: usize = 64;
/// How far past a boundary crossing (mm, along the ray) [`groove_engagement`] takes its
/// points: a wall point that far INTO the guide, a spoke ending that far short of the
/// carriage's boundary (the accepted geometry tolerance).
const GROOVE_MARGIN_MM: f64 = 1e-3;
/// How far inside the carriage (mm, at most) a candidate centre lies from the boundary
/// crossing it was found at.
const GROOVE_CENTRE_DEPTH_MM: f64 = 0.05;
/// Candidate centres [`groove_engagement`] tries per connector at most.
const GROOVE_CANDIDATES: usize = 48;
/// Candidate centres measured per batch of kernel queries (the first that proves a
/// capture ends the search).
const GROOVE_BATCH: usize = 8;
/// The section stations, as fractions of the axial overlap of the guide's and the
/// carriage's boxes, in the order they are tried.
const GROOVE_STATIONS: [f64; 7] = [0.5, 0.25, 0.75, 0.125, 0.375, 0.625, 0.875];

/// The ENGAGEMENT of rail connector `ci`'s carriage in a GROOVE of its guide in the FINISHED
/// (solved) geometry — the carriage's tenon captured in the guide's section (a T-slot, a
/// dovetail, a keyhole groove with a neck narrower than its round tenon): how far (mm) the
/// carriage may move `(against, along)` the rail frame's `+Z` before it can leave the
/// groove sideways. A `rail` only (any other connector: `None`): the capture is proven
/// against sideways TRANSLATION, and only a rail's carriage is kept from turning. Measured, never declared: the interfaces' diameters and the rail
/// frame's place across the axis are not used (a frame on the carriage's own axis, mm away
/// from its tenon, is fine).
///
/// - SECTION: in a plane normal to the axis, at a station inside the axial overlap of the
///   two members' boxes ([`GROOVE_STATIONS`]), a centre `P` in the carriage and outside the
///   guide (classified by the kernel): the rail's axis point, then points just inside the
///   carriage where [`GROOVE_RAYS`] radial rays from the axis leave the carriage toward the
///   guide (those with clearance first), at most [`GROOVE_CANDIDATES`] per connector. From
///   `P`, [`GROOVE_RAYS`] exact radial rays give the carriage's SPOKES (its material from
///   `P` out to the first crossing) and the guide's WALL points (just past its first
///   crossing), each [`GROOVE_MARGIN_MM`] inside the material; a ray whose crossings do not
///   pair up gives no wall and an empty spoke.
/// - CAPTURE: [`groove::capture`] — a closed chain of translations at which some carriage
///   point overlaps some wall point, winding around the pose: every sideways path of the
///   carriage collides. A neck is crossed only by two carriage points as far apart as the
///   neck's two wall points; a groove open wider than its tenon never closes.
/// - LENGTH: exact rays along the axis through every point of the certificate (its wall
///   points; the carriage spoke segments it uses, sampled at most [`groove::SAMPLE_MM`]
///   apart): the guide's stretch around the station where all its wall points are
///   material, and the carriage's points must be material around the station too. The
///   carriage is captured while its CERTIFIED section — the station's, the only one whose
///   spokes are known to be continuous material — still faces that stretch of walls: the
///   one range of relative positions around the solved pose (one certificate — its chain
///   holds at every position in that range, so no sideways path exists before the range
///   ends; the carriage's other sections, known only at the sampled points, are never
///   credited, and two certificates' ranges are never joined, a carriage could change
///   chains on the way). Every station and candidate within the budget is measured; each
///   direction takes the farthest bound any one certificate proves.
///
/// `None` when it cannot be measured (no kernel rays or classifier, a box unknown, no
/// certificate at any station within the candidate budget). Every point it relies on is
/// exact material: the carriage's spokes in the station's section, the guide's wall
/// points along the axis.
fn groove_engagement(
    design: &Design,
    graph: &AssemblyGraph,
    solved: &SolveResult,
    backend: &mut impl GeometryBackend,
    bboxes: &[Option<BBox>],
    ci: usize,
    bodies: (&Body, &Body),
) -> Option<(f64, f64)> {
    let t0 = std::time::Instant::now();
    let mut tried = 0;
    let r = groove_search(
        design,
        graph,
        solved,
        backend,
        (bboxes, ci),
        bodies,
        &mut tried,
    );
    if crate::ride_assembly::profiling() {
        eprintln!(
            "[assembly-profile]   retention groove of connector {ci}: {r:?} after {tried} centre(s), {:.3} s",
            t0.elapsed().as_secs_f64()
        );
    }
    r
}

/// [`groove_engagement`]'s search; `tried` counts the candidate centres measured. The
/// budget [`GROOVE_CANDIDATES`] is shared out among the stations by candidate rank (round
/// robin: every station's first candidates before any station's later ones), every
/// candidate within it is measured, and each direction takes the largest bound among the
/// certificates found: each certificate alone proves its range, and a move in one
/// direction only needs one chain holding along its own path (the two directions' bounds
/// may come from different certificates; one direction's range is never joined from two).
/// A kernel failure ends the search with what was proven before it.
fn groove_search(
    design: &Design,
    graph: &AssemblyGraph,
    solved: &SolveResult,
    backend: &mut impl GeometryBackend,
    (bboxes, ci): (&[Option<BBox>], usize),
    (guide, carriage): (&Body, &Body),
    tried: &mut usize,
) -> Option<(f64, f64)> {
    let conn = design.connectors.get(ci)?;
    // The certificate holds against in-plane TRANSLATION only: a keyed `rail` has no spin,
    // a `slide` (a pivot) turns freely — a flat tenon turned a quarter turn may leave
    // through the neck it spans unturned.
    if !matches!(conn.kind, crate::ir::ConnectorKind::Rail { .. }) {
        return None;
    }
    let e = graph.edges.iter().find(|e| e.connector == ci)?;
    let wa = crate::assembly::world_interface_frame(design, graph, solved, conn.a, e.a)?;
    let gb = bboxes.get(e.a).copied().flatten()?;
    let cb = bboxes.get(e.b).copied().flatten()?;
    let (z, x, y, o) = (
        wa.z_axis(),
        wa.apply_dir([1.0, 0.0, 0.0]),
        wa.apply_dir([0.0, 1.0, 0.0]),
        wa.trans,
    );
    let oz = o[0] * z[0] + o[1] * z[1] + o[2] * z[2];
    let (mut lo, mut hi) = (f64::INFINITY, f64::NEG_INFINITY);
    for b in bboxes.iter().flatten() {
        let (a, c) = project(b, z);
        lo = lo.min(a);
        hi = hi.max(c);
    }
    // Axial positions are measured from the frame's origin; the axial rays start at `u0`,
    // outside every solid.
    let u0 = lo - oz - 1.0;
    let len = hi - lo + 2.0;
    // Where along the axis the two lie beside each other.
    let ((g0, g1), (c0, c1)) = (project(&gb, z), project(&cb, z));
    let (s0, s1) = (g0.max(c0) - oz, g1.min(c1) - oz);
    if !(u0.is_finite() && len.is_finite() && len > 0.0 && s1 > s0) {
        return None;
    }
    let planes = GROOVE_STATIONS.map(|f| s0 + f * (s1 - s0));
    // The world point at axial position `u`, `(a, b)` across the axis.
    let at = |u: f64, p: [f64; 2]| -> [f64; 3] {
        std::array::from_fn(|i| o[i] + z[i] * u + x[i] * p[0] + y[i] * p[1])
    };
    let dirs: Vec<[f64; 2]> = (0..GROOVE_RAYS)
        .map(|k| {
            let (s, c) = (std::f64::consts::TAU * k as f64 / GROOVE_RAYS as f64).sin_cos();
            [c, s]
        })
        .collect();
    let fan = |u: f64, p: [f64; 2]| -> Vec<[f64; 6]> {
        let q = at(u, p);
        dirs.iter()
            .map(|d| {
                let v: [f64; 3] = std::array::from_fn(|i| x[i] * d[0] + y[i] * d[1]);
                [q[0], q[1], q[2], v[0], v[1], v[2]]
            })
            .collect()
    };
    // Every station's candidates first, then the budget shared out among them.
    type Station = (f64, Vec<[f64; 2]>);
    let mut stations: Vec<Station> = Vec::with_capacity(planes.len());
    let mut spent = 0;
    for u in planes {
        // Candidate centres: the axis point, then just inside the carriage where a ray from
        // the axis leaves it with the guide next (with clearance first, then in contact).
        let seeds = fan(u, [0.0, 0.0]);
        let (Some(carriage_hits), Some(guide_hits)) = (
            carriage.hits(backend, &seeds, &mut spent),
            guide.hits(backend, &seeds, &mut spent),
        ) else {
            break;
        };
        if carriage_hits.len() != GROOVE_RAYS || guide_hits.len() != GROOVE_RAYS {
            break;
        }
        let (mut clear, mut touching) = (vec![[0.0, 0.0]], Vec::new());
        for k in 0..GROOVE_RAYS {
            let c = carriage_hits[k].as_deref().unwrap_or_default();
            let g = guide_hits[k].as_deref().unwrap_or_default();
            let starts_inside = c.len() % 2 == 1;
            let mut bounds = if starts_inside { vec![0.0] } else { Vec::new() };
            bounds.extend(c.iter().copied());
            for iv in bounds.as_chunks::<2>().0 {
                let (a, b) = (iv[0], iv[1]);
                let Some(&next) = g.iter().find(|&&t| t >= b - 1e-9) else {
                    continue;
                };
                let p = scale2(dirs[k], b - GROOVE_CENTRE_DEPTH_MM.min(0.5 * (b - a)));
                if next - b > 1e-6 {
                    clear.push(p);
                } else {
                    touching.push(p);
                }
            }
        }
        let mut cands: Vec<[f64; 2]> = Vec::new();
        for p in clear.into_iter().chain(touching) {
            if !cands
                .iter()
                .any(|c| (c[0] - p[0]).hypot(c[1] - p[1]) < GROOVE_CENTRE_DEPTH_MM)
            {
                cands.push(p);
            }
        }
        stations.push((u, cands));
    }
    // The budget by candidate rank, round robin over the stations (each station's best
    // candidates first, then the next rank): one station with many candidates never uses
    // up the others' share.
    let mut share = vec![0usize; stations.len()];
    let mut budget = GROOVE_CANDIDATES;
    for rank in 0.. {
        let mut any = false;
        for (n, (_, cands)) in stations.iter().enumerate() {
            if budget > 0 && cands.len() > rank {
                share[n] += 1;
                budget -= 1;
                any = true;
            }
        }
        if !any {
            break;
        }
    }
    let frame = GrooveFrame {
        at: &at,
        fan: &fan,
        dirs: &dirs,
        z,
        u0,
    };
    let mut ranges: Vec<(f64, f64)> = Vec::new();
    'stations: for ((u, cands), take) in stations.iter().zip(share) {
        for chunk in cands[..take].chunks(GROOVE_BATCH) {
            *tried += chunk.len();
            let Some(found) = groove_try(backend, (guide, carriage), chunk, *u, &frame) else {
                break 'stations;
            };
            ranges.extend(found);
        }
    }
    ranges
        .into_iter()
        .reduce(|(a, b), (against, along)| (a.max(against), b.max(along)))
}

/// The frame a groove is read in: the world point at axial position `u` and `(a, b)` across, the
/// directions of a fan, a fan's rays from such a point, and where the axial rays start.
struct GrooveFrame<'a> {
    at: &'a dyn Fn(f64, [f64; 2]) -> [f64; 3],
    fan: &'a dyn Fn(f64, [f64; 2]) -> Vec<[f64; 6]>,
    dirs: &'a [[f64; 2]],
    z: [f64; 3],
    u0: f64,
}

/// Measures [`groove_engagement`]'s candidate centres `cands` at axial position `u` (one
/// batch of kernel queries per body) and returns the engagement of every one that proves
/// a capture (in candidate order); `None` when the kernel cannot answer.
fn groove_try(
    backend: &mut impl GeometryBackend,
    (guide, carriage): (&Body, &Body),
    cands: &[[f64; 2]],
    u: f64,
    frame: &GrooveFrame,
) -> Option<Vec<(f64, f64)>> {
    let dirs = frame.dirs;
    // The centres in the carriage and outside the guide.
    let pts: Vec<[f64; 3]> = cands.iter().map(|&p| (frame.at)(u, p)).collect();
    let in_carriage = carriage.classify(backend, &pts, 1e-4)?;
    let in_guide = guide.classify(backend, &pts, 1e-4)?;
    let cands: Vec<[f64; 2]> = cands
        .iter()
        .zip(in_carriage.iter().zip(&in_guide))
        .filter(|(_, (c, g))| {
            **c == crate::geom::PointClass::Inside && **g == crate::geom::PointClass::Outside
        })
        .map(|(p, _)| *p)
        .collect();
    if cands.is_empty() {
        return Some(Vec::new());
    }
    let rays: Vec<[f64; 6]> = cands.iter().flat_map(|&p| (frame.fan)(u, p)).collect();
    let mut spent = 0;
    let guide_hits = guide.hits(backend, &rays, &mut spent)?;
    let carriage_hits = carriage.hits(backend, &rays, &mut spent)?;
    if guide_hits.len() != rays.len() || carriage_hits.len() != rays.len() {
        return None;
    }
    let mut found = Vec::new();
    for (n, &p) in cands.iter().enumerate() {
        let rows = n * GROOVE_RAYS..(n + 1) * GROOVE_RAYS;
        let mut walls = Vec::new();
        let mut spokes = Vec::with_capacity(GROOVE_RAYS);
        for (k, (gh, ch)) in guide_hits[rows.clone()]
            .iter()
            .zip(&carriage_hits[rows])
            .enumerate()
        {
            let g = gh.as_deref().unwrap_or_default();
            if g.len().is_multiple_of(2) && g.len() >= 2 && g[1] - g[0] > 2.0 * GROOVE_MARGIN_MM {
                walls.push(scale2(dirs[k], g[0] + GROOVE_MARGIN_MM));
            }
            let c = ch.as_deref().unwrap_or_default();
            let l = if c.len() % 2 == 1 {
                (c[0] - GROOVE_MARGIN_MM).max(0.0)
            } else {
                0.0
            };
            spokes.push((dirs[k], l));
        }
        let Some(cert) = groove::capture(&spokes, &walls) else {
            continue;
        };
        found.extend(groove_length(
            backend,
            (guide, carriage),
            &cert,
            p,
            u,
            frame,
        ));
    }
    Some(found)
}

/// The engagement `(against, along)` of a plane capture certificate `cert` (centre `p` at
/// axial position `u`): exact rays along the axis through its guide points and its carriage
/// points, the stretch `(ga, gb)` around `u` where every guide point is material (and every
/// carriage point must be material around `u`: the section is not on a face of the
/// carriage), and the relative positions `t` at which the certified section `u + t` still
/// lies in `(ga, gb)`. Only section `u`'s spokes are continuous material (exact radial
/// rays); the carriage's other sections are known at the sampled points only — a relief
/// between two samples could break a spoke there — so they are never credited.
fn groove_length(
    backend: &mut impl GeometryBackend,
    (guide, carriage): (&Body, &Body),
    cert: &groove::Capture,
    p: [f64; 2],
    u: f64,
    frame: &GrooveFrame,
) -> Option<(f64, f64)> {
    let (u0, z) = (frame.u0, frame.z);
    let axial = |pts: &[[f64; 2]]| -> Vec<[f64; 6]> {
        pts.iter()
            .map(|q| {
                let s = (frame.at)(u0, [p[0] + q[0], p[1] + q[1]]);
                [s[0], s[1], s[2], z[0], z[1], z[2]]
            })
            .collect()
    };
    // The stretch around `u` where every ray of `hits` is inside (a ray whose crossings
    // do not pair up, or that cannot be read, has none).
    let around = |hits: Vec<Option<Vec<f64>>>| -> Option<(f64, f64)> {
        let mut common: Option<Vec<(f64, f64)>> = None;
        for h in hits {
            let t = h?;
            if t.len() % 2 == 1 {
                return None;
            }
            let s = merge_spans(t.chunks(2).map(|q| (u0 + q[0], u0 + q[1])).collect());
            common = Some(match common {
                None => s,
                Some(c) => intersect_spans(&c, &s),
            });
        }
        common?.into_iter().find(|&(a, b)| a < u && u < b)
    };
    let gr = axial(&cert.guide);
    let cr = axial(&cert.carriage);
    // (Solid by solid: where solids of one part overlap or meet, their faces along a ray do not
    // pair up.)
    let mut spent = 0;
    let (ga, gb) = around(guide.hits(backend, &gr, &mut spent)?)?;
    around(carriage.hits(backend, &cr, &mut spent)?)?;
    // The carriage moved by `t` along +Z keeps its certified section `u + t` facing wall
    // points that are material for u + t ∈ (ga, gb): the chain holds there and nowhere it
    // is not proven.
    Some((u - ga, gb - u))
}

/// A ray's crossings (`t ≥ 0`, finite), sorted, a crossing reported once per face merged.
fn crossings(hits: &[f64]) -> Vec<f64> {
    let mut t: Vec<f64> = hits
        .iter()
        .copied()
        .filter(|t| t.is_finite() && *t >= 0.0)
        .collect();
    t.sort_by(f64::total_cmp);
    t.dedup_by(|b, a| (*b - *a).abs() <= 1e-7);
    t
}

/// Where each of `rays` enters and leaves the MATERIAL of `h` (as [`crossings`]; an odd number:
/// it starts inside); a ray that cannot be read is `None`, all of it when the kernel cannot
/// answer. `spent` counts the kernel's rays.
///
/// A body of several solids (a moved `union`, a STEP file's) is asked solid by solid and their
/// stretches joined: solids that overlap or share a face make the faces along a ray no guide to
/// what is inside. What a fan of rays from one point reads of ONE of them is not taken from each
/// ray alone ([`read_fan`]).
fn material_hits(
    backend: &mut impl GeometryBackend,
    h: Handle,
    rays: &[[f64; 6]],
    spent: &mut usize,
) -> Option<Vec<Option<Vec<f64>>>> {
    let mark = backend.arena_mark();
    let solids = backend.solids_of(h).unwrap_or_else(|_| vec![h]);
    *spent += rays.len() * solids.len().max(1);
    let bodies = if solids.len() < 2 { vec![h] } else { solids };
    let each: Option<Vec<Vec<Vec<f64>>>> = bodies
        .iter()
        .map(|&s| {
            let hits = backend.ray_hits(s, rays).ok()?;
            (hits.len() == rays.len()).then(|| hits.iter().map(|h| crossings(h)).collect())
        })
        .collect();
    let out = each.and_then(|mut each| {
        if let [_] = each[..] {
            return Some(each.remove(0).into_iter().map(Some).collect());
        }
        // What the fans leave open is asked at each solid: is the middle of the stretch in it?
        let fans: Vec<std::ops::Range<usize>> = rays
            .chunk_by(|a, b| a[..3] == b[..3])
            .scan(0, |from, fan| {
                let of = *from..*from + fan.len();
                *from = of.end;
                Some(of)
            })
            .collect();
        let part = |of: &std::ops::Range<usize>| -> Vec<&[Vec<f64>]> {
            each.iter().map(|hits| &hits[of.clone()]).collect()
        };
        let mut real = std::collections::BTreeSet::new();
        for (s, &body) in bodies.iter().enumerate() {
            let mut asked = Vec::new();
            for of in &fans {
                let open = alone(part(of)[s]);
                asked.extend(open.into_iter().map(|(k, half)| (of.start + k, half)));
            }
            if asked.is_empty() {
                continue;
            }
            let across: Vec<[f64; 6]> = asked.iter().map(|&(n, t)| across(&rays[n], t)).collect();
            *spent += across.len();
            let hits = backend.ray_hits(body, &across).ok()?;
            for ((n, half), h) in asked.into_iter().zip(hits) {
                if crossings(&h).len() % 2 == 1 {
                    real.insert((s, n, half.to_bits()));
                }
            }
        }
        let read = |of: &std::ops::Range<usize>| {
            read_fan(&part(of), &|s, k, half| {
                real.contains(&(s, of.start + k, half.to_bits()))
            })
        };
        Some(fans.iter().flat_map(read).collect())
    });
    let _ = backend.arena_truncate(mark);
    out
}

/// A ray from the point `t` along `ray`, square to it.
fn across(ray: &[f64; 6], t: f64) -> [f64; 6] {
    let d = [ray[3], ray[4], ray[5]];
    let least = (0..3).fold(0, |m, i| if d[i].abs() < d[m].abs() { i } else { m });
    let (i, j) = ((least + 1) % 3, (least + 2) % 3);
    let mut side = [0.0; 3];
    (side[i], side[j]) = (-d[j], d[i]);
    let at = |i: usize| ray[i] + t * d[i];
    [at(0), at(1), at(2), side[0], side[1], side[2]]
}

/// The fewest rays from one point, all round it in order, that are read as a fan.
const FAN_RAYS: usize = 8;

/// The crossings of each ray of a fan with several solids together, from the fan's crossings with
/// each of them; `None` for a ray that cannot be read.
///
/// A ray that only touches a corner of a solid crosses it once: taken alone it starts inside, and
/// all the void up to the corner is material. One that touches two corners has crossed the void
/// between them. So a ray is held against the others:
/// - whether it starts inside a solid, 7 of 8 of the fan say; where they do not agree (the point
///   lies on the solid's face: one side of the fan is in it) its two neighbours do. A ray that says
///   otherwise is not read.
/// - a stretch further out counts only where a neighbour is in the solid too, halfway along it, or
///   where `real(solid, ray, halfway)` says so (asked for those [`alone`] names).
fn read_fan(
    each: &[&[Vec<f64>]],
    real: &dyn Fn(usize, usize, f64) -> bool,
) -> Vec<Option<Vec<f64>>> {
    let n = each.first().map_or(0, |hits| hits.len());
    let odd = |hits: &[Vec<f64>], k: usize| hits[k].len() % 2 == 1;
    let starts: Vec<Option<bool>> = each.iter().map(|hits| starts_inside(hits)).collect();
    let read = |k: usize| {
        let mut all = Vec::new();
        for (s, (hits, start)) in each.iter().zip(&starts).enumerate() {
            let inside = odd(hits, k);
            let mut spans = spans_of(&hits[k]);
            if n >= FAN_RAYS {
                let agreed = match start {
                    Some(start) => *start == inside,
                    None => beside(k, n).iter().all(|&b| odd(hits, b) == inside),
                };
                if !agreed {
                    return None;
                }
                spans.retain(|&span| shared(hits, k, span) || real(s, k, halfway(span)));
            }
            all.extend(spans);
        }
        Some(joined(all))
    };
    (0..n).map(read).collect()
}

/// The rays either side of ray `k` of `n` all round a point.
fn beside(k: usize, n: usize) -> [usize; 2] {
    [(k + n - 1) % n, (k + 1) % n]
}

fn halfway((a, b): (f64, f64)) -> f64 {
    0.5 * (a + b)
}

/// Whether ray `k`'s stretch `span` in a solid starts with the ray, or a ray beside it is in the
/// solid too halfway along it.
fn shared(hits: &[Vec<f64>], k: usize, span: (f64, f64)) -> bool {
    let half = halfway(span);
    let holds = |s: &(f64, f64)| s.0 < half && half < s.1;
    let next = beside(k, hits.len());
    span.0 == 0.0 || next.iter().any(|&b| spans_of(&hits[b]).iter().any(holds))
}

/// The stretches of a fan in one solid that no ray beside theirs shares: the ray, halfway along it.
/// (A corner touched twice, or a rod thinner than the rays are apart.)
fn alone(hits: &[Vec<f64>]) -> Vec<(usize, f64)> {
    if hits.len() < FAN_RAYS {
        return Vec::new();
    }
    let of = |k: usize| spans_of(&hits[k]).into_iter().map(move |s| (k, s));
    (0..hits.len())
        .flat_map(of)
        .filter(|&(k, s)| !shared(hits, k, s))
        .map(|(k, s)| (k, halfway(s)))
        .collect()
}

/// Whether the point a fan of rays starts from lies inside a solid, from the crossings of each with
/// it: at least 7/8 of them must agree.
fn starts_inside(fan: &[Vec<f64>]) -> Option<bool> {
    let odd = fan.iter().filter(|h| h.len() % 2 == 1).count();
    if 8 * odd >= 7 * fan.len() {
        Some(true)
    } else if 8 * odd <= fan.len() {
        Some(false)
    } else {
        None
    }
}

/// A ray's stretches in a solid, from its crossings with it (an odd number: it starts inside).
fn spans_of(crossings: &[f64]) -> Vec<(f64, f64)> {
    let start = (crossings.len() % 2 == 1).then_some(0.0);
    let ends: Vec<f64> = start.into_iter().chain(crossings.iter().copied()).collect();
    ends.as_chunks::<2>()
        .0
        .iter()
        .map(|s| (s[0], s[1]))
        .collect()
}

/// The crossings of a ray with the material of all its stretches (one from 0: it starts inside).
fn joined(spans: Vec<(f64, f64)>) -> Vec<f64> {
    let spans = merge_spans(spans);
    let inside = spans.first().is_some_and(|s| s.0 == 0.0);
    let ends = spans.into_iter().flat_map(|(a, b)| [a, b]);
    ends.skip(usize::from(inside)).collect()
}

fn scale2(d: [f64; 2], s: f64) -> [f64; 2] {
    [d[0] * s, d[1] * s]
}

/// Intervals sorted and merged where they overlap or touch (within 1e-6 mm).
fn merge_spans(mut v: Vec<(f64, f64)>) -> Vec<(f64, f64)> {
    v.retain(|(a, b)| a.is_finite() && b.is_finite() && b > a);
    v.sort_by(|p, q| p.0.total_cmp(&q.0).then(p.1.total_cmp(&q.1)));
    let mut out: Vec<(f64, f64)> = Vec::with_capacity(v.len());
    for (a, b) in v {
        match out.last_mut() {
            Some(last) if a <= last.1 + 1e-6 => last.1 = last.1.max(b),
            _ => out.push((a, b)),
        }
    }
    out
}

/// The intersection of two merged interval lists.
fn intersect_spans(a: &[(f64, f64)], b: &[(f64, f64)]) -> Vec<(f64, f64)> {
    let mut out = Vec::new();
    for &(a0, a1) in a {
        for &(b0, b1) in b {
            let (lo, hi) = (a0.max(b0), a1.min(b1));
            if hi > lo {
                out.push((lo, hi));
            }
        }
    }
    merge_spans(out)
}

/// THE LIFT ENGINE shared by the nest retention proof and the retained-joint kernel
/// cross-check ([`crate::joint`], A6): translate `h` (bounding box `bb`) along the unit
/// `axis` from `start` to `travel` mm in `step` mm increments and record every candidate
/// `(index, handle, box)` it confidently overlaps ([`decide_block`]; a box prefilter
/// skips the boolean). A hit candidate is not re-tested. `first_hit` stops at the first
/// block. Returns `(hits in hit order, tainted)` — tainted when some sample could not be
/// measured (never read as clear). Deterministic.
#[allow(clippy::too_many_arguments)]
pub(crate) fn lift_sweep(
    backend: &mut impl GeometryBackend,
    h: Handle,
    bb: &BBox,
    axis: [f64; 3],
    candidates: &[(usize, Handle, BBox)],
    start: f64,
    travel: f64,
    step: f64,
    first_hit: bool,
) -> (Vec<usize>, bool) {
    let sweep = Sweep {
        h,
        pieces: &[],
        d: axis,
        start,
        travel,
        step,
    };
    let swept = lift_sweep_at(backend, &sweep, bb, candidates, first_hit);
    (swept.members(), swept.tainted)
}

/// What a sweep met: each member in the order met, with how far (mm) the body had moved, and
/// whether a sample could not be measured.
#[derive(Clone, Debug, Default, PartialEq)]
struct Swept {
    hits: Vec<(usize, f64)>,
    tainted: bool,
}

impl Swept {
    fn members(&self) -> Vec<usize> {
        self.hits.iter().map(|h| h.0).collect()
    }
}

/// [`lift_sweep`], with where each member was met.
fn lift_sweep_at(
    backend: &mut impl GeometryBackend,
    sweep: &Sweep,
    bb: &BBox,
    candidates: &[(usize, Handle, BBox)],
    first_hit: bool,
) -> Swept {
    let Sweep {
        h,
        d,
        start,
        travel,
        step,
        ..
    } = *sweep;
    let mut out = Swept::default();
    let mut remaining: Vec<(usize, Handle, BBox)> = candidates.to_vec();
    if !(step.is_finite() && step > 0.0 && travel.is_finite()) {
        out.tainted = true;
        return out;
    }
    let mut offset = start;
    while offset <= travel + 1e-9 && !remaining.is_empty() {
        let shift = [d[0] * offset, d[1] * offset, d[2] * offset];
        let moved_bb = BBox {
            min: [
                bb.min[0] + shift[0],
                bb.min[1] + shift[1],
                bb.min[2] + shift[2],
            ],
            max: [
                bb.max[0] + shift[0],
                bb.max[1] + shift[1],
                bb.max[2] + shift[2],
            ],
        };
        let touching: Vec<(usize, Handle)> = remaining
            .iter()
            .filter(|(_, _, cb)| boxes_overlap(&moved_bb, cb))
            .map(|(c, ch, _)| (*c, *ch))
            .collect();
        if !touching.is_empty() {
            match backend.translate(h, shift[0], shift[1], shift[2]) {
                Ok(moved) => {
                    for (c, ch) in touching {
                        match backend.common_volume(moved, ch).map(decide_block) {
                            Ok(Status::Fail) => {
                                out.hits.push((c, offset));
                                remaining.retain(|x| x.0 != c);
                                if first_hit {
                                    return out;
                                }
                            }
                            Ok(Status::Pass) => {}
                            _ => out.tainted = true,
                        }
                    }
                }
                Err(_) => out.tainted = true,
            }
        }
        offset += step;
    }
    out
}

/// Profiling counters (`DATUM_ASSEMBLY_PROFILE=1`): the kernel booleans of the mesh
/// sweeps and their time, the separations of their clear windows ([`ClearWindow`]), their
/// time and the samples the windows decided, and the kernel booleans of the at-rest overlap
/// test ([`rest_overlap`]) and their time. Counters only — never read by a decision.
static SWEEP_KERNEL: std::sync::atomic::AtomicU64 = std::sync::atomic::AtomicU64::new(0);
static SWEEP_KERNEL_MICROS: std::sync::atomic::AtomicU64 = std::sync::atomic::AtomicU64::new(0);
static SWEEP_WINDOWS: std::sync::atomic::AtomicU64 = std::sync::atomic::AtomicU64::new(0);
static SWEEP_WINDOW_MICROS: std::sync::atomic::AtomicU64 = std::sync::atomic::AtomicU64::new(0);
static SWEEP_WINDOW_SAMPLES: std::sync::atomic::AtomicU64 = std::sync::atomic::AtomicU64::new(0);
static REST_KERNEL: std::sync::atomic::AtomicU64 = std::sync::atomic::AtomicU64::new(0);
static REST_KERNEL_MICROS: std::sync::atomic::AtomicU64 = std::sync::atomic::AtomicU64::new(0);

/// How far (mm) inside its measured separation a [`ClearWindow`] ends: far above the
/// kernel's distance accuracy, so every offset it clears is a positive distance from the
/// candidate.
const CLEAR_WINDOW_MARGIN_MM: f64 = 1.0e-3;

/// The stretch of a sweep PROVEN clear of one candidate the meshes cannot judge (it has no
/// collision mesh), so that its samples need no kernel boolean each.
///
/// The moving members that can reach the candidate anywhere in the sweep or at rest (`body`:
/// every one whose box, swept from rest to one step past the last sample, meets the
/// candidate's) are measured at the offset `s0` that needs it: their SEPARATION `g` from the
/// candidate (0 for touching, overlapping or nested bodies, so a positive one proves them
/// apart). A translation by `t` moves every point by `|t|`, so at any offset `s` with
/// `|s − s0| ≤ g − m` ([`CLEAR_WINDOW_MARGIN_MM`]) they are still at least `m` apart — and the
/// members a sample would measure (those whose moved box meets the candidate's) are among
/// them. They share no volume with it: the sample is clear, which is what its common volume
/// (0, below the press-fit allowance) decides. A separation of 0 or one that cannot be measured
/// proves nothing; the samples are measured by the kernel as before (the next separation is
/// tried 2, then 4, 8, … samples later, so bodies in contact pay a few probes, not one per
/// sample).
#[derive(Clone, Default)]
struct ClearWindow {
    /// The offsets proven clear, `[lo, hi]`.
    clear: Option<[f64; 2]>,
    /// The members that can reach the candidate, as one shape at offset 0 (`Err`: none, or it
    /// could not be built).
    body: Option<Result<Handle, ()>>,
    /// The first sample at which a new separation may be tried, and the samples to wait
    /// after the next one that proves nothing.
    next: usize,
    backoff: usize,
}

/// One translation sweep of a moving body: the body `h` (with its `pieces` and their boxes
/// when it is a compound of several members), the unit direction `d`, and its samples from
/// `start` to `travel` mm every `step` mm.
#[derive(Clone, Copy)]
struct Sweep<'a> {
    h: Handle,
    pieces: &'a [(Handle, BBox)],
    d: [f64; 3],
    start: f64,
    travel: f64,
    step: f64,
}

impl ClearWindow {
    /// Whether the sample `sample` at `offset` is proven clear of the candidate `(ch, cb)` —
    /// by the window so far, or by a new separation measured there.
    fn clears(
        &mut self,
        backend: &mut impl GeometryBackend,
        sweep: &Sweep,
        cand: (Handle, &BBox),
        sample: usize,
        offset: f64,
    ) -> bool {
        if let Some([lo, hi]) = self.clear {
            if lo <= offset && offset <= hi {
                SWEEP_WINDOW_SAMPLES.fetch_add(1, std::sync::atomic::Ordering::Relaxed);
                return true;
            }
        }
        if sample < self.next {
            return false;
        }
        if self.measure(backend, sweep, cand, offset) {
            SWEEP_WINDOW_SAMPLES.fetch_add(1, std::sync::atomic::Ordering::Relaxed);
            return true;
        }
        self.proved_nothing(sample);
        false
    }

    /// A separation at sample `sample` proved nothing: wait twice as long as last time.
    fn proved_nothing(&mut self, sample: usize) {
        self.backoff = (2 * self.backoff).max(2);
        self.next = sample + self.backoff;
    }

    /// Measure the separation of the reaching members at `offset` from the candidate: on a
    /// positive one the window becomes the offsets it proves clear (`offset` among them).
    fn measure(
        &mut self,
        backend: &mut impl GeometryBackend,
        sweep: &Sweep,
        (ch, cb): (Handle, &BBox),
        offset: f64,
    ) -> bool {
        let d = sweep.d;
        let body = *self.body.get_or_insert_with(|| {
            if sweep.pieces.is_empty() {
                return Ok(sweep.h);
            }
            // Every member whose box meets the candidate's at rest or at some sample: its box
            // swept from rest to one step past the last sample.
            let a = sweep.start.min(sweep.travel).min(0.0);
            let b = sweep.start.max(sweep.travel).max(0.0) + sweep.step;
            let reach: Vec<Handle> = sweep
                .pieces
                .iter()
                .filter(|(_, pb)| {
                    let swept = BBox {
                        min: std::array::from_fn(|i| {
                            (pb.min[i] + a * d[i]).min(pb.min[i] + b * d[i])
                        }),
                        max: std::array::from_fn(|i| {
                            (pb.max[i] + a * d[i]).max(pb.max[i] + b * d[i])
                        }),
                    };
                    boxes_overlap(&swept, cb)
                })
                .map(|(p, _)| *p)
                .collect();
            match reach.len() {
                0 => Err(()),
                n if n == sweep.pieces.len() => Ok(sweep.h),
                _ => backend.compound(&reach).map_err(|_| ()),
            }
        });
        let t = std::time::Instant::now();
        let shift = [d[0] * offset, d[1] * offset, d[2] * offset];
        let gap = body
            .ok()
            .and_then(|b| backend.locate(b, [0.0; 3], 0.0, shift).ok())
            .and_then(|moved| backend.separation(moved, ch).ok());
        SWEEP_WINDOWS.fetch_add(1, std::sync::atomic::Ordering::Relaxed);
        SWEEP_WINDOW_MICROS.fetch_add(
            t.elapsed().as_micros() as u64,
            std::sync::atomic::Ordering::Relaxed,
        );
        match gap {
            Some(g) if g.is_finite() && g > CLEAR_WINDOW_MARGIN_MM => {
                let r = g - CLEAR_WINDOW_MARGIN_MM;
                self.clear = Some([offset - r, offset + r]);
                true
            }
            _ => false,
        }
    }
}

/// The members of `pieces` whose box, moved by `shift`, meets the candidate's box `cb`.
fn pieces_near(pieces: &[(Handle, BBox)], shift: [f64; 3], cb: &BBox) -> Vec<Handle> {
    pieces
        .iter()
        .filter(|(_, b)| {
            let moved = BBox {
                min: std::array::from_fn(|i| b.min[i] + shift[i]),
                max: std::array::from_fn(|i| b.max[i] + shift[i]),
            };
            boxes_overlap(&moved, cb)
        })
        .map(|(p, _)| *p)
        .collect()
}

/// The common volume of the moving body AT REST and the candidate `(ch, cb)` — the test that
/// leaves out a candidate already overlapping it (an interference would read as a block all
/// along the sweep). When the sweep judges on the collision meshes (the body has one), a pair
/// proven apart shares nothing: meshes apart beyond both deviations, or — for a candidate
/// without a mesh — a positive separation, which also opens the candidate's first clear window
/// (`window`, reused by the sweep). Both are the 0 a boolean of two disjoint solids measures;
/// any other pair is the kernel's boolean, as before.
fn rest_overlap(
    backend: &mut impl GeometryBackend,
    sweep: &Sweep,
    (ch, cb): (Handle, &BBox),
    window: &mut ClearWindow,
) -> Result<f64, ()> {
    if !sweep.pieces.is_empty() && pieces_near(sweep.pieces, [0.0; 3], cb).is_empty() {
        // No member's box meets the candidate's: the kernel's own box test skips every solid
        // pair, and its common volume is 0.
        return Ok(0.0);
    }
    if crate::collide::enabled() {
        if let Some(mesh) = backend.collision_mesh(sweep.h) {
            match backend.collision_mesh(ch) {
                Some(cm) => {
                    let v =
                        crate::collide::judge_verdict(&mesh, &cm, MOTION_CLEARANCE_ALLOWANCE, 1.0);
                    if matches!(v, crate::collide::Verdict::Apart(_)) {
                        return Ok(0.0);
                    }
                }
                None => {
                    if window.measure(backend, sweep, (ch, cb), 0.0) {
                        return Ok(0.0);
                    }
                    window.proved_nothing(0);
                }
            }
        }
    }
    let t = std::time::Instant::now();
    let v = backend.common_volume(sweep.h, ch).map_err(|_| ());
    REST_KERNEL.fetch_add(1, std::sync::atomic::Ordering::Relaxed);
    REST_KERNEL_MICROS.fetch_add(
        t.elapsed().as_micros() as u64,
        std::sync::atomic::Ordering::Relaxed,
    );
    v
}

/// [`lift_sweep`] for the retention proof, judged on the COLLISION MESHES
/// ([`crate::collide`]) first: the same offsets, candidates and hit order; a pose whose
/// meshes are apart or only in contact is clear, a proven overlap above the press-fit
/// allowance is a block, and an undecided one is measured by the kernel as before. Without
/// meshes (or with [`crate::collide::MESH_ENV`] off) it is exactly [`lift_sweep`].
///
/// The sweep's `pieces`: when the moving body is a compound of several members, each of them
/// with its box — a sample the meshes leave to the kernel then measures only the members
/// whose moved box meets the candidate's (every other solid pair is out of the kernel's own box
/// test and adds nothing, so the volume is the same), instead of moving the whole compound.
///
/// A candidate is meshed when a sample first meets its box (one the sweep never reaches is
/// never meshed — a candidate's mesh is the same whenever it is asked for). A candidate WITHOUT
/// a mesh is cleared over whole stretches of the sweep by one separation each (its
/// [`ClearWindow`] in `windows`, one per candidate, perhaps opened at rest by [`rest_overlap`])
/// before any sample of it is measured by a boolean.
fn mesh_lift_sweep(
    backend: &mut impl GeometryBackend,
    sweep: &Sweep,
    bb: &BBox,
    candidates: &[(usize, Handle, BBox)],
    mut windows: Vec<ClearWindow>,
    first_hit: bool,
) -> Swept {
    use crate::collide::Verdict;
    let Sweep {
        h,
        pieces,
        d,
        start,
        travel,
        step,
    } = *sweep;
    let mesh = if crate::collide::enabled() {
        backend.collision_mesh(h)
    } else {
        None
    };
    let Some(mesh) = mesh else {
        return lift_sweep_at(backend, sweep, bb, candidates, first_hit);
    };
    let mut meshes: Vec<Option<Option<crate::collide::MeshInstance>>> =
        vec![None; candidates.len()];
    windows.resize_with(candidates.len(), ClearWindow::default);
    let mut out = Swept::default();
    let mut remaining: Vec<usize> = (0..candidates.len()).collect();
    if !(step.is_finite() && step > 0.0 && travel.is_finite()) {
        out.tainted = true;
        return out;
    }
    let mut offset = start;
    let mut sample = 0usize;
    while offset <= travel + 1e-9 && !remaining.is_empty() {
        let shift = [d[0] * offset, d[1] * offset, d[2] * offset];
        let moved_bb = BBox {
            min: [
                bb.min[0] + shift[0],
                bb.min[1] + shift[1],
                bb.min[2] + shift[2],
            ],
            max: [
                bb.max[0] + shift[0],
                bb.max[1] + shift[1],
                bb.max[2] + shift[2],
            ],
        };
        let touching: Vec<usize> = remaining
            .iter()
            .copied()
            .filter(|&k| boxes_overlap(&moved_bb, &candidates[k].2))
            .collect();
        let moved_mesh = mesh.moved(&crate::assembly::Transform::translation(
            shift[0], shift[1], shift[2],
        ));
        let mut kernel_moved: Option<Result<Handle, ()>> = None;
        for k in touching {
            let (c, ch, cb) = candidates[k];
            let near = pieces_near(pieces, shift, &cb);
            if !pieces.is_empty() && near.is_empty() {
                // No member reaches the candidate: nothing in common, clear (each member's
                // mesh lies inside its box, so the meshes are apart too) — neither judged nor
                // meshed.
                continue;
            }
            let verdict = meshes[k]
                .get_or_insert_with(|| backend.collision_mesh(ch))
                .as_ref()
                .map(|cm| crate::collide::judge_verdict(&moved_mesh, cm, PRESS_FIT_ALLOWANCE, 1.0));
            let status = match verdict {
                Some(Verdict::Apart(_) | Verdict::Touch) => Status::Pass,
                Some(Verdict::Collide) => Status::Fail,
                Some(Verdict::Unsure) | None => {
                    // Meshes that overlap deeper than their contact band are no separation:
                    // only a candidate the meshes cannot judge at all is windowed.
                    if verdict.is_none()
                        && windows[k].clears(backend, sweep, (ch, &cb), sample, offset)
                    {
                        continue;
                    }
                    let moved = if pieces.is_empty() || near.len() == pieces.len() {
                        *kernel_moved.get_or_insert_with(|| {
                            backend.locate(h, [0.0; 3], 0.0, shift).map_err(|_| ())
                        })
                    } else {
                        backend
                            .compound(&near)
                            .and_then(|part| backend.locate(part, [0.0; 3], 0.0, shift))
                            .map_err(|_| ())
                    };
                    match moved {
                        Ok(m) => {
                            let t = std::time::Instant::now();
                            let r = backend.common_volume(m, ch).map(decide_block);
                            if crate::ride_assembly::profiling() && t.elapsed().as_secs_f64() > 0.3
                            {
                                eprintln!(
                                    "[assembly-profile]     sweep boolean vs #{c} at {offset:.2} mm ({} of {} pieces): {:?} {:.2} s",
                                    near.len(),
                                    pieces.len(),
                                    r.as_ref().ok(),
                                    t.elapsed().as_secs_f64()
                                );
                            }
                            SWEEP_KERNEL.fetch_add(1, std::sync::atomic::Ordering::Relaxed);
                            SWEEP_KERNEL_MICROS.fetch_add(
                                t.elapsed().as_micros() as u64,
                                std::sync::atomic::Ordering::Relaxed,
                            );
                            match r {
                                Ok(st) => st,
                                Err(_) => Status::Indeterminate,
                            }
                        }
                        Err(()) => Status::Indeterminate,
                    }
                }
            };
            match status {
                Status::Fail => {
                    out.hits.push((c, offset));
                    remaining.retain(|&x| x != k);
                    if first_hit {
                        return out;
                    }
                }
                Status::Pass => {}
                Status::Indeterminate => out.tainted = true,
            }
        }
        offset += step;
        sample += 1;
    }
    out
}

/// Two faces that are nowhere farther apart than this (mm) the kernel cannot tell from one (`AS_ONE` in
/// `datum-kernel`'s `booleans.rs`, where the lines in which two faces cross are looked for with it). A body and
/// its turned copy may so lose as much of what they share as lies this near to the surface.
const AS_ONE_FACE_MM: f64 = 1e-5;

/// The most shapes that [`round_by_construction`] looks at.
const MAX_ROUND_SHAPES: usize = 10_000;

/// Whether `shape` is round about `line` (a point and a direction, in the shape's own frame) by the way it is
/// made: bodies that are round about that one line, joined with and cut from each other. `false`: not known.
pub(crate) fn round_by_construction(
    design: &Design,
    graph: &AssemblyGraph,
    shape: ShapeId,
    line: ([f64; 3], [f64; 3]),
) -> bool {
    // How far the origin lies from the line, and how far the line is from upright.
    let off_centre = |(p, d): ([f64; 3], [f64; 3])| {
        let along = (0..3).map(|i| p[i] * d[i]).sum::<f64>();
        (0..3)
            .map(|i| (p[i] - along * d[i]).powi(2))
            .sum::<f64>()
            .sqrt()
    };
    let on_centre = |line| off_centre(line) <= 1e-9;
    let upright = |(p, d): ([f64; 3], [f64; 3])| on_centre((p, d)) && d[0].hypot(d[1]) <= 1e-12;
    let full = |angle: f64| angle >= std::f64::consts::TAU - 1e-12;
    // (Connectors may put a body of a `fuse` or `union` somewhere else.)
    let connected = |id: &ShapeId| {
        design.interfaces.iter().any(|i| i.face.shape == *id)
            || graph.parts.iter().any(|part| part.shape == *id)
    };
    let mut left = vec![(shape, line)];
    let mut looked_at = 0;
    while let Some((id, (p, d))) = left.pop() {
        looked_at += 1;
        let Some(shape) = design
            .shapes
            .get(id.0)
            .filter(|_| looked_at <= MAX_ROUND_SHAPES)
        else {
            return false;
        };
        let moved = match shape.kind {
            ShapeKind::Sphere { .. } if on_centre((p, d)) => continue,
            ShapeKind::Cylinder { .. } | ShapeKind::Cone { .. } if upright((p, d)) => continue,
            ShapeKind::Revolve { angle, .. } | ShapeKind::RevolveProfile { angle, .. }
                if full(angle.value) && upright((p, d)) =>
            {
                continue
            }
            ShapeKind::Cut | ShapeKind::Intersect => (p, d),
            ShapeKind::Fuse | ShapeKind::Union if !shape.inputs.iter().any(connected) => (p, d),
            ShapeKind::Translate { dx, dy, dz } => {
                ([p[0] - dx.value, p[1] - dy.value, p[2] - dz.value], d)
            }
            ShapeKind::Rotate { ax, ay, az, angle } => {
                let back = Transform::rotation(ax.value, ay.value, az.value, -angle.value);
                match back {
                    Some(back) => (back.apply(p), back.apply_dir(d)),
                    None => return false,
                }
            }
            _ => return false,
        };
        if shape.inputs.is_empty() {
            return false;
        }
        left.extend(shape.inputs.iter().map(|&input| (input, moved)));
    }
    true
}

/// `h` rotated by `angle` about the line through `point` along `axis`.
fn turn_about(
    backend: &mut impl GeometryBackend,
    h: Handle,
    point: [f64; 3],
    axis: [f64; 3],
    angle: f64,
) -> Result<Handle, ()> {
    let a = backend
        .translate(h, -point[0], -point[1], -point[2])
        .map_err(|_| ())?;
    let b = backend
        .rotate(a, axis[0], axis[1], axis[2], angle)
        .map_err(|_| ())?;
    backend
        .translate(b, point[0], point[1], point[2])
        .map_err(|_| ())
}

/// An overlap that physically BLOCKS: beyond the press-fit allowance (tangent /
/// boolean fuzz is not a block); a near-boundary value is indeterminate.
fn decide_block(v: f64) -> Status {
    if !v.is_finite() {
        return Status::Indeterminate;
    }
    if (v - PRESS_FIT_ALLOWANCE).abs() <= NEAR_BOUNDARY_EPSILON {
        Status::Indeterminate
    } else if v > PRESS_FIT_ALLOWANCE {
        Status::Fail
    } else {
        Status::Pass
    }
}

/// The `[min, max]` of a box's 8 corners projected onto the unit direction `d`.
fn project(b: &BBox, d: [f64; 3]) -> (f64, f64) {
    let mut lo = f64::INFINITY;
    let mut hi = f64::NEG_INFINITY;
    for &x in &[b.min[0], b.max[0]] {
        for &y in &[b.min[1], b.max[1]] {
            for &z in &[b.min[2], b.max[2]] {
                let p = x * d[0] + y * d[1] + z * d[2];
                lo = lo.min(p);
                hi = hi.max(p);
            }
        }
    }
    (lo, hi)
}

/// Whether two axis-aligned boxes intersect (touching counts, 1 µm slack).
fn boxes_overlap(a: &BBox, b: &BBox) -> bool {
    (0..3).all(|k| a.min[k] <= b.max[k] + 1e-3 && b.min[k] <= a.max[k] + 1e-3)
}

fn list(members: &[usize]) -> String {
    members
        .iter()
        .map(|m| format!("#{m}"))
        .collect::<Vec<_>>()
        .join(", ")
}

/// Explain an otherwise unretained member whose declared stop provides no
/// verified restoring normal. Axial retention is always measured separately.
pub fn preload_diagnostics(
    design: &Design,
    graph: &AssemblyGraph,
    loose: &LooseReport,
    retention: &RetentionReport,
    proof: &crate::spring_statics::StaticsProof,
) -> Vec<Diagnostic> {
    let clusters = rigid_clusters(design, graph);
    proof.stops.iter().filter_map(|s| {
        let [support, hit] = s.state.members.map(|m| clusters.get(m));
        if s.preload_held || support != clusters.first() || hit == support || s.bearing != Status::Pass {
            return None;
        }
        let member = loose.loose.iter().find(|l| {
            clusters.get(l.member) == hit
                && matches!(l.reason, LooseReason::ResidualFreedom | LooseReason::Unretained | LooseReason::SlidesOff)
        })?;
        if member.reason == LooseReason::SlidesOff && !retention.results.iter().any(|r| {
            r.member == member.member
                && r.status == Status::Fail
                && r.claim.kind == ClaimKind::Axial
                && r.claim.axis.into_iter().zip(s.state.frames[0].z_axis())
                    .map(|(axis, normal)| axis * normal).sum::<f64>() < -1e-6
        }) {
            return None;
        }
        let spec = design.spring_stops.get(s.state.site.0)?;
        if s.state.active && s.state.bounds.upper != Some(0.0) {
            // A missing lower bound is not a disproof of positive preload.
            return None;
        }
        Some(crate::spring_statics::stop_diagnostic(
            design, spec,
            format!(
                "part #{} lacks independent retention and stop #{} supplies no restoring preload (finished gap {:.6} mm)",
                member.member, s.state.site.0, s.state.gap,
            ),
            "E0844",
        ))
    }).collect()
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::assembly::{build_graph, loose_parts, solve};
    use crate::geom::{GeometryResult, SolidOverlap, StubBackend};
    use crate::pipeline::compile;

    const NESTED: &str = r#"
        struct Seat { d: Length }
        fn main() { emit tray_and_disc(); }
        fn tray_and_disc() -> Part {
            let axis: Axis = datum_z();
            let pocket = move(cylinder(20.0mm, 10.0mm, axis), 25.0mm, 20.0mm, 7.0mm);
            let tray = cut(box(50.0mm, 40.0mm, 10.0mm), pocket);
            provide(tray.pocket, Seat { d: 20.0mm }, pocket);
            let disc = cylinder(19.0mm, 2.0mm, axis);
            provide(disc.seat, Seat { d: 20.0mm }, disc);
            nest(tray.pocket, disc.seat);
            return assembly(tray, disc);
        }
    "#;

    /// A kernel that loses some of what a body shares with a turned copy of it.
    struct Losing {
        own: f64,
        lost: f64,
        area: f64,
    }
    const BODY: Handle = Handle(0);
    impl GeometryBackend for Losing {
        fn volume(&mut self, _: Handle) -> GeometryResult<f64> {
            Ok(self.own)
        }
        fn volume_error(&mut self, _: Handle) -> GeometryResult<f64> {
            Ok(0.0)
        }
        fn has_open_surface(&mut self, _: Handle) -> GeometryResult<bool> {
            Ok(false)
        }
        fn volume_adds_up(&mut self, _: Handle) -> GeometryResult<()> {
            Ok(())
        }
        fn volume_overlaps(&mut self, _: Handle) -> GeometryResult<Vec<SolidOverlap>> {
            Ok(Vec::new())
        }
        fn surface_area(&mut self, _: Handle) -> GeometryResult<f64> {
            Ok(self.area)
        }
        fn common_volume(&mut self, a: Handle, b: Handle) -> GeometryResult<f64> {
            Ok(if a == b {
                self.own
            } else {
                self.own - self.lost
            })
        }
        fn translate(&mut self, _: Handle, _: f64, _: f64, _: f64) -> GeometryResult<Handle> {
            Ok(Handle(1))
        }
        fn rotate(&mut self, _: Handle, _: f64, _: f64, _: f64, _: f64) -> GeometryResult<Handle> {
            Ok(Handle(1))
        }
        fn cylinder(&mut self, _: f64, _: f64) -> GeometryResult<Handle> {
            unreachable!()
        }
        fn cone(&mut self, _: f64, _: f64, _: f64) -> GeometryResult<Handle> {
            unreachable!()
        }
        fn box3(&mut self, _: f64, _: f64, _: f64) -> GeometryResult<Handle> {
            unreachable!()
        }
        fn cut(&mut self, _: Handle, _: Handle) -> GeometryResult<Handle> {
            unreachable!()
        }
        fn fuse(&mut self, _: Handle, _: Handle) -> GeometryResult<Handle> {
            unreachable!()
        }
        fn compound(&mut self, _: &[Handle]) -> GeometryResult<Handle> {
            unreachable!()
        }
        fn distance(&mut self, _: Handle, _: Handle) -> GeometryResult<f64> {
            unreachable!()
        }
        fn bounding_extent(&mut self, _: Handle, _: f64, _: f64, _: f64) -> GeometryResult<f64> {
            unreachable!()
        }
        fn write_step(&mut self, _: Handle, _: &std::path::Path) -> GeometryResult<()> {
            unreachable!()
        }
        fn write_stl(&mut self, _: Handle, _: &std::path::Path, _: f64) -> GeometryResult<usize> {
            unreachable!()
        }
    }

    // Value: protects=a part is called free to spin only where more of it is missing after the turn than the
    // kernel can lose, and one that is round by the way it is made never is; fails_when=a difference of a
    // little more than one part in a million is a FAIL (issue #106: 546.637 mm³ shared of 546.637 mm³, E0366
    // on a round disc); why_new=the kernel of that issue is gone, and this one loses nothing there; seam=
    // turns_in_place, OwnPlace; no_claim=what the kernel does lose (datum-occt assembly_located.rs)
    #[test]
    fn a_difference_the_kernel_can_lose_does_not_make_a_part_free_to_spin() {
        let claim = RetentionClaim {
            connector: 0,
            kind: ClaimKind::Spin,
            axis: [0.0, 0.0, 1.0],
            point: [0.0; 3],
            partner: 1,
        };
        // The disc of the issue: what lies within 1e-5 mm of its surface is 0.00581 mm³. And a large one,
        // Ø400 × 240 mm: a small lug on it is more than nothing.
        let (disc, large) = ((546.637, 581.0), (30_159_289.0, 552_920.0));
        for ((own, area), lost, symmetric, free) in [
            (disc, 0.0, true, false),
            (disc, 5e-4, true, false),
            (disc, 7e-4, false, false),
            (disc, 5.8e-3, false, false),
            (disc, 5.9e-3, false, true),
            (disc, 6.1e-3, false, true),
            (disc, 1.0, false, true),
            (large, 5e-3, true, false),
            (large, 27.0, false, false),
            (large, 64.0, false, true),
        ] {
            let mut kernel = Losing { own, lost, area };
            let round = nest::turns_in_place(&mut kernel, BODY, &claim, false);
            let known = [symmetric, free].contains(&true).then_some(symmetric);
            assert_eq!(round, known, "{lost}");
            let round = nest::turns_in_place(&mut kernel, BODY, &claim, true);
            assert_eq!(round, Some(true), "{lost}: round by the way it is made");
        }
    }

    #[test]
    fn a_part_is_round_only_if_all_it_is_made_of_is_round_about_one_line() {
        let about = |body: &str, line| {
            let r = compile(&format!("fn main() {{ let d = datum_z(); emit {body}; }}"));
            let d = r
                .design
                .unwrap_or_else(|| panic!("{body}: {:?}", r.diagnostics));
            let root = d.shapes.last().expect("a shape").id;
            round_by_construction(&d, &build_graph(&d), root, line)
        };
        let up = ([0.0, 0.0, 3.0], [0.0, 0.0, -1.0]);
        let disc = "cylinder(16mm, 3mm, d)";
        for round in [
            disc.to_string(),
            format!("move(cut({disc}, move(sphere(6mm), 0mm, 0mm, 3mm)), 0mm, 0mm, 1mm)"),
            format!("fuse({disc}, move(cone(8mm, 4mm, 5mm, d), 0mm, 0mm, 2mm))"),
            format!("intersect({disc}, sphere(15mm))"),
            format!("cut({disc}, rotate(rotate(cylinder(2mm, 9mm, d), 1, 0, 0, 90deg), 1, 0, 0, 90deg))"),
        ] {
            assert!(about(&round, up), "{round}");
            assert!(!about(&round, ([0.1, 0.0, 0.0], up.1)), "{round}: beside its axis");
            assert!(!about(&round, (up.0, [0.0, 0.6, 0.8])), "{round}: askew");
        }
        for not in [
            format!("cut({disc}, move(sphere(6mm), 0.001mm, 0mm, 3mm))"),
            format!("cut({disc}, move(box(1mm, 1mm, 1mm), 7.5mm, 0mm, 0mm))"),
            format!("cut({disc}, rotate(cylinder(2mm, 9mm, d), 1, 0, 0, 90deg))"),
            format!("fuse({disc}, revolve(9mm, 2mm, 90deg, d))"),
        ] {
            assert!(!about(&not, up), "{not}");
        }
        let lying = format!("move(rotate({disc}, 1, 0, 0, 90deg), 5mm, 0mm, 7mm)");
        assert!(about(&lying, ([5.0, 40.0, 7.0], [0.0, 1.0, 0.0])));
        assert!(!about(&lying, up));
    }

    #[test]
    fn without_a_kernel_every_claim_is_indeterminate_never_retained() {
        let r = compile(NESTED);
        assert!(r.accepted(), "{:?}", r.diagnostics);
        let d = r.design.unwrap();
        let g = build_graph(&d);
        let s = solve(&d, &g);
        let mut loose = loose_parts(&d, &g, &s);
        let report = prove_retention(&d, &g, &s, &loose, &mut StubBackend::new());
        assert_eq!(report.results.len(), 2, "lift + spin");
        assert!(report
            .results
            .iter()
            .all(|r| r.status == Status::Indeterminate));
        apply_retention(&mut loose, &report);
        assert!(
            loose.has_loose(),
            "still loose (pending) — never a silent pass"
        );
        assert!(!loose.has_definite_loose());
        assert!(retention_diagnostics(&d, &report).is_empty());
    }

    // Value: protects=a retention memo measured on one thread (the motion check's side lane)
    // moves whole to another thread, which reuses it as its own, and the proof there reads
    // the same as one measured afresh; fails_when=the hand-over loses or alters the memo,
    // leaves it behind on the lane, or an adopted memo changes a verdict; why_new=the side
    // lane builds the spring scene off the thread that runs the retention proofs;
    // seam=take_thread_memo / adopt_thread_memo; no_claim=the kernel's verdicts themselves
    #[test]
    fn a_retention_memo_handed_to_another_thread_is_reused_there_unchanged() {
        let r = compile(NESTED);
        let d = r.design.unwrap();
        let g = build_graph(&d);
        let s = solve(&d, &g);
        let loose = loose_parts(&d, &g, &s);
        let (fresh, memo) = std::thread::scope(|scope| {
            scope
                .spawn(|| {
                    let report = prove_retention(&d, &g, &s, &loose, &mut StubBackend::new());
                    let memo = take_thread_memo();
                    assert!(take_thread_memo().is_none(), "taken out whole");
                    (report, memo)
                })
                .join()
                .unwrap()
        });
        let memo = memo.expect("the proof memoizes its measurements");
        let probes = memo.0.probes.len();
        assert_eq!(probes, 2, "lift + spin");
        std::thread::scope(|scope| {
            scope.spawn(|| {
                assert!(take_thread_memo().is_none(), "a fresh thread has none");
                adopt_thread_memo(memo);
                MEMO.with(|m| {
                    let m = m.borrow();
                    let m = m.as_ref().expect("adopted");
                    assert_eq!(m.probes.len(), probes);
                    assert!(m.design == d && m.graph == g && m.solved == s);
                });
                let reused = prove_retention(&d, &g, &s, &loose, &mut StubBackend::new());
                assert_eq!(reused, fresh);
            });
        });
    }

    #[test]
    fn reachability_avoiding_a_member_cuts_dependents() {
        let r = compile(NESTED);
        let d = r.design.unwrap();
        let g = build_graph(&d);
        assert_eq!(reach_avoiding(&g, 1), vec![true, false]);
        assert_eq!(reach_avoiding(&g, 0), vec![true, false]);
    }

    #[test]
    fn a_pending_member_with_no_probes_is_never_retained_nor_a_blocker() {
        // Member 1 is pending with NO probes; member 2's only blocker is member 1. A
        // vacuous `all()` would admit #1, which would then certify #2.
        let claim = RetentionClaim {
            connector: 0,
            kind: ClaimKind::Lift,
            axis: [0.0, 0.0, 1.0],
            point: [0.0, 0.0, 0.0],
            partner: 0,
        };
        let probes = vec![Probe {
            member: 2,
            claim,
            symmetric: false,
            hits: vec![1],
            tainted: false,
            unproven: None,
            held: None,
            slid: Slid::default(),
            at_their_angle: Vec::new(),
            may_be_held: None,
            ways: None,
            without: Vec::new(),
            moved: Vec::new(),
            touches: None,
        }];
        let mut retained = vec![true, false, false];
        retention_fixpoint(&[1, 2], &probes, &mut retained, |p, b, r| {
            b != p.member && r[b]
        });
        assert_eq!(retained, vec![true, false, false]);
        // With a real (holding) probe for #1, both are admitted in member order.
        let mut probes = probes;
        probes.push(Probe {
            member: 1,
            claim,
            symmetric: true,
            hits: Vec::new(),
            tainted: false,
            unproven: None,
            held: None,
            slid: Slid::default(),
            at_their_angle: Vec::new(),
            may_be_held: None,
            ways: None,
            without: Vec::new(),
            moved: Vec::new(),
            touches: None,
        });
        let mut retained = vec![true, false, false];
        retention_fixpoint(&[1, 2], &probes, &mut retained, |p, b, r| {
            b != p.member && r[b]
        });
        assert_eq!(retained, vec![true, true, true]);
    }

    // Value: protects=a claim is a FAIL only when no resolution of what is unproven could hold
    // it: held by a part whose own claim is unproven it is INDETERMINATE, along a chain of such
    // parts too, and never retained; fails_when=an unproven blocker counts as none (E0366 on a
    // part that may well be held), or as one (retained by nothing proven), or two parts that
    // only block each other vouch for one another; why_new=the fixpoint knew retained and not
    // retained only; seam=the thread's retention memo (scripted probes); no_claim=what the
    // kernel measures (datum-occt's path_rail_fixes)
    #[test]
    fn a_blocker_that_is_not_proven_retained_leaves_what_it_blocks_undecided() {
        let discs: String = (1..=8)
            .map(|k| {
                format!(
                    "let p{k} = move(cylinder(8.0mm, 10.0mm, datum_z()), {x}mm, 20.0mm, 7.0mm);\n\
                     let d{k} = cylinder(7.0mm, 2.0mm, datum_z());\n\
                     nest(provide(tray.s{k}, Seat {{ d: 8.0mm }}, p{k}), \
                     provide(d{k}.seat, Seat {{ d: 8.0mm }}, d{k}));\n",
                    x = 10 * k,
                )
            })
            .collect();
        let d = compile(&format!(
            "struct Seat {{ d: Length }}\nfn main() {{\nlet tray = box(100.0mm, 40.0mm, 10.0mm);\n\
             {discs}let demo = assembly(tray, d1, d2, d3, d4, d5, d6, d7, d8);\nemit demo;\n}}"
        ))
        .design
        .expect("the design compiles");
        let g = build_graph(&d);
        let s = solve(&d, &g);
        let mut loose = loose_parts(&d, &g, &s);
        // Each disc's lift: the parts in the way, and whether a sample was unmeasured.
        let lifts: [(&[usize], bool); 8] = [
            (&[], true),   // #1: undecided itself
            (&[1], false), // #2: held by #1 alone
            (&[2], false), // #3: held by #2 alone
            (&[5], false), // #4 and #5 only hold each other
            (&[4], false),
            (&[], false),     // #6: nothing holds it
            (&[6], false),    // #7: held by #6 alone, which is loose
            (&[6, 3], false), // #8: ... or by #3
        ];
        let probes: Vec<Probe> = loose
            .loose
            .iter()
            .flat_map(|l| l.claims.iter().map(move |c| (l.member, *c)))
            .map(|(member, claim)| {
                let (hits, tainted) = lifts[member - 1];
                let lift = claim.kind == ClaimKind::Lift;
                Probe {
                    member,
                    claim,
                    symmetric: !lift,
                    hits: if lift { hits.to_vec() } else { Vec::new() },
                    tainted: lift && tainted,
                    unproven: None,
                    held: None,
                    slid: Slid::default(),
                    at_their_angle: Vec::new(),
                    may_be_held: None,
                    ways: None,
                    without: Vec::new(),
                    moved: Vec::new(),
                    touches: None,
                }
            })
            .collect();
        assert_eq!(probes.len(), 16, "lift + spin each");
        adopt_thread_memo(ThreadMemo(Memo {
            backend: std::any::type_name::<StubBackend>(),
            design: d.clone(),
            graph: g.clone(),
            solved: s.clone(),
            rests: Vec::new(),
            untraced: Vec::new(),
            probes,
        }));
        let report = prove_retention(&d, &g, &s, &loose, &mut StubBackend::new());
        let lift = |m: usize| {
            report
                .results
                .iter()
                .find(|r| r.member == m && r.claim.kind == ClaimKind::Lift)
                .expect("a lift claim")
        };
        let undecided = [1, 2, 3, 8];
        for m in 1..=8 {
            let want = if undecided.contains(&m) {
                Status::Indeterminate
            } else {
                Status::Fail
            };
            assert_eq!(lift(m).status, want, "#{m}: {}", lift(m).detail);
        }
        for (m, by) in [(2, 1), (3, 2), (8, 3)] {
            let detail = &lift(m).detail;
            assert!(
                detail.starts_with(&format!(
                    "part #{by} is in the way, but its own retention is not proven"
                )),
                "#{m}: {detail}"
            );
        }
        // Folded in: the undecided ones stay pending, only the others are loose.
        apply_retention(&mut loose, &report);
        let pending: Vec<usize> = loose
            .loose
            .iter()
            .filter(|l| l.reason == LooseReason::PendingRetention)
            .map(|l| l.member)
            .collect();
        assert_eq!(pending, undecided);
        assert_eq!(retention_diagnostics(&d, &report).len(), 4);
    }

    /// A lever whose pin turns in a bore of the base (connector 0 is the pivot).
    const PINNED: &str = r#"
        struct Axle { d: Length }
        fn main() {
            process fdm;
            let bore = move(cylinder(7.8mm, 10mm, datum_z()), 10mm, 15mm, 0mm);
            let base = cut(box(40mm, 30mm, 10mm), bore);
            let pin = move(cylinder(7mm, 16mm, datum_z()), 0mm, 0mm, -16mm);
            let axle = fuse(move(cylinder(7mm, 0.2mm, datum_z()), 0mm, 0mm, -10mm), pin);
            let lever = fuse(move(box(25mm, 10mm, 4mm), -5mm, -5mm, 0mm), pin);
            pivot(provide(lever.pin, Axle { d: 7mm }, axle), provide(base.bore, Axle { d: 7.8mm }, bore));
            let demo = assembly(base, lever);
            emit demo;
        }
    "#;

    /// A failed claim of `kind` on member 1 against member 0 through connector 0.
    fn failed(kind: ClaimKind, detail: &str) -> RetentionReport {
        RetentionReport {
            results: vec![ClaimResult {
                basis: Basis::Proven,
                member: 1,
                claim: RetentionClaim {
                    connector: 0,
                    kind,
                    axis: [0.0, 0.0, 1.0],
                    point: [0.0, 0.0, 0.0],
                    partner: 0,
                },
                status: Status::Fail,
                blockers: Vec::new(),
                holder: None,
                supports: Vec::new(),
                slid: Slid::default(),
                detail: detail.into(),
            }],
            rests: Vec::new(),
            untraced: Vec::new(),
        }
    }

    // Value: protects=an E0366 says WHICH retention failed: a nest's lift says "not retained in
    // its nest", a pin's / guide's slide-off says the part can slide off its pin / guide and names
    // the connector, its partner and the axis (the loose line likewise); fails_when=every failed
    // claim reads "not retained in its nest" (a pivoted lever has no nest); why_new=pin-side
    // slide-off claims made E0366 fire on designs without any nest; seam=none; no_claim=which
    // claims fail (the CLI tests prove that on the kernel)
    #[test]
    fn an_e0366_names_a_slide_off_apart_from_a_nest() {
        let r = compile(PINNED);
        assert!(r.accepted(), "{:?}", r.diagnostics);
        let d = r.design.unwrap();
        let slide = failed(
            ClaimKind::Axial,
            "nothing stops it from sliding off its pin / guide this way",
        );
        let msg = &retention_diagnostics(&d, &slide)[0].message;
        assert!(
            msg.starts_with(
                "part #1 can slide off its pin / guide: its `pivot` with part #0 leaves it free to \
                 slide along (0.000, 0.000, 1.000) — nothing stops it from sliding off its pin / \
                 guide this way. Stop it on that side"
            ),
            "{msg}"
        );
        assert!(!msg.contains("nest"), "{msg}");
        let mut loose = LooseReport {
            loose: vec![LoosePart {
                member: 1,
                shape: crate::ir::ShapeId(0),
                reason: LooseReason::PendingRetention,
                residual: crate::ir::DofSet::EMPTY,
                detail: None,
                claims: vec![slide.results[0].claim],
            }],
        };
        apply_retention(&mut loose, &slide);
        assert_eq!(loose.loose[0].reason, LooseReason::SlidesOff);
        assert_eq!(
            loose.loose[0].reason.label(),
            "free to slide off its pin / guide"
        );

        let r = compile(NESTED);
        let d = r.design.unwrap();
        let lift = failed(ClaimKind::Lift, "nothing blocks it from lifting out");
        assert_eq!(
            retention_diagnostics(&d, &lift)[0].message,
            "part #1 is not retained in its nest: it is free against lifting out along (0.000, \
             0.000, 1.000) — nothing blocks it from lifting out. Close something constrained over \
             it (a bolted cover), or bond it with `glue(...)`"
        );
        loose.loose[0].reason = LooseReason::PendingRetention;
        apply_retention(&mut loose, &lift);
        assert_eq!(loose.loose[0].reason, LooseReason::Unretained);
    }

    // Value: protects=a ray through overlapping, touching or nested solids of one body reads their
    // material once, whatever faces they share; fails_when=the crossings of all of them are
    // counted together (two rings with one inner face read as material inside the ring);
    // why_new=review of issue #43; seam=none; no_claim=the straight `rail`'s groove
    #[test]
    fn a_ray_through_several_solids_reads_their_material_once() {
        for (each, want) in [
            // (Apart, overlapping, sharing the first face, touching, nested.)
            (
                vec![vec![1.0, 2.0], vec![3.0, 4.0]],
                vec![1.0, 2.0, 3.0, 4.0],
            ),
            (vec![vec![1.0, 3.0], vec![2.0, 4.0]], vec![1.0, 4.0]),
            (vec![vec![1.0, 2.0], vec![1.0, 3.0]], vec![1.0, 3.0]),
            (vec![vec![1.0, 2.0], vec![2.0, 3.0]], vec![1.0, 3.0]),
            (vec![vec![1.0, 9.0], vec![2.0, 3.0]], vec![1.0, 9.0]),
            // (Starting inside one, both, none that it meets.)
            (vec![vec![2.0], vec![1.0, 3.0]], vec![3.0]),
            (vec![vec![2.0, 5.0, 6.0], vec![4.0]], vec![4.0, 5.0, 6.0]),
            (vec![vec![], vec![]], vec![]),
        ] {
            let spans = each.iter().flat_map(|c| spans_of(c)).collect();
            assert_eq!(joined(spans), want, "{each:?}");
        }
    }

    // Value: protects=what a ray reads of one solid of several is held against the rays beside it:
    // a touched corner is no start inside, two are no material between them, and a point on the
    // face two halves share is inside both; fails_when=a single ray decides (the void up to a
    // grazed corner reads as a tenon's material, and one thinner than its neck passes), or a point
    // on a seam reads nothing (a tenon in two halves is never captured); why_new=reviews of issue
    // #43; seam=none; no_claim=a body of one solid
    #[test]
    fn a_ray_is_held_against_the_rays_beside_it() {
        let fan = |f: &dyn Fn(usize) -> Vec<f64>| -> Vec<Vec<f64>> { (0..64).map(f).collect() };
        let pin = fan(&|_| vec![2.0]);
        // A plate above (rays 8 to 24), its corners just on rays 8 and 24: touched once.
        let plate = |edge: Vec<f64>| {
            fan(&|k| match k {
                8 | 24 => edge.clone(),
                9..=23 => vec![5.0, 8.0],
                _ => vec![],
            })
        };
        let none = |_: usize, _: usize, _: f64| false;
        let grazed = read_fan(&[&pin, &plate(vec![7.0])], &none);
        assert_eq!((&grazed[8], &grazed[24]), (&None, &None));
        assert_eq!(grazed[9], Some(vec![2.0, 5.0, 8.0]));
        assert_eq!(grazed[40], Some(vec![2.0]));
        // Touched twice, at 1.5 in the pin and at 7: nothing between.
        let corners = plate(vec![1.5, 7.0]);
        let twice = read_fan(&[&pin, &corners], &none);
        assert_eq!(twice[8], Some(vec![2.0]));
        assert_eq!(alone(&corners), [(8, 4.25), (24, 4.25)]);
        // A neck that carries on where the pin ends does count.
        let neck = fan(&|k| {
            if (12..=20).contains(&k) {
                vec![1.0, 6.0]
            } else {
                vec![]
            }
        });
        let on = read_fan(&[&pin, &neck], &none);
        assert_eq!((&on[16], &on[40]), (&Some(vec![6.0]), &Some(vec![2.0])));
        // Two halves, the point on the face they share: every ray but those along it.
        let half = |side: usize| fan(&|k| vec![2.0; usize::from(k / 32 == side)]);
        let both = read_fan(&[&half(0), &half(1)], &none);
        let whole = both.iter().filter(|r| **r == Some(vec![2.0])).count();
        assert_eq!(whole, 60);
        assert!(both.iter().flatten().all(|r| *r == vec![2.0]));
        // A rod only one ray meets counts once it is asked for.
        let rod = fan(&|k| if k == 5 { vec![7.0, 7.4] } else { vec![] });
        for (real, want) in [(true, vec![2.0, 7.0, 7.4]), (false, vec![2.0])] {
            let read = read_fan(&[&pin, &rod], &|s, k, half| {
                assert_eq!((s, k), (1, 5));
                assert!((half - 7.2).abs() < 1e-12);
                real
            });
            assert_eq!(read[5], Some(want));
        }
        let ray = [1.0, 2.0, 3.0, 0.6, 0.0, 0.8];
        let side = across(&ray, 5.0);
        assert_eq!(side[..3], [4.0, 2.0, 7.0]);
        let along = |v: &[f64]| (0..3).map(|i| v[i] * ray[i + 3]).sum::<f64>();
        assert!(along(&side[3..]).abs() < 1e-12 && side[3..].iter().any(|v| v.abs() > 0.5));
        // One ray alone is read as it is.
        assert_eq!(
            read_fan(&[&[vec![3.0]], &[vec![5.0, 6.0]]], &none),
            [Some(vec![3.0, 5.0, 6.0])]
        );
        assert_eq!(
            starts_inside(&fan(&|k| vec![1.0; 1 + usize::from(k >= 55)])),
            None
        );
        assert_eq!(
            starts_inside(&fan(&|k| vec![1.0; 1 + usize::from(k >= 56)])),
            Some(true)
        );
        assert_eq!(
            starts_inside(&fan(&|k| vec![1.0; 1 + usize::from(k >= 8)])),
            Some(false)
        );
    }

    #[test]
    fn projection_and_box_overlap_are_exact() {
        let b = BBox {
            min: [0.0, 0.0, 0.0],
            max: [1.0, 2.0, 3.0],
        };
        assert_eq!(project(&b, [0.0, 0.0, 1.0]), (0.0, 3.0));
        assert_eq!(project(&b, [0.0, -1.0, 0.0]), (-2.0, 0.0));
        let far = BBox {
            min: [5.0, 0.0, 0.0],
            max: [6.0, 1.0, 1.0],
        };
        assert!(!boxes_overlap(&b, &far));
        assert!(boxes_overlap(&b, &b));
    }
}
