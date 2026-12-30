//! Whether a hub / carriage can slide off its pin / guide ([`ClaimKind::Axial`]).
//!
//! The claimant slides along the claim axis with everything fixed to it. It is held when it runs
//! into the other body while it is still on its pin / guide, and loose when nothing is in its way
//! until it is off. Two questions, both answered by the finished geometry:
//!
//! - **How far is it held on its guide?** ([`axial_limit`]) A pin in a bore ([`super::bore`]),
//!   read over the whole rigid bodies ([`super::body`]): a guide may be glued
//!   from several parts. The locators only say where the joint is; they decide nothing where the
//!   geometry can be measured. The part that carries the locator is read first, which is quick and
//!   enough for most; only what is not held by that is read over both bodies.
//!   Whatever holds the carriage of a `rail` is read by itself ([`super::rail`]), and as a pin in a
//!   bore only where it leaves the carriage free to turn.
//! - **What is in its way?** Samples find most stops ([`axial_sweep`]). Where they find none, the
//!   way is certified between them ([`crate::motion_check::slide_pairs`]).
//!
//! A stop counts only while the guide is proven to hold, and only if it is in the way at every angle
//! the part can turn to and wherever the play in the guide lets it be ([`super::everywhere`]). The
//! proven length is a LOWER bound: past it nothing is known of the guide. So loose is said only where
//! the part is off by the shape of both ([`Rod::off`]), or clear of everything beside it, and the way
//! there is certified clear, as it is drawn or turned to an angle that the message names.
//! Everything else is INDETERMINATE, with the reason.

use super::body::Body;
use super::bore::Rod;
use super::everywhere::{Everywhere, Gap, Seen, Slide, Source};
use super::plan_view::{steady, Arc};
use super::rail::{self, Carriage, Held, Room};
use super::turns::{self, ANY};
use super::{
    boxes_overlap, decide_block, mesh_lift_sweep, project, rest_overlap, ClearWindow, Passes,
    Probe, Slid, Sweep, CLEAR_MARGIN_MM, LIFT_EPSILON_MM,
};
use crate::assembly::{
    world_interface_frame, AssemblyGraph, RetentionClaim, SolveResult, Transform,
};
use crate::discharge::Status;
use crate::geom::{BBox, GeometryBackend, Handle};
use crate::insertion::MOTION_CLEARANCE_ALLOWANCE;
use crate::ir::{ConnectorKind, Design};
use std::collections::BTreeMap;
use std::f64::consts::PI;
use std::rc::Rc;

/// What is said of a `rail` that is taken at its word for its turn.
const UNSHOWN: &str = "nothing shows that its guide stops its turn";
/// What is said first of a part that nothing stops.
pub(super) const FREE: &str = "nothing stops it from sliding off its pin / guide this way";

/// The solved machine the claims are about: every part's solid and box in its place, the parts
/// that could not be turned (`W0771`), the rigid bodies and the parts' names.
pub(super) struct Scene<'a> {
    pub design: &'a Design,
    pub graph: &'a AssemblyGraph,
    pub solved: &'a SolveResult,
    pub handles: &'a [Option<Handle>],
    pub bboxes: &'a [Option<BBox>],
    pub untraced: &'a [crate::mechanism::UntracedTurn],
    pub cluster: &'a [usize],
    pub names: Vec<String>,
    /// How far (rad) the finished guide of a `rail` lets its carriage turn, over all its travel; `None`
    /// where it is not shown to stop it. By connector, for those [`super::turns::rails_beside`] names.
    pub guided: &'a BTreeMap<usize, Option<f64>>,
}

impl Scene<'_> {
    /// All that is rigidly fixed to member `of`, itself among it.
    pub(super) fn body(&self, of: usize) -> Vec<usize> {
        let all = 0..self.cluster.len();
        all.filter(|&m| self.cluster[m] == self.cluster[of])
            .collect()
    }

    /// What of that is there at every angle.
    pub(super) fn traced(&self, of: usize) -> Vec<usize> {
        let mut body = self.body(of);
        body.retain(|&m| !self.is_untraced(m));
        body
    }

    /// The two members that connector `ci` joins, and the frame of its first side.
    pub(super) fn joined(&self, ci: usize) -> Option<([usize; 2], Transform)> {
        let e = self.graph.edges.iter().find(|e| e.connector == ci)?;
        let side = self.design.connectors.get(ci)?.a;
        let frame = world_interface_frame(self.design, self.graph, self.solved, side, e.a)?;
        Some(([e.a, e.b], frame))
    }

    pub(super) fn is_untraced(&self, m: usize) -> bool {
        self.untraced.iter().any(|u| u.member == m)
    }

    pub(super) fn name(&self, m: usize) -> String {
        match self.names.get(m) {
            Some(n) => format!("part #{m} (`{n}`)"),
            None => format!("part #{m}"),
        }
    }
}

/// What the axial probes of one [`super::prove_retention`] share. Every member of a rigid cluster
/// slides as the SAME body — one compound of its members, built (and so collision-meshed)
/// once, however many of its pins / carriages prove claims (a frame of 33 parts carrying
/// 32 pins, each with two slide-off claims, is one compound, not 64) — and a (moving body,
/// candidate) pair's overlap at rest is measured once. Pure reuse: the same shapes and
/// the same measurements as building each probe's own (booleans leave their operands
/// untouched).
#[derive(Default)]
pub(super) struct AxialShared {
    /// A cluster's members' handles → its compound (`Err`: it could not be built).
    compounds: BTreeMap<Vec<Handle>, Result<Handle, ()>>,
    /// (moving body, candidate) → their common volume at rest (`Err`: not measured).
    rest: BTreeMap<(Handle, Handle), Result<f64, ()>>,
    /// Mechanism connector, and whether read over the whole bodies → its engagement, measured
    /// once for both of its claims.
    engagement: BTreeMap<(usize, bool), Option<Rc<Guided>>>,
    /// Every sampled and every certified slide so far: a carriage on several parallel guides (a
    /// yoke on three legs) makes one claim per guide, and each slides the same body the same way.
    sweeps: BTreeMap<SlideKey, Sampled>,
    certified: BTreeMap<SlideKey, Way>,
    /// What was found to hold a body wherever it can be: most joints are read the same on the
    /// connector's two parts and on the whole bodies.
    judged: Vec<Judged>,
    /// The angles each mechanism connector can take, once they were asked for.
    turns: BTreeMap<usize, Vec<Arc>>,
    /// [`Scene::guided`].
    guided: BTreeMap<usize, Option<f64>>,
    /// The parts read round the last pin / guide.
    pub(super) seen: Seen,
    /// What keeps a claimant in its nest.
    pub(super) nests: super::nest::Lifted,
    /// The claims of a `rail` that the room its guide leaves holds.
    rails: Vec<OnRail>,
}

/// A claim of a `rail` that is held, and in which room.
struct OnRail {
    member: usize,
    claim: RetentionClaim,
    /// [`Carriage`]'s.
    moving: Vec<usize>,
    theirs: Vec<usize>,
    stops: Vec<usize>,
    d: [f64; 3],
    from: f64,
    to: f64,
    room: Room,
}

impl OnRail {
    fn carriage(&self) -> Carriage<'_> {
        Carriage {
            parts: (self.member, self.claim.partner),
            bodies: (&self.moving, &self.theirs),
            stops: &self.stops,
            d: self.d,
            from: self.from,
            to: self.to,
        }
    }
}

/// The answer of [`Everywhere::wall`]: on which slide, from where on, on which pin, for which turns.
struct Judged {
    slide: SlideKey,
    from: f64,
    rod: Rod,
    turns: Vec<Arc>,
    found: Result<(Vec<usize>, f64), Gap>,
}

/// The moving members, the partner's, the direction and the length (bit patterns).
type SlideKey = (Vec<usize>, Vec<usize>, [u64; 3], u64);

/// A pin / guide in its bore, the part of the connector it belongs to, and the two bodies it was read
/// on: the one with the pin, the one with the bore.
#[derive(Clone, Debug, PartialEq)]
struct Guided {
    rod: Rod,
    inner: usize,
    guide: Body,
    carriage: Body,
}

/// How far an axial claimant slides and is held on its pin / guide ([`axial_limit`]).
#[derive(Clone, Debug, PartialEq)]
enum AxialLimit {
    /// Over `length` (mm) at least, a LOWER bound. `up`: the hub / carriage moves along the pin
    /// frame's `+Z`.
    Held {
        length: f64,
        up: bool,
        on: Rc<Guided>,
    },
    /// Not measurable (`why`). `declared`: the length (mm) the locators name, if they do.
    Unmeasured { declared: Option<f64>, why: String },
}

impl AxialLimit {
    fn length(&self) -> Option<f64> {
        match self {
            AxialLimit::Held { length, .. } => Some(*length),
            AxialLimit::Unmeasured { .. } => None,
        }
    }
}

/// How far (mm) the axial claimant `member` may slide along the claim axis and is held on its pin /
/// guide, read on the FINISHED pin / guide and bore ([`Rod`]: a pivot's pin
/// in its hub, a slide's or a rail's guide inside the carriage's bore). `wide`: over
/// everything fixed to the connector's two parts, else on those two alone. A `rail`'s is read only
/// where its guide is not shown to hold its `turn`.
///
/// Where that cannot be measured, the locators' own length (`crate::mechanism::disengage_travel` at
/// the solved coordinate) is only quoted: it proves no stop and no slide-off.
fn axial_limit(
    scene: &Scene,
    backend: &mut impl GeometryBackend,
    shared: &mut AxialShared,
    member: usize,
    claim: &RetentionClaim,
    (wide, turn): (bool, bool),
) -> Option<AxialLimit> {
    let Scene {
        design,
        graph,
        solved,
        ..
    } = *scene;
    let ci = claim.connector;
    let conn = design.connectors.get(ci)?;
    let j = conn.kind.mech_joint()?;
    let e = graph.edges.iter().find(|e| e.connector == ci)?;
    let wa = world_interface_frame(design, graph, solved, conn.a, e.a)?;
    let z = wa.z_axis();
    let along = z[0] * claim.axis[0] + z[1] * claim.axis[1] + z[2] * claim.axis[2];
    // The engagement is the hub's / carriage's (the connector's second operand): a claimant on
    // the pin / guide moving along the axis is the hub moving against it.
    let dir = if member == e.a && member != e.b {
        -along
    } else {
        along
    };
    let rail = matches!(conn.kind, ConnectorKind::Rail { .. });
    let read = !rail || turn;
    let measured = read.then(|| pin_in_bore(scene, backend, shared, ci, wide));
    let measured = measured.flatten();
    if let Some(on) = measured {
        let z = on.rod.frame().z_axis();
        let along: f64 = (0..3).map(|i| z[i] * claim.axis[i]).sum();
        let up = (along > 0.0) == (member != on.inner);
        if let Some((against, along)) = on.rod.reach() {
            let length = if up { along } else { against };
            return Some(AxialLimit::Held { length, up, on });
        }
    }
    let q = crate::mechanism::joint_values(design, graph, solved)
        .get(j)
        .cloned()
        .flatten()
        .and_then(|v| v.first().copied())
        .unwrap_or(0.0);
    let why = match conn.kind {
        ConnectorKind::Rail { .. } if turn => {
            "its guide leaves it free to turn, and turned it may pass what is in its way"
        }
        ConnectorKind::Rail { .. } => {
            "the finished geometry does not show the `rail`'s guide inside its carriage's bore \
             nor its carriage's tenon held in a groove of its guide (moved to the side or \
             turned a little it may leave it)"
        }
        ConnectorKind::Pivot { .. } => {
            "the finished geometry does not show the `pivot`'s pin inside its hub (rays along the \
             axis find no pin within the pin's diameter that is wider than every opening in the \
             hub's wall round its own)"
        }
        _ => {
            "the finished geometry does not show the `slide`'s guide inside its carriage's \
             bore (rays along the axis find no guide within the guide's diameter that is wider \
             than every opening in the carriage's wall round its own)"
        }
    };
    Some(AxialLimit::Unmeasured {
        declared: crate::mechanism::disengage_travel(design, ci, q, dir),
        why: why.to_string(),
    })
}

/// The [`engagement`] of connector `ci`, read once.
fn pin_in_bore(
    scene: &Scene,
    backend: &mut impl GeometryBackend,
    shared: &mut AxialShared,
    ci: usize,
    wide: bool,
) -> Option<Rc<Guided>> {
    if let Some(known) = shared.engagement.get(&(ci, wide)) {
        return known.clone();
    }
    let e = scene.graph.edges.iter().find(|e| e.connector == ci)?;
    let known = engagement(scene, backend, ci, (e.a, e.b), wide).map(Rc::new);
    shared.engagement.insert((ci, wide), known.clone());
    known
}

/// The engagement of connector `ci` between its parts `a` (pin / guide) and `b` (hub /
/// carriage), or between everything fixed to them (`wide`).
///
/// Which side of a `rail` its source names first does not say which lies in the other: a carriage may
/// be a rod in a bore of the frame. So both are read either way round, in an order of their own.
fn engagement(
    scene: &Scene,
    backend: &mut impl GeometryBackend,
    ci: usize,
    (a, b): (usize, usize),
    wide: bool,
) -> Option<Guided> {
    let kind = scene.design.connectors.get(ci)?.kind;
    let (graph, cluster) = (scene.graph, scene.cluster);
    let members = |of: usize| -> Vec<usize> {
        if wide {
            // (A part that stands at its modeled angle only is read at no angle.)
            return (0..cluster.len())
                .filter(|&m| m == of || (cluster[m] == cluster[of] && !scene.is_untraced(m)))
                .collect();
        }
        // A pinion can carry the pivot locator while its motor's shaft is a separate reference
        // attached to it.
        let shaft = |e: &&crate::assembly::AssemblyEdge| {
            let kind = scene.design.connectors.get(e.connector).map(|c| c.kind);
            of == a
                && e.a == a
                && matches!(kind, Some(ConnectorKind::Attach))
                && !scene.is_untraced(e.b)
        };
        let pivot = matches!(kind, ConnectorKind::Pivot { .. });
        let shafts = graph.edges.iter().filter(|_| pivot).filter(shaft);
        std::iter::once(of).chain(shafts.map(|e| e.b)).collect()
    };
    if cluster.get(a)? == cluster.get(b)? {
        return None;
    }
    let conn = scene.design.connectors.get(ci)?;
    let (design, boxes) = (scene.design, scene.bboxes);
    let radius = |i| Some(crate::mechanism::interface_diameter(design, i)? / 2.0);
    let mut radii = (radius(conn.a)?, radius(conn.b)?);
    let mut sides = [(conn.a, a), (conn.b, b)];
    let mut ways = vec![[0, 1]];
    if matches!(kind, ConnectorKind::Rail { .. }) {
        sides.sort_by_key(|side| side.1);
        radii = (radii.0.min(radii.1), radii.0.max(radii.1));
        ways.push([1, 0]);
    }
    let frame = world_interface_frame(design, graph, scene.solved, sides[0].0, sides[0].1)?;
    let body = |of: usize| Body::of(members(of), scene.handles, boxes);
    let bodies = [body(sides[0].1)?, body(sides[1].1)?];
    let read = |[inner, outer]: [usize; 2]| {
        let (guide, carriage) = (&bodies[inner], &bodies[outer]);
        let rod = Rod::read(backend, (guide, carriage), frame, radii, boxes)?;
        rod.reach()?;
        let guided = Guided {
            inner: sides[inner].1,
            guide: guide.clone(),
            carriage: carriage.clone(),
            rod,
        };
        Some((guided.rod.room(0.0)?, guided))
    };
    // (The way round in which the one lies closer in the other.)
    let found = ways.into_iter().filter_map(read);
    Some(found.min_by(|a, b| a.0.total_cmp(&b.0))?.1)
}

/// What a body meets on its way.
#[derive(Clone, Debug, PartialEq)]
pub(super) enum Way {
    /// This part, once it has slid so far (mm).
    Stop(usize, f64),
    /// Nothing: certified between the samples too.
    Clear,
    /// Not decided, and why.
    Open(String),
}

/// An AXIAL claim: the claimant's whole rigid cluster slides along the claim axis, and the first
/// member of the partner's cluster it runs into while its pin / guide is PROVEN to hold it stops
/// it. See the module docs for what is loose and what is undecided.
///
/// The moving body leaves out every OTHER screwed part of the cluster the view could not turn
/// (`W0771`): it stands at its modeled angle, so its material proves no stop at every angle (a
/// stop of the rest of the cluster is one of the real body at any angle). When only the cluster
/// WITH those parts runs into something, the claim is not proven (INDETERMINATE, naming them).
/// The claimant itself always moves (its own verdict is never passed when it is untraced —
/// `prove_retention`'s `qualifies`).
pub(super) fn probe_axial(
    scene: &Scene,
    backend: &mut impl GeometryBackend,
    shared: &mut AxialShared,
    member: usize,
    claim: &RetentionClaim,
) -> Probe {
    let mut probe = Probe::new(member, claim);
    let cluster = scene.cluster;
    let own = scene.body(member);
    let mut theirs = scene.body(claim.partner);
    theirs.retain(|&m| cluster[m] != cluster[member]);
    let rider = |m: usize| m != member && scene.is_untraced(m);
    let traced: Vec<usize> = own.iter().copied().filter(|&m| !rider(m)).collect();
    let kind = scene.design.connectors.get(claim.connector).map(|c| c.kind);
    let on_a_rail = matches!(kind, Some(ConnectorKind::Rail { .. }));
    let d = if on_a_rail {
        rail::direction(claim.axis)
    } else {
        claim.axis
    };
    let t0 = std::time::Instant::now();

    let (me, other) = (scene.name(member), scene.name(claim.partner));
    let undecided = |mut probe: Probe, why: Option<String>| {
        probe.tainted = true;
        probe.unproven = why.map(|why| format!("{why}; not reported retained"));
        probe
    };
    let mut turn = false;
    if on_a_rail {
        let to = steady(clear_of(scene, (&own, &theirs), d));
        let sampled = axial_sweep(scene, backend, shared, (&traced, &theirs), d, to);
        let met = match way(scene, backend, shared, (&traced, &theirs), d, to) {
            Way::Stop(stop, at) => Some(Some((stop, at))),
            Way::Open(_) => Some(None),
            Way::Clear => None,
        };
        if let Some(met) = met {
            let asked = Asked {
                claim: (member, claim),
                moving: &traced,
                own: &own,
                theirs: &theirs,
                stops: &sampled.stops,
                met,
            };
            if let Some((stop, at)) = met {
                probe.slid = Slid::into(stop, at, None);
            }
            match on_its_rail(scene, backend, shared, &asked, (d, to)) {
                Ok(Kept { stop: by, turn, .. }) => {
                    probe.hits = vec![by.0];
                    probe.tainted = sampled.tainted;
                    probe.slid.held = Some(by.1);
                    probe.slid = probe.slid.and(by);
                    if turn >= PI {
                        probe.held = by_its_word(scene, backend, shared, claim, by.0);
                    }
                    return probe;
                }
                Err(Off::Passes(why, passes, over)) if met.is_some() => {
                    // (A screwed part at its modeled angle only is none: `prove_retention` says so.)
                    if let Some((stop, _)) = met.filter(|m| scene.is_untraced(m.0)) {
                        probe.hits = vec![stop];
                        return probe;
                    }
                    // (Where its guide ends before the stop, a pin shows whether it is off there.)
                    let pin = over.and_then(|_| {
                        axial_limit(scene, backend, shared, member, claim, (true, true))
                    });
                    let bodies = (&own[..], &theirs[..]);
                    let off =
                        pin.and_then(|pin| off_before(scene, backend, shared, bodies, d, &pin));
                    if let Some(off) = off {
                        return probe.slid_off(&me, &other, off);
                    }
                    (probe.slid.passes, probe.slid.held) = (passes, over);
                    return undecided(probe, Some(why));
                }
                Err(Off::Turns) => turn = true,
                Err(_) => {}
            }
            probe.slid = Slid::default();
        }
    }

    // The connector's own two parts first: most stops are met within what those show.
    let near = axial_limit(scene, backend, shared, member, claim, (false, turn));
    if let Some(limit @ AxialLimit::Held { length, .. }) = &near {
        let met = axial_sweep(scene, backend, shared, (&traced, &theirs), d, *length);
        if let Some(&(stop, at)) = met.hits.first() {
            let asked = Asked {
                claim: (member, claim),
                moving: &traced,
                own: &own,
                theirs: &theirs,
                stops: &met.stops,
                met: Some((stop, at)),
            };
            if let Ok(by) = held(scene, backend, shared, limit, &asked, false) {
                probe.hits = vec![by.0];
                probe.held = by_its_word(scene, backend, shared, claim, by.0);
                probe.tainted = met.tainted;
                probe.slid = Slid::into(stop, at, Some(*length)).and(by);
                return probe;
            }
        }
    }
    let limit = axial_limit(scene, backend, shared, member, claim, (true, turn));
    if crate::ride_assembly::profiling() {
        eprintln!(
            "[assembly-profile]   retention axial #{member} on #{}: {:?}, both bodies {:?}, own {} theirs {}: {:.3} s",
            claim.partner,
            near.as_ref().and_then(AxialLimit::length),
            limit.as_ref().and_then(AxialLimit::length),
            own.len(),
            theirs.len(),
            t0.elapsed().as_secs_f64()
        );
    }
    let Some(limit) = limit else {
        return undecided(probe, None);
    };
    let held_for = limit.length();
    probe.slid.held = held_for;
    if let Some(l) = held_for {
        let found = way(scene, backend, shared, (&traced, &theirs), d, l);
        let (met, open) = match found {
            Way::Stop(stop, at) => (Some((stop, at)), None),
            Way::Open(why) => (None, Some(why)),
            Way::Clear => (None, None),
        };
        if met.is_some() || open.is_some() {
            if let Some((stop, at)) = met {
                probe.slid = Slid::into(stop, at, held_for);
            }
            let sampled = axial_sweep(scene, backend, shared, (&traced, &theirs), d, l);
            let asked = Asked {
                claim: (member, claim),
                moving: &traced,
                own: &own,
                theirs: &theirs,
                stops: &sampled.stops,
                met,
            };
            match held(scene, backend, shared, &limit, &asked, true) {
                Ok(by) => {
                    probe.hits = vec![by.0];
                    probe.held = by_its_word(scene, backend, shared, claim, by.0);
                    probe.slid = probe.slid.and(by);
                }
                Err(Past::Loose(free)) => probe.comes_off(free),
                Err(Past::Open(why, passes)) => match met.filter(|m| scene.is_untraced(m.0)) {
                    // (A screwed part at its modeled angle only is none: `prove_retention` says so.)
                    Some((stop, _)) => probe.hits = vec![stop],
                    None => {
                        probe.slid.passes = passes.filter(|_| open.is_none());
                        return undecided(probe, Some(open.unwrap_or(why)));
                    }
                },
            }
            return probe;
        }
        probe.slid.tested = Some(l);
        if traced.len() < own.len() {
            let riders: Vec<usize> = own.iter().copied().filter(|&m| rider(m)).collect();
            let note = crate::mechanism::untraced_note(scene.untraced, &riders);
            let met = axial_sweep(scene, backend, shared, (&own, &theirs), d, l);
            if let (Some((b, _)), Some(note)) = (met.hits.first(), note) {
                let why = format!(
                    "only a part moving with it runs into part #{b}: {note}, so it proves no stop \
                     at every angle"
                );
                return undecided(probe, Some(why));
            }
            probe.tainted |= met.tainted;
        }
    }
    // Past that length nothing is proven: is it off its pin by the shape of both?
    if let Some(off) = off_before(scene, backend, shared, (&own, &theirs), d, &limit) {
        return probe.slid_off(&me, &other, off);
    }
    // Not known where it leaves its guide: it is loose only if nothing is in the way until it is
    // clear of the parts round it. A stop on that way proves nothing either.
    let clear = clear_of(scene, (&own, &theirs), d);
    let declared = match &limit {
        AxialLimit::Unmeasured { declared, .. } => *declared,
        _ => None,
    };
    let to = clear
        .max(held_for.unwrap_or(0.0))
        .max(declared.unwrap_or(0.0));
    let (stop, at) = match way(scene, backend, shared, (&own, &theirs), d, to) {
        Way::Clear => {
            probe.slid.tested = Some(to);
            // (A pin that is not found where the locators say: that comes first.)
            let pivot = matches!(kind, Some(ConnectorKind::Pivot { .. }));
            if let (true, AxialLimit::Unmeasured { why, .. }) = (pivot, &limit) {
                let why = format!(
                    "nothing is in its way over {to:.2}mm, but {why}, so how far it is on its pin \
                     is not known"
                );
                return undecided(probe, Some(why));
            }
            probe.unproven = Some(format!(
                "{FREE}: nothing is in the way of {me} over {to:.2}mm, until it is clear of {other}"
            ));
            probe.slid.off = Some(to);
            return probe;
        }
        Way::Open(why) => return undecided(probe, Some(why)),
        Way::Stop(stop, at) => (stop, at),
    };
    probe.slid = Slid::into(stop, at, held_for);
    // As it is drawn that is not decided. Turned to another angle it may well be loose.
    if matches!(&limit, AxialLimit::Held { .. }) {
        let sampled = axial_sweep(scene, backend, shared, (&own, &theirs), d, to);
        let asked = Asked {
            claim: (member, claim),
            moving: &traced,
            own: &own,
            theirs: &theirs,
            stops: &sampled.stops,
            met: Some((stop, at)),
        };
        match held(scene, backend, shared, &limit, &asked, true) {
            Ok(by) => {
                probe.hits = vec![by.0];
                probe.held = by_its_word(scene, backend, shared, claim, by.0);
                probe.slid = probe.slid.and(by);
            }
            Err(Past::Loose(free)) => probe.comes_off(free),
            // (That it is not shown to be on its guide there comes first.)
            Err(Past::Open(..)) => {}
        }
        if !probe.hits.is_empty() || probe.unproven.is_some() {
            return probe;
        }
    }
    let why = match limit {
        AxialLimit::Unmeasured { declared, why } => match declared {
            Some(l) if at > l && on_a_rail => format!(
                "it runs into part #{stop} after at most {at:.2}mm, but {why}, so that stop is not \
                 proven to be met before it leaves its guide"
            ),
            Some(l) if at > l => format!(
                "it runs into part #{stop} after at most {at:.2}mm, but its locators declare only \
                 {l:.2}mm of guide (a locator shorter than the guide: make it as long), and {why}, \
                 so that stop is not proven to be met before it leaves its guide"
            ),
            _ => format!(
                "it runs into part #{stop} within the engaged length its locators declare, but \
                 {why}, so that stop is not proven to be met before it leaves its guide (met \
                 after at most {at:.2}mm, declared {})",
                declared.map_or("none".to_string(), |l| format!("{l:.2}mm"))
            ),
        },
        AxialLimit::Held { length, .. } => {
            beyond((stop, at), "it is proven held on its pin / guide", length)
        }
    };
    undecided(probe, Some(why))
}

/// Why a stop met after `at` (mm) holds nothing where the claimant is `held` over `length` only.
fn beyond((stop, at): (usize, f64), held: &str, length: f64) -> String {
    format!(
        "it runs into part #{stop} beyond the length {held}, so that stop is not proven to be met \
         before it leaves its guide (met after at most {at:.2}mm, held over {length:.2}mm)"
    )
}

/// A stop met on a claimant's way, and all that is asked of it.
pub(super) struct Asked<'a> {
    pub claim: (usize, &'a RetentionClaim),
    /// The claimant's body: what of it proves a stop, and all of it.
    pub moving: &'a [usize],
    pub own: &'a [usize],
    /// The partner's body, and the parts of it that may stop it.
    pub theirs: &'a [usize],
    pub stops: &'a [usize],
    /// What it runs into as it is drawn, and the first of it: which part, after how far (mm).
    pub met: Option<(usize, f64)>,
}

impl Asked<'_> {
    /// The stops, the one it runs into first first: it is the one to name.
    fn in_order(&self, scene: &Scene) -> Vec<usize> {
        let mut stops = self.stops.to_vec();
        stops.retain(|&m| !scene.is_untraced(m));
        stops.sort_by_key(|&m| self.met.is_none_or(|met| met.0 != m));
        stops
    }

    /// The part to name of those (`by`) that hold it.
    fn named(&self, by: &[usize]) -> Option<usize> {
        let first = self.met.map(|m| m.0).filter(|m| by.contains(m));
        first.or(by.first().copied())
    }

    /// What is seen as it is drawn.
    fn runs(&self) -> String {
        match self.met {
            Some((stop, at)) => format!("it runs into part #{stop} after {at:.2}mm"),
            None => "it only grazes what is beside it".to_string(),
        }
    }
}

/// Why a stop holds nothing.
enum Past {
    /// Turned to some angle the claimant comes off.
    Loose(Free),
    /// It may get past it: why, and where that was seen.
    Open(String, Option<Passes>),
}

/// How the claimant comes off once it is turned.
struct Free {
    why: String,
    /// How far it is turned (rad), and after how much (mm) it is off there.
    turned: f64,
    off: f64,
}

impl Probe {
    /// `me` is off `other` after `off` mm, as it is drawn.
    fn slid_off(mut self, me: &str, other: &str, off: f64) -> Probe {
        self.unproven = Some(format!("{FREE}: {}", off_after(me, other, off)));
        self.slid = Slid {
            held: self.slid.held,
            off: Some(off),
            tested: Some(off),
            ..Slid::default()
        };
        self
    }

    fn comes_off(&mut self, free: Free) {
        self.unproven = Some(format!("{FREE}: {}", free.why));
        self.slid.off = Some(free.off);
        self.slid.passes = Some(Passes::Turned(free.turned));
    }
}

/// The part that holds the claimant at every angle and wherever the play of its pin / guide lets it
/// be ([`super::everywhere`]), and after how much (mm) at most. Where none is shown: why, and with
/// `wide` (the guide was read over all that is fixed to both parts) an angle is looked for at which the
/// claimant comes off.
fn held(
    scene: &Scene,
    backend: &mut impl GeometryBackend,
    shared: &mut AxialShared,
    limit: &AxialLimit,
    asked: &Asked,
    wide: bool,
) -> Result<(usize, f64), Past> {
    let nothing = || Past::Open(String::new(), None);
    let AxialLimit::Held { length, on, .. } = limit else {
        return Err(nothing());
    };
    let (member, claim) = asked.claim;
    let joint = scene.design.connectors.get(claim.connector).map(|c| c.kind);
    let runs = asked.runs();
    let stops = asked.in_order(scene);
    let from = asked.met.map_or(0.0, |m| m.1);
    let open = |why: &str, passes| Err(Past::Open(format!("{runs}, but {why}"), passes));
    let rod = &on.rod;
    let slide = Slide {
        rod: Some(rod),
        frame: rod.frame(),
        hub: member != on.inner,
        moving: asked.moving,
        stops: &stops,
        d: claim.axis,
    };
    let t0 = std::time::Instant::now();
    let turns = turns_of(scene, backend, shared, claim.connector);
    let key = slide_key((asked.moving, &stops), claim.axis, *length);
    let same = |k: &&Judged| k.slide == key && k.from == from && k.rod == *rod && k.turns == turns;
    let known = shared.judged.iter().find(same).map(|k| k.found.clone());
    let mut all = Everywhere::new(slide, turns.clone(), *length);
    let found = match known {
        Some(found) => found,
        None => {
            let mut source = Source {
                scene,
                backend,
                seen: &mut shared.seen,
            };
            let found = all.wall(&mut source, from);
            shared.judged.push(Judged {
                slide: key,
                from,
                rod: rod.clone(),
                turns: turns.clone(),
                found: found.clone(),
            });
            if crate::ride_assembly::profiling() {
                eprintln!(
                    "[assembly-profile]     at every angle and place: {found:?}, {} pieces of outline: {:.3} s",
                    all.work,
                    t0.elapsed().as_secs_f64()
                );
            }
            found
        }
    };
    let gap = match found {
        Ok((by, at)) => {
            let stop = asked.named(&by).ok_or_else(nothing)?;
            return Ok((stop, at));
        }
        Err(gap) => gap,
    };
    // (That something not drawn stops the turn of a `rail` may be so: it is not loose.)
    let by_its_word = matches!(joint, Some(ConnectorKind::Rail { .. })) && turns == [ANY];
    let joint = joint.map_or("joint", |kind| kind.name());
    let mut kept = None;
    if wide {
        let mut source = Source {
            scene,
            backend,
            seen: &mut shared.seen,
        };
        let turns = all.free_turns(&mut source, (0.0, *length));
        for (turn, way) in turns {
            let to = all.written(turn);
            let way = way.map_or_else(|| all.turns_to(turn), |stop| Err(Some(stop)));
            let by = format!("with its `{joint}` turned by {:.1}deg", to.to_degrees());
            if by_its_word {
                let why = format!("{runs}, but {by} nothing is seen in its way, and {UNSHOWN}");
                kept = Some((why, Passes::Turned(to)));
                break;
            }
            if let Err(way) = way {
                let way = match way {
                    Some(way) => format!(
                        "it cannot turn that far without running into part #{way}, so give the \
                         `{joint}` the range it has"
                    ),
                    None => "it is not shown that it can turn that far".to_string(),
                };
                kept.get_or_insert((
                    format!("{runs}, but {by} nothing is seen in its way; {way}"),
                    Passes::Turned(to),
                ));
                continue;
            }
            if let Some((off, free)) = comes_off(scene, backend, &all, asked, (limit, turn)) {
                return Err(Past::Loose(Free {
                    why: format!("{by} from where it is drawn, {free} (as it is drawn, {runs})"),
                    turned: to,
                    off,
                }));
            }
        }
        if crate::ride_assembly::profiling() {
            eprintln!(
                "[assembly-profile]     no way off at a free angle: {:.3} s",
                t0.elapsed().as_secs_f64()
            );
        }
    }
    if let Some((why, passes)) = kept {
        return Err(Past::Open(why, Some(passes)));
    }
    let (mut why, passes) = past(&gap, joint);
    if by_its_word && matches!(gap, Gap::Turned(_)) {
        why = format!("{why}, and {UNSHOWN}");
    }
    open(&why, passes)
}

/// The line of a `rail` that part `stop` holds at every angle, where nothing shows that its turn is held.
fn by_its_word(
    scene: &Scene,
    backend: &mut impl GeometryBackend,
    shared: &mut AxialShared,
    claim: &RetentionClaim,
    stop: usize,
) -> Option<String> {
    let kind = scene.design.connectors.get(claim.connector)?.kind;
    let word = matches!(kind, ConnectorKind::Rail { .. })
        && turns_of(scene, backend, shared, claim.connector) == [ANY];
    word.then(|| format!("stopped by part #{stop}, at every angle: {UNSHOWN}"))
}

/// The angles connector `ci` can take ([`super::turns`]), read once.
fn turns_of(
    scene: &Scene,
    backend: &mut impl GeometryBackend,
    shared: &mut AxialShared,
    ci: usize,
) -> Vec<Arc> {
    if let Some(known) = shared.turns.get(&ci) {
        return known.clone();
    }
    for rail in turns::rails_beside(scene, ci) {
        if !shared.guided.contains_key(&rail) {
            let by = guided_turn(scene, backend, &mut shared.seen, rail);
            shared.guided.insert(rail, by);
        }
    }
    let scene = Scene {
        guided: &shared.guided,
        names: Vec::new(),
        ..*scene
    };
    let turns = turns::of(&scene, ci);
    shared.turns.insert(ci, turns.clone());
    turns
}

/// [`Scene::guided`] of the `rail` that is connector `ci`.
fn guided_turn(
    scene: &Scene,
    backend: &mut impl GeometryBackend,
    seen: &mut Seen,
    ci: usize,
) -> Option<f64> {
    let ([guide, rides], frame) = scene.joined(ci)?;
    let joint = scene.design.connectors.get(ci)?.kind.mech_joint()?;
    let ranges = turns::travel(scene, joint)?;
    let bodies = (scene.traced(rides), scene.traced(guide));
    let mut most = 0.0_f64;
    for (sign, far) in [(1.0, ranges.1), (-1.0, -ranges.0)] {
        let carriage = Carriage {
            parts: (rides, guide),
            bodies: (&bodies.0, &bodies.1),
            stops: &[],
            d: rail::direction(frame.z_axis().map(|v| v * sign)),
            from: far,
            to: far,
        };
        let mut source = Source {
            scene,
            backend,
            seen,
        };
        let by = [false, true]
            .into_iter()
            .find_map(|wide| rail::turn(&mut source, &carriage, wide))?;
        most = most.max(by.0);
    }
    Some(most)
}

/// How a claimant on a `joint` may pass its stop, in words.
fn past(gap: &Gap, joint: &str) -> (String, Option<Passes>) {
    match gap {
        Gap::Aside => (
            "there its pin / guide leaves it room to move sideways, and moved to the side it may pass \
             that stop"
                .to_string(),
            Some(Passes::Aside),
        ),
        Gap::Turned(turn) => (
            format!(
                "with its `{joint}` turned by {:.1}deg from where it is drawn it may pass that stop",
                turn.to_degrees()
            ),
            Some(Passes::Turned(*turn)),
        ),
        Gap::Open => (
            "it is not shown that this stop is in its way at every angle it can turn to and wherever \
             its play lets it be"
                .to_string(),
            None,
        ),
    }
}

/// What holds a claimant in the room that its guide leaves it.
#[derive(Clone, Debug, PartialEq)]
pub(super) struct Kept {
    /// What it runs into there, and after how much (mm) at most.
    pub stop: (usize, f64),
    /// How far (rad) it can turn.
    pub turn: f64,
    /// All parts that the room rests on.
    pub rests: Vec<usize>,
}

impl Kept {
    /// All parts it takes, the stop first.
    pub(super) fn all(&self) -> Vec<usize> {
        let rests = self.rests.iter().copied().filter(|m| *m != self.stop.0);
        std::iter::once(self.stop.0).chain(rests).collect()
    }
}

/// Why nothing is shown to hold a `rail`'s claimant.
#[derive(Clone, Debug, PartialEq)]
pub(super) enum Off {
    /// It may pass its stop, or not be on its guide any more there: why, where that was seen, and over
    /// how much (mm) its guide holds it if that ends before.
    Passes(String, Option<Passes>, Option<f64>),
    /// Its guide leaves it free to turn.
    Turns,
    Unknown,
}

/// The part that holds a `rail`'s claimant, and after how much (mm) of at most `to` along `d`, read on its
/// finished guide ([`super::rail`]): the connector's own two parts first, then all that is fixed to
/// them. The same for what lies in the pocket of a `nest`, or in a dovetail's socket.
pub(super) fn on_its_rail(
    scene: &Scene,
    backend: &mut impl GeometryBackend,
    shared: &mut AxialShared,
    asked: &Asked,
    (d, to): ([f64; 3], f64),
) -> Result<Kept, Off> {
    let t0 = std::time::Instant::now();
    let (member, claim) = asked.claim;
    let mut theirs = asked.theirs.to_vec();
    theirs.retain(|&m| !scene.is_untraced(m));
    let stops = asked.in_order(scene);
    let carriage = Carriage {
        parts: (member, claim.partner),
        bodies: (asked.moving, &theirs),
        stops: &stops,
        d,
        from: asked.met.map_or(0.0, |m| m.1),
        to,
    };
    let conn = scene.design.connectors.get(claim.connector);
    let conn = conn.ok_or(Off::Unknown)?;
    let is_rail = matches!(conn.kind, ConnectorKind::Rail { .. });
    let nested = scene.joined(claim.connector).filter(|_| !is_rail);
    let mut found = Held::Unknown;
    // (A carriage that turns far turns about its pin, not about the middle of all that guides it.)
    for (about_pin, wide) in [(false, false), (false, true), (true, false), (true, true)] {
        if about_pin && found != Held::Unknown {
            break;
        }
        let about = match (about_pin, nested) {
            (false, _) => None,
            (true, Some((_, frame))) => Some(frame),
            (true, None) => pin_in_bore(scene, backend, shared, claim.connector, wide)
                .map(|pin| *pin.rod.frame()),
        };
        if about_pin && about.is_none() {
            continue;
        }
        let mut source = Source {
            scene,
            backend,
            seen: &mut shared.seen,
        };
        let new = rail::held(&mut source, &carriage, (wide, about));
        if crate::ride_assembly::profiling() {
            eprintln!(
                "[assembly-profile]     on its rail, about its pin {about_pin}, wide {wide}: {new:?}: {:.3} s",
                t0.elapsed().as_secs_f64()
            );
        }
        match new {
            Held::By(by, at, room, rests) => {
                let stop = asked.named(&by).ok_or(Off::Unknown)?;
                let Carriage { from, to, .. } = carriage;
                let push = |rails: &mut Vec<OnRail>, on| {
                    if is_rail {
                        rails.push(on)
                    }
                };
                push(
                    &mut shared.rails,
                    OnRail {
                        member,
                        claim: *claim,
                        moving: asked.moving.to_vec(),
                        theirs,
                        stops,
                        d,
                        from,
                        to,
                        room,
                    },
                );
                return Ok(Kept {
                    stop: (stop, at),
                    turn: room.size.1,
                    rests,
                });
            }
            Held::Unknown => {}
            new => found = new,
        }
    }
    Err(match (found, asked.met) {
        (Held::Turns, _) => Off::Turns,
        (Held::Passes(gap), _) => {
            let (why, passes) = past(&gap, conn.kind.name());
            let why = match is_rail {
                true => why,
                false => why.replace("pin / guide", "pocket"),
            };
            Off::Passes(format!("{}, but {why}", asked.runs()), passes, None)
        }
        (Held::Ends(over), Some(met)) => {
            let held = match is_rail {
                true => "its tenon is proven held in a groove of its guide",
                false => "its pocket is proven to hold it to the side",
            };
            let why = beyond(met, held, over);
            let why = match is_rail {
                true => why,
                false => why.replace("leaves its guide", "leaves its pocket"),
            };
            Off::Passes(why, None, Some(over))
        }
        _ => Off::Unknown,
    })
}

/// Takes back both claims of a `rail` where each way is held for itself, but no one room of its guide
/// for both ([`rail::both_ways`]).
pub(super) fn held_both_ways<'a>(
    scene: &dyn Fn([usize; 2]) -> Scene<'a>,
    backend: &mut impl GeometryBackend,
    shared: &mut AxialShared,
    probes: &mut [Probe],
) {
    let rails = std::mem::take(&mut shared.rails);
    let pair = |a: &OnRail, b: &OnRail| {
        a.member == b.member && a.claim.connector == b.claim.connector && a.claim != b.claim
    };
    for (k, on) in rails.iter().enumerate() {
        for back in rails[k + 1..].iter().filter(|back| pair(on, back)) {
            let mut source = Source {
                scene: &scene([on.member, on.claim.partner]),
                backend,
                seen: &mut shared.seen,
            };
            let ways = ((&on.carriage(), on.room), (&back.carriage(), back.room));
            if rail::both_ways(&mut source, ways.0, ways.1) {
                continue;
            }
            let own =
                |p: &&mut Probe| p.member == on.member && [on.claim, back.claim].contains(&p.claim);
            for probe in probes.iter_mut().filter(own) {
                let met = probe
                    .hits
                    .first()
                    .and_then(|&m| Some((m, probe.slid.meets(m)?)));
                let runs = met.map_or(String::new(), |(stop, at)| {
                    format!("it runs into part #{stop} after {at:.2}mm, but ")
                });
                probe.hits.clear();
                probe.tainted = true;
                probe.unproven = Some(format!(
                    "{runs}its guide may leave it more room where it goes back, and from there it may \
                     come on past that stop; not reported retained"
                ));
            }
        }
    }
}

/// How the claimant, turned by `turn` (rad), comes off its pin / guide and meets nothing, certified:
/// after how much (mm), and in words.
fn comes_off(
    scene: &Scene,
    backend: &mut impl GeometryBackend,
    all: &Everywhere,
    asked: &Asked,
    (limit, turn): (&AxialLimit, f64),
) -> Option<(f64, String)> {
    let mark = backend.arena_mark();
    let turned = all.turned(scene, backend, asked.own, turn)?;
    let there = Scene {
        handles: &turned.handles,
        bboxes: &turned.boxes,
        names: scene.names.clone(),
        ..*scene
    };
    let bodies = (asked.own, asked.stops);
    let free = free_slide(&there, backend, bodies, asked.claim, limit);
    let _ = backend.arena_truncate(mark);
    free
}

/// How the claimant's body `own` comes off past `stops`, where it stands: it is off its pin / guide
/// by the shape of both, or clear of everything beside it, and nothing is in its way until then.
fn free_slide(
    scene: &Scene,
    backend: &mut impl GeometryBackend,
    (own, stops): (&[usize], &[usize]),
    (member, claim): (usize, &RetentionClaim),
    limit: &AxialLimit,
) -> Option<(f64, String)> {
    let mut fresh = AxialShared::default();
    let (me, other) = (scene.name(member), scene.name(claim.partner));
    let mut clear = |scene: &Scene, backend: &mut _, to: f64| {
        let met = axial_sweep(scene, backend, &mut fresh, (own, stops), claim.axis, to);
        // (One that it is in already is no way: it cannot stand there.)
        met.stops.len() == stops.len()
            && way(scene, backend, &mut fresh, (own, stops), claim.axis, to) == Way::Clear
    };
    if let Some(off) = off_by_shape(backend, limit) {
        return clear(scene, backend, off).then(|| (off, off_after(&me, &other, off)));
    }
    let to = clear_of(scene, (own, stops), claim.axis).max(limit.length()?);
    clear(scene, backend, to).then(|| {
        let why = "nothing is in the way of";
        let why = format!("{why} {me} over {to:.2}mm, until it is clear of {other}");
        (to, why)
    })
}

/// How far (mm) the claimant slides along `d` until it is off its pin by the shape of both, if nothing is
/// in the way of its body `own` until then.
fn off_before(
    scene: &Scene,
    backend: &mut impl GeometryBackend,
    shared: &mut AxialShared,
    (own, theirs): (&[usize], &[usize]),
    d: [f64; 3],
    limit: &AxialLimit,
) -> Option<f64> {
    let off = off_by_shape(backend, limit)?;
    (way(scene, backend, shared, (own, theirs), d, off) == Way::Clear).then_some(off)
}

/// How far (mm) the claimant slides until it is off its pin by the shape of both, if that shows it.
fn off_by_shape(backend: &mut impl GeometryBackend, limit: &AxialLimit) -> Option<f64> {
    let AxialLimit::Held { length, up, on } = limit else {
        return None;
    };
    on.rod.off(backend, (&on.guide, &on.carriage), *up, *length)
}

fn off_after(me: &str, other: &str, off: f64) -> String {
    format!("{me} is off {other} after {off:.2}mm, and nothing is in its way over those {off:.2}mm")
}

/// The most (mm³) that a part of `moving`, moved by `v`, shares with one of `stops`; what cannot be
/// measured is none.
fn common(
    scene: &Scene,
    backend: &mut impl GeometryBackend,
    (moving, stops): (&[usize], &[usize]),
    v: [f64; 3],
) -> f64 {
    let solid = |m: &usize| {
        let h = scene.handles.get(*m).copied().flatten();
        h.zip(scene.bboxes.get(*m).copied().flatten())
    };
    let mark = backend.arena_mark();
    let mut most = 0.0_f64;
    for (h, b) in moving.iter().filter_map(solid) {
        let b = BBox {
            min: std::array::from_fn(|i| b.min[i] + v[i]),
            max: std::array::from_fn(|i| b.max[i] + v[i]),
        };
        for (stop, c) in stops.iter().filter_map(solid) {
            if boxes_overlap(&b, &c) {
                let moved = backend.locate(h, [0.0; 3], 0.0, v);
                let shared = moved.and_then(|moved| backend.common_volume(moved, stop));
                let shared = shared.ok().filter(|v| v.is_finite()).unwrap_or(0.0);
                most = most.max(shared);
            }
        }
    }
    let _ = backend.arena_truncate(mark);
    most
}

/// How far (mm) `own` slides along `d` until no box of it is beside or before a box of `theirs`
/// any more: from where it stands, box by box, over gaps narrower than [`CLEAR_MARGIN_MM`].
pub(super) fn clear_of(scene: &Scene, (own, theirs): (&[usize], &[usize]), d: [f64; 3]) -> f64 {
    let bbox = |m: &usize| scene.bboxes.get(*m).copied().flatten();
    // The stretch of the slide over which two boxes overlap.
    let beside = |a: &BBox, b: &BBox| -> Option<(f64, f64)> {
        let (mut from, mut to) = (0.0_f64, f64::INFINITY);
        for i in 0..3 {
            let (lo, hi) = (b.min[i] - a.max[i], b.max[i] - a.min[i]);
            if d[i].abs() < 1e-9 {
                if lo > 0.0 || hi < 0.0 {
                    return None;
                }
                continue;
            }
            let (p, q) = (lo / d[i], hi / d[i]);
            from = from.max(p.min(q));
            to = to.min(p.max(q));
        }
        (from <= to && to.is_finite()).then_some((from, to))
    };
    let mut stretches: Vec<(f64, f64)> = Vec::new();
    for a in own.iter().filter_map(bbox) {
        for b in theirs.iter().filter_map(bbox) {
            stretches.extend(beside(&a, &b));
        }
    }
    stretches.sort_by(|p, q| p.0.total_cmp(&q.0).then(p.1.total_cmp(&q.1)));
    let mut far = 0.0_f64;
    for (from, to) in stretches {
        if from <= far + CLEAR_MARGIN_MM {
            far = far.max(to);
        }
    }
    far + CLEAR_MARGIN_MM
}

/// What `moving` meets of `theirs` when it slides `travel` mm along `d`: the samples first, then,
/// where they meet nothing, the whole way certified.
pub(super) fn way(
    scene: &Scene,
    backend: &mut impl GeometryBackend,
    shared: &mut AxialShared,
    (moving, theirs): (&[usize], &[usize]),
    d: [f64; 3],
    travel: f64,
) -> Way {
    let met = axial_sweep(scene, backend, shared, (moving, theirs), d, travel);
    if let Some(&(stop, at)) = met.hits.first() {
        return Way::Stop(stop, at);
    }
    if met.tainted {
        return Way::Open(
            "could not be confidently measured (no kernel, a near-boundary overlap, or an \
             unbuildable probe)"
                .to_string(),
        );
    }
    let key = slide_key((moving, theirs), d, travel);
    if let Some(known) = shared.certified.get(&key) {
        return known.clone();
    }
    let found = certified(scene, backend, (moving, &met.stops), d, travel);
    shared.certified.insert(key, found.clone());
    found
}

/// The slide of `moving` past the `stops`, certified between the samples.
fn certified(
    scene: &Scene,
    backend: &mut impl GeometryBackend,
    (moving, stops): (&[usize], &[usize]),
    d: [f64; 3],
    travel: f64,
) -> Way {
    let (handles, bboxes) = (scene.handles, scene.bboxes);
    let span = (0.0, travel);
    let pairs = crate::motion_check::slide_pairs(
        backend,
        handles,
        bboxes,
        (moving, stops),
        d,
        span,
        &scene.names,
    );
    let mut first: Option<(usize, f64)> = None;
    let mut open: Option<String> = None;
    for p in &pairs {
        let (a, b) = if moving.contains(&p.a) {
            (p.a, p.b)
        } else {
            (p.b, p.a)
        };
        let (own, other) = (scene.name(a), scene.name(b));
        match (p.status, p.at) {
            (Status::Pass, _) if p.certified => {}
            (Status::Fail, at) => {
                let at = at.unwrap_or(0.0);
                match runs_into(scene, backend, (a, b), d, (at, travel)) {
                    Some(s) if first.is_none_or(|(_, t)| s < t) => first = Some((b, s)),
                    Some(_) => {}
                    None => {
                        open.get_or_insert(format!(
                            "{own} touches {other} after {at:.2}mm of {travel:.2}mm, but too \
                             little for a stop"
                        ));
                    }
                }
            }
            _ => {
                open.get_or_insert(format!(
                    "whether {own} runs into {other} on its way of {travel:.2}mm is not decided \
                     between the samples"
                ));
            }
        }
    }
    match (first, open) {
        (Some((b, at)), _) => Way::Stop(b, at),
        (None, Some(why)) => Way::Open(why),
        (None, None) => Way::Clear,
    }
}

/// Where (mm, at most `to`) part `a`, found to touch `b` after `at` mm, really runs into it: they
/// share more than the allowance of a fit there. Looked for ever farther from `at`, on and back:
/// what two bodies share grows and shrinks over the thinner of them, and `at` lies anywhere in it.
fn runs_into(
    scene: &Scene,
    backend: &mut impl GeometryBackend,
    (a, b): (usize, usize),
    d: [f64; 3],
    (at, to): (f64, f64),
) -> Option<f64> {
    let steps = (0..12).map(|k| 1e-3 * f64::from(1 << k));
    let round = steps.flat_map(|step| [at + step, at - step]);
    std::iter::once(at)
        .chain(round)
        .filter(|s| (0.0..to).contains(s))
        .chain([to])
        .find(|&s| {
            let v = common(scene, backend, (&[a], &[b]), d.map(|x| x * s));
            decide_block(v) == Status::Fail
        })
}

/// A sampled slide: what it met first and whether a sample or a body could not be measured, and
/// the members it could have met (one that overlaps the body at rest is no stop).
#[derive(Clone, Debug, Default)]
pub(super) struct Sampled {
    pub hits: Vec<(usize, f64)>,
    pub tainted: bool,
    pub stops: Vec<usize>,
}

fn slide_key((moving, theirs): (&[usize], &[usize]), d: [f64; 3], travel: f64) -> SlideKey {
    let bits = d.map(f64::to_bits);
    (moving.to_vec(), theirs.to_vec(), bits, travel.to_bits())
}

/// The sampled slide: the compound of the `moving` members moves along the unit `d` up to
/// `limit` mm until it runs into the first member of `theirs`.
pub(super) fn axial_sweep(
    scene: &Scene,
    backend: &mut impl GeometryBackend,
    shared: &mut AxialShared,
    (moving, theirs): (&[usize], &[usize]),
    d: [f64; 3],
    limit: f64,
) -> Sampled {
    let key = slide_key((moving, theirs), d, limit);
    if let Some(done) = shared.sweeps.get(&key) {
        return done.clone();
    }
    let done = axial_sweep_once(scene, backend, shared, (moving, theirs), d, limit);
    shared.sweeps.insert(key, done.clone());
    done
}

/// [`axial_sweep`], measured.
fn axial_sweep_once(
    scene: &Scene,
    backend: &mut impl GeometryBackend,
    shared: &mut AxialShared,
    (moving, theirs): (&[usize], &[usize]),
    d: [f64; 3],
    limit: f64,
) -> Sampled {
    let unmeasured = Sampled {
        tainted: true,
        ..Sampled::default()
    };
    let solid = |m: usize| {
        let h = scene.handles.get(m).copied().flatten();
        h.zip(scene.bboxes.get(m).copied().flatten())
    };
    let mut out = Sampled::default();
    let mut pieces: Vec<(Handle, BBox)> = Vec::new();
    for &m in moving {
        match solid(m) {
            Some(piece) => pieces.push(piece),
            None => out.tainted = true,
        }
    }
    let Some(bb) = pieces.iter().map(|p| p.1).reduce(|x, b| BBox {
        min: std::array::from_fn(|k| x.min[k].min(b.min[k])),
        max: std::array::from_fn(|k| x.max[k].max(b.max[k])),
    }) else {
        return unmeasured;
    };
    let h = if let [(h, _)] = pieces[..] {
        h
    } else {
        let parts: Vec<Handle> = pieces.iter().map(|p| p.0).collect();
        let built = *shared
            .compounds
            .entry(parts.clone())
            .or_insert_with(|| backend.compound(&parts).map_err(|_| ()));
        match built {
            Ok(h) => h,
            Err(()) => return unmeasured,
        }
    };
    let (lo, mut far) = project(&bb, d);
    for (_, b) in theirs.iter().filter_map(|&m| solid(m)) {
        far = far.max(project(&b, d).1);
    }
    let travel = (far - lo + CLEAR_MARGIN_MM).min(limit);
    // Fine steps: a stop within the engaged length is the whole question.
    let step = (travel / 8.0).clamp(0.02, 0.5);
    if !(travel.is_finite() && step.is_finite() && step > 0.0) {
        return unmeasured;
    }
    let pieces = if pieces.len() > 1 { pieces } else { Vec::new() };
    let sweep = Sweep {
        h,
        pieces: &pieces,
        d,
        start: LIFT_EPSILON_MM,
        travel,
        step,
    };
    let mut candidates: Vec<(usize, Handle, BBox)> = Vec::new();
    let mut windows: Vec<ClearWindow> = Vec::new();
    for &c in theirs {
        let Some((ch, cb)) = solid(c) else {
            out.tainted = true;
            continue;
        };
        let mut window = ClearWindow::default();
        // A part of the partner that already overlaps the cluster at rest is not a stop.
        if boxes_overlap(&bb, &cb) {
            let at_rest = match shared.rest.get(&(h, ch)) {
                Some(&v) => v,
                None => {
                    let v = rest_overlap(backend, &sweep, (ch, &cb), &mut window);
                    shared.rest.insert((h, ch), v);
                    v
                }
            };
            match at_rest {
                Ok(v) if v.is_finite() && v <= MOTION_CLEARANCE_ALLOWANCE => {}
                Ok(v) if v.is_finite() => continue,
                _ => {
                    out.tainted = true;
                    continue;
                }
            }
        }
        out.stops.push(c);
        candidates.push((c, ch, cb));
        windows.push(window);
    }
    let swept = mesh_lift_sweep(backend, &sweep, &bb, &candidates, windows, true);
    out.hits = swept.hits;
    out.tainted |= swept.tainted;
    out
}
