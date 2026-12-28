//! Whether a hub / carriage can slide off its pin / guide ([`ClaimKind::Axial`]).
//!
//! The claimant slides along the claim axis with everything fixed to it. It is held when it runs
//! into the other body while it is still on its pin / guide, and loose when nothing is in its way
//! until it is off. Two questions, both answered by the finished geometry:
//!
//! - **How far is it held on its guide?** ([`axial_limit`]) A pin in a bore ([`super::bore`]), a
//!   tenon in a groove, read over the whole rigid bodies ([`super::body`]): a guide may be glued
//!   from several parts. The locators only say where the joint is; they decide nothing where the
//!   geometry can be measured. The part that carries the locator is read first, which is quick and
//!   enough for most; only what is not held by that is read over both bodies.
//! - **What is in its way?** Samples find most stops ([`axial_sweep`]). Where they find none, the
//!   way is certified between them ([`crate::motion_check::slide_pairs`]).
//!
//! A stop counts only while the guide is proven to hold, and only if it is in the way wherever the
//! play in the guide lets the part be ([`stays`]). The proven length is a LOWER bound: past it
//! nothing is known of the guide. So loose is said only where the part is off by the shape of both
//! ([`Rod::off`]), or clear of everything beside it, and the way there is certified clear.
//! Everything else is INDETERMINATE, with the reason.

use super::body::Body;
use super::bore::Rod;
use super::{
    boxes_overlap, decide_block, groove_engagement, mesh_lift_sweep, project, rest_overlap,
    ClearWindow, Probe, Slid, Sweep, CLEAR_MARGIN_MM, LIFT_EPSILON_MM,
};
use crate::assembly::{AssemblyGraph, RetentionClaim, SolveResult};
use crate::assembly_collision::PRESS_FIT_ALLOWANCE;
use crate::discharge::Status;
use crate::geom::{BBox, GeometryBackend, Handle};
use crate::insertion::MOTION_CLEARANCE_ALLOWANCE;
use crate::ir::{ConnectorKind, Design};
use std::collections::BTreeMap;
use std::rc::Rc;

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
}

impl Scene<'_> {
    fn is_untraced(&self, m: usize) -> bool {
        self.untraced.iter().any(|u| u.member == m)
    }

    fn name(&self, m: usize) -> String {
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
}

/// The moving members, the partner's, the direction and the length (bit patterns).
type SlideKey = (Vec<usize>, Vec<usize>, [u64; 3], u64);

/// What holds a hub / carriage on its pin / guide.
#[derive(Clone, Debug, PartialEq)]
enum Hold {
    /// The pin / guide in its bore.
    Rod(Rod),
    /// Its tenon in a groove of the guide, so far `(against, along)` the axis.
    Groove((f64, f64)),
}

/// A hold and the two bodies it was read on.
#[derive(Clone, Debug, PartialEq)]
struct Guided {
    hold: Hold,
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
/// in its hub, a slide's or a rail's guide inside the carriage's bore; for a rail also
/// [`groove_engagement`]: its carriage's tenon in a groove of the guide). `wide`: over
/// everything fixed to the connector's two parts, else on those two alone.
///
/// Where that cannot be measured (a groove open to its tenon, a tenon its section shows no
/// capture of), the locators' own length (`crate::mechanism::disengage_travel` at the solved
/// coordinate) is only quoted: it proves no stop and no slide-off.
fn axial_limit(
    scene: &Scene,
    backend: &mut impl GeometryBackend,
    shared: &mut AxialShared,
    member: usize,
    claim: &RetentionClaim,
    wide: bool,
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
    let wa = crate::assembly::world_interface_frame(design, graph, solved, conn.a, e.a)?;
    let z = wa.z_axis();
    let along = z[0] * claim.axis[0] + z[1] * claim.axis[1] + z[2] * claim.axis[2];
    // The engagement is the hub's / carriage's (the connector's second operand): a claimant on
    // the pin / guide moving along the axis is the hub moving against it.
    let dir = if member == e.a && member != e.b {
        -along
    } else {
        along
    };
    let measured = match shared.engagement.get(&(ci, wide)) {
        Some(known) => known.clone(),
        None => {
            let known = engagement(scene, backend, ci, (e.a, e.b), wide).map(Rc::new);
            shared.engagement.insert((ci, wide), known.clone());
            known
        }
    };
    if let Some(on) = measured {
        let reach = match &on.hold {
            Hold::Rod(rod) => rod.reach(),
            Hold::Groove(reach) => Some(*reach),
        };
        let up = dir > 0.0;
        if let Some((against, along)) = reach {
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
        ConnectorKind::Rail { .. } => {
            "the finished geometry does not show the `rail`'s guide inside its carriage's bore \
             nor its carriage's tenon held in a groove of its guide (rays along the axis on \
             the interfaces' diameters; rays across it from points of the carriage)"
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

/// The engagement of connector `ci` between its parts `a` (pin / guide) and `b` (hub /
/// carriage), or between everything fixed to them (`wide`).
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
    let guide = Body::of(members(a), scene.handles, scene.bboxes)?;
    let carriage = Body::of(members(b), scene.handles, scene.bboxes)?;
    let (design, solved, boxes) = (scene.design, scene.solved, scene.bboxes);
    let bodies = (&guide, &carriage);
    let rod = Rod::of_joint(design, graph, solved, backend, boxes, ci, bodies)
        .filter(|rod| rod.reach().is_some());
    // (A rail's guide that only lies loosely in a wide opening: its groove may hold it closer.)
    let close = |rod: &Rod| rod.play(0.0) == Some(0.0);
    let hold = match rod {
        Some(rod) if !matches!(kind, ConnectorKind::Rail { .. }) || close(&rod) => Hold::Rod(rod),
        rod => {
            let bodies = (&guide, &carriage, wide);
            groove_engagement(design, graph, solved, backend, boxes, ci, bodies)
                .map(Hold::Groove)
                .or(rod.map(Hold::Rod))?
        }
    };
    Some(Guided {
        hold,
        guide,
        carriage,
    })
}

/// What a body meets on its way.
#[derive(Clone, Debug, PartialEq)]
enum Way {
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
    let mut probe = Probe {
        member,
        claim: *claim,
        symmetric: false,
        hits: Vec::new(),
        tainted: false,
        unproven: None,
        held: None,
        slid: Slid::default(),
    };
    let cluster = scene.cluster;
    let body = |of: usize| (0..cluster.len()).filter(move |&m| cluster[m] == cluster[of]);
    let own: Vec<usize> = body(member).collect();
    let theirs: Vec<usize> = body(claim.partner)
        .filter(|&m| cluster[m] != cluster[member])
        .collect();
    let rider = |m: usize| m != member && scene.is_untraced(m);
    let traced: Vec<usize> = own.iter().copied().filter(|&m| !rider(m)).collect();
    let d = claim.axis;
    let t0 = std::time::Instant::now();

    // The connector's own two parts first: most stops are met within what those show.
    let near = axial_limit(scene, backend, shared, member, claim, false);
    if let Some(limit @ AxialLimit::Held { length, .. }) = &near {
        let met = axial_sweep(scene, backend, shared, (&traced, &theirs), d, *length);
        if let Some(&(stop, at)) = met.hits.first() {
            if stays(scene, backend, limit, (&traced, &met.stops), d, at) {
                probe.hits = vec![stop];
                probe.tainted = met.tainted;
                probe.slid = Slid::into(stop, at, Some(*length));
                return probe;
            }
        }
    }
    let limit = axial_limit(scene, backend, shared, member, claim, true);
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
    let (me, other) = (scene.name(member), scene.name(claim.partner));
    let undecided = |mut probe: Probe, why: Option<String>| {
        probe.tainted = true;
        probe.unproven = why.map(|why| format!("{why}; not reported retained"));
        probe
    };
    let Some(limit) = limit else {
        return undecided(probe, None);
    };
    let held_for = limit.length();
    probe.slid.held = held_for;
    if let Some(l) = held_for {
        match way(scene, backend, shared, (&traced, &theirs), d, l) {
            Way::Stop(stop, at) => {
                probe.slid = Slid::into(stop, at, held_for);
                let stops = axial_sweep(scene, backend, shared, (&traced, &theirs), d, l).stops;
                if !stays(scene, backend, &limit, (&traced, &stops), d, at) {
                    let why = format!(
                        "it runs into part #{stop} after {at:.2}mm, but there its pin / guide leaves \
                         it room to move sideways, and moved to the side it may pass that stop"
                    );
                    return undecided(probe, Some(why));
                }
                probe.hits = vec![stop];
                return probe;
            }
            Way::Open(why) => return undecided(probe, Some(why)),
            Way::Clear => probe.slid.tested = Some(l),
        }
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
    if let AxialLimit::Held { length, up, on } = &limit {
        let off = match &on.hold {
            Hold::Rod(rod) => rod.off(backend, (&on.guide, &on.carriage), *up, *length),
            Hold::Groove(_) => None,
        };
        let clear = |off: &f64| way(scene, backend, shared, (&own, &theirs), d, *off) == Way::Clear;
        if let Some(l) = off.filter(clear) {
            probe.unproven = Some(format!(
                "{FREE}: {me} is off {other} after {l:.2}mm, and nothing is in its way over those \
                 {l:.2}mm"
            ));
            (probe.slid.off, probe.slid.tested) = (Some(l), Some(l));
            return probe;
        }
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
            let conn = scene.design.connectors.get(claim.connector);
            let pivot = conn.is_some_and(|c| matches!(c.kind, ConnectorKind::Pivot { .. }));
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
    let why = match limit {
        AxialLimit::Unmeasured { declared, why } => match declared {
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
        AxialLimit::Held { length, on, .. } => {
            let hold = match on.hold {
                Hold::Rod(_) => "it is proven held on its pin / guide",
                Hold::Groove(_) => {
                    "its tenon is proven held in a groove of its guide (the capture is certified \
                     in measured sections only)"
                }
            };
            format!(
                "it runs into part #{stop} beyond the length {hold}, so that stop is not proven to \
                 be met before it leaves its guide (met after at most {at:.2}mm, held over \
                 {length:.2}mm)"
            )
        }
    };
    undecided(probe, Some(why))
}

/// How much farther (mm) than where a stop is first met it is looked for at every place.
const ON_MM: [f64; 6] = [0.0, 0.1, 0.25, 0.5, 1.0, 2.0];
/// The way past a stop is looked for at these parts of the play on 8 sides, and from the best of
/// those places on in ever smaller steps, so often.
const PLAY_PARTS: [f64; 3] = [1.0 / 3.0, 2.0 / 3.0, 1.0];
const CLOSER: usize = 48;
/// Moved aside, a part must share so much (mm³) with a stop to be held by it: more than in the middle,
/// so that a way too narrow to be found is none.
const ASIDE_MM3: f64 = 3.0 * PRESS_FIT_ALLOWANCE;

/// Whether the stop met after `at` mm holds the claimant wherever the play of its pin / guide lets it
/// be: at one place of the slide it runs into `stops` in the middle, and moved to any side as far as
/// the pin can move in its bore there ([`way_past`]). (It cannot get past that place. The pin
/// itself is one of the `stops`: a move it does not allow is none.)
fn stays(
    scene: &Scene,
    backend: &mut impl GeometryBackend,
    limit: &AxialLimit,
    (moving, stops): (&[usize], &[usize]),
    d: [f64; 3],
    at: f64,
) -> bool {
    let AxialLimit::Held { length, up, on } = limit else {
        return false;
    };
    let rod = match &on.hold {
        Hold::Rod(rod) => rod,
        Hold::Groove(_) => return true,
    };
    ON_MM.iter().map(|more| at + more).any(|s| {
        let play = rod.play(if *up { s } else { -s });
        let Some(play) = play.filter(|_| s <= *length) else {
            return false;
        };
        if play == 0.0 && s == at {
            return true;
        }
        !way_past(play, &mut |x, y| {
            let aside = rod.aside(x, y);
            let v = std::array::from_fn(|i| d[i] * s + aside[i]);
            common(scene, backend, (moving, stops), v)
        })
    })
}

/// What a part shares with the stops at a place (mm³): the most with one of them, and in all.
type Shared = (f64, f64);

/// Whether a part that can move sideways by up to `play` mm finds a place where nothing holds it,
/// from what it shares with the stops at a place `(x, y)`. In all that shrinks towards the way past
/// them and grows again where the pin is in the way, so it is followed downhill from the best of a
/// few places: out, in and round the axis.
fn way_past(play: f64, shared: &mut dyn FnMut(f64, f64) -> Shared) -> bool {
    let turned = |[x, y]: [f64; 2], by: f64| {
        let (s, c) = by.sin_cos();
        [x * c - y * s, x * s + y * c]
    };
    let eighth = std::f64::consts::FRAC_PI_4;
    let middle = [0.0, 0.0];
    let mut best = (middle, shared(0.0, 0.0));
    if best.1 .0 <= ASIDE_MM3 {
        return true;
    }
    if play <= 0.0 {
        return false;
    }
    let first = PLAY_PARTS
        .iter()
        .flat_map(|part| (0..8).map(move |k| turned([part * play, 0.0], eighth * f64::from(k))));
    for p in first {
        let v = shared(p[0], p[1]);
        if v.0 <= ASIDE_MM3 {
            return true;
        }
        if v.1 < best.1 .1 {
            best = (p, v);
        }
    }
    let (mut step, mut tries) = (0.125 * play, 0);
    while tries < CLOSER {
        let [x, y] = best.0;
        let far = x.hypot(y);
        let next: Vec<[f64; 2]> = if far > step {
            let out = |by: f64| [x * (1.0 + by / far), y * (1.0 + by / far)];
            let round = |by: f64| turned([x, y], by / far);
            vec![out(step), out(-step), round(step), round(-step)]
        } else {
            let side = |k| turned([step, 0.0], eighth * f64::from(k));
            (0..8).map(side).map(|[a, b]| [x + a, y + b]).collect()
        };
        let mut moved = false;
        for p in next {
            let back = (play / p[0].hypot(p[1])).min(1.0);
            let p = p.map(|v| v * back);
            tries += 1;
            let v = shared(p[0], p[1]);
            if v.0 <= ASIDE_MM3 {
                return true;
            }
            if v.1 < best.1 .1 {
                best = (p, v);
                moved = true;
            }
        }
        if !moved {
            step *= 0.5;
        }
    }
    false
}

/// What `moving`, moved by `v`, shares with `stops`; what cannot be measured is none.
fn common(
    scene: &Scene,
    backend: &mut impl GeometryBackend,
    (moving, stops): (&[usize], &[usize]),
    v: [f64; 3],
) -> Shared {
    let solid = |m: &usize| {
        let h = scene.handles.get(*m).copied().flatten();
        h.zip(scene.bboxes.get(*m).copied().flatten())
    };
    let mark = backend.arena_mark();
    let (mut most, mut all) = (0.0_f64, 0.0);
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
                all += shared;
            }
        }
    }
    let _ = backend.arena_truncate(mark);
    (most, all)
}

/// How far (mm) `own` slides along `d` until no box of it is beside or before a box of `theirs`
/// any more: from where it stands, box by box, over gaps narrower than [`CLEAR_MARGIN_MM`].
fn clear_of(scene: &Scene, (own, theirs): (&[usize], &[usize]), d: [f64; 3]) -> f64 {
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
fn way(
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
            decide_block(v.0) == Status::Fail
        })
}

/// A sampled slide: what it met first and whether a sample or a body could not be measured, and
/// the members it could have met (one that overlaps the body at rest is no stop).
#[derive(Clone, Debug, Default)]
struct Sampled {
    hits: Vec<(usize, f64)>,
    tainted: bool,
    stops: Vec<usize>,
}

fn slide_key((moving, theirs): (&[usize], &[usize]), d: [f64; 3], travel: f64) -> SlideKey {
    let bits = d.map(f64::to_bits);
    (moving.to_vec(), theirs.to_vec(), bits, travel.to_bits())
}

/// The sampled slide: the compound of the `moving` members moves along the unit `d` up to
/// `limit` mm until it runs into the first member of `theirs`.
fn axial_sweep(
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

#[cfg(test)]
mod tests {
    use super::*;

    // Value: protects=the way past a stop is found wherever it lies and however narrow: a tab at any
    // angle that reaches over a part by `over` holds it only where the pin does not let it move away
    // that far, and holds it where it does not by far; fails_when=only a few places round the axis
    // are tried (a tab passed between two of them counts as a stop: a false pass), or a way is claimed
    // where there is none; why_new=one of 1200 random machines passed that way; seam=none;
    // no_claim=a tab that shares between 1 and 3 mm³ with the part moved aside
    #[test]
    fn the_way_past_a_tab_is_found_at_any_angle() {
        let mut seed = 1u64;
        let mut random = |lo: f64, hi: f64| {
            seed = seed
                .wrapping_mul(6364136223846793005)
                .wrapping_add(1442695040888963407);
            lo + (hi - lo) * ((seed >> 33) as f64 / f64::from(1u32 << 31))
        };
        // What two rims share when one is `deep` in the other, and how deep they share so much.
        let shared = |thick: f64, deep: f64| thick * 6.0 * deep.max(0.0).powf(1.5);
        let let_in = |thick: f64, most: f64| (most / (6.0 * thick)).powf(2.0 / 3.0);
        for _ in 0..20000 {
            let (over, real) = (random(0.1, 8.0), random(0.1, 6.0));
            let (sin, cos) = random(0.0, std::f64::consts::TAU).sin_cos();
            let (tab, pin) = (random(0.5, 5.0), random(0.5, 5.0));
            let play = real + random(0.5, 3.0);
            let way = |most: f64| play.min(real + let_in(pin, most)) + let_in(tab, most) - over;
            let found = way_past(play, &mut |x, y| {
                let left = shared(tab, over + x * cos + y * sin);
                let past = shared(pin, x.hypot(y) - real);
                (left.max(past), left + past)
            });
            let what = format!("over {over} real {real} play {play} tab {tab} pin {pin}");
            assert!(found || way(PRESS_FIT_ALLOWANCE) <= 0.0, "missed: {what}");
            assert!(!found || way(ASIDE_MM3) >= 0.0, "made up: {what}");
        }
    }
}
