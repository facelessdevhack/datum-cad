//! Whether a hub / carriage can slide off its pin / guide ([`ClaimKind::Axial`]).
//!
//! The claimant slides along the claim axis with everything fixed to it. It is held when it runs
//! into the other body while it is still on its pin / guide, and loose when nothing is in its way
//! until it is off. Two questions, both answered by the finished geometry:
//!
//! - **How far is it on its guide?** ([`axial_limit`]) A pin in a bore, a tenon in a groove, read
//!   over the whole rigid bodies ([`super::body`]): a guide may be glued from several parts. The
//!   locators only say where the joint is; they decide nothing where the geometry can be
//!   measured. The part that carries the locator is read first, which is quick and enough for
//!   most; only what is not held by that is read over both bodies.
//! - **What is in its way?** Samples find most stops ([`axial_sweep`]). Where they find none, the
//!   way is certified between them ([`crate::motion_check::slide_pairs`]).
//!
//! A stop counts only while the guide is proven to hold. Loose is said only where the way is
//! certified clear until the part is off. Everything else is INDETERMINATE, with the reason.

use super::body::Body;
use super::{
    boxes_overlap, decide_block, groove_engagement, mesh_lift_sweep, project, rest_overlap,
    rod_engagement, ClearWindow, Probe, Sweep, CLEAR_MARGIN_MM, LIFT_EPSILON_MM,
};
use crate::assembly::{AssemblyGraph, RetentionClaim, SolveResult};
use crate::discharge::Status;
use crate::geom::{BBox, GeometryBackend, Handle};
use crate::insertion::MOTION_CLEARANCE_ALLOWANCE;
use crate::ir::{ConnectorKind, Design};
use std::collections::BTreeMap;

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
    engagement: BTreeMap<(usize, bool), Option<Engagement>>,
    /// Every sampled and every certified slide so far: a carriage on several parallel guides (a
    /// yoke on three legs) makes one claim per guide, and each slides the same body the same way.
    sweeps: BTreeMap<SlideKey, Sampled>,
    certified: BTreeMap<SlideKey, Way>,
}

/// The moving members, the partner's, the direction and the length (bit patterns).
type SlideKey = (Vec<usize>, Vec<usize>, [u64; 3], u64);

/// How far `(against, along)` the axis the hub / carriage stays on its pin / guide, and whether
/// that is a groove capture's lower bound.
type Engagement = ((f64, f64), bool);

/// How far an axial claimant may slide before it leaves its pin / guide ([`axial_limit`]).
#[derive(Clone, Debug, PartialEq)]
enum AxialLimit {
    /// Measured (mm): a pin in its bore, off it beyond that.
    Off(f64),
    /// A LOWER bound from a groove capture ([`groove_engagement`], mm): the part may stay held
    /// farther (the capture is certified in measured sections only).
    Held(f64),
    /// Not measurable (`why`). `declared`: the length (mm) the locators name, if they do.
    Unmeasured { declared: Option<f64>, why: String },
}

/// How far (mm) the axial claimant `member` may slide along the claim axis before it leaves
/// its pin / guide, read on the FINISHED pin / guide and bore ([`rod_engagement`]: a pivot's pin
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
        Some(&known) => known,
        None => {
            let known = engagement(scene, backend, ci, (e.a, e.b), wide);
            shared.engagement.insert((ci, wide), known);
            known
        }
    };
    if let Some(((against, along_pin), groove)) = measured {
        let real = if dir > 0.0 { along_pin } else { against };
        return Some(if groove {
            AxialLimit::Held(real)
        } else {
            AxialLimit::Off(real)
        });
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
             axis find no pin material within the pin's diameter, or no hub material all around \
             just outside its own)"
        }
        _ => {
            "the finished geometry does not show the `slide`'s guide inside its carriage's \
             bore (rays along the axis find no guide material within the guide's diameter, \
             or no carriage material all around just outside its own)"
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
) -> Option<Engagement> {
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
    let rod = rod_engagement(design, graph, solved, backend, boxes, ci, bodies);
    if rod.is_some() || !matches!(kind, ConnectorKind::Rail { .. }) {
        return rod.map(|r| (r, false));
    }
    groove_engagement(
        design,
        graph,
        solved,
        backend,
        boxes,
        ci,
        (&guide, &carriage, wide),
    )
    .map(|r| (r, true))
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
    if let Some(AxialLimit::Off(l) | AxialLimit::Held(l)) = near {
        let met = axial_sweep(scene, backend, shared, (&traced, &theirs), d, l);
        if let Some(&(stop, _)) = met.hits.first() {
            probe.hits = vec![stop];
            probe.tainted = met.tainted;
            return probe;
        }
    }
    let limit = axial_limit(scene, backend, shared, member, claim, true);
    if crate::ride_assembly::profiling() {
        eprintln!(
            "[assembly-profile]   retention axial #{member} on #{}: {near:?}, both bodies {limit:?}, own {} theirs {}: {:.3} s",
            claim.partner,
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
    let held_for = match limit {
        AxialLimit::Off(l) | AxialLimit::Held(l) => Some(l),
        AxialLimit::Unmeasured { .. } => None,
    };
    if let Some(l) = held_for {
        match way(scene, backend, shared, (&traced, &theirs), d, l) {
            Way::Stop(stop, _) => {
                probe.hits = vec![stop];
                return probe;
            }
            Way::Open(why) => return undecided(probe, Some(why)),
            Way::Clear => {}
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
    if let AxialLimit::Off(l) = limit {
        probe.unproven = Some(format!(
            "{FREE}: {me} is off {other} after {l:.2}mm, and nothing is in its way over those \
             {l:.2}mm"
        ));
        return probe;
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
            return probe;
        }
        Way::Open(why) => return undecided(probe, Some(why)),
        Way::Stop(stop, at) => (stop, at),
    };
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
        AxialLimit::Off(l) | AxialLimit::Held(l) => format!(
            "it runs into part #{stop} beyond the length its tenon is proven held in a groove of \
             its guide (the capture is certified in measured sections only), so that stop is \
             not proven to be met before it leaves its guide (met after at most {at:.2}mm, held over \
             {l:.2}mm)"
        ),
    };
    undecided(probe, Some(why))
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
    let from = LIFT_EPSILON_MM.min(0.5 * travel);
    let (handles, bboxes) = (scene.handles, scene.bboxes);
    let span = (from, travel);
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
            (Status::Fail, Some(at))
                if at > from && runs_into(scene, backend, (a, b), d, (at, travel)) =>
            {
                if first.is_none_or(|(_, s)| at < s) {
                    first = Some((b, at));
                }
            }
            (Status::Fail, at) => {
                open.get_or_insert(format!(
                    "{own} touches {other} after {:.2}mm of {travel:.2}mm, but they never share \
                     more than {MOTION_CLEARANCE_ALLOWANCE}mm³ there, which shows no stop",
                    at.unwrap_or(from)
                ));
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

/// Whether part `a`, met by `b` after `at` mm, really runs into it before `to`: further on they
/// share more than the allowance of a fit. (Looked for ever farther on: what two bodies share
/// grows from nothing over the thinner of them.)
fn runs_into(
    scene: &Scene,
    backend: &mut impl GeometryBackend,
    (a, b): (usize, usize),
    d: [f64; 3],
    (at, to): (f64, f64),
) -> bool {
    let part = |m: usize| scene.handles.get(m).copied().flatten();
    let (Some(ha), Some(hb)) = (part(a), part(b)) else {
        return false;
    };
    let steps = (0..12).map(|k| at + 1e-3 * f64::from(1 << k));
    let mut offsets: Vec<f64> = std::iter::once(at).chain(steps).collect();
    offsets.retain(|&s| s < to);
    offsets.push(to);
    offsets.into_iter().any(|s| {
        backend
            .locate(ha, [0.0; 3], 0.0, d.map(|x| x * s))
            .and_then(|moved| backend.common_volume(moved, hb))
            .is_ok_and(|v| decide_block(v) == Status::Fail)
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
