//! Whether a hub / carriage can slide off its pin / guide ([`ClaimKind::Axial`]).
//!
//! The claimant slides along the claim axis with everything fixed to it. It is held when it runs
//! into the other body while it is still on its pin / guide, and loose when nothing is in its way
//! until it is off. Two questions, both answered by the finished geometry:
//!
//! - **What is in its way?** Samples find most stops ([`axial_sweep`]). Where they find none, the
//!   way is certified between them ([`crate::motion_check::slide_pairs`]).
//! - **Can it leave its guide before that, or get past it?** ([`caged`]) That is one question for a
//!   pivot, a slide and a rail, asked both ways at once of the room of places round the claimant that its
//!   finished guide and the stops at both ends leave it ([`super::cage`]): a guide may be glued from several
//!   parts, so it is read on the parts that carry the locators first, which is quick and enough for most,
//!   then on all that is fixed to them. The locators only say where the joint is.
//!
//! What no room is shown for is not loose for that. Loose is said only where the part is off its pin by the shape
//! of both ([`Rod::off`]), or clear of everything beside it, and the way there is certified clear, as it is
//! drawn or turned to an angle that the message names ([`super::way_round`]). Everything else is
//! INDETERMINATE, with the reason.

use super::body::Body;
use super::bore::Rod;
use super::cage::{self, By, Carriage, Gap, Guide, Held, Seen, Source, Stops};
use super::plan_view::{steady, Arc};
use super::turns::{self, ANY};
use super::wall::Bore;
use super::way_round::WayRound;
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
use std::rc::Rc;

/// How far (mm) past the place where it touches a stop a part is in its material, and how often the way between two
/// samples is halved to find that place.
const PAST_TOUCH_MM: f64 = 0.05;
pub(super) const TOUCH_HALVINGS: usize = 8;
/// What is said of the angles that the gears of its train may keep a part from.
const IN_ITS_MATE: &str = "it is not shown that its gears stay in their mates and keep it from that angle, wherever their \
     play and the ways along their pins let them be";
/// Up to which parts of its way a slide is certified, one after the other.
const CERTIFIED: [f64; 3] = [0.25, 0.5, 1.0];
/// What is said of a `rail` that is taken at its word for its turn.
const UNSHOWN: &str = "nothing shows that its guide stops its turn";
/// How a claimant is held as long as its pin / guide does that.
const ON_ITS_GUIDE: (&str, &str) = ("it is proven held on its pin / guide", "guide");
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
    /// Mechanism connector → its engagement, measured once for both of its claims.
    engagement: BTreeMap<usize, Option<Rc<Guided>>>,
    /// The pins of those whose play was asked for, read close to the wall ([`Rod::closer`]).
    close: BTreeMap<usize, Option<Rod>>,
    /// Of a connector's hub along the pin's `+Z` or against it, from so much (mm, its bits) on: where it is off.
    off: BTreeMap<(usize, bool, u64), Option<f64>>,
    /// Every sampled and every certified slide so far: a carriage on several parallel guides (a
    /// yoke on three legs) makes one claim per guide, and each slides the same body the same way.
    sweeps: BTreeMap<SlideKey, Sampled>,
    /// Where on such a way (mm) one stop is touched.
    touched: BTreeMap<SlideKey, f64>,
    /// And over how much of it (mm) at least the answer stays the same.
    ways: BTreeMap<SlideKey, (Way, f64)>,
    /// The angles each mechanism connector can take, once they were asked for.
    turns: BTreeMap<usize, Vec<Arc>>,
    /// [`Scene::guided`].
    guided: BTreeMap<usize, Option<f64>>,
    /// The parts read round the last pin / guide.
    pub(super) seen: Seen,
    /// What keeps a claimant in its nest.
    pub(super) nests: super::nest::Lifted,
    /// What holds a member on the guide of a mechanism connector.
    caged: BTreeMap<(usize, usize), Caged>,
    /// Pivots whose end float sets the contact of a pair of pitch cones.
    pub(super) bevel_pivots: std::collections::BTreeSet<usize>,
    /// The claims on the pins of a machine with gears or racks, and the angles that its trains give it ([`super::meshed`]), once
    /// they were asked for.
    in_trains: Vec<(usize, RetentionClaim)>,
    trains: Option<super::meshed::Trains>,
}

impl AxialShared {
    pub(super) fn of(in_trains: &[(usize, RetentionClaim)]) -> AxialShared {
        AxialShared {
            in_trains: in_trains.to_vec(),
            ..AxialShared::default()
        }
    }
}

/// How far a claimant gets on its pin, if it is held both ways: along `d` (mm, least and most) and to the side.
pub(super) struct OnItsPin {
    pub d: [f64; 3],
    pub along: [f64; 2],
    /// The pin in its bore as it is read, from where to where the hub goes along its frame's `+Z`, and whether the claimant is
    /// the hub.
    read: Vec<Rod>,
    hub: [f64; 2],
    is_hub: bool,
}

impl OnItsPin {
    /// One that only says how far it slides.
    #[cfg(test)]
    pub(super) fn slides(d: [f64; 3], along: [f64; 2]) -> Self {
        Self {
            d,
            along,
            read: Vec::new(),
            hub: [0.0; 2],
            is_hub: false,
        }
    }

    /// How far (mm) at most the axis of the claimant is from that of what it is on, at the heights `at` over `frame` (in the
    /// world, `+Z` along the pin). `with_it`: they go with the claimant. `None`: nothing shows it.
    pub(super) fn aside_at(&self, frame: &Transform, at: [f64; 2], with_it: bool) -> Option<f64> {
        let pin = self.read.first()?.frame().inverse().compose(frame);
        let levels = at.map(|h| pin.apply([0.0, 0.0, h])[2]);
        Rod::aside_at(&self.read, self.hub, (levels, with_it == self.is_hub))
    }
}

/// [`OnItsPin`] of the claimant `member` with its hub at any of the angles `turns` on the pin.
pub(super) fn on_its_pin(
    scene: &Scene,
    backend: &mut impl GeometryBackend,
    shared: &mut AxialShared,
    (member, claim): (usize, &RetentionClaim),
    turns: Vec<Arc>,
) -> Option<OnItsPin> {
    let ci = claim.connector;
    if shared.turns.insert(ci, turns.clone()) != Some(turns) {
        shared.caged.retain(|of, _| of.0 != ci);
    }
    let own = scene.body(member);
    let mut theirs = scene.body(claim.partner);
    theirs.retain(|&m| scene.cluster[m] != scene.cluster[member]);
    let mut traced = own.clone();
    traced.retain(|&m| m == member || !scene.is_untraced(m));
    caged(
        scene,
        backend,
        shared,
        (member, claim),
        (&traced, &own, &theirs),
    );
    let known = shared.caged.get(&(ci, member))?;
    let d = known.d;
    let [Held::By(_, on, ..), Held::By(_, back, ..)] = &known.ways else {
        return None;
    };
    let along = [-back, *on];
    let mut room = OnItsPin {
        d,
        along,
        read: Vec::new(),
        hub: along,
        is_hub: false,
    };
    if let Some(on) = pin_in_bore(scene, backend, shared, ci) {
        room.is_hub = member != on.inner;
        let z = on.rod.frame().z_axis();
        let up = ((0..3).map(|i| z[i] * d[i]).sum::<f64>() > 0.0) == room.is_hub;
        room.hub = if up { along } else { [-along[1], -along[0]] };
        let bodies = (&on.guide, &on.carriage);
        let close = shared.close.entry(ci);
        let close = close.or_insert_with(|| on.rod.closer(backend, bodies, scene.bboxes));
        room.read = [Some(&on.rod), close.as_ref()]
            .into_iter()
            .flatten()
            .cloned()
            .collect();
    }
    Some(room)
}

/// What holds a claimant on its guide along `d`, and the other way ([`cage`]).
#[derive(Clone, Debug)]
struct Caged {
    d: [f64; 3],
    ways: [Held; 2],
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

/// The pin / guide of a claimant in its bore, and after how much (mm) of its slide it is off it by the shape of both,
/// if that shows it.
struct OnPin {
    on: Rc<Guided>,
    off: Option<f64>,
}

/// [`OnPin`] of the claimant `member`, off after `from` (mm) at least: `None` where no pin is read in its bore.
fn on_pin(
    scene: &Scene,
    backend: &mut impl GeometryBackend,
    shared: &mut AxialShared,
    (member, claim): (usize, &RetentionClaim),
    from: f64,
) -> Option<OnPin> {
    let on = pin_in_bore(scene, backend, shared, claim.connector)?;
    let z = on.rod.frame().z_axis();
    let along: f64 = (0..3).map(|i| z[i] * claim.axis[i]).sum();
    let up = (along > 0.0) == (member != on.inner);
    let ask = (claim.connector, up, from.to_bits());
    let known = shared.off.entry(ask);
    let off = *known.or_insert_with(|| on.rod.off(backend, (&on.guide, &on.carriage), up, from));
    Some(OnPin { on, off })
}

/// Why nothing is shown to keep a claimant on its guide.
fn not_on_its_guide(scene: &Scene, claim: &RetentionClaim, held: &Held) -> String {
    let turn = *held == Held::Turns;
    let open = match held {
        Held::Unknown(open) => *open,
        _ => None,
    };
    let what = match scene.design.connectors.get(claim.connector).map(|c| c.kind) {
        Some(ConnectorKind::Rail { .. }) if turn => {
            return "its guide leaves it free to turn, and turned it may pass what is in its way"
                .to_string();
        }
        Some(ConnectorKind::Rail { .. }) => {
            "the `rail`'s guide inside its carriage's bore nor its carriage's tenon held in a groove of \
             its guide"
        }
        Some(ConnectorKind::Pivot { .. }) => "the `pivot`'s pin inside its hub",
        _ => "the `slide`'s guide inside its carriage's bore",
    };
    let how = match open {
        Some(open) => format!(
            "moved {} from where it stands nothing of {} is seen in its way",
            crate::mounting::direction_words(open),
            scene.name(claim.partner)
        ),
        None => "moved to the side or turned a little it may leave it".to_string(),
    };
    format!("the finished geometry does not show {what} ({how})")
}

/// The [`engagement`] of connector `ci`, read once.
fn pin_in_bore(
    scene: &Scene,
    backend: &mut impl GeometryBackend,
    shared: &mut AxialShared,
    ci: usize,
) -> Option<Rc<Guided>> {
    if let Some(known) = shared.engagement.get(&ci) {
        return known.clone();
    }
    let e = scene.graph.edges.iter().find(|e| e.connector == ci)?;
    let known = engagement(scene, backend, ci, (e.a, e.b)).map(Rc::new);
    shared.engagement.insert(ci, known.clone());
    known
}

/// The parts that count as guide on the side of part `of`: that one, and what is attached to the `pin` of a
/// pivot; with `wide` everything that is fixed to it.
fn guiding(scene: &Scene, of: usize, (pin, wide): (bool, bool)) -> Vec<usize> {
    if wide {
        // (A part that stands at its modeled angle only is read at no angle.)
        let cluster = scene.cluster;
        let fixed = |m: &usize| cluster[*m] == cluster[of] && !scene.is_untraced(*m);
        return (0..cluster.len())
            .filter(|m| *m == of || fixed(m))
            .collect();
    }
    // A pinion can carry the pivot locator while its motor's shaft is a separate reference
    // attached to it.
    let shaft = |e: &&crate::assembly::AssemblyEdge| {
        let kind = scene.design.connectors.get(e.connector).map(|c| c.kind);
        e.a == of && matches!(kind, Some(ConnectorKind::Attach)) && !scene.is_untraced(e.b)
    };
    let shafts = scene.graph.edges.iter().filter(|_| pin).filter(shaft);
    std::iter::once(of).chain(shafts.map(|e| e.b)).collect()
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
) -> Option<Guided> {
    let kind = scene.design.connectors.get(ci)?.kind;
    let (graph, cluster) = (scene.graph, scene.cluster);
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
    let body = |of: usize| Body::of(guiding(scene, of, (false, true)), scene.handles, boxes);
    let bodies = [body(sides[0].1)?, body(sides[1].1)?];
    let read = |[inner, outer]: [usize; 2]| {
        let (guide, carriage) = (&bodies[inner], &bodies[outer]);
        let rod = Rod::read(backend, (guide, carriage), frame, radii, boxes)?;
        let guided = Guided {
            inner: sides[inner].1,
            guide: guide.clone(),
            carriage: carriage.clone(),
            rod,
        };
        Some((guided.rod.play_here()?, guided))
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
    let own = scene.body(member);
    let mut theirs = scene.body(claim.partner);
    theirs.retain(|&m| scene.cluster[m] != scene.cluster[member]);
    let rider = |m: usize| m != member && scene.is_untraced(m);
    let traced: Vec<usize> = own.iter().copied().filter(|&m| !rider(m)).collect();
    let d = cage::direction(claim.axis);
    let bodies = (&traced[..], &own[..], &theirs[..]);
    let drawn = drawn(scene, backend, shared, bodies, d);
    let (held, closed) = caged(scene, backend, shared, (member, claim), bodies);
    let asked = Asked {
        claim: (member, claim),
        moving: &traced,
        own: &own,
        stops: &drawn.sampled.stops,
        met: drawn.met,
    };
    let shown = ((&held, closed), &drawn);
    if let Some(done) = in_its_room(scene, backend, shared, &asked, shown, &theirs) {
        return done;
    }
    let probe = Probe::new(member, claim);
    let mut probe = past_its_room(
        scene,
        backend,
        shared,
        probe,
        &asked,
        (&held, &drawn),
        &theirs,
    );
    if let (Held::Unknown(open), true) = (&held, probe.tainted) {
        probe.slid.open = *open;
    }
    probe
}

/// What becomes of a claimant that its room is not shown to hold (`held`): off its pin / guide with nothing in its
/// way, or undecided, and why.
fn past_its_room(
    scene: &Scene,
    backend: &mut impl GeometryBackend,
    shared: &mut AxialShared,
    mut probe: Probe,
    asked: &Asked,
    (held, drawn): (&Held, &Drawn),
    theirs: &[usize],
) -> Probe {
    let (member, claim) = asked.claim;
    let kind = scene.design.connectors.get(claim.connector).map(|c| c.kind);
    let on_a_rail = matches!(kind, Some(ConnectorKind::Rail { .. }));
    let bodies = (asked.own, theirs);
    let (me, other) = (scene.name(member), scene.name(claim.partner));
    let undecided = |mut probe: Probe, why: String| {
        probe.tainted = true;
        probe.unproven = Some(format!("{why}; not reported retained"));
        probe
    };
    let over = match held {
        Held::Ends(over) => Some(*over),
        Held::Passes(_) | Held::Apart(..) => drawn.met.map(|met| met.1),
        _ => None,
    };
    // (What holds a carriage on a rail is no pin, unless it turns or slides off it.)
    let as_a_pin = !on_a_rail || matches!(held, Held::Turns | Held::Beside(..));
    let mut pin: Option<OnPin> = None;
    probe.slid.held = over;
    // (A room that is passed at its stop may be another one than that of the pin: then it is off that before.)
    for from in over.into_iter().chain([0.0]).filter(|_| as_a_pin) {
        let on = on_pin(scene, backend, shared, asked.claim, from);
        let off = on.as_ref().and_then(|pin| pin.off);
        if let Some(off) = clear_off(scene, backend, shared, bodies, claim, off) {
            return probe.slid_off(&me, &other, off);
        }
        if pin.as_ref().is_none_or(|pin| pin.off.is_none()) {
            pin = on;
        }
        if off.is_some() && matches!(held, Held::Ends(_)) {
            break;
        }
    }
    // (What moves with it, but stands at its modeled angle only, stops it at no angle.)
    let rider = |m: &usize| *m != member && scene.is_untraced(*m);
    let riders: Vec<usize> = asked.own.iter().copied().filter(rider).collect();
    let declared = locators_say(scene, member, claim);
    let to = steady(clear_of(scene, bodies, claim.axis)).max(declared.unwrap_or(0.0));
    let d = cage::direction(claim.axis);
    let all = way(scene, backend, shared, bodies, d, to);
    // (And before it runs into anything itself, while it is on its guide.)
    let alone = |at: f64| drawn.met.is_none_or(|met| at < met.1) && over.is_none_or(|o| at <= o);
    if let (false, Way::Stop(stop, at)) = (riders.is_empty(), &all) {
        let note = crate::mechanism::untraced_note(scene.untraced, &riders);
        if let Some(note) = note.filter(|_| alone(*at)) {
            probe.slid.tested = Some(to);
            let why = format!(
                "only a part moving with it runs into part #{stop}: {note}, so it proves no stop at every \
                 angle"
            );
            return undecided(probe, why);
        }
    }
    let (stop, at) = match all {
        Way::Clear => {
            probe.slid.tested = Some(to);
            // (A pin that is not found where the locators say: that comes first.)
            if let (Some(ConnectorKind::Pivot { .. }), None) = (kind, &pin) {
                let why = not_on_its_guide(scene, claim, held);
                let why = format!(
                    "nothing is in its way over {to:.2}mm, but {why}, so how far it is on its pin is not known"
                );
                return undecided(probe, why);
            }
            probe.unproven = Some(format!(
                "{FREE}: nothing is in the way of {me} over {to:.2}mm, until it is clear of {other}"
            ));
            probe.slid.off = Some(to);
            return probe;
        }
        Way::Open(_) | Way::Stop(..) if drawn.met.is_some() => drawn.met.unwrap_or_default(),
        Way::Open(why) => {
            // (Turned to another angle it may well be loose.)
            if let Some(pin) = &pin {
                if let Past::Loose(free) = past_it(scene, backend, shared, (pin, to), asked, held) {
                    probe.comes_off(free);
                    return probe;
                }
            }
            return undecided(probe, why);
        }
        Way::Stop(stop, at) => (stop, at),
    };
    probe.slid = Slid::into(stop, at, over);
    if let Some(pin) = &pin {
        let asked = Asked {
            met: Some((stop, at)),
            ..*asked
        };
        let past = past_it(scene, backend, shared, (pin, to), &asked, held);
        // (A screwed part at its modeled angle only is no stop: `prove_retention` says so.)
        if scene.is_untraced(stop) && !matches!(past, Past::Loose(_)) {
            probe.hits = vec![stop];
            return probe;
        }
        match past {
            Past::Loose(free) => {
                probe.comes_off(free);
                return probe;
            }
            Past::Open(why, passes) if !matches!(held, Held::Unknown(_)) => {
                probe.slid.passes = passes;
                return undecided(probe, why);
            }
            Past::Open(..) => {}
        }
    }
    let why = not_on_its_guide(scene, claim, held);
    let why = match declared {
        Some(l) if at > l => format!(
            "it runs into part #{stop} after at most {at:.2}mm, but {why}, so that stop is not proven to \
             be met before it leaves its guide"
        ),
        _ => format!(
            "it runs into part #{stop} within the engaged length its locators declare, but {why}, so that \
             stop is not proven to be met before it leaves its guide (met after at most {at:.2}mm, \
             declared {})",
            declared.map_or("none".to_string(), |l| format!("{l:.2}mm"))
        ),
    };
    undecided(probe, why)
}

/// How far (mm) the locators of its joint let the claimant slide until they part: only quoted, it proves nothing.
fn locators_say(scene: &Scene, member: usize, claim: &RetentionClaim) -> Option<f64> {
    let (design, graph, solved) = (scene.design, scene.graph, scene.solved);
    let ci = claim.connector;
    let conn = design.connectors.get(ci)?;
    let e = graph.edges.iter().find(|e| e.connector == ci)?;
    let z = world_interface_frame(design, graph, solved, conn.a, e.a)?.z_axis();
    let along: f64 = (0..3).map(|i| z[i] * claim.axis[i]).sum();
    // (The locators are the pin's and the hub's: a claimant on the pin moves the other way.)
    let on_the_pin = member == e.a && member != e.b;
    let dir = if on_the_pin { -along } else { along };
    let values = crate::mechanism::joint_values(design, graph, solved);
    let at = values.get(conn.kind.mech_joint()?).cloned().flatten();
    let at = at.and_then(|v| v.first().copied()).unwrap_or(0.0);
    crate::mechanism::disengage_travel(design, ci, at, dir)
}

/// Why a stop met after `at` (mm) holds nothing where the claimant is `held` over `length` only.
pub(super) fn beyond((stop, at): (usize, f64), (held, guide): (&str, &str), length: f64) -> String {
    format!(
        "it runs into part #{stop} beyond the length {held}, so that stop is not proven to be met \
         before it leaves its {guide} (met after at most {at:.2}mm, held over {length:.2}mm)"
    )
}

/// The claim as its room shows it (`held`; `closed`: it is held the other way, too): held, off its guide, or
/// undecided. `None`: that is to be asked otherwise.
fn in_its_room(
    scene: &Scene,
    backend: &mut impl GeometryBackend,
    shared: &mut AxialShared,
    asked: &Asked,
    ((held, closed), drawn): ((&Held, bool), &Drawn),
    theirs: &[usize],
) -> Option<Probe> {
    let (member, claim) = asked.claim;
    let mut probe = Probe::new(member, claim);
    if let Some((stop, at)) = drawn.met {
        probe.slid = Slid::into(stop, at, None);
    }
    let conn = scene.design.connectors.get(claim.connector)?;
    let on_a_rail = matches!(conn.kind, ConnectorKind::Rail { .. });
    let undecided = |mut probe: Probe, why: String| {
        probe.tainted = true;
        probe.unproven = Some(format!("{why}; not reported retained"));
        Some(probe)
    };
    if let Held::By(by, at, room, _) | Held::Beside(by, at, room, _) = held {
        let stop = asked.named(by)?;
        if matches!(held, Held::Beside(..)) {
            let off = on_pin(scene, backend, shared, asked.claim, 0.0).and_then(|pin| pin.off);
            let off = off.filter(|off| off < at);
            // (Off it by the shape of both, and as far to the side as the pin is thick: whether it comes off is asked.)
            let wide = crate::mechanism::interface_diameter(scene.design, conn.a);
            let far = wide.is_some_and(|wide| room.play >= wide / 2.0);
            if let Some(off) = off.filter(|_| far) {
                if !(on_a_rail && is_by_its_guide(scene, backend, shared, asked.claim, off)) {
                    return None;
                }
            }
            let off = off.map(|off| format!("it is off its pin / guide after {off:.2}mm, but "));
            let why = format!(
                "{}part #{stop} stops it after {at:.2}mm, and until there it can move by up to {:.2}mm to the \
                 side, so it is not shown to be on its pin / guide all that way",
                off.unwrap_or_default(),
                room.play
            );
            return undecided(probe, why);
        }
        let word = room.turn.is_none() && on_a_rail;
        let word = word && turns_of(scene, backend, shared, claim.connector) == [ANY];
        probe.held = word.then(|| format!("stopped by part #{stop}, at every angle: {UNSHOWN}"));
        probe.hits = vec![stop];
        probe.tainted = drawn.sampled.tainted;
        probe.slid = probe.slid.and((stop, *at));
        probe.slid.held = Some(*at);
        // (From a room that is open the other way it may get out and come back beside it.)
        probe.slid.room = closed.then_some(*room);
        return Some(probe);
    }
    let met = drawn.met?;
    let (why, passes, over) = match held {
        Held::Passes(gap) if on_a_rail => {
            let (why, passes) = past(gap, ("rail", "pin / guide"));
            (format!("{}, but {why}", asked.runs()), passes, None)
        }
        Held::Ends(over) if on_a_rail => {
            let held = "its tenon is proven held in a groove of its guide";
            (beyond(met, (held, "guide"), *over), None, Some(*over))
        }
        Held::Apart(..) => {
            let why =
                "its guide may leave it more room where it goes back, and from there it may come \
                       on past that stop";
            (format!("{}, but {why}", asked.runs()), None, None)
        }
        _ => return None,
    };
    // (A screwed part at its modeled angle only is none: `prove_retention` says so.)
    if scene.is_untraced(met.0) {
        probe.hits = vec![met.0];
        return Some(probe);
    }
    // (Where its guide ends before the stop, a pin shows whether it is off there.)
    let pin = over.and_then(|over| on_pin(scene, backend, shared, asked.claim, over));
    let bodies = (asked.own, theirs);
    let off = pin.and_then(|pin| clear_off(scene, backend, shared, bodies, claim, pin.off));
    let off = off.filter(|&off| !is_by_its_guide(scene, backend, shared, asked.claim, off));
    if let Some(off) = off {
        return Some(probe.slid_off(&scene.name(member), &scene.name(claim.partner), off));
    }
    (probe.slid.passes, probe.slid.held) = (passes, over);
    undecided(probe, why)
}

/// What a claimant meets one way as it is drawn.
pub(super) struct Drawn {
    pub to: f64,
    /// Certified between the samples, too.
    pub found: Way,
    pub met: Option<(usize, f64)>,
    pub sampled: Sampled,
}

/// What `traced` meets of `theirs` along `d` until the whole body `own` is clear of them.
pub(super) fn drawn(
    scene: &Scene,
    backend: &mut impl GeometryBackend,
    shared: &mut AxialShared,
    (traced, own, theirs): (&[usize], &[usize], &[usize]),
    d: [f64; 3],
) -> Drawn {
    let to = steady(clear_of(scene, (own, theirs), d));
    let sampled = axial_sweep(scene, backend, shared, (traced, theirs), d, to);
    let found = way(scene, backend, shared, (traced, theirs), d, to);
    Drawn {
        to,
        met: match found {
            Way::Stop(stop, at) => Some((stop, at)),
            _ => None,
        },
        found,
        sampled,
    }
}

/// What holds the claimant along its claim, in the room that its finished guide and what is in its way leave it
/// ([`cage`]): asked both ways at once, on the connector's own two parts first, then on all that is
/// fixed to them. And whether it is held the other way, too.
fn caged(
    scene: &Scene,
    backend: &mut impl GeometryBackend,
    shared: &mut AxialShared,
    (member, claim): (usize, &RetentionClaim),
    bodies: (&[usize], &[usize], &[usize]),
) -> (Held, bool) {
    let d = cage::direction(claim.axis);
    let ask = (claim.connector, member);
    if !shared.caged.contains_key(&ask) {
        let ways = both_ways(scene, backend, shared, (member, claim), bodies);
        let unknown = [Held::Unknown(None), Held::Unknown(None)];
        let ways = ways.unwrap_or(unknown);
        shared.caged.insert(ask, Caged { d, ways });
    }
    let Some(known) = shared.caged.get(&ask) else {
        return (Held::Unknown(None), false);
    };
    let along: f64 = (0..3).map(|i| known.d[i] * d[i]).sum();
    let way = known.ways[usize::from(along < 0.0)].clone();
    (way, known.ways.iter().all(Held::is_held))
}

/// Along `d`, or the other way.
fn drawn_way(d: [f64; 3], k: usize) -> [f64; 3] {
    match k {
        0 => d,
        _ => cage::direction(d.map(|v| -v)),
    }
}

/// [`caged`], along the claim and the other way.
fn both_ways(
    scene: &Scene,
    backend: &mut impl GeometryBackend,
    shared: &mut AxialShared,
    (member, claim): (usize, &RetentionClaim),
    (traced, own, theirs): (&[usize], &[usize], &[usize]),
) -> Option<[Held; 2]> {
    let ci = claim.connector;
    let conn = scene.design.connectors.get(ci)?;
    let (pair, joint) = scene.joined(ci)?;
    let rail = matches!(conn.kind, ConnectorKind::Rail { .. });
    let pivot = matches!(conn.kind, ConnectorKind::Pivot { .. });
    let d = cage::direction(claim.axis);
    let drawn = [0, 1]
        .map(|k| drawn_way(d, k))
        .map(|d| drawn(scene, backend, shared, (traced, own, theirs), d));
    if drawn.iter().all(|drawn| drawn.found == Way::Clear) {
        return None;
    }
    let mut theirs = theirs.to_vec();
    theirs.retain(|&m| !scene.is_untraced(m));
    let stops = [0, 1].map(|k| in_order(scene, &drawn[k].sampled.stops, drawn[k].met));
    // (The samples are far apart. How far a gear gets out of its mate has to be known better.)
    let mut met = drawn.each_ref().map(|drawn| drawn.met);
    let rolls = |joint| crate::path_rail::seat::is_rolled(scene.graph, joint);
    if !scene.graph.gears.is_empty() || conn.kind.mech_joint().is_some_and(rolls) {
        let bevel = conn
            .kind
            .mech_joint()
            .is_some_and(|j| shared.bevel_pivots.contains(&j));
        // First place to try for a stop, in mm beyond contact. The cage must still prove it there.
        let past = if bevel {
            3.0 * super::wall::LEVEL_MM
        } else {
            PAST_TOUCH_MM
        };
        for (k, met) in met.iter_mut().enumerate() {
            let d = drawn_way(d, k);
            let Some((stop, at)) = met else {
                continue;
            };
            let ask = slide_key((traced, &[*stop]), d, *at);
            let known = shared.touched.get(&ask).copied();
            let touch = known.unwrap_or_else(|| {
                touches(scene, backend, (traced, *stop), d, (*at, TOUCH_HALVINGS))
            });
            shared.touched.insert(ask, touch);
            *at = at.min(touch + past);
        }
    }
    let way = |k: usize| {
        let stops = Stops {
            parts: &stops[k],
            from: met[k].map_or(0.0, |m| m.1),
            to: drawn[k].to,
        };
        Some(stops).filter(|s| drawn[k].found != Way::Clear && !s.parts.is_empty())
    };
    let carriage = Carriage {
        parts: (member, claim.partner),
        bodies: (traced, &theirs),
        d,
        ways: [way(0), way(1)],
    };
    // The turns of the hub against its pin; what moves may be the pin.
    let is_pin = scene.cluster[member] == scene.cluster[pair[0]];
    let turns = turns_of(scene, backend, shared, ci);
    let turns: Vec<Arc> = match is_pin && turns != [ANY] {
        true => turns.iter().map(|&(a, b)| (-b, -a)).collect(),
        false => turns,
    };
    let pin = bore_of(scene, conn, is_pin);
    // (A second guide of the same two bodies stops the turn, as far as both leave it.)
    let tied = beside_it(scene, ci).filter(|_| turns != [ANY]);
    let measured = rail || tied.is_some();
    let [mine, other] = if is_pin { pair } else { [pair[1], pair[0]] };
    let parts = |wide: bool| {
        let own = guiding(scene, mine, (pivot && is_pin, wide));
        let mut theirs = guiding(scene, other, (pivot && !is_pin, wide));
        // (How far a guide lets a carriage turn is read on what is there at every angle.)
        theirs.retain(|&m| !rail || !scene.is_untraced(m));
        (own, theirs)
    };
    let read = Read {
        parts: [parts(false), parts(true)],
        joint,
        turns: if tied.is_some() { &[ANY] } else { &turns },
        measured,
        pin,
        tied,
    };
    let mut source = Source {
        scene,
        backend,
        seen: &mut shared.seen,
    };
    Some(rooms(&mut source, &carriage, &read))
}

/// The pin and the bore that the locators of `conn` are, if they are round ones. `still`: it is the pin that moves.
fn bore_of(scene: &Scene, conn: &crate::ir::Connector, still: bool) -> Option<Bore> {
    let radius = |i| Some(crate::mechanism::interface_diameter(scene.design, i)? / 2.0);
    let (a, b) = radius(conn.a).zip(radius(conn.b))?;
    let (pin, bore) = (a.min(b), a.max(b));
    Some(Bore { still, pin, bore })
}

/// Whether a claimant that is off its guide after `at` mm by the shape of its locators is still by a wall as close as that
/// guide ([`cage::is_by_its_guide`]): then it is not shown to be loose. Off a pin it is off its guide, whatever else is near.
fn is_by_its_guide(
    scene: &Scene,
    backend: &mut impl GeometryBackend,
    shared: &mut AxialShared,
    (member, claim): (usize, &RetentionClaim),
    at: f64,
) -> bool {
    let Some((pair, joint)) = scene.joined(claim.connector) else {
        return false;
    };
    let is_first = scene.cluster[member] == scene.cluster[pair[0]];
    let [mine, other] = if is_first { pair } else { [pair[1], pair[0]] };
    let [own, theirs] = [mine, other].map(|m| guiding(scene, m, (false, true)));
    let mut source = Source {
        scene,
        backend,
        seen: &mut shared.seen,
    };
    let conn = scene.design.connectors.get(claim.connector);
    let pin = conn.and_then(|conn| bore_of(scene, conn, is_first));
    if pin.is_some_and(|pin| cage::pin_of(&mut source, &joint, (&own, &theirs), pin).is_some()) {
        return false;
    }
    let d = cage::direction(claim.axis);
    let of = ((member, claim.partner), &joint, d);
    cage::is_by_its_guide(&mut source, (&own, &theirs), of, at)
}

/// How far (mm) from the axis of the `slide` that is connector `ci` that of another `slide` or `rail` of the same two bodies
/// is, if there is one: the farthest.
fn beside_it(scene: &Scene, ci: usize) -> Option<f64> {
    let kind = |c: usize| scene.design.connectors.get(c).map(|c| c.kind);
    if !matches!(kind(ci), Some(ConnectorKind::Slide { .. })) {
        return None;
    }
    let ([a, b], joint) = scene.joined(ci)?;
    let home = joint.inverse();
    let own = [scene.cluster[a], scene.cluster[b]];
    let others = scene.graph.edges.iter().filter(|e| {
        let guides = matches!(
            kind(e.connector),
            Some(ConnectorKind::Slide { .. } | ConnectorKind::Rail { .. })
        );
        let bodies = [scene.cluster[e.a], scene.cluster[e.b]];
        guides && e.connector != ci && (bodies == own || bodies == [own[1], own[0]])
    });
    let far = others.filter_map(|e| {
        let at = home.apply(scene.joined(e.connector)?.1.trans);
        Some(at[0].hypot(at[1]))
    });
    far.reduce(f64::max)
}

/// What there is to read of a guide.
pub(super) struct Read<'a> {
    /// The parts that guide, of both bodies: those that carry the locators, and all that is fixed to them.
    pub parts: [(Vec<usize>, Vec<usize>); 2],
    pub joint: Transform,
    /// The angles that the machine leaves the claimant about the `z` axis of the joint, and whether its guide may
    /// leave it less.
    pub turns: &'a [Arc],
    pub measured: bool,
    /// If its locators are a pin and its bore. (Which of a `rail`'s is what, and whether any is, they do not say.)
    pub pin: Option<Bore>,
    /// How far (mm) away another guide of the same two bodies is that stops the turn ([`beside_it`]).
    pub tied: Option<f64>,
}

/// What holds the `carriage` in the room that its guide leaves it, on the parts that carry the locators first.
pub(super) fn rooms(
    source: &mut Source<impl GeometryBackend>,
    carriage: &Carriage,
    read: &Read,
) -> [Held; 2] {
    let t0 = std::time::Instant::now();
    let guides = |about: Option<Transform>, by: By| {
        let wide = (read.parts.iter()).skip(usize::from(read.parts[0] == read.parts[1]));
        wide.map(|(mine, other)| Guide {
            parts: (mine, other),
            about,
            turns: if about.is_some() { read.turns } else { &[ANY] },
            // (A round pin is asked at every angle.)
            measured: read.measured && !matches!(by, By::Pin(_)),
            by,
        })
        .collect::<Vec<_>>()
    };
    let joint = Some(read.joint);
    let ways = match read.pin {
        // About its pin, and only as far out as that reaches. (Else it may be held by something beside its pin.)
        Some(pin) if !read.measured => vec![
            guides(joint, By::Pin(pin)),
            (guides(joint, By::BesidePin(pin, read.joint))
                .pop()
                .into_iter())
            .collect(),
        ],
        Some(_) if read.tied.is_some() => vec![guides(None, By::Near), guides(joint, By::Near)],
        // About the middle of all that guides it. (One that turns far turns about its pin.) Where its locators are a
        // pin and its bore, whichever of the two has it, then as one that may get thinner.
        Some(pin) => {
            let (mine, other) = &read.parts[1];
            match cage::pin_of(source, &read.joint, (mine, other), pin) {
                Some(of) => vec![
                    guides(None, By::BesidePin(of, read.joint)),
                    guides(joint, By::BesidePin(of, read.joint)),
                    // (On all that is fixed to both at once: the rest of the ways says what the two alone do.)
                    (guides(joint, By::Pin(of)).pop().into_iter()).collect(),
                ],
                None => vec![guides(None, By::Near), guides(joint, By::Near)],
            }
        }
        None if read.measured => vec![guides(None, By::Near), guides(joint, By::Near)],
        None => vec![guides(joint, By::Near)],
    };
    let mut best = [Held::Unknown(None), Held::Unknown(None)];
    let mut left = cage::LEFT;
    for guides in ways {
        // What another reading of the same guide may still say.
        let open = |held: &Held| match held {
            Held::Unknown(_) | Held::Beside(..) => true,
            Held::Ends(_) => !read.measured,
            Held::Turns => read.turns != [ANY],
            _ => false,
        };
        // (And a rail on a pin that did not hold is asked as one.)
        let as_a_pin = read.measured && guides.iter().all(|guide| matches!(guide.by, By::Pin(_)));
        let open = |held: &Held| open(held) || (as_a_pin && !held.is_held());
        let mut asked = carriage.ways.iter().zip(&best);
        if !asked.any(|(way, held)| way.is_some() && open(held)) {
            continue;
        }
        // (Another question: with work of its own.)
        if as_a_pin {
            left = cage::LEFT;
        }
        let mut new = cage::held(source, carriage, &guides, &mut left);
        if as_a_pin {
            // (Why it does not hold is said by the readings of a rail.)
            new = new.map(|held| {
                Some(held)
                    .filter(Held::is_held)
                    .unwrap_or(Held::Unknown(None))
            });
        }
        if crate::ride_assembly::profiling() {
            eprintln!(
                "[assembly-profile]     its room, in {} readings: {new:?}, {left} left: {:.3} s",
                guides.len(),
                t0.elapsed().as_secs_f64()
            );
        }
        cage::better(&mut best, new);
    }
    // On two rods whose bores get wider: as long as neither rod gets as far to the side as it is thick from its middle,
    // both let it turn no farther than that. (The other one is asked the same.)
    if let (Some(pin), Some(apart), false) = (read.pin, read.tied, carriage.is_held(&best)) {
        let turn = (2.0 * pin.pin / apart).min(1.0).asin();
        let turns = [(-turn, turn)];
        let (mine, other) = &read.parts[1];
        let guide = Guide {
            parts: (mine, other),
            about: joint,
            turns: &turns,
            measured: false,
            by: By::Pin(pin),
        };
        let new = cage::held(source, carriage, &[guide], &mut cage::LEFT.clone());
        let stays = |held: &Held| match held {
            Held::By(_, _, room, _) => room.play <= pin.pin,
            _ => false,
        };
        if new.iter().all(stays) {
            best = new;
        }
    }
    best
}

/// The `stops`, the one that is `met` first first: it is the one to name.
pub(super) fn in_order(scene: &Scene, stops: &[usize], met: Option<(usize, f64)>) -> Vec<usize> {
    let mut stops = stops.to_vec();
    stops.retain(|&m| !scene.is_untraced(m));
    stops.sort_by_key(|&m| met.is_none_or(|met| met.0 != m));
    stops
}

/// A stop met on a claimant's way, and all that is asked of it.
#[derive(Clone, Copy)]
pub(super) struct Asked<'a> {
    pub claim: (usize, &'a RetentionClaim),
    /// The claimant's body: what of it proves a stop, and all of it.
    pub moving: &'a [usize],
    pub own: &'a [usize],
    /// The parts of the partner's body that may stop it.
    pub stops: &'a [usize],
    /// What it runs into as it is drawn, and the first of it: which part, after how far (mm).
    pub met: Option<(usize, f64)>,
}

impl Asked<'_> {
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

/// Why the stop that the claimant runs into is not shown to hold it (`held`), or an angle at which it comes
/// off its `pin`; `to`: how far (mm) it slides at most.
fn past_it(
    scene: &Scene,
    backend: &mut impl GeometryBackend,
    shared: &mut AxialShared,
    (pin, to): (&OnPin, f64),
    asked: &Asked,
    held: &Held,
) -> Past {
    let OnPin { on, off } = pin;
    let to = off.unwrap_or(to);
    let (member, claim) = asked.claim;
    let joint = scene.design.connectors.get(claim.connector).map(|c| c.kind);
    let runs = asked.runs();
    let stops = in_order(scene, asked.stops, asked.met);
    let hub = member != on.inner;
    let t0 = std::time::Instant::now();
    let turns = turns_of(scene, backend, shared, claim.connector);
    // The angles that its gears give it as they are drawn, where it is not shown that they hold it there: loose at one of
    // these it is loose, past them it may be.
    let trains = shared.trains.as_ref();
    let in_mesh = trains.and_then(|trains| trains.unshown(scene, claim.connector));
    let round = |turns: &Vec<Arc>| {
        WayRound::new(
            (on.rod.frame(), hub),
            (asked.moving, &stops),
            (claim.axis, to),
            turns.clone(),
        )
    };
    let mut all = round(in_mesh.as_ref().unwrap_or(&turns));
    // (That something not drawn stops the turn of a `rail` may be so: it is not loose.)
    let by_its_word = matches!(joint, Some(ConnectorKind::Rail { .. })) && turns == [ANY];
    let joint = joint.map_or("joint", |kind| kind.name());
    let mut kept = None;
    let mut source = Source {
        scene,
        backend,
        seen: &mut shared.seen,
    };
    let mut free = all.free_turns(&mut source, (0.0, to));
    let certain = in_mesh.is_some().then_some(free.len());
    if in_mesh.is_some() {
        all = round(&turns);
        free.extend(all.free_turns(&mut source, (0.0, to)));
    }
    for (k, (turn, way)) in free.into_iter().enumerate() {
        let by_so_much = all.written(turn);
        let way = way.map_or_else(|| all.turns_to(turn), |stop| Err(Some(stop)));
        let by = format!(
            "with its `{joint}` turned by {:.1}deg",
            by_so_much.to_degrees()
        );
        let past_its_gears = certain.is_some_and(|certain| k >= certain);
        if by_its_word || past_its_gears {
            let unshown = if past_its_gears { IN_ITS_MATE } else { UNSHOWN };
            let why = format!("{runs}, but {by} nothing is seen in its way, and {unshown}");
            kept = Some((why, Passes::Turned(by_so_much)));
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
                Passes::Turned(by_so_much),
            ));
            continue;
        }
        if let Some((off, free)) = comes_off(scene, backend, &all, asked, (*off, turn)) {
            return Past::Loose(Free {
                why: format!("{by} from where it is drawn, {free} (as it is drawn, {runs})"),
                turned: by_so_much,
                off,
            });
        }
    }
    if crate::ride_assembly::profiling() {
        eprintln!(
            "[assembly-profile]     no way off at a free angle: {:.3} s",
            t0.elapsed().as_secs_f64()
        );
    }
    if let Some((why, passes)) = kept {
        return Past::Open(why, Some(passes));
    }
    let gap = match (held, asked.met) {
        // (The turn of the hub against its pin, the shorter way round.)
        (Held::Passes(Gap::Turned(turn)), _) => {
            Gap::Turned(all.written(if hub { *turn } else { -turn }))
        }
        (Held::Passes(gap), _) => *gap,
        (Held::Ends(over), Some(met)) if *over < met.1 => {
            return Past::Open(beyond(met, ON_ITS_GUIDE, *over), None);
        }
        _ => Gap::Open,
    };
    let (mut why, passes) = past(&gap, (joint, "pin / guide"));
    if by_its_word && matches!(gap, Gap::Turned(_)) {
        why = format!("{why}, and {UNSHOWN}");
    }
    Past::Open(format!("{runs}, but {why}"), passes)
}

/// The angles connector `ci` can take ([`super::turns`]), read once.
fn turns_of(
    scene: &Scene,
    backend: &mut impl GeometryBackend,
    shared: &mut AxialShared,
    ci: usize,
) -> Vec<Arc> {
    if !shared.in_trains.is_empty() && shared.trains.is_none() {
        let claims = std::mem::take(&mut shared.in_trains);
        let trains = super::meshed::trains(scene, backend, shared, &claims);
        shared.in_trains = claims;
        shared.trains = Some(trains);
    }
    if let Some(known) = shared.turns.get(&ci) {
        return known.clone();
    }
    let guided = guided_beside(scene, backend, shared, ci);
    let scene = Scene {
        guided: &guided,
        names: Vec::new(),
        ..*scene
    };
    let (none, no_racks) = (BTreeMap::new(), BTreeMap::new());
    let trains = shared.trains.as_ref();
    let held = trains.map_or(&none, |t| &t.held);
    let racks = trains.map_or(&no_racks, |t| &t.racks);
    let turns = turns::of(&scene, ci, held, racks);
    shared.turns.insert(ci, turns.clone());
    turns
}

/// [`Scene::guided`] with the `rail`s that may tie the turn of connector `ci`.
pub(super) fn guided_beside(
    scene: &Scene,
    backend: &mut impl GeometryBackend,
    shared: &mut AxialShared,
    ci: usize,
) -> BTreeMap<usize, Option<f64>> {
    for rail in turns::rails_beside(scene, ci) {
        if !shared.guided.contains_key(&rail) {
            let by = guided_turn(scene, backend, &mut shared.seen, rail);
            shared.guided.insert(rail, by);
        }
    }
    shared.guided.clone()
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
    let to = |far: f64| {
        Some(Stops {
            parts: &[],
            from: far,
            to: far,
        })
    };
    let carriage = Carriage {
        parts: (rides, guide),
        bodies: (&bodies.0, &bodies.1),
        d: cage::direction(frame.z_axis()),
        ways: [to(ranges.1), to(-ranges.0)],
    };
    let mut source = Source {
        scene,
        backend,
        seen,
    };
    let own = ([rides], [guide]);
    let turn = cage::turn(&mut source, &carriage, (&own.0, &own.1));
    let turn = turn.or_else(|| cage::turn(&mut source, &carriage, carriage.bodies));
    turn?.0.turn
}

/// How a claimant on a `joint` may pass its stop, in words.
pub(super) fn past(gap: &Gap, (joint, guide): (&str, &str)) -> (String, Option<Passes>) {
    match gap {
        Gap::Aside(to, turn) => {
            let far = to.iter().map(|v| v * v).sum::<f64>().sqrt();
            let side = crate::mounting::direction_words(to.map(|v| v / far));
            let turned = match turn.to_degrees() {
                deg if deg.abs() < 0.05 => String::new(),
                deg => format!(", turned by {deg:.1}deg"),
            };
            let why = format!(
                "there its {guide} leaves it room to move sideways, and moved to the side it may pass that \
                 stop ({far:.2}mm {side}{turned})"
            );
            (why, Some(Passes::Aside))
        }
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

/// How the claimant, turned by `turn` (rad), comes off its pin / guide and meets nothing, certified:
/// after how much (mm), and in words.
fn comes_off(
    scene: &Scene,
    backend: &mut impl GeometryBackend,
    all: &WayRound,
    asked: &Asked,
    (off, turn): (Option<f64>, f64),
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
    let free = free_slide(&there, backend, bodies, asked.claim, off);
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
    off: Option<f64>,
) -> Option<(f64, String)> {
    let mut fresh = AxialShared::default();
    let (me, other) = (scene.name(member), scene.name(claim.partner));
    let mut clear = |scene: &Scene, backend: &mut _, to: f64| {
        let met = axial_sweep(scene, backend, &mut fresh, (own, stops), claim.axis, to);
        // (One that it is in already is no way: it cannot stand there.)
        met.stops.len() == stops.len()
            && way(scene, backend, &mut fresh, (own, stops), claim.axis, to) == Way::Clear
    };
    if let Some(off) = off {
        return clear(scene, backend, off).then(|| (off, off_after(&me, &other, off)));
    }
    let to = clear_of(scene, (own, stops), claim.axis);
    clear(scene, backend, to).then(|| {
        let why = "nothing is in the way of";
        let why = format!("{why} {me} over {to:.2}mm, until it is clear of {other}");
        (to, why)
    })
}

/// `off` (mm), if nothing is in the way of the claimant's body `own` until it is `off` its pin there.
fn clear_off(
    scene: &Scene,
    backend: &mut impl GeometryBackend,
    shared: &mut AxialShared,
    bodies: (&[usize], &[usize]),
    claim: &RetentionClaim,
    off: Option<f64>,
) -> Option<f64> {
    let d = cage::direction(claim.axis);
    off.filter(|off| way(scene, backend, shared, bodies, d, *off) == Way::Clear)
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

/// What the collision meshes say of a part of `moving`, moved by `v`, and `stop`.
struct ByMeshes {
    /// Whether they share more than the limit; `None`: that is not proven either way.
    proven: Option<bool>,
    /// The members that leave it open.
    open: Vec<usize>,
    /// Whether it looks as if they did.
    seems: bool,
}

/// [`ByMeshes`], `limit` in mm³.
fn by_meshes(
    scene: &Scene,
    backend: &mut impl GeometryBackend,
    (moving, stop): (&[usize], usize),
    v: [f64; 3],
    limit: f64,
) -> ByMeshes {
    use crate::collide::{judge, proves_overlap, Verdict};
    let mut mesh = |m: usize| {
        let h = scene.handles.get(m).copied().flatten();
        let h = h.filter(|_| crate::collide::enabled())?;
        backend.collision_mesh(h)
    };
    let still = mesh(stop);
    let (mut open, mut seems) = (Vec::new(), false);
    for &m in moving {
        let Some((a, b)) = mesh(m).zip(still.as_ref()) else {
            open.push(m);
            continue;
        };
        let a = a.moved(&Transform::translation(v[0], v[1], v[2]));
        if proves_overlap(&a, b, limit) {
            return ByMeshes {
                proven: Some(true),
                open: Vec::new(),
                seems: true,
            };
        }
        match judge(&a, b, limit, 1.0) {
            Verdict::Apart(_) => {}
            told => {
                open.push(m);
                seems |= told != Verdict::Touch;
            }
        }
    }
    ByMeshes {
        proven: open.is_empty().then_some(false),
        open,
        seems,
    }
}

/// After how much (mm) along `d` the body `own`, as it is drawn, touches part `stop`, which it has run into after `to`:
/// that way is halved so many times.
pub(super) fn touches(
    scene: &Scene,
    backend: &mut impl GeometryBackend,
    (own, stop): (&[usize], usize),
    d: [f64; 3],
    (to, halvings): (f64, usize),
) -> f64 {
    let steps = 1u32 << halvings.min(30);
    let after = |k: u32| to * (f64::from(k) / f64::from(steps));
    // (Little enough that they still count as apart where they stand.)
    let limit = 0.1 * MOTION_CLEARANCE_ALLOWANCE;
    // Halved with the meshes first, which cost little: the kernel has to look at both sides of the place they show only.
    let seems = last_clear(steps, (0, steps), &mut |k| {
        by_meshes(scene, backend, (own, stop), d.map(|x| x * after(k)), limit).seems
    });
    let clear = last_clear(steps, (seems + 1, 1), &mut |k| {
        let v = d.map(|x| x * after(k));
        let told = by_meshes(scene, backend, (own, stop), v, limit);
        let kernel = || common(scene, backend, (&told.open, &[stop]), v) > limit;
        told.proven.unwrap_or_else(kernel)
    });
    after(clear + 1)
}

/// The last of `0..steps` where a way is clear that is clear at 0 and `is_into` something from some step on, at `steps` at
/// the latest: looked for from `about` on, in strides ever longer than the first one, then by halves.
fn last_clear(
    steps: u32,
    (about, stride): (u32, u32),
    is_into: &mut dyn FnMut(u32) -> bool,
) -> u32 {
    let (mut clear, mut into, mut next, mut stride) = (0, steps, about, stride);
    while into - clear > 1 {
        // (First on both sides of where it is thought to be.)
        let k = match stride <= 2 || stride < (into - clear) / 2 {
            true => next.clamp(clear + 1, into - 1),
            false => clear + (into - clear) / 2,
        };
        (clear, into, next) = match is_into(k) {
            true => (clear, k, k.saturating_sub(stride)),
            false => (k, into, k.saturating_add(stride)),
        };
        stride = stride.saturating_mul(2);
    }
    clear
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
    let (own, other, ways, long) = slide_key((moving, theirs), d, travel);
    // (What is clear over more is clear over less, what it runs into first it runs into then, too, and what is
    // open somewhere stays open.)
    let known = shared.ways.iter().find_map(|(k, (known, from))| {
        let same = (&k.0, &k.1, &k.2) == (&own, &other, &ways);
        let there = *from <= travel && travel <= f64::from_bits(k.3);
        (same && there).then(|| known.clone())
    });
    if let Some(known) = known {
        return known;
    }
    let met = axial_sweep(scene, backend, shared, (moving, theirs), d, travel);
    let (found, from) = match met.hits.first() {
        Some(&(stop, at)) => (Way::Stop(stop, at), at),
        None if met.tainted => (
            Way::Open(
                "could not be confidently measured (no kernel, a near-boundary overlap, or an \
             unbuildable probe)"
                    .to_string(),
            ),
            travel,
        ),
        None => certified(scene, backend, (moving, &met.stops), d, travel),
    };
    let ask = (own, other, ways, long);
    shared.ways.insert(ask, (found.clone(), from));
    found
}

/// The slide of `moving` past the `stops`, certified between the samples: the first part of it first, for most
/// that run into something do so soon. And after how much of it (mm) at most the answer is known.
fn certified(
    scene: &Scene,
    backend: &mut impl GeometryBackend,
    (moving, stops): (&[usize], &[usize]),
    d: [f64; 3],
    travel: f64,
) -> (Way, f64) {
    let t0 = std::time::Instant::now();
    let mut first: Option<(usize, f64)> = None;
    let mut open: Option<(String, f64)> = None;
    let mut from = 0.0;
    for part in CERTIFIED {
        let span = (from, part * travel);
        from = span.1;
        let pairs = crate::motion_check::slide_pairs(
            backend,
            scene.handles,
            scene.bboxes,
            (moving, stops),
            d,
            span,
            &scene.names,
        );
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
                            open.get_or_insert_with(|| {
                                (
                                    format!(
                                "{own} touches {other} after {at:.2}mm of {travel:.2}mm, but too \
                                 little for a stop"
                            ),
                                    from,
                                )
                            });
                        }
                    }
                }
                _ => {
                    open.get_or_insert_with(|| (format!(
                        "whether {own} runs into {other} on its way of {travel:.2}mm is not decided \
                         between the samples"
                    ), from));
                }
            }
        }
        if first.is_some() {
            break;
        }
    }
    if crate::ride_assembly::profiling() {
        eprintln!(
            "[assembly-profile]     {} parts slid past {} over {from:.2} of {travel:.2} mm: {first:?}: {:.3} s",
            moving.len(),
            stops.len(),
            t0.elapsed().as_secs_f64()
        );
    }
    match (first, open) {
        (Some((b, at)), _) => (Way::Stop(b, at), at),
        (None, Some((why, from))) => (Way::Open(why), from),
        (None, None) => (Way::Clear, 0.0),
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

#[cfg(test)]
mod tests {
    use super::last_clear;

    // Value: protects=the place where a part touches is the same wherever the search for it begins, with few questions where
    // it begins right; fails_when=the strides step over an answer, or never end; why_new=new; seam=last_clear
    #[test]
    fn a_touch_is_found_from_wherever_the_search_begins() {
        for steps in [1u32, 2, 3, 16, 256] {
            for first in 1..=steps {
                for about in 0..=steps + 1 {
                    let mut asked = 0;
                    let found = last_clear(steps, (about, 1), &mut |k| {
                        asked += 1;
                        assert!(k > 0 && k < steps, "{k} of {steps}");
                        k >= first
                    });
                    assert_eq!(found, first - 1, "{first} of {steps} from {about}");
                    assert!(asked <= 2 * steps.ilog2() + 1, "{asked} for {steps}");
                    assert!(
                        about != first || asked <= 2,
                        "{asked} from {about} of {steps}"
                    );
                }
            }
        }
    }

    // Value: protects=a stride that has grown to the largest number is not added past it;
    // fails_when=the search panics in a debug build; why_new=seen in CI; seam=last_clear
    #[test]
    fn strides_that_outgrow_the_numbers_still_end() {
        assert_eq!(last_clear(100, (0, u32::MAX), &mut |k| k >= 40), 39);
    }
}
