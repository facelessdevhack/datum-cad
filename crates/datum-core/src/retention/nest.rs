//! Whether a nested part stays in its pocket, and a dovetail's tail in its socket ([`ClaimKind::Lift`]),
//! and whether the pocket stops the part's turn ([`ClaimKind::Spin`]).
//!
//! Both are asked of one room ([`super::cage`]): how far the finished pocket, with all else that is
//! held without the part, lets it move to the side and turn while it lifts, up to what is in its way there.

use super::cage::{self, Carriage, Held, Source, Stops};
use super::slide_off::{
    axial_sweep, beyond, clear_of, drawn, in_order, past, rooms, way, AxialShared, Read, Scene, Way,
};
use super::turns::ANY;
use super::way_round::WayRound;
use super::{
    decide_block, plan_view::steady, turn_about, Passes, Probe, Room, Slid, AS_ONE_FACE_MM,
};
use crate::assembly::{claim_is_dovetail, ClaimKind, RetentionClaim, Transform};
use crate::discharge::{OwnPlace, Status};
use crate::geom::{GeometryBackend, Handle};
use crate::insertion::MOTION_CLEARANCE_ALLOWANCE;
use std::collections::BTreeMap;
use std::f64::consts::PI;

/// Two turns (degrees) of which no part with equal teeth has both, but one with thousands.
const TEETH: [f64; 2] = [10.0, 6.18];
/// A part that turns this far (rad) from where it stands is free to spin: farther than any room that is
/// tried lets it.
const FREE_TURN: f64 = PI / 4.0;
/// Over so much (mm) at least the pocket has to stop the turn of a part that stands in it.
const STANDS_MM: f64 = 0.1;
/// In how many directions a way out to the side is looked for.
const SIDES: usize = 16;

/// What a member in a nest (connector), with those parts beside it, meets on its way out (or back in), and what
/// keeps it from that; `None`: not shown.
pub(super) type Lifted =
    BTreeMap<(usize, usize, bool, Vec<usize>), (Way, Option<Result<Kept, Off>>)>;

/// What holds a claimant in the room that its pocket leaves it.
#[derive(Clone, Debug, PartialEq)]
pub(super) struct Kept {
    /// What it runs into there, and after how much (mm) at most.
    stop: (usize, f64),
    room: Room,
    /// All parts that the room rests on.
    rests: Vec<usize>,
}

impl Kept {
    /// All parts it takes, the stop first.
    fn all(&self) -> Vec<usize> {
        let rests = self.rests.iter().copied().filter(|m| *m != self.stop.0);
        std::iter::once(self.stop.0).chain(rests).collect()
    }
}

/// It may pass its stop, or not be in its pocket any more there: why, where that was seen, and over how much (mm)
/// its pocket holds it if that ends before.
pub(super) type Off = (String, Option<Passes>, Option<f64>);

/// What a claim of a nest is asked about.
pub(super) struct Nest<'a> {
    pub claim: (usize, &'a RetentionClaim),
    /// The claimant and what hangs on it alone. (A bolt beside the nest fixes it to its partner, but for the
    /// turn that is asked about.)
    pub own: &'a [usize],
    /// All that is held without the claimant.
    pub theirs: &'a [usize],
    /// The parts it is asked without: there, but they hold nothing.
    pub left_out: &'a [usize],
    /// Whether a part is round about the claim's line by the way it is made.
    pub round: &'a dyn Fn(usize) -> bool,
}

impl Nest<'_> {
    /// The parts that make the pocket, of both sides: the connector's own two, and all there are.
    fn guide(&self, traced: &[usize]) -> [(Vec<usize>, Vec<usize>); 2] {
        let (member, claim) = self.claim;
        let only = |of: &[usize], m: usize| of.iter().copied().filter(|n| *n == m).collect();
        [
            (only(traced, member), only(self.theirs, claim.partner)),
            (traced.to_vec(), self.theirs.to_vec()),
        ]
    }

    /// What follows from what holds (`held`) the claimant; `None`: nothing is shown.
    fn kept(
        &self,
        scene: &Scene,
        held: Held,
        (met, stops): (Option<(usize, f64)>, &[usize]),
    ) -> Option<Result<Kept, Off>> {
        let kind = scene.design.connectors.get(self.claim.1.connector)?.kind;
        let first = |by: &[usize]| stops.iter().copied().find(|m| by.contains(m));
        let runs = met.map(|(stop, at)| format!("it runs into part #{stop} after {at:.2}mm, but "));
        let runs = runs.unwrap_or_default();
        Some(match held {
            Held::By(by, at, room, rests) => Ok(Kept {
                stop: (first(&by)?, at),
                room,
                rests,
            }),
            Held::Beside(by, at, room, _) => {
                let stop = first(&by)?;
                let why = format!(
                    "part #{stop} stops it after {at:.2}mm, but until there it can move by {:.2}mm to the side, \
                     so it is not shown to be in its pocket all that way",
                    room.play
                );
                Err((why, None, None))
            }
            Held::Passes(gap) => {
                let (why, passes) = past(&gap, (kind.name(), "pocket"));
                Err((format!("{runs}{why}"), passes, None))
            }
            Held::Ends(over) => {
                let held = ("its pocket is proven to hold it to the side", "pocket");
                Err((beyond(met?, held, over), None, Some(over)))
            }
            Held::Apart(..) | Held::Turns | Held::Unknown(_) => return None,
        })
    }

    /// What of the claimant's body is there at every angle.
    fn traced(&self, scene: &Scene) -> Vec<usize> {
        let own = self.own.iter().copied();
        own.filter(|&m| !scene.is_untraced(m)).collect()
    }
}

/// The frame of the nest, and the direction the claimant leaves it in.
fn frame(scene: &Scene, member: usize, ci: usize) -> Option<(Transform, [f64; 3])> {
    let ([_, nested], frame) = scene.joined(ci)?;
    let sign = if member == nested { 1.0 } else { -1.0 };
    Some((frame, cage::direction(frame.z_axis().map(|v| v * sign))))
}

/// What keeps the claimant in its pocket as it lifts; `Err`: nothing does, and what it met.
fn lifted(
    scene: &Scene,
    backend: &mut impl GeometryBackend,
    shared: &mut AxialShared,
    nest: &Nest,
) -> (Way, Option<Result<Kept, Off>>) {
    let (member, claim) = nest.claim;
    let frame = frame(scene, member, claim.connector);
    // (Asked the other way, it is pressed into its seat.)
    let against = |d: [f64; 3]| (0..3).map(|k| d[k] * claim.axis[k]).sum::<f64>() < 0.0;
    let back = claim.kind == ClaimKind::Lift && frame.as_ref().is_some_and(|f| against(f.1));
    let asked = (member, claim.connector, back, nest.theirs.to_vec());
    if let Some(known) = shared.nests.get(&asked) {
        return known.clone();
    }
    let traced = nest.traced(scene);
    let found = match frame {
        None => (Way::Open("where its nest is, is not known".into()), None),
        Some((joint, out)) => {
            let d = if back { out.map(|v| -v) } else { out };
            let bodies = (&traced[..], nest.own, nest.theirs);
            let drawn = drawn(scene, backend, shared, bodies, d);
            let stops = in_order(scene, &drawn.sampled.stops, drawn.met);
            let stops = Stops {
                parts: &stops,
                from: drawn.met.map_or(0.0, |met| met.1),
                to: drawn.to,
            };
            let carriage = Carriage {
                parts: (member, claim.partner),
                bodies: (&traced, nest.theirs),
                d,
                ways: [Some(stops), None],
            };
            let kept = (drawn.found != Way::Clear && !stops.parts.is_empty()).then(|| {
                let read = Read {
                    parts: nest.guide(&traced),
                    joint,
                    turns: &[ANY],
                    measured: true,
                    pin: None,
                    tied: None,
                };
                let mut source = Source {
                    scene,
                    backend,
                    seen: &mut shared.seen,
                };
                let [held, _] = rooms(&mut source, &carriage, &read);
                nest.kept(scene, held, (drawn.met, stops.parts))
            });
            (drawn.found, kept.flatten())
        }
    };
    shared.nests.insert(asked, found.clone());
    found
}

pub(super) fn probe(
    scene: &Scene,
    backend: &mut impl GeometryBackend,
    shared: &mut AxialShared,
    nest: &Nest,
) -> Probe {
    let (member, claim) = nest.claim;
    let mut probe = Probe::new(member, claim);
    probe.ways = Some(Vec::new());
    let known = |m: &usize| {
        let boxed = scene.bboxes.get(*m).is_some_and(Option::is_some);
        boxed && scene.handles.get(*m).is_some_and(Option::is_some)
    };
    if !nest.own.iter().chain(nest.theirs).all(known) {
        probe.tainted = true;
        return probe;
    }
    match claim.kind {
        ClaimKind::Spin => spin(scene, backend, shared, nest, probe),
        _ => lift(scene, backend, shared, nest, probe),
    }
}

fn undecided(mut probe: Probe, why: String) -> Probe {
    probe.tainted = true;
    probe.unproven = Some(format!("{why}; not reported retained"));
    probe
}

fn lift(
    scene: &Scene,
    backend: &mut impl GeometryBackend,
    shared: &mut AxialShared,
    nest: &Nest,
    mut probe: Probe,
) -> Probe {
    let (member, claim) = nest.claim;
    let (traced, own) = (nest.traced(scene), nest.own);
    let dovetail = claim_is_dovetail(scene.design, claim);
    let (met, kept) = lifted(scene, backend, shared, nest);
    if let Way::Stop(stop, at) = met {
        probe.slid = Slid::into(stop, at, None);
        probe.hits = vec![stop];
    }
    match kept {
        Some(Ok(kept)) => {
            probe.hits = vec![kept.stop.0];
            (probe.slid.held, probe.slid.room) = (Some(kept.stop.1), Some(kept.room));
            probe.slid = probe.slid.and(kept.stop);
            probe.ways = Some(vec![kept.all()]);
            return probe;
        }
        Some(Err((why, passes, over))) => {
            (probe.slid.passes, probe.slid.held) = (passes, over);
            return undecided(probe, why);
        }
        None => {}
    }
    // Lets it go: `to` mm along `d` nothing that is held is in its way. (What is, but is not held itself or not
    // shown at every angle, holds nothing.)
    let others = (0..scene.cluster.len()).filter(|m| !own.contains(m) && !nest.theirs.contains(m));
    let others: Vec<usize> = others.collect();
    let goes = |mut probe: Probe, backend: &mut _, shared: &mut _, d: [f64; 3], to: f64| {
        let sampled = axial_sweep(scene, backend, shared, (own, &others), d, to);
        probe.hits = sampled.hits.iter().map(|h| h.0).collect();
        probe.tainted = sampled.tainted;
        probe.slid = Slid {
            tested: Some(to),
            ..Slid::default()
        };
        probe
    };
    let met = match met {
        Way::Clear => {
            let to = clear_of(scene, (own, nest.theirs), claim.axis);
            return goes(probe, backend, shared, claim.axis, to);
        }
        Way::Open(why) => return undecided(probe, why),
        Way::Stop(stop, at) => format!("it runs into part #{stop} after {at:.2}mm, but "),
    };
    let partner = scene.name(claim.partner);
    // A way out to the side, where it stands.
    let sides = (0..SIDES).filter(|_| !dovetail && traced.len() == own.len());
    let nest_frame = frame(scene, member, claim.connector).map(|f| f.0);
    for k in sides {
        let Some(frame) = nest_frame else { break };
        let (y, x) = (k as f64 * 2.0 * PI / SIDES as f64).sin_cos();
        let d = cage::direction(frame.apply_dir([x, y, 0.0]));
        let to = steady(clear_of(scene, (own, nest.theirs), d));
        if way(scene, backend, shared, (own, nest.theirs), d, to) == Way::Clear {
            probe = goes(probe, backend, shared, d, to);
            if probe.hits.is_empty() && !probe.tainted {
                (probe.slid.aside, probe.slid.off) = (Some(d), Some(to));
                probe.unproven = Some(format!(
                    "nothing of {partner} holds it to the side: nothing is in its way over {to:.2}mm, \
                     until it is clear of all that is beside it"
                ));
            }
            return probe;
        }
    }
    let holds = if dovetail { "socket" } else { "pocket" };
    undecided(
        probe,
        format!(
            "{met}it is not shown that the {holds} of {partner} holds it to the side until there, \
             however it turns"
        ),
    )
}

/// Whether turning the solid `h` about the claim's line changes nothing; `None`: not known. `round`: it is
/// round about it by the way it is made.
pub(super) fn turns_in_place(
    backend: &mut impl GeometryBackend,
    h: Handle,
    claim: &RetentionClaim,
    round: bool,
) -> Option<bool> {
    // (Without a kernel nothing is proven, whatever the part is made of.)
    backend.volume(h).ok()?;
    if round {
        return Some(true);
    }
    let turn = |a: &f64| turn_about(backend, h, claim.point, claim.axis, a.to_radians());
    let turned = TEETH
        .iter()
        .map(turn)
        .collect::<Result<Vec<_>, ()>>()
        .ok()?;
    let place = OwnPlace::measure(backend, h, &turned).ok()?;
    // Each turned copy fills the part's own volume, but for what no proof sees. (A millionth of a large part
    // is a lug that one would.)
    let known = |own: f64| 1e-6 * own + 1e-6;
    let fills = |shared: f64, own: f64| shared >= own - known(own).min(MOTION_CLEARANCE_ALLOWANCE);
    if place.filled(backend, fills).ok().flatten()? {
        return Some(true);
    }
    // It is not round only where more is missing than the kernel can lose, and than its volumes are known to.
    let area = backend.surface_area(h).ok()?;
    let nearly = |shared: f64, own: f64| shared >= own - known(own).max(AS_ONE_FACE_MM * area);
    (place.filled(backend, nearly).ok().flatten() == Some(false)).then_some(false)
}

/// What the claimant, turned by `turn` (rad) about the claim's line, shares with part `m` (mm³); `None`: not
/// measured.
fn shared(
    scene: &Scene,
    backend: &mut impl GeometryBackend,
    nest: &Nest,
    (m, turn): (usize, f64),
) -> Option<f64> {
    let claim = nest.claim.1;
    let solid = |m: usize| scene.handles.get(m).copied().flatten();
    let still = solid(m)?;
    let mut all = 0.0;
    for own in nest.traced(scene) {
        let turned = turn_about(backend, solid(own)?, claim.point, claim.axis, turn).ok()?;
        all += backend.common_volume(turned, still).ok()?;
    }
    Some(all)
}

/// Whether the claimant stops at part `m` as it turns by `turn` either way: also what they share where they
/// stand (a press fit) has to grow for that.
fn jams(
    scene: &Scene,
    backend: &mut impl GeometryBackend,
    nest: &Nest,
    m: usize,
    turn: f64,
) -> bool {
    let Some(stands) = shared(scene, backend, nest, (m, 0.0)) else {
        return false;
    };
    stands <= MOTION_CLEARANCE_ALLOWANCE
        || [turn, -turn].into_iter().all(|turn| {
            let turned = shared(scene, backend, nest, (m, turn));
            turned.is_some_and(|v| decide_block(v - stands) == Status::Fail)
        })
}

fn spin(
    scene: &Scene,
    backend: &mut impl GeometryBackend,
    shared: &mut AxialShared,
    nest: &Nest,
    mut probe: Probe,
) -> Probe {
    let (member, claim) = nest.claim;
    let (traced, own) = (nest.traced(scene), nest.own);
    // Of two bodies it is all the same which one is round.
    let theirs = nest.theirs;
    let of_partner = |m: &usize| scene.cluster[*m] == scene.cluster[claim.partner];
    let mut sides = vec![own];
    if theirs.iter().chain(nest.left_out).all(of_partner) {
        sides.push(theirs);
    }
    let mut round = Vec::new();
    for side in sides {
        let each = side.iter().map(|&m| {
            let h = scene.handles.get(m).copied().flatten()?;
            turns_in_place(backend, h, claim, (nest.round)(m))
        });
        // (One that is not round is enough.)
        let mut all = Some(true);
        for one in each {
            all = match one {
                Some(false) => Some(false),
                None => all.filter(|all| !all),
                Some(true) => all,
            };
            if all == Some(false) {
                break;
            }
        }
        round.push(all);
    }
    if round.contains(&Some(true)) {
        probe.symmetric = true;
        return probe;
    }
    // The room it is held in as it lifts, else the one where it stands.
    let kept = match lifted(scene, backend, shared, nest) {
        (_, Some(Ok(kept))) if kept.room.turn.is_some() => Some(kept),
        (_, kept) => frame(scene, member, claim.connector).and_then(|(_, d)| {
            let from = kept.and_then(|kept| Some(kept.ok()?.stop.1));
            let from = from.unwrap_or(0.0).max(STANDS_MM);
            let stops = Stops {
                parts: &[],
                from,
                to: from,
            };
            let carriage = Carriage {
                parts: (member, claim.partner),
                bodies: (&traced, theirs),
                d,
                ways: [Some(stops), None],
            };
            let mut source = Source {
                scene,
                backend,
                seen: &mut shared.seen,
            };
            let guides = nest.guide(&traced);
            let mut guides = guides.iter();
            let turn = |parts: &(Vec<usize>, Vec<usize>)| {
                cage::turn(&mut source, &carriage, (&parts.0, &parts.1))
            };
            let (room, rests) = guides.find_map(turn)?;
            let partner = rests.contains(&claim.partner).then_some(claim.partner);
            let stop = partner.or(rests.first().copied())?;
            Some(Kept {
                stop: (stop, 0.0),
                room,
                rests,
            })
        }),
    };
    let stops = |kept: &Kept| {
        let turn = kept.room.turn.unwrap_or(PI);
        kept.rests
            .iter()
            .all(|m| jams(scene, backend, nest, *m, turn))
    };
    let kept = kept.filter(stops);
    if let Some(kept) = kept {
        let partner = Some(claim.partner).filter(|m| kept.rests.contains(m));
        let by = partner.or(kept.rests.first().copied());
        let mut all = kept.all();
        all.sort_by_key(|&m| Some(m) != by);
        probe.hits = by.into_iter().collect();
        probe.ways = Some(vec![all]);
        (probe.slid.turned, probe.slid.room) = (kept.room.turn, Some(kept.room));
        return probe;
    }
    let free = frame(scene, member, claim.connector).is_some_and(|(frame, d)| {
        let turns = vec![(-FREE_TURN, FREE_TURN)];
        let mut all = WayRound::new((&frame, true), (own, theirs), (d, 0.0), turns);
        let mut source = Source {
            scene,
            backend,
            seen: &mut shared.seen,
        };
        [FREE_TURN, -FREE_TURN]
            .into_iter()
            .any(|turn| all.is_free_to(&mut source, turn))
    });
    let known = round.iter().all(|round| *round == Some(false));
    if free && known && traced.len() == own.len() {
        probe.slid.turned = Some(FREE_TURN);
        return probe;
    }
    undecided(
        probe,
        "it is not round about the axis of its nest, and it is not shown that its pocket stops its turn".into(),
    )
}
