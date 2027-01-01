//! The screws, washers and nuts of the bolts in a sweep. Each is a body of its own that has the pose of the part it is screwed
//! into, so that a collision is told by its name. Where a bolt may be in several places, or a nut turned any way, it runs into
//! something for certain only where it does so in each of them.

use super::{
    check_pairs, gap_rank, moved_box, relative, union_box, Bodies, FittedGap, Nearest, PairGap,
    PairMotion, PathSweep, Shown, NEAR_MM,
};
use crate::assembly::{AssemblyGraph, SolveResult, Transform};
use crate::assembly_collision::member_box;
use crate::discharge::Status;
use crate::fitted::room::{Body, Place, Room, Told};
use crate::geom::{BBox, GeometryBackend, Handle};
use crate::insertion::spots::told;
use crate::ir::Design;
use crate::mechanism::turning::Standing;
use crate::mechanism::{place, UntracedTurn};
use std::collections::{BTreeMap, BTreeSet};

/// So many ways for two bodies to be beside each other are swept one by one at most.
const MAX_WAYS: usize = 100;

/// So many pieces of hardware are told one by one for a pair at most.
const TOLD: usize = 4;

type PoseAt<'a> = dyn FnMut(f64) -> Option<Vec<Option<Transform>>> + 'a;

/// One sweep, as [`check_pairs`] reads it; of the members alone.
pub(super) struct Swept<'s> {
    pub handles: &'s [Option<Handle>],
    pub names: &'s [String],
    pub base: &'s [Option<Transform>],
    pub poses: &'s [&'s Vec<Option<Transform>>],
    pub qs: &'s [f64],
    pub untraced: &'s [UntracedTurn],
    pub path: &'s PathSweep<'s>,
    pub shown: Shown,
}

pub(super) struct Hardware<'a> {
    room: Option<Room<'a>>,
    /// How the bodies stand to each other, and which turns of printed screws both of a pair here go along with.
    past: Option<(&'a Standing, Vec<usize>)>,
}

/// The solids of the members, their boxes at the build pose, and those in their own frames.
pub(super) type OfMembers<'s> = (&'s [Option<Handle>], &'s [Option<BBox>], &'s [Option<BBox>]);

/// The bodies of a sweep: those of the members, then those of the hardware. (One stands for all bolts that are alike and may be in
/// the same places.)
pub(super) struct All {
    /// Of each piece of hardware: into the bodies of the room, and which of the places of that it is.
    of: Vec<(usize, usize)>,
    /// Whether it was known where the bolts without a locator are.
    is_known: bool,
    pub handles: Vec<Option<Handle>>,
    /// At the build pose, and there in the frame of the member that each moves with.
    pub boxes: Vec<Option<BBox>>,
    pub local: Vec<Option<BBox>>,
    pub names: Vec<String>,
    pub bodies: Bodies,
    /// The boxes of the members, each with its hardware.
    pub around: Vec<Option<BBox>>,
}

/// What is told of a pair of which one is hardware.
#[derive(Clone)]
struct Verdict {
    /// The parts it is told of, the smaller index first.
    parts: [usize; 2],
    status: Status,
    at: Option<f64>,
    detail: String,
}

/// One of the two bodies of a pair.
struct One<'h> {
    /// The member it moves with.
    on: usize,
    /// Of hardware: it, then those that are alike.
    alike: Vec<&'h Body>,
    places: Vec<Place>,
}

impl<'h> One<'h> {
    fn body(&self) -> Option<&'h Body> {
        self.alike.first().copied()
    }

    /// Each of those that it stands for, told by its name; `piece`: that of it alone.
    fn told(&self, names: &[String], piece: Option<Told>) -> Vec<(usize, String)> {
        let name = |m: usize| names.get(m).cloned().unwrap_or_default();
        if self.alike.is_empty() {
            return vec![(self.on, format!("`{}`", name(self.on)))];
        }
        let each = self.alike.iter().map(|body| {
            let part = body.part(piece);
            (part, body.told(piece, &name(part)))
        });
        each.collect()
    }
}

/// The collision that a sweep found of two bodies in one place of each (into those of [`One::places`]).
struct Hit {
    places: [usize; 2],
    /// Of the bolt without a locator among them (mm).
    at: Option<[f64; 2]>,
    found: PairMotion,
}

/// A bolt without a locator that something runs into in some of its places, and maybe not in others.
struct Several<'h> {
    /// What runs into it, as the sweep counts the bodies, and the bolt, into the bodies of the room.
    by: usize,
    bolt: usize,
    ones: [One<'h>; 2],
    /// Which of these is the bolt.
    own: usize,
    /// The places in which nothing is shown to run into it.
    free: Vec<bool>,
    /// In the others.
    hits: Vec<Hit>,
    /// What is told if it may be in one of the free ones.
    undecided: Vec<Verdict>,
}

/// What is so of two bodies.
enum Judged<'h> {
    Told(Vec<Verdict>),
    Several(Several<'h>),
}

impl<'a> Hardware<'a> {
    pub(super) fn none() -> Self {
        let (room, past) = (None, None);
        Hardware { room, past }
    }

    fn turn(&mut self, backend: &mut impl GeometryBackend) {
        if let Some((room, (standing, shared))) = self.room.as_mut().zip(self.past.as_ref()) {
            room.turn(standing, shared, backend);
        }
    }

    /// `members`: their solids at the build pose, as they are drawn. `past`: for which pairs.
    pub(super) fn of(
        design: &'a Design,
        at: (&'a AssemblyGraph, &'a SolveResult),
        members: &[Option<Handle>],
        past: (&'a Standing, Vec<usize>),
        backend: &mut impl GeometryBackend,
    ) -> Self {
        let room = Room::of(design, at, members, backend);
        let mut own = Hardware {
            room: Some(room).filter(|r| !r.bodies.is_empty()),
            past: Some(past),
        };
        own.turn(backend);
        own
    }

    fn bodies(&self) -> &[Body] {
        self.room.as_ref().map_or(&[], |r| &r.bodies)
    }

    /// The bodies of the members with those of the hardware.
    pub(super) fn with(
        &mut self,
        (handles, boxes, local): OfMembers<'_>,
        base: &[Option<Transform>],
        (names, nuts): (&[String], &Bodies),
        backend: &mut impl GeometryBackend,
    ) -> All {
        let mut all = All {
            of: Vec::new(),
            handles: handles.to_vec(),
            boxes: boxes.to_vec(),
            local: local.to_vec(),
            names: names.to_vec(),
            bodies: nuts.clone(),
            around: boxes.to_vec(),
            is_known: false,
        };
        if let Some(room) = &mut self.room {
            room.renew(backend);
            all.is_known = room.is_known();
        }
        self.turn(backend);
        for (k, body) in self.bodies().iter().enumerate() {
            if body.like != k {
                continue;
            }
            let on = body.owner();
            let places = body.places.iter().map(|p| Some(p.within));
            // (One of which nothing is known is not measured.)
            let unknown = body.places.is_empty().then_some(None);
            for (place, solid) in places.chain(unknown).enumerate() {
                let bounds = solid.and_then(|h| member_box(backend, h));
                let home = base.get(on).copied().flatten();
                all.of.push((k, place));
                all.handles.push(solid);
                all.boxes.push(bounds);
                let own = bounds.zip(home).map(|(b, p)| moved_box(&b, &p.inverse()));
                all.local.push(own);
                all.names.push(body.fitted.name.clone());
                let why = body.open.as_ref().filter(|_| solid.is_none());
                all.bodies.trouble.push(why.cloned());
                all.bodies.moved_with.push(on);
                if let (Some(Some(around)), Some(b)) = (all.around.get_mut(on), bounds) {
                    *around = union_box(around, &b);
                }
            }
        }
        all
    }

    /// Whether the bodies `a` and `b` are asked about here: no piece against the two parts that it holds together, nor against one
    /// of its own bolt.
    pub(super) fn asks(&self, all: &All, a: usize, b: usize) -> bool {
        let members = all.handles.len() - all.of.len();
        let piece = |k: usize| Some(&self.bodies()[all.of[k.checked_sub(members)?].0].fitted);
        let on = |k: usize| piece(k).map_or([k; 2], |p| p.joins);
        let is_here = |(standing, shared): &(&Standing, Vec<usize>)| {
            standing.is_trivial() || standing.turns.shared(on(a), on(b)) == *shared
        };
        if !self.past.as_ref().is_none_or(is_here) {
            return false;
        }
        match (piece(a), piece(b)) {
            (None, None) => true,
            (Some(p), None) => !p.joins.contains(&b),
            (None, Some(p)) => !p.joins.contains(&a),
            (Some(p), Some(q)) => p.edge != q.edge,
        }
    }

    /// Takes the pairs with hardware out of `pairs`, finds out about each that is not clear, and tells that of its two parts.
    pub(super) fn judge<B: GeometryBackend>(
        &mut self,
        pairs: &mut Vec<PairMotion>,
        all: &All,
        s: &Swept<'_>,
        pose_at: &mut PoseAt<'_>,
        backend: &mut B,
    ) {
        let members = s.handles.len();
        let Some(room) = &mut self.room else { return };
        let found = std::mem::take(pairs).into_iter();
        let (kept, own): (Vec<_>, Vec<_>) = found.partition(|p| p.b < members);
        *pairs = kept;
        let index = |k: usize| match k.checked_sub(members) {
            Some(k) => members + all.of[k].0,
            None => k,
        };
        let open = own.iter().filter(|p| p.status != Status::Pass);
        // (Of a piece with several places one pair speaks for all.)
        let open: BTreeSet<[usize; 2]> = open.map(|p| [index(p.a), index(p.b)]).collect();
        let is_loose = |k: usize| {
            let body = k.checked_sub(members).map(|k| &room.bodies[k]);
            body.is_some_and(Body::is_loose)
        };
        if open.iter().flatten().any(|&k| is_loose(k)) {
            room.look(backend);
            self.turn(backend);
        }
        let Some(room) = &self.room else { return };
        let measured = Measured {
            of: &all.of,
            members,
            is_known: all.is_known,
            pairs: own.iter().map(|p| ([p.a, p.b], p)).collect(),
        };
        let mut told: Vec<Verdict> = Vec::new();
        let mut several: Vec<Several> = Vec::new();
        for both in open {
            match verdict(both, room, &measured, s, pose_at, backend) {
                Judged::Told(verdicts) => told.extend(verdicts),
                Judged::Several(one) => several.push(one),
            }
        }
        several.sort_by_key(|one| one.by);
        for by_one in several.chunk_by(|a, b| a.by == b.by) {
            let free = by_one.iter().map(|one| (one.bolt, &one.free[..]));
            let hit = room.crowded_out(&free.collect());
            let (hit, open): (Vec<_>, Vec<_>) =
                by_one.iter().partition(|one| hit.contains(&one.bolt));
            told.extend(one_of_them(&hit, s, pose_at, backend));
            told.extend(open.into_iter().flat_map(|one| one.undecided.clone()));
        }
        told.sort_by_key(|v| v.parts);
        for of_two in told.chunk_by(|a, b| a.parts == b.parts) {
            let [a, b] = of_two[0].parts;
            let worst = |status, v: &Verdict| crate::joint::worst(status, v.status);
            let status = of_two.iter().fold(Status::Pass, worst);
            let mut at_worst: Vec<&Verdict> =
                of_two.iter().filter(|v| v.status == status).collect();
            at_worst.sort_by(|a, b| first_of(a.at, b.at));
            let more = match at_worst.len().saturating_sub(TOLD) {
                0 => String::new(),
                more => format!("; and {more} more like that"),
            };
            let details = at_worst.iter().take(TOLD).map(|v| v.detail.as_str());
            let detail = details.collect::<Vec<_>>().join("; ") + &more;
            let own = PairMotion {
                a,
                b,
                status,
                certified: false,
                min_separation: None,
                at: at_worst.first().and_then(|v| v.at),
                overlap: None,
                looked: Vec::new(),
                detail,
            };
            match pairs.iter_mut().find(|p| (p.a, p.b) == (a, b)) {
                None => pairs.push(own),
                Some(p) if p.status == status => {
                    let is_first = own
                        .at
                        .is_some_and(|at| p.at.is_none_or(|of_parts| at < of_parts));
                    match is_first {
                        true => {
                            let detail = format!("{}; {}", own.detail, p.detail);
                            *p = PairMotion { detail, ..own };
                        }
                        false => p.detail = format!("{}; {}", p.detail, own.detail),
                    }
                }
                Some(p) if crate::joint::worst(p.status, status) == status => *p = own,
                Some(_) => {}
            }
        }
        pairs.sort_by_key(|p| (p.a, p.b));
    }

    /// Of the `gaps` between the members and the hardware, `a` and `b` into the bodies of the sweep, those that are worth a word:
    /// near ones, where the two parts are not nearer (`of_members`).
    pub(super) fn near(
        &self,
        gaps: Vec<PairGap>,
        of_members: &[PairGap],
        all: &All,
        names: &[String],
    ) -> Vec<FittedGap> {
        let members = all.handles.len() - all.of.len();
        let mut out: Vec<FittedGap> = Vec::new();
        for g in gaps {
            let Nearest::Seen { gap, at, .. } = g.nearest else {
                continue;
            };
            let one = |k: usize| match k.checked_sub(members) {
                Some(k) => {
                    let body = &self.bodies()[all.of[k].0];
                    let part = body.part(None);
                    (part, body.told(None, &names[part]))
                }
                None => (k, format!("`{}`", names[k])),
            };
            let [(a, first), (b, second)] = [one(g.a), one(g.b)];
            let of_parts = of_members
                .iter()
                .find(|m| (m.a, m.b) == (a.min(b), a.max(b)));
            let parts = of_parts.map_or(f64::INFINITY, |m| match m.nearest {
                Nearest::Seen { gap, .. } => gap,
                _ => f64::INFINITY,
            });
            if gap < NEAR_MM && gap < parts {
                out.push(FittedGap {
                    names: [first, second],
                    gap,
                    at,
                });
            }
        }
        out.sort_by_key(|g| gap_rank(g.gap));
        out
    }

    /// Whether this body of the sweep is where it is and as it is: a member, or a screw or washer of a bolt with a locator.
    pub(super) fn is_exact(&self, all: &All, k: usize) -> bool {
        let members = all.handles.len() - all.of.len();
        let body = k.checked_sub(members).map(|k| &self.bodies()[all.of[k].0]);
        body.is_none_or(|b| b.is_exact() && b.fitted.goes_with.fixed().is_some())
    }
}

/// What the sweep has found of its bodies.
struct Measured<'m> {
    /// [`All::of`], and how many bodies are before those.
    of: &'m [(usize, usize)],
    members: usize,
    is_known: bool,
    pairs: BTreeMap<[usize; 2], &'m PairMotion>,
}

impl Measured<'_> {
    /// What it found of two bodies, each with one of its places, if it has seen them there; `Some(None)`: they are clear.
    /// Counted: the members, then the bodies of the room.
    fn found(&self, bodies: [(usize, usize); 2], room: &Room) -> Option<Option<PairMotion>> {
        let [a, b] = bodies.map(|(index, place)| match index.checked_sub(self.members) {
            None => Some(index),
            Some(k) if room.bodies[k].is_loose() && !self.is_known => None,
            Some(k) => {
                let at = self.of.iter().position(|of| *of == (k, place));
                at.map(|at| self.members + at)
            }
        });
        let (a, b) = (a?, b?);
        let found = self.pairs.get(&[a.min(b), a.max(b)]);
        let found = found.filter(|p| p.status != Status::Pass);
        Some(found.map(|p| (*p).clone()))
    }
}

/// What is so of two bodies: members, or, counted on after those, bodies of the room.
fn verdict<'h, B: GeometryBackend>(
    both: [usize; 2],
    room: &'h Room,
    measured: &Measured<'_>,
    s: &Swept<'_>,
    pose_at: &mut PoseAt<'_>,
    backend: &mut B,
) -> Judged<'h> {
    let members = s.handles.len();
    let ones = both.map(|index| match index.checked_sub(members) {
        Some(k) => One {
            on: room.bodies[k].owner(),
            alike: room.alike(k).collect(),
            places: room.bodies[k].places.clone(),
        },
        None => One {
            on: index,
            alike: Vec::new(),
            places: (s.handles[index].iter())
                .map(|&solid| Place::exact(solid, Vec::new()))
                .collect(),
        },
    });
    let [a, b] = &ones;
    // Which of the two has more to it than one place.
    let is_first = a.body().is_some_and(|body| !body.is_exact()) || b.body().is_none();
    let own = usize::from(!is_first);
    let is_loose = ones[own].body().is_some_and(Body::is_loose);
    let hint = match is_loose {
        true => ". Give both its interfaces a locator",
        false => "",
    };
    // (Of the names of that one and of the other.)
    let undecided = |detail: &dyn Fn(&str, &str) -> String| -> Vec<Verdict> {
        let each = each_told(&ones, s.names, [None; 2]).into_iter();
        let each = each.map(|(parts, [first, second])| Verdict {
            parts,
            status: Status::Indeterminate,
            at: None,
            detail: match is_first {
                true => detail(&first, &second),
                false => detail(&second, &first),
            },
        });
        each.collect()
    };
    let open = |why: &dyn Fn(&str, &str) -> String| {
        undecided(&|name, other| {
            let why = why(name, other);
            format!("{why}; left indeterminate, not reported clear")
        })
    };
    let mut bodies = ones.iter().filter_map(One::body);
    if let Some(why) = bodies.find_map(|body| body.open.as_ref()) {
        return Judged::Told(open(&|name, other| {
            format!("{other} comes near {name}, and where that is is not known ({why}){hint}")
        }));
    }
    let ways = a.places.len() * b.places.len();
    if ways == 0 {
        return Judged::Told(open(&|name, other| {
            format!("{name} against {other}: a part has no solid")
        }));
    }
    if ways > MAX_WAYS {
        return Judged::Told(open(&|name, other| {
            format!(
                "{other} comes near {name}, and there are {ways} ways for them to be beside each other, too many to sweep"
            )
        }));
    }
    let (mut clear, mut hits, mut others) = (Vec::new(), Vec::new(), Vec::new());
    let each = (0..a.places.len()).flat_map(|i| (0..b.places.len()).map(move |j| [i, j]));
    for [i, j] in each {
        let (p, q) = (&a.places[i], &b.places[j]);
        let at = if is_first { p.at } else { q.at };
        let mut swept = |x: Handle, y: Handle| {
            let found = sweep([(x, a.on), (y, b.on)], s, pose_at, backend);
            found.filter(|m| m.status != Status::Pass)
        };
        let most = measured.found([(both[0], i), (both[1], j)], room);
        let Some(most) = most.unwrap_or_else(|| swept(p.within, q.within)) else {
            clear.push(at);
            continue;
        };
        let (least, detail) = match (p.surely, q.surely) {
            (Some(x), Some(y)) if (x, y) == (p.within, q.within) => {
                let detail = most.detail.clone();
                (Some(most), detail)
            }
            (Some(x), Some(y)) => (swept(x, y), most.detail),
            _ => (None, most.detail),
        };
        match least.filter(|l| l.status == Status::Fail) {
            Some(found) => hits.push(Hit {
                places: [i, j],
                at,
                found,
            }),
            None => others.push(detail),
        }
    }
    if clear.len() == ways {
        return Judged::Told(Vec::new());
    }
    hits.sort_by(|a, b| first_of(a.found.at, b.found.at));
    if let Some(first) = hits.first().filter(|_| hits.len() == ways) {
        let where_ever = match ways {
            1 => String::new(),
            _ => format!(", in each of the {ways} places it may be in"),
        };
        let pieces = pieces(&ones, first, s, pose_at, backend);
        let each = each_told(&ones, s.names, pieces).into_iter();
        let each = each.map(|(parts, both)| collision(parts, &both, &first.found, &where_ever, s));
        return Judged::Told(each.collect());
    }
    if ones[own].body().is_some_and(Body::is_exact) {
        let others = others.concat();
        return Judged::Told(undecided(&|name, _| format!("{name}: {others}")));
    }
    let hit_at: Option<Vec<[f64; 2]>> = hits.iter().map(|h| h.at).collect();
    let clear: Option<Vec<[f64; 2]>> = clear.into_iter().collect();
    let undecided = open(&|name, other| {
        match (&hit_at, &clear) {
        _ if ways == 1 => format!(
            "{other} comes as near to {name} as the corners of its nut may be, and how that is turned is not known"
        ),
        (Some(hits), Some(clear)) if !hits.is_empty() && !clear.is_empty() => format!(
            "{name} may be in one of several places: at {} {other} runs into it, at {} it does not{hint}",
            told(hits),
            told(clear)
        ),
        _ => format!(
            "{name} may be in one of several places, and {other} is not shown to miss it in each of them{hint}"
        ),
    }
    });
    match both[own].checked_sub(members) {
        Some(bolt) if is_loose && ways == ones[own].places.len() && !hits.is_empty() => {
            let is_free = |k: usize| !hits.iter().any(|h| h.places[own] == k);
            Judged::Several(Several {
                by: both[1 - own],
                bolt,
                free: (0..ways).map(is_free).collect(),
                ones,
                own,
                hits,
                undecided,
            })
        }
        _ => Judged::Told(undecided),
    }
}

/// Earlier in the sweep first.
fn first_of(a: Option<f64>, b: Option<f64>) -> std::cmp::Ordering {
    let of = |at: Option<f64>| at.unwrap_or(f64::INFINITY);
    of(a).total_cmp(&of(b))
}

/// The names of both, each of the first with each of the second, and the two parts that they are told of, the smaller index
/// first.
fn each_told(
    ones: &[One; 2],
    names: &[String],
    pieces: [Option<Told>; 2],
) -> Vec<([usize; 2], [String; 2])> {
    let second = ones[1].told(names, pieces[1]);
    let mut out = Vec::new();
    for (x, first) in ones[0].told(names, pieces[0]) {
        for (y, second) in &second {
            out.push(([x.min(*y), x.max(*y)], [first.clone(), second.clone()]));
        }
    }
    out
}

fn collision(
    parts: [usize; 2],
    [first, second]: &[String; 2],
    found: &PairMotion,
    more: &str,
    s: &Swept<'_>,
) -> Verdict {
    let at = found.at.map(|at| s.shown.text(at - s.shown.value(0.0)));
    let at = at.unwrap_or_default();
    let shared = found.overlap.map(|v| format!(" ({v:.4}mm³ overlap)"));
    let shared = shared.unwrap_or_default();
    Verdict {
        parts,
        status: Status::Fail,
        at: found.at,
        detail: format!("{first} and {second} collide at driver {at}{shared}{more}"),
    }
}

/// Bolts without a locator that one body runs into in so many of their places that they cannot all be in others: it runs into
/// one of them.
fn one_of_them(
    bolts: &[&Several],
    s: &Swept<'_>,
    pose_at: &mut PoseAt<'_>,
    backend: &mut impl GeometryBackend,
) -> Option<Verdict> {
    let hits = bolts
        .iter()
        .flat_map(|b| b.hits.iter().map(move |h| (b, h)));
    let mut hits: Vec<(&&Several, &Hit)> = hits.collect();
    hits.sort_by(|a, b| first_of(a.1.found.at, b.1.found.at));
    let (of, hit) = hits.first()?;
    let mut places: Vec<[f64; 2]> = Vec::new();
    for at in hits.iter().filter_map(|(_, h)| h.at) {
        if !places.contains(&at) {
            places.push(at);
        }
    }
    let all = bolts.iter().flat_map(|b| &b.ones[b.own].alike);
    let mut names: Vec<String> = all.map(|b| format!("`{}`", b.fitted.name)).collect();
    if names.len() > TOLD {
        let more = format!("{} more", names.len() - TOLD);
        names.truncate(TOLD);
        names.push(more);
    }
    let pieces = pieces(&of.ones, hit, s, pose_at, backend);
    let mut one = [0, 1].map(|k| of.ones[k].told(s.names, pieces[k]).swap_remove(0));
    let own = of.own;
    let (part, name) = &mut one[own];
    *name = (of.ones[own].body()?).told_as(&names.join(" or "), pieces[own], &s.names[*part]);
    let [(x, first), (y, second)] = one;
    let how = format!(
        ": however these bolts are put in, one of them is there, at {}",
        told(&places)
    );
    let parts = [x.min(y), x.max(y)];
    Some(collision(parts, &[first, second], &hit.found, &how, s))
}

/// What of the two bodies runs into each other there.
fn pieces(
    [a, b]: &[One; 2],
    hit: &Hit,
    s: &Swept<'_>,
    pose_at: &mut PoseAt<'_>,
    backend: &mut impl GeometryBackend,
) -> [Option<Told>; 2] {
    let (p, q) = (&a.places[hit.places[0]], &b.places[hit.places[1]]);
    let driver = hit.found.at.map(|at| at - s.shown.value(0.0));
    let rel = driver.and_then(|q| relative(s.base, &pose_at(q)?, a.on, b.on));
    let mark = backend.arena_mark();
    let mut piece_of = |one: &Place, other: Handle, rel: Option<Transform>| -> Option<Told> {
        if one.made_of.len() < 2 {
            return one.made_of.first().map(|m| m.0);
        }
        let other = place(backend, other, &rel?).ok()?;
        let mut most: Option<(f64, Told)> = None;
        for &(told, solid) in &one.made_of {
            let shared = backend.common_volume(solid, other).ok()?;
            if shared > most.map_or(0.0, |m| m.0) {
                most = Some((shared, told));
            }
        }
        most.map(|m| m.1)
    };
    let pieces = [
        piece_of(p, q.within, rel),
        piece_of(q, p.within, rel.map(|r| r.inverse())),
    ];
    let _ = backend.arena_truncate(mark);
    pieces
}

/// Two solids, each with the pose of a member, past each other. `None`: they do not come near each other.
fn sweep(
    both: [(Handle, usize); 2],
    s: &Swept<'_>,
    pose_at: &mut PoseAt<'_>,
    backend: &mut impl GeometryBackend,
) -> Option<PairMotion> {
    let handles = both.map(|(h, _)| Some(h));
    let boxes = both.map(|(h, _)| member_box(backend, h));
    let home = |m: usize| s.base.get(m).copied().flatten();
    let local = [0, 1].map(|k| Some(moved_box(&boxes[k]?, &home(both[k].1)?.inverse())));
    let bodies = Bodies {
        trouble: vec![None; 2],
        carried: Vec::new(),
        moved_with: both.map(|(_, m)| m).to_vec(),
        samples: super::SUBDIVISION_BUDGET,
    };
    let found = check_pairs(
        backend,
        &handles,
        &boxes,
        &local,
        s.base,
        s.poses,
        s.qs,
        &both.map(|(_, m)| s.names[m].clone()),
        &bodies,
        s.untraced,
        pose_at,
        s.path,
        s.shown,
        &|_, _| true,
        None,
    );
    found.into_iter().next()
}
