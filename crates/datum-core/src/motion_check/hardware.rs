//! The screws, washers and nuts of the bolts in a sweep. Each is a body of its own that has the pose of the part it is screwed
//! into, so that a collision is told by its name. Where a bolt may be in several places, or a nut turned any way, it runs into
//! something for certain only where it does so in each of them.

use super::{
    check_pairs, moved_box, relative, union_box, Bodies, FittedGap, Nearest, PairGap, PairMotion,
    PathSweep, Shown, NEAR_MM,
};
use crate::assembly::{AssemblyGraph, SolveResult, Transform};
use crate::assembly_collision::member_box;
use crate::discharge::Status;
use crate::fitted::room::{Body, Place, Room, Told};
use crate::fitted::GoesWith;
use crate::geom::{BBox, GeometryBackend, Handle};
use crate::insertion::spots::told;
use crate::ir::Design;
use crate::mechanism::{place, UntracedTurn};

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
}

/// The bodies of a sweep: those of the members, then those of the hardware.
pub(super) struct All {
    /// Of each piece of hardware: into the bodies of the room.
    of: Vec<usize>,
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
struct Verdict {
    /// The parts it is told of, the smaller index first.
    parts: [usize; 2],
    status: Status,
    at: Option<f64>,
    detail: String,
}

/// One of the two bodies of a pair.
struct One<'h> {
    /// Into the bodies of the sweep, and the member it moves with.
    index: usize,
    on: usize,
    body: Option<&'h Body>,
    places: Vec<Place>,
}

impl One<'_> {
    /// Told by its name; `piece`: that of it alone.
    fn told(&self, names: &[String], piece: Option<Told>) -> (usize, String) {
        let name = |m: usize| names.get(m).cloned().unwrap_or_default();
        match self.body {
            None => (self.on, format!("`{}`", name(self.on))),
            Some(body) => {
                let part = body.part(piece);
                (part, body.told(piece, &name(part)))
            }
        }
    }
}

impl<'a> Hardware<'a> {
    pub(super) fn none() -> Self {
        Hardware { room: None }
    }

    /// `members`: their solids at the build pose.
    pub(super) fn of(
        design: &'a Design,
        at: (&'a AssemblyGraph, &'a SolveResult),
        members: &[Option<Handle>],
        backend: &mut impl GeometryBackend,
    ) -> Self {
        let room = Room::of(design, at, members, backend);
        Hardware {
            room: Some(room).filter(|r| !r.bodies.is_empty()),
        }
    }

    fn bodies(&self) -> &[Body] {
        self.room.as_ref().map_or(&[], |r| &r.bodies)
    }

    /// The bodies of the members, `(handles, boxes, boxes in their own frames)`, with those of the hardware.
    pub(super) fn with(
        &mut self,
        (handles, boxes, local): (&[Option<Handle>], &[Option<BBox>], &[Option<BBox>]),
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
        };
        if let Some(room) = &mut self.room {
            room.renew(backend);
        }
        for (k, body) in self.bodies().iter().enumerate() {
            let on = body.owner();
            let places = body.places.iter().map(|p| Some(p.within));
            // (One of which nothing is known is not measured.)
            let unknown = body.places.is_empty().then_some(None);
            for solid in places.chain(unknown) {
                let bounds = solid.and_then(|h| member_box(backend, h));
                let home = base.get(on).copied().flatten();
                all.of.push(k);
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

    /// Whether the bodies `a` and `b` are asked about: no piece against the two parts that it holds together, nor against one of
    /// its own bolt.
    pub(super) fn asks(&self, all: &All, a: usize, b: usize) -> bool {
        let members = all.handles.len() - all.of.len();
        let piece = |k: usize| Some(&self.bodies()[all.of[k.checked_sub(members)?]].fitted);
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
        let is_clear = |p: &PairMotion| p.status == Status::Pass;
        let (kept, own): (Vec<_>, Vec<_>) = std::mem::take(pairs)
            .into_iter()
            .partition(|p| p.b < members);
        *pairs = kept;
        let mut asked: Vec<([usize; 2], PairMotion)> = Vec::new();
        for p in own.into_iter().filter(|p| !is_clear(p)) {
            let index = |k: usize| match k.checked_sub(members) {
                Some(k) => members + all.of[k],
                None => k,
            };
            // (Of a piece with several places one pair speaks for all.)
            let both = [index(p.a), index(p.b)];
            if !asked.iter().any(|(known, _)| *known == both) {
                asked.push((both, p));
            }
        }
        // (Before any of them is looked for.)
        let is_exact =
            |k: &usize| (k.checked_sub(members)).is_none_or(|k| self.bodies()[k].is_exact());
        let exact: Vec<bool> = asked
            .iter()
            .map(|(both, _)| both.iter().all(is_exact))
            .collect();
        let mut told: Vec<Verdict> = Vec::new();
        for ((both, found), was_exact) in asked.into_iter().zip(exact) {
            told.extend(self.verdict((both, found, was_exact), s, pose_at, backend));
        }
        while let Some(first) = told.first() {
            let parts = first.parts;
            let is_same = |v: &Verdict| v.parts == parts;
            let (these, others): (Vec<_>, Vec<_>) = told.into_iter().partition(is_same);
            told = others;
            let worst = |status, v: &Verdict| crate::joint::worst(status, v.status);
            let status = these.iter().fold(Status::Pass, worst);
            let at_worst: Vec<&Verdict> = these.iter().filter(|v| v.status == status).collect();
            let more = match at_worst.len().saturating_sub(TOLD) {
                0 => String::new(),
                more => format!("; and {more} more like that"),
            };
            let details = at_worst.iter().take(TOLD).map(|v| v.detail.as_str());
            let detail = details.collect::<Vec<_>>().join("; ") + &more;
            let [a, b] = parts;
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
                Some(p) if p.status == status => p.detail = format!("{}; {}", p.detail, own.detail),
                Some(p) if crate::joint::worst(p.status, status) == status => *p = own,
                Some(_) => {}
            }
        }
    }

    /// What is so of two bodies (a member, or `members` and more into the bodies of the room), of which the sweep of where they are
    /// at most `found` something; `was_exact`: that was of the two as they are. `None`: they are clear.
    fn verdict<B: GeometryBackend>(
        &mut self,
        (both, found, was_exact): ([usize; 2], PairMotion, bool),
        s: &Swept<'_>,
        pose_at: &mut PoseAt<'_>,
        backend: &mut B,
    ) -> Option<Verdict> {
        let members = s.handles.len();
        let room = self.room.as_mut()?;
        let is_loose = |b: &Body| matches!(b.fitted.goes_with, GoesWith::Somewhere(_));
        let own = both.iter().filter_map(|k| k.checked_sub(members));
        if own.map(|k| &room.bodies[k]).any(is_loose) {
            room.look(backend);
        }
        let room = &*room;
        let one = |index: usize| match index.checked_sub(members) {
            Some(k) => One {
                index,
                on: room.bodies[k].owner(),
                body: Some(&room.bodies[k]),
                places: room.bodies[k].places.clone(),
            },
            None => One {
                index,
                on: index,
                body: None,
                places: (s.handles[index].iter())
                    .map(|&h| Place {
                        within: h,
                        surely: Some(h),
                        made_of: Vec::new(),
                        at: None,
                        face: None,
                    })
                    .collect(),
            },
        };
        let [a, b] = both.map(one);
        let whole = |status: Status, why: String| {
            let [(x, _), (y, _)] = [&a, &b].map(|o| o.told(s.names, None));
            Some(Verdict {
                parts: [x.min(y), x.max(y)],
                status,
                at: None,
                detail: format!("{why}; left indeterminate, not reported clear"),
            })
        };
        let names = [&a, &b].map(|o| o.told(s.names, None).1);
        // Where one of them is is not known.
        for (own, other) in [(&a, 1), (&b, 0)] {
            let Some(body) = own.body else { continue };
            if let Some(why) = &body.open {
                let hint = match is_loose(body) {
                    true => ". Give both its interfaces a locator",
                    false => "",
                };
                let (own, other) = (&names[1 - other], &names[other]);
                let why = format!(
                    "{other} comes near {own}, and where that is is not known ({why}){hint}"
                );
                return whole(Status::Indeterminate, why);
            }
        }
        let is_exact = |o: &One| o.body.is_none_or(Body::is_exact);
        if was_exact && is_exact(&a) && is_exact(&b) {
            return Some(match found.status {
                Status::Fail => collision((&a, &b), (0, 0), &found, "", s, pose_at, backend),
                _ => {
                    let own = if a.body.is_some() {
                        &names[0]
                    } else {
                        &names[1]
                    };
                    let [x, y] = [&a, &b].map(|o| o.told(s.names, None).0);
                    Verdict {
                        parts: [x.min(y), x.max(y)],
                        status: found.status,
                        at: found.at,
                        detail: format!("{own}: {}", found.detail),
                    }
                }
            });
        }
        let ways = a.places.len() * b.places.len();
        if ways > MAX_WAYS {
            let why = format!("they may be beside each other in {ways} ways, more than are swept");
            return whole(
                Status::Indeterminate,
                format!("{} / {}: {why}", names[0], names[1]),
            );
        }
        let (mut clear, mut hits, mut open) = (Vec::new(), Vec::new(), Vec::new());
        let mut first: Option<((usize, usize), PairMotion)> = None;
        for (i, p) in a.places.iter().enumerate() {
            for (k, q) in b.places.iter().enumerate() {
                let mut swept = |x: Handle, y: Handle, backend: &mut B| {
                    sweep([(x, a.on), (y, b.on)], s, pose_at, backend)
                };
                let most = swept(p.within, q.within, backend);
                let Some(most) = most.filter(|m| m.status != Status::Pass) else {
                    clear.push((i, k));
                    continue;
                };
                let least = match (p.surely, q.surely) {
                    (Some(x), Some(y)) if (x, y) == (p.within, q.within) => Some(most),
                    (Some(x), Some(y)) => swept(x, y, backend),
                    _ => None,
                };
                match least.filter(|l| l.status == Status::Fail) {
                    Some(l) => {
                        hits.push((i, k));
                        first.get_or_insert(((i, k), l));
                    }
                    None => open.push((i, k)),
                }
            }
        }
        if clear.len() == ways {
            return None;
        }
        if let Some((at, least)) = first.as_ref().filter(|_| hits.len() == ways) {
            let where_ever = if ways > 1 {
                format!(", in each of the {ways} places it may be in")
            } else {
                String::new()
            };
            return Some(collision(
                (&a, &b),
                *at,
                least,
                &where_ever,
                s,
                pose_at,
                backend,
            ));
        }
        // It is so in some of the places, or only as the corners of a nut stand.
        let (own, other) = match a.places.len() > 1 || b.body.is_none() {
            true => (&a, &b),
            false => (&b, &a),
        };
        let is_a = own.index == a.index;
        let at = |ways: &[(usize, usize)]| -> Option<String> {
            let mut all: Vec<[f64; 2]> = Vec::new();
            for &(i, k) in ways {
                let at = own.places[if is_a { i } else { k }].at?;
                if !all.contains(&at) {
                    all.push(at);
                }
            }
            (!all.is_empty()).then(|| told(&all))
        };
        let (own, other) = (own.told(s.names, None).1, other.told(s.names, None).1);
        let why = match (at(&hits), at(&clear)) {
            _ if ways == 1 || hits.is_empty() && clear.is_empty() => format!(
                "{other} comes as near to {own} as the corners of its nut may be, and how that is turned is not known"
            ),
            (Some(hits), Some(clear)) => format!(
                "{own} may be in one of several places: at {hits} {other} runs into it, at {clear} it does not. Give both its \
                 interfaces a locator"
            ),
            _ => format!("{own} may be in one of several places, and {other} is not shown to miss it in each of them"),
        };
        whole(Status::Indeterminate, why)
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
                    let body = &self.bodies()[all.of[k]];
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
        out.sort_by(|a, b| a.gap.total_cmp(&b.gap));
        out
    }

    /// Whether how near this body of the sweep comes can be told: it is known where it is.
    pub(super) fn is_exact(&self, all: &All, k: usize) -> bool {
        let members = all.handles.len() - all.of.len();
        let body = k.checked_sub(members).map(|k| &self.bodies()[all.of[k]]);
        body.is_none_or(Body::is_exact)
    }
}

fn q_text(shown: Shown, at: Option<f64>) -> String {
    at.map_or_else(String::new, |at| shown.text(at - shown.value(0.0)))
}

/// The collision that a sweep found: what of the two bodies, in these of their places, runs into each other.
#[allow(clippy::too_many_arguments)]
fn collision(
    (a, b): (&One, &One),
    (i, k): (usize, usize),
    found: &PairMotion,
    where_ever: &str,
    s: &Swept<'_>,
    pose_at: &mut PoseAt<'_>,
    backend: &mut impl GeometryBackend,
) -> Verdict {
    let q = found.at.map(|at| at - s.shown.value(0.0));
    let rel = q.and_then(|q| relative(s.base, &pose_at(q)?, a.on, b.on));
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
    let (p, q) = (&a.places[i], &b.places[k]);
    let pieces = [
        piece_of(p, q.within, rel),
        piece_of(q, p.within, rel.map(|r| r.inverse())),
    ];
    let _ = backend.arena_truncate(mark);
    let [(x, first), (y, second)] =
        [(a, pieces[0]), (b, pieces[1])].map(|(o, piece)| o.told(s.names, piece));
    let at = q_text(s.shown, found.at);
    let shared = found
        .overlap
        .map_or(String::new(), |v| format!(" ({v:.4}mm³ overlap)"));
    Verdict {
        parts: [x.min(y), x.max(y)],
        status: Status::Fail,
        at: found.at,
        detail: format!("{first} and {second} collide at driver {at}{shared}{where_ever}"),
    }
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
