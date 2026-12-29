//! Where a part that goes straight on turns aside.
//!
//! The ways round a corner that every part has go along their first leg as far as the part is long, and
//! 2 mm more ([`super::first_leg_length`]). That is out of whatever it sits in, but maybe farther than
//! there is room. So a part that gets out on none of them is asked where it can turn ([`Asked`]): how far
//! it goes straight on past what is there, and from where on that stretch nothing is in its way aside.
//!
//! What comes of that is a way like the others ([`Candidate`]): the searches judge it as they judge
//! those, and the mounting steps tell its length. It is asked last of all, so that an order found
//! without it stays as it is.

use super::aboard::Aboard;
use super::fastener_path::dot;
use super::rigid_path::{price, KERNEL_WORK, SLIDE_WORK};
use super::{
    advanced, box_union, retraction_along, shifted_box, sweep_window, Candidate, GeometryBackend,
    JointMotion, Judge, LocatedGeom, Mover, OrderSearch, PairMemo, SpringSearch, SweepFrom,
    SweepSpec, Table, DIAGONALS, MESH_DISTANCE_CAP_MM, MOTION_CLEARANCE_ALLOWANCE, WORLD,
};
use crate::assembly::{AssemblyEdge, SolveResult, Transform};
use crate::assembly_collision::box_separation;
use crate::collide::{
    judge_quick, triangles_between, MeshInstance, Quick, Verdict, CONTACT_TOLERANCE_MM,
};
use crate::discharge::Status;
use crate::geom::{BBox, Handle};
use std::cell::Cell;
use std::collections::{BTreeMap, BTreeSet};
use std::sync::{Arc, Mutex};

/// How exactly (mm) it is measured where a part may turn; a way of no more is only play.
const NEAR_MM: f64 = 0.05;

/// The ways that go at least this far (mm) straight on are asked before the shorter ones.
pub(super) const LONG_MM: f64 = 1.0;

/// How much farther (mm) than it has to a part goes before it turns, where there is room for that and as
/// much again.
const PAST_MM: f64 = 2.0;

/// How far apart (mm) the poses of a body that slides along another one are looked at.
const STEP_MM: f64 = 1.0;

/// So far (mm) from its place it is asked whether a body is held there by one without a mesh.
const SOON_MM: f64 = 10.0;

/// Two bodies that reach deeper (mm) into each other than this run into each other: more than their
/// meshes are off.
const DEEP_MM: f64 = 2.0 * CONTACT_TOLERANCE_MM;

/// Where a part is deep in what is over it the next pose is so far (mm) back at most: a gap up to this wide
/// may be passed there.
const NARROW_MM: f64 = 0.25;

/// How many poses are looked at at most to get out from under something.
const MAX_POSES: f64 = 400.0;

/// How often a stretch is halved at most: enough to know it to [`NEAR_MM`] up to 2^59 mm.
const HALVINGS: usize = 64;

/// At most so many ways of one part are given to the search with springs, which asks more of them than
/// that they are free.
const MOST_WAYS: usize = 4;

/// Work of judging a pose at which two bodies run into each other, in judgements of one where they are
/// apart. (Where they touch, or the meshes do not say, it is about that of the kernel.)
const DEEP_WORK: usize = 3;

/// So many triangles of the two near a pose take as long as all else about judging it.
const NEAR_A_JUDGEMENT: usize = 60;

/// A way out: its first leg (a direction and how far, mm) if it goes round a corner, and the direction in
/// which it leads out.
pub(super) type Legs = (Option<([f64; 3], f64)>, [f64; 3]);

/// The two legs of a way round a corner.
#[derive(Clone, Copy, PartialEq)]
enum Leg {
    First,
    Second,
}

/// A part that is asked where it can turn aside.
pub(super) struct Asked<'a> {
    /// The machine, in which the way it is asked about is the only one the part has.
    geom: LocatedGeom<'a>,
    m: usize,
    /// How it moves, and what goes along with it.
    unit: Vec<(usize, Mover)>,
    /// What moves and what it may run into, what was in the way last first.
    pairs: Vec<(usize, usize)>,
    /// The box of all that moves.
    reach: BBox,
    poses: &'a Poses,
    /// What may be spent on it. (What is not looked at any more counts as in the way.)
    work: &'a Purse,
}

impl<'a> Asked<'a> {
    /// The part `m` in the state `present`.
    fn new(
        geom: &LocatedGeom<'a>,
        backend: &mut impl GeometryBackend,
        (m, present): (usize, &[bool]),
        (poses, work): (&'a Poses, &'a Purse),
    ) -> Asked<'a> {
        let load = geom.along(m, present);
        let mut unit = vec![(m, geom.mover(backend, m))];
        unit.extend(load.iter().map(|&r| (r, geom.mover_along(backend, r, m))));
        let there = geom.without(m, present);
        let others = (0..there.len()).filter(|&o| there[o]);
        let pairs = others.flat_map(|o| (0..unit.len()).map(move |i| (i, o)));
        let moving: Vec<usize> = unit.iter().map(|u| u.0).collect();
        Asked {
            m,
            pairs: pairs.collect(),
            reach: box_union(&geom.boxes, &moving),
            unit,
            geom: geom.clone(),
            poses,
            work,
        }
    }

    /// The `bodies`, which move as one with the ground part, past what is `there`.
    pub(super) fn with_the_ground(
        geom: &LocatedGeom<'a>,
        backend: &mut impl GeometryBackend,
        (bodies, there): (&[usize], &[usize]),
        (poses, work): (&'a Poses, &'a Purse),
    ) -> Asked<'a> {
        let mut geom = geom.clone();
        geom.both_ways[0] = true;
        // (Hardware that is carried along needs no tool.)
        for i in bodies
            .iter()
            .filter_map(|x| x.checked_sub(geom.graph.parts.len()))
        {
            geom.items[i] = None;
        }
        // (What snaps into one of them does so when all of it goes in.)
        let snaps = |x: usize| match geom.motions.get(x) {
            Some(JointMotion::Snap { partner, .. }) => there.contains(partner),
            _ => false,
        };
        let unit = bodies.iter().map(|&x| match snaps(x) {
            true => (x, geom.mover(backend, x)),
            false => (x, geom.mover_along(backend, x, 0)),
        });
        let unit: Vec<(usize, Mover)> = unit.collect();
        let pairs = there
            .iter()
            .flat_map(|&o| (0..bodies.len()).map(move |i| (i, o)));
        Asked {
            m: 0,
            pairs: pairs.collect(),
            reach: box_union(&geom.boxes, bodies),
            unit,
            geom,
            poses,
            work,
        }
    }

    /// The way out along `axis`, after that `first` leg if there is one.
    fn along(&self, (first, axis): Legs) -> Candidate {
        match first {
            Some(first) => self.way(first, axis),
            None => Candidate {
                axis,
                retraction: retraction_along(&self.geom.boxes, &self.reach, axis),
                pre: None,
            },
        }
    }

    /// Whether it gets out on that way.
    pub(super) fn gets_out(&mut self, backend: &mut impl GeometryBackend, way: Legs) -> bool {
        self.free(backend, self.along(way))
    }

    /// Whether it runs into something on that way, as far as that is soon known: by the meshes, or, where there is
    /// none, at the start.
    pub(super) fn runs_into_it(&mut self, backend: &mut impl GeometryBackend, way: Legs) -> bool {
        self.geom.cands[self.m] = vec![self.along(way)];
        self.pairs.iter().any(|&pair| {
            let legs = [Leg::First, Leg::Second].into_iter();
            let mut sweeps = legs.flat_map(|leg| self.sweeps(pair, leg));
            sweeps.any(|sweep| self.hits(backend, &sweep, SOON_MM))
        })
    }

    /// Whether it runs into something so soon (mm) along `axis`, by the same.
    pub(super) fn is_held(
        &mut self,
        backend: &mut impl GeometryBackend,
        axis: [f64; 3],
        soon: f64,
    ) -> bool {
        (0..self.pairs.len()).any(|at| {
            let sweep = self.straight(self.pairs[at], (axis, soon));
            sweep.is_some_and(|sweep| self.hits(backend, &sweep, soon))
        })
    }

    /// Whether two bodies run into each other on that sweep: by their meshes, or, where the one that stands has
    /// none, so `soon` (mm) after its start by its pieces ([`super::pieces`]).
    fn hits(&self, backend: &mut impl GeometryBackend, sweep: &SweepSpec, soon: f64) -> bool {
        if apart_all_the_way(sweep) {
            return false;
        }
        let meet = |backend: &mut _, sweep: &SweepSpec| {
            let pair = Pair::of(backend, sweep, (self.poses, self.work))?;
            Some(pair.first_hit(sweep, sweep.travel).is_some())
        };
        if let Some(known) = meet(backend, sweep) {
            return known;
        }
        if !matches!(sweep.from, SweepFrom::Seat(_)) {
            return false;
        }
        let so_far = |travel: f64| SweepSpec {
            travel,
            samples: super::sample_count(travel),
            ..*sweep
        };
        let near = so_far(sweep.travel.min(soon));
        // (Where it meets too much of it for one piece: by those that are there, and then the whole.)
        let (pieces, places, whole) = match self.geom.piece_of(backend, &near) {
            Some(None) => return false,
            Some(Some(piece)) => (vec![piece], 4, None),
            None => (
                self.geom.pieces.known(backend, sweep.stat),
                1,
                Some(sweep.stat),
            ),
        };
        if (pieces.iter()).any(|&stat| meet(backend, &SweepSpec { stat, ..near }) == Some(true)) {
            return true;
        }
        let places = (0..places).map(|k| STEP_MM * f64::from(1 << k));
        let places: Vec<f64> = places.take_while(|at| *at <= near.travel).collect();
        pieces.into_iter().chain(whole).any(|stat| {
            let at = |&at: &f64| self.shares_too_much(backend, &SweepSpec { stat, ..so_far(at) });
            places.iter().any(at)
        })
    }

    /// Whether two bodies share more at the end of that sweep than they may ([`super::Shares`]).
    fn shares_too_much(&self, backend: &mut impl GeometryBackend, sweep: &SweepSpec) -> bool {
        let (SweepFrom::Seat(body) | SweepFrom::Corner(body, ..)) = sweep.from;
        let bodies = (body, sweep.stat);
        let to = sweep.axis.map(|a| a * sweep.travel);
        if let Some(clear) = self.poses.get(bodies, to).and_then(|known| known.clear) {
            return !clear;
        }
        let mut shared = |at: f64| super::between::shared(backend, bodies, sweep.axis, at);
        let clear = shared(sweep.travel).is_none_or(|there| {
            there <= sweep.shares.nothing()
                || sweep.shares.excuses()
                    && shared(0.0).is_none_or(|start| there <= sweep.shares.at_a_sample(start))
        });
        let known = Known {
            there: There::Unsure,
            cap: 0.0,
            clear: Some(clear),
        };
        self.poses.set(bodies, to, known);
        !clear
    }

    /// Whether it gets `far` (mm) straight along `axis`.
    pub(super) fn goes(
        &mut self,
        backend: &mut impl GeometryBackend,
        axis: [f64; 3],
        far: f64,
    ) -> bool {
        self.room(backend, axis).is_some_and(|room| room >= far)
    }

    /// So far along `first`, then along `axis` out of the machine.
    fn way(&self, first: ([f64; 3], f64), axis: [f64; 3]) -> Candidate {
        let corner = shifted_box(&self.reach, first.0, first.1);
        Candidate {
            axis,
            retraction: retraction_along(&self.geom.boxes, &corner, axis),
            pre: Some(first),
        }
    }

    /// The sweeps of the pair `(i, o)` on that `leg` of the way.
    fn sweeps(&self, (i, o): (usize, usize), leg: Leg) -> impl Iterator<Item = SweepSpec> {
        let (x, mover) = &self.unit[i];
        let sweeps = self.geom.specs_along(mover, *x, (self.m, 0), o).sweeps;
        let of_leg =
            move |s: &SweepSpec| matches!(s.from, SweepFrom::Seat(_)) == (leg == Leg::First);
        sweeps.into_iter().filter(of_leg)
    }

    /// Something that is in the way aside, and how far (mm) out on that. (Not where: what has no mesh.)
    fn over_it(
        &mut self,
        backend: &mut impl GeometryBackend,
        way: Candidate,
    ) -> Option<Option<(Pair<'a>, f64)>> {
        self.geom.cands[self.m] = vec![way];
        let mut pairs = self.pairs.iter().enumerate();
        let (at, hit) = pairs.find_map(|(at, &pair)| {
            let sweep = self.sweeps(pair, Leg::Second).next()?;
            if apart_all_the_way(&sweep) {
                return None;
            }
            let Some(pair) = Pair::of(backend, &sweep, (self.poses, self.work)) else {
                return (!self.proven(backend, &sweep, false)).then_some((at, None));
            };
            let [_, out] = pair.first_hit(&sweep, sweep.travel)?;
            Some((at, Some((pair, out))))
        })?;
        self.pairs[..=at].rotate_right(1);
        Some(hit)
    }

    /// Whether that way is free: judged as the searches do, and to the end once that has begun.
    fn free(&mut self, backend: &mut impl GeometryBackend, way: Candidate) -> bool {
        if self.work.empty() {
            return false;
        }
        self.geom.cands[self.m] = vec![way];
        self.pairs.iter().all(|&pair| {
            let legs = [Leg::First, Leg::Second].into_iter();
            let mut sweeps = legs.flat_map(|leg| self.sweeps(pair, leg));
            sweeps.all(|s| self.proven(backend, &s, true))
        })
    }

    /// Whether that sweep is clear, as the searches judge it. `begun`: also when nothing is left for it.
    fn proven(&self, backend: &mut impl GeometryBackend, sweep: &SweepSpec, begun: bool) -> bool {
        self.judged(backend, sweep, begun) == Some(Status::Pass)
    }

    /// That sweep, as the searches judge it. `None`: nothing is left for it, and it is not `begun`.
    fn judged(
        &self,
        backend: &mut impl GeometryBackend,
        sweep: &SweepSpec,
        begun: bool,
    ) -> Option<Status> {
        if apart_all_the_way(sweep) {
            return Some(Status::Pass);
        }
        if let Some(known) = self.geom.sweeps.get(&sweep.key()) {
            return Some(known);
        }
        if !begun && self.work.empty() {
            return None;
        }
        let (SweepFrom::Seat(body) | SweepFrom::Corner(body, ..)) = sweep.from;
        let bodies = [body, sweep.stat].map(|h| backend.collision_mesh(h));
        let triangles = bodies.iter().flatten().map(|b| b.mesh.triangle_count());
        self.work.pay(price(SLIDE_WORK, triangles.sum()));
        let mark = backend.arena_mark();
        let judged = self.geom.swept(backend, sweep);
        let is_kept = backend.arena_truncate(mark).is_ok();
        Some(if is_kept {
            judged
        } else {
            Status::Indeterminate
        })
    }

    /// The sweep of the pair `(i, o)` on a first leg.
    fn straight(&mut self, pair: (usize, usize), first: ([f64; 3], f64)) -> Option<SweepSpec> {
        self.geom.cands[self.m] = vec![self.way(first, first.0)];
        self.sweeps(pair, Leg::First).next()
    }

    /// How far (mm) it goes straight on along `axis` past everything. `None`: no way worth the name.
    fn room(&mut self, backend: &mut impl GeometryBackend, axis: [f64; 3]) -> Option<f64> {
        let (far, _) = self.reach(backend, axis)?;
        (far > NEAR_MM).then_some(far)
    }

    /// How far (mm) it goes straight on along `axis`, and what ends that (`None`: nothing does).
    fn reach(
        &mut self,
        backend: &mut impl GeometryBackend,
        axis: [f64; 3],
    ) -> Option<(f64, Option<usize>)> {
        let mut far = retraction_along(&self.geom.boxes, &self.reach, axis);
        let mut by = None;
        if !far.is_finite() {
            return None;
        }
        for at in 0..self.pairs.len() {
            let pair = self.pairs[at];
            let Some(whole) = self.straight(pair, (axis, far)) else {
                continue;
            };
            if apart_all_the_way(&whole) {
                continue;
            }
            let before = far;
            far = match Pair::of(backend, &whole, (self.poses, self.work)) {
                Some(pair) => match pair.first_hit(&whole, far) {
                    Some(ends) => {
                        let clear = |at| pair.clear(backend, pair.to([(axis, at)]));
                        nearest(ends, clear)[0]
                    }
                    None => far,
                },
                None => {
                    let mut clear = |length: f64| {
                        let sweep = self.straight(pair, (axis, length));
                        sweep.is_none_or(|s| self.proven(backend, &s, false))
                    };
                    match clear(far) {
                        true => far,
                        false => nearest([0.0, far], clear)[0],
                    }
                }
            };
            if far < before {
                by = Some(pair.1);
            }
            if far <= NEAR_MM {
                self.pairs[..=at].rotate_right(1);
                break;
            }
        }
        Some((far, by))
    }

    /// [`Self::reach`] (`found`) by the sweeps that judge a way, too: they miss no wall that is thinner than two poses
    /// are apart. `None`: that nothing ends it is not shown.
    fn reach_swept(
        &mut self,
        backend: &mut impl GeometryBackend,
        axis: [f64; 3],
        found: (f64, Option<usize>),
    ) -> Option<(f64, Option<usize>)> {
        let (mut far, mut by) = found;
        let mut open = false;
        for pair in self.pairs.clone() {
            let mut judged = |length: f64| {
                let sweep = self.straight(pair, (axis, length));
                sweep.map_or(Some(Status::Pass), |s| self.judged(backend, &s, false))
            };
            match judged(far) {
                Some(Status::Pass) => {}
                Some(Status::Fail) => {
                    far = nearest([0.0, far], |length| judged(length) != Some(Status::Fail))[0];
                    by = Some(pair.1);
                }
                Some(Status::Indeterminate) | None => open = true,
            }
        }
        (by.is_some() || !open).then_some((far, by))
    }

    /// Whether all that moves and all that it may meet has a mesh: without, looking for a place to turn takes far
    /// too long.
    pub(super) fn has_meshes(&self, backend: &mut impl GeometryBackend) -> bool {
        let mut all = self.pairs.iter().map(|&(i, o)| (self.unit[i].1.moving, o));
        all.all(|(own, o)| {
            let handles = [own, self.geom.handles[o]];
            handles.iter().all(|&h| backend.collision_mesh(h).is_some())
        })
    }

    /// Its ways out that turn aside where nothing is in the way, along each pair of a direction `straight`
    /// on, `least` (mm) at least, and one of the `asides`: at most `most`, and those that are found for its work.
    pub(super) fn ways_aside(
        &mut self,
        backend: &mut impl GeometryBackend,
        (straight, asides): (&[[f64; 3]], &[[f64; 3]]),
        (most, least): (usize, f64),
    ) -> Vec<Candidate> {
        let mut found = Vec::new();
        // Every straight leg that leads somewhere: the long ones first.
        let mut short = Vec::new();
        for &axis in straight {
            if least > NEAR_MM && self.is_held(backend, axis, least) {
                continue;
            }
            let Some(room) = self.room(backend, axis).filter(|room| *room >= least) else {
                continue;
            };
            if room < LONG_MM {
                short.push((axis, room));
            } else if self.turns(backend, (axis, room), asides, (&mut found, most)) {
                return found;
            }
        }
        for leg in short {
            if self.turns(backend, leg, asides, (&mut found, most)) {
                break;
            }
        }
        found
    }

    /// Add to `found` the ways that turn off the straight leg `(axis, room)`. Whether there are `most`.
    fn turns(
        &mut self,
        backend: &mut impl GeometryBackend,
        (axis, room): ([f64; 3], f64),
        asides: &[[f64; 3]],
        (found, most): (&mut Vec<Candidate>, usize),
    ) -> bool {
        for &aside in asides.iter().filter(|w| dot(**w, axis).abs() <= 0.99) {
            if found.len() == most || self.work.empty() {
                break;
            }
            found.extend(self.turn(backend, (axis, room), aside));
        }
        found.len() == most
    }

    /// The way that turns to `aside` somewhere on the `room` (mm) there is along `axis`.
    fn turn(
        &mut self,
        backend: &mut impl GeometryBackend,
        (axis, room): ([f64; 3], f64),
        aside: [f64; 3],
    ) -> Option<Candidate> {
        // The farthest place, back out from under what is over the part there. (Each time farther back at
        // least than the time before: what a body scrapes along all the way is given up soon.)
        let mut last = room;
        let mut least = NEAR_MM;
        while let Some(hit) = {
            let way = self.way((axis, last), aside);
            self.over_it(backend, way)
        } {
            let step = (room / MAX_POSES).max(NEAR_MM);
            let back = match hit {
                Some((pair, out)) => pair.back((axis, last), (aside, out), step)?,
                None => last - least,
            };
            last = back.min(last - least);
            least *= 2.0;
            if last <= NEAR_MM {
                return None;
            }
        }
        // The first one, and one that is not at the end of either.
        let mut clear = |length: f64| {
            let way = self.way((axis, length), aside);
            self.over_it(backend, way).is_none()
        };
        let [_, first] = nearest([0.0, last], |length| !clear(length));
        let between = first + (0.5 * (last - first)).min(PAST_MM);
        let round = (between * 10.0).round() / 10.0;
        let lengths = [round, between, last];
        let lengths = lengths.into_iter().filter(|l| (first..=last).contains(l));
        let ways = lengths.map(|length| self.way((axis, length), aside));
        let mut ways = ways.collect::<Vec<_>>().into_iter();
        ways.find(|&way| self.free(backend, way))
    }
}

/// Whether the boxes of the two bodies of a sweep never come near each other on it.
fn apart_all_the_way(sweep: &SweepSpec) -> bool {
    let near = |(a, b)| sweep_window(&a, &b, sweep.axis, sweep.travel, sweep.samples).is_some();
    !sweep.mbox.zip(sweep.sbox).is_none_or(near)
}

/// Two bodies as a sweep has them, for one pose after the other.
struct Pair<'w> {
    moving: MeshInstance,
    still: MeshInstance,
    bodies: (Handle, Handle),
    /// How the moving one came to where the sweep starts.
    came: [f64; 3],
    poses: &'w Poses,
    work: &'w Purse,
}

/// What two bodies do at one pose, as far as their meshes say.
#[derive(Clone, Copy, PartialEq)]
enum There {
    /// So far (mm) apart at least; 0 where they touch.
    Clear(f64),
    Unsure,
    /// They run into each other, about so deep (mm).
    Collide(f64),
}

/// What is known of a pose.
#[derive(Clone, Copy)]
struct Known {
    there: There,
    /// Gaps are told up to this (mm).
    cap: f64,
    /// By what they share, where the meshes do not say.
    clear: Option<bool>,
}

impl Known {
    fn holds_up_to(&self, cap: f64) -> bool {
        self.cap >= cap || !matches!(self.there, There::Clear(gap) if gap > 0.0)
    }
}

/// Two bodies, and how far (mm, its bits) the first one has moved from where it was built.
type Pose = ((Handle, Handle), [u64; 3]);

/// The poses judged so far. (Every turn is asked from the same few places, and once more where the search
/// begins again.)
#[derive(Clone, Default)]
pub(super) struct Poses {
    known: Arc<Mutex<BTreeMap<Pose, Known>>>,
    /// The parts that came to the end of the work they may spend, the last time nothing was found for them.
    cut_short: Arc<Mutex<BTreeSet<usize>>>,
}

impl Poses {
    /// Those of the `parts` that were asked where they turn aside, and not to the end.
    pub(super) fn cut_short(&self, parts: &[usize]) -> Vec<usize> {
        let ended = self.cut_short.lock();
        let ended = |m: &&usize| ended.as_ref().is_ok_and(|all| all.contains(m));
        parts.iter().filter(ended).copied().collect()
    }

    fn note(&self, m: usize, cut_short: bool) {
        if let Ok(mut all) = self.cut_short.lock() {
            match cut_short {
                true => all.insert(m),
                false => all.remove(&m),
            };
        }
    }

    fn at(to: [f64; 3]) -> [u64; 3] {
        // (0 and -0 are one place.)
        to.map(|x| (x + 0.0).to_bits())
    }

    fn get(&self, bodies: (Handle, Handle), to: [f64; 3]) -> Option<Known> {
        let known = self.known.lock().ok()?;
        known.get(&(bodies, Self::at(to))).copied()
    }

    fn set(&self, bodies: (Handle, Handle), to: [f64; 3], known: Known) {
        if let Ok(mut all) = self.known.lock() {
            all.insert((bodies, Self::at(to)), known);
        }
    }
}

impl<'w> Pair<'w> {
    /// `None`: one of them has no mesh.
    fn of(
        backend: &mut impl GeometryBackend,
        sweep: &SweepSpec,
        (poses, work): (&'w Poses, &'w Purse),
    ) -> Option<Pair<'w>> {
        let (SweepFrom::Seat(body) | SweepFrom::Corner(body, ..)) = sweep.from;
        let came = sweep.from.came();
        Some(Pair {
            moving: backend.collision_mesh(body)?,
            still: backend.collision_mesh(sweep.stat)?,
            bodies: (body, sweep.stat),
            came: came.map_or([0.0; 3], |(axis, length)| axis.map(|a| a * length)),
            poses,
            work,
        })
    }

    /// The moving one so far along each of `legs` from there.
    fn to<const N: usize>(&self, legs: [([f64; 3], f64); N]) -> [f64; 3] {
        let along = |k: usize| {
            legs.iter()
                .map(|(axis, length)| axis[k] * length)
                .sum::<f64>()
        };
        std::array::from_fn(|k| self.came[k] + along(k))
    }

    fn triangles(&self) -> usize {
        self.moving.mesh.triangle_count() + self.still.mesh.triangle_count()
    }

    /// `cap`: gaps are told up to this (mm).
    fn at(&self, to: [f64; 3], cap: f64) -> There {
        let known = self.poses.get(self.bodies, to);
        if let Some(known) = known.filter(|known| known.holds_up_to(cap)) {
            return known.there;
        }
        if self.work.empty() {
            return There::Collide(0.0);
        }
        let moved = self
            .moving
            .moved(&Transform::translation(to[0], to[1], to[2]));
        let judged = judge_quick(&moved, &self.still, MOTION_CLEARANCE_ALLOWANCE, cap);
        let (there, work) = match judged {
            Quick::Done(Verdict::Apart(gap)) => (There::Clear(gap), 1),
            Quick::Done(Verdict::Touch) => (There::Clear(0.0), KERNEL_WORK),
            Quick::Done(Verdict::Collide) => (There::Collide(0.0), KERNEL_WORK),
            Quick::Deep(depth) if depth > DEEP_MM => (There::Collide(depth), DEEP_WORK),
            Quick::Done(Verdict::Unsure) | Quick::Deep(_) => (There::Unsure, KERNEL_WORK),
        };
        let near = triangles_between(&moved, &self.still);
        self.work.pay(work + work * near / NEAR_A_JUDGEMENT);
        let known = Known {
            there,
            cap,
            clear: None,
        };
        self.poses.set(self.bodies, to, known);
        there
    }

    /// Whether they are clear of each other there: by what they share where the meshes do not say.
    fn clear(&self, backend: &mut impl GeometryBackend, to: [f64; 3]) -> bool {
        match self.at(to, NEAR_MM) {
            There::Clear(_) => true,
            There::Collide(_) => false,
            There::Unsure => {
                let known = self.poses.get(self.bodies, to);
                if let Some(clear) = known.and_then(|known| known.clear) {
                    return clear;
                }
                if self.work.empty() {
                    return false;
                }
                self.work.pay(price(KERNEL_WORK, self.triangles()));
                let shared = super::between::shared(backend, self.bodies, to, 1.0);
                let clear = shared.is_some_and(|v| v <= MOTION_CLEARANCE_ALLOWANCE);
                let known = known.map(|known| Known {
                    clear: Some(clear),
                    ..known
                });
                known
                    .into_iter()
                    .for_each(|k| self.poses.set(self.bodies, to, k));
                clear
            }
        }
    }

    /// How far (mm) the moving body of the sweep goes before it runs into the other one, by the meshes,
    /// so only as a place to look at: the last pose that is clear, and the first one found that is not.
    /// Two that run into each other where the way starts do not until they are apart. `None`: it does not
    /// within `far`.
    fn first_hit(&self, sweep: &SweepSpec, far: f64) -> Option<[f64; 2]> {
        let boxes = sweep.mbox.zip(sweep.sbox);
        let (mut at, mut last) = (0.0, 0.0);
        let from_the_start = matches!(self.at(self.to([]), NEAR_MM), There::Collide(_));
        let mut apart = !(from_the_start && sweep.shares.excuses());
        while at <= far {
            let gap = boxes
                .and_then(|(own, its)| box_separation(&shifted_box(&own, sweep.axis, at), &its));
            let there = match gap {
                Some(gap) => There::Clear(gap),
                None => self.at(self.to([(sweep.axis, at)]), MESH_DISTANCE_CAP_MM),
            };
            let mut on = STEP_MM.max(far / super::MAX_SAMPLES as f64);
            match there {
                There::Clear(gap) => {
                    (apart, last) = (true, at);
                    on = on.max(gap);
                }
                There::Collide(_) if apart => return Some([last, at]),
                There::Collide(_) | There::Unsure => {}
            }
            at += on;
        }
        None
    }

    /// The place nearest to `from`, back to the seat along `axis`, where the moving body is clear of what
    /// it hit so far `out` on its way `aside` from there. `None`: there is none.
    fn back(
        &self,
        (axis, from): ([f64; 3], f64),
        (aside, out): ([f64; 3], f64),
        step: f64,
    ) -> Option<f64> {
        let there = |at: f64| self.at(self.to([(axis, at - from), (aside, out)]), NEAR_MM);
        let mut at = from;
        loop {
            let on = match there(at) {
                There::Collide(deep) => deep.min(NARROW_MM).max(step),
                _ if at == from => step,
                _ => break,
            };
            at -= on;
            if at <= NEAR_MM {
                return None;
            }
        }
        let clear = |at: f64| !matches!(there(at), There::Collide(_));
        Some(nearest([at, (at + step).min(from)], clear)[0])
    }
}

/// Where on the way from one end to the other `holds` ends, between two places [`NEAR_MM`] apart: it holds
/// at the first end, and not at the second one.
pub(super) fn nearest([mut yes, mut no]: [f64; 2], mut holds: impl FnMut(f64) -> bool) -> [f64; 2] {
    for _ in 0..HALVINGS {
        let middle = 0.5 * (yes + no);
        // (Two numbers next to each other have no middle.)
        if (no - yes).abs() <= NEAR_MM || middle == yes || middle == no {
            break;
        }
        match holds(middle) {
            true => yes = middle,
            false => no = middle,
        }
    }
    [yes, no]
}

/// `axes` and what comes with them, each once.
fn each_once(axes: impl IntoIterator<Item = [f64; 3]>) -> Vec<[f64; 3]> {
    let mut out: Vec<[f64; 3]> = Vec::new();
    for a in axes {
        let known = out.iter().any(|&x| dot(x, a) > 1.0 - 1e-9);
        if !known && a.iter().all(|x| x.is_finite()) {
            out.push(a);
        }
    }
    out
}

/// What one part has spent, and up to where it may begin something new. What has begun is finished and
/// counts, whatever it costs.
pub(super) struct Purse {
    may: usize,
    spent: Cell<usize>,
}

impl Purse {
    /// One with so much in it.
    pub(super) fn of(may: usize) -> Purse {
        Purse {
            may,
            spent: Cell::new(0),
        }
    }

    fn empty(&self) -> bool {
        self.spent.get() >= self.may
    }

    fn pay(&self, work: usize) {
        self.spent.set(self.spent.get() + work);
    }
}

/// What the parts of one state may spend together, and so much more for every part of the machine. (One is
/// about 10 µs, measured on bodies of 150 to 70 000 triangles.)
const STATE_WORK: usize = 500_000;
const PART_WORK: usize = 10_000;

/// The limit of work of the parts that are asked in one state, in rounds. In the first one each may spend the
/// same small share of it. What is left then, also by those that need less, goes to those that came to
/// their end, up to the same for each, and so on until it is spent: so the order of the parts does not
/// decide which of them finds its way, and many stuck parts take no longer than a few. (What was judged is
/// known the next time: [`Poses`].) There is at least as much as one sweep takes for each part.
struct Limit {
    all: usize,
    /// What each may have spent in this round, and what each has.
    may: usize,
    spent: BTreeMap<usize, usize>,
    /// The parts still to ask in it, the next one last.
    round: Vec<usize>,
    /// Those that came to the end of their share.
    open: Vec<usize>,
}

impl Limit {
    /// `parts` of a machine of so many `members`, in which one sweep takes at most `sweep`.
    fn of(mut parts: Vec<usize>, members: usize, sweep: usize) -> Limit {
        let all = (STATE_WORK + PART_WORK * members).max(sweep * parts.len());
        parts.reverse();
        Limit {
            all,
            may: all / (2 * parts.len().max(1)),
            spent: parts.iter().map(|&m| (m, 0)).collect(),
            round: parts,
            open: Vec::new(),
        }
    }

    /// The next part to ask, and what it may spend.
    fn next(&mut self) -> Option<(usize, Purse)> {
        loop {
            while let Some(m) = self.round.pop() {
                let spent = self.spent[&m];
                if spent < self.may {
                    let (may, spent) = (self.may, Cell::new(spent));
                    return Some((m, Purse { may, spent }));
                }
                self.open.push(m);
            }
            let may = self.level();
            if may <= self.may {
                return None;
            }
            self.may = may;
            self.round = std::mem::take(&mut self.open);
            self.round.reverse();
        }
    }

    /// Up to where what is left brings the open parts, those that have spent the least first.
    fn level(&self) -> usize {
        let left = self.all.saturating_sub(self.spent.values().sum());
        let mut open: Vec<usize> = self.open.iter().map(|m| self.spent[m]).collect();
        open.sort_unstable();
        let (mut level, mut below) = (0, 0);
        for (k, &spent) in open.iter().enumerate() {
            if k > 0 && level <= spent {
                break;
            }
            below += spent;
            level = (left + below) / (k + 1);
        }
        level
    }

    /// Note what `m` has spent now: how much that was this time.
    fn settle(&mut self, m: usize, purse: &Purse) -> usize {
        if purse.empty() {
            self.open.push(m);
        }
        let now = purse.spent.get();
        now - self.spent.insert(m, now).unwrap_or(0)
    }
}

/// How far (mm) a body comes straight out of its place, and along which unit direction.
pub(super) type Farthest = Option<(f64, [f64; 3])>;

impl<'a> LocatedGeom<'a> {
    /// How far `m` comes out of the state `present` on the straight way that leads farthest, once the hardware that
    /// can go has gone, and what is in its way there: what holds it, what ends that way, or, of a part that does not
    /// move at all, what is in the way in any direction. A part that a joint guides, or that costs too much to look
    /// at, is only told what is in its way. (Nothing: no other part keeps it in.)
    pub(super) fn farthest(
        &self,
        backend: &mut impl GeometryBackend,
        m: usize,
        present: &[bool],
    ) -> (Farthest, Vec<usize>) {
        const WORK: usize = 100_000;
        let mut judge = Judge::new(self, OrderSearch::Pruned);
        let mut own = |x: usize, state: &[bool]| judge.status(self, backend, x, state);
        let own = self.unfasten(m, present, &mut own);
        if own.status != Status::Pass {
            return (None, self.fittings(m, &own.left));
        }
        let there = own.left;
        let straight = self.cands[m].iter().filter(|c| c.pre.is_none());
        let straight = each_once(straight.map(|c| c.axis));
        let work = Purse::of(WORK);
        let (mut best, mut by): (Farthest, Vec<usize>) = (None, Vec::new());
        if self.both_ways[m] && !self.slid[m] && advanced::plain(self, m) {
            let mut asked = Asked::new(self, backend, (m, &there), (&self.poses, &work));
            for axis in straight {
                let before = best.map_or(0.0, |(mm, _)| mm);
                let Some(found) = asked.reach(backend, axis) else {
                    continue;
                };
                // (Only a way that would be the farthest is looked at so closely.)
                let found = match found.1.is_none() || found.0 > before.max(NEAR_MM) {
                    true => asked.reach_swept(backend, axis, found),
                    false => Some(found),
                };
                if work.empty() {
                    break;
                }
                let Some((far, by_what)) = found else {
                    continue;
                };
                // (A part that gets out past all others is kept in by something else.)
                let Some(o) = by_what else {
                    return (None, Vec::new());
                };
                if far > before.max(NEAR_MM) {
                    (best, by) = (Some((far, axis)), vec![o]);
                } else if best.is_none() && !by.contains(&o) {
                    by.push(o);
                }
            }
            return (best, by);
        }
        let others = self.without(m, &there);
        let ways = (0..self.cands[m].len()).filter(|&k| self.cands[m][k].pre.is_none());
        let ways: Vec<usize> = ways.collect();
        let mut hits = |o: usize| {
            let past = |&way: &usize| judge.past(self, backend, (m, way), o) == Status::Fail;
            ways.iter().any(past)
        };
        let by = (0..others.len()).filter(|&o| others[o] && hits(o));
        (None, by.collect())
    }

    /// The limit of work of `parts` of the state `present`.
    fn limit(
        &self,
        backend: &mut impl GeometryBackend,
        parts: Vec<usize>,
        present: &[bool],
    ) -> Limit {
        let there = (0..self.graph.parts.len()).filter(|&m| present[m]);
        let meshes = there.filter_map(|m| backend.collision_mesh(self.handles[m]));
        let mut triangles: Vec<usize> = meshes.map(|b| b.mesh.triangle_count()).collect();
        triangles.sort_unstable_by(|a, b| b.cmp(a));
        let sweep = price(SLIDE_WORK, triangles.iter().take(2).sum());
        Limit::of(parts, self.graph.parts.len(), sweep)
    }

    /// The directions `m` may turn aside to: along the world, along the frames of what joins it to
    /// others, and along the diagonals.
    fn asides(&self, solved: &SolveResult, m: usize) -> Vec<[f64; 3]> {
        self.along_the_frames(solved, &|e| (e.a == m || e.b == m).then_some(m))
    }

    /// The directions along the world, along the frames in which connectors join a member (`of`: which one, if
    /// any), and along the diagonals.
    pub(super) fn along_the_frames(
        &self,
        solved: &SolveResult,
        of: &dyn Fn(&AssemblyEdge) -> Option<usize>,
    ) -> Vec<[f64; 3]> {
        let edges = self.graph.edges.iter();
        let of_mates = edges.filter_map(|e| {
            let m = of(e)?;
            let c = self.design.connectors.get(e.connector)?;
            let own = if e.a == m { c.a } else { c.b };
            let at =
                crate::assembly::world_interface_frame(self.design, self.graph, solved, own, m)?;
            let axis = |k: usize| [at.rot[0][k], at.rot[1][k], at.rot[2][k]];
            Some([axis(0), axis(1), axis(2)])
        });
        let of_mates = of_mates.flatten().flat_map(|a| [a, a.map(|x| -x)]);
        each_once(WORLD.into_iter().chain(of_mates).chain(DIAGONALS))
    }

    /// The ways of `m` out of the state `present` that turn aside where nothing is in the way, along each
    /// pair of directions: at most `most`, and those that are found for that `work`.
    fn ways_aside(
        &self,
        backend: &mut impl GeometryBackend,
        solved: &SolveResult,
        (m, present): (usize, &[bool]),
        (most, work): (usize, &Purse),
    ) -> Vec<Candidate> {
        let asks = self.both_ways[m] && !self.slid[m] && advanced::plain(self, m);
        if !asks || self.aboard.turns(m, present) {
            return Vec::new();
        }
        let collide = self.colliding(backend, present);
        if self.ends_in_another(&collide, &[m]) {
            return Vec::new();
        }
        let minor = &self.minor[m];
        let straight = self.cands[m].iter().enumerate();
        let straight = straight.filter(|(k, c)| c.pre.is_none() && !minor.contains(k));
        // (And the world and the diagonals: the table may have no way along them yet.)
        let straight = straight.map(|(_, c)| c.axis);
        let straight = each_once(straight.chain(WORLD).chain(DIAGONALS));
        let asides = self.asides(solved, m);
        let mut asked = Asked::new(self, backend, (m, present), (&self.poses, work));
        asked.ways_aside(backend, (&straight, &asides), (most, NEAR_MM))
    }

    /// Whether something would leave the state `present` if it could turn aside elsewhere
    /// ([`Self::turn_aside`]): with everything that goes along with it when the machine is `whole`, or with
    /// what still does.
    pub(super) fn may_turn_aside(
        &self,
        solved: &SolveResult,
        whole: &Aboard,
        backend: &mut impl GeometryBackend,
        present: &[bool],
    ) -> bool {
        let mut frees = |mut machine: LocatedGeom<'_>| {
            let mut judge = Judge::new(&machine, OrderSearch::Pruned);
            let there = (machine.steps(present), present);
            machine.turn_aside(solved, &mut judge, backend, there)
        };
        if *whole != self.aboard {
            let mut together = self.clone();
            together.reload(|aboard| *aboard = whole.clone());
            if frees(together) {
                return true;
            }
        }
        frees(self.clone())
    }

    /// Nothing leaves the state `present`: give these `parts` of it a way that turns aside where it is free,
    /// one after the other, until something leaves. Whether something does.
    pub(super) fn turn_aside(
        &mut self,
        solved: &SolveResult,
        judge: &mut Judge,
        backend: &mut impl GeometryBackend,
        (mut parts, present): (Vec<usize>, &[bool]),
    ) -> bool {
        // (The exhaustive reference goes round no corner.)
        if judge.pruned.is_none() {
            return false;
        }
        let parents = crate::assembly::parent_edges(self.graph);
        let all = self.steps(present);
        parts.sort_by_key(|&m| (self.has_dependents(&parents, &all, m), !self.bought(m)));
        // (What could leave is in the way of nothing.)
        let hardware = self.hardware().filter(|&h| present[h]);
        let idle = hardware.filter(|&h| judge.status(self, backend, h, present) == Status::Pass);
        let idle: Vec<usize> = idle.collect();
        let mut limit = self.limit(backend, parts, present);
        while let Some((m, work)) = limit.next() {
            let own = self.unfasten(m, present, &mut |x, state| {
                judge.status(self, backend, x, state)
            });
            if own.status != Status::Pass {
                continue;
            }
            let mut there = own.left;
            idle.iter().for_each(|&h| there[h] = false);
            let began = std::time::Instant::now();
            let ways = self.ways_aside(backend, solved, (m, &there), (1, &work));
            let spent = limit.settle(m, &work);
            self.poses.note(m, ways.is_empty() && work.empty());
            let found = !ways.is_empty();
            let what = format!("  structure: #{m} may turn aside: {found} ({spent} units of work)");
            crate::ride_assembly::note(&what, began);
            let new = |way: &Candidate| !self.cands[m].contains(way);
            let ways: Vec<Candidate> = ways.into_iter().filter(new).collect();
            if ways.is_empty() {
                continue;
            }
            self.cands[m].extend(ways);
            judge.grow(self);
            if judge.leave(self, backend, m, present).status == Status::Pass {
                return true;
            }
            let in_the_way = judge.in_the_way(self, backend, present);
            if in_the_way.is_some_and(|h| judge.first_clear(self, backend, h, present).is_some()) {
                return true;
            }
        }
        false
    }
}

impl<'a> SpringSearch<'a> {
    /// Give what gets out of the machine `whole` in no order ([`super::stuck`]) ways that turn aside where
    /// they are free, past what is left there with it, and again for as long as that opens the way of
    /// something else. Whether more gets out with those.
    pub(super) fn turn_aside(
        &mut self,
        backend: &mut impl GeometryBackend,
        solved: &SolveResult,
        whole: &[bool],
    ) -> bool {
        let mut more = false;
        let mut left = self.what_stays(backend, whole);
        // (Each time at least one more part has a way.)
        for _ in 1..self.geom.graph.parts.len() {
            let geom = self.geom.clone();
            let mut added: BTreeMap<usize, Vec<Candidate>> = BTreeMap::new();
            let asked = (1..geom.graph.parts.len()).filter(|&m| {
                let stays = self.fixed[m] || self.scene.is_spring_seat(m);
                left[m] && !stays && self.may_leave_alone(m, &left)
            });
            let mut limit = geom.limit(backend, asked.collect(), &left);
            while let Some((m, work)) = limit.next() {
                let began = std::time::Instant::now();
                let ways = geom.ways_aside(backend, solved, (m, &left), (MOST_WAYS, &work));
                let spent = limit.settle(m, &work);
                geom.poses.note(m, ways.is_empty() && work.empty());
                let found = ways.len();
                let what = format!(
                    "  mounting search: {found} ways of #{m} turn aside ({spent} units of work)"
                );
                crate::ride_assembly::note(&what, began);
                let new = |way: &Candidate| !geom.cands[m].contains(way);
                let ways: Vec<Candidate> = ways.into_iter().filter(new).collect();
                if !ways.is_empty() {
                    added.insert(m, ways);
                }
            }
            if added.is_empty() {
                break;
            }
            let mut wider = LocatedGeom::clone(&geom);
            for (m, ways) in added {
                wider.cands[m].extend(ways);
            }
            self.geom = Table::Wider(std::rc::Rc::new(wider));
            let slots = self.geom.cands.iter().map(Vec::len).max().unwrap_or(0);
            while self.rigid_pairs.len() < slots {
                self.rigid_pairs.push(PairMemo::new(whole.len()));
            }
            if let Some(judge) = &mut self.judge {
                judge.grow(&self.geom);
            }
            self.stuck = Default::default();
            let now = self.what_stays(backend, whole);
            if now == left {
                break;
            }
            more = true;
            left = now;
        }
        more
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    // Value: protects=the search for the place where something is met ends also where two numbers that are
    // next to each other are farther apart than it wants to know it (562949953421312 and 0.125 more);
    // fails_when=it halves a gap that cannot be halved, for ever; why_new=#501; seam=none.
    #[test]
    fn halving_ends_where_the_numbers_are_coarse() {
        let far = 2f64.powi(49);
        let next = far + 0.125;
        assert_eq!(next - far, 0.125);
        assert_eq!(nearest([far, next], |x| x <= far), [far, next]);
        assert_eq!(nearest([next, far], |x| x > far), [next, far]);
    }

    /// Which of `parts`, asked in that order, come to their end under one limit, and what all of them spend:
    /// a part is the steps its search takes, one after the other. Nobody has taken a step twice.
    fn asked(parts: &[Vec<usize>], order: &[usize], sweep: usize) -> (Vec<bool>, usize) {
        let mut limit = Limit::of(order.to_vec(), parts.len() + 1, sweep);
        let mut done = vec![0; parts.len()];
        let mut spent = 0;
        while let Some((m, purse)) = limit.next() {
            while done[m] < parts[m].len() && !purse.empty() {
                purse.pay(parts[m][done[m]]);
                done[m] += 1;
            }
            spent += limit.settle(m, &purse);
        }
        let ends = done.iter().zip(parts).map(|(&d, p)| d == p.len());
        (ends.collect(), spent)
    }

    // Value: protects=the parts of one state that are asked where they can turn share one limit of work: many
    // that need as much as it come to spend that much together and one step each at most; what cheap ones leave
    // goes to a dear one; a part whose one step costs more than its share takes it all the same, and what a
    // sweep takes in a heavy machine each part may spend; and nothing of that hangs on their order;
    // fails_when=a step that the share is too small for loses the share (18 cubes in channels: NO-ORDER), or
    // each part has a limit of its own, or the first ones use up what the last one needs; why_new=#572;
    // seam=none.
    #[test]
    fn the_parts_of_a_state_share_one_limit_of_work() {
        let endless = vec![100; 100_000];
        let cube = [vec![3_000; 10], vec![27_000; 2]].concat();
        let heavy = [vec![1_000; 60], vec![90_000]].concat();
        for (parts, sweep, ends) in [
            (vec![endless.clone(); 10], 500, 0),
            (vec![cube.clone(); 10], 27_000, 10),
            (
                [vec![vec![10; 5]; 9], vec![vec![100; 6_090]]].concat(),
                500,
                10,
            ),
            ([vec![endless; 3], vec![cube; 4]].concat(), 27_000, 4),
            (vec![heavy; 15], 90_000, 15),
        ] {
            let step = parts.iter().flatten().max().unwrap();
            let forth: Vec<usize> = (0..parts.len()).collect();
            let back: Vec<usize> = forth.iter().rev().copied().collect();
            let (which, spent) = asked(&parts, &forth, sweep);
            assert_eq!(which.iter().filter(|&&d| d).count(), ends, "{which:?}");
            let all = (510_000 + 10_000 * parts.len()).max(sweep * parts.len());
            assert!(spent <= all + step * parts.len(), "{spent}");
            assert_eq!(asked(&parts, &back, sweep), (which, spent));
        }
    }
}
