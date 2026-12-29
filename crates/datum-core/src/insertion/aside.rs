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
use super::rigid_path::{Budget, KERNEL_WORK, SLIDE_WORK};
use super::{
    advanced, box_union, retraction_along, shifted_box, sweep_window, Candidate, GeometryBackend,
    Judge, LocatedGeom, Mover, OrderSearch, PairMemo, SpringSearch, SweepFrom, SweepSpec, Table,
    DIAGONALS, MESH_DISTANCE_CAP_MM, MOTION_CLEARANCE_ALLOWANCE, WORLD,
};
use crate::assembly::{SolveResult, Transform};
use crate::assembly_collision::box_separation;
use crate::collide::{judge_quick, MeshInstance, Quick, Verdict, CONTACT_TOLERANCE_MM};
use crate::discharge::Status;
use crate::geom::{BBox, Handle};
use std::collections::BTreeMap;
use std::sync::{Arc, Mutex};

/// How exactly (mm) it is measured where a part may turn; a way of no more is only play.
const NEAR_MM: f64 = 0.05;

/// The ways that go at least this far (mm) straight on are asked before the shorter ones.
const LONG_MM: f64 = 1.0;

/// How much farther (mm) than it has to a part goes before it turns, where there is room for that and as
/// much again.
const PAST_MM: f64 = 2.0;

/// How far apart (mm) the poses of a body that slides along another one are looked at.
const STEP_MM: f64 = 1.0;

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

/// The two legs of a way round a corner.
#[derive(Clone, Copy, PartialEq)]
enum Leg {
    First,
    Second,
}

/// A part that is asked where it can turn aside.
struct Asked<'a> {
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
    /// What may still be spent on it. (What is not looked at any more counts as in the way.)
    work: &'a Budget,
}

impl<'a> Asked<'a> {
    /// The part `m` in the state `present`.
    fn new(
        geom: &LocatedGeom<'a>,
        backend: &mut impl GeometryBackend,
        (m, present): (usize, &[bool]),
        (poses, work): (&'a Poses, &'a Budget),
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
                return (!self.proven(backend, &sweep)).then_some((at, None));
            };
            let [_, out] = pair.first_hit(&sweep, sweep.travel)?;
            Some((at, Some((pair, out))))
        })?;
        self.pairs[..=at].rotate_right(1);
        Some(hit)
    }

    /// Whether that way is free: judged as the searches do.
    fn free(&mut self, backend: &mut impl GeometryBackend, way: Candidate) -> bool {
        self.geom.cands[self.m] = vec![way];
        self.pairs.iter().all(|&pair| {
            let legs = [Leg::First, Leg::Second].into_iter();
            let mut sweeps = legs.flat_map(|leg| self.sweeps(pair, leg));
            sweeps.all(|s| self.proven(backend, &s))
        })
    }

    /// Whether that sweep is clear, as the searches judge it.
    fn proven(&self, backend: &mut impl GeometryBackend, sweep: &SweepSpec) -> bool {
        if apart_all_the_way(sweep) {
            return true;
        }
        if let Some(known) = self.geom.sweeps.get(&sweep.key()) {
            return known == Status::Pass;
        }
        let (SweepFrom::Seat(body) | SweepFrom::Corner(body, ..)) = sweep.from;
        let bodies = [body, sweep.stat].map(|h| backend.collision_mesh(h));
        let triangles = bodies.iter().flatten().map(|b| b.mesh.triangle_count());
        if !self.work.judge(SLIDE_WORK, triangles.sum()) {
            return false;
        }
        let mark = backend.arena_mark();
        let clear = self.geom.swept(backend, sweep) == Status::Pass;
        backend.arena_truncate(mark).is_ok() && clear
    }

    /// The sweep of the pair `(i, o)` on a first leg.
    fn straight(&mut self, pair: (usize, usize), first: ([f64; 3], f64)) -> Option<SweepSpec> {
        self.geom.cands[self.m] = vec![self.way(first, first.0)];
        self.sweeps(pair, Leg::First).next()
    }

    /// How far (mm) it goes straight on along `axis` past everything. `None`: no way worth the name.
    fn room(&mut self, backend: &mut impl GeometryBackend, axis: [f64; 3]) -> Option<f64> {
        let mut far = retraction_along(&self.geom.boxes, &self.reach, axis);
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
                        sweep.is_none_or(|s| self.proven(backend, &s))
                    };
                    match clear(far) {
                        true => far,
                        false => nearest([0.0, far], clear)[0],
                    }
                }
            };
            if far <= NEAR_MM {
                self.pairs[..=at].rotate_right(1);
                return None;
            }
        }
        Some(far)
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
            if found.len() == most || self.work.spent() {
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
    work: &'w Budget,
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
pub(super) struct Poses(Arc<Mutex<BTreeMap<Pose, Known>>>);

impl Poses {
    fn at(to: [f64; 3]) -> [u64; 3] {
        // (0 and -0 are one place.)
        to.map(|x| (x + 0.0).to_bits())
    }

    fn get(&self, bodies: (Handle, Handle), to: [f64; 3]) -> Option<Known> {
        let known = self.0.lock().ok()?;
        known.get(&(bodies, Self::at(to))).copied()
    }

    fn set(&self, bodies: (Handle, Handle), to: [f64; 3], known: Known) {
        if let Ok(mut all) = self.0.lock() {
            all.insert((bodies, Self::at(to)), known);
        }
    }
}

impl<'w> Pair<'w> {
    /// `None`: one of them has no mesh.
    fn of(
        backend: &mut impl GeometryBackend,
        sweep: &SweepSpec,
        (poses, work): (&'w Poses, &'w Budget),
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
        if self.work.spent() {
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
        self.work.judge(work, self.triangles());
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
                if !self.work.judge(KERNEL_WORK, self.triangles()) {
                    return false;
                }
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
fn nearest([mut yes, mut no]: [f64; 2], mut holds: impl FnMut(f64) -> bool) -> [f64; 2] {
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

/// What the parts of one state may spend together, in work limits of one search for a path with turns: as
/// many as that search has for all its groups, and one more for every so many parts of the machine. (The rest
/// of the search grows with those, too.)
const LIMITS: usize = 2;
const PARTS_A_LIMIT: usize = 20;

/// The limit of work of the parts that are asked in one state. Each may spend the same small share, then
/// those that came to its end the same larger one: so the order of the parts does not decide which of them
/// finds its way, and many stuck parts take no longer than a few. (What was judged is known the second
/// time: [`Poses`].)
struct Limit {
    left: Budget,
    /// The parts still to ask, the next one last, and what each may spend.
    round: (Vec<usize>, usize),
    /// Those that came to the end of their share.
    open: Vec<usize>,
    again: bool,
}

impl Limit {
    /// `parts` of a machine of so many `members`.
    fn of(parts: Vec<usize>, members: usize) -> Limit {
        let left = Budget::full_ones(LIMITS + members / PARTS_A_LIMIT);
        let share = left.left() / (2 * parts.len().max(1));
        Limit {
            left,
            round: (parts.into_iter().rev().collect(), share),
            open: Vec::new(),
            again: true,
        }
    }

    /// The next part to ask, and what it may spend.
    fn next(&mut self) -> Option<(usize, Budget)> {
        if self.round.0.is_empty() && std::mem::take(&mut self.again) {
            let mut open = std::mem::take(&mut self.open);
            open.reverse();
            let share = self.left.left() / open.len().max(1);
            self.round = (open, share);
        }
        let (parts, share) = &mut self.round;
        parts.pop().map(|m| (m, Budget::of(*share)))
    }

    /// Take off what `m` has spent of its `share`: how much that is.
    fn settle(&mut self, m: usize, share: &Budget) -> usize {
        if share.spent() {
            self.open.push(m);
        }
        let spent = self.round.1 - share.left();
        self.left.spend(spent);
        spent
    }
}

impl<'a> LocatedGeom<'a> {
    /// The directions `m` may turn aside to: along the world, along the frames of what joins it to
    /// others, and along the diagonals.
    fn asides(&self, solved: &SolveResult, m: usize) -> Vec<[f64; 3]> {
        let edges = self.graph.edges.iter();
        let of_mates = edges.filter(|e| e.a == m || e.b == m).filter_map(|e| {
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
    pub(super) fn ways_aside(
        &self,
        backend: &mut impl GeometryBackend,
        solved: &SolveResult,
        (m, present): (usize, &[bool]),
        (most, work): (usize, &Budget),
    ) -> Vec<Candidate> {
        let asks = self.both_ways[m] && !self.slid[m] && advanced::plain(self, m);
        let mut found = Vec::new();
        if !asks || self.aboard.turns(m, present) {
            return found;
        }
        let collide = self.colliding(backend, present);
        if self.ends_in_another(&collide, &[m]) {
            return found;
        }
        let minor = &self.minor[m];
        let straight = self.cands[m].iter().enumerate();
        let straight = straight.filter(|(k, c)| c.pre.is_none() && !minor.contains(k));
        // (And the world and the diagonals: the table may have no way along them yet.)
        let straight = straight.map(|(_, c)| c.axis);
        let straight = each_once(straight.chain(WORLD).chain(DIAGONALS));
        let asides = self.asides(solved, m);
        let mut asked = Asked::new(self, backend, (m, present), (&self.poses, work));
        // Every straight leg that leads somewhere: the long ones first.
        let mut short = Vec::new();
        for axis in straight {
            let Some(room) = asked.room(backend, axis) else {
                continue;
            };
            if room < LONG_MM {
                short.push((axis, room));
            } else if asked.turns(backend, (axis, room), &asides, (&mut found, most)) {
                return found;
            }
        }
        for leg in short {
            if asked.turns(backend, leg, &asides, (&mut found, most)) {
                break;
            }
        }
        found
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
            machine.turn_aside(solved, &mut judge, backend, present)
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

    /// Nothing leaves the state `present`: give the parts there a way that turns aside where it is free,
    /// one after the other, until something leaves. Whether something does.
    pub(super) fn turn_aside(
        &mut self,
        solved: &SolveResult,
        judge: &mut Judge,
        backend: &mut impl GeometryBackend,
        present: &[bool],
    ) -> bool {
        // (The exhaustive reference goes round no corner.)
        if judge.pruned.is_none() {
            return false;
        }
        let parents = crate::assembly::parent_edges(self.graph);
        let mut parts = self.steps(present);
        let all = parts.clone();
        parts.sort_by_key(|&m| (self.has_dependents(&parents, &all, m), !self.bought(m)));
        // (What could leave is in the way of nothing.)
        let hardware = self.hardware().filter(|&h| present[h]);
        let idle = hardware.filter(|&h| judge.status(self, backend, h, present) == Status::Pass);
        let idle: Vec<usize> = idle.collect();
        let mut limit = Limit::of(parts, self.graph.parts.len());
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
            let mut limit = Limit::of(asked.collect(), geom.graph.parts.len());
            while let Some((m, work)) = limit.next() {
                let began = std::time::Instant::now();
                let ways = geom.ways_aside(backend, solved, (m, &left), (MOST_WAYS, &work));
                let spent = limit.settle(m, &work);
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

    // Value: protects=the parts of one state that are asked where they can turn share one limit: each gets the
    // same in the first round, only those that needed more are asked again, each with the same again, and in
    // a machine of 19 parts all together never spend more than two searches for a path; fails_when=each part
    // has a limit of its own, or the first one uses up what the last one needs; why_new=#572; seam=none.
    #[test]
    fn the_parts_of_a_state_share_one_limit_of_work() {
        for needs in [
            vec![usize::MAX; 10],
            vec![10, usize::MAX, 10, 700_000],
            vec![1],
        ] {
            let mut limit = Limit::of((0..needs.len()).collect(), 19);
            let mut given: Vec<Vec<usize>> = vec![Vec::new(); needs.len()];
            let (mut order, mut spent) = (Vec::new(), 0);
            while let Some((m, work)) = limit.next() {
                order.push(m);
                given[m].push(work.left());
                work.spend(needs[m]);
                spent += limit.settle(m, &work);
            }
            assert!(spent <= 800_000, "{needs:?}: {spent}");
            let more: Vec<usize> = (0..needs.len()).filter(|&m| needs[m] > 200_000).collect();
            let expected: Vec<usize> = (0..needs.len()).chain(more).collect();
            assert_eq!(order, expected, "{needs:?}");
            for round in 0..2 {
                let shares: Vec<usize> =
                    given.iter().filter_map(|g| g.get(round).copied()).collect();
                assert!(
                    shares.windows(2).all(|s| s[0] == s[1]),
                    "{needs:?}: {shares:?}"
                );
            }
        }
    }
}
