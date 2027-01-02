//! Bounded search over rigid poses, optionally with independently moving joints.

use super::between::Straight;
use super::thread::{self, Thread};
use super::{
    cut_apart, retraction_along, sample_count, slide_out_of_the_place, slide_status, Shares,
    MOTION_CLEARANCE_ALLOWANCE, SLIDE_SLABS_MM3, SLIDE_SPLIT_DEPTH,
};
use crate::assembly::Transform;
use crate::assembly_collision::PRESS_FIT_ALLOWANCE;
use crate::collide::MeshInstance;
use crate::discharge::Status;
use crate::geom::{BBox, GeometryBackend, Handle};
use std::cmp::Reverse;
use std::collections::{BTreeMap, BinaryHeap};

pub(super) const MARGIN: f64 = 2e-6;
/// How often an interval of a path is halved before it stays unproven.
const MAX_SPLITS: u32 = 11;
/// The same for an interval only the kernel can tell from contact.
const MAX_KERNEL_SPLITS: u32 = 8;
/// The most intervals one pair of bodies may take on one leg.
const MAX_INTERVALS: usize = 4096;
const AXES: [[f64; 3]; 6] = [
    [1.0, 0.0, 0.0],
    [-1.0, 0.0, 0.0],
    [0.0, 1.0, 0.0],
    [0.0, -1.0, 0.0],
    [0.0, 0.0, 1.0],
    [0.0, 0.0, -1.0],
];

/// The most joints one path moves beside the part itself.
pub const MAX_PATH_JOINTS: usize = 2;

/// The rigid group's pose and the optional blocker's joint displacement. The
/// offset is in world millimetres. The rotation vector's length is radians.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct RigidWaypoint {
    pub offset: [f64; 3],
    pub rotation: [f64; 3],
    pub joints: [f64; MAX_PATH_JOINTS],
}

/// A joint that temporarily moves a group while a part is fitted. The
/// displacements are relative to the solved pose, in radians or millimetres.
#[derive(Clone, Debug, PartialEq)]
pub struct PathJoint {
    pub members: Vec<usize>,
    pub connector: usize,
    pub angular: bool,
    pub axis: [f64; 3],
    pub origin: [f64; 3],
}

/// A rigid path, in withdrawal order, certified across each interval. The
/// primary body rotates around `pivot` and then translates. Interpolate the
/// offset and joint coordinate linearly and use the shortest orientation arc.
#[derive(Clone, Debug, PartialEq)]
pub struct RigidPath {
    pub pivot: [f64; 3],
    /// The seated pose is reached from the last one by turning it into a thread.
    pub threaded_lead: bool,
    /// So many of the first legs (from the seat) turn as the teeth of a helical gear lead: evenly, about the line
    /// through the pivot that they go along.
    pub along_teeth: usize,
    /// When the authored approach turns about a different point, the tooth
    /// poses through `along_teeth` are followed by the same pose about `pivot`.
    pub tooth_pivot: Option<[f64; 3]>,
    pub joints: Vec<PathJoint>,
    pub poses: Vec<RigidWaypoint>,
}

impl RigidPath {
    pub(crate) fn transforms(&self) -> Vec<Transform> {
        self.poses
            .iter()
            .enumerate()
            .map(|(i, p)| {
                let pivot = self
                    .tooth_pivot
                    .filter(|_| i <= self.along_teeth)
                    .unwrap_or(self.pivot);
                p.transform(pivot)
            })
            .collect()
    }
}

impl RigidWaypoint {
    fn transform(&self, pivot: [f64; 3]) -> Transform {
        crate::mounting::moves::turned(pivot, self.rotation, norm(self.rotation), self.offset)
    }
    pub(super) fn about(self, old: [f64; 3], new: [f64; 3]) -> Self {
        Self {
            offset: sub(self.transform(old).apply(new), new),
            ..self
        }
    }

    pub(super) fn at(pose: Transform, pivot: [f64; 3]) -> Option<Self> {
        let (axis, r) = pose.axis_angle()?;
        Some(Self {
            offset: sub(pose.apply(pivot), pivot),
            rotation: scale(axis, r),
            ..Self::default()
        })
    }
}

pub(super) type Solid = (Handle, BBox);
type Meshes = BTreeMap<Handle, MeshInstance>;

/// Work of one exact kernel distance or volume, in judgements of the same two bodies' meshes.
pub(super) const KERNEL_WORK: usize = 30;
/// Work of one continuous sweep along a contact: its kernel distances and cuts.
pub(super) const SLIDE_WORK: usize = 500;

/// The work limit of one search, counted in mesh judgements weighted by the bodies' size
/// (never in time: the same design always gets the same answer).
#[derive(Clone)]
pub(super) struct Budget {
    left: std::cell::Cell<usize>,
    /// The pairs of bodies whose distance takes the kernel seconds: a worm and its wheel.
    slow: Vec<[Handle; 2]>,
}

/// Work of one kernel distance of such a pair, in those of others.
const SLOW: usize = 20;

/// The first two bodies whose distance could not be measured where nothing else was in the way: a path
/// may lead past them, so finding none says nothing.
pub(super) type Unmeasured = std::cell::Cell<Option<(Handle, Handle)>>;

impl Budget {
    /// The two-bend shaft of `cli_rigid_paths` takes about two thirds of it.
    const FULL: usize = 400_000;

    fn of(work: usize) -> Self {
        Self {
            left: std::cell::Cell::new(work),
            slow: Vec::new(),
        }
    }

    pub(super) fn full() -> Self {
        Self::of(Self::FULL)
    }

    pub(super) fn with_slow(self, slow: Vec<[Handle; 2]>) -> Self {
        Self { slow, ..self }
    }

    /// `n` full ones.
    pub(super) fn full_ones(n: usize) -> Self {
        Self::of(Self::FULL * n)
    }

    /// The limit of one of `n` searches: a full one each for two, the same together for more.
    pub(super) fn one_of(n: usize) -> Self {
        Self::of(Self::FULL * 2 / n.max(2))
    }

    /// Another one, with as much left as this has.
    pub(super) fn same(&self) -> Self {
        self.clone()
    }

    pub(super) fn spent(&self) -> bool {
        self.left.get() == 0
    }

    /// What one of the searches that share this may spend, `n` full ones at most. ([`Self::settle`]
    /// takes it off.)
    pub(super) fn share(&self, n: usize) -> Self {
        Self::of(self.left.get().min(Self::FULL * n)).with_slow(self.slow.clone())
    }

    /// Take off what one search spent of its `share` of `n` full ones.
    pub(super) fn settle(&self, n: usize, share: &Self) {
        let spent = self.left.get().min(Self::FULL * n) - share.left.get();
        self.left.set(self.left.get() - spent);
    }

    /// Take `work` done on bodies `a` and `b`. `false` when that much is not left, and then
    /// nothing is.
    fn take(&self, work: usize, (a, b): (Handle, Handle), meshes: &Meshes) -> bool {
        let triangles: usize = [a, b]
            .iter()
            .filter_map(|h| meshes.get(h))
            .map(|m| m.mesh.triangle_count())
            .sum();
        let slow = work >= KERNEL_WORK && self.slow.iter().any(|p| *p == [a, b] || *p == [b, a]);
        self.spend(price(work, triangles) * if slow { SLOW } else { 1 })
    }

    pub(super) fn spend(&self, work: usize) -> bool {
        let left = self.left.get().checked_sub(work);
        self.left.set(left.unwrap_or(0));
        left.is_some()
    }
}

/// What `work` costs on two bodies with so many `triangles` together.
pub(super) fn price(work: usize, triangles: usize) -> usize {
    // Measured: the time of a judgement grows with about the root of the triangles.
    work * (1 + triangles.isqrt() / 3)
}

pub(super) struct JointTrial<'a> {
    pub motion: &'a PathJoint,
    pub limits: (f64, f64),
    pub bodies: &'a [Solid],
}

pub(super) struct Search<'a> {
    pub moving: &'a [Solid],
    pub fixed: &'a [Solid],
    /// What one of `moving` may share with one of `fixed` on its way out of its place.
    pub shares: &'a dyn Fn(Handle, Handle) -> Shares,
    /// Spring envelopes whose box itself is treated as an obstacle.
    pub envelopes: &'a [BBox],
    pub joints: &'a [JointTrial<'a>],
    pub pivot: [f64; 3],
    pub preferred: &'a [[f64; 3]],
    pub budget: &'a Budget,
    /// The limit of the same search along the parts' own faces, where they stand askew.
    pub turned: Option<&'a Budget>,
    pub unmeasured: &'a Unmeasured,
}

/// The stretches that lead along `path` from the place of the parts to its last pose. `None` when it does
/// not start there, or when it turns: a turn is only certified for bodies that are apart.
fn straight_on(path: &[RigidWaypoint]) -> Option<Vec<Straight>> {
    if path.first() != Some(&RigidWaypoint::default()) {
        return None;
    }
    let mut came = Vec::new();
    for ends in path.windows(2) {
        if ends[0].rotation != ends[1].rotation {
            return None;
        }
        let on = sub(ends[1].offset, ends[0].offset);
        let length = norm(on);
        if length > 0.0 {
            came.push((scale(on, 1.0 / length), length));
        }
    }
    Some(came)
}

/// What is known of two bodies on one leg.
#[derive(Clone, Copy, PartialEq)]
enum Past {
    Clear,
    Blocked,
    /// A measurement failed.
    Unknown,
}

fn scale(a: [f64; 3], s: f64) -> [f64; 3] {
    a.map(|x| x * s)
}
fn add(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    std::array::from_fn(|i| a[i] + b[i])
}
fn sub(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    add(a, scale(b, -1.0))
}
fn norm(a: [f64; 3]) -> f64 {
    a[0].hypot(a[1]).hypot(a[2])
}
fn dot(a: [f64; 3], b: [f64; 3]) -> f64 {
    (0..3).map(|i| a[i] * b[i]).sum()
}

fn corners(b: BBox) -> impl Iterator<Item = [f64; 3]> {
    (0..8).map(move |c| {
        std::array::from_fn(|i| {
            if c & (1 << i) == 0 {
                b.min[i]
            } else {
                b.max[i]
            }
        })
    })
}

fn union(boxes: impl IntoIterator<Item = BBox>) -> Option<BBox> {
    boxes.into_iter().reduce(|a, b| BBox {
        min: std::array::from_fn(|i| a.min[i].min(b.min[i])),
        max: std::array::from_fn(|i| a.max[i].max(b.max[i])),
    })
}

pub(super) fn center(moving: &[Solid]) -> Option<[f64; 3]> {
    let b = union(moving.iter().map(|&(_, b)| b))?;
    Some(scale(add(b.min, b.max), 0.5))
}

fn transformed(bounds: BBox, pose: Transform) -> BBox {
    let mut min = [f64::INFINITY; 3];
    let mut max = [f64::NEG_INFINITY; 3];
    for p in corners(bounds).map(|p| pose.apply(p)) {
        for i in 0..3 {
            min[i] = min[i].min(p[i]);
            max[i] = max[i].max(p[i]);
        }
    }
    BBox { min, max }
}

fn gap(a: BBox, b: BBox) -> f64 {
    (0..3)
        .map(|i| (a.min[i] - b.max[i]).max(b.min[i] - a.max[i]))
        .fold(f64::NEG_INFINITY, f64::max)
}

fn rotation(v: [f64; 3]) -> Option<Transform> {
    let angle = norm(v);
    if angle == 0.0 {
        return Some(Transform::IDENTITY);
    }
    Transform::rotation(v[0], v[1], v[2], angle)
}

fn around(mut rot: Transform, pivot: [f64; 3], offset: [f64; 3]) -> Transform {
    rot.trans = add(offset, sub(pivot, rot.apply_dir(pivot)));
    rot
}

#[derive(Clone, Copy)]
struct Leg {
    pivot: [f64; 3],
    offset: [f64; 3],
    travel: [f64; 3],
    start: Transform,
    axis: [f64; 3],
    sweep: f64,
    /// Whether it goes along the axis that it turns about, all the way.
    screw: bool,
}

impl Leg {
    const STILL: Self = Self {
        pivot: [0.0; 3],
        offset: [0.0; 3],
        travel: [0.0; 3],
        start: Transform::IDENTITY,
        axis: [0.0, 0.0, 1.0],
        sweep: 0.0,
        screw: false,
    };

    fn rigid(pivot: [f64; 3], a: RigidWaypoint, b: RigidWaypoint) -> Option<Self> {
        let start = rotation(a.rotation)?;
        let delta = rotation(b.rotation)?.compose(&start.inverse());
        let (axis, sweep) = if a.rotation == b.rotation {
            ([0.0, 0.0, 1.0], 0.0)
        } else {
            delta.axis_angle()?
        };
        Some(Self {
            pivot,
            offset: a.offset,
            travel: sub(b.offset, a.offset),
            start,
            axis,
            sweep,
            screw: false,
        })
    }

    fn joint(j: &PathJoint, a: f64, b: f64) -> Option<Self> {
        let mut leg = Self::STILL;
        if j.angular {
            leg.pivot = j.origin;
            leg.axis = j.axis;
            leg.start = Transform::rotation(j.axis[0], j.axis[1], j.axis[2], a)?;
            leg.sweep = b - a;
        } else {
            leg.offset = scale(j.axis, a);
            leg.travel = scale(j.axis, b - a);
        }
        Some(leg)
    }

    fn sample(self, t: f64) -> Option<Transform> {
        let turn = if self.sweep == 0.0 {
            self.start
        } else {
            Transform::rotation(self.axis[0], self.axis[1], self.axis[2], self.sweep * t)?
                .compose(&self.start)
        };
        Some(around(
            turn,
            self.pivot,
            add(self.offset, scale(self.travel, t)),
        ))
    }

    fn speed(self, bounds: BBox) -> f64 {
        if self.screw {
            // (What goes round and what goes along are square to each other, and every point keeps its radius.)
            let radius = |p| {
                let from = sub(p, self.pivot);
                norm(sub(from, scale(self.axis, dot(from, self.axis))))
            };
            let radius = corners(bounds).map(radius).fold(0.0, f64::max);
            return norm(self.travel).hypot(radius * self.sweep);
        }
        norm(self.travel) + self.turn_speed(bounds)
    }

    fn turn_speed(self, bounds: BBox) -> f64 {
        let radius = corners(bounds)
            .map(|p| norm(sub(p, self.pivot)))
            .fold(0.0, f64::max);
        radius * self.sweep.abs()
    }
}

// A pair of independently moving bodies closes its midpoint gap by at most
// the sum of their individual displacement bounds, even if both turn.
fn pair_clear(
    backend: &mut impl GeometryBackend,
    (a, pa): (Solid, Leg),
    (b, pb): (Solid, Leg),
    meshes: &Meshes,
    budget: &Budget,
) -> Past {
    let mut screw_separated = false;
    let speed = pa.speed(a.1) + pb.speed(b.1);
    let mut intervals = vec![(0.0_f64, 1.0_f64, 0)];
    for _ in 0..MAX_INTERVALS {
        let Some((lo, hi, depth)) = intervals.pop() else {
            return Past::Clear;
        };
        let t = (lo + hi) * 0.5;
        let (Some(at), Some(bt)) = (pa.sample(t), pb.sample(t)) else {
            return Past::Blocked;
        };
        let reach = (hi - lo) * 0.5 * speed + MARGIN;
        if gap(transformed(a.1, at), transformed(b.1, bt)) > reach {
            continue;
        }
        if let (Some(am), Some(bm)) = (meshes.get(&a.0), meshes.get(&b.0)) {
            use crate::collide::{judge_quick, Quick, Verdict};
            let (am, bm) = (am.moved(&at), bm.moved(&bt));
            if !budget.take(1, (a.0, b.0), meshes) {
                return Past::Blocked;
            }
            if pa.screw && pb.speed(b.1) == 0.0 && depth <= 6 {
                use crate::collide::turning::{advancing_gap, Turning};
                let moving = Turning {
                    at: add(pa.pivot, add(pa.offset, scale(pa.travel, t))),
                    by: scale(pa.axis, pa.sweep),
                };
                let fixed = Turning {
                    at: [0.0; 3],
                    by: [0.0; 3],
                };
                let half = (hi - lo) * 0.5;
                if advancing_gap(
                    (&am, &bm),
                    [moving, fixed],
                    pa.travel,
                    half,
                    (MARGIN, 2.0 * MARGIN),
                )
                .is_some()
                {
                    // A bound on the surfaces needs one disjoint pose
                    // as well, to exclude containment along the leg.
                    if !screw_separated {
                        if !budget.take(KERNEL_WORK, (a.0, b.0), meshes) {
                            return Past::Blocked;
                        }
                        let mark = backend.arena_mark();
                        let apart = crate::mechanism::place(backend, a.0, &at)
                            .and_then(|x| backend.separation_exceeds(x, b.0, MARGIN));
                        if backend.arena_truncate(mark).is_err() {
                            return Past::Unknown;
                        }
                        match apart {
                            Ok(true) => screw_separated = true,
                            Ok(false) => return Past::Blocked,
                            Err(_) => return Past::Unknown,
                        }
                    }
                    continue;
                }
                if depth < 6 {
                    intervals.extend([(t, hi, depth + 1), (lo, t, depth + 1)]);
                    continue;
                }
            }
            match judge_quick(&am, &bm, 0.0, reach + 0.1) {
                Quick::Done(Verdict::Apart(gap)) if gap > reach => continue,
                Quick::Done(Verdict::Collide) | Quick::Deep(_) => return Past::Blocked,
                // Proven apart here, but not by enough for the whole interval. The gap clears
                // the poses within `gap / speed` of this one: only what lies beyond them is
                // left. The kernel is asked only within the meshes' own deviations, or when
                // the interval is split as far as it goes.
                Quick::Done(Verdict::Apart(gap)) if gap > MARGIN && depth < MAX_SPLITS => {
                    let cleared = (gap - MARGIN) / speed;
                    intervals.extend([(t + cleared, hi, depth + 1), (lo, t - cleared, depth + 1)]);
                    continue;
                }
                _ => {}
            }
        }
        if !budget.take(KERNEL_WORK, (a.0, b.0), meshes) {
            return Past::Blocked;
        }
        let mark = backend.arena_mark();
        let measured = (|| {
            let x = crate::mechanism::place(backend, a.0, &at).ok()?;
            let y = crate::mechanism::place(backend, b.0, &bt).ok()?;
            if backend.separation_exceeds(x, y, reach).ok()? {
                return Some((true, true));
            }
            Some((false, backend.separation_exceeds(x, y, MARGIN).ok()?))
        })();
        if backend.arena_truncate(mark).is_err() {
            return Past::Unknown;
        }
        let Some((clear, separated)) = measured else {
            return Past::Unknown;
        };
        if clear {
            continue;
        }
        if !separated || depth >= MAX_KERNEL_SPLITS {
            return Past::Blocked;
        }
        intervals.extend([(t, hi, depth + 1), (lo, t, depth + 1)]);
    }
    match intervals.is_empty() {
        true => Past::Clear,
        false => Past::Blocked,
    }
}

fn envelope_clear(bounds: BBox, leg: Leg, obstacle: BBox) -> bool {
    let speed = leg.speed(bounds);
    let mut intervals = vec![(0.0_f64, 1.0_f64, 0)];
    for _ in 0..128 {
        let Some((lo, hi, depth)) = intervals.pop() else {
            return true;
        };
        let t = (lo + hi) * 0.5;
        let Some(at) = leg.sample(t) else {
            return false;
        };
        let d = gap(transformed(bounds, at), obstacle);
        if d > (hi - lo) * 0.5 * speed + MARGIN {
            continue;
        }
        if d <= MARGIN || depth >= 10 {
            return false;
        }
        intervals.extend([(t, hi, depth + 1), (lo, t, depth + 1)]);
    }
    intervals.is_empty()
}

/// A way along a line that turns evenly about it.
#[derive(Clone, Copy, Debug)]
pub(super) struct Screw {
    /// A point of the line, and its direction (of length 1).
    pub point: [f64; 3],
    pub along: [f64; 3],
    /// How far it goes (mm), and how far it turns about `along` meanwhile (rad).
    pub length: f64,
    pub turn: f64,
    /// The worm that is turned out, whose thread leads like this.
    pub thread: Option<Thread>,
}

/// Whether a body goes off the faces that it stands on when it leaves by the screw `leg`: the two are cut at the plane, square to
/// the way, in which they touch (as in [`super::continuous_slide_status`]: turning in that plane goes into nothing), and what
/// is beyond it has to be clear by itself. `planes`: those cut at so far; `slabs`: what is left of [`SLIDE_SLABS_MM3`].
fn off_a_face(
    backend: &mut impl GeometryBackend,
    (body, leg): (Solid, Leg),
    still: Solid,
    budget: &Budget,
    (planes, slabs): (&mut Vec<([f64; 3], f64)>, &mut f64),
) -> Past {
    let length = norm(leg.travel);
    if planes.len() >= SLIDE_SPLIT_DEPTH || length == 0.0 {
        return Past::Blocked;
    }
    let along = scale(leg.travel, 1.0 / length);
    let (Some(own), Some(its)) = (
        backend.collision_mesh(body.0),
        backend.collision_mesh(still.0),
    ) else {
        return Past::Blocked;
    };
    let Some((n, c)) = crate::collide::contact_plane(&own, &its, planes) else {
        return Past::Blocked;
    };
    if dot(n, along) < 1.0 - 1e-12 {
        return Past::Blocked;
    }
    let cut = cut_apart(
        backend,
        body,
        still,
        (n, c, 0.0),
        MOTION_CLEARANCE_ALLOWANCE,
        slabs,
    );
    let [beyond, before] = match cut {
        Ok(Some(parts)) => parts,
        Ok(None) => return Past::Blocked,
        Err(()) => return Past::Unknown,
    };
    planes.push((n, c));
    let pairs = [beyond.map(|b| (body, b)), before.map(|a| (a, still))];
    let mut found = Past::Clear;
    for (a, b) in pairs.into_iter().flatten() {
        let meshes: Meshes = [a.0, b.0]
            .into_iter()
            .filter_map(|h| backend.collision_mesh(h).map(|m| (h, m)))
            .collect();
        found = match pair_clear(backend, (a, leg), (b, Leg::STILL), &meshes, budget) {
            Past::Blocked => off_a_face(backend, (a, leg), b, budget, (&mut *planes, &mut *slabs)),
            known => known,
        };
        if found != Past::Clear {
            break;
        }
    }
    planes.pop();
    found
}

impl Search<'_> {
    /// The poses out along `screw`, each no more than a quarter turn from the one before.
    pub(super) fn along(screw: &Screw) -> Vec<RigidWaypoint> {
        let legs = (screw.turn.abs() / std::f64::consts::FRAC_PI_2)
            .ceil()
            .max(1.0);
        let pose = |i: usize| {
            let part = i as f64 / legs;
            RigidWaypoint {
                offset: scale(screw.along, screw.length * part),
                rotation: scale(screw.along, screw.turn * part),
                joints: [0.0; MAX_PATH_JOINTS],
            }
        };
        (0..=legs as usize).map(pose).collect()
    }

    /// The first of `fixed` that is in the way of the parts on their way along `screw`, whose line goes through the pivot. (What
    /// cannot be measured is in the way.)
    pub(super) fn in_the_way(
        &self,
        backend: &mut impl GeometryBackend,
        screw: &Screw,
    ) -> Option<Handle> {
        let legs = |screw: &Screw| -> Option<Vec<Leg>> {
            (Self::along(screw).windows(2))
                .map(|ends| {
                    let leg = Leg::rigid(self.pivot, ends[0], ends[1])?;
                    Some(Leg { screw: true, ..leg })
                })
                .collect()
        };
        let bodies = self.moving.iter().chain(self.fixed);
        let meshes: Meshes = bodies
            .filter_map(|&(h, _)| backend.collision_mesh(h).map(|m| (h, m)))
            .collect();
        let mut clear = |still: Solid| {
            // What is to be looked at step by step: the whole way of some bodies, the first part of it of others.
            let (mut whole, mut first) = ((*screw, Vec::new()), (*screw, Vec::new()));
            for &body in self.moving {
                let past = (screw.thread.as_ref())
                    .map(|t| t.past(backend, (body, still), screw, self.budget));
                match past {
                    Some(thread::Past::Clear) => {}
                    Some(thread::Past::ClearFrom(far)) => {
                        first.0.length = far.min(screw.length);
                        first.0.turn = screw.turn * first.0.length / screw.length;
                        first.1.push(body);
                    }
                    Some(thread::Past::Blocked) => return None,
                    Some(thread::Past::Unknown) | None => whole.1.push(body),
                }
            }
            for (screw, moving) in [whole, first] {
                self.step_by_step(backend, (&legs(&screw)?, &moving), still, &meshes)?;
            }
            Some(())
        };
        let blocks = |f: &&Solid| clear(**f).is_none();
        self.fixed.iter().find(blocks).map(|f| f.0)
    }

    /// Whether nothing of `still` is in the way of the bodies `moving` on any of the `legs` from their seat (`Some`).
    fn step_by_step(
        &self,
        backend: &mut impl GeometryBackend,
        (legs, moving): (&[Leg], &[Solid]),
        still: Solid,
        meshes: &Meshes,
    ) -> Option<()> {
        for (i, &leg) in legs.iter().enumerate() {
            for &body in moving {
                let there = (still, Leg::STILL);
                let past = match pair_clear(backend, (body, leg), there, meshes, self.budget) {
                    Past::Blocked if i == 0 => {
                        let mut slabs = SLIDE_SLABS_MM3;
                        let cut = (&mut Vec::new(), &mut slabs);
                        off_a_face(backend, (body, leg), still, self.budget, cut)
                    }
                    known => known,
                };
                if past != Past::Clear {
                    return None;
                }
            }
        }
        Some(())
    }

    /// Out along `screw`, which nothing is in the way of ([`Self::in_the_way`]), and on from there without turning as the teeth
    /// do.
    pub(super) fn on_from(
        &self,
        backend: &mut impl GeometryBackend,
        screw: &Screw,
    ) -> Option<RigidPath> {
        let mut poses = Self::along(screw);
        let along_teeth = poses.len() - 1;
        let mut path = self.find(backend, *poses.last()?, false, true)?;
        poses.pop();
        poses.append(&mut path.poses);
        Some(RigidPath {
            along_teeth,
            poses,
            ..path
        })
    }

    pub(super) fn find(
        &self,
        backend: &mut impl GeometryBackend,
        start: RigidWaypoint,
        threaded_lead: bool,
        seed_only: bool,
    ) -> Option<RigidPath> {
        let bounds = union(self.moving.iter().map(|&(_, b)| b))?;
        let size = norm(sub(bounds.max, bounds.min));
        if !size.is_finite() || size == 0.0 {
            return None;
        }
        let scene: Vec<_> = self
            .fixed
            .iter()
            .map(|&(_, b)| b)
            .chain(self.envelopes.iter().copied())
            .chain(
                self.joints
                    .iter()
                    .flat_map(|j| j.bodies.iter().map(|&(_, b)| b)),
            )
            .collect();
        let axes = self
            .preferred
            .iter()
            .copied()
            .chain(AXES)
            .fold(Vec::new(), |mut a, v| {
                if !a.iter().any(|&u| dot(u, v) > 0.99999) {
                    a.push(v);
                }
                a
            });
        // (Also with the mesh collision off: what a judgement costs of the work limit is its mesh, so a run that
        // judged without them would be through where this one is not.)
        let meshes: Meshes = self
            .moving
            .iter()
            .chain(self.fixed)
            .chain(self.joints.iter().flat_map(|j| j.bodies))
            .filter_map(|&(h, _)| backend.collision_mesh(h).map(|m| (h, m)))
            .collect();
        let held = match start == RigidWaypoint::default() {
            true => self.held(&meshes),
            false => Vec::new(),
        };
        let world = [AXES[0], AXES[2], AXES[4]];
        let grid = |search, frame, resolution: f64| Grid {
            search,
            frame,
            meshes: &meshes,
            held: &held,
            bounds,
            scene: &scene,
            axes: &axes,
            start,
            step: (size / 5.0).clamp(0.5, 6.0) * resolution,
            angle: std::f64::consts::FRAC_PI_6 * resolution,
        };
        let certified = |poses| RigidPath {
            pivot: self.pivot,
            threaded_lead,
            tooth_pivot: None,
            along_teeth: 0,
            joints: self.joints.iter().map(|j| j.motion.clone()).collect(),
            poses,
        };
        for resolution in [1.0, 0.5] {
            let grid = grid(self, world, resolution);
            let seed = if resolution == 1.0 {
                grid.seed(backend)
            } else {
                None
            };
            if let Some(poses) = seed.or_else(|| (!seed_only).then(|| grid.find(backend)).flatten())
            {
                return Some(certified(poses));
            }
            if seed_only {
                return None;
            }
        }
        // The steps of that went along the axes of the world. The same along the parts' own faces.
        let (budget, frame) = self.turned.zip(own_frame(&axes))?;
        let search = Search { budget, ..*self };
        [1.0, 0.5]
            .into_iter()
            .find_map(|resolution| grid(&search, frame, resolution).find(backend))
            .map(certified)
    }

    /// The pairs that share something at their place, on their meshes, and may do so on the way from there.
    fn held(&self, meshes: &Meshes) -> Vec<(Handle, Handle)> {
        let pairs = (self.moving.iter()).flat_map(|m| self.fixed.iter().map(move |f| (m, f)));
        let held = pairs.filter(|((m, a), (f, b))| {
            gap(*a, *b) < 0.0
                && (self.shares)(*m, *f).excuses()
                && (meshes.get(m).zip(meshes.get(f))).is_some_and(|(m, f)| overlap(m, f))
        });
        held.map(|(m, f)| (m.0, f.0)).collect()
    }

    /// Whether the meshes show a pose reaching deeper into another body than a contact. Legs to it are not
    /// tried. `false` proves nothing. (With one that `held` it at its place it may share as much as two parts
    /// ever may: the rest the way there tells.)
    fn overlaps(&self, pose: RigidWaypoint, meshes: &Meshes, held: &[(Handle, Handle)]) -> bool {
        use crate::collide::{judge, Verdict::Collide};
        let Some(at) = rotation(pose.rotation).map(|r| around(r, self.pivot, pose.offset)) else {
            return false;
        };
        let joints = self.joints.iter().enumerate().filter_map(|(i, j)| {
            let leg = Leg::joint(j.motion, pose.joints[i], pose.joints[i])?;
            Some((j.bodies, leg.sample(0.0)?))
        });
        let others: Vec<_> = std::iter::once((self.fixed, Transform::IDENTITY))
            .chain(joints)
            .collect();
        self.moving.iter().any(|&(h, bounds)| {
            let Some(mesh) = meshes.get(&h).map(|m| m.moved(&at)) else {
                return false;
            };
            let bounds = transformed(bounds, at);
            others.iter().any(|&(bodies, to)| {
                bodies.iter().any(|&(o, b)| {
                    gap(bounds, transformed(b, to)) < 0.0
                        && meshes.get(&o).is_some_and(|m| {
                            let m = m.moved(&to);
                            self.budget.take(1, (h, o), meshes)
                                && match held.contains(&(h, o)) {
                                    true => judge(&mesh, &m, PRESS_FIT_ALLOWANCE, 0.0) == Collide,
                                    false => overlap(&mesh, &m),
                                }
                        })
                })
            })
        })
    }

    /// Whether the leg from the last pose of the certified `path` to `b` is clear.
    fn certify(
        &self,
        backend: &mut impl GeometryBackend,
        path: &[RigidWaypoint],
        b: RigidWaypoint,
        meshes: &Meshes,
    ) -> bool {
        let Some(&a) = path.last().filter(|_| self.budget.spend(1)) else {
            return false;
        };
        let Some(leg) = Leg::rigid(self.pivot, a, b) else {
            return false;
        };
        // (Told only of a leg nothing else is in the way of.)
        let mut unknown = None;
        for &body in self.moving {
            if !self
                .envelopes
                .iter()
                .all(|&e| envelope_clear(body.1, leg, e))
            {
                return false;
            }
            for &fixed in self.fixed {
                let still = (fixed, Leg::STILL);
                match pair_clear(backend, (body, leg), still, meshes, self.budget) {
                    Past::Clear => continue,
                    Past::Unknown => {
                        unknown.get_or_insert((body.0, fixed.0));
                        continue;
                    }
                    Past::Blocked => {}
                }
                // A free part can lift or slide along a certified planar contact.
                // Rotating legs require positive separation throughout.
                let length = norm(leg.travel);
                if leg.sweep != 0.0 || length == 0.0 {
                    return false;
                }
                let Some(at) = leg.sample(0.0) else {
                    return false;
                };
                let pair = (body.0, fixed.0);
                if let (Some(a), Some(b)) = (meshes.get(&body.0), meshes.get(&fixed.0)) {
                    use crate::collide::{judge_quick, Quick, Verdict};
                    let a = a.moved(&at);
                    if !self.budget.take(1, pair, meshes)
                        || matches!(judge_quick(&a, b, 0.0, 0.1), Quick::Done(Verdict::Apart(_)))
                    {
                        return false;
                    }
                }
                if !self.budget.take(KERNEL_WORK, pair, meshes) {
                    return false;
                }
                let mark = backend.arena_mark();
                let past = (|| {
                    let Ok(h) = crate::mechanism::place(backend, body.0, &at) else {
                        return Past::Unknown;
                    };
                    match backend.separation_exceeds(h, fixed.0, MARGIN) {
                        Ok(false) => {}
                        Ok(true) => return Past::Blocked,
                        Err(_) => return Past::Unknown,
                    }
                    if !self.budget.take(SLIDE_WORK, pair, meshes) {
                        return Past::Blocked;
                    }
                    let way = (scale(leg.travel, 1.0 / length), length);
                    let still = (fixed.0, &fixed.1);
                    let limits = (super::MOTION_CLEARANCE_ALLOWANCE, false);
                    let own = (h, &transformed(body.1, at));
                    let found = match slide_status(backend, own, still, way, limits) {
                        (Status::Pass, _) => return Past::Clear,
                        (Status::Indeterminate, true) => Past::Unknown,
                        _ => Past::Blocked,
                    };
                    let Some(came) = straight_on(path) else {
                        return found;
                    };
                    // (The meshes at each of its samples, and whatever it asks the kernel.)
                    if !self.budget.take(sample_count(length), pair, meshes) {
                        return Past::Blocked;
                    }
                    let ask = |n: usize| self.budget.take(n * KERNEL_WORK, pair, meshes);
                    let shares = ((self.shares)(body.0, fixed.0), Some(&ask as _));
                    match slide_out_of_the_place(backend, own, still, (&came, way), shares) {
                        Some(Status::Pass) => Past::Clear,
                        _ => found,
                    }
                })();
                match past {
                    _ if backend.arena_truncate(mark).is_err() => return false,
                    Past::Clear => {}
                    Past::Unknown => {
                        unknown.get_or_insert(pair);
                    }
                    Past::Blocked => return false,
                }
            }
        }
        let mut clear = |backend: &mut _, a: (Solid, Leg), b: (Solid, Leg)| match pair_clear(
            backend,
            a,
            b,
            meshes,
            self.budget,
        ) {
            Past::Clear => true,
            Past::Blocked => false,
            Past::Unknown => {
                unknown.get_or_insert((a.0 .0, b.0 .0));
                true
            }
        };
        let mut previous: Vec<(&[Solid], Leg)> = Vec::new();
        for (i, j) in self.joints.iter().enumerate() {
            let Some(other) = Leg::joint(j.motion, a.joints[i], b.joints[i]) else {
                return false;
            };
            for &body in j.bodies {
                if !self
                    .moving
                    .iter()
                    .all(|&m| clear(backend, (m, leg), (body, other)))
                {
                    return false;
                }
                if a.joints[i] != b.joints[i]
                    && (!self
                        .fixed
                        .iter()
                        .all(|&f| clear(backend, (body, other), (f, Leg::STILL)))
                        || !self
                            .envelopes
                            .iter()
                            .all(|&e| envelope_clear(body.1, other, e)))
                {
                    return false;
                }
                if !previous.iter().all(|&(other_bodies, path)| {
                    other_bodies
                        .iter()
                        .all(|&f| clear(backend, (body, other), (f, path)))
                }) {
                    return false;
                }
            }
            previous.push((j.bodies, other));
        }
        if unknown.is_some() && self.unmeasured.get().is_none() {
            self.unmeasured.set(unknown);
        }
        unknown.is_none()
    }
}

/// The first uncertified insertion interval. Distance is a certified prefix in mm.
#[derive(Clone, Copy, Debug, Default)]
pub(super) struct Stop {
    pub other: Option<Handle>,
    pub spring_envelope: bool,
    pub leg: usize,
    pub distance: f64,
    pub blocked: bool,
}

impl Search<'_> {
    /// During a turn the speed along a plane normal is bounded by the
    /// rotational speed times the sine of the angle to the axis. The slab
    /// depth times the fixed box's face area bounds common volume in mm³.
    fn slab_clear(&self, leg: Leg, body: Solid, fixed: Solid) -> bool {
        let Some(start) = leg.sample(0.) else {
            return false;
        };
        let at = transformed(body.1, start);
        let speed = leg.turn_speed(body.1);
        (0..3).any(|k| {
            let (i, j) = ((k + 1) % 3, (k + 2) % 3);
            let sine = leg.axis[i].hypot(leg.axis[j]) / norm(leg.axis);
            let drift = speed * sine;
            let lo = at.min[k] + leg.travel[k].min(0.) - drift;
            let hi = at.max[k] + leg.travel[k].max(0.) + drift;
            let b = fixed.1;
            let area = (b.max[i] - b.min[i]) * (b.max[j] - b.min[j]);
            let depth = hi.min(b.max[k]) - lo.max(b.min[k]);
            drift.is_finite()
                && depth.is_finite()
                && depth.max(0.) * area < (self.shares)(body.0, fixed.0).nothing()
        })
    }

    fn stated_interval(
        &self,
        backend: &mut impl GeometryBackend,
        path: &[RigidWaypoint],
        end: RigidWaypoint,
        meshes: &Meshes,
    ) -> bool {
        let Some(leg) = path.last().and_then(|a| Leg::rigid(self.pivot, *a, end)) else {
            return false;
        };
        // The ordinary straight sweep already has the seat contact certificate.
        // On a turn or from a joint's entry pose, bound the whole slab instead.
        if leg.sweep == 0. && straight_on(path).is_some() {
            return self.certify(backend, path, end, meshes);
        }
        let near: Vec<_> = self
            .fixed
            .iter()
            .copied()
            .filter(|&f| !self.moving.iter().all(|&m| self.slab_clear(leg, m, f)))
            .collect();
        Search {
            fixed: &near,
            ..*self
        }
        .certify(backend, path, end, meshes)
    }

    /// A failed interval certificate can only reject the stated way when a
    /// pose witnesses positive excess common volume. Distances are in mm.
    fn witnessed(
        &self,
        backend: &mut impl GeometryBackend,
        leg: Leg,
        at: f64,
        other: Handle,
    ) -> bool {
        let travel = norm(leg.travel);
        // Probe just inside the uncertain stretch and successively farther in.
        for mm in [0.05, 0.5, 2., 0.005, 0., 5., 10., 25.] {
            let time = (at + mm / travel).min(1.);
            let Some(pose) = leg.sample(time) else {
                return false;
            };
            for &(body, _) in self.moving {
                if !self.budget.spend(KERNEL_WORK) {
                    return false;
                }
                let mark = backend.arena_mark();
                let measured = crate::mechanism::place(backend, body, &pose)
                    .and_then(|placed| backend.common_volume(placed, other));
                if backend.arena_truncate(mark).is_err() {
                    return false;
                }
                let shares = (self.shares)(body, other);
                let Ok(volume) = measured else {
                    continue;
                };
                if !volume.is_finite() || volume <= shares.nothing() {
                    continue;
                }
                let allowed = if shares.excuses() {
                    let Ok(seat) = backend.common_volume(body, other) else {
                        continue;
                    };
                    shares.at_a_sample(seat)
                } else {
                    shares.nothing()
                };
                if volume > allowed {
                    return true;
                }
            }
        }
        false
    }

    /// Append the reverse of the author's approach to a certified joint motion.
    pub(super) fn stated(
        &self,
        backend: &mut impl GeometryBackend,
        legs: &[crate::ir::Leg],
        boxes: &[BBox],
        mut path: RigidPath,
    ) -> Result<RigidPath, Stop> {
        let missing = Stop::default;
        let mut pose = path.poses.last().copied().ok_or_else(missing)?;
        let first = path.poses.len();
        for (i, leg) in legs.iter().enumerate().rev() {
            let [rx, ry, rz] = leg.rotation;
            let turn = Transform::rotation(1., 0., 0., -rx)
                .zip(Transform::rotation(0., 1., 0., -ry))
                .zip(Transform::rotation(0., 0., 1., -rz))
                .map(|((x, y), z)| x.compose(&y).compose(&z))
                .ok_or_else(missing)?;
            let rot = turn.compose(&rotation(pose.rotation).ok_or_else(missing)?);
            let (axis, angle) = rot.axis_angle().ok_or_else(missing)?;
            pose.rotation = scale(axis, angle);
            let length = norm(leg.delta);
            let out = scale(leg.delta, -1.0 / length);
            if !length.is_finite() || length == 0.0 || !out.iter().all(|x| x.is_finite()) {
                return Err(missing());
            }
            pose.offset = sub(pose.offset, leg.delta);
            if !pose.offset.iter().all(|x| x.is_finite()) {
                return Err(missing());
            }
            path.poses.push(pose);
            if i == 0 {
                let t = around(rot, self.pivot, pose.offset);
                let here = union(self.moving.iter().map(|&(_, b)| transformed(b, t)))
                    .ok_or_else(missing)?;
                let more = super::retraction_along(boxes, &here, out);
                if !more.is_finite() {
                    return Err(missing());
                }
                let extended = add(pose.offset, scale(out, more));
                if !extended.iter().all(|x| x.is_finite()) || extended == pose.offset {
                    return Err(missing());
                }
                pose.offset = extended;
                if leg.rotation == [0.; 3] {
                    path.poses.pop();
                }
                path.poses.push(pose);
            }
        }
        let bodies = self.moving.iter().chain(self.fixed);
        let meshes = bodies
            .filter_map(|&(h, _)| backend.collision_mesh(h).map(|m| (h, m)))
            .collect();
        let mut distance = 0.;
        for end in (first..path.poses.len()).rev() {
            let prior = &path.poses[..end];
            let a = path.poses[end - 1];
            let b = path.poses[end];
            let length = norm(sub(b.offset, a.offset));
            if !length.is_finite() || length == 0. {
                return Err(missing());
            }
            if !self.stated_interval(backend, prior, b, &meshes) {
                let mut stop = Stop {
                    leg: legs.len().saturating_sub(end - first).max(1),
                    distance,
                    ..Stop::default()
                };
                if self.budget.spent() || self.unmeasured.get().is_some() {
                    return Err(stop);
                }
                // Bisect from the approach end. Never use these shorter checks to accept a leg.
                let Some(leg) = Leg::rigid(self.pivot, b, a) else {
                    return Err(stop);
                };
                let mut best = 1.;
                // Isolate spring bounds from the individual rigid bodies when locating a stop.
                let springs = (!self.envelopes.is_empty()).then_some(None);
                for fixed in self.fixed.iter().map(Some).chain(springs) {
                    let one = Search {
                        fixed: fixed.map_or(&[][..], std::slice::from_ref),
                        envelopes: if fixed.is_none() { self.envelopes } else { &[] },
                        ..*self
                    };
                    if one.stated_interval(backend, prior, b, &meshes) {
                        continue;
                    }
                    let (mut lo, mut hi) = (0., 1.);
                    for _ in 0..16 {
                        let t = (lo + hi) * 0.5;
                        let Some(p) = leg.sample(t) else {
                            return Err(stop);
                        };
                        let Some((axis, r)) = p.axis_angle() else {
                            return Err(stop);
                        };
                        let to = RigidWaypoint {
                            offset: add(b.offset, scale(leg.travel, t)),
                            rotation: scale(axis, r),
                            ..b
                        };
                        if one.stated_interval(backend, &[b], to, &meshes) {
                            lo = t;
                        } else {
                            hi = t;
                        }
                        if self.budget.spent() || self.unmeasured.get().is_some() {
                            return Err(stop);
                        }
                    }
                    if lo < best || !stop.blocked {
                        let hit = fixed.is_some_and(|f| self.witnessed(backend, leg, hi, f.0));
                        if hit || (!stop.blocked && lo < best) {
                            best = lo;
                            stop.other = fixed.map(|f| f.0);
                            stop.spring_envelope = fixed.is_none();
                            stop.distance = distance + lo * length;
                            stop.blocked = hit;
                        }
                    }
                }
                return Err(stop);
            }
            distance += length;
        }
        Ok(path)
    }
}

/// Whether two meshes reach deeper into each other than a contact.
fn overlap(a: &MeshInstance, b: &MeshInstance) -> bool {
    use crate::collide::{judge_quick, Quick, Verdict};
    let found = judge_quick(a, b, super::MOTION_CLEARANCE_ALLOWANCE, 0.0);
    matches!(found, Quick::Done(Verdict::Collide) | Quick::Deep(_))
}

/// Three directions square to each other out of `axes`, the first of which is no axis of the world:
/// how the parts stand that do not stand along those. `None` when all of them do.
fn own_frame(axes: &[[f64; 3]]) -> Option<[[f64; 3]; 3]> {
    let square = |a: [f64; 3], b: [f64; 3]| dot(a, b).abs() < 1e-6;
    let askew = |a: &&[f64; 3]| !AXES.iter().any(|&w| dot(**a, w) > 1.0 - 1e-6);
    let a = *axes.iter().find(askew)?;
    let b = *(axes.iter().chain(&AXES)).find(|&&b| square(a, b))?;
    let c = [0, 1, 2].map(|k| {
        let (i, j) = ((k + 1) % 3, (k + 2) % 3);
        a[i] * b[j] - a[j] * b[i]
    });
    Some([a, b, c])
}

struct Grid<'a> {
    search: &'a Search<'a>,
    /// The directions of its steps.
    frame: [[f64; 3]; 3],
    meshes: &'a Meshes,
    /// [`Search::held`].
    held: &'a [(Handle, Handle)],
    bounds: BBox,
    scene: &'a [BBox],
    axes: &'a [[f64; 3]],
    start: RigidWaypoint,
    step: f64,
    angle: f64,
}

// The first three coordinates are translations along the grid's frame. The next three sample
// rotation vectors. The last two sample blocker positions within their joint ranges.
type Node = [i8; 8];

impl Grid<'_> {
    /// So many times `each` along the directions of the frame.
    fn along(&self, n: &[i8], each: f64) -> [f64; 3] {
        let way = |i: usize| scale(self.frame[i], f64::from(n[i]) * each);
        add(add(way(0), way(1)), way(2))
    }

    fn pose(&self, n: Node) -> RigidWaypoint {
        let joints = std::array::from_fn(|i| {
            self.search.joints.get(i).map_or(0.0, |j| {
                let q = n[6 + i];
                let limit = if q < 0 { -j.limits.0 } else { j.limits.1 };
                f64::from(q) * limit / 6.0
            })
        });
        RigidWaypoint {
            offset: add(self.start.offset, self.along(&n[..3], self.step)),
            rotation: self.along(&n[3..6], self.angle),
            joints,
        }
    }

    /// The legs that lead out from the last pose of the certified `path`.
    fn escape(
        &self,
        backend: &mut impl GeometryBackend,
        path: &[RigidWaypoint],
    ) -> Option<Vec<RigidWaypoint>> {
        let at = *path.last()?;
        let frame = around(rotation(at.rotation)?, self.search.pivot, at.offset);
        let bounds = transformed(self.bounds, frame);
        let mut rays: Vec<_> = self
            .axes
            .iter()
            .map(|&axis| {
                let distance = if self.scene.is_empty() {
                    self.step
                } else {
                    retraction_along(self.scene, &bounds, axis) - super::RETRACTION_MARGIN_MM + 1.0
                };
                (axis, distance)
            })
            .collect();
        rays.sort_by(|a, b| a.1.total_cmp(&b.1));
        for (axis, d) in rays {
            let end = RigidWaypoint {
                offset: add(at.offset, scale(axis, d)),
                ..at
            };
            if !self.search.certify(backend, path, end, self.meshes) {
                continue;
            }
            if at.joints == [0.0; 2] {
                return Some(vec![end]);
            }
            let restored = RigidWaypoint {
                joints: [0.0; 2],
                ..end
            };
            let out: Vec<_> = path.iter().copied().chain([end]).collect();
            if self.search.certify(backend, &out, restored, self.meshes) {
                return Some(vec![end, restored]);
            }
        }
        None
    }

    fn seed(&self, backend: &mut impl GeometryBackend) -> Option<Vec<RigidWaypoint>> {
        if let Some(exit) = self.escape(backend, &[self.start]) {
            return Some(std::iter::once(self.start).chain(exit).collect());
        }
        let mut seeds = Vec::new();
        let bounds = |i: usize| {
            self.search
                .joints
                .get(i)
                .map_or([0.0; 2], |j| [j.limits.0, j.limits.1])
        };
        for a in bounds(0) {
            for b in bounds(1) {
                for fraction in [1.0, 0.5, 0.25, 0.75] {
                    if a.abs() >= 1e-6 || b.abs() >= 1e-6 {
                        seeds.push(RigidWaypoint {
                            joints: [a * fraction, b * fraction],
                            ..self.start
                        });
                    }
                }
            }
        }
        // (Along the axes of the world first, then along those of the parts' own.)
        let own =
            (self.axes.iter().copied()).filter(|a| !AXES.iter().any(|&w| dot(*a, w) > 0.99999));
        let own: Vec<[f64; 3]> = own.collect();
        for axes in [&AXES[..], &own] {
            for angle in [90.0_f64, 45.0, 30.0, 60.0] {
                for &axis in axes {
                    seeds.push(RigidWaypoint {
                        rotation: scale(axis, angle.to_radians()),
                        ..self.start
                    });
                }
            }
        }
        for pose in seeds {
            let path = [self.start, pose];
            if (self.search).certify(backend, &path[..1], pose, self.meshes) {
                if let Some(exit) = self.escape(backend, &path) {
                    return Some(path.into_iter().chain(exit).collect());
                }
                if pose.joints != [0.0; 2] {
                    for &axis in AXES.iter().chain(&own) {
                        for distance in [self.step, self.step * 0.5, self.step * 2.0] {
                            let shifted = RigidWaypoint {
                                offset: add(pose.offset, scale(axis, distance)),
                                ..pose
                            };
                            if self.search.certify(backend, &path, shifted, self.meshes) {
                                let path = [self.start, pose, shifted];
                                if let Some(exit) = self.escape(backend, &path) {
                                    return Some(path.into_iter().chain(exit).collect());
                                }
                            }
                        }
                    }
                }
            }
        }
        None
    }

    fn find(&self, backend: &mut impl GeometryBackend) -> Option<Vec<RigidWaypoint>> {
        let root = [0; 8];
        let mut from = BTreeMap::from([(root, root)]);
        let mut queue = BinaryHeap::from([Reverse((0, 0, root))]);
        // Each pose is judged once, though many neighbours lead to it.
        let mut overlaps = BTreeMap::new();
        let extent = if self.step >= 2.0 { 14 } else { 20 };
        for _ in 0..220 {
            if self.search.budget.spent() {
                return None;
            }
            let Reverse((_, depth, node)) = queue.pop()?;
            let mut path = vec![self.pose(node)];
            let mut parent = node;
            while parent != root {
                parent = from[&parent];
                path.push(self.pose(parent));
            }
            path.reverse();
            if let Some(exit) = self.escape(backend, &path) {
                path.extend(exit);
                return Some(path);
            }
            let mut candidates = Vec::new();
            let dims = 6 + self.search.joints.len();
            for (dim, sign) in (0..dims).flat_map(|d| [(d, -1), (d, 1)]) {
                let mut next = node;
                next[dim] += sign;
                candidates.push(next);
                // A tight passage may require turning as the part translates,
                // or moving the blocker's joint as the part advances.
                if dim < 3 || (dim == 6 && dims == 8) {
                    for (second, dir) in
                        (if dim < 3 { 3 } else { 7 }..dims).flat_map(|d| [(d, -1), (d, 1)])
                    {
                        let mut coupled = next;
                        coupled[second] += dir;
                        candidates.push(coupled);
                    }
                }
            }
            for next in candidates {
                if from.contains_key(&next)
                    || next[..3].iter().any(|v| v.abs() > extent)
                    || next[3..6].iter().any(|v| v.abs() > 8)
                    || next[6..dims].iter().zip(self.search.joints).any(|(&q, j)| {
                        q.abs() > 6
                            || (q < 0 && j.limits.0 >= -1e-6)
                            || (q > 0 && j.limits.1 <= 1e-6)
                    })
                {
                    continue;
                }
                let pose = self.pose(next);
                if norm(pose.rotation) > std::f64::consts::PI
                    || *overlaps
                        .entry(next)
                        .or_insert_with(|| self.search.overlaps(pose, self.meshes, self.held))
                    || !self.search.certify(backend, &path, pose, self.meshes)
                {
                    continue;
                }
                from.insert(next, node);
                let progress = next[..3].iter().map(|v| v.abs()).max().unwrap_or(0) as i32;
                queue.push(Reverse((depth + 1 - progress, depth + 1, next)));
            }
        }
        None
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::insertion::tests::BoxWorld;

    #[test]
    fn checks_two_moving_solids_in_the_same_interval() {
        let solids = [
            ([0.0, 0.0, 0.0], [1.0, 1.0, 1.0]),
            ([2.0, 0.0, 0.0], [3.0, 1.0, 1.0]),
        ];
        let (mut backend, handles) = BoxWorld::of(&solids);
        let bodies: Vec<_> = solids
            .into_iter()
            .zip(handles)
            .map(|((min, max), h)| (h, BBox { min, max }))
            .collect();
        let moving = Leg {
            travel: [1.5, 0.0, 0.0],
            ..Leg::STILL
        };
        let meshes = Meshes::new();
        assert!(
            Past::Clear
                != pair_clear(
                    &mut backend,
                    (bodies[0], moving),
                    (bodies[1], Leg::STILL),
                    &meshes,
                    &Budget::full()
                )
        );
        assert!(
            Past::Clear
                == pair_clear(
                    &mut backend,
                    (bodies[0], moving),
                    (bodies[1], moving),
                    &meshes,
                    &Budget::full()
                )
        );
    }

    #[test]
    fn rejects_two_blockers_crossing_between_clear_endpoints() {
        let solids = [
            ([0.0, 20.0, 0.0], [1.0, 21.0, 1.0]),
            ([0.0, 0.0, 0.0], [1.0, 1.0, 1.0]),
            ([3.0, 0.0, 0.0], [4.0, 1.0, 1.0]),
        ];
        let (mut backend, handles) = BoxWorld::of(&solids);
        let bodies: Vec<_> = solids
            .into_iter()
            .zip(handles)
            .map(|((min, max), h)| (h, BBox { min, max }))
            .collect();
        let slider = |m| PathJoint {
            members: vec![m],
            connector: m,
            angular: false,
            axis: [1.0, 0.0, 0.0],
            origin: [0.0; 3],
        };
        let joints = [slider(1), slider(2)];
        let trials = [
            JointTrial {
                motion: &joints[0],
                limits: (0.0, 3.0),
                bodies: &bodies[1..2],
            },
            JointTrial {
                motion: &joints[1],
                limits: (-3.0, 0.0),
                bodies: &bodies[2..3],
            },
        ];
        let scene = Search {
            moving: &bodies[..1],
            fixed: &[],
            shares: &|_, _| Shares::Contact,
            envelopes: &[],
            joints: &trials,
            pivot: [0.0; 3],
            preferred: &[],
            budget: &Budget::full(),
            turned: None,
            unmeasured: &Default::default(),
        };
        let end = RigidWaypoint {
            joints: [3.0, -3.0],
            ..Default::default()
        };
        let from = [RigidWaypoint::default()];
        assert!(!scene.certify(&mut backend, &from, end, &Meshes::new()));
    }

    #[test]
    fn finds_an_exit_with_two_independent_slides() {
        let solids = [
            ([0.0, 0.25, 0.25], [1.0, 1.25, 1.25]),
            ([2.05, 0.05, 0.1], [2.25, 1.45, 1.4]),
            ([4.05, 0.05, 0.1], [4.25, 1.45, 1.4]),
            ([-1.0, -0.5, -0.5], [6.0, 4.5, 0.0]),
            ([-1.0, -0.5, 1.5], [6.0, 4.5, 2.0]),
            ([-1.0, -0.5, 0.0], [6.0, 0.0, 1.5]),
            ([-1.0, 0.0, 0.0], [-0.5, 1.5, 1.5]),
            ([-1.0, 1.5, 0.0], [1.9, 2.0, 1.5]),
            ([2.4, 1.5, 0.0], [3.9, 2.0, 1.5]),
            ([4.4, 1.5, 0.0], [6.0, 2.0, 1.5]),
        ];
        let (mut backend, handles) = BoxWorld::of(&solids);
        let bodies: Vec<_> = solids
            .into_iter()
            .zip(handles)
            .map(|((min, max), h)| (h, BBox { min, max }))
            .collect();
        let slide = |m| PathJoint {
            members: vec![m],
            connector: m,
            angular: false,
            axis: [0.0, 1.0, 0.0],
            origin: [0.0; 3],
        };
        let joints = [slide(1), slide(2)];
        let trials = [
            JointTrial {
                motion: &joints[0],
                limits: (0.0, 2.5),
                bodies: &bodies[1..2],
            },
            JointTrial {
                motion: &joints[1],
                limits: (0.0, 2.5),
                bodies: &bodies[2..3],
            },
        ];
        let scene = Search {
            moving: &bodies[..1],
            fixed: &bodies[3..],
            shares: &|_, _| Shares::Contact,
            envelopes: &[],
            joints: &trials,
            pivot: [0.5, 0.75, 0.75],
            preferred: &[],
            budget: &Budget::full(),
            turned: None,
            unmeasured: &Default::default(),
        };
        let without_second_slide = Search {
            fixed: &bodies[2..],
            joints: &trials[..1],
            ..scene
        };
        assert!(without_second_slide
            .find(&mut backend, RigidWaypoint::default(), false, true)
            .is_none());
        let path = scene
            .find(&mut backend, RigidWaypoint::default(), false, true)
            .expect("both gates can open");
        assert!(path.poses.iter().any(|p| p.joints == [2.5; 2]));
        assert_eq!(path.poses.last().unwrap().joints, [0.0; 2]);
    }

    /// `boxes` with their handles in a world of their own.
    fn world(boxes: &[([f64; 3], [f64; 3])]) -> (BoxWorld, Vec<Solid>) {
        let (backend, handles) = BoxWorld::of(boxes);
        let bodies = (boxes.iter().zip(handles)).map(|(&(min, max), h)| (h, BBox { min, max }));
        let bodies = bodies.collect();
        (backend, bodies)
    }

    /// The search for the first of `bodies` among the others.
    fn alone<'a>(
        bodies: &'a [Solid],
        budget: &'a Budget,
        unmeasured: &'a Unmeasured,
    ) -> Search<'a> {
        Search {
            moving: &bodies[..1],
            fixed: &bodies[1..],
            shares: &|_, _| Shares::Contact,
            envelopes: &[],
            joints: &[],
            pivot: [5.0; 3],
            preferred: &[],
            budget,
            turned: None,
            unmeasured,
        }
    }

    // Value: protects=a cube that touches a wall comes out past a bend along that wall, but not where it
    // is held on more of itself behind the bend; fails_when=a path with turns forgets behind its first leg
    // what the two shared, or lets it grow there.
    #[test]
    fn a_contact_goes_along_round_a_bend() {
        let found = |from: f64| {
            let (mut backend, bodies) = world(&[
                ([0.0, 0.0, 0.0], [10.0, 10.0, 10.0]),
                ([-40.0, 10.5, -40.0], [60.0, 13.0, 60.0]),
                ([-3.0, 0.0, -3.0], [-0.5, 10.5, 32.0]),
                ([-3.0, 0.0, -3.0], [60.0, 10.5, -0.5]),
                ([-3.0, 0.0, 30.0], [60.0, 10.5, 32.0]),
                ([10.5, 0.0, -3.0], [12.0, 10.5, 12.0]),
                ([from, -3.0, -40.0], [60.0, 0.001, 60.0]),
            ]);
            let budget = Budget::of(100_000);
            let unmeasured = Default::default();
            let scene = alone(&bodies, &budget, &unmeasured);
            scene.find(&mut backend, RigidWaypoint::default(), false, false)
        };
        let path = found(-40.0).expect("up and over the sill");
        assert!(path.poses.len() > 2, "{:?}", path.poses);
        assert_eq!(found(2.0), None);
    }

    // Value: protects=the first hundredths of a millimetre of a worm's way, where the meshes of faces that it stands on say nothing;
    // fails_when=what is clear from there on is told clear from the seat on; why_new=worms are looked at in one go for the whole way;
    // seam=a worm that stands on a face leaves it (kernel, `gear_worm_insertion.rs`)
    #[test]
    fn a_worm_does_not_leave_what_it_stands_in() {
        let worm = crate::gear::worm::Worm {
            module: 1.0,
            starts: 1,
            pressure_angle: 20f64.to_radians(),
            length: 10.0,
            lead_angle: 5f64.to_radians(),
            backlash: 0.0,
        };
        let screw = Screw {
            point: [0.0; 3],
            along: [0.0, 0.0, 1.0],
            length: 12.0,
            turn: 24.0,
            thread: Some(Thread {
                worm,
                at: Transform::IDENTITY,
            }),
        };
        // A block of 6 mm (much thinner than the worm's core) over a plate whose upper face is at `top`; a roof at `roof`.
        let blocks = |top: f64, roof: f64| {
            let (mut backend, bodies) = world(&[
                ([-3.0, -3.0, 0.0], [3.0, 3.0, 10.0]),
                ([-9.0, -9.0, -5.0], [9.0, 9.0, top]),
                ([-9.0, -9.0, roof], [9.0, 9.0, 60.0]),
            ]);
            let (budget, unmeasured) = (Budget::full(), Default::default());
            let scene = alone(&bodies, &budget, &unmeasured);
            let scene = Search {
                pivot: [0.0; 3],
                ..scene
            };
            let found = scene.in_the_way(&mut backend, &screw);
            found.and_then(|h| bodies.iter().position(|b| b.0 == h))
        };
        assert_eq!(blocks(-1.0, 23.0), None);
        assert_eq!(blocks(0.02, 23.0), Some(1));
        assert_eq!(blocks(-1.0, 21.0), Some(2));
    }

    // Value: protects=the search for a way in a machine with a worm drive ends within a minute or two; fails_when=a distance between worm and
    // wheel, which takes the kernel seconds, costs what any other does; why_new=no two bodies were that slow; seam=none
    #[test]
    fn a_kernel_distance_between_a_worm_and_its_wheel_costs_more() {
        let (mut backend, bodies) = world(&[
            ([0.0, 0.0, 0.0], [10.0, 10.0, 10.0]),
            ([20.0, 0.0, 0.0], [30.0, 10.0, 10.0]),
        ]);
        let [a, b] = [bodies[0].0, bodies[1].0];
        let meshes: Meshes = (bodies.iter())
            .filter_map(|b| Some((b.0, backend.collision_mesh(b.0)?)))
            .collect();
        let spent = |work: usize, pair| {
            let budget = Budget::full().with_slow(vec![[a, b]]).same();
            assert!(budget.take(work, pair, &meshes));
            Budget::FULL - budget.left.get()
        };
        let other = spent(KERNEL_WORK, (a, a));
        assert_eq!(spent(KERNEL_WORK, (a, b)), SLOW * other);
        assert_eq!(spent(KERNEL_WORK, (b, a)), SLOW * other);
        assert_eq!(spent(1, (a, b)), spent(1, (a, a)));
    }

    // Value: protects=the search pays for each query of the kernel, however long the leg is it asks them
    // for, and asks no more when it cannot pay; fails_when=a slide on a contact costs the same whatever its
    // length.
    #[test]
    fn a_long_slide_costs_what_it_asks_the_kernel() {
        let slide = |length: f64, budget: &Budget| {
            let (mut backend, bodies) = world(&[
                ([0.0, 0.0, 0.0], [10.0, 10.0, 10.0]),
                ([-5.0, -3.0, -5.0], [300.0, 0.001, 15.0]),
            ]);
            let meshes: Meshes = (bodies.iter())
                .filter_map(|b| Some((b.0, backend.collision_mesh(b.0)?)))
                .collect();
            let unmeasured = Default::default();
            let end = RigidWaypoint {
                offset: [length, 0.0, 0.0],
                ..Default::default()
            };
            let from = [RigidWaypoint::default()];
            let scene = alone(&bodies, budget, &unmeasured);
            let clear = scene.certify(&mut backend, &from, end, &meshes);
            (clear, backend.booleans)
        };
        for (length, least) in [(40.0, 20), (200.0, 100)] {
            let budget = Budget::full();
            let (clear, asked) = slide(length, &budget);
            assert!(clear && asked > least, "{length}: {asked}");
            let spent = Budget::FULL - budget.left.get();
            assert!(spent >= asked * KERNEL_WORK, "{spent} for {asked}");
        }
        let little = Budget::of(4_000);
        let (clear, asked) = slide(200.0, &little);
        assert!(!clear && asked < 100 && little.spent(), "{asked}");
    }
}
