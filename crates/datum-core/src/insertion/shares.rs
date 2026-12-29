//! What two bodies may share on a way, and how they leave a place they share something at.
//!
//! What counts as nothing is [`NOTHING`], whatever moves and whatever stands there: a thin wall shares
//! little with a thin pin, and a hole that is a little too shallow little with the tip of a bolt. Two
//! parts that touch share more than that, though: a film of a few micrometres, a press fit. So that goes
//! by GROWTH. What the two share where the way starts may stay shared until they are apart, and no more
//! than nothing comes to the least they shared so far. Once they are apart nothing is excused any more. A way
//! with bends is one way: the least goes along round each of them ([`Swept::came`]).
//!
//! A sweep is judged as if nothing were shared at its start first. Only one that finds something looks
//! at what that is, from the start on ([`out_of_the_place`]).

use super::between::{bends, Swept};
use super::{
    box_separation, clip_for_offsets, decide_overlap, offset_queries, sample_count, shifted_box,
    worst, LocatedGeom, MESH_PROOF_ATTEMPTS, MOTION_CLEARANCE_ALLOWANCE as NOTHING,
};
use crate::assembly::Transform;
use crate::assembly_collision::PRESS_FIT_ALLOWANCE;
use crate::collide::{judge, judge_quick, MeshInstance, Quick, Verdict};
use crate::discharge::Status;
use crate::geom::{BBox, GeometryBackend, Handle};

/// How thick (mm) what two touching parts share may be, spread over the whole cross-section of the one
/// that moves. The parts of real machines that touch share up to 0.0015 of it. (The cross-section is an
/// upper estimate, [`MeshInstance::across`]: where a part has leaves behind each other, along the way, what it
/// shares at its place may be somewhat thicker than this.)
const FILM_MM: f64 = 0.004;

/// What two bodies may share on a way.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) enum Shares {
    /// Nowhere more than this (mm³): a bolt, a washer, the room of a tool.
    AtMost(f64),
    /// What they share where the way starts, if that is no more than a contact: two parts.
    Contact,
    /// Whatever they share where it starts, a press fit too: a coaxial seat.
    Seat,
    /// Everywhere as much as two parts that stand beside each other, and what they share where it starts: a part
    /// that goes into the place, and the place, a bought body as it was drawn.
    Beside,
}

impl Shares {
    /// A bolt and all that is put in with it: nothing, wherever it is.
    pub(crate) const HARDWARE: Shares = Shares::AtMost(NOTHING);

    /// Two parts, `coaxial` ones with a seat.
    pub(super) fn of_parts(coaxial: bool) -> Shares {
        match coaxial {
            true => Shares::Seat,
            false => Shares::Contact,
        }
    }

    /// What counts as nothing (mm³) where they share nothing at the start.
    pub(super) fn nothing(self) -> f64 {
        match self {
            Shares::AtMost(allowance) => allowance,
            Shares::Contact | Shares::Seat => NOTHING,
            Shares::Beside => PRESS_FIT_ALLOWANCE,
        }
    }

    /// The pose from which on a sweep is judged that finds nothing shared at the start ([`Swept::from`]).
    pub(super) fn from(self) -> Option<f64> {
        (self == Shares::Seat).then_some(0.0)
    }

    /// Whether more may be shared on the way because it is shared at its start.
    pub(super) fn excuses(self) -> bool {
        !matches!(self, Shares::AtMost(_))
    }

    /// The most (mm³) they may share where the way starts. `across`: the cross-section (mm²) of what
    /// moves, seen along the way.
    fn at_the_start(self, across: impl FnOnce() -> f64) -> f64 {
        match self {
            Shares::AtMost(allowance) => allowance,
            Shares::Contact => (FILM_MM * across()).clamp(NOTHING, PRESS_FIT_ALLOWANCE),
            Shares::Seat => f64::INFINITY,
            Shares::Beside => PRESS_FIT_ALLOWANCE,
        }
    }

    /// The most (mm³) they may share at a sample after it, however much it was before; `start`: at that.
    pub(super) fn at_a_sample(self, start: f64) -> f64 {
        match self {
            Shares::Seat | Shares::Beside => PRESS_FIT_ALLOWANCE,
            Shares::AtMost(_) | Shares::Contact => start + NOTHING,
        }
    }

    /// To compare and to sort by.
    pub(super) fn key(self) -> (u8, u64) {
        match self {
            Shares::AtMost(allowance) => (0, allowance.to_bits()),
            Shares::Contact => (1, 0),
            Shares::Seat => (2, 0),
            Shares::Beside => (3, 0),
        }
    }
}

impl LocatedGeom<'_> {
    /// What the body `m` may share with `o` on its way out of its place. (A bolt has no contact, whichever
    /// of the two moves.)
    pub(super) fn shares(&self, m: usize, o: usize) -> Shares {
        match self.is_hardware(m, o) {
            true => Shares::HARDWARE,
            false if self.goes_beside(m, o) => Shares::Beside,
            false => Shares::of_parts(self.coax.contains(m, o)),
        }
    }

    /// Whether `m` goes into the place from its far side, and `o` is of that.
    fn goes_beside(&self, m: usize, o: usize) -> bool {
        let part = self.aboard.part(m).unwrap_or(m);
        self.left_behind.contains(&part) && self.is_of_the_place(o)
    }

    /// [`Self::shares`] of the bodies themselves.
    pub(super) fn shares_of(&self, moving: Handle, still: Handle) -> Shares {
        match (self.whose(moving), self.whose(still)) {
            (Some(m), Some(o)) => self.shares(m, o),
            _ => Shares::HARDWARE,
        }
    }

    /// Whose body this is.
    pub(super) fn whose(&self, body: Handle) -> Option<usize> {
        self.handles.iter().position(|&h| h == body)
    }

    /// [`Self::shares`] on the second leg of a way: a coaxial seat ends where that starts.
    pub(super) fn round_the_corner(&self, m: usize, o: usize) -> Shares {
        match self.is_hardware(m, o) {
            true => Shares::HARDWARE,
            false if self.goes_beside(m, o) => Shares::Beside,
            false => Shares::Contact,
        }
    }

    fn is_hardware(&self, m: usize, o: usize) -> bool {
        self.item(m).is_some() || self.item(o).is_some()
    }
}

/// The cross-section (mm²) of `body` seen along `axis`, where it has no mesh: the mean one, which is
/// no larger than that. 0: not measured.
pub(super) fn mean_section(
    backend: &mut impl GeometryBackend,
    body: Handle,
    axis: [f64; 3],
) -> f64 {
    let bounds = backend.measure_bbox(body).ok();
    let long = bounds.map(|b| (0..3).map(|k| axis[k].abs() * (b.max[k] - b.min[k])).sum());
    match (backend.volume(body), long) {
        (Ok(volume), Some(long)) if volume.is_finite() && f64::is_finite(long) && long > 0.0 => {
            volume / long
        }
        _ => 0.0,
    }
}

/// What two bodies share at a pose on the way out of their place.
enum There {
    Nothing,
    Something,
    /// More than they may, whatever they shared before.
    TooMuch,
}

/// Whether the way of `moving` along `axis` may still be free, though the meshes say that it runs into
/// `still` so far (`hit`, mm) on it: when the two share something at its start too, and at `hit` no more than
/// that may be. `sampled`: `hit` is one of the samples.
pub(super) fn may_leave(
    (moving, still): (&MeshInstance, &MeshInstance),
    axis: [f64; 3],
    (hit, sampled): (f64, bool),
    shares: Shares,
) -> bool {
    if !shares.excuses() {
        return false;
    }
    // (Most of what is in the way is far more than a contact.)
    let start = shares.at_the_start(|| moving.across(axis));
    let most = match sampled && hit > 0.0 {
        true => shares.at_a_sample(start),
        false => start + NOTHING,
    };
    let too_much = most.is_finite() && proves(moving, still, axis, hit, most);
    !too_much && !matches!(quick(moving, still, axis, 0.0), Quick::Done(v) if is_clear(v))
}

/// `moving` carried `at` mm along `axis`.
fn posed(moving: &MeshInstance, axis: [f64; 3], at: f64) -> MeshInstance {
    let [x, y, z] = axis.map(|a| a * at);
    moving.moved(&Transform::translation(x, y, z))
}

fn quick(moving: &MeshInstance, still: &MeshInstance, axis: [f64; 3], at: f64) -> Quick {
    judge_quick(&posed(moving, axis, at), still, NOTHING, 1.0)
}

fn proves(moving: &MeshInstance, still: &MeshInstance, axis: [f64; 3], at: f64, most: f64) -> bool {
    judge(&posed(moving, axis, at), still, most, 1.0) == Verdict::Collide
}

fn is_clear(v: Verdict) -> bool {
    matches!(v, Verdict::Apart(_) | Verdict::Touch)
}

/// One pose on a way: where that is, the most (mm³) two bodies may share there at all, and what they do
/// (`None`: not measured).
type Shared = (f64, f64, Option<f64>);

/// The verdict on what two bodies share on the way out of their place, at the poses `on` it in their order:
/// more than they may there, or more than nothing beyond the least they shared before, is a collision.
/// `least`: that of the way up to here.
fn growth(mut least: f64, on: &[Shared]) -> Status {
    let mut found = Status::Pass;
    for &(_, most, v) in on {
        let there = v.map_or(Status::Indeterminate, |v| {
            least = least.min(v);
            worst(decide_overlap(v, most), decide_overlap(v - least, NOTHING))
        });
        found = worst(found, there);
        if found == Status::Fail {
            break;
        }
    }
    found
}

/// What two bodies share on a straight stretch of a way, from its start to where they are apart.
struct Walk {
    /// The poses where they share something, in their order.
    on: Vec<Shared>,
    /// The first pose where they are apart, or as good as.
    apart: Option<f64>,
    /// `Fail` when they share more than they may, whatever it was before; `Indeterminate` when nobody
    /// knows what is between two of the poses.
    found: Status,
}

/// The verdict of the sweep `swept`, which `strictly` finds to be `found`, as if the two shared nothing where
/// it starts. What they share there may stay on the way out of there ([`Swept::leave`]).
pub(super) fn out_of_the_place<B: GeometryBackend>(
    backend: &mut B,
    swept: &Swept,
    found: Status,
    strictly: impl FnOnce(&mut B, &Swept) -> Status,
) -> Status {
    if found == Status::Pass || !swept.shares.excuses() {
        return found;
    }
    match swept.leave(backend) {
        None => found,
        Some((Status::Fail, _)) => Status::Fail,
        Some((out, None)) => out,
        Some((out, Some(apart))) => {
            let rest = Swept {
                from: Some(apart),
                ..*swept
            };
            worst(out, strictly(backend, &rest))
        }
    }
}

impl Swept<'_> {
    /// The way out of a place the two share something at: the verdict up to where they are apart, or as good
    /// as, and that pose. `None` when they share nothing where it starts.
    fn leave(&self, backend: &mut impl GeometryBackend) -> Option<(Status, Option<f64>)> {
        let across = match backend.collision_mesh(self.moving.0) {
            Some(mesh) => mesh.across(self.axis),
            None => mean_section(backend, self.moving.0, self.axis),
        };
        let start = self.shares.at_the_start(|| across);
        let most = |at| match at == 0.0 {
            true => start,
            false => self.shares.at_a_sample(start),
        };
        let way = self.walk(backend, most, start + NOTHING);
        let way = way.filter(|w| w.apart != Some(0.0))?;
        if way.found == Status::Fail {
            return Some((Status::Fail, None));
        }
        // (More than nothing beyond the least that was measured is so beyond the least there was, too.)
        let (least, known) = self.least_before(backend);
        let grown = worst(known, growth(least, &way.on));
        Some((worst(way.found, grown), way.apart))
    }

    /// The least (mm³) the two shared on the way here: 0 once they were apart, or as good as. `Pass` when
    /// that is all of it, `Indeterminate` when there may have been less.
    fn least_before(&self, backend: &mut impl GeometryBackend) -> (f64, Status) {
        let (mut least, mut known) = (f64::INFINITY, Status::Pass);
        let mark = backend.arena_mark();
        // Back from here, one stretch after the other.
        let (mut at, mut bounds) = self.moving;
        for &(axis, travel) in self.came.iter().rev() {
            let back = Swept {
                moving: (at, bounds),
                axis: axis.map(|a| -a),
                travel,
                samples: sample_count(travel),
                from: None,
                came: &[],
                ..*self
            };
            let way = back.walk(backend, |_| f64::INFINITY, f64::INFINITY);
            let Some(way) = way.filter(|w| w.apart.is_none()) else {
                least = 0.0;
                known = Status::Pass;
                break;
            };
            known = worst(known, way.found);
            for (_, _, v) in way.on {
                match v.filter(|v| v.is_finite()) {
                    Some(v) => least = least.min(v),
                    None => known = Status::Indeterminate,
                }
            }
            bounds = bounds.map(|b| shifted_box(&b, back.axis, travel));
            match super::translate_sample(backend, at, back.axis, travel) {
                Ok(before) => at = before,
                Err(()) => {
                    known = Status::Indeterminate;
                    break;
                }
            }
        }
        let _ = backend.arena_truncate(mark);
        (least, known)
    }

    /// What the two share from the start on, up to where they are apart. `most`: what they may share at a
    /// sample at all; `ever`: anywhere. `None` when they do not come near each other where it starts.
    fn walk(
        &self,
        backend: &mut impl GeometryBackend,
        most: impl Fn(f64) -> f64,
        ever: f64,
    ) -> Option<Walk> {
        let boxes = self.boxes(backend);
        let known = self.known(&boxes);
        if known.first() != Some(&0.0) {
            return None;
        }
        let mark = backend.arena_mark();
        let mut bodies = (self.moving.0, self.still.0);
        let mut meshes = meshes_of(backend, bodies);
        if meshes.is_none() && backend.all_solid(bodies.0) && backend.all_solid(bodies.1) {
            // (What is left of a body without a mesh mostly has one.)
            bodies = clip_for_offsets(backend, bodies.0, self.axis, &known, bodies.1);
            meshes = meshes_of(backend, bodies);
        }
        let way = self.walk_as(backend, (bodies, meshes), boxes, &known, (most, ever));
        let _ = backend.arena_truncate(mark);
        Some(way)
    }

    /// [`Self::walk`] over the samples `known` with the `bodies` that stand for the two, and their meshes.
    fn walk_as(
        &self,
        backend: &mut impl GeometryBackend,
        (bodies, meshes): ((Handle, Handle), Option<(MeshInstance, MeshInstance)>),
        boxes: Option<(BBox, BBox)>,
        known: &[f64],
        (most, ever): (impl Fn(f64) -> f64, f64),
    ) -> Walk {
        let axis = self.axis;
        let too_much = |v: f64| decide_overlap(v, ever) == Status::Fail;
        let mut proofs = MESH_PROOF_ATTEMPTS;
        let mut there = |backend: &mut _, at: f64, most: f64| {
            let apart = |(a, b): &(BBox, BBox)| box_separation(&shifted_box(a, axis, at), b);
            if boxes.as_ref().and_then(apart).is_some() {
                return There::Nothing;
            }
            if let Some((mi, si)) = meshes.as_ref().filter(|_| crate::collide::enabled()) {
                return match quick(mi, si, axis, at) {
                    Quick::Done(v) if is_clear(v) => There::Nothing,
                    Quick::Deep(_) if most.is_finite() && proofs > 0 => {
                        proofs -= 1;
                        match proves(mi, si, axis, at, most) {
                            true => There::TooMuch,
                            false => There::Something,
                        }
                    }
                    _ => There::Something,
                };
            }
            match self.shared_at(backend, bodies, at) {
                Some(v) if decide_overlap(v, NOTHING) == Status::Pass => There::Nothing,
                Some(v) if decide_overlap(v, most) == Status::Fail => There::TooMuch,
                _ => There::Something,
            }
        };
        let mut way = Walk {
            on: Vec::new(),
            apart: None,
            found: Status::Pass,
        };
        // The samples up to where they are apart.
        for &at in known {
            let most = most(at);
            match there(backend, at, most) {
                There::Nothing => {
                    way.apart = Some(at);
                    break;
                }
                There::Something => way.on.push((at, most, None)),
                There::TooMuch => {
                    way.found = Status::Fail;
                    return way;
                }
            }
        }
        if way.on.is_empty() {
            return way;
        }
        // Between them: where that bends, and without a mesh only what the boxes and the distance clear.
        let poses: Vec<f64> = way.on.iter().map(|p| p.0).chain(way.apart).collect();
        let mut looked: Vec<Shared> = Vec::new();
        match &meshes {
            Some((mi, si)) => match bends((mi, si), axis, &poses) {
                Some(more) => {
                    let more = more.into_iter().map(|at| (at, f64::INFINITY, None));
                    way.on.extend(more);
                    way.on.sort_by(|a, b| a.0.total_cmp(&b.0));
                }
                None => way.found = Status::Indeterminate,
            },
            None => {
                let open = poses.windows(2).map(|w| (w[0], w[1])).collect();
                // (What is there may be what was there before: that is told when all are measured.)
                let look = |backend: &mut _, at| {
                    let v = self.shared_at(backend, bodies, at);
                    looked.push((at, f64::INFINITY, v));
                    match v.is_some_and(too_much) {
                        true => Status::Fail,
                        false => Status::Indeterminate,
                    }
                };
                way.found = self.without_a_mesh(backend, boxes, open, NOTHING, look);
                if way.found == Status::Fail {
                    return way;
                }
            }
        }
        if !self.may_ask(way.on.len()) {
            way.found = Status::Indeterminate;
            return way;
        }
        let offsets: Vec<f64> = way.on.iter().map(|p| p.0).collect();
        let (moving, still) = clip_for_offsets(backend, bodies.0, axis, &offsets, bodies.1);
        let queries: Vec<_> = offset_queries(moving, axis, &offsets, still).collect();
        // (No answer is read after one with more than they may ever share.)
        let answers =
            backend.pair_queries_until(&queries, &|a| a.first.as_ref().is_ok_and(|&v| too_much(v)));
        for (pose, answer) in way.on.iter_mut().zip(&answers) {
            pose.2 = answer.as_ref().and_then(|a| a.first.as_ref().ok().copied());
        }
        way.on.extend(looked);
        way.on.sort_by(|a, b| a.0.total_cmp(&b.0));
        way
    }
}

fn meshes_of(
    backend: &mut impl GeometryBackend,
    (moving, still): (Handle, Handle),
) -> Option<(MeshInstance, MeshInstance)> {
    (backend.collision_mesh(moving)).zip(backend.collision_mesh(still))
}
