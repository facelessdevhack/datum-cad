//! What two bodies may share on a way, and how they leave a place they share something at.
//!
//! What counts as nothing is [`NOTHING`], whatever moves and whatever stands there: a thin wall shares
//! little with a thin pin, and a hole that is a little too shallow little with the tip of a bolt. Two
//! parts that touch share more than that, though: a film of a few micrometres, a press fit. So that goes
//! by GROWTH. What the two share where the way starts may stay shared until they are apart, and no more
//! than nothing comes to the least they shared so far. Once they are apart nothing is excused any more.
//!
//! A sweep is judged as if nothing were shared at its start first. Only one that finds something looks
//! at what that is, from the start on ([`out_of_the_place`]).

use super::between::{bends, shared, Swept};
use super::{
    box_separation, clip_for_offsets, decide_overlap, offset_queries, shifted_box, worst,
    LocatedGeom, MESH_PROOF_ATTEMPTS, MOTION_CLEARANCE_ALLOWANCE as NOTHING,
};
use crate::assembly::Transform;
use crate::assembly_collision::PRESS_FIT_ALLOWANCE;
use crate::collide::{judge, judge_quick, MeshInstance, Quick, Verdict};
use crate::discharge::Status;
use crate::geom::{BBox, GeometryBackend, Handle};

/// How thick (mm) what two touching parts share may be, spread over the whole cross-section of the one
/// that moves. The parts of real machines that touch share up to 0.0015 of it.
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
}

impl Shares {
    /// A bolt and all that is put in with it: nothing, wherever it is.
    pub(super) const HARDWARE: Shares = Shares::AtMost(NOTHING);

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
        }
    }

    /// The most (mm³) they may share at a sample after it, however much it was before; `start`: at that.
    fn at_a_sample(self, start: f64) -> f64 {
        match self {
            Shares::Seat => PRESS_FIT_ALLOWANCE,
            Shares::AtMost(_) | Shares::Contact => start + NOTHING,
        }
    }

    /// To compare and to sort by.
    pub(super) fn key(self) -> (u8, u64) {
        match self {
            Shares::AtMost(allowance) => (0, allowance.to_bits()),
            Shares::Contact => (1, 0),
            Shares::Seat => (2, 0),
        }
    }
}

impl LocatedGeom<'_> {
    /// What the body `m` may share with `o` on its way out of its place. (A bolt has no contact, whichever
    /// of the two moves.)
    pub(super) fn shares(&self, m: usize, o: usize) -> Shares {
        match self.is_hardware(m, o) {
            true => Shares::HARDWARE,
            false => Shares::of_parts(self.coax.contains(m, o)),
        }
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

/// The verdict on what two bodies share (mm³; `None`: not measured) on the way out of their place, at the
/// poses in their order, the start first, each with the most they may share there at all: more than that, or
/// more than nothing beyond the least they shared before, is a collision.
fn growth(shared: impl Iterator<Item = (f64, Option<f64>)>) -> Status {
    let mut found = Status::Pass;
    let mut least = f64::INFINITY;
    for (most, v) in shared {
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

impl Swept {
    /// The way out of a place the two share something at: the verdict up to where they are apart, or as good
    /// as, and that pose. `None` when they share nothing where it starts.
    fn leave(&self, backend: &mut impl GeometryBackend) -> Option<(Status, Option<f64>)> {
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
        let out = self.leave_as(backend, (bodies, meshes), boxes, &known);
        let _ = backend.arena_truncate(mark);
        out
    }

    /// [`Self::leave`] with the `bodies` that stand for the two, and their meshes.
    fn leave_as(
        &self,
        backend: &mut impl GeometryBackend,
        (bodies, meshes): ((Handle, Handle), Option<(MeshInstance, MeshInstance)>),
        boxes: Option<(BBox, BBox)>,
        known: &[f64],
    ) -> Option<(Status, Option<f64>)> {
        let axis = self.axis;
        let across = match backend.collision_mesh(self.moving.0) {
            Some(mesh) => mesh.across(axis),
            None => mean_section(backend, self.moving.0, axis),
        };
        let start = self.shares.at_the_start(|| across);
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
            match shared(backend, bodies, axis, at) {
                Some(v) if decide_overlap(v, NOTHING) == Status::Pass => There::Nothing,
                Some(v) if decide_overlap(v, most) == Status::Fail => There::TooMuch,
                _ => There::Something,
            }
        };
        // The samples up to where they are apart, each with the most they may share there.
        let mut on: Vec<(f64, f64)> = Vec::new();
        let mut apart = None;
        for &at in known {
            let most = match at == 0.0 {
                true => start,
                false => self.shares.at_a_sample(start),
            };
            match there(backend, at, most) {
                There::Nothing if at == 0.0 => return None,
                There::Nothing => {
                    apart = Some(at);
                    break;
                }
                There::Something => on.push((at, most)),
                There::TooMuch => return Some((Status::Fail, None)),
            }
        }
        // Between them: where that bends, and without a mesh only what the boxes and the distance clear.
        let poses: Vec<f64> = on.iter().map(|p| p.0).chain(apart).collect();
        let mut found = Status::Pass;
        match &meshes {
            Some((mi, si)) => match bends((mi, si), axis, &poses) {
                Some(more) => {
                    on.extend(more.into_iter().map(|at| (at, f64::INFINITY)));
                    on.sort_by(|a, b| a.0.total_cmp(&b.0));
                }
                None => found = Status::Indeterminate,
            },
            None => {
                let open = poses.windows(2).map(|w| (w[0], w[1])).collect();
                // (What is there may be what was there before.)
                let look = |_: &mut _, _| Status::Indeterminate;
                found = self.without_a_mesh(backend, boxes, open, NOTHING, look);
            }
        }
        let offsets: Vec<f64> = on.iter().map(|p| p.0).collect();
        let (moving, still) = clip_for_offsets(backend, bodies.0, axis, &offsets, bodies.1);
        let queries: Vec<_> = offset_queries(moving, axis, &offsets, still).collect();
        // (No answer is read after one with more than they may ever share.)
        let too_much = |v: f64| decide_overlap(v, start + NOTHING) == Status::Fail;
        let answers =
            backend.pair_queries_until(&queries, &|a| a.first.as_ref().is_ok_and(|&v| too_much(v)));
        let volumes = answers
            .iter()
            .map(|a| a.as_ref()?.first.as_ref().ok().copied());
        let grown = growth(on.iter().zip(volumes).map(|(&(_, most), v)| (most, v)));
        Some((worst(found, grown), apart))
    }
}

fn meshes_of(
    backend: &mut impl GeometryBackend,
    (moving, still): (Handle, Handle),
) -> Option<(MeshInstance, MeshInstance)> {
    (backend.collision_mesh(moving)).zip(backend.collision_mesh(still))
}
