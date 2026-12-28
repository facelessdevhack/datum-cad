//! What two bodies may share on a way, and how they leave a place they share something at.
//!
//! What counts as nothing is [`NOTHING`], whatever moves and whatever stands there: a thin wall shares
//! little with a thin pin, and a hole that is a little too shallow little with the tip of a bolt. Two
//! parts that touch share more than that, though: a film of a few micrometres, a press fit. So that goes
//! by GROWTH. What the two share where the way starts may stay shared until they are apart, and no more
//! than nothing comes to the least they shared so far. Once they are apart nothing is excused any more.
//!
//! A sweep is judged as if nothing were shared at its start first. Only one that finds something is
//! asked for what that is ([`leave`] on the meshes, [`Swept::leave`] by the kernel).

use super::between::{bends, shared, Swept};
use super::{
    box_separation, clip_for_offsets, decide_overlap, offset_queries, shifted_box, worst,
    LocatedGeom, MESH_PROOF_ATTEMPTS, MESH_PROVE_AT_ONCE_MM, MOTION_CLEARANCE_ALLOWANCE as NOTHING,
};
use crate::assembly::Transform;
use crate::assembly_collision::PRESS_FIT_ALLOWANCE;
use crate::collide::MeshInstance;
use crate::discharge::Status;
use crate::geom::{GeometryBackend, Handle};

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

    /// The most (mm³) they may share at a sample after it, however much it was before.
    fn at_a_sample(self) -> f64 {
        match self {
            Shares::Seat => PRESS_FIT_ALLOWANCE,
            Shares::AtMost(_) | Shares::Contact => f64::INFINITY,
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

/// The way out of a place two bodies share something at, on their meshes ([`leave`]).
pub(super) enum Leaving {
    /// They share more than they may.
    Blocked,
    /// The poses [`grows`] has to look at.
    Out {
        /// In their order, the start first, each with the most (mm³) they may share there at all.
        on: Vec<(f64, f64)>,
        /// Where they are apart, or as good as: from there on nothing is excused.
        apart: Option<f64>,
        /// A bound of the work was reached.
        unsure: bool,
    },
}

/// The way of `moving` along `axis` out of a place it shares something with `still` at, on their
/// meshes. `None` when they share nothing there. `known`: its samples from the start (0) on; `is_apart`: whether
/// the boxes of the two are; `across`: [`Shares::at_the_start`].
pub(super) fn leave(
    (moving, still): (&MeshInstance, &MeshInstance),
    axis: [f64; 3],
    known: &[f64],
    is_apart: impl Fn(f64) -> bool,
    shares: Shares,
    across: impl FnOnce() -> f64,
) -> Option<Leaving> {
    use crate::collide::{judge, judge_quick, Quick, Verdict};
    let posed = |at: f64| {
        let [x, y, z] = axis.map(|a| a * at);
        moving.moved(&Transform::translation(x, y, z))
    };
    if known.first() != Some(&0.0) || is_apart(0.0) {
        return None;
    }
    let clear = |q: &Quick| matches!(q, Quick::Done(Verdict::Apart(_) | Verdict::Touch));
    let quick = |at: f64| judge_quick(&posed(at), still, NOTHING, 1.0);
    let start = quick(0.0);
    if clear(&start) {
        return None;
    }
    let at_most = shares.at_the_start(across);
    let proven = |at: f64| {
        let most = match at == 0.0 {
            true => at_most,
            false => shares.at_a_sample().min(at_most + NOTHING),
        };
        most.is_finite() && judge(&posed(at), still, most, 1.0) == Verdict::Collide
    };
    // (Deep in something: proven at once. The deepest of the others at the end.)
    let mut proofs = MESH_PROOF_ATTEMPTS;
    let mut deep: Vec<(f64, f64)> = Vec::new();
    let mut on: Vec<(f64, f64)> = Vec::new();
    let mut apart = None;
    for &at in known {
        let there = match at == 0.0 {
            true => start,
            false if is_apart(at) => {
                apart = Some(at);
                break;
            }
            false => quick(at),
        };
        if clear(&there) {
            apart = Some(at);
            break;
        }
        match there {
            Quick::Deep(depth) if depth > MESH_PROVE_AT_ONCE_MM && proofs > 0 => {
                proofs -= 1;
                if proven(at) {
                    return Some(Leaving::Blocked);
                }
            }
            Quick::Deep(depth) => deep.push((depth, at)),
            Quick::Done(_) => {}
        }
        let most = match at == 0.0 {
            true => at_most,
            false => shares.at_a_sample(),
        };
        on.push((at, most));
    }
    deep.sort_by(|a, b| b.0.total_cmp(&a.0));
    if deep.iter().take(proofs).any(|&(_, at)| proven(at)) {
        return Some(Leaving::Blocked);
    }
    let poses: Vec<f64> = on.iter().map(|p| p.0).chain(apart).collect();
    let bends = bends((moving, still), axis, &poses);
    let unsure = bends.is_none();
    on.extend(bends.into_iter().flatten().map(|at| (at, f64::INFINITY)));
    on.sort_by(|a, b| a.0.total_cmp(&b.0));
    Some(Leaving::Out { on, apart, unsure })
}

/// Whether two bodies share more than they may on the way out of their place, `on` it from its start on
/// ([`Leaving::Out`]): there more than a contact, or later more than nothing beyond the least they shared
/// before (`Fail`).
pub(super) fn grows(
    backend: &mut impl GeometryBackend,
    (moving, still): (Handle, Handle),
    axis: [f64; 3],
    on: &[(f64, f64)],
) -> Status {
    let Some(&(_, at_most)) = on.first() else {
        return Status::Pass;
    };
    let offsets: Vec<f64> = on.iter().map(|p| p.0).collect();
    let mark = backend.arena_mark();
    let (moving, still) = clip_for_offsets(backend, moving, axis, &offsets, still);
    let queries: Vec<_> = offset_queries(moving, axis, &offsets, still).collect();
    // (More than that is a collision, whatever came before.)
    let too_much = |v: f64| decide_overlap(v, at_most + NOTHING) == Status::Fail;
    let answers =
        backend.pair_queries_until(&queries, &|a| a.first.as_ref().is_ok_and(|&v| too_much(v)));
    let _ = backend.arena_truncate(mark);
    let volumes = answers
        .iter()
        .map(|a| a.as_ref()?.first.as_ref().ok().copied());
    growth(on.iter().zip(volumes).map(|(&(_, most), v)| (most, v)))
}

/// The verdict of [`grows`] on what the two share (mm³; `None`: not measured) at the poses in their order,
/// each with the most they may share there.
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

/// The verdict of one sweep by the kernel. `strictly` judges it as if the two shared nothing where it
/// starts; what they share there may stay, on the way out of there ([`Swept::leave`]).
pub(super) fn out_of_the_place<B: GeometryBackend>(
    backend: &mut B,
    swept: Swept,
    strictly: impl Fn(&mut B, &Swept) -> Status,
) -> Status {
    let found = strictly(backend, &swept);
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
                ..swept
            };
            worst(out, strictly(backend, &rest))
        }
    }
}

impl Swept {
    /// The way out of a place the two share something at, by the kernel: the verdict up to where they are
    /// apart, or as good as, and that pose. `None` when they share nothing at the start of it.
    pub(super) fn leave(
        &self,
        backend: &mut impl GeometryBackend,
    ) -> Option<(Status, Option<f64>)> {
        let (axis, bodies) = (self.axis, (self.moving.0, self.still.0));
        let boxes = self.boxes(backend);
        let known = self.known(&boxes);
        if known.first() != Some(&0.0) {
            return None;
        }
        let is_apart = |at: f64| {
            boxes.is_some_and(|(a, b)| box_separation(&shifted_box(&a, axis, at), &b).is_some())
        };
        let nothing =
            |v: Option<f64>| v.is_some_and(|v| decide_overlap(v, NOTHING) == Status::Pass);
        let start = shared(backend, bodies, axis, 0.0);
        if nothing(start) {
            return None;
        }
        let across = match backend.collision_mesh(bodies.0) {
            Some(mesh) => mesh.across(axis),
            None => mean_section(backend, bodies.0, axis),
        };
        let mut seen = vec![(0.0, self.shares.at_the_start(|| across), start)];
        let mut apart = None;
        let judged =
            |seen: &[(f64, f64, Option<f64>)]| growth(seen.iter().map(|&(_, most, v)| (most, v)));
        for &at in &known[1..] {
            if judged(&seen) == Status::Fail {
                return Some((Status::Fail, None));
            }
            let there = (!is_apart(at)).then(|| shared(backend, bodies, axis, at));
            if there.is_none_or(nothing) {
                apart = Some(at);
                break;
            }
            seen.push((at, self.shares.at_a_sample(), there.flatten()));
        }
        // Between them: all that bends, and without a mesh only what the boxes clear.
        let poses: Vec<f64> = seen.iter().map(|p| p.0).chain(apart).collect();
        let meshes = (backend.collision_mesh(bodies.0)).zip(backend.collision_mesh(bodies.1));
        let mut found = Status::Pass;
        match &meshes {
            Some((mi, si)) => match bends((mi, si), axis, &poses) {
                Some(more) => {
                    for at in more {
                        seen.push((at, f64::INFINITY, shared(backend, bodies, axis, at)));
                    }
                    seen.sort_by(|a, b| a.0.total_cmp(&b.0));
                }
                None => found = Status::Indeterminate,
            },
            None => {
                let most = seen.iter().filter_map(|p| p.2).fold(0.0, f64::max) + NOTHING;
                let open = poses.windows(2).map(|w| (w[0], w[1])).collect();
                let look = |backend: &mut _, at: f64| {
                    shared(backend, bodies, axis, at)
                        .map_or(Status::Indeterminate, |v| decide_overlap(v, most))
                };
                found = self.without_a_mesh(backend, boxes, open, NOTHING, look);
            }
        }
        Some((worst(found, judged(&seen)), apart))
    }
}
