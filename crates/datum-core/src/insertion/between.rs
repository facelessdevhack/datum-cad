//! A straight way without gaps: what happens BETWEEN the samples of a sweep.
//!
//! The samples of a sweep lie up to [`super::MAX_SAMPLE_STEP_MM`] apart, and a thin part passes a thin
//! wall between two of them. So a sweep that is clear at its samples looks where else the two bodies
//! can meet. Apart by `d` they stay apart for `d` mm each way. For the rest the meshes tell where
//! between two poses the bodies share more than at them ([`crate::collide::Between`]: what the faces of
//! the moving one sweep of the other), and there the sweep takes one more sample, judged like every
//! other, until nothing is left that would matter. So its samples lie as close as the thinnest wall
//! needs, and a part that slides on its seat costs none. Without a mesh only the distance clears a
//! stretch, or the boxes of the two where these share too little to matter (a ring that slides on a
//! lid): what slides along the other body in any other way is INDETERMINATE.
//!
//! What the two may share there ([`Shares`]), and how they leave a place they share something at, is told
//! in [`super::shares`].

use super::pieces::{common, volume};
use super::{
    box_union, decide_overlap, sample_offset, shifted_box, sweep_window, translate_sample,
    trusted_box, worst, Shares, MOTION_CLEARANCE_ALLOWANCE as NOTHING, SWEEP_CLEAR_EPS,
};
use crate::collide::{Between, MeshInstance};
use crate::discharge::Status;
use crate::geom::{BBox, GeometryBackend, Handle};
use std::collections::VecDeque;

/// Up to this part of the allowance the bodies may share more between two samples than the line
/// through them says: the meshes of two round faces that slide in each other differ by about that.
const MORE: f64 = 0.1;

/// Two bodies without a mesh that touch are looked at this close (mm), for a collision: thinner than
/// what a printer makes. That finds one, and never proves that there is none.
const THIN_MM: f64 = 0.25;

/// The most samples one sweep takes beside its own.
const MAX_LOOKS: usize = 256;

/// The most boxes and triangles of the two meshes one sweep looks at for them.
const MAX_WORK: usize = 50_000_000;

/// What is left of the way between the sorted poses `known` when the stretches `apart` are clear.
pub(super) fn open_stretches(known: &[f64], mut apart: Vec<(f64, f64)>) -> Vec<(f64, f64)> {
    apart.sort_by(|a, b| a.0.total_cmp(&b.0));
    let mut open = Vec::new();
    for ends in known.windows(2) {
        let (mut lo, hi) = (ends[0], ends[1]);
        for &(from, to) in &apart {
            if to <= lo || from >= hi {
                continue;
            }
            if from > lo {
                open.push((lo, from));
            }
            lo = to;
        }
        if lo < hi {
            open.push((lo, hi));
        }
    }
    open
}

/// `Fail` when `look`, which judges the moving body so many mm of its way, finds a collision where the
/// meshes have the two bodies meet within `open`; its ends are looked at already, but for the excused seat
/// `from` which the way comes. `Indeterminate` when one of the bounds of the work is reached.
pub(super) fn look_between(
    (moving, still): (&MeshInstance, &MeshInstance),
    axis: [f64; 3],
    open: &[(f64, f64)],
    (allowance, from): (f64, Option<f64>),
    mut look: impl FnMut(f64) -> Status,
) -> Status {
    let (mut work, mut looks) = (MAX_WORK, 0);
    let mut found = Status::Pass;
    for &stretch in open {
        let Some(shared) = Between::read(moving, still, axis, stretch, &mut work) else {
            return Status::Indeterminate;
        };
        let mut parts = vec![(0, shared.last())];
        while let Some((i, j)) = parts.pop() {
            let (mut k, more) = shared.most(i, j);
            if more > MORE * allowance {
                looks += 1;
                if looks > MAX_LOOKS {
                    return Status::Indeterminate;
                }
                found = worst(found, look(shared.at(k)));
                if found == Status::Fail {
                    return found;
                }
            } else {
                // (What the seat shares hides what comes after it, seen from the line.)
                let less;
                (k, less) = shared.least(i, j);
                if from != Some(stretch.0) || less <= MORE * allowance {
                    continue;
                }
            }
            parts.extend([(k, j), (i, k)]);
        }
    }
    found
}

/// Where between the sorted poses `known` the two share more or less than on the line through them.
/// `None` when one of the bounds of the work is reached.
pub(super) fn bends(
    (moving, still): (&MeshInstance, &MeshInstance),
    axis: [f64; 3],
    known: &[f64],
) -> Option<Vec<f64>> {
    let mut work = MAX_WORK;
    let mut found = Vec::new();
    for ends in known.windows(2) {
        let shared = Between::read(moving, still, axis, (ends[0], ends[1]), &mut work)?;
        let mut parts = vec![(0, shared.last())];
        while let Some((i, j)) = parts.pop() {
            let ((k, more), (low, less)) = (shared.most(i, j), shared.least(i, j));
            let (k, off) = if more >= less { (k, more) } else { (low, less) };
            if off > MORE * NOTHING {
                if found.len() == MAX_LOOKS {
                    return None;
                }
                found.push(shared.at(k));
                parts.extend([(k, j), (i, k)]);
            }
        }
    }
    Some(found)
}

/// The common volume (mm³) of `still` and of `moving` carried `at` mm along `axis`.
pub(super) fn shared(
    backend: &mut impl GeometryBackend,
    (moving, still): (Handle, Handle),
    axis: [f64; 3],
    at: f64,
) -> Option<f64> {
    let mark = backend.arena_mark();
    let shared = (translate_sample(backend, moving, axis, at).ok())
        .and_then(|there| backend.common_volume(there, still).ok());
    let _ = backend.arena_truncate(mark);
    shared
}

/// A straight stretch of a way: its direction, and how long it is (mm).
pub(super) type Straight = ([f64; 3], f64);

/// One straight sweep judged by the kernel: the bodies, each with its box, the way, and what they may
/// share on it.
#[derive(Clone, Copy)]
pub(super) struct Swept<'a> {
    pub moving: (Handle, Option<BBox>),
    pub still: (Handle, Option<BBox>),
    pub axis: [f64; 3],
    pub travel: f64,
    pub samples: usize,
    pub shares: Shares,
    /// Only the way from here on is judged, and not the pose itself.
    pub from: Option<f64>,
    /// The stretches on which it came here from its place: they are one way with this one.
    pub came: &'a [Straight],
    /// Whether the kernel may be asked for so many more volumes and distances (`None`: for all).
    pub ask: Option<&'a dyn Fn(usize) -> bool>,
}

impl Swept<'_> {
    /// Whether the kernel may be asked for `n` more volumes and distances.
    pub(super) fn may_ask(&self, n: usize) -> bool {
        self.ask.is_none_or(|ask| ask(n))
    }

    /// [`shared`] of the two `bodies` that stand for the ones of this sweep.
    pub(super) fn shared_at(
        &self,
        backend: &mut impl GeometryBackend,
        bodies: (Handle, Handle),
        at: f64,
    ) -> Option<f64> {
        (self.may_ask(1)).then(|| shared(backend, bodies, self.axis, at))?
    }

    /// The boxes of the two bodies, measured where they are not known.
    pub(super) fn boxes(&self, backend: &mut impl GeometryBackend) -> Option<(BBox, BBox)> {
        let mut boxed = |(h, b): (Handle, Option<BBox>)| {
            b.or_else(|| backend.measure_bbox(h).ok().and_then(|b| trusted_box(&b)))
        };
        boxed(self.moving).zip(boxed(self.still))
    }

    /// The samples that are judged, from the start on, where the `boxes` (without them: all) come near.
    pub(super) fn known(&self, boxes: &Option<(BBox, BBox)>) -> Vec<f64> {
        let window = match boxes {
            Some((a, b)) => sweep_window(a, b, self.axis, self.travel, self.samples),
            None => Some(0..self.samples),
        };
        (window.into_iter().flatten().rev())
            .map(|s| sample_offset(self.travel, self.samples, s))
            .filter(|&at| self.from.is_none_or(|from| at >= from))
            .collect()
    }

    /// Between the samples, which are all clear, but on the stretches the two are known to be `apart` on:
    /// for bodies the sweep did not judge on their meshes.
    pub(super) fn between(
        &self,
        backend: &mut impl GeometryBackend,
        apart: Vec<(f64, f64)>,
    ) -> Status {
        let (axis, allowance) = (self.axis, self.shares.nothing());
        let bodies = (self.moving.0, self.still.0);
        let boxes = self.boxes(backend);
        let open = open_stretches(&self.known(&boxes), apart);
        if open.is_empty() {
            return Status::Pass;
        }
        let look = |backend: &mut _, at: f64| {
            self.shared_at(backend, bodies, at)
                .map_or(Status::Indeterminate, |v| decide_overlap(v, allowance))
        };
        let meshes = (backend.collision_mesh(bodies.0)).zip(backend.collision_mesh(bodies.1));
        match &meshes {
            Some((mi, si)) => {
                let look = |at| look(backend, at);
                look_between((mi, si), axis, &open, (allowance, self.from), look)
            }
            None => self.without_a_mesh(backend, boxes, open, allowance, look),
        }
    }

    /// `Pass` when the boxes of the two, which they share no more than, or the distance between them
    /// clear the stretches `open`; `Fail` when `look` finds a collision where they do not.
    pub(super) fn without_a_mesh<B: GeometryBackend>(
        &self,
        backend: &mut B,
        boxes: Option<(BBox, BBox)>,
        mut open: Vec<(f64, f64)>,
        allowance: f64,
        look: impl FnMut(&mut B, f64) -> Status,
    ) -> Status {
        let (axis, bodies) = (self.axis, (self.moving.0, self.still.0));
        open.retain(|&(lo, hi)| {
            boxes.is_none_or(|(a, b)| {
                let ends = [shifted_box(&a, axis, lo), shifted_box(&a, axis, hi)];
                let there = common(&box_union(&ends, &[0, 1]), &b, 0.0);
                decide_overlap(volume(&there), allowance) != Status::Pass
            })
        });
        let gap = |backend: &mut _, at| match self.may_ask(1) {
            true => gap_at(backend, bodies, axis, at),
            false => None,
        };
        past_what_has_no_mesh(backend, open, gap, look)
    }
}

/// How far (mm) `still` is from `moving` carried `at` mm along `axis`. `None`: not measured.
fn gap_at(
    backend: &mut impl GeometryBackend,
    (moving, still): (Handle, Handle),
    axis: [f64; 3],
    at: f64,
) -> Option<f64> {
    let mark = backend.arena_mark();
    let gap = (translate_sample(backend, moving, axis, at).ok())
        .and_then(|there| backend.measured_separation(there, still).ok());
    let _ = backend.arena_truncate(mark);
    gap
}

/// `Pass` when the distances (`gap`) clear every one of the stretches `open`; `Fail` when `look` finds a
/// collision where they do not.
fn past_what_has_no_mesh<B>(
    backend: &mut B,
    open: Vec<(f64, f64)>,
    gap: impl Fn(&mut B, f64) -> Option<f64>,
    mut look: impl FnMut(&mut B, f64) -> Status,
) -> Status {
    let mut found = Status::Pass;
    // (All of the way first, then closer.)
    let mut open: VecDeque<_> = open.into();
    let mut looks = 0;
    while let Some((lo, hi)) = open.pop_front() {
        looks += 1;
        if looks > MAX_LOOKS {
            return Status::Indeterminate;
        }
        let at = 0.5 * (lo + hi);
        if let Some(d) = gap(backend, at).filter(|&d| d > SWEEP_CLEAR_EPS) {
            let left = [(lo, at - d), (at + d, hi)];
            open.extend(left.iter().filter(|(a, b)| b - a > SWEEP_CLEAR_EPS));
            continue;
        }
        let there = look(backend, at);
        found = Status::Indeterminate;
        if there == Status::Fail {
            return there;
        }
        if hi - lo > THIN_MM {
            open.extend([(lo, at), (at, hi)]);
        }
    }
    found
}
