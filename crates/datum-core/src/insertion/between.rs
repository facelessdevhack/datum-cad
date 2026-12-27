//! A straight way without gaps: what happens BETWEEN the samples of a sweep.
//!
//! The samples of a sweep lie up to [`super::MAX_SAMPLE_STEP_MM`] apart, and a thin part passes a thin
//! wall between two of them. So a sweep that is clear at its samples looks where else the two bodies
//! can meet. Apart by `d` they stay apart for `d` mm each way. For the rest the meshes tell where
//! between two poses the bodies share more than at them ([`crate::collide::Between`]: what the faces of
//! the moving one sweep of the other), and there the sweep takes one more sample, judged like every
//! other, until nothing is left that would matter. So its samples lie as close as the thinnest wall
//! needs, and a part that slides on its seat costs none.

use super::{decide_overlap, sample_offset, sweep_window, translate_sample, trusted_box, worst};
use crate::collide::{Between, MeshInstance};
use crate::discharge::Status;
use crate::geom::{BBox, GeometryBackend, Handle};

/// Up to this part of the allowance the bodies may share more between two samples than the line
/// through them says: the meshes of two round faces that slide in each other differ by about that.
const MORE: f64 = 0.1;

/// The distance (mm) between two samples of a body that has no mesh: thinner than what a printer makes.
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

/// `Fail` when `look`, which judges the moving body `at` so many mm of its way, finds a collision
/// where the meshes have the two bodies meet within `open`; its ends are looked at already.
/// `Indeterminate` when one of the bounds of the work is reached.
pub(super) fn look_between(
    (moving, still): (&MeshInstance, &MeshInstance),
    axis: [f64; 3],
    open: &[(f64, f64)],
    allowance: f64,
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
            let (k, more) = shared.most(i, j);
            if more <= MORE * allowance {
                continue;
            }
            looks += 1;
            if looks > MAX_LOOKS {
                return Status::Indeterminate;
            }
            found = worst(found, look(shared.at(k)));
            if found == Status::Fail {
                return found;
            }
            parts.extend([(k, j), (i, k)]);
        }
    }
    found
}

/// One straight sweep that is clear at all its samples: the bodies, each with its box, the way, and
/// whether they may overlap at the seat.
pub(super) struct Swept {
    pub moving: (Handle, Option<BBox>),
    pub still: (Handle, Option<BBox>),
    pub axis: [f64; 3],
    pub travel: f64,
    pub samples: usize,
    pub excused: bool,
    pub allowance: f64,
}

impl Swept {
    /// Between the samples, by the kernel: for bodies the sweep did not judge on their meshes.
    pub(super) fn between(&self, backend: &mut impl GeometryBackend) -> Status {
        let ((moving, mbox), (still, sbox)) = (self.moving, self.still);
        let mut boxed = |b: Option<BBox>, h: Handle| {
            b.or_else(|| backend.measure_bbox(h).ok().and_then(|b| trusted_box(&b)))
        };
        // (Without the boxes: all of the way.)
        let window = match (boxed(mbox, moving), boxed(sbox, still)) {
            (Some(a), Some(b)) => sweep_window(&a, &b, self.axis, self.travel, self.samples),
            _ => Some(0..self.samples),
        };
        let Some(window) = window else {
            return Status::Pass;
        };
        let meshes = (backend.collision_mesh(moving)).zip(backend.collision_mesh(still));
        let known: Vec<f64> = (window.rev())
            .map(|s| sample_offset(self.travel, self.samples, s))
            .filter(|&at| !(at == 0.0 && self.excused))
            .collect();
        let open = open_stretches(&known, Vec::new());
        let mut look = |at: f64| {
            let mark = backend.arena_mark();
            let shared = (translate_sample(backend, moving, self.axis, at).ok())
                .and_then(|there| backend.common_volume(there, still).ok());
            let _ = backend.arena_truncate(mark);
            shared.map_or(Status::Indeterminate, |v| decide_overlap(v, self.allowance))
        };
        if let Some((mi, si)) = &meshes {
            return look_between((mi, si), self.axis, &open, self.allowance, look);
        }
        let mut found = Status::Pass;
        for (lo, hi) in open {
            let steps = ((hi - lo) / THIN_MM).ceil().min(MAX_LOOKS as f64);
            for k in 1..steps as usize {
                found = worst(found, look(lo + (hi - lo) * k as f64 / steps));
                if found == Status::Fail {
                    return found;
                }
            }
        }
        found
    }
}
