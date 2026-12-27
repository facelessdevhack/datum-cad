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
//! A coaxial seat is excused where it is, not on the way out of it: what the two share there (a press
//! fit) may stay shared until they are apart, but it does not grow ([`grows`]).

use super::pieces::{common, volume};
use super::{
    box_union, decide_overlap, sample_offset, shifted_box, sweep_window, translate_sample,
    trusted_box, worst, SWEEP_CLEAR_EPS,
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

/// What was seen on the way out of an excused seat ([`grows`]).
#[derive(Default)]
struct OutOfTheSeat {
    /// Where the two may share more than the allowance.
    peaks: Vec<f64>,
    /// Where they share less than on the line through the poses beside it, or no more than allowed.
    lows: Vec<f64>,
}

impl OutOfTheSeat {
    fn saw(&mut self, at: f64, there: Status) {
        match there {
            Status::Pass => self.lows.push(at),
            _ => self.peaks.push(at),
        }
    }

    /// The poses [`grows`] has to look at, in their order: none without a peak.
    fn poses(mut self) -> Vec<f64> {
        if !self.peaks.is_empty() {
            self.peaks.append(&mut self.lows);
            self.peaks.sort_by(f64::total_cmp);
        }
        self.peaks
    }
}

/// `Fail` when `look`, which judges the moving body `at` so many mm of its way, finds a collision
/// where the meshes have the two bodies meet within `open`; its ends are looked at already.
/// `Indeterminate` when one of the bounds of the work is reached.
///
/// Out of an `excused` seat (`look` is told so) what is there is judged by [`grows`]: at the poses given
/// back.
pub(super) fn look_between(
    (moving, still): (&MeshInstance, &MeshInstance),
    axis: [f64; 3],
    open: &[(f64, f64)],
    (allowance, excused): (f64, bool),
    mut look: impl FnMut(f64, bool) -> Status,
) -> (Status, Vec<f64>) {
    let (mut work, mut looks) = (MAX_WORK, 0);
    let mut found = Status::Pass;
    let mut seen = OutOfTheSeat::default();
    for &stretch in open {
        let from_the_seat = excused && stretch.0 == 0.0;
        let Some(shared) = Between::read(moving, still, axis, stretch, &mut work) else {
            return (Status::Indeterminate, seen.poses());
        };
        let mut parts = vec![(0, shared.last())];
        while let Some((i, j)) = parts.pop() {
            let (mut k, more) = shared.most(i, j);
            if more > MORE * allowance {
                looks += 1;
                if looks > MAX_LOOKS {
                    return (Status::Indeterminate, seen.poses());
                }
                let there = look(shared.at(k), from_the_seat);
                match from_the_seat {
                    true => seen.saw(shared.at(k), there),
                    false => found = worst(found, there),
                }
                if found == Status::Fail {
                    return (found, Vec::new());
                }
            } else {
                let less;
                (k, less) = shared.least(i, j);
                if !from_the_seat || less <= MORE * allowance {
                    continue;
                }
                seen.lows.push(shared.at(k));
            }
            parts.extend([(k, j), (i, k)]);
        }
    }
    (found, seen.poses())
}

/// The common volume (mm³) of `still` and of `moving` carried `at` mm along `axis`.
fn shared(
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

/// Whether two bodies with an excused seat share more than the allowance beyond what they shared
/// before, at one of the poses `on` their way out, in the order of that (`Fail`).
pub(super) fn grows(
    backend: &mut impl GeometryBackend,
    bodies: (Handle, Handle),
    axis: [f64; 3],
    on: &[f64],
    allowance: f64,
) -> Status {
    let mut found = Status::Pass;
    if on.is_empty() {
        return found;
    }
    let mut least = f64::INFINITY;
    for &at in [0.0].iter().chain(on) {
        found = worst(
            found,
            match shared(backend, bodies, axis, at) {
                Some(v) => {
                    least = least.min(v);
                    decide_overlap(v - least, allowance)
                }
                None => Status::Indeterminate,
            },
        );
        if found == Status::Fail {
            break;
        }
    }
    found
}

/// One straight sweep that is clear at all its samples: the bodies, each with its box, the way, the
/// stretches of it the bodies are known to be apart on, and whether their seat is excused.
pub(super) struct Swept {
    pub moving: (Handle, Option<BBox>),
    pub still: (Handle, Option<BBox>),
    pub axis: [f64; 3],
    pub travel: f64,
    pub samples: usize,
    pub apart: Vec<(f64, f64)>,
    pub excused: bool,
    pub allowance: f64,
}

impl Swept {
    /// Between the samples, by the kernel: for bodies the sweep did not judge on their meshes.
    pub(super) fn between(self, backend: &mut impl GeometryBackend) -> Status {
        let ((moving, mbox), (still, sbox)) = (self.moving, self.still);
        let (axis, allowance) = (self.axis, self.allowance);
        let bodies = (moving, still);
        let mut boxed = |b: Option<BBox>, h: Handle| {
            b.or_else(|| backend.measure_bbox(h).ok().and_then(|b| trusted_box(&b)))
        };
        let boxes = boxed(mbox, moving).zip(boxed(sbox, still));
        // (Without the boxes: all of the way.)
        let window = match &boxes {
            Some((a, b)) => sweep_window(a, b, axis, self.travel, self.samples),
            None => Some(0..self.samples),
        };
        let Some(window) = window else {
            return Status::Pass;
        };
        let meshes = (backend.collision_mesh(moving)).zip(backend.collision_mesh(still));
        let known: Vec<f64> = (window.rev())
            .map(|s| sample_offset(self.travel, self.samples, s))
            .collect();
        let mut open = open_stretches(&known, self.apart);
        let look = |backend: &mut _, at: f64| {
            shared(backend, bodies, axis, at)
                .map_or(Status::Indeterminate, |v| decide_overlap(v, allowance))
        };
        let (found, on) = match &meshes {
            Some((mi, si)) => {
                let look = |at, _| look(backend, at);
                look_between((mi, si), axis, &open, (allowance, self.excused), look)
            }
            None => {
                // (They share no more than their boxes do.)
                open.retain(|&(lo, hi)| {
                    boxes.is_none_or(|(a, b)| {
                        let ends = [shifted_box(&a, axis, lo), shifted_box(&a, axis, hi)];
                        let there = common(&box_union(&ends, &[0, 1]), &b, 0.0);
                        decide_overlap(volume(&there), allowance) != Status::Pass
                    })
                });
                let gap = |backend: &mut _, at| gap_at(backend, bodies, axis, at);
                past_what_has_no_mesh(backend, open, self.excused, gap, look)
            }
        };
        worst(found, grows(backend, bodies, axis, &on, allowance))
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
/// collision where they do not. Out of an `excused` seat: as [`look_between`].
fn past_what_has_no_mesh<B>(
    backend: &mut B,
    open: Vec<(f64, f64)>,
    excused: bool,
    gap: impl Fn(&mut B, f64) -> Option<f64>,
    look: impl Fn(&mut B, f64) -> Status,
) -> (Status, Vec<f64>) {
    let mut found = Status::Pass;
    let mut seen = OutOfTheSeat::default();
    // (All of the way first, then closer. Once apart the two are out of their seat.)
    let seated = |lo: f64| excused && lo == 0.0;
    let mut open: VecDeque<_> = (open.into_iter())
        .map(|(lo, hi)| (lo, hi, seated(lo)))
        .collect();
    let mut looks = 0;
    while let Some((lo, hi, from_the_seat)) = open.pop_front() {
        looks += 1;
        if looks > MAX_LOOKS {
            found = Status::Indeterminate;
            break;
        }
        let at = 0.5 * (lo + hi);
        if let Some(d) = gap(backend, at).filter(|&d| d > SWEEP_CLEAR_EPS) {
            let left = [(lo, at - d, from_the_seat), (at + d, hi, false)];
            open.extend(left.iter().filter(|(a, b, _)| b - a > SWEEP_CLEAR_EPS));
            continue;
        }
        let there = look(backend, at);
        found = Status::Indeterminate;
        match from_the_seat {
            true => seen.saw(at, there),
            false if there == Status::Fail => return (there, Vec::new()),
            false => {}
        }
        if hi - lo > THIN_MM {
            open.extend([(lo, at, from_the_seat), (at, hi, from_the_seat)]);
        }
    }
    (found, seen.poses())
}
