//! The settled efforts of a machine over the travel of its drives: what a limit on a force or a
//! torque is judged on. The poses are those the motion check settles (as fine as a part moves by
//! its step), and what bounds an effort between them is its rule too
//! ([`SweepContext::branch_bounded`]).

use super::statics::SweepContext;
use super::{
    corner_travel, drives, held_joints, moved_box, refine, settled_pose, springs, Shown,
    SweepSample,
};
use crate::assembly::{AssemblyGraph, SolveResult, Transform};
use crate::discharge::Status;
use crate::geom::{BBox, GeometryBackend, Handle};
use crate::ir::Design;
use crate::spring_statics::{Equilibrium, FinishedStatics};

/// One emitted machine with its finished statics model.
pub(crate) struct Machine<'a> {
    pub design: &'a Design,
    pub graph: &'a AssemblyGraph,
    pub model: &'a FinishedStatics,
    pub base: &'a SolveResult,
    pub members: &'a [Option<Handle>],
}

/// The machine settled along the range of one drive, the other drives as built.
#[derive(Clone)]
pub(crate) struct EffortSweep {
    drive: usize,
    range: (f64, f64),
    /// The poses that settle, in order, the ends among them.
    pub samples: Vec<(f64, Equilibrium)>,
    /// Which efforts lie, everywhere in the range, between those at its two ends.
    bounded: Bounded,
}

#[derive(Clone, Copy, Debug, PartialEq)]
enum Bounded {
    /// None, that is known.
    Nothing,
    /// That of the drive itself.
    Drive,
    Every,
}

impl EffortSweep {
    /// The two ends, where the effort of drive `of` (`None`: a stop's reaction) lies between those
    /// at the ends everywhere in the range.
    pub(crate) fn ends(&self, of: Option<usize>) -> Option<[&Equilibrium; 2]> {
        let known = match self.bounded {
            Bounded::Nothing => false,
            Bounded::Drive => of == Some(self.drive),
            Bounded::Every => true,
        };
        let (first, last) = self.samples.first().zip(self.samples.last())?;
        known.then_some([&first.1, &last.1])
    }

    /// `rail #0 at 5.000mm`.
    pub(crate) fn place(&self, design: &Design, q: f64) -> String {
        format!(
            "{} at {}",
            self.drive(design),
            Shown::of(design, self.drive).text(q)
        )
    }

    /// `rail #0`.
    pub(crate) fn drive(&self, design: &Design) -> String {
        format!(
            "{} #{}",
            design.mech_joints[self.drive].kind.form(),
            self.drive
        )
    }

    /// `rail #0 from 0.000mm to 5.000mm`.
    pub(crate) fn motion(&self, design: &Design) -> String {
        let shown = Shown::of(design, self.drive);
        let (lo, hi) = self.range;
        let (lo, hi) = (shown.text(lo), shown.text(hi));
        format!("{} from {lo} to {hi}", self.drive(design))
    }
}

/// Up to this many drives are settled in the motion check's fine steps. Of a machine with more
/// each one is settled at the samples a sweep starts from: the work stays bounded, none is left
/// out, and the order of the source does not matter.
const FINE_DRIVES: usize = 8;
/// The settles spent on finding the extreme of an effort between two samples.
const CLOSER: usize = 24;

impl Machine<'_> {
    /// The balance with drive `j` at `q` (the model keeps the settles it has).
    fn settle(&self, j: usize, q: f64) -> Option<Equilibrium> {
        let settled = self.model.settle(self.design, self.graph, &[(j, 0, q)]);
        settled.ok()?
    }

    /// Looks in `sweep` for the pose where `worth` is largest: beside the best sample, closer and
    /// closer. The poses looked at join the samples.
    pub(crate) fn look_closer(
        &self,
        sweep: &mut EffortSweep,
        worth: &dyn Fn(&Equilibrium) -> Option<f64>,
    ) {
        let samples = &sweep.samples;
        let best = (0..samples.len())
            .filter_map(|k| Some((k, worth(&samples[k].1)?)))
            .reduce(|a, b| if b.1 > a.1 { b } else { a });
        let Some((k, _)) = best else { return };
        let q = |k: usize| samples.get(k).map(|s| s.0);
        let (mut lo, mut hi) = (
            k.checked_sub(1).and_then(q).unwrap_or(samples[k].0),
            q(k + 1).unwrap_or(samples[k].0),
        );
        let mut found = Vec::new();
        let mut at = |q: f64| {
            let pose = self.settle(sweep.drive, q)?;
            let v = worth(&pose)?;
            found.push((q, pose));
            Some(v)
        };
        // (Golden section: one new pose a step.)
        const PART: f64 = 0.618_033_988_749_894_9;
        let inner = |lo: f64, hi: f64| (hi - PART * (hi - lo), lo + PART * (hi - lo));
        let (mut a, mut b) = inner(lo, hi);
        let (Some(mut va), Some(mut vb)) = (at(a), at(b)) else {
            return;
        };
        for _ in 0..CLOSER {
            let new = if va >= vb {
                (hi, b, vb) = (b, a, va);
                a = inner(lo, hi).0;
                at(a).map(|v| va = v)
            } else {
                (lo, a, va) = (a, b, vb);
                b = inner(lo, hi).1;
                at(b).map(|v| vb = v)
            };
            if new.is_none() {
                break;
            }
        }
        sweep.samples.extend(found);
        sweep.samples.sort_by(|a, b| a.0.total_cmp(&b.0));
    }

    /// Every drive's sweep.
    pub(crate) fn sweeps(&self, backend: &mut impl GeometryBackend) -> Vec<EffortSweep> {
        let (design, graph) = (self.design, self.graph);
        let mut ranged = drives::ranged_joints(design, graph);
        drives::retain_driven(design, &mut ranged);
        if ranged.is_empty() {
            return Vec::new();
        }
        let base_values = crate::mechanism::joint_values(design, graph, self.base);
        let pose = |o: &[crate::mechanism::CoordOverride]| {
            settled_pose(design, design, graph, self.base, Some(self.model), o)
        };
        let (motions, _) = drives::choose(design, graph, &ranged, &base_values, &pose, usize::MAX);
        let drives: Vec<drives::Drive> = motions.into_iter().flat_map(|(_, d)| d).collect();
        // Every member's box in its own frame.
        let boxes: Vec<Option<BBox>> = self
            .members
            .iter()
            .zip(&self.base.placements)
            .map(|(m, p)| {
                Some(moved_box(
                    &backend.measure_bbox((*m)?).ok()?,
                    &p.as_ref()?.inverse(),
                ))
            })
            .collect();
        let travel = |a: &SweepSample, b: &SweepSample| {
            let (Some(a), Some(b)) = (&a.0, &b.0) else {
                return 0.0;
            };
            let of = |((x, y), z): ((&Option<BBox>, &Option<Transform>), &Option<Transform>)| {
                Some(corner_travel(x.as_ref()?, y.as_ref()?, z.as_ref()?))
            };
            boxes
                .iter()
                .zip(a)
                .zip(b)
                .filter_map(of)
                .fold(0.0, f64::max)
        };
        let fine = drives.len() <= FINE_DRIVES;
        let mut scene = None;
        let mut out = Vec::new();
        for drive in drives {
            let (j, range) = (drive.joint, drive.range);
            let (mut qs, mut poses) = (drive.qs, drive.poses);
            if fine {
                let at = |q: f64| pose(&[(j, 0, q)]);
                refine(&mut qs, &mut poses, &at, &|_, a, b| travel(a, b));
            }
            let samples: Vec<(f64, Equilibrium)> = {
                use rayon::prelude::*;
                qs.par_iter()
                    .filter_map(|&q| Some((q, self.settle(j, q)?)))
                    .collect()
            };
            let mut sweep = EffortSweep {
                drive: j,
                range,
                bounded: Bounded::Nothing,
                samples,
            };
            if sweep.samples.len() == qs.len() {
                sweep.bounded = self.bounded(j, range, &ranged, &mut scene, backend);
                let ends = [sweep.samples.first(), sweep.samples.last()];
                if sweep.bounded != Bounded::Nothing
                    && !ends
                        .into_iter()
                        .flatten()
                        .all(|(_, e)| self.proven(e, backend))
                {
                    sweep.bounded = Bounded::Nothing;
                }
            }
            out.push(sweep);
        }
        out
    }

    fn bounded<'s>(
        &'s self,
        j: usize,
        (lo, hi): (f64, f64),
        ranged: &[usize],
        scene: &mut Option<Option<springs::Scene<'s>>>,
        backend: &mut impl GeometryBackend,
    ) -> Bounded {
        let (design, graph) = (self.design, self.graph);
        let mut context = SweepContext {
            design,
            graph,
            model: self.model,
            base: self.base,
            members: self.members,
            drivers: ranged,
            affine_translation: false,
        };
        if lo == hi || context.affine_rail(j) {
            return Bounded::Every;
        }
        if !context.springs_only_add() {
            return Bounded::Nothing;
        }
        let scene = scene.get_or_insert_with(|| {
            springs::Scene::new(design, graph, self.base, self.members, backend)
        });
        context.affine_translation = scene
            .as_ref()
            .and_then(|scene| scene.bounded_motion(j, &held_joints(design, j, &[])))
            .is_some_and(|m| m.translates_loads(design.mech_joints[j].kind, design, graph));
        if context.branch_bounded(j, lo, hi) {
            Bounded::Drive
        } else {
            Bounded::Nothing
        }
    }

    /// Whether every stop that carries at this pose is proven to bear there.
    pub(crate) fn proven(&self, at: &Equilibrium, backend: &mut impl GeometryBackend) -> bool {
        let proof = FinishedStatics::verify(
            self.design,
            self.graph,
            self.base,
            self.members,
            at.clone(),
            backend,
        );
        proof.status() == Status::Pass
    }
}
