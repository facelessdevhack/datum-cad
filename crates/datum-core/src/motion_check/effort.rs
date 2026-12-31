//! The settled efforts of a machine over the travel of its drives: what a limit on a force or a
//! torque is judged on. The poses are those the motion check settles (as fine as a part moves by
//! its step), and what bounds an effort between them is its rule too
//! ([`SweepContext::branch_bounded`]).

use super::statics::SweepContext;
use super::{
    drives, held_joints, moved_box, refine, springs, step_travel, PathSweep, Shown,
    MAX_SETTLED_SWEEPS,
};
use crate::assembly::{AssemblyGraph, SolveResult};
use crate::discharge::Status;
use crate::geom::{BBox, GeometryBackend, Handle};
use crate::ir::{Design, MotionRef};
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
pub(crate) struct EffortSweep {
    drive: MotionRef,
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
    pub(crate) fn ends(&self, of: Option<MotionRef>) -> Option<[&Equilibrium; 2]> {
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
            Shown::of(design, self.drive.slot(design)).text(q)
        )
    }

    /// `rail #0`.
    pub(crate) fn drive(&self, design: &Design) -> String {
        design.motion_name(self.drive.slot(design))
    }

    /// `rail #0 from 0.000mm to 5.000mm`.
    pub(crate) fn motion(&self, design: &Design) -> String {
        let shown = Shown::of(design, self.drive.slot(design));
        let (lo, hi) = self.range;
        let (lo, hi) = (shown.text(lo), shown.text(hi));
        format!("{} from {lo} to {hi}", self.drive(design))
    }
}

/// The settles spent on finding the extreme of an effort between two samples.
const CLOSER: usize = 24;

impl Machine<'_> {
    /// The balance with drive `j` at `q` (the model keeps the settles it has).
    fn settle(&self, j: MotionRef, q: f64) -> Option<Equilibrium> {
        let settled = self.model.settle(self.design, self.graph, &[j.at(q)]);
        settled.ok()?
    }

    /// The poses looked at beside the best sample of `sweep` for the one where `worth` is largest.
    pub(crate) fn look_closer(
        &self,
        sweep: &EffortSweep,
        worth: &dyn Fn(&Equilibrium) -> Option<f64>,
    ) -> Vec<(f64, Equilibrium)> {
        let samples = &sweep.samples;
        let worths = || (0..samples.len()).filter_map(|k| Some((k, worth(&samples[k].1)?)));
        let best = worths().reduce(|a, b| if b.1 > a.1 { b } else { a });
        let Some((k, most)) = best else {
            return Vec::new();
        };
        let same = |v: f64| (most - v).abs() <= 1e-9 * most.abs().max(1.0);
        let level = worths().all(|(_, v)| same(v));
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
            return found;
        };
        let steps = if level && same(va) && same(vb) {
            0
        } else {
            CLOSER
        };
        for _ in 0..steps {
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
        found
    }

    /// Every drive's sweep: those that the motion check sweeps ([`MAX_SETTLED_SWEEPS`]) at its samples
    /// and halfway between them, the others at the samples a sweep starts from.
    pub(crate) fn sweeps(&self, backend: &mut impl GeometryBackend) -> Vec<EffortSweep> {
        let (design, graph) = (self.design, self.graph);
        let mut ranged = drives::ranged_joints(design, graph);
        drives::retain_driven(design, &mut ranged);
        if ranged.is_empty() {
            return Vec::new();
        }
        let geared = crate::mechanism::geared_pivots(design, graph);
        let base_values = crate::mechanism::values_of(design, graph, self.base, &geared);
        let posing = drives::Posing {
            design,
            actual: design,
            graph,
            base: self.base,
            finished: Some(self.model),
            geared: &geared,
        };
        let choose = |most| drives::choose(&posing, &ranged, &base_values, most);
        let (mut motions, left_out) = choose(MAX_SETTLED_SWEEPS);
        let swept: Vec<usize> = motions.iter().flat_map(|(m, _)| m.drives.clone()).collect();
        if !left_out.is_empty() {
            motions = choose(usize::MAX).0;
        }
        let drives: Vec<drives::Drive> = motions.into_iter().flat_map(|(_, d)| d).collect();
        // Every member's box, and in its own frame.
        let world: Vec<Option<BBox>> = self
            .members
            .iter()
            .map(|m| backend.measure_bbox((*m)?).ok())
            .collect();
        let boxes: Vec<Option<BBox>> = world
            .iter()
            .zip(&self.base.placements)
            .map(|(b, p)| Some(moved_box(b.as_ref()?, &p.as_ref()?.inverse())))
            .collect();
        let mut scene = None;
        let mut out = Vec::new();
        for drive in drives {
            let (motion, range) = (drive.motion, drive.range);
            let j = motion.joint;
            let (mut qs, mut poses) = (drive.qs, drive.poses);
            if swept.contains(&motion.slot(design)) {
                let fixed = held_joints(design, j, &[]);
                let held = |k: usize| fixed[k];
                let at_home = (&self.base.placements[..], &world[..]);
                let coords = &self.base.coords;
                let path = PathSweep::of_mechanism(
                    design,
                    graph,
                    at_home,
                    coords,
                    (motion, &[motion.slot(design)]),
                    &held,
                    true,
                );
                refine(
                    &mut qs,
                    &mut poses,
                    &|q| posing.at(&drive.route, q),
                    &|u, a, b| step_travel(&boxes, &path, u, a, b),
                    super::MAX_SAMPLES,
                );
                let halves: Vec<f64> = qs.windows(2).map(|w| 0.5 * (w[0] + w[1])).collect();
                qs.extend(halves);
                qs.sort_by(f64::total_cmp);
                qs.dedup();
            }
            let samples: Vec<(f64, Equilibrium)> = {
                use rayon::prelude::*;
                qs.par_iter()
                    .filter_map(|&q| Some((q, self.settle(motion, q)?)))
                    .collect()
            };
            let mut sweep = EffortSweep {
                drive: motion,
                range,
                bounded: Bounded::Nothing,
                samples,
            };
            if sweep.samples.len() == qs.len() {
                sweep.bounded = self.bounded(motion, range, &ranged, &mut scene, backend);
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
        driver: MotionRef,
        (lo, hi): (f64, f64),
        ranged: &[usize],
        scene: &mut Option<Option<springs::Scene<'s>>>,
        backend: &mut impl GeometryBackend,
    ) -> Bounded {
        let (design, graph) = (self.design, self.graph);
        let j = driver.joint;
        let mut context = SweepContext {
            design,
            graph,
            model: self.model,
            base: self.base,
            members: self.members,
            drivers: ranged,
            affine_translation: false,
        };
        if lo == hi || context.affine_rail(driver) {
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
        if context.branch_bounded(driver, lo, hi) {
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
