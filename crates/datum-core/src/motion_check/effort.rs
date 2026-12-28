//! The settled efforts of a machine over the travel of its drives: what a limit on a force or a
//! torque is judged on. The poses are those the motion check settles, and what bounds an effort
//! between them is its rule too ([`SweepContext::branch_bounded`]).

use super::statics::SweepContext;
use super::{drives, held_joints, settled_pose, springs, Shown};
use crate::assembly::{AssemblyGraph, SolveResult};
use crate::discharge::Status;
use crate::geom::{GeometryBackend, Handle};
use crate::ir::{Design, MechKind};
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
    drive: usize,
    range: (f64, f64),
    /// The samples that settle, in order, the ends among them.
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

/// The most drives whose travel is settled (the motion check's bound).
const MAX_DRIVES: usize = 8;

impl Machine<'_> {
    /// Every drive's sweep, and whether there are more drives than were swept.
    pub(crate) fn sweeps(&self, backend: &mut impl GeometryBackend) -> (Vec<EffortSweep>, bool) {
        let (design, graph) = (self.design, self.graph);
        // (A passive range limits an equilibrium coordinate: nothing drives it.)
        let mut ranged = drives::ranged_joints(design, graph);
        ranged.retain(|&j| {
            let joint = &design.mech_joints[j];
            joint.at.is_some() || matches!(joint.kind, MechKind::Flexure { .. })
        });
        if ranged.is_empty() {
            return (Vec::new(), false);
        }
        let base_values = crate::mechanism::joint_values(design, graph, self.base);
        let pose = |o: &[crate::mechanism::CoordOverride]| {
            settled_pose(design, design, graph, self.base, Some(self.model), o)
        };
        let (motions, left_out) =
            drives::choose(design, graph, &ranged, &base_values, &pose, MAX_DRIVES);
        let mut scene = None;
        let mut out = Vec::new();
        for drive in motions.into_iter().flat_map(|(_, drives)| drives) {
            let j = drive.joint;
            // (The model has kept these settles.)
            let settle = |q: f64| self.model.settle(design, graph, &[(j, 0, q)]).ok()?;
            let samples: Vec<(f64, Equilibrium)> = drive
                .qs
                .iter()
                .filter_map(|&q| Some((q, settle(q)?)))
                .collect();
            let range = design.mech_joints[j].range.unwrap_or((0.0, 0.0));
            let mut sweep = EffortSweep {
                drive: j,
                range,
                bounded: Bounded::Nothing,
                samples,
            };
            if sweep.samples.len() == drive.qs.len() {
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
        (out, left_out.is_some())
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
