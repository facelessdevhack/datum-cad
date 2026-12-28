//! The pose of a machine at even steps of a drive, both ends of its range included, as the sweep
//! poses it: the same solver, the other drives where they are built.

use super::{drives, SweepSample};
use crate::assembly::{AssemblyGraph, SolveResult, Transform};
use crate::ir::Design;

/// A machine with one drive at one value.
#[derive(Clone, Debug, PartialEq)]
pub struct SteppedPose {
    /// The coordinate of the drive ([`super::Shown`] says it as the source counts it).
    pub q: f64,
    /// By member; `Err` where no pose is found.
    pub placements: Result<Vec<Option<Transform>>, NoPose>,
    /// By joint of the design, a pivot's turn as it runs from where it is built (not wrapped into
    /// ±180°). `None` for a joint of another assembly, and where there is no pose.
    pub values: Vec<Option<f64>>,
}

impl SteppedPose {
    /// The joints that are out of their range there, with their values.
    pub fn out_of_range(&self, design: &Design) -> Vec<(usize, f64)> {
        (self.values.iter().zip(&design.mech_joints).enumerate())
            .filter_map(|(k, (v, joint))| {
                let v = (*v)?;
                super::outside(v, joint.range?).then_some((k, v))
            })
            .collect()
    }
}

/// Why a machine has no pose at a value of its drive.
#[derive(Clone, Debug, PartialEq)]
pub struct NoPose {
    /// The loops are shown not to close there (else it is not decided).
    pub shown: bool,
    pub why: String,
}

/// What every joint that moves in a sweep passes through at its samples: `(joint, lowest, highest
/// value)`. `running`: by sample and joint.
pub(super) fn travels(running: &[Vec<Option<f64>>]) -> Vec<(usize, f64, f64)> {
    let joints = running.iter().map(Vec::len).max().unwrap_or(0);
    (0..joints)
        .filter_map(|k| {
            let values = running.iter().filter_map(|v| v.get(k).copied().flatten());
            let (lo, hi) = values.fold((f64::INFINITY, f64::NEG_INFINITY), |(lo, hi), v| {
                (lo.min(v), hi.max(v))
            });
            (hi - lo > MOVES).then_some((k, lo, hi))
        })
        .collect()
}

/// A joint that turns or slides by no more (rad or mm) stands still: the solver's rounding.
const MOVES: f64 = 1e-6;

/// One value for each joint at every sample of a sweep.
type Values = Vec<Joints>;

/// By joint; `None` where there is no pose.
type Joints = Option<Vec<Option<Vec<f64>>>>;

/// The coordinate of every joint of the machine as `solved`, a turn as its range counts it (not
/// wrapped into ±180°).
pub(crate) fn standing(
    design: &Design,
    graph: &AssemblyGraph,
    solved: &SolveResult,
) -> Vec<Option<f64>> {
    let values = crate::mechanism::joint_values(design, graph, solved);
    let one = [Some(values.clone())];
    // (No joint drives it.)
    let rows = drives::running_values(design, usize::MAX, &[0.0], &one, &values);
    rows.into_iter().next().unwrap_or_default()
}

/// The poses with drive `joint` at `steps` even values over `lo..hi`. `samples`: the values of the
/// sweep in ascending order with the joints there. A turn is followed over both, for a few steps
/// alone may be more than half a turn apart.
pub(super) fn even(
    (design, graph): (&Design, &AssemblyGraph),
    (joint, lo, hi, steps): (usize, f64, f64, usize),
    at: &(dyn Fn(f64) -> SweepSample + Sync),
    samples: (&[f64], &Values),
    base_values: &[Option<Vec<f64>>],
) -> Vec<SteppedPose> {
    use rayon::prelude::*;
    if steps == 0 {
        return Vec::new();
    }
    let last = steps.saturating_sub(1).max(1);
    let qs: Vec<f64> = (0..steps)
        .map(|i| match i {
            0 => lo,
            i if i == last => hi,
            i => lo + (hi - lo) * i as f64 / last as f64,
        })
        .collect();
    let poses: Vec<SweepSample> = qs.par_iter().map(|&q| at(q)).collect();

    // The samples of the sweep and the steps in one ascending row; `Some(i)`: step `i`.
    let mut row: Vec<(f64, Option<usize>, Joints)> = (samples.0.iter())
        .zip(samples.1)
        .filter(|(q, _)| !qs.contains(q))
        .map(|(q, v)| (*q, None, v.clone()))
        .chain(qs.iter().zip(&poses).enumerate().map(|(i, (q, pose))| {
            let read = |_| crate::mechanism::joint_values(design, graph, &pose.1);
            (*q, Some(i), pose.0.as_ref().map(read))
        }))
        .collect();
    row.sort_by(|a, b| a.0.total_cmp(&b.0));
    let at_values: Vec<f64> = row.iter().map(|r| r.0).collect();
    let steps_in_row: Vec<Option<usize>> = row.iter().map(|r| r.1).collect();
    let values: Values = row.into_iter().map(|r| r.2).collect();
    let running = drives::running_values(design, joint, &at_values, &values, base_values);

    let mut out: Vec<SteppedPose> = (qs.into_iter().zip(poses))
        .map(|(q, (placements, _))| SteppedPose {
            q,
            // (The solver looks for a pose; that there is none it does not show.)
            placements: placements.ok_or_else(|| NoPose {
                shown: false,
                why: "no pose was found in which the loops close here".into(),
            }),
            values: Vec::new(),
        })
        .collect();
    for (step, values) in steps_in_row.into_iter().zip(running) {
        if let Some(pose) = step.and_then(|i| out.get_mut(i)) {
            pose.values = values;
        }
    }
    out
}
