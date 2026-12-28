//! The pose of a machine at even steps of a drive, both ends of its range included, as the sweep
//! poses it: the same solver, the other drives where they are built.

use super::{drives, SweepSample};
use crate::assembly::{AssemblyGraph, Transform};
use crate::ir::Design;

/// A machine with one drive at one value.
#[derive(Clone, Debug, PartialEq)]
pub struct SteppedPose {
    /// The coordinate of the drive ([`super::Shown`] says it as the source counts it).
    pub q: f64,
    /// By member; `None` where the machine has no pose.
    pub placements: Option<Vec<Option<Transform>>>,
    /// By joint of the design, a pivot's turn as it runs from where it is built (not wrapped into
    /// ±180°). `None` for a joint of another assembly, and where there is no pose.
    pub values: Vec<Option<f64>>,
}

/// One value for each joint at every sample of a sweep.
type Values = Vec<Option<Vec<Option<Vec<f64>>>>>;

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
    let mut row: Vec<(f64, Option<usize>, Option<Vec<Option<Vec<f64>>>>)> = (samples.0.iter())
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
            placements,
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
