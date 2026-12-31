//! The pose of a machine at even steps of a drive, both ends of its range included, as the sweep
//! poses it: the same solver, the other drives where they are built.

use super::{drives, undecided, Shown, Sweep, SweepSample};
use crate::assembly::{AssemblyGraph, SolveResult, Transform};
use crate::ir::Design;
use crate::mechanism::Stop;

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
        self.values
            .iter()
            .enumerate()
            .filter_map(|(k, v)| {
                let joint = design.motion_coordinate(k);
                let v = (*v)?;
                super::outside(v, joint.range?).then_some((k, v))
            })
            .collect()
    }
}

/// Why a machine has no pose at a value of its drive.
#[derive(Clone, Debug, PartialEq)]
pub struct NoPose {
    /// The machine is shown not to get there (else it is not decided).
    pub shown: bool,
    pub why: String,
}

/// Said of a pose the loops allow and the forces do not.
pub const NO_REST: &str = "the springs, stops and loads find no place to rest";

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

/// Which of the `ranged` joints would be swept, by the joints alone: for a machine whose motion is
/// not.
pub(super) fn unswept(
    (design, actual, graph): (&Design, &Design, &AssemblyGraph),
    base: &SolveResult,
    mut ranged: Vec<usize>,
) -> Vec<usize> {
    if crate::spring_statics::requested(actual) {
        drives::retain_driven(design, &mut ranged);
    }
    let geared = crate::mechanism::geared_pivots(design, graph);
    let posing = drives::Posing {
        design,
        actual: design,
        graph,
        base,
        finished: None,
        geared: &geared,
    };
    let values = crate::mechanism::values_of(design, graph, base, &geared);
    let (motions, _) = drives::choose(&posing, &ranged, &values, usize::MAX);
    motions.into_iter().flat_map(|(m, _)| m.drives).collect()
}

/// The coordinate of every joint of the machine as `solved`, a turn as its range counts it (not
/// wrapped into ±180°).
pub(crate) fn standing(
    design: &Design,
    graph: &AssemblyGraph,
    solved: &SolveResult,
) -> Vec<Option<f64>> {
    let geared = crate::mechanism::geared_pivots(design, graph);
    let values = crate::mechanism::values_of(design, graph, solved, &geared);
    let one = [Some(values.clone())];
    // (No joint drives it.)
    let rows = drives::running_values((design, &geared), usize::MAX, &[0.0], &one, &values);
    rows.into_iter().next().unwrap_or_default()
}

/// How the poses of a sweep are found: one at a value of the drive, and why there is none.
pub(super) struct Finder<'a> {
    pub at: &'a (dyn Fn(f64) -> SweepSample + Sync),
    pub stop: &'a (dyn Fn(f64) -> Option<Stop> + Sync),
    /// Why the springs and loads find no rest there, if it is that.
    pub unsettled: &'a dyn Fn(f64) -> Option<String>,
}

/// Fills `sweep.poses`: its drive at `steps` even values over its range. `samples`: the values of
/// the sweep in ascending order with the joints there. A turn is followed over both, for a few
/// steps alone may be more than half a turn apart. What such a pose shows of the machine counts
/// for the sweep like a sample: how far the joints move, one out of its range, loops that do not
/// close, a pose that is not decided.
pub(super) fn even(
    (design, graph): (&Design, &AssemblyGraph),
    sweep: &mut Sweep,
    steps: usize,
    find: &Finder<'_>,
    samples: (&[f64], &Values),
    base_values: &[Option<Vec<f64>>],
) {
    use rayon::prelude::*;
    if steps == 0 {
        return;
    }
    let (joint, lo, hi) = (sweep.driver().slot(design), sweep.lo, sweep.hi);
    let geared = crate::mechanism::geared_pivots(design, graph);
    let last = steps.saturating_sub(1).max(1);
    let qs: Vec<f64> = (0..steps)
        .map(|i| crate::range_sample::sample(lo, hi, i, last))
        .collect();
    let poses: Vec<SweepSample> = qs.par_iter().map(|&q| (find.at)(q)).collect();

    // The samples of the sweep and the steps in one ascending row; `Some(i)`: step `i`.
    let mut row: Vec<(f64, Option<usize>, Joints)> = (samples.0.iter())
        .zip(samples.1)
        .filter(|(q, _)| !qs.contains(q))
        .map(|(q, v)| (*q, None, v.clone()))
        .chain(qs.iter().zip(&poses).enumerate().map(|(i, (q, pose))| {
            let read = |_| crate::mechanism::values_of(design, graph, &pose.1, &geared);
            (*q, Some(i), pose.0.as_ref().map(read))
        }))
        .collect();
    row.sort_by(|a, b| a.0.total_cmp(&b.0));
    let at_values: Vec<f64> = row.iter().map(|r| r.0).collect();
    let steps_in_row: Vec<Option<usize>> = row.iter().map(|r| r.1).collect();
    let values: Values = row.into_iter().map(|r| r.2).collect();
    let running =
        drives::running_values((design, &geared), joint, &at_values, &values, base_values);
    sweep.travels = travels(&running);

    let mut out: Vec<SteppedPose> = (qs.into_iter().zip(poses))
        .map(|(q, (placements, _))| SteppedPose {
            q,
            placements: placements.ok_or_else(|| not_found(design, sweep, q, find)),
            values: Vec::new(),
        })
        .collect();
    for (step, values) in steps_in_row.into_iter().zip(running) {
        if let Some(pose) = step.and_then(|i| out.get_mut(i)) {
            pose.values = values;
        }
    }
    for pose in &out {
        for (k, v) in pose.out_of_range(design) {
            if sweep.out_of_range.iter().all(|&(known, ..)| known != k) {
                sweep.out_of_range.push((k, pose.q, v));
            }
        }
    }
    sweep.poses = out;
}

/// Why there is no pose at `q`, told in `sweep` too.
fn not_found(design: &Design, sweep: &mut Sweep, q: f64, find: &Finder<'_>) -> NoPose {
    let mut beyond = Vec::new();
    let (failed, open) =
        undecided::sorted_out(sweep.driver(), (&[q], &[q]), &mut beyond, find.stop);
    if let Some(open) = open.into_iter().next() {
        let shown = Shown::of(design, sweep.driver().slot(design));
        let why = open.text(|v| shown.text(v));
        let told = |u: &undecided::Undecided| u.why == open.why && u.from <= q && q <= u.to;
        if !sweep.undecided.iter().any(told) {
            sweep.undecided.push(open);
        }
        return NoPose { shown: false, why };
    }
    if failed.is_empty() && !beyond.is_empty() {
        let out: Vec<String> = (beyond.iter())
            .map(|&(k, _, v)| {
                let (kind, value) = (
                    design.mech_joints[design.motion_ref(k).joint].kind,
                    Shown::of(design, k).text(v),
                );
                format!("{} #{k} would be out of its range, at {value}", kind.form())
            })
            .collect();
        for left in beyond {
            if sweep.out_of_range.iter().all(|known| known.0 != left.0) {
                sweep.out_of_range.push(left);
            }
        }
        return NoPose {
            shown: true,
            why: out.join(", "),
        };
    }
    if let Some(why) = (find.unsettled)(q) {
        if sweep.unsettled.iter().all(|known| known.0 != q) {
            sweep.unsettled.push((q, why.clone()));
        }
        return NoPose {
            shown: true,
            why: format!("{NO_REST} here: {why}"),
        };
    }
    if !sweep.unsolved.contains(&q) {
        sweep.unsolved.push(q);
    }
    NoPose {
        shown: true,
        why: "the loops do not close here".into(),
    }
}
