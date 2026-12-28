//! Which joints DRIVE a mechanism: the joints the motion check sweeps.
//!
//! The ranged joints that move together are ONE motion, and one of them drives it. A joint with
//! an `at` is a drive: its author says where it stands. Without one, of the joints of a motion
//! that one drives whose whole range the others can follow. The range of a joint that only
//! follows may be wider than its travel, so its ends need not be reachable; the range of a drive
//! is a promise to get everywhere in it. The order of the source lines decides only between
//! joints that make no difference: each takes the other over its whole range, so both sweeps
//! pass through the same poses.
//!
//! A joint is in the motion of a drive only where it stands still while the drive does. One that
//! moves with the drive but could also move by itself (a rail between two carriages that each run
//! on a rail of their own) has a motion of its own, and that is swept too.
//!
//! Where several can drive and none of them takes the others over their whole range (each
//! passes through poses the other does not), the choice is not clear ([`Motion::drives`] has
//! more than one): the motion check sweeps every one of them. One that the others cannot follow
//! to its ends is swept as far as they can, where it gets to poses that no other sweep has.

use super::{along, continuous_turns, initial_samples, SweepSample};
use crate::assembly::AssemblyGraph;
use crate::ir::{Design, MechKind};
use crate::mechanism::CoordOverride;

/// The ranged joints that move together, and which of them drive.
#[derive(Clone, Debug, PartialEq)]
pub struct Motion {
    /// The joints to sweep. More than one: the candidates, and the choice between them is not
    /// clear.
    pub drives: Vec<usize>,
    /// Every ranged joint that moves with them, themselves included, ascending.
    pub joints: Vec<usize>,
}

/// The motions of the assembly `graph`, in the order of their first drive. Purely kinematic: the
/// springs of a design that settles are not asked.
pub fn motions(design: &Design, graph: &AssemblyGraph) -> Vec<Motion> {
    let ranged = ranged_joints(design, graph);
    if ranged.is_empty() {
        return Vec::new();
    }
    let base = crate::mechanism::solve_pose(design, graph, &[]);
    let (solved, _) = crate::assembly::walk_with(design, graph, &base.coords);
    let base_values = crate::mechanism::joint_values(design, graph, &solved);
    let pose = |o: &[CoordOverride]| super::placements_at(design, graph, o);
    choose(design, graph, &ranged, &base_values, &pose, usize::MAX)
        .0
        .into_iter()
        .map(|(motion, _)| motion)
        .collect()
}

/// The joints of the assembly `graph`: a design can hold more than one.
pub(super) fn joints_of(design: &Design, graph: &AssemblyGraph) -> Vec<usize> {
    let mut joints: Vec<usize> = graph
        .edges
        .iter()
        .filter_map(|e| design.connectors.get(e.connector)?.kind.mech_joint())
        .filter(|&j| j < design.mech_joints.len())
        .collect();
    joints.sort_unstable();
    joints.dedup();
    joints
}

/// Of those the ones with a range (a rest and a free pivot have none), ascending.
pub(super) fn ranged_joints(design: &Design, graph: &AssemblyGraph) -> Vec<usize> {
    let mut joints = joints_of(design, graph);
    joints.retain(|&j| {
        let m = &design.mech_joints[j];
        m.range.is_some() && m.kind != MechKind::Rest
    });
    joints
}

/// Keeps those of the `ranged` joints that are driven where the forces of the machine settle: a
/// range without an `at` limits a coordinate that the balance finds.
pub(super) fn retain_driven(design: &Design, ranged: &mut Vec<usize>) {
    ranged.retain(|&j| {
        let of = design.mech_joints.get(j);
        of.is_some_and(|j| j.at.is_some() || matches!(j.kind, MechKind::Flexure { .. }))
    });
}

/// Whether something drives the assembly `graph`.
pub(crate) fn moves(design: &Design, graph: &AssemblyGraph) -> bool {
    let mut ranged = ranged_joints(design, graph);
    if crate::spring_statics::requested(design) {
        retain_driven(design, &mut ranged);
    }
    !ranged.is_empty()
}

/// Joint `drive` taken through its range at the samples a sweep starts from, every other joint
/// free.
pub(super) struct Drive {
    pub joint: usize,
    /// What it is taken through: its range, or the stretch of it that the others can follow.
    pub range: (f64, f64),
    pub qs: Vec<f64>,
    /// Why these samples cannot resolve the motion ([`initial_samples`]).
    pub undersampled: Option<String>,
    pub poses: Vec<SweepSample>,
    /// The ranged joints that move with it, itself included, ascending.
    pub moved_with: Vec<usize>,
    /// The coordinate of every joint at every sample, a pivot's turn as it runs.
    values: Vec<Vec<Option<f64>>>,
}

/// The travel of a joint over a sweep: its ends, and how far the true ones may lie beyond them
/// (an end reached between two samples).
#[derive(Clone, Copy, Debug, PartialEq)]
pub(super) struct Travel {
    pub lo: f64,
    pub hi: f64,
    slack: (f64, f64),
}

const SAME: f64 = 1e-6;

impl Travel {
    /// Of the values of one joint at the samples in order; `None` without any.
    pub(super) fn of(values: &[f64]) -> Option<Travel> {
        let end = |sign: f64| {
            let (at, v) = values
                .iter()
                .enumerate()
                .max_by(|a, b| (sign * a.1).total_cmp(&(sign * b.1)))?;
            // At an end of the sweep it is the end; inside it the joint turns back near there,
            // no farther on than it moves to the next sample.
            let slack = if at == 0 || at + 1 == values.len() {
                0.0
            } else {
                (v - values[at - 1]).abs().max((v - values[at + 1]).abs())
            };
            Some((*v, slack))
        };
        let ((lo, below), (hi, above)) = (end(-1.0)?, end(1.0)?);
        Some(Travel {
            lo,
            hi,
            slack: (below, above),
        })
    }

    pub(super) fn covers(&self, (lo, hi): (f64, f64)) -> bool {
        self.lo - self.slack.0 <= lo + SAME && self.hi + self.slack.1 >= hi - SAME
    }
}

impl Drive {
    fn travel(&self, k: usize) -> Option<Travel> {
        let seen: Vec<f64> = self
            .values
            .iter()
            .filter_map(|v| v.get(k).copied().flatten())
            .collect();
        Travel::of(&seen)
    }

    /// Whether every other joint can follow it through its whole range.
    fn followed(&self, design: &Design) -> bool {
        (0..self.qs.len()).all(|s| self.followed_at(design, s))
    }

    /// Whether every other joint is in its range at sample `s`.
    fn followed_at(&self, design: &Design, s: usize) -> bool {
        self.poses.get(s).is_some_and(|(p, _)| p.is_some())
            && design.mech_joints.iter().enumerate().all(|(k, m)| {
                let at = self.values.get(s).and_then(|v| v.get(k).copied().flatten());
                match (m.range, at) {
                    (Some((lo, hi)), Some(v)) => v >= lo - SAME && v <= hi + SAME,
                    _ => true,
                }
            })
    }

    /// The samples round the one nearest `from` that the others can follow without a gap.
    fn reached(&self, design: &Design, from: f64) -> Option<(usize, usize)> {
        let ok = |s: &usize| self.followed_at(design, *s);
        let start = (0..self.qs.len()).filter(ok).min_by(|&a, &b| {
            let off = |s: usize| (self.qs[s] - from).abs();
            off(a).total_cmp(&off(b))
        })?;
        let first = (0..start).rev().take_while(ok).last().unwrap_or(start);
        let last = (start..self.qs.len()).take_while(ok).last()?;
        Some((first, last))
    }

    /// Whether it takes joint `k` over the whole of that one's range.
    fn covers(&self, design: &Design, k: usize) -> bool {
        match (design.mech_joints[k].range, self.travel(k)) {
            (Some(range), Some(t)) => t.covers(range),
            _ => false,
        }
    }
}

/// The motions of the `ranged` joints with their drives at the starting samples, in the order of
/// the drives; `pose_at` places the parts. At most `most` drives: the first joint left out for
/// that is the second result.
#[allow(clippy::type_complexity)]
pub(super) fn choose(
    design: &Design,
    graph: &AssemblyGraph,
    ranged: &[usize],
    base_values: &[Option<Vec<f64>>],
    pose_at: &(dyn Fn(&[CoordOverride]) -> SweepSample + Sync),
    most: usize,
) -> (Vec<(Motion, Vec<Drive>)>, Option<usize>) {
    let stated = |j: usize| design.mech_joints[j].at.is_some();
    let probe = Probe {
        design,
        graph,
        ranged,
        base_values,
        pose_at,
    };
    let mut order: Vec<usize> = ranged.iter().copied().filter(|&j| stated(j)).collect();
    order.extend(ranged.iter().copied().filter(|&j| !stated(j)));
    let mut out: Vec<(Motion, Vec<Drive>)> = Vec::new();
    let mut covered: Vec<usize> = Vec::new();
    let mut left_out = None;
    for j in order {
        if covered.contains(&j) {
            continue;
        }
        if out.iter().map(|(_, d)| d.len()).sum::<usize>() >= most {
            left_out = Some(j);
            break;
        }
        let first = probe.whole(j);
        let (bound, loose): (Vec<usize>, Vec<usize>) = first
            .moved_with
            .iter()
            .copied()
            .filter(|&k| k != j)
            .partition(|&k| !probe.moves_alone(&first, k));
        covered.push(j);
        let others: Vec<usize> = bound
            .into_iter()
            .filter(|&k| !stated(k) && !covered.contains(&k))
            .collect();
        covered.extend(others.iter().copied());
        let drives = if stated(j)
            || first.followed(design) && others.iter().all(|&k| first.covers(design, k))
        {
            vec![first]
        } else {
            // (One that does not move `j` in turn is no drive of this motion.)
            let mut all: Vec<Drive> = others
                .iter()
                .map(|&k| probe.whole(k))
                .filter(|d| d.moved_with.contains(&j))
                .collect();
            all.push(first);
            all.sort_by_key(|d| d.joint);
            probe.pick(all, j, !loose.is_empty())
        };
        let mut joints: Vec<usize> = drives.iter().flat_map(|d| d.moved_with.clone()).collect();
        joints.sort_unstable();
        joints.dedup();
        let motion = Motion {
            drives: drives.iter().map(|d| d.joint).collect(),
            joints,
        };
        out.push((motion, drives));
    }
    out.sort_by_key(|(m, _)| m.drives.first().copied());
    (out, left_out)
}

/// Takes the joints of one assembly through their ranges.
struct Probe<'a> {
    design: &'a Design,
    graph: &'a AssemblyGraph,
    ranged: &'a [usize],
    base_values: &'a [Option<Vec<f64>>],
    pose_at: &'a (dyn Fn(&[CoordOverride]) -> SweepSample + Sync),
}

impl Probe<'_> {
    fn whole(&self, j: usize) -> Drive {
        let range = self.design.mech_joints[j].range.unwrap_or((0.0, 0.0));
        self.over(j, range)
    }

    fn over(&self, j: usize, range: (f64, f64)) -> Drive {
        let Probe {
            design,
            graph,
            ranged,
            base_values,
            pose_at,
        } = *self;
        at_samples(design, graph, ranged, base_values, pose_at, j, range)
    }

    /// Whether joint `k` can move while the drive of `d` stands still. (Asked at two poses: at one
    /// alone the drive could stand at a dead centre. Two steps: one alone could lead to the other
    /// way of closing the loop.)
    fn moves_alone(&self, d: &Drive, k: usize) -> bool {
        let joint = &self.design.mech_joints[k];
        let Some((lo, hi)) = joint.range else {
            return false;
        };
        let least = if joint.kind.is_angular() { 0.01 } else { 0.05 };
        let step = (0.05 * (hi - lo)).max(least);
        [d.qs.len() / 3, 2 * d.qs.len() / 3].into_iter().any(|s| {
            let at = d.values.get(s).and_then(|v| v.get(k).copied().flatten());
            let (Some(&q), Some(v)) = (d.qs.get(s), at) else {
                return false;
            };
            let step = if v > 0.5 * (lo + hi) { -step } else { step };
            [step, 0.6 * step].iter().all(|by| {
                (self.pose_at)(&[(d.joint, 0, q), (k, 0, v + by)])
                    .0
                    .is_some()
            })
        })
    }

    /// Of the joints of one motion the one that drives it, or all that can where that is not
    /// clear. None can: `first`, whose sweep then says why, unless it takes joints along that
    /// could move out of its way (`loose`).
    fn pick(&self, all: Vec<Drive>, first: usize, loose: bool) -> Vec<Drive> {
        let design = self.design;
        let (mut can, cannot): (Vec<Drive>, Vec<Drive>) =
            all.into_iter().partition(|d| d.followed(design));
        if can.is_empty() && !loose {
            return cannot.into_iter().filter(|d| d.joint == first).collect();
        }
        let whole = can.iter().position(|d| {
            can.iter()
                .all(|o| o.joint == d.joint || d.covers(design, o.joint))
        });
        if let Some(i) = whole {
            can = vec![can.swap_remove(i)];
        }
        for d in cannot {
            let Some(part) = self.as_far_as_followed(&d) else {
                continue;
            };
            let seen = |o: &Drive| o.travel(d.joint).is_some_and(|t| t.covers(part));
            if !can.iter().any(seen) {
                let mut cut = self.over(d.joint, part);
                if loose && self.goes_on(&d, part) {
                    let shown = super::Shown::of(design, d.joint);
                    cut.undersampled = Some(format!(
                        "{} #{} is swept from {} to {} only: farther on in its range other joints \
                         have to make way for it, and those poses are not looked at; put `at` on the \
                         joint that drives the machine",
                        design.mech_joints[d.joint].kind.form(),
                        d.joint,
                        shown.text(part.0),
                        shown.text(part.1)
                    ));
                }
                can.push(cut);
            }
        }
        if can.is_empty() {
            return vec![self.whole(first)];
        }
        can.sort_by_key(|d| d.joint);
        can
    }

    /// Whether the drive of `d` gets beyond `part` of its range where the joints that it pushes out
    /// of theirs stop at the ends.
    fn goes_on(&self, d: &Drive, part: (f64, f64)) -> bool {
        let joints = &self.design.mech_joints;
        let inside = |k: usize, v: f64| {
            let turns = if joints[k].kind.is_angular() { 1 } else { 0 };
            joints[k].range.is_none_or(|(lo, hi)| {
                (-turns..=turns)
                    .map(|n| v + std::f64::consts::TAU * f64::from(n))
                    .any(|v| v >= lo - SAME && v <= hi + SAME)
            })
        };
        (0..d.qs.len())
            .filter(|&s| d.qs[s] < part.0 - SAME || d.qs[s] > part.1 + SAME)
            .any(|s| {
                let mut fixed: Vec<CoordOverride> = vec![(d.joint, 0, d.qs[s])];
                for (k, v) in d.values[s].iter().enumerate() {
                    if let (Some((lo, hi)), Some(v)) = (joints[k].range, *v) {
                        if k != d.joint && (v < lo - SAME || v > hi + SAME) {
                            fixed.push((k, 0, v.clamp(lo, hi)));
                        }
                    }
                }
                let (posed, solved) = (self.pose_at)(&fixed);
                posed.is_some()
                    && crate::mechanism::joint_values(self.design, self.graph, &solved)
                        .iter()
                        .enumerate()
                        .all(|(k, v)| {
                            let v = v.as_ref().and_then(|v| v.first().copied());
                            v.is_none_or(|v| inside(k, v))
                        })
            })
    }

    /// The stretch of its range round the built pose that the others can follow drive `d` through.
    fn as_far_as_followed(&self, d: &Drive) -> Option<(f64, f64)> {
        let from = self.base_values.get(d.joint)?.as_ref()?.first().copied()?;
        let (a, b) = d.reached(self.design, from)?;
        let (mut lo, mut hi) = (d.qs[a], d.qs[b]);
        // The ends lie between two samples: look closer there, twice.
        let mut below = a.checked_sub(1).map(|a| d.qs[a]);
        let mut above = d.qs.get(b + 1).copied();
        for _ in 0..2 {
            if let Some(out) = below {
                let near = self.over(d.joint, (out, lo));
                if let Some((a, _)) = near.reached(self.design, lo) {
                    lo = near.qs[a];
                    below = a.checked_sub(1).map(|a| near.qs[a]);
                }
            }
            if let Some(out) = above {
                let near = self.over(d.joint, (hi, out));
                if let Some((_, b)) = near.reached(self.design, hi) {
                    hi = near.qs[b];
                    above = near.qs.get(b + 1).copied();
                }
            }
        }
        (lo < hi).then_some((lo, hi))
    }
}

fn at_samples(
    design: &Design,
    graph: &AssemblyGraph,
    ranged: &[usize],
    base_values: &[Option<Vec<f64>>],
    pose_at: &(dyn Fn(&[CoordOverride]) -> SweepSample + Sync),
    j: usize,
    range: (f64, f64),
) -> Drive {
    use rayon::prelude::*;
    // (Along a path as many more as its turning asks for: whole laps are one pose.)
    let (qs, undersampled) = initial_samples(design, j, range);
    // Where the path bends to and fro between two samples, what moves with it is looked for
    // there too.
    let between = along::path_rail(design, j)
        .filter(|_| ranged.len() > 1)
        .map(|rail| along::off_phase(rail, &qs))
        .unwrap_or_default();
    let poses: Vec<SweepSample> = qs.par_iter().map(|&v| pose_at(&[(j, 0, v)])).collect();
    let raw = |solved: &crate::assembly::SolveResult| {
        crate::mechanism::joint_values(design, graph, solved)
    };
    let probes: Vec<_> = poses
        .iter()
        .map(|(_, solved)| raw(solved))
        .chain(between.iter().map(|&v| raw(&pose_at(&[(j, 0, v)]).1)))
        .collect();
    // A joint that comes back to where it was at the far end (a slider-crank's slide over a
    // symmetric crank range, a pivot turned a full turn) still moves in between. A pivot's turn
    // is compared modulo a full turn.
    let moved_with = ranged
        .iter()
        .copied()
        .filter(|&k| {
            let at: Vec<f64> = probes
                .iter()
                .filter_map(|p| p.get(k)?.as_ref()?.first().copied())
                .collect();
            let pivot = design.mech_joints[k].kind.is_angular();
            k == j
                || at.iter().any(|&b| {
                    at.first().is_some_and(|&a| {
                        if pivot {
                            turned(a, b)
                        } else {
                            (a - b).abs() > SAME
                        }
                    })
                })
        })
        .collect();
    let solved: Vec<Option<Vec<Option<Vec<f64>>>>> = poses
        .iter()
        .zip(&probes)
        .map(|((p, _), v)| p.as_ref().map(|_| v.clone()))
        .collect();
    let values = running_values(design, j, &qs, &solved, base_values);
    Drive {
        joint: j,
        range,
        qs,
        undersampled,
        poses,
        moved_with,
        values,
    }
}

/// The joints that get through only a part of their range in the sweep of drive `j` from `lo` to
/// `hi`, itself included, as `(joint, from, to)`. `values`: [`running_values`] of the whole sweep.
pub(super) fn partly(
    design: &Design,
    (j, lo, hi): (usize, f64, f64),
    moved_with: &[usize],
    values: &[Vec<Option<f64>>],
) -> Vec<(usize, f64, f64)> {
    let travel = |k: usize| {
        let seen: Vec<f64> = values
            .iter()
            .filter_map(|v| v.get(k).copied().flatten())
            .collect();
        Travel::of(&seen)
    };
    moved_with
        .iter()
        .filter_map(|&k| {
            let whole = Travel {
                lo,
                hi,
                slack: (0.0, 0.0),
            };
            let t = if k == j { whole } else { travel(k)? };
            let range = design.mech_joints[k].range?;
            (!t.covers(range)).then_some((k, t.lo, t.hi))
        })
        .collect()
}

/// Whether two turns (rad) are different angles.
pub(super) fn turned(a: f64, b: f64) -> bool {
    let d = (a - b).rem_euclid(std::f64::consts::TAU);
    d.min(std::f64::consts::TAU - d) > SAME
}

/// The coordinate of every joint at every sample: a pivot's turn as it runs along the sweep (not
/// wrapped into ±180°). `None` where the sample has no pose.
pub(super) fn running_values(
    design: &Design,
    driver: usize,
    qs: &[f64],
    values: &[Option<Vec<Option<Vec<f64>>>>],
    base_values: &[Option<Vec<f64>>],
) -> Vec<Vec<Option<f64>>> {
    let turns = continuous_turns(design, driver, qs, values, base_values);
    values
        .iter()
        .zip(turns)
        .map(|(v, turns)| {
            let Some(v) = v else { return Vec::new() };
            v.iter()
                .enumerate()
                .map(|(k, v)| {
                    let v = v.as_ref()?.first().copied()?;
                    Some(turns.get(k).copied().flatten().unwrap_or(v))
                })
                .collect()
        })
        .collect()
}

#[cfg(test)]
mod tests;
