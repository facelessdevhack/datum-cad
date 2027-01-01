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

use super::{along, continuous_turns, geared_samples, initial_samples, SweepSample};
use crate::assembly::{AssemblyGraph, SolveResult};
use crate::ir::{Design, MechKind, MotionRef};
use crate::mechanism::{CoordOverride, Halt, Route, Stop};
use crate::spring_statics::FinishedStatics;
use std::sync::Arc;

/// How the poses of a sweep are solved.
pub(super) struct Posing<'a> {
    pub design: &'a Design,
    /// The same with its springs.
    pub actual: &'a Design,
    pub graph: &'a AssemblyGraph,
    /// The built pose.
    pub base: &'a SolveResult,
    /// Set where the forces settle the poses.
    pub finished: Option<&'a FinishedStatics>,
    /// [`crate::mechanism::geared_pivots`].
    pub geared: &'a [bool],
}

impl Posing<'_> {
    /// The coordinates of the joints in the pose `solved`.
    fn values(&self, solved: &SolveResult) -> Vec<Option<Vec<f64>>> {
        crate::mechanism::values_of(self.design, self.graph, solved, self.geared)
    }

    /// The parts with the driver of `route` at `v`, where the linkage gets there.
    pub(super) fn at(&self, route: &Route, v: f64) -> SweepSample {
        super::settled_pose(
            self.design,
            self.actual,
            self.graph,
            self.base,
            self.finished,
            (route, v),
        )
    }

    /// Why [`Posing::at`] has no pose there. (The settled poses are solved without a route.)
    pub(super) fn stop(&self, route: &Route, v: f64) -> Option<Stop> {
        let (design, graph) = (self.design, self.graph);
        let pose = match self.finished {
            Some(_) => {
                crate::mechanism::solve_geometric_pose(self.actual, graph, &route.overrides(v))
            }
            None => crate::mechanism::solve_pose_on(design, graph, route, v),
        };
        pose.stop
    }

    /// Why the springs, stops and loads find no rest there. `None`: nothing settles the poses, or the
    /// loops do not close.
    pub(super) fn unsettled(&self, route: &Route, v: f64) -> Option<String> {
        let (model, fixed) = (self.finished?, route.overrides(v));
        let pose = crate::mechanism::solve_geometric_pose(self.actual, self.graph, &fixed);
        if pose.stop.is_some() || !pose.converged {
            return None;
        }
        let settled = model.settle(self.actual, self.graph, &fixed);
        Some(match settled {
            Err(d) => d.message,
            Ok(_) => "the equilibrium is not known".into(),
        })
    }

    /// A pose with the coordinates `fixed`, whether or not the linkage is known to get there.
    fn closed(&self, fixed: &[CoordOverride]) -> Option<SolveResult> {
        if let Some(model) = self.finished {
            let settled = model.settle(self.actual, self.graph, fixed);
            return settled.ok()?.map(|s| s.solved);
        }
        let pose = crate::mechanism::solve_pose(self.design, self.graph, fixed);
        let solved = crate::assembly::walk_with(self.design, self.graph, &pose.coords).0;
        pose.converged.then_some(solved)
    }
}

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
    let geared = crate::mechanism::geared_pivots(design, graph);
    let posing = Posing {
        design,
        actual: design,
        graph,
        base: &solved,
        finished: None,
        geared: &geared,
    };
    let base_values = posing.values(&solved);
    choose(&posing, &ranged, &base_values, usize::MAX)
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

/// A link that closes a loop contributes limits on dependent coordinates.
/// Only explicit positions drive those coordinates.
fn dependent_links(design: &Design, graph: &AssemblyGraph) -> Vec<usize> {
    if !graph.edges.iter().any(|e| {
        matches!(
            design.connectors[e.connector].kind,
            crate::ir::ConnectorKind::Motions { .. }
        )
    }) {
        return Vec::new();
    }
    let solved = crate::assembly::walk_with(design, graph, &crate::mechanism::drawn(design)).0;
    solved
        .redundant_connectors
        .into_iter()
        .filter_map(|c| match design.connectors[c].kind {
            crate::ir::ConnectorKind::Motions { joint, .. } => Some(joint),
            _ => None,
        })
        .collect()
}

/// Of those the ones with a range (a rest and a free pivot have none), ascending.
pub(super) fn ranged_joints(design: &Design, graph: &AssemblyGraph) -> Vec<usize> {
    let passive = dependent_links(design, graph);
    joints_of(design, graph)
        .into_iter()
        .filter(|&j| !design.mech_joints[j].kind.table().support)
        .flat_map(|j| design.motion_slots(j))
        .filter(|&s| {
            let c = design.motion_coordinate(s);
            c.range.is_some() && (c.at.is_some() || !passive.contains(&design.motion_ref(s).joint))
        })
        .collect()
}

/// Keeps those of the `ranged` joints that are driven where the forces of the machine settle: a
/// range without an `at` limits a coordinate that the balance finds.
pub(super) fn retain_driven(design: &Design, ranged: &mut Vec<usize>) {
    ranged.retain(|&j| {
        design.motion_coordinate(j).at.is_some()
            || matches!(
                design.mech_joints[design.motion_ref(j).joint].kind,
                MechKind::Flexure { .. }
            )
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

/// The coordinate `v` of joint `k` as the source counts it. A turn is read off the frames within
/// ±180°, the source may count on past that, by any number of turns: the one meant lies in the
/// joint's range, nearest its declared pose (none does: nearest the middle of the range).
pub(super) fn counted(design: &Design, k: usize, v: f64) -> f64 {
    let joint = design.motion_coordinate(k);
    let Some((lo, hi)) = joint.range.filter(|_| design.motion_angular(k)) else {
        return v;
    };
    let turns = |to: f64| (to - v) / std::f64::consts::TAU;
    let (first, last) = (turns(lo - 1e-9).ceil(), turns(hi + 1e-9).floor());
    let n = if first <= last {
        let pose = joint.at.unwrap_or(0.0);
        turns(pose).round().clamp(first, last)
    } else {
        turns(0.5 * (lo + hi)).round()
    };
    v + std::f64::consts::TAU * n
}

/// Joint `drive` taken through its range at the samples a sweep starts from, every other joint
/// free.
pub(super) struct Drive {
    pub motion: MotionRef,
    /// What it is taken through: its range, or the stretch of it that the others can follow.
    pub range: (f64, f64),
    pub qs: Vec<f64>,
    /// Its way over that range.
    pub route: Arc<Route>,
    /// Why these samples cannot resolve the motion ([`initial_samples`]).
    pub undersampled: Option<String>,
    /// Range failures at exact law extrema, independent of geometry sampling.
    pub range_failures: Vec<(usize, f64, f64)>,
    /// Why they do not resolve what a linkage behind a train of gears does ([`geared_samples`]).
    pub unspun: Option<String>,
    pub poses: Vec<SweepSample>,
    /// The ranged joints that move with it, itself included, ascending.
    pub moved_with: Vec<usize>,
    /// How many times as many samples as others its sweep may take.
    pub laps: usize,
    /// The coordinate of every joint at every sample, a pivot's turn as it runs.
    values: Vec<Vec<Option<f64>>>,
    travel: Vec<Option<Travel>>,
    /// Some sample has no pose for a reason that is no failure ([`super::Undecided`]).
    undecided: bool,
}

/// The least and greatest values actually visited by a joint (mm or rad).
#[derive(Clone, Copy, Debug, PartialEq)]
pub(super) struct Travel {
    pub lo: f64,
    pub hi: f64,
    /// Neighbour allowance for an interior linkage extremum, used only for drive selection.
    slack: (f64, f64),
}

const SAME: f64 = 1e-6;
/// How near (mm, rad) the end of a stretch that the others can follow is looked for, and in how many
/// steps at most (each one sixteen times as near).
const EXACT: f64 = 1e-5;
const CLOSER: usize = 8;
/// How far (mm, rad) beyond that end it is asked whether the drive goes on: well more than the end is
/// uncertain by and than a loop may stay open (1e-6).
const BEYOND: f64 = 1e-4;

impl Travel {
    fn of(values: &[f64], linkage: bool) -> Option<Travel> {
        let end = |sign: f64| {
            let (at, v) = values
                .iter()
                .enumerate()
                .max_by(|a, b| (sign * a.1).total_cmp(&(sign * b.1)))?;
            let slack = if !linkage || at == 0 || at + 1 == values.len() {
                0.
            } else {
                (v - values[at - 1]).abs().max((v - values[at + 1]).abs())
            };
            Some((*v, slack))
        };
        let ((lo, below), (hi, above)) = (end(-1.)?, end(1.)?);
        Some(Self {
            lo,
            hi,
            slack: (below, above),
        })
    }

    pub(super) fn covers(&self, (lo, hi): (f64, f64)) -> bool {
        self.lo - self.slack.0 <= lo + SAME && self.hi + self.slack.1 >= hi - SAME
    }
}

/// A missing pose separates stretches. Never extend the input interval of a law
/// by the allowance used to choose between linkage drives.
pub(super) fn visited(design: &Design, values: &[Vec<Option<f64>>]) -> Vec<Option<Travel>> {
    let n = values.iter().map(Vec::len).max().unwrap_or(0);
    let sampled = |rows: &[Vec<Option<f64>>], k, linkage| {
        let seen: Vec<_> = rows
            .iter()
            .filter_map(|row| row.get(k).copied().flatten())
            .collect();
        Travel::of(&seen, linkage)
    };
    let mut spans: Vec<_> = (0..n).map(|k| sampled(values, k, true)).collect();
    if design.couples.is_empty() {
        return spans;
    }
    let laws: Vec<_> = design
        .couples
        .iter()
        .filter_map(|c| {
            let input = c.leader.slot(design);
            let output = c.follower.slot(design);
            let span = spans.get_mut(output)?.as_mut()?;
            span.slack = (0., 0.);
            Some((input, output, &c.law))
        })
        .collect();
    for stretch in values.split(Vec::is_empty).filter(|s| s.len() > 1) {
        let mut reached = std::collections::BTreeMap::new();
        for &(input, output, law) in &laws {
            let Some(t) = reached
                .get(&input)
                .copied()
                .or_else(|| sampled(stretch, input, false))
            else {
                continue;
            };
            let Some([(_, lo), (_, hi)]) = law.extrema(t.lo, t.hi) else {
                continue;
            };
            reached.insert(
                output,
                Travel {
                    lo,
                    hi,
                    slack: (0., 0.),
                },
            );
            if let Some(span) = spans.get_mut(output).and_then(Option::as_mut) {
                span.lo = span.lo.min(lo);
                span.hi = span.hi.max(hi);
            }
        }
    }
    spans
}

impl Drive {
    fn travel(&self, k: usize) -> Option<Travel> {
        self.travel.get(k).copied().flatten()
    }

    /// Whether every other joint can follow it through its whole range.
    fn followed(&self, design: &Design) -> bool {
        (0..self.qs.len()).all(|s| self.followed_at(design, s))
    }

    /// Whether every other joint is in its range at sample `s`.
    fn followed_at(&self, design: &Design, s: usize) -> bool {
        self.poses.get(s).is_some_and(|(p, _)| p.is_some())
            && (0..design.slot_count()).all(|k| {
                let m = design.motion_coordinate(k);
                let at = self.values.get(s).and_then(|v| v.get(k).copied().flatten());
                match (m.range, at) {
                    (Some((lo, hi)), Some(v)) => v >= lo - SAME && v <= hi + SAME,
                    _ => true,
                }
            })
    }

    /// How far down and up from `from` the others can follow without a gap: the last sample each
    /// way (`from` itself where there is none), and the one after it that they cannot.
    fn stretch(&self, design: &Design, from: f64) -> [(f64, Option<f64>); 2] {
        let walk = |samples: &mut dyn Iterator<Item = usize>| {
            let mut last = from;
            for s in samples {
                if !self.followed_at(design, s) {
                    return (last, Some(self.qs[s]));
                }
                last = self.qs[s];
            }
            (last, None)
        };
        let samples = 0..self.qs.len();
        [
            walk(&mut samples.clone().rev().filter(|&s| self.qs[s] < from)),
            walk(&mut samples.filter(|&s| self.qs[s] > from)),
        ]
    }

    /// Whether it takes joint `k` over the whole of that one's range.
    fn covers(&self, design: &Design, k: usize) -> bool {
        match (design.motion_coordinate(k).range, self.travel(k)) {
            (Some(range), Some(t)) => t.covers(range),
            _ => false,
        }
    }
}

/// What [`choose`] finds.
pub(super) type Chosen = (Vec<(Motion, Vec<Drive>)>, Vec<usize>);

/// The motions of the `ranged` joints with their drives at the starting samples, in the order of
/// the drives. At most `most` drives: the joints left out for that are the second result.
pub(super) fn choose(
    posing: &Posing<'_>,
    ranged: &[usize],
    base_values: &[Option<Vec<f64>>],
    most: usize,
) -> Chosen {
    let design = posing.design;
    let stated = |j: usize| {
        design.motion_coordinate(j).at.is_some()
            || design
                .couples
                .iter()
                .any(|c| c.leader == design.motion_ref(j))
    };
    let probe = Probe {
        design,
        posing,
        ranged,
        base_values,
    };
    let following = crate::mechanism::gears::RackWays::of(design, posing.graph);
    let drivers = ranged
        .iter()
        .copied()
        .filter(|j| !following.follows(design.motion_ref(*j)));
    let mut order: Vec<_> = drivers.clone().filter(|&j| stated(j)).collect();
    order.extend(drivers.filter(|&j| !stated(j)));
    let driven = |j| {
        design
            .couples
            .iter()
            .any(|c| c.follower == design.motion_ref(j))
    };
    order.retain(|&j| !driven(j));
    let mut out: Vec<(Motion, Vec<Drive>)> = Vec::new();
    let mut covered: Vec<usize> = Vec::new();
    let mut left_out = Vec::new();
    for j in order {
        if covered.contains(&j) {
            continue;
        }
        if out.iter().map(|(_, d)| d.len()).sum::<usize>() >= most {
            left_out.push(j);
            continue;
        }
        let first = probe.whole(j);
        let (bound, loose): (Vec<usize>, Vec<usize>) = first
            .moved_with
            .iter()
            .copied()
            .filter(|&k| k != j && !driven(k))
            .partition(|&k| !probe.moves_alone(&first, k));
        covered.push(j);
        let others: Vec<usize> = bound
            .into_iter()
            .filter(|&k| !stated(k) && !covered.contains(&k))
            .collect();
        covered.extend(others.iter().copied());
        let drives = if stated(j)
            || others
                .iter()
                .any(|k| following.follows(design.motion_ref(*k)))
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
            all.sort_by_key(|d| d.motion.slot(design));
            probe.pick(all, j, !loose.is_empty())
        };
        let mut joints: Vec<usize> = drives.iter().flat_map(|d| d.moved_with.clone()).collect();
        joints.sort_unstable();
        joints.dedup();
        let motion = Motion {
            drives: drives.iter().map(|d| d.motion.slot(design)).collect(),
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
    posing: &'a Posing<'a>,
    ranged: &'a [usize],
    base_values: &'a [Option<Vec<f64>>],
}

impl Probe<'_> {
    fn whole(&self, j: usize) -> Drive {
        let range = self.design.motion_coordinate(j).range.unwrap_or((0.0, 0.0));
        self.over(j, range)
    }

    fn over(&self, j: usize, range: (f64, f64)) -> Drive {
        at_samples(self.posing, self.ranged, self.base_values, j, range)
    }

    /// [`Probe::over`] a short range beside the pose at `from`: the turns are counted on from there.
    fn beside(&self, j: usize, from: f64, to: f64) -> Drive {
        let (_, solved) = self.posing.at(
            &Route::for_motion(self.design.motion_ref(j), Vec::new(), (from, from)),
            from,
        );
        let base_values = &self.posing.values(&solved);
        let range = (from.min(to), from.max(to));
        Probe {
            base_values,
            ..*self
        }
        .over(j, range)
    }

    /// Whether joint `k` can move while the drive of `d` stands still. (Asked at two poses: at one
    /// alone the drive could stand at a dead centre.)
    fn moves_alone(&self, d: &Drive, k: usize) -> bool {
        [d.qs.len() / 3, 2 * d.qs.len() / 3].into_iter().any(|s| {
            let at = d.values.get(s).and_then(|v| v.get(k).copied().flatten());
            let (Some(&q), Some(v)) = (d.qs.get(s), at) else {
                return false;
            };
            self.can_step(&[d.motion.at(q)], k, v)
        })
    }

    /// Whether joint `k` can move from its coordinate `v` where the joints of `held` stand still.
    /// (Two steps: one alone could lead to the other way of closing the loop.)
    fn can_step(&self, held: &[CoordOverride], k: usize, v: f64) -> bool {
        let joint = self.design.motion_coordinate(k);
        let Some((lo, hi)) = joint.range else {
            return false;
        };
        let least = if self.design.motion_angular(k) {
            0.01
        } else {
            0.05
        };
        let step = (0.05 * (hi - lo)).max(least);
        let step = if v > 0.5 * (lo + hi) { -step } else { step };
        [step, 0.6 * step].iter().all(|by| {
            let mut at = held.to_vec();
            at.push(self.design.motion_ref(k).at(v + by));
            self.posing.closed(&at).is_some()
        })
    }

    /// Of the joints of one motion the one that drives it, or all that can where that is not
    /// clear. None can: `first`, whose sweep then says why, unless joints that it takes along
    /// (`loose`) or that an `at` holds could move out of its way.
    fn pick(&self, all: Vec<Drive>, first: usize, loose: bool) -> Vec<Drive> {
        let design = self.design;
        let (mut can, cannot): (Vec<Drive>, Vec<Drive>) =
            all.into_iter().partition(|d| d.followed(design));
        let none = can.is_empty() && !loose;
        let held = self.held().next().is_some();
        if none && !held {
            return cannot
                .into_iter()
                .filter(|d| d.motion.slot(design) == first)
                .collect();
        }
        let whole = can.iter().position(|d| {
            can.iter()
                .all(|o| o.motion == d.motion || d.covers(design, o.motion.slot(design)))
        });
        if let Some(i) = whole {
            can = vec![can.swap_remove(i)];
        }
        for d in cannot {
            // (Its sweep says where it is not decided.)
            if d.undecided && !can.iter().any(|o| o.covers(design, d.motion.slot(design))) {
                can.push(d);
                continue;
            }
            let Some(part) = self.as_far_as_followed(&d) else {
                continue;
            };
            // How far the sweeps take it, this one included.
            let mut looked = part;
            for t in can.iter().filter_map(|o| o.travel(d.motion.slot(design))) {
                looked = (looked.0.min(t.lo), looked.1.max(t.hi));
            }
            let open = (loose || held) && self.goes_on(&d, looked);
            if none && !open {
                continue;
            }
            // (The ends are not known any nearer.)
            let (lo, hi) = (part.0 + BEYOND, part.1 - BEYOND);
            let seen = |o: &Drive| {
                o.travel(d.motion.slot(design))
                    .is_some_and(|t| t.covers((lo, hi)))
            };
            if open || part.0 < part.1 && !can.iter().any(seen) {
                let mut cut = self.over(d.motion.slot(design), part);
                if open {
                    let shown = super::Shown::of(design, d.motion.slot(design));
                    cut.undersampled = Some(format!(
                        "{} #{} is swept from {} to {} only: farther on in its range other joints \
                         have to make way for it, and those poses are not looked at; put `at` on \
                         each joint that drives the machine",
                        design.mech_joints[d.motion.joint].kind.form(),
                        d.motion.number(design),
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
        can.sort_by_key(|d| d.motion.slot(design));
        can
    }

    /// Whether the drive of `d` may get beyond the stretch `looked` of its range where the joints
    /// that it pushes out of theirs stop at the ends. `false` only where that is certain just
    /// beyond the ends (what moves gets there first) and no sample farther on is found either.
    fn goes_on(&self, d: &Drive, looked: (f64, f64)) -> bool {
        let (lo, hi) = d.range;
        let outside = |q: f64| q < looked.0 - SAME || q > looked.1 + SAME;
        let ends = [(looked.0 - BEYOND).max(lo), (looked.1 + BEYOND).min(hi)];
        let beside = |q: f64| {
            self.may_reach(&[d.motion.at(q)])
                || (self.held()).any(|h| {
                    (self.along(h).into_iter())
                        .any(|v| self.may_reach(&[d.motion.at(q), self.design.motion_ref(h).at(v)]))
                })
        };
        ends.into_iter().any(|q| outside(q) && beside(q))
            || (0..d.qs.len()).filter(|&s| outside(d.qs[s])).any(|s| {
                let mut fixed: Vec<CoordOverride> = vec![d.motion.at(d.qs[s])];
                for (k, v) in d.values[s].iter().enumerate() {
                    let range = self.design.motion_coordinate(k).range;
                    if let (Some((lo, hi)), Some(v)) = (range, *v) {
                        if k != d.motion.slot(self.design) && (v < lo - SAME || v > hi + SAME) {
                            fixed.push(self.design.motion_ref(k).at(v.clamp(lo, hi)));
                        }
                    }
                }
                self.pushed_out(&fixed).is_some_and(|out| out.is_empty())
            })
    }

    /// The joints that stand at their `at` unless they are driven.
    fn held(&self) -> impl Iterator<Item = usize> + '_ {
        let stated = |j: &usize| self.design.motion_coordinate(*j).at.is_some();
        self.ranged.iter().copied().filter(stated)
    }

    /// Where a joint that an `at` holds may go to make way: a little to each side, and far.
    fn along(&self, h: usize) -> Vec<f64> {
        let joint = self.design.motion_coordinate(h);
        let Some((lo, hi)) = joint.range else {
            return Vec::new();
        };
        let at = joint.at.unwrap_or(0.0);
        let little = if self.design.motion_angular(h) {
            0.01
        } else {
            0.05
        };
        let far = (0..=4).map(|k| crate::range_sample::sample(lo, hi, k, 4));
        let near = [at - little, at + little].map(|v| v.clamp(lo, hi));
        near.into_iter().chain(far).collect()
    }

    /// Whether some pose with every joint in its range may have the coordinates `fixed`. On the way
    /// from the pose the solver finds to such a one, the last joint to get into its range stands at
    /// the end of it: each one that is out is put there. Where that closes and still leaves another
    /// one out, that one can get in only if it can move at all.
    fn may_reach(&self, fixed: &[CoordOverride]) -> bool {
        let Some(out) = self.pushed_out(fixed) else {
            return false;
        };
        out.is_empty()
            || out.iter().any(|&(k, _, end)| {
                let mut held = fixed.to_vec();
                held.push(self.design.motion_ref(k).at(end));
                self.pushed_out(&held)
                    .is_some_and(|still| still.iter().all(|&(m, v, _)| self.can_step(&held, m, v)))
            })
    }

    /// The joints that are out of their range in the pose with the coordinates `fixed`, each with
    /// its own and the end of the range that it is beyond. `None`: the loops do not close.
    fn pushed_out(&self, fixed: &[CoordOverride]) -> Option<Vec<(usize, f64, f64)>> {
        let design = self.design;
        let solved = self.posing.closed(fixed)?;
        let values = self.posing.values(&solved);
        let out = (0..design.slot_count()).filter_map(|k| {
            let (lo, hi) = design.motion_coordinate(k).range?;
            let v = design.motion_ref(k).value(&values)?;
            let is_counted = self.posing.geared.get(k).is_some_and(|g| *g);
            let v = if is_counted { v } else { counted(design, k, v) };
            (v < lo - SAME || v > hi + SAME).then_some((k, v, v.clamp(lo, hi)))
        });
        Some(out.collect())
    }

    /// The stretch of its range round the built pose that the others can follow drive `d` through.
    fn as_far_as_followed(&self, d: &Drive) -> Option<(f64, f64)> {
        let design = self.design;
        let from = d.motion.value(self.base_values)?;
        let from = counted(design, d.motion.slot(design), from);
        let [(mut lo, mut below), (mut hi, mut above)] = d.stretch(design, from);
        // The ends lie between two samples: look closer there, until no way is left.
        for _ in 0..CLOSER {
            if let Some(out) = below.filter(|out| lo - out > EXACT) {
                [(lo, below), _] = self
                    .beside(d.motion.slot(design), lo, out)
                    .stretch(design, lo);
            }
            if let Some(out) = above.filter(|out| out - hi > EXACT) {
                [_, (hi, above)] = self
                    .beside(d.motion.slot(design), hi, out)
                    .stretch(design, hi);
            }
        }
        Some((lo, hi))
    }
}

pub(super) fn at_samples(
    posing: &Posing<'_>,
    ranged: &[usize],
    base_values: &[Option<Vec<f64>>],
    j: usize,
    range: (f64, f64),
) -> Drive {
    use rayon::prelude::*;
    let (design, graph) = (posing.design, posing.graph);
    let driver = design.motion_ref(j);
    let route = Arc::new(Route::for_motion(driver, Vec::new(), range));
    // (Along a path as many more as its turning asks for: whole laps are one pose.)
    let (qs, mut undersampled) = initial_samples(design, driver, range);
    let (mut qs, unspun) = match undersampled {
        Some(_) => (qs, None),
        None => geared_samples(design, graph, driver, qs),
    };
    let mut range_failures = Vec::new();
    if !design.couples.is_empty() {
        let base = &posing.base.coords;
        let held = |k: usize| design.mech_joints[k].drivers().all(|a| a.is_some());
        let train = along::Turned::of(design, graph, (driver, &[j]), &held, false);
        range_failures = super::coupled::range_failures(design, &train, range, base);
        let result = super::coupled::Curves::of(design, &train, range, base)
            .and_then(|curves| {
                curves.split(design,&mut qs)?;
                if curves.probe_unknown(design, &train, &mut qs, |x| {
                    let p = crate::mechanism::solve_pose_on(design, graph, &route, x);
                    p.reached().then_some(p.coords)
                }) {
                    undersampled = Some("the coupling is driven through a loop or a mixed gear train. Halving the intervals cannot rule out other crossings between samples".into());
                }
                Ok(())
            });
        if let Err(why) = result {
            undersampled = Some(why.into());
            if qs.len() > super::MAX_SAMPLES
                || !design
                    .couples
                    .iter()
                    .any(|c| matches!(c.law, crate::mechanism::couple::Law::Formula(_)))
            {
                qs = initial_samples(design, driver, range).0;
            }
        }
    }
    // Where the path bends to and fro between two samples, what moves with it is looked for
    // there too.
    let between = along::path_rail(design, driver.joint)
        .filter(|_| ranged.len() > 1)
        .map(|rail| along::off_phase(rail, &qs))
        .unwrap_or_default();
    let poses: Vec<SweepSample> = qs.par_iter().map(|&v| posing.at(&route, v)).collect();
    let undecided = (qs.par_iter().zip(&poses))
        .filter(|(_, (p, _))| p.is_none())
        .filter_map(|(&v, _)| posing.stop(&route, v))
        .any(|s| !matches!(s.why, Halt::Ends | Halt::OutOfRange));
    let raw = |solved: &SolveResult| posing.values(solved);
    let probes: Vec<_> = poses
        .iter()
        .map(|(_, solved)| raw(solved))
        .chain(between.iter().map(|&v| raw(&posing.at(&route, v).1)))
        .collect();
    // A joint that comes back to where it was at the far end (a slider-crank's slide over a
    // symmetric crank range, a pivot turned a full turn) still moves in between. A pivot's turn
    // is compared modulo a full turn.
    let solved: Vec<Option<Vec<Option<Vec<f64>>>>> = poses
        .iter()
        .zip(&probes)
        .map(|((p, _), v)| p.as_ref().map(|_| v.clone()))
        .collect();
    let values = running_values((design, posing.geared), j, &qs, &solved, base_values);
    let travel = visited(design, &values);
    let moved_with = (ranged.iter().copied())
        .chain((!ranged.contains(&j)).then_some(j))
        .filter(|&k| {
            let at: Vec<f64> = probes
                .iter()
                .filter_map(|p| design.motion_ref(k).value(p))
                .collect();
            let first = at.first().copied();
            k == j
                || (design
                    .couples
                    .iter()
                    .any(|c| c.follower == design.motion_ref(k))
                    && travel
                        .get(k)
                        .is_some_and(|t| t.is_some_and(|span| span.hi - span.lo > SAME)))
                || (at.iter())
                    .any(|&b| first.is_some_and(|a| moved(design, posing.geared, k, (a, b))))
        })
        .collect();
    Drive {
        travel,
        motion: driver,
        range,
        qs,
        route,
        undersampled,
        range_failures,
        unspun,
        poses,
        moved_with,
        laps: 1,
        values,
        undecided,
    }
}

/// The joints that get through only a part of their range in the sweep of drive `j` from `lo` to
/// `hi`, itself included, as `(joint, from, to)`. `travel`: [`visited`] over the whole sweep.
pub(super) fn partly(
    design: &Design,
    (j, lo, hi): (usize, f64, f64),
    moved_with: &[usize],
    travel: &[Option<Travel>],
) -> Vec<(usize, f64, f64)> {
    moved_with
        .iter()
        .filter_map(|&k| {
            let whole = Travel {
                lo,
                hi,
                slack: (0., 0.),
            };
            let t = if k == j {
                whole
            } else {
                travel.get(k).copied().flatten()?
            };
            if design
                .couples
                .iter()
                .any(|c| c.follower == design.motion_ref(k))
            {
                return None;
            }
            let range = design.motion_coordinate(k).range?;
            (!t.covers(range)).then_some((k, t.lo, t.hi))
        })
        .collect()
}

/// Whether joint `k` stands elsewhere at `b` than at `a`. A turn read off the frames is the same a whole turn on;
/// that of a `geared` pivot is counted.
pub(super) fn moved(design: &Design, geared: &[bool], k: usize, (a, b): (f64, f64)) -> bool {
    let counts = geared.get(k).is_some_and(|g| *g);
    if design.motion_angular(k) && !counts {
        turned(a, b)
    } else {
        (a - b).abs() > SAME
    }
}

/// Whether two turns (rad) are different angles.
fn turned(a: f64, b: f64) -> bool {
    let d = (a - b).rem_euclid(std::f64::consts::TAU);
    d.min(std::f64::consts::TAU - d) > SAME
}

/// The coordinate of every joint at every sample: a pivot's turn as it runs along the sweep (not
/// wrapped into ±180°). `None` where the sample has no pose.
pub(super) fn running_values(
    (design, geared): (&Design, &[bool]),
    driver: usize,
    qs: &[f64],
    values: &[Option<Vec<Option<Vec<f64>>>>],
    base_values: &[Option<Vec<f64>>],
) -> Vec<Vec<Option<f64>>> {
    let turns = continuous_turns(design, driver, qs, values, base_values, geared);
    values
        .iter()
        .zip(turns)
        .map(|(v, turns)| {
            let Some(v) = v else { return Vec::new() };
            turns
                .into_iter()
                .enumerate()
                .map(|(k, t)| {
                    t.or_else(|| {
                        let motion = design.motion_ref(k);
                        if motion.component != 0
                            && design.mech_joints[motion.joint].kind.table().support
                        {
                            return None;
                        }
                        motion.value(v)
                    })
                })
                .collect()
        })
        .collect()
}

#[cfg(test)]
mod tests;
