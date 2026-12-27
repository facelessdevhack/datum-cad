//! Letting go: the numbers for a pose, and the ranges a design has in the pose it is drawn in.

use std::collections::{BTreeMap, BTreeSet};

use super::step::AT_END;
use super::{Coordinates, Drag, Pose, Refused, Scope, CLOSED_MM, RANGE_SLACK, SAME_POSE};
use crate::assembly::{AssemblyGraph, Transform};
use crate::diag::Diagnostic;
use crate::eval::pose_outside_range;
use crate::ir::Design;
use crate::mechanism::{self, wrap_angle, EdgeMotion, FastWalk};

/// Numbers to write into the source, or to try, for a pose that was dragged.
#[derive(Clone, Debug, PartialEq)]
pub struct Numbers {
    /// By row, its value as the source has it: millimetres or degrees, of a `rail_along` the
    /// length along the path. All rows of what was moved.
    pub rows: Vec<(usize, f64)>,
    /// The joints that moved and have a position in the source that is no row: with these numbers
    /// theirs would contradict.
    pub released: Vec<usize>,
    /// The pose a build with these numbers gives.
    pub pose: Pose,
    /// A linkage was dragged past its dead point: the numbers put it on its other side.
    pub other_side: bool,
}

impl Drag {
    /// The numbers for a pose, rounded as the panel rounds (0.001 mm, 0.01°) and to the inside of
    /// every range; with more digits where a loop does not close or leaves a range at those.
    /// `None` when a build gets to no such pose.
    pub fn let_go(&self, at: &Coordinates) -> Result<Option<Numbers>, Refused> {
        let at = self.pose_of(at)?;
        let moved = |k: usize| {
            let (j, c) = self.unknowns.of[k];
            let way = at.coordinates[j][c] - self.home.coordinates[j][c];
            (way * self.unknowns.weight[k]).abs() > CLOSED_MM
        };
        let scope = self.scope(|b| b.unknowns.iter().any(|&k| moved(k)));
        let rows: Vec<usize> = (0..self.rows.len())
            .filter(|&r| scope.joints.contains(&self.rows[r].joint))
            .collect();
        let set: BTreeSet<usize> = rows
            .iter()
            .flat_map(|&r| &self.rows[r].joints)
            .copied()
            .collect();
        let released: Vec<usize> = (scope.joints.iter().copied())
            .filter(|j| self.placed[*j] && !set.contains(j))
            .collect();
        let mut other_side = None;
        for more in 0..=6 {
            let near: Vec<[f64; 2]> = (rows.iter())
                .map(|&r| self.rounded(self.rows[r].joint, &at, more))
                .collect();
            for values in either(&near) {
                let numbers = |pose: Pose, other_side: bool| Numbers {
                    rows: rows.iter().copied().zip(values.iter().copied()).collect(),
                    released: released.clone(),
                    pose,
                    other_side,
                };
                let held: BTreeMap<usize, f64> = (rows.iter().zip(&values))
                    .flat_map(|(&r, &v)| self.rows[r].joints.iter().map(move |&j| (j, v)))
                    .map(|(j, v)| (j, self.coordinate(j, v)))
                    .collect();
                let ranged = |pose: &Pose| {
                    let inside = |&j: &usize| self.inside(j, pose.coordinates[j][0]);
                    scope.joints.iter().all(inside)
                };
                let here = self.with_loops_closed(&at.coordinates, &at, &scope, &held);
                let Some(here) = here.filter(ranged) else {
                    continue;
                };
                let Some(built) = self.built(&scope, &held, &at.coordinates).filter(ranged) else {
                    continue;
                };
                if self.apart(&here, &built) <= SAME_POSE {
                    return Ok(Some(numbers(built, false)));
                }
                other_side.get_or_insert_with(|| numbers(built, true));
            }
            // More digits put it on no other side.
            if other_side.is_some() {
                break;
            }
        }
        Ok(other_side)
    }

    /// Why [`Drag::let_go`] has no numbers for `at`, at the joint it is about: one that is
    /// outside of its range there (`E0773`), else one that closes a loop (`E0776`). `None`:
    /// nothing has a position.
    pub fn no_numbers(&self, at: &Coordinates) -> Option<Diagnostic> {
        let outside = self.joints_here().into_iter().find_map(|j| {
            let spec = &self.design.mech_joints[j];
            let now = at.get(j)?.first().copied()?;
            let (low, high) = spec.range.filter(|_| !self.inside(j, now))?;
            // As the source writes it: a `rail_along`'s lengths along the path.
            let drawn = mechanism::shown_value(&self.design, j, 0.0);
            let why = pose_outside_range(spec.kind, (low + drawn, high + drawn), now + drawn)?;
            Some(Diagnostic::error(why, spec.span).with_code("E0773"))
        });
        outside.or_else(|| {
            let closing = self.walk.cuts.iter().find_map(|c| c.joint);
            let j = closing.or_else(|| self.joints_here().first().copied())?;
            let why = "no rounded numbers give this pose: the loops of the linkage do not close, \
                       or a joint they move leaves its range";
            let span = self.design.mech_joints.get(j)?.span;
            Some(Diagnostic::error(why, span).with_code("E0776"))
        })
    }

    /// The two values with this many digits more than the panel shows that are next to where the
    /// joint is, the nearer one first, both inside its range.
    fn rounded(&self, joint: usize, at: &Pose, more: i32) -> [f64; 2] {
        let turns = self.design.mech_joints[joint].kind.is_angular();
        let mut now = at.coordinates[joint][0];
        if turns && self.range(joint).is_none() {
            now = wrap_angle(now);
        }
        let shown = self.shown(joint, now);
        let grid = 10f64.powi(if turns { 2 } else { 3 } + more);
        // To the last digit, as `E0773` has it.
        let inside = |v: f64| {
            let v = self.coordinate(joint, v);
            (self.range(joint)).is_none_or(|(low, high)| low - 1e-12 <= v && v <= high + 1e-12)
        };
        let (below, above) = ((shown * grid).floor() / grid, (shown * grid).ceil() / grid);
        let (near, far) = if shown - below <= above - shown {
            (below, above)
        } else {
            (above, below)
        };
        match (inside(near), inside(far)) {
            (true, true) => [near, far],
            (true, false) => [near, near],
            (false, true) => [far, far],
            (false, false) => [shown, shown],
        }
    }

    /// A coordinate as the source writes it: millimetres or degrees, of a `rail_along` the length
    /// along the path.
    pub fn shown(&self, joint: usize, coordinate: f64) -> f64 {
        let shown = mechanism::shown_value(&self.design, joint, coordinate);
        if self.weight(joint) != 1.0 {
            shown.to_degrees()
        } else {
            shown
        }
    }

    /// The other way round: the coordinate the compiler makes of a value in the source.
    pub fn coordinate(&self, joint: usize, shown: f64) -> f64 {
        if self.weight(joint) != 1.0 {
            crate::units::quantity_from_literal(shown, "deg").map_or(f64::NAN, |q| q.value)
        } else {
            shown - mechanism::shown_value(&self.design, joint, 0.0)
        }
    }

    /// The pose the compiler gives with the `held` joints at their values, what else is in their
    /// blocks without a position, and everything outside as the source has it.
    /// The turn of a joint that closes a loop is the one next to `near`, as it was dragged there.
    fn built(
        &self,
        scope: &Scope,
        held: &BTreeMap<usize, f64>,
        near: &Coordinates,
    ) -> Option<Pose> {
        let mut design = self.design.clone();
        for (j, spec) in design.mech_joints.iter_mut().enumerate() {
            spec.at = match held.get(&j) {
                Some(v) => Some(*v),
                None if scope.joints.contains(&j) => None,
                None => self.given[j],
            };
        }
        let found = mechanism::solve_geometric_pose(&design, &self.graph, &[]);
        let pose = self.pose(found.coords, Some(near));
        let open = self.how_open(&pose.coordinates);
        let closed = open.iter().zip(&self.open).all(|(is, may)| is <= may);
        (closed && pose.members.iter().flatten().all(Transform::is_finite)).then_some(pose)
    }

    /// How far apart two poses put a part, at most (mm; a turn on the arm of the machine).
    fn apart(&self, a: &Pose, b: &Pose) -> f64 {
        let mut most: f64 = 0.0;
        for (a, b) in a.members.iter().flatten().zip(b.members.iter().flatten()) {
            for i in 0..3 {
                most = most.max((a.trans[i] - b.trans[i]).abs());
                for j in 0..3 {
                    most = most.max((a.rot[i][j] - b.rot[i][j]).abs() * self.arm);
                }
            }
        }
        most
    }

    /// Take the ranges of joints a parameter sets from the design with that parameter at the
    /// pose the parts are drawn in: a design may narrow a range to the value it stands at.
    ///
    /// `drawn` compiles the design with these joints at coordinate 0 (a `rail_along` at its home).
    /// Its ranges count only if it is the same machine: the same joints in the same places, and
    /// at the coordinates of this one every part where it is here.
    pub fn widen(&mut self, mut drawn: impl FnMut(&[usize]) -> Option<(Design, AssemblyGraph)>) {
        let set: Vec<usize> = (self.rows.iter())
            .filter(|r| r.parameter.is_some())
            .flat_map(|r| r.joints.iter().copied())
            .filter(|&j| self.home.coordinates[j][0].abs() > 1e-9)
            .collect();
        let narrow = |drag: &Drag| -> Vec<usize> {
            let at_end = |j: &usize| {
                let (now, range) = (drag.home.coordinates[*j][0], drag.range(*j));
                range.is_some_and(|(low, high)| now - low <= AT_END || high - now <= AT_END)
            };
            set.iter().copied().filter(at_end).collect()
        };
        if narrow(self).is_empty() {
            return;
        }
        if let Some((design, graph)) = drawn(&set) {
            self.take_ranges(&design, &graph, &set);
        }
        if set.len() > 1 {
            for j in narrow(self) {
                if let Some((design, graph)) = drawn(&[j]) {
                    self.take_ranges(&design, &graph, &[j]);
                }
            }
        }
    }

    fn take_ranges(&mut self, design: &Design, graph: &AssemblyGraph, joints: &[usize]) {
        if !self.is_same_machine(design, graph) {
            return;
        }
        for &j in joints {
            let now = self.home.coordinates[j][0];
            let theirs = design.mech_joints[j].range;
            if theirs
                .is_none_or(|(low, high)| low - RANGE_SLACK <= now && now <= high + RANGE_SLACK)
            {
                self.design.mech_joints[j].range = theirs;
            }
        }
    }

    fn is_same_machine(&self, design: &Design, graph: &AssemblyGraph) -> bool {
        let kinds = |d: &Design| d.mech_joints.iter().map(|j| j.kind).collect::<Vec<_>>();
        if kinds(design) != kinds(&self.design)
            || graph.edges != self.graph.edges
            || graph.parts.len() != self.graph.parts.len()
        {
            return false;
        }
        let same = |a: &Transform, b: &Transform| {
            let turned = (a.rot.iter().flatten().zip(b.rot.iter().flatten()))
                .all(|(a, b)| (a - b).abs() * self.arm <= CLOSED_MM);
            turned && (a.trans.iter().zip(&b.trans)).all(|(a, b)| (a - b).abs() <= CLOSED_MM)
        };
        let zero: Coordinates = (self.home.coordinates.iter())
            .map(|q| vec![0.0; q.len()])
            .collect();
        let walk = FastWalk::build(design, graph, &zero);
        let edges = walk.tree.len() == self.walk.tree.len()
            && (walk.tree.iter().zip(&self.walk.tree)).all(|(a, b)| {
                let motion = match (&a.motion, &b.motion) {
                    (
                        EdgeMotion::Joint {
                            joint: i,
                            f_from: from,
                            f_to: to,
                            ..
                        },
                        EdgeMotion::Joint {
                            joint,
                            f_from,
                            f_to,
                            ..
                        },
                    ) => i == joint && same(from, f_from) && same(to, f_to),
                    (EdgeMotion::Fixed(_), EdgeMotion::Fixed(_)) => true,
                    _ => false,
                };
                (a.connector, a.parent, a.child) == (b.connector, b.parent, b.child) && motion
            });
        let loops = walk.cuts.len() == self.walk.cuts.len()
            && (walk.cuts.iter().zip(&self.walk.cuts)).all(|(a, b)| {
                a.connector == b.connector && same(&a.f_a, &b.f_a) && same(&a.f_b, &b.f_b)
            });
        let there = walk.place(design, &self.home.coordinates);
        let stands = (there.iter().zip(&self.home.members)).all(|(a, b)| match (a, b) {
            (Some(a), Some(b)) => same(a, b),
            (a, b) => a.is_none() && b.is_none(),
        });
        edges && loops && stands
    }
}

/// Every way to take one of two values each, the first ones first. With more than four pairs only
/// one is taken from the other side at a time.
fn either(pairs: &[[f64; 2]]) -> Vec<Vec<f64>> {
    let of = |other: &dyn Fn(usize) -> bool| -> Vec<f64> {
        (pairs.iter().enumerate())
            .map(|(i, pair)| pair[usize::from(other(i))])
            .collect()
    };
    let mut out: Vec<Vec<f64>> = if pairs.len() <= 4 {
        let mut ways: Vec<u32> = (0..1 << pairs.len()).collect();
        ways.sort_by_key(|w| w.count_ones());
        ways.iter().map(|w| of(&|i| w >> i & 1 == 1)).collect()
    } else {
        let one_other = (0..pairs.len()).map(|k| of(&|i| i == k));
        std::iter::once(of(&|_| false)).chain(one_other).collect()
    };
    out.dedup();
    out
}
