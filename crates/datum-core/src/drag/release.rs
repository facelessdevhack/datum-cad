//! Letting go: the numbers for a pose, and the ranges a design has in the pose it is drawn in.

use std::collections::{BTreeMap, BTreeSet};

use super::step::AT_END;
use super::{Block, Coordinates, Drag, Pose, Refused, Row, Scope};
use super::{CLOSED_MM, RANGE_SLACK, SAME_POSE};
use crate::assembly::{AssemblyGraph, Transform};
use crate::diag::Diagnostic;
use crate::eval::pose_outside_range;
use crate::ir::Design;
use crate::mechanism::{self, wrap_angle, EdgeMotion, FastWalk};

/// What a loop that is closed leaves open for the joints in it that have no value of their own (mm).
const LOOSE_MM: f64 = 1e-4;

/// Numbers to write into the source, or to try, for a pose that was dragged.
#[derive(Clone, Debug, PartialEq)]
pub struct Numbers {
    /// By row, its value as the source has it: millimetres or degrees, of a `rail_along` the
    /// length along the path. All rows of what does not stand at home.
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
    ///
    /// `exact`, by row: a value to the last digit, as the source has it. It is not rounded if the
    /// pose is one with it. What moves with these rows is numbered also where it stands at home.
    pub fn let_go(
        &self,
        at: &Coordinates,
        exact: &BTreeMap<usize, f64>,
    ) -> Result<Option<Numbers>, Refused> {
        let at = self.pose_of(at)?;
        let named = |b: &Block| {
            let mut rows = exact.keys().filter_map(|&r| self.rows.get(r));
            rows.any(|row| b.joints.contains(&row.joint))
        };
        let scope = self.scope(|b| named(b) || self.is_moved(b, &self.home, &at));
        let numbers = self.numbers(&at, &scope, exact);
        Ok(numbers.or_else(|| self.numbers(&at, &scope, &BTreeMap::new())))
    }

    /// The joints of everything that moves with something that stands elsewhere in `b` than in `a`.
    pub fn moved_between(
        &self,
        a: &Coordinates,
        b: &Coordinates,
    ) -> Result<BTreeSet<usize>, Refused> {
        let (a, b) = (self.pose_of(a)?, self.pose_of(b)?);
        let scope = self.scope(|block| self.is_moved(block, &a, &b));
        Ok(scope.joints.into_iter().collect())
    }

    fn is_moved(&self, block: &Block, a: &Pose, b: &Pose) -> bool {
        let (a, b) = (&a.coordinates, &b.coordinates);
        let of_block = |row: &&Row| block.joints.contains(&row.joint);
        let mut rows = self.rows.iter().filter(of_block);
        rows.any(|row| self.is_elsewhere(row.joint, a, b))
            || block.unknowns.iter().any(|&k| {
                let (j, c) = self.unknowns.of[k];
                ((b[j][c] - a[j][c]) * self.unknowns.weight[k]).abs() > LOOSE_MM
            })
    }

    /// Whether a joint has another position in `b` than in `a`.
    pub fn is_elsewhere(&self, joint: usize, a: &Coordinates, b: &Coordinates) -> bool {
        let at = |q: &Coordinates| super::coordinate(q, joint);
        let way = at(a).zip(at(b)).map(|(a, b)| (b - a) * self.weight(joint));
        way.is_none_or(|way| way.abs() > CLOSED_MM)
    }

    /// Whether a joint has a position in the design, from the source or given in its place.
    pub fn is_given(&self, joint: usize) -> bool {
        self.given.get(joint).is_some_and(Option::is_some)
    }

    /// Whether the source gives a joint a position.
    pub fn is_placed(&self, joint: usize) -> bool {
        self.placed.get(joint).is_some_and(|placed| *placed)
    }

    fn numbers(&self, at: &Pose, scope: &Scope, exact: &BTreeMap<usize, f64>) -> Option<Numbers> {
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
                .map(|&r| {
                    let row = &self.rows[r];
                    let exact = exact.get(&r).filter(|v| self.may_be(row, **v));
                    exact.map_or_else(|| self.rounded(row, at, more), |v| [*v, *v])
                })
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
                    let inside = |&j: &usize| self.inside(j, super::at(&pose.coordinates, j));
                    scope.joints.iter().all(inside)
                };
                let here = self.with_loops_closed(&at.coordinates, at, scope, &held);
                let Some(here) = here.filter(ranged) else {
                    continue;
                };
                let Some(built) = self.built(scope, &held, &at.coordinates).filter(ranged) else {
                    continue;
                };
                if self.apart(&here, &built) <= SAME_POSE {
                    return Some(numbers(built, false));
                }
                other_side.get_or_insert_with(|| numbers(built, true));
            }
            // More digits put it on no other side.
            if other_side.is_some() {
                break;
            }
        }
        other_side
    }

    /// Whether every joint of a row may be given this value, to the last digit, as `E0773` has it.
    fn may_be(&self, row: &Row, shown: f64) -> bool {
        row.joints.iter().all(|&joint| {
            let v = self.coordinate(joint, shown);
            (self.range(joint)).is_none_or(|(low, high)| low - 1e-12 <= v && v <= high + 1e-12)
        })
    }

    /// Why [`Drag::let_go`] has no numbers for `at`, at the joint it is about: one that is
    /// outside of its range there (`E0773`), else one that closes a loop (`E0776`). `None`:
    /// nothing has a position.
    pub fn no_numbers(&self, at: &Coordinates) -> Option<Diagnostic> {
        let outside = self.joints_here().into_iter().find_map(|j| {
            let motion = self.design.motion_ref(j);
            let spec = &self.design.mech_joints[motion.joint];
            let now = super::coordinate(at, j)?;
            let (low, high) = self.range(j).filter(|_| !self.inside(j, now))?;
            // As the source writes it: a `rail_along`'s lengths along the path.
            let drawn = mechanism::shown_value(&self.design, motion.joint, 0.0);
            let why = pose_outside_range(
                spec.kind,
                motion.component,
                (low + drawn, high + drawn),
                now + drawn,
            )?;
            Some(Diagnostic::error(why, spec.span).with_code("E0773"))
        });
        outside.or_else(|| {
            let closing = self.walk.cuts.iter().find_map(|c| c.joint);
            let j = closing.or_else(|| self.joints_here().first().copied())?;
            let why = "no rounded numbers give this pose: the loops of the linkage do not close, \
                       or a joint they move leaves its range";
            let span = self
                .design
                .mech_joints
                .get(self.design.motion_ref(j).joint)?
                .span;
            Some(Diagnostic::error(why, span).with_code("E0776"))
        })
    }

    /// The two values with this many digits more than the panel shows that are next to where the
    /// joint of the row is, the nearer one first, both inside every range.
    fn rounded(&self, row: &Row, at: &Pose, more: i32) -> [f64; 2] {
        let joint = row.joint;
        let turns = self.design.motion_angular(joint);
        let mut now = super::at(&at.coordinates, joint);
        if turns && self.range(joint).is_none() {
            if let Some(turns) = self.numbered_over(joint) {
                now = wrap_angle(now / turns) * turns;
            }
        }
        let shown = self.shown(joint, now);
        let grid = 10f64.powi(if turns { 2 } else { 3 } + more);
        let inside = |v: f64| self.may_be(row, v);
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

    /// Over how many turns, half of them to either side, a pivot without a range is numbered: after so many every gear that
    /// turns with it stands as before. `None`: as far as it was turned.
    pub fn numbered_over(&self, joint: usize) -> Option<f64> {
        let motion = self.design.motion_ref(joint);
        if motion.component != 0 {
            return None;
        }
        let home = mechanism::gears::turns_until_home(&self.design, &self.graph, motion.joint);
        home.map(|turns| turns as f64)
    }

    /// A coordinate as the source writes it: millimetres or degrees, of a `rail_along` the length
    /// along the path.
    pub fn shown(&self, joint: usize, coordinate: f64) -> f64 {
        let shown = mechanism::shown_value(
            &self.design,
            self.design.motion_ref(joint).joint,
            coordinate,
        );
        if self.design.motion_angular(joint) {
            shown.to_degrees()
        } else {
            shown
        }
    }

    /// The other way round: the coordinate the compiler makes of a value in the source.
    pub fn coordinate(&self, joint: usize, shown: f64) -> f64 {
        if self.design.motion_angular(joint) {
            crate::units::quantity_from_literal(shown, "deg").map_or(f64::NAN, |q| q.value)
        } else {
            shown - mechanism::shown_value(&self.design, self.design.motion_ref(joint).joint, 0.0)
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
        for j in 0..design.mech_joints.len() {
            let mut coordinates: Vec<_> = design.mech_joints[j].coordinates().collect();
            for (s, c) in design.motion_slots(j).zip(&mut coordinates) {
                c.at = match held.get(&s) {
                    Some(v) => Some(*v),
                    None if scope.joints.contains(&s) => None,
                    None => self.given[s],
                };
            }
            design.mech_joints[j].set_coordinates(&coordinates);
        }
        let found = mechanism::solve_geometric_pose(&design, &self.graph, &[]);
        // (A train may turn a held joint elsewhere.)
        let stands = |(&j, v): (&usize, &f64)| {
            let is = super::coordinate(&found.coords, j);
            is.is_some_and(|is| (is - v).abs() <= 1e-6)
        };
        if !held.iter().all(stands) {
            return None;
        }
        let pose = self.pose(found.coords, Some(near))?;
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
            .filter(|&j| super::at(&self.home.coordinates, j).abs() > 1e-9)
            .collect();
        let narrow = |drag: &Drag| -> Vec<usize> {
            let at_end = |j: &usize| {
                let (now, range) = (super::at(&drag.home.coordinates, *j), drag.range(*j));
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
            let now = super::at(&self.home.coordinates, j);
            let theirs = design.motion_coordinate(j).range;
            if theirs
                .is_none_or(|(low, high)| low - RANGE_SLACK <= now && now <= high + RANGE_SLACK)
            {
                let m = self.design.motion_ref(j);
                let spec = &mut self.design.mech_joints[m.joint];
                let mut coordinates: Vec<_> = spec.coordinates().collect();
                if let Some(c) = coordinates.get_mut(m.component) {
                    c.range = theirs;
                }
                spec.set_coordinates(&coordinates);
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
