//! For a pointer that rests with the part still away from it: another way to stand with the point
//! there, and the way to it.
//!
//! An open chain, such as an arm that has run into the end of a range, may stand in a wholly other
//! way: it is tried from other poses, and glides there with its joints turning evenly. A closed
//! loop in another branch is another machine. There a pose counts only if the rows lead to it from
//! the present one, moved bit by bit with every loop closed and every range kept: the branch is the
//! same by construction. This is what a point needs that first has to move away from the pointer,
//! which no step does that only comes nearer.

use std::collections::{BTreeMap, BTreeSet};

use nalgebra::DVector;

use super::step::Goal;
use super::{Coordinates, Drag, Grab, Mobility, Moved, Pose, Refused, Scope, Sight};
use super::{CLOSED_MM, SAME_POSE};
use crate::ir::MotionRef;

/// Into how many pieces the range of a row is cut on the way through closed loops.
const PIECES: f64 = 32.0;
/// An unknown that turns or travels more than this part of [`Drag::arm`] in one piece has jumped,
/// and the way ends before it.
const JUMP: f64 = 0.35;

impl Drag {
    /// For a pointer that rests with the part still away from it: another way to stand with the
    /// point there, if there is one that [`Drag::glide`] goes to. It is taken only if it leaves a
    /// tenth of the distance, so nothing flips for what is out of reach.
    pub fn other_way(
        &self,
        from: &Coordinates,
        grab: &Grab,
        sight: &Sight,
    ) -> Result<Option<Moved>, Refused> {
        let left = self.pull(from, grab, sight)?.left;
        let from = self.pose_of(from)?;
        let scope = self.behind(grab.member);
        if left <= sight.pixel {
            return Ok(None);
        }
        let goal = Goal::Point(grab, *sight);
        let found = if scope.cuts.is_empty() {
            self.by_other_poses(&from, grab, &scope, &goal, sight.pixel)
        } else {
            self.along_the_rows(&from, grab.member, &scope, &goal, sight.pixel)
        };
        // The nearest first: within a pixel or not, then the shortest way.
        let mut best: Option<(bool, f64, Moved)> = None;
        for found in found {
            // A target out of reach never gets that near, so nothing flips for it.
            if found.left >= 0.1 * left {
                continue;
            }
            let way = self.way(&scope.unknowns, &from, &found.pose);
            let rank = (found.left > sight.pixel, way);
            if best.as_ref().is_none_or(|(a, b, _)| rank < (*a, *b)) {
                best = Some((rank.0, rank.1, found));
            }
        }
        Ok(best.map(|(_, _, found)| found))
    }

    /// An open chain: where eight fixed poses end up when they are pulled.
    fn by_other_poses(
        &self,
        from: &Pose,
        grab: &Grab,
        scope: &Scope,
        goal: &Goal,
        pixel: f64,
    ) -> Vec<Moved> {
        // Eight ways to start: each joint at a quarter or at three quarters of its range, so
        // that any three of the first and any two of all come together in every way.
        const PATTERN: [u32; 7] = [1, 2, 4, 7, 3, 5, 6];
        let mut joints: Vec<(usize, f64, f64)> = Vec::new();
        for &(joint, component) in &scope.unknowns.of {
            let table = self.design.mech_joints[joint].kind.table();
            if table.support {
                continue;
            }
            let j = MotionRef { joint, component }.slot(&self.design);
            let turns = table.periodic(component);
            let half = std::f64::consts::PI;
            match self.range(j) {
                Some((low, high)) => joints.push((j, low, high)),
                None if turns => joints.push((j, -half, half)),
                None => {}
            }
        }
        let start = |s: u32, only: &dyn Fn(usize) -> bool| {
            let mut q = from.coordinates.clone();
            for (i, &(j, low, high)) in joints.iter().enumerate() {
                let far = (s & PATTERN[i % PATTERN.len()]).count_ones() % 2 == 1;
                if only(j) {
                    super::set_at(
                        &mut q,
                        j,
                        low + (high - low) * if far { 0.75 } else { 0.25 },
                    );
                }
            }
            for joints in &self.shared {
                let one = super::at(&q, joints[0]);
                joints
                    .iter()
                    .for_each(|&j| super::set_at(&mut q, j, self.beside(joints[0], one, j)));
            }
            self.pose(q, None)
        };
        // A joint whose axis goes through the point turns the part and leaves the point.
        let mut moving = BTreeSet::new();
        for s in 0..8 {
            let Some(pose) = start(s, &|_| true) else {
                continue;
            };
            let slope = self.point_slope(&pose, &scope.unknowns, grab);
            for (k, column) in slope.column_iter().enumerate() {
                if column.amax() > 0.0 {
                    let (joint, component) = scope.unknowns.of[k];
                    moving.insert(MotionRef { joint, component }.slot(&self.design));
                }
            }
        }
        (0..8)
            .filter_map(|s| {
                let at = start(s, &|j| moving.contains(&j))?;
                let inside = scope
                    .joints
                    .iter()
                    .all(|&j| self.inside(j, super::at(&at.coordinates, j)));
                inside.then(|| self.towards(at, scope, goal, 0.1 * pixel, 200))
            })
            .collect()
    }

    /// Closed loops: each row that moves the part, taken from here to both ends of its range;
    /// wherever on that way the point passes nearest, it is pulled from there.
    fn along_the_rows(
        &self,
        from: &Pose,
        member: usize,
        scope: &Scope,
        goal: &Goal,
        pixel: f64,
    ) -> Vec<Moved> {
        let Some(Mobility::Moves(rows)) = self.mobility.get(member) else {
            return Vec::new();
        };
        let values = self.row_values(from);
        let mut out = Vec::new();
        for &row in rows {
            let joint = self.rows[row].joint;
            let now = super::at(&from.coordinates, joint);
            let ends = self.range(joint).unwrap_or_else(|| {
                let half = self.width(joint) / 2.0;
                (now - half, now + half)
            });
            for end in [ends.0, ends.1] {
                let mut to = values.clone();
                to[row] = end;
                let mut passed = vec![from.clone()];
                self.walk_rows(from, scope, &to, 1.0, |pose| passed.push(pose.clone()));
                let away: Vec<f64> = passed.iter().map(|p| goal.left(p)).collect();
                for k in 1..passed.len() {
                    let nearest =
                        away[k] <= away[k - 1] && away.get(k + 1).is_none_or(|&a| away[k] < a);
                    if !nearest {
                        continue;
                    }
                    let found = self.towards(passed[k].clone(), scope, goal, 0.1 * pixel, 200);
                    // The pull was free to go anywhere near. What counts is where the rows lead
                    // from here, which has to be the same pose.
                    let to = self.row_values(&found.pose);
                    let Some(pose) = self.walk_rows(from, scope, &to, 1.0, |_| {}) else {
                        continue;
                    };
                    if self.way(&scope.unknowns, &pose, &found.pose).sqrt() <= SAME_POSE {
                        let left = goal.left(&pose);
                        out.push(Moved {
                            pose,
                            left,
                            ..found
                        });
                    }
                }
            }
        }
        out
    }

    /// The value of every row's joint, by row.
    fn row_values(&self, pose: &Pose) -> Vec<f64> {
        self.rows
            .iter()
            .map(|r| super::at(&pose.coordinates, r.joint))
            .collect()
    }

    /// The range of a joint, or what stands for one: a full turn, or the size of the machine.
    fn width(&self, joint: usize) -> f64 {
        match self.range(joint) {
            Some((low, high)) => high - low,
            None if self.design.motion_angular(joint) => std::f64::consts::TAU,
            None => self.arm,
        }
    }

    /// The pose `part` of the way on which the rows of `scope` go evenly from their values at
    /// `from` to those of `to` (by row), bit by bit with every loop closed again. `None` when the
    /// way does not get that far: a loop does not close, a range ends, or something jumps.
    fn walk_rows(
        &self,
        from: &Pose,
        scope: &Scope,
        to: &[f64],
        part: f64,
        mut passed: impl FnMut(&Pose),
    ) -> Option<Pose> {
        let rows: Vec<(usize, f64, f64)> = (0..self.rows.len())
            .filter(|&r| scope.joints.contains(&self.rows[r].joint))
            .map(|r| (r, super::at(&from.coordinates, self.rows[r].joint), to[r]))
            .collect();
        let pieces = (rows.iter())
            .map(|&(r, a, b)| ((b - a).abs() * PIECES / self.width(self.rows[r].joint)).ceil())
            .fold(1.0, f64::max);
        let whole = (part * pieces).floor();
        let marks = (1..=whole as usize)
            .map(|k| k as f64 / pieces)
            .chain((part * pieces > whole).then_some(part));
        let mut at = from.clone();
        // The last piece: what it changed, and how long it was.
        let mut last = (DVector::zeros(scope.unknowns.len()), 1.0);
        let mut done = 0.0;
        for mark in marks {
            let held: BTreeMap<usize, f64> = (rows.iter())
                .flat_map(|&(r, a, b)| {
                    let value = a + (b - a) * mark;
                    let row = &self.rows[r];
                    (row.joints.iter()).map(move |&j| (j, self.beside(row.joint, value, j)))
                })
                .collect();
            // As the piece before went: that keeps the branch where two of them cross.
            let ahead = &last.0 * ((mark - done) / last.1);
            let next = self.closed(&at, scope, &ahead, held)?;
            let went = DVector::from_iterator(
                scope.unknowns.len(),
                scope
                    .unknowns
                    .of
                    .iter()
                    .zip(&scope.unknowns.weight)
                    .map(|(&(j, c), w)| (next.coordinates[j][c] - at.coordinates[j][c]) * w),
            );
            if went.amax() > JUMP * self.arm {
                return None;
            }
            last = (went, mark - done);
            done = mark;
            at = next;
            passed(&at);
        }
        Some(at)
    }

    /// `part` (0 to 1) of the way from one pose to another that [`Drag::other_way`] gave. In an
    /// open chain all joints turn evenly, and every pose on the way is in all ranges, because both
    /// ends are. Through closed loops the rows move evenly and every pose on the way is closed and
    /// in range; `to` has to be where that way ends.
    pub fn glide(&self, from: &Coordinates, to: &Coordinates, part: f64) -> Result<Pose, Refused> {
        let (from, to) = (self.pose_of(from)?, self.pose_of(to)?);
        let part = part.clamp(0.0, 1.0);
        let moved = |k: usize| {
            let (j, c) = self.unknowns.of[k];
            let way = to.coordinates[j][c] - from.coordinates[j][c];
            (way * self.unknowns.weight[k]).abs() > CLOSED_MM
        };
        let scope = self.scope(|b| b.unknowns.iter().any(|&k| moved(k)));
        if scope.cuts.is_empty() {
            let mut q = from.coordinates.clone();
            for (q, to) in q.iter_mut().flatten().zip(to.coordinates.iter().flatten()) {
                *q += (to - *q) * part;
            }
            return self.pose_of(&q);
        }
        let pose = self.walk_rows(&from, &scope, &self.row_values(&to), part, |_| {});
        pose.filter(|p| part < 1.0 || self.way(&scope.unknowns, p, &to).sqrt() <= SAME_POSE)
            .ok_or(Refused::NoPose)
    }
}
