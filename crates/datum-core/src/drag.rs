//! MOVING A MECHANISM BY HAND: a part of an assembly is held by one point, the point follows
//! the pointer, and everything the joints connect it with follows along.
//!
//! ```text
//!  pose ─► linearise ─► quadratic program (Clarabel) ─► close the loops exactly ─► check ─► pose
//!            │            point near the line of sight     (mechanism::levenberg_      closed, in
//!            │            loops stay closed                 marquardt, from here)       range, nearer:
//!            │            joints stay in their ranges                                   else half the
//!            └ closures, joint coordinates, the point                                   step
//! ```
//!
//! [`Drag`] holds what one design has in common for all questions and no pose: every question
//! brings the coordinates it starts from. So an answer depends on its question alone.
//!
//! The joints that may move have no position here: what `at` says in the source is the pose the
//! drag starts from. Which coordinates the solver moves follows from the walk through the
//! connectors. A joint that closes a loop is none of them, whether or not it is the one that a
//! parameter sets; its coordinate is read from its two frames.
//!
//! Lengths and turns are weighed against each other by the size of the machine ([`Drag::arm`]):
//! below, `x` is a length for every unknown.

use std::collections::BTreeSet;

use nalgebra::Vector3;

use crate::assembly::{AssemblyGraph, Transform};
use crate::ir::{Design, MechKind};
use crate::mechanism::{near_range, read_coordinates, wrap_angle, CoordinateReach, FastWalk};

mod model;
mod release;
mod step;

pub use release::Numbers;
use step::Goal;

/// A pose is shown only if every loop closes this well (mm; turns on a 10 mm arm).
pub const CLOSED_MM: f64 = 1e-6;
/// How far past its range a coordinate counts as inside, as for `E0777`.
const RANGE_SLACK: f64 = 1e-7;
/// Steps per question. More bring nothing: the next question goes on where this one ended.
const STEPS: usize = 4;
/// Which equations and joints depend on others.
const DEPENDENT: f64 = 1e-4;

/// The coordinates of every mechanism joint, as [`Design::mech_joints`] has them: also of one
/// that closes a loop, as its frames show it.
pub type Coordinates = Vec<Vec<f64>>;

/// Where everything is.
#[derive(Clone, Debug, PartialEq)]
pub struct Pose {
    pub coordinates: Coordinates,
    /// By member of the connector graph; `None` for one nothing connects.
    pub members: Vec<Option<Transform>>,
}

/// Where a part is held.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Grab {
    /// The member of the connector graph.
    pub member: usize,
    /// The point, in the member's own coordinates.
    pub point: [f64; 3],
}

/// What a pointer on a screen gives: a line and no point.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Sight {
    /// A point on the line of sight.
    pub from: [f64; 3],
    pub direction: [f64; 3],
    /// How long a pixel is where the part is held, in mm.
    pub pixel: f64,
}

/// The answer to one question.
#[derive(Clone, Debug, PartialEq)]
pub struct Moved {
    pub pose: Pose,
    /// How far the point is from the line of sight, or the joint from its value (mm, rad).
    pub left: f64,
    pub end: End,
}

/// How a question ended.
#[derive(Clone, Debug, PartialEq)]
pub enum End {
    Reached,
    /// The same question from here comes nearer.
    Underway,
    /// Nothing comes nearer.
    Stopped {
        /// The joints at the end of their range that hold it back.
        by: Vec<usize>,
    },
}

/// A joint whose value can be set. All rows together fix the pose, and none of them could be
/// computed from the others.
#[derive(Clone, Debug, PartialEq)]
pub struct Row {
    pub joint: usize,
    /// The joints that take the value: this one, and those with the same parameter.
    pub joints: Vec<usize>,
    /// The key of the parameter that sets it unchanged ([`SetBy::Parameter`]).
    pub parameter: Option<String>,
}

/// What a member does when something is dragged.
#[derive(Clone, Debug, PartialEq)]
pub enum Mobility {
    /// It moves with these rows (indices into [`Drag::rows`]).
    Moves(Vec<usize>),
    /// It could only slide on what it is set down on.
    SetDown,
    Fixed,
}

/// Why there is no answer.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Refused {
    /// The coordinates are not those of a pose of this design.
    NoPose,
    /// There is no such member or row, or a number is none.
    NoGoal,
}

impl std::fmt::Display for Refused {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str(match self {
            Refused::NoPose => "these coordinates are no pose of the design",
            Refused::NoGoal => "there is no such part or joint to move there",
        })
    }
}

/// The unknowns of the solver, or the part of them a question is about.
#[derive(Clone, Debug, Default)]
struct Unknowns {
    /// `(joint, component)`.
    of: Vec<(usize, usize)>,
    /// What each moves.
    reach: Vec<CoordinateReach>,
    /// The cuts of the loops each is in. One that carries a whole loop only reaches it.
    loops: Vec<Vec<usize>>,
    /// `x` = this times the coordinate.
    weight: Vec<f64>,
    cost: Vec<f64>,
}

impl Unknowns {
    fn len(&self) -> usize {
        self.of.len()
    }

    fn only(&self, wanted: impl Fn(usize) -> bool) -> Unknowns {
        let picked: Vec<usize> = (0..self.len()).filter(|&k| wanted(k)).collect();
        Unknowns {
            of: picked.iter().map(|&k| self.of[k]).collect(),
            reach: picked.iter().map(|&k| self.reach[k].clone()).collect(),
            loops: picked.iter().map(|&k| self.loops[k].clone()).collect(),
            weight: picked.iter().map(|&k| self.weight[k]).collect(),
            cost: picked.iter().map(|&k| self.cost[k]).collect(),
        }
    }
}

/// A joint whose coordinate follows from where its two frames are.
#[derive(Clone, Debug)]
struct Follower {
    joint: usize,
    a: (usize, Transform),
    b: (usize, Transform),
}

/// Unknowns that only move together: a loop, two loops with a part in common, joints that share a
/// parameter, or one joint of an open chain.
#[derive(Clone, Debug, Default)]
struct Block {
    unknowns: Vec<usize>,
    /// Every joint with a coordinate in it, also the followers.
    joints: Vec<usize>,
    cuts: Vec<usize>,
}

/// What a question is about: some blocks as one.
struct Scope {
    unknowns: Unknowns,
    joints: Vec<usize>,
    cuts: Vec<usize>,
}

/// See the module.
#[derive(Clone, Debug)]
pub struct Drag {
    /// The design, without a position for the joints.
    design: Design,
    graph: AssemblyGraph,
    /// The positions of the joints in the design.
    given: Vec<Option<f64>>,
    /// Whether the source gives one, also where a tried value took its place.
    placed: Vec<bool>,
    walk: FastWalk,
    unknowns: Unknowns,
    followers: Vec<Follower>,
    blocks: Vec<Block>,
    /// The size of the machine: the length that weighs a turn against a travel (mm).
    arm: f64,
    /// How open each loop may be: [`CLOSED_MM`], but the compiler's 1 µm for one that the source
    /// does not close better either.
    open: Vec<f64>,
    home: Pose,
    rows: Vec<Row>,
    /// The joints of one parameter, where it sets more than one.
    shared: Vec<Vec<usize>>,
    mobility: Vec<Mobility>,
}

impl Drag {
    /// The pose the drag starts from: the one of the source.
    pub fn home(&self) -> &Pose {
        &self.home
    }

    /// The joints whose value can be set: first those a parameter sets, then in the order of the
    /// source.
    pub fn rows(&self) -> &[Row] {
        &self.rows
    }

    /// What each member does, by member of the connector graph.
    pub fn mobility(&self) -> &[Mobility] {
        &self.mobility
    }

    /// The range of a joint as the drag knows it: the design's, or a wider one
    /// ([`Drag::widen`]).
    pub fn range(&self, joint: usize) -> Option<(f64, f64)> {
        self.design.mech_joints.get(joint)?.range
    }

    fn scope(&self, wanted: impl Fn(&Block) -> bool) -> Scope {
        let blocks: Vec<&Block> = self.blocks.iter().filter(|b| wanted(b)).collect();
        let picked: BTreeSet<usize> = blocks.iter().flat_map(|b| &b.unknowns).copied().collect();
        Scope {
            unknowns: self.unknowns.only(|k| picked.contains(&k)),
            joints: blocks.iter().flat_map(|b| &b.joints).copied().collect(),
            cuts: blocks.iter().flat_map(|b| &b.cuts).copied().collect(),
        }
    }

    /// The blocks that move a member.
    fn behind(&self, member: usize) -> Scope {
        let moves = |k: usize| {
            let mut edges = self.unknowns.reach[k].edges.iter();
            edges.any(|&e| self.walk.tree[e].child == member)
        };
        self.scope(|b| b.unknowns.iter().any(|&k| moves(k)))
    }

    /// The pose at the solver's coordinates `q`. The turn of a follower is the one next to `near`,
    /// so that it does not jump by a full turn; without one it is the one next to its range.
    fn pose(&self, mut q: Coordinates, near: Option<&Coordinates>) -> Pose {
        self.walk.couple(&self.design, &mut q);
        let members = self.walk.place(&self.design, &q);
        for f in &self.followers {
            let driven = self.walk.couplings.iter().any(|c| c.pivot == f.joint);
            if driven {
                continue;
            }
            let before = near.and_then(|n| n.get(f.joint));
            if let Some(read) = self.read(f, &members, before.and_then(|v| v.first().copied())) {
                q[f.joint] = read;
            }
        }
        Pose {
            coordinates: q,
            members,
        }
    }

    /// A follower's coordinates in this arrangement.
    fn read(
        &self,
        f: &Follower,
        members: &[Option<Transform>],
        near: Option<f64>,
    ) -> Option<Vec<f64>> {
        let a = members.get(f.a.0).copied().flatten()?.compose(&f.a.1);
        let b = members.get(f.b.0).copied().flatten()?.compose(&f.b.1);
        let motion = a.inverse().compose(&b);
        let mut read = read_coordinates(&self.design, f.joint, &motion, near);
        let spec = &self.design.mech_joints[f.joint];
        if let (true, Some(turn)) = (spec.kind.is_angular(), read.first_mut()) {
            *turn = match near {
                Some(near) => near + wrap_angle(*turn - near),
                None => near_range(spec, *turn),
            };
        }
        Some(read)
    }

    /// The largest closure residual of each loop at the coordinates `q`.
    fn how_open(&self, q: &Coordinates) -> Vec<f64> {
        let members = self.walk.place(&self.design, q);
        let mut out = Vec::new();
        let mut rows = Vec::new();
        for c in &self.walk.cuts {
            rows.clear();
            FastWalk::cut_residuals(c, &members, &mut rows);
            out.push(rows.iter().fold(0.0, |m: f64, v| m.max(v.abs())));
        }
        out
    }

    /// The factor that makes a coordinate of `joint` an `x`.
    fn weight(&self, joint: usize) -> f64 {
        if self.design.mech_joints[joint].kind.is_angular() {
            self.arm
        } else {
            1.0
        }
    }

    /// Pull the point that is held towards the line of sight, a few steps far.
    pub fn pull(&self, from: &Coordinates, grab: &Grab, sight: &Sight) -> Result<Moved, Refused> {
        let from = self.pose_of(from)?;
        let given = [grab.point, sight.from, sight.direction];
        if !given.iter().flatten().all(|v| v.is_finite())
            || Vector3::from(sight.direction).norm() < 1e-9
            || !(sight.pixel > 0.0 && sight.pixel.is_finite())
            || from.members.get(grab.member).copied().flatten().is_none()
        {
            return Err(Refused::NoGoal);
        }
        let scope = self.behind(grab.member);
        let goal = Goal::Point(grab, *sight);
        Ok(self.towards(from, &scope, &goal, 0.1 * sight.pixel, STEPS))
    }

    /// Bring the joint of a row to `value` (a coordinate: mm or rad), or a few steps towards it,
    /// with every other row where it is.
    pub fn set(&self, from: &Coordinates, row: usize, value: f64) -> Result<Moved, Refused> {
        let from = self.pose_of(from)?;
        let row = self.rows.get(row).ok_or(Refused::NoGoal)?;
        if !value.is_finite() {
            return Err(Refused::NoGoal);
        }
        let scope = self.scope(|b| b.joints.contains(&row.joint));
        Ok(self.towards(from, &scope, &Goal::Value { row, value }, 1e-9, STEPS))
    }

    /// The pose with these coordinates, if it is one.
    pub fn pose_of(&self, coordinates: &Coordinates) -> Result<Pose, Refused> {
        let fits = coordinates.len() == self.home.coordinates.len()
            && (coordinates.iter().zip(&self.home.coordinates))
                .all(|(q, home)| q.len() == home.len() && q.iter().all(|v| v.is_finite()));
        if !fits {
            return Err(Refused::NoPose);
        }
        let pose = self.pose(coordinates.clone(), Some(coordinates));
        let open = self.how_open(&pose.coordinates);
        let closed = open.iter().zip(&self.open).all(|(is, may)| is <= may);
        closed.then_some(pose).ok_or(Refused::NoPose)
    }

    fn towards(&self, from: Pose, scope: &Scope, goal: &Goal, near: f64, steps: usize) -> Moved {
        let mut pose = from;
        let mut left = goal.left(&pose);
        let mut end = End::Underway;
        if scope.unknowns.len() == 0 {
            end = End::Stopped { by: Vec::new() };
        }
        for _ in 0..steps {
            if left <= near {
                end = End::Reached;
            }
            if end != End::Underway {
                break;
            }
            match self.step(&pose, scope, goal) {
                Ok((next, by)) => {
                    pose = next;
                    let now = goal.left(&pose);
                    // A hundredth of a pixel is no progress any more.
                    if now > near && left - now < 0.1 * near {
                        end = End::Stopped { by };
                    }
                    left = now;
                }
                Err(by) => end = End::Stopped { by },
            }
        }
        if left <= near {
            end = End::Reached;
        }
        Moved { pose, left, end }
    }

    /// For a pointer that rests with the part still away from it: another way to stand with the
    /// point there, if there is one. Only for an open chain, such as an arm that has run into the
    /// end of a range; a loop in another branch is another machine. [`Drag::glide`] goes there.
    pub fn other_way(
        &self,
        from: &Coordinates,
        grab: &Grab,
        sight: &Sight,
    ) -> Result<Option<Moved>, Refused> {
        let left = self.pull(from, grab, sight)?.left;
        let from = self.pose_of(from)?;
        let scope = self.behind(grab.member);
        if !scope.cuts.is_empty() || left <= sight.pixel {
            return Ok(None);
        }
        // Eight ways to start: each joint at a quarter or at three quarters of its range, so
        // that any three of the first and any two of all come together in every way.
        const PATTERN: [u32; 7] = [1, 2, 4, 7, 3, 5, 6];
        let mut joints: Vec<(usize, f64, f64)> = Vec::new();
        for &(j, _) in &scope.unknowns.of {
            let turns = self.design.mech_joints[j].kind == MechKind::Pivot;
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
                    q[j][0] = low + (high - low) * if far { 0.75 } else { 0.25 };
                }
            }
            for joints in &self.shared {
                let one = q[joints[0]][0];
                joints.iter().for_each(|&j| q[j][0] = one);
            }
            self.pose(q, None)
        };
        // A joint whose axis goes through the point turns the part and leaves the point.
        let mut moving = BTreeSet::new();
        for s in 0..8 {
            let slope = self.point_slope(&start(s, &|_| true), &scope.unknowns, grab);
            for (k, column) in slope.column_iter().enumerate() {
                if column.amax() > 0.0 {
                    moving.insert(scope.unknowns.of[k].0);
                }
            }
        }
        let goal = Goal::Point(grab, *sight);
        let mut best: Option<(bool, f64, Moved)> = None;
        for s in 0..8 {
            let at = start(s, &|j| moving.contains(&j));
            let inside = scope
                .joints
                .iter()
                .all(|&j| self.inside(j, at.coordinates[j][0]));
            if !inside {
                continue;
            }
            let found = self.towards(at, &scope, &goal, 0.1 * sight.pixel, 200);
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

    /// `part` (0 to 1) of the way between two poses of an open chain, all joints turning evenly.
    /// Every pose on the way is in all ranges, because both ends are.
    pub fn glide(&self, from: &Coordinates, to: &Coordinates, part: f64) -> Result<Pose, Refused> {
        let (from, to) = (self.pose_of(from)?, self.pose_of(to)?);
        let mut q = from.coordinates.clone();
        for (q, to) in q.iter_mut().flatten().zip(to.coordinates.iter().flatten()) {
            *q += (to - *q) * part.clamp(0.0, 1.0);
        }
        self.pose_of(&q)
    }
}

#[cfg(test)]
mod tests;
