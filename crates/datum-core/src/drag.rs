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
use crate::ir::{Design, MotionRef};
use crate::mechanism::{
    near_component, read_coordinates, wrap_angle, CoordinateReach, EdgeMotion, FastWalk,
};

mod model;
mod release;
mod step;
mod way;

pub use release::Numbers;
use step::Goal;

/// A pose is shown only if every loop closes this well (mm; turns on a 10 mm arm).
pub const CLOSED_MM: f64 = 1e-6;
/// What two poses may be apart and still count as one (mm).
const SAME_POSE: f64 = 1e-3;
/// How far past its range a coordinate counts as inside, as for `E0777`.
const RANGE_SLACK: f64 = 1e-7;
/// How near (mm or rad) to the end of its range a joint that holds a part back stands.
const NAMED_END: f64 = 1e-4;
/// Steps per question. More bring nothing: the next question goes on where this one ended.
const STEPS: usize = 4;
/// Which equations and joints depend on others.
const DEPENDENT: f64 = 1e-4;

/// The coordinates of every mechanism joint, as [`Design::mech_joints`] has them: also of one
/// that closes a loop, as its frames show it.
pub type Coordinates = Vec<Vec<f64>>;

/// The value of a drag row in a pose, in mm or radians.
pub fn coordinate(q: &[Vec<f64>], slot: usize) -> Option<f64> {
    let m = MotionRef::from_slot(slot, q.len());
    q.get(m.joint)?.get(m.component).copied()
}

fn at(q: &[Vec<f64>], slot: usize) -> f64 {
    coordinate(q, slot).unwrap_or(f64::NAN)
}

fn set_at(q: &mut [Vec<f64>], slot: usize, value: f64) {
    let m = MotionRef::from_slot(slot, q.len());
    q[m.joint][m.component] = value;
}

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

/// A member as the drawing between two poses moves it: seen from the member it hangs on.
#[derive(Clone, Debug, PartialEq)]
pub struct GlideEdge {
    pub parent: usize,
    pub child: usize,
    /// The origin of the joint in scene coordinates, mm.
    pub origin: [f64; 3],
    /// Its +Z there, a unit vector.
    pub axis: [f64; 3],
    /// The pivot that turns it about that, and its sense seen from the parent.
    turn: Option<(usize, f64)>,
}

impl GlideEdge {
    /// How far it turns about its axis on the way between two poses, seen from its parent: rad,
    /// right-handed, whole turns counted. 0 for one that does not turn on a pivot.
    pub fn turned(&self, from: &Coordinates, to: &Coordinates) -> f64 {
        let Some((joint, sense)) = self.turn else {
            return 0.0;
        };
        let at = |q: &Coordinates| q.get(joint).and_then(|c| c.first()).copied();
        at(from).zip(at(to)).map_or(0.0, |(a, b)| sense * (b - a))
    }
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
    resting: Vec<usize>,
    /// The joints of one parameter, where it sets more than one.
    shared: Vec<Vec<usize>>,
    mobility: Vec<Mobility>,
}

impl Drag {
    /// The pose the drag starts from: the one of the source.
    pub fn home(&self) -> &Pose {
        &self.home
    }

    /// What the drawing between two poses goes by, parent before child. A fixed child uses its own
    /// origin.
    pub fn glide_tree(&self) -> impl Iterator<Item = GlideEdge> + '_ {
        self.walk.tree.iter().filter_map(|edge| {
            let home = self.home.members.get(edge.child)?.as_ref()?;
            let (at, turn) = match &edge.motion {
                EdgeMotion::Joint {
                    joint,
                    from_is_a,
                    f_to,
                    ..
                } => {
                    let sense = if *from_is_a { 1.0 } else { -1.0 };
                    let kind = self.design.mech_joints.get(*joint).map(|j| j.kind);
                    let turn = kind
                        .is_some_and(|k| k.table().axial_turn())
                        .then_some((*joint, sense));
                    (home.compose(f_to), turn)
                }
                EdgeMotion::Fixed(_) => (*home, None),
            };
            Some(GlideEdge {
                parent: edge.parent,
                child: edge.child,
                origin: at.trans,
                axis: at.rot.map(|row| row[2]),
                turn,
            })
        })
    }

    /// The joints whose value can be set: first those a parameter sets, then in the order of the
    /// source.
    pub fn rows(&self) -> &[Row] {
        &self.rows
    }

    /// The `rest` joints that still move while every other joint stands still, once for each way.
    pub fn resting(&self) -> &[usize] {
        &self.resting
    }

    /// What each member does, by member of the connector graph.
    pub fn mobility(&self) -> &[Mobility] {
        &self.mobility
    }

    /// The range of a joint as the drag knows it: the design's, or a wider one
    /// ([`Drag::widen`]).
    pub fn range(&self, joint: usize) -> Option<(f64, f64)> {
        self.design.motion_coordinate(joint).range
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
    fn pose(&self, mut q: Coordinates, near: Option<&Coordinates>) -> Option<Pose> {
        if !self.valid_coordinates(&q) {
            return None;
        }
        self.walk.couple(&self.design, &mut q)?;
        let members = self.walk.place(&self.design, &q);
        for f in &self.followers {
            let driven = |m| self.walk.coupling(m).is_some() || self.walk.leads(m);
            if self
                .design
                .motion_slots(f.joint)
                .all(|s| driven(self.design.motion_ref(s)))
            {
                continue;
            }
            let before = near.and_then(|n| n.get(f.joint));
            if let Some(read) = self.read(f, &members, before.map(Vec::as_slice)) {
                for (component, (v, x)) in q[f.joint].iter_mut().zip(read).enumerate() {
                    if !driven(MotionRef {
                        joint: f.joint,
                        component,
                    }) {
                        *v = x;
                    }
                }
            } else if self.design.mech_joints[f.joint]
                .kind
                .table()
                .may_be_singular()
            {
                return None;
            }
        }
        (self.valid_coordinates(&q) && q.iter().flatten().all(|v| v.is_finite())).then_some(Pose {
            coordinates: q,
            members,
        })
    }

    /// A follower's coordinates in this arrangement.
    fn read(
        &self,
        f: &Follower,
        members: &[Option<Transform>],
        near: Option<&[f64]>,
    ) -> Option<Vec<f64>> {
        let a = members.get(f.a.0).copied().flatten()?.compose(&f.a.1);
        let b = members.get(f.b.0).copied().flatten()?.compose(&f.b.1);
        let motion = a.inverse().compose(&b);
        let mut read = read_coordinates(
            &self.design,
            f.joint,
            &motion,
            near.and_then(|q| q.first().copied()),
        )?;
        let spec = &self.design.mech_joints[f.joint];
        for (c, turn) in read.iter_mut().enumerate() {
            if spec.kind.angular(c) {
                *turn = match near.and_then(|q| q.get(c)) {
                    Some(near) => near + wrap_angle(*turn - near),
                    None => near_component(spec, c, *turn),
                };
            }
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
            self.walk.loop_rows(&self.design, c, q, &members, &mut rows);
            out.push(rows.iter().fold(0.0, |m: f64, v| m.max(v.abs())));
        }
        out
    }

    /// The coordinate joint `to` has where joint `of`, which one parameter sets with it, has
    /// `value`: the parameter is the same, and a `rail_along` counts from its carriage's home.
    fn beside(&self, of: usize, value: f64, to: usize) -> f64 {
        if of == to {
            return value;
        }
        let home =
            |j| crate::mechanism::shown_value(&self.design, self.design.motion_ref(j).joint, 0.0);
        value + (home(of) - home(to))
    }

    /// The factor that makes a coordinate of `joint` an `x`.
    fn weight(&self, joint: usize) -> f64 {
        if self.design.motion_angular(joint) {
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

    /// Of every turn in `coordinates` take the one next to the turn in `near`, which leaves every
    /// part where it is: coordinates read from frames are all within half a turn of 0.
    pub fn turns_next_to(&self, coordinates: &mut Coordinates, near: &Coordinates) {
        let joints = coordinates.iter_mut().zip(near);
        for (j, (joint, (q, near))) in self.design.mech_joints.iter().zip(joints).enumerate() {
            if self
                .design
                .couples
                .iter()
                .any(|c| c.follower.joint == j || c.leader.joint == j)
            {
                continue;
            }
            for (c, (v, near)) in q.iter_mut().zip(near).enumerate() {
                if joint.kind.angular(c) {
                    *v = near + wrap_angle(*v - near);
                }
            }
        }
    }

    fn valid_coordinates(&self, coordinates: &Coordinates) -> bool {
        self.design
            .mech_joints
            .iter()
            .zip(coordinates)
            .all(|(m, q)| m.kind.table().accepts(q))
    }

    /// The pose with these coordinates, if it is one.
    pub fn pose_of(&self, coordinates: &Coordinates) -> Result<Pose, Refused> {
        let fits = coordinates.len() == self.home.coordinates.len()
            && (coordinates.iter().zip(&self.home.coordinates))
                .all(|(q, home)| q.len() == home.len() && q.iter().all(|v| v.is_finite()));
        if !fits {
            return Err(Refused::NoPose);
        }
        let pose = self
            .pose(coordinates.clone(), Some(coordinates))
            .ok_or(Refused::NoPose)?;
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
        // Where no limit holds anything back, the solver's multipliers are all noise, and one of
        // them looks like a limit: only a joint that stands at an end is at one.
        if let End::Stopped { by } = &mut end {
            by.retain(|&j| {
                let now = at(&pose.coordinates, j);
                (self.range(j))
                    .is_some_and(|(low, high)| now - low <= NAMED_END || high - now <= NAMED_END)
            });
        }
        Moved { pose, left, end }
    }
}

#[cfg(test)]
mod tests;
