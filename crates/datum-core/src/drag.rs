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

use std::collections::{BTreeMap, BTreeSet};

use clarabel::algebra::CscMatrix;
use clarabel::solver::{
    DefaultSettings, DefaultSolver, IPSolver, NonnegativeConeT, SolverStatus, ZeroConeT,
};
use nalgebra::{DMatrix, DVector, Matrix3, RowDVector, Vector3};

use crate::assembly::{AssemblyGraph, Transform};
use crate::ir::{Design, MechKind};
use crate::joints::{JointSource, SetBy};
use crate::mechanism::{
    self, coordinate_count, jacobian, levenberg_marquardt, near_range, read_coordinates,
    wrap_angle, CoordinateReach, EdgeMotion, FastWalk, FD_STEP,
};

/// A pose is shown only if every loop closes this well (mm; turns on a 10 mm arm).
pub const CLOSED_MM: f64 = 1e-6;
/// How far past its range a coordinate counts as inside, as for `E0777`.
const RANGE_SLACK: f64 = 1e-7;
/// A joint this near to the end of its range stands at the end.
const AT_END: f64 = 1e-6;
/// The furthest one step moves an unknown, as a part of [`Drag::arm`]: 0.35 rad.
const STEP_LIMIT: f64 = 0.35;
/// A step in which nothing moves further than this (mm) is none.
const STILL: f64 = 1e-7;
/// Steps per question. More bring nothing: the next question goes on where this one ended.
const STEPS: usize = 4;
/// How often a step that closes no loop or comes no nearer is halved.
const HALVINGS: usize = 10;
/// Closing the loops after a step starts so near that a few iterations do it, or none do.
const CLOSING_ITERATIONS: usize = 12;
/// Movement along the line of sight costs a little, or an arm drifts into the depth.
const DEPTH_COST: f64 = 1e-3;
/// What all movement costs beside the distance to the pointer, so that no more moves than has to.
const MOVE_COST: f64 = 1e-6;
/// How much dearer a part slides on what it only rests on.
const REST_COST: f64 = 100.0;
/// Slopes come from differences over [`FD_STEP`]: below this they are rounding (mm per mm or rad).
const ROUNDING: f64 = 1e-5;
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

enum Goal<'a> {
    /// The point to the line of sight.
    Point(&'a Grab, Sight),
    /// A row to a value, every other row of its blocks where it is.
    Value { row: &'a Row, value: f64 },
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
    /// What can be moved in the deliverable `graph` of `design`, from the pose the source gives it.
    /// `sources` says what sets the joints ([`crate::joints::JointReport::sources`]). `None` when
    /// no joint can move.
    pub fn new(design: &Design, graph: &AssemblyGraph, sources: &[JointSource]) -> Option<Drag> {
        let parameters: Vec<Option<&str>> = (sources.iter())
            .map(|source| match &source.set_by {
                SetBy::Parameter { key, .. } => Some(key.as_str()),
                _ => None,
            })
            .collect();
        let solved = crate::assembly::solve(design, graph);
        let mut free = design.clone();
        for joint in &mut free.mech_joints {
            joint.at = None;
        }
        let zero: Coordinates = (design.mech_joints.iter())
            .map(|m| vec![0.0; coordinate_count(m.kind)])
            .collect();
        let walk = FastWalk::build(&free, graph, &zero);
        let above = edges_above(&walk, graph.parts.len());
        let loops: Vec<Vec<usize>> = (walk.cuts.iter())
            .map(|c| only_in_one(&above[c.member_a], &above[c.member_b]))
            .collect();
        let sliding = rests_in_loops(&free, &walk, &loops);

        let mut drag = Drag {
            given: design.mech_joints.iter().map(|m| m.at).collect(),
            placed: (design.mech_joints.iter().enumerate())
                .map(|(j, m)| match sources.get(j) {
                    Some(source) => source.position.is_some(),
                    None => m.at.is_some(),
                })
                .collect(),
            graph: graph.clone(),
            unknowns: Unknowns::default(),
            followers: followers(&walk),
            blocks: Vec::new(),
            arm: 0.0,
            open: Vec::new(),
            home: Pose {
                coordinates: solved.coords,
                members: Vec::new(),
            },
            rows: Vec::new(),
            shared: Vec::new(),
            mobility: Vec::new(),
            design: free,
            walk,
        };
        drag.home = drag.pose(drag.home.coordinates.clone(), None);
        for (read, given) in drag.home.coordinates.iter_mut().zip(&drag.given) {
            // A joint that closes a loop was read from its frames, not to the last digit.
            if let (Some(read), Some(given)) = (read.first_mut(), given) {
                if (*read - given).abs() <= RANGE_SLACK {
                    *read = *given;
                }
            }
        }
        drag.arm = drag.size();
        drag.open = drag.how_open(&drag.home.coordinates);
        for open in &mut drag.open {
            *open = if *open <= CLOSED_MM { CLOSED_MM } else { 1e-3 };
        }
        for e in &drag.walk.tree {
            let EdgeMotion::Joint { joint, .. } = e.motion else {
                continue;
            };
            let kind = drag.design.mech_joints[joint].kind;
            let rest = kind == MechKind::Rest;
            let driven = drag.walk.couplings.iter().any(|c| c.pivot == joint);
            if driven || (rest && !sliding.contains(&joint)) {
                continue;
            }
            for component in 0..coordinate_count(kind) {
                let turns = kind.is_angular() || component == 2;
                drag.unknowns.of.push((joint, component));
                drag.unknowns.reach.push(drag.walk.reach(joint));
                drag.unknowns.loops.push(Vec::new());
                (drag.unknowns.weight).push(if turns { drag.arm } else { 1.0 });
                (drag.unknowns.cost).push(if rest { REST_COST } else { 1.0 } * MOVE_COST);
            }
        }
        if drag.unknowns.len() == 0 {
            return None;
        }
        let in_graph = drag.joints_here();
        let mut of_parameter: BTreeMap<&str, Vec<usize>> = BTreeMap::new();
        for &j in &in_graph {
            if let Some(Some(name)) = parameters.get(j) {
                of_parameter.entry(name).or_default().push(j);
            }
        }
        drag.shared = (of_parameter.values())
            .filter(|joints| joints.len() > 1)
            .cloned()
            .collect();
        drag.find_blocks(&loops);
        drag.find_rows(&in_graph, &parameters);
        Some(drag)
    }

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

    /// The joints of this deliverable that have a value: all but the rests.
    fn joints_here(&self) -> Vec<usize> {
        let on_the_way = self.walk.tree.iter().filter_map(|e| match e.motion {
            EdgeMotion::Joint { joint, .. } => Some(joint),
            EdgeMotion::Fixed(_) => None,
        });
        let closing = self.walk.cuts.iter().filter_map(|c| c.joint);
        let all: BTreeSet<usize> = on_the_way.chain(closing).collect();
        (all.into_iter())
            .filter(|&j| self.design.mech_joints[j].kind != MechKind::Rest)
            .collect()
    }

    /// The largest distance between two joints: the box round their origins in the pose of the
    /// source. A machine of one joint counts as 100 mm.
    fn size(&self) -> f64 {
        let mut low = [f64::INFINITY; 3];
        let mut high = [f64::NEG_INFINITY; 3];
        for e in &self.walk.tree {
            let EdgeMotion::Joint { f_to, .. } = &e.motion else {
                continue;
            };
            if let Some(Some(child)) = self.home.members.get(e.child) {
                let origin = child.compose(f_to).trans;
                for k in 0..3 {
                    low[k] = low[k].min(origin[k]);
                    high[k] = high[k].max(origin[k]);
                }
            }
        }
        let size = (0..3).map(|k| (high[k] - low[k]).powi(2)).sum::<f64>();
        let size = size.sqrt();
        if size.is_finite() && size >= 10.0 {
            size
        } else {
            100.0
        }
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

    /// Say which unknowns are in which loop, and put together what can only move together
    /// ([`Block`]).
    fn find_blocks(&mut self, loops: &[Vec<usize>]) {
        // By joint, the first unknown it moves with: its own, or the one its loop has.
        let own = |joint: usize| -> Option<usize> {
            let rail = self.walk.couplings.iter().find(|c| c.pivot == joint);
            let joint = rail.map_or(joint, |c| c.rail);
            self.unknowns.of.iter().position(|&(j, _)| j == joint)
        };
        let mut in_loop: Vec<Vec<usize>> = Vec::new();
        for edges in loops {
            let joints = edges
                .iter()
                .filter_map(|&e| match self.walk.tree[e].motion {
                    EdgeMotion::Joint { joint, .. } => own(joint),
                    EdgeMotion::Fixed(_) => None,
                });
            in_loop.push(joints.collect());
        }
        // Every component of a joint is in the loops the joint is in.
        let mut loops_of = vec![Vec::new(); self.unknowns.len()];
        for (cut, first) in in_loop.iter().enumerate() {
            let joints: BTreeSet<usize> = first.iter().map(|&k| self.unknowns.of[k].0).collect();
            for (k, (joint, _)) in self.unknowns.of.iter().enumerate() {
                if joints.contains(joint) {
                    loops_of[k].push(cut);
                }
            }
        }
        let mut block: Vec<usize> = (0..self.unknowns.len()).collect();
        let mut join = |of: &[usize]| {
            let Some(to) = of.iter().map(|&k| block[k]).min() else {
                return;
            };
            let from: BTreeSet<usize> = of.iter().map(|&k| block[k]).collect();
            for b in &mut block {
                if from.contains(b) {
                    *b = to;
                }
            }
        };
        for (joint, _) in &self.unknowns.of {
            let of_joint: Vec<usize> = (0..self.unknowns.len())
                .filter(|&k| self.unknowns.of[k].0 == *joint)
                .collect();
            join(&of_joint);
        }
        for unknowns in &in_loop {
            join(unknowns);
        }
        // Where a joint is: with its own unknown, or in the loop it closes.
        let with = |joint: usize| -> Option<usize> {
            own(joint).or_else(|| {
                let cut = self.walk.cuts.iter().position(|c| c.joint == Some(joint))?;
                in_loop[cut].first().copied()
            })
        };
        for joints in &self.shared {
            let unknowns: Vec<usize> = joints.iter().filter_map(|&j| with(j)).collect();
            join(&unknowns);
        }
        let mut out: BTreeMap<usize, Block> = BTreeMap::new();
        for (k, &b) in block.iter().enumerate() {
            out.entry(b).or_default().unknowns.push(k);
        }
        for joint in self.joints_here() {
            if let Some(b) = with(joint).and_then(|k| out.get_mut(&block[k])) {
                b.joints.push(joint);
            }
        }
        for (cut, unknowns) in in_loop.iter().enumerate() {
            if let Some(b) = unknowns.first().and_then(|&k| out.get_mut(&block[k])) {
                b.cuts.push(cut);
            }
        }
        self.blocks = out.into_values().collect();
        self.unknowns.loops = loops_of;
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
}

/// By member, the tree edges between it and the ground.
fn edges_above(walk: &FastWalk, members: usize) -> Vec<Vec<usize>> {
    let mut above = vec![Vec::new(); members];
    for (k, e) in walk.tree.iter().enumerate() {
        above[e.child] = above[e.parent].clone();
        above[e.child].push(k);
    }
    above
}

/// The edges between two members: those above one of them and not above both.
fn only_in_one(a: &[usize], b: &[usize]) -> Vec<usize> {
    let shared = a.iter().zip(b).take_while(|(x, y)| x == y).count();
    a[shared..].iter().chain(&b[shared..]).copied().collect()
}

/// The rests in a closed loop with a joint: only these can slide while something is dragged.
fn rests_in_loops(design: &Design, walk: &FastWalk, loops: &[Vec<usize>]) -> BTreeSet<usize> {
    let joints = |loop_edges: &[usize], cut: usize| -> Vec<usize> {
        let tree = loop_edges
            .iter()
            .filter_map(|&e| match walk.tree[e].motion {
                EdgeMotion::Joint { joint, .. } => Some(joint),
                EdgeMotion::Fixed(_) => None,
            });
        tree.chain(walk.cuts[cut].joint).collect()
    };
    // Loops with an edge in common are one: some loop goes through any two of its edges.
    let mut groups: Vec<(BTreeSet<usize>, Vec<usize>)> = Vec::new();
    for (cut, edges) in loops.iter().enumerate() {
        let mut group = (edges.iter().copied().collect(), joints(edges, cut));
        let (with, without): (Vec<_>, Vec<_>) =
            (groups.into_iter()).partition(|(others, _)| !others.is_disjoint(&group.0));
        for (edges, joints) in with {
            group.0.extend(edges);
            group.1.extend(joints);
        }
        groups = without;
        groups.push(group);
    }
    let rests = |j: &usize| design.mech_joints[*j].kind == MechKind::Rest;
    (groups.into_iter())
        .filter(|(_, joints)| !joints.iter().all(rests))
        .flat_map(|(_, joints)| joints.into_iter().filter(rests).collect::<Vec<_>>())
        .collect()
}

/// The joints whose coordinate no unknown is: those that close a loop, and the pinions.
fn followers(walk: &FastWalk) -> Vec<Follower> {
    let closing = walk.cuts.iter().filter_map(|c| {
        Some(Follower {
            joint: c.joint?,
            a: (c.member_a, c.f_a),
            b: (c.member_b, c.f_b),
        })
    });
    let driven = walk.tree.iter().filter_map(|e| match &e.motion {
        EdgeMotion::Joint {
            joint,
            from_is_a,
            f_from,
            f_to,
        } if walk.couplings.iter().any(|c| c.pivot == *joint) => {
            let (from, to) = ((e.parent, *f_from), (e.child, *f_to));
            let (a, b) = if *from_is_a { (from, to) } else { (to, from) };
            Some(Follower {
                joint: *joint,
                a,
                b,
            })
        }
        _ => None,
    });
    closing.chain(driven).collect()
}

/// The design near one pose, as a linear function of the unknowns `x` of a scope.
struct Linear {
    /// How the closures of the loops change.
    closures: DMatrix<f64>,
    /// How the first coordinate of each joint of the scope changes (as `x`: a turn times
    /// [`Drag::arm`]).
    joints: BTreeMap<usize, RowDVector<f64>>,
}

impl Drag {
    /// The factor that makes a coordinate of `joint` an `x`.
    fn weight(&self, joint: usize) -> f64 {
        if self.design.mech_joints[joint].kind.is_angular() {
            self.arm
        } else {
            1.0
        }
    }

    /// Go through the arrangements with one unknown after the other moved a little.
    fn each_nudged(
        &self,
        at: &Pose,
        unknowns: &Unknowns,
        mut seen: impl FnMut(usize, &[Option<Transform>]),
    ) {
        let mut q = at.coordinates.clone();
        let mut members = at.members.clone();
        for (k, (&of, reach)) in unknowns.of.iter().zip(&unknowns.reach).enumerate() {
            let both = (&at.members[..], &mut members[..]);
            (self.walk).nudged(&self.design, &mut q, (of, reach), both, |m| seen(k, m));
        }
    }

    fn linear(&self, at: &Pose, unknowns: &Unknowns, joints: &[usize]) -> Linear {
        let n = unknowns.len();
        let mut now = Vec::new();
        // By equation, the cut it is of.
        let mut of_cut = Vec::new();
        for (cut, c) in self.walk.cuts.iter().enumerate() {
            FastWalk::cut_residuals(c, &at.members, &mut now);
            of_cut.resize(now.len(), cut);
        }
        let of = (&unknowns.of[..], &unknowns.reach[..]);
        let slopes = jacobian(&self.design, &self.walk, &at.coordinates, of, &now);
        let closures = DMatrix::from_fn(now.len(), n, |i, k| {
            let slope = slopes[i * n + k];
            if slope.abs() > ROUNDING && unknowns.loops[k].contains(&of_cut[i]) {
                slope / unknowns.weight[k]
            } else {
                0.0
            }
        });
        let mut out = BTreeMap::new();
        for &j in joints {
            let mut row = RowDVector::zeros(n);
            if let Some(k) = unknowns.of.iter().position(|&of| of == (j, 0)) {
                row[k] = 1.0;
            }
            out.insert(j, row);
        }
        let followers: Vec<(&Follower, f64)> = (self.followers.iter())
            .filter(|f| joints.contains(&f.joint))
            .filter_map(|f| Some((f, *at.coordinates.get(f.joint)?.first()?)))
            .collect();
        if !followers.is_empty() {
            self.each_nudged(at, unknowns, |k, members| {
                for &(f, value) in &followers {
                    let moved = self.read(f, members, Some(value));
                    if let (Some(v), Some(row)) = (moved, out.get_mut(&f.joint)) {
                        let slope = (v[0] - value) / FD_STEP * self.weight(f.joint);
                        if slope.abs() > ROUNDING {
                            row[k] = slope / unknowns.weight[k];
                        }
                    }
                }
            });
        }
        Linear {
            closures,
            joints: out,
        }
    }

    /// The equations that joints of one parameter keep one value.
    fn alike(&self, linear: &Linear) -> Vec<RowDVector<f64>> {
        let mut out = Vec::new();
        for joints in &self.shared {
            let rows: Vec<_> = joints.iter().filter_map(|j| linear.joints.get(j)).collect();
            out.extend(rows.windows(2).map(|pair| pair[1] - pair[0]));
        }
        out
    }

    /// The directions the unknowns can move in with every loop closed, as orthonormal columns.
    fn freedom(&self, linear: &Linear) -> DMatrix<f64> {
        let n = linear.closures.ncols();
        let mut rows: Vec<RowDVector<f64>> =
            linear.closures.row_iter().map(|r| r.into_owned()).collect();
        rows.extend(self.alike(linear));
        // The decomposition of nothing but zeros has no directions either.
        if rows.iter().all(|row| row.amax() == 0.0) {
            return DMatrix::identity(n, n);
        }
        // Square at least: nalgebra leaves out the directions a wide matrix says nothing about.
        rows.resize(rows.len().max(n), RowDVector::zeros(n));
        let found = DMatrix::from_rows(&rows).svd(false, true);
        let Some(directions) = found.v_t else {
            return DMatrix::zeros(n, 0);
        };
        let least = DEPENDENT * found.singular_values.max();
        let free: Vec<usize> = (0..n)
            .filter(|&k| found.singular_values[k] <= least)
            .collect();
        directions.select_rows(&free).transpose()
    }

    /// A pose near the source's in which nothing is in a special position by accident: a linkage
    /// is often drawn stretched or flat, where a joint seems to be fixed that is not, or free
    /// that is not.
    fn aside(&self, scope: &Scope, freedom: &DMatrix<f64>) -> Pose {
        let mut pose = self.home.clone();
        for direction in freedom.column_iter() {
            let step = 0.05 * self.arm / direction.amax().max(1e-9);
            // One way may be past the end of a range: the one that gets further.
            let mut furthest = 0.0;
            let mut next = None;
            for step in [step, -step] {
                let moved = self.closed(&pose, scope, &(direction * step), BTreeMap::new());
                let Some(moved) = moved else { continue };
                let way = self.way(&scope.unknowns, &pose, &moved);
                if way > furthest {
                    furthest = way;
                    next = Some(moved);
                }
            }
            pose = next.unwrap_or(pose);
        }
        pose
    }

    /// How far these unknowns are from one pose to another: the sum of the squares of `x`.
    fn way(&self, unknowns: &Unknowns, from: &Pose, to: &Pose) -> f64 {
        let way = |(&(j, c), w): (&(usize, usize), &f64)| {
            ((to.coordinates[j][c] - from.coordinates[j][c]) * w).powi(2)
        };
        unknowns.of.iter().zip(&unknowns.weight).map(way).sum()
    }

    /// Choose the rows, lock what they leave open, and say what moves with which row.
    fn find_rows(&mut self, joints: &[usize], parameters: &[Option<&str>]) {
        let scope = self.scope(|_| true);
        let home = self.linear(&self.home, &scope.unknowns, joints);
        let free_at_home = self.freedom(&home);
        let aside = self.aside(&scope, &free_at_home);
        let beside = self.linear(&aside, &scope.unknowns, joints);
        let free_beside = self.freedom(&beside);

        let driven = |j: usize| self.walk.couplings.iter().any(|c| c.pivot == j);
        let named = |j: usize| parameters.get(j).copied().flatten();
        let (first, then): (Vec<usize>, Vec<usize>) = (joints.iter().copied())
            .filter(|&j| !driven(j))
            .partition(|&j| named(j).is_some());
        let order = || first.iter().chain(&then).copied();
        // At home, because the numbers have to fix the pose there; beside it, because no loop may
        // be fixed twice. What only the second tells apart comes last.
        let mut at_home = Chosen::new(free_at_home.ncols());
        let mut chosen = Chosen::new(free_beside.ncols());
        let mut rows = Vec::new();
        for both in [true, false] {
            for j in order() {
                let a = &home.joints[&j] * &free_at_home;
                let b = &beside.joints[&j] * &free_beside;
                if rows.contains(&j) || !chosen.adds(&b) || (both && !at_home.adds(&a)) {
                    continue;
                }
                at_home.add(a);
                chosen.add(b);
                rows.push(j);
            }
        }
        // A part between two others it only rests on stays where it is: no number says where.
        let mut locked = BTreeSet::new();
        for (k, &(j, _)) in scope.unknowns.of.iter().enumerate() {
            let along = free_beside.row(k).into_owned();
            if self.design.mech_joints[j].kind == MechKind::Rest && chosen.adds(&along) {
                chosen.add(along);
                locked.insert(k);
            }
        }
        rows.sort_by_key(|&j| order().position(|o| o == j));
        self.rows = (rows.into_iter())
            .map(|joint| Row {
                joint,
                joints: match self.shared.iter().find(|s| s.contains(&joint)) {
                    Some(shared) => shared.clone(),
                    None => vec![joint],
                },
                parameter: named(joint).map(str::to_string),
            })
            .collect();
        let poses = [
            (&self.home, &home, &free_at_home),
            (&aside, &beside, &free_beside),
        ];
        self.mobility = self.what_moves(&scope.unknowns, poses);
        if !locked.is_empty() {
            self.unknowns = self.unknowns.only(|k| !locked.contains(&k));
            let now = |k: usize| k - locked.range(..k).count();
            for block in &mut self.blocks {
                block.unknowns.retain(|k| !locked.contains(k));
                block.unknowns.iter_mut().for_each(|k| *k = now(*k));
            }
        }
    }

    fn what_moves(
        &self,
        unknowns: &Unknowns,
        poses: [(&Pose, &Linear, &DMatrix<f64>); 2],
    ) -> Vec<Mobility> {
        let members = self.home.members.len();
        let mut with: Vec<BTreeSet<usize>> = vec![BTreeSet::new(); members];
        for (pose, linear, freedom) in poses {
            // The unknowns per row, with the other rows held.
            let rows: Vec<RowDVector<f64>> = (self.rows.iter())
                .map(|r| &linear.joints[&r.joint] * freedom)
                .collect();
            if rows.is_empty() || freedom.ncols() == 0 {
                continue;
            }
            let Ok(back) = DMatrix::from_rows(&rows).pseudo_inverse(DEPENDENT) else {
                continue;
            };
            let per_row = freedom * back;
            let mut moves: BTreeMap<usize, DMatrix<f64>> = BTreeMap::new();
            self.each_nudged(pose, unknowns, |k, nudged| {
                for &e in &unknowns.reach[k].edges {
                    let m = self.walk.tree[e].child;
                    let (Some(Some(was)), Some(Some(is))) = (pose.members.get(m), nudged.get(m))
                    else {
                        continue;
                    };
                    let slope = |is: f64, was: f64| (is - was) / FD_STEP / unknowns.weight[k];
                    let moved =
                        (moves.entry(m)).or_insert_with(|| DMatrix::zeros(12, unknowns.len()));
                    for i in 0..3 {
                        moved[(i, k)] = slope(is.trans[i], was.trans[i]);
                        for j in 0..3 {
                            moved[(3 + 3 * i + j, k)] =
                                slope(is.rot[i][j], was.rot[i][j]) * self.arm;
                        }
                    }
                }
            });
            for (m, moved) in moves {
                let moved = moved * &per_row;
                let rows = (0..self.rows.len()).filter(|&r| moved.column(r).amax() > DEPENDENT);
                with[m].extend(rows);
            }
        }
        // A locked rest on the way from the ground: the only thing that could move.
        let mut set_down = vec![false; members];
        for e in &self.walk.tree {
            let rests = matches!(e.motion, EdgeMotion::Joint { joint, .. }
                if self.design.mech_joints[joint].kind == MechKind::Rest
                    && !unknowns.of.contains(&(joint, 0)));
            set_down[e.child] = rests || set_down[e.parent];
        }
        (with.into_iter().zip(set_down))
            .map(|(rows, set_down)| match (rows.is_empty(), set_down) {
                (false, _) => Mobility::Moves(rows.into_iter().collect()),
                (true, true) => Mobility::SetDown,
                (true, false) => Mobility::Fixed,
            })
            .collect()
    }
}

/// Directions picked one by one, each independent of those before.
struct Chosen {
    rows: Vec<RowDVector<f64>>,
    of: usize,
}

impl Chosen {
    fn new(of: usize) -> Chosen {
        Chosen {
            rows: Vec::new(),
            of,
        }
    }

    fn adds(&self, row: &RowDVector<f64>) -> bool {
        let mut rows = self.rows.clone();
        rows.push(row.clone());
        rows.len() <= self.of && DMatrix::from_rows(&rows).rank(DEPENDENT) == rows.len()
    }

    fn add(&mut self, row: RowDVector<f64>) {
        self.rows.push(row);
    }
}

/// `low <= row · x <= high`; `joint` when that is its range and not only the step limit.
struct Between {
    row: RowDVector<f64>,
    low: f64,
    high: f64,
    joint: Option<usize>,
}

/// The least of `½ xᵀ·h·x + g·x` with `equal · x = 0` and every `between`. Also the joints whose
/// range holds the solution back.
fn least(
    h: &DMatrix<f64>,
    g: &DVector<f64>,
    equal: &[RowDVector<f64>],
    between: &[Between],
) -> Result<(DVector<f64>, Vec<usize>), SolverStatus> {
    let n = h.ncols();
    let entries = |of: &mut dyn Iterator<Item = (usize, usize, f64)>, rows: usize| {
        let (mut i, mut j, mut v) = (Vec::new(), Vec::new(), Vec::new());
        for (row, column, value) in of.filter(|(_, _, value)| *value != 0.0) {
            i.push(row);
            j.push(column);
            v.push(value);
        }
        CscMatrix::new_from_triplets(rows, n, i, j, v)
    };
    let upper = (0..n).flat_map(|c| (0..=c).map(move |r| (r, c)));
    let p = entries(&mut upper.map(|(r, c)| (r, c, h[(r, c)])), n);

    let mut rows: Vec<RowDVector<f64>> = equal.to_vec();
    let mut limits = vec![0.0; equal.len()];
    for b in between {
        rows.push(b.row.clone());
        limits.push(b.high);
        rows.push(-&b.row);
        limits.push(-b.low);
    }
    let filled = (rows.iter().enumerate())
        .flat_map(|(i, row)| row.iter().enumerate().map(move |(k, v)| (i, k, *v)));
    let a = entries(&mut filled.collect::<Vec<_>>().into_iter(), rows.len());
    let cones = [
        ZeroConeT(equal.len()),
        NonnegativeConeT(rows.len() - equal.len()),
    ];
    let settings = DefaultSettings {
        // It would print to stdout, where a child process answers.
        verbose: false,
        // No time limit: a clock would make answers differ. This is far more than it takes.
        max_iter: 50,
        max_threads: 1,
        ..DefaultSettings::default()
    };
    let mut solver = DefaultSolver::new(&p, g.as_slice(), &a, &limits, &cones, settings)
        .map_err(|_| SolverStatus::Unsolved)?;
    solver.solve();
    let found = &solver.solution;
    if !matches!(
        found.status,
        SolverStatus::Solved | SolverStatus::AlmostSolved
    ) {
        return Err(found.status);
    }
    // A limit pushes back only where the solution lies on it.
    let push = &found.z[equal.len()..];
    let most = push.iter().fold(0.0, |m: f64, z| m.max(*z));
    let mut by: Vec<usize> = (between.iter().zip(push.chunks(2)))
        .filter(|(_, z)| most > 0.0 && z.iter().any(|z| *z > 1e-3 * most))
        .filter_map(|(b, _)| b.joint)
        .collect();
    by.dedup();
    Ok((DVector::from_column_slice(&found.x), by))
}

/// Rows of which none follows from the others, with the same solutions. Three guides of one
/// carriage give the same equations three times, but for the rounding, and that would hold the
/// carriage fast.
fn independent(rows: Vec<RowDVector<f64>>) -> Vec<RowDVector<f64>> {
    if rows.is_empty() {
        return rows;
    }
    let found = DMatrix::from_rows(&rows).transpose().col_piv_qr();
    let r = found.r();
    let size = |k: usize| r[(k, k)].abs();
    let count = (0..r.nrows().min(r.ncols()))
        .take_while(|&k| size(k) > DEPENDENT * size(0))
        .count();
    let mut order = RowDVector::from_fn(rows.len(), |_, k| k as f64);
    found.p().permute_columns(&mut order);
    let mut kept: Vec<usize> = order.iter().take(count).map(|k| *k as usize).collect();
    kept.sort_unstable();
    kept.into_iter().map(|k| rows[k].clone()).collect()
}

impl Goal<'_> {
    /// How far a pose is from it.
    fn left(&self, pose: &Pose) -> f64 {
        match self {
            Goal::Point(grab, sight) => {
                aside(grab, sight, &pose.members).map_or(f64::INFINITY, |d| d.norm())
            }
            Goal::Value { row, value } => {
                let now = pose.coordinates.get(row.joint).and_then(|q| q.first());
                now.map_or(f64::INFINITY, |now| (now - value).abs())
            }
        }
    }
}

/// From the line of sight to the point that is held, at a right angle to the line.
fn aside(grab: &Grab, sight: &Sight, members: &[Option<Transform>]) -> Option<Vector3<f64>> {
    let point = members
        .get(grab.member)
        .copied()
        .flatten()?
        .apply(grab.point);
    let along = Vector3::from(sight.direction).normalize();
    let from = Vector3::from(point) - Vector3::from(sight.from);
    Some(from - along * along.dot(&from))
}

impl Drag {
    /// One step from `at` towards the goal; else the joints that hold it back.
    fn step(
        &self,
        at: &Pose,
        scope: &Scope,
        goal: &Goal,
    ) -> Result<(Pose, Vec<usize>), Vec<usize>> {
        let n = scope.unknowns.len();
        let linear = self.linear(at, &scope.unknowns, &scope.joints);
        let mut h = DMatrix::from_diagonal(&DVector::from_column_slice(&scope.unknowns.cost));
        let mut equal: Vec<_> = linear.closures.row_iter().map(|r| r.into_owned()).collect();
        equal.extend(self.alike(&linear));
        let g = match goal {
            Goal::Point(grab, sight) => {
                let slope = self.point_slope(at, &scope.unknowns, grab);
                let along = Vector3::from(sight.direction).normalize();
                let on_screen =
                    Matrix3::identity() - along * along.transpose() * (1.0 - DEPTH_COST);
                h += slope.transpose() * on_screen * &slope;
                let aside = aside(grab, sight, &at.members).ok_or_else(Vec::new)?;
                slope.transpose() * aside
            }
            Goal::Value { row, value } => {
                for other in self.rows.iter().filter(|r| r.joint != row.joint) {
                    equal.extend(linear.joints.get(&other.joint).cloned());
                }
                let slope = &linear.joints[&row.joint];
                h += slope.transpose() * slope;
                let now = at.coordinates[row.joint][0];
                slope.transpose() * ((now - value) * self.weight(row.joint))
            }
        };
        let equal = independent(equal);

        let limit = STEP_LIMIT * self.arm;
        let mut between = Vec::new();
        for k in 0..n {
            let mut row = RowDVector::zeros(n);
            row[k] = 1.0;
            between.push(Between {
                row,
                low: -limit,
                high: limit,
                joint: None,
            });
        }
        for &j in &scope.joints {
            if let Some((low, high)) = self.range(j) {
                let (now, w) = (at.coordinates[j][0], self.weight(j));
                between.push(Between {
                    row: linear.joints[&j].clone(),
                    low: (low - now) * w,
                    high: (high - now) * w,
                    joint: Some(j),
                });
            }
        }
        let Ok((mut x, by)) = least(&h, &g, &equal, &between) else {
            return Err(Vec::new());
        };
        // What nothing pulls at stands still, to the last digit.
        for k in 0..n {
            if g[k] == 0.0 && h.column(k).sum() == h[(k, k)] && equal.iter().all(|r| r[k] == 0.0) {
                x[k] = 0.0;
            }
        }

        // Less than that is what the solver leaves of nothing.
        if x.amax() < STILL {
            return Err(by);
        }
        let before = goal.left(at);
        let mut part = 1.0;
        for _ in 0..HALVINGS {
            let x = &x * part;
            let held = self.held(at, scope, goal, &linear, &x);
            if let Some(pose) = self.closed(at, scope, &x, held) {
                if goal.left(&pose) < before {
                    return Ok((pose, by));
                }
            }
            part /= 2.0;
        }
        Err(by)
    }

    /// How the point that is held moves with each unknown.
    fn point_slope(&self, at: &Pose, unknowns: &Unknowns, grab: &Grab) -> DMatrix<f64> {
        let mut slope = DMatrix::zeros(3, unknowns.len());
        let place = |members: &[Option<Transform>]| {
            let member = members.get(grab.member).copied().flatten();
            member.map(|m| Vector3::from(m.apply(grab.point)))
        };
        let was = place(&at.members);
        self.each_nudged(at, unknowns, |k, members| {
            if let (Some(is), Some(was)) = (place(members), was) {
                let moved = (is - was) / FD_STEP;
                let sure = moved.map(|v| if v.abs() > ROUNDING { v } else { 0.0 });
                slope.set_column(k, &(sure / unknowns.weight[k]));
            }
        });
        slope
    }

    /// The joints that have to stand at one value after the step `x`: at the end of their range
    /// where the step ends there, and for a value every row.
    fn held(
        &self,
        at: &Pose,
        scope: &Scope,
        goal: &Goal,
        linear: &Linear,
        x: &DVector<f64>,
    ) -> BTreeMap<usize, f64> {
        let after = |j: usize| at.coordinates[j][0] + (&linear.joints[&j] * x)[0] / self.weight(j);
        let mut held = BTreeMap::new();
        for &j in &scope.joints {
            if let Some((low, high)) = self.range(j) {
                let after = after(j);
                if after <= low + AT_END {
                    held.insert(j, low);
                } else if after >= high - AT_END {
                    held.insert(j, high);
                }
            }
        }
        if let Goal::Value { row, value } = goal {
            for other in &self.rows {
                if scope.joints.contains(&other.joint) && other.joint != row.joint {
                    let now = at.coordinates[other.joint][0];
                    held.extend(other.joints.iter().map(|&j| (j, now)));
                }
            }
            // What the other costs left of the way is gone too, unless a limit ended the step.
            let (after, now) = (after(row.joint), at.coordinates[row.joint][0]);
            let near = (after - value).abs() <= 0.1 * (now - value).abs();
            let to = if near { *value } else { after };
            for &j in &row.joints {
                held.entry(j).or_insert(to);
            }
        }
        held
    }

    /// The pose `x` further than `at`, with every loop closed again, the `held` joints at their
    /// values, joints of one parameter at one value and every joint in its range.
    fn closed(
        &self,
        at: &Pose,
        scope: &Scope,
        x: &DVector<f64>,
        mut held: BTreeMap<usize, f64>,
    ) -> Option<Pose> {
        let mut q = at.coordinates.clone();
        for (k, &(j, c)) in scope.unknowns.of.iter().enumerate() {
            q[j][c] += x[k] / scope.unknowns.weight[k];
        }
        let shared: Vec<&Vec<usize>> = (self.shared.iter())
            .filter(|joints| joints.iter().any(|j| scope.joints.contains(j)))
            .collect();
        // What came out past the end of a range is put at the end, and what a parameter shares at
        // one value. Each only makes more joints held.
        for _ in 0..3 {
            let pose = self.with_loops_closed(&q, at, scope, &held)?;
            let known = held.len();
            for &j in &scope.joints {
                if let Some((low, high)) = self.range(j) {
                    let now = pose.coordinates[j][0];
                    if now < low - RANGE_SLACK || now > high + RANGE_SLACK {
                        held.entry(j).or_insert(now.clamp(low, high));
                    }
                }
            }
            for joints in &shared {
                let one = joints.iter().find_map(|j| held.get(j).copied());
                let one = one.unwrap_or(pose.coordinates[joints[0]][0]);
                for &j in *joints {
                    held.entry(j).or_insert(one);
                }
            }
            if held.len() == known {
                let kept = |(&j, &v): (&usize, &f64)| {
                    (pose.coordinates[j][0] - v).abs() <= RANGE_SLACK && self.inside(j, v)
                };
                return held.iter().all(kept).then_some(pose);
            }
            q = pose.coordinates;
        }
        None
    }

    fn inside(&self, joint: usize, value: f64) -> bool {
        (self.range(joint))
            .is_none_or(|(low, high)| (low - RANGE_SLACK..=high + RANGE_SLACK).contains(&value))
    }

    /// The compiler's own solver from `q`, with the `held` joints as its drivers.
    fn with_loops_closed(
        &self,
        q: &Coordinates,
        near: &Pose,
        scope: &Scope,
        held: &BTreeMap<usize, f64>,
    ) -> Option<Pose> {
        let mut q = q.clone();
        let mut walk = std::borrow::Cow::Borrowed(&self.walk);
        for (&j, &v) in held {
            q[j][0] = v;
            if let Some(cut) = self.walk.cuts.iter().position(|c| c.joint == Some(j)) {
                walk.to_mut().cuts[cut].at = Some(v);
            }
        }
        if !scope.cuts.is_empty() {
            let free = scope.unknowns.only(|k| {
                let held = held.contains_key(&scope.unknowns.of[k].0);
                !held && !scope.unknowns.loops[k].is_empty()
            });
            let of = (&free.of[..], &free.reach[..]);
            levenberg_marquardt(&self.design, &walk, &mut q, of, CLOSING_ITERATIONS);
            let open = self.how_open(&q);
            if (scope.cuts.iter())
                .any(|&c| !matches!(open[c].partial_cmp(&self.open[c]), Some(o) if o.is_le()))
            {
                return None;
            }
        }
        let mut pose = self.pose(q, Some(&near.coordinates));
        for (&j, &v) in held {
            // A follower was read back from its frames: the same number but for the last digits.
            let read = &mut pose.coordinates[j][0];
            if (*read - v).abs() <= RANGE_SLACK {
                *read = v;
            }
        }
        let placed = pose.members.iter().flatten().all(Transform::is_finite);
        placed.then_some(pose)
    }
}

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

/// What two poses may be apart and still count as one (mm).
const SAME_POSE: f64 = 1e-3;

impl Drag {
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

    /// The blocks that move a member.
    fn behind(&self, member: usize) -> Scope {
        let moves = |k: usize| {
            let mut edges = self.unknowns.reach[k].edges.iter();
            edges.any(|&e| self.walk.tree[e].child == member)
        };
        self.scope(|b| b.unknowns.iter().any(|&k| moves(k)))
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
                let Some(built) = self.built(&scope, &held).filter(ranged) else {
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
    fn built(&self, scope: &Scope, held: &BTreeMap<usize, f64>) -> Option<Pose> {
        let mut design = self.design.clone();
        for (j, spec) in design.mech_joints.iter_mut().enumerate() {
            spec.at = match held.get(&j) {
                Some(v) => Some(*v),
                None if scope.joints.contains(&j) => None,
                None => self.given[j],
            };
        }
        let found = mechanism::solve_geometric_pose(&design, &self.graph, &[]);
        let pose = self.pose(found.coords, None);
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

#[cfg(test)]
mod tests;
