//! What a design has in common for all questions: the unknowns, what moves together, the rows, and
//! what moves with which row.

use std::collections::{BTreeMap, BTreeSet};

use nalgebra::{DMatrix, RowDVector};

use super::step::Linear;
use super::{Block, Coordinates, Drag, Follower, Mobility, Pose, Row, Scope, Unknowns};
use super::{CLOSED_MM, DEPENDENT, RANGE_SLACK};
use crate::assembly::AssemblyGraph;
use crate::ir::Design;
use crate::joints::{JointSource, SetBy};
use crate::mechanism::{coordinate_count, wrap_angle, EdgeMotion, FastWalk};

/// What all movement costs beside the distance to the pointer, so that no more moves than has to.
const MOVE_COST: f64 = 1e-6;
/// How much dearer a part slides on what it only rests on.
const REST_COST: f64 = 100.0;

impl Drag {
    /// What can be moved in the deliverable `graph` of `design`, from the pose the source gives it.
    /// `sources` says what sets the joints ([`crate::joints::JointReport::sources`]). `None` when
    /// no joint can move.
    pub fn new(design: &Design, graph: &AssemblyGraph, sources: &[JointSource]) -> Option<Drag> {
        Drag::build(design, graph, sources, false)
    }

    /// The same with the freedom of every part that is only set down on another ([`Self::resting`]).
    /// A drag has no handle for a part no other joint moves.
    pub fn with_every_rest(design: &Design, graph: &AssemblyGraph) -> Option<Drag> {
        Drag::build(design, graph, &[], true)
    }

    fn build(
        design: &Design,
        graph: &AssemblyGraph,
        sources: &[JointSource],
        every_rest: bool,
    ) -> Option<Drag> {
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
            for c in &mut joint.additional {
                c.at = None;
            }
        }
        let zero: Coordinates = (design.mech_joints.iter())
            .map(|m| vec![0.0; coordinate_count(m.kind)])
            .collect();
        let given: Vec<_> = (0..design.slot_count())
            .filter(|&s| design.motion_coordinate(s).at.is_some())
            .collect();
        let walk = FastWalk::led_by(&free, graph, &zero, &given);
        let above = edges_above(&walk, graph.parts.len());
        let loops: Vec<Vec<usize>> = (walk.cuts.iter())
            .map(|c| only_in_one(&above[c.member_a], &above[c.member_b]))
            .collect();
        let sliding = rests_in_loops(&free, &walk, &loops);

        let mut drag = Drag {
            given: (0..design.slot_count())
                .map(|s| design.motion_coordinate(s).at)
                .collect(),
            placed: (0..design.slot_count())
                .map(|s| match sources.get(s) {
                    Some(source) => source.position.is_some(),
                    None => design.motion_coordinate(s).at.is_some(),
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
            resting: Vec::new(),
            shared: Vec::new(),
            mobility: Vec::new(),
            design: free,
            walk,
        };
        drag.home = drag.pose(drag.home.coordinates.clone(), None)?;
        drag.turn_followers_home();
        for (s, given) in drag.given.iter().enumerate() {
            let Some(v) = given else { continue };
            if (super::at(&drag.home.coordinates, s) - v).abs() <= RANGE_SLACK {
                super::set_at(&mut drag.home.coordinates, s, *v);
            }
        }
        drag.arm = drag.size();
        drag.open = drag.how_open(&drag.home.coordinates);
        for open in &mut drag.open {
            *open = if *open <= CLOSED_MM { CLOSED_MM } else { 1e-3 };
        }
        for (joint, component) in drag.walk.coordinate_sources(&drag.design) {
            let kind = drag.design.mech_joints[joint].kind;
            let rest = kind.table().support;
            if rest
                && !every_rest
                && !sliding.contains(&joint)
                && !drag.walk.leads(crate::ir::MotionRef { joint, component })
            {
                continue;
            }
            let turns = kind.angular(component);
            drag.unknowns.of.push((joint, component));
            drag.unknowns.reach.push(drag.walk.reach(joint));
            drag.unknowns.loops.push(Vec::new());
            (drag.unknowns.weight).push(if turns { drag.arm } else { 1.0 });
            (drag.unknowns.cost).push(if rest { REST_COST } else { 1.0 } * MOVE_COST);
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

    /// Frames do not say how many turns are between them: of a joint that closes a loop take the
    /// turn next to where the source has it (else as drawn, 0), if that is in its range. At the
    /// end of a range of a whole turn the range alone would put it on the other end, away from
    /// the joints it turns with.
    fn turn_followers_home(&mut self) {
        for f in &self.followers {
            for s in self.design.motion_slots(f.joint) {
                if !self.design.motion_angular(s)
                    || self
                        .walk
                        .prescribed_turn(&self.design, self.design.motion_ref(s))
                {
                    continue;
                }
                let at = self.given[s].unwrap_or(0.0);
                let turn = at + wrap_angle(super::at(&self.home.coordinates, s) - at);
                if self.inside(s, turn) {
                    super::set_at(&mut self.home.coordinates, s, turn);
                }
            }
        }
    }

    /// Two hinges of one door turn together. Both ends of a range of a whole turn are the same place,
    /// and at the wrong one the hinge blocks the only way the other can go: then one without a
    /// position goes to the other end.
    fn turn_hinges_home(&mut self, home: &Linear) {
        let mut closing: Vec<usize> = self
            .followers
            .iter()
            .flat_map(|f| self.design.motion_slots(f.joint))
            .collect();
        // Of three hinges the one with a position says it to both others.
        closing.sort_by_key(|&j| !self.is_given(j));
        for f in closing {
            let Some(slope) = home.joints.get(&f) else {
                continue;
            };
            let mut with = (0..slope.len()).filter(|&k| slope[k] != 0.0);
            let (Some(k), None) = (with.next(), with.next()) else {
                continue;
            };
            let (joint, component) = self.unknowns.of[k];
            let on_the_way = crate::ir::MotionRef { joint, component }.slot(&self.design);
            let (says, goes) = match (self.is_given(f), self.is_given(on_the_way)) {
                (false, _) => (on_the_way, f),
                (true, false) => (f, on_the_way),
                (true, true) => continue,
            };
            let turns = |j: usize| self.design.motion_angular(j);
            let (Some((low, high)), Some((from, to))) = (self.range(says), self.range(goes)) else {
                continue;
            };
            let at = |j: usize| super::at(&self.home.coordinates, j);
            let up = match (
                at(says) - low <= RANGE_SLACK,
                high - at(says) <= RANGE_SLACK,
            ) {
                (true, false) => slope[k] > 0.0,
                (false, true) => slope[k] < 0.0,
                _ => continue,
            };
            let now = at(goes);
            let (end, room) = if up {
                (from, to - now)
            } else {
                (to, now - from)
            };
            let blocked = room <= RANGE_SLACK || !self.inside(goes, now);
            let same = turns(says) && turns(goes) && wrap_angle(end - now).abs() <= RANGE_SLACK;
            if blocked && same {
                super::set_at(&mut self.home.coordinates, goes, end);
            }
        }
    }

    /// The joints of this deliverable that have a value: all but the rests.
    pub(super) fn joints_here(&self) -> Vec<usize> {
        let on_the_way = self.walk.tree.iter().filter_map(|e| match e.motion {
            EdgeMotion::Joint { joint, .. } => Some(joint),
            EdgeMotion::Fixed(_) => None,
        });
        let closing = self.walk.cuts.iter().filter_map(|c| c.joint);
        let all: BTreeSet<usize> = on_the_way.chain(closing).collect();
        (all.into_iter())
            .filter(|&j| !self.design.mech_joints[j].kind.table().support)
            .flat_map(|j| self.design.motion_slots(j))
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

    /// Say which unknowns are in which loop, and put together what can only move together
    /// ([`Block`]).
    fn find_blocks(&mut self, loops: &[Vec<usize>]) {
        // By joint, the first unknown of each joint it moves with: its own, or those it follows.
        let own = |joint: usize| -> Vec<usize> {
            let mut joints = BTreeSet::from([joint]);
            for c in self.walk.couplings.iter().rev() {
                if joints.contains(&c.follower.joint) {
                    joints.extend(c.sources().map(|m| m.joint));
                }
            }
            let first = |j: &usize| self.unknowns.of.iter().position(|(k, _)| k == j);
            joints.iter().filter_map(first).collect()
        };
        let mut in_loop: Vec<Vec<usize>> = Vec::new();
        for (i, edges) in loops.iter().enumerate() {
            let joints = edges.iter().flat_map(|&e| match self.walk.tree[e].motion {
                EdgeMotion::Joint { joint, .. } => own(joint),
                EdgeMotion::Fixed(_) => Vec::new(),
            });
            let closing = self.walk.cuts[i].joint.filter(|&j| {
                self.design
                    .motion_slots(j)
                    .any(|s| self.walk.leads(self.design.motion_ref(s)))
                    || self.walk.followers_of(j).any(|c| c.prescribed.is_some())
            });
            in_loop.push(joints.chain(closing.into_iter().flat_map(own)).collect());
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
        for c in &self.walk.couplings {
            join(&own(c.follower.joint));
        }
        // Where a joint is: with its own unknown, or in the loop it closes.
        let with = |joint: usize| -> Option<usize> {
            own(joint).first().copied().or_else(|| {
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
            if let Some(b) =
                with(self.design.motion_ref(joint).joint).and_then(|k| out.get_mut(&block[k]))
            {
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
    pub(super) fn way(&self, unknowns: &Unknowns, from: &Pose, to: &Pose) -> f64 {
        let way = |(&(j, c), w): (&(usize, usize), &f64)| {
            ((to.coordinates[j][c] - from.coordinates[j][c]) * w).powi(2)
        };
        unknowns.of.iter().zip(&unknowns.weight).map(way).sum()
    }

    /// Choose the rows, lock what they leave open, and say what moves with which row.
    fn find_rows(&mut self, joints: &[usize], parameters: &[Option<&str>]) {
        let scope = self.scope(|_| true);
        let home = self.linear(&self.home, &scope.unknowns, joints);
        self.turn_hinges_home(&home);
        let free_at_home = self.freedom(&home);
        let aside = self.aside(&scope, &free_at_home);
        let beside = self.linear(&aside, &scope.unknowns, joints);
        let free_beside = self.freedom(&beside);

        let driven = |j: usize| self.walk.coupling(self.design.motion_ref(j)).is_some();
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
            if self.design.mech_joints[j].kind.table().support && chosen.adds(&along) {
                chosen.add(along);
                locked.insert(k);
                self.resting.push(j);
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

    /// The joints that still move while those of `held` stand still, each of its own accord: one
    /// that only follows another is not named. Beside the pose of the source, where nothing is
    /// free by accident.
    pub fn free_beside(&self, held: &[usize]) -> Vec<usize> {
        let joints = self.joints_here();
        let scope = self.scope(|_| true);
        let home = self.linear(&self.home, &scope.unknowns, &joints);
        let aside = self.aside(&scope, &self.freedom(&home));
        let beside = self.linear(&aside, &scope.unknowns, &joints);
        let free = self.freedom(&beside);
        let mut chosen = Chosen::new(free.ncols());
        let mut moves = |j: &usize| {
            let Some(row) = beside.joints.get(j).map(|r| r * &free) else {
                return false;
            };
            let adds = chosen.adds(&row);
            if adds {
                chosen.add(row);
            }
            adds
        };
        held.iter().for_each(|j| {
            moves(j);
        });
        let follows = |j: usize| self.walk.coupling(self.design.motion_ref(j)).is_some();
        (joints.iter().copied())
            .filter(|&j| !held.contains(&j) && !follows(j))
            .filter(moves)
            .collect()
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
            self.each_nudged(pose, unknowns, |k, step, nudged, _| {
                for &e in &unknowns.reach[k].edges {
                    let m = self.walk.tree[e].child;
                    let (Some(Some(was)), Some(Some(is))) = (pose.members.get(m), nudged.get(m))
                    else {
                        continue;
                    };
                    let slope = |is: f64, was: f64| (is - was) / step / unknowns.weight[k];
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
                if self.design.mech_joints[joint].kind.table().support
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
    let rests = |j: &usize| design.mech_joints[*j].kind.table().support;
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
        } if walk.followers_of(*joint).next().is_some() => {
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
