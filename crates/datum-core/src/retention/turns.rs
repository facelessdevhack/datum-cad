//! The angles (rad) a part can turn to on its pin / guide, of the hub / carriage against the pin /
//! guide from where they are drawn, about the pin frame's `+Z`.
//!
//! A `pivot` with a range turns over it, one without a range and the carriage of a `slide` or `rail`
//! to any angle: that something holds the turn of a `rail` is its word alone. Where the rest of the machine ties the turn to its
//! drives (a link of a four-bar, a carriage on two rods, a pinion on its rack) it takes only the
//! angles those give it: the drives are moved over their ranges and the turn is followed. A gear of a train
//! takes those that the teeth and the ranges of the train give it, as long as it is in its mate ([`super::meshed`]), and so
//! does a pinion with its rack;
//! without a range in the train that is any angle.
//!
//! Tied is what every connector together leaves no freedom to: with the drives held still, a turn
//! about the axis breaks one of them. A `rest` holds by weight only, so it ties nothing, and a `rail`
//! ties a turn only as far as its finished guide stops it ([`Scene::guided`]).

use super::plan_view::Arc;
use super::slide_off::Scene;
use crate::assembly::{world_interface_frame, AssemblyEdge, SolveResult, Transform};
use crate::ir::{ConnectorKind, Dof, DofSet, MechKind};
use crate::path_rail::seat::{is_rolled, tied};
use std::collections::{BTreeMap, BTreeSet};
use std::f64::consts::TAU;

/// The angles any part takes that turns freely.
pub(super) const ANY: Arc = (0.0, TAU);
/// The most drives that are followed at once, in how many steps at least each of them is moved over
/// its range, with one, two or three of them, and the most poses that are read.
const STEPS: [f64; 3] = [32.0, 12.0, 6.0];
const POSES: usize = 4000;
/// The most (rad) the turn may change in one step, how far that may lie from what the rates at both
/// ends of the step say, and how often a step is halved for it.
const TURN: f64 = 0.5;
const ASTRAY: f64 = 0.1;
const HALVED: i32 = 20;
/// The step (rad or mm) of a rate.
const RATE_STEP: f64 = 1e-4;
/// What is added to the outermost angles (rad).
const MORE: f64 = 1e-3;
/// The arm (mm) that makes a turn a length.
const ARM_MM: f64 = 10.0;

/// The angles of connector `ci`: what the machine leaves of those its own kind and range allow.
///
/// `trains`: the least and the greatest coordinate (rad) of the pivots that gears turn and hold, `racks`: by rack drive,
/// how far (rad) each pinion that its rack holds may stand off that ([`super::meshed`]).
pub(super) fn of(
    scene: &Scene,
    ci: usize,
    trains: &BTreeMap<usize, [f64; 2]>,
    racks: &BTreeMap<usize, f64>,
) -> Vec<Arc> {
    let declared = declared(scene, ci);
    if declared.iter().all(|a| a.0 == a.1) {
        return declared;
    }
    let follows = || {
        let mut own = tied(scene.graph)
            .filter(|(_, t)| t.connector == ci)
            .peekable();
        let off = if own.peek().is_some() {
            own.filter_map(|(drive, _)| racks.get(&drive).copied())
                .min_by(f64::total_cmp)?
        } else {
            0.0
        };
        let (from, to) = driven(scene, ci)?;
        Some((from - off, to + off))
    };
    let tied = geared(scene, ci, trains).or_else(follows);
    let Some((from, to)) = tied else {
        return declared;
    };
    let slack = slack(scene, ci).unwrap_or(0.0);
    let (from, to) = (from - slack, to + slack);
    // (A full turn has no ends that a stop could be compared with.)
    if to - from >= TAU {
        return declared;
    }
    if declared == [ANY] {
        return vec![(from, to)];
    }
    let cut = declared.iter().map(|b| (from.max(b.0), to.min(b.1)));
    cut.filter(|c| c.0 <= c.1).collect()
}

/// The `rail`s that may tie the turn of connector `ci`: what their guides leave has to be known first.
pub(super) fn rails_beside(scene: &Scene, ci: usize) -> Vec<usize> {
    let (loops, _) = loops_of(scene, ci);
    let connectors = loops.iter().map(|&e| scene.graph.edges[e].connector);
    let rail = |c: &usize| {
        let kind = scene.design.connectors.get(*c).map(|c| c.kind);
        *c != ci && matches!(kind, Some(ConnectorKind::Rail { .. }))
    };
    connectors.filter(rail).collect()
}

/// How far (rad) connector `ci` may turn, either way, in the play of the `rail`s that tie its turn.
fn slack(scene: &Scene, ci: usize) -> Option<f64> {
    let ties = Ties::read(scene, &loops_of(scene, ci).0, ci)?;
    let keys = ties.keys.iter().map(|k| k.0).collect::<Vec<_>>();
    let rest = ties.held.into_iter().enumerate();
    let rest = rest.filter(|(k, _)| !keys.contains(k)).map(|r| r.1);
    let tied = depends(rest.collect(), ties.asked?);
    Some(if tied {
        0.0
    } else {
        ties.keys.iter().map(|k| k.1).sum()
    })
}

/// The angles connector `ci` allows by itself.
pub(super) fn declared(scene: &Scene, ci: usize) -> Vec<Arc> {
    let connector = scene.design.connectors.get(ci);
    let joint = connector.and_then(|c| Some((c.kind, c.kind.mech_joint()?)));
    let Some((ConnectorKind::Pivot { .. }, j)) = joint else {
        return match joint {
            Some((ConnectorKind::Slide { .. } | ConnectorKind::Rail { .. }, _)) => vec![ANY],
            _ => vec![(0.0, 0.0)],
        };
    };
    let Some((spec, (lo, hi))) =
        (scene.design.mech_joints.get(j)).and_then(|s| Some((s, s.range?)))
    else {
        return vec![ANY];
    };
    if hi - lo >= TAU {
        return vec![ANY];
    }
    let at = crate::mechanism::near_range(spec, stands_at(scene, j));
    vec![((lo - at).min(0.0), (hi - at).max(0.0))]
}

/// How far (mm) joint `j` travels from where it is drawn, back (negative) and on.
pub(super) fn travel(scene: &Scene, j: usize) -> Option<(f64, f64)> {
    let (lo, hi) = scene.design.mech_joints.get(j)?.range?;
    let at = stands_at(scene, j);
    Some(((lo - at).min(0.0), (hi - at).max(0.0)))
}

/// Where joint `j` stands as it is drawn.
fn stands_at(scene: &Scene, j: usize) -> f64 {
    let values = crate::mechanism::joint_values(scene.design, scene.graph, scene.solved);
    let at = values.get(j).cloned().flatten();
    at.and_then(|v| v.first().copied()).unwrap_or(0.0)
}

/// The turn of connector `ci`'s hub / carriage against its pin / guide in the machine `solved`, up to
/// whole turns.
fn turn(scene: &Scene, ci: usize, solved: &SolveResult) -> Option<f64> {
    let (design, graph) = (scene.design, scene.graph);
    let conn = design.connectors.get(ci)?;
    let e = graph.edges.iter().find(|e| e.connector == ci)?;
    let a = world_interface_frame(design, graph, solved, conn.a, e.a)?;
    let b = world_interface_frame(design, graph, solved, conn.b, e.b)?;
    let m = a.inverse().compose(&b);
    Some(m.rot[1][0].atan2(m.rot[0][0]))
}

/// The angles that `trains` give connector `ci`. `None`: no gear turns it, or nothing bounds what does.
fn geared(scene: &Scene, ci: usize, trains: &BTreeMap<usize, [f64; 2]>) -> Option<Arc> {
    let (design, graph) = (scene.design, scene.graph);
    let own = design.connectors.get(ci)?.kind.mech_joint()?;
    let [lo, hi] = *trains.get(&own)?;
    let counted = crate::mechanism::geared_pivots(design, graph);
    let values = crate::mechanism::values_of(design, graph, scene.solved, &counted);
    let at = values.get(own)?.as_ref()?.first().copied()?;
    let (from, to) = ((lo - at).min(0.0) - MORE, (hi - at).max(0.0) + MORE);
    Some(if to - from >= TAU { ANY } else { (from, to) })
}

/// The angles the drives of the machine give connector `ci`. `None`: nothing ties its turn to them,
/// or they cannot be followed.
fn driven(scene: &Scene, ci: usize) -> Option<Arc> {
    let design = scene.design;
    let own = design.connectors.get(ci)?.kind.mech_joint()?;
    let (loops, racked) = loops_of(scene, ci);
    if loops.len() == 1 && !racked {
        return None;
    }
    let ties = Ties::read(scene, &loops, ci)?;
    let mut held = ties.held;
    let ways = crate::mechanism::gears::RackWays::of(design, scene.graph);
    let geared = |j: usize| is_rolled(scene.graph, j) || ways.follows(j.into());
    // The drives, those with a value of their own first: they lead, and what follows them is none.
    let ranged = |j: &usize| {
        design
            .mech_joints
            .get(*j)
            .is_some_and(|s| s.range.is_some())
    };
    // (Its own turn is what is asked; its own travel may turn it.)
    let asked = |j: usize| j == own && !design.mech_joints[j].kind.table().spin;
    let mut order: Vec<usize> = ties.joints.iter().map(|t| t.0).filter(ranged).collect();
    order.retain(|&j| !asked(j) && !geared(j));
    order.sort_by_key(|&j| (design.mech_joints[j].at.is_none(), j));
    let mut drives: Vec<Drive> = Vec::new();
    for j in order {
        let row = ties.joints.iter().find(|t| t.0 == j)?.1.clone();
        if !depends(held.clone(), row.clone()) {
            held.push(row);
            let range = design.mech_joints[j].range?;
            let at = crate::mechanism::near_range(&design.mech_joints[j], stands_at(scene, j));
            drives.push(Drive {
                joint: j,
                range,
                at,
            });
        }
    }
    let pinions = ties.joints.iter().filter(|t| geared(t.0));
    held.extend(pinions.map(|t| t.1.clone()));
    if !racked && !depends(held, ties.asked?) {
        return None;
    }
    if racked && drives.is_empty() {
        return None;
    }
    if drives.is_empty() || ties.straight {
        return Some((0.0, 0.0));
    }
    let mut way = Way {
        scene,
        ci,
        drawn: turn(scene, ci, scene.solved)?,
        steps: *STEPS.get(drives.len() - 1)?,
        left: POSES,
        ends: (0.0, 0.0),
    };
    let mut pose: Vec<(usize, usize, f64)> = drives.iter().map(|d| (d.joint, 0, d.at)).collect();
    way.over(&drives, 0, &mut pose, 0.0)?;
    let (from, to) = way.ends;
    Some(match to - from >= TAU {
        true => ANY,
        false => (from - MORE, to + MORE),
    })
}

/// A joint that moves the machine: its range, and where it stands.
struct Drive {
    joint: usize,
    range: Arc,
    at: f64,
}

/// The drives on their way, and the turn followed from pose to pose.
struct Way<'a, 'b> {
    scene: &'a Scene<'b>,
    ci: usize,
    drawn: f64,
    steps: f64,
    /// How many more poses may be read.
    left: usize,
    ends: Arc,
}

impl Way<'_, '_> {
    /// Moves the drives from the `k`th one on over their ranges, from `pose`, where the turn is
    /// `turn`. `None`: not every step could be followed.
    fn over(
        &mut self,
        drives: &[Drive],
        k: usize,
        pose: &mut Vec<(usize, usize, f64)>,
        turn: f64,
    ) -> Option<()> {
        self.ends = (self.ends.0.min(turn), self.ends.1.max(turn));
        let Some(drive) = drives.get(k) else {
            return Some(());
        };
        let home = drive.at;
        self.over(drives, k + 1, pose, turn)?;
        for end in [drive.range.0, drive.range.1] {
            let least = (drive.range.1 - drive.range.0).abs() / self.steps;
            let (mut at, mut turn) = (home, turn);
            let mut rate = self.rate(pose, k, turn)?;
            while at != end {
                // (All angles: nothing more to know.)
                if self.ends.1 - self.ends.0 >= TAU {
                    break;
                }
                let most = least.min(0.8 * TURN / rate.abs().max(1e-9));
                let step = (0..HALVED).find_map(|n| {
                    let by = most * 0.5_f64.powi(n);
                    let (to, by) = match (end - at).abs() <= by {
                        true => (end, (end - at).abs()),
                        false => (at + by * (end - at).signum(), by),
                    };
                    pose[k].2 = to;
                    let next = self.read(pose, turn);
                    let next = next.and_then(|next| Some((next, self.rate(pose, k, next)?)));
                    // (Where a pose cannot be read, a nearer one is no help.)
                    let Some((next, slope)) = next else {
                        return Some(None);
                    };
                    let told = 0.5 * (rate + slope) * (to - at);
                    let sure = (next - turn - told).abs() <= ASTRAY && slope.abs() * by <= TURN;
                    sure.then_some(Some((to, next, slope, by)))
                });
                let (to, next, slope, by) = step??;
                // The turn may go farther between the two than at either: where it turns back.
                let over = if rate * slope < 0.0 {
                    by * rate * rate / (rate.abs() + slope.abs())
                } else {
                    0.0
                };
                let back = if (rate > 0.0) == (to > at) {
                    over
                } else {
                    -over
                };
                let farthest = turn + back;
                self.ends = (self.ends.0.min(farthest), self.ends.1.max(farthest));
                (at, turn, rate) = (to, next, slope);
                self.over(drives, k + 1, pose, turn)?;
            }
            pose[k].2 = home;
        }
        Some(())
    }

    /// The turn at `pose`, counted on from `before`.
    fn read(&mut self, pose: &[(usize, usize, f64)], before: f64) -> Option<f64> {
        self.left = self.left.checked_sub(1)?;
        let (design, graph) = (self.scene.design, self.scene.graph);
        let found = crate::mechanism::solve_geometric_pose(design, graph, pose);
        if !found.reached() {
            return None;
        }
        let (solved, _) = crate::assembly::walk_with(design, graph, &found.coords);
        let turn = turn(self.scene, self.ci, &solved)? - self.drawn;
        Some(turn - TAU * ((turn - before) / TAU).round())
    }

    /// How fast it turns there as the `k`th drive moves.
    fn rate(&mut self, pose: &mut [(usize, usize, f64)], k: usize, turn: f64) -> Option<f64> {
        let at = pose[k].2;
        let spec = self.scene.design.mech_joints.get(pose[k].0)?;
        let step = match spec.range {
            Some((_, hi)) if at + RATE_STEP > hi => -RATE_STEP,
            _ => RATE_STEP,
        };
        pose[k].2 = at + step;
        let next = self.read(pose, turn);
        pose[k].2 = at;
        Some((next? - turn) / step)
    }
}

/// The connectors that lie in a loop with `ci`, itself among them, by edge of the assembly: only
/// they can tie its turn. A pinion on its rack turns with its carriage, so the carriage's rail and
/// its loops belong to them, too; the second says that `ci` is such a pinion's.
fn loops_of(scene: &Scene, ci: usize) -> (Vec<usize>, bool) {
    let (design, edges) = (scene.design, &scene.graph.edges);
    let blocks = blocks(scene);
    let edge = |connector: usize| edges.iter().position(|e| e.connector == connector);
    let mut racked = false;
    let mut out: BTreeSet<usize> = BTreeSet::new();
    let mut next: Vec<usize> = edge(ci).into_iter().collect();
    while let Some(e) = next.pop() {
        if !out.insert(e) {
            continue;
        }
        if let Some(block) = blocks[e] {
            next.extend((0..edges.len()).filter(|&f| blocks[f] == Some(block)));
        }
        let connector = edges[e].connector;
        for (_, rack) in tied(scene.graph).filter(|(_, t)| t.connector == connector) {
            racked |= connector == ci;
            let rail = |f: &usize| {
                let conn = design.connectors.get(edges[*f].connector);
                conn.and_then(|c| c.kind.mech_joint()) == Some(rack.rail)
            };
            next.extend((0..edges.len()).find(rail));
        }
    }
    (out.into_iter().collect(), racked)
}

/// Of every edge between two rigid bodies the loops it lies in, as a number they share: two edges with
/// the same one lie in a loop together. `None`: it holds by weight, or lies within a body.
fn blocks(scene: &Scene) -> Vec<Option<usize>> {
    let edges = &scene.graph.edges;
    let between = |e: &AssemblyEdge| {
        let (a, b) = (*scene.cluster.get(e.a)?, *scene.cluster.get(e.b)?);
        let kind = scene.design.connectors.get(e.connector)?.kind;
        (a != b && !matches!(kind, ConnectorKind::Rest { .. })).then_some((a, b))
    };
    let ends: Vec<Option<(usize, usize)>> = edges.iter().map(between).collect();
    let n = 1 + scene.cluster.iter().copied().max().unwrap_or(0);
    let mut at: Vec<Vec<usize>> = vec![Vec::new(); n];
    for (e, ends) in ends.iter().enumerate() {
        if let Some((a, b)) = ends {
            at[*a].push(e);
            at[*b].push(e);
        }
    }
    // Depth first; an edge that nothing below it leads back past begins a block of its own (Hopcroft
    // and Tarjan).
    let mut out = vec![None; edges.len()];
    let (mut seen, mut low) = (vec![0usize; n], vec![0usize; n]);
    let (mut count, mut block) = (0, 0);
    let mut open: Vec<usize> = Vec::new();
    for root in 0..n {
        if seen[root] > 0 {
            continue;
        }
        // (Body, the edge it was come by, how many of its edges have been followed.)
        let mut way: Vec<(usize, Option<usize>, usize)> = vec![(root, None, 0)];
        count += 1;
        (seen[root], low[root]) = (count, count);
        while let Some(&mut (body, by, ref mut done)) = way.last_mut() {
            if let Some(&e) = at[body].get(*done) {
                *done += 1;
                let Some((a, b)) = ends[e].filter(|_| Some(e) != by) else {
                    continue;
                };
                let other = if a == body { b } else { a };
                if seen[other] == 0 {
                    count += 1;
                    (seen[other], low[other]) = (count, count);
                    open.push(e);
                    way.push((other, Some(e), 0));
                } else if seen[other] < seen[body] {
                    open.push(e);
                    low[body] = low[body].min(seen[other]);
                }
                continue;
            }
            way.pop();
            let (Some(by), Some(&(before, ..))) = (by, way.last()) else {
                continue;
            };
            low[before] = low[before].min(low[body]);
            if low[body] >= seen[before] {
                while let Some(e) = open.pop() {
                    out[e] = Some(block);
                    if e == by {
                        break;
                    }
                }
                block += 1;
            }
        }
    }
    out
}

/// What the connectors of a machine leave to the motion of its bodies against each other: one row for
/// each direction they hold, one for each joint's own.
struct Ties {
    held: Vec<Vec<f64>>,
    /// Which of these are the turn of a `rail`, and how far (rad) its guide lets it turn.
    keys: Vec<(usize, f64)>,
    joints: Vec<(usize, Vec<f64>)>,
    /// The turn that is asked about.
    asked: Option<Vec<f64>>,
    /// Every one is a slide or a rail along one direction: nothing ever turns.
    straight: bool,
}

impl Ties {
    /// The connectors of the `edges` of the assembly; asked is the turn of connector `ci`. `None` also
    /// where a `rail` among them may turn that nothing here ties: the poses are not those that are solved.
    fn read(scene: &Scene, edges: &[usize], ci: usize) -> Option<Ties> {
        let (design, graph) = (scene.design, scene.graph);
        let mut bodies: Vec<usize> = Vec::new();
        for &e in edges {
            let e = graph.edges.get(e)?;
            bodies.extend([*scene.cluster.get(e.a)?, *scene.cluster.get(e.b)?]);
        }
        bodies.sort_unstable();
        bodies.dedup();
        let body = |m: usize| bodies.binary_search(scene.cluster.get(m)?).ok();
        // What the motion of `a` and `b` against each other is along (`turn`: about) an axis of `w`.
        let row = |w: &Transform, axis: usize, turn: bool, (a, b): (usize, usize)| {
            let d = [w.rot[0][axis], w.rot[1][axis], w.rot[2][axis]];
            let p = w.trans;
            let cross = [
                p[1] * d[2] - p[2] * d[1],
                p[2] * d[0] - p[0] * d[2],
                p[0] * d[1] - p[1] * d[0],
            ];
            let mut out = vec![0.0; 6 * bodies.len()];
            for (m, sign) in [(a, -1.0), (b, 1.0)] {
                let at = 6 * body(m)?;
                for i in 0..3 {
                    if turn {
                        out[at + i] += sign * d[i];
                    } else {
                        out[at + i] += sign * cross[i] / ARM_MM;
                        out[at + 3 + i] += sign * d[i];
                    }
                }
            }
            Some(out)
        };
        let mut ties = Ties {
            held: Vec::new(),
            keys: Vec::new(),
            joints: Vec::new(),
            asked: None,
            straight: true,
        };
        let mut loose: Vec<Vec<f64>> = Vec::new();
        let mut along: Option<[f64; 3]> = None;
        for &e in edges {
            let e = &graph.edges[e];
            let conn = design.connectors.get(e.connector)?;
            let kind = conn
                .kind
                .mech_joint()
                .and_then(|j| design.mech_joints.get(j));
            let kind = kind.map(|spec| spec.kind);
            // (On a path the carriage's frame has the direction it travels in there.)
            let (side, part) = match kind {
                Some(MechKind::PathRail { .. }) => (conn.b, e.b),
                _ => (conn.a, e.a),
            };
            let Some(w) = world_interface_frame(design, graph, scene.solved, side, part) else {
                ties.straight = false;
                continue;
            };
            if e.connector == ci {
                ties.asked = row(&w, 2, true, (e.a, e.b));
            }
            let z = w.z_axis();
            let first = *along.get_or_insert(z);
            let slides = matches!(
                conn.kind,
                ConnectorKind::Slide { .. } | ConnectorKind::Rail { .. }
            );
            let same = (0..3).map(|i| z[i] * first[i]).sum::<f64>().abs() > 1.0 - 1e-12;
            ties.straight &= slides && same;
            if let (Some(j), Some(kind)) = (conn.kind.mech_joint(), kind) {
                let turns = matches!(kind, MechKind::Pivot | MechKind::Flexure { .. });
                ties.joints.push((j, row(&w, 2, turns, (e.a, e.b))?));
            }
            // (A nest's side walls hold; it may be lifted out and tilted.)
            let removed = match conn.kind {
                ConnectorKind::Nested => DofSet::from_slice(&[Dof::Tx, Dof::Ty]),
                kind => kind.removed_dof(),
            };
            for (axis, dof, about) in [
                (0, Dof::Tx, false),
                (1, Dof::Ty, false),
                (2, Dof::Tz, false),
                (0, Dof::Rx, true),
                (1, Dof::Ry, true),
                (2, Dof::Rz, true),
            ] {
                if !removed.contains(dof) {
                    continue;
                }
                let row = row(&w, axis, about, (e.a, e.b))?;
                if dof == Dof::Rz && matches!(conn.kind, ConnectorKind::Rail { .. }) {
                    if e.connector == ci {
                        continue;
                    }
                    let Some(by) = scene.guided.get(&e.connector).copied().flatten() else {
                        loose.push(row);
                        continue;
                    };
                    ties.keys.push((ties.held.len(), by));
                }
                ties.held.push(row);
            }
        }
        let own = design.connectors.get(ci)?.kind.mech_joint();
        let mut all = ties.held.clone();
        // (What a joint without a range does is not known either.)
        let known = |j: usize| {
            let ranged = design.mech_joints.get(j).is_some_and(|s| s.range.is_some());
            Some(j) != own && (ranged || is_rolled(scene.graph, j))
        };
        all.extend(
            ties.joints
                .iter()
                .filter(|j| known(j.0))
                .map(|j| j.1.clone()),
        );
        loose
            .into_iter()
            .all(|row| depends(all.clone(), row))
            .then_some(ties)
    }
}

/// Whether `row` is made up of `rows`.
fn depends(mut rows: Vec<Vec<f64>>, mut row: Vec<f64>) -> bool {
    const NONE: f64 = 1e-7;
    for col in 0..row.len() {
        let best =
            (0..rows.len()).max_by(|&a, &b| rows[a][col].abs().total_cmp(&rows[b][col].abs()));
        let Some(best) = best.filter(|&k| rows[k][col].abs() > NONE) else {
            if row[col].abs() > NONE {
                return false;
            }
            continue;
        };
        let lead = rows.swap_remove(best);
        for other in rows.iter_mut().chain([&mut row]) {
            let f = other[col] / lead[col];
            if f != 0.0 {
                for (o, l) in other.iter_mut().zip(&lead).skip(col) {
                    *o -= f * l;
                }
            }
        }
    }
    true
}
