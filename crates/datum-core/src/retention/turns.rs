//! The angles a part can turn to on its pin / guide.
//!
//! A `rail` holds the turn. A `pivot` with a range turns over it, one without a range and the
//! carriage of a round `slide` to any angle. Where the rest of the machine ties the turn to its
//! drives (a link of a four-bar, a carriage on two rods) it takes only the angles those give it:
//! the drives are moved over their ranges and the angle is read.
//!
//! Tied is what every connector together leaves no freedom to: with the drives held still, a turn
//! about the axis breaks one of them. A `rest` holds by weight only, so it ties nothing.

use super::plan_view::Arc;
use super::slide_off::Scene;
use crate::assembly::{world_interface_frame, SolveResult, Transform};
use crate::ir::{ConnectorKind, Dof, DofSet, MechKind};
use std::f64::consts::TAU;

/// The angles any part takes that turns freely.
pub(super) const ANY: Arc = (0.0, TAU);
/// The poses of the drives that are looked at: per drive, with one, two or three of them.
const POSES: [usize; 3] = [33, 13, 7];
/// How often the poses beside the outermost angle are looked at closer.
const CLOSER: usize = 8;
/// The arm (mm) that makes a turn a length.
const ARM_MM: f64 = 10.0;

/// The angles (rad) of the connector `ci`'s hub / carriage against its pin / guide, from where they
/// are drawn, about the pin frame's `+Z`: by the connector itself.
pub(super) fn declared(scene: &Scene, ci: usize) -> Vec<Arc> {
    let connector = scene.design.connectors.get(ci);
    let joint = connector.and_then(|c| Some((c.kind, c.kind.mech_joint()?)));
    let Some((ConnectorKind::Pivot { .. }, j)) = joint else {
        return match joint {
            Some((ConnectorKind::Slide { .. }, _)) => vec![ANY],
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
    let values = crate::mechanism::joint_values(scene.design, scene.graph, scene.solved);
    let at = values.get(j).cloned().flatten();
    let at = at.and_then(|v| v.first().copied()).unwrap_or(0.0);
    let at = crate::mechanism::near_range(spec, at);
    vec![((lo - at).min(0.0), (hi - at).max(0.0))]
}

/// The turn of connector `ci`'s hub / carriage against its pin / guide in the machine `solved`.
fn turn(scene: &Scene, ci: usize, solved: &SolveResult) -> Option<f64> {
    let (design, graph) = (scene.design, scene.graph);
    let conn = design.connectors.get(ci)?;
    let e = graph.edges.iter().find(|e| e.connector == ci)?;
    let a = world_interface_frame(design, graph, solved, conn.a, e.a)?;
    let b = world_interface_frame(design, graph, solved, conn.b, e.b)?;
    let m = a.inverse().compose(&b);
    Some(m.rot[1][0].atan2(m.rot[0][0]))
}

/// The angles the drives of the machine give connector `ci`, as [`declared`] counts them. `None`:
/// nothing ties its turn to them, or it is not known how.
pub(super) fn driven(scene: &Scene, ci: usize) -> Option<Vec<Arc>> {
    let design = scene.design;
    if !tied(scene, ci)? {
        return None;
    }
    let own = design.connectors.get(ci)?.kind.mech_joint()?;
    let drawn = turn(scene, ci, scene.solved)?;
    let near = |x: f64, by: f64| x - TAU * ((x - by) / TAU).round();
    // (A pose at which a loop does not close is none: the motion check says so.)
    let read = |pose: &[(usize, usize, f64)]| -> Option<f64> {
        let found = crate::mechanism::solve_geometric_pose(design, scene.graph, pose);
        if !found.converged {
            return None;
        }
        let (solved, _) = crate::assembly::walk_with(design, scene.graph, &found.coords);
        turn(scene, ci, &solved).map(|t| t - drawn)
    };
    let step =
        |(lo, hi): (f64, f64), n: usize, k: usize| lo + (hi - lo) * k as f64 / (n - 1) as f64;
    // The drives that turn it.
    let mut drives: Vec<(usize, (f64, f64))> = Vec::new();
    for (j, spec) in design.mech_joints.iter().enumerate() {
        // (Its own turn is what is asked; its own travel may turn it.)
        let asked = j == own && spec.kind != MechKind::Slide;
        let Some(range) = spec.range.filter(|_| !asked) else {
            continue;
        };
        let turns = (0..POSES[2]).any(|k| {
            let at = read(&[(j, 0, step(range, POSES[2], k))]);
            at.is_some_and(|t| near(t, 0.0).abs() > 1e-6)
        });
        if turns {
            drives.push((j, range));
        }
    }
    // Those with no value of their own follow the others; one of them is enough.
    let (led, follow): (Vec<_>, Vec<_>) =
        (drives.into_iter()).partition(|d| design.mech_joints[d.0].at.is_some());
    let drives = if led.is_empty() {
        follow.into_iter().take(1).collect()
    } else {
        led
    };
    let n = match drives.len() {
        0 => return Some(vec![(0.0, 0.0)]),
        k => *POSES.get(k - 1)?,
    };
    let count = n.pow(drives.len() as u32);
    let pose = |k: usize| -> Vec<(usize, usize, f64)> {
        let digits = (0..drives.len()).scan(k, |k, _| {
            let digit = *k % n;
            *k /= n;
            Some(digit)
        });
        let at = drives.iter().zip(digits);
        at.map(|(d, k)| (d.0, 0, step(d.1, n, k))).collect()
    };
    // Every angle a whole number of turns nearest the one before it.
    let mut angles: Vec<Option<f64>> = Vec::new();
    let mut most = 0.0_f64;
    for k in 0..count {
        // (The pose one step back along the first drive that has one.)
        let before = (0..drives.len())
            .map(|d| n.pow(d as u32))
            .find(|place| (k / place) % n > 0)
            .and_then(|place| angles[k - place]);
        let angle = read(&pose(k)).map(|t| near(t, before.unwrap_or(0.0)));
        if let (Some(a), Some(b)) = (angle, before) {
            most = most.max((a - b).abs());
        }
        angles.push(angle);
    }
    if most > 0.25 * TAU {
        return None;
    }
    let known = || angles.iter().flatten().copied();
    let mut ends = (known().reduce(f64::min)?, known().reduce(f64::max)?);
    if let [(j, range)] = drives[..] {
        // Closer round the outermost ones.
        for (end, sign) in [(&mut ends.0, -1.0), (&mut ends.1, 1.0)] {
            let mut at = angles.iter().position(|a| *a == Some(*end))? as f64;
            let mut by = 0.5;
            for _ in 0..CLOSER {
                for side in [at - by, at + by] {
                    let q = range.0 + (range.1 - range.0) * side / (n - 1) as f64;
                    let inside = side >= 0.0 && side <= (n - 1) as f64;
                    let there = inside.then(|| read(&[(j, 0, q)])).flatten();
                    if let Some(t) = there.map(|t| near(t, *end)) {
                        if (t - *end) * sign > 0.0 {
                            (*end, at) = (t, side);
                        }
                    }
                }
                by *= 0.5;
            }
        }
        most = 1e-3;
    }
    let (from, to) = (ends.0 - most, ends.1 + most);
    Some(vec![if to - from >= TAU {
        ANY
    } else {
        (from.min(0.0), to.max(0.0))
    }])
}

/// Whether the rest of the machine leaves connector `ci` no turn about its axis while the drives
/// stand still.
fn tied(scene: &Scene, ci: usize) -> Option<bool> {
    let (design, graph) = (scene.design, scene.graph);
    // (A pinion turns as its rack travels.)
    if design.rack_drives.iter().any(|d| d.pivot_connector == ci) {
        return Some(true);
    }
    let bodies = {
        let mut ids = scene.cluster.to_vec();
        ids.sort_unstable();
        ids.dedup();
        ids
    };
    let width = 6 * bodies.len();
    let body = |m: usize| bodies.binary_search(scene.cluster.get(m)?).ok();
    // What the motion of `a` and `b` against each other is along (`turn`: about) the frame's axis.
    let row =
        |w: &Transform, axis: usize, turn: bool, (a, b): (usize, usize)| -> Option<Vec<f64>> {
            let d = [w.rot[0][axis], w.rot[1][axis], w.rot[2][axis]];
            let p = w.trans;
            let cross = [
                p[1] * d[2] - p[2] * d[1],
                p[2] * d[0] - p[0] * d[2],
                p[0] * d[1] - p[1] * d[0],
            ];
            let mut out = vec![0.0; width];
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
    let mut held: Vec<Vec<f64>> = Vec::new();
    let mut asked = None;
    for e in &graph.edges {
        let Some(conn) = design.connectors.get(e.connector) else {
            continue;
        };
        let parts = (e.a, e.b);
        if body(e.a) == body(e.b) || matches!(conn.kind, ConnectorKind::Rest { .. }) {
            continue;
        }
        let Some(w) = world_interface_frame(design, graph, scene.solved, conn.a, e.a) else {
            continue;
        };
        if e.connector == ci {
            asked = row(&w, 2, true, parts);
        }
        // (A nest's side walls hold; it may be lifted out and tilted.)
        let removed = match conn.kind {
            ConnectorKind::Nested => DofSet::from_slice(&[Dof::Tx, Dof::Ty]),
            kind => kind.removed_dof(),
        };
        let joint = conn
            .kind
            .mech_joint()
            .and_then(|j| design.mech_joints.get(j));
        let drive = joint.filter(|s| s.range.is_some() && e.connector != ci);
        let turns =
            drive.is_some_and(|s| matches!(s.kind, MechKind::Pivot | MechKind::Flexure { .. }));
        for (axis, dof, about) in [
            (0, Dof::Tx, false),
            (1, Dof::Ty, false),
            (2, Dof::Tz, false),
            (0, Dof::Rx, true),
            (1, Dof::Ry, true),
            (2, Dof::Rz, true),
        ] {
            let still = drive.is_some() && axis == 2 && about == turns;
            if removed.contains(dof) || still {
                held.push(row(&w, axis, about, parts)?);
            }
        }
    }
    let asked = asked?;
    Some(depends(held, asked))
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
