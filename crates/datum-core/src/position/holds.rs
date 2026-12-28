//! What the connectors that are no joints hold: which members stand to each other as drawn, and
//! which connectors leave something open between them.
//!
//! A connector takes the directions that it holds by itself ([`held`]). Two members stand as drawn where no small
//! motion that all connectors allow moves one against the other. Joints count as holding nothing
//! here, so a member held by a joint and one bolt is open.

use super::chain::ONE_LINE;
use crate::assembly::{twist_rank, twist_row, AssemblyGraph, Transform, TwistRow};
use crate::ir::{ConnectorKind, Design, Dof, DofSet, MechKind};
use crate::mechanism::FastWalk;
use std::collections::BTreeMap;
use std::f64::consts::TAU;

/// Beyond this many bodies that only hold each other in rings, all of them count as open.
const MOST: usize = 64;
/// Motions this small beside the free one they come with are none.
const SMALL: f64 = 1e-9;

/// What a connector leaves open between two groups.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(super) enum Open {
    /// Only the turn about the Z of this frame (in the world, as drawn).
    Turn(Transform),
    More,
}

pub(super) struct Holds {
    /// The group of each member: within one, all stand as drawn.
    pub(super) group: Vec<usize>,
    /// The connectors between two groups, no joints.
    pub(super) open: BTreeMap<usize, Open>,
    /// Groups that an open turn only spins in place, by the connector that leaves it: all that is
    /// connected to such a pin turns about the same line. A joint on it counts from the drawing,
    /// however far the pin is turned; a place on it is open.
    pub(super) pins: BTreeMap<usize, usize>,
}

/// A connector that holds less than everything.
struct Mate {
    connector: usize,
    members: [usize; 2],
    frame: Option<Transform>,
    held: DofSet,
}

/// All but the turn about the connector's own line.
fn all_but_turn() -> DofSet {
    DofSet::from_slice(&[Dof::Tx, Dof::Ty, Dof::Tz, Dof::Rx, Dof::Ry])
}

/// The directions a connector holds by itself. What only the built geometry can show to be held is
/// free.
pub(super) fn held(kind: ConnectorKind) -> DofSet {
    match kind {
        ConnectorKind::Glued
        | ConnectorKind::Attach
        | ConnectorKind::Bayonet { .. }
        | ConnectorKind::PanelMount => DofSet::ALL,
        // (How far a printed screw is turned in the end is not known.)
        ConnectorKind::Bolted { .. }
        | ConnectorKind::BoltedWithWasher { .. }
        | ConnectorKind::Screw { .. } => all_but_turn(),
        ConnectorKind::Coaxial | ConnectorKind::FaceMate => kind.removed_dof(),
        // Lift and spin (`E0366`).
        ConnectorKind::Nested => DofSet::from_slice(&[Dof::Tx, Dof::Ty, Dof::Rx, Dof::Ry]),
        // The way back out (`E0366`).
        ConnectorKind::Dovetail { .. } => kind.removed_dof(),
        // Whether they hold at all is proven on their geometry.
        ConnectorKind::Ball { .. }
        | ConnectorKind::Hinge { .. }
        | ConnectorKind::Peg { .. }
        | ConnectorKind::Lock { .. } => DofSet::EMPTY,
        // It turns with the other wheel, and other connectors carry it.
        ConnectorKind::GearMesh => DofSet::EMPTY,
        // Where the links stand is a matter of the chain's phase.
        ConnectorKind::Ride { .. } => DofSet::EMPTY,
        // Joints, which are followed.
        ConnectorKind::Flexure { .. }
        | ConnectorKind::Pivot { .. }
        | ConnectorKind::Slide { .. }
        | ConnectorKind::Rail { .. }
        | ConnectorKind::PathRail { .. }
        | ConnectorKind::Rest { .. } => DofSet::EMPTY,
    }
}

fn root(of: &[usize], mut m: usize) -> usize {
    while of[m] != m {
        m = of[m];
    }
    m
}

fn join(of: &mut [usize], a: usize, b: usize) {
    let (a, b) = (root(of, a), root(of, b));
    of[a.max(b)] = a.min(b);
}

impl Holds {
    /// `placed`: the members as drawn. `driven`: the joints that are moved or held.
    pub(super) fn of(
        design: &Design,
        graph: &AssemblyGraph,
        walk: &FastWalk,
        placed: &[Option<Transform>],
        driven: &dyn Fn(usize) -> bool,
    ) -> Holds {
        let n = graph.len();
        let world = |interface: usize, m: usize| -> Option<Transform> {
            let shape = graph.parts.get(m)?.shape;
            let on = crate::assembly::interface_member_frame(design, interface, shape);
            Some((*placed.get(m)?)?.compose(&on.ok()??))
        };
        let mut of: Vec<usize> = (0..n).collect();
        let mut mates = Vec::new();
        for e in graph.edges.iter().filter(|e| e.a < n && e.b < n) {
            let Some(c) = design.connectors.get(e.connector) else {
                continue;
            };
            if c.kind.mech_joint().is_some() {
                continue;
            }
            let held = held(c.kind);
            if held == DofSet::ALL {
                join(&mut of, e.a, e.b);
                continue;
            }
            let located = crate::assembly::connector_is_located(design, c);
            mates.push(Mate {
                connector: e.connector,
                members: [e.a, e.b],
                frame: world(c.a, e.a).filter(|_| located),
                held,
            });
        }
        together(&mut of, &mates);
        let group: Vec<usize> = (0..n).map(|m| root(&of, m)).collect();
        let mut open = BTreeMap::new();
        for m in &mates {
            if group[m.members[0]] == group[m.members[1]] {
                continue;
            }
            let turn = m.held == all_but_turn();
            let what = m.frame.filter(|_| turn).map_or(Open::More, Open::Turn);
            open.insert(m.connector, what);
        }
        let mut holds = Holds {
            group,
            open,
            pins: BTreeMap::new(),
        };
        for m in &mates {
            let Some(&Open::Turn(line)) = holds.open.get(&m.connector) else {
                continue;
            };
            let screw = design.connectors[m.connector].kind.screw();
            let turns = screw.and_then(|k| Some(design.screws.get(k)?.turns()));
            // The thread's side is the one that turns, if nothing else is said.
            for side in [1, 0] {
                let member = m.members[side];
                let of = holds.group[member];
                let turned = turns.is_some_and(|t| [t.hole(), t.thread()][side]);
                // Drawn from the other side on, the screw carries it.
                let mut tree = walk.tree.iter();
                let hangs = tree.any(|t| t.connector == m.connector && t.child == member);
                let spins = |j: usize| {
                    let Some(joint) = design.mech_joints.get(j) else {
                        return false;
                    };
                    let full = |r: (f64, f64)| r.1 - r.0 >= TAU - super::chain::ON_RANGE;
                    match joint.kind {
                        MechKind::Slide => true,
                        MechKind::Pivot if driven(j) => turned && hangs,
                        MechKind::Pivot => turned || joint.range.is_none_or(full),
                        _ => false,
                    }
                };
                let only_spins = graph.edges.iter().all(|e| {
                    let on = [e.a, e.b].map(|x| holds.group.get(x) == Some(&of));
                    if e.connector == m.connector || on[0] == on[1] {
                        return true;
                    }
                    let Some(c) = design.connectors.get(e.connector) else {
                        return false;
                    };
                    let (i, x) = if on[0] { (c.a, e.a) } else { (c.b, e.b) };
                    let near = world(i, x).is_some_and(|w| one_line(&line, &w));
                    near && c.kind.mech_joint().is_some_and(spins)
                });
                if only_spins && holds.group.first() != Some(&of) && !holds.pins.contains_key(&of) {
                    holds.pins.insert(of, m.connector);
                    break;
                }
            }
        }
        holds
    }
}

/// Whether the Z of two frames is one line, as far as numbers tell.
pub(super) fn one_line(e: &Transform, f: &Transform) -> bool {
    let r = e.inverse().compose(f);
    let off = r.trans[0].abs().max(r.trans[1].abs());
    off <= ONE_LINE.0 && r.rot[0][2].abs().max(r.rot[1][2].abs()) <= ONE_LINE.1
}

fn rows(m: &Mate, c: [f64; 3], scale: f64) -> Vec<TwistRow> {
    let Some(w) = &m.frame else {
        return Vec::new();
    };
    let of = |(k, d): (usize, Dof)| {
        let holds = m.held.contains(d);
        holds.then(|| twist_row(w, k % 3, k > 2, c, scale))
    };
    let dofs = [Dof::Tx, Dof::Ty, Dof::Tz, Dof::Rx, Dof::Ry, Dof::Rz];
    dofs.into_iter().enumerate().filter_map(of).collect()
}

/// A point among the mates, and how far they are from it.
fn middle(mates: &[&Mate]) -> ([f64; 3], f64) {
    let at: Vec<[f64; 3]> = (mates.iter().filter_map(|m| Some(m.frame?.trans))).collect();
    let c = at.first().copied().unwrap_or_default();
    let far = |p: &[f64; 3]| (0..3).map(|i| (p[i] - c[i]).powi(2)).sum::<f64>().sqrt();
    (c, at.iter().map(far).fold(1.0, f64::max))
}

/// Join the members in `of` that `mates` hold to each other.
fn together(of: &mut [usize], mates: &[Mate]) {
    // Two bodies, all that is between them.
    loop {
        let mut pairs: BTreeMap<(usize, usize), Vec<&Mate>> = BTreeMap::new();
        for m in mates {
            let [a, b] = m.members.map(|x| root(of, x));
            if a != b {
                pairs.entry((a.min(b), a.max(b))).or_default().push(m);
            }
        }
        let mut joined = false;
        for ((a, b), between) in &pairs {
            let (c, scale) = middle(between);
            let all: Vec<TwistRow> = between.iter().flat_map(|m| rows(m, c, scale)).collect();
            if twist_rank(&all) == 6 {
                join(of, *a, *b);
                joined = true;
            }
        }
        if joined {
            continue;
        }
        // What has one neighbour holds nothing else. The rest are rings: all at once.
        let mut left: Vec<(usize, usize)> = pairs.keys().copied().collect();
        loop {
            let ends = |x: usize| left.iter().filter(|(a, b)| *a == x || *b == x).count();
            let more: Vec<_> = (left.iter().copied())
                .filter(|&(a, b)| ends(a) > 1 && ends(b) > 1)
                .collect();
            if more.len() == left.len() {
                break;
            }
            left = more;
        }
        let ring: Vec<&Mate> = left.iter().flat_map(|p| pairs[p].iter().copied()).collect();
        rings(of, &ring);
        return;
    }
}

/// The free motions of all bodies in `mates` at once: those that move alike are one.
fn rings(of: &mut [usize], mates: &[&Mate]) {
    let mut bodies: Vec<usize> = (mates.iter().flat_map(|m| m.members))
        .map(|m| root(of, m))
        .collect();
    bodies.sort_unstable();
    bodies.dedup();
    if bodies.is_empty() || bodies.len() > MOST {
        return;
    }
    let (c, scale) = middle(mates);
    let n = 6 * bodies.len();
    let mut all: Vec<Vec<f64>> = Vec::new();
    for m in mates {
        let [a, b] = m.members.map(|x| bodies.binary_search(&root(of, x)));
        let (Ok(a), Ok(b)) = (a, b) else {
            return;
        };
        for r in rows(m, c, scale) {
            let mut row = vec![0.0; n];
            for (k, x) in r.into_iter().enumerate() {
                row[6 * a + k] = -x;
                row[6 * b + k] = x;
            }
            all.push(row);
        }
    }
    // Reduced to one pivot a row; each other column is a free motion.
    let mut pivots: Vec<usize> = Vec::new();
    for col in 0..n {
        let k = pivots.len();
        let size = |r: &usize| all[*r][col].abs();
        let Some(best) = (k..all.len()).max_by(|a, b| size(a).total_cmp(&size(b))) else {
            break;
        };
        if size(&best) <= SMALL {
            continue;
        }
        all.swap(k, best);
        let by = all[k][col];
        all[k].iter_mut().for_each(|x| *x /= by);
        let pivot = all[k].clone();
        for (r, row) in all.iter_mut().enumerate() {
            let f = row[col];
            if r != k && f != 0.0 {
                row.iter_mut().zip(&pivot).for_each(|(x, p)| *x -= f * p);
            }
        }
        pivots.push(col);
    }
    let free: Vec<usize> = (0..n)
        .filter(|c| pivots.binary_search(c).is_err())
        .collect();
    let moves = |x: usize, f: usize| match pivots.binary_search(&x) {
        Ok(k) => -all[k][f],
        Err(_) => f64::from(u8::from(x == f)),
    };
    let alike = |a: usize, b: usize| {
        let same = |k, f| (moves(6 * a + k, f) - moves(6 * b + k, f)).abs() <= SMALL;
        free.iter().all(|&f| (0..6).all(|k| same(k, f)))
    };
    for b in 1..bodies.len() {
        if let Some(a) = (0..b).find(|&a| alike(a, b)) {
            join(of, bodies[a], bodies[b]);
        }
    }
}
