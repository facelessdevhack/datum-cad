//! How a train of gears turns.
//!
//! Every `gear_drive` gives one equation between the coordinates (rad) of the pivots on the way from
//! the one gear to the other, every `rack_drive` one between its pinion's pivot and the way its
//! carriage goes. The body that holds both axes of a mesh is its CARRIER; the gears are counted against it,
//! each about its own `+Z`, wherever it goes itself:
//!
//! ```text
//!     z0 · s0 · (turn of gear 0 against the carrier) = z1 · s1 · (turn of gear 1 against it)
//! ```
//!
//! with the senses `s` of [`crate::gear_drive::Pitch::senses`], whatever kind of gears they are.
//!
//! All coefficients are integers and are kept so ([`reduce`]). The pivots that the equations settle
//! follow the others and the racks ([`Coupling`]); what they leave open is free.

use super::{EdgeMotion, FastWalk, TreeEdge};
use crate::assembly::{AssemblyGraph, SolveResult, Transform};
use crate::collide::dot;
use crate::diag::{Diagnostic, Label};
use crate::gear_drive::planets::{self, Meshing};
use crate::gear_drive::{GearDrive, ON_GEAR_MM};
use crate::ir::{ConnectorKind, Design, MechKind, MotionRef};
use crate::seating::GearSeat;
use std::collections::BTreeMap;

/// Two turns (rad) no farther apart than this are one pose.
const SAME_POSE: f64 = 1e-7;

/// The coordinate of a pivot that others settle: `Σ by · (coordinate of joint) + Σ by · (roll of a rack)`.
#[derive(Clone, Debug, PartialEq)]
pub(crate) struct Coupling {
    pub(crate) pivot: usize,
    /// Index in `Design::couples`, leader and follower component.
    pub(crate) prescribed: Option<(usize, MotionRef, usize)>,
    /// The pivots it follows, none of which follows another one.
    pub(crate) of: Vec<(usize, f64)>,
    pub(crate) racks: Vec<Rolled>,
    /// The numbers of [`Coupling::of`] as they are counted: a fraction for each, nothing left to divide by, the lower
    /// number positive.
    pub(crate) whole: Vec<(i128, i128)>,
}

/// `by` times the turn ([`crate::path_rail::RackDrive::turn`]) of the pinion of rack drive `drive` on
/// the way of the `rail_along` joint `rail`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) struct Rolled {
    pub(crate) drive: usize,
    pub(crate) rail: usize,
    pub(crate) by: f64,
}

/// One `gear_drive` whose gears are both in an assembly.
#[derive(Clone, Debug, PartialEq)]
pub(crate) struct Mesh {
    pub(crate) drive: usize,
    pub(crate) members: [usize; 2],
    /// Every member on the way from the one to the other, both among them.
    pub(crate) way: Vec<usize>,
    /// The frames of the gears in the world.
    pub(crate) frames: [Transform; 2],
    /// Its equation: the pivots and their coefficients, those on the axis of gear 0 first.
    row: Vec<(usize, i128)>,
    /// Of each of them the member on the side of gear 1.
    far: Vec<usize>,
    /// How many of them are on the axis of gear 0.
    first: usize,
}

/// Why the equation of a `gear_drive` cannot be set up.
#[derive(Clone, Debug, PartialEq)]
pub(crate) enum NoMesh {
    /// A gear of it is not in the assembly.
    Absent,
    /// What the message says after "`gear_drive`: ".
    Wrong(String),
}

/// What is wrong with a train.
#[derive(Clone, Debug, PartialEq)]
pub(crate) enum Fault {
    /// Neither gear of this pair (of the equations given) can ever turn against the part that carries both.
    Locked(usize),
    /// The rolls of these racks (drive, rail, coefficient of the turn) have to cancel each other.
    Racks(Vec<Rolled>),
    /// The pose of the pivot (its `at`) is settled by the others already: it has to agree.
    Posed(usize),
    /// The numbers of the teeth multiply past what is counted exactly.
    TooLarge,
}

/// A pinion that rolls on a rack: rack drive, rail joint, pivot, teeth, sense.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Pinion {
    pub(crate) drive: usize,
    pub(crate) rail: usize,
    pub(crate) pivot: usize,
    pub(crate) teeth: u32,
    pub(crate) sign: f64,
    /// How far (rad) it may turn either way in the play between it and its rack.
    pub(crate) play: f64,
}

/// How a caller wants the pivots settled: those it sets itself lead.
pub(crate) struct Order<'a> {
    pub(crate) design: &'a Design,
    pub(crate) set: &'a [usize],
}

impl Order<'_> {
    /// Which of two pivots follows the other: the greater one.
    fn rank(&self, joint: usize) -> (bool, bool, bool, std::cmp::Reverse<usize>) {
        let of = self.design.mech_joints.get(joint);
        (
            self.set.contains(&joint),
            of.is_some_and(|m| m.at.is_some()),
            of.is_some_and(|m| m.range.is_some()),
            std::cmp::Reverse(joint),
        )
    }
}

/// (`0` of two zeros.)
pub(crate) fn gcd(mut a: i128, mut b: i128) -> i128 {
    while b != 0 {
        (a, b) = (b, a % b);
    }
    a.abs()
}

/// `p / q` (`q` not 0) with nothing left to divide by and the lower number positive.
fn fraction(p: i128, q: i128) -> (i128, i128) {
    let common = gcd(p, q) * q.signum();
    (p / common, q / common)
}

/// Gauss and Jordan on whole numbers: each of the first `leads` columns that can be is brought to one
/// row alone. Returns these `(row, column)`; the rows after the last one of them have nothing left in the
/// first `leads` columns. `None`: a number is too large.
fn reduce(rows: &mut [Vec<i128>], leads: usize) -> Option<Vec<(usize, usize)>> {
    let mut settled: Vec<(usize, usize)> = Vec::new();
    for column in 0..leads {
        let done = settled.len();
        let open = (done..rows.len()).filter(|&r| rows[r][column] != 0);
        let Some(lead) = open.min_by_key(|&r| (rows[r][column].unsigned_abs(), r)) else {
            continue;
        };
        rows.swap(done, lead);
        let of = rows[done].clone();
        for (_, row) in rows.iter_mut().enumerate().filter(|(r, _)| *r != done) {
            if row[column] == 0 {
                continue;
            }
            let common = gcd(of[column], row[column]);
            let (up, down) = (of[column] / common, row[column] / common);
            for (x, y) in row.iter_mut().zip(&of) {
                *x = (x.checked_mul(up)?).checked_sub(y.checked_mul(down)?)?;
            }
            let common = row.iter().fold(0, |g, &x| gcd(g, x)).max(1);
            row.iter_mut().for_each(|x| *x /= common);
        }
        settled.push((done, column));
    }
    Some(settled)
}

impl Solved {
    /// Whether `Σ by · coordinate` over `row` is nothing whatever the pivots that lead and the racks do.
    fn stands_still(&self, row: &[(usize, i128)]) -> bool {
        let of = |j: usize| self.joints.iter().position(|&k| k == j);
        let mut sum = vec![(0.0_f64, 0.0_f64); self.table.first().map_or(0, Vec::len)];
        for &(joint, by) in row {
            let Some(c) = of(joint) else {
                return false;
            };
            let mut add = |k: usize, x: f64| {
                sum[k] = (sum[k].0 + x, sum[k].1 + x.abs());
            };
            match self.settled.iter().find(|s| s.1 == c) {
                None => add(c, by as f64),
                Some(&(r, _)) => {
                    let line = &self.table[r];
                    let others = line.iter().enumerate().filter(|(k, _)| *k != c);
                    others.for_each(|(k, &x)| add(k, -(by as f64) * x as f64 / line[c] as f64));
                }
            }
        }
        // (What rounding leaves of numbers that cancel.)
        sum.iter().all(|(x, all)| x.abs() <= 1e-12 * all)
    }
}

/// The equations of a train, solved: `table` has a column for each of `joints`, then one for each pinion and, where they
/// are asked for, one for what each mesh is off its equation. `settled`: the `(row, column)` of every pivot that follows.
struct Solved {
    joints: Vec<usize>,
    table: Vec<Vec<i128>>,
    settled: Vec<(usize, usize)>,
}

/// `rows`: the equations of the meshes. `loose`: each mesh may be off its own by something. `None`: a number is too large.
fn solve(
    order: &Order,
    rows: &[&[(usize, i128)]],
    pinions: &[Pinion],
    loose: bool,
) -> Option<Solved> {
    let mut joints: Vec<usize> = (rows.iter().flat_map(|r| r.iter().map(|t| t.0)))
        .chain(pinions.iter().map(|p| p.pivot))
        .collect();
    joints.sort_unstable();
    joints.dedup();
    // (A pinion does as its rack says.)
    joints.sort_by_key(|&j| (pinions.iter().all(|p| p.pivot != j), order.rank(j)));
    let leads = joints.len();
    let mut table = Vec::new();
    let meshes = if loose { rows.len() } else { 0 };
    let empty = || vec![0i128; leads + pinions.len() + meshes];
    let column = |j: usize| joints.iter().position(|&k| k == j);
    for (k, row) in rows.iter().enumerate() {
        let mut line = empty();
        if loose {
            line[leads + pinions.len() + k] = -1;
        }
        for &(j, by) in *row {
            if let Some(c) = column(j) {
                line[c] += by;
            }
        }
        table.push(line);
    }
    for (k, p) in pinions.iter().enumerate() {
        let mut line = empty();
        if let Some(c) = column(p.pivot) {
            line[c] = i128::from(p.teeth);
        }
        line[leads + k] = if p.sign < 0.0 { 1 } else { -1 };
        table.push(line);
    }
    let settled = reduce(&mut table, leads)?;
    Some(Solved {
        joints,
        table,
        settled,
    })
}

/// What follows what, and what is wrong with it. `rows`: the equations of the meshes.
pub(crate) fn settle(
    order: &Order,
    rows: &[&[(usize, i128)]],
    pinions: &[Pinion],
) -> (Vec<Coupling>, Vec<Fault>) {
    let Some(solved) = solve(order, rows, pinions, false) else {
        return (Vec::new(), vec![Fault::TooLarge]);
    };
    let Solved {
        joints,
        table,
        settled,
    } = solved;
    let leads = joints.len();
    // One turn of a pinion is as many teeth of its rack as it has.
    let rolled = |row: &[i128], over: f64| -> Vec<Rolled> {
        (pinions.iter().zip(&row[leads..]))
            .filter(|(_, by)| **by != 0)
            .map(|(p, &by)| Rolled {
                drive: p.drive,
                rail: p.rail,
                by: by as f64 * f64::from(p.teeth) / over,
            })
            .collect()
    };
    let mut faults = Vec::new();
    let mut couplings = Vec::new();
    for &(r, c) in &settled {
        let (row, over) = (&table[r], -table[r][c] as f64);
        let mut by: Vec<(usize, i128)> = (joints.iter().zip(row).enumerate())
            .filter(|&(k, (_, by))| k != c && *by != 0)
            .map(|(_, (&j, &by))| (j, by))
            .collect();
        by.sort_by_key(|s| s.0);
        let of = by.iter().map(|&(j, by)| (j, by as f64 / over)).collect();
        let whole = by.iter().map(|&(_, by)| fraction(by, -row[c])).collect();
        let racks = rolled(row, over);
        let pivot = joints[c];
        let posed = (order.design.mech_joints.get(pivot)).is_some_and(|m| m.at.is_some());
        if posed {
            faults.push(Fault::Posed(pivot));
        }
        couplings.push(Coupling {
            prescribed: None,
            pivot,
            of,
            racks,
            whole,
        });
    }
    for row in &table[settled.len()..] {
        let racks = rolled(row, 1.0);
        if !racks.is_empty() {
            faults.push(Fault::Racks(racks));
        }
    }
    couplings.sort_by_key(|c| c.pivot);
    (couplings, faults)
}

/// A pivot of a train that leads and that no range bounds: none of its own and none of what it turns.
#[derive(Clone, Debug, PartialEq)]
pub(crate) struct Free {
    pub(crate) pivot: usize,
    /// After how many whole turns of it, the other leaders at rest, every gear of the train stands as before, and
    /// how many turns the fastest pivot of the train makes in that. `None`: too many to count.
    pub(crate) turns: Option<(i128, i128)>,
}

/// The joints with a range. Where they lead a train, only what none of them bounds is left to lead with them.
fn ranged(design: &Design) -> Vec<usize> {
    let joints = design.mech_joints.iter().enumerate();
    (joints.filter(|(_, m)| m.range.is_some()).map(|(j, _)| j)).collect()
}

/// The pivots of the trains of `graph` that follow others, each with the least and the greatest coordinate (rad) that the
/// ranges of its train and the play in it leave it. `off`: how far each `gear_drive` may be off its equation either way
/// (rad, times the teeth of the gear that turns by it); one that is not named does not hold its gears, and no rack
/// holds its pinion. Left out is what nothing bounds.
pub(crate) fn turns_held(
    design: &Design,
    graph: &AssemblyGraph,
    off: &BTreeMap<usize, f64>,
) -> BTreeMap<usize, [f64; 2]> {
    turns_in(design, &held(design, graph, off), off)
}

/// The same of the trains with all their gears and racks as they are drawn.
pub(crate) fn turns_drawn(design: &Design, graph: &AssemblyGraph) -> BTreeMap<usize, [f64; 2]> {
    let train = Train::drawn(design, graph);
    turns_in(design, &train, &train.off_drawn(design))
}

fn turns_in(
    design: &Design,
    train: &Train,
    off: &BTreeMap<usize, f64>,
) -> BTreeMap<usize, [f64; 2]> {
    let set = ranged(design);
    let order = Order { design, set: &set };
    let couplings = train.couplings(&order);
    let Some(loose) = Loose::of(design, train, &order, off) else {
        return BTreeMap::new();
    };
    let ends = |c: &Coupling| {
        let row = [(c.pivot, 1)];
        let [lo, hi] = reached(design, &row, &couplings)?;
        let play = loose.of_row(&row);
        Some((c.pivot, [lo - play, hi + play]))
    };
    couplings.iter().filter_map(ends).collect()
}

/// How far the pivots of a train may stand off where its equations have them: every pair that turns one of them has play.
struct Loose {
    /// Per pivot that follows: per `gear_drive` or rack (the latter counted on after all `gear_drive`s) by what (rad).
    by: BTreeMap<usize, Vec<(usize, f64)>>,
}

impl Loose {
    /// `off` as [`turns_held`] has it.
    fn of(
        design: &Design,
        train: &Train,
        order: &Order,
        off: &BTreeMap<usize, f64>,
    ) -> Option<Loose> {
        let rows = train.rows();
        let only: Vec<_> = rows.iter().map(|r| r.1).collect();
        let solved = solve(order, &only, &train.pinions, true)?;
        let leads = solved.joints.len();
        // (A rack and its pinion: an angle of the pinion, times its teeth, as its equation has it.)
        let racks = train.pinions.iter().map(|p| {
            let play = p.play * f64::from(p.teeth);
            (design.gear_drives.len() + p.drive, play)
        });
        let meshes = rows.iter().map(|&(drive, _)| {
            let off = off.get(&drive).copied();
            (drive, off.unwrap_or(f64::INFINITY))
        });
        let plays: Vec<(usize, f64)> = racks.chain(meshes).collect();
        let by = solved.settled.iter().map(|&(r, c)| {
            let row = &solved.table[r];
            let over = row[c] as f64;
            let of = plays.iter().zip(&row[leads..]).filter(|(_, by)| **by != 0);
            let of = of.map(|(&(of, play), &by)| (of, by as f64 / over * play));
            (solved.joints[c], of.collect())
        });
        Some(Loose { by: by.collect() })
    }

    /// How far (either way) `Σ by · coordinate` over `row` may be off.
    fn of_row(&self, row: &[(usize, i128)]) -> f64 {
        let mut sum: BTreeMap<usize, f64> = BTreeMap::new();
        for &(joint, by) in row {
            for &(of, play) in self.by.get(&joint).into_iter().flatten() {
                *sum.entry(of).or_default() += by as f64 * play;
            }
        }
        sum.values().map(|x| x.abs()).sum()
    }
}

/// The parts of the gears that mesh on shafts that cross, pair by pair. (One distance between a worm and its wheel takes the kernel
/// seconds.)
pub(crate) fn crossed(design: &Design, graph: &AssemblyGraph) -> Vec<[usize; 2]> {
    let crossed = |w: &Way| {
        let drive = design.gear_drives.get(w.drive)?;
        drive.crosses(&w.frames).then_some(w.members)
    };
    ways(design, graph).iter().filter_map(crossed).collect()
}

/// How the pivots of the trains of `graph` turn with the ones that lead them: per leading pivot those that follow it, each
/// with its turns (about its own axle's `+Z`) for one turn of the leader, the other leaders at rest.
pub fn turns_with(design: &Design, graph: &AssemblyGraph) -> Vec<(usize, Vec<(usize, f64)>)> {
    let mut leads: BTreeMap<usize, Vec<(usize, f64)>> = BTreeMap::new();
    if graph.gears.is_empty() {
        return Vec::new();
    }
    let couplings = Train::drawn(design, graph).couplings(&Order {
        design,
        set: &ranged(design),
    });
    for c in &couplings {
        for &(leader, by) in &c.of {
            leads.entry(leader).or_default().push((c.pivot, by));
        }
    }
    leads.into_iter().collect()
}

/// How the pivots of `graph` turn with the pinions of the rack drives that are `rolled`, all other joints at rest. Of
/// the gears only those count whose way to each other is `whole`: all members on it are there and go together. `None`:
/// they hold each other, so none of them turns.
pub(crate) fn rolled_by(
    design: &Design,
    graph: &AssemblyGraph,
    rolled: &dyn Fn(usize) -> bool,
    whole: &dyn Fn(&[usize]) -> bool,
) -> Option<Vec<Coupling>> {
    if design.rack_drives.is_empty() {
        return Some(Vec::new());
    }
    let mut train = Train::drawn(design, graph);
    train.pinions.retain(|p| rolled(p.drive));
    let is_there = |m: &Result<Mesh, NoMesh>| m.as_ref().is_ok_and(|m| whole(&m.way));
    train.meshes.retain(|(_, m)| is_there(m));
    let rows: Vec<_> = train.rows().into_iter().map(|r| r.1).collect();
    let (mut couplings, faults) = settle(&Order { design, set: &[] }, &rows, &train.pinions);
    let holds = |f: &Fault| match f {
        Fault::Racks(racks) => slip(design, racks).is_some(),
        Fault::Posed(_) => false,
        Fault::Locked(_) | Fault::TooLarge => true,
    };
    couplings.retain(|c| !c.racks.is_empty());
    (!faults.iter().any(holds)).then_some(couplings)
}

/// The [`Free`] pivots of a train, ascending.
fn frees_of(order: &Order, rows: &[&[(usize, i128)]], pinions: &[Pinion]) -> Vec<Free> {
    let Some(solved) = solve(order, rows, pinions, false) else {
        return Vec::new();
    };
    let ranged = |j: usize| (order.design.mech_joints.get(j)).is_some_and(|m| m.range.is_some());
    let leads = |c: &usize| solved.settled.iter().all(|s| s.1 != *c);
    // Pivot `c` turns `row[k] / row[c]` times as far as leader `k`.
    let turns = |k: usize| {
        let of = solved.settled.iter().map(|&(r, c)| (&solved.table[r], c));
        let by: Vec<(i128, i128)> = of
            .filter(|(row, _)| row[k] != 0)
            .map(|(row, c)| {
                let common = gcd(row[k], row[c]);
                (row[k].abs() / common, row[c].abs() / common)
            })
            .collect();
        let whole = (by.iter()).try_fold(1i128, |n, &(_, q)| (n / gcd(n, q)).checked_mul(q))?;
        let far = by.iter().map(|&(p, q)| (whole / q).checked_mul(p));
        let fastest = far.collect::<Option<Vec<i128>>>()?.into_iter().max();
        Some((whole, fastest.unwrap_or(0).max(whole)))
    };
    let mut frees: Vec<Free> = (0..solved.joints.len())
        .filter(leads)
        .filter(|&k| !ranged(solved.joints[k]))
        .map(|k| Free {
            pivot: solved.joints[k],
            turns: turns(k),
        })
        .collect();
    frees.sort_by_key(|f| f.pivot);
    frees
}

/// The [`Free`] pivots of the trains of `graph`: those that are left when every pivot with a range leads.
pub(crate) fn frees(design: &Design, graph: &AssemblyGraph) -> Vec<Free> {
    if graph.gears.is_empty() {
        return Vec::new();
    }
    let train = Train::drawn(design, graph);
    let rows: Vec<_> = train.rows().into_iter().map(|r| r.1).collect();
    let order = Order {
        design,
        set: &ranged(design),
    };
    frees_of(&order, &rows, &train.pinions)
}

/// After how many turns of `pivot`, the only one that is turned, every gear that turns with it stands as before (`1`: none
/// does). `None`: too many to count, or a rack turns it.
pub(crate) fn turns_until_home(
    design: &Design,
    graph: &AssemblyGraph,
    pivot: usize,
) -> Option<i128> {
    let train = Train::drawn(design, graph);
    let rows: Vec<_> = train.rows().into_iter().map(|r| r.1).collect();
    let is_in = |r: &&[(usize, i128)]| r.iter().any(|t| t.0 == pivot);
    if !rows.iter().any(is_in) && train.pinions.iter().all(|p| p.pivot != pivot) {
        return Some(1);
    }
    let order = Order {
        design,
        set: &[pivot],
    };
    let free = frees_of(&order, &rows, &train.pinions);
    free.iter().find(|f| f.pivot == pivot)?.turns.map(|t| t.0)
}

impl Coupling {
    pub(crate) fn component(&self) -> usize {
        self.prescribed.map_or(0, |(_, _, k)| k)
    }

    pub(crate) fn prescribed(i: usize, law: &super::couple::Couple) -> Self {
        Self {
            pivot: law.follower.joint,
            prescribed: Some((i, law.leader, law.follower.component)),
            of: Vec::new(),
            racks: Vec::new(),
            whole: Vec::new(),
        }
    }

    /// The joints whose coordinate it follows.
    pub(crate) fn sources(&self) -> impl Iterator<Item = usize> + '_ {
        let of = self.of.iter().map(|s| s.0);
        of.chain(self.racks.iter().map(|r| r.rail))
            .chain(self.prescribed.map(|(_, m, _)| m.joint))
    }

    pub(crate) fn follows(&self, joint: usize) -> bool {
        self.sources().any(|j| j == joint)
    }

    /// Whether the pivot has to stay at its `at` where the joints `set` are moved: another joint that is not
    /// moved has a say in it, so which of the two gives way is not known. One that only moved joints and racks
    /// turn goes along with them.
    pub(crate) fn is_held(&self, design: &Design, set: &[usize]) -> bool {
        let posed = (design.mech_joints.get(self.pivot)).is_some_and(|m| m.at.is_some());
        posed && !set.contains(&self.pivot) && self.of.iter().any(|(j, _)| !set.contains(j))
    }

    /// Its value where the joints stand at `q`.
    pub(crate) fn value(&self, design: &Design, q: &[Vec<f64>]) -> f64 {
        if let Some((i, m, _)) = self.prescribed {
            let at = q.get(m.joint).and_then(|v| v.get(m.component));
            return at
                .and_then(|&x| design.couples.get(i)?.law.value(x))
                .unwrap_or(f64::NAN);
        }
        let at = |j: usize| q.get(j).and_then(|v| v.first().copied()).unwrap_or(0.0);
        let racks = self.racks.iter().map(|r| {
            let rail = match design.mech_joints.get(r.rail).map(|m| m.kind) {
                Some(MechKind::PathRail { rail }) => design.path_rails.get(rail),
                _ => None,
            };
            match rail.zip(design.rack_drives.get(r.drive)) {
                Some((rail, d)) => d.turn(rail, at(r.rail), r.by),
                None => f64::NAN,
            }
        });
        let of = self.of.iter().map(|&(j, by)| by * at(j));
        let mut all = of.chain(racks);
        let first = all.next().unwrap_or(0.0);
        all.fold(first, |sum, x| sum + x)
    }

    /// How far it turns with pivot `j` alone, exactly.
    pub(crate) fn turns_with(&self, j: usize) -> (i128, i128) {
        let mut each = self.of.iter().zip(&self.whole);
        each.find(|(s, _)| s.0 == j).map_or((0, 1), |(_, by)| *by)
    }

    /// How fast it can turn at most where joint `j` is driven and the joints that are not `still` move in a way
    /// nobody knows: `(rad per mm or rad of it, rad per rad that the frame of its path turns)`. `None`: one of
    /// these turns it.
    pub(crate) fn rate(
        &self,
        design: &Design,
        j: usize,
        still: &dyn Fn(usize) -> bool,
    ) -> Option<(f64, f64)> {
        if self.prescribed.is_some() || self.sources().any(|s| s != j && !still(s)) {
            return None;
        }
        // (Both pitch points ride on one frame: what it runs is common to them, what it swings is not.)
        let mut run: f64 = (self.of.iter().filter(|s| s.0 == j).map(|s| s.1)).sum();
        let mut bend = 0.0;
        for r in self.racks.iter().filter(|r| r.rail == j) {
            let d = design.rack_drives.get(r.drive)?;
            let by = r.by / d.pitch_radius();
            let (x, y) = d.pitch_point;
            run += by;
            bend += by.abs() * x.hypot(y).hypot(d.pitch_z);
        }
        Some((run.abs(), bend))
    }
}

/// The equation of the `gear_drive` of `seat`, its members placed at `placed` and held together as `cluster` says
/// ([`crate::retention::rigid_clusters`]).
fn mesh(
    design: &Design,
    (graph, cluster): (&AssemblyGraph, &[usize]),
    seat: &GearSeat,
    tree: &[TreeEdge],
    placed: &[Option<Transform>],
) -> Result<Mesh, NoMesh> {
    let wrong = |why: String| NoMesh::Wrong(why);
    let drive = design.gear_drives.get(seat.drive).ok_or(NoMesh::Absent)?;
    let members = seat.members().ok_or(NoMesh::Absent)?;
    let mut frames = [Transform::IDENTITY; 2];
    for side in [0, 1] {
        let on = seat.on[side].as_ref().ok_or(NoMesh::Absent)?;
        let at = placed.get(on.0).copied().flatten().ok_or(NoMesh::Absent)?;
        frames[side] = at.compose(on.1.as_ref().map_err(|why| wrong(why.clone()))?);
    }
    let way = way_between(tree, members)
        .ok_or_else(|| wrong("nothing in the assembly joins the two gears".into()))?;
    let senses = drive.pitch(&frames).map(|p| p.senses(&frames));
    let senses = senses.ok_or_else(|| {
        let nowhere = "both gears turn about one axis, so their teeth meet nowhere: put them beside each other";
        // (Crossed shafts that are none, or that meet.)
        let why = drive.misfit(&frames).filter(|_| drive.crosses(&frames));
        wrong(why.map_or(nowhere.into(), |(_, why)| why))
    })?;
    let passed = way.iter().flat_map(|(e, _)| [e.parent, e.child]).collect();
    // Along the way first pivots on the axis of gear 0, then on that of gear 1.
    let mut row: Vec<(usize, i128)> = Vec::new();
    let mut far = Vec::new();
    let (mut first, mut side) = (0, 0);
    for (edge, down) in way {
        if let EdgeMotion::Fixed(_) = &edge.motion {
            if let Some(why) = not_rigid(design, graph, cluster, edge) {
                return Err(wrong(why));
            }
        }
        let EdgeMotion::Joint {
            joint,
            from_is_a,
            f_from,
            ..
        } = &edge.motion
        else {
            continue;
        };
        let kind = design.mech_joints[*joint].kind;
        let axis = placed
            .get(edge.parent)
            .copied()
            .flatten()
            .ok_or(NoMesh::Absent)?
            .compose(f_from);
        let is_on = |k: usize| off_axis(drive, k, &frames[k], &axis) <= ON_GEAR_MM;
        if kind != MechKind::Pivot || !(is_on(side) || is_on(1)) {
            return Err(wrong(no_carrier(drive, kind, &frames, &axis, side)));
        }
        if !is_on(side) {
            side = 1;
        }
        // The hub turns by `+θ` about the axle's `+Z`. The way goes from gear 0 to the carrier and on to gear 1:
        // on the first run it is passed from the gear, on the second one towards it.
        let gear = &frames[side];
        let mut turn = senses[side] * i128::from(drive.gears[side].teeth);
        if dot(axis.z_axis(), gear.z_axis()) < 0.0 {
            turn = -turn;
        }
        let to_hub = *from_is_a == down;
        row.push((*joint, if to_hub { -turn } else { turn }));
        far.push(if down { edge.child } else { edge.parent });
        first += usize::from(side == 0);
    }
    if row.is_empty() {
        return Err(wrong(
            "both gears are fixed to one another, so neither can turn the other: each needs its own \
             `pivot`, or one of them a part that turns"
                .into(),
        ));
    }
    Ok(Mesh {
        drive: seat.drive,
        members,
        way: passed,
        frames,
        row,
        far,
        first,
    })
}

/// Why the parts of an edge that the walk takes as fixed may still move past each other. (`cluster`: which parts something
/// else holds together.)
fn not_rigid(
    design: &Design,
    graph: &AssemblyGraph,
    cluster: &[usize],
    edge: &TreeEdge,
) -> Option<String> {
    if cluster.get(edge.parent)? == cluster.get(edge.child)? {
        return None;
    }
    let kind = design.connectors.get(edge.connector)?.kind;
    if let Some(j) = kind.mech_joint() {
        let form = design.mech_joints.get(j)?.kind.form();
        return Some(format!(
            "between the two gears lies a `{form}` whose frames cannot be read, so nobody knows how it moves them"
        ));
    }
    if let ConnectorKind::Ball { joint } | ConnectorKind::Hinge { joint } = kind {
        // (Its lock collar keeps it at the angle that it is drawn at.)
        let kinds = (graph.edges.iter()).filter_map(|e| design.connectors.get(e.connector));
        if kinds
            .into_iter()
            .any(|c| c.kind == ConnectorKind::Lock { joint })
        {
            return None;
        }
        return Some(format!(
            "between the two gears lies a joint ({}) whose parts turn against each other as they like: nothing keeps the axes \
             of the gears parallel and at one distance. Put the pivots of both gears on one part, or lock that joint",
            kind.name()
        ));
    }
    let open = match kind {
        ConnectorKind::Coaxial => "turn and to slide",
        ConnectorKind::FaceMate => "shift and to turn",
        ConnectorKind::GearMesh => "turn",
        _ => return None,
    };
    Some(format!(
        "between the two gears lies a `connect` ({}), which leaves the part free to {open}: nothing keeps their axes \
         in place. Put a `pivot` there, or fasten the part (bolts, `glue`, a printed `screw`)",
        kind.name()
    ))
}

/// How far (mm) the farthest point of gear `side` stands off where it would be with its axis on that of `axis`.
fn off_axis(drive: &GearDrive, side: usize, gear: &Transform, axis: &Transform) -> f64 {
    let own = axis.inverse().compose(gear);
    let z = own.z_axis();
    let tilt = z[0].hypot(z[1]).atan2(z[2].abs());
    own.trans[0].hypot(own.trans[1]) + tilt * drive.gears[side].reach()
}

fn no_carrier(
    drive: &GearDrive,
    kind: MechKind,
    frames: &[Transform; 2],
    axis: &Transform,
    side: usize,
) -> String {
    let form = kind.form();
    if kind != MechKind::Pivot {
        return format!(
            "between the two gears lies a `{form}`, so nothing keeps their axes at one distance: only \
             `pivot`s on the axes of the two gears may lie between them"
        );
    }
    let near = [side, 1].map(|k| (off_axis(drive, k, &frames[k], axis), k));
    let (off, k) = if near[1].0 < near[0].0 {
        near[1]
    } else {
        near[0]
    };
    format!(
        "no part holds the axes of both gears: a `pivot` between them is {off:.4}mm off the axis of the {} gear \
         (at its teeth; at most {ON_GEAR_MM}mm). Put the frames of the pivot on the axis of the gear, and both \
         gears on pivots of one part",
        ["first", "second"][k]
    )
}

/// The edges of the tree from one member to the other, and whether each is passed from parent to child.
fn way_between(tree: &[TreeEdge], [a, b]: [usize; 2]) -> Option<Vec<(&TreeEdge, bool)>> {
    let up = |mut m: usize| {
        let mut way = Vec::new();
        while let Some(e) = tree.iter().find(|e| e.child == m) {
            way.push(e);
            m = e.parent;
            if way.len() > tree.len() {
                break;
            }
        }
        (way, m)
    };
    let ((mut from, top), (mut to, other)) = (up(a), up(b));
    if top != other {
        return None;
    }
    while let (Some(x), Some(y)) = (from.last(), to.last()) {
        if x.child != y.child {
            break;
        }
        from.pop();
        to.pop();
    }
    let down = to.into_iter().rev().map(|e| (e, true));
    Some(from.into_iter().map(|e| (e, false)).chain(down).collect())
}

/// How far a `gear_drive` is turned by its train.
#[derive(Clone, Debug, PartialEq)]
pub(crate) struct Way {
    pub(crate) drive: usize,
    pub(crate) members: [usize; 2],
    /// The frames of the gears on their members.
    pub(crate) on: [Transform; 2],
    /// The same in the world, as the machine is drawn.
    pub(crate) frames: [Transform; 2],
    /// The turns of the first gear about its own `+Z` against the part that carries both, from where it is
    /// drawn (rad), that the ranges of the train allow and the play of the other pairs between it and those. `None`: any.
    pub(crate) turn: Option<[f64; 2]>,
    /// What of it the pivots on the side of the first gear leave, and those on the side of the second one.
    sides: [Option<[f64; 2]>; 2],
    /// The pivots between the two gears, each with the member on the side of the second one.
    pub(crate) pivots: Vec<(usize, usize)>,
}

impl Way {
    /// [`Self::turn`] where the second gear stands from `slid[0]` to `slid[1]` mm higher along the first one's `+Z`, and
    /// the first one turns by `turn_per_mm` with its teeth.
    pub(crate) fn turn_slid(&self, turn_per_mm: f64, slid: [f64; 2]) -> Option<[f64; 2]> {
        let by = slid.map(|s| -turn_per_mm * s);
        let other = self.sides[1];
        let other = other.map(|[lo, hi]| [lo + by[0].min(by[1]), hi + by[0].max(by[1])]);
        both(self.sides[0], other)
    }
}

/// What two bounds leave together. (Ranges that never agree are told elsewhere: E0777.)
fn both(known: Option<[f64; 2]>, more: Option<[f64; 2]>) -> Option<[f64; 2]> {
    match (known, more) {
        (Some([a, b]), Some([lo, hi])) if a.max(lo) <= b.min(hi) => Some([a.max(lo), b.min(hi)]),
        (known, more) => known.or(more),
    }
}

/// The [`Way`] of every `gear_drive` of `graph` whose equation can be set up, all drives of the train taken
/// together.
pub(crate) fn ways(design: &Design, graph: &AssemblyGraph) -> Vec<Way> {
    if graph.gears.is_empty() {
        return Vec::new();
    }
    let train = Train::drawn(design, graph);
    ways_of(design, graph, &train, &train.off_drawn(design))
}

/// [`ways`], where only the gears of `off` hold each other ([`turns_held`]).
pub(crate) fn ways_held(
    design: &Design,
    graph: &AssemblyGraph,
    off: &BTreeMap<usize, f64>,
) -> Vec<Way> {
    ways_of(design, graph, &held(design, graph, off), off)
}

/// [`ways`], where every pair may be off its equation by what `more` has for it besides (either way, rad, times the teeth of
/// the gear that turns by it). A pair that is not in it does not hold its gears.
pub(crate) fn ways_slid(
    design: &Design,
    graph: &AssemblyGraph,
    more: &BTreeMap<usize, f64>,
) -> Vec<Way> {
    let mut train = Train::drawn(design, graph);
    train.meshes.retain(|(drive, _)| more.contains_key(drive));
    let mut off = train.off_drawn(design);
    for (drive, off) in &mut off {
        *off += more.get(drive).copied().unwrap_or(0.0);
    }
    ways_of(design, graph, &train, &off)
}

/// The train with only those pairs of gears that are in `off`, and no rack.
fn held(design: &Design, graph: &AssemblyGraph, off: &BTreeMap<usize, f64>) -> Train {
    let mut train = Train::drawn(design, graph);
    train.meshes.retain(|(drive, _)| off.contains_key(drive));
    train.pinions.clear();
    train
}

fn ways_of(
    design: &Design,
    graph: &AssemblyGraph,
    train: &Train,
    off: &BTreeMap<usize, f64>,
) -> Vec<Way> {
    let set = ranged(design);
    let order = Order { design, set: &set };
    let couplings = train.couplings(&order);
    let loose = Loose::of(design, train, &order, off);
    let way = |mesh: &Mesh| {
        let [own, other] = [&mesh.row[..mesh.first], &mesh.row[mesh.first..]];
        // The same teeth pass on both gears, so whatever bounds the one bounds the other.
        let mut sides = [None; 2];
        for (side, (row, sign)) in [(own, 1.0), (other, -1.0)].into_iter().enumerate() {
            for of in [&couplings[..], &[]] {
                let Some(mut ends) = reached(design, row, of) else {
                    continue;
                };
                // (The gear that is nearer to the range is not off by the play of this pair.)
                if !of.is_empty() {
                    let play = loose.as_ref()?.of_row(row);
                    ends = [ends[0] - play, ends[1] + play];
                }
                let ends = [sign * ends[0], sign * ends[1]];
                let ends = [ends[0].min(ends[1]), ends[0].max(ends[1])];
                sides[side] = both(sides[side], Some(ends));
            }
        }
        let gear = design.gear_drives.get(mesh.drive)?;
        let sense = gear.pitch(&mesh.frames)?.senses(&mesh.frames)[0];
        let count = sense as f64 * f64::from(gear.gears[0].teeth);
        let seat = graph.gears.iter().find(|s| s.drive == mesh.drive)?;
        let on = |side: usize| Some(*seat.on[side].as_ref()?.1.as_ref().ok()?);
        let sides = sides.map(|teeth: Option<[f64; 2]>| {
            let [a, b] = teeth?.map(|x| x / count);
            Some([a.min(b), a.max(b)])
        });
        Some(Way {
            drive: mesh.drive,
            members: mesh.members,
            on: [on(0)?, on(1)?],
            frames: mesh.frames,
            turn: both(sides[0], sides[1]),
            sides,
            pivots: (mesh.row.iter().map(|r| r.0))
                .zip(mesh.far.iter().copied())
                .collect(),
        })
    };
    let meshes = train.meshes.iter();
    meshes.filter_map(|(_, m)| way(m.as_ref().ok()?)).collect()
}

/// The least and the greatest value of `Σ by · coordinate` over `row`, each pivot in `couplings` going as the
/// others turn it and every other one anywhere in its range. `None`: one that has none is among them.
fn reached(design: &Design, row: &[(usize, i128)], couplings: &[Coupling]) -> Option<[f64; 2]> {
    let mut leads: BTreeMap<usize, f64> = BTreeMap::new();
    let mut sum = [0.0; 2];
    let mut add = |[a, b]: [f64; 2]| sum = [sum[0] + a.min(b), sum[1] + a.max(b)];
    for &(joint, by) in row {
        let by = by as f64;
        let Some(c) = couplings.iter().find(|c| c.pivot == joint) else {
            *leads.entry(joint).or_default() += by;
            continue;
        };
        for (lead, of) in &c.of {
            *leads.entry(*lead).or_default() += by * of;
        }
        for r in &c.racks {
            // (A rack rolls its pinion one way all along.)
            let of = Coupling {
                prescribed: None,
                pivot: joint,
                of: Vec::new(),
                racks: vec![Rolled {
                    by: by * r.by,
                    ..*r
                }],
                whole: Vec::new(),
            };
            let (lo, hi) = design.mech_joints.get(r.rail)?.range?;
            let at = |v: f64| {
                let mut q = vec![Vec::new(); r.rail + 1];
                q[r.rail] = vec![v];
                of.value(design, &q)
            };
            add([at(lo), at(hi)]);
        }
    }
    for (joint, by) in leads {
        // (Rounding leaves nothing of a pivot whose turns cancel.)
        if by.abs() < 1e-9 {
            continue;
        }
        let (lo, hi) = design.mech_joints.get(joint)?.range?;
        add([by * lo, by * hi]);
    }
    sum.iter().all(|x| x.is_finite()).then_some(sum)
}

/// The gears and pinions of one assembly.
#[derive(Clone, Debug, Default)]
pub(crate) struct Train {
    /// Per `gear_drive` that it has a gear of.
    pub(crate) meshes: Vec<(usize, Result<Mesh, NoMesh>)>,
    pub(crate) pinions: Vec<Pinion>,
}

impl Train {
    /// Of the machine as it is drawn.
    fn drawn(design: &Design, graph: &AssemblyGraph) -> Train {
        let drawn = super::drawn(design);
        let (solved, _) = crate::assembly::walk_with(design, graph, &drawn);
        let tree = FastWalk::build(design, graph, &drawn).tree;
        Train::of(design, graph, &tree, &solved)
    }

    /// Read off the members as they stand in `solved`, joined by `tree`.
    pub(crate) fn of(
        design: &Design,
        graph: &AssemblyGraph,
        tree: &[TreeEdge],
        solved: &SolveResult,
    ) -> Train {
        let seats = graph.gears.iter();
        let cluster = match graph.gears.is_empty() {
            true => Vec::new(),
            false => crate::retention::rigid_clusters(design, graph),
        };
        let placed = &solved.placements;
        let mesh = |seat: &GearSeat| {
            (
                seat.drive,
                mesh(design, (graph, &cluster), seat, tree, placed),
            )
        };
        let seated = super::seated_drives(design, graph, solved);
        let pinion = |(drive, sits): (usize, crate::path_rail::DriveGeometry)| {
            let d = &design.rack_drives[drive];
            Pinion {
                drive,
                rail: d.rail_joint,
                pivot: d.pivot_joint,
                teeth: d.teeth,
                sign: sits.sign,
                play: (sits.play() + sits.phase.abs()) / d.pitch_radius(),
            }
        };
        Train {
            meshes: seats.map(mesh).collect(),
            pinions: seated.into_iter().map(pinion).collect(),
        }
    }

    /// How far each pair may be off its equation as it is drawn ([`GearDrive::off_drawn`]).
    fn off_drawn(&self, design: &Design) -> BTreeMap<usize, f64> {
        let off = self.meshes.iter().filter_map(|(k, mesh)| {
            let gears = design.gear_drives.get(*k)?;
            Some((*k, gears.off_drawn(&mesh.as_ref().ok()?.frames)))
        });
        off.collect()
    }

    /// The trains that have no pivot in common, each with the pairs whose equation is there and its pinions.
    fn apart(&self) -> Vec<Train> {
        let mut trains: Vec<(Vec<usize>, Train)> = Vec::new();
        let mut add = |pivots: Vec<usize>, more: Train| {
            let (own, others): (Vec<_>, Vec<_>) =
                (trains.drain(..)).partition(|(has, _)| has.iter().any(|j| pivots.contains(j)));
            trains = others;
            let mut one = (pivots, more);
            for (pivots, train) in own.into_iter().rev() {
                one.0.extend(pivots);
                one.1.meshes.splice(0..0, train.meshes);
                one.1.pinions.splice(0..0, train.pinions);
            }
            trains.push(one);
        };
        for (drive, mesh) in &self.meshes {
            if let Ok(of) = mesh {
                let pivots = of.row.iter().map(|r| r.0).collect();
                let meshes = vec![(*drive, mesh.clone())];
                add(
                    pivots,
                    Train {
                        meshes,
                        ..Train::default()
                    },
                );
            }
        }
        for pinion in &self.pinions {
            let pinions = vec![*pinion];
            add(
                vec![pinion.pivot],
                Train {
                    pinions,
                    ..Train::default()
                },
            );
        }
        trains.into_iter().map(|t| t.1).collect()
    }

    fn rows(&self) -> Vec<(usize, &[(usize, i128)])> {
        let meshes = self.meshes.iter();
        let good = meshes.filter_map(|(drive, m)| Some((*drive, &m.as_ref().ok()?.row[..])));
        good.collect()
    }

    pub(crate) fn couplings(&self, order: &Order) -> Vec<Coupling> {
        let rows: Vec<_> = self.rows().into_iter().map(|r| r.1).collect();
        settle(order, &rows, &self.pinions).0
    }
}

/// Of each of `pairs` whether its two gears can never turn against the part that carries both: the pivots on the axis of
/// the first gear (so many of its equation) add up to nothing, however many they are.
fn locked(order: &Order, pairs: &[(&[(usize, i128)], usize)], pinions: &[Pinion]) -> Vec<usize> {
    let rows: Vec<_> = pairs.iter().map(|p| p.0).collect();
    let Some(solved) = solve(order, &rows, pinions, false) else {
        return Vec::new();
    };
    let still = |k: &usize| {
        let (row, first) = pairs[*k];
        solved.stands_still(&row[..first])
    };
    (0..pairs.len()).filter(still).collect()
}

/// What is wrong with the `gear_drive`s that `graph` holds, as they stand in `solved`: `E0526` where two
/// gears do not sit to each other as gears that mesh, `E0527` where a tooth does not stand in a gap,
/// `E0529` where the train cannot turn. One with only one gear in `graph` is left to
/// [`split_diagnostics`].
pub(crate) fn diagnostics(
    design: &Design,
    graph: &AssemblyGraph,
    solved: &SolveResult,
) -> Vec<Diagnostic> {
    if graph.gears.is_empty() {
        return Vec::new();
    }
    let tree = FastWalk::build(design, graph, &super::drawn(design)).tree;
    let train = Train::of(design, graph, &tree, solved);
    let turns = super::turning::Turns::of(design, graph, solved);
    let mut out = Vec::new();
    // The pairs with something wrong: what their train does is asked once they mesh. Those of other trains are not kept back.
    let mut unfit: Vec<usize> = Vec::new();
    // The pairs that mesh but for their phase, and whether they do in that, too.
    let mut phases: Vec<(Meshing, Option<Diagnostic>)> = Vec::new();
    for (k, mesh) in &train.meshes {
        let Some(drive) = design.gear_drives.get(*k) else {
            continue;
        };
        let say = |code: &str, why: String| {
            Diagnostic::error(format!("`gear_drive`: {why}"), drive.span).with_code(code)
        };
        match mesh {
            Err(NoMesh::Absent) => {}
            Err(NoMesh::Wrong(why)) => {
                unfit.push(*k);
                out.push(say("E0526", why.clone()));
            }
            Ok(mesh) => {
                let [a, b] = mesh.members;
                if turns.are_apart([a; 2], [b; 2]) {
                    unfit.push(*k);
                    out.push(say(
                        "E0527",
                        "a printed `screw` turns the part of one of the two gears, and nobody knows at \
                         which angle a screw ends: whether its teeth meet the gaps of the other gear is \
                         left to chance. Fasten that part so that its angle is known (`glue`, bolts, a \
                         key), or put both gears on the screwed part"
                            .into(),
                    ));
                    continue;
                }
                let meshing = Meshing {
                    drive,
                    members: mesh.members,
                    frames: mesh.frames,
                };
                let misfit = drive.misfit(&mesh.frames);
                unfit.extend(misfit.is_some().then_some(*k));
                match misfit {
                    Some((code @ "E0527", why)) => phases.push((meshing, Some(say(code, why)))),
                    Some((code, why)) => out.push(say(code, why)),
                    None => phases.push((meshing, None)),
                }
            }
        }
    }
    out.extend(phase_diagnostics(phases));
    let mut ranges = BTreeMap::new();
    if !design.couples.is_empty() {
        let of = train.couplings(&Order {
            design,
            set: &ranged(design),
        });
        for c in &of {
            if let Some([a, b]) = reached(design, &[(c.pivot, 1)], &of) {
                ranges.insert(
                    MotionRef {
                        joint: c.pivot,
                        component: 0,
                    },
                    (a, b),
                );
            }
        }
    }
    let mut fuel = crate::eval::DEFAULT_FUEL;
    for law in super::couple::in_assembly(design, graph) {
        if ranges.contains_key(&law.leader) {
            if let Err(d) = law.propagate(design, &mut ranges, &mut fuel) {
                out.push(d);
            }
        }
        let leader = law.leader.joint;
        let follower = law.follower.joint;
        let Some((drive, _)) = train.meshes.iter().find(|(_, mesh)| {
            mesh.as_ref()
                .is_ok_and(|m| m.row.iter().any(|&(j, _)| j == follower))
        }) else {
            continue;
        };
        let Some(drive) = design.gear_drives.get(*drive) else {
            continue;
        };
        let solved = train.couplings(&Order {
            design,
            set: &[leader],
        });
        let ratio = solved.iter().find_map(|c| match &c.of[..] {
            [(j, by)] if *j == leader && c.pivot == follower && c.racks.is_empty() => Some(*by),
            _ => None,
        });
        let Some(by) = ratio else {
            out.push(law.conflict("a `gear_drive` already ties this motion", drive.span));
            continue;
        };
        let (lo, hi) = design.mech_joints[leader]
            .range
            .unwrap_or((0., std::f64::consts::TAU));
        let same = law
            .law
            .full_table()
            .or_else(|| law.law.bounds(lo, hi))
            .is_some_and(|b| (b.slope.lo - by).abs().max((b.slope.hi - by).abs()) <= 1e-9);
        let (code, why) = if same {
            ("E0648", "this `couple` is not needed")
        } else {
            ("E0529", "the train cannot turn with this `couple`")
        };
        let [a, b] = &law.names;
        out.push(
            Diagnostic::error(
                format!("{why}: `gear_drive` already turns {b} by {by} times {a}"),
                law.span,
            )
            .with_code(code)
            .with_label(Label::new(drive.span, "the gear drive")),
        );
    }
    let of = |k: usize| graph.gears.iter().find(|s| s.drive == k)?.members();
    let parts: Vec<usize> = unfit.iter().filter_map(|k| of(*k)).flatten().collect();
    for train in train.apart() {
        // (One whose equation is not there is known by the parts of its gears.)
        let fits =
            |m: &Mesh| !unfit.contains(&m.drive) && !m.members.iter().any(|p| parts.contains(p));
        if train.meshes.iter().all(|(_, m)| m.as_ref().is_ok_and(fits)) {
            out.extend(train_diagnostics(design, &train, solved));
        }
    }
    out
}

/// `E0527`: a tooth on a tooth. What is wrong with a part that meshes twice, with gears on one axis, is told once, and
/// so that it is right for both.
fn phase_diagnostics(phases: Vec<(Meshing, Option<Diagnostic>)>) -> Vec<Diagnostic> {
    let mut told = vec![false; phases.len()];
    let mut out = Vec::new();
    for (i, (first, wrong)) in phases.iter().enumerate() {
        for (j, (second, also)) in phases.iter().enumerate().skip(i + 1) {
            if (wrong.is_none() && also.is_none()) || told[i] || told[j] {
                continue;
            }
            if let Some(why) = planets::between(first, second) {
                (told[i], told[j]) = (true, true);
                let span = first.drive.span;
                out.push(
                    Diagnostic::error(format!("`gear_drive`: {why}"), span)
                        .with_code("E0527")
                        .with_label(Label::new(second.drive.span, "the other `gear_drive`")),
                );
            }
        }
    }
    let alone = phases.into_iter().zip(told);
    out.extend(alone.filter_map(|((_, wrong), told)| wrong.filter(|_| !told)));
    out
}

/// `E0529`: what the equations of the whole train ask for cannot be.
fn train_diagnostics(design: &Design, train: &Train, solved: &SolveResult) -> Vec<Diagnostic> {
    let order = Order { design, set: &[] };
    let all: Vec<&Mesh> = (train.meshes.iter().filter_map(|(_, m)| m.as_ref().ok())).collect();
    // Every pivot with an `at` as that says.
    let mut asked = solved.coords.clone();
    for (q, joint) in asked.iter_mut().zip(&design.mech_joints) {
        if let (Some(q), Some(at)) = (q.first_mut(), joint.at) {
            *q = at;
        }
    }
    // Where the pairs `of` have pivot `j`, and its `at`.
    let stands = |of: &[&Mesh], j: usize| {
        let rows: Vec<_> = of.iter().map(|m| &m.row[..]).collect();
        let (couplings, _) = settle(&order, &rows, &train.pinions);
        let own = couplings.iter().find(|c| c.pivot == j)?;
        Some((own.value(design, &asked), design.mech_joints.get(j)?.at?))
    };
    let faults_of = |of: &[&Mesh]| {
        let rows: Vec<_> = of.iter().map(|m| &m.row[..]).collect();
        let (_, faults) = settle(&order, &rows, &train.pinions);
        let is_real = |f: &Fault| match f {
            Fault::Racks(racks) => slip(design, racks).is_some(),
            Fault::Posed(j) => stands(of, *j).is_none_or(|(is, at)| (is - at).abs() > SAME_POSE),
            _ => true,
        };
        let pairs: Vec<_> = of.iter().map(|m| (&m.row[..], m.first)).collect();
        let still = locked(&order, &pairs, &train.pinions).into_iter();
        let still = still.map(|k| Fault::Locked(of[k].drive));
        still.chain(faults).find(is_real)
    };
    let Some(mut fault) = faults_of(&all) else {
        return Vec::new();
    };
    // The fewest gears that do it: each one is left out in turn.
    let mut left = all;
    let mut k = 0;
    while k < left.len() {
        let mut fewer = left.clone();
        fewer.remove(k);
        match faults_of(&fewer) {
            Some(still) => (fault, left) = (still, fewer),
            None => k += 1,
        }
    }
    let why = match &fault {
        Fault::Locked(_) if left.len() == 1 => "the two gears cannot turn: one of them stands still on \
             the part that carries the other one's `pivot`, so its teeth hold the other gear"
            .to_string(),
        Fault::Locked(_) => format!(
            "these {} pairs of gears lock each other: followed round the train, each way asks for another turn of the \
             same gear, so none of them can turn against the part that carries it (at most all of them go round \
             with that part as one piece). Three gears in a ring do that; put an even number in the ring, or take \
             one pair apart",
            left.len()
        ),
        Fault::Racks(racks) => slip(design, racks).unwrap_or_default(),
        Fault::Posed(j) => {
            let (is, at) = stands(&left, *j).unwrap_or((f64::NAN, f64::NAN));
            format!(
                "the other poses and racks of the train turn a `pivot` to {:.3}°, but its `at` says {:.3}°: drop that \
                 `at`, or give it the angle of the train",
                is.to_degrees(),
                at.to_degrees()
            )
        }
        Fault::TooLarge => "the tooth counts of this train multiply past what is worked out exactly: use fewer \
             pairs"
            .into(),
    };
    let first = left.first().and_then(|m| design.gear_drives.get(m.drive));
    let span = first.map_or(crate::span::Span::new(0, 0), |d| d.span);
    let mut out = Diagnostic::error(format!("`gear_drive`: {why}"), span).with_code("E0529");
    for m in left.iter().skip(1) {
        if let Some(d) = design.gear_drives.get(m.drive) {
            out = out.with_label(Label::new(d.span, "together with these gears"));
        }
    }
    let pivot = match fault {
        Fault::Posed(j) => Some(j),
        Fault::Locked(drive) => (left.iter().find(|m| m.drive == drive))
            .and_then(|m| m.row.first())
            .map(|r| r.0),
        _ => None,
    };
    if let Some(j) = pivot {
        if let Some(m) = design.mech_joints.get(j) {
            out = out.with_label(Label::new(m.span, "this `pivot`"));
        }
    }
    vec![out]
}

/// Why the rolls of `racks` (each `by` turns of its pinion) do not add up to nothing all along the way, in
/// words. `None`: they do, within [`ON_GEAR_MM`] at the pitch circle.
fn slip(design: &Design, racks: &[Rolled]) -> Option<String> {
    let rail = racks.first()?.rail;
    if racks.iter().any(|r| r.rail != rail) {
        return Some(
            "the gears tie the ways of two carriages to each other, which is not worked out: let the gears of \
             each `rail_along` be a train of its own"
                .into(),
        );
    }
    let told = || Some("the way of the rack cannot be read".to_string());
    let joint = design.mech_joints.get(rail)?;
    let (Some((lo, hi)), MechKind::PathRail { rail: k }) = (joint.range, joint.kind) else {
        return told();
    };
    let Some(path) = design.path_rails.get(k) else {
        return told();
    };
    // The roll at the pitch point `(x, y)` of the frame is `s − x·K1(s) − y·K2(s)`, with K1 and K2 those of the
    // path: nothing is left where the weights add up to nothing and so do the weighted pitch points.
    let (mut sum, mut lever, mut scale) = (0.0, [0.0; 2], 0.0_f64);
    for r in racks {
        let Some(d) = design.rack_drives.get(r.drive) else {
            return told();
        };
        let by = r.by / d.pitch_radius();
        scale = scale.max(by.abs());
        sum += by;
        lever[0] += by * d.pitch_point.0;
        lever[1] += by * d.pitch_point.1;
    }
    let turning = path.frames.0.turning(path.shown(lo), path.shown(hi));
    let bend = lever[0].hypot(lever[1])
        * turning.unwrap_or(f64::INFINITY)
        * crate::motion_check::TURN_SLACK;
    let bend = if bend.is_nan() { 0.0 } else { bend };
    let most = (sum.abs() * lo.abs().max(hi.abs()) + bend) / scale;
    if most <= ON_GEAR_MM {
        return None;
    }
    Some(format!(
        "two ways through the train ask one gear for different turns: rolled on their racks the pinions drift \
         {} Take one of the pairs apart, or choose the teeth so that both ways ask for the same turn",
        match bend > 0.0 {
            false => format!("{most:.4}mm apart over the way of the carriage, so it cannot move."),
            true => format!(
                "up to {most:.4}mm apart over the way of the carriage. That they agree is shown only where the \
                 pitch points of the racks cancel as well, so it is not shown that the carriage can move."
            ),
        }
    ))
}

/// `E0526` for every `gear_drive` whose two gears are in no emitted assembly together.
pub(crate) fn split_diagnostics(design: &Design, graphs: &[AssemblyGraph]) -> Vec<Diagnostic> {
    let seats = |k: usize| {
        let all = graphs.iter().flat_map(|g| g.gears.iter());
        all.filter(move |s| s.drive == k)
    };
    let drives = design.gear_drives.iter().enumerate();
    let split = drives
        .filter(|(k, _)| seats(*k).next().is_some() && seats(*k).all(|s| s.members().is_none()));
    split
        .map(|(_, d)| {
            Diagnostic::error(
                "`gear_drive`: no emitted assembly holds both gears, so neither turns the other: emit the parts \
                 of both, with what carries them, in one `assembly(..)`",
                d.span,
            )
            .with_code("E0526")
        })
        .collect()
}

#[cfg(test)]
pub(crate) mod tests;
