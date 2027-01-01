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
use crate::joint_table::Motion::{About, Along};
use crate::path_rail::seat::RackTies;
use crate::seating::GearSeat;
use std::collections::{BTreeMap, BTreeSet};

/// Two turns (rad) no farther apart than this are one pose.
const SAME_POSE: f64 = 1e-7;

/// A joint that follows. A rail's column counts the roll of its pinion in radians.
#[derive(Clone, Debug, PartialEq)]
pub(crate) struct Coupling {
    pub(crate) follower: MotionRef,
    /// For a carriage, the rack whose roll gives its travel.
    pub(crate) inverse: Option<Rolled>,
    /// Index in `Design::couples`, and leader.
    pub(crate) prescribed: Option<(usize, MotionRef)>,
    /// Independent coordinates, with their coefficients.
    pub(crate) of: Vec<(MotionRef, f64)>,
    pub(crate) racks: Vec<Rolled>,
    /// Exact ratios for the initial pivot terms of [`Coupling::of`]. Axial terms follow them in mm or radians.
    pub(crate) whole: Vec<(i128, i128)>,
}

/// `by` times the turn ([`crate::path_rail::RackDrive::turn`]) of the pinion of rack drive `drive` on
/// the way of the joint `rail`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) struct Rolled {
    pub(crate) drive: usize,
    pub(crate) rail: MotionRef,
    pub(crate) by: f64,
    /// [`RackTies::home`] and [`RackTies::way`].
    pub(crate) home: f64,
    pub(crate) way: f64,
}

impl Rolled {
    fn turn(&self, design: &Design, u: f64) -> f64 {
        let d = design.rack_drives.get(self.drive);
        d.map_or(f64::NAN, |d| d.turn(self.home, self.way * u, self.by))
    }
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
    slides: Vec<Axial>,
    /// Of each of them the member on the side of gear 1.
    far: Vec<usize>,
    /// How many of them are on the axis of gear 0.
    first: usize,
}

/// A guide on the way from gear 0 to gear 1, in gear 0's frame.
#[derive(Clone, Debug, PartialEq)]
struct Axial {
    motion: MotionRef,
    at: f64,
    along: f64,
    across: f64,
    /// Tooth radians per mm, on the right hand side of the equation.
    rate: f64,
}

impl Mesh {
    /// Displacement (mm) of the second gear along the first gear's +Z, relative to `frames`.
    fn height(&self, design: &Design, ways: &RackWays) -> Result<[f64; 2], String> {
        let mut height = [0.0; 2];
        for slide in &self.slides {
            let Some((lo, hi)) = ways.range(design, slide.motion)? else {
                return Err("give the axial guide a range to check the face overlap".into());
            };
            let drift = slide.across * (hi - lo);
            if drift > ON_GEAR_MM {
                let form = design.mech_joints[slide.motion.joint].kind.form();
                return Err(format!(
                    "the `{form}` moves the gear {drift:.4}mm across its shaft over its travel (at most {ON_GEAR_MM}mm): make the guide parallel to the shaft"
                ));
            }
            let [a, b] = [lo, hi].map(|u| slide.along * (u - slide.at));
            height[0] += a.min(b);
            height[1] += a.max(b);
        }
        Ok(height)
    }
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
    Axial,
    AxialLoop,
    /// The rolls of these racks (drive, rail, coefficient of the turn) have to cancel each other.
    Racks(Vec<Rolled>),
    /// The pose of the pivot (its `at`) is settled by the others already: it has to agree.
    Posed(MotionRef),
    /// The numbers of the teeth multiply past what is counted exactly.
    TooLarge,
}

/// A pinion that rolls on a rack: rack drive, rail joint, pivot, teeth, sense.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Pinion {
    pub(crate) drive: usize,
    pub(crate) rail: MotionRef,
    pub(crate) pivot: usize,
    pub(crate) teeth: u32,
    pub(crate) sign: f64,
    /// [`RackTies::home`] and [`RackTies::way`].
    pub(crate) home: f64,
    pub(crate) way: f64,
    /// How far (rad) it may turn either way in the play between it and its rack.
    pub(crate) play: f64,
}

impl Pinion {
    fn rolled(&self, by: f64) -> Rolled {
        Rolled {
            drive: self.drive,
            rail: self.rail,
            home: self.home,
            way: self.way,
            by,
        }
    }
}

/// How a caller wants the joints settled: those it sets itself lead.
pub(crate) struct Order<'a> {
    pub(crate) design: &'a Design,
    pub(crate) set: &'a [usize],
}

impl Order<'_> {
    /// Which of two pivots follows the other: the greater one.
    fn rank(&self, motion: MotionRef) -> (bool, bool, bool, std::cmp::Reverse<usize>) {
        let of = self
            .design
            .mech_joints
            .get(motion.joint)
            .map(|m| m.coordinate(motion.component));
        (
            self.set.contains(&motion.slot(self.design)),
            of.is_some_and(|m| m.at.is_some()),
            of.is_some_and(|m| m.range.is_some()),
            std::cmp::Reverse(motion.joint),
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

/// A bare tooth equation can be evaluated without a design.
fn turn(design: &Design, joint: usize) -> Option<MotionRef> {
    match design.mech_joints.get(joint) {
        Some(m) => m.kind.motion(joint, About(2)),
        None => Some(joint.into()),
    }
}

/// The equations of a train, solved: `table` has a column for each of `joints`, then one for each pinion and, where they
/// are asked for, one for what each mesh is off its equation. `settled`: the `(row, column)` of every joint that follows.
struct Solved {
    joints: Vec<MotionRef>,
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
    // A stack on one shaft has one unknown when its signed rolls agree on the
    // carriage's way. Otherwise retain all the rolls for the slip diagnostic.
    let mut rails = BTreeMap::<MotionRef, &Pinion>::new();
    for p in pinions {
        rails.entry(p.rail).or_insert(p);
    }
    rails.retain(|&rail, first| {
        pinions.iter().filter(|p| p.rail == rail).all(|p| {
            p.drive == first.drive
                || (p.pivot == first.pivot
                    && slip(order.design, &[first.rolled(first.sign), p.rolled(-p.sign)]).is_none())
        })
    });
    let mut joints: Vec<MotionRef> = rows
        .iter()
        .flat_map(|r| r.iter().map(|t| t.0))
        .chain(pinions.iter().map(|p| p.pivot))
        .map(|j| turn(order.design, j))
        .chain(rails.keys().copied().map(Some))
        .collect::<Option<_>>()?;
    joints.sort_unstable();
    joints.dedup();
    // Reduce other shafts first so an internal law keeps its leader independent
    // of its follower when the mesh equations leave both inputs free.
    let leaders: BTreeSet<_> = order
        .design
        .couples
        .iter()
        .filter(|law| joints.binary_search(&law.follower).is_ok())
        .map(|law| law.leader)
        .collect();
    joints.sort_by_key(|&j| {
        let (set, at, ranged, index) = order.rank(j);
        let rail = rails.contains_key(&j);
        let prescribed = !rail && order.design.couples.iter().any(|c| c.follower == j);
        (
            prescribed,
            set,
            at,
            leaders.contains(&j),
            ranged,
            !rail,
            index,
        )
    });
    let leads = joints.len();
    let mut table = Vec::new();
    let meshes = if loose { rows.len() } else { 0 };
    let empty = || vec![0i128; leads + pinions.len() + meshes];
    let column = |j: MotionRef| joints.iter().position(|&k| k == j);
    for (k, row) in rows.iter().enumerate() {
        let mut line = empty();
        if loose {
            line[leads + pinions.len() + k] = -1;
        }
        for &(j, by) in *row {
            if let Some(c) = column(turn(order.design, j)?) {
                line[c] += by;
            }
        }
        table.push(line);
    }
    for (k, p) in pinions.iter().enumerate() {
        let mut line = empty();
        if let Some(c) = column(turn(order.design, p.pivot)?) {
            line[c] = i128::from(p.teeth);
        }
        let sense = rails.get(&p.rail).map_or(p.sign, |first| first.sign);
        let sign = if sense < 0.0 { 1 } else { -1 };
        let rail = column(p.rail);
        if let Some(c) = rail {
            line[c] = sign * i128::from(p.teeth);
        }
        if loose || rail.is_none() {
            line[leads + k] = sign;
        }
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
    settle_with_slides(order, rows, pinions, &[])
}

/// `slides`: the right hand side of each mesh, in radians times teeth per mm of each axial joint.
fn settle_with_slides(
    order: &Order,
    rows: &[&[(usize, i128)]],
    pinions: &[Pinion],
    slides: &[&[Axial]],
) -> (Vec<Coupling>, Vec<Fault>) {
    let driven = slides.iter().any(|s| s.iter().any(|g| g.rate != 0.0));
    let Some(solved) = solve(order, rows, pinions, driven) else {
        return (Vec::new(), vec![Fault::TooLarge]);
    };
    let Solved {
        joints,
        table,
        settled,
    } = solved;
    let leads = joints.len();
    let rail = |joint, by| {
        let p = pinions.iter().find(|p| p.rail == joint)?;
        Some(p.rolled(by))
    };
    // One turn of a pinion is as many teeth of its rack as it has.
    let rolled = |row: &[i128], over: f64| -> Vec<Rolled> {
        (pinions.iter().zip(&row[leads..]))
            .filter(|(p, by)| **by != 0 && !joints.contains(&p.rail))
            .map(|(p, &by)| p.rolled(by as f64 * f64::from(p.teeth) / over))
            .collect()
    };
    let shifted = |row: &[i128], over: f64| {
        let mut offsets = BTreeMap::<MotionRef, f64>::new();
        for (slide, &by) in slides.iter().zip(&row[leads + pinions.len()..]) {
            for g in *slide {
                *offsets.entry(g.motion).or_default() += by as f64 / over * g.rate;
            }
        }
        offsets.retain(|_, by| *by != 0.0);
        offsets
    };
    let mut faults = Vec::new();
    let mut couplings = Vec::new();
    for &(r, c) in &settled {
        let (row, over) = (&table[r], -table[r][c] as f64);
        let mut by: Vec<(MotionRef, i128)> = (joints.iter().zip(row).enumerate())
            .filter(|&(k, (_, by))| k != c && *by != 0)
            .map(|(_, (&j, &by))| (j, by))
            .collect();
        by.sort_by_key(|s| s.0);
        let mut racks = rolled(row, over);
        let mut of = Vec::new();
        let mut whole = Vec::new();
        for (j, weight) in by {
            let ratio = weight as f64 / over;
            if let Some(r) = rail(j, ratio) {
                racks.push(r);
            } else {
                of.push((j, ratio));
                whole.push(fraction(weight, -row[c]));
            }
        }
        of.extend(shifted(row, over));
        let follower = joints[c];
        if order
            .design
            .mech_joints
            .get(follower.joint)
            .is_some_and(|m| m.coordinate(follower.component).at.is_some())
        {
            faults.push(Fault::Posed(follower));
        }
        couplings.push(Coupling {
            follower,
            inverse: rail(follower, 1.0),
            prescribed: None,
            of,
            racks,
            whole,
        });
    }
    for row in &table[settled.len()..] {
        let racks = rolled(row, 1.0);
        if !shifted(row, 1.0).is_empty() {
            faults.push(Fault::Axial);
        }
        if !racks.is_empty() {
            faults.push(Fault::Racks(racks));
        }
    }
    couplings.sort_by_key(|c| c.follower);
    if driven && !resolve_guides(order.design, &mut couplings) {
        faults.push(Fault::AxialLoop);
    }
    (couplings, faults)
}

/// The independent coordinates of a sum of turns. Rolls count in radians, guides in mm.
#[derive(Default)]
struct Terms {
    linear: BTreeMap<MotionRef, f64>,
    rolls: BTreeMap<usize, Rolled>,
}

impl Terms {
    /// Round-off when contributions from the same input cancel.
    fn accumulate(value: &mut f64, by: f64) {
        let scale = value.abs() + by.abs();
        *value += by;
        if scale.is_finite() && value.abs() <= 1e-12 * scale {
            *value = 0.0;
        }
    }

    fn add(&mut self, c: &Coupling, scale: f64) {
        for &(j, by) in &c.of {
            Self::accumulate(self.linear.entry(j).or_default(), scale * by);
        }
        for r in &c.racks {
            let roll = self
                .rolls
                .entry(r.drive)
                .or_insert(Rolled { by: 0.0, ..*r });
            Self::accumulate(&mut roll.by, scale * r.by);
        }
    }

    fn of(row: &[(MotionRef, i128)], couplings: &[Coupling]) -> Terms {
        let mut terms = Terms::default();
        for &(j, by) in row {
            match couplings.iter().find(|c| c.follower == j) {
                Some(c) => terms.add(c, by as f64),
                None => Self::accumulate(terms.linear.entry(j).or_default(), by as f64),
            }
        }
        terms
    }
}

/// Axial guides are straight. Substitute their signed mm per rad only after
/// the tooth equations have been reduced, in dependency order.
fn resolve_guides(design: &Design, couplings: &mut [Coupling]) -> bool {
    for i in 0..couplings.len() {
        let (known, pending) = couplings.split_at_mut(i);
        let ready = pending.iter().position(|c| {
            c.of[c.whole.len()..]
                .iter()
                .all(|(j, _)| !pending.iter().any(|d| d.follower == *j))
        });
        let Some(k) = ready else { return false };
        pending[..=k].rotate_right(1);
        let c = &mut pending[0];
        let mut terms = Terms::default();
        for (j, by) in c.of.drain(c.whole.len()..) {
            if let Some(guide) = known.iter().find(|g| g.follower == j) {
                let Some(r) = guide.inverse else { return false };
                let Some(rack) = design.rack_drives.get(r.drive) else {
                    return false;
                };
                terms.add(guide, by * r.way * rack.pitch_radius());
            } else {
                Terms::accumulate(terms.linear.entry(j).or_default(), by);
            }
        }
        c.of.extend(terms.linear.into_iter().filter(|&(_, by)| by != 0.0));
        c.racks
            .extend(terms.rolls.into_values().filter(|r| r.by != 0.0));
    }
    true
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
    (0..design.mech_joints.len())
        .flat_map(|j| design.motion_slots(j))
        .filter(|&s| design.motion_coordinate(s).range.is_some())
        .collect()
}

/// Include prescribed coordinates after reduction. Every producer precedes its consumers.
pub(crate) fn with_laws(
    design: &Design,
    graph: &AssemblyGraph,
    mut train: Vec<Coupling>,
) -> Result<Vec<Coupling>, Diagnostic> {
    if design.couples.is_empty() {
        return Ok(train);
    }
    let here = super::couple::joints(design, graph);
    for (i, law) in design
        .couples
        .iter()
        .enumerate()
        .filter(|(_, l)| l.in_graph(&here))
    {
        let follower = law.follower;
        for (drive, ties) in crate::path_rail::seat::tied(graph) {
            let pinion = turn(design, ties.pivot) == Some(follower);
            if ties.travel() == follower
                || (pinion
                    && (ties.travel() == law.leader
                        || design
                            .motion_coordinate(ties.travel().slot(design))
                            .at
                            .is_some()
                        || train.iter().any(|c| c.follower == follower)))
            {
                return Err(law.conflict(
                    "a `rack_drive` already ties this motion",
                    design.rack_drives[drive].span,
                ));
            }
        }
        train.push(Coupling::prescribed(i, law));
    }
    let targets: BTreeMap<_, _> = train
        .iter()
        .enumerate()
        .map(|(i, c)| (c.follower, i))
        .collect();
    if targets.len() != train.len() {
        // The gear pair's own diagnostic distinguishes redundant and incompatible ratios.
        train.retain(|c| c.prescribed.is_none());
        return Ok(train);
    }
    let inputs = train.iter().map(Coupling::sources);
    let order = super::couple::dependency_order(&targets, inputs).map_err(|remaining| {
        let at = crate::path_rail::seat::tied(graph)
            .find(|(_, t)| {
                remaining.iter().any(|&i| {
                    Some(train[i].follower) == turn(design, t.pivot)
                        || train[i].follower == t.travel()
                })
            })
            .map(|(k, _)| design.rack_drives[k].span);
        if let Some((i, _)) = remaining.iter().find_map(|&i| train[i].prescribed) {
            let law = &design.couples[i];
            law.conflict(
                "the motions form a cycle through the train",
                at.unwrap_or(design.mech_joints[law.leader.joint].span),
            )
        } else {
            Diagnostic::error(
                "the train depends on its own turn",
                design.mech_joints[train[remaining[0]].follower.joint].span,
            )
            .with_code("E0529")
        }
    })?;
    let mut ranks = vec![0; order.len()];
    for (n, i) in order.into_iter().enumerate() {
        ranks[i] = n;
    }
    train.sort_by_key(|c| ranks[targets[&c.follower]]);
    Ok(train)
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
        if c.inverse.is_some() {
            return None;
        }
        let row = [(c.follower, 1)];
        let [lo, hi] = reached_motions(design, &row, &couplings)?;
        let play = loose.of_row(&[(c.follower.joint, 1)]);
        Some((c.follower.joint, [lo - play, hi + play]))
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
            (solved.joints[c].joint, of.collect())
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
        (drive.bevel_pair().is_some() || drive.crosses(&w.frames)).then_some(w.members)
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
        if c.inverse.is_some() {
            continue;
        }
        let mut terms = Terms::default();
        terms.add(c, 1.0);
        for (leader, by) in terms.linear {
            if by != 0.0 && design.mech_joints[leader.joint].kind.table().axial_turn() {
                leads
                    .entry(leader.joint)
                    .or_default()
                    .push((c.follower.joint, by));
            }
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
    if graph.racks.is_empty() {
        return Some(Vec::new());
    }
    let mut train = Train::drawn(design, graph);
    train.pinions.retain(|p| rolled(p.drive));
    let is_there = |m: &Result<Mesh, NoMesh>| m.as_ref().is_ok_and(|m| whole(&m.way));
    train.meshes.retain(|(_, m)| is_there(m));
    let rows: Vec<_> = train.rows().into_iter().map(|r| r.1).collect();
    let rails: Vec<_> = train.pinions.iter().map(|p| p.rail.slot(design)).collect();
    let (mut couplings, faults) = settle(
        &Order {
            design,
            set: &rails,
        },
        &rows,
        &train.pinions,
    );
    if couplings.iter().any(|c| c.inverse.is_some()) {
        return None;
    }
    let holds = |f: &Fault| match f {
        Fault::Racks(racks) => slip(design, racks).is_some(),
        Fault::Posed(_) => false,
        Fault::Locked(_) | Fault::Axial | Fault::AxialLoop | Fault::TooLarge => true,
    };
    couplings.retain(|c| !c.racks.is_empty());
    (!faults.iter().any(holds)).then_some(couplings)
}

/// The [`Free`] pivots of a train, ascending.
fn frees_of(order: &Order, rows: &[&[(usize, i128)]], pinions: &[Pinion]) -> Vec<Free> {
    let Some(solved) = solve(order, rows, pinions, false) else {
        return Vec::new();
    };
    let ranged = |m: MotionRef| {
        order
            .design
            .motion_coordinate(m.slot(order.design))
            .range
            .is_some()
    };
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
        .filter(|&k| {
            !ranged(solved.joints[k])
                && !order
                    .design
                    .couples
                    .iter()
                    .any(|c| c.follower == solved.joints[k])
        })
        .map(|k| Free {
            pivot: solved.joints[k].joint,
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
    if train
        .couplings(&order)
        .iter()
        .any(|c| c.inverse.is_some() && c.follows(pivot.into()))
    {
        return None;
    }
    let free = frees_of(&order, &rows, &train.pinions);
    free.iter().find(|f| f.pivot == pivot)?.turns.map(|t| t.0)
}

/// Fastest turn in a train, per mm or rad of one joint and per rad its path frame turns.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub(crate) struct Rate {
    pub run: f64,
    pub bend: f64,
}

impl Rate {
    /// A joint with itself.
    pub const ONE: Rate = Rate {
        run: 1.0,
        bend: 0.0,
    };

    pub fn turn(self, rail: Option<&crate::path_rail::PathRailSpec>, a: f64, b: f64) -> f64 {
        let path = rail.filter(|_| self.bend > 0.0);
        let turning = path.map_or(0.0, |r| {
            r.frames
                .0
                .turning(r.shown(a), r.shown(b))
                .unwrap_or(f64::INFINITY)
        });
        self.over((b - a).abs(), turning)
    }

    /// Maximum radians over a travel and a path-frame turn, both nonnegative.
    pub(crate) fn over(self, travel: f64, turning: f64) -> f64 {
        let run = self.run * travel;
        if self.bend == 0.0 {
            run
        } else {
            run + self.bend * turning
        }
    }
}

impl FastWalk {
    /// The fastest turn that the train's teeth give with `j`, the other joints still. (What a `couple` turns has no one
    /// rate and is not in it.)
    pub(crate) fn fastest(&self, design: &Design, j: MotionRef) -> Rate {
        let own = match design.mech_joints.get(j.joint).map(|m| m.kind) {
            Some(kind) if kind.table().axial_turn() => 1.0,
            _ => 0.0,
        };
        let rates = self
            .couplings
            .iter()
            .filter(|c| c.inverse.is_none() && c.follows(j));
        rates.filter_map(|c| c.rate(design, j, &|_| true)).fold(
            Rate {
                run: own,
                bend: 0.0,
            },
            |m, Rate { run, bend }| Rate {
                run: run.max(m.run),
                bend: bend.max(m.bend),
            },
        )
    }

    /// Changes in mm or rad per unit of `of`, in train order, and whether a tangent jumps.
    pub(crate) fn rates(
        &self,
        q: &[Vec<f64>],
        of: MotionRef,
        tangent: impl Fn(&Coupling, &[Vec<f64>]) -> Option<(f64, bool)>,
    ) -> Option<(Vec<Vec<f64>>, bool)> {
        let mut rates: Vec<Vec<f64>> = q.iter().map(|row| vec![0.0; row.len()]).collect();
        *of.get_mut(&mut rates)? = 1.0;
        let mut jumps = false;
        for c in &self.couplings {
            let (rate, jump) = tangent(c, &rates)?;
            *c.follower.get_mut(&mut rates)? = rate;
            jumps |= jump;
        }
        Some((rates, jumps))
    }
}

impl Coupling {
    pub(crate) fn prescribed(i: usize, law: &super::couple::Couple) -> Self {
        Self {
            follower: law.follower,
            inverse: None,
            prescribed: Some((i, law.leader)),
            of: Vec::new(),
            racks: Vec::new(),
            whole: Vec::new(),
        }
    }

    /// The motions that determine the follower.
    pub(crate) fn sources(&self) -> impl Iterator<Item = MotionRef> + '_ {
        let of = self.of.iter().map(|s| s.0);
        of.chain(self.racks.iter().map(|r| r.rail))
            .chain(self.prescribed.map(|(_, m)| m))
    }

    pub(crate) fn follows(&self, motion: MotionRef) -> bool {
        self.sources().any(|m| m == motion)
    }

    /// Whether the pivot has to stay at its `at` where the joints `set` are moved: another joint that is not
    /// moved has a say in it, so which of the two gives way is not known. One that only moved joints and racks
    /// turn goes along with them.
    pub(crate) fn is_held(&self, design: &Design, set: &[usize]) -> bool {
        let slot = self.follower.slot(design);
        design.motion_coordinate(slot).at.is_some()
            && !set.contains(&slot)
            && self.of.iter().any(|(m, _)| !set.contains(&m.slot(design)))
    }

    /// Its turn (rad), before inverting a roll for a carriage.
    fn turn(&self, design: &Design, at: impl Fn(MotionRef) -> f64) -> f64 {
        let racks = self.racks.iter().map(|r| r.turn(design, at(r.rail)));
        let of = self.of.iter().map(|&(j, by)| by * at(j));
        let mut all = of.chain(racks);
        let first = all.next().unwrap_or(0.0);
        all.fold(first, |sum, x| sum + x)
    }

    fn coordinate(&self, design: &Design, turn: f64) -> Option<f64> {
        let Some(r) = self.inverse else {
            return turn.is_finite().then_some(turn);
        };
        let d = design.rack_drives.get(r.drive)?;
        let range = design.motion_coordinate(r.rail.slot(design)).range?;
        d.travel(r.home, r.way, d.pitch_radius() * turn, range)
    }

    pub(crate) fn apply(&self, design: &Design, q: &mut [Vec<f64>]) -> Option<f64> {
        let value = self.value(design, q)?;
        *self.follower.get_mut(q)? = value;
        Some(value)
    }

    pub(crate) fn value(&self, design: &Design, q: &[Vec<f64>]) -> Option<f64> {
        self.at(design, q, None)
    }

    pub(crate) fn at(
        &self,
        design: &Design,
        q: &[Vec<f64>],
        driver: Option<(MotionRef, f64)>,
    ) -> Option<f64> {
        let at = |j: MotionRef| {
            if let Some((_, v)) = driver.filter(|&(k, _)| k == j) {
                return v;
            }
            j.get(q).copied().unwrap_or(f64::NAN)
        };
        if let Some((i, m)) = self.prescribed {
            let x = at(m);
            return design.couples.get(i)?.law.value(x);
        }
        self.coordinate(design, self.turn(design, at))
    }

    /// Its signed rate (mm, rad) where its sources change at `rates`, and whether that jumps at `q`
    /// For statics, `Some(before)` selects the effort side at a knot within tolerance.
    /// Motion uses the actual position. A source at rest has no part in it.
    pub(crate) fn tangent(
        &self,
        design: &Design,
        q: &[Vec<f64>],
        rates: &[Vec<f64>],
        effort_side: Option<bool>,
    ) -> Option<(f64, bool)> {
        let before = effort_side.unwrap_or(false);
        let moving = |m: MotionRef| m.get(rates).copied().filter(|rate| *rate != 0.0);
        if let Some((i, m)) = self.prescribed {
            let Some(rate) = moving(m) else {
                return Some((0.0, false));
            };
            let law = &design.couples.get(i)?.law;
            let x = *m.get(q)?;
            let side = before == (rate > 0.);
            let (slope, corner) = if effort_side.is_some() {
                law.derivative(x, side)?
            } else {
                law.local_derivative(x, side)?
            };
            return Some((slope * rate, corner));
        }
        let mut jumps = false;
        // mm of roll per mm of the carriage of `r`, which goes along its path in the sense `along`.
        let mut roll = |r: &Rolled, along: f64| -> Option<(f64, f64)> {
            let d = design.rack_drives.get(r.drive)?;
            let u = *r.rail.get(q)?;
            let side = before == (r.way * along > 0.0);
            let (rate, jump) = d.roll_rate(r.home + r.way * u, side)?;
            jumps |= jump;
            Some((rate, d.pitch_radius()))
        };
        let mut turn = 0.0;
        for &(m, by) in &self.of {
            turn += by * moving(m).unwrap_or(0.0);
        }
        for r in &self.racks {
            if let Some(u) = moving(r.rail) {
                let (rate, radius) = roll(r, u)?;
                turn += u * r.way * r.by * rate / radius;
            }
        }
        if let Some(r) = self.inverse.filter(|_| turn != 0.0) {
            let (rate, radius) = roll(&r, r.way * turn)?;
            turn *= r.way * radius / rate;
        }
        turn.is_finite().then_some((turn, jumps))
    }

    /// How far it turns with pivot `j` alone, exactly. Axial terms need not have a period.
    pub(crate) fn turns_with(&self, j: MotionRef) -> Option<(i128, i128)> {
        if self.of[self.whole.len()..].iter().any(|s| s.0 == j) {
            return None;
        }
        let mut each = self.of.iter().zip(&self.whole);
        Some(each.find(|(s, _)| s.0 == j).map_or((0, 1), |(_, by)| *by))
    }

    /// How fast it can turn at most where joint `j` is driven and the joints that are not `still` move in a way
    /// nobody knows: `(rad per mm or rad of it, rad per rad that the frame of its path turns)`. `None`: one of
    /// these turns it.
    pub(crate) fn rate(
        &self,
        design: &Design,
        j: MotionRef,
        still: &dyn Fn(MotionRef) -> bool,
    ) -> Option<Rate> {
        if self.prescribed.is_some() || self.sources().any(|s| s != j && !still(s)) {
            return None;
        }
        // (Both pitch points ride on one frame: what it runs is common to them, what it swings is not.)
        let mut run: f64 = (self.of.iter().filter(|s| s.0 == j).map(|s| s.1)).sum();
        let mut bend = 0.0;
        for r in self.racks.iter().filter(|r| r.rail == j) {
            let d = design.rack_drives.get(r.drive)?;
            let by = r.way * r.by / d.pitch_radius();
            let (x, y) = d.pitch_point;
            run += by;
            bend += by.abs() * x.hypot(y).hypot(d.pitch_z);
        }
        Some(Rate {
            run: run.abs(),
            bend,
        })
    }
}

/// The equation of the `gear_drive` of `seat`, its members placed at `placed` and held together as `cluster` says
/// ([`crate::retention::rigid_clusters`]).
fn mesh(
    design: &Design,
    (graph, cluster): (&AssemblyGraph, &[usize]),
    seat: &GearSeat,
    tree: &[TreeEdge],
    solved: &SolveResult,
) -> Result<Mesh, NoMesh> {
    let placed = &solved.placements;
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
        let why = drive.misfit(&frames).filter(|_| drive.bevel_pair().is_some() || drive.crosses(&frames));
        wrong(why.map_or(nowhere.into(), |(_, why)| why))
    })?;
    let passed = way.iter().flat_map(|(e, _)| [e.parent, e.child]).collect();
    // Along the way first pivots on the axis of gear 0, then on that of gear 1.
    let mut row: Vec<(usize, i128)> = Vec::new();
    let mut far = Vec::new();
    let mut slides = Vec::new();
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
        if kind.table().straight_travel() && !drive.crosses(&frames) {
            let own = frames[0].inverse().apply_dir(axis.z_axis());
            let along = if *from_is_a == down { own[2] } else { -own[2] };
            let motion = kind.motion(*joint, Along(2)).ok_or(NoMesh::Absent)?;
            let at = *motion.get(&solved.coords).ok_or(NoMesh::Absent)?;
            let gear = drive.gears[0];
            slides.push(Axial {
                motion,
                at,
                along,
                across: own[0].hypot(own[1]),
                rate: -along * senses[0] as f64 * f64::from(gear.teeth) * gear.turn_per_mm(),
            });
            continue;
        }
        if !kind.table().axial_turn() || !(is_on(side) || is_on(1)) {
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
        slides,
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
    if !kind.table().axial_turn() {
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
    /// Travel (mm) of the second gear along the first one's +Z, from the guides.
    pub(crate) height: [f64; 2],
    /// What of it the pivots on the side of the first gear leave, and those on the side of the second one.
    sides: [Option<[f64; 2]>; 2],
    /// The pivots between the two gears, each with the member on the side of the second one, and how many of them, the first
    /// ones, are on the axis of the first gear. The others are on that of the second one.
    pub(crate) pivots: Vec<(usize, usize)>,
    pub(crate) first: usize,
}

impl Way {
    /// Actual axial displacement (mm) including end float on the pins.
    pub(crate) fn with_float(&self, play: [f64; 2]) -> [f64; 2] {
        [self.height[0] + play[0], self.height[1] + play[1]]
    }

    /// [`Self::turn`] where the second gear stands from `slid[0]` to `slid[1]` mm higher along the first one's `+Z`, and
    /// the first one turns by `turn_per_mm` with its teeth.
    pub(crate) fn turn_slid(&self, turn_per_mm: f64, slid: [f64; 2]) -> Option<[f64; 2]> {
        if slid == [0.0; 2] {
            return both(self.sides[0], self.sides[1]);
        }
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
/// the gear that turns by it), and every pinion off its rack by what `racks` has for the `rack_drive` (rad). A pair that is
/// not in `more` does not hold its gears.
pub(crate) fn ways_slid(
    design: &Design,
    graph: &AssemblyGraph,
    more: &BTreeMap<usize, f64>,
    racks: &BTreeMap<usize, f64>,
) -> Vec<Way> {
    let mut train = Train::drawn(design, graph);
    for pinion in &mut train.pinions {
        pinion.play += racks.get(&pinion.drive).copied().unwrap_or(0.0);
    }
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
    let racks = train.axial_ways(design, graph);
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
        let mut way = Way {
            drive: mesh.drive,
            height: mesh.height(design, &racks).ok()?,
            members: mesh.members,
            on: [on(0)?, on(1)?],
            frames: mesh.frames,
            turn: None,
            sides,
            pivots: (mesh.row.iter().map(|r| r.0))
                .zip(mesh.far.iter().copied())
                .collect(),
            first: mesh.first,
        };
        way.turn = way.turn_slid(gear.gears[0].turn_per_mm(), way.height);
        Some(way)
    };
    let meshes = train.meshes.iter();
    meshes.filter_map(|(_, m)| way(m.as_ref().ok()?)).collect()
}

/// The travel (mm) of each following carriage over the ranges of the train's leaders.
#[derive(Default)]
pub(crate) struct RackWays {
    followers: BTreeMap<MotionRef, Result<(f64, f64), String>>,
}

impl RackWays {
    pub(crate) fn follows(&self, rail: MotionRef) -> bool {
        self.followers.contains_key(&rail)
    }

    pub(crate) fn range(
        &self,
        design: &Design,
        rail: MotionRef,
    ) -> Result<Option<(f64, f64)>, &str> {
        match self.followers.get(&rail) {
            Some(Ok(range)) => Ok(Some(*range)),
            Some(Err(why)) => Err(why),
            None => Ok(design.motion_coordinate(rail.slot(design)).range),
        }
    }

    pub(super) fn checked_range(
        &self,
        design: &Design,
        rail: MotionRef,
        span: crate::span::Span,
    ) -> Result<Option<(f64, f64)>, Diagnostic> {
        self.range(design, rail).map_err(|why| {
            let mut error =
                Diagnostic::error(format!("`rack_drive`: {why}"), span).with_code("E0777");
            if let Some(m) = design.mech_joints.get(rail.joint) {
                error = error.with_label(Label::new(m.span, "the travel allowed here"));
            }
            error
        })
    }

    pub(crate) fn of(design: &Design, graph: &AssemblyGraph) -> RackWays {
        if graph.racks.is_empty() {
            return RackWays::default();
        }
        let couplings = Train::drawn(design, graph).couplings(&Order { design, set: &[] });
        Self::from_couplings(design, &couplings)
    }

    pub(super) fn from_couplings(design: &Design, couplings: &[Coupling]) -> RackWays {
        let way = |c: &Coupling| {
            let r = c.inverse?;
            let d = design.rack_drives.get(r.drive)?;
            let joint = design.mech_joints.get(r.rail.joint)?;
            let (lo, hi) = joint.coordinate(r.rail.component).range?;
            let [a, b] = reached_motions(design, &[(c.follower, 1)], couplings)?;
            let end = |turn: f64| {
                c.coordinate(design, turn).ok_or_else(|| {
                    let show = |u| super::reported(design, r.rail.joint, r.rail.component, u);
                    let advance = turn * d.pitch_radius();
                    let wanted = if d.frames.straight() {
                        show(r.way * advance)
                    } else {
                        let allowed =
                            [lo, hi].map(|u| d.turn(r.home, r.way * u, 1.0) * d.pitch_radius());
                        format!(
                            "{advance:.4}mm of roll (available {:.4}mm .. {:.4}mm)",
                            allowed[0], allowed[1]
                        )
                    };
                    format!(
                        "the train asks the `{}` for {wanted}, outside its range {} .. {}",
                        joint.kind.form(),
                        show(lo),
                        show(hi)
                    )
                })
            };
            let range = end(a).and_then(|x| end(b).map(|y| (x.min(y), x.max(y))));
            Some((r.rail, range))
        };
        RackWays {
            followers: couplings.iter().filter_map(way).collect(),
        }
    }
}

/// A prescribed train input takes its stroke from its leader, even on a pivot with no stops.
fn input_range(design: &Design, motion: MotionRef) -> Option<(f64, f64)> {
    if design.couples.iter().any(|c| c.follower == motion) {
        let mut source = motion;
        let mut laws = Vec::new();
        for law in design.couples.iter().rev() {
            if law.follower == source {
                laws.push(law);
                source = law.leader;
            }
        }
        let mut ranges = BTreeMap::new();
        let mut fuel = crate::eval::DEFAULT_FUEL;
        for law in laws.into_iter().rev() {
            law.propagate(design, &mut ranges, &mut fuel).ok()?;
        }
        return ranges.get(&motion).copied();
    }
    design.motion_coordinate(motion.slot(design)).range
}

/// The least and the greatest value of `Σ by · coordinate` over `row`, each pivot in `couplings` going as the
/// others turn it and every other one anywhere in its range. `None`: one that has none is among them.
fn reached(design: &Design, row: &[(usize, i128)], couplings: &[Coupling]) -> Option<[f64; 2]> {
    let row = turn_row(design, row)?;
    reached_motions(design, &row, couplings)
}

fn turn_row(design: &Design, row: &[(usize, i128)]) -> Option<Vec<(MotionRef, i128)>> {
    row.iter()
        .map(|&(j, n)| Some((turn(design, j)?, n)))
        .collect()
}

fn reached_motions(
    design: &Design,
    row: &[(MotionRef, i128)],
    couplings: &[Coupling],
) -> Option<[f64; 2]> {
    let terms = Terms::of(row, couplings);
    let mut sum = [0.0; 2];
    let mut add = |[a, b]: [f64; 2]| sum = [sum[0] + a.min(b), sum[1] + a.max(b)];
    for r in terms.rolls.into_values() {
        let (lo, hi) = design.motion_coordinate(r.rail.slot(design)).range?;
        let ends = [lo, hi].map(|u| r.turn(design, u));
        if !ends.iter().all(|v| v.is_finite()) {
            return None;
        }
        add(ends);
    }
    for (joint, by) in terms.linear {
        if by == 0.0 {
            continue;
        }
        let (lo, hi) = input_range(design, joint)?;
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
        let (walk, solved) = FastWalk::at(design, graph, &drawn, None);
        Train::of(design, graph, &walk.tree, &solved)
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
        let mesh = |seat: &GearSeat| {
            (
                seat.drive,
                mesh(design, (graph, &cluster), seat, tree, solved),
            )
        };
        let seated = super::seated_drives(design, graph, solved);
        let pinion = |(drive, ties, sits): (usize, &RackTies, crate::path_rail::DriveGeometry)| {
            let d = &design.rack_drives[drive];
            Pinion {
                drive,
                rail: ties.travel(),
                pivot: ties.pivot,
                home: ties.home,
                way: ties.way,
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
                let pivots = of
                    .row
                    .iter()
                    .map(|r| r.0)
                    .chain(of.slides.iter().map(|s| s.motion.joint))
                    .collect();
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
                vec![pinion.pivot, pinion.rail.joint],
                Train {
                    pinions,
                    ..Train::default()
                },
            );
        }
        trains.into_iter().map(|t| t.1).collect()
    }

    /// The commanded travel also for retention, where the train may omit some meshes.
    fn axial_ways(&self, design: &Design, graph: &AssemblyGraph) -> RackWays {
        if self
            .meshes
            .iter()
            .any(|(_, m)| m.as_ref().is_ok_and(|m| !m.slides.is_empty()))
        {
            RackWays::of(design, graph)
        } else {
            RackWays::default()
        }
    }

    fn rows(&self) -> Vec<(usize, &[(usize, i128)])> {
        let meshes = self.meshes.iter();
        let good = meshes.filter_map(|(drive, m)| Some((*drive, &m.as_ref().ok()?.row[..])));
        good.collect()
    }

    pub(crate) fn couplings(&self, order: &Order) -> Vec<Coupling> {
        let meshes: Vec<_> = self
            .meshes
            .iter()
            .filter_map(|(_, m)| m.as_ref().ok())
            .collect();
        self.settle(order, &meshes).0
    }

    fn settle(&self, order: &Order, meshes: &[&Mesh]) -> (Vec<Coupling>, Vec<Fault>) {
        let rows: Vec<_> = meshes.iter().map(|m| &m.row[..]).collect();
        let slides: Vec<_> = meshes.iter().map(|m| &m.slides[..]).collect();
        settle_with_slides(order, &rows, &self.pinions, &slides)
    }
}

/// A pair is locked only if both gears stand still against the carrier.
/// An axial stroke may turn one helical gear against a stationary mate.
fn locked(
    design: &Design,
    pairs: &[(&[(usize, i128)], usize)],
    couplings: &[Coupling],
) -> Vec<usize> {
    let still = |row: &[(usize, i128)]| {
        let Some(row) = turn_row(design, row) else {
            return false;
        };
        let terms = Terms::of(&row, couplings);
        terms.linear.values().all(|&x| x == 0.0) && terms.rolls.values().all(|r| r.by == 0.0)
    };
    pairs
        .iter()
        .enumerate()
        .filter_map(|(k, &(row, first))| {
            (still(&row[..first]) && still(&row[first..])).then_some(k)
        })
        .collect()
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
    if graph.gears.is_empty()
        && graph.racks.is_empty()
        && (design.couples.is_empty() || design.rack_drives.is_empty())
    {
        return Vec::new();
    }
    // (Only with the laws is it known that one of them contradicts the train.)
    let leaders = (!design.couples.is_empty()).then_some(&[][..]);
    let (walk, _) = FastWalk::at(design, graph, &super::drawn(design), leaders);
    let train = Train::of(design, graph, &walk.tree, solved);
    let turns = super::turning::Turns::of(design, graph, solved);
    let racks = train.axial_ways(design, graph);
    let mut out: Vec<Diagnostic> = walk.coupling_fault.into_iter().collect();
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
                let misfit = drive.misfit(&mesh.frames).or_else(|| {
                    if mesh.slides.is_empty() {
                        return None;
                    }
                    match mesh.height(design, &racks) {
                        Ok(height) => drive
                            .axial_misfit(&mesh.frames, height)
                            .map(|why| ("E0526", why)),
                        Err(why) => Some(("E0526", why)),
                    }
                });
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
            if let Some([a, b]) =
                reached_motions(design, &[(c.follower, 1)], &of).and_then(|[x, y]| {
                    let (a, b) = (c.coordinate(design, x)?, c.coordinate(design, y)?);
                    Some([a.min(b), a.max(b)])
                })
            {
                ranges.insert(c.follower, (a, b));
            }
        }
    }
    let mut fuel = crate::eval::DEFAULT_FUEL;
    for law in super::couple::in_assembly(design, graph) {
        if !design.rack_drives.is_empty() || ranges.contains_key(&law.leader) {
            if let Err(d) = law.propagate(design, &mut ranges, &mut fuel) {
                out.push(d);
            }
        }
        let leader = law.leader;
        let follower = law.follower;
        let Some((drive, _)) = train.meshes.iter().find(|(_, mesh)| {
            mesh.as_ref().is_ok_and(|m| {
                m.row
                    .iter()
                    .any(|&(j, _)| turn(design, j) == Some(follower))
            })
        }) else {
            continue;
        };
        let Some(drive) = design.gear_drives.get(*drive) else {
            continue;
        };
        let solved = train.couplings(&Order {
            design,
            set: &[leader.slot(design)],
        });
        let ratio = solved.iter().find_map(|c| match &c.of[..] {
            [(j, by)] if *j == leader && c.follower == follower && c.racks.is_empty() => Some(*by),
            [(j, by)]
                if *j == follower && c.follower == leader && c.racks.is_empty() && *by != 0.0 =>
            {
                Some(1.0 / by)
            }
            _ => None,
        });
        let Some(by) = ratio else {
            let already_driven = solved.iter().any(|c| {
                c.follower == follower
                    || (c.follows(follower)
                        && design
                            .motion_coordinate(c.follower.slot(design))
                            .at
                            .is_some())
            });
            if !already_driven {
                continue;
            }
            out.push(law.conflict("a `gear_drive` already ties this motion", drive.span));
            continue;
        };
        let (lo, hi) = design
            .motion_coordinate(leader.slot(design))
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
            out.extend(train_diagnostics(design, graph, &train, solved));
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
            if first.drive.bevel_pair().is_some() || second.drive.bevel_pair().is_some() {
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
fn train_diagnostics(
    design: &Design,
    graph: &AssemblyGraph,
    train: &Train,
    solved: &SolveResult,
) -> Vec<Diagnostic> {
    let order = Order { design, set: &[] };
    let all: Vec<&Mesh> = (train.meshes.iter().filter_map(|(_, m)| m.as_ref().ok())).collect();
    // Every pivot with an `at` as that says.
    let mut asked = solved.coords.clone();
    for (q, joint) in asked.iter_mut().zip(&design.mech_joints) {
        for (q, at) in q.iter_mut().zip(joint.drivers()) {
            if let Some(at) = at {
                *q = at;
            }
        }
    }
    // Where the pairs `of` have pivot `j`, and its `at`.
    let stands = |of: &[&Mesh], j: MotionRef| {
        let (couplings, _) = train.settle(&order, of);
        let own = couplings.iter().find(|c| c.follower == j)?;
        Some((
            own.value(design, &asked)?,
            design.motion_coordinate(j.slot(design)).at?,
        ))
    };
    let faults_of = |of: &[&Mesh]| {
        let (couplings, faults) = train.settle(&order, of);
        let is_real = |f: &Fault| match f {
            Fault::Racks(racks) => slip(design, racks).is_some(),
            Fault::Posed(j) => stands(of, *j).is_none_or(|(is, at)| (is - at).abs() > SAME_POSE),
            _ => true,
        };
        let pairs: Vec<_> = of.iter().map(|m| (&m.row[..], m.first)).collect();
        let still = locked(design, &pairs, &couplings).into_iter();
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
        Fault::Racks(racks) => {
            let names = crate::assembly::member_display_names(design, graph);
            let mut parts = Vec::new();
            for rack in racks {
                if let Some(seat) = graph.racks.iter().find(|s| s.drive == rack.drive) {
                    for (member, _) in seat.on.iter().flatten() {
                        if let Some(name) = names.get(*member) {
                            if !parts.contains(name) {
                                parts.push(name.clone());
                            }
                        }
                    }
                }
            }
            format!("{} lock each other: {}", parts.join(", "), slip(design, racks).unwrap_or_default())
        }
        Fault::Posed(j) => match stands(&left, *j) {
            None => "the train cannot reach the requested pose within the travel of its guides".into(),
            Some((is, at)) => {
                let m = &design.mech_joints[j.joint];
                if m.kind.angular(j.component) {
                    format!(
                        "the other poses and racks of the train turn a `pivot` to {:.3}°, but its `at` says {:.3}°: drop that \
                         `at`, or give it the angle of the train",
                        is.to_degrees(), at.to_degrees()
                    )
                } else {
                    format!("the train moves the `{}` to {}, but its `at` says {}",
                        m.kind.form(), super::reported(design, j.joint, j.component, is), super::reported(design, j.joint, j.component, at))
                }
            }
        },
        Fault::Axial => "the slides of these gears ask for incompatible turns".into(),
        Fault::AxialLoop => "the axial travel of a gear depends on its own turn through a rack. This feedback cannot be solved".into(),
        Fault::TooLarge => "the tooth counts of this train multiply past what is worked out exactly: use fewer \
             pairs"
            .into(),
    };
    let first = left.first().and_then(|m| design.gear_drives.get(m.drive));
    let rack = train
        .pinions
        .first()
        .and_then(|p| design.rack_drives.get(p.drive));
    let span = first.map(|d| d.span).or_else(|| rack.map(|d| d.span));
    let Some(span) = span else { return Vec::new() };
    let form = if first.is_some() {
        "gear_drive"
    } else {
        "rack_drive"
    };
    let mut out = Diagnostic::error(format!("`{form}`: {why}"), span).with_code("E0529");
    for p in &train.pinions {
        if let Some(d) = design.rack_drives.get(p.drive).filter(|d| d.span != span) {
            out = out.with_label(Label::new(d.span, "together with this rack"));
        }
    }
    for m in left.iter().skip(1) {
        if let Some(d) = design.gear_drives.get(m.drive) {
            out = out.with_label(Label::new(d.span, "together with these gears"));
        }
    }
    let pivot = match fault {
        Fault::Posed(j) => Some(j.joint),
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
    let Some((lo, hi)) = design.motion_coordinate(rail.slot(design)).range else {
        return told();
    };
    // The roll at the pitch point `(x, y)` of the frame is `s − x·K1(s) − y·K2(s)`, with K1 and K2 those of the
    // path: nothing is left where the weights add up to nothing and so do the weighted pitch points.
    // (Racks on one path and one lap of it have one K1 and one K2; a straight one has none.)
    let mut bent = None;
    let (mut sum, mut lever, mut scale) = (0.0, [0.0; 2], 0.0_f64);
    for r in racks {
        let Some(d) = design.rack_drives.get(r.drive) else {
            return told();
        };
        let by = r.way * r.by / d.pitch_radius();
        if !d.frames.straight() {
            let own = (&d.frames, r.home, r.way);
            if *bent.get_or_insert(own) != own {
                return told();
            }
        }
        scale = scale.max(by.abs());
        sum += by;
        lever[0] += by * d.pitch_point.0;
        lever[1] += by * d.pitch_point.1;
    }
    let turning = bent.map_or(Some(0.0), |(path, home, way)| {
        path.0.turning(home + way * lo, home + way * hi)
    });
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
