//! FOLLOWING a linkage: the pose at a driver value is the one CONNECTED with the pose the
//! motion starts from, not merely one that closes the loops.
//!
//! A closed loop has several poses at one driver value (a four-bar linkage two: open and
//! crossed), and a solver started far away can land on any of them. The drivers therefore move
//! in jumps, and a jump counts only when it is SURE: on the straight line between the two poses
//! (in the coordinates of the joints) the loop equations have exactly one solution nearby
//! ([`Leg::sure`]). Any other jump is halved. This asks nothing about how far a jump may go: a
//! parallelogram takes long ones, a linkage near its flat pose short ones.
//!
//! Halving ends where the parts hardly move any more ([`STUCK_MM`]). There the linkage is in a
//! pose it can leave in two ways, or can go no further; which one is found by asking for closed
//! poses just past it ([`Leg::why_stuck`]). All work is counted ([`WORK`]).
//!
//! The first attempt is always [`RAMP_STEPS`] equal jumps. Everything is a pure function of the
//! design and the driver values: no pose depends on another one of a sweep.

use nalgebra::{DMatrix, DVector};

use super::*;

/// The first attempt at a motion of the drivers: this many equal jumps.
const RAMP_STEPS: usize = 8;
/// Gauss-Newton / Levenberg-Marquardt iterations per jump of the first attempt.
const MAX_ITERATIONS: usize = 60;
/// The same for a jump that was halved: from a pose close enough to be sure of, a few do.
const HALVED_ITERATIONS: usize = 20;
/// The most work one motion of the drivers may take: solver iterations, a check counting as
/// two. A crank turned half round to within [`STUCK_MM`] of a flat pose takes about 300.
const WORK: usize = 4_000;
/// A loop is closed when no residual is above this (mm).
const CLOSED_MM: f64 = CONVERGED_MM * 1e3;

/// How much the loop equations' derivatives may change along a sure jump, relative to
/// themselves: from 1 on they could vanish on the way, which is where poses meet.
const SURE_CHANGE: f64 = 0.5;
/// The most a joint in a loop may turn in one jump (rad): the derivatives are looked at in the
/// middle and at the end of it, which shows all they do only when they do not come round.
const SURE_TURN: f64 = 1.0;
/// A direction whose singular value (mm of gap per mm of motion) is below this, and below this
/// part of the largest one, is FREE: the loops do not feel it. Above the error of the finite
/// differences.
const FREE: f64 = 1e-5;

/// A jump this short (mm) that is still not sure is not halved again: two poses of the linkage
/// come closer to each other than the parts are made.
const STUCK_MM: f64 = 1e-3;
/// Poses this near to each other (mm) are one place: a motion may end in a pose where two ways
/// meet (a toggle pushed to its dead centre). Well above [`STUCK_MM`]: close to such a pose a
/// jump is only sure when it is several times shorter than the way left.
const ONE_PLACE_MM: f64 = 2e-2;
/// How far past a pose it is stuck in the drivers are moved to see what is there (mm).
const PROBE_MM: f64 = 2e-2;

/// Why a linkage could not be followed to a driver value.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Halt {
    /// The loops do not close further on: shown, a failure of the design.
    Ends,
    /// Two ways lead on from there and nothing in the design says which one it takes.
    TwoWays,
    /// The bound on the work was reached first.
    OutOfWork,
}

/// Where following a linkage stopped, and why.
#[derive(Clone, Debug, PartialEq)]
pub struct Stop {
    pub why: Halt,
    /// The values of the overridden coordinates there (none: the way to the built pose).
    pub at: Vec<CoordOverride>,
}

/// The equations of one motion of the drivers from `from` to `to`; `s` in `0..=1` is how far.
pub(super) struct Leg<'a> {
    design: &'a Design,
    walk: FastWalk,
    /// Which coordinates are drivers (or follow one).
    fixed: Vec<Vec<bool>>,
    from: Vec<Vec<f64>>,
    to: Vec<Vec<f64>>,
    /// A driver that closes a loop is no coordinate of the tree but an equation of its cut.
    cuts: Vec<Option<(f64, f64)>>,
    unknowns: Vec<(usize, usize)>,
    reach: Vec<CoordinateReach>,
    /// What a radian counts in mm: the longest arm a joint of a loop turns.
    arm: f64,
    ramp: usize,
}

/// A solved pose with what the loop equations look like around it.
struct Place {
    s: f64,
    q: Vec<Vec<f64>>,
    residuals: Vec<f64>,
    /// The derivatives by the unknowns, these in mm ([`Leg::scale`]).
    jacobian: DMatrix<f64>,
    inverse: DMatrix<f64>,
    /// The directions the loops feel little or not at all, the least first.
    weak: Vec<DVector<f64>>,
    /// How many directions the loops do feel.
    rank: usize,
}

impl Place {
    fn closed(&self) -> bool {
        largest(&self.residuals) <= CLOSED_MM
    }

    /// Whether the solver is done here: closed, or as near to closed as it gets. (With a
    /// direction the loops do not feel, a gap may still close by going far that way.)
    fn settled(&self) -> bool {
        let left = &self.inverse * DVector::from_column_slice(&self.residuals);
        self.closed() || (self.rank == left.len() && left.amax() <= CLOSED_MM * 10.0)
    }
}

fn largest(r: &[f64]) -> f64 {
    r.iter().fold(0.0, |m, v| m.max(v.abs()))
}

/// Not less than what a matrix with entries up to those of `k` can stretch a vector by, lengths
/// taken in whatever unit of each coordinate suits it best: a bound on the largest eigenvalue of
/// the sizes of the entries, `max (|k| x) / x` for any `x > 0` (Collatz and Wielandt). So neither
/// the arm a joint turns nor a loop that only follows another one makes it larger.
fn stretch(k: &DMatrix<f64>) -> f64 {
    let sizes = k.abs();
    if !sizes.iter().all(|v| v.is_finite()) {
        return f64::INFINITY;
    }
    let mut x = DVector::from_element(k.ncols(), 1.0);
    let mut least = f64::INFINITY;
    for _ in 0..24 {
        let y = &sizes * &x;
        let most = y.iter().zip(&x).map(|(y, x)| y / x).fold(0.0, f64::max);
        least = least.min(most);
        // (Towards the eigenvector, every coordinate kept above 0.)
        x = &y + &x * (0.1 * most);
        let size = x.amax();
        if size.is_nan() || size <= f64::MIN_POSITIVE {
            break;
        }
        x /= size;
    }
    least
}

/// Whether coordinate `c` of a joint is an angle.
fn turns(kind: MechKind, c: usize) -> bool {
    kind.is_angular() || (kind == MechKind::Rest && c == 2)
}

impl<'a> Leg<'a> {
    /// The motion from the pose `from` (every coordinate) with the drivers at `to` in the end;
    /// `cuts` has the first and the last value of every driver that closes a loop.
    pub(super) fn new(
        design: &'a Design,
        walk: &FastWalk,
        mut fixed: Vec<Vec<bool>>,
        mut from: Vec<Vec<f64>>,
        mut to: Vec<Vec<f64>>,
        cuts: Vec<Option<(f64, f64)>>,
    ) -> Leg<'a> {
        // A `rack_drive`n pivot is no unknown: its coordinate follows its rail's.
        for c in &walk.couplings {
            if let Some(f) = fixed.get_mut(c.pivot).and_then(|v| v.first_mut()) {
                *f = true;
            }
            for q in [&mut from, &mut to] {
                if let Some(v) = q.get_mut(c.pivot).and_then(|v| v.first_mut()) {
                    *v = 0.0;
                }
            }
        }
        // The unknowns: every not-fixed coordinate of a TREE mechanism joint.
        let mut unknowns: Vec<(usize, usize)> = Vec::new();
        for e in &walk.tree {
            if let EdgeMotion::Joint { joint, .. } = e.motion {
                for (c, &is_fixed) in fixed[joint].iter().enumerate() {
                    if !is_fixed && !unknowns.contains(&(joint, c)) {
                        unknowns.push((joint, c));
                    }
                }
            }
        }
        // What each unknown moves, for the Jacobian's columns.
        let reach = unknowns.iter().map(|&(j, _)| walk.reach(j)).collect();
        let still = from == to && cuts.iter().flatten().all(|(a, b)| a == b);
        Leg {
            design,
            walk: walk.clone(),
            fixed,
            from,
            to,
            cuts,
            unknowns,
            reach,
            arm: ROT_SCALE_MM,
            ramp: if still { 1 } else { RAMP_STEPS },
        }
    }

    /// The equations with the drivers `s` of the way on, and the drivers in `q` set there.
    fn at(&self, s: f64, q: &mut [Vec<f64>]) -> FastWalk {
        let between = |a: f64, b: f64| if s == 1.0 { b } else { a + (b - a) * s };
        for (j, row) in q.iter_mut().enumerate() {
            for (c, v) in row.iter_mut().enumerate() {
                if self.fixed[j][c] {
                    *v = between(self.from[j][c], self.to[j][c]);
                }
            }
        }
        let mut walk = self.walk.clone();
        for (cut, driver) in walk.cuts.iter_mut().zip(&self.cuts) {
            cut.at = driver.map(|(a, b)| between(a, b));
        }
        walk
    }

    /// The value of coordinate `c` of the driver `j` with the drivers `s` of the way on.
    pub(super) fn driver(&self, j: usize, c: usize, s: f64) -> f64 {
        let cut = self.walk.cuts.iter().zip(&self.cuts);
        let mut cut = cut.filter(|(cut, _)| cut.joint == Some(j));
        let of = |q: &[Vec<f64>]| q.get(j).and_then(|q| q.get(c)).copied().unwrap_or(0.0);
        let (from, to) = match cut.next() {
            Some((_, Some(way))) => *way,
            _ => (of(&self.from), of(&self.to)),
        };
        from + (to - from) * s
    }

    fn close(&self, walk: &FastWalk, q: &mut [Vec<f64>], iterations: usize) -> usize {
        if self.unknowns.is_empty() {
            return 0;
        }
        let of = (&self.unknowns[..], &self.reach[..]);
        levenberg_marquardt(self.design, walk, q, of, iterations)
    }

    /// The drivers in [`RAMP_STEPS`] jumps from `q`, whatever they land on.
    pub(super) fn ramp(&self, mut q: Vec<Vec<f64>>) -> Vec<Vec<f64>> {
        for step in 1..=self.ramp {
            let walk = self.at(step as f64 / self.ramp as f64, &mut q);
            self.close(&walk, &mut q, MAX_ITERATIONS);
        }
        q
    }

    /// Whether the loops are closed in `q` with every driver at its full value.
    pub(super) fn closes(&self, q: &[Vec<f64>]) -> bool {
        let mut q = q.to_vec();
        let walk = self.at(1.0, &mut q);
        largest(&walk.residuals(self.design, &q)) <= CLOSED_MM
    }

    /// The solution `q` with every driver at its full value.
    pub(super) fn solution(&self, mut q: Vec<Vec<f64>>, stop: Option<Stop>) -> PoseSolution {
        let walk = self.at(1.0, &mut q);
        let r = walk.residuals(self.design, &q);
        let residual = largest(&r);
        let mut rank = 0;
        if !self.unknowns.is_empty() && !r.is_empty() {
            let of = (&self.unknowns[..], &self.reach[..]);
            let jac = jacobian(self.design, &walk, &q, of, &r);
            rank = numeric_rank(&jac, r.len(), self.unknowns.len());
        }
        walk.couple(self.design, &mut q);
        PoseSolution {
            coords: q,
            unknowns: self.unknowns.len(),
            equations: r.len(),
            rank,
            residual,
            converged: residual <= CLOSED_MM,
            stop,
            statics_diagnostic: None,
        }
    }

    /// The loops (cuts) that feel joint `joint` turn: one side of the cut is carried along and
    /// the other is not, or not by the same edge.
    fn felt_by(&self, joint: usize) -> Vec<usize> {
        let driven = |j: usize| {
            let mut all = self.walk.couplings.iter();
            all.any(|c| c.rail == joint && c.pivot == j)
        };
        let mut felt = vec![false; self.walk.cuts.len()];
        for (k, e) in self.walk.tree.iter().enumerate() {
            if !matches!(e.motion, EdgeMotion::Joint { joint: j, .. } if j == joint || driven(j)) {
                continue;
            }
            let mut below = vec![false; self.walk.n];
            below[e.child] = true;
            for e in &self.walk.tree[k + 1..] {
                below[e.child] |= below[e.parent];
            }
            for (felt, c) in felt.iter_mut().zip(&self.walk.cuts) {
                *felt |= below[c.member_a] != below[c.member_b];
            }
        }
        (0..felt.len()).filter(|&c| felt[c]).collect()
    }

    /// The same motion with nothing but the loops the drivers move, directly or through another
    /// loop. `None`: they move none.
    fn moved_loops(&self) -> Option<Leg<'a>> {
        let mut moved = vec![false; self.walk.cuts.len()];
        for (moved, driver) in moved.iter_mut().zip(&self.cuts) {
            *moved = driver.is_some_and(|(from, to)| from != to);
        }
        for j in (0..self.from.len()).filter(|&j| self.from[j] != self.to[j]) {
            if self.fixed[j].iter().any(|f| *f) {
                self.felt_by(j).into_iter().for_each(|c| moved[c] = true);
            }
        }
        let felt: Vec<Vec<usize>> = self
            .unknowns
            .iter()
            .map(|&(j, _)| self.felt_by(j))
            .collect();
        loop {
            let before = moved.iter().filter(|m| **m).count();
            for felt in &felt {
                if felt.iter().any(|&c| moved[c]) {
                    felt.iter().for_each(|&c| moved[c] = true);
                }
            }
            if moved.iter().filter(|m| **m).count() == before {
                break;
            }
        }
        let of_moved = |k: usize| felt[k].iter().any(|&c| moved[c]);
        let unknowns: Vec<(usize, usize)> = (0..self.unknowns.len())
            .filter(|&k| of_moved(k))
            .map(|k| self.unknowns[k])
            .collect();
        if unknowns.is_empty() {
            return None;
        }
        let kept = |c: &usize| moved[*c];
        let cuts: Vec<usize> = (0..moved.len()).filter(kept).collect();
        // Of the tree what leads to these loops.
        let mut leads = vec![false; self.walk.n];
        for c in cuts.iter().map(|&c| &self.walk.cuts[c]) {
            (leads[c.member_a], leads[c.member_b]) = (true, true);
        }
        let mut tree = Vec::new();
        for e in self.walk.tree.iter().rev().filter(|e| {
            leads[e.parent] |= leads[e.child];
            leads[e.child]
        }) {
            tree.push(e.clone());
        }
        tree.reverse();
        let walk = FastWalk {
            n: self.walk.n,
            tree,
            cuts: cuts.iter().map(|&c| self.walk.cuts[c].clone()).collect(),
            couplings: self.walk.couplings.clone(),
        };
        Some(Leg {
            design: self.design,
            fixed: self.fixed.clone(),
            from: self.from.clone(),
            to: self.to.clone(),
            cuts: cuts.iter().map(|&c| self.cuts[c]).collect(),
            reach: unknowns.iter().map(|&(j, _)| walk.reach(j)).collect(),
            unknowns,
            walk,
            arm: self.arm,
            ramp: self.ramp,
        })
    }

    /// What one unit of a coordinate counts in mm.
    fn scale(&self, (j, c): (usize, usize)) -> f64 {
        if turns(self.design.mech_joints[j].kind, c) {
            self.arm
        } else {
            1.0
        }
    }

    /// How far the drivers move on `part` of the way (mm): the one that moves furthest.
    fn shift(&self, part: f64) -> f64 {
        let mut speed: f64 = 0.0;
        for (j, (from, to)) in self.from.iter().zip(&self.to).enumerate() {
            for (c, (from, to)) in from.iter().zip(to).enumerate() {
                if self.fixed[j][c] {
                    speed = speed.max((to - from).abs() * self.scale((j, c)));
                }
            }
        }
        for (cut, driver) in self.walk.cuts.iter().zip(&self.cuts) {
            if let (Some(j), Some((from, to))) = (cut.joint, driver) {
                speed = speed.max((to - from).abs() * self.scale((j, 0)));
            }
        }
        speed * part
    }

    /// The derivatives of the loop equations at `q` by the unknowns in mm.
    fn derivatives(&self, walk: &FastWalk, q: &[Vec<f64>], r: &[f64]) -> DMatrix<f64> {
        let (m, n) = (r.len(), self.unknowns.len());
        let of = (&self.unknowns[..], &self.reach[..]);
        let mut jac = DMatrix::from_row_slice(m, n, &jacobian(self.design, walk, q, of, r));
        for (mut column, &u) in jac.column_iter_mut().zip(&self.unknowns) {
            column /= self.scale(u);
        }
        jac
    }

    /// The pose `q` at `s` as it was solved. `None`: numbers no computer can use.
    fn place(&self, s: f64, mut q: Vec<Vec<f64>>) -> Option<Place> {
        let walk = self.at(s, &mut q);
        let residuals = walk.residuals(self.design, &q);
        let jacobian = self.derivatives(&walk, &q, &residuals);
        if residuals.is_empty() || !jacobian.iter().all(|v| v.is_finite()) {
            return None;
        }
        let parts = jacobian
            .clone()
            .try_svd(true, true, 5.0 * f64::EPSILON, 1_000)?;
        let (u, v, values) = (parts.u?, parts.v_t?, parts.singular_values);
        let felt = values.amax().max(1.0) * FREE;
        let mut inverse = DMatrix::zeros(self.unknowns.len(), residuals.len());
        for (k, &value) in values.iter().enumerate() {
            if value > felt {
                inverse += v.row(k).transpose() * u.column(k).transpose() / value;
            }
        }
        let mut order: Vec<usize> = (0..values.len())
            .filter(|&k| values[k] <= values.amax() * WEAK)
            .collect();
        order.sort_by(|&a, &b| values[a].total_cmp(&values[b]));
        Some(Place {
            s,
            q,
            residuals,
            jacobian,
            inverse,
            weak: order.iter().map(|&k| v.row(k).transpose()).collect(),
            rank: values.iter().filter(|&&v| v > felt).count(),
        })
    }

    /// The pose the solver finds from `q` with the drivers at `s`, and the iterations it took.
    fn solved(&self, mut q: Vec<Vec<f64>>, s: f64, iterations: usize) -> (Option<Place>, usize) {
        let walk = self.at(s, &mut q);
        let used = self.close(&walk, &mut q, iterations);
        (self.place(s, q), used + 2)
    }

    /// How far apart two poses are (mm): the joint that stands furthest from where it stood, a
    /// turn counted on an arm of [`ROT_SCALE_MM`], drivers included.
    fn apart(&self, a: &Place, b: &Place) -> f64 {
        let (x, y) = (
            self.walk.place(self.design, &a.q),
            self.walk.place(self.design, &b.q),
        );
        let mut most: f64 = 0.0;
        let mut joint = |member: usize, frame: &Transform| {
            if let (Some(Some(x)), Some(Some(y))) = (x.get(member), y.get(member)) {
                let (x, y) = (x.compose(frame), y.compose(frame));
                for i in 0..3 {
                    most = most.max((y.trans[i] - x.trans[i]).abs());
                    for k in 0..3 {
                        most = most.max((y.rot[i][k] - x.rot[i][k]).abs() * ROT_SCALE_MM);
                    }
                }
            }
        };
        for e in &self.walk.tree {
            if let EdgeMotion::Joint { f_from, f_to, .. } = &e.motion {
                joint(e.parent, f_from);
                joint(e.child, f_to);
            }
        }
        for c in &self.walk.cuts {
            joint(c.member_a, &c.f_a);
            joint(c.member_b, &c.f_b);
        }
        most
    }

    /// Whether two poses are one place: as near as makes no difference, or as the solver tells
    /// poses apart on long arms.
    fn one_place(&self, a: &Place, b: &Place) -> bool {
        self.apart(a, b) <= ONE_PLACE_MM.max(4.0 * FREE * self.arm)
    }

    /// Whether no joint of a loop turns more than [`SURE_TURN`] between the coordinates `a` and
    /// `b`, reached with the drivers at `from` and at `to`.
    fn turns_little(&self, (a, from): (&[Vec<f64>], f64), (b, to): (&[Vec<f64>], f64)) -> bool {
        let little = |j: usize, x: f64, y: f64, c: usize| match self.design.mech_joints[j].kind {
            MechKind::PathRail { rail } => self.design.path_rails.get(rail).is_some_and(|p| {
                let turned = p.frames.0.turning(p.shown(x), p.shown(y));
                turned.is_some_and(|t| t <= SURE_TURN)
            }),
            kind => !turns(kind, c) || (y - x).abs() <= SURE_TURN,
        };
        let (mut x, mut y) = (a.to_vec(), b.to_vec());
        self.walk.couple(self.design, &mut x);
        self.walk.couple(self.design, &mut y);
        let in_loops = |j: usize| {
            let mut tree = self.walk.tree.iter();
            tree.any(|e| matches!(e.motion, EdgeMotion::Joint { joint, .. } if joint == j))
        };
        let tree = (0..x.len()).all(|j| {
            x[j] == y[j]
                || !in_loops(j)
                || (x[j].iter().zip(&y[j]).enumerate()).all(|(c, (x, y))| little(j, *x, *y, c))
        });
        let cuts = self.walk.cuts.iter().zip(&self.cuts);
        tree && cuts
            .into_iter()
            .all(|(cut, driver)| match (cut.joint, driver) {
                (Some(j), Some((first, last))) => {
                    let at = |s: f64| first + (last - first) * s;
                    little(j, at(from), at(to), 0)
                }
                _ => true,
            })
    }

    /// Whether the linkage gets from `a` to `b` without another pose of it coming near.
    ///
    /// Where the derivatives of the loop equations stay close to those in `a` all along the way,
    /// the equations have exactly one solution near every point of it, and these solutions join
    /// `a` to `b`. The derivatives of a linkage are sines and cosines of its angles, so over a
    /// turn below [`SURE_TURN`] the middle and the ends show how they change.
    ///
    /// The way runs beside the straight line between the two poses, most in its middle, `aside`
    /// by the solver's first step from there. While the derivatives change by no more than half,
    /// each further step is at most half the one before: the pose is less than twice `aside` away,
    /// and it is the only one that near if they do so as far out as that. (Where two ways of a
    /// linkage cross, this is what tells the way on from the one that bends off: the line to a
    /// pose on the other way passes the crossing, and its derivatives are far off.)
    fn sure(&self, a: &Place, b: &Place) -> bool {
        if !(b.settled() && a.rank == b.rank && self.turns_little((&a.q, a.s), (&b.q, b.s))) {
            return false;
        }
        let change = |base: &Place, to: &DMatrix<f64>| &base.inverse * (to - &base.jacobian);
        let along = change(a, &b.jacobian);
        if !(stretch(&along) <= SURE_CHANGE && stretch(&change(b, &a.jacobian)) <= SURE_CHANGE) {
            return false;
        }
        let s = 0.5 * (a.s + b.s);
        let mut q = a.q.clone();
        for (x, y) in q.iter_mut().flatten().zip(b.q.iter().flatten()) {
            *x = 0.5 * (*x + y);
        }
        let walk = self.at(s, &mut q);
        let r = walk.residuals(self.design, &q);
        if r.len() != a.residuals.len() || r.len() != b.residuals.len() {
            return false;
        }
        // (A gap at the ends that the loops cannot close is there half way as well.)
        let gaps = a.residuals.iter().zip(&b.residuals);
        let left = r.iter().zip(gaps).map(|(m, (a, b))| m - 0.5 * (a + b));
        let aside = &a.inverse * DVector::from_iterator(r.len(), left);
        let line = q.clone();
        for (&(j, c), d) in self.unknowns.iter().zip(aside.iter()) {
            q[j][c] -= 2.0 * d / self.scale((j, c));
        }
        if !self.turns_little((&line, s), (&q, s)) {
            return false;
        }
        let r = walk.residuals(self.design, &q);
        // One unit per coordinate has to do for the middle and the end.
        let middle = change(a, &self.derivatives(&walk, &q, &r));
        stretch(&middle.zip_map(&along, |m, e| m.abs().max(e.abs()))) <= SURE_CHANGE
    }

    /// Follow the linkage from the pose `start` until the drivers are at their full value.
    /// `Err`: how far they got, and why not further.
    pub(super) fn follow(&self, start: Vec<Vec<f64>>) -> Result<Vec<Vec<f64>>, (f64, Halt)> {
        let Some(mut loops) = self.moved_loops() else {
            return Ok(self.ramp(start));
        };
        let mut closed = start.clone();
        let walk = self.at(0.0, &mut closed);
        let gap = largest(&walk.residuals(self.design, &closed));
        if gap > CONVERGED_MM {
            self.close(&walk, &mut closed, MAX_ITERATIONS);
        }
        loops.measure_arm(&closed);
        if gap > CLOSED_MM {
            // Drawn with a gap: it starts where the loops close, if that is sure to be the same
            // pose. If not, there is none the linkage could be followed from.
            let (drawn, first) = (
                loops.place(0.0, start.clone()),
                loops.place(0.0, closed.clone()),
            );
            let sure = drawn
                .zip(first)
                .is_some_and(|(a, b)| b.closed() && loops.sure(&a, &b));
            if !sure {
                return Ok(self.ramp(start));
            }
        }
        let Some(here) = loops.place(0.0, closed) else {
            return Err((0.0, Halt::OutOfWork));
        };
        let (end, unsteady) = loops.follow_from(here)?;
        // Coordinates the loops leave free, and a pose where two ways meet, come out a little
        // different for other jumps. Where the equal ones lead to the same place, they decide.
        if unsteady {
            let even = self.ramp(start);
            if let Some(place) = loops.place(1.0, even.clone()) {
                let same = loops.one_place(&end, &place) || loops.sure(&end, &place);
                if place.closed() && same {
                    return Ok(even);
                }
            }
        }
        Ok(end.q)
    }

    /// The longest arm of the loops, read off their derivatives: a point turns by its distance.
    fn measure_arm(&mut self, q: &[Vec<f64>]) {
        let mut q = q.to_vec();
        let walk = self.at(0.0, &mut q);
        let r = walk.residuals(self.design, &q);
        let jacobian = self.derivatives(&walk, &q, &r);
        let mut arm = self.arm;
        for (column, &(j, c)) in jacobian.column_iter().zip(&self.unknowns) {
            let length = column.norm() * self.scale((j, c));
            if turns(self.design.mech_joints[j].kind, c) && length.is_finite() {
                arm = arm.max(length);
            }
        }
        self.arm = arm;
    }

    /// The jumps from `here` to the end, and whether other jumps would end a little elsewhere.
    fn follow_from(&self, mut here: Place) -> Result<(Place, bool), (f64, Halt)> {
        let mut work = 0;
        let mut halved = false;
        let mut met = false;
        for step in 1..=self.ramp {
            let goal = step as f64 / self.ramp as f64;
            let mut far = goal - here.s;
            let mut iterations = MAX_ITERATIONS;
            while here.s < goal {
                if work > WORK {
                    return Err((here.s, Halt::OutOfWork));
                }
                let s = if here.s + far >= goal {
                    goal
                } else {
                    here.s + far
                };
                let (there, used) = self.solved(here.q.clone(), s, iterations);
                work += used;
                let Some(there) = there else {
                    return Err((here.s, Halt::OutOfWork));
                };
                if self.sure(&here, &there) {
                    here = there;
                    far *= 2.0;
                    continue;
                }
                let apart = self.apart(&here, &there);
                if apart <= STUCK_MM {
                    match self.solved(here.q.clone(), 1.0, MAX_ITERATIONS).0 {
                        Some(end) if end.closed() && self.one_place(&here, &end) => {
                            here = end;
                            met = true;
                            break;
                        }
                        _ => return Err((here.s, self.why_stuck(&here))),
                    }
                }
                halved = true;
                iterations = HALVED_ITERATIONS;
                far = 0.5 * (s - here.s);
            }
        }
        if !here.closed() {
            return Err((1.0, Halt::Ends));
        }
        let unsteady = halved && (here.rank < self.unknowns.len() || met);
        Ok((here, unsteady))
    }

    /// What is there past the pose `here`, which no short jump leads on from: closed poses near
    /// it mean that the linkage can go on, but not which way; none, that it ends there.
    fn why_stuck(&self, here: &Place) -> Halt {
        let past = here.s + PROBE_MM / self.shift(1.0);
        // A joint leaves a dead centre by the root of what its driver moves.
        let root = (2.0 * PROBE_MM * self.arm).sqrt();
        let still = DVector::zeros(self.unknowns.len());
        let mut starts = vec![still];
        for v in here.weak.iter().take(MOST_WEAK) {
            for size in [PROBE_MM, root] {
                starts.extend([v * size, v * -size]);
            }
        }
        for start in starts {
            let mut q = here.q.clone();
            for (&(j, c), d) in self.unknowns.iter().zip(start.iter()) {
                q[j][c] += d / self.scale((j, c));
            }
            match self.solved(q, past, MAX_ITERATIONS).0 {
                Some(there) if self.apart(here, &there) > 4.0 * root => {}
                Some(there) if largest(&there.residuals) > SHOWN_OPEN_MM => {}
                _ => return Halt::TwoWays,
            }
        }
        Halt::Ends
    }
}

/// A direction whose singular value is below this part of the largest one may be the one a
/// linkage leaves a pose in where two ways meet.
const WEAK: f64 = 0.05;
/// The most such directions that are tried.
const MOST_WEAK: usize = 12;
/// A loop is shown to stay open when this much of it is left (mm): well above [`CLOSED_MM`].
const SHOWN_OPEN_MM: f64 = 1e-5;

#[cfg(test)]
mod tests;
