//! FOLLOWING a linkage: the pose at a driver value is the one CONNECTED with the pose the
//! motion starts from, not merely one that closes the loops.
//!
//! A closed loop has several poses at one driver value (a four-bar linkage two: open and
//! crossed), and a solver started far away can land on any of them. The drivers therefore move
//! in jumps, and a jump counts only when it is SURE ([`Leg::sure`]): the loops are closed at both
//! ends and half way, and the derivatives of the loop equations change so little between them
//! that no other pose comes near. Any other jump is halved. This asks nothing about how far a
//! jump may go: a parallelogram takes long ones, a linkage near its flat pose short ones.
//!
//! What stands between the ends and the middle of a jump is concluded from these three places,
//! not shown: they are samples. (That a joint turns little in one jump, [`SURE_TURN`], is what
//! makes them good ones.)
//!
//! Halving ends where the parts hardly move any more ([`STUCK_MM`]); what is there says
//! [`stuck`]. A long way is walked once for all the poses of a sweep ([`Route`]). All work is
//! counted ([`WORK`]).
//!
//! The first attempt is always [`RAMP_STEPS`] equal jumps. Everything is a pure function of the
//! design and the driver values: no pose depends on another one of a sweep.

use nalgebra::{DMatrix, DVector};

use super::*;

mod route;
mod stuck;
mod unsaid;
pub use route::Route;
use stuck::Ended;
pub(crate) use unsaid::unsaid;

/// The first attempt at a motion of the drivers: this many equal jumps.
const RAMP_STEPS: usize = 8;
/// Gauss-Newton / Levenberg-Marquardt iterations per jump of the first attempt.
const MAX_ITERATIONS: usize = 60;
/// The same for a jump that was halved: from a pose close enough to be sure of, a few do.
const HALVED_ITERATIONS: usize = 20;
#[cfg(test)]
thread_local! {
    /// How often [`Leg::felt_by`] ran on this thread.
    static FELT_BY: std::cell::Cell<usize> = const { std::cell::Cell::new(0) };
}
/// The most work one motion of the drivers may take: solver iterations, a look at what they
/// found counting as two. A crank turned half round to within [`STUCK_MM`] of a flat pose takes
/// about 300.
const WORK: usize = 2_500;
/// A loop is closed when no residual is above this (mm).
const CLOSED_MM: f64 = CONVERGED_MM * 1e3;

/// How much the loop equations' derivatives may change along a sure jump, relative to
/// themselves: from 1 on they could vanish on the way, which is where poses meet.
const SURE_CHANGE: f64 = 0.5;
/// The most a joint in a loop may turn in one jump (rad): the derivatives are looked at in the
/// middle and at the end of it, which shows all they do only when they do not come round.
const SURE_TURN: f64 = 1.0;
/// How much of its turning a path may take back within one jump (rad): a bend and its
/// counter-bend look like nothing from the ends.
const SURE_BACK: f64 = 0.1;
/// The step of the differences the derivatives are read from (rad or mm), taken to both sides:
/// their error is its square.
const STEP: f64 = 1e-4;
/// A direction whose singular value is below this part of the largest one is FREE: the loops do
/// not feel it. (Every coordinate counted by its own column, so that a long bar hides no short
/// one.) A gap this small over the length of a machine is no gap.
const FREE: f64 = 1e-8;

/// A jump this short (mm) that is still not sure is not halved again: two poses of the linkage
/// come closer to each other than the parts are made.
const STUCK_MM: f64 = 1e-3;
/// Poses this near to each other (mm) are one place: a motion may end in a pose where two ways
/// meet (a toggle pushed to its dead centre). Well above [`STUCK_MM`]: close to such a pose a
/// jump is only sure when it is several times shorter than the way left.
const ONE_PLACE_MM: f64 = 2e-2;
/// Why a linkage could not be followed to a driver value.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Halt {
    /// No closed pose was found at that driver value: a failure of the design.
    Ends,
    /// Two ways lead on from there and nothing in the design says which one it takes.
    TwoWays,
    /// The loops do close at that driver value, but the linkage was not followed to that pose:
    /// its way ends before it, or runs through a place too narrow to tell.
    NotShown,
    /// The loops close at that driver value only with a joint out of its range
    /// ([`Stop::beyond`]): a failure of the design.
    OutOfRange,
    /// The bound on the work was reached first.
    OutOfWork,
}

/// Where following a linkage stopped, and why.
#[derive(Clone, Debug, PartialEq)]
pub struct Stop {
    pub why: Halt,
    /// The values of the overridden coordinates there; on the way to the built pose those of the
    /// joints with an `at` that drive the loops it stopped in.
    pub at: Vec<CoordOverride>,
    /// The joints out of their range where the loops close, and what they reach.
    pub beyond: Vec<(usize, f64)>,
}

/// The equations of one motion of the drivers from `from` to `to`; `s` in `0..=1` is how far.
pub(super) struct Leg<'a> {
    design: &'a Design,
    walk: FastWalk,
    /// Which coordinates are drivers (or follow one).
    fixed: Vec<Vec<bool>>,
    from: Vec<Vec<f64>>,
    to: Vec<Vec<f64>>,
    unknowns: Vec<(usize, usize)>,
    reach: Vec<CoordinateReach>,
    /// What a radian of each mechanism joint counts in mm: its own arm ([`Leg::measure_arms`]).
    arms: Vec<f64>,
    ramp: usize,
}

/// A solved pose with what the loop equations look like around it.
#[derive(Clone)]
struct Place {
    s: f64,
    q: Vec<Vec<f64>>,
    residuals: Vec<f64>,
    stand: Stand,
    /// The derivatives by the unknowns.
    jacobian: DMatrix<f64>,
    inverse: DMatrix<f64>,
    /// What each unknown counts among the others: the length of its column.
    columns: DVector<f64>,
    /// The directions the loops feel little or not at all, the least first, 1 mm long.
    weak: Vec<DVector<f64>>,
    /// How many directions the loops do feel.
    rank: usize,
}

type Rot = [[f64; 3]; 3];

/// How the parts stand in a pose, and the frames the rows of the cuts are read in: which rows a
/// frame has, and from which one on.
#[derive(Clone)]
struct Stand {
    parts: Vec<Option<Rot>>,
    cuts: Vec<(Rot, ConnectorKind, usize)>,
}

impl Stand {
    /// `rows` read in the pose `now` as part `on` sees them, as they read in this one. Where long
    /// bars turn together all the rows turn with them, which says nothing about how the loop
    /// closes: seen from one of these bars they stand still.
    fn sees(&self, now: &Stand, on: usize, mut rows: DMatrix<f64>) -> DMatrix<f64> {
        let part = |stand: &Stand| stand.parts.get(on).copied().flatten();
        let (Some(was), Some(is)) = (part(self), part(now)) else {
            return rows;
        };
        // The rows of `rot` in the frame of the part.
        let seen = |part: &Rot, rot: &Rot, i: usize, k: usize| -> f64 {
            (0..3).map(|x| part[x][i] * rot[x][k]).sum()
        };
        for ((then, ..), (cut, kind, first)) in self.cuts.iter().zip(&now.cuts) {
            let turn = |i: usize, k: usize| -> f64 {
                (0..3)
                    .map(|x| seen(&was, then, x, i) * seen(&is, cut, x, k))
                    .sum()
            };
            for (row, axes) in row_vectors(*kind) {
                let n = axes.len();
                let row = first + row;
                if row + n > rows.nrows() {
                    continue;
                }
                for mut column in rows.column_iter_mut() {
                    let was = [0, 1, 2].map(|k| if k < n { column[row + k] } else { 0.0 });
                    for i in 0..n {
                        column[row + i] = (0..n).map(|k| turn(axes[i], axes[k]) * was[k]).sum();
                    }
                }
            }
        }
        rows
    }
}

impl Place {
    fn closed(&self) -> bool {
        largest(&self.residuals) <= CLOSED_MM
    }
}

/// The work that is left.
pub(super) struct Work(usize);

impl Work {
    /// What one pose may take.
    pub(super) fn of_a_pose() -> Work {
        Work(WORK)
    }

    fn spend(&mut self, done: usize) {
        self.0 = self.0.saturating_sub(done);
    }
}

/// Where the jumps of a way ended before the drivers were at their full value.
enum Halted {
    /// No jump from there is sure, however short.
    Stuck(Box<Place>),
    /// The work was used up.
    Spent(f64),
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
    kind.angular(c)
}

impl<'a> Leg<'a> {
    /// The motion from the pose `from` with the drivers at `to` in the end.
    pub(super) fn new(
        design: &'a Design,
        walk: &FastWalk,
        mut fixed: Vec<Vec<bool>>,
        mut from: Vec<Vec<f64>>,
        mut to: Vec<Vec<f64>>,
    ) -> Leg<'a> {
        let mut walk = walk.clone();
        for cut in &mut walk.cuts {
            if let Some(j) = cut.joint {
                for (i, a) in cut.at.iter_mut().enumerate() {
                    *a = (fixed[j][i] && !cut.kind.table().support).then_some(from[j][i]);
                }
            }
        }
        // A follower is set by the train.
        for c in &walk.couplings {
            if let Some(f) = c.follower.get_mut(&mut fixed) {
                *f = true;
            }
            for q in [&mut from, &mut to] {
                if let Some(v) = c.follower.get_mut(q) {
                    *v = 0.0;
                }
            }
        }
        let mut unknowns = walk.coordinate_sources(design);
        unknowns.retain(|&(j, k)| !fixed[j][k]);
        // What each unknown moves, for the Jacobian's columns.
        let reach = unknowns.iter().map(|&(j, _)| walk.reach(j)).collect();
        let still = from == to;
        Leg {
            design,
            walk,
            fixed,
            from,
            to,
            unknowns,
            reach,
            arms: vec![ROT_SCALE_MM; design.mech_joints.len()],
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
        for cut in &mut walk.cuts {
            if let Some(j) = cut.joint {
                for (c, a) in cut.at.iter_mut().enumerate() {
                    if a.is_some() {
                        *a = Some(q[j][c]);
                    }
                }
            }
        }
        walk
    }

    /// The value of coordinate `c` of the driver `j` with the drivers `s` of the way on.
    pub(super) fn driver(&self, j: usize, c: usize, s: f64) -> f64 {
        let of = |q: &[Vec<f64>]| q.get(j).and_then(|q| q.get(c)).copied().unwrap_or(0.0);
        let (from, to) = (of(&self.from), of(&self.to));
        from + (to - from) * s
    }

    fn close(&self, walk: &FastWalk, q: &mut [Vec<f64>], iterations: usize) -> usize {
        if self.unknowns.is_empty() {
            return 0;
        }
        let of = (&self.unknowns[..], &self.reach[..]);
        levenberg_marquardt(self.design, walk, q, of, iterations)
    }

    /// The same motion of the drivers taken in one jump first: for a short one.
    pub(super) fn at_once(mut self) -> Self {
        self.ramp = 1;
        self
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
        walk.couple(self.design, &mut q).is_some()
            && largest(&walk.residuals(self.design, &q)) <= CLOSED_MM
    }

    /// The solution `q` with every driver at its full value.
    pub(super) fn solution(&self, mut q: Vec<Vec<f64>>, stop: Option<Stop>) -> PoseSolution {
        let walk = self.at(1.0, &mut q);
        let r = walk.residuals(self.design, &q);
        let mut residual = largest(&r);
        let mut rank = 0;
        if !self.unknowns.is_empty() && !r.is_empty() {
            let of = (&self.unknowns[..], &self.reach[..]);
            let jac = jacobian(self.design, &walk, &q, of, &r);
            rank = numeric_rank(&jac, r.len(), self.unknowns.len());
        }
        let reachable = walk.couple(self.design, &mut q).is_some();
        for edge in &walk.tree {
            let EdgeMotion::Joint { joint, .. } = edge.motion else {
                continue;
            };
            let table = self.design.mech_joints[joint].kind.table();
            if !table.accepts(&q[joint]) {
                residual = f64::INFINITY;
            }
        }
        let mut placed = None;
        for cut in &walk.cuts {
            let Some(j) = cut.joint else { continue };
            let spec = &self.design.mech_joints[j];
            if cut.at.len() < 2 || spec.kind.table().support {
                continue;
            }
            let p = placed.get_or_insert_with(|| walk.place(self.design, &q));
            if !spec.kind.table().accepts(&q[j]) {
                residual = f64::INFINITY;
                continue;
            }
            let Some(read) = cut.read_all(self.design, j, p, 0.0) else {
                residual = f64::INFINITY;
                continue;
            };
            for (c, (v, x)) in q[j].iter_mut().zip(read).enumerate() {
                if cut.at[c].is_none() {
                    *v = standing_at(spec, c, x);
                }
            }
        }
        PoseSolution {
            coords: q,
            unknowns: self.unknowns.len(),
            equations: r.len(),
            rank,
            residual,
            converged: reachable && residual <= CLOSED_MM,
            stop,
            statics_diagnostic: None,
            neutral: None,
        }
    }

    /// The loops (cuts) that feel joint `joint` turn: one side of the cut is carried along and
    /// the other is not, or not by the same edge.
    fn felt_by(&self, joint: usize) -> Vec<usize> {
        #[cfg(test)]
        FELT_BY.with(|n| n.set(n.get() + 1));
        self.walk.felt_by(joint)
    }

    /// The same motion with nothing but the loops the drivers move, directly or through another
    /// loop. `None`: they move none.
    fn moved_loops(&self) -> Option<Leg<'a>> {
        let mut moved = vec![false; self.walk.cuts.len()];
        for (moved, cut) in moved.iter_mut().zip(&self.walk.cuts) {
            *moved = cut.joint.is_some_and(|j| {
                cut.at
                    .iter()
                    .enumerate()
                    .any(|(c, a)| a.is_some() && self.from[j][c] != self.to[j][c])
            });
        }
        for j in (0..self.from.len()).filter(|&j| self.from[j] != self.to[j]) {
            if self.fixed[j].iter().any(|f| *f) {
                self.felt_by(j).into_iter().for_each(|c| moved[c] = true);
            }
        }
        self.linkage(moved)
    }

    /// The loops that feel each unknown.
    fn felt(&self) -> Vec<Vec<usize>> {
        let felt = |&(j, _): &(usize, usize)| self.felt_by(j);
        self.unknowns.iter().map(felt).collect()
    }

    /// The same motion with nothing but the loops `moved` and those that move with them. `None`:
    /// no unknown moves any of them.
    fn linkage(&self, moved: Vec<bool>) -> Option<Leg<'a>> {
        self.linkage_of(moved, &self.felt())
    }

    /// [`Self::linkage`] with what [`Self::felt`] says, for one who asks for many.
    fn linkage_of(&self, mut moved: Vec<bool>, felt: &[Vec<usize>]) -> Option<Leg<'a>> {
        loop {
            let before = moved.iter().filter(|m| **m).count();
            for felt in felt {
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
            ground: self.walk.ground,
            tree,
            cuts: cuts.iter().map(|&c| self.walk.cuts[c].clone()).collect(),
            couplings: self.walk.couplings.clone(),
            coupling_fault: self.walk.coupling_fault.clone(),
        };
        Some(Leg {
            design: self.design,
            fixed: self.fixed.clone(),
            from: self.from.clone(),
            to: self.to.clone(),
            reach: unknowns.iter().map(|&(j, _)| walk.reach(j)).collect(),
            unknowns,
            walk,
            arms: self.arms.clone(),
            ramp: self.ramp,
        })
    }

    /// What one unit of a coordinate counts in mm.
    fn scale(&self, (j, c): (usize, usize)) -> f64 {
        if turns(self.design.mech_joints[j].kind, c) {
            self.arms[j]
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
        speed * part
    }

    /// The derivatives of the loop equations at `q` by the unknowns.
    fn derivatives(&self, walk: &FastWalk, q: &[Vec<f64>], r: &[f64]) -> DMatrix<f64> {
        let of = (&self.unknowns[..], &self.reach[..]);
        let to = |step| {
            let rows = jacobian_by(self.design, walk, q, of, r, step);
            DMatrix::from_row_slice(r.len(), self.unknowns.len(), &rows)
        };
        0.5 * (to(STEP) + to(-STEP))
    }

    /// How the parts stand at `placed`.
    fn stand(&self, walk: &FastWalk, q: &[Vec<f64>], placed: &[Option<Transform>]) -> Stand {
        let mut rows = Vec::new();
        let frame = |c: &CutEdge| {
            let first = rows.len();
            if !walk.loop_rows(self.design, c, q, placed, &mut rows) {
                return None;
            }
            let a = placed.get(c.member_a).copied()??.compose(&c.f_a);
            let b = placed.get(c.member_b).copied()??.compose(&c.f_b);
            Some((b.compose(&c.error(&a, &b).inverse()).rot, c.kind, first))
        };
        Stand {
            cuts: walk.cuts.iter().filter_map(frame).collect(),
            parts: placed.iter().map(|p| p.map(|p| p.rot)).collect(),
        }
    }

    /// The pose `q` at `s` as it was solved. `None`: numbers no computer can use.
    fn place(&self, s: f64, mut q: Vec<Vec<f64>>) -> Option<Place> {
        let walk = self.at(s, &mut q);
        let residuals = walk.residuals(self.design, &q);
        let jacobian = self.derivatives(&walk, &q, &residuals);
        if residuals.is_empty() || !jacobian.iter().all(|v| v.is_finite()) {
            return None;
        }
        // Rounding in the places of the parts, as the differences see it.
        let placed = walk.place(self.design, &q);
        let far = |t: &Transform| t.trans.iter().fold(0.0, |m: f64, v| m.max(v.abs()));
        let stand = self.stand(&walk, &q, &placed);
        let size = placed.iter().flatten().map(far).fold(1.0, f64::max);
        let rounding = 16.0 * f64::EPSILON * size / STEP;
        let columns = DVector::from_iterator(
            self.unknowns.len(),
            jacobian.column_iter().map(|c| c.norm().max(SHORTEST_ARM)),
        );
        let mut even = jacobian.clone();
        for (mut column, size) in even.column_iter_mut().zip(columns.iter()) {
            column /= *size;
        }
        let parts = even.try_svd(true, true, 5.0 * f64::EPSILON, 1_000)?;
        let (u, v, values) = (parts.u?, parts.v_t?, parts.singular_values);
        let feels = |k: usize| {
            let noise: f64 = (v.row(k).iter().zip(columns.iter()))
                .map(|(v, size)| v.abs() * rounding / size)
                .sum();
            values[k] > values.amax() * FREE + noise
        };
        let mut inverse = DMatrix::zeros(self.unknowns.len(), residuals.len());
        for k in (0..values.len()).filter(|&k| feels(k)) {
            inverse += v.row(k).transpose() * u.column(k).transpose() / values[k];
        }
        for (mut row, size) in inverse.row_iter_mut().zip(columns.iter()) {
            row /= *size;
        }
        let mut order: Vec<usize> = (0..values.len()).collect();
        order.sort_by(|&a, &b| values[a].total_cmp(&values[b]));
        order.retain(|&k| values[k] <= values.amax() * WEAK || k == values.imin());
        let weak = |&k: &usize| {
            let way = v.row(k).transpose().component_div(&columns);
            let units = self.unknowns.iter().map(|&u| self.scale(u));
            let long =
                (way.iter().zip(units)).fold(0.0, |m: f64, (d, unit)| m.max((d * unit).abs()));
            way / long.max(f64::MIN_POSITIVE)
        };
        Some(Place {
            s,
            q,
            residuals,
            stand,
            jacobian,
            inverse,
            weak: order.iter().map(weak).collect(),
            rank: (0..values.len()).filter(|&k| feels(k)).count(),
            columns,
        })
    }

    /// The pose the solver finds from `q` with the drivers at `s`.
    fn solved(
        &self,
        mut q: Vec<Vec<f64>>,
        s: f64,
        iterations: usize,
        work: &mut Work,
    ) -> Option<Place> {
        let walk = self.at(s, &mut q);
        work.spend(self.close(&walk, &mut q, iterations) + 2);
        self.place(s, q)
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

    /// Whether two poses are one place: as near as makes no difference.
    fn one_place(&self, a: &Place, b: &Place) -> bool {
        self.apart(a, b) <= ONE_PLACE_MM
    }

    /// Whether no joint of a loop turns more than [`SURE_TURN`] between the coordinates `a` and
    /// `b`, reached with the drivers at `from` and at `to`.
    fn turns_little(&self, (a, from): (&[Vec<f64>], f64), (b, to): (&[Vec<f64>], f64)) -> bool {
        let little = |j: usize, x: f64, y: f64, c: usize| match self.design.mech_joints[j].kind {
            MechKind::PathRail { rail } => self.design.path_rails.get(rail).is_some_and(|p| {
                let (x, y) = (p.shown(x), p.shown(y));
                let (Some(a), Some(b)) = (p.frame(x), p.frame(y)) else {
                    return false;
                };
                let between = a.inverse().compose(&b).rot;
                let cosine = 0.5 * (between[0][0] + between[1][1] + between[2][2] - 1.0);
                let back = cosine.clamp(-1.0, 1.0).acos() + SURE_BACK;
                let turned = p.frames.0.turning(x, y);
                turned.is_some_and(|t| t <= SURE_TURN && t <= back)
            }),
            kind => !turns(kind, c) || (y - x).abs() <= SURE_TURN,
        };
        let (mut x, mut y) = (a.to_vec(), b.to_vec());
        if self.walk.couple(self.design, &mut x).is_none()
            || self.walk.couple(self.design, &mut y).is_none()
        {
            return false;
        }
        let in_loops = |j: usize| {
            let mut tree = self.walk.tree.iter();
            tree.any(|e| matches!(e.motion, EdgeMotion::Joint { joint, .. } if joint == j))
        };
        let tree = (0..x.len()).all(|j| {
            x[j] == y[j]
                || !in_loops(j)
                || (x[j].iter().zip(&y[j]).enumerate()).all(|(c, (x, y))| little(j, *x, *y, c))
        });
        tree && self.walk.cuts.iter().all(|cut| {
            let Some(j) = cut.joint else {
                return true;
            };
            cut.at.iter().enumerate().all(|(c, a)| {
                a.is_none() || little(j, self.driver(j, c, from), self.driver(j, c, to), c)
            })
        })
    }

    /// A rail closing a tree of prescribed translations has an affine coordinate.
    /// When a single input determines it monotonically, the inverse also covers
    /// a dead centre at the end of the range where the Jacobian loses rank.
    fn inverse_rail(&self, a: &Place, b: &Place) -> bool {
        let ([(j, k)], [cut], [drive]) = (
            self.unknowns.as_slice(),
            self.walk.cuts.as_slice(),
            self.walk.couplings.as_slice(),
        ) else {
            return false;
        };
        let Some((i, m)) = drive.prescribed else {
            return false;
        };
        if m.joint != *j
            || m.component != *k
            || cut.joint != Some(drive.follower.joint)
            || !matches!(
                self.design.mech_joints[drive.follower.joint].kind,
                MechKind::Rail
            )
            || !a.closed()
            || cut.at.iter().any(Option::is_some)
        {
            return false;
        }
        let affine = self.walk.tree.iter().all(|edge| {
            let EdgeMotion::Joint { joint, .. } = edge.motion else {
                return true;
            };
            joint != *j
                && self.fixed[joint].iter().all(|&fixed| fixed)
                && (self.from[joint] == self.to[joint]
                    || matches!(self.design.mech_joints[joint].kind, MechKind::Rail))
        });
        let Some((lo, hi)) = self.design.motion_coordinate(m.slot(self.design)).range else {
            return false;
        };
        let law = &self.design.couples[i].law;
        if !affine
            || !matches!(law, couple::Law::Formula(_))
            || ![a, b].iter().all(|p| (lo..=hi).contains(&p.q[*j][*k]))
            || law.breakpoints(lo, hi).next().is_some()
        {
            return false;
        }
        let tol = CONVERGED_MM / self.scale((*j, *k));
        let Some(all) = law.bounds(lo, hi) else {
            return false;
        };
        let Some(inner) = law.bounds(lo + tol, hi - tol) else {
            return false;
        };
        (all.slope.lo >= 0. && inner.slope.lo > 0.) || (all.slope.hi <= 0. && inner.slope.hi < 0.)
    }

    /// Whether the linkage gets from `a` to `b` without another pose of it coming near.
    ///
    /// Where the derivatives of the loop equations stay close to those in `a` all along the way,
    /// the equations have one solution at most near every point of it (up to the directions the
    /// loops do not feel). The derivatives of a linkage are sines and cosines of its angles, so
    /// over a turn below [`SURE_TURN`] the middle and the ends show how they change.
    ///
    /// The way runs beside the straight line between the two poses, most in its middle, `aside`
    /// by the solver's first step from there. While the derivatives change by no more than half,
    /// each further step is at most half the one before: the pose is less than twice `aside` away,
    /// and it is the only one that near if they do so as far out as that. (Where two ways of a
    /// linkage cross, this is what tells the way on from the one that bends off: the line to a
    /// pose on the other way passes the crossing, and its derivatives are far off.)
    ///
    /// That there IS a pose is another question: loops have more equations than unknowns, and a
    /// gap across everything the unknowns can do changes no derivative (a pin on a circle that
    /// a straight guide cuts twice). So the loops have to close in the middle as well.
    fn sure(&self, a: &Place, b: &Place) -> bool {
        if !(b.closed() && self.turns_little((&a.q, a.s), (&b.q, b.s))) {
            return false;
        }
        if self.inverse_rail(a, b) {
            return true;
        }
        if a.rank != b.rank {
            return false;
        }
        // The part that sees the least change (all of them say the same about the loops).
        let mut parts: Vec<usize> = vec![0];
        parts.extend(self.walk.tree.iter().map(|e| e.child).take(MOST_PARTS));
        parts.into_iter().any(|on| self.sure_seen_from(on, a, b))
    }

    fn sure_seen_from(&self, on: usize, a: &Place, b: &Place) -> bool {
        let change = |base: &Place, stand: &Stand, to: &DMatrix<f64>| {
            let to = base.stand.sees(stand, on, to.clone());
            &base.inverse * (to - &base.jacobian)
        };
        let along = change(a, &b.stand, &b.jacobian);
        let back = change(b, &a.stand, &a.jacobian);
        if !(stretch(&along) <= SURE_CHANGE && stretch(&back) <= SURE_CHANGE) {
            return false;
        }
        let s = 0.5 * (a.s + b.s);
        let mut line = a.q.clone();
        for (x, y) in line.iter_mut().flatten().zip(b.q.iter().flatten()) {
            *x = 0.5 * (*x + y);
        }
        let walk = self.at(s, &mut line);
        // One step of the solver with the derivatives of `a`, `far` times as long as it says.
        let step = |q: &mut [Vec<f64>], far: f64| {
            let r = walk.residuals(self.design, q);
            if r.len() != a.residuals.len() {
                return None;
            }
            let stand = self.stand(&walk, q, &walk.place(self.design, q));
            let rows = DMatrix::from_column_slice(r.len(), 1, &r);
            let by = &a.inverse * a.stand.sees(&stand, on, rows);
            for (&(j, c), d) in self.unknowns.iter().zip(by.iter()) {
                q[j][c] -= far * d;
            }
            Some(largest(&r))
        };
        let mut q = line.clone();
        if step(&mut q, 2.0).is_none() || !self.turns_little((&line, s), (&q, s)) {
            return false;
        }
        let r = walk.residuals(self.design, &q);
        // One unit per coordinate has to do for the middle and the end.
        let stand = self.stand(&walk, &q, &walk.place(self.design, &q));
        let middle = change(a, &stand, &self.derivatives(&walk, &q, &r));
        if stretch(&middle.zip_map(&along, |m, e| m.abs().max(e.abs()))) > SURE_CHANGE {
            return false;
        }
        // (The derivatives being near those of `a`, every step leaves less than half.)
        let mut q = line;
        (0..MIDDLE_STEPS).any(|_| step(&mut q, 1.0).is_some_and(|gap| gap <= CLOSED_MM))
    }

    /// What the way from the pose `start` begins with.
    fn begin(&self, start: &[Vec<f64>], work: &mut Work) -> Begin<'a> {
        let Some(mut loops) = self.moved_loops() else {
            return Begin::Anywhere;
        };
        let mut closed = start.to_vec();
        let walk = self.at(0.0, &mut closed);
        let gap = largest(&walk.residuals(self.design, &closed));
        if gap > CONVERGED_MM {
            work.spend(self.close(&walk, &mut closed, MAX_ITERATIONS));
        }
        loops.arms = loops.measure_arms(&closed);
        let here = loops.place(0.0, closed);
        // Drawn with a gap: it starts where the loops close, if that is sure to be the same
        // pose. If not, there is none the linkage could be followed from.
        let known = |here: &Place| {
            gap <= CLOSED_MM
                || (loops.place(0.0, start.to_vec()))
                    .is_some_and(|drawn| here.closed() && loops.sure(&drawn, here))
        };
        match here {
            Some(here) if known(&here) => Begin::At(Box::new(loops), Box::new(here)),
            _ => Begin::Anywhere,
        }
    }

    /// The drivers in [`RAMP_STEPS`] equal jumps from `start`: `None` when one of them is not
    /// sure.
    pub(super) fn even_jumps(&self, start: &[Vec<f64>], work: &mut Work) -> Option<Vec<Vec<f64>>> {
        let (loops, mut here) = match self.begin(start, work) {
            Begin::At(loops, here) => (loops, *here),
            Begin::Anywhere => return Some(self.ramp(start.to_vec())),
        };
        for step in 1..=self.ramp {
            let s = step as f64 / self.ramp as f64;
            let there = loops.solved(here.q.clone(), s, MAX_ITERATIONS, work)?;
            if !loops.sure(&here, &there) {
                return None;
            }
            here = there;
        }
        Some(here.q)
    }

    /// Follow the linkage from the pose `start` until the drivers are at their full value.
    /// `even`: the pose equal jumps from the built pose end in.
    pub(super) fn follow(
        &self,
        start: &[Vec<f64>],
        work: &mut Work,
        even: &dyn Fn() -> Vec<Vec<f64>>,
    ) -> Result<Vec<Vec<f64>>, NotFollowed> {
        let (loops, here) = match self.begin(start, work) {
            Begin::At(loops, here) => (loops, *here),
            Begin::Anywhere => return Ok(self.ramp(start.to_vec())),
        };
        let (end, unsteady) = match loops.run_on(here, work, &mut |_| {}) {
            Ok(done) => done,
            Err(Ended::Spent(s)) => {
                return Err(NotFollowed {
                    s,
                    why: Halt::OutOfWork,
                    beyond: Vec::new(),
                    parting: Vec::new(),
                })
            }
            Err(Ended::Stuck(here, ways)) => {
                let even = |work: &mut Work| {
                    work.spend(RAMP_STEPS * MAX_ITERATIONS / 4);
                    Some(even()).filter(|q| self.closes(q))
                };
                let parting = loops.parting(&here, &ways);
                let (why, beyond) = loops.why_stuck(&here, ways, even);
                return Err(NotFollowed {
                    s: here.s,
                    why,
                    beyond,
                    parting,
                });
            }
        };
        // Coordinates the loops leave free, and a pose where two ways meet, come out a little
        // different for other jumps. Where the equal ones lead to the same place, they decide.
        if unsteady {
            let even = even();
            if let Some(place) = loops.place(1.0, even.clone()) {
                let same = loops.one_place(&end, &place) || loops.sure(&end, &place);
                if place.closed() && same {
                    return Ok(even);
                }
            }
        }
        Ok(end.q)
    }

    /// What a radian of every joint counts in mm: how far the next joints on the parts it holds
    /// are from it, on the part where they are nearer (either part can be seen as the one that
    /// turns), and [`ROT_SCALE_MM`] at least.
    fn measure_arms(&self, q: &[Vec<f64>]) -> Vec<f64> {
        let placed = self.walk.place(self.design, q);
        let mut body: Vec<usize> = (0..self.walk.n).collect();
        let mut spots: Vec<Spot> = Vec::new();
        for e in &self.walk.tree {
            match &e.motion {
                EdgeMotion::Joint {
                    joint,
                    f_from,
                    f_to,
                    ..
                } => {
                    let sides = [(e.parent, *f_from), (e.child, *f_to)];
                    spots.push((Some(*joint), sides));
                }
                _ => body[e.child] = body[e.parent],
            }
        }
        for c in &self.walk.cuts {
            spots.push((c.joint, [(c.member_a, c.f_a), (c.member_b, c.f_b)]));
        }
        let on = |&(m, frame): &(usize, Transform)| {
            let at = placed.get(m).copied().flatten()?.compose(&frame);
            Some((body[m], at.trans))
        };
        let spots: Vec<_> = (spots.iter())
            .map(|(joint, sides)| (*joint, [on(&sides[0]), on(&sides[1])]))
            .collect();
        let mut arms = vec![ROT_SCALE_MM; self.arms.len()];
        for (k, (joint, sides)) in spots.iter().enumerate() {
            let furthest = |side: &Option<(usize, [f64; 3])>| {
                let Some((body, at)) = side else { return 0.0 };
                let others = spots.iter().enumerate().filter(|(o, _)| *o != k);
                let others = others.flat_map(|(_, (_, sides))| sides.iter().flatten());
                others
                    .filter(|(other, _)| other == body)
                    .map(|(_, p)| (0..3).map(|i| (p[i] - at[i]).powi(2)).sum::<f64>().sqrt())
                    .fold(0.0, f64::max)
            };
            if let Some(arm) = joint.and_then(|j| arms.get_mut(j)) {
                *arm = furthest(&sides[0]).min(furthest(&sides[1])).max(*arm);
            }
        }
        arms
    }

    /// The jumps from `here` to the end, `passed` told every place on the way, and whether other
    /// jumps would end a little elsewhere.
    fn run(
        &self,
        mut here: Place,
        work: &mut Work,
        passed: &mut dyn FnMut(&Place),
    ) -> Result<(Place, bool), Halted> {
        let mut halved = false;
        let mut before: Option<(f64, Vec<Vec<f64>>)> = None;
        for step in 1..=self.ramp {
            let goal = step as f64 / self.ramp as f64;
            let mut far = goal - here.s;
            let mut iterations = MAX_ITERATIONS;
            while here.s < goal {
                let s = if here.s + far >= goal {
                    goal
                } else {
                    here.s + far
                };
                if work.0 == 0 {
                    return Err(Halted::Spent(here.s));
                }
                // Between the equal jumps the solver starts where the last one points to: long bars
                // that turn together would otherwise come round to it in small steps.
                let mut start = here.q.clone();
                if let Some((at, q)) = before.as_ref().filter(|_| halved) {
                    let on = (s - here.s) / (here.s - at);
                    for &(j, c) in &self.unknowns {
                        start[j][c] += on * (here.q[j][c] - q[j][c]);
                    }
                }
                let Some(there) = self.solved(start, s, iterations, work) else {
                    return Err(Halted::Spent(here.s));
                };
                if self.sure(&here, &there) {
                    before = Some((here.s, std::mem::replace(&mut here, there).q));
                    passed(&here);
                    far *= 2.0;
                    continue;
                }
                // (Two ways are one place within [`ONE_PLACE_MM`] of where they meet: what is
                // asked for there is reached on either.)
                // (A motion of the drivers below the gap that counts as closed shows nothing.)
                let still = self.shift(s - here.s) <= CLOSED_MM || s <= here.s;
                if still || self.apart(&here, &there) <= STUCK_MM {
                    let end = self.solved(here.q.clone(), 1.0, MAX_ITERATIONS, work);
                    return match end {
                        Some(end) if end.closed() && self.one_place(&here, &end) => Ok((end, true)),
                        _ => Err(Halted::Stuck(Box::new(here))),
                    };
                }
                halved = true;
                iterations = HALVED_ITERATIONS;
                far = 0.5 * (s - here.s);
            }
        }
        let unsteady = halved && here.rank < self.unknowns.len();
        Ok((here, unsteady))
    }
}

/// Why a leg was not followed to its end ([`Leg::follow`]).
pub(super) struct NotFollowed {
    /// How far the drivers got.
    pub(super) s: f64,
    pub(super) why: Halt,
    /// The joints that are out of their range if that is why.
    pub(super) beyond: Vec<(usize, f64)>,
    /// The joints that stand differently on the ways that lead on from there ([`Leg::parting`]).
    pub(super) parting: Vec<usize>,
}

/// A joint and its frame on each of the two members it holds.
type Spot = (Option<usize>, [(usize, Transform); 2]);

/// Where a way begins.
enum Begin<'a> {
    /// Its loops, and the pose they are closed in.
    At(Box<Leg<'a>>, Box<Place>),
    /// The drivers move no loop, or no pose is known: any solution will do.
    Anywhere,
}

/// The most parts a jump is looked at from.
const MOST_PARTS: usize = 12;
/// The steps the middle of a jump has to close in.
const MIDDLE_STEPS: usize = 40;
/// The least a column of the derivatives counts for (mm): below it there is no arm.
const SHORTEST_ARM: f64 = 1e-3;
/// A direction whose singular value is below this part of the largest one may be the one a
/// linkage leaves a pose in where two ways meet.
const WEAK: f64 = 0.05;

#[cfg(test)]
mod tests;
