//! One piece of a way: that the loops close all along it, in one way only, and how near to a
//! straight line between its ends the coordinates stay. The argument is in [`super`].

use super::chain::{Machine, ARM_MM, ON_RANGE};
use super::number::{dot, up, Num, HALF};
use super::Why;
use nalgebra::DMatrix;

/// Poses with every gap below this (mm, turns on [`ARM_MM`]) are held, too: twice what datum's
/// solver leaves, as it measures the gaps in directions turned a little.
const SOLVED: f64 = 2e-6;
/// The gaps a loop may show and be called closed, as `E0776` has it (mm, rad).
const CLOSED: (f64, f64) = (1e-3, 1e-6);
const NEWTON_STEPS: usize = 12;
/// How often the box of the first position is made wider.
const WIDER: usize = 3;

/// A solved position.
#[derive(Clone, Debug)]
pub(super) struct Station {
    /// The unknowns, then the way's own coordinate `t`.
    pub(super) z: Vec<f64>,
    /// How far each is at most from the pose in which the loops close.
    pub(super) err: Vec<f64>,
    /// How far from any pose of this branch with the gaps that are let in.
    pub(super) play: Vec<f64>,
}

impl Station {
    pub(super) fn t(&self) -> f64 {
        self.z.last().copied().unwrap_or(0.0)
    }
}

/// The way between two solved positions. With `x` going from 0 at `a` to 1 at `b`, the coordinates
/// are `a.z + x·(b.z − a.z)` to within `off`, and change with `x` by `b.z − a.z` to within `bend`.
#[derive(Clone, Debug)]
pub(super) struct Piece {
    pub(super) a: Station,
    pub(super) b: Station,
    /// The coordinate that numbers the poses: it stays on the straight line.
    pub(super) by: usize,
    pub(super) off: Vec<f64>,
    pub(super) bend: Vec<f64>,
    /// The equations solved for, in order.
    pub(super) rows: Vec<usize>,
    /// How far from the coordinates with `rows` closed those can be that share the gaps among all
    /// equations.
    pub(super) share: Vec<f64>,
    /// How much of what the proof can bear this length takes: it grows with the length.
    pub(super) load: f64,
}

impl Piece {
    /// `b.z − a.z`.
    pub(super) fn chord(&self) -> Vec<Num> {
        let pairs = self.b.z.iter().zip(&self.a.z);
        pairs
            .map(|(b, a)| Num::exact(*b) - Num::exact(*a))
            .collect()
    }

    /// The coordinates half way along the straight line.
    pub(super) fn middle(&self) -> Vec<Num> {
        let pairs = self.a.z.iter().zip(&self.b.z);
        let half = |(a, b): (&f64, &f64)| {
            let r = f64::EPSILON * (a.abs() + b.abs());
            Num::within(a + (b - a) / 2.0, up(r))
        };
        pairs.map(half).collect()
    }

    /// All coordinates on the piece, the place on it counted from its middle.
    pub(super) fn all(&self) -> Vec<Num> {
        let around = self.middle().into_iter().zip(self.chord()).zip(&self.off);
        around
            .map(|((m, d), off)| Num::line(m.c, d.c, up(m.r + d.r + off)))
            .collect()
    }

    /// The same piece from `b` to `a`.
    pub(super) fn reversed(self) -> Piece {
        Piece {
            a: self.b,
            b: self.a,
            ..self
        }
    }

    /// How much coordinate `i` gains over the piece per `x`.
    pub(super) fn rate(&self, i: usize) -> Num {
        let d = Num::exact(self.b.z[i]) - Num::exact(self.a.z[i]);
        Num::within(d.c, up(d.r + self.bend[i]))
    }

    /// How much the drive gains from `a` to `b`.
    pub(super) fn gain(&self) -> Num {
        let t = |s: &Station| Num::within(s.t(), s.err.last().copied().unwrap_or(0.0));
        t(&self.b) - t(&self.a)
    }

    /// The least and the most it has gained since `a` anywhere on the piece, for every pose that is
    /// held.
    pub(super) fn gained(&self) -> (f64, f64) {
        let play = |s: &Station| s.play.last().copied().unwrap_or(0.0);
        let play = up(play(&self.a) + play(&self.b));
        let rate = self.rate(self.a.z.len() - 1);
        (rate.low().min(0.0) - play, rate.high().max(0.0) + play)
    }
}

/// Why a piece is not proven.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(super) enum Fail {
    /// Nothing is known, a shorter one may do.
    TooLong,
    /// Nothing is known about this alone, a shorter one may do.
    Unsure(Why),
    /// The way there is proven, and that the machine does not get there. How far the drive gets
    /// before, at the least and at the most.
    Shown(Why, (f64, f64)),
}

/// Equations and unknowns taken one after the other where the matrix is largest, each column on its
/// own scale, as many as decide each other. Never coordinate `by`.
fn pick(jac: &[Num], m: usize, n: usize, by: Option<usize>) -> (Vec<usize>, Vec<usize>) {
    let size = |j: usize| (0..m).fold(0.0_f64, |s, i| s.max(jac[i * n + j].c.abs()));
    // Below this a coordinate moves no loop.
    let some = |j: usize| Some(size(j)).filter(|s| *s > 1e-9 && Some(j) != by);
    let scale: Vec<Option<f64>> = (0..n).map(some).collect();
    let mut a: Vec<f64> = (0..m * n)
        .map(|k| scale[k % n].map_or(0.0, |s| jac[k].c / s))
        .collect();
    let (mut rows, mut cols) = (Vec::new(), Vec::new());
    for _ in 1..n {
        let (mut best, mut at) = (1e-9, None);
        for i in (0..m).filter(|i| !rows.contains(i)) {
            for j in (0..n).filter(|j| !cols.contains(j)) {
                if a[i * n + j].abs() > best {
                    (best, at) = (a[i * n + j].abs(), Some((i, j)));
                }
            }
        }
        let Some((p, q)) = at else { break };
        for i in (0..m).filter(|i| *i != p && !rows.contains(i)) {
            let f = a[i * n + q] / a[p * n + q];
            for j in 0..n {
                a[i * n + j] -= f * a[p * n + j];
            }
        }
        rows.push(p);
        cols.push(q);
    }
    (rows, cols)
}

/// The equations solved for, and the inverse of their matrix.
struct Basis {
    rows: Vec<usize>,
    cols: Vec<usize>,
    /// By unknowns in `cols`, one column for each of `rows`.
    inv: DMatrix<f64>,
    /// The coordinate left over: it numbers the poses.
    by: usize,
}

impl Basis {
    /// `by`: the coordinate to leave over, else the one that is left.
    fn of(jac: &[Num], m: usize, n: usize, by: Option<usize>) -> Option<Basis> {
        let (rows, cols) = pick(jac, m, n, by);
        if cols.len() + 1 < n {
            return None;
        }
        let size = |j: usize| (0..m).fold(0.0_f64, |s, i| s.max(jac[i * n + j].c.abs()));
        let left = (0..n).find(|j| !cols.contains(j))?;
        let k = rows.len();
        // Inverted on the columns' scales, which can lie far apart.
        let square = DMatrix::from_fn(k, k, |i, j| jac[rows[i] * n + cols[j]].c / size(cols[j]));
        let mut inv = if k == 0 {
            square
        } else {
            square.try_inverse()?
        };
        for (j, &col) in cols.iter().enumerate() {
            inv.row_mut(j).scale_mut(1.0 / size(col));
        }
        let whole = inv.iter().all(|x| x.is_finite());
        whole.then_some(Basis {
            rows,
            cols,
            inv,
            by: left,
        })
    }

    /// `inv·v` for a value `v` of each equation.
    fn solve(&self, v: impl Fn(usize) -> Num) -> Vec<Num> {
        let row = |j: usize| {
            let terms = self.rows.iter().enumerate();
            dot(terms.map(|(k, &i)| (Num::exact(self.inv[(j, k)]), v(i))))
        };
        (0..self.cols.len()).map(row).collect()
    }
}

/// The joint positions with all loops closed near `z`, coordinate `by` as it is.
pub(super) fn newton(m: &Machine, mut z: Vec<f64>, by: Option<usize>) -> Option<(Vec<f64>, usize)> {
    let n = z.len();
    let mut left = by;
    let mut last = f64::INFINITY;
    for _ in 0..NEWTON_STEPS {
        let at: Vec<Num> = z.iter().map(|x| Num::exact(*x)).collect();
        let (f, jac) = m.gaps(&at);
        let basis = Basis::of(&jac, m.equations(), n, left)?;
        left = Some(basis.by);
        let step = basis.solve(|i| f[i]);
        let mut worst = 0.0_f64;
        for (&j, d) in basis.cols.iter().zip(&step) {
            z[j] -= d.c;
            worst = worst.max(d.c.abs() / (1.0 + z[j].abs()));
        }
        if worst < 1e-12 || (worst < 1e-9 && worst >= last / 2.0) {
            return Some((z, basis.by));
        }
        if !worst.is_finite() || worst > 1e6 {
            return None;
        }
        last = worst;
    }
    None
}

/// How `z` changes with coordinate `by` where the loops stay closed (a guess), and the coordinate
/// itself if it is not given.
pub(super) fn direction(m: &Machine, z: &[f64], by: Option<usize>) -> Option<(Vec<f64>, usize)> {
    let at: Vec<Num> = z.iter().map(|x| Num::exact(*x)).collect();
    let (_, jac) = m.gaps(&at);
    let n = z.len();
    let basis = Basis::of(&jac, m.equations(), n, by)?;
    let mut out = vec![0.0; n];
    out[basis.by] = 1.0;
    let down = basis.solve(|i| jac[i * n + basis.by]);
    for (&j, d) in basis.cols.iter().zip(down) {
        out[j] = -d.c;
    }
    Some((out, basis.by))
}

/// What holds for every pose with `z` in a box: the matrix there, seen through a basis.
struct Region<'b> {
    basis: &'b Basis,
    jac: Vec<Num>,
    n: usize,
    /// `|1 − inv·matrix|` over the box, by unknowns of the basis.
    loss: Vec<f64>,
}

impl<'b> Region<'b> {
    fn over(m: &Machine, basis: &'b Basis, z: &[Num]) -> Region<'b> {
        let n = z.len();
        let (_, jac) = m.gaps(z);
        let k = basis.cols.len();
        let mut loss = vec![0.0; k * k];
        for (c, &col) in basis.cols.iter().enumerate() {
            for (r, seen) in basis.solve(|i| jac[i * n + col]).into_iter().enumerate() {
                let one = if r == c { Num::ONE } else { Num::ZERO };
                loss[r * k + c] = (one - seen).size();
            }
        }
        Region {
            basis,
            jac,
            n,
            loss,
        }
    }

    fn lost(&self, x: &[f64]) -> Vec<f64> {
        let k = self.basis.cols.len();
        let row = |r: usize| up((0..k).map(|c| self.loss[r * k + c] * x[c]).sum());
        (0..k).map(row).collect()
    }

    /// The largest `x ≤ known` with `x ≤ add + loss·x`, from above.
    fn solve(&self, add: &[f64], known: &[f64]) -> Vec<f64> {
        let lost = self.lost(known);
        // On the scale of `known` the loss is `part < 1`, so `x ≤ known·(add/known)/(1 − part)`.
        let most = |v: &[f64]| (v.iter().zip(known)).fold(0.0_f64, |m, (a, k)| m.max(a / k));
        let (part, share) = (up(most(&lost)), up(most(add)));
        let f = if part < 0.9999 {
            up(share / (1.0 - part)).min(1.0)
        } else {
            1.0
        };
        let mut x: Vec<f64> = known.iter().map(|k| up(k * f)).collect();
        for _ in 0..3 {
            let lost = self.lost(&x);
            for (x, (a, l)) in x.iter_mut().zip(add.iter().zip(&lost)) {
                *x = x.min(up(a + l));
            }
        }
        x
    }

    /// `row·v` for the coordinates `v`.
    fn row(&self, i: usize, v: &[Num]) -> Num {
        dot((0..self.n).map(|j| (self.jac[i * self.n + j], v[j])))
    }
}

fn sizes(v: Vec<Num>) -> Vec<f64> {
    v.into_iter().map(Num::size).collect()
}

/// The gap `row` may show: a shift, or a turn on its arm.
fn allowed(row: usize) -> f64 {
    if row % 6 < 3 {
        CLOSED.0
    } else {
        CLOSED.1 * ARM_MM
    }
}

/// How the gaps of `size`, by rows, compare with what datum calls closed, in the loop that is worst,
/// and its connector where that is more than 1. Datum measures the length of the shift and the turn,
/// which is the length of the three turns. Where a driven joint closes the loop it measures what is
/// off along its way and across it one by one: `shown`, the gaps are the least there are, so there
/// they count half.
fn open(m: &Machine, size: &[f64], shown: bool) -> (f64, Option<usize>) {
    let length = |r: &[f64]| r.iter().map(|x| x * x).sum::<f64>().sqrt();
    let part = |(l, g): (usize, &[f64; 6])| {
        let split = shown && m.connector(6 * l).is_some_and(|c| m.is_driven(c));
        let of = (length(&g[..3]) / allowed(0)).max(length(&g[3..]) / allowed(3));
        of * if split { 0.5 } else { 1.0 }
    };
    let parts = size.as_chunks().0.iter().enumerate().map(part).enumerate();
    let (l, worst) = parts.fold((0, 0.0), |w, p| if p.1 > w.1 { p } else { w });
    (worst, m.connector(6 * l).filter(|_| worst > 1.0))
}

/// The gaps with `f` at a pose of the area, `wide` around it: the most and the least they show.
fn gaps_near(area: &Region, f: &[Num], wide: &[f64]) -> (Vec<f64>, Vec<f64>) {
    let near = |(i, f): (usize, &Num)| {
        let row = area.jac[i * area.n..].iter().zip(wide);
        let e: f64 = row.map(|(j, w)| j.size() * w).sum();
        let v = Num::within(f.c, up(f.r + e));
        (v.size(), v.low().max(-v.high()).max(0.0))
    };
    f.iter().enumerate().map(near).unzip()
}

/// `add + lost < room`, everywhere.
fn below(add: &[f64], lost: &[f64], room: &[f64]) -> bool {
    let mut all = add.iter().zip(lost).zip(room);
    all.all(|((a, l), r)| up(a + l) < *r)
}

/// The start of a way: the pose with all loops closed nearest to `z0`, the only one between the two.
/// Coordinate `by` stays, or one that is picked.
pub(super) fn start(m: &Machine, z0: &[f64], by: Option<usize>) -> Result<Station, Fail> {
    let n = z0.len();
    let (z, by) = newton(m, z0.to_vec(), by).ok_or(Fail::TooLong)?;
    let point: Vec<Num> = z.iter().map(|x| Num::exact(*x)).collect();
    let (f, jac) = m.gaps(&point);
    let basis = Basis::of(&jac, m.equations(), n, Some(by)).ok_or(Fail::TooLong)?;
    let base = sizes(basis.solve(|i| f[i]));
    let far = |j: usize| (z[j] - z0[j]).abs();
    let whole = |v: Vec<f64>| {
        let mut all = vec![0.0; n];
        basis.cols.iter().zip(v).for_each(|(&j, v)| all[j] = v);
        all
    };
    // First with the gaps the solver leaves, then, where a loop is open, with all that count as
    // closed: is it open for each of those?
    let mut doubt = Fail::TooLong;
    for wide in [false, true] {
        let let_in = |i| if wide { allowed(i) } else { SOLVED + m.hidden };
        let play = sizes(basis.solve(|i| Num::within(0.0, let_in(i))));
        let mut room: Vec<f64> = (basis.cols.iter().enumerate())
            .map(|(k, &j)| up(1.05 * far(j) + 4.0 * (base[k] + play[k])))
            .collect();
        let add: Vec<f64> = base.iter().zip(&play).map(|(b, p)| b + p).collect();
        let mut around = point.clone();
        let mut tries = 0;
        let area = loop {
            for (&j, r) in basis.cols.iter().zip(&room) {
                around[j].r = *r;
            }
            let area = Region::over(m, &basis, &around);
            let lost = area.lost(&room);
            if below(&add, &lost, &room) {
                break area;
            }
            tries += 1;
            if tries > WIDER {
                return Err(doubt);
            }
            // A coordinate that hardly moves itself needs room for what the others bend.
            for (r, (a, l)) in room.iter_mut().zip(add.iter().zip(&lost)) {
                *r = r.max(up(1.25 * (a + l)));
            }
        };
        if far(by) > 0.0 {
            return Err(doubt);
        }
        let shown = |c| Fail::Shown(Why::Open(c), (0.0, 0.0));
        match m.turned(&around) {
            Some((c, true)) => return Err(shown(c)),
            Some((c, false)) => return Err(Fail::Unsure(Why::Open(c))),
            None => {}
        }
        let (err, play) = (
            whole(area.solve(&base, &room)),
            whole(area.solve(&add, &room)),
        );
        if wide {
            let c = open(m, &gaps_near(&area, &f, &play).1, true).1;
            return Err(c.map_or(doubt, shown));
        }
        match open(m, &gaps_near(&area, &f, &err).0, false).1 {
            Some(c) => doubt = Fail::Unsure(Why::Open(c)),
            None => return Ok(Station { z, err, play }),
        }
    }
    Err(doubt)
}

/// Prove the piece from `a` to the pose `z` (loops closed as well as can be), numbered by `by`.
pub(super) fn piece(m: &Machine, a: &Station, z: Vec<f64>, by: usize) -> Result<Piece, Fail> {
    let n = z.len();
    let still = vec![0.0; n];
    let mut p = Piece {
        a: a.clone(),
        b: Station {
            z,
            err: still.clone(),
            play: still.clone(),
        },
        by,
        off: still.clone(),
        bend: still.clone(),
        rows: Vec::new(),
        share: still,
        load: 0.0,
    };
    let k = n - 1;
    let chord = p.chord();
    let point = |z: &[f64]| {
        m.gaps(&z.iter().map(|x| Num::exact(*x)).collect::<Vec<_>>())
            .0
    };
    let (f, jac) = m.gaps(&p.all());
    let (f0, f1) = (point(&p.a.z), point(&p.b.z));
    let basis = Basis::of(&jac, m.equations(), n, Some(by)).ok_or(Fail::TooLong)?;
    let seen = |f: &[Num]| sizes(basis.solve(|i| f[i]));
    // Off the loops' closing along the straight line, and at its two ends.
    let (line, base0, base1) = (seen(&f), seen(&f0), seen(&f1));
    // `a` may have been numbered by another coordinate: then it stands this much of the piece's
    // length before or behind the start, and the piece is proven that much longer.
    let more = if a.play[by] > 0.0 {
        up(a.play[by] / chord[by].low().abs().min(chord[by].high().abs()))
    } else {
        0.0
    };
    let known: Vec<f64> = (basis.cols.iter())
        .map(|&j| up(a.play[j] + more * chord[j].size()))
        .collect();
    if more.is_nan() || 0.5 + more > HALF {
        return Err(Fail::TooLong);
    }
    let mut room: Vec<f64> = vec![0.0; k];
    // The gaps the poses may show: what the solver leaves, what the equations left over show, or,
    // where a loop is open, all that counts as closed: is it open at the end for each of those?
    let mut let_in = SOLVED + m.hidden;
    let mut wide: Option<usize> = None;
    let fail = |wide: Option<usize>| wide.map_or(Fail::TooLong, |c| Fail::Unsure(Why::Open(c)));
    for round in 0..8 {
        let most = |i| if wide.is_some() { allowed(i) } else { let_in };
        let play = sizes(basis.solve(|i| Num::within(0.0, most(i))));
        for (k, r) in room.iter_mut().enumerate() {
            let want = 2.0 * line[k] + 4.0 * play[k] + 2.0 * known[k];
            *r = r.max(up(want));
        }
        p.off[by] = up(more * chord[by].size());
        for (&j, r) in basis.cols.iter().zip(&room) {
            p.off[j] = up(r + more * chord[j].size());
        }
        let area = Region::over(m, &basis, &p.all());
        let turn = sizes(basis.solve(|i| area.row(i, &chord)));
        let along: Vec<f64> = (0..k).map(|k| up(line[k] + play[k])).collect();
        let lost = area.lost(&room);
        let part = up((lost.iter().zip(&room)).fold(0.0_f64, |m, (l, r)| m.max(l / r)));
        let fits = below(&along, &lost, &room) && below(&known, &vec![0.0; k], &room);
        if !(fits && part < 0.9) {
            if round > 4 || part.is_nan() || part >= 8.0 {
                return Err(fail(wide));
            }
            // The coordinates lean on each other: more room where the others need it.
            for (r, (a, l)) in room.iter_mut().zip(along.iter().zip(&lost)) {
                *r = r.max(2.0 * (a + l));
            }
            continue;
        }
        let share = (turn.iter().zip(&room)).fold(0.0_f64, |m, (t, r)| m.max(t / r));
        let most: Vec<f64> = (room.iter())
            .map(|r| up(r * up(share) / (1.0 - part)))
            .collect();
        let with = |base: &[f64]| -> Vec<f64> {
            let both = base.iter().zip(&play);
            area.solve(&both.map(|(b, p)| up(b + p)).collect::<Vec<_>>(), &room)
        };
        let (off, bend) = (area.solve(&along, &room), area.solve(&turn, &most));
        let ends = [area.solve(&base0, &room), area.solve(&base1, &room)];
        let plays = [with(&base0), with(&base1)];
        for (k, &j) in basis.cols.iter().enumerate() {
            p.off[j] = up(off[k] + more * chord[j].size());
            p.bend[j] = bend[k];
            (p.a.err[j], p.b.err[j]) = (ends[0][k], ends[1][k]);
            (p.a.play[j], p.b.play[j]) = (plays[0][k], plays[1][k]);
        }
        (p.a.err[by], p.a.play[by]) = (0.0, 0.0);
        p.load = 2.0 * part;
        if let Some(c) = wide {
            let there = open(m, &gaps_near(&area, &f1, &p.b.play).1, true).1;
            let shown = there.map(|c| Fail::Shown(Why::Open(c), p.gained()));
            return Err(shown.unwrap_or(fail(Some(c))));
        }
        let (gaps, ways) = left_over(&p, &basis, &area, [&f0, &f1]);
        let all = up(gaps.iter().map(|g| g * g).sum::<f64>().sqrt());
        wide = open(m, &gaps, false).1;
        // What comes from the length grows with its third power.
        p.load = p.load.max(open(m, &ways, false).0.sqrt().sqrt());
        if wide.is_none() && all <= let_in {
            let shared = sizes(basis.solve(|_| Num::within(0.0, up(all + m.hidden))));
            for (&j, s) in basis.cols.iter().zip(area.solve(&shared, &room)) {
                p.share[j] = s;
            }
            p.rows = basis.rows.clone();
            p.rows.sort_unstable();
            return Ok(p);
        }
        let_in = let_in.max(2.0 * all);
    }
    Err(fail(wide))
}

/// The most the equations that were not solved for show along the piece, by rows, 0 for the others,
/// and how much of it lies between the ends.
/// The rate of one is that of itself less any mix of those solved for, whose rates are 0: with the
/// mix that takes its rates away in the middle of the piece little is left.
fn left_over(
    p: &Piece,
    basis: &Basis,
    area: &Region,
    [f0, f1]: [&[Num]; 2],
) -> (Vec<f64>, Vec<f64>) {
    let rates: Vec<Num> = (0..area.n).map(|j| p.rate(j)).collect();
    let (start, _) = gaps_near(area, f0, &p.a.err);
    let (end, _) = gaps_near(area, f1, &p.b.err);
    let jac = |i: usize, j: usize| area.jac[i * area.n + j];
    let row = |i: usize| {
        let part = |k: usize| {
            let cols = basis.cols.iter().enumerate();
            -cols
                .map(|(r, &j)| jac(i, j).c * basis.inv[(r, k)])
                .sum::<f64>()
        };
        let mix: Vec<Num> = (0..basis.rows.len()).map(|k| Num::exact(part(k))).collect();
        let left = |j: usize| {
            let solved = basis.rows.iter().zip(&mix).map(|(&s, m)| (jac(s, j), *m));
            dot(solved.chain([(jac(i, j), Num::ONE)]))
        };
        let way = dot((0..area.n).map(|j| (left(j), rates[j]))).size() / 2.0;
        (up(start[i].max(end[i]) + way), way)
    };
    let left = |i: usize| {
        if basis.rows.contains(&i) {
            (0.0, 0.0)
        } else {
            row(i)
        }
    };
    (0..f0.len()).map(left).unzip()
}

/// Whether the undriven joints stay in their ranges, also where the gaps are shared. A joint that
/// only goes one way is farthest out at an end, any other at most half its rate farther than there.
pub(super) fn in_range(m: &Machine, p: &Piece) -> Result<(), Fail> {
    if let Some(joint) = past(m, &p.b) {
        return Err(Fail::Shown(Why::PastRange(joint), p.gained()));
    }
    for i in 0..m.size() {
        let Some((joint, (lo, hi))) = m.range(i, p.a.z[i]) else {
            continue;
        };
        let (a, b) = (
            Num::within(p.a.z[i], p.a.err[i]),
            Num::within(p.b.z[i], p.b.err[i]),
        );
        let rate = p.rate(i);
        let one_way = rate.low() >= 0.0 || rate.high() <= 0.0;
        let more = p.share[i] + if one_way { 0.0 } else { rate.size() / 2.0 };
        let (least, most) = (a.low().min(b.low()) - more, a.high().max(b.high()) + more);
        if most > hi + ON_RANGE || least < lo - ON_RANGE {
            return Err(Fail::Unsure(Why::PastRange(joint)));
        }
    }
    Ok(())
}

/// The first undriven joint that is past its range at `s`.
pub(super) fn past(m: &Machine, s: &Station) -> Option<usize> {
    (0..m.size()).find_map(|i| {
        let (joint, (lo, hi)) = m.range(i, s.z[i])?;
        let at = Num::within(s.z[i], s.play[i]);
        (at.low() > hi + ON_RANGE || at.high() < lo - ON_RANGE).then_some(joint)
    })
}

/// A joint no loop decides, also not a little beside the pose `z`: a guess, to name one.
pub(super) fn loose(m: &Machine, z: &[f64]) -> Option<usize> {
    let n = m.size() + 1;
    let beside = |j: usize| {
        let off = 0.05 + 0.03 * (j as f64 * 0.618).fract();
        Num::exact(z.get(j).copied().unwrap_or(0.0) + off)
    };
    let (_, jac) = m.gaps(&(0..n).map(beside).collect::<Vec<_>>());
    let (_, cols) = pick(&jac, m.equations(), n, Some(n - 1));
    let i = (0..m.size()).find(|j| !cols.contains(j))?;
    Some(m.unknown(i)?.joint)
}
