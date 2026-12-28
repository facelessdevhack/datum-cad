//! One piece of a way: that the loops close all along it, in one way only, and how near to a
//! straight line between its ends the coordinates stay. The argument is in [`super`].

use super::chain::{Machine, ARM_MM};
use super::number::{dot, up, Num, HALF};
use super::Why;
use nalgebra::DMatrix;

/// A loop counts as closed with every gap below this (mm, turns on [`ARM_MM`]): twice what datum's
/// solver leaves, as it measures the gaps in directions turned a little.
const SOLVED: f64 = 2e-6;
/// The gaps a loop may show and be called closed, as `E0776` has it (mm, rad).
const CLOSED: (f64, f64) = (1e-3, 1e-6);
/// How far past its range a joint counts as inside, as for `E0777`.
const ON_RANGE: f64 = 1e-7;
const NEWTON_STEPS: usize = 12;

/// A solved position.
#[derive(Clone, Debug)]
pub(super) struct Station {
    /// The unknowns, then the way's own coordinate `t`.
    pub(super) z: Vec<f64>,
    /// How far each is at most from the pose in which the loops close.
    pub(super) err: Vec<f64>,
    /// How far from any pose of this branch with the loops closed to [`SOLVED`].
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
    /// The largest gap the equations not solved for can show.
    pub(super) gap: f64,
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

    /// How far the drive gets from end to end, counted in the sense `dir`.
    pub(super) fn gain(&self, dir: f64) -> Num {
        let t = |s: &Station| Num::within(s.t(), s.err.last().copied().unwrap_or(0.0));
        (t(&self.b) - t(&self.a)) * Num::exact(dir)
    }

    /// How much coordinate `i` gains over the piece per `x`.
    pub(super) fn rate(&self, i: usize) -> Num {
        let d = Num::exact(self.b.z[i]) - Num::exact(self.a.z[i]);
        Num::within(d.c, up(d.r + self.bend[i]))
    }
}

/// Why a piece is not proven.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(super) enum Fail {
    /// Nothing is known, a shorter one may do.
    TooLong,
    /// Nothing is known about this alone, a shorter one may do.
    Unsure(Why),
    /// The way there is proven, and that the machine does not get there.
    Shown(Why),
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

/// The start of a way: the pose with all loops closed nearest to `z0`, the only one between the two.
pub(super) fn start(m: &Machine, z0: &[f64]) -> Result<Station, Fail> {
    let first = start_by(m, z0, Some(z0.len() - 1));
    match first {
        Err(Fail::TooLong) => start_by(m, z0, None),
        found => found,
    }
}

fn start_by(m: &Machine, z0: &[f64], by: Option<usize>) -> Result<Station, Fail> {
    let n = z0.len();
    let (z, by) = newton(m, z0.to_vec(), by).ok_or(Fail::TooLong)?;
    let point: Vec<Num> = z.iter().map(|x| Num::exact(*x)).collect();
    let (f, jac) = m.gaps(&point);
    let basis = Basis::of(&jac, m.equations(), n, Some(by)).ok_or(Fail::TooLong)?;
    let base = sizes(basis.solve(|i| f[i]));
    let play = sizes(basis.solve(|_| Num::within(0.0, SOLVED)));
    let far = |j: usize| (z[j] - z0[j]).abs();
    let room: Vec<f64> = (basis.cols.iter().enumerate())
        .map(|(k, &j)| up(2.0 * far(j) + 4.0 * (base[k] + play[k])))
        .collect();
    let mut around = point.clone();
    for (&j, r) in basis.cols.iter().zip(&room) {
        around[j].r = *r;
    }
    let area = Region::over(m, &basis, &around);
    let add: Vec<f64> = base.iter().zip(&play).map(|(b, p)| b + p).collect();
    if !below(&add, &area.lost(&room), &room) || far(by) > 0.0 {
        return Err(Fail::TooLong);
    }
    let (mut err, mut wide) = (vec![0.0; n], vec![0.0; n]);
    let tight = area.solve(&base, &room);
    let loose = area.solve(&add, &room);
    for (k, &j) in basis.cols.iter().enumerate() {
        (err[j], wide[j]) = (tight[k], loose[k]);
    }
    for (i, f) in f.iter().enumerate() {
        let e: f64 = (0..n).map(|j| area.jac[i * n + j].size() * err[j]).sum();
        if Num::within(f.c, up(f.r + e)).size() > allowed(i) {
            let why = Why::Open(m.connector(i).unwrap_or(0));
            return Err(Fail::Shown(why));
        }
    }
    Ok(Station { z, err, play: wide })
}

/// `add + lost < room`, everywhere.
fn below(add: &[f64], lost: &[f64], room: &[f64]) -> bool {
    let mut all = add.iter().zip(lost).zip(room);
    all.all(|((a, l), r)| up(a + l) < *r)
}

/// Prove the piece from `a` to the pose `z` (loops closed as well as can be), numbered by `by`.
/// `ranged`: the undriven joints have to stay in their ranges.
pub(super) fn piece(
    m: &Machine,
    a: &Station,
    z: Vec<f64>,
    by: usize,
    ranged: bool,
) -> Result<Piece, Fail> {
    let n = z.len();
    let mut p = Piece {
        a: a.clone(),
        b: Station {
            z,
            err: vec![0.0; n],
            play: vec![0.0; n],
        },
        by,
        off: vec![0.0; n],
        bend: vec![0.0; n],
        gap: 0.0,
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
    // The gaps the poses may show: what the solver leaves, or what the equations left over show.
    let mut open = (SOLVED, SOLVED);
    for round in 0..6 {
        let play = sizes(basis.solve(|i| {
            let most = if i % 6 < 3 { open.0 } else { open.1 };
            Num::within(0.0, most)
        }));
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
            if round > 2 || part.is_nan() || part >= 8.0 {
                return Err(Fail::TooLong);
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
        let (gap, row) = left_over(m, &p, &basis, &area, [&f0, &f1])?;
        p.gap = gap.0.max(gap.1);
        p.load = 2.0 * part;
        if gap.0 > CLOSED.0 || gap.1 > CLOSED.1 * ARM_MM {
            return Err(Fail::Unsure(Why::Open(m.connector(row).unwrap_or(0))));
        }
        if gap.0 <= open.0 && gap.1 <= open.1 {
            if ranged {
                in_range(m, &p)?;
            }
            return Ok(p);
        }
        open = (open.0.max(2.0 * gap.0), open.1.max(2.0 * gap.1));
    }
    Err(Fail::TooLong)
}

/// The largest gaps (shifts, turns) of the equations that were not solved for, along the piece, and
/// the row of the worst. `Shown` where one is open at the end.
fn left_over(
    m: &Machine,
    p: &Piece,
    basis: &Basis,
    area: &Region,
    [f0, f1]: [&[Num]; 2],
) -> Result<((f64, f64), usize), Fail> {
    let n = p.b.z.len();
    let rates: Vec<Num> = (0..n).map(|j| p.rate(j)).collect();
    let (mut gap, mut worst) = ((0.0_f64, 0.0_f64), (0.0, 0));
    for i in (0..m.equations()).filter(|i| !basis.rows.contains(i)) {
        let at = |f: &Num, err: &[f64]| {
            let e: f64 = (0..n).map(|j| area.jac[i * n + j].size() * err[j]).sum();
            Num::within(f.c, up(f.r + e))
        };
        let any = at(&f1[i], &p.b.play);
        if any.low() > allowed(i) || any.high() < -allowed(i) {
            return Err(Fail::Shown(Why::Open(m.connector(i).unwrap_or(0))));
        }
        let (start, end) = (at(&f0[i], &p.a.err), at(&f1[i], &p.b.err));
        let way = area.row(i, &rates).size() / 2.0;
        let most = up(start.size().max(end.size()) + way);
        let to = if i % 6 < 3 { &mut gap.0 } else { &mut gap.1 };
        *to = to.max(most);
        if most / allowed(i) > worst.0 {
            worst = (most / allowed(i), i);
        }
    }
    Ok((gap, worst.1))
}

/// Whether the undriven joints stay in their ranges. A joint that only goes one way is farthest out
/// at an end, any other at most half its rate farther than there.
fn in_range(m: &Machine, p: &Piece) -> Result<(), Fail> {
    for i in 0..m.size() {
        let Some((joint, (lo, hi))) = m.unknown(i).and_then(|u| Some((u.joint, u.range?))) else {
            continue;
        };
        let (a, b) = (
            Num::within(p.a.z[i], p.a.err[i]),
            Num::within(p.b.z[i], p.b.err[i]),
        );
        let any = Num::within(p.b.z[i], p.b.play[i]);
        if any.low() > hi + ON_RANGE || any.high() < lo - ON_RANGE {
            return Err(Fail::Shown(Why::PastRange(joint)));
        }
        let rate = p.rate(i);
        let one_way = rate.low() >= 0.0 || rate.high() <= 0.0;
        let more = if one_way { 0.0 } else { rate.size() / 2.0 };
        if up(a.high().max(b.high()) + more) > hi + ON_RANGE
            || a.low().min(b.low()) - up(more) < lo - ON_RANGE
        {
            return Err(Fail::Unsure(Why::PastRange(joint)));
        }
    }
    Ok(())
}

/// The first undriven joint that is past its range at `s`.
pub(super) fn past(m: &Machine, s: &Station) -> Option<usize> {
    (0..m.size()).find_map(|i| {
        let u = m.unknown(i)?;
        let (lo, hi) = u.range?;
        let at = Num::within(s.z[i], s.play[i]);
        (at.low() > hi + ON_RANGE || at.high() < lo - ON_RANGE).then_some(u.joint)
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
