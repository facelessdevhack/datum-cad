//! Whether two rigid bodies can ever come apart, whoever of them moves and however.
//!
//! On a way they may share a little volume. A point is in the CORE of a body where a ball of more than that
//! volume round it lies in the body: two cores that meet share too much. So they never do, and what follows
//! is said of the cores alone.
//!
//! - A flat disc in the core of A is `d` wide. A plane through B is cut into pieces by the core of B. The
//!   middle of the disc never lies in a piece that is less than `d` across: a line through the middle, as long
//!   as the disc is wide, would lie in both planes, and would leave the piece through the core of B.
//! - CLOSED IN: nor does it come nearer to the core of B than the ball round it that lies in the core of A. What is
//!   left of the room round it is filled, cell by cell; it is not out where that has an end.
//! - THREADED: B lies on a line that goes through such a piece of a plane through A once, and has a disc on
//!   either end of it that is wider than the piece. No end ever passes the piece, and the line never passes the
//!   core of A round it. So it goes through it for good.
//!
//! What cannot be measured is taken for empty: then nothing is proven.

use crate::collide::{add, cross, dot, scale, sub, unit, MeshInstance};
use std::cell::{Cell, OnceCell};
use std::collections::{BTreeMap, BTreeSet};

type V = [f64; 3];

/// So much more than the volume that a way may share counts: between the poses that are measured it may be more.
const MORE: f64 = 1.5;
/// How often it is asked at most where a point lies: for one question about two bodies, and for all of them.
const ASKED: usize = 250_000;
const ASKED_IN_ALL: usize = 3_000_000;
/// Squares along the longer side of a plane.
const COARSE: usize = 96;
const FINER: usize = 192;
const FINE: usize = 256;
/// Planes along one axis of a body, and cells of the room, at most.
const LEVELS: usize = 8;
const CELLS: usize = 30_000;
/// Directions that the width of a piece is measured in.
const WAYS: usize = 32;

/// Why two bodies never come apart. In mm; what is given of a disc or a ball is the least, of a hole the most.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(in crate::insertion) enum Apart {
    /// A disc of the first body, so wide, stays in the hollow of the second one.
    ClosedIn { disc: f64 },
    /// The second body goes through a hole in the first one, and is so wide on both sides of it.
    Threaded { hole: f64, ends: f64 },
}

/// So far from `a` along `way`.
fn along(a: V, way: V, by: f64) -> V {
    add(a, scale(way, by))
}

/// Three directions at right angles, along the faces of a body.
#[derive(Clone, Copy)]
struct Frame([V; 3]);

impl Frame {
    /// The point with these heights along the three.
    fn at(&self, q: V) -> V {
        std::array::from_fn(|k| (0..3).map(|i| q[i] * self.0[i][k]).sum())
    }

    fn of(&self, p: V) -> V {
        self.0.map(|a| dot(a, p))
    }
}

/// A frame along the faces of a body, its box there, and heights along each axis: each in the middle between two that
/// corners of it are at, and how far those are apart; those with the most room round them first.
struct Grain {
    frame: Frame,
    ends: [V; 2],
    levels: [Vec<(f64, f64)>; 3],
}

/// A plane of a frame: across its axis `axis`, so high.
#[derive(Clone, Copy)]
struct Plane {
    frame: Frame,
    axis: usize,
    level: f64,
}

impl Plane {
    fn sides(&self) -> [usize; 2] {
        [(self.axis + 1) % 3, (self.axis + 2) % 3]
    }

    fn at(&self, [x, y]: [f64; 2]) -> V {
        let mut q = [self.level; 3];
        let [i, j] = self.sides();
        (q[i], q[j]) = (x, y);
        self.frame.at(q)
    }

    fn flat(&self, q: V) -> [f64; 2] {
        self.sides().map(|k| q[k])
    }
}

/// A rectangle in a plane.
type Window = [[f64; 2]; 2];

/// A plane cut into squares: which of them lie in the core of a body, and what the others make up.
struct Cut {
    lo: [f64; 2],
    step: f64,
    n: [usize; 2],
    /// By square: 0 in the core, else the number of its piece.
    piece: Vec<usize>,
    /// By number: how wide the piece is at most, and the box of its squares. (Without an end where it gets to
    /// the edge of the window.)
    pieces: Vec<(f64, [[usize; 2]; 2])>,
}

impl Cut {
    fn middle(&self, i: usize, j: usize) -> [f64; 2] {
        let at = |k: usize, i: usize| self.lo[k] + (i as f64 + 0.5) * self.step;
        [at(0, i), at(1, j)]
    }

    fn wide(&self, square: usize) -> f64 {
        self.pieces[self.piece[square]].0
    }

    /// Whether the span from `lo` to `hi` along side `k` lies in the window.
    fn covers(&self, k: usize, [lo, hi]: [f64; 2]) -> bool {
        self.lo[k] <= lo && hi <= self.lo[k] + self.n[k] as f64 * self.step
    }

    /// The squares that touch the span from `lo` to `hi` along side `k`.
    fn touched(&self, k: usize, [lo, hi]: [f64; 2]) -> std::ops::Range<usize> {
        let at = |x: f64| ((x - self.lo[k]) / self.step).floor();
        let from = (at(lo - 1e-9 * self.step).max(0.0) as usize).min(self.n[k]);
        let to = ((at(hi + 1e-9 * self.step) + 1.0).max(0.0) as usize).min(self.n[k]);
        from..to
    }

    /// Number the pieces that the squares outside of the core make up, and measure them. (A line that crosses
    /// where four squares meet touches all four.)
    fn measure(&mut self) {
        let [w, h] = self.n;
        const NEW: usize = usize::MAX;
        for first in 0..w * h {
            if self.piece[first] != NEW {
                continue;
            }
            let own = self.pieces.len();
            let (mut todo, mut edge) = (vec![first], Vec::new());
            let (mut lo, mut hi, mut ends) = ([w, h], [0; 2], true);
            self.piece[first] = own;
            while let Some(s) = todo.pop() {
                let (i, j) = (s % w, s / w);
                (lo, hi) = ([lo[0].min(i), lo[1].min(j)], [hi[0].max(i), hi[1].max(j)]);
                if i == 0 || j == 0 || i + 1 == w || j + 1 == h {
                    ends = false;
                }
                let mut inner = true;
                for (there, t) in [
                    (i > 0, s.wrapping_sub(1)),
                    (i + 1 < w, s + 1),
                    (j > 0, s.wrapping_sub(w)),
                    (j + 1 < h, s + w),
                ] {
                    if !there {
                        continue;
                    }
                    match self.piece[t] {
                        NEW => {
                            self.piece[t] = own;
                            todo.push(t);
                        }
                        0 => inner = false,
                        _ => {}
                    }
                }
                if !inner {
                    edge.push(self.middle(i, j));
                }
            }
            let wide = if ends {
                across(&edge, self.step)
            } else {
                f64::INFINITY
            };
            self.pieces.push((wide, [lo, hi]));
        }
    }

    /// The square in the core farthest from what is not, and how wide a disc round its middle lies in the core.
    fn widest_disc(&self) -> Option<([f64; 2], f64)> {
        let [w, h] = self.n;
        // (Steps to the next square outside, straight ones 3 and diagonal ones 4 long: only to choose one.)
        let mut far = vec![0_u32; w * h];
        let near = |far: &[u32], i: usize, j: usize, way: [(isize, isize, u32); 4]| {
            let next = way.into_iter().map(|(x, y, long)| {
                let (x, y) = (i.checked_add_signed(x), j.checked_add_signed(y));
                match (x.filter(|x| *x < w), y.filter(|y| *y < h)) {
                    (Some(x), Some(y)) => far[y * w + x].saturating_add(long),
                    _ => long,
                }
            });
            next.min().unwrap_or(0)
        };
        let before = [(-1, 0, 3), (0, -1, 3), (-1, -1, 4), (1, -1, 4)];
        for j in 0..h {
            for i in 0..w {
                if self.piece[j * w + i] == 0 {
                    far[j * w + i] = near(&far, i, j, before);
                }
            }
        }
        let after = before.map(|(x, y, long)| (-x, -y, long));
        let mut best = (0, 0);
        for j in (0..h).rev() {
            for i in (0..w).rev() {
                let s = j * w + i;
                if self.piece[s] == 0 {
                    far[s] = far[s].min(near(&far, i, j, after));
                    best = best.max((far[s], s));
                }
            }
        }
        (best.0 > 0).then(|| {
            let c = self.middle(best.1 % w, best.1 / w);
            (c, self.disc_round(c))
        })
    }

    /// How wide the widest disc round `c` is that lies in the core.
    fn disc_round(&self, c: [f64; 2]) -> f64 {
        let [w, h] = self.n;
        let edges = [0, 1].map(|k| {
            let far = self.lo[k] + self.n[k] as f64 * self.step;
            (c[k] - self.lo[k]).min(far - c[k])
        });
        let mut least = edges[0].min(edges[1]).max(0.0);
        for (s, _) in self.piece.iter().enumerate().filter(|(_, p)| **p != 0) {
            let m = self.middle(s % w, s / w);
            let off = [0, 1].map(|k| ((m[k] - c[k]).abs() - 0.5 * self.step).max(0.0));
            least = least.min(off[0].hypot(off[1]));
        }
        debug_assert_eq!(self.piece.len(), w * h);
        2.0 * least
    }
}

/// How far apart two points of the squares round these middles are at most.
fn across(middles: &[[f64; 2]], step: f64) -> f64 {
    let ways = (0..WAYS).map(|k| (k as f64 * std::f64::consts::PI / WAYS as f64).sin_cos());
    let wide = ways.map(|(s, c)| {
        let half = 0.5 * step * (s.abs() + c.abs());
        let ends = middles.iter().map(|m| m[0] * c + m[1] * s);
        let ends = ends.fold([f64::MAX, f64::MIN], |e, x| [e[0].min(x), e[1].max(x)]);
        ends[1] - ends[0] + 2.0 * half
    });
    // (The longest line lies up to half a way beside one of these.)
    wide.fold(0.0, f64::max) / (0.5 * std::f64::consts::PI / WAYS as f64).cos()
}

/// How often it was asked where a point lies: for the question that is asked now, and in all.
#[derive(Default)]
pub(super) struct Work {
    now: Cell<usize>,
    all: Cell<usize>,
}

impl Work {
    /// Whether another two bodies may be asked about.
    pub(super) fn is_left(&self) -> bool {
        self.all.get() < ASKED_IN_ALL
    }

    /// Other steps that are taken for the questions, each much less work than where a point lies.
    pub(super) fn spend(&self, steps: usize) {
        self.all.set(self.all.get() + steps);
    }

    #[cfg(test)]
    pub(super) fn spent(&self) -> usize {
        self.all.get()
    }

    /// Whether the question that is asked now was not cut short.
    fn is_enough(&self) -> bool {
        self.now.get() <= ASKED
    }

    fn next_question(&self) {
        self.now.set(0);
    }

    fn take(&self) -> bool {
        self.now.set(self.now.get() + 1);
        self.all.set(self.all.get() + 1);
        self.now.get() <= ASKED
    }
}

/// A rigid body for these questions.
pub(super) struct Body<'a> {
    mesh: MeshInstance,
    corners: Vec<V>,
    /// The core lies so deep (mm) below the surface of the mesh.
    sure: f64,
    work: &'a Work,
    grains: Vec<Grain>,
    /// What was found of it for the first question ([`Body::discs`], [`Body::deepest`]).
    discs: OnceCell<Vec<Disc>>,
    deepest: OnceCell<Option<V>>,
}

/// A flat disc in the core of a body.
#[derive(Clone)]
struct Disc {
    middle: Cell<V>,
    /// At least so wide, and at most `beside` more.
    wide: Cell<f64>,
    beside: Cell<f64>,
    plane: Plane,
}

impl<'a> Body<'a> {
    /// `shared`: the volume (mm³) that it may share with the other one on a way.
    pub(super) fn new(mesh: MeshInstance, shared: f64, work: &'a Work) -> Self {
        let ball = (0.75 * MORE * shared / std::f64::consts::PI).cbrt();
        let triangles = mesh.triangles(&crate::assembly::Transform::IDENTITY);
        let frames = frames(&triangles);
        let mut body = Body {
            sure: ball + mesh.mesh.deviation,
            grains: Vec::new(),
            corners: triangles.into_iter().flatten().collect(),
            work,
            mesh,
            discs: OnceCell::new(),
            deepest: OnceCell::new(),
        };
        let grain = |frame: Frame| Grain {
            frame,
            ends: body.extent(&frame),
            levels: [0, 1, 2].map(|k| body.levels(frame.0[k])),
        };
        body.grains = frames.into_iter().map(grain).collect();
        // (Eight triangles are read in about the time that it takes to ask where a point lies.)
        work.spend(body.corners.len() / 24);
        body
    }

    fn around(&self, p: V) -> Option<(V, f64, bool)> {
        self.work.take().then(|| self.mesh.around(p))?
    }

    /// How far (mm) `p` lies in the core at least; below 0 how far outside of it at least.
    fn core(&self, p: V) -> f64 {
        match self.around(p) {
            Some((_, far, true)) => far - self.sure,
            Some((_, far, false)) => -far - self.sure,
            None => -f64::MIN_POSITIVE,
        }
    }

    /// Whether every point within `reach` of `x` is within `ball` of the core for sure.
    fn is_near(&self, x: V, reach: f64, ball: f64) -> bool {
        let Some((at, far, inside)) = self.around(x) else {
            return false;
        };
        if inside && far >= self.sure && reach - (far - self.sure) <= ball {
            return true;
        }
        if !inside && far + reach + self.sure > ball + 2.0 * self.mesh.mesh.deviation {
            return false;
        }
        let Some(way) = unit(sub(at, x)).map(|w| if inside { w.map(|k| -k) } else { w }) else {
            return false;
        };
        [1.05, 2.0, 4.0].into_iter().any(|deep| {
            let w = along(at, way, deep * self.sure);
            let in_core = self.core(w);
            let off = sub(w, x);
            in_core >= 0.0 && dot(off, off).sqrt() + reach - in_core <= ball
        })
    }

    /// Whether the straight line between two points lies in the core.
    fn holds(&self, a: V, b: V) -> bool {
        let off = sub(b, a);
        let long = dot(off, off).sqrt();
        let mut at = 0.0;
        // (Each step ends where the ball round its start does.)
        for _ in 0..400 {
            let Some(way) = unit(off) else {
                return self.core(a) >= 0.0;
            };
            let deep = self.core(along(a, way, at));
            if deep < 0.0 {
                return false;
            }
            if at >= long {
                return true;
            }
            at = (at + deep.max(0.01 * self.sure)).min(long);
            if deep < 0.01 * self.sure {
                return false;
            }
        }
        false
    }

    /// A point deep in the core.
    fn deepest(&self) -> Option<V> {
        *self.deepest.get_or_init(|| deepest(self))
    }

    /// Its box in a frame.
    fn extent(&self, frame: &Frame) -> [V; 2] {
        let mut ends = [[f64::MAX; 3], [f64::MIN; 3]];
        for q in self.corners.iter().map(|&p| frame.of(p)) {
            for k in 0..3 {
                ends[0][k] = ends[0][k].min(q[k]);
                ends[1][k] = ends[1][k].max(q[k]);
            }
        }
        ends
    }

    /// [`Grain::levels`] along one axis.
    fn levels(&self, axis: V) -> Vec<(f64, f64)> {
        let mut at: Vec<f64> = self.corners.iter().map(|&p| dot(p, axis)).collect();
        at.sort_by(f64::total_cmp);
        let gaps = at.windows(2).map(|w| (0.5 * (w[0] + w[1]), w[1] - w[0]));
        let mut gaps: Vec<(f64, f64)> = gaps.filter(|g| g.1 > 2.0 * self.sure).collect();
        gaps.sort_by(|a, b| b.1.total_cmp(&a.1).then(a.0.total_cmp(&b.0)));
        gaps.truncate(LEVELS);
        gaps
    }

    /// The plane cut within `window` into squares that are small enough for a body as thick there as `gap`.
    fn coarse(&self, plane: Plane, window: Window, gap: f64) -> Cut {
        let long = (window[1][0] - window[0][0]).max(window[1][1] - window[0][1]);
        let step = (0.5 * gap - self.sure).max(1e-3);
        let squares = (long / step).ceil() as usize;
        self.cut(plane, window, squares.clamp(COARSE, FINER))
    }

    /// The plane cut into squares within `window`.
    fn cut(&self, plane: Plane, window: Window, squares: usize) -> Cut {
        let size = [0, 1].map(|k| (window[1][k] - window[0][k]).max(1e-6));
        let step = size[0].max(size[1]) / squares as f64;
        // (One more on each side.)
        let n = size.map(|s| (s / step).ceil() as usize + 2);
        let mut cut = Cut {
            lo: [0, 1].map(|k| window[0][k] - step),
            step,
            n,
            piece: vec![usize::MAX; n[0] * n[1]],
            pieces: vec![(0.0, [[0; 2]; 2])],
        };
        let mut todo = vec![[0, n[0], 0, n[1]]];
        while let Some([i0, i1, j0, j1]) = todo.pop() {
            let (w, h) = (i1 - i0, j1 - j0);
            let middle = [(0, i0 + i1), (1, j0 + j1)];
            let middle = middle.map(|(k, twice)| cut.lo[k] + 0.5 * twice as f64 * step);
            let reach = 0.5 * step * (w as f64).hypot(h as f64);
            let deep = self.core(plane.at(middle));
            if deep >= reach {
                for j in j0..j1 {
                    cut.piece[j * n[0] + i0..j * n[0] + i1].fill(0);
                }
            } else if deep > -reach && w.max(h) > 1 {
                match w >= h {
                    true => todo.extend([[i0, i0 + w / 2, j0, j1], [i0 + w / 2, i1, j0, j1]]),
                    false => todo.extend([[i0, i1, j0, j0 + h / 2], [i0, i1, j0 + h / 2, j1]]),
                }
            }
        }
        cut.measure();
        cut
    }

    /// The cut again, finer, round the piece `of` it: how wide that is at most.
    fn finer(&self, plane: Plane, cut: &Cut, of: usize) -> f64 {
        let (wide, [lo, hi]) = cut.pieces[of];
        if !wide.is_finite() {
            return wide;
        }
        let edge = |at: [usize; 2], off: f64| {
            let m = cut.middle(at[0], at[1]);
            m.map(|x| x + off * cut.step)
        };
        let fine = self.cut(plane, [edge(lo, -2.5), edge(hi, 2.5)], FINE);
        let mut widest: f64 = 0.0;
        for s in (0..fine.piece.len()).filter(|&s| fine.piece[s] != 0) {
            let m = fine.middle(s % fine.n[0], s / fine.n[0]);
            let half = 0.5 * fine.step;
            let near = [0, 1].map(|k| cut.touched(k, [m[k] - half, m[k] + half]));
            let [mut i, j] = near;
            if i.any(|i| j.clone().any(|j| cut.piece[j * cut.n[0] + i] == of)) {
                widest = widest.max(fine.wide(s));
            }
        }
        widest.min(wide)
    }

    /// The widest disc in each of its planes.
    fn discs(&self) -> &[Disc] {
        self.discs.get_or_init(|| self.look_for_discs())
    }

    fn look_for_discs(&self) -> Vec<Disc> {
        let mut out = Vec::new();
        for grain in &self.grains {
            for axis in 0..3 {
                for &(level, gap) in &grain.levels[axis] {
                    let plane = Plane {
                        frame: grain.frame,
                        axis,
                        level,
                    };
                    let window = grain.ends.map(|e| plane.flat(e));
                    let coarse = self.coarse(plane, window, gap);
                    let Some((c, wide)) = coarse.widest_disc() else {
                        continue;
                    };
                    out.push(Disc {
                        middle: Cell::new(plane.at(c)),
                        wide: Cell::new(wide),
                        beside: Cell::new(6.0 * coarse.step),
                        plane,
                    });
                }
            }
        }
        // (The widest first.)
        out.sort_by(|a, b| b.wide.get().total_cmp(&a.wide.get()));
        out
    }

    /// How wide one of its discs is, looked at closer.
    fn wide(&self, disc: &Disc) -> f64 {
        if disc.beside.get() > 0.0 && self.work.is_enough() {
            let c = disc.plane.flat(disc.plane.frame.of(disc.middle.get()));
            let half = 0.5 * disc.wide.get() + disc.beside.get();
            let round = [-half, half].map(|off| c.map(|x| x + off));
            let fine = self.cut(disc.plane, round, FINE).widest_disc();
            if let Some((c, wide)) = fine.filter(|(_, wide)| *wide > disc.wide.get()) {
                disc.middle.set(disc.plane.at(c));
                disc.wide.set(wide);
            }
            // (Cut short, it is looked at again for the next question.)
            if self.work.is_enough() {
                disc.beside.set(0.0);
            }
        }
        disc.wide.get()
    }
}

/// The frames along the faces of a body: the world's, and up to two of its largest flat faces.
fn frames(triangles: &[[V; 3]]) -> Vec<Frame> {
    let mut sides: Vec<(V, f64)> = Vec::new();
    let mut whole = 0.0;
    for [a, b, c] in triangles {
        let twice = cross(sub(*b, *a), sub(*c, *a));
        let Some(way) = unit(twice) else { continue };
        let area = 0.5 * dot(twice, twice).sqrt();
        whole += area;
        let known = sides.iter().position(|s| dot(s.0, way).abs() > 1.0 - 1e-9);
        match known {
            Some(i) => sides[i].1 += area,
            // (A round body has more directions than anybody asks for.)
            None if sides.len() < 256 => sides.push((way, area)),
            None => {}
        }
    }
    sides.sort_by(|a, b| b.1.total_cmp(&a.1));
    sides.retain(|s| s.1 > 0.03 * whole);
    let mut out = vec![Frame([[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]])];
    let along_one = |f: &Frame, way: V| f.0.iter().any(|a| dot(*a, way).abs() > 1.0 - 1e-9);
    for &(first, _) in sides.iter().take(6) {
        if out.len() > 2 {
            break;
        }
        if out.iter().any(|f| along_one(f, first)) {
            continue;
        }
        let across = sides.iter().find(|s| dot(s.0, first).abs() < 1e-9);
        let any = if first[0].abs() < 0.6 {
            [1.0, 0.0, 0.0]
        } else {
            [0.0, 1.0, 0.0]
        };
        let second = across.map(|s| s.0).or_else(|| unit(cross(first, any)));
        let Some(second) = second else { continue };
        // (At right angles to the last digit.)
        let Some(third) = unit(cross(first, second)) else {
            continue;
        };
        out.push(Frame([first, cross(third, first), third]));
    }
    out
}

/// Why `a` and `b` never come apart, where that is so; and whether `a` is the first body of it.
pub(super) fn never(a: &Body, b: &Body) -> Option<(bool, Apart)> {
    for (one, other, first) in [(a, b, true), (b, a, false)] {
        a.work.next_question();
        let ball = one.deepest().map(|p| (p, 2.0 * one.core(p)));
        if let Some(why) = ball.and_then(|b| closed_in(one, other, b)) {
            return Some((first, why));
        }
    }
    let discs = [a, b].map(|body| {
        a.work.next_question();
        body.discs()
    });
    for (one, other, first) in [(a, b, true), (b, a, false)] {
        a.work.next_question();
        if let Some(why) = threaded(one, other, discs[usize::from(first)]) {
            return Some((first, why));
        }
    }
    for (one, other, first) in [(a, b, true), (b, a, false)] {
        a.work.next_question();
        let widest = discs[usize::from(!first)].first();
        let widest = widest.map(|d| (one.wide(d), d.middle.get()));
        if let Some(why) = widest.and_then(|(wide, at)| closed_in(one, other, (at, wide))) {
            return Some((first, why));
        }
    }
    None
}

/// `bar` goes through a hole of `ring` that is narrower than two of its `discs`.
fn threaded(ring: &Body, bar: &Body, discs: &[Disc]) -> Option<Apart> {
    let widest = discs.first().map(|d| d.wide.get() + d.beside.get())?;
    for Grain {
        frame,
        ends,
        levels,
    } in &ring.grains
    {
        let [lo, hi] = bar.extent(frame);
        for axis in 0..3 {
            for &(level, gap) in &levels[axis] {
                if level <= lo[axis] || level >= hi[axis] {
                    continue;
                }
                let plane = Plane {
                    frame: *frame,
                    axis,
                    level,
                };
                // (A hole narrower than the widest disc does not get farther from the bar than that.)
                let (least, most) = (plane.flat(ends[0]), plane.flat(ends[1]));
                let (from, to) = (plane.flat(lo), plane.flat(hi));
                let window = [
                    [0, 1].map(|k| least[k].max(from[k] - widest)),
                    [0, 1].map(|k| most[k].min(to[k] + widest)),
                ];
                if (0..2).any(|k| window[1][k] <= window[0][k]) {
                    continue;
                }
                let cut = ring.coarse(plane, window, gap);
                for of in 1..cut.pieces.len() {
                    // (The finer cut makes it narrower by less than this.)
                    if cut.pieces[of].0 >= widest + 6.0 * cut.step {
                        continue;
                    }
                    let Some(through) = bar_in(bar, plane, &cut, of) else {
                        continue;
                    };
                    let hole = ring.finer(plane, &cut, of);
                    let end = |side: f64| {
                        let mut there = discs.iter().filter(|d| {
                            side * (dot(d.middle.get(), frame.0[axis]) - level) > bar.sure
                                && d.wide.get() + d.beside.get() > hole
                                && bar.wide(d) > hole
                                && joined(bar, through, d.middle.get(), frame.0[axis])
                        });
                        there.next().map(|d| d.wide.get())
                    };
                    if let Some((up, down)) = end(1.0).zip(end(-1.0)) {
                        let ends = up.min(down);
                        return Some(Apart::Threaded { hole, ends });
                    }
                }
            }
        }
    }
    None
}

/// The point of the piece `of` a cut that lies deepest in the core of `bar`.
fn bar_in(bar: &Body, plane: Plane, cut: &Cut, of: usize) -> Option<V> {
    let [lo, hi] = cut.pieces[of].1;
    let mut best: Option<(f64, V)> = None;
    let every = |k: usize| ((hi[k] - lo[k]) / 16).max(1);
    for j in (lo[1]..=hi[1]).step_by(every(1)) {
        for i in (lo[0]..=hi[0]).step_by(every(0)) {
            if cut.piece[j * cut.n[0] + i] != of {
                continue;
            }
            let p = plane.at(cut.middle(i, j));
            let deep = bar.core(p);
            if deep > 0.0 && best.is_none_or(|b| deep > b.0) {
                best = Some((deep, p));
            }
        }
    }
    best.map(|b| b.1)
}

/// Whether a line in the core of `bar` leads from `a`, in a plane across `way`, to `b`, and leaves the plane there
/// for good: straight, or straight up first.
fn joined(bar: &Body, a: V, b: V, way: V) -> bool {
    let up = along(a, way, dot(sub(b, a), way));
    bar.holds(a, b) || (bar.holds(a, up) && bar.holds(up, b))
}

/// A disc of `body` (its middle, how wide it is) stays in the hollow of `case`.
fn closed_in(body: &Body, case: &Body, (middle, wide): (V, f64)) -> Option<Apart> {
    let ball = body.core(middle);
    if ball <= 0.0 {
        return None;
    }
    for size in [1.0, 0.5] {
        // (Along its own faces first.)
        for grain in case.grains.iter().rev() {
            if filled(case, grain, (middle, wide), ball, size * ball)? {
                return Some(Apart::ClosedIn { disc: wide });
            }
        }
    }
    None
}

/// A point deep in the core of `body`.
fn deepest(body: &Body) -> Option<V> {
    let world = Frame([[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]]);
    let [lo, hi] = body.extent(&world);
    const N: usize = 7;
    let mut best: Option<(f64, V)> = None;
    for at in 0..N * N * N {
        let i = [at % N, at / N % N, at / N / N];
        let p: V =
            std::array::from_fn(|k| lo[k] + (i[k] as f64 + 0.5) / N as f64 * (hi[k] - lo[k]));
        let deep = body.core(p);
        if deep > 0.0 && best.is_none_or(|b| deep > b.0 + 1e-9) {
            best = Some((deep, p));
        }
    }
    let (mut deep, mut p) = best?;
    let mut step = (0..3).map(|k| hi[k] - lo[k]).fold(0.0, f64::max) / N as f64;
    while step > 0.02 {
        let around =
            (0..6).map(|k| along(p, world.0[k / 2], if k % 2 == 0 { step } else { -step }));
        let next = around
            .map(|q| (body.core(q), q))
            .max_by(|a, b| a.0.total_cmp(&b.0));
        match next.filter(|n| n.0 > deep + 1e-3) {
            Some(n) => (deep, p) = n,
            None => step *= 0.5,
        }
    }
    Some(p)
}

/// Whether the room that the `middle` of a disc can get to has an end, filled with cells of about `size`: a ball of
/// the radius `ball` round it lies in the core of its body. `None`: it does not even lie there now, or there are too
/// many cells.
fn filled(
    case: &Body,
    grain: &Grain,
    (middle, disc): (V, f64),
    ball: f64,
    size: f64,
) -> Option<bool> {
    let (frame, ends) = (grain.frame, grain.ends);
    let start = frame.of(middle);
    let edge = ball + 1e-3;
    if (0..3).any(|k| start[k] <= ends[0][k] || start[k] >= ends[1][k]) {
        return None;
    }
    // The planes between the cells, and which of them are looked at for windows.
    let mut at: [Vec<f64>; 3] = Default::default();
    let mut planes: [BTreeMap<usize, (f64, f64)>; 3] = Default::default();
    for k in 0..3 {
        let mut fixed = grain.levels[k].clone();
        fixed.sort_by(|a, b| a.0.total_cmp(&b.0));
        fixed.push((ends[1][k] + edge, 0.0));
        let mut last = ends[0][k] - edge;
        at[k].push(last);
        for (i, &(next, gap)) in fixed.iter().enumerate() {
            let parts = (((next - last) / size).ceil() as usize).max(1);
            if parts > 2_000 {
                return None;
            }
            let part = |p: usize| last + (next - last) * p as f64 / parts as f64;
            at[k].extend((1..parts).map(part));
            at[k].push(next);
            if i + 1 < fixed.len() {
                planes[k].insert(at[k].len() - 1, (next, gap));
            }
            last = next;
        }
    }
    let n = [0, 1, 2].map(|k| at[k].len() - 1);
    let mut cuts: BTreeMap<(usize, usize), Cut> = BTreeMap::new();
    let mut finer: BTreeMap<(usize, usize, usize), f64> = BTreeMap::new();
    let mut open: BTreeMap<[usize; 3], bool> = BTreeMap::new();
    let mut is_open = |c: [usize; 3]| {
        *open.entry(c).or_insert_with(|| {
            let sides = [0, 1, 2].map(|k| [at[k][c[k]], at[k][c[k] + 1]]);
            let middle = frame.at(sides.map(|s| 0.5 * (s[0] + s[1])));
            let half = sides.map(|s| 0.5 * (s[1] - s[0]));
            !case.is_near(middle, dot(half, half).sqrt(), ball)
        })
    };
    // (On a plane between two cells it is in both.)
    let own = [0, 1, 2].map(|k| {
        let around = |i: &usize| at[k][*i] <= start[k] + 1e-9 && start[k] - 1e-9 <= at[k][i + 1];
        (0..n[k]).filter(around).collect::<Vec<_>>()
    });
    // (The one nearest to the outside next.)
    let out = |c: [usize; 3]| (0..3).map(|k| c[k].min(n[k] - 1 - c[k])).min();
    let mut todo = BTreeSet::new();
    let mut seen = BTreeSet::new();
    for &i in &own[0] {
        for &j in &own[1] {
            for &l in &own[2] {
                if !is_open([i, j, l]) {
                    return None;
                }
                seen.insert([i, j, l]);
                todo.insert((out([i, j, l]), [i, j, l]));
            }
        }
    }
    while let Some((_, c)) = todo.pop_first() {
        if seen.len() > CELLS || !case.work.is_enough() {
            return None;
        }
        if (0..3).any(|k| c[k] == 0 || c[k] + 1 == n[k]) {
            return Some(false);
        }
        for k in 0..3 {
            for up in [false, true] {
                let mut next = c;
                next[k] = if up { c[k] + 1 } else { c[k] - 1 };
                if seen.contains(&next) || !is_open(next) {
                    continue;
                }
                let between = c[k].max(next[k]);
                if let Some(&(level, gap)) = planes[k].get(&between) {
                    let plane = Plane {
                        frame,
                        axis: k,
                        level,
                    };
                    let cut = cuts
                        .entry((k, between))
                        .or_insert_with(|| case.coarse(plane, ends.map(|e| plane.flat(e)), gap));
                    let sides = plane.sides();
                    let spans = sides.map(|s| [at[s][c[s]], at[s][c[s] + 1]]);
                    let [i, j] = [0, 1].map(|s| cut.touched(s, spans[s]));
                    // Through a piece that is as wide as the disc.
                    let mut wide = (0..2).any(|s| !cut.covers(s, spans[s]));
                    for s in j.flat_map(|j| i.clone().map(move |i| (i, j))) {
                        let of = cut.piece[s.1 * cut.n[0] + s.0];
                        if of == 0 || cut.pieces[of].0 < disc {
                            continue;
                        }
                        let found = finer.entry((k, between, of));
                        if *found.or_insert_with(|| case.finer(plane, cut, of)) >= disc {
                            wide = true;
                            break;
                        }
                    }
                    if !wide {
                        continue;
                    }
                }
                seen.insert(next);
                todo.insert((out(next), next));
            }
        }
    }
    Some(true)
}

#[cfg(test)]
mod tests;
