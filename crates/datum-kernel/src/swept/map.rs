//! The candidate curves seen along z, cut into a map of the plane.

use std::collections::{BTreeMap, BTreeSet};
use std::ops::Range;
use std::sync::atomic::{AtomicUsize, Ordering::Relaxed};

use occt_gp::Pnt;
use occt_parallel::work::room;

use super::borders::KNOWN;
use super::locate::between;
use super::locate::PAST_BORDER;
use super::table::WITHIN;
use super::{
    distance, each, Curve, CurvePiece, Grid, PlanarMap, Segment, Step, Stop, Stretches, Sweep, Tag,
    Vec2,
};

/// mm. Right beside a fold a face has two sheets that lie closer together than its mesh can tell, and a search from the mesh
/// misses both. Up to this far from the fold the search starts there.
const BESIDE: f64 = 3e-4;

/// No loop yet.
const NONE: usize = usize::MAX;

pub(super) fn way(a: Vec2, b: Vec2) -> Vec2 {
    [b[0] - a[0], b[1] - a[1]]
}

pub(super) fn cross(a: Vec2, b: Vec2) -> f64 {
    a[0] * b[1] - a[1] * b[0]
}

/// The place of the stretch from `a` to `b` nearest to `p`: which part of the way it is at, and how far from `p`.
pub(super) fn on_stretch(p: Vec2, a: Vec2, b: Vec2) -> (f64, f64) {
    let d = way(a, b);
    let l2 = d[0] * d[0] + d[1] * d[1];
    let w = if l2 > 0. {
        (((p[0] - a[0]) * d[0] + (p[1] - a[1]) * d[1]) / l2).clamp(0., 1.)
    } else {
        0.
    };
    (w, (a[0] + d[0] * w - p[0]).hypot(a[1] + d[1] * w - p[1]))
}

/// [`each`] for short work: a thread takes several at a time, so that handing them out costs little.
pub(super) fn each_short<T: Send>(n: usize, make: impl Fn(usize) -> T + Sync) -> Vec<T> {
    const RUN: usize = 16;
    let runs = each(n.div_ceil(RUN), |r| {
        (r * RUN..n.min((r + 1) * RUN))
            .map(&make)
            .collect::<Vec<T>>()
    });
    runs.into_iter().flatten().collect()
}

/// `make` for all cells of `g`, many at a time.
pub(super) fn each_block<T: Send>(g: &Grid, make: impl Fn(Range<usize>) -> T + Sync) -> Vec<T> {
    const BLOCK: usize = 1024;
    let cells = g.nx * g.ny;
    each(cells.div_ceil(BLOCK), |b| {
        make(b * BLOCK..cells.min((b + 1) * BLOCK))
    })
}

/// Calls `emit` with the cells of `g` that the stretch from `a` to `b` comes within `m` of.
pub(super) fn cells_of(g: &Grid, a: Vec2, b: Vec2, m: f64, emit: &mut dyn FnMut(usize)) {
    let (x0, x1) = (g.cx(a[0].min(b[0]) - m), g.cx(a[0].max(b[0]) + m));
    let (y0, y1) = (g.cy(a[1].min(b[1]) - m), g.cy(a[1].max(b[1]) + m));
    let (d, l) = (way(a, b), distance(a, b));
    let slanted = x1 - x0 > 1 && y1 - y0 > 1;
    for i in x0..=x1 {
        occt_parallel::tick();
        for j in y0..=y1 {
            if slanted {
                let middle = [g.x0 + (i as f64 + 0.5) * g.h, g.y0 + (j as f64 + 0.5) * g.h];
                if cross(way(a, middle), d).abs() / l > g.h * 0.7072 + m {
                    continue;
                }
            }
            emit(j * g.nx + i);
        }
    }
}

/// Whether two stretches are one line as far as they lie beside each other: no end of the one is farther from the other than
/// curves are known, or than the root of `near2`, for they are cut at these ends then. Where they cross says nothing: that
/// is told by the last digits, and with many stretches on one line each of these places would cut all others once more. Two
/// that are only nearly as close do cross somewhere, and beside a face that stands upright it matters where.
fn are_one_line(e: [Vec2; 2], f: [Vec2; 2], near2: f64) -> bool {
    let near2 = near2.min(KNOWN * KNOWN);
    let beside = |p: Vec2, [a, b]: [Vec2; 2]| {
        let (w, off) = on_stretch(p, a, b);
        (w > 0. && w < 1.).then_some(off * off < near2)
    };
    let ends = [(e[0], f), (e[1], f), (f[0], e), (f[1], e)].map(|(p, other)| beside(p, other));
    let count = ends.iter().flatten().count();
    count > 1 && ends.iter().flatten().all(|is_near| *is_near)
}

/// Makes places closer than `eps` one point.
pub(super) struct Snapper {
    eps: f64,
    cells: BTreeMap<(i64, i64), Vec<usize>>,
}

impl Snapper {
    pub fn new(eps: f64) -> Self {
        Snapper {
            eps,
            cells: BTreeMap::new(),
        }
    }
    /// The nearest of `points` if it is closer than `eps`, else a new one at `p`. The points must be those that were made
    /// here.
    pub fn add(&mut self, points: &mut Vec<Vec2>, p: Vec2) -> usize {
        let [a, b] = p.map(|x| (x / self.eps).floor() as i64);
        let (mut best, mut least) = (None, self.eps * self.eps);
        for i in -1..=1 {
            for j in -1..=1 {
                let cell = (a.saturating_add(i), b.saturating_add(j));
                for &v in self.cells.get(&cell).into_iter().flatten() {
                    let d = way(p, points[v]);
                    let d = d[0] * d[0] + d[1] * d[1];
                    if d < least {
                        (best, least) = (Some(v), d);
                    }
                }
            }
        }
        best.unwrap_or_else(|| {
            points.push(p);
            self.cells.entry((a, b)).or_default().push(points.len() - 1);
            points.len() - 1
        })
    }
}

fn mean_length(points: &[Vec2], segments: &[Segment]) -> f64 {
    let all: f64 = segments
        .iter()
        .map(|e| distance(points[e.a], points[e.b]))
        .sum();
    all / segments.len().max(1) as f64
}

/// A stretch of one curve between two points.
type Stretch = ([u32; 2], Tag);

/// So many cuts of all segments still have [`room`], with more the search ends. Where many curves lie on one line each of them
/// is cut at the points of all: 200 plates one over the other, each a little aside of the last, make half as many.
const MOST_CUTS: usize = 1 << 26;

impl Segment {
    fn stretches(&self) -> impl Iterator<Item = Stretch> + '_ {
        let ends = [self.a, self.b].map(|v| v as u32);
        self.tags.iter().map(move |t| (ends, *t))
    }
}

/// The segments of these stretches in order: all between the same two points are one.
fn merge_equal(mut stretches: Vec<Stretch>) -> Vec<Segment> {
    for ([a, b], t) in &mut stretches {
        if a > b {
            std::mem::swap(a, b);
            std::mem::swap(&mut t.t0, &mut t.t1);
        }
    }
    stretches.sort_by_key(|x| x.0);
    let between = stretches.chunk_by(|x, y| x.0 == y.0).map(|same| {
        let mut tags: Vec<Tag> = Vec::with_capacity(same.len());
        for (_, t) in same {
            occt_parallel::ticks(1 + tags.len() / 64);
            if tags.iter().all(|u| u.k != t.k) {
                tags.push(*t);
            }
        }
        let [a, b] = same[0].0.map(|v| v as usize);
        Segment { a, b, tags }
    });
    between.collect()
}

/// Cuts each segment at the points `at` has for it: which part of the way each is at, and which point.
fn divided(segments: Vec<Segment>, at: Vec<Vec<(f64, usize)>>) -> Vec<Stretch> {
    let pieces = |(e, at): (&Segment, &Vec<_>)| e.tags.len() * (at.len() + 1);
    let count: usize = segments.iter().zip(&at).map(pieces).sum();
    occt_parallel::ticks(count / 8);
    let mut all = Vec::with_capacity(count);
    for (e, mut at) in segments.into_iter().zip(at) {
        if at.is_empty() {
            all.extend(e.stretches());
            continue;
        }
        at.sort_by(|x, y| x.0.total_cmp(&y.0).then(x.1.cmp(&y.1)));
        at.dedup_by_key(|x| x.1);
        at.push((1., e.b));
        let (mut from, mut w0) = (e.a, 0.);
        for (w1, to) in at {
            if to != from {
                let ends = [from, to].map(|v| v as u32);
                all.extend(e.tags.iter().map(|t| {
                    let d = t.t1 - t.t0;
                    let (t0, t1) = (t.t0 + d * w0, t.t0 + d * w1);
                    (ends, Tag { k: t.k, t0, t1 })
                }));
                from = to;
            }
            w0 = w1;
        }
    }
    all
}

/// Two segments that cross, and which part of the way of each that is at. The first has the lower number.
struct Cross {
    first: usize,
    w1: f64,
    second: usize,
    w2: f64,
}

/// A segment that passes a point, and which part of its way that is at.
#[derive(Clone, Copy)]
struct Passed {
    segment: u32,
    point: u32,
    w: f64,
}

/// A curve that simply passes a point of the map, at `t`: its two segments there, and which end of each.
struct Pass {
    k: usize,
    t: f64,
    ends: [(usize, usize); 2],
}

/// Two curves that cross at a point of the map, and their parameters where they really do.
struct Met {
    curves: [Pass; 2],
    at: [f64; 2],
}

impl Stretches {
    /// The place nearest to `p`, as its chords say, of each curve that `p` lies beside and that `is_asked` for.
    fn at(&self, p: Vec2, is_asked: impl Fn(usize) -> bool) -> Vec<(usize, f64)> {
        if self.grid.st.is_empty() {
            return Vec::new();
        }
        let mut near: Vec<(usize, f64, f64)> = Vec::new();
        for &i in self.grid.of(self.grid.cell(p[0], p[1])) {
            occt_parallel::tick();
            let f = &self.pieces[i as usize];
            let (w, d) = on_stretch(p, f.a, f.b);
            if d > f.near || !is_asked(f.k) {
                continue;
            }
            let place = (f.k, f.t0 + (f.t1 - f.t0) * w, d);
            match near.iter_mut().find(|n| n.0 == f.k) {
                None => near.push(place),
                Some(n) if d < n.2 => *n = place,
                Some(_) => {}
            }
        }
        near.into_iter().map(|(k, t, _)| (k, t)).collect()
    }
}

impl Sweep {
    /// Leaves a fold its known places alone where cutting it finer makes it run to and fro. Where a grown face is about to
    /// turn inside out, deep in a crease, there can be two folds so close that between its known places the search finds now
    /// one and now the other, and it crosses itself millions of times.
    fn calm_folds(&self, ts: &mut [Vec<f64>], xy: &mut [Vec<Vec2>]) {
        const TURNS: usize = 50;
        for ((k, ts), xy) in self
            .curves
            .iter()
            .zip(ts)
            .zip(xy)
            .filter(|((k, _), _)| k.fold)
        {
            occt_parallel::ticks(xy.len());
            let ways = xy
                .windows(2)
                .map(|p| [p[1][0] - p[0][0], p[1][1] - p[0][1]]);
            let ways: Vec<Vec2> = ways.collect();
            let is_back = |w: &&[Vec2]| w[0][0] * w[1][0] + w[0][1] * w[1][1] < 0.0;
            if ways.windows(2).filter(is_back).count() <= TURNS {
                continue;
            }
            let ends = [xy[0], xy[xy.len() - 1]];
            ts.clone_from(&k.base);
            *xy = ts.iter().map(|&t| self.place(k, t)).collect();
            let last = xy.len() - 1;
            (xy[0], xy[last]) = (ends[0], ends[1]);
        }
    }

    /// Stops if a place is none: the kernel had no point there.
    fn check_places(&self, ts: &[Vec<f64>], xy: &[Vec<Vec2>]) -> Step {
        for (k, xy) in xy.iter().enumerate() {
            if let Some(i) = (xy.iter()).position(|p| !(p[0].is_finite() && p[1].is_finite())) {
                return Err(self.no_point(k, &ts[k], i));
            }
        }
        Ok(())
    }

    /// Curve `k`, cut at `ts`, has no point at place `i` or behind it. Told is one beside it.
    pub(super) fn no_point(&self, k: usize, ts: &[f64], i: usize) -> Stop {
        let mut others: Vec<usize> = (0..ts.len()).collect();
        others.sort_by_key(|j| j.abs_diff(i));
        let mut points = (others.into_iter()).map(|j| self.curve_point(&self.curves[k], ts[j]));
        let known = points.find(|p| p.x().is_finite() && p.y().is_finite() && p.z().is_finite());
        let why = "a curve of the part has no point at one of its places";
        Stop::Wrong(why.into(), None).on_part(known)
    }

    fn begin_of(&self, tag: Tag) -> Pnt {
        self.curve_point(&self.curves[tag.k], tag.t0)
    }

    /// Fills `map`, `v0`, `v1`, `cuts`, `ring`, `junctions`, `folds`, `loose_edges`, `border_grid`, and puts the `gap_folds`
    /// behind the `curves`.
    pub fn arrange(&mut self) -> Step {
        self.cut_rings_alike();
        let n = self.curves.len();
        let cuts = std::mem::take(&mut self.cuts);
        let is_known = |i: usize| cuts.get(i).is_some_and(|cuts| !cuts.is_empty());
        let (mut ts, mut xy): (Vec<_>, Vec<_>) = each_short(n, |i| {
            let k = &self.curves[i];
            if !is_known(i) {
                return self.sample(k);
            }
            let xy = cuts[i].iter().map(|&t| self.place(k, t)).collect();
            (cuts[i].clone(), xy)
        })
        .into_iter()
        .unzip();
        for (k, xy) in self.curves.iter().zip(&mut xy) {
            let [first, last] = k.g.map(|v| [self.ends[v].x(), self.ends[v].y()]);
            xy[0] = first;
            if let Some(end) = xy.last_mut() {
                *end = last;
            }
        }
        self.check_places(&ts, &xy)?;
        // Where the curves were cut before only what is new among them is told apart.
        let known: Vec<bool> = (0..n).map(is_known).collect();
        self.refine(&mut ts, &mut xy, &known)?;
        self.cuts.clone_from(&ts);
        if self.options.folded {
            self.calm_folds(&mut ts, &mut xy);
        }
        if self.options.spread {
            self.spread_tangents(&mut ts, &mut xy)?;
        } else {
            self.join_tangents(&mut ts, &mut xy)?;
        }
        self.check_places(&ts, &xy)?;

        let mut points = Vec::new();
        let mut snapper = Snapper::new(self.options.snap);
        let mut segments = self.lay_chords(&ts, &xy, &mut points, &mut snapper);
        // The distance shrinks from pass to pass, so two close points cannot trade places for ever.
        let near = |pass: i32| self.options.snap * 0.75f64.powi((pass - 2).max(0));
        let mut passes = 0..40;
        let mut last = None;
        if passes.all(|pass| {
            last = self.cut_at_points(&mut points, &mut segments, &mut snapper, near(pass));
            last.is_some()
        }) {
            let why = "the projected outline curves could not be separated";
            let at = last.map(|along| self.begin_of(along));
            return Err(Stop::Wrong(why.into(), None).on_part(at));
        }
        self.map = self.trace_regions(points, segments)?;
        self.settle_places();
        self.settle_crossings();
        self.lay_folds();
        self.lay_loose_edges();
        Ok(())
    }

    fn lay_chords(
        &mut self,
        ts: &[Vec<f64>],
        xy: &[Vec<Vec2>],
        points: &mut Vec<Vec2>,
        snapper: &mut Snapper,
    ) -> Vec<Segment> {
        // The points where edges end come first, then the junctions: others are drawn to them.
        for (k, xy) in self.curves.iter().zip(xy) {
            if !k.fold {
                snapper.add(points, xy[0]);
                snapper.add(points, xy[xy.len() - 1]);
            }
        }
        for z in &mut self.junctions {
            z.v = Some(snapper.add(points, z.p));
        }
        (self.v0, self.v1) = (Vec::with_capacity(xy.len()), Vec::with_capacity(xy.len()));
        let mut segments: Vec<Segment> = Vec::new();
        for (k, (ts, xy)) in ts.iter().zip(xy).enumerate() {
            let (mut a, mut t0) = (snapper.add(points, xy[0]), ts[0]);
            self.v0.push(a);
            self.v1.push(snapper.add(points, xy[xy.len() - 1]));
            for (j, (&t1, &p)) in ts.iter().zip(xy).enumerate().skip(1) {
                occt_parallel::tick();
                let b = snapper.add(points, p);
                if b != a {
                    segments.push(Segment {
                        a,
                        b,
                        tags: vec![Tag { k, t0, t1 }],
                    });
                    (a, t0) = (b, t1);
                } else if j + 1 == xy.len() {
                    if let Some(tag) = segments
                        .last_mut()
                        .map(|e| &mut e.tags[0])
                        .filter(|t| t.k == k)
                    {
                        tag.t1 = t1;
                    }
                }
            }
        }
        merge_equal(segments.iter().flat_map(Segment::stretches).collect())
    }

    /// The places a curve is first cut at: parameters and points of the map.
    pub fn sample(&self, k: &Curve) -> (Vec<f64>, Vec<Vec2>) {
        let mut from = self.place(k, k.ta);
        let mut places = (vec![k.ta], vec![from]);
        for t in k.base.windows(2) {
            let to = self.place(k, t[1]);
            self.halve(k, (t[0], from), (t[1], to), 0, &mut places);
            from = to;
        }
        places
    }
    /// Adds the places after `a` up to `b`, so many that no chord strays far from the curve.
    pub(super) fn halve(
        &self,
        k: &Curve,
        a: (f64, Vec2),
        b: (f64, Vec2),
        depth: usize,
        places: &mut (Vec<f64>, Vec<Vec2>),
    ) {
        let t = self.halfway(k, a.0, b.0);
        let m = (t, self.place(k, t));
        let (chord, to) = (way(a.1, b.1), way(a.1, m.1));
        let l = chord[0].hypot(chord[1]);
        let (aside, over) = if l > 1e-12 {
            let along = (to[0] * chord[0] + to[1] * chord[1]) / l;
            (cross(to, chord).abs() / l, 0f64.max(-along).max(along - l))
        } else {
            (0., to[0].hypot(to[1]))
        };
        let chord = self.options.chord;
        if depth < 16 && (aside > chord || over > chord || l > self.maxlen) {
            self.halve(k, a, m, depth + 1, places);
            self.halve(k, m, b, depth + 1, places);
        } else {
            places.0.push(b.0);
            places.1.push(b.1);
        }
    }

    /// An empty grid over the solid, with cells of size `h` (mm), or larger ones: for `n` things some dozens of cells each
    /// do.
    pub fn grid(&self, mut h: f64, n: usize) -> Grid {
        const MARGIN: f64 = 1.;
        let most = (48. * n as f64).clamp(2e5, 3e7);
        let [x, y] = [0, 1].map(|i| self.hi[i] - self.lo[i] + 2. * MARGIN);
        // (One that is much longer than wide has a row of them at least.)
        while x / h * (y / h) > most || (x / h + 1.) * (y / h + 1.) > 2. * most {
            h *= 1.3;
        }
        Grid {
            x0: self.lo[0] - MARGIN,
            y0: self.lo[1] - MARGIN,
            h,
            nx: (x / h) as usize + 1,
            ny: (y / h) as usize + 1,
            ..Grid::default()
        }
    }
    /// A grid with cells of about `h` (mm), each of `n` stretches in every cell that it comes near. `stretch(i)`: from where
    /// to where, and how near.
    pub(super) fn grid_of(
        &self,
        h: f64,
        n: usize,
        stretch: impl Fn(usize) -> (Vec2, Vec2, f64),
    ) -> Grid {
        let empty = self.grid(h, n);
        let mut g = empty.clone();
        g.build(n, |i, emit| {
            let (a, b, near) = stretch(i);
            cells_of(&empty, a, b, near, emit);
        });
        g
    }

    /// Cuts the segments where they cross, and where they pass a point closer than `near`. If there was anything to cut: the
    /// curve along the first segment that was.
    fn cut_at_points(
        &self,
        points: &mut Vec<Vec2>,
        segments: &mut Vec<Segment>,
        snapper: &mut Snapper,
        near: f64,
    ) -> Option<Tag> {
        let (passed, mut crossings) = self.find_cuts(points, segments, near);
        if passed.iter().all(Vec::is_empty) && crossings.is_empty() {
            return None;
        }
        let mut at = vec![Vec::new(); segments.len()];
        for x in passed.into_iter().flatten() {
            at[x.segment as usize].push((x.w, x.point as usize));
        }
        // In their order along the segments: it says which of two close crossings gives the point.
        crossings.sort_by(|x, y| {
            x.first
                .cmp(&y.first)
                .then(x.w1.total_cmp(&y.w1))
                .then(x.second.cmp(&y.second))
        });
        for x in crossings {
            let (e, f) = (&segments[x.first], &segments[x.second]);
            let (a, d) = (points[e.a], way(points[e.a], points[e.b]));
            let v = snapper.add(points, [a[0] + d[0] * x.w1, a[1] + d[1] * x.w1]);
            if v != e.a && v != e.b {
                at[x.first].push((x.w1, v));
            }
            if v != f.a && v != f.b {
                at[x.second].push((x.w2, v));
            }
        }
        let first = at.iter().position(|at| !at.is_empty())?;
        let along = segments[first].tags[0];
        *segments = merge_equal(divided(std::mem::take(segments), at));
        Some(along)
    }

    /// Where segments pass a point closer than `near`, as several lists, and where they cross.
    fn find_cuts(
        &self,
        points: &[Vec2],
        segments: &[Segment],
        near: f64,
    ) -> (Vec<Vec<Passed>>, Vec<Cross>) {
        let h = (mean_length(points, segments) * 1.5).max(1e-3);
        let g = self.grid_of(h, segments.len(), |i| {
            (
                points[segments[i].a],
                points[segments[i].b],
                self.options.snap,
            )
        });
        let mut used = vec![false; points.len()];
        for e in segments {
            (used[e.a], used[e.b]) = (true, true);
        }
        let mut of_points = self.grid(h, segments.len());
        of_points.build(points.len(), |v, emit| {
            if used[v] {
                emit(g.cell(points[v][0], points[v][1]));
            }
        });

        let near2 = near * near * 0.9999;
        let count = AtomicUsize::new(0);
        let blocks = each_block(&g, |cells| {
            let (mut passed, mut crossings) = (Vec::new(), Vec::new());
            let mut told = 0;
            'cells: for c in cells {
                let here = g.of(c);
                for (x, &i) in here.iter().enumerate() {
                    occt_parallel::ticks(here.len() + of_points.of(c).len() / 8);
                    let found = passed.len() + crossings.len();
                    if found > told && count.fetch_add(found - told, Relaxed) > MOST_CUTS {
                        break 'cells;
                    }
                    told = found;
                    let i = i as usize;
                    let e = &segments[i];
                    let (a, d) = (points[e.a], way(points[e.a], points[e.b]));
                    let l2 = d[0] * d[0] + d[1] * d[1];
                    for &v in of_points.of(c) {
                        let v = v as usize;
                        if v == e.a || v == e.b {
                            continue;
                        }
                        let p = points[v];
                        let w = ((p[0] - a[0]) * d[0] + (p[1] - a[1]) * d[1]) / l2;
                        let off = [a[0] + d[0] * w - p[0], a[1] + d[1] * w - p[1]];
                        if w > 0. && w < 1. && off[0] * off[0] + off[1] * off[1] < near2 {
                            passed.push(Passed {
                                segment: i as u32,
                                point: v as u32,
                                w,
                            });
                        }
                    }
                    for &j in &here[x + 1..] {
                        let j = j as usize;
                        let f = &segments[j];
                        if f.a == e.a || f.a == e.b || f.b == e.a || f.b == e.b {
                            continue;
                        }
                        let (p, q) = (points[f.a], way(points[f.a], points[f.b]));
                        let turn = cross(d, q);
                        if turn == 0. {
                            continue;
                        }
                        let (w, u) = (cross(way(a, p), q) / turn, cross(way(a, p), d) / turn);
                        // Of the cells they share, the one of the crossing has it.
                        if w > 0.
                            && w < 1.
                            && u > 0.
                            && u < 1.
                            && g.cell(a[0] + d[0] * w, a[1] + d[1] * w) == c
                            && !are_one_line([a, points[e.b]], [p, points[f.b]], near2)
                        {
                            crossings.push(if i < j {
                                Cross {
                                    first: i,
                                    w1: w,
                                    second: j,
                                    w2: u,
                                }
                            } else {
                                Cross {
                                    first: j,
                                    w1: u,
                                    second: i,
                                    w2: w,
                                }
                            });
                        }
                    }
                }
            }
            (passed, crossings)
        });
        let (passed, crossings): (Vec<Vec<_>>, Vec<Vec<_>>) = blocks.into_iter().unzip();
        let lists = passed.iter().map(Vec::len);
        let count: usize = lists.chain(crossings.iter().map(Vec::len)).sum();
        // Ends it if there are more, however many of them were found by then.
        room::<Passed>(count);
        (passed, crossings.into_iter().flatten().collect())
    }

    /// The map of these segments: what follows what round the regions, and a place inside each.
    fn trace_regions(&self, points: Vec<Vec2>, segments: Vec<Segment>) -> Step<PlanarMap> {
        let mut map = PlanarMap {
            points,
            segments,
            ..PlanarMap::default()
        };
        order_round_points(&mut map);
        let halves = map.next.len();

        // Per half edge which loop it is on, then per loop its first half edge and twice its area.
        let mut loop_of = vec![NONE; halves];
        let (mut start, mut area) = (Vec::new(), Vec::new());
        for h in 0..halves {
            if loop_of[h] != NONE {
                continue;
            }
            // From one of its own points: a region can be some 1e-8 mm wide, and its area from afar is lost in the numbers.
            // A line that is walked to and fro has none, whatever the sum says.
            let (mut twice, mut all) = (0., 0.);
            let o = map.points[map.tail(h)];
            for g in round(&map, h) {
                loop_of[g] = start.len();
                let [p, q] = [map.tail(g), map.head(g)].map(|v| way(o, map.points[v]));
                let part = cross(p, q);
                twice += part;
                all += part.abs();
            }
            if twice.abs() <= 1e-15 * all {
                twice = 0.;
            }
            start.push(h);
            area.push(twice);
        }

        // A loop that runs counterclockwise is the outer border of a region. Any other one is a hole of the region that lies
        // to the left of its leftmost point.
        let g = self.grid_of(
            (mean_length(&map.points, &map.segments) * 2.).max(1e-3),
            map.segments.len(),
            |i| {
                let e = &map.segments[i];
                (map.points[e.a], map.points[e.b], self.options.snap)
            },
        );
        let beside: Vec<Option<usize>> = (0..start.len())
            .map(|l| {
                let hole = area[l] <= 0.;
                hole.then(|| self.loop_left_of(&map, &g, &loop_of, start[l]))
                    .flatten()
            })
            .collect();
        let mut region = vec![0; start.len()];
        map.loops.push(Vec::new());
        for l in 0..start.len() {
            if area[l] > 0. {
                region[l] = map.loops.len();
                map.loops.push(vec![start[l]]);
            }
        }
        for l in 0..start.len() {
            if area[l] > 0. {
                continue;
            }
            let mut left = beside[l];
            let mut steps = 0;
            while let Some(k) = left.filter(|&k| area[k] <= 0.) {
                occt_parallel::tick();
                steps += 1;
                if steps > start.len() {
                    let stop = "the loops of the projected outline lie in a circle";
                    let p = self.begin_of(map.segments[start[l] / 2].tags[0]);
                    return Err(Stop::Wrong(stop.into(), None).on_part(Some(p)));
                }
                left = beside[k];
            }
            region[l] = left.map_or(0, |k| region[k]);
            map.loops[region[l]].push(start[l]);
        }
        map.region = loop_of.iter().map(|&l| region[l]).collect();

        (map.inside, map.clearance) = each_short(map.loops.len(), |r| match r {
            0 => ([0., 0.], 0.),
            _ => find_inside(&map, r),
        })
        .into_iter()
        .unzip();
        Ok(map)
    }

    /// The loop that lies to the left of the leftmost point of the loop from half edge `h` on, if any.
    fn loop_left_of(
        &self,
        map: &PlanarMap,
        g: &Grid,
        loop_of: &[usize],
        h: usize,
    ) -> Option<usize> {
        let mut leftmost = map.points[map.tail(h)];
        for k in round(map, h) {
            let p = map.points[map.tail(k)];
            if p < leftmost {
                leftmost = p;
            }
        }
        // A hair higher, so that the way to the left passes no point.
        let (x, y) = (
            leftmost[0],
            leftmost[1] + 1e-3 * self.options.snap * 2f64.sqrt(),
        );
        let row = g.cy(y) * g.nx;
        for c in (0..=g.cx(x)).rev() {
            let mut best = None;
            let mut most = -1e300;
            for &e in g.of(row + c) {
                occt_parallel::tick();
                let e = e as usize;
                let (p, r) = (map.points[map.segments[e].a], map.points[map.segments[e].b]);
                if (p[1] <= y) == (r[1] <= y)
                    || loop_of[2 * e] == loop_of[h]
                    || loop_of[2 * e + 1] == loop_of[h]
                {
                    continue;
                }
                let at = p[0] + (y - p[1]) * (r[0] - p[0]) / (r[1] - p[1]);
                if at < x && at > most && at >= g.x0 + c as f64 * g.h - 1e-9 {
                    most = at;
                    best = Some(if r[1] < p[1] { 2 * e } else { 2 * e + 1 });
                }
            }
            if let Some(h) = best {
                return Some(loop_of[h]);
            }
        }
        None
    }

    /// Gives each point of a curve its own nearest parameter. Where a chord was cut, the parameter was divided evenly, and a
    /// curve that stands nearly upright there runs anything but evenly in the map.
    fn settle_places(&mut self) {
        let segments = &self.map.segments;
        let mut to: Vec<Vec<[f64; 2]>> = each_short(segments.len(), |e| {
            let s = &segments[e];
            let settled = |t: &Tag| {
                [(t.t0, s.a), (t.t1, s.b)].map(|(at, v)| self.settled(t.k, at, self.map.points[v]))
            };
            s.tags.iter().map(settled).collect()
        });
        // Each stretch must go on running the way it did.
        let mut stay: BTreeSet<(usize, usize)> = BTreeSet::new(); // curve, point
        loop {
            let before = stay.len();
            for (s, to) in segments.iter().zip(&mut to) {
                occt_parallel::tick();
                for (t, to) in s.tags.iter().zip(to) {
                    if stay.contains(&(t.k, s.a)) {
                        to[0] = t.t0;
                    }
                    if stay.contains(&(t.k, s.b)) {
                        to[1] = t.t1;
                    }
                    let same_way = (to[1] - to[0]) * (t.t1 - t.t0) > 0.;
                    if !same_way && *to != [t.t0, t.t1] {
                        stay.extend([(t.k, s.a), (t.k, s.b)]);
                    }
                }
            }
            if stay.len() == before {
                break;
            }
        }
        for (s, to) in self.map.segments.iter_mut().zip(to) {
            for (t, [t0, t1]) in s.tags.iter_mut().zip(to) {
                (t.t0, t.t1) = (t0, t1);
            }
        }
    }
    /// The parameter of curve `k` nearest to point `p` of the map, if `t` is not that already.
    fn settled(&self, k: usize, t: f64, p: Vec2) -> f64 {
        if t == self.curves[k].ta || t == self.curves[k].tb {
            return t;
        }
        let off = distance(self.curve_xy(k, t), p);
        if off < 2. * self.options.snap {
            return t;
        }
        let at = self.closest(k, t, p);
        if distance(self.curve_xy(k, at), p) < off {
            at
        } else {
            t
        }
    }

    /// Puts the parameters of crossings where the curves really cross: at a flat angle that is far from where their chords
    /// do, a millionth of a mm aside is a thousandth along. What lies beside a curve is asked between its crossings. The map
    /// itself, and so which region is where and how wide, stays as it is.
    fn settle_crossings(&mut self) {
        let found = each_short(self.map.points.len(), |v| {
            let curves = self.passing(v)?;
            let at = self.meet(&curves)?;
            Some(Met { curves, at })
        });
        let mut all: Vec<Met> = found.into_iter().flatten().collect();
        // One after the other, each only as far as the places next to it on its curves allow.
        let segments = &mut self.map.segments;
        for _ in 0..10 {
            let before = all.len();
            all.retain(|x| {
                let mut ends = Vec::with_capacity(4);
                for (c, to) in x.curves.iter().zip(x.at) {
                    ends.extend(c.ends.map(|(e, end)| (e, end, to)));
                }
                let blocked = ends.iter().any(|&(e, end, to)| {
                    let t = &segments[e].tags[0];
                    let (here, next) = if end == 1 { (t.t1, t.t0) } else { (t.t0, t.t1) };
                    (next - to) * (next - here) <= 1e-9 * (next - here) * (next - here)
                });
                if !blocked {
                    for (e, end, to) in ends {
                        let t = &mut segments[e].tags[0];
                        *(if end == 1 { &mut t.t1 } else { &mut t.t0 }) = to;
                    }
                }
                blocked
            });
            if all.len() == before {
                break;
            }
        }
    }
    /// The curves at point `v` of the map, if these are two that simply pass there.
    fn passing(&self, v: usize) -> Option<[Pass; 2]> {
        let &[first, ..] = self.map.out[v].as_slice() else {
            return None;
        };
        if self.map.out[v].len() != 4 {
            return None;
        }
        let k = self.map.segments[first / 2].tags.first()?.k;
        let (mut one, mut other) = (Vec::new(), Vec::new());
        for &h in &self.map.out[v] {
            let [t] = self.map.segments[h / 2].tags[..] else {
                return None;
            };
            let at = if h & 1 == 1 { t.t1 } else { t.t0 };
            (if t.k == k { &mut one } else { &mut other }).push((t.k, at, (h / 2, h & 1)));
        }
        let pass = |ends: &[(usize, f64, (usize, usize))]| match *ends {
            [(k, t, a), (l, u, b)] if k == l && t == u => Some(Pass { k, t, ends: [a, b] }),
            _ => None,
        };
        Some([pass(&one)?, pass(&other)?])
    }
    /// Where two curves have the same place in the map, near where they pass each other.
    fn meet(&self, curves: &[Pass; 2]) -> Option<[f64; 2]> {
        let k = [curves[0].k, curves[1].k];
        let mut t = [curves[0].t, curves[1].t];
        for _ in 0..30 {
            let r = way(self.curve_xy(k[0], t[0]), self.curve_xy(k[1], t[1]));
            if r[0].hypot(r[1]) < 1e-11 {
                return Some(t);
            }
            let (a, b) = (
                self.curve_direction(k[0], t[0]),
                self.curve_direction(k[1], t[1]),
            );
            let turn = cross(b, a);
            if turn.abs() < 1e-300 {
                return None;
            }
            t[0] += cross(b, r) / turn;
            t[1] += cross(a, r) / turn;
            for j in 0..2 {
                t[j] = between(t[j], self.curves[k[j]].ta, self.curves[k[j]].tb);
            }
        }
        None
    }

    /// Fills `border_grid` and `folds`. The `gap_folds` go behind the `curves`: a piece names its curve by the place there.
    fn lay_folds(&mut self) {
        let (points, segments) = (&self.map.points, &self.map.segments);
        let h = (1.5 * mean_length(points, segments)).max(1e-3);
        self.border_grid = self.grid_of(h, segments.len(), |i| {
            (
                points[segments[i].a],
                points[segments[i].b],
                self.options.snap,
            )
        });

        let mut pieces = Vec::new();
        for e in segments {
            for t in e.tags.iter().filter(|t| self.curves[t.k].fold) {
                pieces.push(CurvePiece {
                    k: t.k,
                    t0: t.t0,
                    t1: t.t1,
                    a: points[e.a],
                    b: points[e.b],
                    near: BESIDE,
                });
            }
        }
        // Beside a fold that is never seen there are two sheets, too.
        for (i, k) in self.gap_folds.iter().enumerate() {
            let (t, x) = self.sample(k);
            for (t, x) in t.windows(2).zip(x.windows(2)) {
                let k = self.curves.len() + i;
                pieces.push(CurvePiece {
                    k,
                    t0: t[0],
                    t1: t[1],
                    a: x[0],
                    b: x[1],
                    near: BESIDE,
                });
            }
        }
        self.curves.extend_from_slice(&self.gap_folds);
        self.folds = self.in_grid(pieces);
    }

    fn in_grid(&self, pieces: Vec<CurvePiece>) -> Stretches {
        let all: f64 = pieces.iter().map(|f| distance(f.a, f.b)).sum();
        let h = (1.5 * all / pieces.len().max(1) as f64).max(1e-3);
        let grid = self.grid_of(h, pieces.len(), |i| {
            let f = &pieces[i];
            (f.a, f.b, f.near)
        });
        Stretches { grid, pieces }
    }

    /// Calls `start(face, u, v)` with places on both sheets of every fold beside `p`.
    pub fn beside_folds(
        &self,
        p: Vec2,
        only: Option<usize>,
        start: &mut dyn FnMut(usize, f64, f64),
    ) {
        let is_asked = |k: usize| only.is_none_or(|face| self.curves[k].s[0].face == face);
        for (k, t) in self.folds.at(p, is_asked) {
            let face = self.curves[k].s[0].face;
            let q = self.fold_uv(&self.curves[k], self.closest(k, t, p));
            let d = self.faces[face].d2(q.x(), q.y());
            // The way across the fold, along which the surface stands upright and then turns back.
            let (a, b) = (d.d1u, d.d1v);
            let (na, nb) = (a.x() * a.x() + a.y() * a.y(), b.x() * b.x() + b.y() * b.y());
            let ab = a.x() * b.x() + a.y() * b.y();
            let (w1, w2) = if na > nb {
                (-ab / na.max(1e-300), 1.)
            } else {
                (1., -ab / nb.max(1e-300))
            };
            let bend = d.d2u * (w1 * w1) + d.d2uv * (2. * w1 * w2) + d.d2v * (w2 * w2);
            let back = bend.x().hypot(bend.y());
            if back < 1e-300 {
                continue;
            }
            let step = (2. * distance([d.p.x(), d.p.y()], p) / back).sqrt();
            for f in [1.5, -1.5, 0.5, -0.5] {
                start(face, q.x() + f * step * w1, q.y() + f * step * w2);
            }
        }
    }

    /// Fills `loose_edges`.
    fn lay_loose_edges(&mut self) {
        // Per curve how loose it is where it is loosest, as far as some places of it tell. An edge that is no looser than a
        // search goes past a border is exact.
        let loose = each_short(self.curves.len(), |i| {
            let k = &self.curves[i];
            // Two faces that cross go on beyond the line, and one that meets itself is there on both sides of it.
            let ends_faces =
                !k.fold && self.edges[k.edge].v.is_some() && k.s[0].face != k.s[1].face;
            let places = k.base.windows(2).filter(|_| ends_faces);
            let at = places.flat_map(|w| [0.0, 0.25, 0.5, 0.75].map(|x| w[0] + (w[1] - w[0]) * x));
            at.map(|t| self.looseness(k, t)).fold(0.0, f64::max)
        });
        let mut pieces = Vec::new();
        for e in &self.map.segments {
            for t in e.tags.iter().filter(|t| loose[t.k] > PAST_BORDER) {
                pieces.push(CurvePiece {
                    k: t.k,
                    t0: t.t0,
                    t1: t.t1,
                    a: self.map.points[e.a],
                    b: self.map.points[e.b],
                    near: WITHIN * loose[t.k],
                });
            }
        }
        self.loose_edges = self.in_grid(pieces);
    }

    /// The loose edges that `p` lies so close beside in the map that their faces do not agree whether they reach that far:
    /// curve, and its place nearest to `p`.
    pub fn loose_edges_near(&self, p: Vec2) -> Vec<(usize, f64)> {
        let mut found = Vec::new();
        for (i, t) in self.loose_edges.at(p, |_| true) {
            let k = &self.curves[i];
            let t = self.closest(i, t, p);
            let near = WITHIN * self.looseness(k, t);
            // Not in a corner: there the edges are drawn to one point, and each is as far from that as it is loose.
            let is_corner = |v: usize| distance([self.ends[v].x(), self.ends[v].y()], p) < near;
            let is_beside = t > k.ta && t < k.tb && !k.g.into_iter().any(is_corner);
            if is_beside && distance(self.curve_xy(i, t), p) < near {
                found.push((i, t));
            }
        }
        found
    }

    /// How far (mm) round it a loose edge does not tell where its faces end, for the loosest one that `p` lies so close to. 0
    /// if there is none. Unlike [`Sweep::loose_edges_near`] also in a corner.
    pub fn untold_round(&self, p: Vec2) -> f64 {
        let near = self.loose_edges.at(p, |_| true).into_iter().map(|(i, t)| {
            let t = self.closest(i, t, p);
            let near = WITHIN * self.looseness(&self.curves[i], t);
            if distance(self.curve_xy(i, t), p) < near {
                near
            } else {
                0.0
            }
        });
        near.fold(0.0, f64::max)
    }

    pub(super) fn place(&self, k: &Curve, t: f64) -> Vec2 {
        let p = self.curve_point(k, t);
        [p.x(), p.y()]
    }
    pub fn curve_xy(&self, k: usize, t: f64) -> Vec2 {
        self.place(&self.curves[k], t)
    }
    /// How the curve runs in the map, per unit of its parameter.
    pub fn curve_direction(&self, k: usize, t: f64) -> Vec2 {
        let q = &self.curves[k];
        let h = (q.tb - q.ta) * 1e-5;
        let (a, b) = (q.ta.max(t - h), q.tb.min(t + h));
        way(self.place(q, a), self.place(q, b)).map(|x| x / (b - a))
    }
    /// The parameter of curve `k` nearest to `p` in the map, from `t` on.
    pub fn closest(&self, k: usize, mut t: f64, p: Vec2) -> f64 {
        let q = &self.curves[k];
        for _ in 0..30 {
            let (to, d) = (way(self.place(q, t), p), self.curve_direction(k, t));
            let dd = d[0] * d[0] + d[1] * d[1];
            if dd < 1e-24 {
                break;
            }
            let before = t;
            t = between(t + (to[0] * d[0] + to[1] * d[1]) / dd, q.ta, q.tb);
            if (t - before).abs() < 1e-14 * (q.tb - q.ta) {
                break;
            }
        }
        t
    }
}

fn round(map: &PlanarMap, h: usize) -> impl Iterator<Item = usize> + '_ {
    std::iter::successors(Some(h), move |&g| {
        occt_parallel::tick();
        Some(map.next[g]).filter(|&g| g != h)
    })
}

/// Fills `out` and `next`.
fn order_round_points(map: &mut PlanarMap) {
    let mut out = vec![Vec::new(); map.points.len()];
    for (i, e) in map.segments.iter().enumerate() {
        out[e.a].push(2 * i);
        out[e.b].push(2 * i + 1);
    }
    let angle = |v: usize, h: usize| {
        let d = way(map.points[v], map.points[map.head(h)]);
        d[1].atan2(d[0])
    };
    let mut place = vec![0; 2 * map.segments.len()];
    for (v, out) in out.iter_mut().enumerate() {
        let mut turned: Vec<(f64, usize)> = out.iter().map(|&h| (angle(v, h), h)).collect();
        turned.sort_by(|x, y| x.0.total_cmp(&y.0).then(x.1.cmp(&y.1)));
        for (i, (h, (_, to))) in out.iter_mut().zip(turned).enumerate() {
            *h = to;
            place[to] = i;
        }
    }
    map.next = (0..place.len())
        .map(|h| {
            let out = &out[map.head(h)];
            out[(place[h ^ 1] + out.len() - 1) % out.len()]
        })
        .collect();
    map.out = out;
}

/// A place well inside a region, and how far (mm) that is from its border (-1 if none was found).
fn find_inside(map: &PlanarMap, region: usize) -> (Vec2, f64) {
    let border: Vec<(Vec2, Vec2)> = map.loops[region]
        .iter()
        .flat_map(|&h| round(map, h))
        .map(|h| (map.points[map.tail(h)], map.points[map.head(h)]))
        .collect();
    let (y0, y1) = border
        .iter()
        .fold((1e300f64, -1e300f64), |(lo, hi), (p, _)| {
            (lo.min(p[1]), hi.max(p[1]))
        });
    // The stretches of the region on the line where the other coordinate is `c`.
    let stretches = |axis: usize, c: f64| {
        occt_parallel::ticks(border.len());
        let other = 1 - axis;
        let mut x: Vec<f64> = border
            .iter()
            .filter(|(p, q)| (p[other] <= c) != (q[other] <= c))
            .map(|(p, q)| p[axis] + (c - p[other]) * (q[axis] - p[axis]) / (q[other] - p[other]))
            .collect();
        x.sort_by(f64::total_cmp);
        x.as_chunks().0.to_vec()
    };
    let centred = |axis: usize, c: f64, x: f64| {
        let has = |s: &&[f64; 2]| x >= s[0] && x <= s[1];
        stretches(axis, c)
            .iter()
            .rfind(has)
            .map_or(x, |s| (s[0] + s[1]) / 2.)
    };
    let (mut best, mut place) = (-1., [0., 0.]);
    for part in [0.5137, 0.2719, 0.7431, 0.1093, 0.8921, 0.03, 0.97] {
        let mut y = y0 + (y1 - y0) * part;
        let mut widest: Option<[f64; 2]> = None;
        for s in stretches(0, y) {
            if s[1] - s[0] > widest.map_or(0., |w| w[1] - w[0]) {
                widest = Some(s);
            }
        }
        let Some([left, right]) = widest else {
            continue;
        };
        let mut x = (left + right) / 2.;
        for moved in [false, true] {
            if moved {
                for _ in 0..3 {
                    y = centred(1, x, y);
                    x = centred(0, y, x);
                }
            }
            occt_parallel::ticks(border.len());
            let free = border
                .iter()
                .fold(1e300f64, |d, e| d.min(on_stretch([x, y], e.0, e.1).1));
            if free > best {
                (best, place) = (free, [x, y]);
            }
        }
        if border.len() > 2000 && best > 0. {
            break;
        }
    }
    (place, best)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn plane() -> Sweep {
        Sweep {
            lo: [0.; 3],
            hi: [10., 10., 1.],
            ..Sweep::default()
        }
    }
    #[test]
    fn a_grid_has_no_more_cells_than_its_things_ask_for() {
        for hi in [[10.; 3], [1e16, 1., 1.], [1., 1e300, 1.], [1e16, 1e16, 1.]] {
            let long = Sweep { hi, ..plane() };
            let g = long.grid(1e-3, 6);
            assert!(g.nx * g.ny <= 400_000, "{hi:?}: {} x {}", g.nx, g.ny);
            assert!(g.cell(hi[0], hi[1]) < g.nx * g.ny);
        }
    }

    #[test]
    fn things_that_lie_all_over_a_grid_are_paid_for_before_there_is_room_for_them() {
        use occt_parallel::work;
        let frame = plane().grid(1e-3, 6);
        let cells = frame.nx * frame.ny;
        let filled = |n: usize| {
            let mut g = frame.clone();
            g.build(n, |_, emit| (0..cells).for_each(emit));
            g.it.len()
        };
        let steps = 10 * cells as u64;
        assert_eq!(work::limited(steps, || filled(3)), Ok(3 * cells));
        // In 16 GB.
        assert!(work::limited(steps, || filled(20_000)).is_err());
    }

    /// A closed line through these points, on curve `k`: the points are numbered from `first` on.
    fn closed(k: usize, first: usize, n: usize) -> Vec<Segment> {
        let tag = |i: usize| Tag {
            k,
            t0: i as f64,
            t1: i as f64 + 1.,
        };
        (0..n)
            .map(|i| Segment {
                a: first + i,
                b: first + (i + 1) % n,
                tags: vec![tag(i)],
            })
            .collect()
    }
    fn square(x: f64, y: f64, side: f64) -> [Vec2; 4] {
        [[x, y], [x + side, y], [x + side, y + side], [x, y + side]]
    }

    #[test]
    fn places_closer_than_the_distance_are_one_point() {
        let (mut points, mut snapper) = (Vec::new(), Snapper::new(1e-3));
        let places = [
            [1., 1.],
            [1.0009, 1.],
            [1.0011, 1.],
            [1.0006, 1.],
            [0.9995, 0.9995],
        ];
        let found = places.map(|p| snapper.add(&mut points, p));
        assert_eq!(found, [0, 0, 1, 1, 0]);
        assert_eq!(points, [places[0], places[2]]);
    }

    #[test]
    fn a_stretch_is_in_every_cell_that_it_runs_through() {
        let (a, b) = ([1.3, 2.1], [8.7, 6.4]);
        let g = plane().grid_of(0.5, 1, |_| (a, b, 1e-3));
        for i in 0..=1000 {
            let w = f64::from(i) / 1000.;
            let cell = g.cell(a[0] + (b[0] - a[0]) * w, a[1] + (b[1] - a[1]) * w);
            assert_eq!(g.of(cell), [0]);
        }
        assert!(g.it.len() < 60, "{} cells", g.it.len());
    }

    #[test]
    fn segments_are_cut_where_they_cross_and_where_they_pass_a_point() {
        let mut points = Vec::new();
        let mut snapper = Snapper::new(1e-8);
        for p in [
            [1., 5.],
            [9., 5.],
            [3., 1.],
            [3., 9.],
            [7., 5. + 4e-9],
            [7., 8.],
        ] {
            snapper.add(&mut points, p);
        }
        let line = |k, a, b| Segment {
            a,
            b,
            tags: vec![Tag { k, t0: 0., t1: 8. }],
        };
        let mut segments = vec![line(0, 0, 1), line(1, 2, 3), line(2, 4, 5)];
        let s = plane();
        assert!((s.cut_at_points(&mut points, &mut segments, &mut snapper, 1e-8)).is_some());
        assert!((s.cut_at_points(&mut points, &mut segments, &mut snapper, 1e-8)).is_none());
        assert_eq!(points[6..], [[3., 5.]]);
        let of_first: Vec<_> = segments
            .iter()
            .filter(|e| e.tags[0].k == 0)
            .map(|e| (e.a, e.b, e.tags[0].t0, e.tags[0].t1))
            .collect();
        assert_eq!(of_first, [(0, 6, 0., 2.), (1, 4, 8., 6.), (4, 6, 6., 2.)]);
    }

    #[test]
    fn segments_between_the_same_points_are_one_with_both_curves() {
        let tag = |k, t0, t1| Tag { k, t0, t1 };
        let segments = [
            Segment {
                a: 4,
                b: 2,
                tags: vec![tag(0, 0., 1.)],
            },
            Segment {
                a: 0,
                b: 1,
                tags: vec![tag(1, 0., 1.)],
            },
            Segment {
                a: 2,
                b: 4,
                tags: vec![tag(2, 5., 6.), tag(0, 7., 8.)],
            },
        ];
        let merged = merge_equal(segments.iter().flat_map(Segment::stretches).collect());
        assert_eq!(
            merged.iter().map(|e| (e.a, e.b)).collect::<Vec<_>>(),
            [(0, 1), (2, 4)]
        );
        let tags: Vec<_> = merged[1].tags.iter().map(|t| (t.k, t.t0, t.t1)).collect();
        assert_eq!(tags, [(0, 1., 0.), (2, 5., 6.)]);
    }

    /// A square with a hole in which there is another square, and one beside it.
    #[test]
    fn regions_know_their_holes() {
        let squares = [(1., 1., 6.), (2., 2., 4.), (3., 3., 1.), (8., 3., 1.)];
        let points = squares
            .iter()
            .flat_map(|&(x, y, side)| square(x, y, side))
            .collect();
        let segments: Vec<Segment> = (0..4).flat_map(|i| closed(i, 4 * i, 4)).collect();
        let stretches = segments.iter().flat_map(Segment::stretches).collect();
        let map = plane()
            .trace_regions(points, merge_equal(stretches))
            .unwrap();
        // The outside with two holes, the frame, what is left in it, and the two small squares.
        let mut holes: Vec<usize> = map.loops.iter().map(Vec::len).collect();
        holes[1..].sort_unstable();
        assert_eq!(holes, [2, 1, 1, 2, 2]);
        for (r, (p, free)) in map.inside.iter().zip(&map.clearance).enumerate().skip(1) {
            let border = map.loops[r].iter().flat_map(|&h| round(&map, h));
            let nearest = border
                .map(|h| {
                    assert_eq!(map.region[h], r);
                    on_stretch(*p, map.points[map.tail(h)], map.points[map.head(h)]).1
                })
                .fold(f64::INFINITY, f64::min);
            assert_eq!(nearest, *free);
            // The frame is 1 wide, like the small squares and what is beside the inner one.
            assert!(*free > 0.4, "region {r}: {free}");
        }
    }

    #[test]
    fn chords_that_cross_at_a_flat_angle_are_cut_there() {
        // Nowhere are they farther apart than points that are one, and still it is known where they cross.
        let mut s = plane();
        (s.lo, s.hi) = ([0.0; 3], [1.0; 3]);
        let (mut points, mut snapper) = (Vec::new(), Snapper::new(s.options.snap));
        let ends = [
            [0.5, 0.5],
            [0.6, 0.5],
            [0.51, 0.5 - 4e-9],
            [0.61, 0.5 + 6e-9],
        ];
        let [a, b, c, d] = ends.map(|p| snapper.add(&mut points, p));
        let chord = |k: usize, a: usize, b: usize| {
            let (t0, t1) = (0.0, 1.0);
            Segment {
                a,
                b,
                tags: vec![Tag { k, t0, t1 }],
            }
        };
        let mut segments = vec![chord(0, a, b), chord(1, c, d)];
        s.cut_at_points(&mut points, &mut segments, &mut snapper, 1e-8);
        assert!(
            points.iter().any(|p| distance(*p, [0.55, 0.5]) < 1e-7),
            "{points:?}"
        );
        let line = |off: f64| {
            are_one_line(
                [ends[0], ends[1]],
                [[0.51, 0.5 - off], [0.61, 0.5 + off]],
                1e-16,
            )
        };
        assert!(line(1e-12) && !line(1e-10));
    }

    #[test]
    fn chords_on_one_line_are_cut_where_they_end() {
        // Eight that lap over each other. By the last digits of their ends any two of them cross somewhere, and where they
        // do says nothing.
        const COUNT: usize = 8;
        for i in 0..100 {
            let angle = 0.2 + 0.012 * f64::from(i);
            let (y, x) = angle.sin_cos();
            let on = |s: f64| [411.4 + 0.05 * s * x, 181.6 + 0.05 * s * y];
            let mut s = plane();
            (s.lo, s.hi) = ([411.0, 181.0, 0.0], [412.0, 182.0, 0.0]);
            let (mut points, mut snapper) = (Vec::new(), Snapper::new(s.options.snap));
            let mut segments: Vec<Segment> = (0..COUNT)
                .map(|k| {
                    let from = 0.1 * k as f64;
                    let [a, b] = [from, from + 0.55].map(|s| snapper.add(&mut points, on(s)));
                    let (t0, t1) = (0.0, 1.0);
                    Segment {
                        a,
                        b,
                        tags: vec![Tag { k, t0, t1 }],
                    }
                })
                .collect();
            for _ in 0..4 {
                s.cut_at_points(&mut points, &mut segments, &mut snapper, 1e-8);
            }
            assert_eq!(
                (points.len(), segments.len()),
                (2 * COUNT, 2 * COUNT - 1),
                "{angle}"
            );
            for t in segments.iter().flat_map(|s| &s.tags) {
                let step = (t.t1 - t.t0).abs();
                assert!(step > 1e-3 && step < 0.2, "{angle}: {t:?}");
            }
        }
    }
}
