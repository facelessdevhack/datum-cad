//! Which stretches of the curves are borders of what is seen from below, from above or of both.

use std::cmp::Ordering;
use std::collections::{BTreeMap, BTreeSet};

use occt_gp::{ccmp, Pnt, Pnt2d};
use occt_parallel::tick;

use super::fit::is_upright;
use super::locate::{between, held};
use super::{
    distance, each, only, wrong_at, Curve, CurveSide, Hit, Kind, Side, Step, Surf, Sweep, Tag, Vec2,
};

/// mm. Beyond this it is all the same how far the way beside a border is free.
const FAR: f64 = 1e-2;

/// In [`Options::snap`]: a face is still found beside its own end up to 1e-8 mm, so a region with less room says
/// nothing.
const NARROW: f64 = 5.0;

/// mm. Curves are known this well in the map, but for what an edge is loose.
pub(super) const KNOWN: f64 = 1e-11;

/// mm. A region with more room is no line, whatever its edges are known to.
const LINE: f64 = 1e-4;

/// Part of its room by which the place where a region is looked at may be off.
const STRAY: f64 = 0.1;

/// mm: from the curve that a sheet is followed to, and aside of it.
const EXACT: f64 = 1e-6;
const ASIDE: f64 = 1e-9;

type Place = (Pnt2d, Pnt);

/// What is seen from below for `m == 0`, else from above.
pub(super) fn visible_hit(h: &[Hit], m: usize) -> Option<Hit> {
    if m == 0 {
        h.iter().find(|i| i.sgn < 0).copied()
    } else {
        h.iter().rfind(|i| i.sgn > 0).copied()
    }
}

pub(super) fn facing(m: usize) -> i32 {
    if m == 0 {
        -1
    } else {
        1
    }
}

/// z of the normal, below 0 where the sheet is turned away.
pub(super) fn turned_to(s: &Surf, m: usize, u: f64, v: f64) -> f64 {
    s.normal_z(u, v) * f64::from(facing(m))
}

fn at(s: &Surf, u: f64, v: f64) -> Pnt {
    s.at(Pnt2d::new(u, v))
}

/// How far (mm) to step aside from a curve to look at the region beside it, given the free way there: a third of
/// it, then less (between the true curves it may be thinner than between their chords), then more.
fn steps(snap: f64, wide: f64) -> Vec<f64> {
    let e0 = between(0.3 * wide, 1e-2 * snap, 1e-6);
    let mut r = vec![e0];
    let mut e = e0 / 10.0;
    while e > 0.9e-10 {
        r.push(e);
        e /= 10.0;
    }
    let mut e = e0 * 10.0;
    while e <= 1.01e-3 && e < 0.5 * wide {
        r.push(e);
        e *= 10.0;
    }
    r
}

/// How far (mm) a sheet can move in space over a step `dx` sideways where it turns over beside `q`.
fn round_fold(s: &Surf, q: Pnt2d, dx: f64) -> f64 {
    let d = s.d2(q.x(), q.y());
    let (a, b) = (d.d1u, d.d1v);
    let na = a.x() * a.x() + a.y() * a.y();
    let nb = b.x() * b.x() + b.y() * b.y();
    let ab = a.x() * b.x() + a.y() * b.y();
    let (w1, w2) = if na > nb {
        (-ab / na.max(1e-300), 1.0)
    } else {
        (1.0, -ab / nb.max(1e-300))
    };
    let bend = d.d2u * (w1 * w1) + d.d2uv * (2.0 * w1 * w2) + d.d2v * (w2 * w2);
    let n = a.crossed(&b);
    let nl = n.x().hypot(n.y());
    let m = if nl > 1e-300 {
        (bend.x() * n.x() + bend.y() * n.y()).abs() / nl
    } else {
        0.0
    };
    if m > 1e-300 {
        (2.0 * dx / m).sqrt() * (a * w1 + b * w2).magnitude()
    } else {
        1e300
    }
}

/// How far (mm) a sheet may move in space over a step `eta` beside it: on a parabola the fold lies 2 eta / slope
/// away.
fn reach(s: &Surf, b: &Hit, eta: f64) -> f64 {
    5.0 * eta / s.normal_z(b.u, b.v).abs().max(1e-7) + 10.0 * eta + 1e-7
}

/// Whether the way on a surface from one of its places to another stands upright over `p`. Where an outline is seen
/// end on, a place on the sheet beside it is hardly known along it: a small turn and a long way along cancel out in
/// the map. Such places are one, however far apart. `loose` (mm): how far aside of `p` the second place may be by
/// itself.
fn upright(s: &Surf, a: Pnt2d, b: Pnt2d, p: Vec2, loose: f64) -> bool {
    let (from, to) = (s.at(a), s.at(b));
    let off = (1.5 * distance([from.x(), from.y()], p)).max(1e-8) + loose;
    distance([to.x(), to.y()], p) <= off && is_upright(s, a, b, off)
}

/// Leaves out a place that lies on the fold at `not_on`.
fn nearest_layer(s: &Surf, h: &[Hit], m: usize, to: Pnt, not_on: Option<Pnt>) -> Option<Place> {
    let mut best: Option<(f64, Place)> = None;
    for i in h.iter().filter(|i| i.sgn == facing(m)) {
        let q = at(s, i.u, i.v);
        let on_fold = |fold: Pnt| {
            q.distance(&fold)
                < if s.normal_z(i.u, i.v).abs() < 1e-5 {
                    1e-4
                } else {
                    1e-5
                }
        };
        if not_on.is_some_and(on_fold) {
            continue;
        }
        let d = q.distance(&to);
        if d < best.map_or(1e300, |b| b.0) {
            best = Some((d, (Pnt2d::new(i.u, i.v), q)));
        }
    }
    best.map(|b| b.1)
}

/// What is seen beside the border of a region, by how much of the border says so. One entry per face, None for nothing.
#[derive(Default)]
struct Votes {
    of: BTreeMap<Option<usize>, (f64, Option<Hit>)>,
    all: f64,
}

impl Votes {
    fn add(&mut self, seen: Option<Hit>, weight: f64) {
        self.of.entry(seen.map(|h| h.face)).or_insert((0.0, seen)).0 += weight;
        self.all += weight;
    }
    /// None if nobody voted.
    fn most(&self) -> Option<Option<Hit>> {
        let mut best = (0.0, None);
        for &(weight, seen) in self.of.values() {
            if weight > best.0 {
                best = (weight, Some(seen));
            }
        }
        best.1
    }
}

enum Told {
    AsItIs,
    Seen([Option<Hit>; 2]),
    Nothing,
    ALine,
}

/// Where the curves that run along two segments and the regions beside them are the same, the borders are.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
struct Company {
    /// The lowest of its curves, the next one, and a sum over all others.
    lead: usize,
    second: Option<usize>,
    others: usize,
    /// Of the leading curve.
    left: usize,
    right: usize,
}

#[derive(Clone, Copy, Debug)]
struct Piece {
    with: Company,
    at: f64,
    e: usize,
    /// The segment runs the way of its leading curve.
    along: bool,
}

/// Where the sheet that a region is labelled with meets a curve beside it.
struct Limit {
    label: Hit,
    /// It was followed from beside the curve to it, not only found over it.
    sure: bool,
    q: Pnt2d,
    p: Pnt,
    /// The place of the face beside the curve that it was followed from.
    from: Option<Pnt2d>,
}

/// By direction and side of the segment (0 left, 1 right).
type Limits = [[Option<Limit>; 2]; 2];

/// What a stretch is a border of, left and right of the leading curve.
#[derive(Clone, Copy)]
struct Verdict {
    kind: Kind,
    owners: [Side; 2],
    z: [f64; 2],
}

fn along_segment<T: Copy>(both: [T; 2], along: bool) -> [T; 2] {
    if along {
        both
    } else {
        [both[1], both[0]]
    }
}

/// The sides come with their places in the curve's list.
fn sheets_on(k: &Curve, face: usize, m: usize) -> impl Iterator<Item = (usize, &CurveSide)> {
    k.s.iter()
        .enumerate()
        .filter(move |(_, s)| s.face == face && s.sgn == facing(m))
}

fn root(r: &mut [usize], mut x: usize) -> usize {
    while r[x] != x {
        r[x] = r[r[x]];
        x = r[x];
    }
    x
}

/// Per one of `n` regions the lowest one it is joined to.
fn joined(n: usize, pairs: impl Iterator<Item = (usize, usize)>) -> Vec<usize> {
    let mut r: Vec<usize> = (0..n).collect();
    for (a, b) in pairs {
        let (a, b) = (root(&mut r, a), root(&mut r, b));
        if a != b {
            r[a.max(b)] = a.min(b);
        }
    }
    for i in 0..n {
        r[i] = root(&mut r, i);
    }
    r
}

/// How far (mm) these layers have to move until none leaves a gap to the next.
fn widest_gap(h: &[Hit]) -> f64 {
    let (mut within, mut most) = (0, 0f64);
    for w in h.windows(2) {
        within -= w[0].sgn;
        if within <= 0 && w[1].sgn < 0 {
            most = most.max(w[1].z - w[0].z);
        }
    }
    most
}

impl Sweep {
    pub fn own(&self, e: usize, left: bool, l: &Hit, m: usize) -> Side {
        for t in &self.map.segments[e].tags {
            let k = &self.curves[t.k];
            for (j, _) in sheets_on(k, l.face, m) {
                if (self.sheet_is_left(k, j, (t.t0 + t.t1) / 2.0) == (t.t1 > t.t0)) == left {
                    return Side {
                        face: Some(l.face),
                        k: Some(t.k),
                        ks: j,
                    };
                }
            }
        }
        Side {
            face: Some(l.face),
            k: None,
            ks: 0,
        }
    }

    /// None if the curve does not run there.
    pub fn tag_param(&self, e: usize, k: usize, v: usize) -> Option<f64> {
        let s = &self.map.segments[e];
        s.tags
            .iter()
            .find(|t| t.k == k)
            .map(|t| if s.a == v { t.t0 } else { t.t1 })
    }

    /// The place of a label's face over `p`: the one nearest to the label's own place. One that lies on `fold` only
    /// counts if there is no other.
    pub fn lift(&self, l: &Hit, m: usize, p: Vec2, fold: Option<Pnt>) -> Option<(Pnt2d, Pnt)> {
        let s = &self.faces[l.face];
        let r = at(s, l.u, l.v);
        if let Some(found) = nearest_layer(s, &self.hits(p, Some(l.face)), m, r, fold) {
            return Some(found);
        }
        let h = self.hits_all(p, Some(l.face));
        let found = nearest_layer(s, &h, m, r, fold).or_else(|| nearest_layer(s, &h, m, r, None));
        if found.is_some() {
            return found;
        }
        let mut q = (l.u, l.v);
        for k in 1..=8 {
            let k = f64::from(k);
            q = self.solve(
                s,
                [
                    r.x() + (p[0] - r.x()) * k / 8.0,
                    r.y() + (p[1] - r.y()) * k / 8.0,
                ],
                q,
                0.1,
            )?;
        }
        if turned_to(s, m, q.0, q.1) < -1e-6 {
            return None;
        }
        Some((Pnt2d::new(q.0, q.1), at(s, q.0, q.1)))
    }

    /// The place of a sheet nearest to `p`, on the fold where the sheet ends there, and how far it is (mm).
    pub fn stay(&self, s: &Surf, m: usize, p: Vec2, from: (f64, f64)) -> (f64, (f64, f64)) {
        let (r, (mut u, mut v)) = self.nearest(s, p, from);
        if turned_to(s, m, u, v) >= -1e-6 {
            return (r, (u, v));
        }
        for _ in 0..40 {
            tick();
            let (g, gu, gv, n) = s.g(u, v);
            let gg = gu * gu + gv * gv;
            if gg < 1e-30 || g.abs() < 1e-13 * n {
                break;
            }
            let size = (s.su1 - s.su0).min(s.sv1 - s.sv0);
            let step = 1f64.min(0.1 * size / (g.abs() / gg.sqrt()).max(1e-300));
            (u, v) = held(s, u - step * g * gu / gg, v - step * g * gv / gg);
        }
        (u, v) = self.along_fold(s, p, (u, v));
        let q = at(s, u, v);
        let r = distance([q.x(), q.y()], p);
        (if r.is_nan() { f64::INFINITY } else { r }, (u, v))
    }

    /// From a place on a fold the one nearest to `p` in the map, as far as it is downhill to it.
    fn along_fold(&self, s: &Surf, p: Vec2, from: (f64, f64)) -> (f64, f64) {
        let away = |(u, v): (f64, f64)| {
            let q = at(s, u, v);
            distance([q.x(), q.y()], p)
        };
        let size = (s.su1 - s.su0).min(s.sv1 - s.sv0);
        let (mut best, mut near) = (from, away(from));
        for _ in 0..20 {
            tick();
            let (u, v) = best;
            let (_, gu, gv, _) = s.g(u, v);
            let d = s.d1(u, v);
            let (tu, tv) = (-gv / gu.hypot(gv), gu / gu.hypot(gv));
            let way = [
                d.d1u.x() * tu + d.d1v.x() * tv,
                d.d1u.y() * tu + d.d1v.y() * tv,
            ];
            let step = ((p[0] - d.p.x()) * way[0] + (p[1] - d.p.y()) * way[1])
                / (way[0] * way[0] + way[1] * way[1]);
            if !step.is_finite() {
                break;
            }
            let step = between(step, -0.05 * size, 0.05 * size);
            let (mut u, mut v) = held(s, u + step * tu, v + step * tv);
            for _ in 0..4 {
                let (g, gu, gv, _) = s.g(u, v);
                let gg = gu * gu + gv * gv;
                if gg < 1e-30 {
                    break;
                }
                (u, v) = held(s, u - g * gu / gg, v - g * gv / gg);
            }
            let now = away((u, v));
            if now.partial_cmp(&near) != Some(Ordering::Less) {
                break;
            }
            let done = near - now < 1e-12;
            (best, near) = ((u, v), now);
            if done {
                break;
            }
        }
        best
    }

    /// How far (mm) a sheet can move in space over a step `dx` sideways: along its slope, or round a fold like a
    /// square root.
    pub fn jump(&self, s: &Surf, q: Pnt2d, g1: f64, dx: f64) -> f64 {
        let steepest = g1.min(s.normal_z(q.x(), q.y()).abs());
        let slope = 5.0 * dx / steepest.max(1e-7);
        slope.min((2.5 * round_fold(s, q, dx)).max(5.0 * dx / g1.max(1e-7))) + 10.0 * dx + 1e-6
    }

    /// Whether a hit can lie on the sheet a region was labelled with, or lies on another sheet of the same face.
    fn same(&self, s: &Surf, l: &Hit, b: &Hit) -> bool {
        let (p, q) = (at(s, l.u, l.v), at(s, b.u, b.v));
        let dx = distance([p.x(), p.y()], [q.x(), q.y()]);
        dx > 0.1
            || p.distance(&q)
                < 1e-3 + 3.0 * self.jump(s, Pnt2d::new(l.u, l.v), s.normal_z(b.u, b.v).abs(), dx)
    }

    /// The free way (mm) from the middle of half edge `h` into the region on its left, straight ahead, up to
    /// [`FAR`].
    pub fn room(&self, h: usize) -> f64 {
        if self.map.region[h] == 0 {
            return 1.0;
        }
        let (p, q) = (
            self.map.points[self.map.tail(h)],
            self.map.points[self.map.head(h)],
        );
        let (mx, my) = ((p[0] + q[0]) / 2.0, (p[1] + q[1]) / 2.0);
        let (dx, dy) = (q[0] - p[0], q[1] - p[1]);
        let n = dx.hypot(dy);
        let (nx, ny) = (-dy / n, dx / n);
        let ahead = |i: usize| {
            let e = &self.map.segments[i];
            let (a, b) = (self.map.points[e.a], self.map.points[e.b]);
            let along = |q: Vec2| ((q[0] - mx) * dx + (q[1] - my) * dy) / n;
            let (sa, sb) = (along(a), along(b));
            if (sa <= 0.0) == (sb <= 0.0) {
                return None;
            }
            let across = |q: Vec2| (q[0] - mx) * nx + (q[1] - my) * ny;
            let (ha, hb) = (across(a), across(b));
            Some(ha + (hb - ha) * (0.0 - sa) / (sb - sa)).filter(|&w| w > 0.0)
        };
        let g = &self.border_grid;
        let mut best = FAR;
        let mut way = g.h.min(FAR);
        loop {
            tick();
            let (ex, ey) = (mx + nx * way, my + ny * way);
            for cy in g.cy(my.min(ey))..=g.cy(my.max(ey)) {
                for cx in g.cx(mx.min(ex))..=g.cx(mx.max(ex)) {
                    let others = g
                        .of(cy * g.nx + cx)
                        .iter()
                        .map(|&i| i as usize)
                        .filter(|&i| i != h / 2);
                    best = others.filter_map(ahead).fold(best, f64::min);
                }
            }
            if best <= way || way == FAR {
                return best;
            }
            way = (4.0 * way).min(FAR);
        }
    }

    /// The place over `p` of the sheet that is seen beside it, in direction `n`.
    pub fn beside(&self, l: &Hit, m: usize, p: Vec2, n: Vec2, wide: f64) -> Option<(Pnt2d, Pnt)> {
        let s = &self.faces[l.face];
        // A place beside `p` counts only where the sheet ends before it: on a steep one the way to the exact place can be lost
        // from afar, and a millionth of a mm sideways is much in height.
        let mut near: Option<Place> = None;
        for eta in steps(self.options.snap, wide) {
            let probe = [p[0] + n[0] * eta, p[1] + n[1] * eta];
            let Some(b) = self.seen_from(l, m, probe) else {
                continue;
            };
            let r = at(s, b.u, b.v);
            let most = reach(s, &b, eta);
            if let Some(u) = self.solve(s, p, (b.u, b.v), 0.05) {
                let q = at(s, u.0, u.1);
                let back = || {
                    self.solve(s, probe, u, 0.05)
                        .is_none_or(|b| at(s, b.0, b.1).distance(&r) <= 1e-6)
                };
                if q.distance(&r) <= most && back() {
                    return Some((Pnt2d::new(u.0, u.1), q));
                }
            } else if near.is_none() {
                let (off, u) = self.nearest(s, p, (b.u, b.v));
                let q = at(s, u.0, u.1);
                if off <= 1e-5 && q.distance(&r) <= most {
                    near = Some((Pnt2d::new(u.0, u.1), q));
                }
            }
        }
        near
    }

    fn seen_from(&self, l: &Hit, m: usize, probe: Vec2) -> Option<Hit> {
        visible_hit(&self.layers(probe), m)
            .filter(|b| b.face == l.face && self.same(&self.faces[l.face], l, b))
    }

    /// From a point a step `eta` beside a curve along its sheet to the curve, or to a fold where the sheet ends.
    fn follow(&self, s: &Surf, b: &Hit, p: Vec2, eta: f64) -> Option<Place> {
        let r = at(s, b.u, b.v);
        let far = reach(s, b, eta);
        let place = |(u, v): (f64, f64)| {
            Some((Pnt2d::new(u, v), at(s, u, v))).filter(|q| q.1.distance(&r) < far)
        };
        if let Some(exact) = self.solve(s, p, (b.u, b.v), 0.05).and_then(place) {
            return Some(exact);
        }
        let (off, u) = self.nearest(s, p, (b.u, b.v));
        if off > (0.5 * eta).max(1e-6) {
            return None;
        }
        place(u)
    }

    /// The place over `p` of the sheet that a region beside segment `e` is labelled with.
    fn lift_by(&self, e: usize, left: bool, l: &Hit, m: usize, p: Vec2) -> Option<Place> {
        let s = &self.map.segments[e];
        let (a, b) = (self.map.points[s.a], self.map.points[s.b]);
        let (dx, dy) = (b[0] - a[0], b[1] - a[1]);
        let n = dx.hypot(dy);
        let way = if left {
            [-dy / n, dx / n]
        } else {
            [dy / n, -dx / n]
        };
        self.beside(l, m, p, way, self.room(2 * e + usize::from(!left)))
            .or_else(|| self.lift(l, m, p, None))
    }

    pub fn border_height(&self, e: usize, m: usize, i: usize) -> f64 {
        self.heights[m][e][i]
    }

    pub(super) fn round(&self, f: usize) -> impl Iterator<Item = usize> + '_ {
        self.map.loops[f].iter().flat_map(move |&first| {
            std::iter::successors(Some(first), move |&h| {
                tick();
                Some(self.map.next[h]).filter(|&next| next != first)
            })
        })
    }

    pub(super) fn half_edge_length(&self, h: usize) -> f64 {
        distance(
            self.map.points[self.map.tail(h)],
            self.map.points[self.map.head(h)],
        )
    }

    /// Whether it is known what is seen of region `f`, be it nothing.
    fn decided(&self, f: usize) -> bool {
        !self.covered[f] || (self.visible[0][f].is_some() && self.visible[1][f].is_some())
    }

    /// Regions whose layers stayed undecided take the label of the neighbour they share the longest border with.
    pub fn label_slivers(&mut self) -> Step {
        let bad: Vec<usize> = (1..self.map.loops.len())
            .filter(|&f| !self.decided(f))
            .collect();
        let mut rest = Vec::new();
        for f in bad {
            let mut shared: BTreeMap<usize, f64> = BTreeMap::new();
            for h in self.round(f) {
                let g = self.map.region[h ^ 1];
                if g != f && self.decided(g) {
                    *shared.entry(g).or_default() += self.half_edge_length(h);
                }
            }
            let mut best = (0.0, None);
            for (g, length) in shared {
                if length > best.0 {
                    best = (length, Some(g));
                }
            }
            let Some(g) = best.1 else {
                rest.push(f);
                continue;
            };
            self.covered[f] = self.covered[g];
            for seen in &mut self.visible {
                seen[f] = seen[g];
            }
        }
        if let Some(&f) = rest.first() {
            let (count, p) = (
                rest.len(),
                self.map.points[self.map.tail(self.map.loops[f][0])],
            );
            wrong_at!(
                p,
                [true; 2],
                "the part's outline is ambiguous at {count} places, one"
            );
        }
        Ok(())
    }

    /// Corrects the labels of regions whose true curves stray from their chords by more than a little of the room
    /// there: the place where the region was looked at can lie across one of them. What is seen right beside the
    /// true borders is taken instead. Where that is not known either, and in a region hardly wider than 1e-8 mm
    /// (every patch that ends no farther than that from a place is found there), it follows from what is seen
    /// beside the region and from the curve between the two.
    pub fn settle_labels(&mut self) {
        let told = each(self.map.loops.len(), |f| {
            if self.is_a_line(f, false) || (self.is_torn(f) && self.is_a_line(f, true)) {
                Told::ALine
            } else {
                self.told_by_borders(f)
            }
        });
        let mut open = BTreeSet::new();
        let mut lines = BTreeSet::new();
        for (f, told) in told.into_iter().enumerate() {
            match told {
                Told::AsItIs => {}
                Told::Nothing => {
                    open.insert(f);
                }
                Told::ALine => {
                    open.insert(f);
                    lines.insert(f);
                }
                Told::Seen(seen) => self.label(f, seen),
            }
        }
        self.carry_labels(open);
        // Each of the two directions was told by itself, so only now it shows that they contradict each other.
        let turned = each(self.map.loops.len(), |f| {
            self.is_upside_down(f) && self.is_a_line(f, true)
        });
        lines.extend((0..turned.len()).filter(|&f| turned[f]));
        self.drop_lines(lines);
    }

    /// Whether the true curves round a region leave no room between them that is more than they are known to. Then
    /// only the chords that stand for them made a region of it, and which of them lies on which side is chance.
    /// This is the one place that decides whether a narrow region is there.
    ///
    /// `loose`: edges are known no better than their faces meet there. By itself that says little: strips narrower
    /// than that are there, and seen.
    fn is_a_line(&self, f: usize, loose: bool) -> bool {
        if f == 0 || self.map.loops[f].len() != 1 || self.map.clearance[f] > LINE {
            return false;
        }
        let mut round = Vec::new();
        for h in self.round(f) {
            let Some(tag) = self.map.segments[h / 2].tags.first() else {
                return false;
            };
            let [from, to] = along_segment([tag.t0, tag.t1], h & 1 == 0);
            let ends = [from, to].map(|t| self.curve_xy(tag.k, t));
            round.push((h, tag.k, [from, to], ends));
        }
        let n = round.len();
        let mut places: Vec<Vec2> = Vec::new();
        let mut unknown = 0.0; // twice the area that nobody knows
        for (i, &(h, k, [from, to], ends)) in round.iter().enumerate() {
            let long = distance(ends[0], ends[1]);
            // Where one curve goes over into another that it is tangent to, a segment stands for all that they have
            // in common, and the next one does not begin where its curve ends. Tangent curves that were spread are
            // in their true places here.
            let (before, after) = (round[(i + n - 1) % n].3[1], round[(i + 1) % n].3[0]);
            let goes_on = distance(before, ends[0]) < LINE && distance(ends[1], after) < LINE;
            if long > self.half_edge_length(h) + LINE && !goes_on {
                places.push(self.map.points[self.map.tail(h)]);
                continue;
            }
            let off = if loose {
                self.looseness(&self.curves[k], (from + to) / 2.0)
            } else {
                0.0
            };
            unknown += 2.0 * long * (KNOWN + off);
            places.extend((0..4).map(|i| {
                let t = from + (to - from) * f64::from(i) / 4.0;
                self.curve_xy(k, t)
            }));
        }
        let (Some(&o), Some(&last)) = (places.first(), places.last()) else {
            return false;
        };
        let (mut area, mut was) = (0.0, last);
        for &p in &places {
            area += (was[0] - o[0]) * (p[1] - o[1]) - (was[1] - o[1]) * (p[0] - o[0]);
            was = p;
        }
        area < unknown
    }

    /// Whether the part begins at a border of region `f` as seen from one side and does not as seen from the other.
    /// Then that border lies on the wrong side of another one.
    fn is_torn(&self, f: usize) -> bool {
        if f == 0 || !self.covered[f] || self.map.clearance[f] > LINE {
            return false;
        }
        self.round(f).any(|h| {
            let begins = |m: usize| self.across(h, m, true).is_some_and(|seen| seen.is_some());
            !self.covered[self.map.region[h ^ 1]] && begins(0) != begins(1)
        })
    }

    /// Whether the part begins above where it ends over region `f`. Nothing is there then: the two sheets were
    /// followed to their edges, and these reach beyond the edges of what lies in front of both by as much as they
    /// are loose.
    fn is_upside_down(&self, f: usize) -> bool {
        let [below, above] = [0, 1].map(|m| self.visible[m][f]);
        self.covered[f] && (below.zip(above)).is_some_and(|(b, a)| b.z > a.z + self.options.zeps)
    }

    /// Joins these regions to the one beside them that most of their curves border.
    fn drop_lines(&mut self, mut lines: BTreeSet<usize>) {
        while !lines.is_empty() {
            tick();
            let mut known = Vec::new();
            for &f in &lines {
                let mut beside: BTreeMap<usize, (BTreeSet<usize>, f64)> = BTreeMap::new();
                for h in self.round(f) {
                    let g = self.map.region[h ^ 1];
                    if g != f && !lines.contains(&g) {
                        let (curves, length) = beside.entry(g).or_default();
                        curves.extend(self.map.segments[h / 2].tags.first().map(|t| t.k));
                        *length += self.half_edge_length(h);
                    }
                }
                let most = beside.into_iter().max_by(|(f, a), (g, b)| {
                    (a.0.len().cmp(&b.0.len()))
                        .then(ccmp(a.1, b.1))
                        .then(g.cmp(f))
                });
                if let Some((g, _)) = most {
                    known.push((f, g));
                }
            }
            if known.is_empty() {
                return;
            }
            for (f, g) in known {
                self.covered[f] = self.covered[g];
                for seen in &mut self.visible {
                    seen[f] = seen[g];
                }
                lines.remove(&f);
            }
        }
    }

    fn label(&mut self, f: usize, seen: [Option<Hit>; 2]) {
        self.covered[f] = seen[0].is_some();
        for (visible, seen) in self.visible.iter_mut().zip(seen) {
            visible[f] = seen;
        }
    }

    /// Labels the `open` regions by those beside them, from the outside in.
    fn carry_labels(&mut self, mut open: BTreeSet<usize>) {
        while !open.is_empty() {
            tick();
            let now: Vec<usize> = open.iter().copied().collect();
            let found = each(now.len(), |i| self.carried(now[i], &open));
            let before = open.len();
            for (f, seen) in now.into_iter().zip(found) {
                let Some(seen) = seen else { continue };
                self.label(f, seen);
                open.remove(&f);
            }
            if open.len() == before {
                return;
            }
        }
    }

    /// What the neighbours of region `f` say is seen of it, but those that are `open`: first those on the part, the
    /// longest common border first.
    fn carried(&self, f: usize, open: &BTreeSet<usize>) -> Option<[Option<Hit>; 2]> {
        let mut border: Vec<usize> = (self.round(f))
            .filter(|h| !open.contains(&self.map.region[h ^ 1]))
            .collect();
        // From outside of the part one sees the sheet that begins at the outline, but another one can begin right
        // behind it.
        let is_outside = |h: usize| !self.covered[self.map.region[h ^ 1]];
        border.sort_by(|&x, &y| {
            (is_outside(x).cmp(&is_outside(y)))
                .then(ccmp(self.half_edge_length(y), self.half_edge_length(x)))
                .then(x.cmp(&y))
        });
        // First by the sheet as it is right beside the border. Where that is not found, by the one nearest to the
        // place that the neighbour is known by, though that can be another one if the sheet ends before the border.
        let seen = [0, 1].map(|m| {
            let mut told = [true, false].into_iter().flat_map(|near| {
                let tell = move |&h: &usize| self.across(h, m, near);
                border.iter().filter_map(tell)
            });
            told.next()
        });
        let [Some(below), Some(above)] = seen else {
            return None;
        };
        (below.is_some() == above.is_some()).then_some([below, above])
    }

    /// What is seen left of half edge `h`, by what is seen to its right. None if that does not tell.
    fn across(&self, h: usize, m: usize, near: bool) -> Option<Option<Hit>> {
        let label = self.visible[m][self.map.region[h ^ 1]];
        let mut there: Option<Hit> = None;
        let mut is_seen = false;
        for tag in &self.map.segments[h / 2].tags {
            let k = &self.curves[tag.k];
            let t = (tag.t0 + tag.t1) / 2.0;
            let p = self.curve_point(k, t);
            if let Some(l) = &label {
                let is_own = sheets_on(k, l.face, m).next().is_some();
                let (_, q) = if near {
                    let (a, b) = (
                        self.map.points[self.map.tail(h)],
                        self.map.points[self.map.head(h)],
                    );
                    let long = distance(a, b).max(1e-300);
                    let away = [(b[1] - a[1]) / long, (a[0] - b[0]) / long];
                    self.beside(l, m, [p.x(), p.y()], away, self.room(h ^ 1))?
                } else {
                    self.lift(l, m, [p.x(), p.y()], None)?
                };
                let behind = if m == 0 { p.z() - q.z() } else { q.z() - p.z() };
                if behind > self.options.zeps || (!is_own && behind > 0.0) {
                    continue;
                }
            }
            is_seen = true;
            for (j, side) in k.s.iter().enumerate() {
                let is_left = (self.sheet_is_left(k, j, t) == (tag.t1 > tag.t0)) == (h & 1 == 0);
                if side.sgn != facing(m) || !is_left {
                    continue;
                }
                let q = self.curve_uv(k, j, t);
                let hit = Hit {
                    face: side.face,
                    u: q.x(),
                    v: q.y(),
                    z: p.z(),
                    sgn: side.sgn,
                };
                let is_first = there.is_none_or(|x| if m == 0 { hit.z < x.z } else { hit.z > x.z });
                if is_first {
                    there = Some(hit);
                }
            }
        }
        if !is_seen {
            return Some(label);
        }
        there.map(Some)
    }

    /// Labels slits by what is seen beside them. Where two edges lie behind one another they are one line in the
    /// map, up to what they are exact to, and a slit that no face covers can stay between them. It is no gap of the
    /// part.
    pub fn close_slits(&mut self) {
        for f in 1..self.map.loops.len() {
            if self.covered[f] || self.map.clearance[f] >= self.options.thin {
                continue;
            }
            let mut beside: BTreeMap<usize, f64> = BTreeMap::new();
            for h in self.round(f) {
                *beside.entry(self.map.region[h ^ 1]).or_default() += self.half_edge_length(h);
            }
            // Between the outline and another region there is a gap, however narrow it is.
            beside.remove(&f);
            if !beside.keys().all(|&g| g != 0 && self.covered[g]) {
                continue;
            }
            let longest = beside
                .into_iter()
                .max_by(|a, b| ccmp(a.1, b.1).then(b.0.cmp(&a.0)));
            if let Some((g, _)) = longest {
                self.covered[f] = true;
                for seen in &mut self.visible {
                    seen[f] = seen[g];
                }
            }
        }
    }

    fn told_by_borders(&self, f: usize) -> Told {
        if f == 0 {
            return Told::AsItIs;
        }
        if self.map.clearance[f] < NARROW * self.options.snap.max(1e-8) {
            return Told::Nothing;
        }
        let mut border: Vec<usize> = self.round(f).collect();
        if !self.strays(f, &border, STRAY) {
            return Told::AsItIs;
        }
        border.sort_by(|&x, &y| {
            ccmp(self.half_edge_length(y), self.half_edge_length(x)).then(x.cmp(&y))
        });
        // Of the borders where what is seen changes, and of all.
        let mut vote = [Votes::default(), Votes::default()];
        let mut any = [Votes::default(), Votes::default()];
        for h in self.longest_of_each_curve(&border) {
            let length = self.half_edge_length(h);
            for t in &self.map.segments[h / 2].tags {
                let Some((eta, inner, outer)) = self.both_sides(h, t) else {
                    continue;
                };
                for m in 0..2 {
                    let (a, b) = (visible_hit(&inner, m), visible_hit(&outer, m));
                    let differ = match (a, b) {
                        (Some(a), Some(b)) if a.face == b.face => {
                            let s = &self.faces[a.face];
                            at(s, a.u, a.v).distance(&at(s, b.u, b.v))
                                > 5.0 * reach(s, &a, 2.0 * eta) + self.options.zeps
                        }
                        (None, None) => false,
                        _ => true,
                    };
                    any[m].add(a, length);
                    if differ {
                        vote[m].add(a, length);
                    }
                }
            }
        }
        let mut label = [self.visible[0][f], self.visible[1][f]];
        let mut changed = false;
        for m in 0..2 {
            let votes = if vote[m].all < 0.2 * any[m].all {
                &any[m]
            } else {
                &vote[m]
            };
            // Nobody can tell: a sheet that turns over right there, or two that nearly touch.
            let Some(seen) = votes.most() else {
                return Told::Nothing;
            };
            if seen.map(|h| h.face) != label[m].map(|h| h.face) {
                label[m] = seen;
                changed = true;
            }
        }
        if changed && label[0].is_some() == label[1].is_some() {
            Told::Seen(label)
        } else {
            Told::AsItIs
        }
    }

    /// Whether the true curves stray from the chords round a region by more than `part` of how far its inside is
    /// from its border.
    pub(super) fn strays(&self, f: usize, border: &[usize], part: f64) -> bool {
        border.iter().any(|&h| {
            let Some(t) = self.map.segments[h / 2].tags.first() else {
                return false;
            };
            let (p, q) = (
                self.map.points[self.map.tail(h)],
                self.map.points[self.map.head(h)],
            );
            let m = self.curve_xy(t.k, (t.t0 + t.t1) / 2.0);
            let off = ((m[0] - p[0]) * (q[1] - p[1]) - (m[1] - p[1]) * (q[0] - p[0])).abs();
            off / self.half_edge_length(h).max(1e-300) > part * self.map.clearance[f]
        })
    }

    /// The first two half edges of each curve, 14 at most.
    fn longest_of_each_curve(&self, border: &[usize]) -> Vec<usize> {
        let mut taken: BTreeMap<usize, usize> = BTreeMap::new();
        let mut r = Vec::new();
        for &h in border {
            let mut take = false;
            for t in &self.map.segments[h / 2].tags {
                let n = taken.entry(t.k).or_default();
                take |= *n < 2;
                *n += 1;
            }
            if take {
                r.push(h);
            }
            if r.len() >= 14 {
                break;
            }
        }
        r
    }

    /// The layers right beside a true curve on both sides, left of half edge `h` first, and how far from the curve
    /// (mm). None where they are not known.
    fn both_sides(&self, h: usize, t: &Tag) -> Option<(f64, Vec<Hit>, Vec<Hit>)> {
        let middle = (t.t0 + t.t1) / 2.0;
        let p = self.curve_xy(t.k, middle);
        let d = self.curve_direction(t.k, middle);
        let mut n = d[0].hypot(d[1]);
        if n < 1e-300 {
            return None;
        }
        if (t.t1 > t.t0) == (h & 1 == 1) {
            n = -n;
        }
        let (nx, ny) = (-d[1] / n, d[0] / n);
        let eta = between(self.room(h) * 0.3, 1e-2 * self.options.snap, 2e-6);
        let look = |p: Vec2| {
            let quick = self.hits(p, None);
            if self.sane(&quick) {
                quick
            } else {
                self.hits_all(p, None)
            }
        };
        let inner = look([p[0] + nx * eta, p[1] + ny * eta]);
        let outer = look([p[0] - nx * eta, p[1] - ny * eta]);
        (self.sane(&inner) && self.sane(&outer)).then_some((eta, inner, outer))
    }

    /// Fills `region_of`, `border`, `kinds`, `owners`, `heights`, `needed`.
    ///
    /// Everything about a border is the same along a stretch of one curve between the same two regions, as long as
    /// nothing else ends on it: it is decided once, from a few of its segments.
    pub fn find_borders(&mut self) -> Step {
        let ne = self.map.segments.len();
        let mut pieces = Vec::with_capacity(ne);
        for (e, piece) in each(ne, |e| self.piece(e)).into_iter().enumerate() {
            let Some(piece) = piece else {
                let p = self.map.points[self.map.segments[e].a];
                wrong_at!(p, [true; 2], "a stretch of the map belongs to no curve");
            };
            pieces.push(piece);
        }
        pieces.sort_by(|x, y| {
            x.with
                .cmp(&y.with)
                .then(ccmp(x.at, y.at))
                .then(x.e.cmp(&y.e))
        });
        let stretches: Vec<&[Piece]> = pieces
            .chunk_by(|x, y| x.with == y.with && self.goes_on(x.e, y.e))
            .collect();
        let verdicts = each(stretches.len(), |i| self.decide(stretches[i]));

        let mut border = [vec![false; ne], vec![false; ne]];
        let mut kinds = [vec![Kind::default(); ne], vec![Kind::default(); ne]];
        let mut owners = [
            vec![[Side::default(); 2]; ne],
            vec![[Side::default(); 2]; ne],
        ];
        let mut heights = [vec![[0f64; 2]; ne], vec![[0f64; 2]; ne]];
        let mut needed = self.needed;
        for (stretch, verdict) in stretches.iter().zip(verdicts) {
            let (gap, verdict) = verdict?;
            needed = needed.max(gap);
            for (m, verdict) in verdict.into_iter().enumerate() {
                let Some(verdict) = verdict else { continue };
                for piece in *stretch {
                    border[m][piece.e] = true;
                    kinds[m][piece.e] = verdict.kind;
                    owners[m][piece.e] = along_segment(verdict.owners, piece.along);
                    heights[m][piece.e] = along_segment(verdict.z, piece.along);
                }
            }
        }
        self.needed = self
            .layers_in
            .iter()
            .map(|h| widest_gap(h))
            .fold(needed, f64::max);
        let regions = self.map.loops.len();
        self.region_of = [0, 1].map(|m| {
            let open = (0..ne).filter(|&e| !border[m][e]);
            joined(
                regions,
                open.map(|e| (self.map.region[2 * e], self.map.region[2 * e + 1])),
            )
        });
        (self.border, self.kinds, self.owners, self.heights) = (border, kinds, owners, heights);
        Ok(())
    }

    /// None if no curve runs along it.
    fn piece(&self, e: usize) -> Option<Piece> {
        let tags = &self.map.segments[e].tags;
        let lead = tags.iter().min_by_key(|t| t.k)?;
        let along = lead.t1 > lead.t0;
        let others = || tags.iter().map(|t| t.k).filter(|&k| k != lead.k);
        let second = others().min();
        let [left, right] =
            along_segment([self.map.region[2 * e], self.map.region[2 * e + 1]], along);
        let rest = others().filter(|&k| Some(k) != second).map(|k| k + 1).sum();
        let with = Company {
            lead: lead.k,
            second,
            others: rest,
            left,
            right,
        };
        Some(Piece {
            with,
            at: (lead.t0 + lead.t1) / 2.0,
            e,
            along,
        })
    }

    /// Whether segment `f` begins where `e` ends, and nothing else does.
    fn goes_on(&self, e: usize, f: usize) -> bool {
        let (p, q) = (&self.map.segments[e], &self.map.segments[f]);
        let common = [p.a, p.b].into_iter().find(|&v| v == q.a || v == q.b);
        common.is_some_and(|v| self.map.out[v].len() == 2)
    }

    /// What the segments of one stretch are borders of, by direction (None: of nothing), and the travel (mm) that
    /// closes the gap between what is seen on one side from above and on the other from below.
    fn decide(&self, stretch: &[Piece]) -> Step<(f64, [Option<Verdict>; 2])> {
        let nothing = Ok((0.0, [None, None]));
        if !stretch
            .first()
            .is_some_and(|q| self.covered[q.with.left] || self.covered[q.with.right])
        {
            return nothing;
        }
        let Some(piece) = self.roomiest(stretch) else {
            return nothing;
        };
        let e = piece.e;
        let segment = &self.map.segments[e];
        let Some(lead) = segment.tags.iter().rfind(|t| t.k == piece.with.lead) else {
            let p = self.map.points[segment.a];
            wrong_at!(p, [true; 2], "a stretch of the map belongs to no curve");
        };
        let middle = (lead.t0 + lead.t1) / 2.0;
        let c = self.curve_xy(lead.k, middle);
        let mut d = self.curve_direction(lead.k, middle);
        let mut n = d[0].hypot(d[1]);
        if lead.t1 < lead.t0 {
            n = -n;
        }
        if n.is_nan() || n.abs() <= 1e-300 {
            let (p, q) = (self.map.points[segment.a], self.map.points[segment.b]);
            d = [q[0] - p[0], q[1] - p[1]];
            n = d[0].hypot(d[1]);
        }
        let limits = self.limits(e, c, [d[0] / n, d[1] / n])?;
        let [below, above] = &limits;
        let mut gap = 0f64;
        if let ([Some(l0), Some(r0)], [Some(l1), Some(r1)]) = (below, above) {
            gap = gap.max(r0.p.z() - l1.p.z()).max(l0.p.z() - r1.p.z());
        }
        Ok((
            gap,
            [
                self.verdict(piece, 0, below, c),
                self.verdict(piece, 1, above, c),
            ],
        ))
    }

    /// The segment of a stretch where both sides have the most room: towards a tapering end the regions get thinner
    /// than the chords stray.
    fn roomiest<'a>(&self, stretch: &'a [Piece]) -> Option<&'a Piece> {
        let n = stretch.len();
        let middle = stretch.get(n / 2)?;
        let mut best = (-1.0, middle);
        for j in 1..=9 {
            let piece = &stretch[(n * j / 10).min(n - 1)];
            let e = piece.e;
            let room = |h: usize| {
                if self.covered[self.map.region[h]] {
                    self.room(h)
                } else {
                    1.0
                }
            };
            let mut wide = room(2 * e).min(room(2 * e + 1)).min(1e-2);
            let segment = &self.map.segments[e];
            let (p, q) = (self.map.points[segment.a], self.map.points[segment.b]);
            // At the tip of a fold its two sheets come together: nothing can be told there.
            for t in &segment.tags {
                let k = &self.curves[t.k];
                if k.fold {
                    for end in [k.ta, k.tb] {
                        let tip = self.curve_xy(t.k, end);
                        wide = wide.min(distance([(p[0] + q[0]) / 2.0, (p[1] + q[1]) / 2.0], tip));
                    }
                }
            }
            wide += 1e-9 * distance(p, q) - 1e-12 * e.abs_diff(middle.e) as f64 / (1.0 + e as f64);
            if wide > best.0 {
                best = (wide, piece);
            }
        }
        Some(best.1)
    }

    /// The sheets seen on each side of segment `e`, followed to the point `c` of a curve that runs along it, in
    /// direction `d`.
    fn limits(&self, e: usize, c: Vec2, d: Vec2) -> Step<Limits> {
        let mut r = Limits::default();
        for side in 0..2 {
            let f = self.map.region[2 * e + side];
            if !self.covered[f] {
                continue;
            }
            let n = if side == 0 {
                [-d[1], d[0]]
            } else {
                [d[1], -d[0]]
            };
            let wide = self.room(2 * e + side);
            for (m, r) in r.iter_mut().enumerate() {
                let Some(label) = self.visible[m][f] else {
                    wrong_at!(
                        c,
                        only(m),
                        "a part of the outline is seen from one side only"
                    );
                };
                let s = &self.faces[label.face];
                let followed = steps(self.options.snap, wide).into_iter().find_map(|eta| {
                    let beside = [c[0] + n[0] * eta, c[1] + n[1] * eta];
                    let b = self.seen_from(&label, m, beside)?;
                    let at = self.follow(s, &b, c, eta)?;
                    Some((at, Pnt2d::new(b.u, b.v)))
                });
                let sure = followed.is_some();
                let from = followed.map(|x| x.1);
                let (q, p) = (followed.map(|x| x.0))
                    .or_else(|| self.lift_by(e, side == 0, &label, m, c))
                    .unwrap_or((Pnt2d::new(label.u, label.v), Pnt::new(c[0], c[1], label.z)));
                r[side] = Some(Limit {
                    label,
                    sure,
                    q,
                    p,
                    from,
                });
            }
        }
        Ok(r)
    }

    /// None where there is no border.
    fn verdict(
        &self,
        piece: &Piece,
        m: usize,
        limits: &[Option<Limit>; 2],
        c: Vec2,
    ) -> Option<Verdict> {
        let side = |i: usize| {
            limits[i].as_ref().map_or((Side::default(), 0.0), |l| {
                (self.curve_at(piece, i == 0, l, m, c), l.p.z())
            })
        };
        let (left, right) = (side(0), side(1));
        let made = |kind: Kind, owners: [Side; 2]| {
            let z = along_segment([left.1, right.1], piece.along);
            Some(Verdict {
                kind,
                owners: along_segment(owners, piece.along),
                z,
            })
        };
        let mut owners = [left.0, right.0];
        let [Some(a), Some(b)] = limits else {
            return made(Kind::Outline, owners);
        };
        let one_face = a.label.face == b.label.face;
        if !one_face && !(a.sure && b.sure) {
            let own = [
                self.own(piece.e, true, &a.label, m),
                self.own(piece.e, false, &b.label, m),
            ];
            if own[0].k.is_some() && own[0].k == own[1].k {
                return made(Kind::Shared, own);
            }
        }
        let dz = a.p.distance(&b.p);
        if one_face {
            if owners[0].k.is_none() && owners[1].k.is_none() {
                return None;
            }
            // The two sides of a line in which a face crosses itself come together in a tip, at one place of the
            // face.
            let slit =
                owners[0].k.is_some() && owners[0].k == owners[1].k && owners[0].ks != owners[1].ks;
            // Right beside the tip of a fold its two sheets are one above the other as well, but one of them ends
            // there.
            let is_same_end = owners[0].k == owners[1].k;
            let s = &self.faces[a.label.face];
            if !slit && (dz < EXACT || (is_same_end && upright(s, a.q, b.q, c, 0.0))) {
                return None;
            }
        }
        if owners[0].k.is_some() && owners[0].k == owners[1].k {
            if owners[0].ks != owners[1].ks {
                return made(Kind::Shared, owners);
            }
            // Both cannot end at the same side of it: that is the one it lies on.
            for (i, owner) in owners.iter_mut().enumerate() {
                if self.lies_left(piece, *owner) != Some(i == 0) {
                    (owner.k, owner.ks) = (None, 0);
                }
            }
        }
        made(Kind::Wall, owners)
    }

    fn lies_left(&self, piece: &Piece, side: Side) -> Option<bool> {
        let k = side.k?;
        let t = (self.map.segments[piece.e].tags.iter()).find(|t| t.k == k)?;
        let is_left = self.sheet_is_left(&self.curves[k], side.ks, (t.t0 + t.t1) / 2.0);
        Some(is_left == (t.t1 > t.t0))
    }

    /// The curve of its face that a sheet ends at over point `c` of a segment, held against where it really ends
    /// there.
    fn curve_at(&self, piece: &Piece, left: bool, limit: &Limit, m: usize, c: Vec2) -> Side {
        let face = limit.label.face;
        let s = &self.faces[face];
        let mut best = 1e300;
        let mut side = Side {
            face: Some(face),
            k: None,
            ks: 0,
        };
        for t in &self.map.segments[piece.e].tags {
            let k = &self.curves[t.k];
            // Of two curves that run together in the map, the middles need not lie together.
            let mut middle = (t.t0 + t.t1) / 2.0;
            if t.k != piece.with.lead {
                middle = between(self.closest(t.k, middle, c), t.t0.min(t.t1), t.t0.max(t.t1));
            }
            let p = self.curve_point(k, middle);
            for (j, _) in sheets_on(k, face, m) {
                let mut off = p.distance(&limit.p);
                // An edge lies on its faces only as exactly as the part has it. Where a face is nearly upright that
                // is much more in height.
                let loose = self.looseness(k, middle);
                let q = self.curve_uv(k, j, middle);
                let steep = s.normal_z(q.x(), q.y()).abs();
                let steep = if steep.is_nan() { 1.0 } else { steep };
                let tol = EXACT + 3.0 * loose + ((3.0 * loose + ASIDE) / steep.max(1e-7)).min(5e-3);
                let is_left = (self.sheet_is_left(k, j, middle) == (t.t1 > t.t0)) == left;
                // Where a face stands upright along its curve, the way back from the sheet can end anywhere above
                // or below the curve. The way from there to the place where the sheet was seen says as much.
                let is_seen = |seen: Pnt2d| upright(s, seen, q, c, 3.0 * loose);
                if off >= tol && (is_seen(limit.q) || (is_left && limit.from.is_some_and(is_seen)))
                {
                    off = 0.5 * tol;
                }
                if !is_left {
                    off += 0.5 * tol; // a seam has the same face on both sides
                }
                if off < tol && off < best {
                    best = off;
                    side = Side {
                        face: Some(face),
                        k: Some(t.k),
                        ks: j,
                    };
                }
            }
        }
        side
    }
}

#[cfg(test)]
mod tests {
    use std::sync::Arc;

    use occt_check::Analyzer;
    use occt_geom::BSplineCurve;
    use occt_topo::brep::tool;
    use occt_topo::{top_exp, topods, Builder, Explorer, Location, Shape, ShapeEnum};

    use super::super::locate::tests::{layer, sphere};
    use super::super::mend::polyhedron;
    use super::super::{Grid, Options, PlanarMap, Segment};
    use super::*;

    /// Two squares side by side, `a` wide each. Regions: 0 outside, 1 left, 2 right. Segment 0 is between them, 1
    /// to 3 go round the left one and 4 to 6 round the right one. All run the way of their curve.
    fn two_squares(a: f64) -> Sweep {
        let points: Vec<Vec2> = [[0, 0], [1, 0], [2, 0], [0, 1], [1, 1], [2, 1]]
            .map(|p| p.map(|x| f64::from(x) * a))
            .into();
        let ends = [(1, 4), (0, 1), (0, 3), (3, 4), (1, 2), (2, 5), (4, 5)];
        let segments: Vec<Segment> = (ends.iter().enumerate())
            .map(|(k, &(a, b))| Segment {
                a,
                b,
                tags: vec![Tag {
                    k,
                    t0: 0.0,
                    t1: 1.0,
                }],
            })
            .collect();
        let region = vec![1, 2, 1, 0, 0, 1, 0, 1, 2, 0, 2, 0, 0, 2];
        let mut next = vec![usize::MAX; 14];
        for round in [
            vec![2, 0, 7, 5],
            vec![8, 10, 13, 1],
            vec![3, 4, 6, 12, 11, 9],
        ] {
            for (i, &h) in round.iter().enumerate() {
                next[h] = round[(i + 1) % round.len()];
            }
        }
        let mut out = vec![Vec::new(); 6];
        for (i, &(a, b)) in ends.iter().enumerate() {
            out[a].push(2 * i);
            out[b].push(2 * i + 1);
        }
        let frame = Grid {
            x0: -a,
            y0: -a,
            h: a / 2.0,
            nx: 9,
            ny: 9,
            ..Grid::default()
        };
        let mut border_grid = frame.clone();
        border_grid.build(7, |i, emit| {
            let (p, q) = (points[ends[i].0], points[ends[i].1]);
            for cy in frame.cy(p[1])..=frame.cy(q[1]) {
                for cx in frame.cx(p[0])..=frame.cx(q[0]) {
                    emit(cy * frame.nx + cx);
                }
            }
        });
        let map = PlanarMap {
            points,
            segments,
            next,
            region,
            out,
            loops: vec![vec![3], vec![2], vec![8]],
            ..Default::default()
        };
        Sweep {
            map,
            border_grid,
            ..Sweep::default()
        }
    }

    #[test]
    fn steps_go_down_and_then_up() {
        let close = |r: Vec<f64>, to: &[f64]| {
            assert_eq!(r.len(), to.len(), "{r:?}");
            assert!(
                r.iter().zip(to).all(|(a, b)| (a / b - 1.0).abs() < 1e-9),
                "{r:?}"
            );
        };
        close(
            steps(1e-8, 1.0),
            &[1e-6, 1e-7, 1e-8, 1e-9, 1e-10, 1e-5, 1e-4, 1e-3],
        );
        close(steps(1e-8, 1e-7), &[3e-8, 3e-9, 3e-10]);
        close(steps(1e-8, 0.0), &[1e-10]);
    }

    #[test]
    fn seen_first_from_either_side() {
        let h = [
            layer(3, 0.0, -1),
            layer(4, 1.0, 1),
            layer(5, 2.0, -1),
            layer(6, 3.0, 1),
        ];
        assert_eq!(
            [0, 1].map(|m| visible_hit(&h, m).map(|q| q.face)),
            [Some(3), Some(6)]
        );
        assert!(visible_hit(&h[..1], 1).is_none());
    }

    #[test]
    fn gaps_along_the_move() {
        let of = |z: &[(f64, i32)]| z.iter().map(|&(z, s)| layer(0, z, s)).collect::<Vec<_>>();
        assert_eq!(
            widest_gap(&of(&[
                (0.0, -1),
                (1.0, 1),
                (3.0, -1),
                (4.0, 1),
                (4.5, -1),
                (5.0, 1)
            ])),
            2.0
        );
        assert_eq!(
            widest_gap(&of(&[
                (0.0, -1),
                (1.0, -1),
                (2.0, 1),
                (3.0, -1),
                (4.0, 1),
                (5.0, 1)
            ])),
            0.0
        );
    }

    #[test]
    fn regions_without_a_border_between_them_are_one() {
        assert_eq!(
            joined(6, [(4, 5), (2, 4), (3, 1)].into_iter()),
            [0, 1, 2, 1, 2, 2]
        );
    }

    /// A region with three corners, by chords `high` over the line between two of them. Its true borders lie `off`
    /// over it at most.
    fn sliver(high: f64, off: f64) -> Sweep {
        let long = 1e-5;
        let points = vec![[0.0, 0.0], [long, 0.0], [long / 2.0, high]];
        let line = |a: Vec2, b: Vec2| {
            let (a, b) = (Pnt::new(a[0], a[1], 0.0), Pnt::new(b[0], b[1], 0.0));
            let way = occt_gp::Dir::from_xyz(b.xyz() - a.xyz()).unwrap();
            Curve {
                c: Some(std::sync::Arc::new(
                    occt_geom::Line::from_pnt_dir(a, way).into(),
                )),
                tb: a.distance(&b),
                ..Curve::default()
            }
        };
        let top = [long / 2.0, off];
        let curves = vec![
            line(points[0], points[1]),
            line(points[1], top),
            line(top, points[0]),
        ];
        let segments = (0..3)
            .map(|k| Segment {
                a: k,
                b: (k + 1) % 3,
                tags: vec![Tag {
                    k,
                    t0: 0.0,
                    t1: curves[k].tb,
                }],
            })
            .collect();
        let map = PlanarMap {
            points,
            segments,
            next: vec![2, 5, 4, 1, 0, 3],
            region: vec![1, 0, 1, 0, 1, 0],
            loops: vec![vec![1], vec![0]],
            clearance: vec![0.0, high / 3.0],
            ..Default::default()
        };
        let mut s = Sweep {
            map,
            curves,
            covered: vec![false, true],
            visible: [0, 1].map(|m| vec![None, Some(layer(0, 0.0, facing(m)))]),
            ..Sweep::default()
        };
        s.options.snap = 1e-9;
        s
    }

    #[test]
    fn a_region_that_only_the_chords_make_is_a_line() {
        for (off, is_line) in [(-1e-9, true), (1e-12, true), (1e-9, false)] {
            assert_eq!(sliver(5e-8, off).is_a_line(1, false), is_line, "{off}");
        }
        let mut s = sliver(5e-8, -1e-10);
        s.drop_lines([1].into());
        assert!(!s.covered[1] && s.visible.iter().all(|seen| seen[1].is_none()));
    }

    /// Two slabs one above the other, joined at the back. In front all their edges lie over one line of the map;
    /// but the two between the slabs swing out by `wide` for 3.4e-6 mm, less than they are loose.
    fn slabs(wide: f64) -> Shape {
        let side = [
            [0.0, 0.0],
            [10.0, 0.0],
            [10.0, 6.0],
            [0.0, 6.0],
            [0.0, 5.0],
            [8.0, 5.0],
            [8.0, 1.0],
            [0.0, 1.0],
        ];
        let points: Vec<Pnt> = [0.0, 8.0]
            .iter()
            .flat_map(|&x| side.map(|[y, z]| Pnt::new(x, y, z)))
            .collect();
        let mut faces = vec![vec![2, 1, 0, 7, 6, 5, 4, 3], (8..16).collect()];
        faces.extend((0..8).map(|i| vec![i, (i + 1) % 8, (i + 1) % 8 + 8, i + 8]));
        let slabs = polyhedron(&points, &faces).unwrap();
        for e in Explorer::find(&slabs, ShapeEnum::Edge) {
            let e = topods::edge(&e).unwrap();
            let (from, to) = top_exp::vertices(&e, false);
            let (p, q) = (tool::pnt(&from), tool::pnt(&to));
            let is_between = p.z() == q.z() && [1.0, 5.0].contains(&p.z());
            if is_between && p.y() == 0.0 && q.y() == 0.0 {
                let at = |x: f64, y: f64| Pnt::new(x, y, p.z());
                let swings = [at(4.0, 0.0), at(4.0 + 1.7e-6, -wide), at(4.0 + 3.4e-6, 0.0)];
                let knots = vec![0.0, 4.0, 4.0 + 1.7e-6, 4.0 + 3.4e-6, 8.0];
                let poles = [&[p][..], &swings, &[q]].concat();
                let c = BSplineCurve::new(poles, knots, vec![2, 1, 1, 1, 2], 1, false).unwrap();
                let c = Some(Arc::new(c.into()));
                (Builder.update_edge_curve(&e, c, &Location::default(), 1e-7)).unwrap();
            }
        }
        slabs
    }

    #[test]
    fn a_strip_beside_loose_edges_that_begins_above_where_it_ends_is_not_there() -> Step {
        for wide in [0.0, 1.5e-8] {
            let slabs = slabs(wide);
            assert!(Analyzer::new(&slabs, true)?.is_valid_shape()?);
            let mut s = Sweep {
                options: Options {
                    snap: 1e-9,
                    ..Options::default()
                },
                ..Sweep::default()
            };
            let swept = s.run(&slabs, 20.0)?;
            assert!((1..s.map.loops.len()).all(|f| !s.is_upside_down(f)));
            assert!(Analyzer::new(&swept, true)?.is_valid_shape()?);
            assert_eq!(Explorer::find(&swept, ShapeEnum::Face).count(), 6);
        }
        Ok(())
    }

    #[test]
    fn a_region_that_begins_from_one_side_only_is_torn() {
        // What begins at the three borders of the region: the face as it is seen from below, or its other sheet as
        // well.
        let torn = |signs: &[i32]| {
            let mut s = sliver(5e-8, 1e-9);
            for k in &mut s.curves {
                let side = |&sgn: &i32| CurveSide {
                    face: 0,
                    sgn,
                    left: true,
                    pc: None,
                };
                k.s = signs.iter().map(side).collect();
            }
            s.is_torn(1)
        };
        assert!(torn(&[-1]) && torn(&[1]));
        assert!(!torn(&[-1, 1]) && !torn(&[]));
    }

    #[test]
    fn a_fold_is_round() {
        // Beside the outline of a ball its sheet rises like the root of the way.
        for dx in [1e-8f64, 1e-4] {
            let r = round_fold(&sphere(), Pnt2d::new(0.3, 0.0), dx);
            assert!((r / (2.0 * dx).sqrt() - 1.0).abs() < 1e-9);
        }
    }

    #[test]
    fn the_way_round_a_ball_at_its_outline_is_not_upright_but_the_one_up_is() {
        let s = sphere();
        let from = Pnt2d::new(0.0, 0.0);
        assert!(!upright(&s, from, Pnt2d::new(0.1, 0.0), [1.0, 0.0], 0.0));
        assert!(upright(
            &s,
            from,
            Pnt2d::new(std::f64::consts::TAU, 1e-5),
            [1.0, 0.0],
            0.0
        ));
    }

    #[test]
    fn room_is_the_free_way_ahead() {
        let s = two_squares(4e-3);
        for h in [0, 1, 2, 5, 7, 8, 10, 13] {
            assert!((s.room(h) - 4e-3).abs() < 1e-12, "{h}: {}", s.room(h));
        }
        assert_eq!(s.room(3), 1.0);
        assert_eq!(two_squares(1.0).room(0), FAR);
    }

    #[test]
    fn a_piece_knows_what_lies_left_of_its_curve() {
        let mut s = two_squares(1.0);
        s.map.segments[0].tags = vec![
            Tag {
                k: 9,
                t0: 0.0,
                t1: 1.0,
            },
            Tag {
                k: 4,
                t0: 1.0,
                t1: 0.5,
            },
            Tag {
                k: 7,
                t0: 0.0,
                t1: 1.0,
            },
        ];
        let p = s.piece(0).unwrap();
        assert_eq!(
            p.with,
            Company {
                lead: 4,
                second: Some(7),
                others: 10,
                left: 2,
                right: 1
            }
        );
        assert!(!p.along && p.at == 0.75);
        s.map.segments[0].tags.clear();
        assert!(s.piece(0).is_none());
        assert!(s.goes_on(2, 3) && s.goes_on(4, 5) && !s.goes_on(1, 4) && !s.goes_on(1, 6));
    }

    /// A flat slab whose top is two faces, a disc of radius 10 in a plate. Under it a cylinder leans, and its fold
    /// ends on its rim `d` mm beside the seam between the two (outside of the disc for less than 0): rim and fold
    /// leave a sliver there, and the seam cuts it. Labelled by a search at one place in every region, with folds
    /// that nobody sees.
    fn over_a_leaning_rod(d: f64, angle: f64) -> Sweep {
        let mut c = crate::new_ctx(crate::Digests {
            mesh_key: |_, _| false,
            face_key: |_| [0; 32],
        });
        let mut c = c.pin_mut();
        let c = c.as_mut().get_mut();
        let plate = c.box3(60.0, 60.0, 4.0).unwrap();
        let plate = c.translate(plate, -30.0, -30.0, 10.0).unwrap();
        let disc = c.cylinder(20.0, 6.0).unwrap();
        let disc = c.translate(disc, 0.0, 0.0, 8.0).unwrap();
        let whole = c.fuse(plate, disc).unwrap();
        let rod = c.cylinder(3.0, 12.0).unwrap();
        let rod = c.rotate(rod, 1.0, 0.0, 0.0, 0.6).unwrap();
        let (y, x) = angle.sin_cos();
        let rod = (c.translate(
            rod,
            10.0 * x - 1.5 - d,
            10.0 * y + 12.0 * 0.6f64.sin(),
            -2.0,
        ))
        .unwrap();
        let whole = c.fuse(whole, rod).unwrap();
        let mut s = Sweep::default();
        s.options.folded = true;
        s.load(&crate::context::private_copy(c.shape(whole).unwrap()).unwrap())
            .unwrap();
        s.own_faces = s.faces.len();
        s.make_curves().unwrap();
        s.take_cuts();
        s.arrange().unwrap();
        s.make_locator();
        s.label_regions().unwrap();
        s.label_slivers().unwrap();
        s
    }

    /// The regions whose label from above is the face on the other side of the seam.
    fn beyond_the_seam(s: &Sweep) -> Vec<usize> {
        let top = |p: Vec2| visible_hit(&s.layers(p), 1).map(|h| h.face);
        let (disc, plate) = (top([-5.0, -5.0]), top([-25.0, -25.0]));
        assert!(disc.is_some() && plate.is_some() && disc != plate);
        let is_wrong = |f: &usize| {
            let seen = s.visible[1][*f].map(|h| h.face);
            let aside = |h: usize| {
                let t = s.map.segments[h / 2].tags.first()?;
                let [x, y] = s.curve_xy(t.k, (t.t0 + t.t1) / 2.0);
                Some(x.hypot(y) - 10.0).filter(|r| r.abs() > 1e-9)
            };
            let sides: Vec<f64> = s.round(*f).filter_map(aside).collect();
            let is_inside = sides.iter().all(|r| *r < 0.0);
            (is_inside && seen == plate)
                || (!is_inside && sides.iter().all(|r| *r > 0.0) && seen == disc)
        };
        (1..s.map.loops.len()).filter(is_wrong).collect()
    }

    #[test]
    fn a_sliver_at_a_seam_over_a_hidden_fold_shows_the_face_it_lies_on() {
        let mut found = 0;
        for i in 0..12 {
            let d = -8.4e-3 * 0.7f64.powi(i);
            let by_borders = over_a_leaning_rod(d, -0.5);
            let wrong = beyond_the_seam(&by_borders);
            found += wrong.len();
            let mut s = by_borders;
            s.settle_labels();
            assert_eq!(beyond_the_seam(&s), [], "{d}");
            // What is seen beside the sliver tells it too: not over the seam, but over the fold and the rim, which
            // nobody sees.
            let mut s = over_a_leaning_rod(d, -0.5);
            s.carry_labels(wrong.into_iter().collect());
            assert_eq!(beyond_the_seam(&s), [], "{d}");
        }
        assert!(found >= 6, "{found}: these were no slivers");
    }

    #[test]
    fn a_region_that_is_not_decided_takes_the_label_beside_its_longest_border() {
        let label = |face: usize| Some(layer(face, 0.0, 1));
        let undecided = |seen: Option<Hit>| {
            let mut s = two_squares(1.0);
            s.covered = vec![false, true, true];
            s.visible = [vec![None, label(5), label(7)], vec![None, None, seen]];
            s
        };
        // The left square has three sides to the outside.
        let mut s = undecided(label(8));
        s.label_slivers().unwrap();
        assert!(!s.covered[1] && s.visible[0][1].is_none());
        // With its other sides against itself only the right one is left.
        let mut s = undecided(label(8));
        s.map.region = vec![1, 2, 1, 1, 1, 1, 1, 1, 2, 0, 2, 0, 0, 2];
        s.label_slivers().unwrap();
        assert!(s.covered[1]);
        assert_eq!(
            [0, 1].map(|m| s.visible[m][1].map(|h| h.face)),
            [Some(7), Some(8)]
        );
        let mut s = undecided(None);
        s.map.region = vec![1, 2, 1, 1, 1, 1, 1, 1, 2, 2, 2, 2, 2, 2];
        assert!(matches!(
            s.label_slivers(),
            Err(crate::swept::Stop::Wrong(_, Some(_)))
        ));
    }

    #[test]
    fn most_of_the_border_decides() {
        let mut v = Votes::default();
        assert!(v.most().is_none());
        v.add(Some(layer(1, 0.0, 1)), 1.0);
        v.add(None, 1.5);
        v.add(Some(layer(1, 9.0, 1)), 1.0);
        assert_eq!(v.most().flatten().map(|h| (h.face, h.z)), Some((1, 0.0)));
        v.add(None, 1.0);
        assert!(matches!(v.most(), Some(None)));
    }
}
