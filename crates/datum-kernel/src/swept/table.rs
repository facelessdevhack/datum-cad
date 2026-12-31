//! The corners, each made once for all borders that end in it: one place in space, and its place on every face there.
//!
//! Which ends of borders belong together is told by the order of the map, not by how near they are to each other. Between a
//! border and the next one round a region there is one place of that region's face. And an edge that two faces share is one
//! line in space, so its ends are for both. The front and the back of a wall have nothing in common, however low it is;
//! where it runs out alone they follow each other round the same region. Only corners above each other that are no farther
//! apart than they are known to are one all the same: [`is_one`].
//!
//! The place comes from what is exact there: the end of an edge or a fold, a place on it, or where two of them meet in
//! space. Every other face has its place where it is nearest to that one in space. It is read off a face over a place of the
//! map only where none of the borders in the corner runs along a curve of its own face: on one that stands nearly upright a
//! millionth of a mm sideways is much in height.

use std::collections::BTreeMap;

use occt_geom::geom2d::GeomCurve2d;
use occt_geom::GeomCurve;
use occt_gp::{Pnt, Pnt2d, Vec3};

use super::corners::NOTHING;
use super::fit::{beside, foot, is_one_place};
use super::mend::STEEPEST;
use super::{distance, each, Curve, Fitted, Kind, Life, Side, Sweep};

/// Corners not so many times as far from each other as they are missed by are one.
pub(super) const WITHIN: f64 = 1.5;

/// mm. Curves that border one face and run together in the map to where they meet are no farther from each other on the way
/// there.
const TOGETHER: f64 = 1e-6;
/// Part of a curve that is nothing.
const TINY: f64 = 1e-9;
/// mm. No first stretch of two curves that leave a corner as one line in the map is longer.
const STRETCH: f64 = 5e-2;
/// mm. An end of a border that is no farther from where it should be is there.
const NEAR: f64 = 1e-10;

/// Numbers that belong together: each knows the least one of its group, by way of others.
pub(super) struct Groups(Vec<usize>);

impl Groups {
    pub fn new(n: usize) -> Groups {
        Groups((0..n).collect())
    }

    pub fn of(&mut self, mut x: usize) -> usize {
        while self.0[x] != x {
            self.0[x] = self.0[self.0[x]];
            x = self.0[x];
        }
        x
    }

    pub fn join(&mut self, a: usize, b: usize) {
        let (a, b) = (self.of(a), self.of(b));
        self.0[a.max(b)] = a.min(b);
    }
}

/// An end of a border of a face.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
pub(super) struct End {
    pub chain: usize,
    /// Seen from below (0) or from above (1).
    pub m: usize,
    /// The face lies left (0) or right (1) of the chain.
    pub side: usize,
    /// Where the chain's curve begins (0) or ends (1).
    pub end: usize,
}

impl End {
    fn number(self) -> usize {
        8 * self.chain + 4 * self.m + 2 * self.side + self.end
    }
    fn of(n: usize) -> End {
        End {
            chain: n / 8,
            m: n / 4 % 2,
            side: n / 2 % 2,
            end: n % 2,
        }
    }
    /// The end of the border that half chain `q` is for the region on its left: where it arrives (`last`) or leaves.
    pub fn left_of(q: usize, m: usize, last: bool) -> End {
        End {
            chain: q / 2,
            m,
            side: q & 1,
            end: usize::from(last != (q & 1 == 1)),
        }
    }
}

#[derive(Clone, Copy, Debug)]
pub(super) struct Corner {
    /// None as long as nothing says where it is on the part but the faces that are drawn over the place of the map.
    pub p: Option<Pnt>,
    /// How far from it (mm) the curves and faces are that end there, at most.
    pub off: f64,
    /// Seen from below (0) or from above (1), and its point of the map.
    pub m: usize,
    pub node: usize,
}

/// Whether two corners so far (mm) from each other are one, if what ends there misses them by `off`. The only place that
/// decides this: for corners one above the other, for borders between two, and for walls that would be divided. With a
/// number of its own in each of them, one would keep what another drops.
pub(super) fn is_one(apart: f64, off: f64) -> bool {
    apart < NOTHING + WITHIN * off
}

#[derive(Clone, Debug, Default)]
pub(super) struct Table {
    pub corners: Vec<Corner>,
    /// By the number of the end: the corner, and its place on the face, once that is known.
    of: Vec<Option<(usize, Option<Pnt2d>)>>,
    /// Where the other border of the same face ends in the corner, for an end that no curve of the face leads there.
    beside: Vec<Option<Pnt2d>>,
}

impl Table {
    pub fn at(&self, e: End) -> Option<usize> {
        self.of.get(e.number()).copied().flatten().map(|x| x.0)
    }

    /// Signed height (left minus right, mm) of the open end of a wall that closes at a tip.
    pub fn tip_height(&self, chain: usize, m: usize) -> Option<f64> {
        let ends = |end| {
            let at = |side| {
                self.at(End {
                    chain,
                    m,
                    side,
                    end,
                })
            };
            Some((at(0)?, at(1)?))
        };
        let (a, b) = ends(0)?;
        let (c, d) = ends(1)?;
        let (left, right) = match (a == b, c == d) {
            (true, false) => (c, d),
            (false, true) => (a, b),
            _ => return None,
        };
        let (left, right) = (self.corners[left], self.corners[right]);
        let h = left.p?.z() - right.p?.z();
        (!is_one(h.abs(), left.off + right.off)).then_some(h)
    }

    /// Where an end is, in space and on its face, if that is known.
    pub fn place(&self, e: End) -> Option<(Pnt, Pnt2d)> {
        let (corner, q) = self.of.get(e.number()).copied().flatten()?;
        Some((self.corners[corner].p?, q?))
    }
}

/// A curve of the part, or a fold, that ends or passes in a corner.
#[derive(Clone, Copy, Debug)]
pub(super) struct Through {
    pub k: usize,
    pub ks: usize,
    pub t: f64,
    pub p: Pnt,
    /// The number of the end of the curve that is there, if one is.
    pub g: Option<usize>,
    /// The border runs along the curve itself, not only beside it.
    is_own: bool,
    /// It runs beside it, and its own curve ends there: it cannot go anywhere else.
    is_held: bool,
    /// How far (mm) from there it may be all the same: the place was read off the border's own curve, and that one is loose.
    read_off: f64,
}

/// The ends that belong together, and of each the other end of the same face there, if it has one.
struct Together {
    ends: Vec<Vec<End>>,
    beside: Vec<Option<End>>,
}

impl Sweep {
    fn is_border(&self, e: End) -> bool {
        self.life[e.chain] == Life::Alive
            && self.borders_in(e.chain, e.m)
            && self.chains[e.chain].e[e.m][e.side].h.is_some()
    }

    /// Per border of a face, where it arrives in a corner: that end, and the one of the border that goes on from there round
    /// the same face.
    fn turns(&self) -> Vec<[End; 2]> {
        let mut turns = Vec::new();
        for q in 0..2 * self.chains.len() {
            occt_parallel::tick();
            for m in 0..2 {
                let here = End::left_of(q, m, true);
                if !self.is_border(here) {
                    continue;
                }
                let Some(next) = self.following(q, m) else {
                    continue;
                };
                let there = End::left_of(next, m, false);
                if self.is_border(there) && self.face_at(there) == self.face_at(here) {
                    turns.push([here, there]);
                }
            }
        }
        turns
    }

    /// The ends of borders by the corner they belong to.
    fn ends_together(&self) -> Together {
        let n = 8 * self.chains.len();
        let mut groups = Groups::new(n);
        let mut beside = vec![None; n];
        for [here, there] in self.turns() {
            // Two curves of the face that do not meet are two corners: there the face itself goes up from one to the other.
            let curves = [here, there].map(|e| self.curve_through(e));
            if let [Some(a), Some(b)] = curves {
                if !self.is_one_place(&a, &b) {
                    continue;
                }
            }
            groups.join(here.number(), there.number());
            beside[here.number()] = Some(there);
            beside[there.number()] = Some(here);
        }
        for (chain, c) in self.chains.iter().enumerate() {
            for end in 0..2 {
                let [left, right] = [0, 1].map(|side| End {
                    chain,
                    m: c.m,
                    side,
                    end,
                });
                if c.kind == Kind::Shared && self.is_border(left) && self.is_border(right) {
                    groups.join(left.number(), right.number());
                }
            }
        }
        let mut place = vec![usize::MAX; n];
        let mut ends: Vec<Vec<End>> = Vec::new();
        for x in 0..n {
            let e = End::of(x);
            if !self.is_border(e) {
                continue;
            }
            let g = groups.of(x);
            if place[g] == usize::MAX {
                place[g] = ends.len();
                ends.push(Vec::new());
            }
            ends[place[g]].push(e);
        }
        Together { ends, beside }
    }

    pub(super) fn face_at(&self, e: End) -> Option<usize> {
        self.chains[e.chain].e[e.m][e.side].h.map(|h| h.face)
    }

    fn side_at(&self, e: End) -> Side {
        self.chains[e.chain].e[e.m][e.side].o
    }

    /// The end of a border as it was drawn, in space and on the face.
    pub(super) fn drawn_end(&self, e: End) -> Option<(Pnt, Pnt2d)> {
        let left = e.side == 0;
        let g: &Fitted = self.curve_of(e.chain, e.m, left);
        let (p, q) = if e.end == 0 {
            (g.a, &g.qa)
        } else {
            (g.b, &g.qb)
        };
        Some((p, *q.get(self.pc_index(e.chain, left))?))
    }

    /// The curve of its own face that a border runs along, where it ends.
    pub(super) fn curve_through(&self, e: End) -> Option<Through> {
        let c = &self.chains[e.chain];
        let own = self.side_at(e);
        let k = own.k?;
        let curve = &self.curves[k];
        let mut t = c.param_of_end(e.end);
        if k != c.curve {
            let xy = self.curve_xy(c.curve, t);
            let from = (self.param_at(2 * e.chain + e.end, k))
                .unwrap_or_else(|| self.closest_guess(k, curve.ta, xy));
            t = self.closest(k, from, xy);
        }
        let g = [curve.ta, curve.tb].iter().position(|&end| end == t);
        Some(Through {
            k,
            ks: own.ks,
            t,
            p: self.curve_point(curve, t),
            g: g.map(|end| curve.g[end]),
            is_own: k == c.curve,
            is_held: k != c.curve && {
                let (along, end) = (&self.curves[c.curve], c.param_of_end(e.end));
                end == along.ta || end == along.tb
            },
            read_off: if k == c.curve {
                0.0
            } else {
                self.missed_aside(e) * self.rise(curve, t)
            },
        })
    }

    /// How far aside (mm, in the map) the end of a border may be: as far as its curve is loose there, or, where that ends,
    /// as it misses the corner that it has in common with others.
    fn missed_aside(&self, e: End) -> f64 {
        let c = &self.chains[e.chain];
        let Some(k) = self.curves.get(c.curve) else {
            return 0.0;
        };
        let t = c.param_of_end(e.end);
        let end = [k.ta, k.tb].iter().position(|&end| end == t);
        let missed = end.and_then(|end| {
            let p = self.ends.get(k.g[end])?;
            Some(distance([p.x(), p.y()], self.place(k, t)))
        });
        self.looseness(k, t).max(missed.unwrap_or(0.0))
    }

    /// How far (mm) a curve goes in space at `t` while it goes 1 mm in the map.
    fn rise(&self, k: &Curve, t: f64) -> f64 {
        let d = self.speed(k, t);
        let (long, wide) = (d.magnitude(), d.x().hypot(d.y()));
        if long > 0.0 {
            long / wide.max(long / STEEPEST)
        } else {
            1.0
        }
    }

    /// How the curve goes in space, per unit of its parameter.
    fn speed(&self, k: &Curve, t: f64) -> Vec3 {
        let h = (k.tb - k.ta) * 1e-6;
        let (from, to) = (k.ta.max(t - h), k.tb.min(t + h));
        let way = Vec3::from_points(&self.curve_point(k, from), &self.curve_point(k, to));
        way * (1.0 / (to - from))
    }

    /// How loose (mm) the edges are, at most, that end at point `v` of the map or were cut there, but for curve `k`. The
    /// lines in which faces cross are no edges.
    fn cut_by(&self, m: usize, v: usize, k: usize) -> f64 {
        let is_edge = |curve: &Curve| self.edges.get(curve.edge).is_some_and(|e| e.v.is_some());
        let is_other = |q: usize, curve: &Curve| {
            self.life[q / 2] == Life::Alive && self.chains[q / 2].curve != k && is_edge(curve)
        };
        self.loosest_at(m, v, is_other).unwrap_or(0.0)
    }

    /// How far (mm) two faces miss each other, at most, at a line between them that ends at point `v` of the map or was cut
    /// there. None if there is no such line.
    pub(super) fn missed_between(&self, m: usize, v: usize, faces: [usize; 2]) -> Option<f64> {
        let is_between = |_, curve: &Curve| {
            let is_beside = |f: &usize| curve.s.iter().any(|side| side.face == *f);
            faces.iter().all(is_beside)
        };
        self.loosest_at(m, self.node_of(v), is_between)
    }

    /// How loose (mm) the curves are, at most, that end at point `v` of the map or were cut there, and that `counts` says
    /// yes to: to a half chain and its curve. A fold is on one face and never loose. None if there are none.
    fn loosest_at(
        &self,
        m: usize,
        v: usize,
        counts: impl Fn(usize, &Curve) -> bool,
    ) -> Option<f64> {
        let ways = self.around[m].get(&v).into_iter().flatten();
        let these = ways.filter_map(|&q| {
            let curve = self.curves.get(self.chains[q / 2].curve)?;
            let end = self.chains[q / 2].param_of_end(q % 2);
            (!curve.fold && counts(q, curve)).then(|| self.looseness(curve, end))
        });
        these.reduce(f64::max)
    }

    /// How far (mm) an edge of the part is from its faces at place `t`, and they from each other. Nothing on a fold.
    pub(super) fn looseness(&self, k: &Curve, t: f64) -> f64 {
        if k.fold {
            return 0.0;
        }
        let at = self.curve_point(k, t);
        let line = k.c.iter().filter_map(|c| c.d0(t).ok());
        let sides = k.s.iter().filter_map(|side| {
            let q = side.pc.as_ref()?.d0(t).ok()?;
            Some(self.faces[side.face].at(q))
        });
        let far = line.chain(sides).map(|p| p.distance(&at));
        far.filter(|x| x.is_finite()).fold(0.0, f64::max)
    }

    /// Whether two curves are at one place in space, as exactly as the edges among them are known.
    fn is_one_place(&self, a: &Through, b: &Through) -> bool {
        let apart = a.p.distance(&b.p);
        (a.g.is_some() && a.g == b.g)
            || apart <= NOTHING
            || apart
                <= NOTHING
                    + self.looseness(&self.curves[a.k], a.t)
                    + self.looseness(&self.curves[b.k], b.t)
                    + a.read_off
                    + b.read_off
    }

    /// Where two curves come nearest to each other in space, from these places on: their parameters, and how far (mm) apart
    /// they are there.
    fn meet_in_space(&self, a: &Through, b: &Through) -> ([f64; 2], f64) {
        let k = [&self.curves[a.k], &self.curves[b.k]];
        let mut t = [a.t, b.t];
        let mut best = (t, a.p.distance(&b.p));
        for _ in 0..30 {
            let p = [self.curve_point(k[0], t[0]), self.curve_point(k[1], t[1])];
            let r = Vec3::from_points(&p[0], &p[1]);
            let far = r.magnitude();
            if far < best.1 {
                best = (t, far);
            }
            if far.is_nan() || far < 1e-12 {
                break;
            }
            let (u, v) = (self.speed(k[0], t[0]), self.speed(k[1], t[1]));
            let (uu, uv, vv) = (u.dot(&u), u.dot(&v), v.dot(&v));
            let det = uu * vv - uv * uv;
            if det.is_nan() || det <= 1e-12 * uu * vv {
                break;
            }
            let (ru, rv) = (r.dot(&u), r.dot(&v));
            let step = [(ru * vv - rv * uv) / det, (ru * uv - rv * uu) / det];
            let before = t;
            for j in 0..2 {
                t[j] = (t[j] + step[j]).max(k[j].ta).min(k[j].tb);
            }
            if (0..2).all(|j| (t[j] - before[j]).abs() < 1e-15 * (k[j].tb - k[j].ta)) {
                break;
            }
        }
        best
    }

    /// Where two curves that border one face at a corner really meet: the only place that decides this. They cross in the
    /// map, but where they leave a corner tangent to each other as seen from there, their first stretch is one line in the
    /// map, and it does not say where on it they do. None if they are at one place already, or do not meet.
    fn real_meeting(&self, a: &Through, b: &Through) -> Option<[f64; 2]> {
        if a.k == b.k {
            // One of them went to where it meets another curve, or to the end of this one, or is where another curve ends
            // that it runs along. Round a ring the two ends of it are at one corner.
            let is_known = |x: &Through| (x.g.is_some(), x.is_held);
            let t = if is_known(b) > is_known(a) { b.t } else { a.t };
            let is_ring = a.g.is_some() && b.g.is_some();
            let far = distance(self.curve_xy(a.k, a.t), self.curve_xy(b.k, b.t));
            return (a.t != b.t && !is_ring && far < STRETCH).then_some([t, t]);
        }
        if (a.g.is_some() && a.g == b.g) || a.p.distance(&b.p) < 1e-10 {
            return None;
        }
        let (t, far) = self.meet_in_space(a, b);
        let loose =
            self.looseness(&self.curves[a.k], t[0]) + self.looseness(&self.curves[b.k], t[1]);
        if t == [a.t, b.t] || far > NOTHING + loose {
            return None;
        }
        // On the way there nothing lies between them.
        let is_together = (1..=4).all(|i| {
            let w = f64::from(i) / 4.0;
            let x = self.curve_xy(a.k, a.t + (t[0] - a.t) * w);
            let s = self.closest(b.k, b.t + (t[1] - b.t) * w, x);
            distance(self.curve_xy(b.k, s), x) <= TOGETHER
        });
        is_together.then_some(t)
    }

    /// Parameter of the shared vertex at this end of a near-upright border.
    fn shared_end(&self, x: &Through, y: &Through, end: usize) -> Option<f64> {
        let k = &self.curves[x.k];
        if !x.is_own
            || !y.is_own
            || x.k == y.k
            || x.g.is_some()
            || y.g? != k.g[end]
            || k.fold
            || self.curves[y.k].fold
            || x.p.distance(&y.p) <= NOTHING
        {
            return None;
        }
        let at = if end == 1 { k.tb } else { k.ta };
        let xy = self.curve_xy(x.k, x.t);
        if distance(xy, self.curve_xy(x.k, at)) > NOTHING
            || self.curve_point(k, at).distance(&y.p) > NOTHING
        {
            return None;
        }
        let (mut a, last) = (x.t.min(at), x.t.max(at));
        let first = k.base.partition_point(|&t| t <= a);
        let cuts = k.base[first..].iter().copied().take_while(|&t| t < last);
        for b in cuts.chain([last]) {
            occt_parallel::ticks(4);
            for i in 1..=4 {
                let t = a + (b - a) * (f64::from(i) / 4.0);
                if distance(xy, self.curve_xy(x.k, t)) > NOTHING {
                    return None;
                }
            }
            a = b;
        }
        Some(at)
    }

    /// Moves the corners where two curves of one face pass to where these meet. Whether there was one to move.
    fn move_to_meetings(&mut self) -> bool {
        let mut to: BTreeMap<usize, BTreeMap<usize, f64>> = BTreeMap::new(); // corner of the map, curve
        let mut ends_on: BTreeMap<usize, Vec<f64>> = BTreeMap::new(); // curve -> where borders end on it
        for (i, c) in self.chains.iter().enumerate() {
            if self.life[i] == Life::Alive {
                ends_on.entry(c.curve).or_default().extend([c.ta, c.tb]);
            }
        }
        // Where something else ends on the way there, such as at an edge in front that hides the rest, the corner stays.
        let is_free = |x: &Through, t: f64| {
            let (from, to) = (x.t.min(t), x.t.max(t));
            let hair = TINY * (self.curves[x.k].tb - self.curves[x.k].ta);
            let on_way = |&s: &f64| s > from + hair && s < to - hair;
            !ends_on
                .get(&x.k)
                .is_some_and(|ends| ends.iter().any(on_way))
        };
        let turns = self.turns();
        let found = each(turns.len(), |i| {
            let [here, there] = turns[i];
            let (a, b) = (self.curve_through(here)?, self.curve_through(there)?);
            let t = self
                .shared_end(&a, &b, here.end)
                .map(|t| [t, b.t])
                .or_else(|| self.shared_end(&b, &a, there.end).map(|t| [a.t, t]))
                .or_else(|| self.real_meeting(&a, &b))?;
            // The borders go on to there, not back over themselves: at the other end of a narrow region they do not meet.
            let goes_on = |e: End, x: &Through, t: f64| {
                let along = if e.end == 1 { t - x.t } else { x.t - t };
                let k = &self.curves[x.k];
                self.chains[e.chain].curve != x.k || along > -TINY * (k.tb - k.ta)
            };
            let is_open = is_free(&a, t[0]) && is_free(&b, t[1]);
            let is_ahead = goes_on(here, &a, t[0]) && goes_on(there, &b, t[1]);
            // Two stretches of one curve that lap over each other end at one place, whichever goes back.
            if !is_open || !(is_ahead || a.k == b.k) {
                return None;
            }
            let v = self.node_of(self.chains[here.chain].point_of_end(here.end));
            Some((v, [(a.k, t[0]), (b.k, t[1])]))
        });
        for (v, both) in found.into_iter().flatten() {
            let known = to.entry(v).or_default();
            for (k, t) in both {
                known.entry(k).or_insert(t);
            }
        }
        let mut moved = false;
        for (i, end) in (0..self.chains.len()).flat_map(|i| [(i, 0), (i, 1)]) {
            let c = &self.chains[i];
            let v = self.node_of(c.point_of_end(end));
            let Some(known) = to.get(&v).filter(|_| self.life[i] == Life::Alive) else {
                continue;
            };
            let (k, was) = (&self.curves[c.curve], c.param_of_end(end));
            let t = match (known.get(&c.curve), known.first_key_value()) {
                (Some(&t), _) => t,
                // What only passes by goes along, in the map.
                (None, Some((&other, &t))) if was != k.ta && was != k.tb => {
                    self.closest(c.curve, was, self.curve_xy(other, t))
                }
                _ => continue,
            };
            if t != was {
                *self.chains[i].param_of_end_mut(end) = t;
                moved = true;
            }
        }
        for (v, known) in to {
            if let Some((&k, &t)) = known.first_key_value() {
                self.node_xy[v] = self.curve_xy(k, t);
            }
        }
        moved
    }

    /// Puts the corners where their curves meet, drops what has no length then, and fills `table`.
    pub(super) fn make_corners(&mut self) {
        for _ in 0..8 {
            // First what has no length: with it two points are one, and what ends there moves as one.
            let dropped = self.drop_points();
            self.sort_corners();
            let moved = self.move_to_meetings();
            if !moved && !dropped {
                break;
            }
        }
        self.fill_table();
    }

    pub(super) fn fill_table(&mut self) {
        let Together { ends, beside } = self.ends_together();
        let made = each(ends.len(), |i| self.corner_of(&ends[i]));
        let mut table = Table {
            corners: Vec::with_capacity(ends.len()),
            of: vec![None; 8 * self.chains.len()],
            beside: vec![None; 8 * self.chains.len()],
        };
        for (ends, (corner, places)) in ends.iter().zip(made) {
            for (e, q) in ends.iter().zip(&places) {
                table.of[e.number()] = Some((table.corners.len(), *q));
                let other = beside[e.number()].filter(|_| q.is_none());
                table.beside[e.number()] =
                    other.and_then(|x| places[ends.iter().position(|&y| x == y)?]);
            }
            table.corners.push(corner);
        }
        self.table = table;
        self.join_near_corners();
    }

    /// The corner that these ends have, and the place of each end on its face.
    fn corner_of(&self, ends: &[End]) -> (Corner, Vec<Option<Pnt2d>>) {
        let first = ends[0];
        let node = self.node_of(self.chains[first.chain].point_of_end(first.end));
        let curves: Vec<Option<Through>> = ends.iter().map(|&e| self.curve_through(e)).collect();
        // A border that runs beside its face's own curve goes by where that curve ends for the others. But the two ends of a
        // ring are in one corner, and on a face that goes round they are two places.
        let own = |x: Through| {
            let same = |y: &&Through| y.k == x.k && y.is_own;
            let others = curves.iter().flatten().find(same).map(|y| y.t);
            let is_end = x.is_own && x.g.is_some();
            let t = others.filter(|_| !is_end).unwrap_or(x.t);
            self.curve_uv(&self.curves[x.k], x.ks, t)
        };
        let on_curve: Vec<Option<Pnt2d>> = curves.iter().map(|x| x.map(own)).collect();
        // The place that is nearest to all others.
        let all: Vec<&Through> = curves.iter().flatten().collect();
        let mut at: Vec<Pnt> = all.iter().map(|x| x.p).collect();
        for (e, q) in ends.iter().zip(&on_curve) {
            if let (Some(face), Some(q)) = (self.face_at(*e), q) {
                at.push(self.faces[face].at(*q));
            }
        }
        let farthest = |p: &Pnt| at.iter().map(|q| p.distance(q)).fold(0.0, f64::max);
        let mut best: Option<(bool, f64, Pnt)> = None;
        for x in &all {
            // An end of a curve is what all others end at.
            let now = (x.g.is_none(), farthest(&x.p), x.p);
            if best.is_none_or(|b| (now.0, now.1) < (b.0, b.1)) {
                best = Some(now);
            }
        }
        // It is known no better than what it was read off, or was cut by, or than a curve that ends there misses the corner
        // that it has in common with others.
        let known = |x: &&Through| match x.g {
            _ if !x.is_own => x.read_off,
            Some(g) => self.ends.get(g).map_or(0.0, |p| p.distance(&x.p)),
            None => self.cut_by(first.m, node, x.k),
        };
        let known = all.iter().map(known).fold(0.0, f64::max);
        let corner = Corner {
            p: best.map(|b| b.2),
            off: best.map_or(0.0, |b| b.1.max(known)),
            m: first.m,
            node,
        };
        (corner, on_curve)
    }

    /// What the table does not know before the borders are drawn. A corner that only faces have, over a place of the map, is
    /// where the first border was drawn to end, or where a curve of its face passes there, if that is one of these places.
    /// And a face that no curve of it leads to a corner has the place nearest to that.
    pub(super) fn take_drawn_corners(&mut self) {
        let mut table = std::mem::take(&mut self.table);
        let mut points = vec![Vec::new(); self.merged_into.len()]; // corner of the map -> its points
        for v in 0..points.len() {
            points[self.node_of(v)].push(v);
        }
        for x in 0..table.of.len() {
            let Some((corner, None)) = table.of[x] else {
                continue;
            };
            let Some((p, q)) = self.drawn_end(End::of(x)) else {
                continue;
            };
            let known = table.corners[corner];
            if let (None, Some(f)) = (known.p, self.face_at(End::of(x))) {
                let steep = self.faces[f].normal_z(q.x(), q.y()).abs();
                let off = self.missed_aside(End::of(x)) / steep.max(1.0 / STEEPEST);
                table.corners[corner].off = known.off.max(off);
            }
            let at = known.p.unwrap_or_else(|| {
                let face = self.face_at(End::of(x));
                let curve = face.and_then(|f| self.curve_beside(&points[known.node], f, q));
                curve.unwrap_or(p)
            });
            table.corners[corner].p = Some(at);
            let face = self.face_at(End::of(x)).map(|f| &self.faces[f]);
            // Unless the face is not there all the way to where its other border ends: where it lies over itself, another
            // part of it comes to the corner.
            if let (Some(s), Some(other)) = (face, table.beside[x]) {
                let other = beside(s, other, q);
                let (u, v) = foot(s, at, (q.x(), q.y()));
                let own = Pnt2d::new(u, v);
                let way = (1..8).map(|i| {
                    let w = f64::from(i) / 8.0;
                    let on = Pnt2d::from_xy(own.xy() * (1.0 - w) + other.xy() * w);
                    s.at(on).distance(&at)
                });
                if way.fold(0.0, f64::max) <= NOTHING + 2.0 * s.at(own).distance(&at) {
                    table.of[x] = Some((corner, Some(other)));
                    continue;
                }
            }
            let q = match face {
                Some(s) if p.distance(&at) >= NEAR => {
                    let (u, v) = foot(s, at, (q.x(), q.y()));
                    let q = Pnt2d::new(u, v);
                    let off = s.at(q).distance(&at);
                    table.corners[corner].off = table.corners[corner].off.max(off);
                    q
                }
                _ => q,
            };
            table.of[x] = Some((corner, Some(q)));
        }
        self.table = table;
        self.join_near_corners();
    }

    /// Makes one of two corners over one point of the map that are no farther apart than they are known to: a wall between
    /// them would be made of what the faces miss each other by. The place is that of the one that is known best.
    fn join_near_corners(&mut self) {
        let mut table = std::mem::take(&mut self.table);
        let mut over: BTreeMap<(usize, usize), Vec<(usize, Pnt)>> = BTreeMap::new();
        for (x, c) in table.corners.iter().enumerate() {
            if let Some(p) = c.p {
                over.entry((c.m, c.node)).or_default().push((x, p));
            }
        }
        let mut groups = Groups::new(table.corners.len());
        let mut any = false;
        for all in over.values_mut().filter(|all| all.len() > 1) {
            all.sort_by(|a, b| a.1.z().total_cmp(&b.1.z()).then(a.0.cmp(&b.0)));
            for w in all.windows(2) {
                // Each of them may be off by as much as it is known to.
                let off = w.iter().map(|&(x, _)| table.corners[x].off).sum();
                if is_one(w[0].1.distance(&w[1].1), off) {
                    groups.join(w[0].0, w[1].0);
                    any = true;
                }
            }
        }
        if !any {
            self.table = table;
            return;
        }
        let mut best: Vec<usize> = (0..table.corners.len()).collect();
        for x in 0..best.len() {
            let g = groups.of(x);
            if table.corners[x].off < table.corners[best[g]].off {
                best[g] = x;
            }
        }
        let was = table.corners.clone();
        for of in &mut table.of {
            let Some((x, _)) = *of else { continue };
            let to = best[groups.of(x)];
            if let (true, Some(p), Some(q)) = (to != x, was[x].p, was[to].p) {
                let c = &mut table.corners[to];
                c.off = c.off.max(was[x].off + p.distance(&q));
            }
        }
        for n in 0..table.of.len() {
            let Some((x, place)) = table.of[n] else {
                continue;
            };
            let to = best[groups.of(x)];
            let (Some(p), Some(q)) = (was[x].p, was[to].p) else {
                continue;
            };
            let place = match (self.face_at(End::of(n)), place) {
                (Some(f), Some(at)) if to != x && p.distance(&q) >= NEAR => {
                    let s = &self.faces[f];
                    let (u, v) = foot(s, q, (at.x(), at.y()));
                    let c = &mut table.corners[to];
                    c.off = c.off.max(s.at(Pnt2d::new(u, v)).distance(&q));
                    Some(Pnt2d::new(u, v))
                }
                _ => place,
            };
            table.of[n] = Some((to, place));
        }
        // Without those that nothing ends in any more.
        let mut number = vec![usize::MAX; was.len()];
        let mut left = Vec::new();
        for of in table.of.iter_mut().flatten() {
            if number[of.0] == usize::MAX {
                number[of.0] = left.len();
                left.push(table.corners[of.0]);
            }
            of.0 = number[of.0];
        }
        table.corners = left;
        self.table = table;
    }

    /// A border that only passes over face `f` can end a hair beyond the edge of that, at place `q`. Then its end is where a
    /// curve of the face passes one of these points of the map, if the face goes on upright from the one to the other.
    fn curve_beside(&self, points: &[usize], f: usize, q: Pnt2d) -> Option<Pnt> {
        let s = &self.faces[f];
        if self.inside(f, q.x(), q.y()) {
            return None;
        }
        let o = s.at(q);
        let mut best: Option<(f64, Pnt)> = None;
        for (&v, &h) in points
            .iter()
            .flat_map(|v| self.map.out[*v].iter().map(move |h| (v, h)))
        {
            for tag in &self.map.segments[h / 2].tags {
                let k = &self.curves[tag.k];
                let Some(t) = self.tag_param(h / 2, tag.k, v) else {
                    continue;
                };
                for side in (0..k.s.len()).filter(|&side| k.s[side].face == f) {
                    let there = self.curve_uv(k, side, t);
                    let p = self.curve_point(k, t);
                    let far = o.distance(&p);
                    if (o.x() - p.x()).hypot(o.y() - p.y()) > NOTHING {
                        continue;
                    }
                    if best.is_none_or(|b| far < b.0) && is_one_place(s, q, beside(s, there, q)) {
                        best = Some((far, p));
                    }
                }
            }
        }
        best.map(|b| b.1)
    }

    /// The corners that the borders end in that chain `i` is, or was when they were made.
    pub(super) fn corners_of(&self, i: usize) -> impl Iterator<Item = usize> + '_ {
        (0..8).filter_map(move |n| self.table.at(End::of(8 * i + n)))
    }

    /// How far (mm) the corners of chain `i` are missed by what ends there, at most.
    pub(super) fn missed_at(&self, i: usize) -> f64 {
        let off = self.corners_of(i).map(|x| self.table.corners[x].off);
        off.fold(0.0, f64::max)
    }

    /// The place that the table has for the end of a border, if the border was not drawn to there. None where it was, or
    /// where the table does not know one.
    pub(super) fn wrong_end(&self, e: End) -> Option<(Pnt, Pnt2d)> {
        let (p, q) = self.table.place(e)?;
        let is_there = self.drawn_end(e).is_some_and(|(a, b)| {
            let face = self.face_at(e).map(|f| &self.faces[f]);
            a.distance(&p) < NEAR && face.is_some_and(|s| s.at(b).distance(&s.at(q)) < 2.0 * NEAR)
        });
        (!is_there).then_some((p, q))
    }
}

#[cfg(test)]
mod tests {
    use std::sync::Arc;

    use occt_check::Analyzer;
    use occt_geom::{Line, Plane, Surface};
    use occt_gp::{gp, Ax1, Ax3, Dir, Trsf};
    use occt_prim::api::MakeOneAxis;
    use occt_topo::{Explorer, Shape, ShapeEnum};

    use super::super::locate::tests::patch;
    use super::super::mend::polyhedron;
    use super::super::mend::tests::slanted_box;
    use super::super::{Chain, End as Seen, Hit};
    use super::*;
    use crate::transforms::transformed;

    fn seen(face: usize) -> Seen {
        Seen {
            h: Some(Hit {
                face,
                u: 0.0,
                v: 0.0,
                z: 0.0,
                sgn: -1,
            }),
            ..Seen::default()
        }
    }

    /// Two borders round the points 0 and 1, with face 5 between them, and 6 and 7 beyond.
    fn two(kind: Kind) -> Sweep {
        let chain = |left, right, kind| Chain {
            va: 0,
            vb: 1,
            kind,
            e: [[left, right], [Seen::default(); 2]],
            ..Chain::default()
        };
        let mut s = Sweep {
            chains: vec![
                chain(seen(5), seen(6), kind),
                chain(seen(7), seen(5), Kind::Wall),
            ],
            life: vec![Life::Alive; 2],
            merged_into: vec![0, 1],
            ..Sweep::default()
        };
        s.around[0].insert(0, vec![0, 2]);
        s.around[0].insert(1, vec![1, 3]);
        s
    }

    fn tapered_wall(w: f64, h: f64) -> Sweep {
        let plane = |z: f64| {
            let axis = Ax3::new(
                Pnt::new(0.0, 0.0, z),
                Dir::new(z, 0.0, w).unwrap(),
                Dir::new(w, 0.0, -z).unwrap(),
            )
            .unwrap();
            let mut s = patch(Plane::new(axis).into(), [-1.0, 1.0, -1.0, 1.0], false);
            s.sign = -1.0;
            s.uv = vec![
                Pnt2d::new(-1.0, -1.0),
                Pnt2d::new(1.0, -1.0),
                Pnt2d::new(0.0, 1.0),
            ];
            s.p = s.uv.iter().map(|&q| s.at(q)).collect();
            s.t0 = vec![[0, 1, 2]];
            s.g = vec![s.normal_z(0.0, 0.0); 3];
            s.sn = vec![-1; 3];
            s
        };
        let corner = |node, z, off| Corner {
            p: Some(Pnt::new(if node == 0 { 0.0 } else { w }, 0.0, z)),
            off,
            m: 0,
            node,
        };
        let table = Table {
            corners: vec![
                corner(0, 0.0, 1e-6),
                corner(0, h, 1e-6),
                corner(1, 0.0, 0.03),
            ],
            of: vec![
                Some((0, None)),
                Some((2, None)),
                Some((1, None)),
                Some((2, None)),
            ],
            beside: vec![None; 4],
        };
        let line = Line::from_pnt_dir(gp::ORIGIN, gp::DX);
        let mut s = Sweep {
            faces: vec![plane(0.0), plane(h)],
            own_faces: 2,
            curves: vec![Curve {
                c: Some(Arc::new(line.into())),
                tb: w,
                ..Curve::default()
            }],
            chains: vec![Chain {
                kind: Kind::Wall,
                inside_left: true,
                tb: w,
                vb: 1,
                e: [[seen(0), seen(1)], [Seen::default(); 2]],
                ..Chain::default()
            }],
            life: vec![Life::Alive],
            merged_into: vec![0, 1],
            table,
            ..Sweep::default()
        };
        s.make_locator();
        s
    }

    #[test]
    fn a_resolved_open_end_keeps_the_wall_despite_the_loose_tip() -> super::super::Step {
        let mut s = tapered_wall(0.01, 0.02);
        s.geometry()?;
        assert!(s.chains[0].lo.wrong.is_none() && s.chains[0].hi.wrong.is_none());
        assert!(s.chains[0].flat.is_none());
        Ok(())
    }

    #[test]
    fn a_wall_whose_height_first_comes_from_its_drawn_end() -> super::super::Step {
        let mut s = tapered_wall(0.01, 0.02);
        s.table.corners[1].p = None;
        s.geometry()?;
        assert!(s.chains[0].flat.is_some());
        s.take_drawn_corners();
        assert!((s.table.tip_height(0, 0).unwrap() + 0.02).abs() < 1e-10);
        s.geometry()?;
        assert!(s.chains[0].flat.is_none());
        assert!(s.chains[0].inside_left);
        Ok(())
    }

    #[test]
    fn a_projected_height_within_fit_still_needs_both_sources_of_error() -> super::super::Step {
        let mut s = tapered_wall(0.01, 1.7e-6);
        s.options.grown = true;
        s.table.corners[0].off = 1e-7;
        s.table.corners[1].off = 1e-7;
        s.table.corners[2].off = 3e-6;
        s.geometry()?;
        let mut c = s.chains[0].clone();
        assert!(s.without_height(0, &c).is_none());
        c.hi.dev = 1.2e-6;
        assert!(s.without_height(0, &c).is_some());
        s.table.corners[2].off = 1e-8;
        s.table.corners[0].off = 1e-8;
        s.table.corners[1].off = 1e-8;
        assert!(s.without_height(0, &c).is_none());
        Ok(())
    }

    #[test]
    fn a_tip_cannot_force_an_inverted_wall_over_its_entire_length() -> super::super::Step {
        let mut s = tapered_wall(0.004, -0.002);
        s.table.corners[1].p = Some(Pnt::new(0.0, 0.0, 0.06));
        s.geometry()?;
        let c = &s.chains[0];
        assert!(c.lo.wrong.is_none() && c.hi.wrong.is_none());
        assert!(c.flat.is_some() || c.lo.a.z() <= c.hi.a.z());
        Ok(())
    }

    #[test]
    fn two_grown_edges_crossing_within_the_fit_share_a_seam() -> super::super::Step {
        use super::super::{fit::stretch, CurveSide};
        let w = 0.004;
        for h in [1.3e-5, 0.005] {
            let mut s = tapered_wall(w, h);
            s.options.grown = true;
            s.table.corners[2].off = 1e-8;
            s.chains[0].inside_left = false;
            s.curves.clear();
            for (face, z) in [0.0, h].into_iter().enumerate() {
                let tb = w.hypot(z);
                let line = Line::from_pnt_dir(Pnt::new(0.0, 0.0, z), Dir::new(w, 0.0, -z).unwrap());
                let pc = stretch(Pnt2d::new(0.0, 0.0), Pnt2d::new(tb, 0.0), 0.0, tb)?;
                s.curves.push(Curve {
                    c: Some(Arc::new(line.into())),
                    tb,
                    s: vec![CurveSide {
                        face,
                        sgn: -1,
                        pc: Some(pc),
                        left: face == 0,
                    }],
                    ..Curve::default()
                });
                s.chains[0].e[0][face].o = Side {
                    face: Some(face),
                    k: Some(face),
                    ks: 0,
                };
            }
            s.geometry()?;
            let c = &s.chains[0];
            assert!(c.lo.wrong.is_none() && c.hi.wrong.is_none());
            assert_eq!(c.flat.is_some(), h < 2e-5, "height {h}");
        }
        Ok(())
    }

    #[test]
    fn a_low_wall_keeps_the_order_measured_at_its_open_end() -> super::super::Step {
        let mut s = tapered_wall(0.04, 0.005);
        s.chains[0].inside_left = false;
        s.geometry()?;
        let c = &s.chains[0];
        assert!(c.flat.is_none() && c.inside_left && c.lo.a.z() < c.hi.a.z());
        Ok(())
    }

    fn crossing_wall(w: f64, h: f64, middle: f64) -> super::super::Step<Sweep> {
        let mut s = tapered_wall(w, h);
        let poles = [(0.0, h), (w / 2.0, middle), (w, 0.0)]
            .into_iter()
            .flat_map(|(x, z)| [-1.0, 1.0].map(|y| Pnt::new(x, y, z)))
            .collect::<Vec<_>>();
        let top = occt_geom::BSplineSurface::new(
            &poles,
            2,
            &[0.0, w],
            &[-1.0, 1.0],
            &[3, 3],
            &[2, 2],
            2,
            1,
            false,
            false,
        )?;
        let face = &mut s.faces[1];
        face.s = Arc::new(top.into());
        face.u0 = 0.0;
        face.su0 = 0.0;
        face.u1 = w;
        face.su1 = w;
        face.uv = vec![
            Pnt2d::new(0.0, -1.0),
            Pnt2d::new(w, -1.0),
            Pnt2d::new(w, 1.0),
            Pnt2d::new(0.0, 1.0),
        ];
        face.p = face.uv.iter().map(|&q| face.at(q)).collect();
        face.t0 = vec![[0, 1, 2], [0, 2, 3]];
        face.g = face
            .uv
            .iter()
            .map(|q| face.normal_z(q.x(), q.y()))
            .collect();
        face.sn = vec![-1; 4];
        s.make_locator();
        Ok(s)
    }

    #[test]
    fn a_crossing_within_the_corner_error_can_be_a_seam_only_at_small_heights() -> super::super::Step
    {
        for (middle, flat) in [(0.0002, true), (0.002, false)] {
            let mut s = crossing_wall(0.004, -4e-5, middle)?;
            s.options.grown = true;
            s.table.corners[2].off = 0.00086;
            s.geometry()?;
            let c = &s.chains[0];
            assert!(c.lo.wrong.is_none() && c.hi.wrong.is_none());
            assert!(c.split.is_some());
            assert_eq!(c.flat.is_some(), flat);
        }
        Ok(())
    }

    #[test]
    fn a_redrawn_crossing_keeps_the_seam_only_while_the_borders_still_cross() -> super::super::Step
    {
        for crosses in [true, false] {
            let mut s = if crosses {
                crossing_wall(0.004, -1e-5, 0.01)?
            } else {
                tapered_wall(0.004, 0.01)
            };
            let c = &mut s.chains[0];
            c.drawn = Some((c.ta, c.tb));
            c.flat = Some(c.e[0].map(|e| e.o));
            c.split = Some(c.tb);
            s.geometry()?;
            let c = &s.chains[0];
            assert_eq!(c.split.is_some(), crosses);
            assert_eq!(c.flat.is_some(), crosses);
        }
        Ok(())
    }

    #[test]
    fn a_crossing_near_the_open_end_keeps_the_order_in_the_middle() -> super::super::Step {
        let mut s = crossing_wall(0.04, -1e-5, 0.01)?;
        s.geometry()?;
        let c = &s.chains[0];
        assert!(c.lo.wrong.is_none() && c.hi.wrong.is_none());
        assert!(c.inside_left && c.flat.is_none());
        Ok(())
    }

    #[test]
    fn a_projected_border_remains_on_its_sheet_until_the_corners_are_known() -> super::super::Step {
        use super::super::{fit::stretch, CurveSide};
        let (w, h) = (2e-6, 0.02);
        let mut s = tapered_wall(w, h);
        let side = |face, from, to| -> super::super::Step<CurveSide> {
            let at = |u| Pnt2d::new(u, 0.0);
            Ok(CurveSide {
                face,
                sgn: -1,
                left: face == 0,
                pc: Some(stretch(at(from), at(to), 0.0, w)?),
            })
        };
        s.curves[0].s = vec![side(0, 0.0, w)?, side(1, h - w, w.hypot(h))?];
        s.table.corners[1].p = None;
        s.table.corners[2].off = 1e-6;
        s.chains[0].e[0][0].o = Side {
            face: Some(0),
            k: Some(0),
            ks: 0,
        };
        s.geometry()?;
        assert!(s.chains[0].lo.wrong.is_none() && s.chains[0].hi.wrong.is_none());
        s.take_drawn_corners();
        assert!(s.table.tip_height(0, 0).is_some());
        s.geometry()?;
        let c = &s.chains[0];
        assert!(c.flat.is_none() && c.e[0][1].o.k.is_none());
        assert!((c.hi.c.as_ref().unwrap().d0(c.hi.t0)?.z() - h).abs() < 1e-7);
        Ok(())
    }

    #[test]
    fn a_wall_can_be_narrower_than_its_tip_is_loose() {
        let mut table = tapered_wall(0.01, 0.02).table;
        assert_eq!(table.tip_height(0, 0), Some(-0.02));
        table.of.swap(0, 2);
        assert_eq!(table.tip_height(0, 0), Some(0.02));
        table.corners[1].off = 0.02;
        assert_eq!(table.tip_height(0, 0), None);
        table.corners[1].p = None;
        assert_eq!(table.tip_height(0, 0), None);
    }

    #[test]
    fn what_ends_round_one_region_or_on_one_edge_is_one_corner() {
        let corners = |s: &Sweep| s.ends_together().ends.len();
        let walls = two(Kind::Wall);
        let of = |s: &Sweep, chain, side| {
            let ends = s.ends_together().ends;
            let e = End {
                chain,
                m: 0,
                side,
                end: 0,
            };
            ends.iter().position(|x| x.contains(&e))
        };
        assert_eq!(of(&walls, 0, 0), of(&walls, 1, 1));
        assert_ne!(of(&walls, 0, 0), of(&walls, 0, 1));
        assert_eq!(corners(&walls), 6);
        let edge = two(Kind::Shared);
        assert_eq!(of(&edge, 0, 0), of(&edge, 0, 1));
        assert_eq!(corners(&edge), 4);
    }

    #[test]
    fn a_border_goes_to_where_the_curve_ends_that_the_next_one_runs_along() {
        let line = occt_geom::Line::from_pnt_dir(Pnt::new(0.0, 0.0, 0.0), occt_gp::gp::DX);
        let s = Sweep {
            curves: vec![Curve {
                c: Some(std::sync::Arc::new(line.into())),
                tb: 1.0,
                ..Curve::default()
            }],
            ..Sweep::default()
        };
        let at = |t: f64, end: Option<usize>, is_held: bool| Through {
            k: 0,
            ks: 0,
            t,
            p: Pnt::new(t, 0.0, 0.0),
            g: end,
            is_own: !is_held,
            is_held,
            read_off: 0.0,
        };
        let (a, b) = (at(0.5, None, false), at(0.500002, None, true));
        assert_eq!(s.real_meeting(&a, &b), Some([0.500002; 2]));
        assert_eq!(s.real_meeting(&b, &a), Some([0.500002; 2]));
        let end = at(0.500001, Some(7), false);
        assert_eq!(s.real_meeting(&end, &b), Some([0.500001; 2]));
    }

    #[test]
    fn only_a_shared_vertex_can_close_the_last_stretch_of_a_steep_edge() {
        let line = Line::from_pnt_dir(gp::ORIGIN, Dir::new(0.01, 0.0, 1.0).unwrap());
        let s = Sweep {
            curves: vec![
                Curve {
                    c: Some(std::sync::Arc::new(line.into())),
                    tb: 1.0,
                    g: [1, 2],
                    ..Curve::default()
                },
                Curve::default(),
            ],
            ..Sweep::default()
        };
        let a = Through {
            k: 0,
            ks: 0,
            t: 1.0 - 1e-5,
            p: s.curve_point(&s.curves[0], 1.0 - 1e-5),
            g: None,
            is_own: true,
            is_held: false,
            read_off: 0.0,
        };
        let b = Through {
            k: 1,
            t: 0.0,
            p: s.curve_point(&s.curves[0], 1.0),
            g: Some(2),
            ..a
        };
        assert_eq!(s.shared_end(&a, &b, 1), Some(1.0));
        assert_eq!(s.shared_end(&a, &Through { g: Some(3), ..b }, 1), None);
        assert_eq!(s.shared_end(&Through { t: 0.9, ..a }, &b, 1), None);
        assert_eq!(s.shared_end(&Through { is_own: false, ..a }, &b, 1), None);
    }

    #[test]
    fn corners_nearer_than_they_are_known_are_one() {
        // Two corners at point 0, `high` apart. What ends in the lower one misses it by 2e-6.
        let corners = |high: f64| {
            let mut s = two(Kind::Wall);
            let corner = |z: f64, off: f64| Corner {
                p: Some(Pnt::new(0.0, 0.0, z)),
                off,
                m: 0,
                node: 0,
            };
            let mut of = vec![None; 16];
            (of[0], of[2]) = (Some((0, None)), Some((1, None)));
            s.table = Table {
                corners: vec![corner(0.0, 2e-6), corner(high, 0.0)],
                of,
                beside: vec![None; 16],
            };
            s.join_near_corners();
            s.table.corners
        };
        let one = corners(1e-6);
        // Known no better than all that is in it now.
        assert_eq!(one.len(), 1);
        assert_eq!(one[0].p.map(|p| p.z()), Some(1e-6));
        assert!((one[0].off - 3e-6).abs() < 1e-12);
        assert_eq!(corners(1e-5).len(), 2);
        assert!(is_one(0.0, 0.0) && !is_one(1e-6, 0.0) && is_one(1e-6, 1e-6));
    }

    #[test]
    fn two_corners_may_both_be_off() {
        let mut s = two(Kind::Wall);
        let corner = |z: f64| Corner {
            p: Some(Pnt::new(0.0, 0.0, z)),
            off: 1e-6,
            m: 0,
            node: 0,
        };
        let mut of = vec![None; 16];
        (of[0], of[2]) = (Some((0, None)), Some((1, None)));
        s.table = Table {
            corners: vec![corner(0.0), corner(3e-6)],
            of,
            beside: vec![None; 16],
        };
        s.join_near_corners();
        assert_eq!(s.table.corners.len(), 1);
    }

    #[test]
    fn a_corner_is_known_no_better_than_its_edge_misses_it() {
        let mut s = two(Kind::Wall);
        let line = Line::from_pnt_dir(Pnt::new(0.0, 0.0, 0.0), gp::DX);
        s.curves = vec![Curve {
            c: Some(Arc::new(line.into())),
            tb: 1.0,
            g: [0, 1],
            ..Curve::default()
        }];
        // The corner that the edge has in common with others lies 1e-6 beside its end, the one at its other end right on it.
        s.ends = vec![Pnt::new(0.0, 1e-6, 0.0), Pnt::new(1.0, 0.0, 0.0)];
        let level = || Surface::Plane(Plane::new(Ax3::from_pnt_dir(gp::ORIGIN, gp::DZ)));
        s.faces = (0..6)
            .map(|_| patch(level(), [0.0, 1.0, 0.0, 1.0], false))
            .collect();
        s.node_xy = vec![[0.0, 0.0], [1.0, 0.0]];
        let own = Side {
            face: Some(5),
            k: Some(0),
            ks: 0,
        };
        (s.chains[0].tb, s.chains[0].e[0][0].o) = (1.0, own);
        let off = |end: usize| {
            let e = End {
                chain: 0,
                m: 0,
                side: 0,
                end,
            };
            s.corner_of(&[e]).0.off
        };
        assert!((off(0) - 1e-6).abs() < 1e-12 && off(1) < 1e-12);
    }

    #[test]
    fn every_border_ends_in_its_corner() -> super::super::Step {
        let mut s = Sweep::default();
        s.run(&slanted_box(), 20.0)?;
        let mut count = 0;
        for x in 0..8 * s.chains.len() {
            let e = End::of(x);
            if !s.is_border(e) {
                continue;
            }
            count += 1;
            let (p, q) = s.table.place(e).expect("every end has a corner");
            let (a, b) = s.drawn_end(e).expect("every border is drawn");
            let face = &s.faces[s.face_at(e).expect("it borders a face")];
            assert!(p.distance(&a) < 1e-10 && face.at(q).distance(&p) < 1e-9);
            assert!(face.at(b).distance(&p) < 1e-9);
        }
        assert!(count > 20);
        assert!(s.table.corners.iter().all(|c| c.off < 1e-9));
        Ok(())
    }

    /// A block whose upper side has a step this high in the middle.
    fn stepped(high: f64) -> Shape {
        let side = [
            [0.0, 0.0],
            [10.0, 0.0],
            [10.0, 5.0 + high],
            [5.0, 5.0 + high],
            [5.0, 5.0],
            [0.0, 5.0],
        ];
        let points: Vec<Pnt> = [0.0, 8.0]
            .iter()
            .flat_map(|&y| side.map(|[x, z]| Pnt::new(x, y, z)))
            .collect();
        let mut faces: Vec<Vec<usize>> = vec![(0..6).collect(), (6..12).rev().collect()];
        faces.extend((0..6).map(|i| vec![(i + 1) % 6, i, i + 6, (i + 1) % 6 + 6]));
        polyhedron(&points, &faces).unwrap()
    }

    #[test]
    fn a_step_much_lower_than_our_curves_are_exact_is_a_wall() -> super::super::Step {
        for high in [1.0, 2e-5, 1e-6] {
            let mut s = Sweep::default();
            let swept = s.run(&stepped(high), 20.0)?;
            assert!(Analyzer::new(&swept, true)?.is_valid_shape()?);
            // Below one, above two and the step, and round it one for each stretch between corners.
            assert_eq!(
                Explorer::find(&swept, ShapeEnum::Face).count(),
                10,
                "{high}"
            );
        }
        Ok(())
    }

    /// A cone that leans until the seam in it stands upright.
    fn leaning_cone() -> Shape {
        let cone = MakeOneAxis::cone(5.0, 3.0, 4.0).unwrap().solid();
        let mut turn = Trsf::default();
        let axis = Ax1::new(Pnt::new(0.0, 0.0, 0.0), Dir::new(0.0, 1.0, 0.0).unwrap());
        turn.set_rotation(&axis, 0.5f64.atan());
        transformed(&cone.unwrap().into_shape(), &turn).unwrap()
    }

    #[test]
    fn the_ends_of_a_ring_are_two_places_of_a_face_that_goes_round() -> super::super::Step {
        let mut s = Sweep::default();
        let swept = s.run(&leaning_cone(), 30.0)?;
        assert!(Analyzer::new(&swept, true)?.is_valid_shape()?);
        Ok(())
    }

    /// A wheel with a rim of `2 n` flat faces between two flat ends, its axis level. Every corner is up to `off` beside its
    /// place.
    fn wheel(n: usize, off: f64) -> Shape {
        let mut state = 0x9E37_79B9_7F4A_7C15_u64;
        let mut aside = || {
            state ^= state << 13;
            state ^= state >> 7;
            state ^= state << 17;
            off * ((state >> 11) as f64 / (1u64 << 52) as f64 - 1.0)
        };
        let count = 2 * n;
        let mut points = Vec::new();
        for (x, i) in [0.0, 5.0]
            .iter()
            .flat_map(|&x| (0..count).map(move |i| (x, i)))
        {
            let angle = std::f64::consts::PI * (i as f64 + 0.25) / n as f64;
            let radius = if i % 2 == 0 { 10.0 } else { 8.5 };
            let [y, z] = [angle.cos(), angle.sin()].map(|w| radius * w);
            points.push(Pnt::new(x + aside(), y + aside(), z + aside()));
        }
        let mut faces = vec![(0..count).rev().collect(), (count..2 * count).collect()];
        for i in 0..count {
            // Two triangles, or the four corners would not lie in one plane.
            let j = (i + 1) % count;
            faces.push(vec![i, j, j + count]);
            faces.push(vec![i, j + count, i + count]);
        }
        polyhedron(&points, &faces).unwrap()
    }

    #[test]
    fn the_corners_of_an_upright_face_are_known_no_better_than_its_edges() -> super::super::Step {
        // Over the lines of the two ends lie the edges of the upper and of the lower half, and none of them quite.
        for off in [0.0, 2e-7, 2e-6] {
            let mut s = Sweep::default();
            let swept = s.run(&wheel(7, off), 30.0)?;
            assert!(Analyzer::new(&swept, true)?.is_valid_shape()?, "{off:e}");
        }
        Ok(())
    }

    #[test]
    fn a_hidden_arc_is_not_an_upright_border() {
        use std::f64::consts::{FRAC_PI_2, PI};
        let axis = occt_gp::Ax2::new(gp::ORIGIN, gp::DY, gp::DZ).unwrap();
        let circle = occt_geom::Circle::new(axis, 1.0).unwrap();
        let line = Line::from_pnt_dir(Pnt::new(-1.0, 0.0, 0.0), Dir::new(1.0, 0.0, -1.0).unwrap());
        let mut s = two(Kind::Wall);
        s.curves = vec![
            Curve {
                c: Some(Arc::new(circle.into())),
                ta: -FRAC_PI_2,
                tb: PI,
                g: [1, 2],
                ..Curve::default()
            },
            Curve {
                c: Some(Arc::new(line.into())),
                ta: 0.0,
                tb: 2.0_f64.sqrt(),
                g: [1, 2],
                ..Curve::default()
            },
        ];
        s.node_xy = vec![[-1.0, 0.0], [0.0, 0.0]];
        s.chains[0].ta = -FRAC_PI_2;
        s.chains[0].tb = 0.0;
        s.chains[0].e[0][0].o.k = Some(0);
        s.chains[1].curve = 1;
        s.chains[1].tb = 2.0_f64.sqrt();
        s.chains[1].e[0][1].o.k = Some(1);
        assert!(distance(s.curve_xy(0, 0.0), s.curve_xy(0, PI)) < 1e-12);
        assert!(distance(s.curve_xy(0, 0.0), s.curve_xy(0, FRAC_PI_2)) > 0.99999);
        s.move_to_meetings();
        assert_eq!(
            s.chains[0].tb, 0.0,
            "arc extends 1 mm outside projected border"
        );
    }
}
