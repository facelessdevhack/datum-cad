//! The faces above a point of the plane, in order.

use std::cmp::Ordering;
use std::collections::{BTreeMap, BTreeSet};

use occt_classify::fclass2d::FClass2d;
use occt_geom::GeomSurface;
use occt_gp::elclib::in_period;
use occt_gp::{ccmp, Pnt, Pnt2d, XYZ};
use occt_parallel::{aside, tick, ticks};
use occt_topo::State;

use super::borders::visible_hit;
use super::fit::beside;
use super::map::cross;
use super::{each, Hit, Step, Surf, Sweep, Tag, Vec2};

/// So many of the nodes of a face are where the thorough search starts from.
const NODES: usize = 24;

/// mm. A search goes so far past the border of a patch, so that rounding leaves no gap between two.
pub(super) const PAST_BORDER: f64 = 1e-8;

/// mm. Two places of one sheet that are no farther apart are one.
const ONE: f64 = 1e-6;

/// A place past the end of a surface is taken back to it. Round a closed one there is no end.
pub(super) fn held(s: &Surf, u: f64, v: f64) -> (f64, f64) {
    (
        if s.u_periodic {
            u
        } else {
            between(u, s.su0, s.su1)
        },
        if s.v_periodic {
            v
        } else {
            between(v, s.sv0, s.sv1)
        },
    )
}

/// `f64::clamp` panics where the two limits are in the wrong order.
pub(super) fn between(x: f64, lo: f64, hi: f64) -> f64 {
    if x < lo {
        lo
    } else if hi < x {
        hi
    } else {
        x
    }
}

/// mm, seen along z.
pub(super) fn apart(p: Vec2, q: &Pnt) -> f64 {
    (p[0] - q.x()).hypot(p[1] - q.y())
}

/// Something that has no place is endlessly far.
fn or_endless(r: f64) -> f64 {
    if r.is_nan() {
        f64::INFINITY
    } else {
        r
    }
}

fn first_turn(s: &Surf, (u, v): (f64, f64)) -> (f64, f64) {
    let turn = |x: f64, from: f64, period: Option<f64>| match period {
        Some(period) => in_period(x, from, from + period),
        None => x,
    };
    (
        turn(u, s.u0, s.u_periodic.then(|| s.s.u_period().ok()).flatten()),
        turn(v, s.v0, s.v_periodic.then(|| s.s.v_period().ok()).flatten()),
    )
}

/// Where `p` lies in a triangle, as weights of its corners, or the place of the triangle beside it. None if it is more than
/// `wide` away.
fn weights(corner: [Vec2; 3], p: Vec2, wide: f64) -> Option<[f64; 3]> {
    for i in 0..2 {
        let [a, b, c] = corner.map(|q| q[i]);
        if p[i] < a.min(b).min(c) - wide || p[i] > a.max(b).max(c) + wide {
            return None;
        }
    }
    let [a, b, c] = corner;
    let d = (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0]);
    let mut w = [1.0 / 3.0; 3];
    if d != 0.0 {
        for (k, w) in w.iter_mut().enumerate() {
            let (a, b) = (corner[(k + 1) % 3], corner[(k + 2) % 3]);
            let e = (a[0] - p[0]) * (b[1] - p[1]) - (a[1] - p[1]) * (b[0] - p[0]);
            *w = e / d;
            let way = if d > 0.0 { 1.0 } else { -1.0 };
            if e / (a[0] - b[0]).hypot(a[1] - b[1]).max(1e-300) * way < -wide {
                return None;
            }
        }
    }
    let w = w.map(|k| between(k, 0.0, 1.0));
    let sum = w[0] + w[1] + w[2];
    Some(w.map(|k| k / sum))
}

fn upwards(a: &Hit, b: &Hit) -> Ordering {
    ccmp(a.z, b.z).then(a.face.cmp(&b.face))
}

/// On the edge between two patches both answer: that is one layer.
fn join_neighbours(h: &mut Vec<Hit>) {
    h.dedup_by(|q, last| last.face != q.face && last.sgn == q.sgn && q.z - last.z < 1e-5);
}

/// A sheet beside a border of the map, and the place of its face where it reaches it.
struct Beside {
    face: usize,
    sgn: i32,
    at: (f64, f64),
}

struct Search<'a> {
    sweep: &'a Sweep,
    p: Vec2,
    /// The longest step of the search, as a part of the surface.
    lim: f64,
    /// Only this face is asked for.
    only: Option<usize>,
    seen: Vec<Seen>,
    hits: Vec<Hit>,
}

/// A place of a face's surface, whether or not it is on the face.
struct Seen {
    face: usize,
    p: Pnt,
    u: f64,
    v: f64,
    sgn: i32,
}

impl Seen {
    fn hit(&self) -> Hit {
        Hit {
            face: self.face,
            u: self.u,
            v: self.v,
            z: self.p.z(),
            sgn: self.sgn,
        }
    }
}

impl<'a> Search<'a> {
    fn new(sweep: &'a Sweep, p: Vec2, lim: f64, only: Option<usize>) -> Self {
        Search {
            sweep,
            p,
            lim,
            only,
            seen: Vec::new(),
            hits: Vec::new(),
        }
    }

    /// Searches from a place of face `f`. This is the one place that decides whether two layers of a face are one.
    fn from(&mut self, f: usize, from: (f64, f64)) {
        let s = &self.sweep.faces[f];
        let Some(at) = self.sweep.solve(s, self.p, from, self.lim) else {
            return;
        };
        let (u, v) = first_turn(s, at);
        let q = Pnt2d::new(u, v);
        let p = s.at(q);
        let sgn = if s.normal_z(u, v) < 0.0 { -1 } else { 1 };
        // Two places that nearly touch are one, unless the face lies over itself there: then it is seen from its other side,
        // and halfway between them it is somewhere else.
        let is_known = |z: &Seen| {
            z.face == f && z.p.distance(&p) < ONE && {
                let to = beside(s, Pnt2d::new(z.u, z.v), q);
                let halfway = Pnt2d::from_xy((q.xy() + to.xy()) * 0.5);
                z.sgn == sgn || s.at(halfway).distance(&p) < 2.0 * ONE
            }
        };
        if self.seen.iter().any(is_known) {
            return;
        }
        self.seen.push(Seen {
            face: f,
            p,
            u,
            v,
            sgn,
        });
        if self.sweep.inside(f, u, v) {
            self.hits.extend(self.seen.last().map(Seen::hit));
        }
    }

    /// In order from below. Where a face ends is where the map has its edge: the faces of an edge need not meet, each
    /// reaches a little beyond it or not quite to it, and what was found goes by the border of the face alone. Along a flat
    /// face that is seen edge on hidden edges run to and fro over its border, 1e-6 mm wide: over such a strip outside of the
    /// part one would find the few faces that reach too far, and nothing before or behind them.
    fn layers(mut self) -> Vec<Hit> {
        let told = self.told_by_edges();
        let mut hits = std::mem::take(&mut self.hits);
        for (of, at, _) in told.iter().filter(|x| !x.2) {
            hits.retain(|h| !self.is_that(of, at, h));
        }
        let goes_on = || told.iter().filter(|x| x.2).map(|(of, at, _)| (of, at));
        let mut with = hits.clone();
        for (of, at) in goes_on() {
            if hits.iter().any(|h| self.is_that(of, at, h)) {
                continue;
            }
            // What was found beyond the border of the face, or else the place on that. Who asks for one face wants its
            // places right over this one, and that is a little beside it.
            let mut beyond = self.seen.iter().map(Seen::hit);
            let found = beyond.find(|h| self.is_that(of, at, h));
            with.extend(found.or(self.only.is_none().then_some(*of)));
        }
        let hits = self.in_order(hits);
        if told.is_empty() {
            return hits;
        }
        let with = self.in_order(with);
        if self.only.is_some() {
            return with;
        }
        // Such a face is there if one goes in and out of the part in turn with it. If one does so without all of them, the
        // part is no thicker here than they are known.
        if self.sweep.sane(&with) {
            return with;
        }
        if self.sweep.sane(&hits) {
            return hits;
        }
        let is_at_edge = |h: &Hit| goes_on().any(|(of, at)| self.is_that(of, at, h));
        let without: Vec<Hit> = hits.iter().copied().filter(|h| !is_at_edge(h)).collect();
        if self.sweep.sane(&without) {
            without
        } else {
            hits
        }
    }

    fn in_order(&self, mut hits: Vec<Hit>) -> Vec<Hit> {
        hits.sort_by(upwards);
        if self.sweep.options.grown {
            join_neighbours(&mut hits);
        }
        hits
    }

    /// Per face of a loose edge that this place lies close beside: the place of the edge on it and in space, and whether the
    /// face lies on this side of it.
    fn told_by_edges(&self) -> Vec<(Hit, Pnt, bool)> {
        let sweep = self.sweep;
        let mut told = Vec::new();
        for (i, t) in sweep.loose_edges_near(self.p) {
            let k = &sweep.curves[i];
            let at = sweep.curve_point(k, t);
            let to = [self.p[0] - at.x(), self.p[1] - at.y()];
            let is_left = cross(sweep.curve_direction(i, t), to) > 0.0;
            let is_on_edge = apart(self.p, &at) <= sweep.options.snap;
            for (j, side) in k.s.iter().enumerate() {
                if side.sgn == 0 || self.only.is_some_and(|only| only != side.face) {
                    continue;
                }
                let q = sweep.curve_uv(k, j, t);
                let place = Hit {
                    face: side.face,
                    u: q.x(),
                    v: q.y(),
                    z: at.z(),
                    sgn: side.sgn,
                };
                let is_there = is_on_edge || sweep.sheet_is_left(k, j, t) == is_left;
                told.push((place, at, is_there));
            }
        }
        told
    }

    /// Whether a sheet over this place is the one that ends at an edge: `of` is the place of that on its face, `at` the one
    /// in space. It is another one if the face turns over on the way to it.
    fn is_that(&self, of: &Hit, at: &Pnt, h: &Hit) -> bool {
        if h.face != of.face || h.sgn != of.sgn {
            return false;
        }
        let s = &self.sweep.faces[of.face];
        let q = Pnt2d::new(of.u, of.v);
        let aside = apart(self.p, at) + s.at(q).distance(at);
        let far = (self.sweep).jump(s, q, s.normal_z(h.u, h.v).abs(), aside);
        let goes_on = (1..8).all(|i| {
            let w = f64::from(i) / 8.0;
            let (u, v) = (q.x() + (h.u - q.x()) * w, q.y() + (h.v - q.y()) * w);
            s.normal_z(u, v) * f64::from(h.sgn) > -self.sweep.options.gzero
        });
        goes_on && s.at(Pnt2d::new(h.u, h.v)).distance(at) <= far
    }
}

impl Sweep {
    /// Fills `tr`, `bulge`, `triangle_grid`.
    pub fn make_locator(&mut self) {
        let margin = self.options.mesh * 2.0;
        self.tr = (self.faces.iter().enumerate())
            .filter(|(_, s)| !s.side)
            .flat_map(|(i, s)| (0..s.t0.len()).map(move |j| (i as u32, j as u32)))
            .collect();
        self.bulge = each(self.tr.len(), |i| {
            let (s, q) = self.triangle(i);
            let d = past_triangle(s, q);
            // The kernel's meshes keep to their deflection, a face's own grid need not. A border that is round reaches past
            // the straight ones of its triangles by as much.
            let round = if s.rect { 0.0 } else { 1.5 * self.options.mesh };
            margin
                .min(4.0 * d + 1e-4)
                .max((1.2 * d).min(25.0 * margin))
                .max(round) as f32
        });
        let n = self.tr.len();
        let along: f64 = (0..n)
            .map(|i| {
                let (s, q) = self.triangle(i);
                let (a, b) = (&s.p[q[0]], &s.p[q[1]]);
                (a.x() - b.x()).hypot(a.y() - b.y())
            })
            .sum();
        let frame = self.grid((along / n.max(1) as f64 * 0.5).max(margin), n);
        let mut grid = frame.clone();
        grid.build(n, |i, emit| {
            let (s, q) = self.triangle(i);
            let m = f64::from(self.bulge[i]);
            let reach = |of: fn(&Pnt) -> f64| {
                let [a, b, c] = q.map(|k| of(&s.p[k]));
                (a.min(b).min(c) - m, a.max(b).max(c) + m)
            };
            let (x, y) = (reach(Pnt::x), reach(Pnt::y));
            for cx in frame.cx(x.0)..=frame.cx(x.1) {
                for cy in frame.cy(y.0)..=frame.cy(y.1) {
                    emit(cy * frame.nx + cx);
                }
            }
        });
        self.triangle_grid = grid;
    }

    fn triangle(&self, i: usize) -> (&Surf, [usize; 3]) {
        let (f, t) = self.tr[i];
        let s = &self.faces[f as usize];
        (s, s.t0[t as usize])
    }

    /// Newton to the place of a surface over `p`, from `from`, with steps of at most `lim` of its size.
    ///
    /// Past a patch's border a point up to [`PAST_BORDER`] away counts. Past a fold it does not, however little: that is
    /// what tells the two sides of a fold apart.
    pub fn solve(&self, s: &Surf, p: Vec2, from: (f64, f64), lim: f64) -> Option<(f64, f64)> {
        let size = |all: f64, face: f64| if all < 1e50 { all } else { face };
        let su = size(s.su1 - s.su0, s.u1 - s.u0);
        let sv = size(s.sv1 - s.sv0, s.v1 - s.v0);
        let near = |u: f64, v: f64, r: f64| {
            let border = (!s.u_periodic && (u <= s.su0 || u >= s.su1))
                || (!s.v_periodic && (v <= s.sv0 || v >= s.sv1));
            (r < if border { PAST_BORDER } else { 1e-11 }).then_some((u, v))
        };
        let (mut u, mut v) = from;
        let (mut last, mut best, mut stall) = (1e300, 1e300, 0);
        // Go on below the sideways tolerance while it still helps: beside a fold 1e-10 sideways is much more in height.
        for _ in 0..70 {
            tick();
            let at = s.d1(u, v);
            let (a, b) = (at.d1u, at.d1v);
            let (rx, ry) = (p[0] - at.p.x(), p[1] - at.p.y());
            let r = rx.hypot(ry);
            let det = a.x() * b.y() - a.y() * b.x();
            if r < 1e-11 && (r < 3e-14 || r > 0.7 * last) {
                return Some((u, v));
            }
            last = r;
            if r < 0.9 * best {
                best = r;
                stall = 0;
            } else {
                stall += 1;
                if stall > 7 {
                    return near(u, v, r); // bouncing off a border or a fold
                }
            }
            if det.abs() < 1e-13 * (a.x().hypot(a.y()) * b.x().hypot(b.y())).max(1e-300) {
                return near(u, v, r);
            }
            let mut du = (rx * b.y() - ry * b.x()) / det;
            let mut dv = (a.x() * ry - a.y() * rx) / det;
            let m = (du.abs() / su).max(dv.abs() / sv);
            if m > lim {
                du *= lim / m;
                dv *= lim / m;
            }
            let before = (u, v);
            (u, v) = held(s, u + du, v + dv);
            if (u - before.0).abs() < 1e-15 * su && (v - before.1).abs() < 1e-15 * sv {
                return near(u, v, r);
            }
        }
        near(u, v, apart(p, &s.at(Pnt2d::new(u, v))))
    }

    /// The place over `p` of the sheet that `h` lies on, if the search finds it from there.
    pub fn over(&self, h: &Hit, p: Vec2) -> Option<Hit> {
        let s = &self.faces[h.face];
        let (u, v) = first_turn(s, self.solve(s, p, (h.u, h.v), 0.2)?);
        let sgn = if s.normal_z(u, v) < 0.0 { -1 } else { 1 };
        let z = s.at(Pnt2d::new(u, v)).z();
        (sgn == h.sgn).then_some(Hit { u, v, z, ..*h })
    }

    /// The place of a surface nearest to `p` in the map, and how far (mm) it is: a target may lie just past a fold or a
    /// patch border. Where the surface has no value it is endlessly far.
    pub fn nearest(&self, s: &Surf, p: Vec2, from: (f64, f64)) -> (f64, (f64, f64)) {
        let su = (s.su1 - s.su0).min(s.u1 - s.u0);
        let sv = (s.sv1 - s.sv0).min(s.v1 - s.v0);
        let (mut u, mut v) = from;
        let mut lam = 1e-6;
        let mut at = s.d1(u, v);
        let mut r = apart(p, &at.p);
        for _ in 0..100 {
            tick();
            if r.is_nan() || r <= 1e-11 {
                break;
            }
            let (a, b) = (at.d1u, at.d1v);
            let (rx, ry) = (p[0] - at.p.x(), p[1] - at.p.y());
            let a0 = (a.x() * a.x() + a.y() * a.y()) * su * su;
            let b0 = (a.x() * b.x() + a.y() * b.y()) * su * sv;
            let c0 = (b.x() * b.x() + b.y() * b.y()) * sv * sv;
            let g = (a.x() * rx + a.y() * ry) * su;
            let h = (b.x() * rx + b.y() * ry) * sv;
            let m = lam * (a0 + c0) + 1e-300;
            // Hold a parameter that would leave the patch.
            let hold_u = !s.u_periodic && ((u <= s.su0 && g < 0.0) || (u >= s.su1 && g > 0.0));
            let hold_v = !s.v_periodic && ((v <= s.sv0 && h < 0.0) || (v >= s.sv1 && h > 0.0));
            let (du, dv) = match (hold_u, hold_v) {
                (true, true) => break,
                (true, false) => (0.0, h / (c0 + m)),
                (false, true) => (g / (a0 + m), 0.0),
                (false, false) => {
                    let d = (a0 + m) * (c0 + m) - b0 * b0;
                    ((g * (c0 + m) - b0 * h) / d, ((a0 + m) * h - b0 * g) / d)
                }
            };
            let sc = 1f64.max(du.abs() / 0.1).max(dv.abs() / 0.1);
            let (nu, nv) = held(s, u + du / sc * su, v + dv / sc * sv);
            let next = s.d1(nu, nv);
            let q = apart(p, &next.p);
            if q < r {
                let small = r - q < 1e-13;
                (u, v, at, r) = (nu, nv, next, q);
                lam = (lam * 0.2).max(1e-12);
                if small {
                    break;
                }
            } else {
                lam *= 8.0;
                if lam > 1e8 {
                    break;
                }
            }
        }
        (or_endless(r), (u, v))
    }

    /// A face that the kernel cannot tell the inside of has none: its layers are missing then.
    pub fn inside(&self, f: usize, u: f64, v: f64) -> bool {
        let s = &self.faces[f];
        if s.rect {
            return true;
        }
        // The kernel takes a face much thinner than it is long for all of its surface.
        let (du, dv) = (0.01 * (s.u1 - s.u0), 0.01 * (s.v1 - s.v0));
        if (!s.u_periodic && (u < s.u0 - du || u > s.u1 + du))
            || (!s.v_periodic && (v < s.v0 - dv || v > s.v1 + dv))
        {
            return false;
        }
        tick();
        let class = s
            .class
            .get_or_init(|| aside(|| FClass2d::new(&s.face, 0.0).ok()));
        (class.as_ref()).is_some_and(|c| {
            c.perform(&Pnt2d::new(u, v), false)
                .is_ok_and(|at| at != State::Out)
        })
    }

    /// The layers over `p`, by the quick search.
    pub fn hits(&self, p: Vec2, only: Option<usize>) -> Vec<Hit> {
        let mut search = Search::new(self, p, 0.2, only);
        for &i in self.triangle_grid.of(self.triangle_grid.cell(p[0], p[1])) {
            tick();
            let i = i as usize;
            let f = self.tr[i].0 as usize;
            if only.is_some_and(|only| only != f) {
                continue;
            }
            let (s, q) = self.triangle(i);
            let corner = q.map(|k| [s.p[k].x(), s.p[k].y()]);
            let Some(w) = weights(corner, p, f64::from(self.bulge[i])) else {
                continue;
            };
            let uv = q.map(|k| (s.uv[k].x(), s.uv[k].y()));
            let g = (
                uv[0].0 * w[0] + uv[1].0 * w[1] + uv[2].0 * w[2],
                uv[0].1 * w[0] + uv[1].1 * w[1] + uv[2].1 * w[2],
            );
            let steep = q
                .iter()
                .fold(f64::INFINITY, |least, &k| least.min(s.g[k].abs()));
            let mixed = s.sn[q[0]] != s.sn[q[1]] || s.sn[q[1]] != s.sn[q[2]];
            if steep > 0.02 && !mixed {
                let reach = |[a, b, c]: [f64; 3]| {
                    let (lo, hi) = (a.min(b).min(c), a.max(b).max(c));
                    let e = (hi - lo) * 0.3;
                    (lo - e, hi + e)
                };
                let (ur, vr) = (reach(uv.map(|q| q.0)), reach(uv.map(|q| q.1)));
                let known =
                    |z: &Seen| z.face == f && z.u > ur.0 && z.u < ur.1 && z.v > vr.0 && z.v < vr.1;
                if search.seen.iter().any(known) {
                    continue;
                }
            }
            search.from(f, held(s, g.0, g.1));
            if steep < 0.3 || mixed {
                for c in uv {
                    search.from(f, held(s, c.0 * 0.8 + g.0 * 0.2, c.1 * 0.8 + g.1 * 0.2));
                }
            }
        }
        self.beside_folds(p, only, &mut |f, u, v| {
            search.from(f, held(&self.faces[f], u, v))
        });
        search.layers()
    }

    /// The search from many starts per face, for the few thin regions where the quick one missed a layer.
    pub fn hits_all(&self, p: Vec2, only: Option<usize>) -> Vec<Hit> {
        let mut search = Search::new(self, p, 0.1, only);
        let faces = match only {
            Some(f) => BTreeSet::from([f]),
            None => self.faces_around(p),
        };
        for f in faces {
            for start in self.starts(f, p) {
                search.from(f, start);
            }
        }
        search.layers()
    }

    /// The faces with a triangle in the cell of `p` or in one beside it.
    fn faces_around(&self, p: Vec2) -> BTreeSet<usize> {
        let g = &self.triangle_grid;
        let (cx, cy) = (g.cx(p[0]), g.cy(p[1]));
        let cells = (cx.saturating_sub(1)..=(cx + 1).min(g.nx - 1)).flat_map(|i| {
            (cy.saturating_sub(1)..=(cy + 1).min(g.ny - 1)).map(move |j| j * g.nx + i)
        });
        cells
            .flat_map(|c| g.of(c))
            .map(|&i| self.tr[i as usize].0 as usize)
            .collect()
    }

    /// Where to begin on face `f`: at its nearest nodes, all over it, and beside its folds.
    fn starts(&self, f: usize, p: Vec2) -> Vec<(f64, f64)> {
        let s = &self.faces[f];
        ticks(s.p.len());
        let mut near: Vec<(f64, usize)> =
            s.p.iter()
                .enumerate()
                .map(|(k, q)| (apart(p, q), k))
                .collect();
        let order = |a: &(f64, usize), b: &(f64, usize)| ccmp(a.0, b.0).then(a.1.cmp(&b.1));
        if near.len() > NODES {
            near.select_nth_unstable_by(NODES, order);
            near.truncate(NODES);
        }
        near.sort_unstable_by(order);
        let mut starts: Vec<(f64, f64)> = near
            .iter()
            .map(|&(_, k)| (s.uv[k].x(), s.uv[k].y()))
            .collect();
        for i in 0..9 {
            for j in 0..9 {
                let at =
                    |from: f64, to: f64, i: i32| from + (to - from) * (f64::from(i) + 0.5) / 9.0;
                starts.push((at(s.u0, s.u1, i), at(s.v0, s.v1, j)));
            }
        }
        self.beside_folds(p, Some(f), &mut |_, u, v| starts.push(held(s, u, v)));
        starts
    }

    /// Whether these can be all layers over a point: a line enters the solid and leaves it in turn. A grown solid can reach
    /// into itself: then the line enters as often as it leaves, enters it first and leaves it last.
    pub fn sane(&self, h: &[Hit]) -> bool {
        if self.options.posts.is_empty() {
            return self.alternates(h);
        }
        // A post reaches into the part. Each of them is entered and left in turn on its own.
        let (own, posts): (Vec<Hit>, Vec<Hit>) = h.iter().partition(|i| i.face < self.own_faces);
        self.alternates(&own) && posts.len() <= 2 && self.alternates(&posts)
    }

    fn alternates(&self, h: &[Hit]) -> bool {
        let (Some(first), Some(last)) = (h.first(), h.last()) else {
            return true;
        };
        if self.options.grown {
            return h.iter().map(|i| i.sgn).sum::<i32>() == 0 && first.sgn < 0 && last.sgn > 0;
        }
        h.len().is_multiple_of(2)
            && h.iter()
                .enumerate()
                .all(|(i, q)| q.sgn == if i % 2 == 1 { 1 } else { -1 })
    }

    /// All layers over `p`: by the quick search, and by the thorough one where its layers do not alternate.
    pub fn layers(&self, p: Vec2) -> Vec<Hit> {
        let h = self.hits(p, None);
        // Nothing there can also be the splinter between a round border and the grid's straight one.
        if self.sane(&h) && !h.is_empty() {
            return h;
        }
        let q = self.hits_all(p, None);
        if self.sane(&q) || q.len() > h.len() {
            q
        } else {
            h
        }
    }

    /// Fills `layers_in`, `visible`, `covered`.
    pub fn label_regions(&mut self) -> Step {
        let n = self.map.loops.len();
        let found = each(n, |f| (f > 0).then(|| self.layers_inside(f)));
        self.layers_in = Vec::with_capacity(n);
        for (f, found) in found.into_iter().enumerate() {
            let layers = found.map_or_else(Vec::new, |(place, layers)| {
                self.map.inside[f] = place;
                layers
            });
            self.layers_in.push(layers);
        }
        self.complete_layers();
        self.visible = [0, 1].map(|m| self.layers_in.iter().map(|h| visible_hit(h, m)).collect());
        self.covered = self.layers_in.iter().map(|h| !h.is_empty()).collect();
        Ok(())
    }

    /// Looks for sheets that the borders of a region tell to be there and that are missing. The quick search can miss one
    /// that stands nearly upright and turns over nearby, together with the one it turns into: the rest alternates all the
    /// same.
    fn complete_layers(&mut self) {
        let found = each(self.layers_in.len(), |f| {
            if f == 0 {
                return None;
            }
            let there = self.sheets_beside(f);
            let is_missing = |layers: &[Hit]| {
                let has = |b: &Beside| layers.iter().any(|h| h.face == b.face && h.sgn == b.sgn);
                !there.iter().all(has)
            };
            if !is_missing(&self.layers_in[f]) {
                return None;
            }
            let p = self.map.inside[f];
            let mut search = Search::new(self, p, 0.1, None);
            for b in &there {
                search.from(b.face, b.at);
            }
            for face in self.faces_around(p) {
                for start in self.starts(face, p) {
                    search.from(face, start);
                }
            }
            let layers = search.layers();
            (self.sane(&layers) && !is_missing(&layers)).then_some(layers)
        });
        for (layers, found) in self.layers_in.iter_mut().zip(found) {
            if let Some(found) = found {
                *layers = found;
            }
        }
    }

    /// The sheets that end or turn over at the borders of region `f` and lie on its side of them. None where the region is
    /// so thin that it can lie beside its true borders.
    fn sheets_beside(&self, f: usize) -> Vec<Beside> {
        let border: Vec<usize> = self.round(f).collect();
        if self.strays(f, &border, 0.5) {
            return Vec::new();
        }
        // Per curve and way along it: how long it is there, and its longest stretch.
        let mut along: BTreeMap<(usize, bool), (f64, f64, Tag)> = BTreeMap::new();
        for h in border {
            let long = self.half_edge_length(h);
            for t in &self.map.segments[h / 2].tags {
                let way = (t.t1 > t.t0) == (h & 1 == 0);
                let known = along.entry((t.k, way)).or_insert((0.0, 0.0, *t));
                known.0 += long;
                if known.1 < long {
                    (known.1, known.2) = (long, *t);
                }
            }
        }
        let mut r: Vec<Beside> = Vec::new();
        for ((_, along), (long, _, t)) in along {
            // What only runs into a corner of the region says nothing over its last millionths of a mm.
            if long < 0.05 * self.map.clearance[f] {
                continue;
            }
            let k = &self.curves[t.k];
            let middle = (t.t0 + t.t1) / 2.0;
            for (i, side) in k.s.iter().enumerate() {
                if side.sgn != 0 && self.sheet_is_left(k, i, middle) == along {
                    let q = self.curve_uv(k, i, middle);
                    r.push(Beside {
                        face: side.face,
                        sgn: side.sgn,
                        at: (q.x(), q.y()),
                    });
                }
            }
        }
        r
    }

    /// The layers over the place inside region `f`, or over one near it where they alternate; and that place.
    fn layers_inside(&self, f: usize) -> (Vec2, Vec<Hit>) {
        let p = self.map.inside[f];
        let h = self.layers(p);
        if !self.sane(&h) {
            for k in 0..6 {
                #[allow(clippy::approx_constant)] // a sixth of a turn, to seven places
                let a = f64::from(k) * 1.0471975;
                let r = self.map.clearance[f] * 0.5;
                let q = [p[0] + r * a.cos(), p[1] + r * a.sin()];
                let g = self.hits(q, None);
                if self.sane(&g) {
                    return (q, g);
                }
            }
        }
        (p, h)
    }
}

/// How far (mm) a surface is from a triangle between three of its nodes, at seven places of it.
fn past_triangle(s: &Surf, q: [usize; 3]) -> f64 {
    const PLACES: [[f64; 3]; 7] = [
        [1.0 / 3.0, 1.0 / 3.0, 1.0 / 3.0],
        [0.5, 0.5, 0.0],
        [0.0, 0.5, 0.5],
        [0.5, 0.0, 0.5],
        [0.6, 0.2, 0.2],
        [0.2, 0.6, 0.2],
        [0.2, 0.2, 0.6],
    ];
    PLACES.iter().fold(0f64, |most, c| {
        let (mut u, mut v, mut p) = (0.0, 0.0, XYZ::new(0.0, 0.0, 0.0));
        for (&k, &c) in q.iter().zip(c) {
            u += s.uv[k].x() * c;
            v += s.uv[k].y() * c;
            p = XYZ::new(
                p.x + s.p[k].x() * c,
                p.y + s.p[k].y() * c,
                p.z + s.p[k].z() * c,
            );
        }
        most.max(s.at(Pnt2d::new(u, v)).distance(&Pnt(p)))
    })
}

#[cfg(test)]
pub(super) mod tests {
    use std::sync::{Arc, OnceLock};

    use occt_geom::elementary::{Plane, SphericalSurface};
    use occt_geom::{Line, Surface};
    use occt_gp::{gp, Ax3};
    use occt_topo::brep::tool;
    use occt_topo::{top_exp, topods, Builder, Explorer, Face, Location, Shape, ShapeEnum};

    use super::*;
    use crate::swept::mend::polyhedron;
    use crate::swept::mend::tests::slanted_box;
    use crate::swept::Options;

    /// A face that is its whole surface, of these bounds.
    pub(in crate::swept) fn patch(s: Surface, bounds: [f64; 4], u_periodic: bool) -> Surf {
        let [u0, u1, v0, v1] = bounds;
        Surf {
            face: Face::default(),
            s: Arc::new(s),
            sign: 1.0,
            side: false,
            trace: None,
            u_periodic,
            v_periodic: false,
            plane: false,
            rect: true,
            u0,
            u1,
            v0,
            v1,
            su0: u0,
            su1: u1,
            sv0: v0,
            sv1: v1,
            uv: Vec::new(),
            p: Vec::new(),
            g: Vec::new(),
            sn: Vec::new(),
            t: Vec::new(),
            t0: Vec::new(),
            class: OnceLock::new(),
        }
    }

    /// Radius 1, round the origin.
    pub(in crate::swept) fn sphere() -> Surf {
        use std::f64::consts::{FRAC_PI_2, TAU};
        let s = SphericalSurface::new(Ax3::default(), 1.0).unwrap();
        patch(s.into(), [0.0, TAU, -FRAC_PI_2, FRAC_PI_2], true)
    }

    /// From (0, 0) to (1, 1) in the plane.
    pub(in crate::swept) fn square() -> Surf {
        patch(
            Plane::new(Ax3::default()).into(),
            [0.0, 1.0, 0.0, 1.0],
            false,
        )
    }

    pub(in crate::swept) fn layer(face: usize, z: f64, sgn: i32) -> Hit {
        Hit {
            face,
            u: 0.0,
            v: 0.0,
            z,
            sgn,
        }
    }

    #[test]
    fn weights_of_a_triangle() {
        let t = [[0.0, 0.0], [1.0, 0.0], [0.0, 1.0]];
        let near = |w: Option<[f64; 3]>, to: [f64; 3]| {
            let w = w.unwrap();
            assert!(
                (0..3).all(|k| (w[k] - to[k]).abs() < 1e-12),
                "{w:?} is not {to:?}"
            );
        };
        near(weights(t, [0.25, 0.25], 0.1), [0.5, 0.25, 0.25]);
        near(
            weights([t[0], t[2], t[1]], [0.25, 0.25], 0.1),
            [0.5, 0.25, 0.25],
        );
        near(
            weights(t, [0.5, -0.05], 0.1),
            [0.55 / 1.05, 0.5 / 1.05, 0.0],
        );
        assert!(weights(t, [0.5, -0.2], 0.1).is_none());
        assert!(weights(t, [0.6, 0.6], 0.1).is_none());
        near(
            weights([[0.0, 0.0], [1.0, 0.0], [2.0, 0.0]], [1.0, 0.0], 0.1),
            [1.0 / 3.0; 3],
        );
    }

    #[test]
    fn solve_finds_the_sheet_it_starts_on() {
        let (sweep, s) = (Sweep::default(), sphere());
        for side in [1.0, -1.0] {
            let (u, v) = sweep.solve(&s, [0.3, 0.4], (0.8, 0.8 * side), 0.2).unwrap();
            assert!(
                (u - 0.4f64.atan2(0.3)).abs() < 1e-10 && (v - 0.5f64.acos() * side).abs() < 1e-10
            );
        }
    }

    #[test]
    fn where_a_face_crosses_itself_it_has_two_layers() {
        // Along y the same everywhere: it goes up to the right, turns over, and comes back to the left through itself.
        let poles: Vec<Pnt> = [[0.0, 0.0], [2.0, 3.0], [2.0, -2.0], [0.0, 1.0]]
            .iter()
            .flat_map(|&[x, z]| [0.0, 1.0].map(|y| Pnt::new(x, y, z)))
            .collect();
        let loop_ = occt_geom::BezierSurface::new(&poles, 2).unwrap();
        let s = patch(loop_.into(), [0.0, 1.0, 0.0, 1.0], false);
        let height = |u: f64| s.at(Pnt2d::new(u, 0.5)).z();
        let (mut low, mut high) = (0.0, 0.2);
        for _ in 0..60 {
            let u = (low + high) / 2.0;
            if height(u) < 0.5 {
                low = u;
            } else {
                high = u;
            }
        }
        let x = s.at(Pnt2d::new(low, 0.5)).x();
        let sweep = Sweep {
            faces: vec![s],
            ..Sweep::default()
        };
        for off in [1e-7, 1e-3] {
            let mut search = Search::new(&sweep, [x + off, 0.5], 0.2, None);
            for u in [0.05, 0.08, 0.92, 0.95] {
                search.from(0, (u, 0.5));
            }
            let h = search.layers();
            assert_eq!(h.len(), 2, "{off}");
            assert_eq!(h[0].sgn + h[1].sgn, 0);
            assert!((h[0].u + h[1].u - 1.0).abs() < 1e-3);
        }
    }

    #[test]
    fn solve_ends_at_a_fold_but_not_at_a_border() {
        let (sweep, s) = (Sweep::default(), sphere());
        assert!(sweep
            .solve(&s, [1.0 + 1e-9, 0.0], (0.1, 0.1), 0.2)
            .is_none());
        let s = square();
        assert_eq!(
            sweep
                .solve(&s, [1.0 + 5e-9, 0.5], (0.5, 0.5), 0.2)
                .map(|q| q.0),
            Some(1.0)
        );
        assert!(sweep
            .solve(&s, [1.0 + 1e-6, 0.5], (0.5, 0.5), 0.2)
            .is_none());
    }

    #[test]
    fn nearest_stops_at_the_outline() {
        let (sweep, s) = (Sweep::default(), sphere());
        let (r, (_, v)) = sweep.nearest(&s, [1.5, 0.0], (0.3, 0.4));
        assert!((r - 0.5).abs() < 1e-9 && v.abs() < 1e-3, "{r} at {v}");
        let (r, q) = sweep.nearest(&square(), [2.0, 0.5], (0.5, 0.5));
        assert!(
            (r - 1.0).abs() < 1e-9 && (q.0 - 1.0).abs() < 1e-12 && (q.1 - 0.5).abs() < 1e-9,
            "{r} at {q:?}"
        );
        assert_eq!(
            sweep.nearest(&s, [0.0, 0.0], (f64::NAN, 0.0)).0,
            f64::INFINITY
        );
    }

    #[test]
    fn a_line_enters_and_leaves_in_turn() {
        let mut sweep = Sweep::default();
        let of = |sgn: &[i32]| {
            sgn.iter()
                .enumerate()
                .map(|(i, &s)| layer(i, i as f64, s))
                .collect::<Vec<_>>()
        };
        assert!(sweep.sane(&[]) && sweep.sane(&of(&[-1, 1])) && sweep.sane(&of(&[-1, 1, -1, 1])));
        assert!(
            !sweep.sane(&of(&[-1]))
                && !sweep.sane(&of(&[1, -1]))
                && !sweep.sane(&of(&[-1, -1, 1, 1]))
        );
        sweep.options = Options {
            grown: true,
            ..Options::default()
        };
        assert!(
            sweep.sane(&of(&[-1, -1, 1, 1]))
                && !sweep.sane(&of(&[-1, 1, 1]))
                && !sweep.sane(&of(&[1, -1]))
        );
    }

    #[test]
    fn a_sheet_that_the_search_missed_is_found_from_the_borders() -> Step {
        let mut s = Sweep {
            travel: 20.0,
            ..Sweep::default()
        };
        s.load(&slanted_box())?;
        s.own_faces = s.faces.len();
        s.make_curves()?;
        s.arrange()?;
        s.make_locator();
        s.label_regions()?;
        let was: Vec<Vec<usize>> = (s.layers_in.iter())
            .map(|h| h.iter().map(|h| h.face).collect())
            .collect();
        assert!(was[1..].iter().all(|faces| faces.len() == 2));
        for layers in &mut s.layers_in {
            layers.clear();
        }
        s.complete_layers();
        let now: Vec<Vec<usize>> = (s.layers_in.iter())
            .map(|h| h.iter().map(|h| h.face).collect())
            .collect();
        assert_eq!(now, was);
        Ok(())
    }

    /// A block with a slanted top. The edge of that over the upright side at `y = 0` lies `aside` beside the side.
    fn block(aside: f64) -> Shape {
        let ring = [[0.0, 0.0], [10.0, 0.0], [10.0, 6.0], [0.0, 6.0]];
        let points: Vec<Pnt> = (ring.iter().map(|&[x, y]| Pnt::new(x, y, 0.0)))
            .chain(ring.iter().map(|&[x, y]| Pnt::new(x, y, 4.0 + y / 2.0)))
            .collect();
        let mut faces = vec![vec![3, 2, 1, 0], vec![4, 5, 6, 7]];
        faces.extend((0..4).map(|i| vec![i, (i + 1) % 4, (i + 1) % 4 + 4, i + 4]));
        let block = polyhedron(&points, &faces).unwrap();
        for e in Explorer::find(&block, ShapeEnum::Edge) {
            let e = topods::edge(&e).unwrap();
            let (from, to) = top_exp::vertices(&e, false);
            if [from, to].iter().all(|v| tool::pnt(v).z() == 4.0) {
                let line = Line::from_pnt_dir(Pnt::new(0.0, aside, 4.0 + aside / 2.0), gp::DX);
                let line = Some(Arc::new(line.into()));
                (Builder.update_edge_curve(&e, line, &Location::default(), 1e-4)).unwrap();
            }
        }
        block
    }

    #[test]
    fn a_face_ends_where_the_map_has_its_edge() -> Step {
        for aside in [-2e-6, 0.0, 2e-6] {
            let mut s = Sweep::default();
            s.load(&block(aside))?;
            s.make_curves()?;
            s.arrange()?;
            s.make_locator();
            // An edge as loose as this one says it is lies on the upright side for the map, wherever the top has it.
            let layers = |y: f64| s.hits([5.0, y], None).len();
            assert_eq!([-1e-6, 1e-6, 1.0].map(layers), [0, 2, 2], "{aside}");
            assert_eq!(
                [-1e-6, 1e-6].map(|y| s.hits_all([5.0, y], None).len()),
                [0, 2]
            );
        }
        Ok(())
    }

    #[test]
    fn neighbours_on_one_edge_are_one_layer() {
        let mut h = vec![
            layer(0, 0.0, -1),
            layer(1, 1e-6, -1),
            layer(1, 1.0, 1),
            layer(1, 1.0 + 1e-6, 1),
            layer(2, 1.1, 1),
        ];
        join_neighbours(&mut h);
        assert_eq!(
            h.iter().map(|q| q.z).collect::<Vec<_>>(),
            [0.0, 1.0, 1.0 + 1e-6, 1.1]
        );
    }
}
