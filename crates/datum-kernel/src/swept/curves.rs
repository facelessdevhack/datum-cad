//! The curves where what is seen can change: the edges of the solid, and the folds of its faces, where the normal is
//! horizontal. A fold is split at its cusps.

use std::collections::BTreeMap;

use occt_geom::geom2d::GeomCurve2d;
use occt_geom::{GeomCurve, HCurve, Line, Surface};
use occt_gp::{Circ, Dir, Pnt, Pnt2d, Vec3, XY};
use occt_parallel::tick;
use occt_topo::Builder;

use super::borders::KNOWN;
use super::locate::between;
use super::refine::upright_circle;
use super::source::{place, point, side_of};
use super::{
    distance, each, CoEdge, Crossing, Curve, CurveSide, EndRef, SrcEdge, Step, Stop, Surf, Sweep,
    Trace,
};

/// Halvings of a stretch of a curve to find the place where something changes on it.
const HALVINGS: usize = 50;

/// Minimum distance in space between successive fold guides, in mm.
const FOLD_STEP: f64 = 1e-7;

type TriangleSide = (usize, usize);

/// Per side of a triangle that lies on a border where the face turns over: the use of the edge, and the place of the side
/// along it.
type TurnsOnBorders = BTreeMap<TriangleSide, (usize, usize)>;

/// The corners between curves on one edge, by edge and parameter. Only to look them up.
#[derive(Default)]
struct Corners(BTreeMap<(usize, u64), usize>);

impl Corners {
    fn key(edge: usize, t: f64) -> (usize, u64) {
        (edge, (t + 0.0).to_bits()) // (-0.0 is 0.0)
    }

    /// The place in `ends` of the corner on edge `edge` at `t`.
    fn at(&mut self, ends: &mut Vec<Pnt>, edges: &[SrcEdge], edge: usize, t: f64) -> Step<usize> {
        if let Some(&known) = self.0.get(&Corners::key(edge, t)) {
            return Ok(known);
        }
        let p = edges[edge].c.d0(t)?;
        ends.push(edges[edge].trace.map_or(p, |trace| trace.laid(p)));
        self.0.insert(Corners::key(edge, t), ends.len() - 1);
        Ok(ends.len() - 1)
    }
}

/// The zero of `f` between `a` and `b`; where it has the same sign at both, the end where it is smaller.
fn root(f: impl Fn(f64) -> f64, mut a: f64, mut b: f64) -> f64 {
    let (mut fa, mut fb) = (f(a), f(b));
    if fa.abs() < 1e-14 {
        return a;
    }
    if fb.abs() < 1e-14 {
        return b;
    }
    if fa * fb > 0.0 {
        return if fa.abs() < fb.abs() { a } else { b };
    }
    for i in 0..80 {
        if (b - a).abs() <= 1e-15 * (a.abs() + b.abs()) {
            break;
        }
        let mut m = (a + b) / 2.0;
        if i % 3 != 0 {
            let s = a - fa * (b - a) / (fb - fa);
            if s > a.min(b) && s < a.max(b) {
                m = s;
            }
        }
        let fm = f(m);
        if fm == 0.0 {
            return m;
        }
        if fm * fa < 0.0 {
            (b, fb) = (m, fm);
        } else {
            (a, fa) = (m, fm);
        }
        if fm.abs() < 1e-15 {
            return m;
        }
    }
    if fa.abs() < fb.abs() {
        a
    } else {
        b
    }
}

/// The knots between `from` and `to`, with these two.
fn knots_between(c: &HCurve, from: f64, to: f64) -> Vec<f64> {
    let mut knots = vec![from, to];
    if let occt_geom::Curve::BSpline(spline) = &**c {
        knots.extend(spline.knots().iter().filter(|&&t| t > from && t < to));
    }
    knots.sort_by(f64::total_cmp);
    knots
}

/// Into so many parts an edge that is no line is divided at first, from knot to knot.
pub(super) const PARTS: usize = 8;

/// The ends of an edge, its knots, and what divides it between them into `parts` if it is no line.
pub(super) fn first_places(e: &SrcEdge, parts: usize) -> Vec<f64> {
    let is_line = matches!(&*e.c, occt_geom::Curve::Line(_));
    let parts = if is_line { 1 } else { parts };
    let knots = knots_between(&e.c, e.f, e.l);
    let between = |k: &[f64]| {
        let (from, way) = (k[0], k[1] - k[0]);
        (0..parts).map(move |y| from + way * y as f64 / parts as f64)
    };
    let mut places: Vec<f64> = knots.windows(2).flat_map(between).collect();
    places.push(e.l);
    places
}

/// Points joined to lines, from neighbour to neighbour: first those with two ends, then the closed ones, whose first point
/// comes again at the end.
fn lines_through(next: &[Vec<usize>]) -> Vec<Vec<usize>> {
    let mut used = vec![false; next.len()];
    let mut lines = Vec::new();
    for ends in [1, 2] {
        for start in 0..next.len() {
            if used[start] || next[start].len() != ends {
                continue;
            }
            used[start] = true;
            let mut line = vec![start];
            let mut at = start;
            while let Some(&n) = next[at].iter().find(|&&n| !used[n]) {
                tick();
                used[n] = true;
                line.push(n);
                at = n;
            }
            if ends == 2 {
                line.push(start);
            }
            lines.push(line);
        }
    }
    lines
}

#[derive(Clone, Copy)]
struct Turn {
    uv: Pnt2d,
    end: EndRef,
    /// The normal changes sign on the segment or the place comes from its edge.
    bracketed: bool,
}

/// A surface at a place of a fold.
struct AtFold {
    /// The direction in space along which the surface stands upright and turns back. Seen along z it is a point.
    upright: Vec3,
    /// How the surface bends along it. Seen along z both its sheets lie on this side of the fold.
    bend: Vec3,
    /// Not made a unit.
    normal: Vec3,
}

impl AtFold {
    fn of(s: &Surf, q: Pnt2d) -> AtFold {
        let d = s.d2(q.x(), q.y());
        let (a, b) = (d.d1u, d.d1v);
        let na = a.x() * a.x() + a.y() * a.y();
        let nb = b.x() * b.x() + b.y() * b.y();
        let both = a.x() * b.x() + a.y() * b.y();
        let (w1, w2) = if na > nb {
            (-both / na, 1.0)
        } else {
            (1.0, -both / nb.max(1e-300))
        };
        AtFold {
            upright: a * w1 + b * w2,
            bend: d.d2u * (w1 * w1) + d.d2uv * (2.0 * w1 * w2) + d.d2v * (w2 * w2),
            normal: a.crossed(&b),
        }
    }
}

impl Surf {
    /// The place of a fold beside the chord from `a` to `b`, over its part `l`: where the normal's z is 0 on the line across
    /// the chord (in the surface's own metric). And whether it is a good one.
    fn across(&self, a: Pnt2d, b: Pnt2d, l: f64) -> (Pnt2d, bool) {
        let d = b.xy() - a.xy();
        let q0 = a.xy() + d * l;
        let at = self.d1(q0.x(), q0.y());
        let (mu, mv) = (at.d1u.magnitude().max(1e-12), at.d1v.magnitude().max(1e-12));
        let (dx, dy) = (d.x() * mu, d.y() * mv);
        if f64::hypot(dx, dy) < 1e-300 {
            return (Pnt2d::from_xy(q0), false);
        }
        let n = XY::new(-dy / mu, dx / mv); // as long as the chord
        let mut s = 0.0;
        let mut good = false;
        for _ in 0..40 {
            let q = q0 + n * s;
            let (g, gu, gv, m) = self.g(q.x(), q.y());
            let gs = gu * n.x() + gv * n.y();
            if g.abs() <= 1e-15 * m.max(1e-30) {
                good = true;
                break;
            }
            if gs == 0.0 {
                break;
            }
            let ns = between(s + between(-g / gs, -0.25, 0.25), -1.0, 1.0);
            if (ns - s).abs() < 1e-15 {
                good = g.abs() < 1e-9 * m;
                break;
            }
            s = ns;
        }
        let mut q = Pnt2d::from_xy(q0 + n * s);
        if !self.u_periodic {
            q.set_x(between(q.x(), self.su0, self.su1));
        }
        if !self.v_periodic {
            q.set_y(between(q.y(), self.sv0, self.sv1));
        }
        (q, good && s.abs() < 0.9)
    }

    /// Keep both ends. Between bracketed turns, use the fold itself where the triangle signs
    /// came from neighbouring normals and the segment does not contain a zero.
    fn fold_guides(&self, line: &[usize], turns: &[Turn]) -> Vec<usize> {
        let mut kept = Vec::with_capacity(line.len());
        let mut last = 0;
        for (i, &n) in line.iter().enumerate() {
            if i != 0 && i + 1 != line.len() && !turns[n].bracketed {
                continue;
            }
            if i > last + 1 {
                let (a, b) = (turns[line[last]], turns[n]);
                if !a.bracketed
                    || !b.bracketed
                    || self.at(a.uv).distance(&self.at(b.uv)) < FOLD_STEP
                    || !self.across(a.uv, b.uv, 0.5).1
                {
                    kept.extend_from_slice(&line[last + 1..i]);
                }
            }
            kept.push(n);
            last = i;
        }
        // A closed fold needs at least three distinct places, including across a periodic seam.
        if let [a, _, b] = kept.as_slice() {
            if self.at(turns[*a].uv).distance(&self.at(turns[*b].uv)) < FOLD_STEP {
                return line.to_vec();
            }
        }
        kept
    }

    /// Whether a fold runs back from `a` to `b`, two places of it: `Some(false)` with the side where the normal's z is more
    /// than 0 on its left. None where that cannot be told.
    fn runs_back(&self, a: Pnt2d, b: Pnt2d) -> Option<bool> {
        let d = b.xy() - a.xy();
        let back = [a, b].map(|p| {
            let at = self.d1(p.x(), p.y());
            let (_, gu, gv, _) = self.g(p.x(), p.y());
            let (mu, mv) = (at.d1u.magnitude(), at.d1v.magnitude());
            let (tx, ty, dx, dy) = (gv * mu, -gu * mv, d.x() * mu, d.y() * mv);
            let along = tx * dx + ty * dy;
            (along.abs() > 0.5 * f64::hypot(tx, ty) * f64::hypot(dx, dy)).then_some(along < 0.0)
        });
        back[0].filter(|_| back[0] == back[1])
    }

    /// Which of the places of a fold lead from its first to its last without turning back: the one place that decides where
    /// a fold ends. Triangles that reach over a hollow border lie on each other out there, and a fold through them runs out
    /// and back again.
    fn straight_on(&self, places: &[Pnt2d]) -> Vec<usize> {
        let steps: Vec<Option<bool>> = places
            .windows(2)
            .map(|two| self.runs_back(two[0], two[1]))
            .collect();
        if !(steps.contains(&Some(true)) && steps.contains(&Some(false))) {
            return (0..places.len()).collect();
        }
        let (mut at, mut gone, mut was) = (vec![0.0], 0.0, false);
        for (two, back) in places.windows(2).zip(steps) {
            let far = self.at(two[0]).distance(&self.at(two[1]));
            was = back.unwrap_or(was);
            at.push(at[at.len() - 1] + if was { -far } else { far });
            gone += far;
        }
        let last = places.len() - 1;
        let whole = at[last];
        let hair = 1e-3 * (gone - whole.abs()); // chords are shorter than their fold
        if whole.abs() <= hair {
            return Vec::new();
        }
        let mut kept = vec![0];
        for i in 1..last {
            let (x, before) = (at[i] / whole, at[kept[kept.len() - 1]] / whole);
            if x > before && x < 1.0 - hair / whole.abs() {
                kept.push(i);
            }
        }
        kept.push(last);
        kept
    }

    /// The sine of the angle between a fold at `p` and the direction `d` on the surface.
    fn turned_from_fold(&self, p: Pnt2d, d: XY) -> f64 {
        let at = self.d1(p.x(), p.y());
        let (_, gu, gv, _) = self.g(p.x(), p.y());
        let (mu, mv) = (at.d1u.magnitude(), at.d1v.magnitude());
        let (tx, ty) = (-gv * mu, gu * mv);
        let (cx, cy) = (d.x() * mu, d.y() * mv);
        let q = f64::hypot(tx, ty) * f64::hypot(cx, cy);
        if q < 1e-300 {
            0.0
        } else {
            (tx * cy - ty * cx).abs() / q
        }
    }

    /// Puts places between `a` and `b`, two of a fold, until it turns only a little between neighbours, and `b`.
    fn fill_fold(&self, a: Pnt2d, b: Pnt2d, depth: usize, places: &mut Vec<Pnt2d>) {
        let d = b.xy() - a.xy();
        if depth < 10
            && self.at(a).distance(&self.at(b)) > 1e-5
            && (self.turned_from_fold(a, d) > 0.2 || self.turned_from_fold(b, d) > 0.2)
        {
            let (m, good) = self.across(a, b, 0.5);
            if good {
                self.fill_fold(a, m, depth + 1, places);
                self.fill_fold(m, b, depth + 1, places);
                return;
            }
        }
        places.push(b);
    }
}

impl Sweep {
    /// Fills `curves`, `gap_folds` and `ends`, and puts the crossings behind the `edges`.
    pub fn make_curves(&mut self) -> Step {
        self.lay_corners();
        let mut corners = Corners::default();
        for (i, e) in self.edges.iter().enumerate() {
            if let Some([first, last]) = e.v {
                corners.0.insert(Corners::key(i, e.f), first);
                corners.0.insert(Corners::key(i, e.l), last);
            }
        }
        for e in 0..self.edges.len() {
            tick();
            self.curves_of_edge(e, &mut corners)?;
        }
        self.add_crossings()?;
        self.add_folds(&mut corners)?;
        self.drop_hidden();
        Ok(())
    }

    /// Puts the corners of upright faces on the lines that these stand over. Else each of them would leave a spike there,
    /// for the edges that end in it lie on the lines.
    fn lay_corners(&mut self) {
        // Per corner the lines, and how far (mm) it can be beside them, all together.
        let mut over: BTreeMap<usize, (Vec<Trace>, f64)> = BTreeMap::new();
        for c in &self.coedges {
            let Some(trace) = self.faces[c.face].trace else {
                continue;
            };
            let e = &self.edges[c.edge];
            for v in e.v.into_iter().flatten() {
                let (traces, loose) = over.entry(v).or_default();
                if !traces.contains(&trace) {
                    traces.push(trace);
                    *loose += e.tol.max(self.options.fit);
                }
            }
        }
        for (v, (traces, loose)) in over {
            tick();
            let p = self.ends[v];
            let on_each = || traces.iter().fold(p, |p, trace| trace.laid(p));
            self.ends[v] = self.meeting(&traces, p, loose).unwrap_or_else(on_each);
        }
    }

    /// The place, as high as `p`, where all these lines meet, if it is less than `loose` (mm) from there. None if two of
    /// them are beside each other, or if it is not known where: a line is known to [`KNOWN`], and where two meet at a flat
    /// angle must still be known to a place of the map.
    fn meeting(&self, traces: &[Trace], p: Pnt, loose: f64) -> Option<Pnt> {
        let snap = self.options.snap;
        let is_on_all = |q: &Pnt| (traces.iter()).all(|x| x.off([q.x(), q.y()]).abs() < snap);
        let (mut at, mut found, mut longest) = ([p.x(), p.y()], None, loose);
        // As the lines go on straight from there. With round ones it takes some steps, each much shorter than the one
        // before.
        loop {
            let (mut xx, mut xy, mut yy, mut x, mut y) = (0.0, 0.0, 0.0, 0.0, 0.0);
            for trace in traces {
                let ([a, b], off) = (trace.across(at), trace.off(at));
                (xx, xy, yy) = (xx + a * a, xy + a * b, yy + b * b);
                (x, y) = (x + a * off, y + b * off);
            }
            let det = xx * yy - xy * xy;
            let step = [(yy * x - xy * y) / det, (xx * y - xy * x) / det];
            let far = step[0].hypot(step[1]);
            let is_known = det > (KNOWN / snap).powi(2);
            if !is_known || far.is_nan() || far >= longest {
                return found.filter(is_on_all);
            }
            at = [at[0] - step[0], at[1] - step[1]];
            (found, longest) = (Some(Pnt::new(at[0], at[1], p.z())), far / 2.0);
        }
    }

    /// Drops folds with the material outside: there a surface's own upper sheet covers the lower one from below and the
    /// other way round from above, so such a fold bounds a gap, never what is visible. Not where a grown part turns inside
    /// out in a crease: what looks hidden can be all that keeps two regions apart.
    fn drop_hidden(&mut self) {
        if self.options.folded {
            return;
        }
        let hidden = each(self.curves.len(), |i| self.hidden(&self.curves[i]));
        for (k, hidden) in std::mem::take(&mut self.curves).into_iter().zip(hidden) {
            if !hidden {
                self.curves.push(k);
            } else if k.fold {
                self.gap_folds.push(k);
            }
        }
    }

    /// z of the outward normal of a face on its border.
    fn edge_normal_z(&self, c: &CoEdge, t: f64) -> f64 {
        let q = place(&c.pc, t);
        self.faces[c.face].normal_z(q.x(), q.y())
    }

    /// How much the normal's z changes per mm on the way in from a border. A rounding that runs into a flat end stands
    /// upright all along that border: what its normal does there is what it does just inside.
    fn slope_inside(&self, c: &CoEdge, t: f64) -> f64 {
        let Ok(at) = c.pc.d1(t) else { return f64::NAN };
        let s = &self.faces[c.face];
        let (q, d) = (at.p, at.d1);
        let (_, gu, gv, m) = s.g(q.x(), q.y());
        let on = s.d1(q.x(), q.y());
        let far = (on.d1u * -d.y() + on.d1v * d.x()).magnitude(); // the step to the left, in mm
        if m * far < 1e-300 {
            return 0.0;
        }
        let g = (-gu * d.y() + gv * d.x()) / (m * far);
        // Seen from outside the face lies to the left of its border.
        if c.rev {
            -g
        } else {
            g
        }
    }

    /// The sign of the normal's z at node `k` of a border: 0 on a face that stands upright all over.
    fn sign_at(&self, c: &CoEdge, k: usize) -> i32 {
        let s = &self.faces[c.face];
        if s.side {
            0
        } else {
            c.nd.get(k).map_or(1, |&n| i32::from(s.sn[n]))
        }
    }

    /// Where a face runs into another one that stands upright all over (`other`'s), and stands upright itself all along that
    /// border: its signs there become those just inside. Whether it is so.
    fn sign_upright_border(&mut self, c: usize, other: usize) -> bool {
        let other = self.coedges[other].face;
        let c = &self.coedges[c];
        let s = &self.faces[c.face];
        if s.side || !self.faces[other].side || c.nd.len() < 3 {
            return false;
        }
        // A spline that should be upright there is so to about 1e-6.
        if !c.nd.iter().all(|&n| s.g[n].abs() < 1e-5) {
            return false;
        }
        let slopes: Vec<f64> = c
            .param_at
            .iter()
            .map(|&t| self.slope_inside(c, t))
            .collect();
        // A face that is nearly flat says nothing there but its noise.
        let most = slopes.iter().fold(0.0_f64, |most, g| most.max(g.abs()));
        if most <= 1e-2 {
            return false;
        }
        // Its ends are corners of the face. Where it turns over right at one, they keep the sign that the mesh gives them.
        let is_told = |k: usize| {
            let is_end = k == 0 || k + 1 == c.nd.len();
            slopes[k].abs() > if is_end { 1e-6 * most } else { 0.0 }
        };
        let signs: Vec<(usize, i8)> = (0..c.nd.len())
            .filter(|&k| is_told(k))
            .map(|k| (c.nd[k], if slopes[k] < 0.0 { -1 } else { 1 }))
            .collect();
        let face = c.face;
        for (n, sign) in signs {
            self.faces[face].sn[n] = sign;
        }
        true
    }

    /// Between which nodes of its border a face turns over, and at which parameter.
    fn turns_on_edge(&self, c: &CoEdge, upright: bool) -> Step<Vec<(usize, f64)>> {
        let e = &self.edges[c.edge];
        let mut turns = Vec::new();
        for (k, at) in c.param_at.windows(2).enumerate() {
            if self.sign_at(c, k) * self.sign_at(c, k + 1) >= 0 {
                continue;
            }
            let slope = |t| {
                if upright {
                    self.slope_inside(c, t)
                } else {
                    self.edge_normal_z(c, t)
                }
            };
            let mut t = root(slope, at[0], at[1]);
            for end in [e.f, e.l] {
                if e.c.d0(end)?.distance(&e.c.d0(t)?) < 1e-6 && (end - t).abs() < 0.5 * (e.l - e.f)
                {
                    t = end;
                }
            }
            turns.push((k, t));
        }
        Ok(turns)
    }

    /// Divides an edge where one of its faces turns over.
    fn curves_of_edge(&mut self, e: usize, corners: &mut Corners) -> Step {
        let &[c0, c1] = self.edges[e].ce.as_slice() else {
            let e = &self.edges[e];
            let middle = e.c.d0((e.f + e.l) / 2.0).ok();
            let why = "an edge does not have two faces";
            return Err(Stop::Wrong(why.into(), None).on_part(middle));
        };
        let uses = [c0, c1];
        let upright = [
            self.sign_upright_border(c0, c1),
            self.sign_upright_border(c1, c0),
        ];
        let mut turns = [
            self.turns_on_edge(&self.coedges[c0], upright[0])?,
            self.turns_on_edge(&self.coedges[c1], upright[1])?,
        ];
        // On a smooth edge both faces turn at the same point. On one with a kink they turn at two, however slight it is, and
        // the folds of the two faces begin there.
        let c = self.edges[e].c.clone();
        let [first, second] = &mut turns;
        for y in second {
            let p = c.d0(y.1)?;
            for x in &*first {
                if c.d0(x.1)?.distance(&p) < 1e-7 {
                    y.1 = x.1;
                    break;
                }
            }
        }
        let mut cuts = vec![self.edges[e].f, self.edges[e].l];
        for (c, turns) in uses.into_iter().zip(turns) {
            for (k, t) in turns {
                self.coedges[c].trans.insert(k, t);
                cuts.push(t);
            }
        }
        cuts.sort_by(f64::total_cmp);
        cuts.dedup();
        for cut in cuts.windows(2) {
            let mut k = self.stretch_of_edge(e, uses, cut[0], cut[1]);
            k.g = [
                corners.at(&mut self.ends, &self.edges, e, k.ta)?,
                corners.at(&mut self.ends, &self.edges, e, k.tb)?,
            ];
            if k.s.iter().any(|s| s.sgn != 0) {
                self.curves.push(k);
            }
        }
        Ok(())
    }

    /// A curve whose ends are not known yet.
    fn stretch_of_edge(&self, edge: usize, uses: [usize; 2], ta: f64, tb: f64) -> Curve {
        let e = &self.edges[edge];
        let uses = uses.map(|c| &self.coedges[c]);
        let is_line = matches!(&*e.c, occt_geom::Curve::Line(_));
        let mut k = Curve {
            edge,
            c: Some(e.c.clone()),
            ta,
            tb,
            ..Default::default()
        };
        match e.trace {
            // A circle that is this one needs no holding.
            Some(Trace::Round { middle, radius }) => {
                let is_same = |c: Circ| {
                    let o = [c.location().x(), c.location().y()];
                    distance(o, middle).max((c.radius() - radius).abs()) < KNOWN
                };
                k.held = !is_line && !upright_circle(&k).is_some_and(is_same);
                (k.middle, k.radius) = (middle, radius);
            }
            trace => k.trace = trace,
        }
        k.s = (uses.iter())
            .map(|c| self.side_of_edge(c, (ta, tb)))
            .collect();
        let near = 1e-9 * (e.l - e.f);
        let is_inside = |t: &f64| *t > ta + near && *t < tb - near;
        let places = first_places(e, if self.options.grown { 2 } else { PARTS });
        k.base = vec![ta];
        k.base.extend(places.into_iter().filter(is_inside));
        k.base.push(tb);
        if k.s[0].face == k.s[1].face {
            k.on = Some(0);
        } else if k.trace.is_some() {
            k.on = uses.iter().position(|c| self.faces[c.face].trace.is_some());
        } else if !k.held {
            k.on = self.steeper(&k);
        }
        k
    }

    fn side_of_edge(&self, c: &CoEdge, (ta, tb): (f64, f64)) -> CurveSide {
        let m = (ta + tb) / 2.0;
        let sgn = if self.faces[c.face].side {
            0
        } else {
            let mut g = self.edge_normal_z(c, m);
            if g.abs() < self.options.gzero * 10.0 {
                // A stretch between two turns can be so short that it has no node.
                let mut nearest = 0;
                for (k, t) in c.param_at.iter().enumerate() {
                    if (t - m).abs() < (c.param_at[nearest] - m).abs() {
                        nearest = k;
                    }
                }
                let has_node = c.param_at.get(nearest).is_some_and(|&t| t >= ta && t <= tb);
                if has_node || g == 0.0 {
                    g = f64::from(self.sign_at(c, nearest));
                }
            }
            if g < 0.0 {
                -1
            } else {
                1
            }
        };
        let left = if sgn > 0 { !c.rev } else { c.rev };
        CurveSide {
            face: c.face,
            sgn,
            pc: Some(c.pc.clone()),
            left,
        }
    }

    /// Which side of an edge has a face so steep all along that the edge must be exactly on it.
    fn steeper(&self, k: &Curve) -> Option<usize> {
        let [s0, s1] = k.s.as_slice() else {
            return None;
        };
        let faces = [&self.faces[s0.face], &self.faces[s1.face]];
        // Along a loose edge of a flat face that stands upright, such as one that a cut made, the other face ends a little
        // before it or behind it. What goes behind it would have a top and no bottom.
        let is_loose = self.edges[k.edge].tol > self.options.fit;
        if faces[0].side != faces[1].side && is_loose {
            return Some(usize::from(faces[1].side));
        }
        if faces[0].side || faces[1].side {
            return None;
        }
        let most = [0, 1].map(|j| {
            (0..9).fold(0.0_f64, |most, i| {
                let t = k.ta + (k.tb - k.ta) * (f64::from(i) + 0.5) / 9.0;
                let q = self.curve_uv(k, j, t);
                most.max(faces[j].normal_z(q.x(), q.y()).abs())
            })
        });
        let j = usize::from(most[1] < most[0]);
        if most[j] >= 0.05 {
            // At a shared seam the trimmed face can end inside its supporting surface.
            // Use that boundary where the other side is a whole patch.
            return (self.options.grown
                && faces[0].rect != faces[1].rect
                && s0.sgn == s1.sgn
                && self.edges[k.edge].tol > super::corners::NOTHING)
                .then_some(usize::from(faces[0].rect));
        }
        // A rounding that runs into the face is as steep there: then the one that is no spline.
        let is_spline = |j: usize| matches!(&*faces[j].s, Surface::BSpline(_));
        if most[1 - j] < 4.0 * most[j] && is_spline(j) && !is_spline(1 - j) {
            return Some(1 - j);
        }
        Some(j)
    }

    /// The crossings as curves of the map, like edges between two faces: of two that are seen from below, on either side the
    /// lower one is seen. A hair is added at an end, for it is where one of the faces ends, and that is known to a millionth
    /// of a mm. Not where another crossing goes on: the hair would run along it.
    fn add_crossings(&mut self) -> Step {
        let mut known = BTreeMap::new();
        let mut uses: BTreeMap<usize, usize> = BTreeMap::new();
        for end in self.options.crossings.iter().flat_map(|x| x.end) {
            *uses.entry(end).or_default() += 1;
        }
        for x in self.options.crossings.clone() {
            let loose = x.end.map(|end| uses.get(&end) == Some(&1));
            self.add_crossing(&x, loose, &mut known)?;
        }
        Ok(())
    }

    /// The place in `ends` of the start (0) or the end (1) of a crossing. `known` has them by their numbers.
    fn end_of_crossing(
        &mut self,
        x: &Crossing,
        end: usize,
        known: &mut BTreeMap<usize, usize>,
    ) -> usize {
        *known.entry(x.end[end]).or_insert_with(|| {
            self.ends.push(x.point[end]);
            self.ends.len() - 1
        })
    }

    fn sign_on_crossing(&self, x: &Crossing, j: usize, t: f64) -> Step<i32> {
        let q = x.at[j].d0(t)?;
        let g = self.faces[x.face[j]].normal_z(q.x(), q.y());
        Ok(if g < 0.0 { -1 } else { 1 })
    }

    /// mm between a crossing and its faces, at most, and a little more: near a tip it is not as exact as elsewhere.
    fn off_crossing(&self, x: &Crossing) -> Step<f64> {
        let knots = knots_between(&x.c, x.from, x.to);
        let mut off: f64 = 0.0;
        for w in knots.windows(2) {
            for part in [0.0, 0.25, 0.5, 0.75] {
                let t = w[0] + (w[1] - w[0]) * part;
                let p = x.c.d0(t)?;
                for (face, c) in x.face.iter().zip(&x.at) {
                    off = off.max(self.faces[*face].at(c.d0(t)?).distance(&p));
                }
            }
        }
        Ok(1.2 * off)
    }

    /// The parameters of a crossing between which neither of its faces turns over.
    fn cuts_of_crossing(&self, x: &Crossing) -> Step<Vec<f64>> {
        const N: u32 = 64;
        let at = |i: u32| x.from + (x.to - x.from) * f64::from(i) / f64::from(N);
        let mut cuts = vec![x.from, x.to];
        for i in 0..N {
            for j in 0..2 {
                let (mut lo, mut hi) = (at(i), at(i + 1));
                let before = self.sign_on_crossing(x, j, lo)?;
                if before == self.sign_on_crossing(x, j, hi)? {
                    continue;
                }
                for _ in 0..HALVINGS {
                    let m = (lo + hi) / 2.0;
                    if self.sign_on_crossing(x, j, m)? == before {
                        lo = m;
                    } else {
                        hi = m;
                    }
                }
                cuts.push((lo + hi) / 2.0);
            }
        }
        cuts.sort_by(f64::total_cmp);
        // Where a face crosses itself the line ends in a tip, a place at which it folds over. Right before it the normal
        // turns with every rounding, and means nothing.
        let mut tips = Vec::new();
        for t in [x.from, x.to] {
            let [p, q] = [x.at[0].d0(t)?, x.at[1].d0(t)?];
            if x.face[0] == x.face[1] && p.distance(&q) < 1e-9 {
                tips.push(x.c.d0(t)?);
            }
        }
        let mut kept = Vec::new();
        for t in cuts {
            let p = x.c.d0(t)?;
            let is_end = t == x.from || t == x.to;
            if is_end || tips.iter().all(|tip| tip.distance(&p) > 2e-3) {
                kept.push(t);
            }
        }
        Ok(kept)
    }

    fn add_crossing(
        &mut self,
        x: &Crossing,
        loose: [bool; 2],
        known: &mut BTreeMap<usize, usize>,
    ) -> Step {
        let edge = self.edges.len();
        let off = self.off_crossing(x)?.max(1e-6);
        self.edges.push(SrcEdge {
            v: None,
            e: Builder.make_edge(Some(x.c.clone()), off),
            c: x.c.clone(),
            f: x.from,
            l: x.to,
            ce: Vec::new(),
            tol: off,
            trace: None,
        });
        let cuts = self.cuts_of_crossing(x)?;
        let mut before = self.end_of_crossing(x, 0, known);
        let mut seen = [false; 2];
        for (i, cut) in cuts.windows(2).enumerate() {
            let (ta, tb) = (cut[0], cut[1]);
            if tb - ta < 1e-9 * (x.to - x.from) {
                continue;
            }
            let is_last = i + 2 == cuts.len();
            let end = if is_last {
                self.end_of_crossing(x, 1, known)
            } else {
                self.ends.push(x.c.d0(tb)?);
                self.ends.len() - 1
            };
            let g = [std::mem::replace(&mut before, end), end];
            if let Some(s) = self.sides_of_crossing(x, (ta + tb) / 2.0)? {
                seen[0] |= i == 0;
                seen[1] |= is_last;
                let mut base: Vec<f64> = knots_between(&x.c, ta, tb)
                    .windows(2)
                    .flat_map(|k| {
                        let (from, step) = (k[0], k[1] - k[0]);
                        (0..8).map(move |y| from + step * f64::from(y) / 8.0)
                    })
                    .collect();
                base.push(tb);
                let c = Some(x.c.clone());
                self.curves.push(Curve {
                    edge,
                    c,
                    ta,
                    tb,
                    g,
                    s,
                    base,
                    ..Default::default()
                });
            }
        }
        for (z, t) in [x.from, x.to].into_iter().enumerate() {
            let at = x.c.d1(t)?;
            if !seen[z] || !loose[z] || at.d1.magnitude() < 1e-12 {
                continue;
            }
            let way = Dir::from_vec(if z == 0 { at.d1.reversed() } else { at.d1 })?;
            let c = HCurve::new(Line::from_pnt_dir(at.p, way).into());
            let (ta, tb) = (0.0, 2e-3);
            let from = self.end_of_crossing(x, z, known);
            self.ends.push(c.d0(tb)?);
            self.curves.push(Curve {
                edge,
                c: Some(c),
                ta,
                tb,
                base: vec![ta, tb],
                g: [from, self.ends.len() - 1],
                ..Default::default()
            });
        }
        Ok(())
    }

    /// Round parameter `m`. None where one face is seen from below and one from above: neither covers the other.
    fn sides_of_crossing(&self, x: &Crossing, m: f64) -> Step<Option<Vec<CurveSide>>> {
        let sgn = self.sign_on_crossing(x, 0, m)?;
        if sgn != self.sign_on_crossing(x, 1, m)? {
            return Ok(None);
        }
        let up = self.rises_left(x, 0, m)? - self.rises_left(x, 1, m)?;
        let left = (up < 0.0) == (sgn < 0);
        let side = |j: usize, left| CurveSide {
            face: x.face[j],
            sgn,
            pc: Some(x.at[j].clone()),
            left,
        };
        Ok(Some(vec![side(0, left), side(1, !left)]))
    }

    /// How the height of one of the faces changes per mm sideways, square to a crossing: to its left.
    fn rises_left(&self, x: &Crossing, j: usize, t: f64) -> Step<f64> {
        let d = x.c.d1(t)?.d1;
        let q = x.at[j].d0(t)?;
        let at = self.faces[x.face[j]].d1(q.x(), q.y());
        let n = at.d1u.crossed(&at.d1v);
        let l = f64::hypot(d.x(), d.y());
        if l < 1e-300 || n.z().abs() < 1e-12 * n.magnitude() {
            return Ok(0.0);
        }
        Ok((n.x() * d.y() - n.y() * d.x()) / (l * n.z()))
    }

    fn add_folds(&mut self, corners: &mut Corners) -> Step {
        let mut on_borders = vec![TurnsOnBorders::new(); self.faces.len()];
        for (i, c) in self.coedges.iter().enumerate() {
            for &k in c.trans.keys() {
                on_borders[c.face].insert(side_of(c.nd[k], c.nd[k + 1]), (i, k));
            }
        }
        for folds in each(self.faces.len(), |f| self.silhouettes(f, &on_borders[f])) {
            let mut shared: BTreeMap<usize, usize> = BTreeMap::new();
            for mut k in folds? {
                for (z, t) in [k.ta, k.tb].into_iter().enumerate() {
                    let known = match k.r[z] {
                        EndRef::Edge(e, t) => {
                            Some(corners.at(&mut self.ends, &self.edges, e, t)?)
                        }
                        EndRef::Local(n) => shared.get(&n).copied(),
                        EndRef::None => None,
                    };
                    k.g[z] = match known {
                        Some(end) => end,
                        None => {
                            self.ends.push(self.curve_point(&k, t));
                            self.ends.len() - 1
                        }
                    };
                    if let EndRef::Local(n) = k.r[z] {
                        shared.insert(n, k.g[z]);
                    }
                }
                self.curves.push(k);
            }
        }
        Ok(())
    }

    /// The folds of face `f`, through the sides of its triangles where the normal's z has two signs.
    fn silhouettes(&self, f: usize, on_borders: &TurnsOnBorders) -> Step<Vec<Curve>> {
        let s = &self.faces[f];
        let mut folds = Vec::new();
        if s.side {
            return Ok(folds);
        }
        let mut number: BTreeMap<TriangleSide, usize> = BTreeMap::new();
        let mut turns: Vec<Turn> = Vec::new();
        let mut next: Vec<Vec<usize>> = Vec::new();
        for t in &s.t {
            tick();
            let mut ends = [None; 2];
            let sides = [(t[0], t[1]), (t[1], t[2]), (t[2], t[0])];
            let turning = sides.into_iter().filter(|&(a, b)| s.sn[a] != s.sn[b]);
            for (end, (a, b)) in ends.iter_mut().zip(turning) {
                *end = Some(*number.entry(side_of(a, b)).or_insert_with(|| {
                    turns.push(self.turn_between(s, side_of(a, b), on_borders));
                    next.push(Vec::new());
                    turns.len() - 1
                }));
            }
            if let [Some(a), Some(b)] = ends {
                if a != b {
                    next[a].push(b);
                    next[b].push(a);
                }
            }
        }
        let mut locals = 0;
        for line in lines_through(&next) {
            if let Some(k) = self.fold_through(f, &line, &turns, &mut locals)? {
                self.cut_at_cusps(k, &mut folds, &mut locals);
            }
        }
        Ok(folds)
    }

    /// Where a face turns over between two nodes, and what a fold ends at there.
    fn turn_between(&self, s: &Surf, side: TriangleSide, on_borders: &TurnsOnBorders) -> Turn {
        if let Some(&(c, k)) = on_borders.get(&side) {
            let c = &self.coedges[c];
            if let Some(&t) = c.trans.get(&k) {
                return Turn {
                    uv: place(&c.pc, t),
                    end: EndRef::Edge(c.edge, t),
                    bracketed: true,
                };
            }
        }
        let from = s.uv[side.0].xy();
        let way = s.uv[side.1].xy() - from;
        let g = |x: f64| {
            let q = from + way * x;
            s.normal_z(q.x(), q.y())
        };
        // A border the face stands upright along is no outline: that crosses beside it, inside.
        let beside = |n: usize, at: fn(f64) -> f64| {
            if s.g[n].abs() >= self.options.gzero {
                return at(0.0);
            }
            std::iter::successors(Some(1e-2), |x| Some(x / 4.0))
                .take_while(|&x| x > 1e-8)
                .map(at)
                .find(|&x| g(x) * f64::from(s.sn[n]) > 0.0)
                .unwrap_or(at(0.0))
        };
        let (a, b) = (beside(side.0, |x| x), beside(side.1, |x| 1.0 - x));
        let bracketed = g(a) * g(b) <= 0.0;
        let t = root(g, a, b);
        Turn {
            uv: Pnt2d::from_xy(from + way * t),
            end: EndRef::None,
            bracketed,
        }
    }

    /// The fold of face `f` through the `turns` that `line` names. None for one without a length. An end that is not on an
    /// edge gets the next number of `locals`.
    fn fold_through(
        &self,
        f: usize,
        line: &[usize],
        turns: &[Turn],
        locals: &mut usize,
    ) -> Step<Option<Curve>> {
        let s = &self.faces[f];
        let line = s.fold_guides(line, turns);
        let places: Vec<Pnt2d> = line.iter().map(|&n| turns[n].uv).collect();
        let line: Vec<usize> = s.straight_on(&places).iter().map(|&i| line[i]).collect();
        let (Some(&first), Some(&last)) = (line.first(), line.last()) else {
            return Ok(None);
        };
        let side = |sgn| CurveSide {
            face: f,
            sgn,
            pc: None,
            left: false,
        };
        let mut k = Curve {
            fold: true,
            s: vec![side(-1), side(1)],
            ..Default::default()
        };
        let mut length = 0.0;
        let mut before: Option<Pnt> = None;
        for (i, &n) in line.iter().enumerate() {
            let q = turns[n].uv;
            let p = s.at(q);
            if let Some(before) = before {
                let d = p.distance(&before);
                if d < FOLD_STEP {
                    if i + 1 == line.len() {
                        k.uv.pop();
                        k.uv.push(q);
                    }
                    continue;
                }
                length += d;
            }
            k.uv.push(q);
            k.ts.push(length);
            before = Some(p);
        }
        if k.uv.len() < 2 {
            return Ok(None);
        }
        if !length.is_finite() {
            let why = "a fold runs through a place where its surface has no value";
            // Beside the first of its places that has a value.
            let mut points = line.iter().map(|&n| s.at(turns[n].uv));
            let known = points.find(|p| p.x().is_finite());
            return Err(Stop::Wrong(why.into(), None).on_part(known));
        }
        k.tb = length;
        self.densify(&mut k);
        k.base.clone_from(&k.ts);
        let mut end = |n: usize| match turns[n].end {
            on_edge @ EndRef::Edge(..) => on_edge,
            _ => {
                *locals += 1;
                EndRef::Local(*locals - 1)
            }
        };
        let start = end(first);
        k.r = [start, if first == last { start } else { end(last) }];
        Ok(Some(k))
    }

    /// Adds places until the fold turns only a little between neighbours.
    fn densify(&self, k: &mut Curve) {
        let s = &self.faces[k.s[0].face];
        let mut places = vec![k.uv[0]];
        for two in k.uv.windows(2) {
            s.fill_fold(two[0], two[1], 0, &mut places);
        }
        if places.len() == k.uv.len() {
            return;
        }
        let mut length = 0.0;
        k.ts = vec![length];
        for two in places.windows(2) {
            length += s.at(two[1]).distance(&s.at(two[0])).max(1e-9);
            k.ts.push(length);
        }
        k.uv = places;
        k.tb = length;
    }

    /// Seen along z a fold turns back at a cusp: its two arms become separate curves.
    fn cut_at_cusps(&self, mut k: Curve, folds: &mut Vec<Curve>, locals: &mut usize) {
        k.lv = self.side_of_fold(&k);
        let mut cuts = vec![k.ta];
        let mut before: Option<(f64, bool)> = None;
        for t in places_to_look(&k) {
            let out = self.bends_out(&k, t);
            if let Some((mut a, was)) = before.filter(|&(_, was)| was != out) {
                let mut b = t;
                for _ in 0..HALVINGS {
                    let c = (a + b) / 2.0;
                    if self.bends_out(&k, c) == was {
                        a = c;
                    } else {
                        b = c;
                    }
                }
                cuts.push((a + b) / 2.0);
            }
            before = Some((t, out));
        }
        cuts.push(k.tb);
        if cuts.len() == 2 {
            folds.push(k);
            return;
        }
        let mut start = k.r[0];
        for (c, cut) in cuts.windows(2).enumerate() {
            let (a, b) = (cut[0], cut[1]);
            let is_last = c + 2 == cuts.len();
            if b - a < 1e-6 && !is_last {
                continue;
            }
            let end = if is_last {
                k.r[1]
            } else {
                *locals += 1;
                EndRef::Local(*locals - 1)
            };
            let mut arm = Curve {
                fold: true,
                s: k.s.clone(),
                tb: b - a,
                uv: vec![self.fold_uv(&k, a)],
                ts: vec![0.0],
                r: [std::mem::replace(&mut start, end), end],
                lv: k.lv,
                ..Default::default()
            };
            for (&t, &q) in k.ts.iter().zip(&k.uv) {
                if t > a + 1e-9 && t < b - 1e-9 {
                    arm.ts.push(t - a);
                    arm.uv.push(q);
                }
            }
            arm.ts.push(b - a);
            arm.uv.push(self.fold_uv(&k, b));
            arm.base.clone_from(&arm.ts);
            folds.push(arm);
        }
    }

    /// Whether the sheets of a fold lie outside of the solid there, by the surface alone. It changes at a cusp.
    fn bends_out(&self, k: &Curve, t: f64) -> bool {
        let s = &self.faces[k.s[0].face];
        let at = AtFold::of(s, self.fold_uv(k, t));
        (at.bend.x() * at.normal.x() + at.bend.y() * at.normal.y()) * s.sign > 0.0
    }

    /// Whether what lies at a curve is covered by its own sheets, from below and from above.
    fn hidden(&self, k: &Curve) -> bool {
        let middles = (0..5).map(|i| k.ta + (k.tb - k.ta) * (f64::from(i) + 0.5) / 5.0);
        if k.fold {
            return middles.into_iter().all(|t| self.bends_out(k, t));
        }
        // A hair at the end of a crossing has no sides.
        let ([s0, s1], Some(c)) = (k.s.as_slice(), &k.c) else {
            return false;
        };
        if s0.sgn * s1.sgn >= 0 || s0.left != s1.left {
            return false;
        }
        let (upper, lower) = if s0.sgn > 0 { (0, 1) } else { (1, 0) };
        middles.into_iter().all(|t| {
            let Ok(at) = c.d1(t) else { return false };
            let d = at.d1;
            let l = f64::hypot(d.x(), d.y());
            if l < 1e-6 * d.magnitude() {
                return false;
            }
            let turn = if s0.left { 1.0 } else { -1.0 };
            let (hx, hy) = (-d.y() / l * turn, d.x() / l * turn);
            let rises = |j: usize| {
                let q = self.curve_uv(k, j, t);
                let at = self.faces[k.s[j].face].d1(q.x(), q.y());
                let n = at.d1u.crossed(&at.d1v);
                (n.z().abs() >= 1e-6 * n.magnitude()).then(|| -(n.x() * hx + n.y() * hy) / n.z())
            };
            let (Some(up), Some(low)) = (rises(upper), rises(lower)) else {
                return false;
            };
            up - low <= -1e-3
        })
    }

    /// 1 for the left of its curve in the map, -1 for the right. A fold lies on one side all along, cusps included: decided
    /// once, by weight.
    fn side_of_fold(&self, k: &Curve) -> i32 {
        let s = &self.faces[k.s[0].face];
        let mut weight = 0.0;
        for i in 0..15 {
            let t = k.ta + (k.tb - k.ta) * (f64::from(i) + 0.5) / 15.0;
            let at = AtFold::of(s, self.fold_uv(k, t));
            let c =
                f64::hypot(at.bend.x(), at.bend.y()) / at.upright.square_magnitude().max(1e-300);
            weight += if self.sheet_is_left(k, 0, t) { c } else { -c };
        }
        if weight >= 0.0 {
            1
        } else {
            -1
        }
    }

    pub fn curve_point(&self, k: &Curve, t: f64) -> Pnt {
        if k.fold {
            return self.faces[k.s[0].face].at(self.fold_uv(k, t));
        }
        if let Some(side) = k.on {
            let p = self.faces[k.s[side].face].at(self.curve_uv(k, side, t));
            return k.trace.map_or(p, |trace| trace.laid(p));
        }
        let p =
            k.c.as_ref()
                .map_or(Pnt::new(f64::NAN, f64::NAN, f64::NAN), |c| point(c, t));
        if k.held {
            let (middle, radius) = (k.middle, k.radius);
            return Trace::Round { middle, radius }.laid(p);
        }
        p
    }

    pub fn curve_uv(&self, k: &Curve, side: usize, t: f64) -> Pnt2d {
        if k.fold {
            return self.fold_uv(k, t);
        }
        let pc = k.s.get(side).and_then(|s| s.pc.as_ref());
        pc.map_or(Pnt2d::new(f64::NAN, f64::NAN), |pc| place(pc, t))
    }

    pub fn fold_uv(&self, k: &Curve, t: f64) -> Pnt2d {
        let (Some(&first), Some(&last)) = (k.uv.first(), k.uv.last()) else {
            return Pnt2d::new(f64::NAN, f64::NAN);
        };
        if t <= k.ta || k.uv.len() < 2 {
            return first;
        }
        if t >= k.tb {
            return last;
        }
        let i = k.ts.partition_point(|&at| at <= t).clamp(1, k.ts.len() - 1);
        let l = (t - k.ts[i - 1]) / (k.ts[i] - k.ts[i - 1]);
        let (a, b) = (k.uv[i - 1], k.uv[i]);
        if k.straight.get(i - 1) == Some(&true) {
            return Pnt2d::from_xy(a.xy() + (b.xy() - a.xy()) * l);
        }
        self.faces[k.s[0].face].across(a, b, l).0
    }

    /// Whether the sheet of side `side` lies to the left of the curve at `t`, seen from above and for `t` that grows.
    pub fn sheet_is_left(&self, k: &Curve, side: usize, t: f64) -> bool {
        if !k.fold {
            return k.s.get(side).is_some_and(|s| s.left);
        }
        if k.lv != 0 {
            return k.lv > 0;
        }
        let bend = AtFold::of(&self.faces[k.s[0].face], self.fold_uv(k, t)).bend;
        let h = (k.tb - k.ta) * 1e-3;
        let p0 = self.curve_point(k, (t - h).max(k.ta));
        let p1 = self.curve_point(k, (t + h).min(k.tb));
        (p1.x() - p0.x()) * bend.y() - (p1.y() - p0.y()) * bend.x() > 0.0
    }
}

/// Where to look whether a fold still bends the same way, in order. Closer and closer at the ends: a cusp may lie right
/// beside one.
fn places_to_look(k: &Curve) -> Vec<f64> {
    let m = (24 / k.ts.len().max(1)).max(1);
    let mut at: Vec<f64> = Vec::new();
    for two in k.ts.windows(2) {
        at.extend((0..m).map(|j| two[0] + (two[1] - two[0]) * (j as f64 + 0.5) / m as f64));
    }
    let (Some(&first), Some(&last)) = (at.first(), at.last()) else {
        return at;
    };
    let closer = |room: f64| {
        std::iter::successors(Some(2e-6), |w| Some(w * 3.0)).take_while(move |&w| w < 0.5 * room)
    };
    at.extend(closer(first - k.ta).map(|w| k.ta + w));
    at.extend(closer(k.tb - last).map(|w| k.tb - w));
    at.sort_by(f64::total_cmp);
    at
}

#[cfg(test)]
mod tests {
    use std::f64::consts::{FRAC_PI_2, PI};

    use occt_prim::api::MakeOneAxis;

    use super::*;

    fn curves_of(mut solid: MakeOneAxis, crossings: fn(&Sweep) -> Vec<Crossing>) -> Sweep {
        let mut s = Sweep::default();
        s.load(&solid.solid().unwrap()).unwrap();
        s.options.crossings = crossings(&s);
        s.make_curves().unwrap();
        s
    }

    #[test]
    fn the_root_is_found_or_the_nearer_end() {
        assert!((root(|x| x * x - 2.0, 0.0, 2.0) - 2f64.sqrt()).abs() < 1e-14);
        assert_eq!(root(|x| x + 1.0, 0.0, 2.0), 0.0);
        assert_eq!(root(|x| x - 3.0, 0.0, 2.0), 2.0);
    }

    #[test]
    fn open_lines_come_before_closed_ones() {
        // 0, 1 and 2 are a ring, 3 to 5 a line, and 6 is alone.
        let next = [
            vec![1, 2],
            vec![0, 2],
            vec![1, 0],
            vec![4],
            vec![3, 5],
            vec![4],
            vec![],
        ];
        assert_eq!(lines_through(&next), [vec![3, 4, 5], vec![0, 1, 2, 0]]);
    }

    #[test]
    fn a_ball_folds_once_round_its_equator() {
        let s = curves_of(MakeOneAxis::sphere(5.0), |_| Vec::new());
        let folds: Vec<&Curve> = s.curves.iter().filter(|k| k.fold).collect();
        assert_eq!((folds.len(), s.gap_folds.len()), (1, 0));
        let k = folds[0];
        assert_eq!(k.g[0], k.g[1]);
        for i in 0..=20 {
            let p = s.curve_point(k, k.ta + (k.tb - k.ta) * f64::from(i) / 20.0);
            assert!((f64::hypot(p.x(), p.y()) - 5.0).abs() < 1e-9 && p.z().abs() < 1e-9);
        }
        let at = |part: f64| s.curve_point(k, k.ta + (k.tb - k.ta) * part);
        let (p, q) = (at(0.4), at(0.41));
        let middle_is_left = (q.x() - p.x()) * -p.y() - (q.y() - p.y()) * -p.x() > 0.0;
        assert_eq!(s.sheet_is_left(k, 0, 0.0), middle_is_left);
    }

    #[test]
    fn only_a_bracketed_run_can_replace_an_excursion_off_the_equator() {
        let s = curves_of(MakeOneAxis::sphere(5.0), |_| Vec::new());
        let ball = &s.faces[0];
        let turn = |u, v, bracketed| Turn {
            uv: Pnt2d::new(u, v),
            end: EndRef::None,
            bracketed,
        };
        let mut turns = [
            turn(1.0, 0.0, true),
            turn(1.2, 0.02, false),
            turn(1.1, 0.01, false),
            turn(1.3, 0.0, true),
        ];
        let line = [0, 1, 2, 3];
        assert_eq!(ball.fold_guides(&line, &turns), [0, 3]);
        turns[3].bracketed = false;
        assert_eq!(ball.fold_guides(&line, &turns), line);
        turns[3] = turn(1.0, 0.0, true);
        assert_eq!(ball.fold_guides(&line, &turns), line);
    }

    #[test]
    fn a_fold_does_not_run_past_its_end_and_back() {
        let s = curves_of(MakeOneAxis::sphere(5.0), |_| Vec::new());
        let ball = &s.faces[0];
        let kept = |at: &[f64]| {
            let places: Vec<Pnt2d> = at.iter().map(|&u| Pnt2d::new(u, 0.0)).collect();
            ball.straight_on(&places)
        };
        assert_eq!(kept(&[1.0, 1.1, 1.2, 1.3]), [0, 1, 2, 3]);
        assert_eq!(kept(&[1.0, 1.1, 1.3, 1.5, 1.4, 1.25, 1.2]), [0, 1, 6]);
        assert_eq!(kept(&[1.0, 0.8, 0.9, 1.1, 1.2]), [0, 3, 4]);
        assert_eq!(kept(&[1.0, 1.1, 1.2, 1.1, 1.0]), [0usize; 0]);
    }

    #[test]
    fn a_corner_is_laid_where_its_lines_meet() {
        let s = Sweep::default();
        let straight = |angle: f64, o: [f64; 2]| Trace::Straight {
            o,
            across: [angle.cos(), angle.sin()],
        };
        let round = Trace::Round {
            middle: [30.0, 41.0],
            radius: 1.0,
        };
        let p = Pnt::new(30.0 + 7e-6, 40.0 - 4e-6, 5.0);
        let laid = |traces: &[Trace], loose: f64| {
            let q = s.meeting(traces, p, loose)?;
            let far = |trace: &Trace| trace.off([q.x(), q.y()]).abs();
            assert!(traces.iter().all(|trace| far(trace) < 1e-13), "{q:?}");
            assert_eq!(q.z(), 5.0);
            Some(q.distance(&p))
        };
        let through = |angle: f64| straight(angle, [30.0, 40.0]);
        let known = p.distance(&Pnt::new(30.0, 40.0, 5.0));
        for traces in [
            &[through(0.0), through(FRAC_PI_2)][..],
            &[through(0.3), through(1.0), through(-0.8)],
            &[through(0.0), round],
        ] {
            assert!((laid(traces, 2e-5).unwrap() - known).abs() < 1e-13);
            assert_eq!(laid(traces, 5e-6), None);
        }
        // Two flat faces of one plane, the one turned round: where on their line the corner is they do not say.
        for i in 0..100 {
            let angle = 0.03 * f64::from(i);
            let other = [30.0 + 7.0 * angle.sin(), 40.0 - 7.0 * angle.cos()];
            let turned = straight(angle + PI, other);
            assert_eq!(laid(&[through(angle), turned], 2e-5), None, "{angle}");
        }
        // Two that are a hair beside each other have no place with a third one: it would lie on neither.
        let beside = straight(0.0, [30.0 + 1e-7, 40.0]);
        let three = [through(0.0), through(FRAC_PI_2), beside];
        assert_eq!(laid(&three, 2e-5), None);
        assert_eq!(laid(&[through(FRAC_PI_2), round], 2e-5), None);
    }

    #[test]
    fn a_loose_seam_uses_the_trimmed_side_of_a_grown_face() {
        let mut s = curves_of(MakeOneAxis::cone(10.0, 5.0, 10.0).unwrap(), |_| Vec::new());
        let mut k = s
            .curves
            .iter()
            .find(|k| k.s[0].face != k.s[1].face && k.s[0].sgn == k.s[1].sgn)
            .unwrap()
            .clone();
        s.options.grown = true;
        s.edges[k.edge].tol = 1e-5;
        s.faces[k.s[0].face].rect = true;
        s.faces[k.s[1].face].rect = false;
        assert_eq!(s.steeper(&k), Some(1));
        k.s.swap(0, 1);
        assert_eq!(s.steeper(&k), Some(0));
        k.s[0].sgn *= -1;
        assert_eq!(s.steeper(&k), None);
    }

    #[test]
    fn the_edge_of_a_steep_wall_lies_on_the_wall() {
        let on_walls = |top: f64| {
            let s = curves_of(MakeOneAxis::cone(10.0, top, 10.0).unwrap(), |_| Vec::new());
            let rims = s.curves.iter().filter(|k| k.s[0].face != k.s[1].face);
            let on: Vec<bool> = rims
                .map(|k| k.on.is_some_and(|side| !s.faces[k.s[side].face].plane))
                .collect();
            on
        };
        assert_eq!(on_walls(9.9), [true, true]);
        assert_eq!(on_walls(5.0), [false, false]);
    }

    /// Parts of the rim of a ball's cap, each from one place of it (0 to 1) to another and with the numbers of its ends.
    /// They stand in for lines where two faces run through each other.
    fn along_the_rim(s: &Sweep, parts: &[([f64; 2], [usize; 2])]) -> Vec<Crossing> {
        let is_rim = |e: &&SrcEdge| s.coedges[e.ce[0]].face != s.coedges[e.ce[1]].face;
        let e = s.edges.iter().find(is_rim).unwrap();
        let uses = [&s.coedges[e.ce[0]], &s.coedges[e.ce[1]]];
        let crossing = |&(part, end): &([f64; 2], [usize; 2])| {
            let [from, to] = part.map(|x| e.f + (e.l - e.f) * x);
            Crossing {
                c: e.c.clone(),
                from,
                to,
                face: uses.map(|c| c.face),
                at: uses.map(|c| c.pc.clone()),
                end,
                point: [from, to].map(|t| e.c.d0(t).unwrap()),
            }
        };
        parts.iter().map(crossing).collect()
    }

    #[test]
    fn a_crossing_reaches_a_hair_beyond_its_ends() {
        // Both the cap and its flat top are seen from above. How many curves along the rim there are, and how many hairs.
        let count = |crossings: fn(&Sweep) -> Vec<Crossing>| {
            let s = curves_of(MakeOneAxis::sphere_lat(5.0, 0.2, 1.0).unwrap(), crossings);
            let all = s.curves.iter().filter(|k| s.edges[k.edge].v.is_none());
            let (hairs, along): (Vec<&Curve>, Vec<&Curve>) = all.partition(|k| k.s.is_empty());
            assert!(along.iter().all(|k| k.s[0].left != k.s[1].left));
            assert!(hairs.iter().all(|k| k.tb == 2e-3));
            (along.len(), hairs.len())
        };
        assert_eq!(count(|s| along_the_rim(s, &[([0.0, 0.5], [0, 1])])), (1, 2));
        let two = |s: &Sweep| along_the_rim(s, &[([0.0, 0.2], [0, 1]), ([0.2, 0.5], [1, 2])]);
        assert_eq!(count(two), (2, 2));
        assert_eq!(count(|s| along_the_rim(s, &[([0.0, 1.0], [0, 0])])), (1, 0));
    }

    #[test]
    fn a_fold_across_a_periodic_seam_keeps_its_interior() {
        let s = curves_of(MakeOneAxis::sphere(5.0), |_| Vec::new());
        let turn = |u, v, bracketed| Turn {
            uv: Pnt2d::new(u, v),
            end: EndRef::None,
            bracketed,
        };
        let turns = [
            turn(0.0, 0.0, true),
            turn(2.0, 1e-8, false),
            turn(4.0, 1e-8, false),
            turn(2.0 * PI, 0.0, true),
        ];
        let line = [0, 1, 2, 3];
        let ball = &s.faces[0];
        assert!(ball.at(turns[0].uv).distance(&ball.at(turns[3].uv)) < 1e-7);
        assert!(ball.at(turns[0].uv).distance(&ball.at(turns[1].uv)) > 5.0);
        assert!(
            s.fold_through(0, &line, &turns, &mut 0).unwrap().is_some(),
            "remaining guides {:?}",
            ball.fold_guides(&line, &turns)
        );
        let closed = [0, 1, 2, 3, 0];
        let ring = [
            turn(0.0, 0.0, true),
            turn(0.5, 0.0, false),
            turn(1.0, 0.0, true),
            turn(2.0, 0.0, false),
        ];
        assert_eq!(ball.fold_guides(&closed, &ring), closed);
    }
}
