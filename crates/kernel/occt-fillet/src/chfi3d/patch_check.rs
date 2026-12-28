//! How far a round, or a free patch at the end of one, lies from the ball that rolls. (Not in OCCT.)
//!
//! Where a round has lost a face and runs on over an edge, OCCT's sections are circles across the edge that was asked
//! for, not those of the ball; and a surface that is made longer by its tangents leaves the ball's way.
//!
//! The patch of `PerformMoreThreeCorner` keeps to its borders, and is a free surface between them. Where one round ends, the
//! right surface is known: the one of the ball that rolls on between the two faces, or between a face and an edge at the
//! corner that is left of the other. A point of the patch is held for right where one of these says so, and also where it
//! cannot be asked.

use std::f64::consts::PI;

use occt_bndbase::uv_bounds::uv_bounds;
use occt_brepadaptor::{BRepAdaptorCurve, BRepAdaptorCurve2d, BRepAdaptorSurface};
use occt_classify::fclass2d::FClass2d;
use occt_extrema2::ext_ps::ProjectPointOnSurf;
use occt_extrema2::gen_ext_ps::ExtAlgo;
use occt_geom::{GeomAdaptorSurface, HSurface, Surface, SurfaceType};
use occt_gp::{precision, Pnt, Pnt2d, Vec2d, XYZ};
use occt_topo::brep::tool as brep_tool;
use occt_topo::{top_exp, topods, Edge, Explorer, Face, ShapeEnum, State, Vertex};

use crate::error::Result;

/// So many places are asked along each side of the box around the patch.
const PLACES: i32 = 16;

/// So many steps are made from a place that is off to the top beside it.
const STEPS: usize = 12;

/// So near (mm) to one ball a point is not asked against the next one.
pub(super) const ENOUGH: f64 = 1.0e-3;

/// So near (mm) to the plane across the way of a ball a point belongs to that ball: the error is far below [`ENOUGH`].
const SAME: f64 = 1.0e-4;

/// One of the two faces of the round, made larger.
pub(super) struct Support {
    surface: GeomAdaptorSurface,
    /// The middle of a sphere, and 1 or -1 where its normal goes out or in. A sphere has poles: the derivatives tell no normal
    /// there, and beyond them the opposite one.
    sphere: Option<(XYZ, f64)>,
    /// Where the round touches it: at least one place. The search for the ball beside a point starts at the nearest.
    places: Vec<(Pnt2d, XYZ)>,
    /// The radius, with the sign of the side of the normal on which the ball is.
    side: f64,
}

impl Support {
    pub(super) fn new(surface: &HSurface, places: &[Pnt2d], side: f64) -> Result<Support> {
        let surface = GeomAdaptorSurface::new(surface)?;
        let sphere = (surface.get_type() == SurfaceType::Sphere).then(|| surface.sphere()).transpose()?;
        let sphere = sphere.map(|s| (s.location().xyz(), if s.position().direct() { 1.0 } else { -1.0 }));
        let mut made = Support { surface, sphere, places: vec![], side };
        made.add(places)?;
        Ok(made)
    }

    /// Of a round, made with a ball of the same size about `middle` at the first of the `places`: the ball on its other side.
    pub(super) fn on_round(surface: &HSurface, places: &[Pnt2d], r: f64, middle: &XYZ) -> Result<Option<Support>> {
        let mut made = Support::new(surface, places, r)?;
        let Some((_, centre)) = places.first().and_then(|q| made.ball(q.x(), q.y())) else { return Ok(None) };
        let touch = made.places[0].1;
        if (centre - touch).dot(*middle - touch) > 0.0 {
            made.side = -r;
        }
        Ok(Some(made))
    }

    /// The same face for the ball on its other side.
    pub(super) fn other_side(&self) -> Support {
        Support { surface: self.surface.clone(), sphere: self.sphere, places: self.places.clone(), side: -self.side }
    }

    /// Whether the ball lies on the same side of the face as that of `other`, a support on the same face.
    pub(super) fn is_beside(&self, other: &Support) -> bool {
        self.side * other.side > 0.0
    }

    /// The centre of the ball that touches the face at the foot of `c`, and how far `c` lies from the foot to its side.
    pub(super) fn depth(&self, c: &XYZ) -> Option<(XYZ, f64)> {
        if let Some((middle, sense)) = self.sphere {
            let far = (*c - middle).modulus();
            let out = (*c - middle) * (1.0 / far.max(1.0e-12));
            let radius = (self.places.first()?.1 - middle).modulus();
            let side = sense * self.side;
            return Some((middle + out * (radius + side), (far - radius) * side.signum()));
        }
        let at = nearest(&self.places, c)?;
        let x = root::<2>(
            &|x| {
                let d = self.surface.d1(x[0], x[1]).ok()?;
                let off = *c - d.p.xyz();
                let along = |t: XYZ| off.dot(t) / t.modulus().max(1.0e-12);
                Some([along(d.d1u.xyz()), along(d.d1v.xyz())])
            },
            [at.x(), at.y()],
        )?;
        let (touch, centre) = self.ball(x[0], x[1])?;
        Some((centre, (*c - touch).dot(centre - touch) / self.side.abs()))
    }

    /// Places on the same face where another part of the round touches it.
    pub(super) fn add(&mut self, places: &[Pnt2d]) -> Result<()> {
        for q in places {
            self.places.push((*q, self.surface.d0(q.x(), q.y())?.xyz()));
        }
        Ok(())
    }

    /// Where the ball touches the face, and its centre.
    pub(super) fn ball(&self, u: f64, v: f64) -> Option<(XYZ, XYZ)> {
        self.normal(u, v).map(|(p, n, long)| (p, p + n * (self.side / long)))
    }

    /// The place on the face, and the direction from there to the ball, of length 1.
    pub(super) fn toward(&self, u: f64, v: f64) -> Option<(XYZ, XYZ)> {
        self.normal(u, v).map(|(p, n, long)| (p, n * (self.side.signum() / long)))
    }

    /// The place on the face, a normal there, and how long this is.
    fn normal(&self, u: f64, v: f64) -> Option<(XYZ, XYZ, f64)> {
        let d = self.surface.d1(u, v).ok()?;
        let n = match self.sphere {
            Some((middle, sense)) => (d.p.xyz() - middle) * sense,
            None => d.d1u.crossed(&d.d1v).xyz(),
        };
        let long = n.modulus();
        (long > 1.0e-12).then(|| (d.p.xyz(), n, long))
    }
}

/// The parameters of the place that is nearest to `p`.
fn nearest<T: Copy>(places: &[(T, XYZ)], p: &XYZ) -> Option<T> {
    places.iter().map(|(at, q)| ((*q - *p).modulus(), *at)).min_by(|a, b| a.0.total_cmp(&b.0)).map(|(_, at)| at)
}

/// An edge on which the ball may roll, with the parameters at which the search for it starts.
pub(super) struct Rail {
    curve: BRepAdaptorCurve,
    places: Vec<(f64, XYZ)>,
}

impl Rail {
    pub(super) fn new(edge: &Edge, places: &[f64]) -> Result<Rail> {
        let curve = BRepAdaptorCurve::new(edge)?;
        let places = places.iter().map(|&t| Ok((t, curve.d0(t)?.xyz()))).collect::<Result<_>>()?;
        Ok(Rail { curve, places })
    }

    pub(super) fn whole(edge: &Edge) -> Result<Rail> {
        let (first, last) = brep_tool::range(edge);
        let places: Vec<f64> = (0..=PLACES).map(|i| first + (last - first) * f64::from(i) / f64::from(PLACES)).collect();
        Rail::new(edge, &places)
    }
}

/// Both faces, each with the side on which a ball of the radius `r` lies: the one where its first places on both fit
/// together best. They need not belong to one position of the ball: the round may end earlier on one face.
pub(super) fn supports(on: [(&HSurface, &[Pnt2d]); 2], r: f64) -> Result<Option<[Support; 2]>> {
    let [(s, at), (t, to)] = on;
    let mut both = [Support::new(s, at, r)?, Support::new(t, to, r)?];
    let mut best: Option<(f64, [f64; 2])> = None;
    for sides in [[r, r], [r, -r], [-r, r], [-r, -r]] {
        both.iter_mut().zip(sides).for_each(|(s, side)| s.side = side);
        let centre = |s: &Support| s.places.first().and_then(|(q, _)| Some(s.ball(q.x(), q.y())?.1));
        let (Some(a), Some(b)) = (centre(&both[0]), centre(&both[1])) else {
            return Ok(None);
        };
        let apart = (a - b).modulus();
        if best.is_none_or(|(least, _)| apart < least) {
            best = Some((apart, sides));
        }
    }
    Ok(best.map(|(_, sides)| {
        both.iter_mut().zip(sides).for_each(|(s, side)| s.side = side);
        both
    }))
}

/// Whether a ball rolls on both faces past the first of their places.
pub(super) fn roll_on(on: &[Support; 2]) -> bool {
    on.iter().all(|s| {
        let foot = s.places.first().and_then(|(_, p)| from_faces(on.each_ref(), p, ENOUGH, &mut None));
        foot.is_some_and(|off| off.abs() < ENOUGH)
    })
}

/// So many unknowns [`root`] can look for.
const MOST: usize = 6;

/// Where `f` is nothing, near `x`: Newton's way, with differences for the derivatives.
pub(super) fn root<const N: usize>(f: &dyn Fn(&[f64; N]) -> Option<[f64; N]>, mut x: [f64; N]) -> Option<[f64; N]> {
    let size = |y: &[f64; N]| y.iter().fold(0.0, |m: f64, v| m.max(v.abs()));
    let mut y = f(&x)?;
    for _ in 0..40 {
        if size(&y) < 1.0e-8 {
            return Some(x);
        }
        // The columns are the derivatives, and the last one is what is left.
        let mut m = [[0.0; MOST + 1]; N];
        for j in 0..N {
            let (mut to, h) = (x, 1.0e-6 * (1.0 + x[j].abs()));
            to[j] += h;
            let there = f(&to)?;
            (0..N).for_each(|i| m[i][j] = (there[i] - y[i]) / h);
        }
        (0..N).for_each(|i| m[i][MOST] = -y[i]);
        for j in 0..N {
            let k = (j..N).max_by(|&a, &b| m[a][j].abs().total_cmp(&m[b][j].abs()))?;
            m.swap(j, k);
            let row = m[j];
            if row[j].abs() < 1.0e-14 {
                return None;
            }
            for (_, other) in m.iter_mut().enumerate().filter(|(i, _)| *i != j) {
                let part = other[j] / row[j];
                (0..=MOST).for_each(|k| other[k] -= part * row[k]);
            }
        }
        let mut step = 1.0;
        loop {
            let to: [f64; N] = std::array::from_fn(|j| x[j] + step * m[j][MOST] / m[j][j]);
            match f(&to) {
                Some(there) if size(&there) < size(&y) => {
                    (x, y) = (to, there);
                    break;
                }
                _ if step < 1.0e-3 => return None,
                _ => step *= 0.5,
            }
        }
    }
    None
}

/// One position of the ball on both faces.
pub(super) struct Ball {
    pub(super) centre: XYZ,
    touches: [XYZ; 2],
    /// Where it rolls to, of length 1.
    way: XYZ,
}

impl Ball {
    /// How much of the way to the one touch, and of that to the other, makes the way to `p`, times something above 0. Both
    /// are above 0 where the round is between the centre and `p`.
    pub(super) fn parts(&self, p: &XYZ) -> [f64; 2] {
        parts(p, &self.centre, &self.touches)
    }
}

/// See [`Ball::parts`].
fn parts(p: &XYZ, c: &XYZ, [a, b]: &[XYZ; 2]) -> [f64; 2] {
    let (a, b, d) = (*a - *c, *b - *c, *p - *c);
    // d = x a + y b, by its products with both.
    let (aa, ab, bb, da, db) = (a.dot(a), a.dot(b), b.dot(b), d.dot(a), d.dot(b));
    [da * bb - db * ab, db * aa - da * ab]
}

/// The ball with the centre `c` that touches at two places: how far `p` lies outside it (below 0: inside), or nothing where
/// the round does not reach `p`.
fn beyond(p: &XYZ, c: &XYZ, touches: &[XYZ; 2], r: f64) -> Option<f64> {
    let least = -1.0e-3 * r.powi(4);
    parts(p, c, touches).iter().all(|&part| part >= least).then(|| (*p - *c).modulus() - r)
}

/// The position in which the ball on both faces is beside `p`.
pub(super) fn ball_beside(on: [&Support; 2], p: &XYZ) -> Option<Ball> {
    let [s, t] = on;
    let (at, to) = (nearest(&s.places, p)?, nearest(&t.places, p)?);
    let across = |a: XYZ, b: XYZ, c: XYZ, e: XYZ| {
        let way = (a - c).crossed(b - e);
        way * (1.0 / way.modulus().max(1.0e-12))
    };
    let x = root::<4>(
        &|x| {
            let ((a, c), (b, e)) = (s.ball(x[0], x[1])?, t.ball(x[2], x[3])?);
            let gap = c - e;
            Some([gap.x(), gap.y(), gap.z(), (*p - c).dot(across(a, b, c, e))])
        },
        [at.x(), at.y(), to.x(), to.y()],
    )?;
    let ((a, c), (b, e)) = (s.ball(x[0], x[1])?, t.ball(x[2], x[3])?);
    Some(Ball { centre: c, touches: [a, b], way: across(a, b, c, e) })
}

/// How far `p` lies outside the ball that rolls on both faces. `last` is the ball that was found for the point before.
pub(super) fn from_faces(on: [&Support; 2], p: &XYZ, enough: f64, last: &mut Option<Ball>) -> Option<f64> {
    let r = on[0].side.abs();
    let off = |ball: &Ball| beyond(p, &ball.centre, &ball.touches, r);
    // All points of one section have the same ball, and the search for it is what costs time.
    let same = last.as_ref().filter(|ball| (*p - ball.centre).dot(ball.way).abs() < SAME).and_then(off);
    if same.is_none_or(|off| off.abs() > enough) {
        *last = ball_beside(on, p);
        return last.as_ref().and_then(off);
    }
    same
}

/// How far `p` lies outside the ball that rolls on a face and an edge.
pub(super) fn from_edge(s: &Support, rail: &Rail, p: &XYZ) -> Option<f64> {
    let (r, edge) = (s.side.abs(), &rail.curve);
    let (at, start) = (nearest(&s.places, p)?, nearest(&rail.places, p)?);
    let x = root::<3>(
        &|x| {
            let ((a, c), e) = (s.ball(x[0], x[1])?, edge.d1(x[2]).ok()?);
            let b = e.p.xyz();
            let (way, along) = ((a - c).crossed(b - c), e.d1.xyz());
            let part = |v: XYZ, w: XYZ| v.dot(w) / w.modulus().max(1.0e-12);
            Some([(b - c).modulus() - r, part(b - c, along), part(*p - c, way)])
        },
        [at.x(), at.y(), start],
    )?;
    let within = x[2] >= edge.first_parameter() - 1.0e-6 && x[2] <= edge.last_parameter() + 1.0e-6;
    let ((a, c), b) = (s.ball(x[0], x[1])?, edge.d0(x[2]).ok()?.xyz());
    beyond(p, &c, &[a, b], r).filter(|_| within)
}

/// How far `p` lies outside of the nearest of the balls on both faces and on a face and an edge. Nothing where none of them
/// reaches `p`, or the ball on both faces is not found. Distances up to `enough` are not looked into. `last` as in
/// [`from_faces`].
fn beside(on: &[Support; 2], rails: &[Rail], p: &XYZ, enough: f64, last: &mut Option<Ball>) -> Option<f64> {
    let mut off = from_faces(on.each_ref(), p, enough, last);
    // (The ball on a face and an edge touches lower than the one on both faces, and reaches places that this one does not.)
    last.as_ref()?;
    for (rail, s) in rails.iter().flat_map(|rail| on.iter().map(move |s| (rail, s))) {
        if off.is_some_and(|off| off.abs() <= enough) {
            break;
        }
        off = off.into_iter().chain(from_edge(s, rail, p)).min_by(|a, b| a.abs().total_cmp(&b.abs()));
    }
    off
}

/// [`PLACES`] places between `a` and `b`, in equal steps.
fn even(a: f64, b: f64) -> Vec<f64> {
    (0..PLACES).map(|i| a + (b - a) * (f64::from(i) + 0.5) / f64::from(PLACES)).collect()
}

/// [`PLACES`] places between `a` and `b`, or more: in each piece between two of the `knots` more than its `degree`, and at
/// the zeros of a polynomial of Chebyshev. What a polynomial of that degree shows there is about a third at least of
/// what it is anywhere in the piece. (With equal steps it can swing to a thousand times as much near the ends.)
fn between(a: f64, b: f64, knots: &[f64], degree: i32) -> Vec<f64> {
    let mut ends = vec![a];
    ends.extend(knots.iter().copied().filter(|&k| k > a && k < b));
    ends.push(b);
    let pieces = ends.len() as i32 - 1;
    let each = (PLACES + pieces - 1).div_euclid(pieces).max(degree + 1);
    let part = |i: i32| (1.0 - (PI * (f64::from(i) + 0.5) / f64::from(each)).cos()) / 2.0;
    ends.windows(2).flat_map(|e| (0..each).map(move |i| e[0] + (e[1] - e[0]) * part(i))).collect()
}

/// From a place where `ask` tells `top` the way goes on to the top beside it, in steps up to `step`.
fn climb(ask: &mut dyn FnMut(f64, f64) -> Result<f64>, at: (f64, f64), step: (f64, f64), mut top: f64) -> Result<()> {
    let ((mut u, mut v), (mut du, mut dv)) = (at, step);
    for _ in 0..STEPS {
        let mut next = None;
        for (a, b) in [(u - du, v), (u + du, v), (u, v - dv), (u, v + dv)] {
            let here = ask(a, b)?;
            if here > top {
                (top, next) = (here, Some((a, b)));
            }
        }
        match next {
            Some(to) => (u, v) = to,
            None => (du, dv) = (du / 2.0, dv / 2.0),
        }
    }
    Ok(())
}

/// Places in the tips of `face`: for each corner those between its two edges, near the corner the nearest to each other. Each
/// comes with the way from the one edge to the other.
fn in_tips(face: &Face) -> Result<Vec<Vec<(Pnt2d, Vec2d)>>> {
    let mut ends: Vec<(Vertex, Vec<Pnt2d>)> = vec![];
    let mut tips = vec![];
    for edge in Explorer::find(face, ShapeEnum::Edge) {
        let edge = topods::edge(&edge)?;
        let Ok(curve) = BRepAdaptorCurve2d::new(&edge, face) else { continue };
        let curve = curve.adaptor();
        let (first, last) = brep_tool::range(&edge);
        let from = |a: f64, b: f64| -> Result<Vec<Pnt2d>> {
            (1..=PLACES).map(|i| Ok(curve.d0(a + (b - a) * (f64::from(i) / f64::from(PLACES)).powi(2))?)).collect()
        };
        let (start, end) = top_exp::vertices(&edge, false);
        for (vertex, line) in [(start, from(first, last)?), (end, from(last, first)?)] {
            for (_, other) in ends.iter().filter(|(v, _)| v.is_same(&vertex)) {
                let across = line.iter().zip(other).flat_map(|(a, b)| {
                    let way = Vec2d::from_points(a, b);
                    [0.25, 0.5, 0.75].map(|part| (Pnt2d::new(a.x() + way.x() * part, a.y() + way.y() * part), way))
                });
                tips.push(across.collect());
            }
            ends.push((vertex, line));
        }
    }
    Ok(tips)
}

/// The largest distance that `off` tells for a place on `face`, and where it is.
///
/// The places are inside and on the border; with `all_pieces` there are enough of them for each piece of the surface, and also
/// some in each tip of the face, which may lie between the others. From each that is more than [`ENOUGH`] off, and not less
/// than those around it, the way goes on to the top between them.
pub(super) fn farthest(face: &Face, all_pieces: bool, mut off: impl FnMut(&XYZ) -> Option<f64>) -> Result<(f64, Pnt)> {
    let surface = BRepAdaptorSurface::new(face, true)?;
    let (u0, u1, v0, v1) = uv_bounds(face)?;
    let within = FClass2d::new(face, precision::confusion())?;
    let (us, vs) = match surface.geom_surface().map(|s| &**s) {
        Some(Surface::BSpline(s)) if all_pieces => {
            (between(u0, u1, s.u_knots(), s.u_degree()), between(v0, v1, s.v_knots(), s.v_degree()))
        }
        _ => (even(u0, u1), even(v0, v1)),
    };
    let mut found = (0.0, Pnt::default());
    let mut ask = |u: f64, v: f64| -> Result<f64> {
        if within.perform(&Pnt2d::new(u, v), true)? == State::Out {
            return Ok(0.0);
        }
        let p = surface.d0(u, v)?;
        let told = off(&p.xyz()).unwrap_or(0.0).abs();
        if told > found.0 {
            found = (told, p);
        }
        Ok(told)
    };
    // (The sections of a round are its curves of one v.)
    let mut told = vec![];
    for (&v, &u) in vs.iter().flat_map(|v| us.iter().map(move |u| (v, u))) {
        told.push(ask(u, v)?);
    }
    let around = |i: usize, n: usize| i.saturating_sub(1)..(i + 2).min(n);
    for (j, i) in (0..vs.len()).flat_map(|j| (0..us.len()).map(move |i| (j, i))) {
        let top = told[j * us.len() + i];
        let is_less = |k: usize, l: usize| told[k * us.len() + l] <= top;
        if top <= ENOUGH || !around(j, vs.len()).all(|k| around(i, us.len()).all(|l| is_less(k, l))) {
            continue;
        }
        let step = |all: &[f64], i: usize| all[around(i, all.len())].windows(2).map(|e| e[1] - e[0]).fold(0.0, f64::max) / 2.0;
        climb(&mut ask, (us[i], vs[j]), (step(&us, i), step(&vs, j)), top)?;
    }
    for tip in if all_pieces { in_tips(face)? } else { vec![] } {
        let mut top = (0.0, Pnt2d::default(), Vec2d::default());
        for (q, way) in tip {
            let here = ask(q.x(), q.y())?;
            if here > top.0 {
                top = (here, q, way);
            }
        }
        let (top, q, way) = top;
        if top > ENOUGH {
            let step = way.magnitude() / 4.0;
            climb(&mut ask, (q.x(), q.y()), (step, step), top)?;
        }
    }
    // A long round may leave the ball only in a corner of its end, between all the places inside.
    for edge in Explorer::find(face, ShapeEnum::Edge) {
        let edge = topods::edge(&edge)?;
        if !brep_tool::degenerated(&edge) {
            let curve = BRepAdaptorCurve::new(&edge)?;
            for t in even(curve.first_parameter(), curve.last_parameter()) {
                let p = curve.d0(t)?;
                if let Some(off) = off(&p.xyz()).filter(|off| off.abs() > found.0) {
                    found = (off.abs(), p);
                }
            }
        }
    }
    Ok(found)
}

/// The largest distance of `face`, a face of a round, from the ball that rolls, and where it is.
pub(super) fn worst_of_face(face: &Face, on: &[Support; 2], rails: &[Rail], enough: f64) -> Result<(f64, Pnt)> {
    let mut last = None;
    farthest(face, false, |p| beside(on, rails, p, enough, &mut last))
}

/// The largest distance of the patch `surface` with the `border` from the ball that rolls on, and where it is. `rails` and
/// `faces` are the edges and faces at the corner. Distances up to `enough` are not looked into.
pub(super) fn worst(
    surface: &HSurface,
    border: &[Pnt2d],
    on: &[Support; 2],
    rails: &[Rail],
    faces: &[Face],
    enough: f64,
) -> Result<(f64, Pnt)> {
    let patch = GeomAdaptorSurface::new(surface)?;
    let faces = faces.iter().map(|f| Ok(brep_tool::surface_transformed(f)?)).collect::<Result<Vec<_>>>()?;
    let span = |of: fn(&Pnt2d) -> f64| {
        border.iter().map(of).fold((f64::MAX, f64::MIN), |m, x| (m.0.min(x), m.1.max(x)))
    };
    let ((u0, u1), (v0, v1)) = (span(Pnt2d::x), span(Pnt2d::y));
    let (mut found, mut last) = ((0.0, Pnt::default()), None);
    for k in 0..PLACES * PLACES {
        let part = |i: i32| (f64::from(i) + 0.5) / f64::from(PLACES);
        let (u, v) = (u0 + (u1 - u0) * part(k / PLACES), v0 + (v1 - v0) * part(k % PLACES));
        // Inside, if a ray from it crosses the border an odd number of times.
        let crosses = |i: usize| {
            let (a, b) = (&border[i], &border[(i + 1) % border.len()]);
            (a.y() > v) != (b.y() > v) && u < a.x() + (b.x() - a.x()) * (v - a.y()) / (b.y() - a.y())
        };
        if (0..border.len()).filter(|&i| crosses(i)).count() % 2 == 0 {
            continue;
        }
        let p = patch.d0(u, v)?;
        let at = p.xyz();
        let Some(mut off) = beside(on, rails, &at, enough, &mut last) else { continue };
        // Inside the ball it may be a point of a face that is left.
        if off < -enough {
            for face in faces.iter().flatten() {
                let near = ProjectPointOnSurf::new(&p, face, ExtAlgo::Grad)?;
                if near.nb_points() > 0 {
                    off = off.max(-near.lower_distance()?);
                }
            }
        }
        if off.abs() > found.0 {
            found = (off.abs(), p);
        }
    }
    Ok(found)
}

#[cfg(test)]
#[path = "../../tests/chfi3d_corner/patch_check.rs"]
mod tests;
