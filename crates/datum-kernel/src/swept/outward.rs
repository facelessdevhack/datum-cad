//! Where the edges and faces of a solid go that is grown, and the roundings between faces that part.

use std::f64::consts::PI;
use std::sync::Arc;

use occt_geom::geom2d::{Curve2d, GeomCurve2d};
use occt_geom::{
    BSplineCurve, BSplineSurface, Circle, Curve, CylindricalSurface, GeomCurve, GeomSurface,
    HCurve, HSurface, OffsetSurface, Surface, ToroidalSurface,
};
use occt_gp::{Ax2, Ax3, Dir, Pnt, Pnt2d, Vec2d, Vec3};

use super::basis::{joints, Basis, Joint, DEGREE};
use super::bend::{pulled, Bend, Pull};
use super::bow::Bow;
use super::each;
use super::fit::{interpolated, Through};
use super::grower::{askew, strays, together, Border, Grower, Meeting, Piece, Side, Use, BENT};
use crate::error::{fail, Answer};

/// Two places of a spline's parameter closer than this are one.
const SAME: f64 = 1e-9;
/// mm. A line, a circle, a cylinder or a torus stands for the moved edge or its rounding where it is no further off.
const EXACT: f64 = 1e-8;
/// mm. What the kernel itself fitted has noise of its own: below this more places are taken only as long as they help.
const NOISE: f64 = 1e-6;
/// The border of a face that is bent is held against its edges at so many places of each, at least and at most. It is on
/// them up to this (mm), if not after so many rounds or places of the face.
const FEWEST_PLACES: usize = 32;
const MOST_PLACES: usize = 4096;
const ALONG: f64 = 1e-7;
/// Or, if its own faces are farther from an edge than that, up to this part of how far they are, and no more than this (mm).
const ALONG_PART: f64 = 0.1;
const MOST_ALONG_LOOSE: f64 = 1e-5;
const MOST_ROUNDS: usize = 16;
const MOST_IDLE: usize = 3;
const MOST_ALONG: usize = 10_000;
/// So many places of an edge tell how loose it is.
const MANY_PLACES: usize = 1024;
/// Whole patches are fitted through 8, 16 or 32 even parts.
const FEWEST_PARTS: usize = 8;
const MOST_PARTS: usize = 32;
/// Radians. A rounding that goes round by more is no single arc of a rational spline.
const WIDEST_ARC: f64 = 2.6;

pub(super) struct MovedEdge {
    /// One curve for both faces, or one for each. They have the parameters of the edge.
    curves: Vec<HCurve>,
    /// mm that these are from the faces they lie on.
    pub loose: [f64; 2],
    pub round: Option<Round>,
    /// Beside whole patches: it was fitted through so many even parts.
    pub parts: Option<usize>,
}

impl MovedEdge {
    pub fn curve(&self, side: usize) -> &HCurve {
        &self.curves[side.min(self.curves.len() - 1)]
    }
    pub fn count(&self) -> usize {
        self.curves.len()
    }
}

/// The rounding along an outer edge, from the side of its first face to that of the second.
pub(super) struct Round {
    pub surface: HSurface,
    /// Where on it a place along the edge and between the two sides (0 to 1) lies: a cylinder and a torus have parameters of
    /// their own.
    zero: Pnt2d,
    pub along: Vec2d,
    pub across: Vec2d,
    /// One that is a rational spline goes round its arcs at a pace of its own.
    pub is_rational: bool,
}

impl Round {
    fn spline(surface: BSplineSurface, is_rational: bool) -> Round {
        let (along, across) = (Vec2d::new(1.0, 0.0), Vec2d::new(0.0, 1.0));
        let surface = Arc::new(Surface::BSpline(surface));
        Round {
            surface,
            zero: Pnt2d::new(0.0, 0.0),
            along,
            across,
            is_rational,
        }
    }
    /// Where on the way from 0 to 1 it has gone round by part `w` of the angle `turn`.
    pub fn pace(&self, w: f64, turn: f64) -> f64 {
        if !self.is_rational || turn < 1e-9 {
            return w;
        }
        let (a, b) = ((w * turn / 2.0).sin(), ((1.0 - w) * turn / 2.0).sin());
        a / (a + b)
    }
    pub fn on(&self, t: f64, s: f64) -> Pnt2d {
        self.zero.translated(&(self.along * t + self.across * s))
    }
    pub fn at(&self, t: f64, s: f64) -> Answer<Pnt> {
        let q = self.on(t, s);
        Ok(self.surface.d0(q.x(), q.y())?)
    }
}

/// A face that is one whole patch: its edges at either end in u, then in v, and whether each runs against the parameter
/// there.
pub(super) struct Sides {
    edges: [(usize, bool); 4],
    /// How many even parts it needs along u, and along v. Powers of two: the finer of two neighbours can then follow the
    /// curve between them exactly.
    parts: [usize; 2],
}

/// A surface, and the places each way that it goes through.
type OnPlaces = (BSplineSurface, [Vec<f64>; 2]);

/// Places from 0 to 1: the two ends, and the middles of `count` even parts.
fn places(count: usize) -> impl Iterator<Item = f64> {
    let middles = (0..count).map(move |i| (i as f64 + 0.5) / count as f64);
    middles.chain([0.0, 1.0])
}

pub(super) fn even(a: f64, b: f64, parts: usize) -> Vec<f64> {
    let step = |i: usize| {
        if i == parts {
            b
        } else {
            a + (b - a) * i as f64 / parts as f64
        }
    };
    (0..=parts).map(step).collect()
}

/// `count` parts of every span between two knots, so that the spline can follow what the surface does.
fn divide(knots: &[f64], count: usize) -> Vec<f64> {
    let mut out = vec![knots[0]];
    for k in knots.windows(2) {
        out.extend((1..=count).map(|j| k[0] + (k[1] - k[0]) * j as f64 / count as f64));
    }
    out
}

/// The knots between two places, and these. Where the first span would be tiny beside the next one it goes: a spline swings
/// there.
fn cut_off(knots: &[f64], from: f64, to: f64) -> Vec<f64> {
    let is_inside = |k: &&f64| **k > from + SAME && **k < to - SAME;
    let mut out = vec![from];
    out.extend(knots.iter().filter(is_inside));
    out.push(to);
    while out.len() > 2 && out[1] - out[0] < (out[2] - out[1]) / 8.0 {
        out.remove(1);
    }
    while let [.., a, b, c] = out[..] {
        if c - b >= (b - a) / 8.0 {
            break;
        }
        out.remove(out.len() - 2);
    }
    out
}

/// `p` with one more place in the middle of every span with one of the numbers `at` and of the two beside it. A span is no
/// more than three times as long as the next one: a spline would swing there.
fn finer(p: &[f64], at: &[f64]) -> Vec<f64> {
    let last = p.len() - 2;
    let mut is_cut = vec![false; last + 1];
    for x in at {
        let k = p.partition_point(|p| p <= x).clamp(1, last + 1) - 1;
        is_cut[k.saturating_sub(1)..=(k + 1).min(last)].fill(true);
    }
    let mut out = p.to_vec();
    while is_cut.contains(&true) {
        let mut next = Vec::with_capacity(2 * out.len());
        for (k, span) in out.windows(2).enumerate() {
            next.push(span[0]);
            if is_cut[k] {
                next.push((span[0] + span[1]) / 2.0);
            }
        }
        next.push(out[out.len() - 1]);
        out = next;
        let long: Vec<f64> = out.windows(2).map(|p| p[1] - p[0]).collect();
        let beside = |k: usize| [k.checked_sub(1), Some(k + 1)].into_iter().flatten();
        is_cut = (0..long.len())
            .map(|k| beside(k).any(|j| long.get(j).is_some_and(|x| long[k] > 3.0 * x)))
            .collect();
    }
    out
}

/// A spline through the rows of `d`, one per place of `p`. Where what it follows changes its pace all at once, at a kink,
/// two splines meet.
pub(super) fn spline(
    p: &[f64],
    kinks: &[f64],
    dim: usize,
    d: Vec<f64>,
    degree: usize,
) -> Answer<Through> {
    let last = p.len() - 1;
    let is_kink = |i: &usize| kinks.iter().any(|k| (p[*i] - k).abs() < SAME);
    let mut cuts = vec![0];
    cuts.extend((1..last).filter(is_kink));
    cuts.push(last);
    let mut out = Through {
        knots: Vec::new(),
        mults: Vec::new(),
        poles: d,
    };
    for (c, cut) in cuts.windows(2).enumerate() {
        let (first, last) = (cut[0], cut[1]);
        let rows = first * dim..(last + 1) * dim;
        let piece = if last - first < degree {
            None
        } else {
            interpolated(
                &p[first..=last],
                dim,
                out.poles[rows.clone()].to_vec(),
                degree,
            )
        };
        let Some(piece) = piece else {
            fail!("a grown curve could not be fitted");
        };
        out.poles[rows].copy_from_slice(&piece.poles);
        if let Some(joint) = out.mults.last_mut() {
            *joint = degree as i32;
        }
        let known = usize::from(c > 0);
        out.knots.extend_from_slice(&piece.knots[known..]);
        out.mults.extend_from_slice(&piece.mults[known..]);
    }
    Ok(out)
}

/// The spline through these points, one per place of `p`.
pub(super) fn curve_through(
    p: &[f64],
    kinks: &[f64],
    points: &[Pnt],
    degree: usize,
) -> Answer<HCurve> {
    let rows = points.iter().flat_map(|x| [x.x(), x.y(), x.z()]).collect();
    let s = spline(p, kinks, 3, rows, degree)?;
    let poles = s
        .poles
        .as_chunks()
        .0
        .iter()
        .map(|&[x, y, z]| Pnt::new(x, y, z))
        .collect();
    Ok(Arc::new(Curve::BSpline(BSplineCurve::new(
        poles,
        s.knots,
        s.mults,
        degree as i32,
        false,
    )?)))
}

/// A spline surface through `at(u, v)` for every u and v of the two lists.
fn surface_through(
    [u, v]: [&[f64]; 2],
    at: impl Fn(f64, f64) -> Answer<Pnt>,
    [kinks_u, kinks_v]: [&[f64]; 2],
    degree: usize,
) -> Answer<BSplineSurface> {
    let (n, m) = (u.len(), v.len());
    let mut rows = Vec::with_capacity(3 * n * m);
    for &a in u {
        for &b in v {
            occt_parallel::tick();
            let p = at(a, b)?;
            rows.extend([p.x(), p.y(), p.z()]);
        }
    }
    let along_u = spline(u, kinks_u, 3 * m, rows, degree)?;
    let mut rows = vec![0.0; 3 * n * m];
    for i in 0..n {
        for j in 0..m {
            let (from, to) = (3 * (i * m + j), 3 * (j * n + i));
            rows[to..to + 3].copy_from_slice(&along_u.poles[from..from + 3]);
        }
    }
    let along_v = spline(v, kinks_v, 3 * n, rows, degree)?;
    let mut poles = Vec::with_capacity(n * m);
    for i in 0..n {
        for j in 0..m {
            let p = &along_v.poles[3 * (j * n + i)..];
            poles.push(Pnt::new(p[0], p[1], p[2]));
        }
    }
    let (ku, kv, degree) = (&along_u, &along_v, degree as i32);
    let made = BSplineSurface::new(
        &poles, m, &ku.knots, &kv.knots, &ku.mults, &kv.mults, degree, degree, false, false,
    );
    Ok(made?)
}

/// How far (mm) `s` is from `at` at most, half way between the places along u (`way` 0) or v (1) and at the places of the
/// other.
fn off_between(
    s: &BSplineSurface,
    places: &[Vec<f64>; 2],
    way: usize,
    at: &dyn Fn(f64, f64) -> Answer<Pnt>,
) -> Answer<f64> {
    let mut off: f64 = 0.0;
    for x in places[way].windows(2) {
        let x = (x[0] + x[1]) / 2.0;
        for &y in &places[1 - way] {
            let (u, v) = if way == 0 { (x, y) } else { (y, x) };
            off = off.max(s.d0(u, v)?.distance(&at(u, v)?));
        }
    }
    Ok(off)
}

/// A spline surface through `at(u, v)` for every place of the one basis and of the other.
fn surface_on([u, v]: [&Basis; 2], at: impl Fn(f64, f64) -> Answer<Pnt>) -> Answer<BSplineSurface> {
    let (n, m) = (u.places.len(), v.places.len());
    let mut rows = Vec::with_capacity(3 * n * m);
    for &a in &u.places {
        for &b in &v.places {
            occt_parallel::tick();
            let p = at(a, b)?;
            rows.extend([p.x(), p.y(), p.z()]);
        }
    }
    let turned = |rows: &[f64], n: usize, m: usize| {
        let mut out = Vec::with_capacity(rows.len());
        for j in 0..m {
            (0..n).for_each(|i| out.extend_from_slice(&rows[3 * (i * m + j)..][..3]));
        }
        out
    };
    let along_u = u.through(3 * m, rows)?;
    let along_v = v.through(3 * n, turned(&along_u, n, m))?;
    let poles = turned(&along_v, m, n);
    let poles: Vec<Pnt> = (poles.as_chunks().0.iter())
        .map(|&[x, y, z]| Pnt::new(x, y, z))
        .collect();
    let made = BSplineSurface::new(
        &poles, m, &u.knots, &v.knots, &u.mults, &v.mults, 5, 5, false, false,
    );
    Ok(made?)
}

/// Where what is moved along the normals of a surface is not smooth: along u, and along v.
fn joints_of(s: &Surface) -> [Vec<Joint>; 2] {
    let of_curve = |c: &Curve| match c {
        Curve::BSpline(c) => joints(c.knots(), c.multiplicities(), c.degree()),
        _ => Vec::new(),
    };
    match s {
        Surface::BSpline(s) => [
            joints(s.u_knots(), s.u_multiplicities(), s.u_degree()),
            joints(s.v_knots(), s.v_multiplicities(), s.v_degree()),
        ],
        Surface::Revolution(s) => [Vec::new(), of_curve(s.basis_curve())],
        Surface::LinearExtrusion(s) => [of_curve(s.basis_curve()), Vec::new()],
        _ => [Vec::new(), Vec::new()],
    }
}

enum Along<'a> {
    /// Through these places, with these kinks.
    Places(&'a [f64], &'a [f64]),
    Basis(&'a Basis),
}

/// The inner knots at which a spline is not smooth to the second derivative.
fn kinks_of(knots: &[f64], mults: &[i32], degree: i32) -> Vec<f64> {
    let inner = 1..knots.len().saturating_sub(1);
    inner
        .filter(|&i| degree - mults[i] < 2)
        .map(|i| knots[i])
        .collect()
}

/// The kinks along u, and along v.
fn surface_kinks(s: &BSplineSurface) -> [Vec<f64>; 2] {
    [
        kinks_of(s.u_knots(), s.u_multiplicities(), s.u_degree()),
        kinks_of(s.v_knots(), s.v_multiplicities(), s.v_degree()),
    ]
}

fn surface_knots(s: &BSplineSurface) -> [Vec<f64>; 2] {
    let of =
        |knots: &[f64], first: i32, last: i32| knots[first as usize - 1..last as usize].to_vec();
    [
        of(s.u_knots(), s.first_u_knot_index(), s.last_u_knot_index()),
        of(s.v_knots(), s.first_v_knot_index(), s.last_v_knot_index()),
    ]
}

/// Which side of the whole patch `f` the edge runs along, evenly: 0, 1 at its ends in u, 2, 3 in v. And whether it runs
/// against the parameter.
fn side_of(f: &Side, e: &Border, u: &Use) -> Answer<Option<(usize, bool)>> {
    let (a, b) = (u.at.d0(e.from)?, u.at.d0(e.to)?);
    let (tu, tv) = (1e-7 * (f.u1 - f.u0), 1e-7 * (f.v1 - f.v0));
    for i in 1..8 {
        let q = u.at.d0(e.along(f64::from(i) / 8.0))?;
        let straight = |a: f64, b: f64| (a * f64::from(8 - i) + b * f64::from(i)) / 8.0;
        if (q.x() - straight(a.x(), b.x())).abs() > tu
            || (q.y() - straight(a.y(), b.y())).abs() > tv
        {
            return Ok(None);
        }
    }
    let end = |x: f64, x0: f64, x1: f64, near: f64| {
        let is_at = |end: f64| (x - end).abs() < near;
        if is_at(x0) {
            Some(0)
        } else {
            is_at(x1).then_some(1)
        }
    };
    let all_v = ((a.y() - b.y()).abs() - (f.v1 - f.v0)).abs() < tv;
    let all_u = ((a.x() - b.x()).abs() - (f.u1 - f.u0)).abs() < tu;
    Ok(if all_v && (a.x() - b.x()).abs() < tu {
        end(a.x(), f.u0, f.u1, tu).map(|k| (k, a.y() > b.y()))
    } else if all_u && (a.y() - b.y()).abs() < tv {
        end(a.y(), f.v0, f.v1, tv).map(|k| (k + 2, a.x() > b.x()))
    } else {
        None
    })
}

/// Beside a straight edge there is mostly a straight one, and beside a round one a round one.
fn exactly(e: &Border, at: impl Fn(f64) -> Answer<Pnt>) -> Answer<Option<HCurve>> {
    let first = at(e.from)?;
    let made = match &*e.curve {
        Curve::Line(l) => {
            let mut l = *l;
            l.translate(&Vec3::from_points(&e.curve.d0(e.from)?, &first))?;
            Curve::Line(l)
        }
        Curve::Circle(c) => {
            let axis = *c.axis().direction();
            let up = Vec3::from_dir(&axis);
            let middle = c
                .location()
                .translated(&(up * Vec3::from_points(c.location(), &first).dot(&up)));
            if middle.distance(&first) < 1e-6 {
                return Ok(None);
            }
            let place = Ax2::new(middle, axis, *c.x_axis().direction())?;
            Curve::Circle(Circle::new(place, middle.distance(&first))?)
        }
        _ => return Ok(None),
    };
    let is_it = agree(e, |t| Ok(made.d0(t)?.distance(&at(t)?)))?;
    Ok(is_it.then(|| Arc::new(made)))
}

/// Whether `off` is less than [`EXACT`] all along the edge.
fn agree(e: &Border, off: impl Fn(f64) -> Answer<f64>) -> Answer<bool> {
    for i in 0..=32 {
        // Not so where it is no number.
        let is_close = off(e.along(f64::from(i) / 32.0))? < EXACT;
        if !is_close {
            return Ok(false);
        }
    }
    Ok(true)
}

/// The largest value of `off` along the edge. Where it is more than nothing it can go up and down with every knot of the
/// faces: there it is looked at in many places, and more closely round the largest.
fn farthest(e: &Border, off: impl Fn(f64) -> Answer<f64>) -> Answer<f64> {
    let largest = |places: &[f64]| -> Answer<(f64, f64)> {
        let mut out = (0.0, places[0]);
        for &t in places {
            let off = off(t)?;
            // No number is no small one.
            if off.is_nan() || off > out.0 {
                out = (off, t);
            }
        }
        Ok(out)
    };
    let few = largest(&even(e.from, e.to, 64))?;
    if few.0 <= ALONG / 10.0 {
        return Ok(few.0);
    }
    let mut step = (e.to - e.from) / MANY_PLACES as f64;
    let (mut most, mut at) = largest(&even(e.from, e.to, MANY_PLACES))?;
    for _ in 0..4 {
        let near = even((at - step).max(e.from), (at + step).min(e.to), 8);
        let found = largest(&near)?;
        if found.0 > most {
            (most, at) = found;
        }
        step /= 4.0;
    }
    Ok(most)
}

/// Where the points of an edge go, on the side of either face.
pub(super) struct Directions<'a> {
    grower: &'a Grower,
    edge: &'a Border,
    /// Per side and end: how far the corner there is from the edge's own direction, square to that and along it.
    change: [[(Vec3, f64); 2]; 2],
    /// Per end, if the arcs do not take the short way: how far the middle of the one there is from the direction straight out
    /// from the edge.
    turned: [Vec3; 2],
}

impl<'a> Directions<'a> {
    pub fn new(grower: &'a Grower, edge: &'a Border) -> Answer<Directions<'a>> {
        let none = Vec3::new(0.0, 0.0, 0.0);
        let mut out = Directions {
            grower,
            edge,
            change: [[(none, 0.0); 2]; 2],
            turned: [none; 2],
        };
        for side in 0..2 {
            for (end, t) in [edge.from, edge.to].into_iter().enumerate() {
                let corner = &grower.corners[edge.ends[end]];
                let plain = out.plain(side, t)?;
                let change = corner.away_of(edge.uses[side].face)? - plain;
                let along = change.dot(&plain) / plain.square_magnitude();
                out.change[side][end] = (change - plain * along, along);
            }
        }
        if !edge.is_direct {
            for (end, t) in [edge.from, edge.to].into_iter().enumerate() {
                let corner = &grower.corners[edge.ends[end]];
                let to = match edge.arcs[end].map(|arc| &corner.arcs[arc]) {
                    Some(arc) => arc.out.unwrap_or_else(|| arc.bow(&corner.away).at(0.5)),
                    // It runs out: its two sides are one there.
                    None => corner.away_of(edge.uses[0].face)?,
                };
                out.turned[end] = to - grower.out_of(edge, t)?.1;
            }
        }
        Ok(out)
    }

    /// mm between the edge and the distance at most, as far as spline faces follow it.
    fn stray(&self) -> Answer<f64> {
        let exact = self.grower.exact_sides(self.edge);
        let mut stray: f64 = 0.0;
        for t in even(self.edge.from, self.edge.to, 16) {
            let normals = [
                self.grower.normal_at(self.edge, 0, t)?,
                self.grower.normal_at(self.edge, 1, t)?,
            ];
            if self.edge.is_apart() {
                for side in (0..2).filter(|side| !exact[*side]) {
                    stray = stray.max(strays(&self.at(side, t)?, &normals[side..=side]));
                }
            } else if exact != [true, true] {
                stray = stray.max(strays(&self.at(0, t)?, &normals));
            }
        }
        Ok(stray * self.grower.by)
    }

    /// The direction without regard to the corners.
    fn plain(&self, side: usize, t: f64) -> Answer<Vec3> {
        if self.edge.is_apart() {
            return self.grower.normal_at(self.edge, side, t);
        }
        let exact = self.grower.exact_sides(self.edge);
        let normal = |s: usize| self.grower.normal_at(self.edge, s, t);
        together([(normal(0)?, exact[0]), (normal(1)?, exact[1])])
    }

    /// The faces round a corner agree on where it goes. The edge gets there: all along it leaves its own way more and more,
    /// so evenly that a spline with few places follows it.
    fn at(&self, side: usize, t: f64) -> Answer<Vec3> {
        self.led(side, t, self.plain(side, t)?)
    }

    /// How much what the corner at either end asks for counts at `t`.
    fn parts(&self, t: f64) -> [f64; 2] {
        let w = (t - self.edge.from) / (self.edge.to - self.edge.from);
        [w, 1.0 - w].map(|far| {
            let x: f64 = 1.0 - far;
            x.powi(4) * (35.0 - (84.0 - (70.0 - 20.0 * x) * x) * x)
        })
    }

    /// `plain` as the corners turn it.
    fn led(&self, side: usize, t: f64, plain: Vec3) -> Answer<Vec3> {
        let mut n = plain;
        for (end, part) in self.parts(t).into_iter().enumerate() {
            // The edge may turn on its way: what goes along the faces at the corner does so here too.
            let (across, along) = self.change[side][end];
            let across = across - plain * (across.dot(&plain) / plain.square_magnitude());
            n += (across + plain * along) * part;
        }
        Ok(if self.edge.is_apart() {
            n.normalized()?
        } else {
            n
        })
    }

    pub fn point(&self, side: usize, t: f64) -> Answer<Pnt> {
        Ok(self
            .edge
            .curve
            .d0(t)?
            .translated(&(self.at(side, t)? * self.grower.by)))
    }

    /// The arc of the rounding at `t`.
    fn bow(&self, t: f64) -> Answer<Bow> {
        if self.edge.is_direct {
            return Ok(Bow::short(&self.at(0, t)?, &self.at(1, t)?));
        }
        let ([a, b], mut out) = self.grower.out_of(self.edge, t)?;
        for (turned, part) in self.turned.iter().zip(self.parts(t)) {
            out += *turned * part;
        }
        let (a, b) = (self.led(0, t, a)?, self.led(1, t, b)?);
        Ok(Bow::through(&a, &out.normalized()?, &b))
    }

    /// Whether the short way from the one side to the other takes no more than the part `most` from the distance anywhere.
    pub fn are_direct(&self, most: f64) -> Answer<bool> {
        for (end, arc) in self.edge.arcs.iter().enumerate() {
            let corner = &self.grower.corners[self.edge.ends[end]];
            if arc.is_some_and(|arc| corner.arcs[arc].out.is_some()) {
                return Ok(false);
            }
        }
        for t in even(self.edge.from, self.edge.to, 16) {
            let middle = (self.at(0, t)? + self.at(1, t)?).normalized();
            let along = self.edge.way(t)?;
            if !middle.is_ok_and(|middle| askew(&middle, &along) <= most) {
                return Ok(false);
            }
        }
        Ok(true)
    }

    pub fn arc_point(&self, t: f64, s: f64) -> Answer<Pnt> {
        let n = self.bow(t)?.at(s);
        Ok(self.edge.curve.d0(t)?.translated(&(n * self.grower.by)))
    }
}

impl Grower {
    /// Degree five follows a smooth surface with far fewer places than a cubic.
    fn degree(&self) -> usize {
        if self.is_large() {
            3
        } else {
            5
        }
    }

    /// mm between the edges and the distance at most, and which edge it is.
    pub fn farthest_stray(&self) -> Answer<(f64, usize)> {
        let all = each(self.edges.len(), |i| {
            Directions::new(self, &self.edges[i])?.stray()
        });
        let mut out = (0.0, 0);
        for (i, stray) in all.into_iter().enumerate() {
            let stray = stray?;
            if stray > out.0 {
                out = (stray, i);
            }
        }
        Ok(out)
    }

    /// None if its own normals take the face to its borders.
    pub fn bend(&self, face: usize) -> Answer<Option<Bend>> {
        let f = &self.faces[face];
        if f.is_exact() {
            return Ok(None);
        }
        let few = self.pulls(face, 16)?;
        if few.iter().all(|p| p.size() <= BENT) {
            return Ok(None);
        }
        Bend::new([f.u0, f.u1, f.v0, f.v1], &|count| self.pulls(face, count)).map(Some)
    }

    /// At `count` places and more along every edge of a face: how far the edge takes it from where its own normals do.
    fn pulls(&self, face: usize, count: usize) -> Answer<Vec<Pull>> {
        let f = &self.faces[face];
        let mut out = Vec::new();
        for piece in f.wires.iter().flatten() {
            let mut pull = |at: Pnt2d, way: Vec3| -> Answer<()> {
                occt_parallel::tick();
                let n = f.normal(at.x(), at.y())?;
                out.push(Pull::new(at, (way - n) * self.by, n));
                Ok(())
            };
            match *piece {
                Piece::Edge(edge, side) => {
                    let e = &self.edges[edge];
                    let to = Directions::new(self, e)?;
                    for w in places(count) {
                        let t = e.along(w);
                        pull(
                            e.uses[side].at.d0(t)?,
                            to.at(side, self.on_edge(e, side, t)?)?,
                        )?;
                    }
                }
                Piece::Tip(tip) => {
                    let tip = &self.tips[tip];
                    if tip.opens {
                        continue;
                    }
                    let way = self.corners[tip.corner].away_of(face)?;
                    for w in places(count) {
                        pull(tip.at.d0(tip.from + (tip.to - tip.from) * w)?, way)?;
                    }
                }
            }
        }
        Ok(out)
    }

    pub fn away(&self, face: usize, u: f64, v: f64) -> Answer<Pnt> {
        let f = &self.faces[face];
        match &self.bends[face] {
            Some(bend) => f.bent_away(u, v, self.by, bend),
            None => f.away(u, v, self.by),
        }
    }

    /// Where the grown edge is beside place `t` of a face's border: a face that does not meet the edge exactly does not
    /// afterwards either.
    pub fn border_at(&self, edge: usize, side: usize, t: f64) -> Answer<Pnt> {
        let (e, moved) = (&self.edges[edge], &self.moved_edges[edge]);
        if !e.gaps[side] {
            return Ok(moved.curve(side).d0(t)?);
        }
        let on = self.on_border(e, side, t)?;
        let t = self.on_edge(e, side, t)?;
        let gap = Vec3::from_points(&e.curve.d0(t)?, &on);
        Ok(moved.curve(side).d0(t)?.translated(&gap))
    }

    /// mm that a bent face may be from the moved border along an edge. Where the part's own faces are farther from their
    /// edge than that they say it no more exactly, and to follow it would take ever more poles.
    fn along(&self, edge: usize) -> f64 {
        if self.is_large() && !self.close_edges[edge] {
            return ALONG;
        }
        let [a, b] = self.edges[edge].off;
        (a.max(b) * ALONG_PART).clamp(ALONG, MOST_ALONG_LOOSE)
    }

    /// Places in the spans of a moved edge that `count` even ones can miss: it turns within a small part of itself there.
    fn narrow_spans(&self, edge: usize, side: usize, count: usize) -> Vec<f64> {
        let (e, moved) = (&self.edges[edge], &self.moved_edges[edge]);
        let Curve::BSpline(s) = &**moved.curve(side) else {
            return Vec::new();
        };
        let even = (e.to - e.from) / count as f64;
        let narrow = s.knots().windows(2).filter(|k| k[1] - k[0] < even);
        narrow.flat_map(|k| [k[0], (k[0] + k[1]) / 2.0]).collect()
    }

    /// The spline surface of a bent face along its borders, and at places of these how far (mm) it is off them.
    fn along_borders(
        &self,
        face: usize,
        s: &BSplineSurface,
    ) -> Answer<(BSplineSurface, Vec<(Pnt2d, f64)>)> {
        let f = &self.faces[face];
        // More than there are poles beside an edge: what no place holds goes where it likes.
        let poles = s.nb_u_poles().max(s.nb_v_poles()) as usize;
        let count = (2 * poles).clamp(FEWEST_PLACES, MOST_PLACES);
        let (mut out, mut may) = (Vec::new(), Vec::new());
        for piece in f.wires.iter().flatten() {
            match *piece {
                Piece::Edge(edge, side) => {
                    let e = &self.edges[edge];
                    let between = self.narrow_spans(edge, side, count);
                    for t in places(count).map(|w| e.along(w)).chain(between) {
                        out.push((e.uses[side].at.d0(t)?, self.border_at(edge, side, t)?));
                    }
                    may.resize(out.len(), self.along(edge));
                }
                Piece::Tip(tip) => {
                    let tip = &self.tips[tip];
                    if tip.opens {
                        continue;
                    }
                    let way = self.corners[tip.corner].away_of(face)?;
                    let to = self.points[tip.corner].translated(&(way * self.by));
                    for w in places(count) {
                        out.push((tip.at.d0(tip.from + (tip.to - tip.from) * w)?, to));
                    }
                    may.resize(out.len(), ALONG);
                }
            }
        }
        let least = may.iter().copied().fold(MOST_ALONG_LOOSE, f64::min);
        let (made, left) = pulled(s, &out, least / 2.0)?;
        let off = left
            .iter()
            .zip(&may)
            .map(|(left, may)| left * (ALONG / may));
        Ok((made, out.iter().map(|x| x.0).zip(off).collect()))
    }

    /// The faces that are whole patches with one edge along every side. Faces that are not bent are among them where they
    /// are fitted roughly ([`Self::is_large`]). Else they meet anyway, and get as few places each way as that way needs: the
    /// kernel cuts them faster.
    pub fn find_sides(&self) -> Answer<Vec<Option<Sides>>> {
        each(self.faces.len(), |i| {
            if self.is_large() || self.bends[i].is_some() {
                self.sides_of(&self.faces[i])
            } else {
                Ok(None)
            }
        })
        .into_iter()
        .collect()
    }

    fn sides_of(&self, f: &Side) -> Answer<Option<Sides>> {
        let Surface::BSpline(s) = &*f.surface else {
            return Ok(None);
        };
        let [wire] = &f.wires[..] else {
            return Ok(None);
        };
        if wire.len() != 4 || surface_kinks(s).iter().any(|kinks| !kinks.is_empty()) {
            return Ok(None);
        }
        let (u0, u1, v0, v1) = s.bounds();
        if (u0 - f.u0).abs() + (u1 - f.u1).abs() > 1e-7 * (u1 - u0)
            || (v0 - f.v0).abs() + (v1 - f.v1).abs() > 1e-7 * (v1 - v0)
        {
            return Ok(None);
        }
        let mut sides = [None; 4];
        for piece in wire {
            let Piece::Edge(edge, side) = *piece else {
                continue;
            };
            let e = &self.edges[edge];
            if let Some((k, turned)) = side_of(f, e, &e.uses[side])? {
                sides[k] = Some((edge, turned));
            }
        }
        let [Some(a), Some(b), Some(c), Some(d)] = sides else {
            return Ok(None);
        };
        let parts = self.parts_for(f)?;
        Ok(parts.map(|parts| Sides {
            edges: [a, b, c, d],
            parts,
        }))
    }

    /// How many even parts a whole patch needs along u, and along v. In a large part it gets as many both ways, and makes do
    /// with the most there are; elsewhere one that needs more is no such patch.
    fn parts_for(&self, f: &Side) -> Answer<Option<[usize; 2]>> {
        let at = |u: f64, v: f64| f.away(u, v, self.by);
        let mut parts = [FEWEST_PARTS; 2];
        loop {
            let places = [even(f.u0, f.u1, parts[0]), even(f.v0, f.v1, parts[1])];
            if self.is_large() && parts[0] == MOST_PARTS {
                return Ok(Some(parts));
            }
            let made = surface_through([&places[0], &places[1]], at, [&[], &[]], self.degree())?;
            let mut more = [false; 2];
            if self.is_large() {
                more = [!self.is_close_between(&made, [&places[0], &places[1]], &at)?; 2];
            } else {
                for (k, more) in more.iter_mut().enumerate() {
                    *more = off_between(&made, &places, k, &at)? > self.close;
                }
            }
            if more == [false; 2] {
                return Ok(Some(parts));
            }
            for k in 0..2 {
                if more[k] && parts[k] == MOST_PARTS {
                    return Ok(None);
                }
                parts[k] *= if more[k] { 2 } else { 1 };
            }
        }
    }

    /// Whether `s` is close to `at` in the middle between all places of the two lists.
    fn is_close_between(
        &self,
        s: &BSplineSurface,
        [u, v]: [&[f64]; 2],
        at: &dyn Fn(f64, f64) -> Answer<Pnt>,
    ) -> Answer<bool> {
        for a in u.windows(2) {
            for b in v.windows(2) {
                let (a, b) = ((a[0] + a[1]) / 2.0, (b[0] + b[1]) / 2.0);
                if s.d0(a, b)?.distance(&at(a, b)?) > self.close {
                    return Ok(false);
                }
            }
        }
        Ok(true)
    }

    /// Per edge, if it is one of a whole patch: as many as the finer of the two beside it.
    pub fn parts_of_edges(&self) -> Vec<Option<usize>> {
        let mut parts: Vec<Option<usize>> = vec![None; self.edges.len()];
        for sides in self.sides.iter().flatten() {
            for (k, (edge, _)) in sides.edges.into_iter().enumerate() {
                // The first two run along v.
                parts[edge] = parts[edge].max(Some(sides.parts[1 - k / 2]));
            }
        }
        parts
    }

    /// An edge moved out, with its rounding.
    pub fn moved_edge(&self, edge: usize, parts: Option<usize>) -> Answer<MovedEdge> {
        let e = &self.edges[edge];
        if self.close_edges[edge] || parts.is_none() && !self.is_large() {
            return self.moved_edge_closely(e);
        }
        let mut knots = vec![e.from];
        let mut kinks = Vec::new();
        if let Curve::BSpline(s) = &*e.curve {
            let is_inside = |k: &f64| *k > e.from + SAME && *k < e.to - SAME;
            knots.extend(s.knots().iter().copied().filter(is_inside));
            // A whole patch has no kinks, and its edge has none that say anything.
            if s.degree() > 1 && parts.is_none() {
                kinks = kinks_of(s.knots(), s.multiplicities(), s.degree());
            }
        }
        knots.push(e.to);
        let to = Directions::new(self, e)?;
        let mut curves = Vec::new();
        // The places the finer of its curves is fitted through. The roundings are fitted the same way: their borders are
        // these curves.
        let mut finest = Vec::new();
        for side in 0..if e.is_apart() { 2 } else { 1 } {
            let (fitted, places) =
                self.fitted_edge(e, &knots, &kinks, parts, &|t| to.point(side, t))?;
            if places.len() > finest.len() {
                finest = places;
            }
            let exact = if self.splines {
                None
            } else {
                exactly(e, |t| to.point(side, t))?
            };
            curves.push(exact.unwrap_or(fitted));
        }
        let round = match e.meeting {
            Meeting::Outer => Some(self.round(e, &to, &Along::Places(&finest, &kinks))?),
            _ => None,
        };
        Ok(MovedEdge {
            curves,
            loose: [0.0; 2],
            round,
            parts,
        })
    }

    /// For a part that is grown exactly. Both curves of an edge have the same knots, and so has the rounding between them.
    fn moved_edge_closely(&self, e: &Border) -> Answer<MovedEdge> {
        let to = Directions::new(self, e)?;
        let sides = if e.is_apart() { 0..2 } else { 0..1 };
        let mut curves = Vec::new();
        for side in sides.clone().filter(|_| !self.splines) {
            curves.extend(exactly(e, |t| to.point(side, t))?);
        }
        let is_outer = e.meeting == Meeting::Outer;
        let mut round = None;
        if is_outer && !self.splines {
            round = self.round_exactly(e, &to)?;
        }
        if curves.len() < sides.len() || is_outer && round.is_none() {
            let at = |t| sides.clone().map(|side| to.point(side, t)).collect();
            let (basis, fitted) = self.fitted_curves(e, &at)?;
            if curves.len() < sides.len() {
                curves = fitted;
            }
            if is_outer && round.is_none() {
                round = Some(self.round_of_spline(e, &to, &Along::Basis(&basis))?);
            }
        }
        Ok(MovedEdge {
            curves,
            loose: [0.0; 2],
            round,
            parts: None,
        })
    }

    /// Where the points of an edge do not go on smoothly: at the knots of its curve and of its borders on the two faces, and
    /// where a border that runs along the parameters of its face crosses a knot of that.
    fn joints_along(&self, e: &Border) -> Answer<Vec<Joint>> {
        let mut out = Vec::new();
        let mut add = |knots: &[f64], mults: &[i32], degree: i32| {
            // Nothing is moved along the normals of a curve: no derivative is lost.
            out.extend(joints(knots, mults, degree + 1));
        };
        if let Curve::BSpline(s) = &*e.curve {
            add(s.knots(), s.multiplicities(), s.degree());
        }
        for u in &e.uses {
            if let Curve2d::BSpline(s) = &*u.at {
                add(s.knots(), s.multiplicities(), s.degree());
            }
        }
        for u in &e.uses {
            let of_face = joints_of(&self.faces[u.face].surface);
            let (a, m, b) = (u.at.d0(e.from)?, u.at.d0(e.along(0.5))?, u.at.d0(e.to)?);
            let ends = [[a.x(), m.x(), b.x()], [a.y(), m.y(), b.y()]];
            for ([a, m, b], joints) in ends.into_iter().zip(of_face) {
                let long = b - a;
                // Else the halving of spans has to find it.
                if (m - (a + b) / 2.0).abs() > 1e-9 * long.abs() {
                    continue;
                }
                out.extend(joints.into_iter().map(|j| Joint {
                    at: e.along((j.at - a) / long),
                    ..j
                }));
            }
        }
        out.retain(|j| j.at > e.from && j.at < e.to);
        // Of two at one place the rougher one counts.
        out.sort_by(|a, b| a.at.total_cmp(&b.at).then(a.smooth.cmp(&b.smooth)));
        out.dedup_by(|b, a| b.at - a.at < SAME * (e.to - e.from));
        Ok(out)
    }

    /// The splines along the points `at`, all with the same knots.
    fn fitted_curves(
        &self,
        e: &Border,
        at: &dyn Fn(f64) -> Answer<Vec<Pnt>>,
    ) -> Answer<(Basis, Vec<HCurve>)> {
        let joints = self.joints_along(e)?;
        let mut basis = Basis::new(e.from, e.to, &joints);
        loop {
            let points = basis
                .places
                .iter()
                .map(|t| at(*t))
                .collect::<Answer<Vec<_>>>()?;
            let mut curves: Vec<HCurve> = Vec::new();
            for k in 0..points[0].len() {
                let rows = points.iter().flat_map(|p| [p[k].x(), p[k].y(), p[k].z()]);
                let poles = basis.through(3, rows.collect())?;
                let poles = (poles.as_chunks().0.iter())
                    .map(|&[x, y, z]| Pnt::new(x, y, z))
                    .collect();
                let (knots, mults) = (basis.knots.clone(), basis.mults.clone());
                let made = BSplineCurve::new(poles, knots, mults, 5, false)?;
                curves.push(Arc::new(Curve::BSpline(made)));
            }
            let mut off = vec![0.0f64; basis.spans()];
            for (span, off) in off.iter_mut().enumerate() {
                for t in basis.looks(span) {
                    for (c, p) in curves.iter().zip(at(t)?) {
                        *off = off.max(c.d0(t)?.distance(&p));
                    }
                }
            }
            if !basis.divide(&joints, &off, self.close) {
                return Ok((basis, curves));
            }
        }
    }

    /// The spline along `at`, and the places it goes through: `parts` even ones, or without that ever more between its
    /// `knots` until it is close.
    fn fitted_edge(
        &self,
        e: &Border,
        knots: &[f64],
        kinks: &[f64],
        parts: Option<usize>,
        at: &dyn Fn(f64) -> Answer<Pnt>,
    ) -> Answer<(HCurve, Vec<f64>)> {
        let degree = self.degree();
        let spans = knots.len() - 1;
        // Fewer parts of a span are not worth trying.
        let mut count = if spans > 2 { 4 } else { 8 };
        let mut best: Option<(f64, HCurve, Vec<f64>)> = None;
        loop {
            let p = match parts {
                Some(parts) => even(e.from, e.to, parts),
                None => divide(knots, count),
            };
            let points = p.iter().map(|t| at(*t)).collect::<Answer<Vec<_>>>()?;
            let c = curve_through(&p, kinks, &points, degree)?;
            let mut off: f64 = 0.0;
            for (t, x) in p.iter().zip(&points) {
                off = off.max(c.d0(*t)?.distance(x));
            }
            for t in p.windows(2) {
                let t = (t[0] + t[1]) / 2.0;
                off = off.max(c.d0(t)?.distance(&at(t)?));
            }
            if let Some((before, ..)) = &best {
                if *before < NOISE && off > before / 4.0 {
                    if off < *before {
                        best = Some((off, c, p));
                    }
                    break;
                }
            }
            best = Some((off, c, p));
            if off <= self.close || count * spans >= 256 || parts.is_some() {
                break;
            }
            count *= 2;
        }
        match best {
            Some((_, c, p)) => Ok((c, p)),
            None => fail!("a grown curve could not be fitted"),
        }
    }

    fn round(&self, e: &Border, to: &Directions, along: &Along) -> Answer<Round> {
        if !self.splines {
            if let Some(round) = self.round_exactly(e, to)? {
                return Ok(round);
            }
        }
        self.round_of_spline(e, to, along)
    }

    fn round_of_spline(&self, e: &Border, to: &Directions, along: &Along) -> Answer<Round> {
        let mut turn: f64 = 0.0;
        for i in 0..=8 {
            turn = turn.max(to.bow(e.along(f64::from(i) / 8.0))?.turn);
        }
        if turn < WIDEST_ARC {
            if let Some(round) = self.round_of_arcs(e, to, along)? {
                return Ok(round);
            }
        }
        let at = |t: f64, s: f64| to.arc_point(t, s);
        let made = match along {
            Along::Places(places, kinks) => {
                let across = divide(&[0.0, 1.0], ((turn / PI * 64.0).ceil() as usize).max(4));
                surface_through([places, &across], at, [kinks, &[]], 3)?
            }
            // Round its arc it is the same all along, so what the edge needs along itself it has.
            Along::Basis(basis) => {
                let mut across = Basis::new(0.0, 1.0, &[]);
                across.split((turn / PI * 8.0).ceil().max(1.0) as usize);
                surface_on([basis, &across], at)?
            }
        };
        Ok(Round::spline(made, false))
    }

    /// The rounding along a straight edge is a cylinder, along a round one a torus.
    fn round_exactly(&self, e: &Border, to: &Directions) -> Answer<Option<Round>> {
        let bow = to.bow(e.from)?;
        let (a, turn) = (bow.ends[0], bow.turn);
        if turn < 1e-6 {
            return Ok(None);
        }
        let round = match &*e.curve {
            Curve::Line(l) => {
                let up = Dir::from_vec(bow.circle().1)?;
                let with = up.dot(l.position().direction()) > 0.0;
                let place = Ax3::new(*l.position().location(), up, Dir::from_vec(a)?)?;
                Round {
                    surface: Arc::new(Surface::Cylinder(CylindricalSurface::new(place, self.by)?)),
                    zero: Pnt2d::new(0.0, 0.0),
                    along: Vec2d::new(0.0, if with { 1.0 } else { -1.0 }),
                    across: Vec2d::new(turn, 0.0),
                    is_rational: false,
                }
            }
            Curve::Circle(c) => {
                if c.radius() < self.by * 1.01 {
                    return Ok(None);
                }
                let up = Vec3::from_dir(c.axis().direction());
                let out = Vec3::from_points(c.location(), &e.curve.d0(e.from)?);
                let angle = |v: &Vec3| v.dot(&up).atan2(v.dot(&out) / out.magnitude());
                let from = angle(&a);
                let ahead = |v: &Vec3| {
                    let by = angle(v) - from;
                    by - 2.0 * PI * (by / (2.0 * PI)).round()
                };
                let mut across = ahead(&bow.ends[1]);
                // Of half a turn the middle says which way round it goes.
                let half = ahead(&bow.at(0.5));
                if across * half < 0.0 {
                    across += 2.0 * PI * half.signum();
                }
                let below = from < 0.0 && from + across < 0.0;
                let place = Ax3::from_ax2(c.position());
                Round {
                    surface: Arc::new(Surface::Torus(ToroidalSurface::new(
                        place,
                        c.radius(),
                        self.by,
                    )?)),
                    zero: Pnt2d::new(0.0, if below { from + 2.0 * PI } else { from }),
                    along: Vec2d::new(1.0, 0.0),
                    across: Vec2d::new(0.0, across),
                    is_rational: false,
                }
            }
            _ => return Ok(None),
        };
        let off = |t: f64| -> Answer<f64> {
            let mut off: f64 = 0.0;
            for s in [0.0, 0.3, 0.7, 1.0] {
                off = off.max(round.at(t, s)?.distance(&to.arc_point(t, s)?));
            }
            Ok(off)
        };
        Ok(if agree(e, off)? { Some(round) } else { None })
    }

    /// Across the edge a rounding is an arc, and a rational spline of degree two is that exactly.
    fn round_of_arcs(&self, e: &Border, to: &Directions, along: &Along) -> Answer<Option<Round>> {
        let places = match along {
            Along::Places(places, _) => places,
            Along::Basis(basis) => &basis.places[..],
        };
        let mut rows = Vec::with_capacity(10 * places.len());
        for &t in places {
            let bow = to.bow(t)?;
            let ([a, b], (pole, w)) = (bow.ends, bow.pole(self.by));
            let c = Vec3::from_points(&Pnt::new(0.0, 0.0, 0.0), &e.curve.d0(t)?);
            for q in [c + a * self.by, c * w + pole, c + b * self.by] {
                rows.extend([q.x(), q.y(), q.z()]);
            }
            rows.push(w);
        }
        let (s, degree) = match along {
            Along::Places(places, kinks) => {
                let degree = self.degree();
                (spline(places, kinks, 10, rows, degree)?, degree)
            }
            Along::Basis(basis) => {
                let s = Through {
                    poles: basis.through(10, rows)?,
                    knots: basis.knots.clone(),
                    mults: basis.mults.clone(),
                };
                (s, DEGREE)
            }
        };
        let (mut poles, mut weights) = (Vec::new(), Vec::new());
        for q in s.poles.as_chunks::<10>().0 {
            if q[9] <= 1e-3 {
                return Ok(None);
            }
            for ([x, y, z], w) in q.as_chunks().0.iter().zip([1.0, q[9], 1.0]) {
                weights.push(w);
                poles.push(Pnt::new(x / w, y / w, z / w));
            }
        }
        let made = BSplineSurface::new_rational(
            &poles,
            &weights,
            3,
            &s.knots,
            &[0.0, 1.0],
            &s.mults,
            &[3, 3],
            degree as i32,
            2,
            false,
            false,
        );
        Ok(Some(Round::spline(made?, true)))
    }

    /// A place on the border of a whole patch, from the curve of the edge there.
    fn border_point(&self, face: usize, (edge, turned): (usize, bool), w: f64) -> Answer<Pnt> {
        let e = &self.edges[edge];
        let w = if turned { 1.0 - w } else { w };
        let t = if w == 1.0 { e.to } else { e.along(w) };
        self.border_at(edge, usize::from(e.uses[0].face != face), t)
    }

    pub fn moved_face(&self, face: usize) -> Answer<HSurface> {
        let f = &self.faces[face];
        let Surface::BSpline(s) = &*f.surface else {
            return self.moved_exactly(f);
        };
        if let Some(sides) = &self.sides[face] {
            return Ok(Arc::new(Surface::BSpline(self.moved_patch(face, sides)?)));
        }
        let at = |u: f64, v: f64| f.away(u, v, self.by);
        let made = if self.is_large() && !self.close_faces[face] {
            let kinks = surface_kinks(s);
            let mut knots = surface_knots(s);
            if self.bends[face].is_some() {
                // It is a piece of a patch, perhaps a narrow one, and has to follow the borders of that piece.
                for (knots, (from, to)) in knots.iter_mut().zip([(f.u0, f.u1), (f.v0, f.v1)]) {
                    *knots = cut_off(knots, from, to);
                }
            }
            let (made, [u, v]) = self.moved_roughly(&knots, &kinks, &at)?;
            match &self.bends[face] {
                Some(_) => {
                    let through = |[u, v]: &[Vec<f64>; 2]| {
                        let at = |u: f64, v: f64| self.away(face, u, v);
                        surface_through([u, v], at, [&kinks[0], &kinks[1]], self.degree())
                    };
                    let finer = |[u, v]: &mut [Vec<f64>; 2], [at_u, at_v]: [&[f64]; 2]| {
                        (*u, *v) = (finer(u, at_u), finer(v, at_v));
                        u.len() * v.len()
                    };
                    self.moved_along(face, [u, v], &through, &finer)?
                }
                None => made,
            }
        } else {
            let (made, bases) = self.moved_closely(f, &at)?;
            match &self.bends[face] {
                Some(_) => {
                    let through = |[u, v]: &[Basis; 2]| {
                        surface_on([u, v], |u: f64, v: f64| self.away(face, u, v))
                    };
                    let finer = |[u, v]: &mut [Basis; 2], [at_u, at_v]: [&[f64]; 2]| {
                        u.finer(at_u);
                        v.finer(at_v);
                        u.places.len() * v.places.len()
                    };
                    self.moved_along(face, bases, &through, &finer)?
                }
                None => made,
            }
        };
        Ok(Arc::new(Surface::BSpline(made)))
    }

    /// The spline surface of a bent face that is no whole patch. It gets more places next to its borders until it runs along
    /// them: where a short edge goes one way and the next one another, the face has to follow that. `through` makes the
    /// surface of the places each way that it is given, and `finer` adds some next to these; it says how many there are
    /// then.
    fn moved_along<T>(
        &self,
        face: usize,
        mut places: T,
        through: &dyn Fn(&T) -> Answer<BSplineSurface>,
        finer: &dyn Fn(&mut T, [&[f64]; 2]) -> usize,
    ) -> Answer<BSplineSurface> {
        let mut best: Option<(f64, BSplineSurface)> = None;
        let (mut idle, mut is_enough) = (0, false);
        for _ in 0..MOST_ROUNDS {
            let made = through(&places)?;
            let (made, mut off) = self.along_borders(face, &made)?;
            let most = off.iter().fold(0.0, |most: f64, x| most.max(x.1));
            // Where the part itself is loose no number of places helps.
            if best.as_ref().is_none_or(|(before, _)| most < 0.8 * before) {
                best = Some((most, made));
                idle = 0;
            } else {
                idle += 1;
            }
            // First where it is farthest off: the rest may be no more than how the face swings beside that.
            off.retain(|x| x.1 > ALONG.max(most / 8.0));
            if off.is_empty() || idle == MOST_IDLE || is_enough {
                break;
            }
            let at = [
                off.iter().map(|x| x.0.x()).collect::<Vec<_>>(),
                off.iter().map(|x| x.0.y()).collect::<Vec<_>>(),
            ];
            is_enough = finer(&mut places, [&at[0], &at[1]]) > MOST_ALONG;
        }
        match best {
            Some((_, made)) => Ok(made),
            None => fail!("a grown face could not be fitted to its borders"),
        }
    }

    fn moved_exactly(&self, f: &Side) -> Answer<HSurface> {
        let (u, v) = f.place(0.37, 0.61);
        let place = f.away(u, v, self.by)?;
        let beside = OffsetSurface::new(f.surface.clone(), self.by * f.sign, false)?;
        if let Some(made) = beside.surface()? {
            if made.d0(u, v)?.distance(&place) < 1e-9 {
                return Ok(Arc::new(made));
            }
        }
        // A ring in a crease tighter than the distance goes past its own middle line. No ring has the same parameters then.
        // And a surface that a curve goes round or along has none of its kind beside it.
        let (made, _) = self.moved_closely(f, &|u, v| f.away(u, v, self.by))?;
        Ok(Arc::new(Surface::BSpline(made)))
    }

    /// A whole patch: its border goes along the curves of its edges.
    fn moved_patch(&self, face: usize, sides: &Sides) -> Answer<BSplineSurface> {
        let f = &self.faces[face];
        let parts = |a: usize, b: usize| {
            let of = |k: usize| self.moved_edges[sides.edges[k].0].parts;
            of(a).max(of(b)).unwrap_or(sides.parts[1 - a / 2])
        };
        let (u, v) = (even(f.u0, f.u1, parts(2, 3)), even(f.v0, f.v1, parts(0, 1)));
        let at = |a: f64, b: f64| {
            if a == f.u0 || a == f.u1 {
                let side = sides.edges[usize::from(a == f.u1)];
                return self.border_point(face, side, (b - f.v0) / (f.v1 - f.v0));
            }
            if b == f.v0 || b == f.v1 {
                let side = sides.edges[2 + usize::from(b == f.v1)];
                return self.border_point(face, side, (a - f.u0) / (f.u1 - f.u0));
            }
            self.away(face, a, b)
        };
        surface_through([&u, &v], at, [&[], &[]], self.degree())
    }

    /// The spline surface through the moved places of a face, with its knots, and with as few poles each way as that way
    /// needs: cutting faces against each other takes the kernel time by their number.
    fn moved_closely(
        &self,
        f: &Side,
        at: &dyn Fn(f64, f64) -> Answer<Pnt>,
    ) -> Answer<(BSplineSurface, [Basis; 2])> {
        let mut joints = joints_of(&f.surface);
        let bounds = [(f.u0, f.u1), (f.v0, f.v1)];
        for (joints, (from, to)) in joints.iter_mut().zip(bounds) {
            joints.retain(|j| j.at > from && j.at < to);
        }
        let mut bases = [0, 1].map(|k| Basis::new(bounds[k].0, bounds[k].1, &joints[k]));
        let mut best: Option<(f64, BSplineSurface, [Basis; 2])> = None;
        let mut idle = 0;
        loop {
            let made = surface_on([&bases[0], &bases[1]], at)?;
            // Between its places one way and at them the other.
            let mut off = [0, 1].map(|k| vec![0.0f64; bases[k].spans()]);
            for k in 0..2 {
                for (span, off) in off[k].iter_mut().enumerate() {
                    for x in bases[k].looks(span) {
                        for &y in &bases[1 - k].places {
                            let (u, v) = if k == 0 { (x, y) } else { (y, x) };
                            *off = off.max(made.d0(u, v)?.distance(&at(u, v)?));
                        }
                    }
                }
            }
            let most = off.iter().flatten().fold(0.0, |most: f64, x| most.max(*x));
            if best.as_ref().is_none_or(|(before, ..)| most < *before) {
                idle = 0;
                best = Some((most, made, bases.clone()));
            } else {
                idle += 1;
            }
            // In a tight crease it stays a little rounder.
            let mut more = false;
            for k in 0..2 {
                more |= bases[k].divide(&joints[k], &off[k], self.close);
            }
            if !more || idle == MOST_IDLE {
                if let Some((_, made, bases)) = best {
                    return Ok((made, bases));
                }
            }
        }
    }

    /// [`Self::moved_closely`] for a large part, whose faces are many and small.
    fn moved_roughly(
        &self,
        knots: &[Vec<f64>; 2],
        kinks: &[Vec<f64>; 2],
        at: &dyn Fn(f64, f64) -> Answer<Pnt>,
    ) -> Answer<OnPlaces> {
        let spans = knots[0].len().max(knots[1].len()) - 1;
        let mut count = if spans > 2 { 4 } else { 8 };
        loop {
            let (u, v) = (divide(&knots[0], count), divide(&knots[1], count));
            let made = surface_through([&u, &v], at, [&kinks[0], &kinks[1]], 3)?;
            if count * spans >= 64 || self.is_close_between(&made, [&u, &v], at)? {
                return Ok((made, [u, v]));
            }
            count *= 2;
        }
    }

    /// mm that the curves of an edge are from the faces they lie on: what the grown edge says of itself.
    pub fn looseness(&self, edge: usize) -> Answer<[f64; 2]> {
        let (e, moved) = (&self.edges[edge], &self.moved_edges[edge]);
        let mut loose = [0.0f64; 2];
        for (side, loose) in loose.iter_mut().enumerate().take(moved.count()) {
            *loose = farthest(e, |t| {
                let x = moved.curve(side).d0(t)?;
                let mut off: f64 = 0.0;
                for (s, u) in e.uses.iter().enumerate() {
                    if e.is_apart() && s != side {
                        continue;
                    }
                    let q = u.at.d0(t)?;
                    off = off.max(x.distance(&self.moved_faces[u.face].d0(q.x(), q.y())?));
                }
                if let Some(round) = &moved.round {
                    off = off.max(x.distance(&round.at(t, side as f64)?));
                }
                Ok(off)
            })?;
        }
        Ok(loose)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn steps_have_both_ends() {
        assert_eq!(even(0.0, 0.3, 3).last(), Some(&0.3));
        assert_eq!(divide(&[0.0, 1.0, 3.0], 2), [0.0, 0.5, 1.0, 2.0, 3.0]);
        let once = finer(&even(0.0, 8.0, 8), &[0.2]);
        assert_eq!(once[..5], [0.0, 0.5, 1.0, 1.5, 2.0]);
        assert_eq!(once.len(), 11);
        let often = (0..6).fold(once.clone(), |p, _| finer(&p, &[0.01]));
        assert!(once.iter().all(|p| often.contains(p)) && often.len() < 40);
        let long: Vec<f64> = often.windows(2).map(|p| p[1] - p[0]).collect();
        assert!(long
            .windows(2)
            .all(|l| l[0] <= 3.0 * l[1] && l[1] <= 3.0 * l[0]));
        assert_eq!(cut_off(&[0.0, 1.0, 1.8, 4.0], 0.95, 2.0), [0.95, 1.8, 2.0]);
    }

    #[test]
    fn kinks_are_inner_knots_of_a_high_multiplicity() {
        let knots = [0.0, 1.0, 2.0, 3.0];
        assert_eq!(kinks_of(&knots, &[4, 1, 2, 4], 3), [2.0]);
        assert_eq!(kinks_of(&knots, &[2, 1, 1, 2], 1), [1.0, 2.0]);
    }

    #[test]
    fn the_pace_of_a_rational_arc() {
        let poles = [[1.0, 0.0], [1.0, 1.0], [0.0, 1.0]].map(|[x, y]| Pnt::new(x, y, 0.0));
        let poles: Vec<Pnt> = [0.0, 1.0]
            .iter()
            .flat_map(|z| poles.map(|p| Pnt::new(p.x(), p.y(), *z)))
            .collect();
        let w = 0.5f64.sqrt();
        let (knots, weights) = ([0.0, 1.0], [1.0, w, 1.0, 1.0, w, 1.0]);
        let arc = BSplineSurface::new_rational(
            &poles,
            &weights,
            3,
            &knots,
            &knots,
            &[2, 2],
            &[3, 3],
            1,
            2,
            false,
            false,
        );
        let round = Round::spline(arc.unwrap(), true);
        let turn = PI / 2.0;
        let p = round.at(0.5, round.pace(1.0 / 3.0, turn)).unwrap();
        assert!((p.y().atan2(p.x()) - turn / 3.0).abs() < 1e-12);
    }
}
