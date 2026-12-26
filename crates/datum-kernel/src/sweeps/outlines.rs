//! Whether the walls of a loft cross.
//!
//! Between parallel sections every height has one outline, and two places of the walls are one only where the outline of
//! their height meets itself. A wall is made of [`Patch`]es over `u`, which runs along the outline, and `t`, which gives the
//! height. So the question has three unknowns: `t` and one `u` on each of two patches. Pairs of patches are cut in half in
//! the one of them that changes most, until one of three things is proved for each pair:
//!
//! * They are apart: at every height a line of the same direction lies between the two ([`apart`]).
//! * They are one piece of outline that never turns back, so it cannot meet itself ([`one_way`]).
//! * They cross: at one height each goes from one side of the other to its other side ([`cross`]).
//!
//! All three look at control points alone, and a patch lies between those. So the answer is a proof, not a sample.

use std::collections::VecDeque;
use std::rc::Rc;

use occt_convert::conic::ParameterisationType;
use occt_convert::geom_convert::{curve_to_bspline_curve, BSplineSurfaceToBezierSurface};
use occt_geom::{BSplineCurve, Curve, GeomCurve, Surface, TrimmedCurve};
use occt_gp::{Pnt, Vec3};
use occt_parallel::work;
use occt_topo::brep::tool;
use occt_topo::{top_exp, Edge, Explorer, Face, Shape, ShapeEnum};

use crate::error::Answer;

/// Two patches that are farther apart than this (mm) are apart. The numbers are more exact than that.
const APART: f64 = 1e-9;
/// Two walls cross when each reaches farther than this (mm) beyond the other. Nearer is one place for the kernel.
const BEYOND: f64 = 1e-7;
/// Pairs smaller than this (mm), or that turn by less than this (rad), are not cut any more.
const SMALL: f64 = 1e-8;
/// Two ends no farther apart than this (mm) are joined, and a row of points is level when it is as flat as that.
const JOINED: f64 = 1e-6;
/// So many pairs are looked at in one loft.
const MOST: usize = 400_000;

/// What is known of the walls of a loft.
#[derive(Debug)]
pub(super) enum Walls {
    Apart,
    /// They run through each other.
    Cross(Place),
    /// The outline runs the other way round above this place than below it.
    Turned(Place),
    /// Nothing, and why. (Only tests ask why.)
    #[allow(dead_code)]
    Unknown(&'static str),
}

/// A point of the walls.
#[derive(Debug)]
pub(super) struct Place {
    pub point: Pnt,
    /// The way from section to section, of length 1.
    pub up: Vec3,
}

/// Whether the walls of `solid` cross: a loft between two parallel `ends`.
pub(super) fn walls(solid: &Shape, ends: [&Shape; 2]) -> Answer<Walls> {
    let mut faces = Vec::new();
    for face in Explorer::find(solid, ShapeEnum::Face) {
        if !ends.iter().any(|end| end.is_same(&face)) {
            match strips(&Face::from_shape_unchecked(face), ends)? {
                Some(strips) => faces.push(strips),
                None => return Ok(Walls::Unknown("a wall of a kind that a loft does not have")),
            }
        }
    }
    let Some(faces) = in_a_row(faces) else {
        return Ok(Walls::Unknown("walls that are no closed row"));
    };
    Ok(match Skin::new(&faces) {
        Ok(skin) => skin.walls(),
        Err(why) => Walls::Unknown(why),
    })
}

type V3 = [f64; 3];
type V2 = [f64; 2];

fn xyz(p: &Pnt) -> V3 {
    p.coord().into()
}
fn dot3(a: V3, b: V3) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}
fn cross3(a: V3, b: V3) -> V3 {
    let at = |i: usize, j: usize| a[i] * b[j] - a[j] * b[i];
    [at(1, 2), at(2, 0), at(0, 1)]
}
fn unit(a: V3) -> Option<V3> {
    let long = dot3(a, a).sqrt();
    (long > 1e-12).then(|| a.map(|x| x / long))
}
fn sub(a: V2, b: V2) -> V2 {
    [a[0] - b[0], a[1] - b[1]]
}
fn dot(a: V2, b: V2) -> f64 {
    a[0] * b[0] + a[1] * b[1]
}
fn turned(a: V2, b: V2) -> f64 {
    a[0] * b[1] - a[1] * b[0]
}
fn long(a: V2) -> f64 {
    a[0].hypot(a[1])
}

/// The rows of points of a Bezier patch in space, the lowest first. A row runs along the outline.
#[derive(Clone)]
struct Raw {
    columns: usize,
    points: Vec<V3>,
    weights: Vec<f64>,
}

impl Raw {
    fn ends(&self) -> impl Iterator<Item = [V3; 2]> + '_ {
        let rows = self.points.chunks_exact(self.columns);
        rows.map(|row| [row[0], row[row.len() - 1]])
    }
    fn reverse(&mut self) {
        let columns = self.columns;
        self.points
            .chunks_exact_mut(columns)
            .for_each(<[V3]>::reverse);
        self.weights
            .chunks_exact_mut(columns)
            .for_each(<[f64]>::reverse);
    }
}

/// The patches of a face: for each span in the direction from section to section those along the outline.
type Strips = Vec<Vec<Raw>>;

fn strips(face: &Face, ends: [&Shape; 2]) -> Answer<Option<Strips>> {
    let (surface, place) = tool::surface(face);
    let Some(surface) = surface.filter(|_| place.is_identity()) else {
        return Ok(None);
    };
    if let Surface::BSpline(surface) = &*surface {
        let all = BSplineSurfaceToBezierSurface::new(surface)?;
        let (n, m) = (
            all.surface.u_degree() as usize,
            all.surface.v_degree() as usize,
        );
        let (poles, weights, high) = (
            all.surface.poles(),
            all.surface.weights(),
            all.surface.nb_v_poles() as usize,
        );
        let patch = |i: usize, j: usize| {
            let at = move |r: usize, c: usize| (i * n + c) * high + j * m + r;
            let grid = || (0..=m).flat_map(|r| (0..=n).map(move |c| at(r, c)));
            Raw {
                columns: n + 1,
                points: grid().map(|k| xyz(&poles[k])).collect(),
                weights: grid()
                    .map(|k| weights.get(k).copied().unwrap_or(1.0))
                    .collect(),
            }
        };
        let [along, up] = [all.nb_u_patches(), all.nb_v_patches()].map(|n| n as usize);
        return Ok(Some(
            (0..up)
                .map(|j| (0..along).map(|i| patch(i, j)).collect())
                .collect(),
        ));
    }
    // A plane, a cylinder or a cone: straight from the edge on the one end to that on the other.
    let edges: Vec<Shape> = Explorer::find(face, ShapeEnum::Edge).collect();
    let on = |end: &Shape| {
        let rim: Vec<Shape> = Explorer::find(end, ShapeEnum::Edge).collect();
        edges
            .iter()
            .find(|edge| rim.iter().any(|e| e.is_same(edge)))
    };
    let (Some(low), Some(high)) = (on(ends[0]), on(ends[1])) else {
        return Ok(None);
    };
    let (Some(low), Some(mut high)) = (rim(low)?, rim(high)?) else {
        return Ok(None);
    };
    let ends =
        |curve: &BSplineCurve| -> Answer<[Pnt; 2]> { Ok([curve.value(0.0)?, curve.value(1.0)?]) };
    let ([from, to], [first, last]) = (ends(&low)?, ends(&high)?);
    let near = |p: &Pnt, q: &Pnt| p.distance(q) <= JOINED;
    let opposite = if near(&from, &to) {
        // (All round: about which axis.)
        let axis = |curve: &BSplineCurve, start: Pnt| -> Answer<V3> {
            let [a, b, c] = [start, curve.value(0.3)?, curve.value(0.6)?].map(|p| xyz(&p));
            let [d, e] = [b, c].map(|p| [0, 1, 2].map(|i| p[i] - a[i]));
            Ok(cross3(d, e))
        };
        dot3(axis(&low, from)?, axis(&high, first)?) < 0.0
    } else {
        // (An edge between the two leads from the beginning of the one to the end of the other.)
        let mut opposite = false;
        for edge in &edges {
            let (a, b) = top_exp::vertices(&Edge::from_shape_unchecked(edge.clone()), false);
            let (a, b) = (tool::pnt(&a), tool::pnt(&b));
            opposite |= near(&a, &from) && near(&b, &last) || near(&b, &from) && near(&a, &last);
        }
        opposite
    };
    if opposite {
        high.reverse();
    }
    let (low, high) = (beziers(low)?, beziers(high)?);
    if low.len() != high.len() {
        return Ok(None);
    }
    let both = low.into_iter().zip(high).map(|(mut low, high)| {
        low.points.extend(high.points);
        low.weights.extend(high.weights);
        low
    });
    Ok(Some(vec![both.collect()]))
}

/// The line or arc of an edge as a spline over 0 to 1.
fn rim(edge: &Shape) -> Answer<Option<BSplineCurve>> {
    let (curve, place, from, to) = tool::curve(&Edge::from_shape_unchecked(edge.clone()));
    let Some(curve) = curve.filter(|_| place.is_identity()) else {
        return Ok(None);
    };
    let part = Curve::Trimmed(TrimmedCurve::new(curve, from, to, true, true)?);
    let mut spline = curve_to_bspline_curve(&part, ParameterisationType::TgtThetaOver2)?;
    let (from, to) = (spline.first_parameter(), spline.last_parameter());
    let knots: Vec<f64> = spline
        .knots()
        .iter()
        .map(|k| (k - from) / (to - from))
        .collect();
    spline.set_knots(&knots)?;
    Ok(Some(spline))
}

/// A spline as patches of one row.
fn beziers(mut spline: BSplineCurve) -> Answer<Vec<Raw>> {
    let n = spline.degree();
    let knots = spline.knots().to_vec();
    spline.insert_knots(&knots, &vec![n; knots.len()], 0.0, false)?;
    let (n, poles, weights) = (n as usize, spline.poles(), spline.weights());
    let piece = |k: usize| Raw {
        columns: n + 1,
        points: poles[k * n..=(k + 1) * n].iter().map(xyz).collect(),
        weights: weights[k * n..=(k + 1) * n].to_vec(),
    };
    Ok((0..knots.len() - 1).map(piece).collect())
}

/// The faces, each turned so that it begins where the one before ends, and the first where the last one ends.
fn in_a_row(mut faces: Vec<Strips>) -> Option<Vec<Strips>> {
    // The points at both ends of a face, over all of its height.
    let ends = |face: &Strips, k: usize| -> Vec<V3> {
        let side = face
            .iter()
            .filter_map(|span| if k == 0 { span.first() } else { span.last() });
        side.flat_map(|patch| patch.ends().map(move |ends| ends[k]))
            .collect()
    };
    let meet = |a: &[V3], b: &[V3]| {
        let near = |(p, q): (&V3, &V3)| (0..3).all(|i| (p[i] - q[i]).abs() <= JOINED);
        a.len() == b.len() && a.iter().zip(b).all(near)
    };
    let turn = |face: &mut Strips| {
        for span in face {
            span.reverse();
            span.iter_mut().for_each(Raw::reverse);
        }
    };
    if let [first, second, ..] = &mut faces[..] {
        let end = ends(first, 1);
        if !meet(&end, &ends(second, 0)) && !meet(&end, &ends(second, 1)) {
            turn(first);
        }
    }
    let start = ends(faces.first()?, 0);
    let mut end = ends(&faces[0], 1);
    for face in &mut faces[1..] {
        if !meet(&end, &ends(face, 0)) {
            turn(face);
        }
        if !meet(&end, &ends(face, 0)) {
            return None;
        }
        end = ends(face, 1);
    }
    meet(&end, &start).then_some(faces)
}

/// A part of the wall, seen along the axis of the loft. At every height it is a Bezier curve with the same weights.
#[derive(Debug)]
struct Patch {
    columns: usize,
    /// Row by row. The outline at `t` is the Bezier curve in `t` of the rows.
    points: Vec<V2>,
    weights: Vec<f64>,
}

/// Cuts a Bezier curve of points with weights in the middle: `first` gets the first half, `points` keeps the second.
fn cut(points: &mut [[f64; 3]], first: &mut Vec<[f64; 3]>) {
    first.clear();
    for left in (0..points.len()).rev() {
        first.push(points[0]);
        for k in 0..left {
            points[k] = [0, 1, 2].map(|i| 0.5 * (points[k][i] + points[k + 1][i]));
        }
    }
    // (What each round left at its end is the second half.)
}

impl Patch {
    fn rows(&self) -> std::slice::ChunksExact<'_, V2> {
        self.points.chunks_exact(self.columns)
    }

    /// The two halves along the outline.
    fn along(&self) -> [Patch; 2] {
        let half = || Patch {
            columns: self.columns,
            points: Vec::with_capacity(self.points.len()),
            weights: Vec::with_capacity(self.columns),
        };
        let [mut low, mut high] = [half(), half()];
        let (mut work, mut first) = (
            Vec::with_capacity(self.columns),
            Vec::with_capacity(self.columns),
        );
        for (k, row) in self.rows().enumerate() {
            work.clear();
            work.extend(
                row.iter()
                    .zip(&self.weights)
                    .map(|(p, w)| [p[0] * w, p[1] * w, *w]),
            );
            cut(&mut work, &mut first);
            for (half, points) in [(&mut low, &first), (&mut high, &work)] {
                half.points
                    .extend(points.iter().map(|[x, y, w]| [x / w, y / w]));
                if k == 0 {
                    half.weights.extend(points.iter().map(|p| p[2]));
                }
            }
        }
        [low, high]
    }

    /// The two halves in height.
    fn up(&self) -> [Patch; 2] {
        let n = self.columns;
        let rows = self.points.len() / n;
        let mut high = self.points.clone();
        let mut low = Vec::with_capacity(high.len());
        for left in (0..rows).rev() {
            low.extend_from_slice(&high[..n]);
            for k in 0..left * n {
                high[k] = [0, 1].map(|i| 0.5 * (high[k][i] + high[k + n][i]));
            }
        }
        [low, high].map(|points| Patch {
            columns: n,
            points,
            weights: self.weights.clone(),
        })
    }

    /// The outline at `t`: a patch of one row.
    fn at(&self, t: f64) -> Patch {
        let n = self.columns;
        let mut points = self.points.clone();
        for left in (0..points.len() / n).rev() {
            for k in 0..left * n {
                points[k] = [0, 1].map(|i| (1.0 - t) * points[k][i] + t * points[k + n][i]);
            }
        }
        points.truncate(n);
        Patch {
            columns: n,
            points,
            weights: self.weights.clone(),
        }
    }

    /// The way from the beginning to the end, over all rows together.
    fn way(&self) -> V2 {
        self.rows().fold([0.0; 2], |sum, row| {
            let way = sub(row[row.len() - 1], row[0]);
            [sum[0] + way[0], sum[1] + way[1]]
        })
    }

    /// The longest box around a row.
    fn size(&self) -> f64 {
        self.rows()
            .map(|row| long(diagonal(bounds(row))))
            .fold(0.0, f64::max)
    }
}

/// From `[x, y]` to `[x, y]`.
fn bounds(points: &[V2]) -> [V2; 2] {
    points.iter().fold(
        [[f64::INFINITY; 2], [f64::NEG_INFINITY; 2]],
        |[low, high], p| {
            [
                [0, 1].map(|i| low[i].min(p[i])),
                [0, 1].map(|i| high[i].max(p[i])),
            ]
        },
    )
}
fn diagonal([low, high]: [V2; 2]) -> V2 {
    sub(high, low)
}

/// How far the points of a row reach along `way`, from and to.
fn reach(row: &[V2], way: V2) -> [f64; 2] {
    row.iter()
        .fold([f64::INFINITY, f64::NEG_INFINITY], |[low, high], p| {
            let x = dot(*p, way);
            [low.min(x), high.max(x)]
        })
}

/// Whether two patches are apart at every height: their rows are, all in the same direction. (A line between the rows of the
/// lowest height and one between those of the highest give one between those of any height, for each is a mean of the rows.)
fn apart(a: &Patch, b: &Patch) -> bool {
    let across = |p: &Patch| {
        let [x, y] = p.way();
        [-y, x]
    };
    let middle = |p: &Patch| {
        let sum = p
            .points
            .iter()
            .fold([0.0; 2], |s, q| [s[0] + q[0], s[1] + q[1]]);
        sum.map(|x| x / p.points.len() as f64)
    };
    [across(a), across(b), sub(middle(b), middle(a))]
        .into_iter()
        .any(|way| {
            let least = APART * long(way);
            let (mut before, mut behind) = (least > 0.0, least > 0.0);
            for (p, q) in a.rows().zip(b.rows()) {
                let ([p0, p1], [q0, q1]) = (reach(p, way), reach(q, way));
                before &= q0 - p1 > least;
                behind &= p0 - q1 > least;
                if !before && !behind {
                    return false;
                }
            }
            true
        })
}

/// The smallest and the largest angle of steps, from the way they lead together. None: they lead nowhere together.
fn fan(steps: impl Iterator<Item = V2> + Clone) -> Option<[f64; 2]> {
    // (A step of no length is where a wall ends in a point. It leads nowhere, so it does not lead back.)
    let steps = steps.filter(|step| long(*step) > 1e-12);
    let sum = steps.clone().fold([0.0; 2], |sum, step| {
        let l = long(step);
        [sum[0] + step[0] / l, sum[1] + step[1] / l]
    });
    if long(sum) < 1e-9 {
        return None;
    }
    let angle = |step: V2| turned(sum, step).atan2(dot(sum, step));
    let wide = steps
        .map(angle)
        .fold([0.0f64; 2], |[low, high], x| [low.min(x), high.max(x)]);
    Some(wide)
}

fn steps(row: &[V2]) -> impl Iterator<Item = V2> + Clone + '_ {
    row.windows(2).map(|w| sub(w[1], w[0]))
}

/// Whether `parts`, one behind the other, go forward in one direction at every height. Then they meet nowhere but where they
/// are joined. (The derivative of a curve is a sum of the steps from point to point, none of them taken backwards.)
fn one_way(parts: &[&Patch]) -> bool {
    let all = parts.iter().flat_map(|part| part.rows().flat_map(steps));
    fan(all).is_some_and(|[low, high]| high - low < std::f64::consts::PI - 1e-6)
}

/// How far a part turns along its outline, at the height where that is most, and how far any piece of it turns on the way up.
fn turns(part: &Patch) -> [f64; 2] {
    let wide =
        |steps: Option<[f64; 2]>| steps.map_or(std::f64::consts::TAU, |[low, high]| high - low);
    let along = part
        .rows()
        .map(|row| wide(fan(steps(row))))
        .fold(0.0, f64::max);
    let step = |k: usize| part.rows().map(move |row| sub(row[k + 1], row[k]));
    let up = (0..part.columns - 1)
        .map(|k| wide(fan(step(k))))
        .fold(0.0, f64::max);
    [along, up]
}

/// Whether two curves cross, each from one side of the other to its other side: the ends of the one are beyond all of the
/// other, and the same the other way round. So there is a place on both, however they go in between. It is near this one.
fn cross(a: &Patch, b: &Patch) -> Option<V2> {
    let through = |a: &Patch, b: &Patch| {
        let [x, y] = b.way();
        let across = [-y, x];
        let [low, high] = reach(&b.points, across);
        let beyond = BEYOND * long(across);
        let ends = [a.points[0], a.points[a.points.len() - 1]].map(|p| dot(p, across));
        let [from, to] = if ends[0] < ends[1] {
            ends
        } else {
            [ends[1], ends[0]]
        };
        beyond > 0.0 && from < low - beyond && to > high + beyond
    };
    if !through(a, b) || !through(b, a) {
        return None;
    }
    let (p, v, q, w) = (a.points[0], a.way(), b.points[0], b.way());
    let part = turned(sub(q, p), w) / turned(v, w);
    Some([p[0] + part * v[0], p[1] + part * v[1]])
}

/// What two patches of a pair are to each other.
#[derive(Clone, Copy, PartialEq)]
enum Link {
    /// One patch with itself.
    Same,
    /// The second begins where the first ends.
    Next,
    None,
}

/// Two patches between the parameters `low` and `high` of a span.
struct Pair {
    a: Rc<Patch>,
    b: Rc<Patch>,
    link: Link,
    low: f64,
    high: f64,
}

/// What comes of a look at a pair.
enum Look {
    Done,
    /// They cross at this place and parameter.
    Cross(V2, f64),
    Cut(Vec<Pair>),
    /// Too small to be cut.
    Open,
}

impl Pair {
    fn mid(&self) -> f64 {
        0.5 * (self.low + self.high)
    }

    fn look(&self) -> Look {
        let Pair {
            a,
            b,
            link,
            low,
            high,
        } = self;
        let mid = self.mid();
        // How much changes along the first, along the second and on the way up.
        let change = match link {
            Link::Same => {
                if a.columns == 2 || one_way(&[a]) {
                    return Look::Done;
                }
                let [along, up] = turns(a);
                [along, 0.0, up]
            }
            Link::Next => {
                if one_way(&[a, b]) {
                    return Look::Done;
                }
                let ([first, up], [second, upper]) = (turns(a), turns(b));
                [first, second, up.max(upper)]
            }
            Link::None => {
                if apart(a, b) {
                    return Look::Done;
                }
                if let Some(place) = cross(&a.at(0.5), &b.at(0.5)) {
                    return Look::Cross(place, mid);
                }
                [a.size(), b.size(), shift(a, b)]
            }
        };
        let most = change.into_iter().fold(0.0, f64::max);
        if most < SMALL || mid <= *low || mid >= *high {
            return Look::Open;
        }
        let pair = |a: &Rc<Patch>, b: &Rc<Patch>, link: Link, low: f64, high: f64| Pair {
            a: a.clone(),
            b: b.clone(),
            link,
            low,
            high,
        };
        let level = |a: &Rc<Patch>, b: &Rc<Patch>, link: Link| pair(a, b, link, *low, *high);
        Look::Cut(if change[2] == most {
            let [a0, a1] = a.up().map(Rc::new);
            let [b0, b1] = if *link == Link::Same {
                [a0.clone(), a1.clone()]
            } else {
                b.up().map(Rc::new)
            };
            vec![
                pair(&a0, &b0, *link, *low, mid),
                pair(&a1, &b1, *link, mid, *high),
            ]
        } else if *link == Link::Same {
            let [first, second] = a.along().map(Rc::new);
            vec![
                level(&first, &first, Link::Same),
                level(&second, &second, Link::Same),
                level(&first, &second, Link::Next),
            ]
        } else if change[0] == most {
            let [first, second] = a.along().map(Rc::new);
            vec![level(&first, b, Link::None), level(&second, b, *link)]
        } else {
            let [first, second] = b.along().map(Rc::new);
            vec![level(a, &first, *link), level(a, &second, Link::None)]
        })
    }
}

/// How far two patches move against each other on the way up.
fn shift(a: &Patch, b: &Patch) -> f64 {
    let ends = |row: &[V2]| [row[0], row[row.len() - 1]];
    let between = |p: &[V2], q: &[V2]| {
        let (p, q) = (ends(p), ends(q));
        [
            sub(p[0], q[0]),
            sub(p[0], q[1]),
            sub(p[1], q[0]),
            sub(p[1], q[1]),
        ]
    };
    let mut rows = a.rows().zip(b.rows()).map(|(p, q)| between(p, q));
    let Some(first) = rows.next() else { return 0.0 };
    let moved = rows.flat_map(|row| [0, 1, 2, 3].map(|k| long(sub(row[k], first[k]))));
    moved.fold(0.0, f64::max)
}

/// The walls from one knot to the next.
struct Span {
    /// The heights, as a Bezier curve in `t`.
    heights: Vec<f64>,
    patches: Vec<Rc<Patch>>,
}

impl Span {
    /// Where the walls cross because they turn from up to down or back, and the outline moves across itself there: the outlines
    /// shortly before and behind that place are at one height, and each is outside the other in one place and inside in another.
    fn folds(&self) -> Option<(V2, f64)> {
        const PARTS: usize = 64;
        let slope: Vec<f64> = self.heights.windows(2).map(|w| w[1] - w[0]).collect();
        let at = |k: usize| k as f64 / PARTS as f64;
        let up = |t: f64| bezier(&slope, t) > 0.0;
        let turns: Vec<f64> = (0..PARTS)
            .filter(|&k| up(at(k)) != up(at(k + 1)))
            .map(|k| {
                let (mut low, mut high) = (at(k), at(k + 1));
                for _ in 0..40 {
                    let mid = 0.5 * (low + high);
                    if up(mid) == up(at(k)) {
                        low = mid;
                    } else {
                        high = mid;
                    }
                }
                low
            })
            .collect();
        turns.iter().enumerate().find_map(|(k, &t)| {
            let before = if k == 0 { 0.0 } else { turns[k - 1] };
            let behind = turns.get(k + 1).copied().unwrap_or(1.0);
            let near = 1e-3 * (t - before).min(behind - t);
            let mut most = [(0.0, [0.0; 2]); 2];
            for patch in &self.patches {
                let [low, here, high] = [t - near, t, t + near].map(|t| patch.at(t));
                // (The ends of a patch are points of the outline, and it leaves them along its first and last step.)
                let last = here.columns - 1;
                for (k, from) in [(0, 0), (last, last - 1)] {
                    let way = sub(here.points[from + 1], here.points[from]);
                    let out = turned(sub(high.points[k], low.points[k]), way) / long(way);
                    let side = &mut most[usize::from(out > 0.0)];
                    if out.abs() > side.0 {
                        *side = (out.abs(), here.points[k]);
                    }
                }
            }
            (most[0].0 > BEYOND && most[1].0 > BEYOND).then_some((most[0].1, t))
        })
    }
}

/// All walls of a loft, and the frame they are seen in: along the outlines' plane twice, and up.
struct Skin {
    axes: [V3; 3],
    spans: Vec<Span>,
}

impl Skin {
    fn new(faces: &[Strips]) -> Result<Skin, &'static str> {
        let count = faces.first().map_or(0, Vec::len);
        if count == 0 || faces.iter().any(|face| face.len() != count) {
            return Err("walls of unlike spans");
        }
        // What is up: the outline runs round it.
        let row = |k: usize, last: bool| {
            let patches = faces.iter().flat_map(move |face| &face[k]);
            patches.flat_map(move |p| {
                let from = if last { p.points.len() - p.columns } else { 0 };
                p.points[from..from + p.columns].iter().copied()
            })
        };
        let start = row(0, false).next().ok_or("no walls")?;
        let off = |p: V3| [0, 1, 2].map(|i| p[i] - start[i]);
        let (mut round, mut before) = ([0.0; 3], [0.0; 3]);
        for p in row(0, false) {
            let turn = cross3(before, off(p));
            round = [0, 1, 2].map(|i| round[i] + turn[i]);
            before = off(p);
        }
        let mut up = unit(round).ok_or("a section without an area")?;
        if row(count - 1, true)
            .next()
            .is_some_and(|top| dot3(off(top), up) < 0.0)
        {
            up = up.map(|x| -x);
        }
        let least = (0..3)
            .min_by(|&i, &j| up[i].abs().total_cmp(&up[j].abs()))
            .unwrap_or(0);
        let side = [0, 1, 2].map(|i| f64::from(u8::from(i == least)));
        let across = unit(cross3(up, side)).ok_or("no plane")?;
        let axes = [across, cross3(up, across), up];

        let mut spans = Vec::with_capacity(count);
        for k in 0..count {
            let mut heights: Vec<f64> = Vec::new();
            let mut patches = Vec::new();
            for raw in faces.iter().flat_map(|face| &face[k]) {
                let level: Vec<[f64; 2]> = raw
                    .points
                    .chunks_exact(raw.columns)
                    .map(|row| reach3(row, up))
                    .collect();
                if heights.is_empty() {
                    heights = level.iter().map(|[low, _]| *low).collect();
                }
                let flat = |([low, high], h): (&[f64; 2], &f64)| {
                    (low - h).abs() <= JOINED && (high - h).abs() <= JOINED
                };
                if level.len() != heights.len() || !level.iter().zip(&heights).all(flat) {
                    return Err("walls without an outline at every height");
                }
                patches.push(seen(raw, axes)?);
            }
            // Fewer than three would be joined at both ends.
            while patches.len() < 3 {
                patches = patches.iter().flat_map(Patch::along).collect();
            }
            spans.push(Span {
                heights,
                patches: patches.into_iter().map(Rc::new).collect(),
            });
        }
        Ok(Skin { axes, spans })
    }

    /// The place in space of `p` at `t` in a span.
    fn place(&self, span: &Span, p: V2, t: f64) -> Place {
        let height = bezier(&span.heights, t);
        let [x, y, up] = self.axes;
        let [a, b, c] = [0, 1, 2].map(|i| p[0] * x[i] + p[1] * y[i] + height * up[i]);
        Place {
            point: Pnt::new(a, b, c),
            up: Vec3::new(up[0], up[1], up[2]),
        }
    }

    fn walls(&self) -> Walls {
        if let Some(span) = self.spans.iter().find(|span| !rises(&span.heights, 12)) {
            return match span.folds() {
                Some((point, t)) => Walls::Cross(self.place(span, point, t)),
                None => Walls::Unknown("walls that go up and down"),
            };
        }
        if let Some(place) = self.turns_over() {
            return Walls::Turned(place);
        }
        let (mut looks, mut unknown) = (0, None);
        for span in &self.spans {
            let mut pairs = VecDeque::new();
            // Where the outline may meet itself.
            let mut open = Vec::new();
            near(&span.patches, [0.0, 1.0], &mut pairs, &mut looks);
            while let Some(pair) = pairs.pop_front() {
                work::tick();
                looks += 1;
                if looks > MOST {
                    unknown = Some("too many pairs of walls that come near each other");
                    open.extend(pairs.iter().map(Pair::mid));
                    break;
                }
                match pair.look() {
                    Look::Done => {}
                    Look::Cross(place, t) => return Walls::Cross(self.place(span, place, t)),
                    Look::Cut(parts) => pairs.extend(parts),
                    Look::Open => open.push(pair.mid()),
                }
            }
            if !open.is_empty() {
                if let Some(place) = self.turns_over_at(span, open) {
                    return Walls::Turned(place);
                }
                unknown = unknown.or(Some("walls that touch, or nearly so"));
            }
        }
        unknown.map_or(Walls::Apart, Walls::Unknown)
    }

    /// The same for an outline that meets itself at `open` and nowhere else in the span: it keeps its way round from each of
    /// them to the next.
    fn turns_over_at(&self, span: &Span, mut open: Vec<f64>) -> Option<Place> {
        open.extend([0.0, 1.0]);
        open.sort_by(f64::total_cmp);
        open.dedup_by(|b, a| *b - *a < 1e-4);
        let first = area(&self.spans[0].patches, 0.0);
        let turned = open.windows(2).find_map(|w| {
            work::tick();
            let t = 0.5 * (w[0] + w[1]);
            (area(&span.patches, t) / first < -1e-6).then_some(t)
        });
        turned.map(|t| self.place(span, span.patches[0].at(t).points[0], t))
    }

    /// Where the outline turns from one way round to the other. An outline that never meets itself keeps its way round.
    fn turns_over(&self) -> Option<Place> {
        const PARTS: usize = 4;
        let heights = self
            .spans
            .iter()
            .flat_map(|span| (0..=PARTS).map(move |k| (span, k as f64 / PARTS as f64)));
        let areas: Vec<_> = heights
            .map(|(span, t)| (span, t, area(&span.patches, t)))
            .collect();
        let most = areas.iter().map(|a| a.2.abs()).fold(0.0, f64::max);
        let first = areas.first()?.2;
        let clear = |x: f64| x.abs() > 1e-6 * most;
        let k = areas
            .iter()
            .position(|a| clear(a.2) && a.2 * first < 0.0)
            .filter(|_| clear(first))?;
        // (Two knots are one height.)
        let (span, mut high, _) = areas[k];
        let mut low = if areas[k - 1].1 < high {
            areas[k - 1].1
        } else {
            high
        };
        for _ in 0..40 {
            let mid = 0.5 * (low + high);
            if area(&span.patches, mid) * first < 0.0 {
                high = mid;
            } else {
                low = mid;
            }
        }
        Some(self.place(span, span.patches[0].at(high).points[0], high))
    }
}

fn reach3(row: &[V3], way: V3) -> [f64; 2] {
    row.iter()
        .fold([f64::INFINITY, f64::NEG_INFINITY], |[low, high], p| {
            let x = dot3(*p, way);
            [low.min(x), high.max(x)]
        })
}

/// The value at `t` of a Bezier polynomial.
fn bezier(of: &[f64], t: f64) -> f64 {
    let mut of = of.to_vec();
    for left in (0..of.len()).rev() {
        for k in 0..left {
            of[k] = (1.0 - t) * of[k] + t * of[k + 1];
        }
    }
    of[0]
}

/// Whether a height grows all the way.
fn rises(heights: &[f64], cuts: usize) -> bool {
    if heights.windows(2).all(|w| w[1] > w[0]) {
        return true;
    }
    if cuts == 0 || heights[heights.len() - 1] <= heights[0] {
        return false;
    }
    let (mut high, mut low) = (heights.to_vec(), Vec::with_capacity(heights.len()));
    for left in (0..high.len()).rev() {
        low.push(high[0]);
        for k in 0..left {
            high[k] = 0.5 * (high[k] + high[k + 1]);
        }
    }
    rises(&low, cuts - 1) && rises(&high, cuts - 1)
}

/// A patch in the plane of the outlines, with the same weights at every height.
fn seen(raw: &Raw, axes: [V3; 3]) -> Result<Patch, &'static str> {
    let n = raw.columns;
    let flat = |p: &V3| [dot3(*p, axes[0]), dot3(*p, axes[1])];
    let points: Vec<V2> = raw.points.iter().map(flat).collect();
    let first = &raw.weights[..n];
    if raw.weights.iter().any(|w| !w.is_finite() || *w <= 0.0) {
        return Err("a wall with weights below 0");
    }
    let alike = |row: &[f64]| {
        let part = row[0] / first[0];
        row.iter()
            .zip(first)
            .all(|(w, v)| (w - part * v).abs() <= 1e-10 * w.abs())
    };
    let two = points.len() == 2 * n;
    if raw.weights.chunks_exact(n).all(|row| {
        if two {
            alike(row)
        } else {
            alike(row) && (row[0] - first[0]).abs() <= 1e-10 * first[0]
        }
    }) {
        return Ok(Patch {
            columns: n,
            points,
            weights: first.to_vec(),
        });
    }
    if !two {
        return Err("weights that change from section to section");
    }
    // Straight from one curve to another. Both get the same weights: each is multiplied by those of the other.
    let (a, b) = raw.weights.split_at(n);
    let (low, high) = points.split_at(n);
    let weights = product(a, b);
    let row = |points: &[V2], own: &[f64], other: &[f64]| -> Vec<V2> {
        let [x, y] = [0, 1].map(|i| {
            let weighted: Vec<f64> = points.iter().zip(own).map(|(p, w)| p[i] * w).collect();
            product(&weighted, other)
        });
        x.iter()
            .zip(&y)
            .zip(&weights)
            .map(|((x, y), w)| [x / w, y / w])
            .collect()
    };
    let points = [row(low, a, b), row(high, b, a)].concat();
    Ok(Patch {
        columns: 2 * n - 1,
        points,
        weights,
    })
}

/// The product of two Bezier polynomials of the same degree.
fn product(a: &[f64], b: &[f64]) -> Vec<f64> {
    let of = |n: usize, k: usize| (0..k).fold(1.0, |c, i| c * (n - i) as f64 / (i + 1) as f64);
    let n = a.len() - 1;
    let part = |k: usize| {
        let pairs = k.saturating_sub(n)..=k.min(n);
        let sum: f64 = pairs
            .map(|i| of(n, i) * of(n, k - i) * a[i] * b[k - i])
            .sum();
        sum / of(2 * n, k)
    };
    (0..=2 * n).map(part).collect()
}

/// The area inside the outline at `t`, below 0 where it runs clockwise. It is that of the outline's points, eight in each
/// patch that is not straight.
fn area(patches: &[Rc<Patch>], t: f64) -> f64 {
    let mut points = Vec::new();
    for patch in patches {
        let row = patch.at(t);
        let parts = if row.columns == 2 { 1 } else { 8 };
        points.extend((0..parts).map(|k| {
            let u = k as f64 / parts as f64;
            let weighted = row
                .points
                .iter()
                .zip(&row.weights)
                .map(|(p, w)| [p[0] * w, p[1] * w, *w]);
            let mut c: Vec<[f64; 3]> = weighted.collect();
            for left in (0..c.len()).rev() {
                for k in 0..left {
                    c[k] = [0, 1, 2].map(|i| (1.0 - u) * c[k][i] + u * c[k + 1][i]);
                }
            }
            [c[0][0] / c[0][2], c[0][1] / c[0][2]]
        }));
    }
    let start = points[0];
    let round = points
        .windows(2)
        .map(|w| turned(sub(w[0], start), sub(w[1], start)));
    0.5 * round.sum::<f64>()
}

/// Adds the pairs of `patches` that may meet, each patch with itself and with the next one among them. Where the walls move so
/// much that most are near most others, the lower and the upper half are looked at one after the other.
fn near(
    patches: &[Rc<Patch>],
    [low, high]: [f64; 2],
    pairs: &mut VecDeque<Pair>,
    looks: &mut usize,
) {
    let n = patches.len();
    let tree = Tree::new(patches);
    let mut found = Vec::new();
    let small = high - low < 1.0 / 64.0;
    let most = if small { usize::MAX } else { 8 * n };
    if !tree.near(1, 1, most, &mut found) {
        let halves: Vec<[Rc<Patch>; 2]> = patches.iter().map(|p| p.up().map(Rc::new)).collect();
        *looks += n;
        let mid = 0.5 * (low + high);
        for (k, part) in [[low, mid], [mid, high]].into_iter().enumerate() {
            let half: Vec<Rc<Patch>> = halves.iter().map(|h| h[k].clone()).collect();
            near(&half, part, pairs, looks);
        }
        return;
    }
    for (i, j) in found {
        let (i, j, link) = match (i, j) {
            _ if i == j => (i, j, Link::Same),
            _ if j == i + 1 => (i, j, Link::Next),
            _ if i == 0 && j == n - 1 => (j, i, Link::Next),
            _ => (i, j, Link::None),
        };
        pairs.push_back(Pair {
            a: patches[i].clone(),
            b: patches[j].clone(),
            link,
            low,
            high,
        });
    }
}

/// Boxes around the rows of more and more patches: node `k` holds what the nodes `2 k` and `2 k + 1` hold.
struct Tree {
    rows: usize,
    /// Which patches each node holds, and a box for each of its rows.
    nodes: Vec<(usize, usize)>,
    boxes: Vec<[V2; 2]>,
}

impl Tree {
    fn new(patches: &[Rc<Patch>]) -> Tree {
        let rows = patches[0].points.len() / patches[0].columns;
        let size = 2 * patches.len().next_power_of_two();
        let mut tree = Tree {
            rows,
            nodes: vec![(0, 0); size],
            boxes: vec![bounds(&[]); size * rows],
        };
        tree.fill(1, 0, patches.len(), patches);
        tree
    }

    fn fill(&mut self, node: usize, from: usize, to: usize, patches: &[Rc<Patch>]) {
        work::tick();
        self.nodes[node] = (from, to);
        if to - from == 1 {
            for (r, row) in patches[from].rows().enumerate() {
                self.boxes[node * self.rows + r] = bounds(row);
            }
            return;
        }
        let mid = (from + to) / 2;
        self.fill(2 * node, from, mid, patches);
        self.fill(2 * node + 1, mid, to, patches);
        for r in 0..self.rows {
            let [a, b] = [2 * node, 2 * node + 1].map(|k| self.boxes[k * self.rows + r]);
            self.boxes[node * self.rows + r] = bounds(&[a[0], a[1], b[0], b[1]]);
        }
    }

    /// Whether two nodes are apart at every height, in x or in y.
    fn apart(&self, a: usize, b: usize) -> bool {
        let of = |k: usize| &self.boxes[k * self.rows..(k + 1) * self.rows];
        let before = |a: usize, b: usize, i: usize| {
            of(a)
                .iter()
                .zip(of(b))
                .all(|(p, q)| q[0][i] - p[1][i] > APART)
        };
        (0..2).any(|i| before(a, b, i) || before(b, a, i))
    }

    /// Adds the pairs of patches in the nodes `a` and `b` that are not apart. False: they are more than `most`.
    fn near(&self, a: usize, b: usize, most: usize, found: &mut Vec<(usize, usize)>) -> bool {
        work::tick();
        let [count, other] = [a, b].map(|k| self.nodes[k].1 - self.nodes[k].0);
        if a == b {
            if count == 1 {
                found.push((self.nodes[a].0, self.nodes[a].0));
                return found.len() <= most;
            }
            let (x, y) = (2 * a, 2 * a + 1);
            return self.near(x, x, most, found)
                && self.near(y, y, most, found)
                && self.near(x, y, most, found);
        }
        if self.apart(a, b) {
            return true;
        }
        if count == 1 && other == 1 {
            found.push((self.nodes[a].0, self.nodes[b].0));
            return found.len() <= most;
        }
        if count >= other {
            self.near(2 * a, b, most, found) && self.near(2 * a + 1, b, most, found)
        } else {
            self.near(a, 2 * b, most, found) && self.near(a, 2 * b + 1, most, found)
        }
    }
}

#[cfg(test)]
mod random;
#[cfg(test)]
mod tests;
