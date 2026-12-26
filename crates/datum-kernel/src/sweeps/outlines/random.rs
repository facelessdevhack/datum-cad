//! Random lofts, and what is told of them against the truth. The truth comes from the outlines at many heights: they are
//! computed here from the poles of the walls (or straight from rim to rim), and looked at for places where they cross and for
//! a change of the way round.
//!
//! `LOFTS=0..500` runs these and prints a line for each: what is so, what `walls` says, what `loft` says, and the times.

use occt_geom::{BSplineSurface, GeomCurve, Surface};
use occt_topo::brep::tool;
use occt_topo::{Edge, Explorer, Face, Shape, ShapeEnum};

use super::{walls, Walls};
use crate::context::{empty_ctx, OcctCtx};
use crate::sweeps::lofted;

type V2 = [f64; 2];

struct Random(u64);

impl Random {
    fn next(&mut self) -> u64 {
        self.0 = self.0.wrapping_add(0x9E37_79B9_7F4A_7C15);
        let mut z = self.0;
        z = (z ^ (z >> 30)).wrapping_mul(0xBF58_476D_1CE4_E5B9);
        z = (z ^ (z >> 27)).wrapping_mul(0x94D0_49BB_1331_11EB);
        z ^ (z >> 31)
    }
    fn below(&mut self, n: usize) -> usize {
        (self.next() % n as u64) as usize
    }
    fn from(&mut self, low: f64, high: f64) -> f64 {
        low + (high - low) * (self.next() >> 11) as f64 / (1u64 << 53) as f64
    }
    fn one<T: Copy>(&mut self, of: &[T]) -> T {
        of[self.below(of.len())]
    }
}

/// An outline before it is turned, scaled and moved.
#[derive(Clone)]
enum Outline {
    Polygon(Vec<V2>),
    Ellipse(V2),
    /// Half the sides, and the radius of the corners.
    Rounded(V2, f64),
    Spline(Vec<V2>),
}

fn outline(r: &mut Random) -> Outline {
    let star = |r: &mut Random, n: usize, least: f64| -> Vec<V2> {
        let start = r.from(0.0, 6.0);
        let corner = |k: usize, r: &mut Random| {
            let a = start + (k as f64 + r.from(-0.3, 0.3)) * std::f64::consts::TAU / n as f64;
            let far = r.from(least, 15.0);
            [far * a.cos(), far * a.sin()]
        };
        (0..n).map(|k| corner(k, r)).collect()
    };
    match r.below(8) {
        0 | 1 => {
            let n = 3 + r.below(8);
            Outline::Polygon(star(r, n, 4.0))
        }
        2 => {
            // An L with its corner near the middle.
            let [a, b, c, d] = [20.0, 20.0, 5.0, 5.0].map(|x| x * r.from(0.5, 1.5));
            let l = [[0.0, 0.0], [a, 0.0], [a, c], [d, c], [d, b], [0.0, b]];
            Outline::Polygon(l.map(|[x, y]| [x - 5.0, y - 5.0]).to_vec())
        }
        3 => {
            let [x, y] = [0, 1].map(|_| r.from(4.0, 15.0));
            Outline::Polygon(vec![[-x, -y], [x, -y], [x, y], [-x, y]])
        }
        4 => {
            let x = r.from(4.0, 15.0);
            Outline::Ellipse([x, x])
        }
        5 => Outline::Ellipse([r.from(3.0, 15.0), r.from(3.0, 15.0)]),
        6 => {
            let half = [r.from(4.0, 15.0), r.from(4.0, 15.0)];
            Outline::Rounded(half, half[0].min(half[1]) * r.from(0.1, 0.9))
        }
        _ => {
            let n = 4 + r.below(5);
            Outline::Spline(star(r, n, 7.0))
        }
    }
}

/// The face of an outline, turned, scaled and moved. None: there is no such face (a spline that crosses itself).
fn section(
    c: &mut OcctCtx,
    of: &Outline,
    turn: f64,
    scale: f64,
    [x, y, z]: [f64; 3],
) -> Option<usize> {
    let scaled =
        |points: &[V2]| -> Vec<f64> { points.iter().flatten().map(|x| x * scale).collect() };
    let flat = match of {
        Outline::Polygon(corners) => c.profile(&scaled(corners)),
        Outline::Ellipse([a, b]) => c.profile_ellipse(a * scale, b * scale),
        Outline::Spline(points) => c.profile_spline(&scaled(points)),
        Outline::Rounded([w, h], radius) => {
            let [w, h, radius] = [w * scale, h * scale, radius * scale];
            let (a, b, m) = (w - radius, h - radius, radius * 0.5f64.sqrt());
            let corners = [
                ([a, -h], [a + m, -b - m], [w, -b]),
                ([w, b], [a + m, b + m], [a, h]),
                ([-a, h], [-a - m, b + m], [-w, b]),
                ([-w, -b], [-a - m, -b - m], [-a, -h]),
            ];
            let numbers = corners.iter().flat_map(|(from, by, to)| {
                let arc = [from[0], from[1], 1.0, by[0], by[1], 0.0, 0.0];
                [arc, [to[0], to[1], 0.0, 0.0, 0.0, 0.0, 0.0]]
            });
            c.profile_outline(&numbers.flatten().collect::<Vec<_>>())
        }
    };
    let turned = c.rotate_z(flat.ok()?, turn).ok()?;
    c.translate(turned, x, y, z).ok()
}

/// The sections of loft `seed`, and whether they are placed ones, which stand at uneven distances. Those with an odd number are
/// turned and moved more, so that many cross.
fn sections(c: &mut OcctCtx, seed: u64) -> Option<(Vec<usize>, bool)> {
    let r = &mut Random(seed.wrapping_mul(0xA24B_AED4_963E_E407));
    r.next();
    let wild = seed % 2 == 1;
    let count = r.one(if wild {
        &[2, 3, 4, 5, 6][..]
    } else {
        &[2, 2, 2, 3, 3, 4, 5, 6]
    });
    let placed = r.below(3) == 0;
    let same = r.below(2) == 0;
    let turn = if wild {
        3.2
    } else {
        r.one(&[0.0, 0.2, 0.8, 3.2])
    };
    let away = r.one(if wild {
        &[5.0, 20.0, 40.0]
    } else {
        &[0.0, 5.0, 20.0]
    });
    let step = r.from(3.0, 30.0);
    let first = outline(r);
    let mut z = 0.0;
    let mut all = Vec::new();
    for k in 0..count {
        let own = if same { first.clone() } else { outline(r) };
        let at = [r.from(-away, away), r.from(-away, away), z];
        let scale = r.one(&[1.0, 1.0, 0.0]);
        let scale = if scale > 0.0 { scale } else { r.from(0.4, 1.8) };
        let turn = if k == 0 { 0.0 } else { r.from(-turn, turn) };
        all.push(section(c, &own, turn, scale, at)?);
        z += if placed {
            step * r.from(0.3, 1.7)
        } else {
            step
        };
    }
    Some((all, placed))
}

/// So many steps from the first section to the last, and so many points around an outline where it is curved. The second and the
/// third are for lofts of which the first say that they are sound and `loft` that they are not, or that have another volume.
const LOOKS: [[usize; 2]; 3] = [[2000, 320], [40_000, 320], [4000, 8000]];
/// What is nearer than this (mm) says nothing.
const NEAR: f64 = 1e-3;

/// A wall at all heights: points along the outline.
struct Wall {
    rows: Vec<Vec<V2>>,
}

/// The first of the B-spline functions that are not 0 at `x`, and all of those. (Cox and de Boor.)
fn basis(knots: &[f64], degree: usize, x: f64) -> (usize, Vec<f64>) {
    let last = knots.len() - degree - 2;
    let span = (degree..=last)
        .rev()
        .find(|&k| knots[k] <= x && knots[k] < knots[k + 1])
        .unwrap_or(degree);
    let mut of = vec![1.0];
    for d in 1..=degree {
        let mut next = vec![0.0; d + 1];
        for (k, n) in of.iter().enumerate() {
            let (low, high) = (knots[span + 1 + k - d], knots[span + 1 + k]);
            let part = (x - low) / (high - low);
            next[k] += (1.0 - part) * n;
            next[k + 1] += part * n;
        }
        of = next;
    }
    (span - degree, of)
}

fn repeated(knots: &[f64], times: &[i32]) -> Vec<f64> {
    let each = knots.iter().zip(times);
    each.flat_map(|(k, n)| std::iter::repeat_n(*k, *n as usize))
        .collect()
}

/// A wall and the heights of its rows, from the poles of its surface.
fn from_poles(
    s: &BSplineSurface,
    around: usize,
    steps: usize,
) -> Result<(Wall, Vec<f64>), &'static str> {
    let (n, m) = (s.u_degree() as usize, s.v_degree() as usize);
    let (along, up) = (
        repeated(s.u_knots(), s.u_multiplicities()),
        repeated(s.v_knots(), s.v_multiplicities()),
    );
    let high = s.nb_v_poles() as usize;
    let (first, last) = (s.u_knots()[0], s.u_knots()[s.u_knots().len() - 1]);
    let mut places = vec![first];
    for w in s.u_knots().windows(2) {
        let parts = if n == 1 {
            1
        } else {
            ((w[1] - w[0]) / (last - first) * around as f64).ceil() as usize
        };
        places.extend((1..=parts).map(|k| w[0] + (w[1] - w[0]) * k as f64 / parts as f64));
    }
    let along: Vec<_> = places.iter().map(|u| basis(&along, n, *u)).collect();
    let (low, top) = (s.v_knots()[0], s.v_knots()[s.v_knots().len() - 1]);
    let mut wall = Wall { rows: Vec::new() };
    let mut heights = Vec::new();
    for k in 0..=steps {
        let v = low + (top - low) * k as f64 / steps as f64;
        let (j0, of) = basis(&up, m, v);
        let column = |i: usize| {
            let mut sum = [0.0; 4];
            for (j, part) in of.iter().enumerate() {
                let at = i * high + j0 + j;
                let w = s.weights().get(at).copied().unwrap_or(1.0) * part;
                let (x, y, z) = s.poles()[at].coord();
                sum = [sum[0] + w * x, sum[1] + w * y, sum[2] + w * z, sum[3] + w];
            }
            sum
        };
        let columns: Vec<[f64; 4]> = (0..s.nb_u_poles() as usize).map(column).collect();
        let mut level = [f64::INFINITY, f64::NEG_INFINITY];
        let row = along.iter().map(|(i0, of)| {
            let mut sum = [0.0; 4];
            for (i, part) in of.iter().enumerate() {
                sum = [0, 1, 2, 3].map(|d| sum[d] + part * columns[i0 + i][d]);
            }
            let z = sum[2] / sum[3];
            level = [level[0].min(z), level[1].max(z)];
            [sum[0] / sum[3], sum[1] / sum[3]]
        });
        wall.rows.push(row.collect());
        if level[1] - level[0] > 1e-6 {
            return Err("not level");
        }
        heights.push(level[0]);
    }
    Ok((wall, heights))
}

/// A plane, a cylinder or a cone: straight from the edge below to the edge above.
fn from_rims(face: &Face, around: usize, steps: usize) -> Result<(Wall, Vec<f64>), &'static str> {
    let mut rims = Vec::new();
    let mut sides = Vec::new();
    for edge in Explorer::find(face, ShapeEnum::Edge) {
        let (curve, place, from, to) = tool::curve(&Edge::from_shape_unchecked(edge));
        let curve = curve.filter(|_| place.is_identity()).ok_or("an edge")?;
        let at = |k: usize, n: usize| {
            let p = curve
                .value(from + (to - from) * k as f64 / n as f64)
                .unwrap();
            [p.x(), p.y(), p.z()]
        };
        if (at(0, 1)[2] - at(1, 2)[2]).abs() < 1e-6 {
            // (Three points on one line: a straight edge.)
            let [a, b, c] = [at(0, 1), at(1, 2), at(1, 1)];
            let straight = (0..2).all(|i| (0.5 * (a[i] + c[i]) - b[i]).abs() < 1e-9);
            let n = if straight { 1 } else { around };
            rims.push((a[2], (0..=n).map(|k| at(k, n)).collect::<Vec<_>>()));
        } else {
            sides.push([at(0, 1), at(1, 1)]);
        }
    }
    rims.sort_by(|a, b| a.0.total_cmp(&b.0));
    let [(low, a), (high, b)] = &mut rims[..] else {
        return Err("not two rims");
    };
    let near = |p: [f64; 3], q: [f64; 3]| (0..3).all(|i| (p[i] - q[i]).abs() < 1e-5);
    let joins = |p: [f64; 3], q: [f64; 3]| {
        sides
            .iter()
            .any(|[s, e]| near(*s, p) && near(*e, q) || near(*s, q) && near(*e, p))
    };
    let round = a.len() > 2 && near(a[0], a[a.len() - 1]);
    let opposite = if round {
        let area = |p: &[[f64; 3]]| -> f64 {
            p.windows(2)
                .map(|w| w[0][0] * w[1][1] - w[0][1] * w[1][0])
                .sum()
        };
        area(a) * area(b) < 0.0
    } else {
        !joins(a[0], b[0])
    };
    if opposite {
        b.reverse();
    }
    if a.len() != b.len() || !round && !joins(a[0], b[0]) {
        return Err("rims that do not match");
    }
    let part = |k: usize| k as f64 / steps as f64;
    let row = |k: usize| {
        let between = |(p, q): (&[f64; 3], &[f64; 3])| {
            [0, 1].map(|i| (1.0 - part(k)) * p[i] + part(k) * q[i])
        };
        a.iter().zip(b.iter()).map(between).collect()
    };
    let wall = Wall {
        rows: (0..=steps).map(row).collect(),
    };
    Ok((
        wall,
        (0..=steps)
            .map(|k| *low + part(k) * (*high - *low))
            .collect(),
    ))
}

/// The walls one behind the other around the loft. Every outline is closed.
fn around(
    solid: &Shape,
    ends: [&Shape; 2],
    [steps, points]: [usize; 2],
) -> Result<(Vec<Wall>, Vec<f64>), &'static str> {
    let faces: Vec<Shape> = Explorer::find(solid, ShapeEnum::Face)
        .filter(|face| !ends.iter().any(|end| end.is_same(face)))
        .collect();
    let points = (points / faces.len()).max(40);
    let mut walls: Vec<Wall> = Vec::new();
    let mut heights: Vec<f64> = Vec::new();
    for face in faces {
        let face = Face::from_shape_unchecked(face);
        let (surface, place) = tool::surface(&face);
        let surface = surface.filter(|_| place.is_identity()).ok_or("a surface")?;
        let (wall, level) = match &*surface {
            Surface::BSpline(s) => from_poles(s, points, steps)?,
            _ => from_rims(&face, points, steps)?,
        };
        if !heights.is_empty()
            && heights
                .iter()
                .zip(&level)
                .any(|(a, b)| (a - b).abs() > 1e-5)
        {
            return Err("unlike heights");
        }
        heights = level;
        walls.push(wall);
    }
    let gap = |a: &Wall, last: bool, b: &Wall, end: bool| {
        let side = |row: &[V2], end: bool| if end { row[row.len() - 1] } else { row[0] };
        let rows = a.rows.iter().zip(&b.rows);
        rows.map(|(p, q)| far(side(p, last), side(q, end)))
            .fold(0.0, f64::max)
    };
    for k in 1..walls.len() {
        let (done, rest) = walls.split_at_mut(k);
        let before = &done[k - 1];
        // (The first one may still have to be turned.)
        let turns = if k == 1 {
            vec![true, false]
        } else {
            vec![true]
        };
        let mut found = Vec::new();
        for last in turns {
            for (i, wall) in rest.iter().enumerate() {
                for end in [false, true] {
                    found.push((gap(before, last, wall, end), last, i, end));
                }
            }
        }
        let best = found
            .into_iter()
            .min_by(|a, b| a.0.total_cmp(&b.0))
            .unwrap();
        if best.0 > 1e-5 {
            return Err("walls that do not join");
        }
        if !best.1 {
            done[0].rows.iter_mut().for_each(|row| row.reverse());
        }
        rest.swap(0, best.2);
        if best.3 {
            rest[0].rows.iter_mut().for_each(|row| row.reverse());
        }
    }
    if gap(&walls[walls.len() - 1], true, &walls[0], false) > 1e-5 {
        return Err("walls that do not close");
    }
    Ok((walls, heights))
}

fn less(a: V2, b: V2) -> V2 {
    [a[0] - b[0], a[1] - b[1]]
}
fn turned(a: V2, b: V2) -> f64 {
    a[0] * b[1] - a[1] * b[0]
}
fn far(a: V2, b: V2) -> f64 {
    let [x, y] = less(a, b);
    x.hypot(y)
}
/// The distance of a point from a segment.
fn off(p: V2, [a, b]: [V2; 2]) -> f64 {
    let (way, to) = (less(b, a), less(p, a));
    let square = way[0] * way[0] + way[1] * way[1];
    let part = if square > 0.0 {
        ((to[0] * way[0] + to[1] * way[1]) / square).clamp(0.0, 1.0)
    } else {
        0.0
    };
    far(p, [a[0] + part * way[0], a[1] + part * way[1]])
}

#[derive(Debug, PartialEq, Clone, Copy)]
enum Truth {
    Sound,
    Crosses,
    /// Walls that touch or cross, but by less than [`NEAR`].
    Near,
}

/// Whether the loop `p` holds a disk of radius `NEAR / 2` that it goes round another number of times than 0 or once `way`,
/// close to where the segments `a` and `b` cross.
fn clear(p: &[V2], way: f64, a: [V2; 2], b: [V2; 2]) -> bool {
    let unit = |[from, to]: [V2; 2]| less(to, from).map(|x| x / far(from, to));
    let (v, w) = (unit(a), unit(b));
    let part = turned(less(b[0], a[0]), w) / turned(v, w);
    let at = [a[0][0] + part * v[0], a[0][1] + part * v[1]];
    let wrong = |q: V2| {
        if segments(p).any(|s| off(q, s) < 0.5 * NEAR) {
            return false;
        }
        let round: i32 = segments(p)
            .map(|[a, b]| {
                if (a[1] <= q[1]) == (b[1] <= q[1]) {
                    return 0;
                }
                let left = turned(less(b, a), less(q, a)) > 0.0;
                match (b[1] > a[1], left) {
                    (true, true) => 1,
                    (false, false) => -1,
                    _ => 0,
                }
            })
            .sum();
        let round = if way > 0.0 { round } else { -round };
        round != 0 && round != 1
    };
    let sum = [v[0] + w[0], v[1] + w[1]];
    let other = less(v, w);
    [sum, other].into_iter().any(|d| {
        let l = d[0].hypot(d[1]).max(1e-300);
        [1.0, -1.0].into_iter().any(|s| {
            let far = [0.001, 0.003, 0.01, 0.03, 0.1, 0.3, 1.0, 3.0, 10.0];
            far.into_iter()
                .any(|r| wrong([0, 1].map(|i| at[i] + s * r * d[i] / l)))
        })
    })
}

/// The outline of row `k`.
fn ring(walls: &[Wall], k: usize) -> Vec<V2> {
    let rows = walls.iter().map(|wall| &wall.rows[k]);
    rows.flat_map(|row| row[..row.len() - 1].iter().copied())
        .collect()
}

/// The area of an outline, positive on the left of the way.
fn area(p: &[V2]) -> f64 {
    let next = |i: usize| p[(i + 1) % p.len()];
    (0..p.len())
        .map(|i| 0.5 * turned(less(p[i], p[0]), less(next(i), p[0])))
        .sum()
}

/// The volume between the walls: the areas at all heights together.
fn volume(walls: &[Wall], heights: &[f64]) -> f64 {
    let areas: Vec<f64> = (0..heights.len()).map(|k| area(&ring(walls, k))).collect();
    let slice = |k: usize| 0.5 * (areas[k] + areas[k + 1]) * (heights[k + 1] - heights[k]);
    (0..heights.len() - 1).map(slice).sum()
}

/// How two outlines at one height cross.
fn meet(p: &[V2], q: &[V2]) -> Truth {
    // A point of the one inside the other, and one outside. (Farther than that is clearly so.)
    let across = |p: &[V2], q: &[V2], least: f64| {
        let mut found = [false; 2];
        for x in p {
            let side = usize::from(inside(*x, q));
            found[side] |= !found[side] && segments(q).all(|s| off(*x, s) > least);
        }
        found == [true; 2]
    };
    // (Points all along the sides, for two outlines may have all their corners outside of each other.)
    let points = |p: &[V2]| -> Vec<V2> {
        let parts = 200usize.div_ceil(p.len());
        let along = |[a, b]: [V2; 2]| {
            (0..parts).map(move |k| {
                let part = k as f64 / parts as f64;
                [0, 1].map(|i| a[i] + part * (b[i] - a[i]))
            })
        };
        segments(p).flat_map(along).collect()
    };
    let (from_p, from_q) = (points(p), points(q));
    let any = |least: f64| across(&from_p, q, least) || across(&from_q, p, least);
    match () {
        _ if any(0.5 * NEAR) => Truth::Crosses,
        _ if any(1e-9) => Truth::Near,
        _ => Truth::Sound,
    }
}

fn segments(p: &[V2]) -> impl Iterator<Item = [V2; 2]> + '_ {
    (0..p.len()).map(|i| [p[i], p[(i + 1) % p.len()]])
}

fn inside(q: V2, p: &[V2]) -> bool {
    let left = |[a, b]: &[V2; 2]| {
        (a[1] <= q[1]) != (b[1] <= q[1])
            && (turned(less(*b, *a), less(q, *a)) > 0.0) == (b[1] > a[1])
    };
    segments(p).filter(left).count() % 2 == 1
}

/// The same where the walls go up and down: a height has the outlines of several rows, and none may cross another. Nor may one
/// lie in the end that is at its height.
fn folded(walls: &[Wall], heights: &[f64]) -> (Truth, f64) {
    let steps = heights.len() - 1;
    let at = |h: f64| -> Vec<Vec<V2>> {
        let mut found = Vec::new();
        for (k, w) in heights.windows(2).enumerate() {
            if (w[0] < h) != (w[1] < h) {
                let part = (h - w[0]) / (w[1] - w[0]);
                let (p, q) = (ring(walls, k), ring(walls, k + 1));
                let between =
                    |(p, q): (&V2, &V2)| [0, 1].map(|i| (1.0 - part) * p[i] + part * q[i]);
                found.push(p.iter().zip(&q).map(between).collect());
            }
        }
        found
    };
    let mut near = (Truth::Sound, 0.0);
    let mut told = |truth: Truth, h: f64| {
        if truth == Truth::Near {
            near = (truth, h);
        }
        truth == Truth::Crosses
    };
    for (k, h) in [(0, heights[0]), (steps, heights[heights.len() - 1])] {
        let end = ring(walls, k);
        let same = |p: &[V2]| p.iter().zip(&end).all(|(p, q)| far(*p, *q) < 2.0 * NEAR);
        for p in at(h).iter().filter(|p| !same(p)) {
            if told(meet(p, &end), h) || inside(p[0], &end) {
                return (Truth::Crosses, h);
            }
        }
    }
    // Many heights in each stretch that goes down.
    let mut k = 0;
    while k < steps {
        let from = k;
        while k < steps && heights[k + 1] <= heights[k] {
            k += 1;
        }
        for part in 1..200 * usize::from(k > from) {
            // (Close beside each other at both ends, where the walls turn and the outlines part quickly.)
            let part = (part as f64 / 200.0 * std::f64::consts::FRAC_PI_2)
                .sin()
                .powi(2);
            let h = heights[k] + (heights[from] - heights[k]) * part;
            let all = at(h);
            for i in 0..all.len() {
                if (0..i).any(|j| told(meet(&all[i], &all[j]), h)) {
                    return (Truth::Crosses, h);
                }
            }
        }
        k += 1;
    }
    near
}

/// What is so, and the part of the way up where that shows.
fn truth(walls: &[Wall], heights: &[f64]) -> (Truth, f64) {
    let rows = simple(walls);
    if rows.0 != Truth::Crosses && heights.windows(2).any(|w| w[1] <= w[0]) {
        let (truth, h) = folded(walls, heights);
        if truth != Truth::Sound {
            return (
                truth,
                (h - heights[0]) / (heights[heights.len() - 1] - heights[0]),
            );
        }
    }
    rows
}

/// Whether the outline of every row is a simple one that keeps its way round.
fn simple(walls: &[Wall]) -> (Truth, f64) {
    let steps = walls[0].rows.len() - 1;
    let mut near = None;
    let mut first = 0.0;
    for wall in walls {
        let way = |k: usize| less(wall.rows[k][wall.rows[k].len() - 1], wall.rows[k][0]);
        let long = |k: usize| -> f64 { wall.rows[k].windows(2).map(|w| far(w[0], w[1])).sum() };
        // (A wall may end in a point, but not become one in between.)
        if long(0) > NEAR && long(steps) > NEAR {
            near = near.or((1..steps).find(|&k| {
                let step = [way(k), way(k + 1)];
                off([0.0; 2], step) < NEAR && long(k) < NEAR + 4.0 * far(step[0], step[1])
            }));
        }
    }
    for k in 0..=steps {
        let height = k as f64 / steps as f64;
        let p = ring(walls, k);
        let n = p.len();
        let next = |i: usize| p[(i + 1) % n];
        let area = area(&p);
        let mut before = vec![0.0; n + 1];
        for i in 0..n {
            before[i + 1] = before[i] + far(p[i], next(i));
        }
        // (Forth, back and forth again within less than that: a hook that is too small to be seen. One corner turns by pi at most.)
        let turn = |i: usize| {
            let (a, b) = (less(p[i], p[(i + n - 1) % n]), less(next(i), p[i]));
            turned(a, b).atan2(a[0] * b[0] + a[1] * b[1]).abs()
        };
        let hook = |i: usize| {
            let on = (i..n).take_while(|&j| before[j] - before[i] < NEAR);
            on.map(turn).sum::<f64>() > 3.3
        };
        if near.is_none() && (0..n).any(hook) {
            near = Some(k);
        }
        if k == 0 {
            first = area;
        }
        if area * first < 0.0 {
            // (So thin an outline has no clear way round.)
            if area.abs() > NEAR * before[n] {
                return (Truth::Crosses, height);
            }
            near = near.or(Some(k));
        }
        let mut order: Vec<usize> = (0..n).collect();
        let low = |i: usize| p[i][0].min(next(i)[0]);
        order.sort_by(|&i, &j| low(i).total_cmp(&low(j)));
        for (place, &i) in order.iter().enumerate() {
            let a = [p[i], next(i)];
            let end = a[0][0].max(a[1][0]) + NEAR;
            let (bottom, top) = (a[0][1].min(a[1][1]) - NEAR, a[0][1].max(a[1][1]) + NEAR);
            for &j in order[place + 1..].iter().take_while(|&&j| low(j) <= end) {
                let b = [p[j], next(j)];
                let apart = b[0][1].max(b[1][1]) < bottom || b[0][1].min(b[1][1]) > top;
                if apart || (i + 1) % n == j || (j + 1) % n == i {
                    continue;
                }
                let sides = |[s, e]: [V2; 2], [q, r]: [V2; 2]| {
                    turned(less(e, s), less(q, s)) * turned(less(e, s), less(r, s)) < 0.0
                };
                if sides(a, b) && sides(b, a) {
                    if clear(&p, first, a, b) {
                        return (Truth::Crosses, height);
                    }
                    near = near.or(Some(k));
                    continue;
                }
                let gap = off(a[0], b)
                    .min(off(a[1], b))
                    .min(off(b[0], a))
                    .min(off(b[1], a));
                let way = (before[i.max(j)] - before[i.min(j) + 1]).abs();
                let way = way.min(before[n] - before[i.max(j) + 1] + before[i.min(j)]);
                if gap < NEAR && way > 50.0 * gap.max(0.1 * NEAR) {
                    near = near.or(Some(k));
                }
            }
        }
    }
    match near {
        Some(k) => (Truth::Near, k as f64 / steps as f64),
        None => (Truth::Sound, 0.0),
    }
}

/// The computing time of this thread, in ms.
fn time() -> f64 {
    let told = std::fs::read_to_string("/proc/thread-self/schedstat").unwrap_or_default();
    let ns = told.split(' ').next().and_then(|ns| ns.parse::<f64>().ok());
    ns.unwrap_or(0.0) / 1e6
}

/// Loft `seed`: a line about it, and whether what is told is wrong. (All sections have a loft. If it is not sound, that is told.)
/// None: there are no such sections.
fn look(seed: u64) -> Option<(String, bool)> {
    let mut c = empty_ctx();
    let mut c = c.pin_mut();
    let (sections, placed) = sections(&mut c, seed)?;
    let kind = format!(
        "{} {}",
        sections.len(),
        if placed { "placed" } else { "even" }
    );
    let (mut loft, _) = c.skin(&sections, placed).ok()?;
    let start = time();
    let solid = match lofted(&mut loft) {
        Ok(solid) => solid,
        Err(why) => return Some((format!("{seed} {kind} NoLoft {why:?}"), true)),
    };
    let made = time() - start;
    let ends = [loft.first_shape(), loft.last_shape()];
    let start = time();
    let told = walls(&solid, ends).unwrap();
    let took = time() - start;
    let start = time();
    let answer = c
        .loft(&sections, placed)
        .err()
        .map(|e| e.what().to_string());
    let whole = time() - start;
    let refused = answer.as_deref().is_some_and(|why| {
        [
            "run through each other",
            "turn inside out",
            "intersects itself",
        ]
        .iter()
        .any(|w| why.contains(w))
    });
    let so = |fine: [usize; 2]| match around(&solid, ends, fine) {
        Ok((walls, heights)) => {
            let (truth, at) = truth(&walls, &heights);
            (format!("{truth:?}"), at, volume(&walls, &heights).abs())
        }
        Err(why) => (format!("None({})", why.replace(' ', "_")), 0.0, 0.0),
    };
    let (mut truth, mut at, mut volume) = so(LOOKS[0]);
    // (The points around an outline are few for one that turns sharply. More of them come nearer to its area.)
    let built = crate::volumes::signed_volume(&solid).unwrap();
    let missed = |volume: f64| built / volume - 1.0;
    for finer in &LOOKS[1..] {
        if truth == "Sound" && (refused || missed(volume).abs() > 1e-3) {
            (truth, at, volume) = so(*finer);
        }
    }
    let missed = missed(volume);
    let right = missed.abs() < 1e-3;
    let wrong = truth == "Sound" && (answer.is_some() || !right) || truth == "Crosses" && !refused;
    let told = match told {
        Walls::Apart => "Apart".to_string(),
        Walls::Cross(place) => format!("Cross@{:.3}", place.point.z()),
        Walls::Turned(place) => format!("Turned@{:.3}", place.point.z()),
        Walls::Unknown(why) => format!("Unknown({})", why.replace(' ', "_")),
    };
    let mark = if wrong { "WRONG" } else { "ok" };
    let answer = answer.unwrap_or("built".into());
    Some((
        format!("{seed} {kind} {truth} {told} {mark} at={at:.4} missed={missed:.1e} made={made:.1} walls={took:.2} loft={whole:.1} | {answer}"),
        wrong,
    ))
}

#[test]
fn random_lofts_are_told_right() {
    let asked = std::env::var("LOFTS").ok();
    let (from, to) = asked.as_deref().map_or((0, 60), |asked| {
        let (from, to) = asked.split_once("..").expect("LOFTS=0..500");
        (from.parse().unwrap(), to.parse().unwrap())
    });
    // Two ellipses with one corner each, six circles, a circle below a rounded rectangle.
    let known: &[u64] = if asked.is_none() {
        &[4869, 2091, 4752]
    } else {
        &[]
    };
    let mut wrong = Vec::new();
    for seed in (from..to).chain(known.iter().copied()) {
        let Some((line, bad)) = look(seed) else {
            continue;
        };
        println!("L {line}");
        if bad {
            wrong.push(line);
        }
    }
    assert!(wrong.is_empty(), "{}", wrong.join("\n"));
}
