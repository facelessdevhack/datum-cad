//! Places that do not come out: there one sheet is carried on over the others.
//!
//! The curves along which what is seen changes over are exact to 2e-5 mm sideways. Where a sheet is seen nearly edge on that
//! is a thousandth of a mm in height and more, and where several of them meet the borders can be so tangled that no solid
//! comes of them, though the sheets themselves meet.
//!
//! At such a place the outermost sheet is carried on past its own border, over a spot of about a hundredth of a mm, and
//! moved out by as little as it takes to lie outside every other sheet there. Over so short a way a sheet is flat. So what
//! goes on is its tangent plane (or one between those of two sheets, or one that leans on several steep ones), whichever
//! lies closest to the part: the end of a small upright post that stands in the part. All that is tangled lies behind it,
//! and a sweep of the part with the post does the rest.
//!
//! What is carried on lies nowhere more than [`OUTSIDE`] outside of the exact volume, and not inside of it but for what an
//! outline is exact to.

use std::cell::OnceCell;
use std::collections::BTreeMap;
use std::f64::consts::PI;
use std::sync::{Arc, OnceLock};

use occt_geom::{Line, Plane};
use occt_gp::{Ax3, Dir, Pnt, Vec3};
use occt_parallel::{aside, tick, work};
use occt_topo::{Builder, Edge, Orientation, Shape, Vertex};

use super::borders::visible_hit;
use super::map::{cross, way};
use super::{distance, each, Curve, Hit, Step, Sweep, Vec2};

/// mm that the result may be outside of the exact volume where a sheet is carried on.
pub(super) const OUTSIDE: f64 = 2e-3;
/// mm of the carried on sheet above the highest place of the others: closer sheets would meet.
const ABOVE: f64 = 7e-4;
/// mm between the two: a steep sheet is much closer to them than it is above. Curves on both are fitted to 2e-5 mm.
const AWAY: f64 = 3e-4;
/// mm of the hidden end of a post behind what is seen.
const BEHIND: f64 = 5e-3;
/// mm: the least length of a post, everywhere.
const THICK: f64 = 1e-3;
/// No steeper sheet is carried on. And nobody knows how high a place is on a curve or a face that goes up steeper: it counts
/// as this steep.
pub(super) const STEEPEST: f64 = 1000.0;
/// mm: what does not come out is so far inside the spot at least.
const WITHIN: f64 = 8e-4;
/// mm. A border that comes closer to a side of the spot has to cross it at this angle or a larger one (its sine).
const CLOSE: f64 = 6e-4;
const ANGLE: f64 = 0.34;
/// mm from there to the next one or to a corner of the spot, along the sheet between them. Seen along the move that can be
/// less, but not less than this.
const APART: f64 = 1.1e-3;
const APART_SEEN: f64 = 1e-4;
/// mm. No side of a spot passes closer to a place where one was wrong before.
const AVOID: f64 = 1e-3;
/// mm between two posts.
const BETWEEN: f64 = 3e-3;
/// mm: half the length and half the width of the spots that are tried.
const LONG: [f64; 7] = [4e-3, 6e-3, 9e-3, 13e-3, 19e-3, 28e-3, 40e-3];
const WIDE: [f64; 9] = [
    1.4e-3, 1.7e-3, 2e-3, 2.4e-3, 3e-3, 4.5e-3, 7e-3, 10e-3, 15e-3,
];
const TURNS: usize = 12;
/// Of one size so many spots are looked at closely, at most.
const SPOTS: usize = 64;
/// mm by which a spot is moved aside at least from one try to the next.
const ASIDE: f64 = 3e-4;

/// A plane over the map: its height at `o`, and how it rises along x and y.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) struct Level {
    pub o: Vec2,
    pub z: f64,
    pub slope: Vec2,
}

impl Level {
    pub fn at(&self, p: Vec2) -> f64 {
        self.z + self.slope[0] * (p[0] - self.o[0]) + self.slope[1] * (p[1] - self.o[1])
    }
}

/// An upright post in front of a place that does not come out. Lengths in mm.
#[derive(Clone, Debug)]
pub(crate) struct Post {
    /// In the map: convex, counterclockwise.
    pub outline: Vec<Vec2>,
    /// Where it begins and ends along the move.
    pub from: Level,
    pub to: Level,
    /// From below, from above.
    pub seen: [bool; 2],
    /// How far it is outside of the part, at most.
    pub outside: f64,
    pub long: f64,
    /// Its end is level: no sheet goes on over the spot.
    pub is_flat: bool,
}

/// How far `p` is inside a convex outline, below 0 outside.
fn depth(outline: &[Vec2], p: Vec2) -> f64 {
    sides(outline)
        .map(|(a, b)| {
            let d = way(a, b);
            cross(d, way(a, p)) / d[0].hypot(d[1])
        })
        .fold(f64::INFINITY, f64::min)
}

fn sides(outline: &[Vec2]) -> impl Iterator<Item = (Vec2, Vec2)> + '_ {
    let n = outline.len();
    (0..n).map(move |i| (outline[i], outline[(i + 1) % n]))
}

impl Post {
    pub fn faces(&self) -> usize {
        self.outline.len() + 2
    }

    pub fn depth(&self, p: Vec2) -> f64 {
        depth(&self.outline, p)
    }

    pub fn middle(&self) -> Vec2 {
        middle(&self.outline)
    }

    /// The middle of its end, in the result.
    pub fn place(&self, travel: f64) -> Pnt {
        let [x, y] = self.middle();
        let z = if self.seen[1] {
            self.to.at([x, y]) + travel
        } else {
            self.from.at([x, y])
        };
        Pnt::new(x, y, z)
    }

    /// mm: its longest way across.
    pub fn width(&self) -> f64 {
        let all = self.outline.iter();
        all.flat_map(|p| self.outline.iter().map(move |q| distance(*p, *q)))
            .fold(0.0, f64::max)
    }

    fn solid(&self) -> Step<Shape> {
        let n = self.outline.len();
        let ring = |of: &Level| -> Vec<Pnt> {
            (self.outline.iter())
                .map(|&p| Pnt::new(p[0], p[1], of.at(p)))
                .collect()
        };
        let points = [ring(&self.from), ring(&self.to)].concat();
        let mut faces = vec![(0..n).rev().collect(), (n..2 * n).collect()];
        faces.extend((0..n).map(|i| {
            let j = (i + 1) % n;
            vec![i, j, n + j, n + i]
        }));
        polyhedron(&points, &faces)
    }
}

/// Faces by their corners, counterclockwise as seen from outside.
pub(super) fn polyhedron(points: &[Pnt], faces: &[Vec<usize>]) -> Step<Shape> {
    const TOLERANCE: f64 = 1e-7;
    let corners: Vec<Vertex> = (points.iter())
        .map(|p| Builder.make_vertex(p, TOLERANCE))
        .collect();
    let mut edges: BTreeMap<(usize, usize), Edge> = BTreeMap::new();
    let shell = Builder.make_shell();
    for face in faces {
        let to = |i: usize| Vec3::from_points(&points[face[0]], &points[face[i]]);
        let normal = Dir::from_vec(to(1).crossed(&to(2)))?;
        let plane = Plane::new(Ax3::from_pnt_dir(points[face[0]], normal));
        let made = Builder.make_face(Some(Arc::new(plane.into())), TOLERANCE);
        let wire = Builder.make_wire();
        for (i, &a) in face.iter().enumerate() {
            let b = face[(i + 1) % face.len()];
            let (first, last) = (a.min(b), a.max(b));
            let edge = match edges.get(&(first, last)) {
                Some(edge) => edge.clone(),
                None => {
                    let along = Vec3::from_points(&points[first], &points[last]);
                    let line = Line::from_pnt_dir(points[first], Dir::from_vec(along)?);
                    let edge = Builder.make_edge(Some(Arc::new(line.into())), TOLERANCE);
                    Builder.add(&edge, &corners[first].oriented(Orientation::Forward))?;
                    Builder.add(&edge, &corners[last].oriented(Orientation::Reversed))?;
                    Builder.range(&edge, 0.0, along.magnitude(), false)?;
                    edges.insert((first, last), edge.clone());
                    edge
                }
            };
            let way = if a < b {
                Orientation::Forward
            } else {
                Orientation::Reversed
            };
            Builder.add(&wire, &edge.oriented(way))?;
        }
        wire.set_closed(true);
        Builder.add(&made, &wire)?;
        Builder.add(&shell, &made)?;
    }
    shell.set_closed(true);
    let solid = Builder.make_solid();
    Builder.add(&solid, &shell)?;
    Ok(solid.into())
}

fn middle(outline: &[Vec2]) -> Vec2 {
    let n = outline.len() as f64;
    [0, 1].map(|i| outline.iter().map(|p| p[i]).sum::<f64>() / n)
}

/// The part with the posts beside it. Its faces keep their places in the list.
pub(super) fn with_posts(part: &Shape, posts: &[Post]) -> Step<Shape> {
    if posts.is_empty() {
        return Ok(part.clone());
    }
    let all = Builder.make_compound();
    Builder.add(&all, part)?;
    for post in posts {
        Builder.add(&all, &post.solid()?)?;
    }
    Ok(all.into())
}

/// A place that does not come out: points of the map, and from where they are seen.
#[derive(Clone, Debug)]
pub(crate) struct Fault {
    pub points: Vec<Vec2>,
    pub seen: [bool; 2],
    pub why: String,
    /// mm: shorter spots, by half their length, did not do.
    pub least: f64,
    /// No side of a spot may pass here: one that did was wrong there.
    pub avoid: Vec<Vec2>,
}

impl Fault {
    pub fn new(at: Vec2, seen: [bool; 2], why: String) -> Fault {
        Fault {
            points: vec![at],
            seen,
            why,
            least: 0.0,
            avoid: Vec::new(),
        }
    }

    pub fn apart(&self, other: &Fault) -> f64 {
        let all = self.points.iter();
        all.flat_map(|a| other.points.iter().map(move |b| distance(*a, *b)))
            .fold(f64::INFINITY, f64::min)
    }

    pub fn join(&mut self, other: Fault) {
        self.points.extend(other.points);
        self.seen = [0, 1].map(|m| self.seen[m] || other.seen[m]);
        self.least = self.least.max(other.least);
        self.avoid.extend(other.avoid);
    }

    /// Notes what is still wrong there with this post. Where a side of the post runs, that is the post's fault: another one
    /// passes elsewhere. What is wrong beside it is taken in.
    pub fn still(&mut self, post: &Post, wrong: Vec<Fault>) {
        let before = self.avoid.len();
        for other in wrong {
            for p in other.points {
                if post.depth(p).abs() < AVOID {
                    self.avoid.push(p);
                } else {
                    self.points.push(p);
                }
            }
        }
        if self.avoid.len() == before {
            self.least = post.long * 1.2;
        }
    }
}

#[derive(Clone, Copy, Debug, Default)]
pub(crate) struct Limits {
    /// How wide (mm) a post with a level end may be, where no sheet can be carried on. None: there are no such posts.
    pub flat: Option<f64>,
}

/// A place of the outermost sheet. Seen from below all heights are taken the other way round, so that it is always the
/// highest.
#[derive(Clone, Copy, Debug)]
struct Top {
    h: f64,
    slope: Vec2,
    /// How far the surface stands from upright: z of its normal.
    level: f64,
}

/// The part round a place of the map: a grid of its outermost sheets, and the borders in it.
struct Around<'a> {
    sweep: &'a Sweep,
    o: Vec2,
    step: f64,
    n: usize,
    /// Per place of the grid, once it is asked: by direction.
    top: Vec<OnceLock<[Option<Top>; 2]>>,
    /// Of all curves there, with their height.
    points: Vec<(Vec2, f64)>,
    /// The outermost of them round each place of the grid: a sheet that is seen edge on can be thinner than the grid.
    tips: [Vec<Option<(Vec2, f64)>>; 2],
    /// Per direction: what is a border of what is seen, as chords, and the points where not two of them meet.
    borders: [Vec<(Vec2, Vec2)>; 2],
    knots: [Vec<Vec2>; 2],
}

/// Which way is out in direction `m`, along z.
fn out(m: usize) -> f64 {
    if m == 0 {
        -1.0
    } else {
        1.0
    }
}

impl<'a> Around<'a> {
    fn new(sweep: &'a Sweep, o: Vec2, half: f64, step: f64) -> Around<'a> {
        let n = 2 * (half / step).ceil() as usize + 1;
        let first = [0, 1].map(|i| o[i] - (n / 2) as f64 * step);
        let mut r = Around {
            sweep,
            o: first,
            step,
            n,
            top: (0..n * n).map(|_| OnceLock::new()).collect(),
            points: Vec::new(),
            tips: [vec![None; n * n], vec![None; n * n]],
            borders: [Vec::new(), Vec::new()],
            knots: [Vec::new(), Vec::new()],
        };
        let g = &sweep.border_grid;
        let reach = half + step;
        let mut near: Vec<usize> = Vec::new();
        for cy in g.cy(o[1] - reach)..=g.cy(o[1] + reach) {
            for cx in g.cx(o[0] - reach)..=g.cx(o[0] + reach) {
                near.extend(g.of(cy * g.nx + cx).iter().map(|&i| i as usize));
            }
        }
        near.sort_unstable();
        near.dedup();
        let is_border = |m: usize, e: usize| sweep.border[m].get(e).copied().unwrap_or(true);
        for e in near {
            let s = &sweep.map.segments[e];
            let (a, b) = (sweep.map.points[s.a], sweep.map.points[s.b]);
            for m in 0..2 {
                if !is_border(m, e) {
                    continue;
                }
                r.borders[m].push((a, b));
                for v in [s.a, s.b] {
                    let meet = &sweep.map.out[v];
                    if meet.iter().filter(|h| is_border(m, *h / 2)).count() != 2 {
                        r.knots[m].push(sweep.map.points[v]);
                    }
                }
            }
            for p in sweep.points_along(e) {
                r.points.push(([p.x(), p.y()], p.z()));
            }
        }
        for m in 0..2 {
            for &(p, z) in &r.points {
                let of = |i: usize| ((p[i] - r.o[i]) / r.step).round();
                let (x, y) = (of(0), of(1));
                if x < 0.0 || y < 0.0 || x >= n as f64 || y >= n as f64 {
                    continue;
                }
                let tip = &mut r.tips[m][y as usize * n + x as usize];
                let h = z * out(m);
                if tip.is_none_or(|t| t.1 < h) {
                    *tip = Some((p, h));
                }
            }
        }
        r
    }

    fn top(&self, m: usize, i: usize) -> Option<Top> {
        tick();
        let look = || {
            let own = self.sweep.own_layers(self.place(i));
            [0, 1].map(|m| visible_hit(&own, m).and_then(|h| self.sweep.top(&h, m)))
        };
        self.top[i].get_or_init(|| aside(look))[m]
    }

    fn place(&self, i: usize) -> Vec2 {
        [
            self.o[0] + (i % self.n) as f64 * self.step,
            self.o[1] + (i / self.n) as f64 * self.step,
        ]
    }

    fn near(&self, p: Vec2, r: f64) -> impl Iterator<Item = usize> + '_ {
        let range = |i: usize| {
            let at = (p[i] - self.o[i]) / self.step;
            let wide = r / self.step;
            let last = self.n as f64 - 1.0;
            let from = (at - wide).ceil().max(0.0).min(last) as usize;
            let to = (at + wide).floor().max(0.0).min(last) as usize;
            from..to + 1
        };
        let (x, y) = (range(0), range(1));
        y.flat_map(move |j| x.clone().map(move |i| j * self.n + i))
            .filter(move |&i| distance(self.place(i), p) <= r)
    }

    fn inside(&self, outline: &[Vec2], margin: f64) -> Vec<usize> {
        let o = middle(outline);
        let far = outline.iter().map(|p| distance(*p, o)).fold(0.0, f64::max);
        self.near(o, far + margin)
            .filter(|&i| depth(outline, self.place(i)) > -margin)
            .collect()
    }

    /// The directions in which most of the borders within `r` of `o` run.
    fn ways(&self, o: Vec2, r: f64) -> Vec<f64> {
        const PARTS: usize = 60;
        const MOST: usize = 4;
        // Per part of half a turn: how long the borders are that run that way, and their directions times that.
        let mut all = vec![(0.0f64, 0.0f64); PARTS];
        for &(p, q) in self.borders.iter().flatten() {
            let middle = [(p[0] + q[0]) / 2.0, (p[1] + q[1]) / 2.0];
            if distance(middle, o) > r {
                continue;
            }
            let (d, long) = (way(p, q), distance(p, q));
            let a = d[1].atan2(d[0]).rem_euclid(PI);
            let part = &mut all[((a / PI * PARTS as f64) as usize).min(PARTS - 1)];
            *part = (part.0 + long, part.1 + long * a);
        }
        all.sort_by(|x, y| y.0.total_cmp(&x.0));
        (all.iter().take(MOST))
            .filter(|x| x.0 > 0.0)
            .map(|x| x.1 / x.0)
            .collect()
    }

    /// Whether the borders seen in direction `m` cross the sides of an outline one by one, at clear angles, and leave its
    /// corners alone: none if not. Else the stretches of the sides of which it takes a closer look to tell whether they have
    /// a length.
    fn is_clean(&self, outline: &[Vec2], m: usize, edge_on: bool) -> Option<Vec<(Vec2, Vec2)>> {
        let o = middle(outline);
        let far = outline.iter().map(|p| distance(*p, o)).fold(0.0, f64::max) + CLOSE;
        if (self.knots[m].iter()).any(|&k| distance(k, o) < far && depth(outline, k).abs() < CLOSE)
        {
            return None;
        }
        let mut short = Vec::new();
        for (a, b) in sides(outline) {
            let d = way(a, b);
            let long = d[0].hypot(d[1]);
            let mut met: Vec<f64> = vec![0.0, long];
            for &(p, q) in &self.borders[m] {
                let lies = |x: usize| {
                    p[x].max(q[x]) < a[x].min(b[x]) - CLOSE
                        || p[x].min(q[x]) > a[x].max(b[x]) + CLOSE
                };
                let l = distance(p, q);
                if lies(0) || lies(1) || l == 0.0 {
                    continue;
                }
                let beside = [p, q].map(|x| cross(d, way(a, x)) / long);
                let along = [p, q].map(|x| {
                    let w = way(a, x);
                    (w[0] * d[0] + w[1] * d[1]) / long
                });
                if beside[0].min(beside[1]) > CLOSE || beside[0].max(beside[1]) < -CLOSE {
                    continue;
                }
                let rise = beside[1] - beside[0];
                let at = |to: f64| {
                    let w = if rise == 0.0 {
                        0.0
                    } else {
                        (to - beside[0]) / rise
                    };
                    along[0] + (along[1] - along[0]) * w.clamp(0.0, 1.0)
                };
                let part = [at(-CLOSE), at(CLOSE)];
                let part = if rise == 0.0 { along } else { part };
                if part[0].max(part[1]) < -CLOSE || part[0].min(part[1]) > long + CLOSE {
                    continue;
                }
                if rise.abs() < ANGLE * l {
                    return None;
                }
                if (beside[0] < 0.0) != (beside[1] < 0.0) {
                    met.push(at(0.0));
                }
            }
            met.sort_by(f64::total_cmp);
            // What lies so close together becomes one corner.
            let one = if edge_on { 2e-5 } else { 1e-7 };
            met.dedup_by(|y, x| *y - *x < one);
            let at = |w: f64| [a[0] + d[0] * w / long, a[1] + d[1] * w / long];
            for w in met.windows(2) {
                let (p, q) = (at(w[0]), at(w[1]));
                let seen = distance(p, q);
                if !edge_on && seen < APART_SEEN {
                    return None;
                }
                if seen < APART {
                    short.push((p, q));
                }
            }
        }
        Some(short)
    }

    /// Whether a border from `p` to `q`, that are close to each other in the map, has a length on the sheet between them.
    fn is_apart(&self, m: usize, p: Vec2, q: Vec2) -> bool {
        let height = |w: f64| {
            let at = [p[0] + (q[0] - p[0]) * w, p[1] + (q[1] - p[1]) * w];
            // The quick search does: this is asked thousands of times.
            let mut own = self.sweep.hits(at, None);
            own.retain(|h| h.face < self.sweep.own_faces);
            Some(visible_hit(&own, m)?.z)
        };
        let (Some(a), Some(b)) = (height(0.1), height(0.9)) else {
            return false;
        };
        (0.8 * distance(p, q)).hypot(a - b) >= APART
    }

    /// How far (mm) a point of height `h` over `p` is from the part.
    fn outside(&self, m: usize, p: Vec2, h: f64, enough: f64) -> f64 {
        let mut least = f64::INFINITY;
        for i in self.near(p, OUTSIDE + self.step) {
            if let Some((q, top)) = self.tips[m][i] {
                least = least.min(distance(p, q).hypot((h - top).max(0.0)));
            }
            let Some(top) = self.top(m, i) else { continue };
            let q = self.place(i);
            let aside = distance(p, q);
            least = least.min(aside.hypot((h - top.h).max(0.0)));
            if aside <= 1.2 * self.step {
                let on = top.h + top.slope[0] * (p[0] - q[0]) + top.slope[1] * (p[1] - q[1]);
                let above = (h - on).max(0.0) * top.level;
                if above * (1.0 - top.level * top.level).max(0.0).sqrt() <= 1.2 * self.step {
                    least = least.min(above);
                }
            }
            if least <= enough {
                break;
            }
        }
        least
    }

    /// How far (mm) a level is outside of the part over a spot, at most. The search ends where that is `limit`.
    fn worst(&self, outline: &[Vec2], m: usize, level: &Level, limit: f64) -> f64 {
        let mut worst = 0.0f64;
        let looked = self.inside(outline, 0.0);
        let places = looked.iter().map(|&i| self.place(i));
        for p in outline.iter().copied().chain(places) {
            worst = worst.max(self.outside(m, p, level.at(p), worst));
            if worst >= limit {
                break;
            }
        }
        worst
    }

    fn along_sides(&self, outline: &[Vec2], m: usize) -> Vec<(Vec2, Top)> {
        const STEP: f64 = 2.5e-4;
        let mut r = Vec::new();
        for (a, b) in sides(outline) {
            let n = (distance(a, b) / STEP).ceil().max(1.0) as usize;
            for k in 0..n {
                let w = k as f64 / n as f64;
                let p = [a[0] + (b[0] - a[0]) * w, a[1] + (b[1] - a[1]) * w];
                let mut own = self.sweep.hits(p, None);
                own.retain(|h| h.face < self.sweep.own_faces);
                if let Some(top) = visible_hit(&own, m).and_then(|h| self.sweep.top(&h, m)) {
                    r.push((p, top));
                }
            }
        }
        r
    }

    /// The sheet to carry on over a spot, and how far (mm) it is outside of the part there. `slopes`: how it may rise; none
    /// for a tangent plane of what is there.
    fn lid(&self, outline: &[Vec2], m: usize, most: f64, slopes: &[Vec2]) -> Option<(Level, f64)> {
        let mut tops = self.tops_inside(outline, m);
        tops.extend(self.along_sides(outline, m));
        self.lid_over(outline, m, most, slopes, &tops)
    }

    /// Whether there can be one, by what is known of the spot already: to look up every place along its sides takes far
    /// longer.
    fn may_have_lid(&self, outline: &[Vec2], m: usize, most: f64, slopes: &[Vec2]) -> bool {
        let tops = self.tops_inside(outline, m);
        tops.is_empty() || self.lid_over(outline, m, most, slopes, &tops).is_some()
    }

    /// What is outermost over a spot, at the places of the grid.
    fn tops_inside(&self, outline: &[Vec2], m: usize) -> Vec<(Vec2, Top)> {
        (self.inside(outline, 0.0).iter())
            .filter_map(|&i| Some((self.place(i), self.top(m, i)?)))
            .collect()
    }

    /// The sheet to carry on, if `tops` is what is outermost there.
    fn lid_over(
        &self,
        outline: &[Vec2],
        m: usize,
        most: f64,
        slopes: &[Vec2],
        tops: &[(Vec2, Top)],
    ) -> Option<(Level, f64)> {
        let o = middle(outline);
        let mut held: Vec<(Vec2, f64)> = tops.iter().map(|(p, t)| (*p, t.h)).collect();
        held.extend(
            (self.points.iter())
                .filter(|(p, _)| depth(outline, *p) > -1e-6)
                .map(|&(p, z)| (p, z * out(m))),
        );
        if tops.is_empty() {
            return None;
        }
        let mut tried: Vec<Vec2> = slopes.to_vec();
        if slopes.is_empty() {
            let some: Vec<Vec2> = (tops.iter())
                .step_by(tops.len() / 16 + 1)
                .map(|(_, t)| t.slope)
                .collect();
            for (i, a) in some.iter().enumerate() {
                tried.push(*a);
                for b in some[i + 1..].iter().step_by(4) {
                    tried.push([(a[0] + b[0]) / 2.0, (a[1] + b[1]) / 2.0]);
                }
                for less in [0.6, 0.3] {
                    tried.push([a[0] * less, a[1] * less]);
                }
            }
            tried.push([0.0, 0.0]);
            tried.extend(leaning_on(&held, axis(outline), &some));
        }
        let mut best: Option<(Level, f64)> = None;
        for slope in tried {
            tick();
            if slope[0].hypot(slope[1]) > STEEPEST {
                continue;
            }
            let mut level = Level { o, z: 0.0, slope };
            level.z = (held.iter())
                .map(|&(p, h)| h - level.at(p))
                .fold(f64::NEG_INFINITY, f64::max)
                + ABOVE.max(AWAY * slope[0].hypot(slope[1]).hypot(1.0));
            let limit = best.map_or(most, |b| b.1);
            let worst = self.worst(outline, m, &level, limit);
            if worst < limit {
                best = Some((level, worst));
            }
        }
        best
    }

    /// From where a post over this spot is seen, if the borders cross its sides as they have to: at the outline of the part
    /// there is nothing for it to stand on, so it reaches through all of it. With `edge_on` two of them may cross a side
    /// closer to each other in the map than [`APART_SEEN`]: between them is a sheet that is seen nearly edge on, and it is
    /// long enough upwards.
    fn seen_over(&self, outline: &[Vec2], seen: [bool; 2], edge_on: bool) -> Option<[bool; 2]> {
        // To look up a sheet takes a hundred times as long as all that is known of the borders.
        let mut short = [Vec::new(), Vec::new()];
        for m in (0..2).filter(|&m| seen[m]) {
            short[m] = self.is_clean(outline, m, edge_on)?;
        }
        let is_bare = (self.inside(outline, self.step).into_iter())
            .any(|i| self.top(0, i).is_none() || self.top(1, i).is_none());
        if is_bare {
            for m in (0..2).filter(|&m| !seen[m]) {
                short[m] = self.is_clean(outline, m, edge_on)?;
            }
        }
        let have_length = |m: usize| short[m].iter().all(|&(p, q)| self.is_apart(m, p, q));
        if !(0..2).all(have_length) {
            return None;
        }
        Some(if is_bare { [true, true] } else { seen })
    }

    /// The post over a spot. None if no sheet can be carried on over it.
    fn post(
        &self,
        outline: &[Vec2],
        seen: [bool; 2],
        travel: f64,
        most: f64,
        slopes: &[Vec2],
    ) -> Option<Post> {
        let inside = self.inside(outline, self.step);
        let both = |f: fn(f64, f64) -> f64, from: f64, m: usize| {
            (inside.iter().filter_map(|&i| self.top(m, i))).fold(from, |x, t| f(x, t.h * out(m)))
        };
        let o = middle(outline);
        let mut ends = [Level {
            o,
            z: 0.0,
            slope: [0.0; 2],
        }; 2];
        let mut lids = [None, None];
        let is_seen = |m: &usize| seen[*m];
        if !(0..2)
            .filter(is_seen)
            .all(|m| self.may_have_lid(outline, m, most, slopes))
        {
            return None;
        }
        for m in (0..2).filter(|&m| seen[m]) {
            lids[m] = Some(self.lid(outline, m, most, slopes)?);
        }
        if let [Some((below, _)), Some((above, _))] = lids {
            // At an outline the two come together: past it they would run through each other. A steep one can be moved out
            // farther.
            let thick = |p: &Vec2| above.at(*p) + below.at(*p);
            let less = THICK - outline.iter().map(thick).fold(f64::INFINITY, f64::min);
            if less > 0.0 {
                let moved = [0.5, 0.0, 1.0, 0.25, 0.75].map(|part| {
                    let by = [(below, part), (above, 1.0 - part)];
                    let mut far = 0.0f64;
                    let made = by.map(|(level, part)| Level {
                        z: level.z + less * part,
                        ..level
                    });
                    for (m, level) in made.iter().enumerate() {
                        if far < most {
                            far = far.max(self.worst(outline, m, level, most));
                        }
                    }
                    (made, far)
                });
                let (made, far) = moved.into_iter().min_by(|a, b| a.1.total_cmp(&b.1))?;
                if far >= most {
                    return None;
                }
                lids = made.map(|level| Some((level, far)));
            }
        }
        let mut outside = 0.0f64;
        for (m, lid) in lids.into_iter().enumerate() {
            let Some((level, far)) = lid else { continue };
            ends[m] = Level {
                o,
                z: level.z * out(m),
                slope: level.slope.map(|x| x * out(m)),
            };
            outside = outside.max(far);
        }
        // The hidden end is behind all that is seen from there: inside the part, or in a gap that the travel closes.
        if !seen[0] {
            ends[0].z = both(f64::max, f64::NEG_INFINITY, 0) + BEHIND;
            if ends[0].z - both(f64::min, f64::INFINITY, 1) > travel {
                return None;
            }
        }
        if !seen[1] {
            ends[1].z = both(f64::min, f64::INFINITY, 1) - BEHIND;
            if both(f64::max, f64::NEG_INFINITY, 0) - ends[1].z > travel {
                return None;
            }
        }
        if outline
            .iter()
            .any(|p| ends[1].at(*p) - ends[0].at(*p) < 0.9 * THICK)
        {
            return None;
        }
        Some(Post {
            outline: outline.to_vec(),
            from: ends[0],
            to: ends[1],
            seen,
            outside,
            long: 0.0,
            is_flat: false,
        })
    }
}

/// The direction in which a spot is long.
fn axis(outline: &[Vec2]) -> Vec2 {
    let o = middle(outline);
    let (mut xx, mut xy, mut yy) = (0.0, 0.0, 0.0);
    for p in outline {
        let [x, y] = way(o, *p);
        (xx, xy, yy) = (xx + x * x, xy + x * y, yy + y * y);
    }
    let a = 0.5 * (2.0 * xy).atan2(xx - yy);
    [a.cos(), a.sin()]
}

/// How a plane can rise that leans on two of these places and has none above it: several steep sheets one behind the other
/// are a slope steeper than each. Along `axis` it rises as one of `slopes` does.
fn leaning_on(held: &[(Vec2, f64)], axis: Vec2, slopes: &[Vec2]) -> Vec<Vec2> {
    let across = [-axis[1], axis[0]];
    let dot = |a: Vec2, b: Vec2| a[0] * b[0] + a[1] * b[1];
    let mut along: Vec<f64> = slopes.iter().map(|s| dot(*s, axis)).collect();
    along.sort_by(f64::total_cmp);
    let some = [0, along.len() / 2, along.len().saturating_sub(1)];
    let mut r = Vec::new();
    for rise in some.into_iter().filter_map(|i| along.get(i)) {
        tick();
        let mut places: Vec<Vec2> = (held.iter())
            .map(|&(p, h)| [dot(p, across), h - rise * dot(p, axis)])
            .collect();
        places.sort_by(|a, b| a[0].total_cmp(&b[0]).then(a[1].total_cmp(&b[1])));
        let mut hull: Vec<Vec2> = Vec::new();
        for p in places {
            while hull.len() > 1
                && cross(
                    way(hull[hull.len() - 2], hull[hull.len() - 1]),
                    way(hull[hull.len() - 2], p),
                ) >= 0.0
            {
                hull.pop();
            }
            hull.push(p);
        }
        for w in hull.windows(2) {
            let wide = w[1][0] - w[0][0];
            // Closer together they say nothing.
            if wide > 1e-4 {
                let up = (w[1][1] - w[0][1]) / wide;
                r.push([0, 1].map(|i| rise * axis[i] + up * across[i]));
            }
        }
    }
    r
}

/// The outlines of a spot, `long` and `wide` half its size along `turn` and across: borders that run across it leave a
/// hexagon through its long sides, and those that run along it a rectangle through its short ones.
const SHAPES: [&[Vec2]; 2] = [
    &[
        [1.0, 0.0],
        [0.5, 1.0],
        [-0.5, 1.0],
        [-1.0, 0.0],
        [-0.5, -1.0],
        [0.5, -1.0],
    ],
    &[[1.0, 1.0], [-1.0, 1.0], [-1.0, -1.0], [1.0, -1.0]],
];

fn outline(shape: &[Vec2], o: Vec2, long: f64, wide: f64, turn: f64) -> Vec<Vec2> {
    let (sin, cos) = turn.sin_cos();
    let corner = |&[x, y]: &Vec2| {
        let (x, y) = (x * long, y * wide);
        [o[0] + x * cos - y * sin, o[1] + x * sin + y * cos]
    };
    shape.iter().map(corner).collect()
}

impl Sweep {
    /// Points of the curves of the part along a segment of the map, close to each other.
    fn points_along(&self, e: usize) -> Vec<Pnt> {
        const STEP: f64 = 5e-4;
        const MOST: f64 = 100.0;
        let s = &self.map.segments[e];
        let long = distance(self.map.points[s.a], self.map.points[s.b]);
        let steps = (long / STEP).ceil().clamp(2.0, MOST) as usize;
        let mut r = Vec::new();
        for t in &s.tags {
            let curve = &self.curves[t.k];
            if curve.s.iter().all(|s| s.face >= self.own_faces) {
                continue;
            }
            for k in 0..=steps {
                tick();
                let at = t.t0 + (t.t1 - t.t0) * k as f64 / steps as f64;
                r.push(self.curve_point(curve, at));
            }
        }
        r
    }

    fn top(&self, h: &Hit, m: usize) -> Option<Top> {
        let s = &self.faces[h.face];
        let d = s.d1(h.u, h.v);
        let n = d.d1u.crossed(&d.d1v);
        let long = n.magnitude();
        if long.is_nan() || n.z().abs() <= 1e-12 * long {
            return None;
        }
        Some(Top {
            h: h.z * out(m),
            slope: [-n.x() / n.z() * out(m), -n.y() / n.z() * out(m)],
            level: n.z().abs() / long,
        })
    }

    /// The layers of the part itself over `p`, without those of posts.
    pub fn own_layers(&self, p: Vec2) -> Vec<Hit> {
        let mut own = self.layers(p);
        own.retain(|h| h.face < self.own_faces);
        own
    }

    /// How far (mm) a point at height `z` over `p` is outside of the part, as seen in direction `m`, at most. The search
    /// ends as soon as that is no more than `enough`, and it looks no farther than that round `p`.
    pub fn outside(&self, m: usize, p: Vec2, z: f64, enough: f64) -> f64 {
        const RINGS: usize = 6;
        const ROUND: usize = 12;
        let h = z * out(m);
        let mut least = f64::INFINITY;
        // What is seen edge on lies between places of a grid, so the curves come first.
        let g = &self.border_grid;
        for cy in g.cy(p[1] - enough)..=g.cy(p[1] + enough) {
            for cx in g.cx(p[0] - enough)..=g.cx(p[0] + enough) {
                for &e in g.of(cy * g.nx + cx) {
                    for q in self.points_along(e as usize) {
                        let above = (h - q.z() * out(m)).max(0.0);
                        least = least.min(distance(p, [q.x(), q.y()]).hypot(above));
                    }
                    if least <= enough {
                        return least;
                    }
                }
            }
        }
        for ring in 0..=RINGS {
            let r = enough * ring as f64 / RINGS as f64;
            for k in 0..if ring == 0 { 1 } else { ROUND } {
                let a = 2.0 * PI * (k as f64 + 0.5 * (ring % 2) as f64) / ROUND as f64;
                let q = [p[0] + r * a.cos(), p[1] + r * a.sin()];
                let own = self.own_layers(q);
                let Some(top) = visible_hit(&own, m).and_then(|h| self.top(&h, m)) else {
                    continue;
                };
                let above = (h - top.h).max(0.0);
                let across = if ring == 0 {
                    above * top.level
                } else {
                    f64::INFINITY
                };
                least = least.min(across).min(r.hypot(above));
                if least <= enough {
                    return least;
                }
            }
        }
        least
    }

    /// From where a place of the result is seen: of a sheet from its side, of a wall at the outline from both.
    pub fn sides_of(&self, p: &Pnt) -> [bool; 2] {
        let own = self.own_layers([p.x(), p.y()]);
        let (Some(low), Some(high)) = (visible_hit(&own, 0), visible_hit(&own, 1)) else {
            return [true, true];
        };
        let (below, above) = ((p.z() - low.z).abs(), (p.z() - self.travel - high.z).abs());
        if below.min(above) > 0.1 {
            [true, true]
        } else {
            [below <= above, above < below]
        }
    }

    /// Where a fault is in the result. At the outline it can lie beside the part: then its height is that of the part next
    /// to it.
    pub fn place_of(&self, fault: &Fault) -> Pnt {
        let p = middle(&fault.points);
        let m = usize::from(fault.seen[1]);
        let up = if m == 1 { self.travel } else { 0.0 };
        let round = [0.0, 1e-3, 1e-2, 0.1].into_iter().flat_map(|r| {
            let turns = (0..8).map(|k| PI * f64::from(k) / 4.0);
            turns.map(move |a| [p[0] + r * a.cos(), p[1] + r * a.sin()])
        });
        let z = { round }
            .find_map(|q| visible_hit(&self.own_layers(q), m))
            .map_or(f64::NAN, |h| h.z + up);
        Pnt::new(p[0], p[1], z)
    }

    /// The post for a place: a sheet carried on, or one with a level end where that does not do and is allowed. None as well
    /// if none was found when the thread has done `until` steps of work.
    pub fn post(
        &self,
        fault: &Fault,
        others: &[Post],
        limits: &Limits,
        until: u64,
    ) -> Option<Post> {
        let longest = LONG[LONG.len() - 1];
        self.spot(fault, others, OUTSIDE, longest, false, until)
            .or_else(|| self.flat_post(fault, others, limits.flat?, until))
    }

    /// A post with a level end, `wide` (mm) at most.
    pub fn flat_post(&self, fault: &Fault, others: &[Post], wide: f64, until: u64) -> Option<Post> {
        self.spot(fault, others, wide, wide / 2.0, true, until)
    }

    /// The smallest spot round a place over which one sheet can be carried on. `most` (mm): how far it may be outside of the
    /// part. With `flat` its end is level.
    fn spot(
        &self,
        fault: &Fault,
        others: &[Post],
        most: f64,
        longest: f64,
        flat: bool,
        until: u64,
    ) -> Option<Post> {
        let o = middle(&fault.points);
        let far = fault.points.iter().map(|p| distance(*p, o));
        let size = far.fold(0.0, f64::max);
        let arounds: Vec<(f64, OnceCell<Around>)> = (LONG.into_iter())
            .filter(|&long| long >= fault.least && long >= size + WITHIN && long <= longest)
            .map(|long| (long, OnceCell::new()))
            .collect();
        // A small spot is better than a large one, also where it cuts through a sheet that is seen edge on. But where a side
        // of one was wrong before, one that does not is better.
        let sizes = 0..arounds.len();
        let order: Vec<(usize, bool)> = if fault.avoid.is_empty() {
            sizes.flat_map(|i| [(i, false), (i, true)]).collect()
        } else {
            let of = |edge_on: bool| sizes.clone().map(move |i| (i, edge_on));
            of(false).chain(of(true)).collect()
        };
        let level = [[0.0, 0.0]];
        let slopes: &[Vec2] = if flat { &level } else { &[] };
        order.into_iter().find_map(|(i, edge_on)| {
            let (long, around) = &arounds[i];
            if work::used() > until {
                return None;
            }
            let around = around.get_or_init(|| {
                let step = (long / 12.0).clamp(4e-4, 1e-3);
                Around::new(self, o, 2.2 * long, step)
            });
            let even = (0..TURNS).map(|i| PI * i as f64 / TURNS as f64);
            let turns: Vec<f64> = (around.ways(o, *long).into_iter()).chain(even).collect();
            WIDE.into_iter()
                .filter(|w| *w <= 0.9 * long)
                .find_map(|wide| {
                    if work::used() > until {
                        return None;
                    }
                    let outlines = outlines(fault, others, (*long, wide), &turns);
                    let clean = each(outlines.len(), |i| {
                        around.seen_over(&outlines[i], fault.seen, edge_on)
                    });
                    let all: Vec<usize> =
                        (0..clean.len()).filter(|&i| clean[i].is_some()).collect();
                    let some: Vec<usize> = (all.iter().copied())
                        .step_by(all.len() / SPOTS + 1)
                        .collect();
                    let found = each(some.len(), |i| {
                        let i = some[i];
                        around.post(&outlines[i], clean[i]?, self.travel, most, slopes)
                    });
                    let best = (found.into_iter().flatten())
                        .min_by(|a, b| a.outside.total_cmp(&b.outside));
                    best.map(|post| Post {
                        long: *long,
                        is_flat: flat,
                        ..post
                    })
                })
        })
    }
}

/// Spots of one size over a fault, turned and moved aside in steps. None touches another post.
fn outlines(
    fault: &Fault,
    others: &[Post],
    (long, wide): (f64, f64),
    turns: &[f64],
) -> Vec<Vec<Vec2>> {
    let o = middle(&fault.points);
    let step = ASIDE.max(wide / 8.0);
    let most = ((wide - WITHIN) / step).floor() as i32;
    let mut outlines = Vec::new();
    for &a in turns {
        for (along, across) in (-1..=1).flat_map(|x| (-most..=most).map(move |y| (x, y))) {
            let (x, y) = (f64::from(along) * 0.3 * long, f64::from(across) * step);
            let at = [
                o[0] + x * a.cos() - y * a.sin(),
                o[1] + x * a.sin() + y * a.cos(),
            ];
            let is_near = |x: &Post| distance(x.middle(), at) < x.width() / 2.0 + long + BETWEEN;
            if others.iter().any(is_near) {
                continue;
            }
            for shape in SHAPES {
                let outline = outline(shape, at, long, wide, a);
                let holds = fault.points.iter().all(|p| depth(&outline, *p) >= WITHIN);
                let passes = |p: &Vec2| depth(&outline, *p).abs() < AVOID;
                if holds && !fault.avoid.iter().any(passes) {
                    outlines.push(outline);
                }
            }
        }
    }
    outlines
}

impl Sweep {
    /// Those of posts come between the edges of the part and the rest.
    pub fn take_known(&mut self, from: &Sweep) {
        self.known = (from.curves.iter())
            .zip(&from.cuts)
            .map(|(k, cuts)| {
                (
                    [k.ta, k.tb],
                    k.fold,
                    k.s.first().map(|s| s.face),
                    cuts.clone(),
                    k.straight.clone(),
                )
            })
            .collect();
    }

    /// Gives every curve that was known before the places where it was cut.
    pub fn take_cuts(&mut self) {
        let known = std::mem::take(&mut self.known);
        if known.is_empty() {
            return;
        }
        let of_posts = self.own_faces..self.faces.len();
        // An edge of the part can have no face left on either side.
        let new = |k: &Curve| {
            !k.fold && !k.s.is_empty() && (k.s.iter()).all(|s| of_posts.contains(&s.face))
        };
        let mut from = known.into_iter();
        let mut next = from.next();
        self.cuts = vec![Vec::new(); self.curves.len()];
        for (k, to) in self.curves.iter_mut().zip(&mut self.cuts) {
            if new(k) {
                continue;
            }
            let Some((ends, fold, face, cuts, straight)) = next else {
                break;
            };
            // Another part than the one before: then nothing is known.
            if ends != [k.ta, k.tb] || fold != k.fold || face != k.s.first().map(|s| s.face) {
                self.cuts.clear();
                return;
            }
            (*to, k.straight) = (cuts, straight);
            next = from.next();
        }
    }

    /// Lets go of what nobody asks of a sweep that did not come out.
    pub fn shed(&mut self) {
        self.layers_in = Vec::new();
        self.visible = [Vec::new(), Vec::new()];
        self.region_of = [Vec::new(), Vec::new()];
        self.kinds = [Vec::new(), Vec::new()];
        self.owners = [Vec::new(), Vec::new()];
        self.heights = [Vec::new(), Vec::new()];
        self.chains = Vec::new();
        self.life = Vec::new();
        self.around = [BTreeMap::new(), BTreeMap::new()];
        self.loops = [Vec::new(), Vec::new()];
        self.map.next = Vec::new();
        self.map.region = Vec::new();
        self.map.loops = Vec::new();
        self.map.inside = Vec::new();
        self.map.clearance = Vec::new();
    }
}

/// Places that lie closer together than `near` (mm) are one fault.
pub(super) fn gathered(all: Vec<Fault>, near: f64) -> Vec<Fault> {
    let mut r: Vec<Fault> = Vec::new();
    for mut fault in all {
        // What it touches is taken in, and can bring it to others.
        while let Some(i) = r.iter().position(|other| fault.apart(other) < near) {
            fault.join(r.remove(i));
        }
        r.push(fault);
    }
    r
}

#[cfg(test)]
pub(in crate::swept) mod tests {
    use occt_check::Analyzer;
    use occt_gp::{Ax1, Trsf};
    use occt_prim::api::{MakeBox, MakeOneAxis};

    use super::super::check::{differences, located};
    use super::super::settle::settle;
    use super::super::Options;
    use super::*;
    use crate::transforms::transformed;
    use crate::volumes::signed_volume;

    const TRAVEL: f64 = 30.0;

    fn turned(s: &Shape, about: [f64; 3], by: f64) -> Shape {
        let mut t = Trsf::default();
        let axis = Dir::new(about[0], about[1], about[2]).unwrap();
        t.set_rotation(&Ax1::new(Pnt::new(0.0, 0.0, 0.0), axis), by);
        transformed(s, &t).unwrap()
    }

    fn mended(s: &Shape, at: Vec2, seen: [bool; 2]) -> (Post, Shape, f64) {
        let mut look = Sweep::default();
        let exact = look.run(s, TRAVEL).unwrap();
        let fault = Fault::new(at, seen, "a test".into());
        let post = look
            .post(&fault, &[], &Limits::default(), u64::MAX)
            .unwrap_or_else(|| panic!("no sheet can be carried on at {at:?}"));
        let mut sweep = Sweep {
            options: Options {
                posts: vec![post.clone()],
                ..Options::default()
            },
            ..Sweep::default()
        };
        sweep.take_known(&look);
        let result = sweep.run(s, TRAVEL).unwrap();
        assert!(settle(&result).unwrap(), "not valid: {post:?}");
        assert!(Analyzer::new(&result, true)
            .unwrap()
            .is_valid_shape()
            .unwrap());
        let (wrong, all) = differences(&sweep, &located(&sweep, &result).unwrap(), TRAVEL).unwrap();
        assert!(wrong.is_empty(), "{} of {all} places differ", wrong.len());
        let more = signed_volume(&result).unwrap() - signed_volume(&exact).unwrap();
        (post, result, more)
    }

    pub(in crate::swept) fn slanted_box() -> Shape {
        let b = MakeBox::new(10.0, 8.0, 6.0).solid().unwrap().into_shape();
        turned(&turned(&b, [1.0, 0.0, 0.0], 0.4), [0.0, 1.0, 0.0], 0.3)
    }

    fn on_box(a: [f64; 3], b: [f64; 3]) -> Vec2 {
        let mut p = Pnt::new(
            (a[0] + b[0]) / 2.0,
            (a[1] + b[1]) / 2.0,
            (a[2] + b[2]) / 2.0,
        );
        for (about, by) in [([1.0, 0.0, 0.0], 0.4), ([0.0, 1.0, 0.0], 0.3)] {
            let mut t = Trsf::default();
            let axis = Dir::new(about[0], about[1], about[2]).unwrap();
            t.set_rotation(&Ax1::new(Pnt::new(0.0, 0.0, 0.0), axis), by);
            p = p.transformed(&t);
        }
        [p.x(), p.y()]
    }

    #[test]
    fn a_sheet_goes_on_over_an_edge() {
        let s = slanted_box();
        let top = on_box([3.0, 3.0, 6.0], [5.0, 5.0, 6.0]);
        for at in [on_box([0.0, 0.0, 6.0], [0.0, 8.0, 6.0]), top] {
            let (post, _, more) = mended(&s, at, [false, true]);
            assert_eq!(post.seen, [false, true]);
            assert!(more > 0.0 && more < 1e-6, "{more:e}");
        }
    }

    #[test]
    fn a_sheet_goes_on_past_the_outline() {
        let s = slanted_box();
        for (a, b) in [
            ([0.0, 0.0, 0.0], [10.0, 0.0, 0.0]),
            ([10.0, 0.0, 0.0], [10.0, 8.0, 0.0]),
            ([10.0, 0.0, 6.0], [10.0, 8.0, 6.0]),
            ([0.0, 8.0, 0.0], [0.0, 0.0, 0.0]),
        ] {
            let (post, _, more) = mended(&s, on_box(a, b), [true, true]);
            assert_eq!(post.seen, [true, true]);
            assert!(more > 0.0 && more < 1e-3, "{more:e}");
        }
    }

    /// A pyramid of 40 sides, 45 degrees steep: round its tip there is no room for all of its edges.
    pub(in crate::swept) fn pyramid() -> Shape {
        let n = 40;
        let mut points: Vec<Pnt> = (0..n)
            .map(|i| 2.0 * PI * (i as f64 + 0.3) / n as f64)
            .map(|a| Pnt::new(5.0 * a.cos(), 5.0 * a.sin(), 0.0))
            .collect();
        points.push(Pnt::new(0.0, 0.0, 5.0));
        let mut faces = vec![(0..n).rev().collect()];
        faces.extend((0..n).map(|i| vec![i, (i + 1) % n, n]));
        polyhedron(&points, &faces).unwrap()
    }

    #[test]
    fn a_plane_leans_on_steps_one_behind_the_other() {
        // Three steps up along x, seen from above, that run along y.
        let held: Vec<(Vec2, f64)> = (0..=60)
            .flat_map(|i| (0..5).map(move |j| (f64::from(i) * 1e-4, f64::from(j) * 1e-3)))
            .map(|(x, y)| ([x, y], (x / 2e-3).floor() * 4.0))
            .collect();
        let found = leaning_on(&held, [0.0, 1.0], &[[0.0, 0.0]]);
        assert!(
            found
                .iter()
                .any(|s| (s[0] - 2000.0).abs() < 1.0 && s[1].abs() < 1e-9),
            "{found:?}"
        );
        let flat = axis(&outline(SHAPES[0], [1.0, 2.0], 9e-3, 3e-3, 0.7));
        assert!((flat[0] - 0.7f64.cos()).abs() < 1e-9 && (flat[1] - 0.7f64.sin()).abs() < 1e-9);
    }

    #[test]
    fn curves_that_were_cut_before_are_known_again() {
        // Round edges behind each other are cut alike once more before the map is made.
        let c = MakeOneAxis::cylinder(3.0, 10.0).solid().unwrap();
        let s = turned(&c.into_shape(), [0.0, 1.0, 0.0], 0.0);
        let mut look = Sweep::default();
        look.run(&s, TRAVEL).unwrap();
        let at = [3.0 * 0.2f64.cos(), 3.0 * 0.2f64.sin()];
        let fault = Fault::new(at, [true, true], "a test".into());
        let post = look
            .post(&fault, &[], &Limits::default(), u64::MAX)
            .unwrap();
        let mut again = Sweep::default();
        again
            .load(&with_posts(&s, std::slice::from_ref(&post)).unwrap())
            .unwrap();
        again.own_faces = again.faces.len() - post.faces();
        again.make_curves().unwrap();
        let bare = Curve {
            tb: 1.0,
            ..Curve::default()
        };
        look.curves.insert(0, bare.clone());
        look.cuts.insert(0, vec![0.0, 1.0]);
        again.curves.insert(0, bare);
        again.take_known(&look);
        again.take_cuts();
        assert_eq!(again.cuts.len(), again.curves.len());
        let known = again.cuts.iter().filter(|cuts| !cuts.is_empty()).count();
        assert_eq!(known, look.curves.len());
        assert!(known > 0 && known < again.curves.len());
    }

    #[test]
    fn a_search_that_has_done_its_work_gives_no_post() {
        let mut look = Sweep::default();
        look.run(&slanted_box(), TRAVEL).unwrap();
        let at = on_box([0.0, 0.0, 6.0], [0.0, 8.0, 6.0]);
        let fault = Fault::new(at, [false, true], "a test".into());
        let within = |until: u64| look.post(&fault, &[], &Limits::default(), until);
        assert!(within(u64::MAX).is_some());
        assert!(within(work::used() - 1).is_none());
    }

    #[test]
    fn places_that_lie_together_are_one_fault() {
        let at = |x: f64| Fault::new([x, 0.0], [false, true], String::new());
        // The last one brings the first two together.
        let all = gathered(vec![at(0.0), at(0.02), at(1.0), at(0.01)], 0.015);
        let mut sizes: Vec<usize> = all.iter().map(|f| f.points.len()).collect();
        sizes.sort_unstable();
        assert_eq!(sizes, [1, 3]);
    }

    #[test]
    fn what_is_wrong_at_the_side_of_a_post_is_no_part_of_the_place() {
        let level = Level {
            o: [0.0; 2],
            z: 0.0,
            slope: [0.0; 2],
        };
        let post = Post {
            outline: outline(SHAPES[1], [0.0; 2], 9e-3, 3e-3, 0.0),
            from: level,
            to: level,
            seen: [false, true],
            outside: 0.0,
            long: 9e-3,
            is_flat: false,
        };
        let wrong = |x: f64, y: f64| vec![Fault::new([x, y], [false, true], String::new())];
        let mut fault = Fault::new([0.0, 0.0], [false, true], String::new());
        fault.still(&post, wrong(0.0, 2.9e-3));
        assert_eq!(
            (fault.points.len(), fault.avoid.len(), fault.least),
            (1, 1, 0.0)
        );
        fault.still(&post, wrong(0.0, 5e-3));
        assert_eq!((fault.points.len(), fault.avoid.len()), (2, 1));
        assert!(fault.least > 9e-3);
    }

    #[test]
    fn a_flat_post_covers_what_no_sheet_goes_on_over_if_it_may() {
        let s = pyramid();
        let mut look = Sweep::default();
        let exact = look.run(&s, TRAVEL).unwrap();
        let fault = Fault::new([0.0, 0.0], [false, true], "a test".into());
        let with = |flat: Option<f64>| {
            let limits = Limits { flat };
            look.post(&fault, &[], &limits, u64::MAX)
        };
        assert!(with(None).is_none());
        assert!(with(Some(0.01)).is_none());
        let post = with(Some(0.05)).unwrap();
        assert!(post.is_flat && post.width() <= 0.05 && post.outside <= 0.05);
        let mut sweep = Sweep {
            options: Options {
                posts: vec![post],
                ..Options::default()
            },
            ..Sweep::default()
        };
        let result = sweep.run(&s, TRAVEL).unwrap();
        assert!(settle(&result).unwrap());
        assert!(
            differences(&sweep, &located(&sweep, &result).unwrap(), TRAVEL)
                .unwrap()
                .0
                .is_empty()
        );
        let more = signed_volume(&result).unwrap() - signed_volume(&exact).unwrap();
        assert!(more > 0.0 && more < 0.05f64.powi(3), "{more:e}");
    }

    #[test]
    fn a_sheet_goes_on_past_its_border_over_the_one_behind() {
        let all = Builder.make_compound();
        for (o, d) in [
            ([0.0; 3], [10.0, 8.0, 6.0]),
            ([3.0, 2.0, 10.0], [4.0, 3.0, 2.0]),
        ] {
            let b = MakeBox::from_pnt(&Pnt::new(o[0], o[1], o[2]), d[0], d[1], d[2]);
            let b = { b }.solid().unwrap();
            Builder.add(&all, &b).unwrap();
        }
        let s = turned(
            &turned(&all.into(), [1.0, 0.0, 0.0], 0.4),
            [0.0, 1.0, 0.0],
            0.3,
        );
        let at = on_box([3.0, 5.0, 12.0], [7.0, 5.0, 12.0]);
        let (post, _, more) = mended(&s, at, [false, true]);
        assert_eq!(post.seen, [false, true]);
        assert!(more > 0.0 && more < 1e-6, "{more:e}");
    }

    #[test]
    fn a_sheet_goes_on_past_a_round_outline() {
        let c = MakeOneAxis::cylinder(3.0, 10.0)
            .solid()
            .unwrap()
            .into_shape();
        let c = turned(&c, [0.0, 1.0, 0.0], 1.3);
        let (post, _, more) = mended(&c, [5.0, 3.0], [true, true]);
        assert_eq!(post.seen, [true, true]);
        assert!(more > 0.0 && more < 1e-3, "{more:e}");
    }
}
