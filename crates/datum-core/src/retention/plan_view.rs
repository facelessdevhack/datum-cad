//! A body seen along an axis: its material at one level across the axis, and where a circle round
//! a point runs in it. Lengths in mm, angles in rad.
//!
//! Material here is material of the real part: a point of the collision mesh that lies farther from
//! every triangle than the real surface may. A hair beside the surface is not seen.
//!
//! An outline can also be the material that is there at every level of a stretch at once
//! ([`Solid::over`]): the outline of one of them without all that a piece of surface between the
//! first and the last level lies over.

use crate::assembly::Transform;
use crate::collide::MeshInstance;
use crate::geom::BBox;
use std::cell::OnceCell;
use std::cmp::Ordering;
use std::f64::consts::TAU;

pub(super) type Point = [f64; 2];
/// Angles `from..to` (rad); `to` may lie past a full turn.
pub(super) type Arc = (f64, f64);

/// Steps of a millimetre in which the corners of a part are read: how a part came to where it stands
/// leaves a smaller error.
const STEPS: f64 = 1e9;
/// Two levels nearer than this (mm) are one, and a triangle no taller is level.
const LEVEL_MM: f64 = 1e-6;
/// The rows an outline is sorted into: a point asks only those beside it.
const ROWS: usize = 64;
/// The most points of an outline [`Outline::marks`] gives, and how far apart (mm) they are at least.
const MARKS: usize = 160;
const STRIDE: usize = 13;
const MARK_MM: f64 = 0.4;
/// From how many places of an outline its middle is looked for ([`Outline::cores`]), how often one
/// is looked for, and how many are kept.
const CORES_FROM: usize = 32;
const CORE_LOOKS: usize = 12;
const CORES: usize = 10;
/// A solid with more heights than this is cut at each level by itself ([`Solid::same_as`]).
const BENDS: usize = 256;
/// A wall leaning by less than this (rad) stands upright.
const UPRIGHT: f64 = 1e-7;
/// A piece of surface that is no wider than this (mm) seen along the axis is a line.
const LINE_MM: f64 = 1e-6;

/// One triangle of a mesh in the frame of the axis (`z` along it), how far (mm) the real surface
/// may lie from it across the axis (`off`) and along it (`tall`).
pub(super) struct Facet {
    pub at: [[f64; 3]; 3],
    pub off: f64,
    pub tall: f64,
}

/// `v` on whole [`STEPS`].
pub(super) fn steady(v: f64) -> f64 {
    (v * STEPS).round() / STEPS
}

/// From where to where a triangle reaches along the axis.
fn heights(at: &[[f64; 3]; 3]) -> (f64, f64) {
    let z = at.map(|p| p[2]);
    (z[0].min(z[1]).min(z[2]), z[0].max(z[1]).max(z[2]))
}

/// The room a part takes in the frame of the axis.
#[derive(Clone, Copy, Debug)]
pub(super) struct Extent {
    /// From where to where it reaches along the axis.
    pub span: (f64, f64),
    /// How far (mm) from the axis it begins (at least) and ends.
    pub radii: (f64, f64),
    /// Its box across the axis.
    pub plan: Bounds,
}

impl Extent {
    /// Of the world box `b`, in the frame `to` maps the world to: not less than what is in it takes.
    pub(super) fn of(b: &BBox, to: &Transform) -> Extent {
        let mut span = (f64::INFINITY, f64::NEG_INFINITY);
        let mut plan = Bounds::NONE;
        for k in 0..8 {
            let side = |i: usize| if k >> i & 1 == 0 { b.min[i] } else { b.max[i] };
            let p = to.apply([side(0), side(1), side(2)]);
            span = (span.0.min(p[2]), span.1.max(p[2]));
            plan.add([p[0], p[1]]);
        }
        let (Bounds(lo, hi), i) = (plan, [0, 1]);
        let near = i.map(|i| lo[i].max(-hi[i]).max(0.0));
        let far = i.map(|i| hi[i].max(-lo[i]));
        Extent {
            span,
            radii: (near[0].hypot(near[1]), far[0].hypot(far[1])),
            plan,
        }
    }
}

/// A part in the frame of the axis.
pub(super) struct Solid {
    pub member: usize,
    pub mesh: MeshInstance,
    to: Transform,
    pub extent: Extent,
    /// The levels of its faces across the axis, sorted.
    pub levels: Vec<f64>,
    /// The heights of its corners, sorted, and whether all its walls between two of them stand
    /// upright. Empty where they are too many.
    bends: Vec<f64>,
    upright: Vec<bool>,
    /// The farthest (mm) a facet stands for beyond itself.
    beyond: f64,
}

impl Solid {
    /// The part `member` with the mesh `mesh`, in the frame `to` maps the world to.
    pub(super) fn read(member: usize, mesh: &MeshInstance, to: &Transform) -> Solid {
        let mut span = (f64::INFINITY, f64::NEG_INFINITY);
        let mut far = 0.0_f64;
        let mut plan = Bounds::NONE;
        let corners: Vec<[f64; 3]> = mesh.corners(to).map(|p| p.map(steady)).collect();
        for p in &corners {
            span = (span.0.min(p[2]), span.1.max(p[2]));
            far = far.max(p[0].powi(2) + p[1].powi(2));
            plan.add([p[0], p[1]]);
        }
        let near = mesh.near_axis(to, |at| {
            let [p, q, r] = at.map(|p| [p[0], p[1]]);
            from_axis(p, q, r)
        });
        let faces = mesh.faces().iter();
        let faces = faces.map(|t| t.map(|k| corners[k as usize]));
        let level = |at: &[[f64; 3]; 3]| {
            let (lo, hi) = heights(at);
            (hi - lo <= LEVEL_MM).then_some(0.5 * (lo + hi))
        };
        let mut levels: Vec<f64> = faces.clone().filter_map(|at| level(&at)).collect();
        levels.sort_by(f64::total_cmp);
        levels.dedup_by(|b, a| *b - *a <= 1e-4);
        let (bends, upright) = upright(faces);
        let beyond = mesh.mesh.farthest_reach() + LEVEL_MM;
        Solid {
            member,
            mesh: mesh.clone(),
            to: *to,
            extent: Extent {
                span,
                radii: ((near - beyond).max(0.0), far.sqrt()),
                plan,
            },
            levels,
            bends,
            upright,
            beyond,
        }
    }

    /// Its triangles that stand for some surface at a level of `from..=to`.
    pub(super) fn facets(&self, (from, to): (f64, f64)) -> impl Iterator<Item = Facet> + '_ {
        let there = (from - self.beyond, to + self.beyond);
        let facet = move |(t, at): (u32, [[f64; 3]; 3])| {
            let (mesh, at) = (&self.mesh.mesh, at.map(|p| p.map(steady)));
            let (lo, hi) = heights(&at);
            let off = mesh.reach(t);
            // (A level face ends a little beside its triangles, but at their height.)
            let tall = if hi - lo <= LEVEL_MM {
                mesh.off_the_plane(t) + LEVEL_MM
            } else {
                off
            };
            (lo - tall <= to && from <= hi + tall).then_some(Facet { at, off, tall })
        };
        let all = self.mesh.between(&self.to, there);
        all.into_iter().filter_map(facet)
    }

    /// A level with the same outline as the level `u`: the middle between two heights where all
    /// walls stand upright.
    pub(super) fn same_as(&self, u: f64) -> f64 {
        let next = self.bends.partition_point(|b| *b <= u);
        let ends = next
            .checked_sub(1)
            .and_then(|k| Some((*self.bends.get(k)?, *self.bends.get(next)?)));
        match ends {
            Some((lo, hi))
                if self.upright[next - 1] && u - lo > self.beyond && hi - u > self.beyond =>
            {
                0.5 * (lo + hi)
            }
            _ => u,
        }
    }

    /// Levels with the same material as `from..=to` all along: one level where all walls between
    /// them stand upright.
    pub(super) fn same_over(&self, (from, to): (f64, f64)) -> (f64, f64) {
        let (a, b) = (self.same_as(from), self.same_as(to));
        if a == b {
            (a, b)
        } else {
            (from, to)
        }
    }

    /// The material it has at every level of `from..=to`, read up to `keep` mm from the axis; `None`
    /// where there is none. One level: its outline there.
    pub(super) fn over(&self, (from, to): (f64, f64), keep: f64) -> Option<Outline> {
        if from < self.extent.span.0 || to > self.extent.span.1 {
            return None;
        }
        let u = 0.5 * (from + to);
        let mut roofs: Vec<Vec<Point>> = Vec::new();
        let mut all: Vec<Wall> = Vec::new();
        for f in self.facets((from, to)) {
            if from == to {
                all.extend(wall(&f, u));
            } else {
                roofs.extend(walls_over(&f, (from, u, to), &mut all));
            }
        }
        // (In an order of their own: not that of the mesh, which hangs on how the part came here.)
        all.sort_by(|p, q| {
            let order = |w: &Wall| [w.a[0], w.a[1], w.b[0], w.b[1]];
            let ways = order(p).into_iter().zip(order(q));
            ways.fold(Ordering::Equal, |so, (x, y)| so.then(x.total_cmp(&y)))
        });
        let mut walls = Vec::new();
        let mut beyond: Vec<Cut> = Vec::new();
        let mut reach = 0.0_f64;
        for w in all {
            if from_stretch([0.0; 2], w.a, w.b) - w.off <= keep {
                let far = w.a[0].hypot(w.a[1]).max(w.b[0].hypot(w.b[1]));
                reach = reach.max(far.min(keep));
                walls.push(w);
            } else {
                beyond.extend(w.cut);
            }
        }
        if walls.iter().all(|w| w.cut.is_none()) && beyond.is_empty() {
            return None;
        }
        // (A part that goes on beyond may be material all over what is read.)
        if !beyond.is_empty() {
            reach = keep;
        }
        let mut plan = Bounds::NONE;
        for (a, b) in walls.iter().filter_map(|w| w.cut).chain(beyond.clone()) {
            plan.add(a);
            plan.add(b);
        }
        let mut out = Outline {
            rows: vec![Row::default(); ROWS],
            marks: marks(&walls),
            cores: OnceCell::new(),
            plan,
            walls,
            roofs,
            reach,
            keep,
        };
        for (k, roof) in out.roofs.iter().enumerate() {
            let ys = roof.iter().map(|p| p[1]);
            let (lo, hi) = ys.fold((f64::INFINITY, f64::NEG_INFINITY), |e, y| {
                (e.0.min(y), e.1.max(y))
            });
            if hi >= -keep && lo <= keep {
                for r in out.row(lo)..=out.row(hi) {
                    out.rows[r].roofs.push(k as u32);
                }
            }
        }
        for (k, w) in out.walls.iter().enumerate() {
            let (lo, hi) = (w.a[1].min(w.b[1]) - w.off, w.a[1].max(w.b[1]) + w.off);
            for r in out.row(lo)..=out.row(hi) {
                out.rows[r].walls.push(k as u32);
            }
        }
        for cut in out.walls.iter().filter_map(|w| w.cut).chain(beyond) {
            let (lo, hi) = (cut.0[1].min(cut.1[1]), cut.0[1].max(cut.1[1]));
            if hi >= -keep && lo <= keep {
                for r in out.row(lo)..=out.row(hi) {
                    out.rows[r].cuts.push(cut);
                }
            }
        }
        Some(out)
    }
}

/// A box across the axis: its lowest and its highest corner.
#[derive(Clone, Copy, Debug)]
pub(super) struct Bounds(Point, Point);

impl Bounds {
    const NONE: Bounds = Bounds([f64::INFINITY; 2], [f64::NEG_INFINITY; 2]);

    fn add(&mut self, p: Point) {
        self.0 = [self.0[0].min(p[0]), self.0[1].min(p[1])];
        self.1 = [self.1[0].max(p[0]), self.1[1].max(p[1])];
    }

    /// The box round this one turned by `turn` and moved by `aside`.
    pub(super) fn moved(&self, turn: f64, aside: Point) -> Bounds {
        let (s, c) = turn.sin_cos();
        let mut out = Bounds::NONE;
        for (x, y) in [
            (self.0[0], self.0[1]),
            (self.1[0], self.0[1]),
            (self.1[0], self.1[1]),
            (self.0[0], self.1[1]),
        ] {
            out.add([x * c - y * s + aside[0], x * s + y * c + aside[1]]);
        }
        out
    }

    /// How wide it is at most along its sides.
    pub(super) fn wide(&self) -> f64 {
        (self.1[0] - self.0[0]).max(self.1[1] - self.0[1])
    }

    /// No point of both has more than this (mm) of both round it; 0 or less where they are apart.
    pub(super) fn common(&self, other: &Bounds) -> f64 {
        let wide = |i: usize| self.1[i].min(other.1[i]) - self.0[i].max(other.0[i]);
        0.5 * wide(0).min(wide(1))
    }

    /// The middle of what both have in common, or of the way between them.
    pub(super) fn middle(&self, other: &Bounds) -> Point {
        [0, 1].map(|i| 0.5 * (self.0[i].max(other.0[i]) + self.1[i].min(other.1[i])))
    }

    fn holds(&self, p: Point) -> bool {
        (0..2).all(|i| self.0[i] <= p[i] && p[i] <= self.1[i])
    }
}

/// How far (mm) from the axis the triangle `p`, `q`, `r` begins.
pub(super) fn from_axis(p: Point, q: Point, r: Point) -> f64 {
    let left = |a: Point, b: Point| a[0] * b[1] - a[1] * b[0];
    let sides = [left(p, q), left(q, r), left(r, p)];
    if sides.iter().all(|s| *s > 0.0) || sides.iter().all(|s| *s < 0.0) {
        return 0.0;
    }
    let near = [(p, q), (q, r), (r, p)].map(|(a, b)| from_stretch([0.0; 2], a, b));
    near[0].min(near[1]).min(near[2])
}

/// The heights of the corners of `facets`, sorted, and whether every facet between two of them stands
/// upright; empty where there are more than [`BENDS`].
fn upright(facets: impl Iterator<Item = [[f64; 3]; 3]> + Clone) -> (Vec<f64>, Vec<bool>) {
    let mut bends: Vec<f64> = Vec::new();
    for p in facets.clone().flatten() {
        let k = bends.partition_point(|b| *b < p[2] - LEVEL_MM);
        if bends.get(k).is_none_or(|b| *b > p[2] + LEVEL_MM) {
            if bends.len() == BENDS {
                return (Vec::new(), Vec::new());
            }
            bends.insert(k, p[2]);
        }
    }
    // (How many slanted facets begin and end at each height.)
    let mut slanted = vec![0i64; bends.len()];
    for at in facets {
        let (lo, hi) = heights(&at);
        let [p, q, r] = at;
        let (e, g) = (minus(q, p), minus(r, p));
        let n = [
            e[1] * g[2] - e[2] * g[1],
            e[2] * g[0] - e[0] * g[2],
            e[0] * g[1] - e[1] * g[0],
        ];
        if hi - lo > LEVEL_MM && n[2].abs() > UPRIGHT * n[0].hypot(n[1]) {
            let at = |z: f64| bends.partition_point(|b| *b < z - LEVEL_MM);
            slanted[at(lo)] += 1;
            slanted[at(hi)] -= 1;
        }
    }
    let upright = slanted
        .iter()
        .scan(0, |open, n| {
            *open += n;
            Some(*open == 0)
        })
        .collect();
    (bends, upright)
}

/// A piece of a part's surface at one level: within `off` (mm) of the stretch `a..b`. `cut`: where
/// it crosses the level itself.
#[derive(PartialEq)]
struct Wall {
    a: Point,
    b: Point,
    off: f64,
    cut: Option<Cut>,
}

/// From where to where a piece of surface crosses a level, the material on the left.
type Cut = (Point, Point);

/// The surface near the level `u` that `f` stands for.
fn wall(f: &Facet, u: f64) -> Option<Wall> {
    let flat = |p: [f64; 3]| [p[0], p[1]];
    // Where the edge `p..q` crosses the level `z`: the same point from either of its triangles.
    let crossing = |p: [f64; 3], q: [f64; 3], z: f64| -> Point {
        let (p, q) = if (p[2], p[0], p[1]) <= (q[2], q[0], q[1]) {
            (p, q)
        } else {
            (q, p)
        };
        let t = (z - p[2]) / (q[2] - p[2]);
        [p[0] + t * (q[0] - p[0]), p[1] + t * (q[1] - p[1])]
    };
    let [p, q, r] = f.at;
    let edges = [(p, q), (q, r), (r, p)];
    let above = |p: [f64; 3]| p[2] >= u;
    let ends: Vec<Point> = edges
        .iter()
        .filter(|(p, q)| above(*p) != above(*q))
        .map(|&(p, q)| crossing(p, q, u))
        .collect();
    // The part of the triangle within `tall` of the level.
    let (lo, hi) = (u - f.tall, u + f.tall);
    let mut near: Vec<Point> =
        f.at.iter()
            .filter(|p| (lo..=hi).contains(&p[2]))
            .map(|p| flat(*p))
            .collect();
    for z in [lo, hi] {
        let through = |(p, q): &&([f64; 3], [f64; 3])| (p[2] < z) != (q[2] < z);
        near.extend(
            edges
                .iter()
                .filter(through)
                .map(|&(p, q)| crossing(p, q, z)),
        );
    }
    let mut ends_of = (*near.first()?, *near.first()?);
    let mut far = 0.0;
    for (i, a) in near.iter().enumerate() {
        for b in &near[i + 1..] {
            let d = (a[0] - b[0]).hypot(a[1] - b[1]);
            if d > far {
                (far, ends_of) = (d, (*a, *b));
            }
        }
    }
    let (a, b) = ends_of;
    let wide = near
        .iter()
        .map(|&c| from_stretch(c, a, b))
        .fold(0.0, f64::max);
    let cut = if let [from, to] = ends[..] {
        // The outward normal's part across the axis; the material lies on the left of `from..to`.
        let (e, g) = (minus(q, p), minus(r, p));
        let n = [e[1] * g[2] - e[2] * g[1], e[2] * g[0] - e[0] * g[2]];
        let along = (to[0] - from[0]) * -n[1] + (to[1] - from[1]) * n[0];
        Some(if along >= 0.0 { (from, to) } else { (to, from) })
    } else {
        None
    };
    Some(Wall {
        a,
        b,
        off: f.off + wide,
        cut,
    })
}

fn minus(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}

/// What the surface `f` stands for lies over between the levels `from` and `to`, seen along the axis:
/// its rim goes to `out`, with where it crosses the level `u`; and the piece itself, unless it is a line.
fn walls_over(
    f: &Facet,
    (from, u, to): (f64, f64, f64),
    out: &mut Vec<Wall>,
) -> Option<Vec<Point>> {
    // The triangle between the two levels, corner by corner.
    let mut rim = f.at.to_vec();
    for (level, side) in [(from - f.tall, 1.0), (to + f.tall, -1.0)] {
        let above = |p: &[f64; 3]| (p[2] - level) * side;
        let mut left = Vec::with_capacity(rim.len() + 1);
        for (k, p) in rim.iter().enumerate() {
            let q = &rim[(k + 1) % rim.len()];
            let (a, b) = (above(p), above(q));
            if a >= 0.0 {
                left.push(*p);
            }
            if (a > 0.0 && b < 0.0) || (a < 0.0 && b > 0.0) {
                let t = a / (a - b);
                left.push(std::array::from_fn(|i| p[i] + t * (q[i] - p[i])));
            }
        }
        rim = left;
    }
    let rim: Vec<Point> = rim.iter().map(|p| [p[0], p[1]]).collect();
    let cut = wall(f, u).and_then(|w| w.cut);
    out.extend(cut.map(|(a, b)| Wall {
        a,
        b,
        off: f.off,
        cut,
    }));
    let next = |k: usize| rim[(k + 1) % rim.len()];
    let line = |a: Point, b: Point, off: f64| Wall {
        a,
        b,
        off,
        cut: None,
    };
    // Its longest side, and how far the rest lies from it.
    let long = |k: &usize| (rim[*k][0] - next(*k)[0]).hypot(rim[*k][1] - next(*k)[1]);
    let longest = (0..rim.len()).max_by(|a, b| long(a).total_cmp(&long(b)))?;
    let (a, b) = (rim[longest], next(longest));
    let wide = rim.iter().map(|p| from_stretch(*p, a, b));
    let wide = wide.fold(0.0, f64::max);
    if wide <= LINE_MM {
        out.push(line(a, b, f.off + wide));
        return None;
    }
    out.extend((0..rim.len()).map(|k| line(rim[k], next(k), f.off)));
    Some(rim)
}

/// Whether `p` lies in the convex `piece`, or on its rim.
fn under(piece: &[Point], p: Point) -> bool {
    let (mut left, mut right) = (false, false);
    for (k, a) in piece.iter().enumerate() {
        let b = piece[(k + 1) % piece.len()];
        let side = (b[0] - a[0]) * (p[1] - a[1]) - (p[0] - a[0]) * (b[1] - a[1]);
        left |= side > 0.0;
        right |= side < 0.0;
    }
    !(left && right)
}

/// The distance of `p` from the stretch `a..b`.
fn from_stretch(p: Point, a: Point, b: Point) -> f64 {
    square_from_stretch(p, a, b).sqrt()
}

fn square_from_stretch(p: Point, a: Point, b: Point) -> f64 {
    let (d, e) = ([b[0] - a[0], b[1] - a[1]], [p[0] - a[0], p[1] - a[1]]);
    let len = d[0] * d[0] + d[1] * d[1];
    let t = if len > 0.0 {
        ((e[0] * d[0] + e[1] * d[1]) / len).clamp(0.0, 1.0)
    } else {
        0.0
    };
    (e[0] - t * d[0]).powi(2) + (e[1] - t * d[1]).powi(2)
}

/// The pieces of an outline that reach into one row of it. (A cut farther out than is read is here
/// too: it says on which side of it a point lies.)
#[derive(Clone, Default)]
struct Row {
    walls: Vec<u32>,
    cuts: Vec<Cut>,
    roofs: Vec<u32>,
}

/// The material of a part at one level, or at each of several at once.
pub(super) struct Outline {
    walls: Vec<Wall>,
    /// What pieces of surface between those levels lie over: no material all along.
    roofs: Vec<Vec<Point>>,
    rows: Vec<Row>,
    /// Points on its surface, all round it.
    pub marks: Vec<Point>,
    cores: OnceCell<Vec<(f64, Point)>>,
    /// The box round it.
    pub plan: Bounds,
    /// How far it reaches from the axis, and how far out it is read.
    pub reach: f64,
    keep: f64,
}

/// (The rest of it is made of these.)
impl PartialEq for Outline {
    fn eq(&self, other: &Outline) -> bool {
        self.keep == other.keep && self.walls == other.walls && self.roofs == other.roofs
    }
}

impl Outline {
    /// The longest straight piece of it that comes within so much (mm) of that box: how long it is (mm), and where it
    /// points (rad).
    pub(super) fn longest(&self, by: &Bounds, near: f64) -> Option<(f64, f64)> {
        let cuts = self.walls.iter().filter_map(|wall| wall.cut);
        let cuts = cuts.filter(|&(a, b)| {
            let mut of = Bounds::NONE;
            of.add(a);
            of.add(b);
            of.common(by) > -0.5 * near
        });
        let cuts = cuts.map(|(a, b)| [b[0] - a[0], b[1] - a[1]]);
        let cuts = cuts.map(|[x, y]| (x.hypot(y), y.atan2(x)));
        cuts.max_by(|a, b| a.0.total_cmp(&b.0))
    }

    /// How many pieces of surface it is made of: what [`Self::arcs`] costs.
    pub(super) fn size(&self) -> usize {
        self.walls.len()
    }

    /// About how many of them [`Self::depth`] looks at.
    pub(super) fn few(&self) -> usize {
        8 + self.walls.len() / 32
    }

    fn row(&self, y: f64) -> usize {
        let at = (y + self.keep) / (2.0 * self.keep) * ROWS as f64;
        at.clamp(0.0, ROWS as f64 - 1.0) as usize
    }

    /// How far (mm) at least there is material round `p`; 0 or less where none is shown.
    pub(super) fn depth(&self, p: Point) -> f64 {
        // (What is not read lies farther out.)
        let mut near = self.keep - p[0].hypot(p[1]);
        if near <= 0.0 {
            return near;
        }
        let own = self.row(p[1]);
        let high = 2.0 * self.keep / ROWS as f64;
        let from = |r: usize| r as f64 * high - self.keep;
        let look = |r: usize, near: &mut f64| {
            for &k in &self.rows[r].walls {
                let w = &self.walls[k as usize];
                // (Without a root where the wall is farther than the nearest one so far.)
                let far = square_from_stretch(p, w.a, w.b);
                if *near + w.off < 0.0 || far < (*near + w.off).powi(2) {
                    *near = near.min(far.sqrt() - w.off);
                }
            }
        };
        look(own, &mut near);
        for r in (0..own).rev() {
            if p[1] - from(r + 1) > near.max(0.0) {
                break;
            }
            look(r, &mut near);
        }
        for r in own + 1..ROWS {
            if from(r) - p[1] > near.max(0.0) {
                break;
            }
            look(r, &mut near);
        }
        if self.holds(p) {
            near
        } else {
            -near.abs()
        }
    }

    /// Points in the middle of it, the deepest first, each with how much (mm) there is round it and as
    /// far from the others.
    pub(super) fn cores(&self) -> &[(f64, Point)] {
        self.cores.get_or_init(|| {
            let cuts: Vec<Cut> = self.walls.iter().filter_map(|w| w.cut).collect();
            let long = |&(a, b): &Cut| (a[0] - b[0]).hypot(a[1] - b[1]);
            let step = cuts.iter().map(long).sum::<f64>() / CORES_FROM as f64;
            let mut found = Vec::new();
            let mut left = 0.5 * step;
            for cut in cuts.iter().filter(|c| long(c) > 0.0) {
                let (len, (a, b)) = (long(cut), *cut);
                let along = [(b[0] - a[0]) / len, (b[1] - a[1]) / len];
                while left < len {
                    let from = [a[0] + left * along[0], a[1] + left * along[1]];
                    found.extend(self.inward(from, [-along[1], along[0]]));
                    left += step;
                }
                left -= len;
            }
            found.sort_by(|p, q| q.0.total_cmp(&p.0));
            spread(&found, CORES)
        })
    }

    /// The farthest point from `from` along `way` that is as deep in the outline as it is far.
    fn inward(&self, from: Point, way: Point) -> Option<(f64, Point)> {
        let (mut good, mut bad) = (0.0, f64::INFINITY);
        let mut best = None;
        let mut far = 0.25;
        for _ in 0..CORE_LOOKS {
            let p = [from[0] + far * way[0], from[1] + far * way[1]];
            let deep = self.depth(p);
            if deep > best.map_or(0.0, |b: (f64, Point)| b.0) {
                best = Some((deep, p));
            }
            if deep > 0.8 * far {
                good = far;
            } else {
                bad = far;
            }
            far = if bad.is_finite() {
                0.5 * (good + bad)
            } else {
                2.0 * far
            };
        }
        best
    }

    /// Whether `p` lies in it, on the mesh.
    pub(super) fn holds(&self, p: Point) -> bool {
        if !self.plan.holds(p) {
            return false;
        }
        let row = &self.rows[self.row(p[1])];
        let cuts = row.cuts.iter().map(|c| times_round(*c, p));
        cuts.sum::<i64>() > 0 && !row.roofs.iter().any(|&k| under(&self.roofs[k as usize], p))
    }

    /// The arcs of the circle of radius `r` round `centre` on which there is material for `margin`
    /// mm round every point.
    pub(super) fn arcs(&self, centre: Point, r: f64, margin: f64) -> Vec<Arc> {
        let mut shut: Vec<Arc> = Vec::new();
        // (Farther out than it is read nothing is known.)
        let (off, known) = (centre[0].hypot(centre[1]), self.keep - margin);
        if off + r > known {
            if (off - r).abs() >= known {
                return Vec::new();
            }
            let half = ((known * known - off * off - r * r) / (2.0 * off * r)).acos();
            let from = (centre[1].atan2(centre[0]) - half).rem_euclid(TAU);
            shut.push((from, (from + 2.0 * half).min(TAU)));
            shut.extend((from + 2.0 * half > TAU).then_some((0.0, from + 2.0 * half - TAU)));
        }
        for w in &self.walls {
            let from = |p: Point| [p[0] - centre[0], p[1] - centre[1]];
            near_stretch(from(w.a), from(w.b), w.off + margin, r, &mut shut);
        }
        shut.sort_by(|p, q| p.0.total_cmp(&q.0));
        let mut open: Vec<Arc> = Vec::new();
        let mut at = 0.0;
        for (a, b) in shut {
            if a > at {
                open.push((at, a));
            }
            at = b.max(at);
        }
        if at < TAU {
            open.push((at, TAU));
        }
        // (The arc over the start of the circle is one.)
        if let [first, .., last] = open[..] {
            if first.0 == 0.0 && last.1 == TAU {
                open.pop();
                open[0] = (last.0, TAU + first.1);
            }
        }
        open.retain(|&(a, b)| {
            let (s, c) = (0.5 * (a + b)).sin_cos();
            self.holds([centre[0] + r * c, centre[1] + r * s])
        });
        open
    }
}

/// Up to `most` of the `points` (the deepest first), each as far from the others as it is deep.
pub(super) fn spread(points: &[(f64, Point)], most: usize) -> Vec<(f64, Point)> {
    let mut out: Vec<(f64, Point)> = Vec::new();
    for &(deep, p) in points {
        let apart = |q: &(f64, Point)| (q.1[0] - p[0]).hypot(q.1[1] - p[1]) > deep;
        if out.iter().all(apart) {
            out.push((deep, p));
        }
        if out.len() == most {
            break;
        }
    }
    out
}

/// Points all along the outline that `walls` are.
fn marks(walls: &[Wall]) -> Vec<Point> {
    let cuts: Vec<Cut> = walls.iter().filter_map(|w| w.cut).collect();
    let long = |&(a, b): &Cut| (a[0] - b[0]).hypot(a[1] - b[1]);
    let step = (cuts.iter().map(long).sum::<f64>() / MARKS as f64).max(MARK_MM);
    let mut out = Vec::new();
    let mut left = 0.0;
    for cut in &cuts {
        let (a, b) = *cut;
        let len = long(cut);
        // (The corners of a plain outline are its ends.)
        if len > step {
            out.push(a);
            out.push(b);
        }
        while left < len {
            let t = left / len;
            out.push([a[0] + t * (b[0] - a[0]), a[1] + t * (b[1] - a[1])]);
            left += step;
        }
        left -= len;
    }
    // (Not one side after the other: a few of them show most.)
    let n = out.len();
    (0..STRIDE)
        .flat_map(|k| (k..n).step_by(STRIDE).map(|i| out[i]).collect::<Vec<_>>())
        .collect()
}

/// What a piece of surface adds to the number of times all of it goes round `p`.
fn times_round((a, b): Cut, p: Point) -> i64 {
    if (a[1] <= p[1]) == (b[1] <= p[1]) {
        return 0;
    }
    let left = (b[0] - a[0]) * (p[1] - a[1]) - (p[0] - a[0]) * (b[1] - a[1]);
    match (a[1] <= p[1], left > 0.0) {
        (true, true) => 1,
        (false, false) => -1,
        _ => 0,
    }
}

/// Adds to `out` where the circle of radius `r` round the origin runs within `near` of `a..b`.
fn near_stretch(a: Point, b: Point, near: f64, r: f64, out: &mut Vec<Arc>) {
    let (ra, rb) = (a[0].hypot(a[1]), b[0].hypot(b[1]));
    if r > ra.max(rb) + near || r < from_stretch([0.0, 0.0], a, b) - near {
        return;
    }
    // Where the circle may come within `near` or leave it: circles round both ends, a line on
    // either side.
    let mut ends: [f64; 8] = [0.0; 8];
    let mut n = 0;
    let mut meet = |towards: f64, cos: f64| {
        if cos.abs() <= 1.0 {
            for side in [cos.acos(), -cos.acos()] {
                ends[n] = (towards + side).rem_euclid(TAU);
                n += 1;
            }
        }
    };
    for (p, rp) in [(a, ra), (b, rb)] {
        if rp > 0.0 && r > 0.0 {
            let cos = (r * r + rp * rp - near * near) / (2.0 * r * rp);
            meet(p[1].atan2(p[0]), cos);
        }
    }
    let len = (b[0] - a[0]).hypot(b[1] - a[1]);
    if len > 0.0 && r > 0.0 {
        let normal = [(a[1] - b[1]) / len, (b[0] - a[0]) / len];
        let from = normal[0] * a[0] + normal[1] * a[1];
        for side in [near, -near] {
            meet(normal[1].atan2(normal[0]), (from + side) / r);
        }
    }
    let ends = &mut ends[..n];
    ends.sort_by(f64::total_cmp);
    let within = |angle: f64| {
        let (s, c) = angle.sin_cos();
        from_stretch([r * c, r * s], a, b) <= near
    };
    let Some((&first, &last)) = ends.first().zip(ends.last()) else {
        if within(0.0) {
            out.push((0.0, TAU));
        }
        return;
    };
    for w in ends.windows(2) {
        if within(0.5 * (w[0] + w[1])) {
            out.push((w[0], w[1]));
        }
    }
    if within(0.5 * (last + first + TAU)) {
        out.push((last, TAU));
        out.push((0.0, first));
    }
}
