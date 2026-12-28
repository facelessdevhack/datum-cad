//! A body seen along an axis: its material at one level across the axis, and where a circle round
//! a point runs in it.
//!
//! Read from the collision mesh of each part, whose distance from the real surface is known for
//! every triangle: a point farther than that from every triangle lies in the real part where it
//! lies in the mesh. So what is called material here is the real part's; a hair of it beside the
//! surface is not seen.

use crate::assembly::Transform;
use crate::collide::MeshInstance;
use std::f64::consts::TAU;

pub(super) type Point = [f64; 2];
/// Angles `from..to` (rad); `to` may lie past a full turn.
pub(super) type Arc = (f64, f64);

/// Two levels nearer than this (mm) are one, and a triangle no taller is level.
const LEVEL_MM: f64 = 1e-6;
/// The most points of an outline [`Outline::marks`] gives, and how far apart (mm) they are at least.
const MARKS: usize = 160;
const MARK_MM: f64 = 0.4;

/// One triangle of a mesh in the frame of the axis (`z` along it), how far (mm) the real surface
/// may lie from it across the axis (`off`) and along it (`tall`).
struct Facet {
    at: [[f64; 3]; 3],
    off: f64,
    tall: f64,
    span: (f64, f64),
}

/// A part in the frame of the axis.
pub(super) struct Solid {
    pub member: usize,
    facets: Vec<Facet>,
    /// From where to where it reaches along the axis.
    pub span: (f64, f64),
    /// The levels of its faces across the axis, sorted.
    pub levels: Vec<f64>,
}

impl Solid {
    /// The part `member` with the mesh `mesh`, in the frame `to` maps the world to.
    pub(super) fn read(member: usize, mesh: &MeshInstance, to: &Transform) -> Solid {
        let mut levels = Vec::new();
        let facet = |(t, at): (usize, [[f64; 3]; 3])| {
            let z = at.map(|p| p[2]);
            let span = (z[0].min(z[1]).min(z[2]), z[0].max(z[1]).max(z[2]));
            let t = t as u32;
            let off = mesh.mesh.reach(t);
            let level = span.1 - span.0 <= LEVEL_MM;
            if level {
                levels.push(0.5 * (span.0 + span.1));
            }
            // (A level face ends a little beside its triangles, but at their height.)
            let tall = if level {
                mesh.mesh.off_the_plane(t) + LEVEL_MM
            } else {
                off
            };
            Facet {
                at,
                off,
                tall,
                span,
            }
        };
        let facets: Vec<Facet> = mesh
            .triangles(to)
            .into_iter()
            .enumerate()
            .map(facet)
            .collect();
        let span = facets
            .iter()
            .fold((f64::INFINITY, f64::NEG_INFINITY), |s, f| {
                (s.0.min(f.span.0), s.1.max(f.span.1))
            });
        levels.sort_by(f64::total_cmp);
        levels.dedup_by(|b, a| *b - *a <= 1e-4);
        Solid {
            member,
            facets,
            span,
            levels,
        }
    }

    /// Its outline at the level `u`; `None` where it has none.
    pub(super) fn at(&self, u: f64) -> Option<Outline> {
        if u < self.span.0 || u > self.span.1 {
            return None;
        }
        let near = |f: &&Facet| f.span.0 - f.tall <= u && u <= f.span.1 + f.tall;
        let walls: Vec<Wall> = self
            .facets
            .iter()
            .filter(near)
            .filter_map(|f| wall(f, u))
            .collect();
        if !walls.iter().any(|w| w.cut.is_some()) {
            return None;
        }
        let reach = walls
            .iter()
            .map(|w| w.a[0].hypot(w.a[1]).max(w.b[0].hypot(w.b[1])));
        let reach = reach.fold(0.0, f64::max);
        let mut out = Outline {
            walls,
            marks: Vec::new(),
            reach,
        };
        out.marks = out.marked();
        Some(out)
    }
}

/// A piece of a part's surface at one level: within `off` (mm) of the stretch `a..b`. `cut`: where
/// it crosses the level itself, the material on the left.
struct Wall {
    a: Point,
    b: Point,
    off: f64,
    cut: Option<(Point, Point)>,
}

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

/// The material of a part at one level.
pub(super) struct Outline {
    walls: Vec<Wall>,
    /// Points on its surface, all round it.
    pub marks: Vec<Point>,
    /// How far it reaches from the axis.
    pub reach: f64,
}

impl Outline {
    /// How many pieces of surface it is made of: what a question costs.
    pub(super) fn size(&self) -> usize {
        self.walls.len()
    }

    /// How far (mm) at least there is material round `p`; 0 or less where none is shown.
    pub(super) fn depth(&self, p: Point) -> f64 {
        let (mut near, mut round) = (f64::INFINITY, 0i64);
        for w in &self.walls {
            // (Without a root where the wall is farther than the nearest one so far.)
            let far = square_from_stretch(p, w.a, w.b);
            if far < (near + w.off).powi(2) || near + w.off < 0.0 {
                near = near.min(far.sqrt() - w.off);
            }
            round += w.turn(p);
        }
        if round > 0 {
            near
        } else {
            -near.abs()
        }
    }

    fn holds(&self, p: Point) -> bool {
        self.walls.iter().map(|w| w.turn(p)).sum::<i64>() > 0
    }

    /// The arcs of the circle of radius `r` round `centre` on which there is material for `margin`
    /// mm round every point.
    pub(super) fn arcs(&self, centre: Point, r: f64, margin: f64) -> Vec<Arc> {
        let mut shut: Vec<Arc> = Vec::new();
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

    fn marked(&self) -> Vec<Point> {
        let cuts: Vec<(Point, Point)> = self.walls.iter().filter_map(|w| w.cut).collect();
        let long = |&(a, b): &(Point, Point)| (a[0] - b[0]).hypot(a[1] - b[1]);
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
        out
    }
}

impl Wall {
    /// What this piece adds to the number of times the surface goes round `p`.
    fn turn(&self, p: Point) -> i64 {
        let Some((a, b)) = self.cut else { return 0 };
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
