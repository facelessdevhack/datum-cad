//! Where the faces of a grown part that is not cut run through each other, mostly in creases tighter than the distance.
//!
//! In such a crease the moved faces fold over themselves. What is left of them on the surface of the grown part ends at
//! lines where two sheets cross: of two faces, of neighbours that also meet along an edge, or of one face. The kernel
//! crosses faces two by two and knows none of the last two kinds. Here fine triangles say where sheets cross, the exact
//! surfaces where that is exactly, and the line is followed from there.
//!
//! On the surface of the grown part every place is as far from the part as it was grown, and no nearer. A line is followed
//! only as long as that holds; the others lie inside. That also ends it, a hair late, where a third sheet covers it.
//!
//! Where a crease begins one sheet crosses itself. The line starts at a tip, a single place of the sheet from which its two
//! sides go apart. Near it both run nearly the same way, and their parameters change fast while the line hardly moves. So
//! steps and curve parameters count what the line goes in space and on both sheets.

use std::cmp::Ordering;
use std::collections::BTreeMap;

use occt_bnd::BndBox;
use occt_bndbase::uv_bounds::uv_bounds;
use occt_brepadaptor::SurfaceAdaptor;
use occt_brepextrema::nearest::Body;
use occt_classify::fclass2d::FClass2d;
use occt_classify::pieces::vec3::{along, cross, dot, length, sub, times, V};
use occt_geom::geom2d::GeomCurve2d;
use occt_geom::{GeomAdaptorSurface, GeomCurve, GeomSurface, HSurface};
use occt_gp::{Pnt, Pnt2d, Vec3, XYZ};
use occt_intss::intpatch::intersection::two::{Fix, Two, Uv};
use occt_topo::brep::tool;
use occt_topo::{Explorer, Face, Shape, ShapeEnum, State};

use super::fit::{flat_curve, interpolated, space_curve};
use super::grower::{Grower, Side, FARTHEST};
use super::untangle::foot;
use super::{each, Crossing, Stop};
use crate::bounds::wide_box;
use crate::boxes::{Aabb, Boxes};
use crate::error::{fail, Answer, Failure};

/// Triangles of a face each way, times two.
const CELLS: usize = 24;
/// Places each way where a face is asked whether it folds over.
const FINE: usize = 160;
/// mm: the steps along a line, and how exactly its ends are found.
const STRIDE: f64 = 5e-3;
const END: f64 = 1e-7;
/// mm: a line ends in a tip if both sides are no farther from each other on their sheet. Where the line itself has to say
/// where that is, they also cross at no larger sine than this (where it ends at a border they cross at 0.2 and more).
const TIP: f64 = 0.1;
const AT_TIP: f64 = 0.05;
/// mm. The two sides of a line are at one place near its tip up to this. A spline does not say it better.
const AT_ONE: f64 = 1e-5;
/// Part of half the distance of its sides by which a line may be off their middle near a tip.
const ASIDE: f64 = 0.1;
/// mm. Sides closer together are one: any place of a sheet is on it twice.
const ONE_SIDE: f64 = 1e-4;
/// mm. So far a cut from a tip goes past the border of its sheet.
const BEYOND: f64 = 2e-3;
/// mm. A place is on two surfaces if these are no farther apart there than a tenth of this.
const EXACT: f64 = 1e-6;
/// Sine. Two sheets that cross at a flatter angle go on into each other, as neighbours do along their edge. One that crosses
/// itself is followed closer to its tip.
const FLAT: f64 = 1e-2;
const FLAT_ONE: f64 = 2e-3;
/// mm. A place is on the surface of the grown part if it is no more than this nearer to the part than it was grown: more
/// than a grown face may be itself.
const HIDDEN: f64 = FARTHEST + 1e-3;
/// mm. The curve through its places is no farther from either surface, or it gets more of them, so many times.
const ASTRAY: f64 = 2e-6;
const ROUNDS: usize = 8;
/// mm. If it still is so far from one after that, it went from one line to another.
const NO_LINE: f64 = 2e-4;
/// mm. A place is on the surface itself if it is no farther under it.
const ON_IT: f64 = 5e-5;
/// mm. Lines that come closer meet.
const MEET: f64 = 1e-3;
/// Radians. A cut goes on from a tip no more askew than this, in one of so many ways to either side.
const ASKEW: f64 = std::f64::consts::FRAC_PI_4;
const WAYS: usize = 8;
/// mm to either side at which a place is looked at to see how something changes there.
const NEXT_TO: f64 = 1e-5;
/// mm. Shorter lines are none.
const SHORT: f64 = 5e-4;
/// mm. Closer ends are one. A line that goes on on the next patch is found anew there.
const ONE_END: f64 = 5e-4;
const STEPS: usize = 20_000;

/// A grown face near a crease.
struct Sheet {
    face: usize,
    surface: HSurface,
    class: FClass2d,
    /// u from, u to, v from, v to.
    bounds: [f64; 4],
    /// mm that a unit of u and of v is, about.
    scale: [f64; 2],
}

struct Triangle {
    sheet: usize,
    cell: [usize; 2],
    uv: [[f64; 2]; 3],
    p: [V; 3],
}

impl Triangle {
    fn around(&self) -> Aabb {
        Aabb::of(&self.p.map(|p| XYZ::new(p[0], p[1], p[2])))
    }

    fn at(&self, p: V) -> [f64; 2] {
        let (a, b, q) = (
            sub(self.p[1], self.p[0]),
            sub(self.p[2], self.p[0]),
            sub(p, self.p[0]),
        );
        let n = cross(a, b);
        let nn = dot(n, n);
        let (s, t) = (dot(cross(q, b), n) / nn, dot(cross(a, q), n) / nn);
        std::array::from_fn(|k| {
            let [x, y, z] = self.uv.map(|uv| uv[k]);
            x + s * (y - x) + t * (z - x)
        })
    }

    fn pierces(&self, other: &Triangle, out: &mut Vec<V>) {
        let [a, b, c] = other.p;
        let n = cross(sub(b, a), sub(c, a));
        for k in 0..3 {
            let (from, to) = (self.p[k], self.p[(k + 1) % 3]);
            let (x, y) = (dot(sub(from, a), n), dot(sub(to, a), n));
            if x * y > 0.0 || x == y {
                continue;
            }
            let p = along(from, x / (x - y), sub(to, from));
            let is_left = |s: V, t: V| dot(cross(sub(t, s), sub(p, s)), n) >= 0.0;
            if is_left(a, b) && is_left(b, c) && is_left(c, a) {
                out.push(p);
            }
        }
    }
}

fn crossed(a: &Triangle, b: &Triangle) -> Option<V> {
    let mut at = Vec::new();
    a.pierces(b, &mut at);
    b.pierces(a, &mut at);
    let sum = at.iter().fold([0.0; 3], |sum, p| along(sum, 1.0, *p));
    (!at.is_empty()).then(|| times(sum, 1.0 / at.len() as f64))
}

impl Sheet {
    fn new(face: usize, f: &Face) -> Answer<Sheet> {
        let Some(surface) = tool::surface_transformed(f)? else {
            fail!("a grown face has no surface");
        };
        let (u0, u1, v0, v1) = uv_bounds(f)?;
        let part = |a: f64, b: f64, k: u32| a + (b - a) * f64::from(k) / 8.0;
        let mut scale = [0.0; 2];
        for (k, scale) in scale.iter_mut().enumerate() {
            let at = |i: u32| match k {
                0 => surface.d0(part(u0, u1, i), part(v0, v1, 4)),
                _ => surface.d0(part(u0, u1, 4), part(v0, v1, i)),
            };
            for i in 0..8 {
                *scale += at(i)?.distance(&at(i + 1)?);
            }
        }
        Ok(Sheet {
            face,
            scale: [scale[0] / (u1 - u0), scale[1] / (v1 - v0)],
            surface,
            class: FClass2d::new(f, 1e-9)?,
            bounds: [u0, u1, v0, v1],
        })
    }

    fn adaptor(&self) -> Answer<SurfaceAdaptor> {
        let [u0, u1, v0, v1] = self.bounds;
        let surface = GeomAdaptorSurface::with_bounds(&self.surface, u0, u1, v0, v1, 0.0, 0.0)?;
        Ok(SurfaceAdaptor::Geom(surface))
    }

    fn holds(&self, u: f64, v: f64) -> bool {
        let [u0, u1, v0, v1] = self.bounds;
        (u0..=u1).contains(&u)
            && (v0..=v1).contains(&v)
            && !matches!(self.class.perform(&Pnt2d::new(u, v), false), Ok(State::Out))
    }

    fn is_at_border(&self, u: f64, v: f64) -> bool {
        let [u0, u1, v0, v1] = self.bounds;
        let near = |x: f64, a: f64, b: f64| (x - a).min(b - x) < 1e-4 * (b - a);
        near(u, u0, u1) || near(v, v0, v1)
    }

    /// The triangles of the part `[u from, u to, v from, v to]` of it that lie in `room`.
    fn triangles(&self, sheet: usize, [u0, u1, v0, v1]: [f64; 4], room: &[Aabb]) -> Vec<Triangle> {
        let part = |a: f64, b: f64, k: usize| a + (b - a) * k as f64 / CELLS as f64;
        let mut nodes = Vec::new();
        for i in 0..=CELLS {
            for j in 0..=CELLS {
                occt_parallel::tick();
                let (u, v) = (part(u0, u1, i), part(v0, v1, j));
                let p = self.surface.d0(u, v).ok().map(|p| [p.x(), p.y(), p.z()]);
                nodes.push(([u, v], p, self.holds(u, v)));
            }
        }
        let mut out = Vec::new();
        for i in 0..CELLS {
            for j in 0..CELLS {
                let at = |i: usize, j: usize| &nodes[i * (CELLS + 1) + j];
                let [a, b, c, d] = [at(i, j), at(i + 1, j), at(i + 1, j + 1), at(i, j + 1)];
                if ![a, b, c, d].iter().any(|n| n.2) {
                    continue;
                }
                for [x, y, z] in [[a, b, c], [a, c, d]] {
                    let (Some(p), Some(q), Some(r)) = (x.1, y.1, z.1) else {
                        continue;
                    };
                    let made = Triangle {
                        sheet,
                        cell: [i, j],
                        uv: [x.0, y.0, z.0],
                        p: [p, q, r],
                    };
                    let around = made.around();
                    if room.iter().any(|r| r.meets(&around, 0.0)) {
                        out.push(made);
                    }
                }
            }
        }
        out
    }
}

impl Sheet {
    /// Whether it runs the other way there than the face `was` it was grown from: it is folded over.
    fn is_over(&self, was: &Side, u: f64, v: f64) -> bool {
        let (Ok(d), Ok(n)) = (self.surface.d1(u, v), was.normal(u, v)) else {
            return false;
        };
        d.d1u.crossed(&d.d1v).dot(&n) * was.sign < 0.0
    }

    /// The parts of it, in its parameters, round the places where [`Self::is_over`]. Such a fold can be far smaller than a
    /// triangle.
    fn folds(&self, was: &Side) -> Vec<[f64; 4]> {
        let [u0, u1, v0, v1] = self.bounds;
        let part = |a: f64, b: f64, k: usize| a + (b - a) * (k as f64 + 0.5) / FINE as f64;
        let is_turned = |k: usize| {
            occt_parallel::tick();
            let (u, v) = (part(u0, u1, k / FINE), part(v0, v1, k % FINE));
            self.is_over(was, u, v) && self.holds(u, v)
        };
        let mut left: Vec<bool> = (0..FINE * FINE).map(is_turned).collect();
        let mut out = Vec::new();
        for start in 0..left.len() {
            if !std::mem::take(&mut left[start]) {
                continue;
            }
            let (mut todo, mut low, mut high) = (vec![start], [FINE; 2], [0; 2]);
            while let Some(k) = todo.pop() {
                occt_parallel::tick();
                let at = [k / FINE, k % FINE];
                for x in 0..2 {
                    (low[x], high[x]) = (low[x].min(at[x]), high[x].max(at[x]));
                }
                for i in at[0].saturating_sub(1)..=(at[0] + 1).min(FINE - 1) {
                    for j in at[1].saturating_sub(1)..=(at[1] + 1).min(FINE - 1) {
                        if std::mem::take(&mut left[i * FINE + j]) {
                            todo.push(i * FINE + j);
                        }
                    }
                }
            }
            let ends = |x: usize, a: f64, b: f64| {
                let more = (high[x] - low[x]).max(4) as f64;
                let at = |k: f64| (a + (b - a) * k / FINE as f64).clamp(a, b);
                (at(low[x] as f64 - more), at((high[x] + 1) as f64 + more))
            };
            let ((ua, ub), (va, vb)) = (ends(0, u0, u1), ends(1, v0, v1));
            out.push([ua, ub, va, vb]);
        }
        out
    }
}

/// The two sheets of each place, its parameters on both, and itself.
fn places_where_cross(triangles: &[Triangle]) -> Vec<((usize, usize), (Uv, V))> {
    let around: Vec<Aabb> = triangles.iter().map(Triangle::around).collect();
    let tree = Boxes::new(&around);
    let found = each(triangles.len(), |i| {
        let (a, mut out) = (&triangles[i], Vec::new());
        tree.visit(
            |b| b.meets(&around[i], 0.0),
            |k| {
                let b = &triangles[k];
                let is_beside =
                    a.sheet == b.sheet && (0..2).all(|x| a.cell[x].abs_diff(b.cell[x]) <= 1);
                if k <= i || is_beside || !around[k].meets(&around[i], 0.0) {
                    return;
                }
                let Some(p) = crossed(a, b) else { return };
                let (a, b) = if a.sheet <= b.sheet { (a, b) } else { (b, a) };
                let ([u, v], [s, t]) = (a.at(p), b.at(p));
                out.push(((a.sheet, b.sheet), ([u, v, s, t], p)));
            },
        );
        // The tree gives them in no order that means something.
        out.sort_by(|a, b| a.0.cmp(&b.0).then(a.1 .1[0].total_cmp(&b.1 .1[0])));
        out
    });
    found.into_iter().flatten().collect()
}

fn wide(a: [f64; 2]) -> f64 {
    a[0].hypot(a[1])
}

/// Places all along a line, closer together than [`MEET`].
fn places_of(x: &Crossing) -> Answer<Vec<Pnt>> {
    let steps = (2.0 * (x.to - x.from) / MEET).ceil().clamp(2.0, 20_000.0) as usize;
    let at = |k: usize| x.from + (x.to - x.from) * k as f64 / steps as f64;
    (0..=steps).map(|k| Ok(x.c.d0(at(k))?)).collect()
}

/// A crossing line of a pair of sheets: whether each of its ends is at the border of one, and its tips with the way on from
/// there.
struct Line {
    pair: usize,
    line: Crossing,
    at_border: [bool; 2],
    tips: Vec<(Uv, On)>,
}

/// The numbers of the ends of lines: those in one place have one.
#[derive(Default)]
struct Ends(Vec<Pnt>);

impl Ends {
    /// False if the line is no more than a point.
    fn number(&mut self, x: &mut Crossing) -> Answer<bool> {
        for (end, p) in x.end.iter_mut().zip(&x.point) {
            let far = self.0.iter().map(|q| q.distance(p)).enumerate();
            let nearest = far.min_by(|a, b| a.1.total_cmp(&b.1));
            *end = nearest
                .filter(|n| n.1 < ONE_END)
                .map_or(self.0.len(), |n| n.0);
            if *end == self.0.len() {
                self.0.push(*p);
            }
        }
        Ok(x.end[0] != x.end[1] || x.c.d0(x.to / 2.0)?.distance(&x.point[0]) >= ONE_END)
    }
}

struct Walked {
    places: Vec<(Uv, V)>,
    on: [Option<On>; 2],
}

/// The way on from a tip (mm on the sheet, of length 1).
#[derive(Clone, Copy, Debug)]
struct On {
    /// Away from the line, square to where the sheet stands still.
    square: [f64; 2],
    /// Where the last places of the line go, if they come evenly to the tip.
    ahead: Option<[f64; 2]>,
}

/// How a line ends in a tip: so many of its places stay, these come after them, and this way goes on.
struct Tip {
    /// It is the tip of the fold itself, not only where the line seems to go.
    is_true: bool,
    stay: usize,
    places: [(Uv, V); 3],
    on: On,
}

/// How much of a line lies on the surface of the grown part. It may go on under it a little, where a third sheet covers it.
/// One that runs right below all the way is the twin of another.
enum Seen {
    Mostly,
    Somewhere,
    Nowhere,
}

/// Follows the crossing lines of two sheets, which can be one.
struct Tracer<'a> {
    grower: &'a Grower,
    part: Option<&'a Body>,
    sheets: [&'a Sheet; 2],
    two: Two<'a>,
}

impl Tracer<'_> {
    /// The place and the way of the line there, if it lies on both sheets and on the surface of the grown part.
    fn place(&self, x: &Uv) -> Option<(V, V)> {
        let d = self.two.ders(x)?;
        let (m, n) = (cross(d.d[0], d.d[1]), cross(d.d[2], d.d[3]));
        let way = cross(times(m, 1.0 / length(m)), times(n, 1.0 / length(n)));
        let sine = length(way);
        // Where a normal has no length neither has a way: a comparison with none fails.
        if !(sine > self.flat()
            && self.sheets[0].holds(x[0], x[1])
            && self.sheets[1].holds(x[2], x[3]))
        {
            return None;
        }
        if self.sheets[0].face == self.sheets[1].face {
            let [u, v] = self.sheets[0].scale;
            if (u * (x[0] - x[2])).hypot(v * (x[1] - x[3])) < ONE_SIDE {
                return None;
            }
        }
        self.is_outside(d.p).then(|| (d.p, times(way, 1.0 / sine)))
    }

    /// Whether a place is on the surface of the grown part, but for [`HIDDEN`].
    fn is_outside(&self, p: V) -> bool {
        self.part.is_none_or(|part| {
            let far = foot(part, &Pnt::new(p[0], p[1], p[2]));
            far.is_ok_and(|(far, _)| far > self.grower.by - HIDDEN)
        })
    }

    fn flat(&self) -> f64 {
        if self.sheets[0].face == self.sheets[1].face {
            FLAT_ONE
        } else {
            FLAT
        }
    }

    /// mm in space and on both sheets.
    fn way_between(&self, (x, p): &(Uv, V), (y, q): &(Uv, V)) -> f64 {
        let on = |k: usize| {
            let [u, v] = self.sheets[k].scale;
            (u * (x[2 * k] - y[2 * k])).hypot(v * (x[2 * k + 1] - y[2 * k + 1]))
        };
        length(sub(*q, *p)) + on(0) + on(1)
    }

    /// The next place, `far` (mm) from `p` along `way`.
    fn next(&self, x: &Uv, p: V, way: V, far: f64) -> Option<(Uv, V, V)> {
        let next = self.two.solve(*x, &Fix::Ahead(p, way, far))?;
        let (q, on) = self.place(&next)?;
        let on = if dot(on, way) < 0.0 {
            times(on, -1.0)
        } else {
            on
        };
        let is_near = self.way_between(&(*x, p), &(next, q)) < 2.0 * STRIDE;
        (is_near && dot(on, way) > 0.8).then_some((next, q, on))
    }

    /// The places from `x` on, without itself, and whether the line comes back to it.
    fn walk(&self, x: Uv, p: V, way: V) -> (Vec<(Uv, V)>, bool) {
        let mut out: Vec<(Uv, V)> = Vec::new();
        let (mut now, mut far, start) = ((x, p, way), STRIDE, p);
        while out.len() < STEPS && far > END {
            occt_parallel::tick();
            let Some(next) = self.next(&now.0, now.1, now.2, far) else {
                far /= 2.0;
                continue;
            };
            now = next;
            out.push((now.0, now.1));
            if out.len() > 3 && far == STRIDE && length(sub(now.1, start)) < 0.75 * STRIDE {
                return (out, true);
            }
            far = (1.5 * far).min(STRIDE);
        }
        // The last steps are ever shorter ones. A curve needs no places that close.
        if let Some(last) = out.pop() {
            while out
                .last()
                .is_some_and(|one| self.way_between(one, &last) < 0.3 * STRIDE)
            {
                out.pop();
            }
            out.push(last);
        }
        (out, false)
    }

    /// The end of a line that ends in a tip.
    ///
    /// Both sides are on one sheet there, at `c + b s² ± a s`, where s goes down to 0: up to s⁴ that is how a line runs into
    /// its tip `c`. The sheet is a spline, a millionth of a mm off, and close to the tip that is as much as its two sides
    /// differ in where they cross. So the exact line can leave its way there, along the edge of the fold, and stop anywhere.
    /// The tip itself does not depend on that: the line goes there from the last place that is still on its way. Where there
    /// is no such tip or place, what the last places say has to do. `walked` are those from one start.
    fn tip(&self, line: &[(Uv, V)], walked: usize) -> Option<Tip> {
        if self.between_sides(&line.last()?.0)? > TIP {
            return None;
        }
        self.to_true_tip(line, walked)
            .or_else(|| self.to_guessed_tip(line, walked))
    }

    /// Half the way from one side to the other, and the middle between them, in mm on the sheet that crosses itself.
    fn halves(&self, x: &Uv) -> [[f64; 2]; 2] {
        let [u, v] = self.sheets[0].scale;
        [
            [u * (x[0] - x[2]) / 2.0, v * (x[1] - x[3]) / 2.0],
            [u * (x[0] + x[2]) / 2.0, v * (x[1] + x[3]) / 2.0],
        ]
    }

    /// The place on both sides from half the way between them and their middle.
    fn both(&self, half: [f64; 2], middle: [f64; 2]) -> Uv {
        let [u, v] = self.sheets[0].scale;
        let at = |side: f64| {
            [
                (middle[0] + side * half[0]) / u,
                (middle[1] + side * half[1]) / v,
            ]
        };
        let ([a, b], [c, d]) = (at(1.0), at(-1.0));
        [a, b, c, d]
    }

    /// [`Self::tip`] from the tip itself.
    fn to_true_tip(&self, line: &[(Uv, V)], walked: usize) -> Option<Tip> {
        let last = &line.last()?.0;
        if self.is_at_border(last) {
            return None;
        }
        let (tip, still) = self.tip_near(last, TIP)?;
        let is_on_its_way = |(x, _): &(Uv, V)| {
            let [half, middle] = self.halves(x);
            let (far, way) = (wide(half), [middle[0] - tip[0], middle[1] - tip[1]]);
            let aside = (way[0] * half[0] + way[1] * half[1]).abs() / far;
            2.0 * far < TIP && wide(way) < far && aside < ASIDE * far
        };
        let k = line.iter().rposition(is_on_its_way)?;
        let [half, middle] = self.halves(&line[k].0);
        // A line that gets nearer to where its sides meet than to the tip has one of its own there, if it comes to it
        // evenly.
        let [_, end] = self.halves(last);
        if wide([end[0] - tip[0], end[1] - tip[1]]) > 2.0 * self.between_sides(last)? {
            let far = wide(half);
            let is_even = self.bend(line, walked).is_some_and(|(own, bend)| {
                let off = [0, 1].map(|i| own[i] + bend[i] * far * far - middle[i]);
                wide(off) < ASIDE * far
            });
            if is_even {
                return None;
            }
        }
        let at = |s: f64| {
            let middle = [0, 1].map(|i| tip[i] + (middle[i] - tip[i]) * s * s);
            self.beside_tip(&self.both(half.map(|a| a * s), middle))
        };
        let end = self.both([0.0; 2], tip);
        let p = self.two.ders(&end)?.p;
        if !self.is_outside(p) {
            return None;
        }
        Some(Tip {
            is_true: true,
            stay: k + 1,
            places: [at(2.0 / 3.0)?, at(1.0 / 3.0)?, (end, p)],
            on: On {
                square: self.away(line, tip, still)?,
                ahead: None,
            },
        })
    }

    /// The way on from the tip of a line, away from it: square to where the sheet stands still, `still`. Where the last
    /// places of the line seem to go is no help: what the spline is off moves them along `still`, and a cut that way would
    /// run beside the line itself.
    fn away(&self, line: &[(Uv, V)], tip: [f64; 2], still: [f64; 2]) -> Option<[f64; 2]> {
        let is_near = |x: &&(Uv, V)| self.between_sides(&x.0).is_some_and(|far| far < TIP);
        let from = line.iter().rev().take_while(is_near).last()?;
        let [_, middle] = self.halves(&from.0);
        let square = [-still[1], still[0]];
        let side = square[0] * (tip[0] - middle[0]) + square[1] * (tip[1] - middle[1]);
        Some(square.map(|x| x * side.signum()))
    }

    /// Where the middle between the sides goes if a line runs on as in the last `walked` of its places: the place at which
    /// the sides meet, and how far the middle is from there, by the square of half of what they are apart. In mm.
    fn bend(&self, line: &[(Uv, V)], walked: usize) -> Option<([f64; 2], [f64; 2])> {
        let [a, middle] = self.halves(&line.last()?.0);
        let mut before = (line.iter().rev().take(walked)).map(|(x, _)| self.halves(x));
        let [b, far] = before.find(|[b, _]| wide(*b) > 1.5 * wide(a))?;
        if 2.0 * wide(b) >= TIP {
            return None;
        }
        let (aa, bb) = (wide(a).powi(2), wide(b).powi(2));
        let bend = [0, 1].map(|i| (far[i] - middle[i]) / (bb - aa));
        Some(([0, 1].map(|i| middle[i] - bend[i] * aa), bend))
    }

    /// [`Self::tip`] from where the last places of the line seem to go.
    fn to_guessed_tip(&self, line: &[(Uv, V)], walked: usize) -> Option<Tip> {
        let last = &line.last()?.0;
        if self.sine(last).is_none_or(|s| s > AT_TIP) {
            return None;
        }
        let (tip, bend) = self.bend(line, walked)?;
        let [half, _] = self.halves(last);
        let at = |s: f64| {
            let middle = [0, 1].map(|i| tip[i] + bend[i] * (s * wide(half)).powi(2));
            let x = self.both(half.map(|a| a * s), middle);
            Some((x, self.two.ders(&x)?.p))
        };
        let still =
            (self.tip_near(last, TIP)).map_or_else(|| half.map(|x| x / wide(half)), |near| near.1);
        Some(Tip {
            is_true: false,
            stay: line.len(),
            places: [at(2.0 / 3.0)?, at(1.0 / 3.0)?, at(0.0)?],
            on: On {
                square: self.away(line, tip, still)?,
                ahead: (wide(bend) > 0.0).then(|| bend.map(|x| -x / wide(bend))),
            },
        })
    }

    /// The tip of the fold near a place on both its sides, in mm on the sheet, and the direction in which the sheet stands
    /// still there.
    ///
    /// Where a sheet folds over, its area `n·(Su × Sv)` goes through 0. It has one direction there in which it stands still.
    /// The edge of the fold runs along that direction only at a tip.
    fn tip_near(&self, x: &Uv, within: f64) -> Option<([f64; 2], [f64; 2])> {
        let d = self.two.ders(x)?;
        let one = |a: V, b: V| {
            let n = cross(a, b);
            times(n, 1.0 / length(n))
        };
        let (m, n) = (one(d.d[0], d.d[1]), one(d.d[2], d.d[3]));
        let n = along(m, dot(m, n).signum(), n);
        let n = times(n, 1.0 / length(n));
        let [_, start] = self.halves(x);
        let mut at = start;
        for _ in 0..20 {
            occt_parallel::tick();
            let (area, slope, still) = self.fold_at(at, n)?;
            let along_still = |at: [f64; 2]| {
                let (_, slope, here) = self.fold_at(at, n)?;
                let side = (here[0] * still[0] + here[1] * still[1]).signum();
                Some(side * (slope[0] * here[0] + slope[1] * here[1]))
            };
            let change = |step: [f64; 2]| {
                let ahead = along_still([at[0] + step[0], at[1] + step[1]])?;
                Some((ahead - along_still([at[0] - step[0], at[1] - step[1]])?) / (2.0 * NEXT_TO))
            };
            let off = along_still(at)?;
            let (x, y) = (change([NEXT_TO, 0.0])?, change([0.0, NEXT_TO])?);
            let whole = slope[0] * y - slope[1] * x;
            let step = [
                (off * slope[1] - area * y) / whole,
                (area * x - off * slope[0]) / whole,
            ];
            at = [at[0] + step[0], at[1] + step[1]];
            // NaN is not near either.
            let far = wide([at[0] - start[0], at[1] - start[1]]);
            if far.partial_cmp(&within.min(TIP)) != Some(Ordering::Less) {
                return None;
            }
            if wide(step) < 1e-9 {
                let [u, v] = self.sheets[0].scale;
                let is_on = self.sheets[0].holds(at[0] / u, at[1] / v);
                return is_on.then_some((at, still));
            }
        }
        None
    }

    /// At a place (mm) of the sheet: its area as seen along `n`, how that changes, and the direction in which it moves
    /// least.
    fn fold_at(&self, at: [f64; 2], n: V) -> Option<(f64, [f64; 2], [f64; 2])> {
        let [u, v] = self.sheets[0].scale;
        let d = self.sheets[0].surface.d2(at[0] / u, at[1] / v).ok()?;
        let of = |d: &Vec3, by: f64| [d.x() / by, d.y() / by, d.z() / by];
        let (a, b) = (of(&d.d1u, u), of(&d.d1v, v));
        let (aa, ab, bb) = (of(&d.d2u, u * u), of(&d.d2uv, u * v), of(&d.d2v, v * v));
        let slope = [
            dot(n, cross(aa, b)) + dot(n, cross(a, ab)),
            dot(n, cross(ab, b)) + dot(n, cross(a, bb)),
        ];
        let flat = |x: V| along(x, -dot(x, n), n);
        let (p, q) = (flat(a), flat(b));
        let most = (2.0 * dot(p, q)).atan2(dot(p, p) - dot(q, q)) / 2.0;
        Some((dot(n, cross(a, b)), slope, [-most.sin(), most.cos()]))
    }

    /// The place where a sheet crosses itself near `x`, close to a tip. The line comes to a stand there, so what is held is
    /// how far its sides are apart. The middle between them can only go square to the way from one to the other: along it
    /// the two sides hardly part, and what the spline is off would decide.
    fn beside_tip(&self, x: &Uv) -> Option<(Uv, V)> {
        let [u, v] = self.sheets[0].scale;
        let [half, start] = self.halves(x);
        let (far, first) = (wide(half), half[1].atan2(half[0]));
        let square = [-first.sin(), first.cos()];
        let (mut aside, mut turn) = (0.0, first);
        let sides = |aside: f64, turn: f64| {
            let middle = [0, 1].map(|i| start[i] + aside * square[i]);
            self.both([far * turn.cos(), far * turn.sin()], middle)
        };
        for _ in 0..20 {
            let g = self.two.ders(&sides(aside, turn))?;
            // By how much both sides go apart if the middle moves by 1 mm, and if they turn by 1 mm.
            let apart = |k: usize, by: f64| times(sub(g.d[k], g.d[k + 2]), by);
            let round = |k: usize, by: f64| times(along(g.d[k], 1.0, g.d[k + 2]), by);
            let moved = along(apart(0, square[0] / u), 1.0, apart(1, square[1] / v));
            let turned = along(round(0, -turn.sin() / u), 1.0, round(1, turn.cos() / v));
            let off = sub(g.q, g.p);
            let (a, b, c) = (dot(moved, moved), dot(moved, turned), dot(turned, turned));
            let (x, y) = (dot(moved, off), dot(turned, off));
            let whole = a * c - b * b;
            let (step, way) = ((x * c - y * b) / whole, (y * a - x * b) / whole);
            aside += step;
            turn += way / far;
            if !(aside.abs() < far && (turn - first).abs() < 0.5) {
                return None;
            }
            if step.abs() < 1e-10 && way.abs() < 1e-10 {
                break;
            }
        }
        let x = sides(aside, turn);
        let g = self.two.ders(&x)?;
        let middle = times(along(g.p, 1.0, g.q), 0.5);
        (length(sub(g.p, g.q)) < AT_ONE).then_some((x, middle))
    }

    fn is_at_border(&self, x: &Uv) -> bool {
        self.sheets[0].is_at_border(x[0], x[1]) || self.sheets[1].is_at_border(x[2], x[3])
    }

    /// Whether a line ends beside a tip. If it does not lead there it runs along the edge of the fold, where the spline
    /// crosses itself by what it is off.
    fn is_beside_tip(&self, line: &[(Uv, V)]) -> bool {
        line.last().is_some_and(|(x, _)| {
            let is_close = self.between_sides(x).is_some_and(|far| far < TIP);
            is_close && !self.is_at_border(x) && self.tip_near(x, TIP).is_some()
        })
    }

    /// How far apart (mm) the two sides of a line are on the sheet that crosses itself there. None for two sheets.
    fn between_sides(&self, x: &Uv) -> Option<f64> {
        let [u, v] = self.sheets[0].scale;
        let is_one = self.sheets[0].face == self.sheets[1].face;
        is_one.then(|| (u * (x[0] - x[2])).hypot(v * (x[1] - x[3])))
    }

    /// The way on from a tip to the border of the sheet: away from the line, but as short as possible. The face is cut
    /// there: one edge that lies on it twice and ends in the middle of it is an open border to the kernel, and may be to
    /// whoever reads the file.
    ///
    /// `ends` are the places where other lines on the sheet end. If the line itself leads to one of them the cut goes there.
    fn cut_from_tip(&self, tip: &Uv, on: &On, ends: &[Pnt]) -> Option<Vec<(Uv, V)>> {
        let sheet = self.sheets[0];
        let [u, v] = sheet.scale;
        let at = |way: [f64; 2], far: f64| (tip[0] + way[0] / u * far, tip[1] + way[1] / v * far);
        let is_on = |way: [f64; 2], far: f64| {
            let (u, v) = at(way, far);
            sheet.holds(u, v)
        };
        let turned = |k: usize| {
            let turn = ASKEW * k.div_ceil(2) as f64 / WAYS as f64;
            let (sin, cos) = if k % 2 == 1 { turn } else { -turn }.sin_cos();
            let [x, y] = on.square;
            [x * cos - y * sin, x * sin + y * cos]
        };
        // In another fold on the way the sheet lies under itself, and a piece of the cut would not be seen.
        let was = self.grower.faces.get(sheet.face);
        let is_over = |way: [f64; 2], far: f64| {
            let (u, v) = at(way, far);
            was.is_some_and(|was| sheet.is_over(was, u, v))
        };
        // The tip itself can still be in its own fold.
        let leads_over = |way: [f64; 2], to: f64| {
            let steps = (8.0 * to / STRIDE).ceil() as usize;
            let mut over = (1..=steps).map(|k| is_over(way, to * k as f64 / steps as f64));
            over.any(|over| !over) && over.any(|over| over)
        };
        // mm to the border, or that it is farther than `least`.
        let to_border = |way: [f64; 2], least: f64| {
            let mut to = 0.0;
            while is_on(way, to + STRIDE) && to < least {
                occt_parallel::tick();
                to += STRIDE;
            }
            let (mut lo, mut hi) = (to, to + STRIDE);
            while hi - lo > END {
                let middle = (lo + hi) / 2.0;
                if is_on(way, middle) {
                    lo = middle;
                } else {
                    hi = middle;
                }
            }
            lo
        };
        let leads_to_end = |way: &[f64; 2]| {
            let (u, v) = at(*way, to_border(*way, f64::INFINITY) + BEYOND);
            let p = sheet.surface.d0(u, v);
            p.is_ok_and(|p| ends.iter().any(|end| end.distance(&p) < ONE_END))
        };
        let way = on.ahead.filter(leads_to_end).or_else(|| {
            let mut best: Option<([f64; 2], (bool, f64))> = None;
            for way in (0..=2 * WAYS).map(turned) {
                let least = best.map_or(
                    f64::INFINITY,
                    |(_, (over, least))| {
                        if over {
                            f64::INFINITY
                        } else {
                            least
                        }
                    },
                );
                let far = to_border(way, least);
                let this = (leads_over(way, far), far);
                if best.is_none_or(|(_, (over, least))| this < (over, least - END)) {
                    best = Some((way, this));
                }
            }
            Some(best?.0)
        })?;
        // A hair over it, so that it crosses the edge there, which need not lie on the sheet itself.
        let to = to_border(way, f64::INFINITY) + BEYOND;
        let steps = (to / STRIDE).ceil().clamp(4.0, 2000.0) as usize;
        let places = (0..=steps).map(|k| {
            let (u, v) = at(way, to * k as f64 / steps as f64);
            let p = sheet.surface.d0(u, v).ok()?;
            Some(([u, v, u, v], [p.x(), p.y(), p.z()]))
        });
        places.collect()
    }

    fn sine(&self, x: &Uv) -> Option<f64> {
        let d = self.two.ders(x)?;
        let (m, n) = (cross(d.d[0], d.d[1]), cross(d.d[2], d.d[3]));
        Some(length(cross(m, n)) / (length(m) * length(n)))
    }

    fn seen(&self, line: &[(Uv, V)]) -> Seen {
        const PLACES: usize = 19;
        let is_on = |k: &usize| {
            let p = line[(line.len() - 1) * (k + 1) / (PLACES + 1)].1;
            self.part.is_none_or(|part| {
                let far = foot(part, &Pnt::new(p[0], p[1], p[2]));
                far.map_or(true, |(far, _)| self.grower.by - far < ON_IT)
            })
        };
        match (0..PLACES).filter(is_on).count() {
            0 | 1 => Seen::Nowhere,
            n if 2 * n > PLACES => Seen::Mostly,
            _ => Seen::Somewhere,
        }
    }

    /// Puts places between those of a short line, so that a curve goes through it.
    fn fill(&self, line: &mut Vec<(Uv, V)>) {
        while (2..5).contains(&line.len()) {
            let mut finer = vec![line[0]];
            for two in line.windows(2) {
                let ((x, p), (y, q)) = (two[0], two[1]);
                let way = sub(q, p);
                let middle: Uv = std::array::from_fn(|k| (x[k] + y[k]) / 2.0);
                let far = length(way);
                let fix = Fix::Ahead(p, times(way, 1.0 / far), far / 2.0);
                if let Some(d) = self
                    .two
                    .solve(middle, &fix)
                    .and_then(|x| Some((x, self.two.ders(&x)?.p)))
                {
                    finer.push(d);
                }
                finer.push((y, q));
            }
            if finer.len() == line.len() {
                return;
            }
            *line = finer;
        }
    }

    /// The lines through the places `from`, each once.
    fn lines(&self, from: &[(Uv, V)]) -> Vec<Walked> {
        let mut out: Vec<Walked> = Vec::new();
        for (x, p) in from {
            occt_parallel::tick();
            let is_known = |p: V| {
                out.iter()
                    .flat_map(|line| &line.places)
                    .any(|(_, q)| length(sub(*q, p)) < STRIDE)
            };
            let Some(way) = self
                .two
                .ders(x)
                .map(|d| cross(cross(d.d[0], d.d[1]), cross(d.d[2], d.d[3])))
            else {
                continue;
            };
            let Some(x) = self
                .two
                .solve(*x, &Fix::Ahead(*p, times(way, 1.0 / length(way)), 0.0))
            else {
                continue;
            };
            let Some((p, way)) = self.place(&x).filter(|(p, _)| !is_known(*p)) else {
                continue;
            };
            let (ahead, is_ring) = self.walk(x, p, way);
            let mut line = Vec::new();
            if !is_ring {
                line = self.walk(x, p, times(way, -1.0)).0;
                line.reverse();
            }
            let walked = [ahead.len(), line.len()];
            line.push((x, p));
            line.extend(ahead);
            if is_ring {
                // It ends where it begins, a step beyond the last place.
                line.pop();
                line.push((x, p));
            }
            let (mut on, mut leads_past) = ([None; 2], false);
            if !is_ring {
                // After two turns it runs as it did.
                for (walked, on) in walked.into_iter().zip(on.iter_mut().rev()) {
                    let tip = self.tip(&line, walked);
                    leads_past |=
                        !tip.as_ref().is_some_and(|t| t.is_true) && self.is_beside_tip(&line);
                    if let Some(tip) = tip {
                        line.truncate(tip.stay);
                        line.extend(tip.places);
                        *on = Some(tip.on);
                    }
                    line.reverse();
                }
            }
            self.fill(&mut line);
            let is_seen = match self.seen(&line) {
                Seen::Mostly => true,
                Seen::Somewhere => !leads_past,
                Seen::Nowhere => false,
            };
            if is_seen {
                out.push(Walked { places: line, on });
            }
        }
        out
    }
}

/// The curves through a line, in space and on both faces. Where they stray from the surfaces between two places the line
/// gets another one there.
fn curve_of(tracer: &Tracer, line: &[(Uv, V)]) -> Answer<Option<Crossing>> {
    let mut line = line.to_vec();
    for round in 0..=ROUNDS {
        let Some((x, at)) = curve_through(tracer, &line)? else {
            return Ok(None);
        };
        let (mut finer, mut worst) = (vec![line[0]], 0.0f64);
        for (k, w) in at.windows(2).enumerate() {
            occt_parallel::tick();
            let t = (w[0] + w[1]) / 2.0;
            let p = x.c.d1(t)?;
            let q = [x.at[0].d0(t)?, x.at[1].d0(t)?];
            let mut off: f64 = 0.0;
            for (s, q) in tracer.sheets.iter().zip(&q) {
                off = off.max(s.surface.d0(q.x(), q.y())?.distance(&p.p));
            }
            worst = worst.max(off);
            if off > ASTRAY {
                let v = |x: f64, y: f64, z: f64| [x, y, z];
                let (from, way) = (
                    v(p.p.x(), p.p.y(), p.p.z()),
                    v(p.d1.x(), p.d1.y(), p.d1.z()),
                );
                let fix = Fix::Ahead(from, times(way, 1.0 / length(way)), 0.0);
                let guess = [q[0].x(), q[0].y(), q[1].x(), q[1].y()];
                let is_at_tip = tracer.between_sides(&guess).is_some_and(|far| far < TIP);
                let on = if is_at_tip {
                    tracer.beside_tip(&guess)
                } else {
                    let x = tracer.two.solve(guess, &fix);
                    x.and_then(|x| Some((x, tracer.two.ders(&x)?.p)))
                };
                // Near a tip the search can end where both sides are one place. And where the curve goes through the place
                // already, more of them do not help.
                let is_near = |on: &(Uv, V)| {
                    let far = tracer.way_between(on, &(guess, from));
                    far > ASTRAY && far < 0.2 * (w[1] - w[0])
                };
                finer.extend(on.filter(is_near));
            }
            finer.push(line[k + 1]);
        }
        if finer.len() == line.len() || round == ROUNDS {
            return Ok((worst < NO_LINE).then_some(x));
        }
        line = finer;
    }
    Ok(None)
}

/// The curves through these places, and the parameters there.
fn curve_through(tracer: &Tracer, line: &[(Uv, V)]) -> Answer<Option<(Crossing, Vec<f64>)>> {
    let mut at: Vec<f64> = vec![0.0];
    let mut rows: Vec<f64> = Vec::new();
    for (k, (x, p)) in line.iter().enumerate() {
        if k > 0 {
            at.push(at[k - 1] + tracer.way_between(&line[k - 1], &line[k]));
        }
        rows.extend(p.iter().chain(x));
    }
    let to = at[at.len() - 1];
    if to < SHORT || at.windows(2).any(|w| w[1] - w[0] < 1e-9) {
        return Ok(None);
    }
    let Some(through) = interpolated(&at, 7, rows, 3) else {
        return Ok(None);
    };
    let of = |stop: Stop| match stop {
        Stop::Wrong(what, _)
        | Stop::Unusable(what, _)
        | Stop::TooFine(what)
        | Stop::TooMuch(what) => Failure::Said(what),
        Stop::Gap(_) => Failure::Said("a crossing has a gap".into()),
    };
    let flat = |from: usize| flat_curve(&through, 7, from).map_err(of);
    let made = Crossing {
        c: space_curve(&through, 7).map_err(of)?,
        from: 0.0,
        to,
        face: tracer.sheets.map(|s| s.face),
        at: [flat(3)?, flat(5)?],
        end: [0, 0],
        point: [line[0].1, line[line.len() - 1].1].map(|p| Pnt::new(p[0], p[1], p[2])),
    };
    Ok(Some((made, at)))
}

/// The lines along which the faces of `grown` cross on the surface of the grown part, within `room`.
pub(super) fn crossings(grower: &Grower, grown: &Shape, room: &[BndBox]) -> Answer<Vec<Crossing>> {
    let mut sheets = Vec::new();
    for (k, face) in Explorer::find(grown, ShapeEnum::Face).enumerate() {
        occt_parallel::tick();
        let b = wide_box(&face)?;
        if room.iter().any(|r| !r.is_out(&b)) {
            sheets.push(Sheet::new(k, &Face::from_shape_unchecked(face))?);
        }
    }
    let mut rooms = Vec::new();
    for r in room {
        let (x0, y0, z0, x1, y1, z1) = r.get()?;
        rooms.push(Aabb {
            low: [x0, y0, z0],
            high: [x1, y1, z1],
        });
    }
    let triangles = each(sheets.len(), |i| {
        sheets[i].triangles(i, sheets[i].bounds, &rooms)
    });
    let triangles: Vec<Triangle> = triangles.into_iter().flatten().collect();
    let mut found = places_where_cross(&triangles);
    // The first faces of the grown part are those of the part itself, in their order. What follows are roundings.
    let folds = each(sheets.len(), |i| {
        let was = grower.faces.get(sheets[i].face);
        was.map_or(Vec::new(), |was| sheets[i].folds(was))
    });
    for (i, parts) in folds.into_iter().enumerate() {
        for part in parts {
            found.extend(places_where_cross(&sheets[i].triangles(i, part, &rooms)));
        }
    }
    let mut from: BTreeMap<(usize, usize), Vec<(Uv, V)>> = BTreeMap::new();
    for (pair, at) in found {
        from.entry(pair).or_default().push(at);
    }
    let pairs: Vec<_> = from.into_iter().collect();
    let part = Body::new(&grower.solid)?;
    let lines = each(pairs.len(), |pair| {
        let ((a, b), from) = &pairs[pair];
        traced(grower, &part, [&sheets[*a], &sheets[*b]], |tracer| {
            let mut out = Vec::new();
            for Walked { places, on } in tracer.lines(from) {
                let Some(line) = curve_of(tracer, &places)? else {
                    continue;
                };
                let ends = [places[0].0, places[places.len() - 1].0];
                let tips = ends.into_iter().zip(on).rev();
                out.push(Line {
                    pair,
                    line,
                    at_border: ends.map(|x| tracer.is_at_border(&x)),
                    tips: tips.filter_map(|(end, on)| Some((end, on?))).collect(),
                });
            }
            Ok(out)
        })
    });
    let mut ends = Ends::default();
    let mut all = Vec::new();
    for lines in lines {
        for mut x in lines? {
            if ends.number(&mut x.line)? {
                all.push(x);
            }
        }
    }
    let mut uses: BTreeMap<usize, usize> = BTreeMap::new();
    for end in all.iter().flat_map(|x| x.line.end) {
        *uses.entry(end).or_default() += 1;
    }
    let ways: Vec<Vec<Pnt>> = all
        .iter()
        .map(|x| places_of(&x.line))
        .collect::<Answer<_>>()?;
    // A fold in the middle of a face, with a tip at either end and nothing that goes on from there, is hardly deep.
    let stays = |i: usize, x: &Line| {
        let goes_on = |k: usize| x.at_border[k] || uses.get(&x.line.end[k]).is_some_and(|n| *n > 1);
        // Where three sheets meet it begins somewhere on another line.
        let meets = |other: &[Pnt]| {
            let near = |p: &Pnt| other.iter().any(|q| q.distance(p) < MEET);
            ways[i].iter().any(near)
        };
        let mut others = ways.iter().enumerate().filter(|(k, _)| *k != i);
        let [a, b] = x.line.face;
        a == b && !goes_on(0) && !goes_on(1) && !others.any(|(_, other)| meets(other))
    };
    let kept: Vec<Line> = (all.into_iter().enumerate())
        .filter(|(i, x)| !stays(*i, x))
        .map(|(_, x)| x)
        .collect();
    let cuts = each(kept.len(), |i| {
        let x = &kept[i];
        if x.tips.is_empty() {
            return Ok(Vec::new());
        }
        let others = kept.iter().enumerate().filter(|(k, _)| *k != i);
        let on_face = others.filter(|(_, other)| other.line.face.contains(&x.line.face[0]));
        let near: Vec<Pnt> = on_face.flat_map(|(_, other)| other.line.point).collect();
        let (a, b) = pairs[x.pair].0;
        traced(grower, &part, [&sheets[a], &sheets[b]], |tracer| {
            let mut out = Vec::new();
            for (tip, on) in &x.tips {
                if let Some(cut) = tracer.cut_from_tip(tip, on, &near) {
                    out.extend(curve_through(tracer, &cut)?.map(|made| made.0));
                }
            }
            Ok(out)
        })
    });
    let mut out = Vec::new();
    for (x, cuts) in kept.into_iter().zip(cuts) {
        out.push(x.line);
        for mut cut in cuts? {
            ends.number(&mut cut)?;
            out.push(cut);
        }
    }
    Ok(out)
}

fn traced<T>(
    grower: &Grower,
    part: &Body,
    sheets: [&Sheet; 2],
    look: impl Fn(&Tracer) -> Answer<T>,
) -> Answer<T> {
    let surfaces = [sheets[0].adaptor()?, sheets[1].adaptor()?];
    look(&Tracer {
        grower,
        part: Some(part),
        sheets,
        two: Two::new(&surfaces[0], &surfaces[1], EXACT)?,
    })
}

#[cfg(test)]
pub(super) mod tests {
    use std::sync::Arc;

    use occt_brepbuilder::make_face::MakeFace;
    use occt_geom::{BezierSurface, Surface};
    use occt_prim::api::MakeBox;

    use super::*;

    /// mm: how far the middle of the patch is from its sides, and how tightly the fold bends.
    const HALF: f64 = 0.5;
    const BEND: f64 = 0.3;

    /// A patch that folds over with its tip in the middle: `(3u⁴ + u²v, 4u³ + 2uv, v)`. It crosses itself at `v = -2u²`, at
    /// `u` and at `-u`. One pole is `off` (mm) from its place, square to the patch.
    pub(in crate::swept) fn folded(off: f64) -> HSurface {
        // The k-th power of u as the pole that has so many ends of its way for arguments.
        let power = |high: usize, k: usize| {
            let mut sums = [1.0, 0.0, 0.0, 0.0, 0.0];
            for i in 0..4 {
                let end = if i < high { HALF } else { -HALF };
                for j in (1..5).rev() {
                    sums[j] += end * sums[j - 1];
                }
            }
            sums[k] / [1.0, 4.0, 6.0, 4.0, 1.0][k]
        };
        let mut poles = Vec::new();
        for i in 0..5 {
            for v in [-HALF, HALF] {
                let u = |k: usize| power(i, k);
                let more = if (i, v < 0.0) == (1, true) { off } else { 0.0 };
                let p = [3.0 * u(4) + u(2) * v, 4.0 * u(3) + 2.0 * u(1) * v, v].map(|x| x * BEND);
                poles.push(Pnt::new(p[0] + more, p[1], p[2]));
            }
        }
        Arc::new(Surface::Bezier(BezierSurface::new(&poles, 2).unwrap()))
    }

    fn lines_of(surface: &HSurface) -> Vec<(Walked, Crossing)> {
        // None of its faces is held against the lines, so all of them are seen.
        let part = MakeBox::new(1.0, 1.0, 1.0).solid().unwrap();
        let grower = Grower::new(&part, 0.3, false).unwrap();
        let face = MakeFace::surface_bounds(surface, 0.0, 1.0, 0.0, 1.0, 1e-7).unwrap();
        let sheet = Sheet::new(0, face.face_result().unwrap()).unwrap();
        let adaptors = [sheet.adaptor().unwrap(), sheet.adaptor().unwrap()];
        let tracer = Tracer {
            grower: &grower,
            part: None,
            sheets: [&sheet, &sheet],
            two: Two::new(&adaptors[0], &adaptors[1], EXACT).unwrap(),
        };
        let start = [
            0.5 + 0.35,
            0.5 - 2.0 * 0.35 * 0.35,
            0.5 - 0.35,
            0.5 - 2.0 * 0.35 * 0.35,
        ];
        let p = tracer.two.ders(&start).unwrap().p;
        let lines = tracer.lines(&[(start, p)]);
        let with_curve = |line: Walked| {
            let x = curve_of(&tracer, &line.places).unwrap().unwrap();
            (line, x)
        };
        lines.into_iter().map(with_curve).collect()
    }

    #[test]
    fn a_line_ends_at_the_tip_of_its_fold() {
        // A millionth of a mm is what a spline strays by.
        for off in [0.0, 3e-6, -3e-6] {
            let surface = folded(off);
            let lines = lines_of(&surface);
            assert_eq!(lines.len(), 1, "{off}");
            let (line, x) = &lines[0];
            let k = line.on.iter().position(Option::is_some).unwrap();
            assert!(line.on[1 - k].is_none());
            let tip = [&line.places[0], &line.places[line.places.len() - 1]][k].0;
            assert_eq!([tip[0], tip[1]], [tip[2], tip[3]]);
            assert!(
                (tip[0] - 0.5).abs() < 1e-3 && (tip[1] - 0.5).abs() < 1e-3,
                "{off}: {tip:?}"
            );
            let on = line.on[k].unwrap();
            assert!(on.square[1] > 0.99, "{off}: {on:?}");
            for i in 0..=500 {
                let t = x.to * f64::from(i) / 500.0;
                let p = x.c.d0(t).unwrap();
                for at in &x.at {
                    let q = at.d0(t).unwrap();
                    let far = surface.d0(q.x(), q.y()).unwrap().distance(&p);
                    assert!(far < AT_ONE, "{off}: {far:e} at {t}");
                }
            }
        }
    }
}
