//! Whether two gears on parallel shafts turn each other without digging in: their outlines rolled on each other. A ring
//! gear with too few teeth more than the gear in it is found so, whose tips meet beside the mesh, or a small pinion whose
//! roots lie where the tips of a wheel go.

use super::GearTeeth;
use crate::mechanism::gears::gcd;
use std::collections::BTreeMap;
use std::f64::consts::{PI, TAU};

/// The outline of a gear across its axis, tooth by tooth; of a ring that of its opening, space by space. A ray can meet an undercut flank more than once.
#[derive(Clone, Debug, PartialEq)]
pub struct Outline {
    /// The teeth (spaces) that differ.
    kinds: Vec<Tooth>,
    /// Which one each is, counted the way the gear turns from the one on its `+X`.
    of: Vec<usize>,
    ring: bool,
}

/// The corners from the middle of the gap before a tooth to that of the gap behind it, the way the gear turns.
#[derive(Clone, Debug, PartialEq)]
struct Tooth {
    /// The angle (rad) from the middle of the tooth, and the radius (mm).
    polar: Vec<[f64; 2]>,
    /// The same with that middle on `+X`.
    plane: Vec<[f64; 2]>,
    folded: bool,
    /// Bounding box of each successive group of edges, in the tooth frame.
    boxes: Vec<[[f64; 2]; 2]>,
}

fn at([angle, r]: [f64; 2]) -> [f64; 2] {
    [r * angle.cos(), r * angle.sin()]
}

/// The radius at which the line through `p` and `q` crosses the ray at `angle`.
pub(crate) fn radius_on(p: [f64; 2], q: [f64; 2], angle: f64) -> f64 {
    let (s, c) = angle.sin_cos();
    let d = [q[0] - p[0], q[1] - p[1]];
    let across = d[0] * s - d[1] * c;
    let t = match across.abs() > 1e-12 {
        true => ((p[1] * c - p[0] * s) / across).clamp(0.0, 1.0),
        // (A line along the ray: its middle.)
        false => 0.5,
    };
    (p[0] + t * d[0]) * c + (p[1] + t * d[1]) * s
}

/// A straight line between two angles (rad) about the axis, seen from the middle of a tooth.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Side {
    span: [f64; 2],
    /// Two points of it (mm).
    ends: [[f64; 2]; 2],
}

/// The part of the line from `p` to `q` between the angles `span`, for a tooth whose middle is at the angle `back`.
pub(crate) fn on_line(p: [f64; 2], q: [f64; 2], span: [f64; 2], back: f64) -> Side {
    let (s, c) = back.sin_cos();
    Side {
        span: span.map(|a| a - back),
        ends: [p, q].map(|[x, y]| [c * x + s * y, c * y - s * x]),
    }
}

/// Corners nearer to a straight line than that (mm) are none.
const STRAIGHT_MM: f64 = 1e-7;

impl Tooth {
    /// The outline that goes round all of `sides` from `-half` to `half`, in a ring inside of them all.
    fn around(mut sides: Vec<Side>, half: f64, room: [f64; 2], ring: bool) -> Tooth {
        let farther = |a: f64, b: f64| if ring { a.min(b) } else { a.max(b) };
        // Where nothing is.
        let bare = if ring { room[1] } else { room[0] };
        let mut stops: Vec<f64> = sides
            .iter()
            .flat_map(|s| s.span)
            .chain([-half, half])
            .collect();
        stops.retain(|a| a.abs() <= half);
        stops.sort_by(f64::total_cmp);
        stops.dedup_by(|b, a| *b - *a < 1e-10);
        sides.sort_by(|a, b| b.span[0].total_cmp(&a.span[0]));
        let mut now: Vec<Side> = Vec::new();
        let mut out: Vec<[f64; 2]> = Vec::new();
        for [lo, hi] in stops.array_windows() {
            let middle = 0.5 * (lo + hi);
            while sides.last().is_some_and(|s| s.span[0] < middle) {
                now.extend(sides.pop());
            }
            now.retain(|s| s.span[1] > middle);
            for angle in [*lo, *hi] {
                let radii = now.iter().map(|s| radius_on(s.ends[0], s.ends[1], angle));
                let there = radii.map(|r| r.clamp(room[0], room[1]));
                out.push([angle, there.fold(bare, farther)]);
            }
        }
        Tooth::new(straightened(out))
    }

    /// Whether two teeth are one, the kernel's rounding aside.
    fn is_like(&self, other: &Tooth) -> bool {
        let near = |(p, q): (&[f64; 2], &[f64; 2])| (p[0] - q[0]).hypot(p[1] - q[1]) < 1e-5;
        if self.plane.len() == other.plane.len() && self.plane.iter().zip(&other.plane).all(near) {
            return true;
        }
        // Walk both polylines at equal arc length. Between consecutive
        // stops the difference is affine, so both ends bound it.
        let (Some(mut p), Some(mut q)) =
            (self.plane.first().copied(), other.plane.first().copied())
        else {
            return false;
        };
        let (mut a, mut b) = (&self.plane[1..], &other.plane[1..]);
        let length = |p: [f64; 2], q: [f64; 2]| (p[0] - q[0]).hypot(p[1] - q[1]);
        let step =
            |p: [f64; 2], q: [f64; 2], k: f64| [p[0] + k * (q[0] - p[0]), p[1] + k * (q[1] - p[1])];
        while near((&p, &q)) {
            match (a.split_first(), b.split_first()) {
                (Some((&x, xs)), Some((&y, ys))) => {
                    let (l, r) = (length(p, x), length(q, y));
                    if l < r {
                        p = x;
                        a = xs;
                        q = step(q, y, l / r);
                    } else if r < l {
                        q = y;
                        b = ys;
                        p = step(p, x, r / l);
                    } else {
                        p = x;
                        q = y;
                        a = xs;
                        b = ys;
                    }
                }
                (None, _) => return b.iter().all(|v| near((&p, v))),
                (_, None) => return a.iter().all(|v| near((v, &q))),
            }
        }
        false
    }

    const GROUP: usize = 8;
    fn new(polar: Vec<[f64; 2]>) -> Tooth {
        let plane: Vec<_> = polar.iter().map(|c| at(*c)).collect();
        let folded = polar.array_windows().any(|[a, b]| a[0] > b[0] + 1e-12);
        let boxes = (0..plane.len().saturating_sub(1))
            .step_by(Self::GROUP)
            .map(|k| {
                let mut bounds = [plane[k]; 2];
                for v in &plane[k + 1..(k + Self::GROUP + 1).min(plane.len())] {
                    for (j, &x) in v.iter().enumerate() {
                        bounds[0][j] = bounds[0][j].min(x);
                        bounds[1][j] = bounds[1][j].max(x);
                    }
                }
                bounds
            })
            .collect();
        Tooth {
            polar,
            plane,
            folded,
            boxes,
        }
    }

    /// The material on a ray. Count all crossings past the point when
    /// the corner of the rack has cut back into the side of the tooth.
    fn contains(&self, angle: f64, r: f64) -> bool {
        if self.folded {
            let (s, c) = angle.sin_cos();
            let ray = |[x, y]: [f64; 2]| y * c - x * s;
            let mut inside = false;
            for &[a, b] in self.plane.array_windows() {
                let (u, v) = (ray(a), ray(b));
                if (u > 0.0) != (v > 0.0) {
                    let t = u / (u - v);
                    let x = a[0] + t * (b[0] - a[0]);
                    let y = a[1] + t * (b[1] - a[1]);
                    if x * c + y * s > r {
                        inside = !inside;
                    }
                }
            }
            return inside;
        }
        let behind = self
            .polar
            .partition_point(|c| c[0] <= angle)
            .clamp(1, self.polar.len() - 1);
        r < radius_on(self.plane[behind - 1], self.plane[behind], angle)
    }

    /// For an undercut, project the finished edges across the tooth
    /// instead of outwards. Bound the material on both sides at every
    /// edge endpoint. Between endpoints the upper envelope of lines is
    /// convex, the lower one concave.
    fn across(sides: &[Side], half: f64, room: [f64; 2]) -> Option<Tooth> {
        let mut lines: Vec<_> = sides
            .iter()
            .filter_map(|s| {
                let [p, q] = s.span.map(|a| at([a, radius_on(s.ends[0], s.ends[1], a)]));
                if (p[0] - q[0]).abs() < 1e-12 {
                    return None;
                }
                Some(if p[0] < q[0] { [p, q] } else { [q, p] })
            })
            .collect();
        // A helical triangle can meet the two sides of the sector
        // at slightly different radii. Close both seams to the same
        // inner disc before taking the transverse envelope.
        let inner = room[0] * half.cos();
        if inner <= 0.0 {
            return None;
        }
        for angle in [-half, half] {
            let outer = sides
                .iter()
                .filter(|s| s.span[0] <= angle + 1e-10 && s.span[1] >= angle - 1e-10)
                .map(|s| radius_on(s.ends[0], s.ends[1], angle))
                .reduce(f64::max)?;
            if outer <= room[0] + 1e-9 {
                return None;
            }
            lines.push([at([angle, room[0]]), at([angle, outer])]);
        }
        lines.sort_by(|a, b| b[0][0].total_cmp(&a[0][0]));
        let mut stops: Vec<f64> = lines.iter().flat_map(|[p, q]| [p[0], q[0]]).collect();
        stops.retain(|x| *x >= inner);
        stops.sort_by(f64::total_cmp);
        stops.dedup_by(|b, a| *b - *a < 1e-10);
        let (mut bottom, mut top) = (Vec::new(), Vec::new());
        let mut active: Vec<[[f64; 2]; 2]> = Vec::new();
        for &[x, y] in stops.array_windows() {
            let mid = 0.5 * (x + y);
            while lines.last().is_some_and(|l| l[0][0] < mid) {
                active.extend(lines.pop());
            }
            active.retain(|l| l[1][0] > mid);
            if active.is_empty() {
                return None;
            }
            for u in [x, y] {
                let mut low = f64::INFINITY;
                let mut high = f64::NEG_INFINITY;
                for &[p, q] in &active {
                    let v = p[1] + (u - p[0]) * (q[1] - p[1]) / (q[0] - p[0]);
                    low = low.min(v);
                    high = high.max(v);
                }
                let polar = |v: f64| [v.atan2(u), u.hypot(v)];
                bottom.push(polar(low));
                top.push(polar(high));
            }
        }
        // A cut through the root or a boundary that stops inside this
        // tooth needs the ordinary conservative envelope.
        let (p, q) = (bottom.first()?, top.first()?);
        if p[0] > -half + 1e-6 || q[0] < half - 1e-6 {
            return None;
        }
        bottom.extend(top.into_iter().rev());
        Some(Tooth::new(straightened(bottom)))
    }

    /// With nothing of it outside (in a ring: inside) the radius `tip`.
    fn cut(&self, tip: f64, ring: bool) -> Tooth {
        let past = |r: f64| (r > tip) != ring && r != tip;
        let mut out = Vec::with_capacity(self.polar.len() + 4);
        for (k, corner) in self.polar.iter().enumerate() {
            if let Some(before) = k.checked_sub(1).map(|k| self.polar[k]) {
                if past(before[1]) != past(corner[1]) {
                    out.push(crossing(self.plane[k - 1], self.plane[k], before[0], tip));
                }
            }
            out.push(match past(corner[1]) {
                true => [corner[0], tip],
                false => *corner,
            });
        }
        Tooth::new(out)
    }
}

/// Without the corners that lie on the straight line between those beside them.
fn straightened(corners: Vec<[f64; 2]>) -> Vec<[f64; 2]> {
    let mut out: Vec<[f64; 2]> = Vec::with_capacity(corners.len());
    for (k, corner) in corners.iter().enumerate() {
        let lies = |p: [f64; 2], q: [f64; 2], r: [f64; 2]| {
            let [p, q, r] = [p, q, r].map(at);
            let d = [r[0] - p[0], r[1] - p[1]];
            let long = d[0].hypot(d[1]);
            let e = [q[0] - p[0], q[1] - p[1]];
            let along = (e[0] * d[0] + e[1] * d[1]) / long.max(f64::MIN_POSITIVE);
            let off = (e[0] * d[1] - e[1] * d[0]).abs() / long.max(f64::MIN_POSITIVE);
            match long < STRAIGHT_MM {
                true => e[0].hypot(e[1]) < STRAIGHT_MM,
                false => off < STRAIGHT_MM && along >= -STRAIGHT_MM && along <= long + STRAIGHT_MM,
            }
        };
        if let (Some(before), Some(next)) = (out.last(), corners.get(k + 1)) {
            if lies(*before, *corner, *next) {
                continue;
            }
        }
        out.push(*corner);
    }
    out
}

/// Where the line from `p` (at the angle `from`) to `q` crosses the circle of radius `r` (one of them inside it).
fn crossing(p: [f64; 2], q: [f64; 2], from: f64, r: f64) -> [f64; 2] {
    let radius = |t: f64| (p[0] + t * (q[0] - p[0])).hypot(p[1] + t * (q[1] - p[1]));
    let out = radius(1.0) > radius(0.0);
    let (mut lo, mut hi) = (0.0, 1.0);
    for _ in 0..50 {
        let mid = 0.5 * (lo + hi);
        match (radius(mid) > r) == out {
            true => hi = mid,
            false => lo = mid,
        }
    }
    let [x, y] = [p[0] + hi * (q[0] - p[0]), p[1] + hi * (q[1] - p[1])];
    let turn = (p[0] * y - p[1] * x).atan2(p[0] * x + p[1] * y);
    [from + turn, r]
}

impl Outline {
    /// Of a gear as it is drawn.
    pub fn drawn(gear: &GearTeeth) -> Option<Outline> {
        let points = super::smooth::samples(*gear).ok()?;
        let teeth = gear.teeth as usize;
        let half = PI / teeth as f64;
        let mut polar: Vec<_> = points[..=points.len() / teeth]
            .iter()
            .map(|&(x, y)| [y.atan2(x), x.hypot(y)])
            .collect();
        polar[0][0] = -half;
        if let Some(last) = polar.last_mut() {
            last[0] = half;
        }
        let tooth = Tooth::new(polar);
        Some(Outline {
            kinds: vec![tooth],
            of: vec![0; teeth],
            ring: gear.ring,
        })
    }

    /// Around all of `sides`, those of each tooth. `tips`: how far each tooth reaches at most (of a ring: how far in).
    /// Nothing outside of the radii `room` is looked at.
    pub(crate) fn around(
        sides: Vec<Vec<Side>>,
        tips: &[f64],
        room: [f64; 2],
        gear: &GearTeeth,
    ) -> Outline {
        let count = sides.len();
        let folded = !gear.ring && super::smooth::Flank::new(*gear).is_ok_and(|f| f.undercut());
        let teeth = sides.into_iter().zip(tips.iter().copied());
        Self::collect(count, teeth.enumerate().collect(), room, gear.ring, folded)
    }

    /// The same of a gear with `count` teeth of which only those are there that `teeth` has.
    pub(crate) fn some(
        count: usize,
        teeth: BTreeMap<usize, (Vec<Side>, f64)>,
        room: [f64; 2],
        ring: bool,
    ) -> Outline {
        Self::collect(count, teeth, room, ring, false)
    }

    fn collect(
        count: usize,
        teeth: BTreeMap<usize, (Vec<Side>, f64)>,
        room: [f64; 2],
        ring: bool,
        folded: bool,
    ) -> Outline {
        let half = PI / count as f64;
        let mut kinds: Vec<Tooth> = Vec::new();
        let mut kind = |tooth: Tooth| {
            let known = kinds.iter().position(|k| k.is_like(&tooth));
            known.unwrap_or_else(|| {
                kinds.push(tooth);
                kinds.len() - 1
            })
        };
        let bare = teeth.len() < count;
        let mut of = match bare {
            true => vec![kind(Tooth::around(Vec::new(), half, room, ring)); count],
            false => vec![0; count],
        };
        for (k, (sides, tip)) in teeth {
            let across = folded.then(|| Tooth::across(&sides, half, room)).flatten();
            let whole = across.unwrap_or_else(|| Tooth::around(sides, half, room, ring));
            of[k] = kind(whole.cut(tip, ring));
        }
        Outline { kinds, of, ring }
    }

    /// Material on the selected tooth, at an angle from its middle.
    /// A radial upper bound alone fills an undercut.
    pub(crate) fn at_tooth(&self, number: usize, angle: f64, radius: f64) -> bool {
        self.kinds[self.of[number]].contains(angle, radius)
    }

    pub(crate) fn same_tooth(&self, a: usize, b: usize) -> bool {
        self.of[a] == self.of[b]
    }

    pub(crate) fn uniform(&self) -> bool {
        self.kinds.len() == 1
    }

    /// With every tooth as far out everywhere as any of them (in a ring: as far in).
    pub(crate) fn widest(&self) -> Outline {
        if self.uniform() {
            return self.clone();
        }
        let sides = self.kinds.iter().flat_map(|k| {
            let ends = k.polar.array_windows().zip(k.plane.array_windows());
            ends.filter(|([a, b], _)| b[0] - a[0] > 1e-12)
                .map(|([a, b], [p, q])| Side {
                    span: [a[0], b[0]],
                    ends: [*p, *q],
                })
        });
        let half = 0.5 * self.pitch();
        let all = Tooth::around(sides.collect(), half, [0.0, f64::INFINITY], self.ring);
        Outline {
            kinds: vec![all],
            of: vec![0; self.of.len()],
            ring: self.ring,
        }
    }

    /// With its tips turned to the radius `tip` (mm) where they reach farther.
    pub fn with_tips(&self, tip: f64) -> Outline {
        Outline {
            kinds: self.kinds.iter().map(|k| k.cut(tip, self.ring)).collect(),
            of: self.of.clone(),
            ring: self.ring,
        }
    }

    /// The radius (mm) of its farthest tip, of a ring of the one nearest to the axis.
    pub fn tips(&self) -> f64 {
        let radii = self.kinds.iter().flat_map(|k| &k.polar).map(|c| c[1]);
        match self.ring {
            true => radii.fold(f64::INFINITY, f64::min),
            false => radii.fold(0.0, f64::max),
        }
    }

    /// Its teeth, those of a ring negative.
    fn count(&self) -> f64 {
        self.of.len() as f64 * if self.ring { -1.0 } else { 1.0 }
    }

    fn pitch(&self) -> f64 {
        TAU / self.of.len() as f64
    }
}

/// Two outlines that roll on each other. All angles in rad about the axis of the first gear.
pub struct Rolling<'a> {
    pub gears: [&'a Outline; 2],
    /// The distance of the axes (mm).
    pub distance: f64,
    /// Where the tooth (space) on `+X` of each gear stands from where the gears touch: beyond the other axis, or away
    /// from it, where that is a ring's.
    pub angle: [f64; 2],
    /// Whether the second gear is seen from its other face.
    pub over: bool,
}

/// How many teeth of the mate, to either side of the one that a tooth meets, its corners can come to.
const BESIDE: i64 = 2;

/// Which tooth passes, and which ones of the mate stand round it.
type Meeting = (usize, [usize; 2 * BESIDE as usize + 1]);

/// How far (mm) the depth that is told may be too small.
const DEPTH_MM: f64 = 1e-4;

/// The most teeth that are rolled through the mesh.
const MOST_PASSES: f64 = 1e6;

/// What the corners of two gears do that go into the mate when one gear pushes the other, the play all on one side.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Pushed {
    /// They push the driven gear ahead of where the flanks would hold it, by up to so much (mm along the pitch circles).
    Ahead(f64),
    /// One meets a face that goes round with its gear and gives way to nothing, such as the end of a tooth: the driven gear
    /// would have to be so much (mm) ahead at once.
    Stuck(f64),
}

/// The friction (tangent) against which a corner still has to push the driven gear aside.
const FRICTION: f64 = 0.5;

/// A corner this deep (mm) in the mate touches it.
const TOUCHES_MM: f64 = 1e-6;

/// The steps out of the mate at one place: so many by what the depth says at least, then as many over the whole play.
const MOST_STEPS_OUT: usize = 400;

/// How many places of a tooth pitch are looked at, and into how many parts the way between two of them is cut where the
/// gears move against each other in it.
const PLACES: f64 = 400.0;
const PARTS: f64 = 64.0;

/// A corner of a gear on its way past the mate.
#[derive(Clone, Copy, Debug)]
struct Corner {
    own: usize,
    /// The teeth of the mate round the one that it meets.
    beside: [usize; 2 * BESIDE as usize + 1],
    angle: f64,
    r: f64,
    /// The turns of its gear in which it is where the mate has teeth.
    turns: [f64; 2],
}

/// The corners of a tooth that go too deep into the mate while it passes. Its gear has turned by `from + rate · τ` from where
/// the tooth is where the gears touch, when the first gear has by `τ`.
struct Passing<'a> {
    corners: &'a [Corner],
    from: f64,
    rate: f64,
}

impl Rolling<'_> {
    fn ring(&self, gear: usize) -> bool {
        self.gears[gear].ring
    }

    /// The turn of gear `own` for one of the first gear.
    fn rate(&self, own: usize) -> f64 {
        match own {
            0 => 1.0,
            _ => -self.gears[0].count() / self.gears[1].count(),
        }
    }

    /// Whether the mate's axis lies on the side where gear `own` touches it.
    fn is_ahead(&self, own: usize) -> bool {
        self.ring(own) || !self.ring(1 - own)
    }

    /// The angles (to either side of where the gears touch) at which a corner `r` mm from the axis of gear `own` is where
    /// the mate has teeth.
    fn window(&self, own: usize, r: f64) -> Option<f64> {
        let (d, reach) = (self.distance, self.gears[1 - own].tips());
        let cos = (r * r + d * d - reach * reach) / (2.0 * r * d).max(f64::MIN_POSITIVE);
        let cos = if self.is_ahead(own) { cos } else { -cos };
        (cos < 1.0).then(|| cos.max(-1.0).acos())
    }

    /// The number of the tooth of gear `own` that is the `k`-th from the one on `+X`, the way the first gear turns.
    fn tooth(&self, own: usize, k: i64) -> usize {
        let k = if own == 1 && self.over { -k } else { k };
        k.rem_euclid(self.gears[own].of.len() as i64) as usize
    }

    /// The angle (to either side of where the gears touch) up to which a tooth of gear `own` can be where the mate has some.
    fn far(&self, own: usize) -> f64 {
        let gear = self.gears[own];
        let radii = gear.kinds.iter().flat_map(|k| &k.polar).map(|c| c[1]);
        let windows = radii.filter_map(|r| self.window(own, r));
        windows.fold(0.0, f64::max) + 0.5 * gear.pitch()
    }

    /// The `k`-th tooth of gear `own` and those that it meets.
    fn meeting(&self, own: usize, shift: f64, k: i64) -> Meeting {
        let (gear, mate) = (self.gears[own], self.gears[1 - own]);
        // Where the mate has turned to when this tooth is there.
        let turned =
            -(self.angle[own] + k as f64 * gear.pitch()) * self.rate(1 - own) / self.rate(own);
        let first = self.first(own, shift);
        let facing = ((first - self.angle[1 - own] - turned) / mate.pitch()).round() as i64;
        let beside =
            std::array::from_fn(|j| mate.of[self.tooth(1 - own, facing + j as i64 - BESIDE)]);
        (gear.of[self.tooth(own, k)], beside)
    }

    /// The teeth of gear `own` that pass where the gears touch while the first gear turns over `way` (`None`: any
    /// angle), each with the turns of its gear in which it does so, counted from its middle. Each kind of meeting once
    /// where it is not at an end of the way. `None`: too many.
    fn passes(
        &self,
        own: usize,
        shift: f64,
        way: Option<[f64; 2]>,
    ) -> Option<Vec<(Meeting, [f64; 2])>> {
        let (gear, mate) = (self.gears[own], self.gears[1 - own]);
        let any = [f64::NEG_INFINITY, f64::INFINITY];
        let far = self.far(own);
        let of_way = way.map(|w| {
            let ends = w.map(|t| t * self.rate(own) + self.angle[own]);
            [ends[0].min(ends[1]), ends[0].max(ends[1])]
        });
        let (from, to) = match of_way {
            None if mate.kinds.len() == 1 => (0.0, gear.of.len() as f64),
            None => {
                let [a, b] = [gear, mate].map(|g| g.of.len() as i128);
                (0.0, (a / gcd(a, b) * b) as f64)
            }
            Some([lo, hi]) => (
                ((-far - hi) / gear.pitch()).floor(),
                ((far - lo) / gear.pitch()).ceil() + 1.0,
            ),
        };
        if !(to - from).is_finite() || to - from > MOST_PASSES {
            return None;
        }
        let mut whole: BTreeMap<Meeting, ()> = BTreeMap::new();
        let mut out = Vec::new();
        for k in from as i64..to as i64 {
            let at = k as f64 * gear.pitch();
            let turns = of_way.map_or(any, |w| w.map(|x| x + at));
            if turns[1] < -far || turns[0] > far {
                continue;
            }
            let meeting = self.meeting(own, shift, k);
            if turns[0] > -far || turns[1] < far {
                out.push((meeting, turns));
            } else if whole.insert(meeting, ()).is_none() {
                out.push((meeting, any));
            }
        }
        Some(out)
    }

    /// Where a tooth of the mate stands when one of gear `own` is where the gears touch.
    fn first(&self, own: usize, shift: f64) -> f64 {
        let gap = if self.ring(0) != self.ring(1) {
            0.0
        } else {
            PI
        };
        (shift - gap) / self.gears[1 - own].count()
    }

    /// The radius (mm) of the farthest tip of gear `own` (of a ring: the one nearest to its axis) that passes the line
    /// between the axes while the first gear turns over `way`. `None`: none does, or too many teeth pass.
    pub fn tip_between(&self, own: usize, way: Option<[f64; 2]>) -> Option<f64> {
        let radii = self
            .passes(own, 0.0, way)?
            .into_iter()
            .flat_map(|((kind, _), turns)| {
                let corners = self.gears[own].kinds[kind].polar.iter();
                corners
                    .filter(move |c| {
                        turns[0] <= -self.seen(own, c[0]) && -self.seen(own, c[0]) <= turns[1]
                    })
                    .map(|c| c[1])
            });
        match self.ring(own) {
            true => radii.reduce(f64::min),
            false => radii.reduce(f64::max),
        }
    }

    /// An angle on gear `own`, seen from the side of the first gear's `+Z`.
    fn seen(&self, own: usize, angle: f64) -> f64 {
        if own == 1 && self.over {
            -angle
        } else {
            angle
        }
    }

    /// How deep (mm, up to 0.0001 less) the deepest corner of one gear lies in the other one while the first gear turns
    /// over `way` (`None`: any angle). What is not deeper than `enough` is not told apart from 0. `shift`: how far the
    /// gears stand from where a tooth of the one is in the middle of a gap of the other one, as the turn of either times
    /// its teeth. `None`: too many teeth pass.
    pub fn depth(&self, shift: f64, way: Option<[f64; 2]>, enough: f64) -> Option<f64> {
        let mut deepest = enough;
        for own in [0, 1] {
            for (meeting, turns) in self.passes(own, shift, way)? {
                for corner in self.corners(own, &meeting, turns) {
                    self.pass(&corner, self.first(own, shift), &mut deepest);
                }
            }
        }
        Some(if deepest > enough { deepest } else { 0.0 })
    }

    /// The corners of a tooth of gear `own` that come where the mate has teeth in `turns`.
    fn corners<'a>(
        &'a self,
        own: usize,
        (kind, beside): &'a Meeting,
        turns: [f64; 2],
    ) -> impl Iterator<Item = Corner> + 'a {
        let corners = self.gears[own].kinds[*kind].polar.iter();
        corners.filter_map(move |corner| {
            let (angle, r) = (self.seen(own, corner[0]), corner[1]);
            let window = self.window(own, r)?;
            let turns = [
                (-window - angle).max(turns[0]),
                (window - angle).min(turns[1]),
            ];
            (turns[0] <= turns[1]).then_some(Corner {
                own,
                beside: *beside,
                angle,
                r,
                turns,
            })
        })
    }

    /// How deep (mm) a corner lies in the mate when its gear has turned by `turn` and the mate stands at `mate`, how far it
    /// is from the mate's axis, and how far from where the pitch circles touch.
    fn place(&self, corner: &Corner, turn: f64, mate: f64) -> [f64; 3] {
        let (own, d) = (corner.own, self.distance);
        let ahead = if self.is_ahead(own) { 1.0 } else { -1.0 };
        // The mate sees where it is touched the other way, but for a ring and the gear in it.
        let facing = if self.ring(0) != self.ring(1) {
            1.0
        } else {
            -1.0
        };
        let [x, y] = at([turn + corner.angle, corner.r]);
        let seen = [facing * (x - ahead * d), facing * y];
        let from_axis = seen[0].hypot(seen[1]);
        let angle = seen[1].atan2(seen[0]) - mate;
        let depth = self.depth_in(1 - own, &corner.beside, angle, from_axis);
        // The gears turn against each other about where their pitch circles touch.
        [depth, from_axis, (x - self.rolls_at(own)).hypot(y)]
    }

    /// How far (mm along the pitch circles) the gears stand off each other for a `shift` of 1.
    fn along_pitch(&self) -> f64 {
        self.distance / (self.gears[0].count() + self.gears[1].count()).abs()
    }

    /// The radius (mm) at which gear `own` rolls on the other one.
    fn rolls_at(&self, own: usize) -> f64 {
        let [own_teeth, others] = [own, 1 - own].map(|k| self.gears[k].count());
        self.distance * (own_teeth / (own_teeth + others)).abs()
    }

    /// The turn of the mate for one of gear `own`.
    fn mate_rate(&self, own: usize) -> f64 {
        -self.gears[own].count() / self.gears[1 - own].count()
    }

    /// Rolls a corner past the mate, which stands at `first` when the corner's tooth is where the gears touch.
    fn pass(&self, corner: &Corner, first: f64, deepest: &mut f64) {
        let rate = self.mate_rate(corner.own);
        let [from, to] = corner.turns;
        let mut left = vec![(0.5 * (from + to), 0.5 * (to - from))];
        while let Some((turn, half)) = left.pop() {
            let [depth, _, away] = self.place(corner, turn, first + rate * turn);
            *deepest = deepest.max(depth);
            // How far the corner gets against the mate over `half` more, either way.
            let far = (1.0 - rate).abs() * (away + corner.r * half) * half;
            if depth + far > *deepest + DEPTH_MM {
                left.push((turn - 0.5 * half, 0.5 * half));
                left.push((turn + 0.5 * half, 0.5 * half));
            }
        }
    }

    /// What the corners do that go deeper than `enough` (mm) into the mate with the gears `shift` off the middle of their
    /// play (as in [`Self::depth`]), where one gear pushes the other at that end of it, whichever does and whichever way
    /// they turn. `None`: too many teeth pass.
    pub fn pushed(&self, shift: f64, way: Option<[f64; 2]>, enough: f64) -> Option<Pushed> {
        let any = [f64::NEG_INFINITY, f64::INFINITY];
        let pitch = self.gears[0].pitch();
        let count = |k: usize| self.gears[k].of.len() as i128;
        let (from, to) = match way {
            Some([lo, hi]) => (lo / pitch, hi / pitch),
            None if self.gears.iter().all(|g| g.kinds.len() == 1) => (0.0, 1.0),
            None => (0.0, (count(0) / gcd(count(0), count(1)) * count(1)) as f64),
        };
        if !(to - from).is_finite() || to - from > MOST_PASSES {
            return None;
        }
        // Where the tooth `k` of either gear is for a turn of the first one, the second one standing by `shift`.
        let from_of = |own: usize, k: i64| {
            let k = k as f64 * self.gears[own].pitch();
            match own {
                0 => self.angle[0] + k,
                _ => {
                    let drawn = self.angle[1];
                    let there = self.first(0, shift) + self.rate(1) * self.angle[0];
                    let mate = self.gears[1].pitch();
                    there - ((there - drawn) / mate).round() * mate + k
                }
            }
        };
        let mut deep: BTreeMap<(usize, Meeting), Vec<Corner>> = BTreeMap::new();
        let mut known: BTreeMap<Vec<(usize, Meeting)>, ()> = BTreeMap::new();
        let mut ahead: f64 = 0.0;
        for cell in from.floor() as i64..to.ceil() as i64 {
            let whole = [cell as f64 * pitch, (cell + 1) as f64 * pitch];
            // (A little more than a pitch, so that nothing happens between two of them.)
            let begins = whole[0] - 0.02 * pitch;
            let [least, most] = way.unwrap_or(any);
            let part = [begins.max(least), whole[1].min(most)];
            let mut teeth: Vec<(usize, Meeting, f64)> = Vec::new();
            for own in [0, 1] {
                let (far, rate) = (self.far(own), self.rate(own));
                let turned = part.map(|turn| from_of(own, 0) + rate * turn);
                let ends = [turned[0].min(turned[1]), turned[0].max(turned[1])];
                let each = self.gears[own].pitch();
                let first = ((-far - ends[1]) / each).ceil() as i64;
                let last = ((far - ends[0]) / each).floor() as i64;
                let there =
                    (first..=last).map(|k| (own, self.meeting(own, shift, k), from_of(own, k)));
                teeth.extend(there);
            }
            for (own, meeting, _) in &teeth {
                deep.entry((*own, *meeting)).or_insert_with(|| {
                    let mut corners: Vec<Corner> = self.corners(*own, meeting, any).collect();
                    corners.retain(|corner| {
                        let mut deepest = enough;
                        self.pass(corner, self.first(*own, shift), &mut deepest);
                        deepest > enough
                    });
                    corners
                });
            }
            let is_whole = part == [begins, whole[1]];
            let kinds = teeth.iter().map(|(own, meeting, _)| (*own, *meeting));
            if is_whole && known.insert(kinds.collect(), ()).is_some() {
                continue;
            }
            let passing: Vec<Passing> = (teeth.iter())
                .map(|(own, meeting, from)| Passing {
                    corners: &deep[&(*own, *meeting)],
                    from: *from,
                    rate: self.rate(*own),
                })
                .filter(|p| !p.corners.is_empty())
                .collect();
            if passing.is_empty() {
                continue;
            }
            for on in [1.0, -1.0] {
                match self.push(&passing, part, shift, on, enough) {
                    Pushed::Ahead(by) => ahead = ahead.max(by),
                    stuck => return Some(stuck),
                }
            }
        }
        Some(Pushed::Ahead(ahead))
    }

    /// Follows the corners while the first gear turns over `part` the way `on`. How far the driven gear has to be ahead for all
    /// to be out of the mate may grow with the way that a corner makes against it: by no more than what a face lets it that
    /// can still be pushed aside against [`FRICTION`].
    fn push(
        &self,
        passing: &[Passing],
        part: [f64; 2],
        shift: f64,
        on: f64,
        enough: f64,
    ) -> Pushed {
        let whole = part[1] - part[0];
        let start = if on > 0.0 { part[0] } else { part[1] };
        let there = |gone: f64| self.ahead(passing, start + on * gone, shift, on);
        let whole_play = 2.0 * shift.abs() * self.along_pitch();
        let steepest = 1.0f64.hypot(1.0 / FRICTION);
        let most = self.gears[0].pitch() / PLACES;
        let least = most / PARTS;
        // (Where the way begins the driven gear is ahead already.)
        let (mut may, _) = there(0.0);
        let (mut gone, mut step, mut ahead) = (0.0, most, may);
        while gone < whole {
            let next = (gone + step).min(whole);
            let (by, speed) = there(next);
            let let_by = may + steepest * speed * (next - gone);
            if by > let_by + enough {
                // (Up to where it is out of that face.)
                let (mut by, mut at) = (by, next);
                while at < whole {
                    at += least;
                    let (more, speed) = there(at);
                    if more <= by + steepest * speed * least || more >= whole_play {
                        break;
                    }
                    by = more;
                }
                return Pushed::Stuck(by);
            }
            if by - may > 0.5 * enough && step > least {
                step *= 0.5;
                continue;
            }
            ahead = ahead.max(by);
            may = by.min(let_by);
            gone = next;
            step = (2.0 * step).min(most);
        }
        Pushed::Ahead(ahead)
    }

    /// How far (mm along the pitch circles) the driven gear has to be ahead for all corners to be out of the mate where the
    /// first gear, turning the way `on`, has turned by `turn`; and how fast the corner that asks for it goes against the
    /// mate (mm for a turn of 1).
    fn ahead(&self, passing: &[Passing], turn: f64, shift: f64, on: f64) -> (f64, f64) {
        // The gear that lags at this end of the play is the driven one.
        let driven = if self.gears[0].count() * on * shift < 0.0 {
            0
        } else {
            1
        };
        let mut most = (0.0, 0.0);
        for tooth in passing {
            let own_turn = tooth.from + tooth.rate * turn;
            for corner in tooth.corners {
                if !(corner.turns[0] <= own_turn && own_turn <= corner.turns[1]) {
                    continue;
                }
                let rate = self.mate_rate(corner.own);
                let mate = self.first(corner.own, shift) + rate * own_turn;
                let by = self.out_of(corner, own_turn, mate, driven, shift);
                if by > most.0 {
                    let [_, _, away] = self.place(corner, own_turn, mate);
                    most = (by, (tooth.rate * (1.0 - rate)).abs() * away);
                }
            }
        }
        most
    }

    /// How far (mm along the pitch circles, up to twice the way to the middle of the play) the gear `driven` has to be ahead
    /// for one corner to be out of the mate.
    fn out_of(&self, corner: &Corner, turn: f64, mate: f64, driven: usize, shift: f64) -> f64 {
        let long = self.along_pitch();
        let most = 2.0 * shift.abs() * long;
        let teeth = self.gears[driven].count();
        let at = |by: f64| {
            let turned = -shift.signum() * by / long / teeth;
            let [depth, from_axis, _] = match driven == corner.own {
                true => self.place(corner, turn + turned, mate),
                false => self.place(corner, turn, mate + turned),
            };
            (depth, from_axis)
        };
        // No nearer than its depth is it out of there, but just below a face that it goes along it may have far to go.
        let (mut within, mut by) = (0.0, 0.0);
        for step in 0..2 * MOST_STEPS_OUT {
            let (depth, from_axis) = at(by);
            if depth <= TOUCHES_MM {
                return match step > MOST_STEPS_OUT {
                    true => Self::edge_of(within, by, |by| at(by).0),
                    false => by,
                };
            }
            let lever = match driven == corner.own {
                true => corner.r,
                false => from_axis,
            };
            let least = match step >= MOST_STEPS_OUT {
                true => most / MOST_STEPS_OUT as f64,
                false => 0.0,
            };
            within = by;
            by += (depth * self.rolls_at(driven) / lever)
                .max(DEPTH_MM)
                .max(least);
            if by >= most {
                break;
            }
        }
        most
    }

    /// Where between `within` the mate and `out` of it a corner comes out, by its `depth` at each place.
    fn edge_of(mut within: f64, mut out: f64, depth: impl Fn(f64) -> f64) -> f64 {
        while out - within > DEPTH_MM {
            let middle = 0.5 * (within + out);
            match depth(middle) <= TOUCHES_MM {
                true => out = middle,
                false => within = middle,
            }
        }
        out
    }

    /// How deep (mm) a point lies in gear `own`, negative outside of it: `r` mm from its axis and `angle` from the middle
    /// one of the teeth `beside`.
    fn depth_in(&self, own: usize, beside: &[usize], angle: f64, r: f64) -> f64 {
        let gear = self.gears[own];
        let pitch = gear.pitch();
        let near = (angle / pitch).round();
        let angle = angle - near * pitch;
        let tooth = |k: i64| {
            let k = (near as i64 + k).clamp(-BESIDE, BESIDE) + BESIDE;
            &gear.kinds[beside[k as usize]]
        };
        let own_angle = self.seen(own, angle);
        let here = tooth(0);
        let mut least = here.from(at([own_angle, r]));
        for side in [1, -1] {
            // (To where the next tooth begins.)
            let to = 0.5 * pitch - side as f64 * angle;
            let away = if to < 0.5 * PI { r * to.sin() } else { r };
            if away < least {
                let from_it = self.seen(own, angle - side as f64 * pitch);
                least = least.min(tooth(side).from(at([from_it, r])));
            }
        }
        if here.contains(own_angle, r) != gear.ring {
            least
        } else {
            -least
        }
    }
}

impl Tooth {
    /// How far (mm) a point is from the outline.
    fn from(&self, p: [f64; 2]) -> f64 {
        let to = |[a, b]: &[[f64; 2]; 2]| {
            let d = [b[0] - a[0], b[1] - a[1]];
            let q = [p[0] - a[0], p[1] - a[1]];
            let long = (d[0] * d[0] + d[1] * d[1]).max(f64::MIN_POSITIVE);
            let t = ((q[0] * d[0] + q[1] * d[1]) / long).clamp(0.0, 1.0);
            let off = [q[0] - t * d[0], q[1] - t * d[1]];
            off[0] * off[0] + off[1] * off[1]
        };
        let mut least = f64::INFINITY;
        for (k, [lo, hi]) in self.boxes.iter().enumerate() {
            let [dx, dy] = [0, 1].map(|i| (lo[i] - p[i]).max(p[i] - hi[i]).max(0.0));
            if dx * dx + dy * dy >= least {
                continue;
            }
            let i = k * Self::GROUP;
            let block = &self.plane[i..(i + Self::GROUP + 1).min(self.plane.len())];
            least = block.array_windows().map(to).fold(least, f64::min);
        }
        least.sqrt()
    }
}

/// How deep (mm) the drawn teeth of `a` and `b` go into each other when their axes stand `distance` (mm) apart and they roll
/// on each other, the play in equal parts on both flanks. Their sections are looked at, not their width. `None`: two
/// ring gears, or no distance.
pub fn dig(a: &GearTeeth, b: &GearTeeth, distance: f64) -> Option<f64> {
    if (a.ring && b.ring)
        || !(distance.is_finite() && distance >= 0.0)
        || a.teeth == b.teeth && a.ring != b.ring
    {
        return None;
    }
    let drawn = [Outline::drawn(a)?, Outline::drawn(b)?];
    let rolling = Rolling {
        gears: [&drawn[0], &drawn[1]],
        distance,
        angle: [0.0; 2],
        over: false,
    };
    rolling.depth(0.0, None, 0.0)
}

#[cfg(test)]
mod tests;
