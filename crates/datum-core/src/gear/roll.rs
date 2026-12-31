//! Whether two gears on parallel shafts turn each other without digging in: their outlines rolled on each other. A ring
//! gear with too few teeth more than the gear in it is found so, whose tips meet beside the mesh, or a small pinion whose
//! roots lie where the tips of a wheel go.

use super::GearTeeth;
use crate::mechanism::gears::gcd;
use std::collections::BTreeMap;
use std::f64::consts::{PI, TAU};

/// The outline of a gear across its axis, tooth by tooth; of a ring that of its opening, space by space. Seen from the
/// axis nothing of it lies behind something else.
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
    /// The angle (rad) from the middle of the tooth, never falling, and the radius (mm).
    polar: Vec<[f64; 2]>,
    /// The same with that middle on `+X`.
    plane: Vec<[f64; 2]>,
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
        self.plane.len() == other.plane.len() && self.plane.iter().zip(&other.plane).all(near)
    }

    fn new(polar: Vec<[f64; 2]>) -> Tooth {
        let plane = polar.iter().map(|c| at(*c)).collect();
        Tooth { polar, plane }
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
    pub fn drawn(gear: &GearTeeth) -> Outline {
        let teeth = gear.teeth.max(1) as usize;
        let half = PI / teeth as f64;
        let outline: Vec<[f64; 2]> = gear.outline().iter().map(|p| [p.0, p.1]).collect();
        // (A tooth ends with the two inner corners of the gap behind it.)
        let each = outline.len() / teeth;
        let corner = |k: usize| outline[(k + outline.len() - 2) % outline.len()];
        let polar = |k: usize| {
            let [x, y] = corner(k);
            [y.atan2(x), x.hypot(y)]
        };
        let end = |k: usize, angle: f64| [angle, radius_on(corner(k), corner(k + 1), angle)];
        let mut tooth = vec![end(0, -half)];
        tooth.extend((1..=each).map(polar));
        tooth.push(end(each, half));
        Outline {
            kinds: vec![Tooth::new(tooth)],
            of: vec![0; teeth],
            ring: gear.ring,
        }
    }

    /// Around all of `sides`, those of each tooth. `tips`: how far each tooth reaches at most (of a ring: how far in).
    /// Nothing outside of the radii `room` is looked at.
    pub(crate) fn around(
        sides: Vec<Vec<Side>>,
        tips: &[f64],
        room: [f64; 2],
        ring: bool,
    ) -> Outline {
        let half = PI / sides.len() as f64;
        let mut kinds: Vec<Tooth> = Vec::new();
        let teeth = sides.into_iter().zip(tips);
        let of = teeth.map(|(sides, tip)| {
            let tooth = Tooth::around(sides, half, room, ring).cut(*tip, ring);
            let known = kinds.iter().position(|k| k.is_like(&tooth));
            known.unwrap_or_else(|| {
                kinds.push(tooth);
                kinds.len() - 1
            })
        });
        let of = of.collect();
        Outline { kinds, of, ring }
    }

    /// With every tooth as far out everywhere as any of them (in a ring: as far in).
    pub(crate) fn widest(&self) -> Outline {
        if self.kinds.len() == 1 {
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
        let radii = || gear.kinds.iter().flat_map(|k| &k.polar).map(|c| c[1]);
        let widest = radii()
            .filter_map(|r| self.window(own, r))
            .fold(0.0, f64::max);
        let far = widest + 0.5 * gear.pitch();
        let first = self.first(own, shift);
        let meeting = |k: i64| -> Meeting {
            // Where the mate has turned to when this tooth is there.
            let turned =
                -(self.angle[own] + k as f64 * gear.pitch()) * self.rate(1 - own) / self.rate(own);
            let facing = ((first - self.angle[1 - own] - turned) / mate.pitch()).round() as i64;
            let beside =
                std::array::from_fn(|j| mate.of[self.tooth(1 - own, facing + j as i64 - BESIDE)]);
            (gear.of[self.tooth(own, k)], beside)
        };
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
            let meeting = meeting(k);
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
                self.pass(own, &meeting, self.first(own, shift), turns, &mut deepest);
            }
        }
        Some(if deepest > enough { deepest } else { 0.0 })
    }

    /// Rolls one tooth of gear `own` past its mate.
    fn pass(
        &self,
        own: usize,
        (kind, beside): &Meeting,
        first: f64,
        turns: [f64; 2],
        deepest: &mut f64,
    ) {
        let d = self.distance;
        let [own_teeth, others] = [own, 1 - own].map(|k| self.gears[k].count());
        // (The mate turns so much for one turn of this gear.)
        let rate = -own_teeth / others;
        let ahead = if self.is_ahead(own) { 1.0 } else { -1.0 };
        // The mate sees where it is touched the other way, but for a ring and the gear in it.
        let facing = if self.ring(0) != self.ring(1) {
            1.0
        } else {
            -1.0
        };
        // The gears turn against each other about where their pitch circles touch.
        let rolls = d * (own_teeth / (own_teeth + others)).abs();
        for corner in &self.gears[own].kinds[*kind].polar {
            let (angle, r) = (self.seen(own, corner[0]), corner[1]);
            let Some(window) = self.window(own, r) else {
                continue;
            };
            let from = (-window - angle).max(turns[0]);
            let to = (window - angle).min(turns[1]);
            if from > to {
                continue;
            }
            let mut left = vec![(0.5 * (from + to), 0.5 * (to - from))];
            while let Some((turn, half)) = left.pop() {
                let [x, y] = at([turn + angle, r]);
                let mate = [facing * (x - ahead * d), facing * y];
                let seen = mate[1].atan2(mate[0]) - first - rate * turn;
                let depth = self.depth_in(1 - own, beside, seen, mate[0].hypot(mate[1]));
                *deepest = deepest.max(depth);
                // How far the corner gets against the mate over `half` more, either way.
                let far = (1.0 - rate).abs() * ((x - rolls).hypot(y) + r * half) * half;
                if depth + far > *deepest + DEPTH_MM {
                    left.push((turn - 0.5 * half, 0.5 * half));
                    left.push((turn + 0.5 * half, 0.5 * half));
                }
            }
        }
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
        let behind = here.polar.partition_point(|c| c[0] <= own_angle);
        let behind = behind.clamp(1, here.polar.len() - 1);
        let wall = radius_on(here.plane[behind - 1], here.plane[behind], own_angle);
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
        if (r < wall) != gear.ring {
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
        let least = self.plane.array_windows().map(to);
        least.fold(f64::INFINITY, f64::min).sqrt()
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
    let drawn = [a, b].map(Outline::drawn);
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
