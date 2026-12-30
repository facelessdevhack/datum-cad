//! Where the curves are cut before they are laid into the map: until chords lie to each other as their curves do.

use std::collections::{BTreeMap, BTreeSet};
use std::f64::consts::TAU;
use std::sync::atomic::{AtomicBool, Ordering::Relaxed};

use occt_geom::{remainder, Curve as Geometry};
use occt_gp::Circ;

use super::map::{cross, each_block, each_short, on_stretch, way};
use super::mend::Post;
use super::{distance, Curve, Grid, Step, Stop, Sweep, Vec2};

/// With more curves there are too many chords to match them all.
const MANY: usize = 20_000;

fn turned(a: f64) -> f64 {
    a - TAU * (a / TAU).floor()
}

/// The circle of an edge that is one, round an upright axis.
pub(super) fn upright_circle(k: &Curve) -> Option<Circ> {
    match k.c.as_deref() {
        Some(Geometry::Circle(c)) => Some(c.circ()),
        _ => None,
    }
    .filter(|c| c.axis().direction().z().abs() >= 1. - 1e-15)
}

/// Sorts numbers, and leaves out those less than `least` after the one before.
fn sorted_apart(mut x: Vec<f64>, least: f64) -> Vec<f64> {
    x.sort_by(f64::total_cmp);
    x.dedup_by(|b, a| *b - *a < least);
    x
}

/// The same curves of the map are cut at the same places: then they share their chords and need not be told apart, which
/// would take 100,000 places a circle.
impl Sweep {
    /// The round edges of one upright cylinder all lie on one circle in the map: cuts them at the same angles. Fills `ring`.
    pub(super) fn cut_rings_alike(&mut self) {
        self.ring = vec![None; self.curves.len()];
        let mut rings: BTreeMap<[i64; 3], Vec<usize>> = BTreeMap::new();
        for i in 0..self.curves.len() {
            let k = &self.curves[i];
            if k.fold {
                continue;
            }
            if let Some(c) = upright_circle(k).filter(|_| !k.held) {
                let k = &mut self.curves[i];
                k.middle = [c.location().x(), c.location().y()];
                k.radius = c.radius();
            } else if !k.held {
                continue;
            } else {
                let clear = self.clear_places(k);
                let goes_round = self.goes_round(k, &clear);
                let k = &mut self.curves[i];
                if !goes_round {
                    k.held = false;
                    continue;
                }
                k.base = clear;
            }
            let k = &self.curves[i];
            let name = [k.middle[0], k.middle[1], k.radius].map(|x| (x * 1e7).round() as i64);
            rings.entry(name).or_default().push(i);
        }
        let mut number = 0;
        for ring in rings.into_values().filter(|r| r.len() > 1) {
            let mut at: Vec<f64> = (0..16).map(|j| TAU * j as f64 / 16.).collect();
            for &i in &ring {
                let k = &self.curves[i];
                at.extend([k.ta, k.tb].map(|t| turned(self.angle_on(k, t))));
            }
            let at = sorted_apart(at, 1e-10);
            for i in ring {
                self.curves[i].base = self.cut_at_angles(&self.curves[i], &at);
                self.ring[i] = Some(number);
            }
            number += 1;
        }
        if self.curves.len() <= MANY {
            self.cut_copies_alike(number);
        }
    }
    /// The places that an edge on a circle is first cut at, but only those that are another point of the map than the one
    /// before and than its end. An edge that a hole across leaves in the cylinder stands upright where it turns back: its
    /// end and a knot beside it can be 1e-9 apart along the edge and not even 1e-12 round the circle, which says nothing
    /// about its way.
    fn clear_places(&self, k: &Curve) -> Vec<f64> {
        let mut places = vec![k.ta];
        let mut last = k.ta;
        for &t in &k.base {
            if [last, k.tb].iter().all(|&x| self.are_two_points(k, x, t)) {
                places.push(t);
                last = t;
            }
        }
        places.push(k.tb);
        places
    }
    fn are_two_points(&self, k: &Curve, a: f64, b: f64) -> bool {
        distance(self.place(k, a), self.place(k, b)) > self.options.snap
    }
    /// Whether an edge on a circle goes round one way only from each of these places to the next, from point to point of the
    /// map.
    fn goes_round(&self, k: &Curve, places: &[f64]) -> bool {
        let mut before = 0.;
        places.windows(2).all(|t| {
            let way = self.way_round(k, t[0], t[1]);
            let same = way * before >= 0.;
            before = way;
            way.abs() < 2. && self.are_two_points(k, t[0], t[1]) && same
        })
    }
    /// Radians, the shorter way round.
    fn way_round(&self, k: &Curve, from: f64, to: f64) -> f64 {
        remainder(self.angle_on(k, to) - self.angle_on(k, from), TAU)
    }
    /// The places of an edge on a circle at these angles, and its ends.
    fn cut_at_angles(&self, k: &Curve, at: &[f64]) -> Vec<f64> {
        let mut base = Vec::new();
        if k.held {
            for t in k.base.windows(2) {
                let from = self.angle_on(k, t[0]);
                let way = remainder(self.angle_on(k, t[1]) - from, TAU);
                for x in at {
                    let by = if way > 0. {
                        turned(x - from)
                    } else {
                        -turned(from - x)
                    };
                    if by.abs() > 1e-9 && by.abs() <= way.abs() + 1e-10 {
                        base.push(self.place_at(k, t[0], t[1], from, way, by));
                    }
                }
            }
        } else if let Some(c) = upright_circle(k) {
            let x = *c.x_axis().direction();
            let zero = x.y().atan2(x.x());
            let way = if c.axis().direction().z() > 0. {
                1.
            } else {
                -1.
            };
            for x in at {
                let t = turned(way * (x - zero) - k.ta);
                if t < k.tb - k.ta {
                    base.push(k.ta + t);
                }
            }
        }
        base.sort_by(f64::total_cmp);
        let least = 1e-9 * if k.held { k.tb - k.ta } else { 1. };
        let mut places = vec![k.ta];
        let mut last = k.ta;
        for t in base {
            if t > last + least && t < k.tb - least {
                places.push(t);
                last = t;
            }
        }
        places.push(k.tb);
        places
    }

    /// Cuts any edge that stands above another one, such as the two rims of a wall, like that one. `number` is the first
    /// that no ring has.
    fn cut_copies_alike(&mut self, mut number: usize) {
        let mut pairs: BTreeMap<[[i64; 2]; 2], Vec<usize>> = BTreeMap::new(); // by both ends
        for (i, k) in self.curves.iter().enumerate() {
            let line = matches!(k.c.as_deref(), Some(Geometry::Line(_)));
            if k.fold || self.ring[i].is_some() || line {
                continue;
            }
            let mut ends = [0., 1.].map(|w| self.part_way(k, w).map(|x| (x * 1e6).round() as i64));
            ends.sort_unstable();
            pairs.entry(ends).or_default().push(i);
        }
        for mut left in pairs.into_values() {
            while let [first, others @ ..] = left.as_slice() {
                let mut same = vec![(*first, true)]; // and whether it runs alike
                let mut rest = Vec::new();
                for &j in others {
                    match self.runs_alike(&self.curves[*first], &self.curves[j]) {
                        Some(alike) => same.push((j, alike)),
                        None => rest.push(j),
                    }
                }
                if same.len() > 1 {
                    self.cut_same(&same);
                    for (i, _) in same {
                        self.ring[i] = Some(number);
                    }
                    number += 1;
                }
                left = rest;
            }
        }
    }
    fn part_way(&self, k: &Curve, w: f64) -> Vec2 {
        self.place(k, k.ta + (k.tb - k.ta) * w)
    }
    /// Whether two edges are one curve in the map: true if they run the same way, false if against each other.
    fn runs_alike(&self, k: &Curve, l: &Curve) -> Option<bool> {
        let mut fits = [true, true];
        for i in 0..=32 {
            let w = f64::from(i) / 32.;
            let p = self.part_way(k, w);
            for (fits, w) in fits.iter_mut().zip([w, 1. - w]) {
                *fits = *fits && distance(self.part_way(l, w), p) < self.options.snap / 4.;
            }
            if fits == [false, false] {
                return None;
            }
        }
        Some(fits[0])
    }
    /// Cuts these edges, which are one curve in the map, wherever one of them is cut.
    fn cut_same(&mut self, same: &[(usize, bool)]) {
        let mut at = Vec::new();
        for &(i, alike) in same {
            let k = &self.curves[i];
            at.extend(k.base.iter().map(|t| {
                let w = (t - k.ta) / (k.tb - k.ta);
                if alike {
                    w
                } else {
                    1. - w
                }
            }));
        }
        let at = sorted_apart(at, 1e-9);
        for &(i, alike) in same {
            let k = &mut self.curves[i];
            let parts: Vec<f64> = if alike {
                at.clone()
            } else {
                at.iter().rev().map(|w| 1. - w).collect()
            };
            k.base = vec![k.ta];
            for w in parts {
                if w > 1e-9 && w < 1. - 1e-9 {
                    k.base.push(k.ta + (k.tb - k.ta) * w);
                }
            }
            k.base.push(k.tb);
        }
    }

    fn angle_on(&self, k: &Curve, t: f64) -> f64 {
        let d = way(k.middle, self.place(k, t));
        d[1].atan2(d[0])
    }
    /// Between two places of a curve: half way round for an edge on a circle, whatever its parameter does.
    pub(super) fn halfway(&self, k: &Curve, a: f64, b: f64) -> f64 {
        if !k.held {
            return (a + b) / 2.;
        }
        let from = self.angle_on(k, a);
        let way = remainder(self.angle_on(k, b) - from, TAU);
        self.place_at(k, a, b, from, way, way / 2.)
    }
    /// Where the edge has gone round by `by` of the `way` it goes from `a` to `b`.
    fn place_at(&self, k: &Curve, a: f64, b: f64, from: f64, way: f64, by: f64) -> f64 {
        let (mut lo, mut hi) = (a, b);
        for _ in 0..60 {
            let c = (lo + hi) / 2.;
            if c == lo || c == hi {
                break;
            }
            let gone = remainder(self.angle_on(k, c) - from, TAU);
            let short = if way > 0. { gone < by } else { gone > by };
            if short {
                lo = c;
            } else {
                hi = c;
            }
        }
        (lo + hi) / 2.
    }
}

/// The gap at an end of a curve that is cut into `n` chords, if chord `i` is the one there.
fn gap_of(gaps: [f64; 2], i: usize, n: usize) -> f64 {
    let first = if i == 0 { gaps[0] } else { 0. };
    let last = if i + 1 == n { gaps[1] } else { 0. };
    first.max(last)
}

/// The pieces of a fold, between two of its known places each, on which a chord strays further than it could from a smooth
/// line. Those that go straight already are not told again. Less than `least` is nothing, and at an end so is the gap there.
///
/// The parameter of a fold is its length in space, nearly. A chord over the part `x` of a piece that is `l` long and turns
/// by one radian strays by `l x² / 8`. The bound is `l x²`: where the search does not stay on one line it is passed by far.
fn restless(k: &Curve, ts: &[f64], stray: &[f64], least: f64, gaps: [f64; 2]) -> Vec<usize> {
    let mut found = Vec::new();
    if !k.fold {
        return found;
    }
    let mut i = 0;
    for (j, (t, &stray)) in ts.windows(2).zip(stray).enumerate() {
        while i + 2 < k.ts.len() && k.ts[i + 1] <= t[0] {
            i += 1;
        }
        let (chord, piece) = (t[1] - t[0], k.ts[i + 1] - k.ts[i]);
        let most = (chord * chord / piece).max(least) + gap_of(gaps, j, ts.len() - 1);
        if stray > most && found.last() != Some(&i) && k.straight.get(i) != Some(&true) {
            found.push(i);
        }
    }
    found
}

struct Chord {
    ta: f64,
    tb: f64,
    a: Vec2,
    b: Vec2,
    /// mm from its curve.
    stray: f64,
}

struct Frame {
    o: Vec2,
    u: Vec2,
}

impl Frame {
    fn along(&self, x: Vec2) -> f64 {
        let d = way(self.o, x);
        d[0] * self.u[0] + d[1] * self.u[1]
    }
    /// How far `x` is to the left of the direction.
    fn beside(&self, x: Vec2) -> f64 {
        cross(self.u, way(self.o, x))
    }
}

/// How often the gaps, one after the other, change sides. Less than `same` is on neither.
struct Changes {
    same: f64,
    side: i32,
    number: usize,
}

impl Changes {
    fn see(&mut self, gap: f64) {
        let now = i32::from(gap > self.same) - i32::from(gap < -self.same);
        if now != 0 {
            self.number += usize::from(self.side == -now);
            self.side = now;
        }
    }
}

impl Sweep {
    /// Where to cut two chords that run side by side: which of them (0 or 1), and at which parameter. Nothing if they lie to
    /// each other as their curves do.
    ///
    /// Chords stray from their curves by far more than two such curves are apart. But cut at matching places, right beside
    /// each other, both stray alike, and what is left is how the curves differ. That takes a few places where telling the
    /// curves apart by the chords alone takes 100,000.
    fn side_by_side(&self, k: &Curve, p: &Chord, l: &Curve, q: &Chord) -> Vec<(usize, f64)> {
        let snap = self.options.snap;
        let same = snap * 0.2;
        let (lp, lq) = (distance(p.a, p.b), distance(q.a, q.b));
        let v = way(p.a, p.b).map(|x| x / lp);
        let other = way(q.a, q.b);
        let (c, d) = if other[0] * v[0] + other[1] * v[1] > 0. {
            (q.a, q.b)
        } else {
            (q.b, q.a)
        };
        // One direction for both, half way between theirs: what lies beside a place of the one is then the same seen from
        // the other.
        let other = way(c, d).map(|x| x / lq);
        let u = [v[0] + other[0], v[1] + other[1]];
        let lu = u[0].hypot(u[1]);
        let frame = Frame {
            o: p.a,
            u: u.map(|x| x / lu),
        };
        let (b0, c0, d0) = (frame.along(p.b), frame.along(c), frame.along(d));
        if d0.min(b0) - c0.max(0.) <= 2. * snap {
            return Vec::new(); // end to end
        }
        // Places match if what one lies further on changes less than how far the curves are apart.
        let (g0, g1) = (frame.beside(c), frame.beside(d) - frame.beside(p.b));
        let (narrow, wide) = (g0.abs().min(g1.abs()), g0.abs().max(g1.abs()));
        let least = lp.min(lq);
        let near = (2. * snap)
            .max(2. * cross(v, other).abs() * wide)
            .max((0.05 * least).min(0.1 * same.max(narrow) * least / (8. * p.stray.max(q.stray))));

        let on_first = |at: f64| (0, self.foot_along(k, p, &frame, at, near));
        let on_second = |at: f64| (1, self.foot_along(l, q, &frame, at, near));
        let mut cuts = Vec::new();
        cuts.extend(
            [c0, d0]
                .into_iter()
                .filter(|&t| t > near && t < b0 - near)
                .map(on_first),
        );
        cuts.extend(
            [0., b0]
                .into_iter()
                .filter(|&t| t > c0 + near && t < d0 - near)
                .map(on_second),
        );
        if !cuts.is_empty() {
            return cuts;
        }

        // How far the second curve lies to the left of the first, at five places.
        let between = [1., 2., 3.].map(|i| {
            let at = b0 * i / 4.;
            (on_first(at), on_second(at))
        });
        let inner = between.map(|((_, t), (_, s))| {
            frame.beside(self.place(l, s)) - frame.beside(self.place(k, t))
        });
        let gap = [g0, inner[0], inner[1], inner[2], g1];
        // The curves must change sides as often as the chords, once or never. Between the places the gap is a parabola,
        // taken half as round again to be sure.
        let mut changes = Changes {
            same,
            side: 0,
            number: 0,
        };
        changes.see(gap[0]);
        for i in [0, 2] {
            let rise = gap[i + 2] - gap[i];
            let bow = 6. * (gap[i + 1] - (gap[i] + gap[i + 2]) / 2.);
            let at = if bow != 0. {
                0.5 + rise / (2. * bow)
            } else {
                -1.
            };
            let turns = at > 0. && at < 1.;
            let most = gap[i] + rise * at + bow * at * (1. - at);
            if turns && at < 0.5 {
                changes.see(most);
            }
            changes.see(gap[i + 1]);
            if turns && at >= 0.5 {
                changes.see(most);
            }
            changes.see(gap[i + 2]);
        }
        let crossed = g0.abs() > same && g1.abs() > same && g0 * g1 < 0.;
        let one = g0.abs() <= same && g1.abs() <= same;
        let alike = if one {
            changes.side == 0
        } else {
            changes.number == usize::from(crossed)
        };
        if alike || least < 20. * snap {
            return Vec::new();
        }
        let (first, second) = between[1];
        vec![first, second]
    }
    /// The place of a curve that lies `at` along, on this chord of it: by false position, which on a short piece of a curve
    /// is there in a few steps.
    fn foot_along(&self, k: &Curve, on: &Chord, frame: &Frame, at: f64, near: f64) -> f64 {
        let off = |t: f64| frame.along(self.place(k, t)) - at;
        let (mut a, mut b) = (on.ta, on.tb);
        let (mut fa, mut fb) = (off(a), off(b));
        if fa * fb >= 0. {
            return if fa.abs() < fb.abs() { a } else { b };
        }
        // An outline is not known more exactly than some 1e-11 mm itself.
        let enough = (0.01 * near).max(1e-12);
        // An end that stays a second time counts half.
        let (mut a_stayed, mut b_stayed) = (false, false);
        for _ in 0..30 {
            let t = a - fa * (b - a) / (fb - fa);
            let f = off(t);
            if f.abs() < enough || t == a || t == b {
                return t;
            }
            if f * fa < 0. {
                (b, fb) = (t, f);
                if a_stayed {
                    fa /= 2.;
                }
                (a_stayed, b_stayed) = (true, false);
            } else {
                (a, fa) = (t, f);
                if b_stayed {
                    fb /= 2.;
                }
                (a_stayed, b_stayed) = (false, true);
            }
        }
        (a + b) / 2.
    }

    /// Cuts the chords where another curve runs close beside them in nearly the same direction, until the two are told apart
    /// or lie within the snapping distance. Crossings at a clear angle need no refinement. `ts[k]`, `xy[k]`: the places of
    /// curve `k`. `known[k]`: it was told apart from the other known ones before.
    pub(super) fn refine(
        &mut self,
        ts: &mut [Vec<f64>],
        xy: &mut [Vec<Vec2>],
        known: &[bool],
    ) -> Step {
        self.refine_by(ts, xy, known, self.curves.len() <= MANY)
    }

    /// `matched`: whether chords that run side by side are cut at matching places, or just halved.
    fn refine_by(
        &mut self,
        ts: &mut [Vec<f64>],
        xy: &mut [Vec<Vec2>],
        known: &[bool],
        matched: bool,
    ) -> Step {
        let mut stray = each_short(ts.len(), |k| self.stray_of_all(k, &ts[k], &xy[k]));
        let mut new: Vec<Vec<bool>> = stray.iter().map(|s| vec![true; s.len()]).collect();
        let gaps = self.gaps_at_ends(xy);
        let near = self.near_new(known);
        let least = self.least_stray();
        // A part of many edges needs many.
        let most = self
            .options
            .places
            .max(4 * stray.iter().map(Vec::len).sum::<usize>());
        let mut settled = BTreeSet::new();
        for _ in 0..60 {
            for k in self.lay_restless(ts, xy, &mut stray, &gaps) {
                new[k] = vec![true; stray[k].len()];
                settled.retain(|(curves, _): &Name| !curves.contains(&(k as u32)));
            }
            let mut chords = Chords {
                sweep: self,
                ts,
                xy,
                stray: &mut stray,
                new: &mut new,
                least,
                matched,
                near: near.as_deref(),
                known,
                gaps: &gaps,
            };
            for (k, stray) in chords.stray.iter().enumerate() {
                if let Some(i) = stray.iter().position(|x| !x.is_finite()) {
                    return Err(self.no_point(k, &chords.ts[k], i));
                }
            }
            let all = chords.all();
            if all.len() > most {
                return Err(Stop::TooFine(
                    "the part's outline needs too many points".into(),
                ));
            }
            let (halve, more) = chords.doubtful_near(&all, &mut settled)?;
            // If nothing is cut, what is left is closer than places can be.
            if !chords.cut(&halve, &more) {
                break;
            }
        }
        Ok(())
    }

    /// mm. A chord that strays less from its curve is as good as the curve.
    fn least_stray(&self) -> f64 {
        self.options.snap * 0.2
    }

    /// Lays pieces of a fold straight on the surface where the search finds no line. In a tight crease of a grown face,
    /// right where the face turns inside out, there can be no line between two known places of a fold, or two that cross;
    /// and a face that is a strip of 1e-9 mm has none at all. However finely such a piece is cut, its chords stray from it
    /// as far.
    ///
    /// `stray`: how far each chord strays from its curve. Returns which curves are others now.
    fn lay_restless(
        &mut self,
        ts: &mut [Vec<f64>],
        xy: &mut [Vec<Vec2>],
        stray: &mut [Vec<f64>],
        gaps: &[[f64; 2]],
    ) -> Vec<usize> {
        let mut changed = Vec::new();
        let found = each_short(self.curves.len(), |k| {
            restless(
                &self.curves[k],
                &ts[k],
                &stray[k],
                self.least_stray(),
                gaps[k],
            )
        });
        for (k, pieces) in found.into_iter().enumerate() {
            if pieces.is_empty() {
                continue;
            }
            let c = &mut self.curves[k];
            c.straight.resize(c.ts.len() - 1, false);
            pieces.iter().for_each(|&i| c.straight[i] = true);
            let (c, ts, xy) = (&self.curves[k], &mut ts[k], &mut xy[k]);
            for i in pieces {
                let from = ts.partition_point(|&t| t <= c.ts[i]).max(1);
                let to = ts.partition_point(|&t| t < c.ts[i + 1]).min(ts.len() - 1);
                if from > to {
                    continue;
                }
                let mut places = (Vec::new(), Vec::new());
                let ends = [from - 1, to].map(|i| (ts[i], xy[i]));
                self.halve(c, ends[0], ends[1], 0, &mut places);
                ts.splice(from..=to, places.0);
                xy.splice(from..=to, places.1);
            }
            stray[k] = self.stray_of_all(k, ts, xy);
            changed.push(k);
        }
        changed
    }

    /// Per curve: how far (mm) its two corners are from where it really begins and ends. A corner is where its edge says it
    /// is, and the faces of a loose edge do not quite go there. A fold has the corner for its first place, and jumps to
    /// where it is searched.
    fn gaps_at_ends(&self, xy: &[Vec<Vec2>]) -> Vec<[f64; 2]> {
        each_short(self.curves.len(), |k| {
            let (c, xy) = (&self.curves[k], &xy[k]);
            let inside = 1e-12 * (c.tb - c.ta);
            [(c.ta + inside, xy.first()), (c.tb - inside, xy.last())]
                .map(|(t, p)| p.map_or(0., |&p| distance(p, self.place(c, t))))
        })
    }

    fn stray_of_all(&self, k: usize, ts: &[f64], xy: &[Vec2]) -> Vec<f64> {
        let ends = ts.windows(2).zip(xy.windows(2));
        ends.map(|(t, x)| self.stray(k, (t[0], x[0]), (t[1], x[1])))
            .collect()
    }

    /// The boxes round posts, if only what lies in them has to be told apart.
    fn near_new(&self, known: &[bool]) -> Option<Vec<[Vec2; 2]>> {
        const ROUND: f64 = 1e-2;
        if !known.contains(&true) {
            return None;
        }
        let of = |post: &Post| {
            let all = |f: fn(f64, f64) -> f64, from: f64| {
                [0, 1].map(|i| post.outline.iter().map(|p| p[i]).fold(from, f))
            };
            [
                all(f64::min, f64::INFINITY).map(|x| x - ROUND),
                all(f64::max, f64::NEG_INFINITY).map(|x| x + ROUND),
            ]
        };
        Some(self.options.posts.iter().map(of).collect())
    }

    /// mm between curve `k` and the chord between two of its places.
    fn stray(&self, k: usize, a: (f64, Vec2), b: (f64, Vec2)) -> f64 {
        let m = self.curve_xy(k, self.halfway(&self.curves[k], a.0, b.0));
        let l = distance(a.1, b.1);
        if l > 0. {
            cross(way(a.1, m), way(a.1, b.1)).abs() / l
        } else {
            0.
        }
    }
}

/// The curve, and the place there that the chord starts at.
type Id = (usize, usize);

/// Two chords by what they are, not by their numbers: those change.
type Name = ([u32; 2], [u64; 4]);

struct Finer {
    ts: Vec<f64>,
    xy: Vec<Vec2>,
    stray: Vec<f64>,
    new: Vec<bool>,
    cut: bool,
}

impl Finer {
    fn add(&mut self, to: (f64, Vec2), stray: f64, is_new: bool) {
        self.ts.push(to.0);
        self.xy.push(to.1);
        self.stray.push(stray);
        self.new.push(is_new);
    }
}

struct Chords<'a> {
    sweep: &'a Sweep,
    ts: &'a mut [Vec<f64>],
    xy: &'a mut [Vec<Vec2>],
    /// Per curve and chord, in mm.
    stray: &'a mut [Vec<f64>],
    /// Whether it was not there when chords were compared the last time. Those that were and are still there need no cut
    /// because of each other.
    new: &'a mut [Vec<bool>],
    /// Chords that stray less need no cut.
    least: f64,
    /// Whether chords that run side by side are cut at matching places, or just halved.
    matched: bool,
    /// Only what lies in one of these boxes is to be cut.
    near: Option<&'a [[Vec2; 2]]>,
    /// Per curve: it was told apart from the other known ones before.
    known: &'a [bool],
    /// Per curve: how far its corners are from its ends.
    gaps: &'a [[f64; 2]],
}

impl Chords<'_> {
    fn all(&self) -> Vec<Id> {
        let of = |(k, s): (usize, &Vec<f64>)| (0..s.len()).map(move |i| (k, i));
        self.stray.iter().enumerate().flat_map(of).collect()
    }
    fn ends(&self, (k, i): Id) -> (Vec2, Vec2) {
        (self.xy[k][i], self.xy[k][i + 1])
    }
    /// [`Chords::doubtful`] for all chords, or for those that lie where any may be cut.
    fn doubtful_near(
        &self,
        all: &[Id],
        settled: &mut BTreeSet<Name>,
    ) -> Step<(Vec<bool>, Vec<Vec<f64>>)> {
        let Some(boxes) = self.near else {
            return self.doubtful(all, settled);
        };
        let is_near = |id: Id| {
            let (a, b) = self.ends(id);
            let meets = |[lo, hi]: &[Vec2; 2]| {
                (0..2).all(|x| a[x].min(b[x]) <= hi[x] && a[x].max(b[x]) >= lo[x])
            };
            boxes.iter().any(meets)
        };
        let which: Vec<usize> = (0..all.len()).filter(|&i| is_near(all[i])).collect();
        let some: Vec<Id> = which.iter().map(|&i| all[i]).collect();
        let (halve, more) = self.doubtful(&some, settled)?;
        let mut all_halve = vec![false; all.len()];
        let mut all_more = vec![Vec::new(); if self.matched { all.len() } else { 0 }];
        for (&i, halve) in which.iter().zip(halve) {
            all_halve[i] = halve;
        }
        for (&i, more) in which.iter().zip(more) {
            all_more[i] = more;
        }
        Ok((all_halve, all_more))
    }
    fn stray(&self, (k, i): Id) -> f64 {
        self.stray[k][i]
    }
    fn is_new(&self, (k, i): Id) -> bool {
        self.matched || self.new[k][i]
    }
    fn new_of(&self, here: &[u32], all: &[Id]) -> Vec<u32> {
        occt_parallel::ticks(here.len().div_ceil(8));
        let is_new = |p: &u32| self.is_new(all[*p as usize]);
        here.iter().copied().filter(is_new).collect()
    }
    /// Whether a chord says as much about its curve as is known: it hardly strays, or it is so short that it only bridges
    /// the gap between the curve and the corner it ends in. Every half of such a one strays as far as it does.
    fn is_sure(&self, (k, i): Id) -> bool {
        const BRIDGE: f64 = 10.;
        if self.stray[k][i] <= self.least {
            return true;
        }
        let gap = gap_of(self.gaps[k], i, self.stray[k].len());
        let (a, b) = self.ends((k, i));
        distance(a, b) < BRIDGE * gap
    }
    fn chord(&self, (k, i): Id) -> Chord {
        let (a, b) = self.ends((k, i));
        Chord {
            ta: self.ts[k][i],
            tb: self.ts[k][i + 1],
            a,
            b,
            stray: self.stray[k][i],
        }
    }
    fn name(&self, p: Id, q: Id) -> Name {
        let [a, b, c, d] =
            [(p, 0), (p, 1), (q, 0), (q, 1)].map(|((k, i), end)| self.ts[k][i + end].to_bits());
        ([p.0 as u32, q.0 as u32], [a, b, c, d])
    }
    /// The same chord of the same circle, or the next one.
    fn alike(&self, p: Id, q: Id) -> bool {
        let ring = &self.sweep.ring;
        if ring[p.0].is_none() || ring[p.0] != ring[q.0] {
            return false;
        }
        let same = |p: Vec2, q: Vec2| {
            (p[0] - q[0]).abs() + (p[1] - q[1]).abs() < self.sweep.options.snap / 2.
        };
        let ((a, b), (c, d)) = (self.ends(p), self.ends(q));
        for (o, p) in [(a, b), (b, a)] {
            for (r, q) in [(c, d), (d, c)] {
                if same(o, r) {
                    let (p1, q1) = (way(o, p), way(o, q));
                    return same(p, q) || p1[0] * q1[0] + p1[1] * q1[1] < 0.;
                }
            }
        }
        false
    }

    /// Which of `all` chords to halve, and at which parameters to cut them besides. (No such list at all where they are just
    /// halved.) `settled`: pairs of chords that lie to each other as their curves do stay that way while they last.
    fn doubtful(
        &self,
        all: &[Id],
        settled: &mut BTreeSet<Name>,
    ) -> Step<(Vec<bool>, Vec<Vec<f64>>)> {
        let length = |id: &Id| {
            let (a, b) = self.ends(*id);
            distance(a, b)
        };
        let mean = all.iter().map(length).sum::<f64>() / all.len().max(1) as f64;
        let grid = self.sweep.grid_of((mean * 1.5).max(1e-3), all.len(), |i| {
            let (a, b) = self.ends(all[i]);
            (a, b, self.stray(all[i]) * 4. + self.least * 4.)
        });
        let (pairs, mut mark) = self.running_together(&grid, all);
        // A curve that runs to and fro in one place of the map meets itself everywhere.
        if self.matched && pairs.len() > 100_000 + 30 * all.len() {
            return Err(Stop::TooFine("the part's outline runs over itself".into()));
        }
        let name = |&(p, q): &(u32, u32)| self.name(all[p as usize], all[q as usize]);
        let cuts = each_short(pairs.len(), |i| {
            if settled.contains(&name(&pairs[i])) {
                return Vec::new();
            }
            let [p, q] = [pairs[i].0, pairs[i].1].map(|p| all[p as usize]);
            let curves = &self.sweep.curves;
            self.sweep
                .side_by_side(&curves[p.0], &self.chord(p), &curves[q.0], &self.chord(q))
        });
        let mut more = vec![Vec::new(); if self.matched { all.len() } else { 0 }];
        for (pair, cuts) in pairs.iter().zip(&cuts) {
            if cuts.is_empty() {
                settled.insert(name(pair));
            }
            for &(which, t) in cuts {
                more[if which == 0 { pair.0 } else { pair.1 } as usize].push(t);
            }
        }

        for p in self.unsure(&grid, all, &pairs, &mark) {
            mark[p as usize] = true;
        }
        self.mark_copies(all, &mut mark);
        Ok((mark, more))
    }

    /// The pairs of chords that run beside each other in nearly the same direction, so close that how far they stray
    /// matters. Where the direction is not that near, or chords are not matched, both get a mark instead.
    fn running_together(&self, g: &Grid, all: &[Id]) -> (Vec<(u32, u32)>, Vec<bool>) {
        // A mark says the same whichever thread sets it, and none is ever taken back. Whether it is there already may only
        // save time here, no counted step: that depends on which thread was first.
        let mark: Vec<AtomicBool> = all.iter().map(|_| AtomicBool::new(false)).collect();
        let marked = |p: u32| mark[p as usize].load(Relaxed);
        let found = each_block(g, |cells| {
            let mut found = Vec::new();
            for here in cells.map(|c| g.of(c)) {
                let new = self.new_of(here, all);
                for (x, &p) in here.iter().enumerate() {
                    let i = all[p as usize];
                    let after = if self.is_new(i) {
                        &here[x + 1..]
                    } else {
                        &new[new.partition_point(|&q| q <= p)..]
                    };
                    occt_parallel::ticks(1 + after.len());
                    let (e, (a, b)) = (self.stray(i), self.ends(i));
                    let (u, lu) = (way(a, b), distance(a, b));
                    let sure_e = self.is_sure(i);
                    for &q in after {
                        let j = all[q as usize];
                        if i.0 == j.0 && i.1.abs_diff(j.1) <= 1 {
                            continue;
                        }
                        if self.known[i.0] && self.known[j.0] {
                            continue;
                        }
                        let f = self.stray(j);
                        let sure_f = self.is_sure(j);
                        if sure_e && sure_f {
                            continue;
                        }
                        if !self.matched && (sure_e || marked(p)) && (sure_f || marked(q)) {
                            continue;
                        }
                        let (c, d) = self.ends(j);
                        if self.alike(i, j) {
                            continue;
                        }
                        let (v, lv) = (way(c, d), distance(c, d));
                        if lu == 0. || lv == 0. {
                            continue;
                        }
                        let turn = cross(u, v).abs() / (lu * lv);
                        if turn > 8. * (e / lu + f / lv) {
                            continue;
                        }
                        let near = [(a, c, d), (b, c, d), (c, a, b), (d, a, b)]
                            .map(|(p, s, t)| on_stretch(p, s, t).1);
                        if near.into_iter().fold(f64::INFINITY, f64::min) > 4. * (e + f) {
                            continue;
                        }
                        if self.matched && turn < 0.3 {
                            found.push((p.min(q), p.max(q)));
                            continue;
                        }
                        for (sure, p) in [(sure_e, p), (sure_f, q)] {
                            if !sure {
                                mark[p as usize].store(true, Relaxed);
                            }
                        }
                    }
                }
            }
            found
        });
        let mut pairs: Vec<(u32, u32)> = found.into_iter().flatten().collect();
        pairs.sort_unstable();
        pairs.dedup();
        (
            pairs,
            mark.into_iter().map(AtomicBool::into_inner).collect(),
        )
    }

    /// Three curves: where two others meet inside the band a chord may stray in, their order along it is not sure yet. Such
    /// chords, but for those that have a mark; some more than once.
    fn unsure(&self, g: &Grid, all: &[Id], pairs: &[(u32, u32)], mark: &[bool]) -> Vec<u32> {
        let found = each_block(g, |cells| {
            // Another block may find the same chord. To ask it would make the count of steps depend on the threads.
            let mut found = BTreeSet::new();
            let mut near = Vec::new();
            for here in cells.map(|c| g.of(c)) {
                if self.new_of(here, all).is_empty() {
                    continue;
                }
                for &p in here {
                    let i = all[p as usize];
                    let e = self.stray(i);
                    if self.is_sure(i) || mark[p as usize] || found.contains(&p) {
                        continue;
                    }
                    let (a, b) = self.ends(i);
                    let band = 2. * e;
                    near.clear();
                    for &q in here {
                        occt_parallel::tick();
                        let j = all[q as usize];
                        if i.0 == j.0 || self.alike(i, j) {
                            continue;
                        }
                        // One that runs beside this one is settled by the two alone.
                        if self.matched && pairs.binary_search(&(p.min(q), p.max(q))).is_ok() {
                            continue;
                        }
                        let (c, d) = self.ends(j);
                        if touches((a, b), (c, d), band) {
                            near.push((j, (c, d)));
                        }
                    }
                    let unsure = near.iter().enumerate().any(|(x, &(j, first))| {
                        near[x + 1..].iter().any(|&(l, second)| {
                            occt_parallel::tick();
                            j.0 != l.0
                                && !(self.known[i.0] && self.known[j.0] && self.known[l.0])
                                && !self.alike(j, l)
                                && meet_in_band((a, b), band, first, second)
                        })
                    });
                    if unsure {
                        found.insert(p);
                    }
                }
            }
            found
        });
        found.into_iter().flatten().collect()
    }
    /// What is halved on one curve of a circle is halved on all of them.
    fn mark_copies(&self, all: &[Id], mark: &mut [bool]) {
        let mut shared: BTreeMap<(usize, [i64; 2]), Vec<usize>> = BTreeMap::new();
        for (p, &id) in all.iter().enumerate() {
            let Some(ring) = self.sweep.ring[id.0] else {
                continue;
            };
            let (a, b) = self.ends(id);
            let middle = [0, 1].map(|x| ((a[x] + b[x]) * 1e6).round() as i64);
            shared.entry((ring, middle)).or_default().push(p);
        }
        for same in shared.values() {
            if same.iter().any(|&p| mark[p]) {
                same.iter().for_each(|&p| mark[p] = true);
            }
        }
    }

    /// Halves the chords with a mark, and cuts them where `more` says. Whether there is any new place.
    fn cut(&mut self, halve: &[bool], more: &[Vec<f64>]) -> bool {
        let mut first = Vec::with_capacity(self.stray.len());
        let mut chords = 0;
        for s in &*self.stray {
            first.push(chords);
            chords += s.len();
        }
        let finer = each_short(self.stray.len(), |k| {
            let of = first[k]..first[k] + self.stray[k].len();
            self.finer(k, &halve[of.clone()], more.get(of).unwrap_or_default())
        });
        let mut any = false;
        for (k, finer) in finer.into_iter().enumerate() {
            if let Some(finer) = finer {
                any |= finer.cut;
                (self.ts[k], self.xy[k], self.stray[k]) = (finer.ts, finer.xy, finer.stray);
                self.new[k] = finer.new;
            } else {
                self.new[k].fill(false);
            }
        }
        any
    }
    /// None if there is nothing to cut.
    fn finer(&self, k: usize, halve: &[bool], more: &[Vec<f64>]) -> Option<Finer> {
        if !halve.contains(&true) && more.iter().all(Vec::is_empty) {
            return None;
        }
        let (ts, xy) = (&self.ts[k], &self.xy[k]);
        let clear = |p: Vec2, q: Vec2| distance(p, q) > self.sweep.options.snap;
        let mut finer = Finer {
            ts: vec![ts[0]],
            xy: vec![xy[0]],
            stray: vec![],
            new: vec![],
            cut: false,
        };
        for (i, &halve) in halve.iter().enumerate() {
            occt_parallel::tick();
            let end = (ts[i + 1], xy[i + 1]);
            let mut at = more.get(i).cloned().unwrap_or_default();
            if at.is_empty() && !halve {
                finer.add(end, self.stray[k][i], false);
                continue;
            }
            let matched = !at.is_empty();
            if halve {
                at.push(self.sweep.halfway(&self.sweep.curves[k], ts[i], ts[i + 1]));
            }
            at.sort_by(f64::total_cmp);
            let mut from = (ts[i], xy[i]);
            for t in at {
                let to = (t, self.sweep.curve_xy(k, t));
                let between = t > from.0 && t < end.0;
                if matched && !(between && clear(to.1, from.1) && clear(to.1, end.1)) {
                    continue;
                }
                finer.add(to, self.sweep.stray(k, from, to), true);
                finer.cut = true;
                from = to;
            }
            finer.add(end, self.sweep.stray(k, from, end), true);
        }
        Some(finer)
    }
}

/// Whether a chord crosses the band of this width round another one. Not if they have an end in common.
fn touches((a, b): (Vec2, Vec2), (c, d): (Vec2, Vec2), band: f64) -> bool {
    if c == a || c == b || d == a || d == b {
        return false;
    }
    let (u, v) = (way(a, b), way(c, d));
    if cross(u, way(a, c)) * cross(u, way(a, d)) < 0.
        && cross(v, way(c, a)) * cross(v, way(c, b)) < 0.
    {
        return true;
    }
    [(c, a, b), (d, a, b), (a, c, d), (b, c, d)]
        .iter()
        .any(|&(p, s, t)| on_stretch(p, s, t).1 < band)
}

/// Whether two chords come together at a place inside the band of this width round the chord `ab`.
fn meet_in_band(
    (a, b): (Vec2, Vec2),
    band: f64,
    (c, d): (Vec2, Vec2),
    (g, h): (Vec2, Vec2),
) -> bool {
    let in_band = |m: Vec2| on_stretch(m, a, b).1 < band;
    let (u, v) = (way(c, d), way(g, h));
    let turn = cross(u, v);
    if turn != 0. {
        let (w, z) = (cross(way(c, g), v) / turn, cross(way(c, g), u) / turn);
        let both = (0. ..=1.).contains(&w) && (0. ..=1.).contains(&z);
        if both && in_band([c[0] + u[0] * w, c[1] + u[1] * w]) {
            return true;
        }
    }
    [(c, g, h), (d, g, h), (g, c, d), (h, c, d)]
        .iter()
        .any(|&(m, s, t)| on_stretch(m, s, t).1 < band && in_band(m))
}

#[cfg(test)]
mod tests {
    use std::sync::Arc;

    use occt_geom::{BezierCurve, BezierSurface, Circle, Line, Surface};
    use occt_gp::{Ax2, Dir, Pnt, Pnt2d};

    use super::super::locate::tests::patch;
    use super::super::CurveSide;
    use super::*;

    fn line(a: Vec2, b: Vec2) -> Curve {
        let [x, y] = way(a, b);
        let way = Dir::new(x, y, 0.).unwrap();
        let c = Line::from_pnt_dir(Pnt::new(a[0], a[1], 0.), way);
        Curve {
            c: Some(Arc::new(c.into())),
            tb: distance(a, b),
            ..Curve::default()
        }
    }

    /// The places of its curves, that start at `corners`, after they were told apart as those of a large part are.
    fn refined(s: &mut Sweep, corners: [Vec2; 2]) -> Vec<Vec<Vec2>> {
        s.ring = vec![None; s.curves.len()];
        (s.lo, s.hi, s.maxlen) = ([-1.; 3], [2.; 3], 1.);
        for k in &mut s.curves {
            k.base = (0..=64).map(|i| k.tb * f64::from(i) / 64.).collect();
        }
        let all = s.curves.iter().map(|k| s.sample(k));
        let (mut ts, mut xy): (Vec<_>, Vec<_>) = all.unzip();
        for (xy, corner) in xy.iter_mut().zip(corners) {
            xy[0] = corner;
        }
        s.refine_by(&mut ts, &mut xy, &[false; 2], false).unwrap();
        xy
    }

    /// A face whose normal's z is 0.01 - x² - z²: it turns over on a circle. The mesh took a place far outside of it for the
    /// next one on the fold, as in a crease where a grown face is about to turn inside out. Beside where it is lost runs a
    /// straight edge.
    fn fold_to_nowhere() -> Sweep {
        // y = (0.01 - x²) z - z³/3, by the poles of x, x², z and z³.
        let (x, x2) = ([-0.5, 0., 0.5], [0.25, -0.25, 0.25]);
        let (z, z3) = (
            [-0.5, -1. / 6., 1. / 6., 0.5],
            [-0.125, 0.125, -0.125, 0.125],
        );
        let pole = |i: usize, j: usize| Pnt::new(x[i], (0.01 - x2[i]) * z[j] - z3[j] / 3., z[j]);
        let poles = [0, 1, 2].map(|i| [0, 1, 2, 3].map(|j| pole(i, j))).concat();
        let face = patch(
            Surface::Bezier(BezierSurface::new(&poles, 4).unwrap()),
            [0., 1., 0., 1.],
            false,
        );
        let uv = vec![
            Pnt2d::new(0.5 - 0.0075f64.sqrt(), 0.55),
            Pnt2d::new(0.8, 0.55),
        ];
        assert!(face.normal_z(uv[0].x(), uv[0].y()).abs() < 1e-12);
        let ends = [0, 1].map(|i| face.at(uv[i]));
        let long = ends[0].distance(&ends[1]);
        let side = CurveSide {
            face: 0,
            sgn: -1,
            pc: None,
            left: false,
        };
        let fold = Curve {
            fold: true,
            tb: long,
            ts: vec![0., long],
            s: vec![side],
            uv,
            ..Curve::default()
        };
        Sweep {
            faces: vec![face],
            curves: vec![fold, line([0.1, 0.], [0.15, -6e-4])],
            ..Sweep::default()
        }
    }

    #[test]
    fn a_fold_that_is_not_found_between_two_places_goes_straight() {
        let mut s = fold_to_nowhere();
        let corners = [0, 1].map(|k| s.curve_xy(k, 0.));
        let xy = refined(&mut s, corners);
        assert_eq!(s.curves[0].straight, [true]);
        assert!(xy.iter().all(|xy| xy.len() < 100));
        assert!((0..=100).all(|i| {
            let t = s.curves[0].tb * f64::from(i) / 100.;
            (s.fold_uv(&s.curves[0], t).y() - 0.55).abs() < 1e-12
        }));
    }

    #[test]
    fn a_chord_that_only_bridges_a_gap_is_not_halved() {
        // The second line starts 1e-6 mm beside the corner that both have.
        let ends = [[0., 0.], [1., 0.], [0., 1e-6], [1., 3e-6]];
        let mut s = Sweep {
            curves: vec![line(ends[0], ends[1]), line(ends[2], ends[3])],
            ..Sweep::default()
        };
        let xy = refined(&mut s, [ends[0]; 2]);
        let first = distance(xy[1][0], xy[1][1]);
        assert!(first > 4e-6 && first < 1e-5, "{first}");
    }

    #[test]
    fn a_chord_is_unsure_where_two_others_meet_in_its_band() {
        let chord = ([0., 0.], [10., 0.]);
        let rising = ([2., -1.], [4., 1.02]);
        let falling = ([2., 1.], [4., -1.]);
        let further = ([5., 1.], [7., -1.]);
        for other in [rising, falling, further] {
            assert!(touches(chord, other, 0.05));
        }
        assert!(meet_in_band(chord, 0.05, rising, falling));
        assert!(!meet_in_band(chord, 0.05, rising, further));
        assert!(!meet_in_band(
            chord,
            0.05,
            ([2., 0.], [4., 2.]),
            ([2., 2.], [4., 0.])
        ));
        assert!(!touches(chord, ([10., 0.], [12., 0.]), 0.05));
    }

    #[test]
    fn the_steps_of_work_do_not_depend_on_the_threads() {
        // Circles all over each other, in long chords: many a chord is unsure in several cells, and these lie in several
        // blocks.
        const COUNT: usize = 200;
        let circle = |i: usize| {
            let at = |step: f64| (i as f64 * step).fract() * 30.;
            let middle = Pnt::new(at(0.618034), at(0.414214), 0.);
            let axis = Ax2::from_pnt_dir(middle, Dir::new(0., 0., 1.).unwrap());
            Curve {
                c: Some(Arc::new(Circle::new(axis, 8.).unwrap().into())),
                tb: TAU,
                base: (0..=128).map(|i| TAU * f64::from(i) / 128.).collect(),
                ..Curve::default()
            }
        };
        let mut s = Sweep {
            curves: (0..COUNT).map(circle).collect(),
            ring: vec![None; COUNT],
            lo: [-8.; 3],
            hi: [38.; 3],
            maxlen: 1.,
            ..Sweep::default()
        };
        s.options.chord = 1.;
        for matched in [false, true] {
            let (ts, xy): (Vec<_>, Vec<_>) = s.curves.iter().map(|k| s.sample(k)).unzip();
            let stray: Vec<Vec<f64>> = (0..COUNT)
                .map(|k| s.stray_of_all(k, &ts[k], &xy[k]))
                .collect();
            let doubtful = |threads: usize| {
                occt_parallel::set_threads(threads);
                let chords = Chords {
                    sweep: &s,
                    ts: &mut ts.clone(),
                    xy: &mut xy.clone(),
                    stray: &mut stray.clone(),
                    new: &mut vec![vec![true; 128]; COUNT],
                    least: s.least_stray(),
                    matched,
                    near: None,
                    known: &[false; COUNT],
                    gaps: &[[0.; 2]; COUNT],
                };
                let before = occt_parallel::work::used();
                let (halve, more) = chords
                    .doubtful(&chords.all(), &mut BTreeSet::new())
                    .unwrap();
                let steps = occt_parallel::work::used() - before;
                (steps, halve.iter().filter(|x| **x).count(), halve, more)
            };
            let one = doubtful(1);
            assert!(one.1 > 500, "{}", one.1);
            for threads in [2, 4, 4, 4] {
                let many = doubtful(threads);
                assert_eq!((many.0, many.1), (one.0, one.1), "{threads} threads");
                assert!(many == one, "{threads} threads");
            }
        }
        occt_parallel::set_threads(0);
    }

    #[test]
    fn an_edge_on_a_circle_is_held_where_it_stands_upright_at_its_end() {
        // What a hole across leaves in a cylinder of radius 4, from where it turns back. Its second place is a knot beside
        // that.
        let edge = |poles: [[f64; 2]; 3]| {
            let poles = poles.map(|[y, z]| Pnt::new(4., y, z));
            Curve {
                c: Some(Arc::new(BezierCurve::new(poles.to_vec()).unwrap().into())),
                tb: 1.,
                base: vec![0., 2e-9, 0.25, 0.5, 0.75, 1.],
                held: true,
                radius: 4.,
                ..Curve::default()
            }
        };
        let laid = |poles: [[f64; 2]; 3]| {
            let mut s = Sweep {
                curves: vec![edge(poles)],
                ..Sweep::default()
            };
            s.cut_rings_alike();
            let k = &s.curves[0];
            let off = |&t: &f64| {
                let [x, y] = s.place(k, t);
                x.hypot(y) - 4.
            };
            let most = k.base.iter().map(off).fold(0., f64::max);
            (k.held, k.base.len(), most < 1e-14)
        };
        assert_eq!(laid([[0., 0.], [0., 0.5], [0.4, 1.]]), (true, 5, true));
        assert_eq!(laid([[0., 0.], [0.4, 0.5], [0., 1.]]), (false, 6, false));
        assert!(!laid([[0., 0.], [0., 0.5], [0., 1.]]).0);
    }

    #[test]
    fn what_is_nearly_no_gap_is_on_no_side() {
        let changes = |gaps: &[f64]| {
            let mut c = Changes {
                same: 1.,
                side: 0,
                number: 0,
            };
            gaps.iter().for_each(|&g| c.see(g));
            (c.side, c.number)
        };
        assert_eq!(changes(&[0.5, -0.5]), (0, 0));
        assert_eq!(changes(&[2., 0.5, -0.5, 3.]), (1, 0));
        assert_eq!(changes(&[2., 0.5, -2., -3., 2.]), (1, 2));
    }

    #[test]
    fn angles_are_in_one_turn() {
        assert_eq!(turned(1.), 1.);
        assert!((turned(-1.) - (TAU - 1.)).abs() < 1e-15);
        assert_eq!(
            sorted_apart(vec![3., 1., 1.05, 2., 1.09], 0.1),
            [1., 2., 3.]
        );
    }
}
