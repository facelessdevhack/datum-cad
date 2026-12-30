//! A cubic spline through the exact points of a chain, with its curves on the surfaces beside it.

use std::sync::Arc;

use occt_geom::geom2d::{BSplineCurve2d, Curve2d, GeomCurve2d, HCurve2d, Line2d};
use occt_geom::{BSplineCurve, Curve, GeomCurve, GeomSurface, HCurve, HSurface, Line, Surface};
use occt_gp::{elslib, Dir, Dir2d, Pnt, Pnt2d, Vec3, XYZ};

use super::sampler::Sample;
use super::{interpolated, Through};
use crate::swept::corners::NOTHING;
use crate::swept::{wrong, Fitted, Step};

/// Into how many stretches a chain is cut at first.
const FIRST: usize = 8;

/// mm. Beside a cusp the height of a point is a cube root of its place: this much is left for the curve itself to close it.
const CALM: f64 = 0.02;

/// mm. Room for a straight or shape-preserving fit where a cubic doubles back.
const TURNED: f64 = 2e-3;

/// So often four times less is left, where the curve is too far from the surfaces there.
const CLOSER: usize = 10;

/// A stretch between two places is so many times as long as the ones beside it at most, unless it is no longer than so many
/// times the distance that the curve may be from the surfaces.
const UNEVEN: f64 = 2.0;
const SHORT: f64 = 50.0;

/// A curve through fewer places is a line.
const FEWEST: usize = 4;

/// Beyond so many places a curve is not divided any further.
pub(super) const MANY: usize = 1500;

/// The place at a parameter, coming from another place. None where there is none.
type Places<'a> = dyn Fn(f64, Option<&Sample>) -> Step<Option<Sample>> + 'a;

pub(super) struct Fitter<'a> {
    pub places: &'a Places<'a>,
    pub ta: f64,
    pub tb: f64,
    /// In the order of [`Sample::q`].
    pub on: Vec<HSurface>,
    /// The curve in space, if there is one already: then only its curves on the surfaces are made, with its parameters.
    pub known: Option<HCurve>,
    /// The parameter to begin at, else the middle.
    pub start: Option<f64>,
    /// mm in the map: an end that is given can lie so far beside where the places lead. What goes past it is left out.
    pub given: [Option<f64>; 2],
    /// Which of its ends are cusps.
    pub tips: [bool; 2],
    /// Which of the surfaces is a wall: the curve must run straight on along it.
    pub wall_at: Option<usize>,
    /// mm between the curve and the surfaces, at most.
    pub tol: f64,
}

pub(in crate::swept) fn stretch(a: Pnt2d, b: Pnt2d, t0: f64, t1: f64) -> Step<HCurve2d> {
    let line = BSplineCurve2d::new(vec![a, b], vec![t0, t1], vec![2, 2], 1, false)?;
    Ok(Arc::new(line.into()))
}

/// The poles are columns `at` and `at + 1` of `t`, in rows of `dim`.
pub(in crate::swept) fn flat_curve(t: &Through, dim: usize, at: usize) -> Step<HCurve2d> {
    let poles = t
        .poles
        .chunks_exact(dim)
        .map(|r| Pnt2d::new(r[at], r[at + 1]));
    let c = BSplineCurve2d::new(poles.collect(), t.knots.clone(), t.mults.clone(), 3, false)?;
    Ok(Arc::new(c.into()))
}

/// The poles are the first three columns of `t`, in rows of `dim`.
pub(in crate::swept) fn space_curve(t: &Through, dim: usize) -> Step<HCurve> {
    let poles = t
        .poles
        .chunks_exact(dim)
        .map(|r| Pnt::new(r[0], r[1], r[2]));
    let c = BSplineCurve::new(poles.collect(), t.knots.clone(), t.mults.clone(), 3, false)?;
    Ok(Arc::new(c.into()))
}

fn off(s: &Surface, q: Pnt2d, p: &Pnt) -> Step<f64> {
    Ok(s.d0(q.x(), q.y())?.distance(p))
}

fn between(a: Pnt2d, b: Pnt2d, w: f64) -> Pnt2d {
    Pnt2d::from_xy(a.xy() + (b.xy() - a.xy()) * w)
}

/// The numbers of a place in a row: in space, then on each surface.
fn row(s: &Sample) -> Vec<f64> {
    let flat = s.q.iter().flat_map(|q| [q.x(), q.y()]);
    [s.p.x(), s.p.y(), s.p.z()]
        .into_iter()
        .chain(flat)
        .collect()
}

/// The C1 cubic through rows of numbers, one row per place of `p`, that does not go beyond any two neighbours, in none of
/// its numbers.
pub(super) fn never_beyond(p: Vec<f64>, d: &[Vec<f64>]) -> Through {
    let (n, dim) = (p.len(), d.first().map_or(0, Vec::len));
    let slope = |c: usize, k: usize| (d[k + 1][c] - d[k][c]) / (p[k + 1] - p[k]);
    let tangent = |c: usize, i: usize| {
        if i == 0 {
            return slope(c, 0);
        }
        if i == n - 1 {
            return slope(c, n - 2);
        }
        let (a, b) = (slope(c, i - 1), slope(c, i));
        let (h0, h1) = (p[i] - p[i - 1], p[i + 1] - p[i]);
        if a * b <= 0.0 {
            0.0
        } else {
            3.0 * (h0 + h1) / ((2.0 * h1 + h0) / a + (h1 + 2.0 * h0) / b)
        }
    };
    let mut poles = Vec::with_capacity(2 * n * dim);
    for k in 0..n {
        occt_parallel::tick();
        let before = if k > 0 { p[k] - p[k - 1] } else { 0.0 };
        let after = if k + 1 < n { p[k + 1] - p[k] } else { 0.0 };
        for h in [-before, after] {
            poles.extend((0..dim).map(|c| d[k][c] + h / 3.0 * tangent(c, k)));
        }
    }
    let mut mults = vec![2; n];
    (mults[0], mults[n - 1]) = (4, 4);
    Through {
        knots: p,
        mults,
        poles,
    }
}

fn along_chords(s: &[Sample]) -> Vec<f64> {
    let mut way = 0.0;
    let steps = s
        .windows(2)
        .map(|w| f64::max(1e-9, w[1].p.distance(&w[0].p)));
    std::iter::once(0.0)
        .chain(steps.map(|step| {
            way += step;
            way
        }))
        .collect()
}

impl Fitter<'_> {
    /// The best curve through places of the chain. Where it is too far from the surfaces beside a cusp, its places go closer
    /// to that.
    pub fn fit(&self) -> Step<Fitted> {
        let mut best = self.fit_beside_tips(CALM)?;
        if self.tips == [false; 2] {
            return Ok(best);
        }
        let mut calm = CALM.min(best.a.distance(&best.b));
        for _ in 0..CLOSER {
            if best.dev <= self.tol {
                break;
            }
            calm /= 4.0;
            if let Ok(g) = self.fit_beside_tips(calm) {
                if g.dev < best.dev && (best.swings || !g.swings) {
                    best = g;
                }
            }
        }
        Ok(best)
    }

    /// A fit that has nothing but the curve itself in the last `calm` (mm) beside a cusp.
    fn fit_beside_tips(&self, calm: f64) -> Step<Fitted> {
        let mut s = self.first_places()?;
        self.end_at_given(&mut s);
        self.clear_tips(&mut s, calm)?;
        self.even_out(&mut s)?;
        let (Some(first), Some(last)) = (s.first(), s.last()) else {
            wrong!("a curve has no places");
        };
        let ends = Fitted {
            c: self.known.clone(),
            a: first.p,
            b: last.p,
            qa: first.q.clone(),
            qb: last.q.clone(),
            ..Fitted::default()
        };
        // Or it goes from a corner back to the same one, in the map no farther away than that is known.
        let is_nothing = |x: &Sample| x.p.distance(&ends.a) < NOTHING / 2.0;
        let is_there = |x: &Sample| {
            let far = (x.p.x() - ends.a.x()).hypot(x.p.y() - ends.a.y());
            is_nothing(last) && self.given.iter().all(|room| room.is_some_and(|w| far < w))
        };
        if self.known.is_none() && (s.iter().all(is_nothing) || s.iter().all(is_there)) {
            return Ok(ends);
        }
        if let Some(g) = self.line(&s, &ends)? {
            return Ok(g);
        }
        // Where all but a few places go past the ends that are given there is nothing to lay a curve through.
        let too_few = s.len() < FEWEST;
        if let Some(g) = self.as_good_as_straight(&s, &ends, too_few)? {
            if too_few || g.dev <= self.tol {
                return Ok(g);
            }
        }
        let mut best = self.refined(&mut s, &ends, calm)?;
        if self.known.is_none() && best.swings {
            let start = self.trim_return(&mut s, 0, best.dev);
            s.reverse();
            let finish = self.trim_return(&mut s, 1, best.dev);
            s.reverse();
            if start || finish {
                best = self.refined(&mut s, &ends, calm)?;
            }
        }
        if let Some(g) = self.as_good_as_straight(&s, &ends, best.swings)? {
            if best.swings || g.dev <= f64::max(best.dev, self.tol) {
                return Ok(g);
            }
        }
        if self.known.is_some() {
            return Ok(best);
        }
        // Kinks or very uneven spacing: a shape-preserving C1 cubic cannot overshoot.
        if best.dev > self.tol || best.swings {
            if let Some(g) = self.shape_preserving(&s, &best)? {
                if g.dev < best.dev || (best.swings && g.dev < f64::max(TURNED, 4.0 * best.dev)) {
                    return Ok(g);
                }
            }
        }
        Ok(best)
    }

    /// Places all along the chain, each found from its neighbour, from the start to both ends.
    fn first_places(&self) -> Step<Vec<Sample>> {
        const LOST: &str = "a curve point could not be placed on a surface";
        let (ta, tb) = (self.ta, self.tb);
        let n = FIRST as f64;
        let tm = self.start.unwrap_or((ta + tb) / 2.0);
        let Some(middle) = (self.places)(tm, None)? else {
            wrong!("{LOST}");
        };
        let from = (((tm - ta) / (tb - ta) * n).ceil().max(0.0) as usize).min(FIRST);
        let walk = |to: &mut dyn Iterator<Item = usize>| -> Step<Vec<Sample>> {
            let mut s: Vec<Sample> = Vec::with_capacity(FIRST + 1);
            for i in to {
                let Some(next) = self.next_place(i, s.last().unwrap_or(&middle))? else {
                    wrong!("{LOST}");
                };
                s.push(next);
            }
            Ok(s)
        };
        let after = walk(&mut (from..=FIRST))?;
        let mut s = walk(&mut (0..from).rev())?;
        s.reverse();
        s.extend(after);
        Ok(s)
    }

    fn next_place(&self, i: usize, from: &Sample) -> Step<Option<Sample>> {
        if i != 0 && i != FIRST {
            let t = self.ta + (self.tb - self.ta) * i as f64 / FIRST as f64;
            return (self.places)(t, Some(from));
        }
        // Into the ends in ever smaller steps: another sheet of the face may pass through the very end, and a long step
        // cannot tell the two apart.
        let t = if i == 0 { self.ta } else { self.tb };
        let mut near = from.clone();
        for _ in 0..8 {
            if near.t == t {
                break;
            }
            match (self.places)(t + (near.t - t) / 4.0, Some(&near))? {
                Some(next) => near = next,
                None => break,
            }
        }
        (self.places)(t, Some(&near))
    }

    /// The place at `t`, between places `i` and `i + 1` of `s`. A search from a cusp itself has no way to go: it comes from
    /// the other side there, or wherever the first does not get through.
    fn place_after(&self, s: &[Sample], i: usize, t: f64) -> Step<Option<Sample>> {
        let cusp = usize::from(self.tips[0] && i == 0);
        match (self.places)(t, Some(&s[i + cusp]))? {
            Some(m) => Ok(Some(m)),
            None => (self.places)(t, Some(&s[i + 1 - cusp])),
        }
    }

    /// Whether place `b` lies past the end `a` that is given, seen from `c`: beside it in the map, and back again to the
    /// next.
    fn is_past(&self, end: usize, a: &Sample, b: &Sample, c: &Sample) -> bool {
        self.given[end].is_some_and(|room| {
            (b.p.x() - a.p.x()).hypot(b.p.y() - a.p.y()) < room
                && Vec3::from_points(&a.p, &b.p).dot(&Vec3::from_points(&b.p, &c.p)) < 0.0
        })
    }

    /// Leaves out the places that go past an end that is given.
    fn end_at_given(&self, s: &mut Vec<Sample>) {
        while s.len() > 3 && self.is_past(0, &s[0], &s[1], &s[2]) {
            s.remove(1);
        }
        while let [.., c, b, a] = s.as_slice() {
            if s.len() <= 3 || !self.is_past(1, a, b, c) {
                break;
            }
            s.remove(s.len() - 2);
        }
    }

    /// The last step to a given corner can jump back to an earlier
    /// place of the same curve. Keep that corner at the earlier parameter.
    fn trim_return(&self, s: &mut Vec<Sample>, end: usize, dev: f64) -> bool {
        let (Some(room), Some(wall)) = (self.given[end], self.wall_at) else {
            return false;
        };
        if s.len() <= FEWEST || self.tips[end] {
            return false;
        }
        let (a, b, c) = (&s[0], &s[1], &s[2]);
        let back = Vec3::from_points(&a.p, &b.p);
        if back.magnitude() <= UNEVEN * b.p.distance(&c.p)
            || back.dot(&Vec3::from_points(&b.p, &c.p)) >= 0.0
        {
            return false;
        }
        let u = |x: &Sample| x.q[wall].x();
        let along = |x: &Sample| (u(x) - u(a)) * (u(b) - u(a)).signum();
        if along(b) <= 0.0 || along(&s[s.len() - 1]) >= 0.0 {
            return false;
        }
        for i in 2..=s.len() - FEWEST + 1 {
            occt_parallel::tick();
            let (left, right) = (&s[i - 1], &s[i]);
            if along(right) > 0.0 {
                continue;
            }
            let w = along(left) / (along(left) - along(right));
            let p = left
                .p
                .translated(&(Vec3::from_points(&left.p, &right.p) * w));
            if !(0.0..1.0).contains(&w)
                || p.distance(&a.p) > room.max(self.tol).max(dev).min(TURNED)
            {
                return false;
            }
            let t = left.t + (right.t - left.t) * w;
            s.drain(1..i);
            s[0].t = t;
            return true;
        }
        false
    }

    fn clear_tips(&self, s: &mut Vec<Sample>, calm: f64) -> Step {
        let (Some(a), Some(b)) = (s.first(), s.last()) else {
            return Ok(());
        };
        if self.tips == [false; 2] {
            return Ok(());
        }
        let (a, b, n) = (a.p, b.p, s.len());
        let keep = f64::min(calm, a.distance(&b) * 0.2);
        let mut i = 0;
        s.retain(|x| {
            i += 1;
            i == 1
                || i == n
                || !((self.tips[0] && x.p.distance(&a) < keep)
                    || (self.tips[1] && x.p.distance(&b) < keep))
        });
        while s.len() < 5 {
            let (mut widest, mut most) = (0, -1.0);
            for i in 0..s.len() - 1 {
                let mut d = s[i].p.distance(&s[i + 1].p);
                if (self.tips[0] && i == 0) || (self.tips[1] && i + 2 == s.len()) {
                    d *= 0.3;
                }
                if d > most {
                    (widest, most) = (i, d);
                }
            }
            let t = (s[widest].t + s[widest + 1].t) / 2.0;
            match self.place_after(s, widest, t)? {
                Some(m) => s.insert(widest + 1, m),
                None => break,
            }
        }
        Ok(())
    }

    /// Divides stretches that are much longer than the ones beside them. Where a border on a sheet that turns over starts at
    /// its fold, its height goes like a square root of the way: evenly along the wall the places are far apart there and
    /// close behind it. A curve through them leaves on the wrong side, though it lies on both surfaces, for these touch each
    /// other there.
    fn even_out(&self, s: &mut Vec<Sample>) -> Step {
        if self.wall_at.is_none() || self.known.is_some() {
            return Ok(());
        }
        for _ in 0..12 {
            occt_parallel::tick();
            let long: Vec<f64> = s.windows(2).map(|w| w[1].p.distance(&w[0].p)).collect();
            let is_uneven = |i: usize| {
                let beside = [i.checked_sub(1), Some(i + 1)].into_iter().flatten();
                let least = beside
                    .filter_map(|j| long.get(j))
                    .copied()
                    .fold(f64::MAX, f64::min);
                long[i] > UNEVEN * least && long[i] > SHORT * self.tol
            };
            let split: Vec<bool> = (0..long.len()).map(is_uneven).collect();
            if !split.contains(&true) {
                break;
            }
            let more = self.divided(s, &split)?;
            if more.len() == s.len() {
                break;
            }
            *s = more;
        }
        Ok(())
    }

    /// None if the places are not on one line, in space and on the surfaces.
    fn line(&self, s: &[Sample], ends: &Fitted) -> Step<Option<Fitted>> {
        let a = ends.a.xyz();
        let d = ends.b.xyz() - a;
        let len = d.modulus();
        if len.is_nan() || len <= 1e-9 {
            return Ok(None);
        }
        for x in s {
            let w = match self.known {
                Some(_) => (x.t - self.ta) / (self.tb - self.ta),
                None => (x.p.xyz() - a).dot(d) / (len * len),
            };
            if self.known.is_none() && (a + d * w - x.p.xyz()).modulus() > 1e-8 {
                return Ok(None);
            }
            for (on, (&qa, &qb)) in self.on.iter().zip(ends.qa.iter().zip(&ends.qb)) {
                if off(on, between(qa, qb, w), &x.p)? > 1e-8 {
                    return Ok(None);
                }
            }
        }
        let mut g = ends.clone();
        (g.t0, g.t1) = match self.known {
            Some(_) => (self.ta, self.tb),
            None => (0.0, len),
        };
        if self.known.is_none() {
            g.c = Some(Arc::new(
                Line::from_pnt_dir(ends.a, Dir::from_xyz(d)?).into(),
            ));
        }
        let l = g.t1 - g.t0;
        let ways: Vec<_> = ends
            .qa
            .iter()
            .zip(&ends.qb)
            .map(|(a, b)| (*a, *b))
            .collect();
        let unit = ways
            .iter()
            .all(|(a, b)| ((b.xy() - a.xy()).modulus() - l).abs() <= 1e-9 * f64::max(1.0, l));
        for (a, b) in ways {
            g.pc.push(Some(if unit {
                let along = Dir2d::from_xy(b.xy() - a.xy())?;
                let origin = Pnt2d::from_xy(a.xy() - along.xy() * g.t0);
                Arc::new(Curve2d::from(Line2d::from_pnt_dir(origin, along)))
            } else {
                stretch(a, b, g.t0, g.t1)?
            }));
        }
        Ok(Some(g))
    }

    /// On a sheet that stands nearly upright the places along a tiny stretch are not known in their order: they go to and
    /// fro by two thousandths of a mm at most. It is as good as straight.
    fn as_good_as_straight(
        &self,
        s: &[Sample],
        ends: &Fitted,
        turned: bool,
    ) -> Step<Option<Fitted>> {
        let chord = ends.a.distance(&ends.b);
        if self.known.is_some() || chord < 1e-7 || chord > 0.05 {
            return Ok(None);
        }
        let turns = |w: &[Sample]| {
            let (a, b, c) = (&w[0].p, &w[1].p, &w[2].p);
            Vec3::from_points(a, b).dot(&Vec3::from_points(b, c)) < 0.0
        };
        if !turned && !s.windows(3).any(turns) {
            return Ok(None);
        }
        let a: XYZ = ends.a.xyz();
        let d = ends.b.xyz() - a;
        let mut away: f64 = 0.0;
        // Where a loose edge left hardly a place between the ends that are given, on a steep face these say nothing of the
        // height. What counts is that the line lies on both surfaces.
        for x in s.iter().filter(|_| s.len() >= FEWEST) {
            let w = ((x.p.xyz() - a).dot(d) / (chord * chord)).clamp(0.0, 1.0);
            away = away.max((a + d * w - x.p.xyz()).modulus());
        }
        for i in 0..=16 {
            let w = f64::from(i) / 16.0;
            let p = Pnt::from_xyz(a + d * w);
            for (on, (&qa, &qb)) in self.on.iter().zip(ends.qa.iter().zip(&ends.qb)) {
                away = away.max(off(on, between(qa, qb, w), &p)?);
            }
        }
        if away > TURNED {
            return Ok(None);
        }
        let mut g = ends.clone();
        (g.t0, g.t1, g.dev) = (0.0, chord, away);
        g.c = Some(Arc::new(
            Line::from_pnt_dir(ends.a, Dir::from_xyz(d)?).into(),
        ));
        for (&a, &b) in ends.qa.iter().zip(&ends.qb) {
            g.pc.push(Some(stretch(a, b, 0.0, chord)?));
        }
        Ok(Some(g))
    }

    /// Splines through more and more places, until one is as near to the surfaces as asked for: the best of them.
    fn refined(&self, s: &mut Vec<Sample>, ends: &Fitted, calm: f64) -> Step<Fitted> {
        let mut best: Option<Fitted> = None;
        for _ in 0..16 {
            occt_parallel::tick();
            let (g, far) = self.through(s, ends, calm)?;
            let better = best.as_ref().is_none_or(|best| {
                if g.swings == best.swings {
                    g.dev < best.dev
                } else {
                    best.swings && g.dev < 1e-3
                }
            });
            if better {
                best = Some(g);
            }
            if s.len() > MANY || !far.contains(&true) {
                break;
            }
            let more = self.divided(s, &far)?;
            if more.len() == s.len() {
                break;
            }
            *s = more;
        }
        match best {
            Some(best) => Ok(best),
            None => wrong!("a curve could not be fitted"),
        }
    }

    /// The places, with one more in the middle of each stretch that `far` names.
    fn divided(&self, s: &[Sample], far: &[bool]) -> Step<Vec<Sample>> {
        let mut r = Vec::with_capacity(2 * s.len());
        for (i, x) in s.iter().enumerate() {
            r.push(x.clone());
            let Some(y) = s.get(i + 1).filter(|_| far.get(i) == Some(&true)) else {
                continue;
            };
            if y.t - x.t > 1e-11 * (self.tb - self.ta) {
                if let Some(m) = self.place_after(s, i, (x.t + y.t) / 2.0)? {
                    let is_past = (i == 0 && self.is_past(0, x, &m, y))
                        || (i + 2 == s.len() && self.is_past(1, y, &m, x));
                    let apart = !is_past && m.p.distance(&x.p) > 1e-8 && m.p.distance(&y.p) > 1e-8;
                    if self.known.is_some() || apart {
                        r.push(m);
                    }
                }
            }
        }
        Ok(r)
    }

    /// The spline through these places, and which stretches need another place between them.
    fn through(&self, s: &[Sample], ends: &Fitted, calm: f64) -> Step<(Fitted, Vec<bool>)> {
        let n = s.len();
        let p = match self.known {
            Some(_) => s.iter().map(|x| x.t).collect(),
            None => along_chords(s),
        };
        let dim = 3 + 2 * self.on.len();
        let Some(spline) = interpolated(&p, dim, s.iter().flat_map(row).collect(), 3) else {
            wrong!("a curve could not be interpolated");
        };
        let mut flat = Vec::with_capacity(self.on.len());
        for j in 0..self.on.len() {
            flat.push(flat_curve(&spline, dim, 3 + 2 * j)?);
        }
        let c = match &self.known {
            Some(c) => c.clone(),
            None => space_curve(&spline, dim)?,
        };
        // The source's own edge tolerance cannot be fitted away.
        let mut own = vec![0.0; n];
        for (own, x) in own.iter_mut().zip(s) {
            for (on, &q) in self.on.iter().zip(&x.q) {
                *own = f64::max(*own, off(on, q, &x.p)?);
            }
        }
        let mut far = vec![false; n];
        let mut swings = false;
        let mut most: f64 = 0.0;
        for i in 0..n - 1 {
            let mut e: f64 = 0.0;
            for w in [0.25, 0.5, 0.75] {
                let t = p[i] + (p[i + 1] - p[i]) * w;
                let there = c.d0(t)?;
                for (on, flat) in self.on.iter().zip(&flat) {
                    e = e.max(off(on, flat.d0(t)?, &there)?);
                }
            }
            most = most.max(e);
            let tip = ((self.tips[0] && i == 0) || (self.tips[1] && i + 2 == n))
                && s[i].p.distance(&s[i + 1].p) < 2.0 * calm;
            if !tip && e > self.tol + 1.5 * f64::max(own[i], own[i + 1]) {
                far[i] = true;
            }
            if self.swings(&s[i..i + 2], &p[i..i + 2], &c, &flat)? {
                swings = true;
                far[i] |= n < 400 && p[i + 1] - p[i] > 1e-6;
            }
        }
        let g = Fitted {
            c: Some(c),
            t0: p[0],
            t1: p[n - 1],
            dev: own.into_iter().fold(most, f64::max),
            swings,
            pc: flat.into_iter().map(Some).collect(),
            ..ends.clone()
        };
        Ok((g, far))
    }

    /// Whether the fit swings back along the wall between two places, or past one of them. Near a steep end it may do so by
    /// a hair: a wire that crosses itself. It can lie on both surfaces all the same, where the face stands upright there as
    /// well.
    fn swings(&self, s: &[Sample], p: &[f64], c: &Curve, flat: &[HCurve2d]) -> Step<bool> {
        let Some(at) = self.wall_at else {
            return Ok(false);
        };
        let (x0, x1) = (s[0].q[at].x(), s[1].q[at].x());
        let mut e = 1e-13 * (1.0 + x0.abs());
        let way = if x0 > x1 { -1.0 } else { 1.0 };
        let mut last = x0;
        for w in [0.03, 0.1, 0.25, 0.5, 0.75, 0.9, 0.97] {
            let t = p[0] + (p[1] - p[0]) * w;
            let x = match &*self.on[at] {
                Surface::Plane(plane) => {
                    e = 1e-12;
                    elslib::plane_parameters(plane.pln().position(), &c.d0(t)?).0
                }
                _ => flat[at].d0(t)?.x(),
            };
            if (x - last) * way < -e || (x1 - x) * way < -e {
                return Ok(true);
            }
            last = x;
        }
        Ok(false)
    }

    /// The curve that [`never_beyond`] lays through the places.
    fn shape_preserving(&self, s: &[Sample], best: &Fitted) -> Step<Option<Fitted>> {
        let mut r: Vec<Sample> = Vec::with_capacity(s.len());
        for (i, x) in s.iter().enumerate() {
            let last = i + 1 == s.len();
            let near = r.last().is_some_and(|b| x.p.distance(&b.p) <= 2e-6);
            if near && !last {
                continue;
            }
            if near && r.len() > 1 {
                r.pop();
            }
            r.push(x.clone());
        }
        let n = r.len();
        if n < 2 {
            return Ok(None);
        }
        let p = along_chords(&r);
        let d: Vec<Vec<f64>> = r.iter().map(row).collect();
        let dim = 3 + 2 * self.on.len();
        let spline = never_beyond(p, &d);
        let c = space_curve(&spline, dim)?;
        let mut flat = Vec::with_capacity(self.on.len());
        for j in 0..self.on.len() {
            flat.push(flat_curve(&spline, dim, 3 + 2 * j)?);
        }
        let mut dev: f64 = 0.0;
        for p in spline.knots.windows(2) {
            for w in [0.0, 0.25, 0.5, 0.75] {
                let t = p[0] + (p[1] - p[0]) * w;
                let there = c.d0(t)?;
                for (on, flat) in self.on.iter().zip(&flat) {
                    dev = dev.max(off(on, flat.d0(t)?, &there)?);
                }
            }
        }
        Ok(Some(Fitted {
            c: Some(c),
            pc: flat.into_iter().map(Some).collect(),
            t0: 0.0,
            t1: spline.knots[n - 1],
            dev,
            swings: false,
            ..best.clone()
        }))
    }
}

#[cfg(test)]
mod tests {
    use occt_geom::{CylindricalSurface, Plane};
    use occt_gp::{gp, Ax3};

    use super::*;

    fn at(t: f64, p: Pnt, q: Pnt2d) -> Sample {
        Sample { t, p, q: vec![q] }
    }

    /// The fit through `place(t)` for `t` from 0 to 1, on one surface.
    fn fitted(on: Surface, tol: f64, place: impl Fn(f64) -> (Pnt, Pnt2d)) -> Fitted {
        let fitter = Fitter {
            places: &|t, _| {
                let (p, q) = place(t);
                Ok(Some(at(t, p, q)))
            },
            ta: 0.0,
            tb: 1.0,
            on: vec![Arc::new(on)],
            known: None,
            start: None,
            given: [None; 2],
            tips: [false; 2],
            wall_at: None,
            tol,
        };
        fitter.fit().unwrap()
    }

    fn ground() -> Surface {
        Plane::new(Ax3::new(gp::ORIGIN, gp::DZ, gp::DX).unwrap()).into()
    }

    fn apart(g: &Fitted, on: &Surface) -> f64 {
        let (c, flat) = (g.c.as_ref().unwrap(), g.pc[0].as_ref().unwrap());
        let places = (0..=100).map(|i| g.t0 + (g.t1 - g.t0) * f64::from(i) / 100.0);
        places
            .map(|t| off(on, flat.d0(t).unwrap(), &c.d0(t).unwrap()).unwrap())
            .fold(0.0, f64::max)
    }

    #[test]
    fn a_straight_border_is_a_line() {
        let g = fitted(ground(), 2e-5, |t| {
            let w = t * t;
            (
                Pnt::new(3.0 * w, 4.0 * w, 0.0),
                Pnt2d::new(3.0 * w, 4.0 * w),
            )
        });
        assert!(matches!(**g.c.as_ref().unwrap(), Curve::Line(_)), "{g:?}");
        assert!(
            matches!(**g.pc[0].as_ref().unwrap(), Curve2d::Line(_)),
            "{g:?}"
        );
        assert_eq!((g.t0, g.t1), (0.0, 5.0));
        assert!(apart(&g, &ground()) < 1e-12);
    }

    #[test]
    fn a_helix_is_as_near_to_its_cylinder_as_asked_for() {
        let axes = Ax3::new(gp::ORIGIN, gp::DZ, gp::DX).unwrap();
        let on = Surface::from(CylindricalSurface::new(axes, 2.0).unwrap());
        let g = fitted(on.clone(), 2e-5, |t| {
            let (u, v) = (3.0 * t, 5.0 * t * t);
            (on.d0(u, v).unwrap(), Pnt2d::new(u, v))
        });
        assert!(!g.swings && g.dev < 2e-5, "{}", g.dev);
        assert!(apart(&g, &on) < 3e-5);
        assert!(g.a.distance(&on.d0(0.0, 0.0).unwrap()) < 1e-12);
        assert!(g.b.distance(&on.d0(3.0, 5.0).unwrap()) < 1e-12);
    }

    #[test]
    fn a_tiny_zigzag_is_straight() {
        let zigzag = |t: f64| {
            let x = 0.01 * t + 1e-3 * (t * 50.0).sin();
            (Pnt::new(x, 0.0, 0.0), Pnt2d::new(x, 0.0))
        };
        let g = fitted(ground(), 2e-5, zigzag);
        assert!(matches!(**g.c.as_ref().unwrap(), Curve::Line(_)), "{g:?}");
        assert_eq!(g.t0, 0.0);
    }

    #[test]
    fn the_last_step_returns_to_a_given_corner() {
        let fitter = Fitter {
            places: &|_, _| Ok(None),
            ta: 0.0,
            tb: 1.0,
            on: vec![Arc::new(ground())],
            known: None,
            start: None,
            given: [Some(1e-6), None],
            tips: [false; 2],
            wall_at: Some(0),
            tol: 2e-5,
        };
        let path = |y| {
            let places = [
                (0.0, 0.0),
                (0.01, 0.0),
                (0.009, y),
                (-0.009, y),
                (-0.02, y),
                (-0.03, y),
            ];
            places
                .into_iter()
                .enumerate()
                .map(|(i, (x, y))| at(i as f64 / 5.0, Pnt::new(x, y, 0.0), Pnt2d::new(x, y)))
                .collect::<Vec<_>>()
        };
        let mut points = path(0.0);
        assert!(fitter.trim_return(&mut points, 0, 0.0));
        assert_eq!(points.len(), 4);
        assert_eq!(points[0].t, 0.5);
        assert_eq!(points[0].p, gp::ORIGIN);
        assert!(!fitter.trim_return(&mut path(0.001), 0, 0.0));
    }

    #[test]
    fn a_fit_that_misses_the_wall_can_also_double_back() {
        let axes = Ax3::new(gp::ORIGIN, gp::DZ, gp::DX).unwrap();
        let on = Surface::from(CylindricalSurface::new(axes, 2.0).unwrap());
        let samples: Vec<_> = [0.0, 0.0001, 0.0002, 0.8]
            .into_iter()
            .enumerate()
            .map(|(i, u)| {
                let v = i as f64;
                at(u, on.d0(u, v).unwrap(), Pnt2d::new(u, v))
            })
            .collect();
        let fitter = Fitter {
            places: &|_, _| Ok(None),
            ta: 0.0,
            tb: 0.8,
            on: vec![Arc::new(on)],
            known: None,
            start: None,
            given: [None; 2],
            tips: [false; 2],
            wall_at: Some(0),
            tol: 2e-5,
        };
        let (g, far) = fitter.through(&samples, &Fitted::default(), CALM).unwrap();
        assert!(far[..3].iter().all(|&bad| bad));
        assert!(g.swings);
    }

    #[test]
    fn a_kink_is_not_overshot() {
        // A corner, and places on either side that lie very unevenly.
        let xs = [0.0, 0.9, 1.0, 1.0001, 2.0, 5.0];
        let s: Vec<Sample> = xs
            .iter()
            .map(|&x| {
                let y = f64::max(0.0, x - 1.0);
                at(x, Pnt::new(x, y, 0.0), Pnt2d::new(x, y))
            })
            .collect();
        let fitter = Fitter {
            places: &|_, _| Ok(None),
            ta: 0.0,
            tb: 5.0,
            on: vec![Arc::new(ground())],
            known: None,
            start: None,
            given: [None; 2],
            tips: [false; 2],
            wall_at: None,
            tol: 2e-5,
        };
        let g = fitter
            .shape_preserving(&s, &Fitted::default())
            .unwrap()
            .unwrap();
        let c = g.c.as_ref().unwrap();
        let mut before = -1e-12;
        for i in 0..=200 {
            let p = c.d0(g.t1 * f64::from(i) / 200.0).unwrap();
            assert!(
                p.y() >= before - 1e-12 && p.y() <= 4.0 + 1e-12,
                "{p:?} after {before}"
            );
            before = p.y();
        }
        assert!(g.dev < 1e-12);
    }
}
