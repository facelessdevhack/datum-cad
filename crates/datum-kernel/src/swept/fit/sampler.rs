//! The exact points of a chain: where the curve it runs along lies on the surface beside it.

use occt_gp::{Pnt, Pnt2d};

use super::{foot, is_one_place};
use crate::swept::borders::{facing, turned_to};
use crate::swept::locate::apart;
use crate::swept::{Chain, Hit, Side, Surf, Sweep, Vec2, Wall};

#[derive(Clone, Debug)]
pub(super) struct Sample {
    /// Of the chain's curve.
    pub t: f64,
    pub p: Pnt,
    /// On every surface the curve lies on: never empty.
    pub q: Vec<Pnt2d>,
}

/// The points of a chain on the face at one side of it.
pub(super) struct Sampler<'a> {
    sweep: &'a Sweep,
    c: &'a Chain,
    /// Which curve of the face the border is, and a place of the face.
    own: Side,
    hit: Hit,
    m: usize,
    left: bool,
    /// The wall over the chain, and how far above the points it stands.
    wall: Option<(&'a Wall, f64)>,
    /// Parameters of the chain's curve and of the face's own one at the points of the map where both run.
    pairs: Vec<(f64, f64)>,
    /// The chain runs along a fold of the same face, and this is the sheet behind it.
    behind_fold: bool,
    /// The chain runs along a curve of the same face, but this is another place of the face.
    behind_curve: bool,
}

fn pair(q: Pnt2d) -> (f64, f64) {
    (q.x(), q.y())
}

/// The sine of a face against the move from which on it stands upright, as good as.
const UPRIGHT: f64 = 1e-5;
/// mm. Its edge is right there if a place of it is no farther than this on the face, and it runs through the place in the
/// map if it is no farther than that from it.
const NEAR_EDGE: f64 = 1e-3;
const ON_EDGE: f64 = 1e-7;
/// Into how many steps the way to a place is divided where one did not lead there.
const STEPS: [i32; 2] = [4, 16];

impl<'a> Sampler<'a> {
    pub fn new(
        sweep: &'a Sweep,
        c: &'a Chain,
        own: Side,
        hit: Hit,
        m: usize,
        left: bool,
        wall: Option<(&'a Wall, f64)>,
    ) -> Sampler<'a> {
        let mut pairs = Vec::new();
        if let Some(k) = own.k.filter(|&k| k != c.curve) {
            for &h in &c.h {
                let at = |v: usize| {
                    let on = |k: usize| sweep.tag_param(h / 2, k, v);
                    Some((on(c.curve)?, on(k)?))
                };
                let ends = (at(sweep.map.tail(h)), at(sweep.map.head(h)));
                if let (Some(a), Some(b)) = ends {
                    if pairs.is_empty() {
                        pairs.push(a);
                    }
                    pairs.push(b);
                }
            }
        }
        let curve = &sweep.curves[c.curve];
        let another = own.k != Some(c.curve);
        let beside = |s: &crate::swept::CurveSide| s.face == hit.face;
        Sampler {
            sweep,
            c,
            own,
            hit,
            m,
            left,
            wall,
            pairs,
            behind_fold: another && curve.fold && curve.s.first().is_some_and(beside),
            behind_curve: another && curve.s.iter().any(beside),
        }
    }

    /// The place at `t`, coming from the place `from`. None where there is none.
    pub fn at(&self, t: f64, from: Option<&Sample>) -> Option<Sample> {
        match from {
            Some(from) if self.behind_fold => self.come_down(t, from, 0),
            _ => self.step(t, from),
        }
    }

    /// The fold itself is also a solution above its own curve: come down to a tip in steps that keep off it.
    fn come_down(&self, t: f64, from: &Sample, depth: usize) -> Option<Sample> {
        let next = self.step(t, Some(from))?;
        let (before, after) = (self.off_curve(from), self.off_curve(&next));
        if depth < 10 && before > 1e-3 && (after < 0.55 * before || after > 2.5 * before + 0.05) {
            let middle = self.come_down((from.t + t) / 2.0, from, depth + 1)?;
            return self.come_down(t, &middle, depth + 1);
        }
        Some(next)
    }

    fn on_curve(&self, t: f64) -> Pnt {
        self.sweep.curve_point(&self.sweep.curves[self.c.curve], t)
    }

    fn off_curve(&self, s: &Sample) -> f64 {
        s.p.distance(&self.on_curve(s.t))
    }

    fn step(&self, t: f64, from: Option<&Sample>) -> Option<Sample> {
        occt_parallel::tick();
        let sweep = self.sweep;
        let (p, q) = match self.own.k {
            Some(k) => {
                let z = if k == self.c.curve {
                    t
                } else {
                    self.beside(k, t)
                };
                let k = &sweep.curves[k];
                (sweep.curve_point(k, z), sweep.curve_uv(k, self.own.ks, z))
            }
            None => {
                let s = &sweep.faces[self.hit.face];
                let (u, v) = self.on_sheet(s, t, from)?;
                let q = Pnt2d::new(u, v);
                (s.at(q), q)
            }
        };
        if !(p.x().is_finite() && p.y().is_finite() && p.z().is_finite()) {
            return None;
        }
        let mut places = vec![q];
        if let Some((w, up)) = self.wall {
            places.push(w.uv(t, &Pnt::new(p.x(), p.y(), p.z() + up)));
        }
        Some(Sample { t, p, q: places })
    }

    /// The parameter of the face's own curve `k` beside place `t` of the chain's curve.
    fn beside(&self, k: usize, t: f64) -> f64 {
        let sweep = self.sweep;
        let x = sweep.curve_xy(self.c.curve, t);
        let from_end = |end: f64| sweep.closest(k, sweep.closest_guess(k, end, x), x);
        let (ta, tb) = (sweep.curves[k].ta, sweep.curves[k].tb);
        let n = self.pairs.len();
        let Some(i) = (1..n).find(|&i| i + 1 == n || self.pairs[i].0 >= t) else {
            return from_end(ta);
        };
        let (a, b) = (self.pairs[i - 1], self.pairs[i]);
        let f = ((t - a.0) / f64::max(1e-300, b.0 - a.0)).clamp(0.0, 1.0);
        let mut z = sweep.closest(k, a.1 + f * (b.1 - a.1), x);
        // Past the end of a curve that nearly stands upright the search can stop anywhere on it.
        let far = |y: f64| {
            let o = sweep.curve_xy(k, y);
            (o[0] - x[0]).hypot(o[1] - x[1])
        };
        if far(z) > 1e-4 {
            for end in [ta, tb] {
                for o in [end, from_end(end)] {
                    if far(o) < far(z) {
                        z = o;
                    }
                }
            }
        }
        z
    }

    /// The place over the chain of a sheet that has no border of its own there.
    fn on_sheet(&self, s: &Surf, t: f64, from: Option<&Sample>) -> Option<(f64, f64)> {
        let x = self.sweep.curve_xy(self.c.curve, t);
        let at = match from {
            Some(from) => self.follow(s, x, t, from),
            None => self.look_beside(x, t),
        }
        .or_else(|| self.lifted(s, x, t, from))
        .or_else(|| self.nearest_end(s, x, from))?;
        Some(self.on_own_edge(s, x, at).unwrap_or(at))
    }

    /// Where a patch stands upright, such as beside a flat side along the move, a billionth of a mm sideways is a hundredth
    /// of a mm in height and more. If the patch ends right there, its own edge says how high: along that the height goes
    /// with the way.
    fn on_own_edge(&self, s: &Surf, x: Vec2, (u, v): (f64, f64)) -> Option<(f64, f64)> {
        if !s.rect || s.side || s.normal_z(u, v).abs() > UPRIGHT {
            return None;
        }
        let p = s.at(Pnt2d::new(u, v));
        let borders = [(0, s.u0), (0, s.u1), (1, s.v0), (1, s.v1)];
        let found = borders.into_iter().filter_map(|(k, end)| {
            let place = |w: f64| if k == 0 { (end, w) } else { (w, end) };
            let (from, to) = if k == 0 { (s.v0, s.v1) } else { (s.u0, s.u1) };
            let beside = |w: f64| {
                let (u, v) = place(w);
                s.at(Pnt2d::new(u, v))
            };
            let mut w = if k == 0 { v } else { u };
            if beside(w).distance(&p) > NEAR_EDGE {
                return None;
            }
            for _ in 0..30 {
                let (u, v) = place(w);
                let d = s.d1(u, v);
                let along = if k == 0 { d.d1v } else { d.d1u };
                let aa = along.x() * along.x() + along.y() * along.y();
                let step = ((x[0] - d.p.x()) * along.x() + (x[1] - d.p.y()) * along.y()) / aa;
                if !step.is_finite() || step.abs() > to - from {
                    return None;
                }
                w = (w + step).clamp(from, to);
                if step.abs() < 1e-13 * (to - from) {
                    break;
                }
            }
            let q = beside(w);
            let off = (q.x() - x[0]).hypot(q.y() - x[1]);
            (off < ON_EDGE).then_some((off, place(w)))
        });
        found.min_by(|a, b| a.0.total_cmp(&b.0)).map(|f| f.1)
    }

    /// Below 0 where the surface is not seen from the side in question.
    fn seen(&self, s: &Surf, (u, v): (f64, f64)) -> f64 {
        turned_to(s, self.m, u, v)
    }

    fn follow(&self, s: &Surf, x: Vec2, t: f64, from: &Sample) -> Option<(f64, f64)> {
        let sweep = self.sweep;
        let before = from.q[0];
        let there = |x: Vec2, t: f64, from: &Sample| {
            let before = from.q[0];
            let at = sweep.solve(s, x, pair(before), 0.1)?;
            let p = s.at(Pnt2d::new(at.0, at.1));
            let dx = apart([p.x(), p.y()], &from.p);
            let leaves = self.seen(s, at) < -1e-6
                || p.distance(&from.p)
                    > sweep.jump(s, before, s.normal_z(at.0, at.1).abs(), dx)
                // The wall's far side does not drop onto its near side at once.
                || (self.behind_curve
                    && p.distance(&self.on_curve(t)) < 1e-5
                    && self.off_curve(from) > 1e-3);
            (!leaves).then_some(at)
        };
        if let Some(at) = there(x, t, from) {
            return Some(at);
        }
        // On a sheet that stands nearly upright a long step can miss the place. Shorter ones do not.
        for steps in STEPS {
            let mut last = from.clone();
            let mut at = None;
            for i in 1..=steps {
                let w = f64::from(i) / f64::from(steps);
                let t = if i == steps {
                    t
                } else {
                    from.t + (t - from.t) * w
                };
                at = there(sweep.curve_xy(self.c.curve, t), t, &last);
                let Some((u, v)) = at else { break };
                let q = Pnt2d::new(u, v);
                (last.t, last.p) = (t, s.at(q));
                last.q[0] = q;
            }
            if at.is_some() {
                return at;
            }
        }
        // The sheet ends a hair before this point: stay at its nearest place rather than change sheets.
        let (away, mut at) = sweep.stay(s, self.m, x, pair(before));
        let turned = if self.behind_fold { -1e-6 } else { -1e-5 };
        let reach = if self.behind_fold {
            1e-3
        } else {
            f64::max(1e-3, sweep.jump(s, before, 1.0, apart(x, &from.p)))
        };
        let mut most = s.at(Pnt2d::new(at.0, at.1)).distance(&from.p);
        let stays = away < sweep.options.thin && self.seen(s, at) > turned && most < reach;
        if !stays {
            return None;
        }
        // Unless it does not end: beside an upright place the search can lose its way, and so it can right from a fold,
        // where the sheet begins like a square root. Then it goes on nearer than the place found, or straight up or down
        // from there.
        let end = Pnt2d::new(at.0, at.1);
        let mut above = f64::MAX;
        for i in sweep.hits(x, Some(self.hit.face)) {
            if i.sgn != facing(self.m) {
                continue;
            }
            let q = Pnt2d::new(i.u, i.v);
            let p = s.at(q);
            if self.behind_curve && p.distance(&self.on_curve(t)) < 1e-5 {
                continue;
            }
            let far = p.distance(&from.p);
            let is_above = is_one_place(s, end, q);
            if (is_above && far < above) || (above == f64::MAX && far < most) {
                if is_above {
                    above = far;
                }
                most = far;
                at = (i.u, i.v);
            }
        }
        Some(at)
    }

    /// Looks for the sheet from a little way into the region that it is seen in.
    fn look_beside(&self, x: Vec2, t: f64) -> Option<(f64, f64)> {
        let sweep = self.sweep;
        let d = sweep.curve_direction(self.c.curve, t);
        let n = d[0].hypot(d[1]);
        if n.is_nan() || n <= 0.0 {
            return None;
        }
        let h = *self.c.h.get(self.c.h.len() / 2)?;
        let (into, h) = if self.left {
            ([-d[1] / n, d[0] / n], h)
        } else {
            ([d[1] / n, -d[0] / n], h ^ 1)
        };
        let place = sweep.beside(&self.hit, self.m, x, into, sweep.room(h))?;
        Some(pair(place.0))
    }

    /// The place of the face over `x`, whatever way leads there.
    fn lifted(&self, s: &Surf, x: Vec2, t: f64, from: Option<&Sample>) -> Option<(f64, f64)> {
        let sweep = self.sweep;
        let inner = t > self.c.ta && t < self.c.tb;
        let fold = (self.behind_curve && inner).then(|| self.on_curve(t));
        let (q, p) = sweep.lift(&self.hit, self.m, x, fold)?;
        let Some(from) = from else {
            return Some(pair(q));
        };
        let step = p.distance(&from.p);
        let dx = apart([p.x(), p.y()], &from.p);
        if step > sweep.jump(s, from.q[0], s.normal_z(q.x(), q.y()).abs(), dx) {
            return None;
        }
        // Far from the last place. If the patch ends right beside `x` at the height of that one, its end is right, and not
        // another sheet far away.
        if step > 1e-2 {
            let here = Pnt::new(x[0], x[1], from.p.z());
            let (u, v) = foot(s, here, pair(from.q[0]));
            let border = (!s.u_periodic && (u <= s.su0 || u >= s.su1))
                || (!s.v_periodic && (v <= s.sv0 || v >= s.sv1));
            if border
                && s.at(Pnt2d::new(u, v)).distance(&here) < 2e-3
                && self.seen(s, (u, v)) > -1e-6
            {
                return Some((u, v));
            }
        }
        Some(pair(q))
    }

    /// Where the sheet ends nearest to `x`, seen from the last place or from the middle of the region.
    fn nearest_end(&self, s: &Surf, x: Vec2, from: Option<&Sample>) -> Option<(f64, f64)> {
        let sweep = self.sweep;
        let end = |start: (f64, f64)| {
            let (away, at) = sweep.stay(s, self.m, x, start);
            let wrong_side = self.seen(s, at) < -1e-2;
            (if wrong_side { away + 1.0 } else { away }, at)
        };
        let point = |(u, v): (f64, f64)| s.at(Pnt2d::new(u, v));
        let mut best = from.map(|f| end(pair(f.q[0]))).filter(|b| b.0 < 1e300);
        if best.is_none_or(|b| b.0 >= 1e-6) {
            let mut at = (self.hit.u, self.hit.v);
            let r = point(at);
            for i in 1..16 {
                let i = f64::from(i);
                let way = [
                    r.x() + (x[0] - r.x()) * i / 16.0,
                    r.y() + (x[1] - r.y()) * i / 16.0,
                ];
                at = sweep.nearest(s, way, at).1;
            }
            let other = end(at);
            let jumps = from.zip(best).is_some_and(|(f, b)| {
                point(other.1).distance(&f.p) > 10.0 * point(b.1).distance(&f.p) + 1e-3
            });
            if !jumps && other.0 < best.map_or(1e300, |b| b.0) {
                best = Some(other);
            }
        }
        best.filter(|b| b.0 < sweep.options.lax).map(|b| b.1)
    }
}
