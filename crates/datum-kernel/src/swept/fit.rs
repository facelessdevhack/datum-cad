//! For each chain the exact points on the surfaces to its left and right, and curves through them.
//!
//! [`sampler`] finds the points on one side of a chain, each from the one before. [`spline`] puts a curve through them, in
//! space and on the surfaces. Here: which curves a chain needs, and the upright wall over it.

mod calm;
mod sampler;
mod spline;

use std::cell::Cell;
use std::sync::Arc;

use occt_convert::ParameterisationType;
use occt_geom::geom2d::HCurve2d;
use occt_geom::{
    BSplineCurve, BSplineSurface, Circle, Curve as Line3d, CylindricalSurface, GeomCurve,
    GeomSurface, HCurve, HSurface, Line, Plane, SurfD1, Surface, TrimmedCurve,
};
use occt_gp::{gp, Ax3, Dir, Pnt, Pnt2d, Vec3};

use self::calm::calm;
use self::sampler::{Sample, Sampler};
pub(super) use self::spline::{flat_curve, space_curve, stretch};
use self::spline::{Fitter, MANY};
use super::corners::NOTHING;
use super::locate::held;
use super::source::place as flat_at;
use super::table::{is_one, End as Ending, WITHIN};
use super::{
    each, wrong, Chain, Curve, End, Fitted, Hit, Kind, Life, Place, Side, Step, Stop, Surf, Sweep,
    Vec2, Wall, WallKind,
};

pub(super) struct Through {
    pub knots: Vec<f64>,
    pub mults: Vec<i32>,
    /// As rows in the place of the numbers.
    pub poles: Vec<f64>,
}

/// The spline of odd `degree` through the rows of `d`, `dim` numbers each, one per place of `p`. None where there is none.
pub(super) fn interpolated(p: &[f64], dim: usize, d: Vec<f64>, degree: usize) -> Option<Through> {
    let n = p.len();
    if n <= degree || d.len() != n * dim {
        return None;
    }
    let (first, last) = (p[0], p[n - 1]);
    let skip = degree.div_ceil(2);
    let inner = &p[skip..n - skip];
    let ends = |x: f64| std::iter::repeat_n(x, degree + 1);
    let flat: Vec<f64> = ends(first)
        .chain(inner.iter().copied())
        .chain(ends(last))
        .collect();
    let mut poles = d;
    let whole = i32::try_from(degree).ok()?;
    occt_bspl::bsplclib::interpolate(whole, &flat, p, &vec![0; n], dim, &mut poles).ok()?;
    let mut knots = vec![first];
    knots.extend_from_slice(inner);
    knots.push(last);
    let mut mults = vec![1; knots.len()];
    let end = knots.len() - 1;
    (mults[0], mults[end]) = (whole + 1, whole + 1);
    Some(Through {
        knots,
        mults,
        poles,
    })
}

/// The step in the parameters from the place `at` of a surface towards the one nearest to `p` in space, and how long it is
/// there. None where the surface does not go two ways.
pub(super) fn step_towards(at: &SurfD1, p: &Pnt) -> Option<([f64; 2], f64)> {
    let (a, b) = (at.d1u, at.d1v);
    let r = Vec3::from_points(&at.p, p);
    let (aa, ab, bb) = (a.dot(&a), a.dot(&b), b.dot(&b));
    let det = aa * bb - ab * ab;
    if det.is_nan() || det <= 1e-14 * aa * bb {
        return None;
    }
    let du = (r.dot(&a) * bb - r.dot(&b) * ab) / det;
    let dv = (r.dot(&b) * aa - r.dot(&a) * ab) / det;
    Some(([du, dv], (a * du + b * dv).magnitude()))
}

/// The place of a surface nearest to `p` in space, searched from `from`.
pub(super) fn foot(s: &Surf, p: Pnt, from: (f64, f64)) -> (f64, f64) {
    let (mut u, mut v) = from;
    for _ in 0..20 {
        let Some(([du, dv], long)) = step_towards(&s.d1(u, v), &p) else {
            break;
        };
        (u, v) = held(s, u + du, v + dv);
        if long < 1e-12 {
            break;
        }
    }
    (u, v)
}

/// Numbers that are none where the curve has no value at `t`.
fn point_at(g: &Fitted, t: f64) -> Pnt {
    let p = g.c.as_ref().and_then(|c| c.d0(t).ok());
    p.unwrap_or_else(|| Pnt::new(f64::NAN, f64::NAN, f64::NAN))
}

/// `w`: the part (0 to 1) of its way.
fn drawn_at(g: &Fitted, w: f64) -> Pnt {
    point_at(g, g.t0 + (g.t1 - g.t0) * w)
}

/// At so many places and one more along it, and up it, a wall is asked whether it is one.
const PLACES: u32 = 12;

fn part_of(n: u32) -> f64 {
    f64::from(n) / f64::from(PLACES)
}

/// `side`: left (0) or right (1) of a wall. The lower border is the front as seen from below, and the back as seen from
/// above.
fn border_of(c: &Chain, side: usize) -> &Fitted {
    let is_front = (side == 0) == c.inside_left;
    if is_front == (c.m == 0) {
        &c.lo
    } else {
        &c.hi
    }
}

/// Which of the two sides of a curve has it for its own border, if on the other side another face goes on under it or over
/// it, and the faces of both.
fn owner_of(curve: usize, sides: [&End; 2]) -> Option<(usize, [usize; 2])> {
    let own = sides.iter().position(|e| e.o.k == Some(curve))?;
    let faces = [sides[0].h?.face, sides[1].h?.face];
    (sides[1 - own].o.k.is_none() && faces[0] != faces[1]).then_some((own, faces))
}

/// Parameter on a border at column `u` of its wall.
fn parameter_at(c: &HCurve2d, mut a: f64, mut b: f64, u: f64) -> f64 {
    let up = flat_at(c, b).x() > flat_at(c, a).x();
    const HALVINGS: usize = 50;
    occt_parallel::ticks(HALVINGS);
    for _ in 0..HALVINGS {
        let t = (a + b) / 2.0;
        if (flat_at(c, t).x() < u) == up {
            a = t;
        } else {
            b = t;
        }
    }
    (a + b) / 2.0
}

/// The two fitted curves need not run at the same speed. Compare their
/// heights at the same column of the wall.
fn column(a: &Fitted, b: &Fitted, w: f64) -> Option<[Pnt; 2]> {
    let c = a.pc.get(1)?.as_ref()?;
    let d = b.pc.get(1)?.as_ref()?;
    let t = a.t0 + (a.t1 - a.t0) * w;
    let u = flat_at(c, t).x();
    let other = parameter_at(d, b.t0, b.t1, u);
    Some([point_at(a, t), point_at(b, other)])
}

fn coincident(a: &Fitted, b: &Fitted) -> bool {
    let follows = |a: &Fitted, b: &Fitted| {
        (1..PLACES).all(|n| {
            occt_parallel::tick();
            column(a, b, part_of(n)).is_some_and(|[p, q]| p.distance(&q) <= NOTHING)
        })
    };
    follows(a, b) && follows(b, a)
}

/// Where the lower border of a wall rises above the upper one between their ends: the place, along the wall, up to which it
/// does so from the nearer end.
pub(super) fn crossing(lo: &Fitted, hi: &Fitted) -> Option<f64> {
    let on_wall = |g: &Fitted| g.pc.get(1).cloned().flatten();
    let (lo, hi) = ((on_wall(lo)?, lo.t0, lo.t1), (on_wall(hi)?, hi.t0, hi.t1));
    let height =
        |(c, t0, t1): &(HCurve2d, f64, f64), u: f64| flat_at(c, parameter_at(c, *t0, *t1, u)).y();
    let (u0, u1) = (flat_at(&lo.0, lo.1).x(), flat_at(&lo.0, lo.2).x());
    let below = |w: f64| {
        let u = u0 + (u1 - u0) * w;
        height(&hi, u) < height(&lo, u)
    };
    let mut at: Vec<f64> = (1..32).map(|i| f64::from(i) / 32.0).collect();
    let mut w = 1.0 / 64.0;
    while w > 1e-4 {
        at.extend([w, 1.0 - w]);
        w /= 2.0;
    }
    // A fitted border can change sides twice between two uniform probes.
    // The fits have independent knots and parameter speeds.
    for (c, a, b) in [&lo, &hi] {
        let occt_geom::geom2d::Curve2d::BSpline(s) = &**c else {
            continue;
        };
        for span in s.knots().windows(2) {
            occt_parallel::tick();
            for t in [span[0], (span[0] + span[1]) / 2.0] {
                if t > *a && t < *b {
                    let w = (flat_at(c, t).x() - u0) / (u1 - u0);
                    if w > 0.0 && w < 1.0 {
                        at.push(w);
                    }
                }
            }
        }
    }
    at.sort_by(f64::total_cmp);
    at.dedup();
    let bad: Vec<bool> = at.iter().map(|&w| below(w)).collect();
    // The last wrong place seen from the nearer end, and the right one next to it. A stretch that is wrong up to an end is
    // seen from that end.
    let mut found: Option<(f64, f64)> = None;
    let mut i = 0;
    while i < at.len() {
        if !bad[i] {
            i += 1;
            continue;
        }
        let k = i + bad[i..].iter().take_while(|&&b| b).count() - 1;
        let (first, last) = (i == 0, k + 1 == at.len());
        if first && last {
            return Some(u1);
        }
        if first || (!last && at[k] <= 0.5) {
            found = Some((at[k], at[k + 1]));
            if first {
                break;
            }
        } else if last || found.is_none() {
            found = Some((at[i], at[i - 1]));
            if !last {
                break;
            }
        }
        i = k + 1;
    }
    let (mut inside, mut outside) = found?;
    for _ in 0..40 {
        let w = (inside + outside) / 2.0;
        if below(w) {
            inside = w;
        } else {
            outside = w;
        }
    }
    Some(u0 + (u1 - u0) * outside)
}

fn end_on_wall(g: &Fitted) -> Option<f64> {
    Some(flat_at(g.pc.get(1)?.as_ref()?, g.t1).x())
}

/// A copy, `by` (mm) higher up.
pub(super) fn raised(s: &Surface, by: f64) -> Step<HSurface> {
    let mut s = s.copy();
    if by != 0.0 {
        s.translate(&Vec3::new(0.0, 0.0, by))?;
    }
    Ok(Arc::new(s))
}

fn circle_of(k: &Curve) -> Option<&Circle> {
    match k.c.as_deref() {
        Some(Line3d::Circle(c)) => Some(c),
        _ => None,
    }
}

/// mm. Places of a sheet are above each other if the way from one to the other leaves the upright line by no more than this.
const SAME: f64 = 2e-7;

#[derive(Clone, Copy)]
struct Border<'a> {
    c: &'a Chain,
    i: usize,
    m: usize,
    /// What lies on one side of the chain, and whether that is the left one.
    end: &'a End,
    left: bool,
    /// The wall over the chain, and how far above this border it stands.
    wall: Option<(&'a Wall, f64)>,
    /// What lies on the other side, where the border is an edge between two faces.
    other: Option<&'a End>,
    /// Which of its two ends is a tip: there the wall runs out on the face that the border runs over.
    tips: [bool; 2],
    /// How near the curve must be to the surfaces, against what is usual.
    finer: f64,
}

fn hit_of(e: &End) -> Step<Hit> {
    match e.h {
        Some(h) => Ok(h),
        None => wrong!("a border has no face beside it"),
    }
}

/// Place `to` of a face as it is written next to place `from`: round a closed surface it has several names, and at a pole
/// any.
pub(super) fn beside(s: &Surf, to: Pnt2d, from: Pnt2d) -> Pnt2d {
    let turn = |x: f64, from: f64, period: Option<f64>| match period {
        Some(period) if period > 0.0 => x + period * ((from - x) / period).round(),
        _ => x,
    };
    let u = turn(
        to.x(),
        from.x(),
        s.u_periodic.then(|| s.s.u_period().ok()).flatten(),
    );
    let v = turn(
        to.y(),
        from.y(),
        s.v_periodic.then(|| s.s.v_period().ok()).flatten(),
    );
    let d = s.d1(u, v);
    let still = |d: Vec3, long: f64| d.magnitude() * long < 1e-9;
    Pnt2d::new(
        if still(d.d1u, s.u1 - s.u0) {
            from.x()
        } else {
            u
        },
        if still(d.d1v, s.v1 - s.v0) {
            from.y()
        } else {
            v
        },
    )
}

/// Whether two places of a face are one as far as the map can tell: the line from the one to the other lies on the face, no
/// farther than `off` (mm) from it. Where a face stands upright they can be far above each other.
pub(super) fn is_upright(s: &Surf, a: Pnt2d, b: Pnt2d, off: f64) -> bool {
    const STEPS: i32 = 8;
    let b = beside(s, b, a);
    let (p, q) = (s.at(a), s.at(b));
    let step = (b.xy() - a.xy()) * (1.0 / f64::from(STEPS));
    let mut last = a;
    (1..STEPS).all(|i| {
        let w = f64::from(i) / f64::from(STEPS);
        let at = Pnt::from_xyz(p.xyz() * (1.0 - w) + q.xyz() * w);
        // The way up the face need not be straight in its own parameters.
        let from = Pnt2d::from_xy(last.xy() + step);
        let (u, v) = foot(s, at, (from.x(), from.y()));
        last = Pnt2d::new(u, v);
        s.at(last).distance(&at) <= off
    })
}

/// [`is_upright`] for two places that are found over one place of the map.
pub(super) fn is_one_place(s: &Surf, a: Pnt2d, b: Pnt2d) -> bool {
    let (p, q) = (s.at(a), s.at(b));
    is_upright(s, a, b, 2.0 * (p.x() - q.x()).hypot(p.y() - q.y()) + SAME)
}

impl Sweep {
    /// Draws all chains that have no curves yet, or that end somewhere else now.
    pub fn geometry(&mut self) -> Step {
        let drawn = each(self.chains.len(), |i| {
            if self.life[i] != Life::Alive || !self.is_stale(i) {
                return Ok(None);
            }
            self.drawn(i).map(Some)
        });
        for (i, drawn) in drawn.into_iter().enumerate() {
            match drawn {
                Ok(Some(drawn)) => self.chains[i] = drawn,
                Ok(None) => {}
                Err(stop) => return Err(self.at_chain(stop, &self.chains[i])),
            }
        }
        Ok(())
    }

    /// Whether chain `i` was not drawn between its ends as they are now.
    pub(super) fn is_stale(&self, i: usize) -> bool {
        let c = &self.chains[i];
        c.drawn != Some((c.ta, c.tb))
            || (c.kind == Kind::Wall
                && self.wall_height(i).is_some_and(|h| {
                    c.flat.is_some() || (c.split.is_none() && Self::reversed_at_tip(c, h))
                }))
            || self
                .ends_of(i)
                .into_iter()
                .any(|e| self.wrong_end(e).is_some())
    }

    fn ends_of(&self, i: usize) -> Vec<Ending> {
        let mut ends = Vec::with_capacity(8);
        for m in (0..2).filter(|&m| self.borders_in(i, m)) {
            for (side, end) in [(0, 0), (0, 1), (1, 0), (1, 1)] {
                ends.push(Ending {
                    chain: i,
                    m,
                    side,
                    end,
                });
            }
        }
        ends
    }

    /// Why a chain stopped the attempt, and where it is, unless that is known already.
    pub(super) fn at_chain(&self, stop: Stop, c: &Chain) -> Stop {
        let Stop::Wrong(why, None) = stop else {
            return stop;
        };
        let p = self.curve_xy(c.curve, (c.ta + c.tb) / 2.0);
        let own = c.e[c.m].map(|e| e.o.k);
        let why = format!(
            "{why} ({:?} {} near {:.4} {:.4}, curve {} from {:.6} to {:.6}, borders {own:?})",
            c.kind, c.m, p[0], p[1], c.curve, c.ta, c.tb
        );
        let is_outline = c.kind == Kind::Outline;
        let seen = [0, 1].map(|m| is_outline || c.m == m);
        Stop::Wrong(why, Some(Place::Seen(p, seen)))
    }

    fn drawn(&self, i: usize) -> Step<Chain> {
        let c = &self.chains[i];
        let mut r = c.clone();
        r.drawn = Some((c.ta, c.tb));
        let inner = usize::from(!c.inside_left);
        let border = Border {
            c,
            i,
            m: c.m,
            end: &c.e[c.m][0],
            left: true,
            wall: None,
            other: None,
            tips: [false; 2],
            finer: 1.0,
        };
        match r.kind {
            Kind::Shared => {
                r.lo = self.border(&Border {
                    other: Some(&c.e[c.m][1]),
                    ..border
                })?;
            }
            Kind::Wall => self.draw_wall(i, &mut r)?,
            Kind::Outline => {
                let w = self.wall(c)?;
                let of = |m: usize, up: f64| {
                    let (end, left) = (&c.e[m][inner], c.inside_left);
                    self.border(&Border {
                        m,
                        end,
                        left,
                        wall: Some((&w, up)),
                        ..border
                    })
                };
                (r.lo, r.hi) = (of(0, 0.0)?, of(1, self.travel)?);
                r.w = w;
            }
        }
        Ok(r)
    }

    /// Two fitted edges of the grown part can describe one seam within the fitting error.
    fn wall_height(&self, i: usize) -> Option<f64> {
        let c = &self.chains[i];
        let h = self.table.tip_height(i, c.m)?;
        let fitted = self.options.grown && c.e[c.m].iter().all(|e| e.o.k.is_some());
        (!fitted || h.abs() > self.options.fit).then_some(h)
    }

    /// Whether the order of the borders disagrees with the open end of a tapered wall.
    fn reversed_at_tip(c: &Chain, height: f64) -> bool {
        (height > 0.0) != (c.inside_left == (c.m == 1))
    }

    fn draw_wall(&self, i: usize, r: &mut Chain) -> Step {
        let c = &self.chains[i];
        let m = c.m;
        let inner = usize::from(!c.inside_left);
        let (e, f) = (&c.e[m][inner], &c.e[m][1 - inner]);
        let w = self.wall(c)?;
        // A wall that ends in one corner on one face has no height there. Beside such a tip the height is a cube root.
        let is_tip = |end: usize| {
            let of = |side: usize| {
                self.table.at(Ending {
                    chain: i,
                    m,
                    side,
                    end,
                })
            };
            e.h.map(|h| h.face) == f.h.map(|h| h.face) && of(0).is_some() && of(0) == of(1)
        };
        let tips = [is_tip(0), is_tip(1)];
        let draw = |end: &End, left: bool, finer| {
            let is_beside = end.o.k != Some(c.curve);
            self.border(&Border {
                c,
                i,
                m,
                end,
                left,
                wall: Some((&w, 0.0)),
                other: None,
                tips: if is_beside { tips } else { [false; 2] },
                finer,
            })
        };
        let front = |finer| draw(e, c.inside_left, finer);
        let behind = |finer| draw(f, !c.inside_left, finer);
        let (mut ge, mut gf) = (front(1.0)?, behind(1.0)?);
        // Where the two leave one point in nearly the same direction they are closer than they are exact: they must not
        // cross for that.
        let height = self.wall_height(i);
        let reversed = height.map(|h| Self::reversed_at_tip(c, h));
        let tall = height.is_some_and(|h| h.abs() > self.length(c));
        let order = |a: &Fitted, b: &Fitted| {
            let (lo, hi) = if m == 0 { (a, b) } else { (b, a) };
            let head = reversed
                .filter(|_| tall)
                .unwrap_or_else(|| self.stands_on_its_head(lo, hi));
            let (lo, hi) = if head { (hi, lo) } else { (lo, hi) };
            let meet = crossing(lo, hi);
            // A crossing confined to one end does not reverse a long wall.
            if reversed == Some(!head) && meet.is_some() && meet == end_on_wall(lo) {
                (!head, crossing(hi, lo))
            } else {
                (head, meet)
            }
        };
        let mut finer = 1.0;
        let (mut head, mut meet) = order(&ge, &gf);
        while finer > 1e-3 && meet.is_some() {
            finer /= 10.0;
            (ge, gf) = (front(finer)?, behind(finer)?);
            (head, meet) = order(&ge, &gf);
        }
        // If they still do, the surfaces themselves cross there: the wall begins at that place. And if what is in front lies
        // behind all along, by less than turns the wall over, the two run through each other: a line where both meet.
        let is_whole =
            meet.is_some() && meet == end_on_wall(if (m == 0) != head { &ge } else { &gf });
        r.split = meet.map(|u| {
            let along = |t: f64| {
                let p = self.curve_xy(c.curve, t);
                w.uv(t, &Pnt::new(p[0], p[1], 0.0)).x()
            };
            let (mut a, mut b) = (c.ta, c.tb);
            let up = along(b) > along(a);
            for _ in 0..60 {
                let t = (a + b) / 2.0;
                if (along(t) < u) == up {
                    a = t;
                } else {
                    b = t;
                }
            }
            (a + b) / 2.0
        });
        (r.lo, r.hi) = if m == 0 { (ge, gf) } else { (gf, ge) };
        // Which side is the upper one was told by single places. The curves know.
        if head {
            std::mem::swap(&mut r.lo, &mut r.hi);
            r.inside_left = !r.inside_left;
        }
        // Drawing to the corner can shorten a crossing that originally covered the entire wall.
        // Keep that seam only if the new borders still cross over the same parameter interval.
        let still_crosses = c.drawn == r.drawn
            && c.split.is_some_and(|t| t >= c.tb - 1e-6 * (c.tb - c.ta))
            && r.split.is_some();
        r.flat = if is_whole && !self.stands_on_its_head(&r.hi, &r.lo) {
            Some(r.e[m].map(|e| e.o))
        } else if still_crosses && c.flat.is_some() {
            c.flat
        } else {
            self.without_height(i, r)
        };
        r.w = w;
        Ok(())
    }

    /// Whether a wall has no height: both its borders are its curve, each on its own face. That is told by the place on the
    /// face, not by the height: a face can lie over itself by less than a ten-thousandth of a mm, and then there is a wall.
    ///
    /// None if it has one. Else per side of the wall what it is a border of there.
    pub(super) fn without_height(&self, i: usize, c: &Chain) -> Option<[Side; 2]> {
        let e = &c.e[c.m];
        // What is carried on over a spot lies a thousandth of a mm above the rest, on purpose.
        let is_post = |e: &End| e.h.is_some_and(|h| h.face >= self.own_faces);
        if e.iter().any(is_post) {
            return None;
        }
        let off = self.missed_at(i);
        let separation = |n: u32| {
            let [lo, hi] = [&c.lo, &c.hi].map(|g| drawn_at(g, part_of(n)));
            lo.distance(&hi)
        };
        let common_edge = || Some([self.own_side(c, 0)?, self.own_side(c, 1)?]);
        if let Some(h) = self.table.tip_height(i, c.m) {
            if !self.options.grown {
                return None;
            }
            // Without a crossing, the measured curve deviations must also account for the opening.
            let (limit, uncertainty) = if c.split.is_some() {
                (self.options.zeps, off)
            } else {
                (self.options.fit, off.min(c.lo.dev + c.hi.dev))
            };
            if h.abs() <= limit
                && (0..=PLACES).all(|n| {
                    let d = separation(n);
                    d <= limit && is_one(d, uncertainty)
                })
            {
                return Some(e.map(|end| end.o));
            }
            if e.iter().all(|end| end.o.k.is_some()) || h.abs() <= 2.0 * self.options.fit {
                return common_edge();
            }
            return None;
        }
        let is_nothing = |n: u32| is_one(separation(n), off);
        if (0..=PLACES).all(is_nothing)
            || self.lies_on_the_other(i, c)
            || (is_nothing(0) && is_nothing(PLACES) && coincident(&c.lo, &c.hi))
        {
            return Some([e[0].o, e[1].o]);
        }
        common_edge()
    }

    /// Whether a wall over a curve that is a border of the face on the one side of it lies on the face on the other side:
    /// nowhere farther from it in space than the two miss each other at an edge between them, on which the wall ends. Two
    /// faces that meet at a hair's angle turn over at two places of their edge, and between these a fold of the one runs
    /// beside the edge. What stands over the fold has a height only in the map: so near to where a face turns over, a
    /// millionth of a mm sideways is thousandths in height.
    ///
    /// - The curve alone says nothing: an edge between the two lies on both, however high the wall is there, and a fold can
    ///   lie on the other face by chance.
    /// - Only what they miss each other by counts, nothing for good measure: beside an exact edge a ten-millionth aside is a
    ///   wall.
    /// - A wall that both begins and ends on such an edge is as high as the edge says there.
    fn lies_on_the_other(&self, i: usize, c: &Chain) -> bool {
        let sides = &c.e[c.m];
        let Some((own, faces)) = owner_of(c.curve, [&sides[0], &sides[1]]) else {
            return false;
        };
        let (end, missed) = match [c.va, c.vb].map(|v| self.missed_between(c.m, v, faces)) {
            [Some(missed), None] => (0, missed),
            [None, Some(missed)] => (1, missed),
            _ => return false,
        };
        // From the corner on, each place from the one before, along the curve and from there up or down the wall.
        let corner = Ending {
            chain: i,
            m: c.m,
            side: 1 - own,
            end,
        };
        let Some((_, q)) = self.table.place(corner) else {
            return false;
        };
        let s = &self.faces[faces[1 - own]];
        let [curve, border] = [own, 1 - own].map(|side| border_of(c, side));
        let mut start = (q.x(), q.y());
        (0..=PLACES).all(|n| {
            let w = part_of(if end == 0 { n } else { PLACES - n });
            let (from, to) = (drawn_at(curve, w), drawn_at(border, w));
            start = foot(s, from, start);
            let mut last = start;
            (0..=PLACES).all(|n| {
                let p = from.translated(&(Vec3::from_points(&from, &to) * part_of(n)));
                last = foot(s, p, last);
                s.at(Pnt2d::new(last.0, last.1)).distance(&p) < WITHIN * missed
            })
        })
    }

    /// The side of a wall's curve that the border left (0) or right (1) of the wall runs along. None if it does not.
    fn own_side(&self, c: &Chain, side: usize) -> Option<Side> {
        let e = &c.e[c.m][side];
        if e.o.k == Some(c.curve) {
            return Some(e.o);
        }
        let g = border_of(c, side);
        let (k, face, flat) = (&self.curves[c.curve], e.h?.face, g.pc.first()?.as_ref()?);
        let s = &self.faces[face];
        // The places of the two are not at the same parameters: the curve's own place nearest to each is asked.
        let is_there = |j: usize| {
            (1..PLACES).all(|n| {
                let w = part_of(n);
                let q = flat_at(flat, g.t0 + (g.t1 - g.t0) * w);
                let p = s.at(q);
                let t = self.closest(c.curve, c.ta + (c.tb - c.ta) * w, [p.x(), p.y()]);
                let own = beside(s, self.curve_uv(k, j, t), q);
                s.at(own).distance(&p) < 1e-7 || is_one_place(s, own, q)
            })
        };
        let mut sides = (0..k.s.len()).filter(|&j| k.s[j].face == face);
        sides.find(|&j| is_there(j)).map(|ks| Side {
            face: Some(face),
            k: Some(c.curve),
            ks,
        })
    }

    /// Where none can be drawn a straight one stands for it, and says so: then the attempt goes on, and tells all places
    /// that are wrong and not only the first.
    fn border(&self, b: &Border) -> Step<Fitted> {
        match self.drawn_border(b) {
            Err(Stop::Wrong(why, _)) => self.stand_in(b, why),
            r => r,
        }
    }

    /// A straight line between the corners of a border, as far as these are known.
    fn stand_in(&self, b: &Border, why: String) -> Step<Fitted> {
        let c = b.c;
        let ends = [b.end, b.other.unwrap_or(b.end)];
        let place = |end: usize, side: usize, of: &End| -> Step<(Pnt, Pnt2d)> {
            let known = self.table.place(Ending {
                chain: b.i,
                m: b.m,
                side,
                end,
            });
            if let Some(known) = known {
                return Ok(known);
            }
            let hit = hit_of(of)?;
            let s = &self.faces[hit.face];
            let x = self.curve_xy(c.curve, c.param_of_end(end));
            let (u, v) = foot(s, Pnt::new(x[0], x[1], hit.z), (hit.u, hit.v));
            let q = Pnt2d::new(u, v);
            Ok((s.at(q), q))
        };
        let side = usize::from(!b.left);
        let mut g = Fitted {
            wrong: Some(why),
            ..Fitted::default()
        };
        for end in 0..2 {
            let (p, q) = place(end, side, ends[0])?;
            let mut on = vec![q];
            if let Some((w, up)) = b.wall {
                on.push(w.uv(c.param_of_end(end), &Pnt::new(p.x(), p.y(), p.z() + up)));
            }
            if b.other.is_some() {
                on.push(place(end, 1 - side, ends[1])?.1);
            }
            if end == 0 {
                (g.a, g.qa) = (p, on);
            } else {
                (g.b, g.qb) = (p, on);
            }
        }
        let long = g.a.distance(&g.b);
        if long < NOTHING {
            return Ok(g);
        }
        let way = Dir::from_xyz(g.b.xyz() - g.a.xyz())?;
        g.c = Some(Arc::new(Line::from_pnt_dir(g.a, way).into()));
        (g.t0, g.t1) = (0.0, long);
        for (&a, &b) in g.qa.iter().zip(&g.qb) {
            g.pc.push(Some(stretch(a, b, 0.0, long)?));
        }
        Ok(g)
    }

    /// The borders that could not be drawn, and the faces that could not be made: why, and where.
    pub fn undrawn(&self) -> Vec<Stop> {
        let alive = (0..self.chains.len()).filter(|&i| self.life[i] == Life::Alive);
        let chains = alive.map(|i| &self.chains[i]);
        let wrong = |c: &Chain| {
            let borders = if c.kind == Kind::Shared { 1 } else { 2 };
            let why = [&c.lo, &c.hi][..borders]
                .iter()
                .find_map(|g| g.wrong.clone())?;
            Some(self.at_chain(Stop::Wrong(why, None), c))
        };
        let undrawn = chains.filter_map(wrong);
        undrawn.chain(self.unmade.iter().cloned()).collect()
    }

    fn drawn_border(&self, b: &Border) -> Step<Fitted> {
        let c = b.c;
        let k = &self.curves[c.curve];
        let hit = hit_of(b.end)?;
        let mut on = vec![self.faces[hit.face].s.clone()];
        if let Some((w, up)) = b.wall {
            on.push(raised(w.surface()?, -up)?);
        }
        let first = Sampler::new(self, c, b.end.o, hit, b.m, b.left, b.wall);
        let second = match b.other {
            Some(other) => {
                let hit = hit_of(other)?;
                on.push(self.faces[hit.face].s.clone());
                Some(Sampler::new(self, c, other.o, hit, b.m, !b.left, None))
            }
            None => None,
        };
        let side = usize::from(!b.left);
        let end_at = |side: usize, end: usize| {
            self.table.place(Ending {
                chain: b.i,
                m: b.m,
                side,
                end,
            })
        };
        let ends = [0, 1].map(|end| {
            let (p, q) = end_at(side, end)?;
            let other = match b.other {
                Some(_) => Some(end_at(1 - side, end)?.1),
                None => None,
            };
            Some((p, q, other))
        });
        let room = |end: usize| {
            let e = Ending {
                chain: b.i,
                m: b.m,
                side,
                end,
            };
            let off = self.table.at(e).map_or(0.0, |x| self.table.corners[x].off);
            ends[end].is_some().then_some(1e-7 + 4.0 * off)
        };
        let owner = (b.other).and_then(|other| owner_of(c.curve, [b.end, other]));
        // Whether the way along a sheet did not lead to its corner.
        let lost = Cell::new([false; 2]);
        let places = |t: f64, from: Option<&Sample>| -> Option<Sample> {
            let there = |s: &Sampler| s.at(t, from);
            let end = if t == c.ta {
                0
            } else if t == c.tb {
                1
            } else {
                2
            };
            if let Some((p, q, other)) = ends.get(end).copied().flatten() {
                let s = &self.faces[hit.face];
                let mut q = q;
                if let Some(from) = from {
                    q = beside(s, q, from.q[0]);
                    if b.end.o.k.is_none() {
                        let is_there = there(&first).is_some_and(|x| is_one_place(s, x.q[0], q));
                        let mut known = lost.get();
                        known[end] |= !is_there;
                        lost.set(known);
                    }
                }
                let mut r = Sample { t, p, q: vec![q] };
                if let Some((w, up)) = b.wall {
                    r.q.push(w.uv(t, &Pnt::new(p.x(), p.y(), p.z() + up)));
                }
                if let (Some(other), Some(on)) = (other, b.other.and_then(|o| o.h)) {
                    let before = from.and_then(|f| f.q.last().copied());
                    let s = &self.faces[on.face];
                    r.q.push(before.map_or(other, |x| beside(s, other, x)));
                }
                return Some(r);
            }
            // A curve that is a border of the one face and lies on the other: there it is what is nearest to it in space.
            // Over the map it could be anywhere, if that face stands upright.
            if let (Some((own, faces)), Some(second)) = (owner, &second) {
                let (sides, on) = ([&first, second], 1 - own);
                let r = sides[own].at(t, None)?;
                let near = match from {
                    Some(from) => *from.q.get(on)?,
                    None => sides[on].at(t, None)?.q[0],
                };
                let (u, v) = foot(&self.faces[faces[on]], r.p, (near.x(), near.y()));
                let mut q = vec![r.q[0]; 2];
                q[on] = Pnt2d::new(u, v);
                return Some(Sample { q, ..r });
            }
            let mut r = first.at(t, from)?;
            if let Some(second) = &second {
                let there = from.map(|f| Sample {
                    q: f.q.last().copied().into_iter().collect(),
                    ..*f
                });
                r.q.extend(second.at(t, there.as_ref())?.q);
            }
            Some(r)
        };
        let runs_along = |o: &Side| o.k == Some(c.curve);
        if runs_along(&b.end.o) && !k.fold && b.other.is_none_or(|e| runs_along(&e.o)) {
            return self.on_edge(b, k, &places);
        }
        if let Some(g) = self.on_flat(b, k, &places)? {
            return Ok(g);
        }
        let fit = |start: Option<f64>| {
            lost.set([false; 2]);
            let g = Fitter {
                places: &|t, from| Ok(places(t, from)),
                ta: c.ta,
                tb: c.tb,
                on: on.clone(),
                known: None,
                start,
                given: [room(0), room(1)],
                tips: b.tips,
                wall_at: b.wall.map(|_| 1),
                tol: self.options.fit * b.finer,
            }
            .fit();
            (g, lost.get().iter().filter(|x| **x).count())
        };
        let (mut best, mut wrong) = fit(self.start_of(c));
        // The label of a region is one place of its face. Where that turns over inside of the region, the sheet beside that
        // place can be another one than the one that the corners are on: then the way begins there.
        for (end, t) in [c.ta, c.tb].into_iter().enumerate() {
            if wrong == 0 && best.is_ok() {
                break;
            }
            if b.tips[end] || ends[end].is_none() {
                continue;
            }
            let (now, still) = fit(Some(t));
            if now.is_ok() && (best.is_err() || still < wrong) {
                (best, wrong) = (now, still);
            }
        }
        best
    }

    /// The parameter in the middle of a chain.
    fn start_of(&self, c: &Chain) -> Option<f64> {
        let e = c.h.get(c.h.len() / 2)? / 2;
        let s = &self.map.segments[e];
        let t = (self.tag_param(e, c.curve, s.a)? + self.tag_param(e, c.curve, s.b)?) / 2.0;
        (t > c.ta && t < c.tb).then_some(t)
    }

    /// A curve that is there already, with its curve on the wall. On the face it has none yet.
    fn on_wall(&self, b: &Border, line: &HCurve, w: &Wall, up: f64) -> Step<Fitted> {
        let mut g = Fitter {
            places: &|t, _| {
                let p = line.d0(t)?;
                let q = vec![w.uv(t, &Pnt::new(p.x(), p.y(), p.z() + up))];
                Ok(Some(Sample { t, p, q }))
            },
            ta: b.c.ta,
            tb: b.c.tb,
            on: vec![raised(w.surface()?, -up)?],
            known: Some(line.clone()),
            start: None,
            given: [None; 2],
            tips: [false; 2],
            wall_at: None,
            tol: self.options.fit,
        }
        .fit()?;
        g.pc.insert(0, None);
        Ok(g)
    }

    /// An edge of the solid that is a border as it is.
    fn on_edge(
        &self,
        b: &Border,
        k: &Curve,
        places: &dyn Fn(f64, Option<&Sample>) -> Option<Sample>,
    ) -> Step<Fitted> {
        let (ta, tb) = (b.c.ta, b.c.tb);
        let Some(line) = &k.c else {
            wrong!("an edge has no curve");
        };
        let mut g = match b.wall {
            Some((w, up)) => self.on_wall(b, line, w, up)?,
            None => Fitted {
                t0: ta,
                t1: tb,
                pc: vec![None],
                ..Fitted::default()
            },
        };
        g.c = Some(line.clone());
        let on_face = |o: &Side| k.s.get(o.ks).and_then(|s| s.pc.clone());
        g.pc[0] = on_face(&b.end.o);
        if let Some(other) = b.other {
            g.pc.push(on_face(&other.o));
        }
        let (Some(x), Some(y)) = (places(ta, None), places(tb, None)) else {
            wrong!("an end of an edge could not be placed on a surface");
        };
        (g.a, g.b, g.qa, g.qb) = (x.p, y.p, x.q, y.q);
        Ok(g)
    }

    /// A circle seen on a horizontal plane stays a circle.
    fn on_flat(
        &self,
        b: &Border,
        k: &Curve,
        places: &dyn Fn(f64, Option<&Sample>) -> Option<Sample>,
    ) -> Step<Option<Fitted>> {
        let (Some((w, up)), Some(circle)) = (b.wall, circle_of(k)) else {
            return Ok(None);
        };
        if w.kind != WallKind::Cylinder || !self.faces[hit_of(b.end)?.face].plane {
            return Ok(None);
        }
        let (ta, tb) = (b.c.ta, b.c.tb);
        let ends = (
            places(ta, None),
            places((ta + tb) / 2.0, None),
            places(tb, None),
        );
        let (Some(x), Some(middle), Some(y)) = ends else {
            return Ok(None);
        };
        let z = x.p.z();
        let level = |p: &Pnt| (z - p.z()).abs() < 1e-10;
        if !level(&middle.p) || !level(&y.p) {
            return Ok(None);
        }
        let mut there = *circle;
        there.set_location(Pnt::new(circle.location().x(), circle.location().y(), z));
        let there: HCurve = Arc::new(there.into());
        let g = self.on_wall(b, &there, w, up)?;
        Ok(Some(Fitted {
            a: x.p,
            b: y.p,
            qa: x.q,
            qb: y.q,
            ..g
        }))
    }

    fn wall(&self, c: &Chain) -> Step<Wall> {
        let k = &self.curves[c.curve];
        let at = |w: f64| self.curve_xy(c.curve, c.ta + (c.tb - c.ta) * w);
        let (a, b) = (self.curve_xy(c.curve, c.ta), self.curve_xy(c.curve, c.tb));
        let d = [b[0] - a[0], b[1] - a[1]];
        let len = d[0].hypot(d[1]);
        let off = |p: Vec2| ((p[0] - a[0]) * d[1] - (p[1] - a[1]) * d[0]).abs() / len;
        // A plane has no parameters of its own for the kernel to compare borders in: it takes their places in space. On a
        // wall of a few hundredths, next to a steep border, a billionth of a mm is then a crossing. Such a wall is a ruled
        // spline.
        if len > 5e-2 && (1..16).all(|i| off(at(f64::from(i) / 16.0)) <= 1e-8) {
            let dir = Dir::new(d[0], d[1], 0.0)?;
            let o = Pnt::new(a[0], a[1], 0.0);
            let s = Plane::new(Ax3::new(o, dir.crossed(&gp::DZ)?, dir)?);
            return Ok(Wall {
                kind: WallKind::Plane,
                s: Some(Arc::new(s.into())),
                o,
                dir: Some(dir),
                sgn: 1.0,
                ..Wall::default()
            });
        }
        if let Some(circle) = circle_of(k) {
            let axis = circle.position().direction().z();
            if axis.abs() > 1.0 - 1e-14 {
                let flip = axis < 0.0;
                let off = if flip { c.ta + c.tb } else { 0.0 };
                let mut x = *circle.position().x_direction();
                if flip {
                    x = x.rotated(&gp::OZ, -off);
                }
                let o = Pnt::new(circle.location().x(), circle.location().y(), 0.0);
                let s = CylindricalSurface::new(Ax3::new(o, gp::DZ, x)?, circle.radius())?;
                return Ok(Wall {
                    kind: WallKind::Cylinder,
                    s: Some(Arc::new(s.into())),
                    o,
                    dir: None,
                    sgn: if flip { -1.0 } else { 1.0 },
                    off,
                    flip,
                });
            }
        }
        let line = match piece_of(k, c.ta, c.tb) {
            Some(line) => line,
            None => self.basis(c)?,
        };
        let line = calm(&line, self.options.fit)?.unwrap_or(line);
        Ok(Wall {
            kind: WallKind::Ruled,
            s: Some(Arc::new(self.ruled(&line)?.into())),
            sgn: 1.0,
            ..Wall::default()
        })
    }

    /// A surface of upright lines over `line`, from below the solid to above the result.
    fn ruled(&self, line: &BSplineCurve) -> Step<BSplineSurface> {
        let heights = [self.lo[2] - 1.0, self.hi[2] + self.travel + 1.0];
        let up = |p: &Pnt| heights.map(|z| Pnt::new(p.x(), p.y(), z));
        let poles: Vec<Pnt> = line.poles().iter().flat_map(up).collect();
        let (knots, mults, degree) = (line.knots(), line.multiplicities(), line.degree());
        Ok(if line.is_rational() {
            let weights: Vec<f64> = line.weights().iter().flat_map(|&w| [w, w]).collect();
            BSplineSurface::new_rational(
                &poles,
                &weights,
                2,
                knots,
                &heights,
                mults,
                &[2, 2],
                degree,
                1,
                false,
                false,
            )?
        } else {
            BSplineSurface::new(
                &poles,
                2,
                knots,
                &heights,
                mults,
                &[2, 2],
                degree,
                1,
                false,
                false,
            )?
        })
    }

    /// The curve of a chain seen along z, with the same parameter.
    fn basis(&self, c: &Chain) -> Step<BSplineCurve> {
        let xy = |t: f64| self.curve_xy(c.curve, t);
        let mut p: Vec<f64> = (0..=8)
            .map(|i| c.ta + (c.tb - c.ta) * f64::from(i) / 8.0)
            .collect();
        let mut round = 0;
        loop {
            occt_parallel::tick();
            round += 1;
            let Some(r) = interpolated(&p, 2, p.iter().flat_map(|&t| xy(t)).collect(), 3) else {
                wrong!("a wall curve could not be interpolated");
            };
            let poles = r
                .poles
                .as_chunks()
                .0
                .iter()
                .map(|&[x, y]| Pnt::new(x, y, 0.0))
                .collect();
            let r = BSplineCurve::new(poles, r.knots, r.mults, 3, false)?;
            let mut more = Vec::with_capacity(2 * p.len());
            for (i, &t0) in p.iter().enumerate() {
                more.push(t0);
                let Some(&t1) = p.get(i + 1) else {
                    continue;
                };
                let mut e: f64 = 0.0;
                for w in [0.25, 0.5, 0.75] {
                    let t = t0 + (t1 - t0) * w;
                    let (a, b) = (xy(t), r.d0(t)?);
                    e = e.max((a[0] - b.x()).hypot(a[1] - b.y()));
                }
                // Not without end at a kink: the kernel needs its knots apart.
                if e > self.options.fit * 0.2 && t1 - t0 > 1e-7 * f64::max(1.0, t0.abs()) {
                    more.push((t0 + t1) / 2.0);
                }
            }
            if more.len() == p.len() || p.len() > MANY || round == 12 {
                return Ok(r);
            }
            p = more;
        }
    }

    pub fn stands_on_its_head(&self, lo: &Fitted, hi: &Fitted) -> bool {
        let mut rise = 0.0;
        for i in 1..8 {
            let Some([a, b]) = column(lo, hi, f64::from(i) / 8.0) else {
                return false;
            };
            rise += b.z() - a.z();
        }
        rise < -7.0 * 1e-2
    }
}

/// The stretch from `ta` to `tb`, with its parameters. None where the curve is no spline or the kernel does not trim to a
/// range this short.
fn piece_of(k: &Curve, ta: f64, tb: f64) -> Option<BSplineCurve> {
    let c =
        k.c.as_ref()
            .filter(|c| matches!(***c, Line3d::BSpline(_)))?;
    let c = Line3d::from(TrimmedCurve::new(c.clone(), ta, tb, true, true).ok()?);
    let r =
        occt_convert::geom_convert::curve_to_bspline_curve(&c, ParameterisationType::TgtThetaOver2)
            .ok()?;
    let off = (r.first_parameter() - ta).abs() + (r.last_parameter() - tb).abs();
    (off <= 1e-9 * (tb - ta)).then_some(r)
}

impl Wall {
    pub(super) fn surface(&self) -> Step<&HSurface> {
        match &self.s {
            Some(s) => Ok(s),
            None => wrong!("a chain has no wall"),
        }
    }
}

#[cfg(test)]
mod tests {
    use occt_check::Analyzer;
    use occt_gp::{Ax1, Trsf};
    use occt_topo::{brep::tool, topods, Builder, Explorer, Shape, ShapeEnum};

    use super::super::locate::tests::patch as patch_of;
    use super::super::mend::tests::slanted_box;
    use super::*;
    use crate::context::{empty_ctx, private_copy};
    use crate::transforms::transformed;
    use crate::volumes::signed_volume;

    /// A curve on a wall through these places, straight between them.
    fn border(places: &[(f64, f64)]) -> Fitted {
        use occt_geom::geom2d::BSplineCurve2d;
        let poles = places.iter().map(|&(u, z)| Pnt2d::new(u, z)).collect();
        let knots: Vec<f64> = (0..places.len()).map(|i| i as f64).collect();
        let mut mults = vec![1; places.len()];
        (mults[0], mults[places.len() - 1]) = (2, 2);
        let t1 = knots[places.len() - 1];
        let c = BSplineCurve2d::new(poles, knots, mults, 1, false).unwrap();
        Fitted {
            t1,
            pc: vec![None, Some(Arc::new(c.into()))],
            ..Fitted::default()
        }
    }

    #[test]
    fn the_search_on_a_patch_stops_where_it_stands_still() {
        // (u, v * v, 0): along v = 0 the patch does not go on in v.
        let poles = [0.0, 1.0].map(|x| [0.0, 0.0, 1.0].map(|y| Pnt::new(x, y, 0.0)));
        let ends = [0.0, 1.0];
        let patch = BSplineSurface::new(
            poles.as_flattened(),
            3,
            &ends,
            &ends,
            &[2, 2],
            &[3, 3],
            1,
            2,
            false,
            false,
        );
        let s = patch_of(patch.unwrap().into(), [0.0, 1.0, 0.0, 1.0], false);
        assert_eq!(foot(&s, Pnt::new(0.3, 0.0, 0.0), (0.2, 0.0)), (0.2, 0.0));
        let (u, v) = foot(&s, Pnt::new(0.3, 0.25, 0.0), (0.2, 0.7));
        assert!((u - 0.3).hypot(v - 0.5) < 1e-9, "{u} {v}");
    }

    #[test]
    fn a_spline_goes_through_its_rows() {
        let p: Vec<f64> = (0..9).map(|i| f64::from(i * i) / 10.0).collect();
        let row = |t: f64| [t * t * t - t, 2.0 - t * t];
        let d: Vec<f64> = p.iter().flat_map(|&t| row(t)).collect();
        for degree in [3, 5] {
            let r = interpolated(&p, 2, d.clone(), degree).unwrap();
            assert_eq!(r.knots.len(), p.len() + 1 - degree);
            assert_eq!(r.mults.iter().sum::<i32>() as usize, p.len() + degree + 1);
            let poles = r
                .poles
                .as_chunks()
                .0
                .iter()
                .map(|&[x, y]| Pnt::new(x, y, 0.0))
                .collect();
            let c = BSplineCurve::new(poles, r.knots, r.mults, degree as i32, false).unwrap();
            for t in [0.0, 0.05, 1.1, 3.3, 6.4] {
                let q = c.d0(t).unwrap();
                let [x, y] = row(t);
                assert!(
                    (q.x() - x).abs() + (q.y() - y).abs() < 1e-11,
                    "{degree} at {t}: {q:?}"
                );
            }
        }
        assert!(interpolated(&p[..3], 1, vec![0.0; 3], 3).is_none());
    }

    #[test]
    fn a_border_that_cannot_be_drawn_is_told_and_the_sweep_goes_on() -> Step {
        let mut s = Sweep::default();
        s.run(&slanted_box(), 20.0)?;
        assert!(s.undrawn().is_empty());
        let of = |c: &Chain| c.kind == Kind::Outline && c.e[1].iter().any(|e| e.h.is_some());
        let mut alive = (0..s.chains.len()).filter(|&i| s.life[i] == Life::Alive);
        let i = alive.find(|&i| of(&s.chains[i])).expect("an outline");
        let end = &s.chains[i].e[0][usize::from(!s.chains[i].inside_left)];
        let border = Border {
            c: &s.chains[i],
            i,
            m: 0,
            end,
            left: s.chains[i].inside_left,
            wall: None,
            other: None,
            tips: [false; 2],
            finer: 1.0,
        };
        let g = s.stand_in(&border, "no way".into())?;
        let (a, b) = (s.chains[i].lo.a, s.chains[i].lo.b);
        let off = [g.a.distance(&a), g.b.distance(&b)];
        assert!(off.iter().all(|&off| off < 1e-9), "{off:?}");
        s.chains[i].lo = g;
        s.make_solid()?;
        let wrong = s.undrawn();
        let [Stop::Wrong(why, Some(Place::Seen(..)))] = &wrong[..] else {
            panic!("{wrong:?}");
        };
        assert!(why.starts_with("no way (Outline 0 near "), "{why}");
        Ok(())
    }

    /// Two cones on one axis that leans by `lean`, the upper one steeper by `hair`. The circle between them lies `aside` of
    /// both.
    fn two_cones(lean: f64, hair: f64, aside: f64) -> Shape {
        let mut ctx = empty_ctx();
        let mut c = ctx.pin_mut();
        let low = c.cone(5.0, 4.0, 4.0).unwrap();
        let high = c.cone(4.0, 3.0 + 4.0 * hair, 4.0).unwrap();
        let high = c.translate(high, 0.0, 0.0, 4.0).unwrap();
        let both = c.fuse(low, high).unwrap();
        let both = private_copy(c.shape(both).unwrap()).unwrap();
        let circle = Explorer::find(&both, ShapeEnum::Edge).find_map(|e| {
            let e = topods::edge(&e).unwrap();
            let (c, at, ..) = tool::curve(&e);
            let c = c.filter(|c| matches!(**c, Line3d::Circle(_)))?;
            let p = c.d0(0.0).unwrap().transformed(at.transformation());
            ((p.z() - 4.0).abs() < 1e-6).then_some((e, (*c).clone(), at))
        });
        let (e, mut c, at) = circle.unwrap();
        let mut by = Trsf::default();
        by.set_translation(&Vec3::new(aside, 0.0, 0.0));
        c.transform(&by).unwrap();
        (Builder.update_edge_curve(&e, Some(Arc::new(c)), &at, 2.0 * aside)).unwrap();
        for v in Explorer::find(&e, ShapeEnum::Vertex) {
            let v = topods::vertex(&v).unwrap();
            Builder.update_vertex_tol(&v, 2.0 * aside).unwrap();
        }
        let axis = Dir::new(0.3, 1.0, 0.0).unwrap();
        by.set_rotation(&Ax1::new(gp::ORIGIN, axis), lean);
        transformed(&both, &by).unwrap()
    }

    #[test]
    fn a_wall_on_a_curve_that_lies_on_both_its_faces_has_no_height() -> Step {
        // The cones turn over at two places of their circle, some 1e-5 mm from each other in the map.
        for (lean, hair) in [(0.6, 1e-4), (0.6, 1e-5), (1.2, 1e-5)] {
            let volume_of = |aside: f64| -> Step<f64> {
                let part = two_cones(lean, hair, aside);
                assert!(Analyzer::new(&part, true)?.is_valid_shape()?);
                let mut s = Sweep::default();
                let swept = s.run(&part, 40.0)?;
                let is_whole = Analyzer::new(&swept, true)?.is_valid_shape()?;
                assert!(is_whole, "{lean} {hair:e} {aside:e}");
                Ok(signed_volume(&swept)?)
            };
            let (exact, loose) = (volume_of(0.0)?, volume_of(2e-7)?);
            assert!((loose - exact).abs() < 1e-4, "{loose} for {exact}");
        }
        Ok(())
    }

    #[test]
    fn a_wall_beside_an_exact_edge_has_a_height() {
        // The sides of a grown tube go over into the round of its rim exactly. It leans so little that beside that edge the
        // folds of the round are nearer to the side than any two corners are told apart.
        let mut ctx = empty_ctx();
        let mut c = ctx.pin_mut();
        let (rod, hole) = (c.cylinder(24.0, 8.0).unwrap(), c.cylinder(14.0, 8.0));
        let tube = c.cut(rod, hole.unwrap()).unwrap();
        let swept = c.swept_volume(tube, [0.001, 0.002, 1.0], 40.0, 0.3);
        assert!(c.swept_mends(swept.unwrap()).is_empty());
    }

    #[test]
    fn a_wall_on_an_edge_has_the_height_up_to_the_other_side_of_a_hole() -> Step {
        // Seen from below the rim of a hole that leans is a border of the lower side only, on the one half of it. The hole
        // is a face beside that edge as well; but what is seen there is its other side, high above.
        let (lean, radius) = (0.7f64, 1.5f64);
        let mut ctx = empty_ctx();
        let mut c = ctx.pin_mut();
        let block = c.box3(20.0, 10.0, 6.0).unwrap();
        let hole = c.cylinder(2.0 * radius, 40.0).unwrap();
        let hole = c.translate(hole, 0.0, 0.0, -20.0).unwrap();
        let hole = c.rotate(hole, 0.3, 1.0, 0.0, lean).unwrap();
        let hole = c.translate(hole, 10.0, 5.0, 3.0).unwrap();
        let part = c.cut(block, hole).unwrap();
        let swept = c.swept_volume(part, [0.0, 0.0, 1.0], 20.0, 0.0).unwrap();
        assert!(c.swept_mends(swept).is_empty());
        // What is open to below, and to above: no line along z goes through the whole hole.
        let open = 16.0 * radius.powi(3) / (3.0 * lean.sin() * lean.cos());
        let volume = signed_volume(c.shape(swept).unwrap())?;
        assert!((volume - (200.0 * 26.0 - open)).abs() < 1e-3, "{volume}");
        Ok(())
    }

    #[test]
    fn one_border_at_two_speeds_has_no_wall() {
        let edge = |x: f64, z: f64| {
            let places = [(0.0, 0.0), (x, z), (1.0, 1.0)];
            let poles = places.map(|(x, z)| Pnt::new(x, 0.0, z)).to_vec();
            let curve =
                BSplineCurve::new(poles, vec![0.0, 1.0, 2.0], vec![2, 1, 2], 1, false).unwrap();
            Fitted {
                c: Some(Arc::new(curve.into())),
                ..border(&places)
            }
        };
        let a = edge(0.5, 0.5);
        let b = edge(0.25, 0.25);
        assert!(coincident(&a, &b));
        assert!(!Sweep::default().stands_on_its_head(&a, &b));
        assert!(!coincident(&a, &edge(0.25, 0.25001)));
    }

    #[test]
    fn both_crossings_inside_one_probe_interval() {
        let bottom = border(&[(0.0, 0.0), (1.0, 0.0)]);
        let top = border(&[
            (0.0, 1.0),
            (0.413, 0.001),
            (0.414, -0.001),
            (0.415, 0.001),
            (1.0, 1.0),
        ]);
        assert!((crossing(&bottom, &top).unwrap() - 0.4145).abs() < 1e-10);
    }

    #[test]
    fn a_wall_begins_where_its_borders_cross() {
        let level = border(&[(0.0, 1.0), (10.0, 1.0)]);
        assert_eq!(crossing(&border(&[(0.0, 0.0), (10.0, 0.5)]), &level), None);
        let falls = border(&[(0.0, 2.0), (2.5, 1.0), (10.0, 0.0)]);
        assert!((crossing(&falls, &level).unwrap() - 2.5).abs() < 1e-9);
        let rises = border(&[(0.0, 0.0), (7.5, 1.0), (10.0, 2.0)]);
        assert!((crossing(&rises, &level).unwrap() - 7.5).abs() < 1e-9);
        assert_eq!(
            crossing(&level, &falls.clone()).map(|u| u < 10.0),
            Some(true)
        );
        assert_eq!(
            crossing(&level, &border(&[(0.0, 0.0), (10.0, 0.0)])),
            Some(10.0)
        );
        assert_eq!(crossing(&Fitted::default(), &level), None);
    }
}
