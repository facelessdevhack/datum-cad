//! What a proven way says about two places: their distance, the angle between their frames, and how
//! one moves along a line. Bounds are over every pose of the way; where they are not good enough yet
//! the piece that leaves most open is cut in two, with a solved position between. Every bound is
//! given out wider by [`BAND`], which holds the roundings of what is computed here in plain numbers.

use super::chain::{Chain, Machine, Rate, Source};
use super::number::{dot, up, Num, Rigid};
use super::proof::{self, Piece, Station};
use super::{Place, Way, Why, BAND};

/// What a free joint may move a place and still not count (mm, rad).
const STILL: f64 = 1e-9;
/// How far from 1 the length of a direction may be.
const UNIT: f64 = 1e-9;

/// A value that was measured at a solved position and the bound no pose on the way passes.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Bound {
    pub seen: f64,
    /// The same as the solver has it there, nothing taken off for what is not known.
    pub value: f64,
    /// Where the drive stands there.
    pub at: f64,
    /// Where the second place stands from the first there (mm), in the frame of the first.
    pub apart: [f64; 3],
    pub bound: f64,
}

/// What the solver has at a position.
#[derive(Clone, Copy, Debug)]
pub(super) struct Solved {
    /// The distance or the angle.
    pub(super) value: f64,
    /// Where the second place stands from the first (mm), in the frame of the first.
    pub(super) apart: [f64; 3],
}

/// The least and the greatest value on the way.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Extent {
    pub least: Bound,
    pub greatest: Bound,
}

/// How a place moves along a line as the drive goes up its range.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Travel {
    /// The farthest it ever goes back from any earlier pose to any later one, and the farthest it
    /// ever goes on: what it goes back when the drive runs the other way.
    pub back: (f64, f64),
    pub on: (f64, f64),
    /// From the first pose to the last.
    pub whole: (f64, f64),
}

impl Travel {
    /// What is given out where each may be off by this much.
    fn wider(self, off: f64) -> Travel {
        let far = |(lo, hi): Span| ((lo - off).max(0.0), hi + off);
        Travel {
            back: far(self.back),
            on: far(self.on),
            whole: (self.whole.0 - off, self.whole.1 + off),
        }
    }
}

/// What is measured of the frame of one place seen from the other.
#[derive(Clone, Copy, Debug)]
enum What {
    Distance,
    Angle,
    /// Along this direction.
    Along([f64; 3]),
}

/// The bounds of a value over a piece or at a position.
type Span = (f64, f64);

fn length(v: [f64; 3]) -> f64 {
    (v[0] * v[0] + v[1] * v[1] + v[2] * v[2]).sqrt()
}

/// The least and the greatest distance from 0 of the points `mid + s·slope`, `|s| ≤ ½`, moved by at
/// most `off`.
fn on_line(mid: [f64; 3], slope: [f64; 3], off: f64) -> Span {
    let at = |s: f64| length([0, 1, 2].map(|i| mid[i] + s * slope[i]));
    let square: f64 = slope.iter().map(|s| s * s).sum();
    let foot: f64 = -(0..3).map(|i| mid[i] * slope[i]).sum::<f64>();
    let nearest = if square > 0.0 {
        at((foot / square).clamp(-0.5, 0.5))
    } else {
        at(0.0)
    };
    (nearest - off, at(-0.5).max(at(0.5)) + off)
}

/// What a place does along a line on a piece.
struct Step {
    /// Its rate per piece of length 1, on the one way with the picked equations closed.
    rate: Span,
    /// How far beside it stands where the gaps are shared among all equations.
    share: f64,
    /// How far the free joints move it.
    free: f64,
}

/// The unit quaternion of a turn, its real part first.
fn quaternion(r: &Rigid) -> [f64; 4] {
    let m = |i: usize, j: usize| r.0[i][j].c;
    let trace = m(0, 0) + m(1, 1) + m(2, 2);
    let parts = [trace, m(0, 0), m(1, 1), m(2, 2)];
    let top = (1..4).fold(0, |b, i| if parts[i] > parts[b] { i } else { b });
    let mut q = if top == 0 {
        let v = [m(2, 1) - m(1, 2), m(0, 2) - m(2, 0), m(1, 0) - m(0, 1)];
        [1.0 + trace, v[0], v[1], v[2]]
    } else {
        let (i, j, k) = (top - 1, top % 3, (top + 1) % 3);
        let mut q = [0.0; 4];
        q[0] = m(k, j) - m(j, k);
        q[1 + i] = 1.0 + m(i, i) - m(j, j) - m(k, k);
        q[1 + j] = m(j, i) + m(i, j);
        q[1 + k] = m(k, i) + m(i, k);
        q
    };
    let size = q.iter().map(|x| x * x).sum::<f64>().sqrt();
    q.iter_mut().for_each(|x| *x /= size);
    q
}

/// The least and the greatest angle (0 to 180°) of the turns `mid·exp(s·slope)`, `|s| ≤ ½`, turned
/// by at most `off` more. The half angle's cosine is `w(s) = w·cos(κs) − (v·u)·sin(κs)`, with
/// `slope = 2κu`: between its zeros (180°) `|w|` has no low inside, so the greatest angle is at an
/// end; the least may be inside, where `|w|` is at its height `√(w² + (v·u)²)`.
fn on_turn(mid: &Rigid, slope: [f64; 3], off: f64) -> Span {
    let [w, x, y, z] = quaternion(mid);
    let v = [x, y, z];
    let speed = length(slope);
    let angle = |v: f64, w: f64| 2.0 * v.atan2(w.abs());
    if speed == 0.0 {
        let a = angle(length(v), w);
        return (a - off, a + off);
    }
    let u = slope.map(|s| s / speed);
    let vu = v[0] * u[0] + v[1] * u[1] + v[2] * u[2];
    let cross = [
        v[1] * u[2] - v[2] * u[1],
        v[2] * u[0] - v[0] * u[2],
        v[0] * u[1] - v[1] * u[0],
    ];
    let end = |s: f64| {
        let (sin, cos) = (s * speed / 2.0).sin_cos();
        let now = [0, 1, 2].map(|i| v[i] * cos + (w * u[i] + cross[i]) * sin);
        (w * cos - vu * sin, length(now))
    };
    let ((w0, v0), (w1, v1)) = (end(-0.5), end(0.5));
    let (a0, a1) = (angle(v0, w0), angle(v1, w1));
    let height = w.hypot(vu);
    // `w(s) = height·cos(κs + φ)`: at its height where `κs + φ` is a whole half turn.
    let phase = vu.atan2(w);
    let turns = |s: f64| (s * speed / 2.0 + phase) / std::f64::consts::PI;
    let edge = 1e-9;
    let inside = (turns(0.5) + edge).floor() >= (turns(-0.5) - edge).ceil();
    let least = if inside {
        angle(length(cross), height).min(a0).min(a1)
    } else {
        a0.min(a1)
    };
    let half = |s: f64| turns(s) - 0.5;
    let flips = (half(0.5) + edge).floor() >= (half(-0.5) - edge).ceil();
    let greatest = if flips {
        std::f64::consts::PI
    } else {
        a0.max(a1)
    };
    (least - off, (greatest + off).min(std::f64::consts::PI))
}

/// How far a place goes back and on, from where it stands at the ends of the pieces and its rates
/// over them, and how much the piece that leaves most open does.
///
/// `deep` is how far it stands below its highest place so far. Over a piece it rises by `rise`, at
/// rates from `r0` to `r1`. With `r0 ≥ 0` it never goes back in there, so `deep` gets less by `rise`
/// and not below 0. Else it falls in there, from any place to any later one, by at most `fall`: for
/// the part `s` of the piece it falls at up to `−r0`, for the rest it rises at up to `r1`, so `fall ≤
/// min(−r0·s, r1·(1−s) − rise)`, which is greatest where the two are equal.
fn travelled(ends: &[Span], rates: &[Step]) -> (Travel, (f64, Option<usize>)) {
    let more = |x: f64| if x > 0.0 { up(x) } else { 0.0 };
    let less = |x: f64| x - x.abs() * 4.0 * f64::EPSILON;
    let (mut deep, mut worst) = ([(0.0_f64, 0.0_f64); 2], [(0.0_f64, 0.0_f64); 2]);
    let mut open = (0.0, None);
    for (k, step) in rates.iter().enumerate() {
        let (r0, r1) = step.rate;
        let (a, b) = (ends[k], ends[k + 1]);
        let rise = (less(b.0 - a.1), -less(a.0 - b.1));
        let ways = [((r0, r1), rise), ((-r1, -r0), (-rise.1, -rise.0))];
        for (s, ((r0, r1), rise)) in ways.into_iter().enumerate() {
            let fall = if r0 >= 0.0 {
                0.0
            } else if r1 <= 0.0 {
                more(-rise.0)
            } else {
                more(-r0 * ((r1 - rise.0) / (r1 - r0)).clamp(0.0, 1.0))
            };
            let rise_least = if r0 >= 0.0 { rise.0.max(0.0) } else { rise.0 };
            let was = deep[s];
            let now = (
                less(was.0 - rise.1).max(0.0),
                more(was.1 - rise_least).max(fall),
            );
            worst[s].0 = worst[s].0.max(now.0);
            worst[s].1 = worst[s].1.max(more(was.1 + fall)).max(now.1);
            deep[s] = now;
            let unknown = fall - (-rise.1).max(0.0);
            if r0 < 0.0 && r1 > 0.0 && unknown > open.0 {
                open = (unknown, Some(k));
            }
        }
    }
    let (first, last) = (ends[0], ends[ends.len() - 1]);
    let travel = Travel {
        back: worst[0],
        on: worst[1],
        whole: (less(last.0 - first.1), -less(first.0 - last.1)),
    };
    (travel, open)
}

fn solved(end: &Rigid, what: What) -> Solved {
    let apart = [0, 1, 2].map(|i| end.0[i][3].c);
    let value = match what {
        What::Angle => on_turn(end, [0.0; 3], 0.0).0,
        _ => length(apart),
    };
    Solved { value, apart }
}

/// The angle (rad) of the frames of two places as drawn.
pub(super) fn drawn(m: &Machine, a: &Place, b: &Place) -> Option<f64> {
    let (end, _) = m.between(a, b).ok()?.end(|_| Num::ZERO);
    Some(on_turn(&end, [0.0; 3], 0.0).0)
}

/// The distance (mm) or the angle (rad) of two places that nothing moves against each other.
pub(super) fn fixed(m: &Machine, a: &Place, b: &Place, angle: bool) -> Result<(Span, Solved), Why> {
    let chain = m.between(a, b)?;
    let (end, _) = chain.end(|_| Num::ZERO);
    let (_, rates) = chain.end(|s| m.value(&[], s));
    let what = if angle { What::Angle } else { What::Distance };
    let free = Way::free(what, &rates)?;
    let solved = solved(&end, what);
    if angle {
        let off = around(&end) + free + BAND.1;
        return Ok((on_turn(&end, [0.0; 3], off), solved));
    }
    let off = up(length([0, 1, 2].map(|i| end.0[i][3].r)));
    Ok((on_line(solved.apart, [0.0; 3], off + free + BAND.0), solved))
}

impl Way<'_> {
    /// The distance (mm) between the origins of two places over the part `window` of the way, cut
    /// finer until it is `enough`.
    pub fn distance(
        &mut self,
        a: &Place,
        b: &Place,
        window: Span,
        enough: impl Fn(&Extent) -> bool,
    ) -> Result<Extent, Why> {
        self.extent(a, b, What::Distance, window, enough)
    }

    /// The angle (rad, 0 to a half turn) that takes the frame of one place to the other's.
    pub fn angle(
        &mut self,
        a: &Place,
        b: &Place,
        window: Span,
        enough: impl Fn(&Extent) -> bool,
    ) -> Result<Extent, Why> {
        self.extent(a, b, What::Angle, window, enough)
    }

    fn extent(
        &mut self,
        a: &Place,
        b: &Place,
        what: What,
        window: Span,
        enough: impl Fn(&Extent) -> bool,
    ) -> Result<Extent, Why> {
        let chain = self.machine.between(a, b)?;
        let band = if matches!(what, What::Angle) {
            BAND.1
        } else {
            BAND.0
        };
        let (at, mut parts) = self.window(window)?;
        let mut found = Vec::with_capacity(parts.len());
        for p in &parts {
            found.push(self.over(&chain, what, p)?);
        }
        let mut seen = Vec::with_capacity(at.len());
        for s in &at {
            let (span, solved) = self.there(&chain, what, s)?;
            seen.push((span, s.t(), solved));
        }
        loop {
            let (mut low, mut high) = (seen[0], seen[0]);
            // The bounds with the piece each comes from.
            let (mut lo, mut hi) = ((f64::INFINITY, None), (f64::NEG_INFINITY, None));
            let places = seen.iter().map(|s| (s.0, None));
            for (f, k) in places.chain(found.iter().enumerate().map(|(k, f)| (*f, Some(k)))) {
                if f.0 < lo.0 {
                    lo = (f.0, k);
                }
                if f.1 > hi.0 {
                    hi = (f.1, k);
                }
            }
            for s in &seen {
                // Seen is what the position shows at least, or at most.
                if s.0 .1 < low.0 .1 {
                    low = *s;
                }
                if s.0 .0 > high.0 .0 {
                    high = *s;
                }
            }
            let now = Extent {
                least: Bound {
                    seen: low.0 .1 + band,
                    value: low.2.value,
                    at: low.1,
                    apart: low.2.apart,
                    bound: (lo.0 - band).max(0.0),
                },
                greatest: Bound {
                    seen: (high.0 .0 - band).max(0.0),
                    value: high.2.value,
                    at: high.1,
                    apart: high.2.apart,
                    bound: hi.0 + band,
                },
            };
            if enough(&now) || self.solved >= self.work {
                return Ok(now);
            }
            let open = |b: &Bound| (b.bound - b.seen).abs();
            let below = open(&now.least) > open(&now.greatest);
            let Some(k) = (if below { lo.1 } else { hi.1 }) else {
                return Ok(now);
            };
            let Ok([p, q]) = self.halves(&parts[k], None) else {
                return Ok(now);
            };
            let (span, solved) = self.there(&chain, what, &p.b)?;
            seen.push((span, p.b.t(), solved));
            found[k] = self.over(&chain, what, &p)?;
            found.insert(k + 1, self.over(&chain, what, &q)?);
            parts[k] = p;
            parts.insert(k + 1, q);
        }
    }

    /// How `b` moves along `line` (a unit vector in the frame of `a`), cut finer until it is
    /// `enough`.
    pub fn travel(
        &mut self,
        a: &Place,
        b: &Place,
        line: [f64; 3],
        window: Span,
        enough: impl Fn(&Travel) -> bool,
    ) -> Result<Travel, Why> {
        let size = length(line);
        if size.is_nan() || (size - 1.0).abs() > UNIT {
            return Err(Why::NoFrame);
        }
        let line = line.map(|x| x / size);
        let chain = self.machine.between(a, b)?;
        let (at, mut parts) = self.window(window)?;
        let mut ends = Vec::with_capacity(at.len());
        for s in &at {
            ends.push(self.there(&chain, What::Along(line), s)?.0);
        }
        let mut rates = Vec::with_capacity(parts.len());
        for p in &parts {
            rates.push(self.along(&chain, line, p)?);
        }
        let mut sharing = true;
        loop {
            let (now, open) = travelled(&ends, &rates);
            let (off, shared) = self.beside(&chain, &parts, &rates);
            let now = now.wider(off);
            if enough(&now) || self.solved >= self.work {
                return Ok(now);
            }
            // The piece that leaves most open, the way it does.
            let by_share = shared.0 > open.0;
            let Some(k) = (if by_share { shared.1 } else { open.1 }).filter(|_| sharing) else {
                return Ok(now);
            };
            let Ok([p, q]) = self.halves(&parts[k], None) else {
                return Ok(now);
            };
            ends.insert(k + 1, self.there(&chain, What::Along(line), &p.b)?.0);
            let was = rates[k].share;
            rates[k] = self.along(&chain, line, &p)?;
            rates.insert(k + 1, self.along(&chain, line, &q)?);
            if by_share {
                // A gap that does not get less with the length is there.
                sharing = rates[k].share.max(rates[k + 1].share) <= was / 2.0;
            }
            parts[k] = p;
            parts.insert(k + 1, q);
        }
    }

    /// How far the travel between any two poses may be off that of the poses with the picked
    /// equations closed, and the piece that has most of it. A pose that shares the gaps stands at
    /// most [`Step::share`] beside those, at both ends of the travel. Where two pieces meet that
    /// solve other equations, theirs stand as far beside each other. Free joints and spins that were
    /// given away add their part at both ends. [`BAND`] holds all of it that is below its half.
    fn beside(
        &self,
        chain: &Chain,
        parts: &[Piece],
        rates: &[Step],
    ) -> (f64, (f64, Option<usize>)) {
        let (mut most, mut free, mut worst) = (0.0_f64, 0.0_f64, None);
        for (k, r) in rates.iter().enumerate() {
            free = free.max(r.free);
            if r.share > most {
                (most, worst) = (r.share, Some(k));
            }
        }
        let meet = (parts.windows(2).zip(rates.windows(2)))
            .filter(|(p, _)| p[0].rows != p[1].rows)
            .map(|(_, r)| r[0].share + r[1].share)
            .sum::<f64>();
        let shared = 2.0 * most + meet;
        let off = up(shared + 2.0 * (free + self.machine.slip(chain).0));
        // Half of the band is enough for the roundings.
        let off = (off + BAND.0 / 2.0).max(BAND.0);
        let most = if off > BAND.0 { 2.0 * most } else { 0.0 };
        (off, (most, worst))
    }

    /// The solved positions and the pieces between them over `window`, which is cut to what is
    /// proven. A piece that reaches over an end is cut there, nothing beside it is taken.
    fn window(&mut self, (lo, hi): Span) -> Result<(Vec<Station>, Vec<Piece>), Why> {
        let (first, last) = self.covers().ok_or(Why::OutOfWork)?;
        let (lo, hi) = (lo.max(first), hi.min(last));
        let mut parts = Vec::new();
        let mut left: Vec<Piece> = self.pieces.iter().rev().cloned().collect();
        while let Some(p) = left.pop() {
            let inside = |cut: &f64| p.a.t() < *cut && *cut < p.b.t();
            let Some(cut) = [lo, hi].into_iter().find(inside) else {
                parts.push(p);
                continue;
            };
            let [below, above] = match self.halves(&p, Some(cut)) {
                // Halves are easier to prove than what a cut near the end leaves.
                Err(Why::Close) => self.halves(&p, None)?,
                cut => cut?,
            };
            left.extend([above, below]);
        }
        let alone = self.from.as_ref().filter(|_| parts.is_empty());
        let ends = parts.first().map(|p| &p.a).or(alone).into_iter();
        let all = ends.chain(parts.iter().map(|p| &p.b));
        let mut at: Vec<Station> = all
            .filter(|s| lo <= s.t() && s.t() <= hi)
            .cloned()
            .collect();
        parts.retain(|p| lo <= p.a.t() && p.b.t() <= hi && lo < hi);
        if lo == hi {
            at.truncate(1);
        }
        if at.is_empty() {
            return Err(Why::OutOfWork);
        }
        Ok((at, parts))
    }

    /// A piece in two halves, or cut where the drive stands at `t`.
    fn halves(&mut self, p: &Piece, t: Option<f64>) -> Result<[Piece; 2], Why> {
        let mut mid: Vec<f64> = p.middle().iter().map(|m| m.c).collect();
        let mut fixed = p.by;
        if let Some(t) = t {
            fixed = self.machine.size();
            let rate = p.rate(fixed);
            // The drive turns in there: it stands there twice, or nearly so.
            if rate.low() <= 0.0 && rate.high() >= 0.0 {
                return Err(Why::Close);
            }
            let x = (t - p.a.t()) / (p.b.t() - p.a.t());
            let line = p.a.z.iter().zip(&p.b.z);
            mid = line.map(|(a, b)| a + x * (b - a)).collect();
            mid[fixed] = t;
        }
        // Too short to be cut.
        if [&p.a, &p.b].iter().any(|s| s.z[fixed] == mid[fixed]) {
            return Err(Why::Close);
        }
        if !self.pay() {
            return Err(Why::OutOfWork);
        }
        let m = &self.machine;
        let cut = || {
            let (z, _) = proof::newton(m, mid, Some(fixed))?;
            let first = proof::piece(m, &p.a, z, p.by).ok()?;
            let second = proof::piece(m, &first.b, p.b.z.clone(), p.by).ok()?;
            Some([first, second])
        };
        cut().ok_or(Why::Close)
    }

    /// What the free joints of a chain add: how far they move its end.
    fn free(what: What, rates: &[Rate]) -> Result<f64, Why> {
        let mut all = 0.0;
        for r in rates {
            let Source::Free { by, up_to } = r.source else {
                continue;
            };
            let speed: f64 = match what {
                What::Angle => r.turn.iter().map(|a| a.size()).sum(),
                _ => r.d.0.iter().map(|row| row[3].size()).sum(),
            };
            if !(speed <= STILL && (up_to.is_finite() || speed <= f64::MIN_POSITIVE * 8.0)) {
                return Err(by);
            }
            all += speed * if up_to.is_finite() { up_to } else { 0.0 };
        }
        Ok(up(all))
    }

    /// What a chain's end moves with the coordinates going at `chord`, what it may be off with the
    /// coordinates being `off`, and the same for the turn.
    fn rates(
        &self,
        rates: &[Rate],
        z: &[Num],
        chord: &[Num],
        off: &[f64],
    ) -> ([Num; 3], [f64; 3], [Num; 3], f64) {
        let known = || {
            rates.iter().filter_map(|r| {
                let (col, per) = self.machine.column(r.source, z)?;
                Some((r, col, per))
            })
        };
        let shift =
            [0, 1, 2].map(|i| dot(known().map(|(r, c, per)| (r.d.0[i][3], per * chord[c]))));
        let astray = [0, 1, 2].map(|i| {
            up(known()
                .map(|(r, c, per)| up((r.d.0[i][3] * per).size() * off[c]))
                .sum())
        });
        let turn = [0, 1, 2].map(|i| dot(known().map(|(r, c, per)| (r.turn[i], per * chord[c]))));
        let turned = known()
            .filter(|(r, ..)| r.turn.iter().any(|a| *a != Num::ZERO))
            .map(|(_, c, per)| up(per.size() * off[c]))
            .sum();
        (shift, astray, turn, up(turned))
    }

    /// The bounds of `what` on a piece. The shift comes out as a straight line with what it may be
    /// off that. For a turn: two turns that start alike part at most as fast as their speeds differ.
    fn over(&self, chain: &Chain, what: What, p: &Piece) -> Result<Span, Why> {
        let all = p.all();
        let (end, rates) = chain.end(|s| self.machine.value(&all, s));
        let free = Self::free(what, &rates)?;
        let slip = self.machine.slip(chain);
        Ok(match what {
            What::Distance | What::Along(_) => {
                let [x, y, z] = [0, 1, 2].map(|i| end.0[i][3]);
                let off = length([x.r, y.r, z.r]);
                on_line([x.c, y.c, z.c], [x.s, y.s, z.s], up(off + free + slip.0))
            }
            What::Angle => {
                let middle = p.middle();
                let (at, _) = chain.end(|s| self.machine.value(&middle, s));
                let (.., turn, turned) = self.rates(&rates, &all, &p.chord(), &p.off);
                let bent = length(turn.map(Num::spread)) / 2.0;
                let off = up(bent + turned + around(&at) + free + slip.1);
                on_turn(&at, turn.map(|w| w.c), off)
            }
        })
    }

    /// `what` at a solved position, for every pose the station stands for and as it is solved.
    fn there(&self, chain: &Chain, what: What, s: &Station) -> Result<(Span, Solved), Why> {
        let near = s.z.iter().zip(&s.play);
        let near: Vec<Num> = near.map(|(z, r)| Num::within(*z, *r)).collect();
        let point: Vec<Num> = s.z.iter().map(|z| Num::exact(*z)).collect();
        let (at, _) = chain.end(|s| self.machine.value(&point, s));
        let (_, rates) = chain.end(|s| self.machine.value(&near, s));
        let free = Self::free(what, &rates)?;
        let none = vec![Num::ZERO; s.z.len()];
        let wide = if matches!(what, What::Along(_)) {
            &s.err
        } else {
            &s.play
        };
        let (_, astray, _, turned) = self.rates(&rates, &near, &none, wide);
        let off = [0, 1, 2].map(|i| up(at.0[i][3].r + astray[i]));
        let slip = self.machine.slip(chain);
        let solved = solved(&at, what);
        let span = match what {
            What::Distance => on_line(solved.apart, [0.0; 3], up(length(off) + free + slip.0)),
            What::Along(u) => {
                let x = dot((0..3).map(|i| (Num::within(at.0[i][3].c, off[i]), Num::exact(u[i]))));
                (x.low(), x.high())
            }
            What::Angle => on_turn(&at, [0.0; 3], up(turned + around(&at) + free + slip.1)),
        };
        Ok((span, solved))
    }

    /// The rate along the line `u` over a piece, and what may be beside it.
    fn along(&self, chain: &Chain, u: [f64; 3], p: &Piece) -> Result<Step, Why> {
        let all = p.all();
        let (_, rates) = chain.end(|s| self.machine.value(&all, s));
        let free = Self::free(What::Along(u), &rates)?;
        let speed: Vec<Num> = (0..p.a.z.len()).map(|i| p.rate(i)).collect();
        let (shift, share, ..) = self.rates(&rates, &all, &speed, &p.share);
        let x = dot((0..3).map(|i| (shift[i], Num::exact(u[i]))));
        Ok(Step {
            rate: (x.low(), x.high()),
            share: up(length(share)),
            free,
        })
    }
}

/// How far a turn may be from its middle: the angle between two turns is at most the size of their
/// difference (Frobenius).
fn around(r: &Rigid) -> f64 {
    let square: f64 = (r.0.iter().flat_map(|row| &row[..3]))
        .map(|n| n.r * n.r)
        .sum();
    up(2.0 * square.sqrt())
}
