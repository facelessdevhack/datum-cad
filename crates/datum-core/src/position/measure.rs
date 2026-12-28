//! What a proven way says about two places: their distance, the angle between their frames, and how
//! one moves along a line. Bounds are over every pose of the way; where they are not good enough yet
//! the piece that leaves most open is cut in two, with a solved position between.

use super::chain::{Chain, Rate, Source};
use super::number::{dot, up, Num, Rigid};
use super::proof::{self, Piece, Station};
use super::{Place, Way, Why};

/// What a free joint may move a place and still not count (mm, rad).
const STILL: f64 = 1e-9;
/// More than the rounding of the few steps that take an angle from a turn matrix (rad).
const ANGLE_ROUNDING: f64 = 1e-12;

/// A value that was measured at a solved position and the bound no pose on the way passes.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Bound {
    pub seen: f64,
    /// Where the drive stands there.
    pub at: f64,
    pub bound: f64,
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
    // A handful of roundings of numbers up to this size.
    let off = up(off + 32.0 * f64::EPSILON * (length(mid) + length(slope)));
    ((nearest - off).max(0.0), up(at(-0.5).max(at(0.5)) + off))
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
    let off = up(off + ANGLE_ROUNDING);
    if speed == 0.0 {
        let a = angle(length(v), w);
        return ((a - off).max(0.0), a + off);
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
    let most = (greatest + off).min(std::f64::consts::PI);
    ((least - off).max(0.0), most)
}

/// How far a place goes back and on, from where it stands at the ends of the pieces and its rates
/// over them, and the piece that leaves most open.
///
/// `deep` is how far it stands below its highest place so far. Over a piece it rises by `rise`, at
/// rates from `r0` to `r1`. With `r0 ≥ 0` it never goes back in there, so `deep` gets less by `rise`
/// and not below 0. Else it falls in there, from any place to any later one, by at most `fall`: for
/// the part `s` of the piece it falls at up to `−r0`, for the rest it rises at up to `r1`, so `fall ≤
/// min(−r0·s, r1·(1−s) − rise)`, which is greatest where the two are equal.
fn travelled(ends: &[Span], rates: &[Span]) -> (Travel, Option<usize>) {
    let more = |x: f64| if x > 0.0 { up(x) } else { 0.0 };
    let less = |x: f64| x - x.abs() * 4.0 * f64::EPSILON;
    let (mut deep, mut worst) = ([(0.0_f64, 0.0_f64); 2], [(0.0_f64, 0.0_f64); 2]);
    let mut open = (0.0, None);
    for (k, &(r0, r1)) in rates.iter().enumerate() {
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
    (travel, open.1)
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
        let (at, mut parts) = self.window(window)?;
        let mut found = Vec::with_capacity(parts.len());
        for p in &parts {
            found.push(self.over(&chain, what, p)?);
        }
        let mut seen = Vec::with_capacity(at.len());
        for s in &at {
            seen.push((self.there(&chain, what, s)?, s.t()));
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
                    seen: low.0 .1,
                    at: low.1,
                    bound: lo.0,
                },
                greatest: Bound {
                    seen: high.0 .0,
                    at: high.1,
                    bound: hi.0,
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
            let Some([p, q]) = self.halves(&parts[k], None) else {
                return Ok(now);
            };
            seen.push((self.there(&chain, what, &p.b)?, p.b.t()));
            found[k] = self.over(&chain, what, &p)?;
            found.insert(k + 1, self.over(&chain, what, &q)?);
            parts[k] = p;
            parts.insert(k + 1, q);
        }
    }

    /// How `b` moves along `line` (in the frame of `a`), cut finer until it is `enough`.
    pub fn travel(
        &mut self,
        a: &Place,
        b: &Place,
        line: [f64; 3],
        window: Span,
        enough: impl Fn(&Travel) -> bool,
    ) -> Result<Travel, Why> {
        let size = length(line);
        if !(size > 0.0 && size.is_finite()) {
            return Err(Why::NoFrame);
        }
        let what = What::Along(line.map(|x| x / size));
        let chain = self.machine.between(a, b)?;
        let (at, mut parts) = self.window(window)?;
        let mut ends = Vec::with_capacity(at.len());
        for s in &at {
            ends.push(self.there(&chain, what, s)?);
        }
        let mut rates = Vec::with_capacity(parts.len());
        for p in &parts {
            rates.push(self.along(&chain, what, p)?);
        }
        loop {
            let (now, open) = travelled(&ends, &rates);
            if enough(&now) || self.solved >= self.work {
                return Ok(now);
            }
            let Some(k) = open else { return Ok(now) };
            let Some([p, q]) = self.halves(&parts[k], None) else {
                return Ok(now);
            };
            ends.insert(k + 1, self.there(&chain, what, &p.b)?);
            rates[k] = self.along(&chain, what, &p)?;
            rates.insert(k + 1, self.along(&chain, what, &q)?);
            parts[k] = p;
            parts.insert(k + 1, q);
        }
    }

    /// The solved positions and the pieces between them over `window`, which is cut to what is
    /// proven. A piece that reaches over an end is cut there.
    fn window(&mut self, (lo, hi): Span) -> Result<(Vec<Station>, Vec<Piece>), Why> {
        let (first, last) = self.covers().ok_or(Why::OutOfWork)?;
        let (lo, hi) = (lo.max(first), hi.min(last));
        if lo > hi {
            return Err(Why::OutOfWork);
        }
        let mut parts = Vec::new();
        for p in self.pieces.clone() {
            let mut left = Some(p);
            for (cut, upper) in [(lo, false), (hi, true)] {
                let Some(p) = left.take() else { break };
                left = if p.a.t() < cut && cut < p.b.t() {
                    let [below, above] = self.halves(&p, Some(cut)).ok_or(Why::Close)?;
                    Some(if upper { below } else { above })
                } else {
                    Some(p)
                };
            }
            parts.extend(left.filter(|p| p.b.t() >= lo && p.a.t() <= hi));
        }
        let ends = parts.first().map(|p| &p.a).into_iter();
        let mut at: Vec<Station> = ends.chain(parts.iter().map(|p| &p.b)).cloned().collect();
        if lo == hi && at.iter().any(|s| s.t() == lo) {
            at.retain(|s| s.t() == lo);
            parts.clear();
        }
        Ok((at, parts))
    }

    /// A piece in two halves, or cut where the drive stands at `t`.
    fn halves(&mut self, p: &Piece, t: Option<f64>) -> Option<[Piece; 2]> {
        let mut mid: Vec<f64> = p.middle().iter().map(|m| m.c).collect();
        let mut fixed = p.by;
        if let Some(t) = t {
            fixed = self.machine.size();
            let x = (t - p.a.t()) / (p.b.t() - p.a.t());
            let line = p.a.z.iter().zip(&p.b.z);
            mid = line.map(|(a, b)| a + x * (b - a)).collect();
            mid[fixed] = t;
        }
        self.solved += 1;
        let m = &self.machine;
        let (z, _) = proof::newton(m, mid, Some(fixed))?;
        let first = proof::piece(m, &p.a, z, p.by, false).ok()?;
        let second = proof::piece(m, &first.b, p.b.z.clone(), p.by, false).ok()?;
        Some([first, second])
    }

    /// What the free joints of a chain add: how far they move its end.
    fn free(what: What, rates: &[Rate]) -> Result<f64, Why> {
        let mut all = 0.0;
        for r in rates {
            let Source::Free { joint, up_to } = r.source else {
                continue;
            };
            let speed: f64 = match what {
                What::Angle => r.turn.iter().map(|a| a.size()).sum(),
                _ => r.d.0.iter().map(|row| row[3].size()).sum(),
            };
            if !(speed <= STILL && (up_to.is_finite() || speed <= f64::MIN_POSITIVE * 8.0)) {
                return Err(Why::Loose(joint));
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
        chord: &[Num],
        off: &[f64],
    ) -> ([Num; 3], [f64; 3], [Num; 3], f64) {
        let known = || {
            rates.iter().filter_map(|r| {
                let (col, per) = self.machine.column(r.source)?;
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
        Ok(match what {
            What::Distance | What::Along(_) => {
                let [x, y, z] = [0, 1, 2].map(|i| end.0[i][3]);
                let off = length([x.r, y.r, z.r]);
                on_line([x.c, y.c, z.c], [x.s, y.s, z.s], up(off + free))
            }
            What::Angle => {
                let middle = p.middle();
                let (at, _) = chain.end(|s| self.machine.value(&middle, s));
                let (.., turn, turned) = self.rates(&rates, &p.chord(), &p.off);
                let bent = length(turn.map(Num::spread)) / 2.0;
                let off = up(bent + turned + around(&at) + free);
                on_turn(&at, turn.map(|w| w.c), off)
            }
        })
    }

    /// `what` at a solved position, for every pose the station stands for.
    fn there(&self, chain: &Chain, what: What, s: &Station) -> Result<Span, Why> {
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
        let (_, astray, _, turned) = self.rates(&rates, &none, wide);
        let off = [0, 1, 2].map(|i| up(at.0[i][3].r + astray[i]));
        Ok(match what {
            What::Distance => {
                let mid = [0, 1, 2].map(|i| at.0[i][3].c);
                on_line(mid, [0.0; 3], up(length(off) + free))
            }
            What::Along(u) => {
                let x = dot((0..3).map(|i| (Num::within(at.0[i][3].c, off[i]), Num::exact(u[i]))));
                (x.low() - free, x.high() + free)
            }
            What::Angle => on_turn(&at, [0.0; 3], up(turned + around(&at) + free)),
        })
    }

    /// The rate along a line over a piece, per piece of length 1, of the one way with closed loops.
    fn along(&self, chain: &Chain, what: What, p: &Piece) -> Result<Span, Why> {
        let What::Along(u) = what else {
            return Err(Why::NoFrame);
        };
        let all = p.all();
        let (_, rates) = chain.end(|s| self.machine.value(&all, s));
        Self::free(what, &rates)?;
        let speed: Vec<Num> = (0..p.a.z.len()).map(|i| p.rate(i)).collect();
        let (shift, ..) = self.rates(&rates, &speed, &p.off);
        let x = dot((0..3).map(|i| (shift[i], Num::exact(u[i]))));
        Ok((x.low(), x.high()))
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
