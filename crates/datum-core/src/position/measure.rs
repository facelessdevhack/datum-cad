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
        let mut parts = self.window(window)?;
        let mut found = Vec::with_capacity(parts.len());
        for p in &parts {
            found.push(self.over(&chain, what, p)?);
        }
        let mut seen = Vec::with_capacity(parts.len() + 1);
        for s in parts.first().map(|p| &p.a).into_iter().chain(parts.iter().map(|p| &p.b)) {
            seen.push((self.there(&chain, what, s)?, s.t()));
        }
        loop {
            let (mut lo, mut hi) = (0, 0);
            for (k, f) in found.iter().enumerate() {
                if f.0 < found[lo].0 {
                    lo = k;
                }
                if f.1 > found[hi].1 {
                    hi = k;
                }
            }
            let (mut low, mut high) = (seen[0], seen[0]);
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
                    bound: found[lo].0,
                },
                greatest: Bound {
                    seen: high.0 .0,
                    at: high.1,
                    bound: found[hi].1,
                },
            };
            if enough(&now) || self.solved >= self.work {
                return Ok(now);
            }
            let open = |b: &Bound| (b.bound - b.seen).abs();
            let k = if open(&now.least) > open(&now.greatest) {
                lo
            } else {
                hi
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
        let mut parts = self.window(window)?;
        let mut ends = Vec::with_capacity(parts.len() + 1);
        let mut rates = Vec::with_capacity(parts.len());
        for p in &parts {
            if ends.is_empty() {
                ends.push(self.there(&chain, what, &p.a)?);
            }
            ends.push(self.there(&chain, what, &p.b)?);
            rates.push(self.along(&chain, what, p)?);
        }
        loop {
            // How far below the highest earlier place it stands at least and at most, and the
            // same upside down.
            let mut deep = [(0.0_f64, 0.0_f64); 2];
            let mut worst = [(0.0_f64, 0.0_f64); 2];
            let mut open = (0.0, None);
            for (k, rate) in rates.iter().enumerate() {
                let rise = (ends[k + 1].0 - ends[k].1, ends[k + 1].1 - ends[k].0);
                for (s, (rate, rise)) in [(*rate, rise), ((-rate.1, -rate.0), (-rise.1, -rise.0))]
                    .into_iter()
                    .enumerate()
                {
                    // It goes back in here by at most this; only forward: by nothing.
                    let back = up((-rate.0).max(0.0));
                    let most = if rate.0 >= 0.0 { 0.0 } else { back };
                    let up_by = if rate.0 >= 0.0 { rise.0.max(rate.0) } else { rise.0 };
                    let here = deep[s];
                    deep[s] = (
                        (here.0 - rise.1).max(0.0),
                        up((here.1 - up_by).max(0.0).max(most)),
                    );
                    worst[s] = (
                        worst[s].0.max(deep[s].0),
                        worst[s].1.max(here.1 + most).max(deep[s].1),
                    );
                    if deep[s].1 <= 2.0 * f64::MIN_POSITIVE {
                        deep[s].1 = 0.0;
                    }
                    let unknown = most.min(up((rate.1 - rate.0).max(0.0)));
                    if rate.0 < 0.0 && rate.1 > 0.0 && unknown > open.0 {
                        open = (unknown, Some(k));
                    }
                }
            }
            let (first, last) = (ends[0], ends[ends.len() - 1]);
            let now = Travel {
                back: worst[0],
                on: worst[1],
                whole: (last.0 - first.1, last.1 - first.0),
            };
            if enough(&now) || self.solved >= self.work {
                return Ok(now);
            }
            let Some([p, q]) = open.1.and_then(|k| self.halves(&parts[k], None)) else {
                return Ok(now);
            };
            let k = open.1.unwrap_or(0);
            ends.insert(k + 1, self.there(&chain, what, &p.b)?);
            rates[k] = self.along(&chain, what, &p)?;
            rates.insert(k + 1, self.along(&chain, what, &q)?);
            parts[k] = p;
            parts.insert(k + 1, q);
        }
    }

    /// The pieces over `window`, those at its ends cut there if that can be proven.
    fn window(&mut self, (lo, hi): Span) -> Result<Vec<Piece>, Why> {
        let mut out = Vec::new();
        for p in self.pieces.clone() {
            let mut left = Some(p);
            for (cut, after) in [(lo, true), (hi, false)] {
                let Some(p) = left.take() else { break };
                let (a, b) = (p.a.t(), p.b.t());
                left = if (after && b <= cut && b < hi) || (!after && a >= cut && a > lo) {
                    None
                } else if a < cut && cut < b {
                    match self.halves(&p, Some(cut)) {
                        Some([q, r]) => Some(if after { r } else { q }),
                        None => Some(p),
                    }
                } else {
                    Some(p)
                };
            }
            out.extend(left);
        }
        if out.is_empty() {
            return Err(Why::OutOfWork);
        }
        Ok(out)
    }

    /// A piece in two halves, or cut where the drive stands at `t`.
    fn halves(&mut self, p: &Piece, t: Option<f64>) -> Option<[Piece; 2]> {
        let mut mid: Vec<f64> = p.middle().iter().map(|m| m.c).collect();
        let mut by = p.by;
        if let Some(t) = t {
            by = self.machine.size();
            let x = (t - p.a.t()) / (p.b.t() - p.a.t());
            let line = p.a.z.iter().zip(&p.b.z);
            mid = line.map(|(a, b)| a + x * (b - a)).collect();
            mid[by] = t;
        }
        self.solved += 1;
        let m = &self.machine;
        let (z, _) = proof::newton(m, mid, Some(by))?;
        let first = proof::piece(m, &p.a, z, by, false).ok()?;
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

    /// The shift of a chain's end per piece of length 1 along the straight line, what it may be off
    /// that, and the same for the turn.
    fn rates(&self, rates: &[Rate], chord: &[Num], off: &[f64]) -> ([Num; 3], [f64; 3], [Num; 3], f64) {
        let known = || {
            rates.iter().filter_map(|r| {
                let (col, per) = self.machine.column(r.source)?;
                Some((r, col, per))
            })
        };
        let shift = [0, 1, 2].map(|i| dot(known().map(|(r, c, per)| (r.d.0[i][3], per * chord[c]))));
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

    /// The bounds of `what` on a piece. With `D(z)` the shift, `D(p(x) + e) = D(p(½)) + (x − ½)·D'·v
    /// + D'·e`: a straight line in `x` but for what `D'` changes over the piece and for `e`. A turn
    /// likewise: two turns that start alike part at most as fast as their speeds differ.
    fn over(&self, chain: &Chain, what: What, p: &Piece) -> Result<Span, Why> {
        let all = p.all();
        let middle = p.middle();
        let (at, _) = chain.end(|s| self.machine.value(&middle, s));
        let (_, rates) = chain.end(|s| self.machine.value(&all, s));
        let free = Self::free(what, &rates)?;
        let (shift, astray, turn, turned) = self.rates(&rates, &p.chord(), &p.off);
        Ok(match what {
            What::Distance | What::Along(_) => {
                let off = [0, 1, 2].map(|i| up(at.0[i][3].r + shift[i].r / 2.0 + astray[i]));
                let mid = [0, 1, 2].map(|i| at.0[i][3].c);
                on_line(mid, shift.map(|s| s.c), up(length(off) + free))
            }
            What::Angle => {
                let bent = length(turn.map(|w| w.r)) / 2.0;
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
    let square: f64 = (r.0.iter().flat_map(|row| &row[..3])).map(|n| n.r * n.r).sum();
    up(2.0 * square.sqrt())
}
