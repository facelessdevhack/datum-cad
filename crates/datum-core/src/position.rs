//! Where the members of a machine are between two solved positions of its drive: a proof, not a
//! look at samples.
//!
//! The way of the drive is cut into pieces between solved positions, from the pose as drawn to both
//! ends of its range. For each piece it is proven that the loops close all along it, that nothing
//! but the one way the drawn machine takes is near, and how far the coordinates get from a straight
//! line between its ends. Distances and angles follow from that, tighter the shorter the pieces.
//!
//! # The argument
//!
//! *Assumed.* The joints are ideal, their frames are the ones the source gives (made true turns:
//! `number::Rigid::of`), a connector that is no joint holds its two parts as drawn, and the drive
//! is moved, the other drives held, all else follows. Numbers carry a radius that holds every
//! rounding (`number`), so an inequality that is computed is one that holds.
//!
//! *Equations.* `z` are the coordinates of all joints in the loops that matter, `t` the way's own
//! coordinate among them. A loop closes where six gaps are zero, three shifts and three turns
//! (on 10 mm). `F(z) = 0` has more rows than unknowns; `S` are as many of them as there are
//! unknowns besides one, `by`, that numbers the poses. `C` is a matrix near the inverse of `J_S`,
//! `J = dF/dz`. `S`, `by` and `C` are picked by numbers and need no proof.
//!
//! *One piece* (`proof::piece`). `p(x) = a + x·v` is the straight line from one solved position to
//! the next. `B` is the box of all `z` within `room` of it, and `J` below is the matrix anywhere in
//! `B`: how far it is from its middle is what a turn by the size of `B` does to sines and cosines,
//! times the arms behind them.
//! 1. A pose `z` in `B` on the slice `x` with gaps `|F_S(z)| ≤ g` has `z−p = (1−CJ)(z−p) − C·F_S(p) +
//!    C·F_S(z)` (mean value). So `|z−p| ≤ along + |1−CJ|·|z−p|` with `along = |C·F_S(p(x))| +
//!    |C|·g`, the first over all `x`: it is about an eighth of what the square of the length bends.
//! 2. It is checked that `along + |1−CJ|·room < room`. Then (Krawczyk) every slice has exactly one
//!    pose with `F_S = 0` in `B`, they form a smooth line, and every pose with gaps up to `g` is
//!    strictly inside of `B`: a motion with such gaps that is in `B` at `a` cannot leave it before `b`.
//!    Applied again from `room` downward, 1. gives the bound `off`.
//! 3. Along that line `J_S·z' = 0`, so `z' = v + w`, `|w| ≤ |C·J·v| + |1−CJ|·|w|`: the bound `bend`.
//! 4. The rows not in `S` are not assumed: each is bounded by its value at the ends and half its rate
//!    `J·z'`, and has to stay within what datum calls closed (`E0776`). What they show is let into
//!    `g`, so the poses that share the gaps among all rows, as the solver's do, are held too.
//! 5. At `b` the same with `p(1)` alone gives how near the solved position is to the true one. That
//!    small box has to be inside `B` of the next piece. So the way is one from the drawing on, also
//!    where the next piece uses other rows or another `by`: with another `by` the box is not on one
//!    slice, and the next piece is proven that much longer at its ends.
//!
//! *The first position* is the only one in a box that holds the pose as drawn (`proof::start`).
//!
//! *Ends.* Shown are: a row not in `S` is open at `b` for every pose in the box; a joint is past its
//! range there; the drive turns back: numbered by another coordinate the way goes on, and `t` is
//! behind again at the end of a piece it left forward, so pushing the drive on ends in between. If
//! the way starts at such a place both sides count, and one that a range bars at once does not.
//! Not proven there: that the drive does not fall back in the first piece away from it, by at most
//! `HITCH`; every pose of the piece is held all the same.
//! Where no `by` works two ways may meet, and the proof ends undecided.

mod chain;
mod measure;
mod number;
mod proof;
#[cfg(test)]
mod tests;

use crate::assembly::{AssemblyGraph, Transform};
use crate::ir::Design;
use chain::{Drive, Machine};
use number::up;
use proof::{Fail, Piece, Station};

pub use measure::{Bound, Extent, Travel};

/// A frame on a member of the assembly.
#[derive(Clone, Copy, Debug)]
pub struct Place {
    pub member: usize,
    pub frame: Transform,
}

/// Why the proof ends.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Why {
    /// The loop this connector closes is open there. Shown.
    Open(usize),
    /// The linkage is stretched out or folded up: the drive cannot go on. Shown.
    TurnsBack,
    /// This joint is past its range there. Shown.
    PastRange(usize),
    /// From here the machine can go two ways. Shown.
    TwoWays,
    /// Two ways may meet here, or come too close to be told apart.
    Close,
    /// Nothing decides where this joint stands: it can move with the drives held.
    Loose(usize),
    /// A joint without a straight or round way of its own (`rail_along`, `flexure_joint`), or a
    /// drive that is none.
    Untreated(usize),
    /// The two members are not connected.
    Apart,
    /// A frame that is no place and direction.
    NoFrame,
    /// The allowed number of solved positions is used up.
    OutOfWork,
}

/// Where the proof ends: it holds up to `after`; the place named by `why` is not behind `before`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Stop {
    pub why: Why,
    /// The reason is proven, not only the lack of a proof.
    pub shown: bool,
    pub after: f64,
    pub before: f64,
}

/// The way of one drive, the other drives held.
pub struct Way<'a> {
    machine: Machine<'a>,
    /// From the lower end of the range to the upper.
    pieces: Vec<Piece>,
    /// Where the proof ends short of the lower and of the upper end of the range.
    pub low: Option<Stop>,
    pub high: Option<Stop>,
    solved: usize,
    work: usize,
}

/// The drive is not followed in steps below this (mm, rad), and a place is not told closer.
const FINE: f64 = 1e-6;
/// Below this part of the way the drive may be turning back: another coordinate is tried.
const COARSE: f64 = 1e-3;
/// The drive may fall back this much (mm, rad) in the piece that leaves a pose where it turns back.
const HITCH: f64 = 1e-4;

/// The way on, numbered by another coordinate than the drive.
enum Around {
    On(Box<Piece>, f64),
    Ends(Stop),
    Unknown,
}

/// One side of a pose, looked at in short pieces.
enum Side {
    Ahead(Box<Piece>, f64),
    /// The drive goes back there, after at most this much forward.
    Behind(f64),
    /// Not possible, where the drive would be at most this much farther.
    Barred(Why, f64),
    Unknown,
}

impl<'a> Way<'a> {
    /// Follow joint `drive` from the pose as drawn (its coordinate 0) to both ends of `range`, with
    /// each of `held` standing at its value, as far as it takes to know where the members of each of
    /// `pairs` are to each other. Loops that do not matter for that are not looked at. At most `work`
    /// positions are solved, those the measuring adds included.
    ///
    /// `Err`: the pose the way starts from is not reached. Its places are parts of the way there.
    pub fn prove(
        design: &'a Design,
        graph: &AssemblyGraph,
        (drive, (lo, hi)): (usize, (f64, f64)),
        held: &[(usize, f64)],
        pairs: &[(usize, usize)],
        work: usize,
    ) -> Result<Way<'a>, Stop> {
        let far = held.iter().fold(0.0_f64, |m, h| m.max(h.1.abs()));
        let mut drives = vec![Drive {
            joint: drive,
            from: 0.0,
            // Still while the others go to their places; where there are none its way begins.
            per: if far > 0.0 { 0.0 } else { 1.0 },
        }];
        drives.extend(held.iter().map(|&(joint, to)| Drive {
            joint,
            from: 0.0,
            per: if far > 0.0 { to / far } else { 0.0 },
        }));
        let no = |why| Stop {
            why,
            shown: !matches!(why, Why::Untreated(_) | Why::NoFrame),
            after: 0.0,
            before: 0.0,
        };
        let machine = Machine::new(design, graph, drives, pairs).map_err(no)?;
        let mut way = Way {
            machine,
            pieces: Vec::new(),
            low: None,
            high: None,
            solved: 1,
            work,
        };
        let mut at = proof::start(&way.machine, &vec![0.0; way.machine.size() + 1])
            .map_err(|f| way.stop(f, None, (0.0, 0.0), &[]))?;
        if far > 0.0 {
            let (pieces, stop) = way.follow(at.clone(), far, false);
            if let Some(s) = stop {
                return Err(Stop {
                    after: s.after / far,
                    before: s.before / far,
                    ..s
                });
            }
            at = pieces.last().map_or(at, |p| p.b.clone());
        }
        for d in &mut way.machine.drives {
            *d = if d.joint == drive {
                Drive { per: 1.0, ..*d }
            } else {
                let to = held.iter().find(|h| h.0 == d.joint).map_or(0.0, |h| h.1);
                Drive {
                    from: to,
                    per: 0.0,
                    ..*d
                }
            };
        }
        if let Some(t) = at.z.last_mut() {
            *t = 0.0;
        }
        let from = 0.0_f64.clamp(lo, hi.max(lo));
        let (pieces, stop) = way.follow(at.clone(), from, false);
        if let Some(s) = stop {
            return Err(s);
        }
        at = pieces.last().map_or(at, |p| p.b.clone());
        if let Some(joint) = proof::past(&way.machine, &at) {
            return Err(Stop {
                after: from,
                before: from,
                ..no(Why::PastRange(joint))
            });
        }
        let (down, low) = way.follow(at.clone(), lo, true);
        let (up, high) = way.follow(at, hi, true);
        way.pieces = down.into_iter().rev().map(Piece::reversed).collect();
        way.pieces.extend(up);
        (way.low, way.high) = (low, high);
        Ok(way)
    }

    /// How many positions were solved.
    pub fn solved(&self) -> usize {
        self.solved
    }

    /// The part of the drive's way that is proven.
    pub fn covers(&self) -> Option<(f64, f64)> {
        Some((self.pieces.first()?.a.t(), self.pieces.last()?.b.t()))
    }

    /// The largest gap (mm, turns on 10 mm) a loop with more equations than unknowns may show.
    pub fn gap(&self) -> f64 {
        self.pieces.iter().fold(0.0, |m, p| m.max(p.gap))
    }

    fn step(&mut self, at: &Station, by: usize, to: f64, ranged: bool) -> Result<Piece, Fail> {
        self.solved += 1;
        let m = &self.machine;
        let (slope, _) = proof::direction(m, &at.z, Some(by)).ok_or(Fail::TooLong)?;
        let far = to - at.z[by];
        let mut z: Vec<f64> = at.z.iter().zip(&slope).map(|(z, s)| z + s * far).collect();
        z[by] = to;
        let (z, _) = proof::newton(m, z, Some(by)).ok_or(Fail::TooLong)?;
        proof::piece(m, at, z, by, ranged)
    }

    /// The end of the proof at a pose `z` with the last failure and what was in doubt before.
    fn stop(&self, f: Fail, doubt: Option<Why>, (after, before): (f64, f64), z: &[f64]) -> Stop {
        let (why, shown) = match (f, doubt) {
            (Fail::Shown(why), _) => (why, true),
            (Fail::Unsure(why), _) | (Fail::TooLong, Some(why)) => (why, false),
            (Fail::TooLong, None) => match proof::loose(&self.machine, z) {
                Some(joint) => (Why::Loose(joint), false),
                None => (Why::Close, false),
            },
        };
        Stop {
            why,
            shown,
            after,
            before,
        }
    }

    /// The pieces from `at` to where the drive stands at `to`, or as far as the proof goes.
    fn follow(&mut self, mut at: Station, to: f64, ranged: bool) -> (Vec<Piece>, Option<Stop>) {
        let t = self.machine.size();
        let whole = (to - at.t()).abs();
        let dir = (to - at.t()).signum();
        let mut out: Vec<Piece> = Vec::new();
        let mut h = if t == 0 { whole } else { whole / 8.0 };
        // What is shown of a pose farther on stays so when the way there is cut finer.
        let mut shown: Option<Stop> = None;
        let (mut doubt, mut came) = (None, None);
        let mut around_from = usize::MAX;
        while at.t() != to {
            let left = (to - at.t()).abs();
            h = h.min(left);
            // Before the drive is followed in ever smaller steps: it may be about to turn back.
            if h < left && h <= (whole * COARSE).max(2.0 * FINE) && around_from != out.len() {
                match self.around(&at, (dir, to), ranged, came) {
                    Around::On(p, d) => {
                        h = (p.b.t() - at.t()).abs();
                        came = Some((p.by, d));
                        at = p.b.clone();
                        out.push(*p);
                        continue;
                    }
                    Around::Ends(stop) => return (out, Some(stop)),
                    Around::Unknown => around_from = out.len(),
                }
            }
            let end = if h >= left { to } else { at.t() + dir * h };
            if self.solved >= self.work {
                let why = Fail::Unsure(Why::OutOfWork);
                return (out, Some(self.stop(why, None, (at.t(), end), &at.z)));
            }
            let fail = match self.step(&at, t, end, ranged) {
                Ok(p) => {
                    at = p.b.clone();
                    h *= (0.8 / p.load.max(1e-9)).clamp(0.5, 4.0);
                    out.push(p);
                    (doubt, came) = (None, None);
                    continue;
                }
                Err(f) => f,
            };
            match fail {
                Fail::Shown(_) => shown = Some(self.stop(fail, None, (at.t(), end), &at.z)),
                Fail::Unsure(why) => doubt = Some(why),
                Fail::TooLong => {}
            }
            if h <= FINE {
                let last = || self.stop(fail, doubt, (at.t(), end), &at.z);
                let after = at.t();
                let shown = shown.map(|s| Stop { after, ..s });
                return (out, Some(shown.unwrap_or_else(last)));
            }
            h = (h / 2.0).max(FINE.min(h));
        }
        (out, None)
    }

    /// The way on from `at` where the drive does not number the poses. `came`: the coordinate that
    /// did so far, and its step with its sense. Without it both sides of `at` are looked at: the
    /// drive goes on to at most one of them, or `at` is where it turns. `way`: the sense of the drive
    /// and where it is to go.
    fn around(
        &mut self,
        at: &Station,
        way: (f64, f64),
        ranged: bool,
        came: Option<(usize, f64)>,
    ) -> Around {
        let (by, sides) = match came {
            // Long enough to get over a turning point that is near.
            Some((by, d)) => (by, vec![d.signum() * (2.0 * d.abs()).max(0.01)]),
            None => match proof::direction(&self.machine, &at.z, None) {
                Some((_, by)) if by < self.machine.size() => (by, vec![0.1, -0.1]),
                _ => return Around::Unknown,
            },
        };
        let (mut on, mut ahead, mut barred) = (Vec::new(), 0.0_f64, None);
        for d in sides {
            match self.side(at, (by, d), way, ranged) {
                Side::Ahead(p, d) => on.push((p, d)),
                Side::Behind(most) => ahead = ahead.max(most),
                Side::Barred(why, most) => {
                    ahead = ahead.max(most);
                    barred = Some(why);
                }
                Side::Unknown => return Around::Unknown,
            }
        }
        let ends = |why, ahead: f64| {
            Around::Ends(Stop {
                why,
                shown: true,
                after: at.t(),
                before: at.t() + way.0 * ahead,
            })
        };
        match (on.pop(), on.is_empty()) {
            (Some((p, d)), true) => Around::On(p, d),
            (Some(_), false) => ends(Why::TwoWays, 0.0),
            (None, _) => ends(barred.unwrap_or(Why::TurnsBack), ahead),
        }
    }

    fn side(
        &mut self,
        at: &Station,
        (by, mut d): (usize, f64),
        (dir, to): (f64, f64),
        ranged: bool,
    ) -> Side {
        let t = self.machine.size();
        while d.abs() > 1e-9 && self.solved < self.work {
            match self.step(at, by, at.z[by] + d, ranged) {
                Ok(p) => {
                    let gain = p.gain(dir);
                    let rate = p.rate(t);
                    let (back, on) = if dir > 0.0 {
                        (-rate.low(), rate.high())
                    } else {
                        (rate.high(), -rate.low())
                    };
                    let short = (to - p.b.t()) * dir > 0.0;
                    if short && gain.low() > 0.0 && back <= HITCH.min(gain.low()) {
                        return Side::Ahead(Box::new(p), d);
                    }
                    if gain.high() < 0.0 && on <= 10.0 * FINE {
                        return Side::Behind(up(on.max(0.0) + p.a.play[t] + p.b.play[t]));
                    }
                }
                Err(Fail::Shown(why)) if d.abs() <= FINE => {
                    // Over so short a piece the drive keeps its rate; twice that is on the safe side.
                    let rate = proof::direction(&self.machine, &at.z, Some(by));
                    let most = rate.map_or(0.0, |(v, _)| 2.0 * (v[t] * d).abs());
                    return Side::Barred(why, up(most + FINE));
                }
                Err(_) => {}
            }
            d /= 2.0;
        }
        Side::Unknown
    }
}
