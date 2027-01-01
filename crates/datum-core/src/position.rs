//! Where the members of a machine are between two solved positions of its drive: a proof, not a
//! look at samples.
//!
//! The way of the drive is cut into pieces between solved positions, from the pose as drawn to both
//! ends of its range. For each piece it is proven that the loops close all along it, that nothing
//! but the one way the drawn machine takes is near, and how far the coordinates get from a straight
//! line between its ends. Distances and angles follow from that, tighter the shorter the pieces.
//!
//! # What it speaks of
//!
//! *Size.* Lengths, offsets, ranges and travels up to 100,000 mm, turns up to 100 full ones
//! ([`SIZE`]), directions that are unit vectors to 1e-9. Beyond that nothing is said.
//!
//! *Fineness.* What is smaller than [`BAND`] is not spoken of: every bound is given out wider by
//! that. Below it stays, over the whole way, what is argued and not enclosed:
//! - Plain numbers in `measure`. A hundred lengths one behind the other are 1e7 mm, and the dozen
//!   roundings of a distance there are below 1e-7 mm. Those of a turn are below 1e-12 rad, the half
//!   turn cut at the number next to π included. A travel is added up with its roundings.
//! - A drive that starts at a place where it turns back may be drawn just short of it, and has to
//!   give way first: once, by at most the band.
//!
//! Not counted, at misfits and sizes no machine is made with: of several connectors that hold the
//! same two parts one is asked whether it closes, and the others are where it puts them; loops that leave gaps between them as
//! drawn (up to what counts as closed, 0.001 mm) may share them otherwise than the first pose here
//! does, so a joint drawn that near its stop may be called past it; and a travel at the end of a
//! lever some hundred thousand times as long as the crank that turns it (80 m on 0.1 mm) may be off
//! by more than the band.
//!
//! What could be more is counted: a free pivot with next to no arm (up to 1e-9 mm per rad, over all
//! it can turn), axes that nearly coincide (`chain::Machine::slip`), and in a travel, which follows
//! the poses with `F_S = 0`, how far beside them a pose stands that shares the gaps
//! (`Way::beside`).
//!
//! # The argument
//!
//! *Assumed.* The joints are ideal, their frames are the ones the source gives (made true turns:
//! `number::Rigid::of`), the connectors that hold two parts by themselves (`holds`) hold them as drawn, and the drive
//! is moved, the other drives held, all else follows. Numbers carry a radius that holds every
//! rounding (`number`), so an inequality that is computed is one that holds. What the connectors
//! that are no joints leave open (`holds`) may stand anywhere: it is let into the bounds where it
//! moves nothing, and ends the proof where it moves something or is in a loop. The turn of a pin
//! that only spins in place does not count for what stands on its joints.
//!
//! *Equations.* `z` are the coordinates of all joints in the loops that hang together with the
//! drives by shared joints (what moves elsewhere binds none of them), `t` the way's own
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
//! 4. The rows not in `S` are not assumed: each is bounded by its value at the ends and half its
//!    rate. That is `(J_i − λ·J_S)·z'` for any numbers `λ`, picked so that little is left. In each loop the length of the three shifts and that of the three turns have to
//!    stay within what datum calls closed (`E0776`). What all of them show together is let into `g`,
//!    so the poses that share the gaps among all rows, as the solver's do, are held too. A turn gap
//!    is the sine of the turn, nothing at 180°: at the first position it is checked that no loop is
//!    turned by a quarter turn, and none gets there without a gap.
//! 5. At `b` the same with `p(1)` alone gives how near the solved position is to the true one. That
//!    small box has to be inside `B` of the next piece. So the way is one from the drawing on, also
//!    where the next piece uses other rows or another `by`: with another `by` the box is not on one
//!    slice, and the next piece is proven that much longer at its ends.
//!
//! *The first position* is the only one in a box that holds the pose as drawn (`proof::start`).
//!
//! *Ranges* bind every undriven joint from the drawing on (`proof::in_range`), read in the turn the
//! joint is in, as datum reads them; a pivot with room for a full turn has none. So a machine drawn
//! with such a joint past its range goes nowhere.
//!
//! *Ends.* Shown are:
//! - a loop is open at `b` for every pose near the way: with all gaps that count as closed let into
//!   `g`, 2. still holds, and a gap is more than that over the whole box (twice that where a driven joint
//!   closes the loop: what is off along its way and across it counts one by one there);
//! - a joint is past its range there with the whole box;
//! - the drive turns back: numbered by another coordinate the way goes on, and on both sides, or on
//!   the only one a range or a loop does not bar at once, `t` is behind again at the end of a piece.
//!   So pushing the drive on ends in between, no farther on than `t` gets on that piece.
//!
//! Where both sides lead on, the machine stands where the drive turns, or nearly so. Where no `by`
//! works two ways may meet. There the proof ends undecided.

mod chain;
mod holds;
mod judge;
mod measure;
mod number;
pub(crate) use number::trig_at;
mod proof;
#[cfg(test)]
pub(crate) mod tests;

use crate::assembly::{AssemblyGraph, Transform};
use crate::ir::Design;
use chain::{Drive, Machine};
use number::Num;
use proof::{Fail, Piece, Station};

pub use judge::{judge, wrong_places};
pub use measure::{Bound, Extent, Travel};

/// The largest length, offset, range and travel (mm) and turn (rad, 100 full ones) spoken of.
pub const SIZE: (f64, f64) = (1e5, 200.0 * std::f64::consts::PI);
/// What is smaller (mm, rad) is not spoken of: every bound that is given out is wider by this.
pub const BAND: (f64, f64) = (1e-5, 1e-6);

/// A frame on a member of the assembly.
#[derive(Clone, Copy, Debug)]
pub struct Place {
    pub member: usize,
    pub frame: Transform,
}

/// What a requirement about the place of a part comes to in the assembly where it is worst (mm and
/// rad; joints count from the pose as drawn).
#[derive(Clone, Debug, PartialEq)]
pub struct Found {
    pub op: crate::ir::CompareOp,
    /// Which `emit` of the program it is. `None`: no emitted assembly holds the places.
    pub emit: Option<usize>,
    /// Of what was solved, the value that is worst for the limit.
    pub value: Option<f64>,
    /// No position that counts is worse than this. `None`: that is not shown.
    pub bound: Option<f64>,
    /// Where the drives stand: as stated, else where the value is.
    pub at: Vec<(usize, f64)>,
    /// The drive whose whole travel counts, from where to where.
    pub over: Option<(usize, (f64, f64))>,
}

/// Why the proof ends.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Why {
    /// The loop this connector closes is open there, or may be.
    Open(usize),
    /// The linkage is stretched out or folded up: the drive cannot go on. Shown.
    TurnsBack,
    /// This joint is past its range there, or may be.
    PastRange(usize),
    /// The machine stands where the drive turns back, or nearly so: it may go on two ways.
    TwoWays,
    /// Two ways may meet here, or come too close to be told apart.
    Close,
    /// Nothing decides where this joint stands: it can move with the drives held.
    Loose(usize),
    /// Nothing decides how this connector lets its two parts stand to each other: how far a printed
    /// screw or a part on a single bolt is turned.
    Unheld(usize),
    /// A joint without a straight or round way of its own (`rail_along`, `flexure_joint`), or a
    /// drive that is none.
    Untreated(usize),
    /// The two members are not connected.
    Apart,
    /// A frame that is no place and direction, or a line that is no unit vector.
    NoFrame,
    /// A length or a turn above [`SIZE`].
    Beyond,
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
    /// The pose at the end of the range that is nearer to the drawing (0 where it holds that).
    from: Option<Station>,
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
    /// each of `held` standing at its value. Every loop that shares a joint
    /// with a drive, or with such a loop, has to close and every joint in them that is not driven to be
    /// in its range all the way, from the drawing on. At most `work`
    /// positions are solved, those the measuring adds included.
    ///
    /// `Err`: the pose the way starts from is not reached, with several drives on the one way to it
    /// that is looked at (all go there evenly). Its places are parts of the way there;
    /// where a joint is past its range as drawn, that is the drawing.
    pub fn prove(
        design: &'a Design,
        graph: &AssemblyGraph,
        (drive, (lo, hi)): (usize, (f64, f64)),
        held: &[(usize, f64)],
        work: usize,
    ) -> Result<Way<'a>, Stop> {
        // A drive that is to stand at one place goes there along with the others.
        let along = lo == hi && !held.is_empty();
        let own = if along { lo } else { 0.0 };
        let far = held.iter().fold(own.abs(), |m, h| m.max(h.1.abs()));
        let mut drives = vec![Drive {
            joint: drive,
            from: 0.0,
            // Else it stands still while they do; where there are none its way begins.
            per: if far > 0.0 { own / far } else { 1.0 },
        }];
        drives.extend(held.iter().map(|&(joint, to)| Drive {
            joint,
            from: 0.0,
            per: if far > 0.0 { to / far } else { 0.0 },
        }));
        let no = |why| Stop {
            why,
            shown: false,
            after: 0.0,
            before: 0.0,
        };
        let machine = Machine::new(design, graph, drives).map_err(no)?;
        let mut stands = held.iter().copied().chain([(drive, lo), (drive, hi)]);
        if !stands.all(|(j, x)| machine.fits(j, x)) {
            return Err(no(Why::Beyond));
        }
        let mut way = Way {
            machine,
            pieces: Vec::new(),
            from: None,
            low: None,
            high: None,
            solved: 0,
            work,
        };
        let mut at = way.start()?;
        if let Some(joint) = proof::past(&way.machine, &at) {
            return Err(Stop {
                shown: true,
                ..no(Why::PastRange(joint))
            });
        }
        if far > 0.0 {
            let (pieces, stop) = way.follow(at.clone(), far);
            if let Some(s) = stop {
                return Err(Stop {
                    after: s.after / far,
                    before: s.before / far,
                    ..s
                });
            }
            at = pieces.last().map_or(at, |p| p.b.clone());
            if let Some(t) = at.z.last_mut() {
                *t = own;
            }
        }
        for d in &mut way.machine.drives {
            let to = held.iter().find(|h| h.0 == d.joint);
            (d.from, d.per) = to.map_or((0.0, 1.0), |h| (h.1, 0.0));
        }
        let from = 0.0_f64.clamp(lo, hi.max(lo));
        let (pieces, stop) = way.follow(at.clone(), from);
        if let Some(s) = stop {
            return Err(s);
        }
        at = pieces.last().map_or(at, |p| p.b.clone());
        way.from = Some(at.clone());
        let (down, low) = way.follow(at.clone(), lo);
        let (up, high) = way.follow(at, hi);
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
        let from = self.from.as_ref()?;
        let (first, last) = (self.pieces.first(), self.pieces.last());
        Some((
            first.map_or(from, |p| &p.a).t(),
            last.map_or(from, |p| &p.b).t(),
        ))
    }

    /// Whether one more position may be solved.
    fn pay(&mut self) -> bool {
        let more = self.solved < self.work;
        self.solved += usize::from(more);
        more
    }

    /// The pose as drawn, numbered by the drive or, where that does not decide it, by another
    /// coordinate.
    fn start(&mut self) -> Result<Station, Stop> {
        let drawn = vec![0.0; self.machine.size() + 1];
        let mut last = Fail::Unsure(Why::OutOfWork);
        for by in [Some(self.machine.size()), None] {
            if !self.pay() {
                break;
            }
            match proof::start(&self.machine, &drawn, by) {
                Ok(at) => return Ok(at),
                Err(fail) => last = fail,
            }
            if matches!(last, Fail::Shown(..)) {
                break;
            }
        }
        Err(self.stop(last, None, (0.0, 0.0), &drawn))
    }

    fn step(&self, at: &Station, by: usize, to: f64) -> Result<Piece, Fail> {
        let m = &self.machine;
        let (slope, _) = proof::direction(m, &at.z, Some(by)).ok_or(Fail::TooLong)?;
        let far = to - at.z[by];
        let mut z: Vec<f64> = at.z.iter().zip(&slope).map(|(z, s)| z + s * far).collect();
        z[by] = to;
        let (z, _) = proof::newton(m, z, Some(by)).ok_or(Fail::TooLong)?;
        if !m.within(&z) {
            return Err(Fail::Unsure(Why::Beyond));
        }
        let p = proof::piece(m, at, z, by)?;
        proof::in_range(m, &p).map(|()| p)
    }

    /// The end of the proof at a pose `z` with the last failure and what was in doubt before.
    fn stop(&self, f: Fail, doubt: Option<Why>, (after, end): (f64, f64), z: &[f64]) -> Stop {
        let (why, shown) = match (f, doubt) {
            (Fail::Shown(why, _), _) => (why, true),
            (Fail::Unsure(why), _) | (Fail::TooLong, Some(why)) => (why, false),
            (Fail::TooLong, None) => match proof::loose(&self.machine, z) {
                Some(joint) => (Why::Loose(joint), false),
                None => (Why::Close, false),
            },
        };
        let on = if end == after {
            0.0
        } else {
            (end - after).signum()
        };
        Stop {
            why,
            shown,
            after,
            before: end + on * self.band(),
        }
    }

    /// [`BAND`] for the drive.
    fn band(&self) -> f64 {
        let moved = self.machine.drives.iter().find(|d| d.per != 0.0);
        match moved.is_some_and(|d| self.machine.turns(d.joint)) {
            true => BAND.1,
            false => BAND.0,
        }
    }

    /// The pieces from `at` to where the drive stands at `to`, or as far as the proof goes.
    fn follow(&mut self, mut at: Station, to: f64) -> (Vec<Piece>, Option<Stop>) {
        let t = self.machine.size();
        let whole = (to - at.t()).abs();
        let dir = (to - at.t()).signum();
        let mut out: Vec<Piece> = Vec::new();
        // Never below `FINE` but for the last step: every step moves the drive.
        let mut h = if t == 0 { whole } else { whole / 8.0 }.max(FINE);
        // What is shown of a pose farther on stays so when the way there is cut finer.
        let mut shown: Option<Stop> = None;
        let (mut doubt, mut came) = (None, None);
        let mut around_from = usize::MAX;
        while at.t() != to {
            let left = (to - at.t()).abs();
            h = h.min(left);
            // Before the drive is followed in ever smaller steps: it may be about to turn back.
            let small = h < left && h <= (whole * COARSE).max(2.0 * FINE);
            if small && shown.is_none() && around_from != out.len() {
                match self.around(&at, (dir, to), came, out.is_empty()) {
                    Around::On(p, d) => {
                        h = (p.b.t() - at.t()).abs().max(FINE);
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
            let found = if self.pay() {
                self.step(&at, t, end)
            } else {
                Err(Fail::Unsure(Why::OutOfWork))
            };
            let fail = match found {
                Ok(p) => {
                    at = p.b.clone();
                    let longer = (0.8 / p.load.max(1e-9)).clamp(0.5, 4.0);
                    h = (h * if shown.is_some() { 0.5 } else { longer }).max(FINE);
                    out.push(p);
                    (doubt, came) = (None, None);
                    continue;
                }
                Err(f) => f,
            };
            match fail {
                Fail::Shown(..) => shown = Some(self.stop(fail, None, (at.t(), end), &at.z)),
                Fail::Unsure(why) => doubt = Some(why),
                Fail::TooLong => {}
            }
            if h <= FINE || fail == Fail::Unsure(Why::OutOfWork) {
                let after = at.t();
                let shown = shown.map(|s| Stop { after, ..s });
                let last = || self.stop(fail, doubt, (after, end), &at.z);
                return (out, Some(shown.unwrap_or_else(last)));
            }
            h = (h / 2.0).max(FINE);
        }
        (out, None)
    }

    /// The way on from `at` where the drive does not number the poses. `came`: the coordinate that
    /// did so far, and its step with its sense. Without it both sides of `at` are looked at: the
    /// drive goes on to at most one of them, or `at` is where it turns. `way`: the sense of the drive
    /// and where it is to go. `first`: `at` is where the drive starts from.
    fn around(
        &mut self,
        at: &Station,
        way: (f64, f64),
        came: Option<(usize, f64)>,
        first: bool,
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
            match self.side(at, (by, d), way, first) {
                Side::Ahead(p, d) => on.push((p, d)),
                Side::Behind(most) => ahead = ahead.max(most),
                Side::Barred(why, most) => {
                    ahead = ahead.max(most);
                    barred = Some(why);
                }
                Side::Unknown => return Around::Unknown,
            }
        }
        let ends = |why, shown| {
            Around::Ends(Stop {
                why,
                shown,
                after: at.t(),
                before: at.t() + way.0 * (ahead + self.band()),
            })
        };
        match (on.pop(), on.is_empty()) {
            (Some((p, d)), true) => Around::On(p, d),
            // One of them may have to go back a little first, which would make it none.
            (Some(_), false) => ends(Why::TwoWays, false),
            (None, _) => ends(barred.unwrap_or(Why::TurnsBack), true),
        }
    }

    fn side(
        &mut self,
        at: &Station,
        (by, mut d): (usize, f64),
        (dir, to): (f64, f64),
        first: bool,
    ) -> Side {
        // Counted in the sense of the drive.
        let sense = |(lo, hi): (f64, f64)| if dir > 0.0 { (lo, hi) } else { (-hi, -lo) };
        let of = |n: Num| sense((n.low(), n.high()));
        // From where it starts the drive may fall back by what is not spoken of: it may be drawn
        // that far before the place where it turns.
        let slack = if first { self.band() } else { 0.0 };
        while d.abs() > 1e-9 && self.pay() {
            match self.step(at, by, at.z[by] + d) {
                Ok(p) => {
                    let gain = of(p.gain());
                    let (least, on) = of(p.rate(self.machine.size()));
                    let short = (to - p.b.t()) * dir > 0.0;
                    if short && gain.0 > 0.0 && -least <= slack.min(gain.0) {
                        return Side::Ahead(Box::new(p), d);
                    }
                    if gain.1 < 0.0 && on <= 10.0 * FINE {
                        return Side::Behind(sense(p.gained()).1);
                    }
                }
                Err(Fail::Shown(why, gain)) if d.abs() <= FINE => {
                    return Side::Barred(why, sense(gain).1);
                }
                Err(_) => {}
            }
            d /= 2.0;
        }
        Side::Unknown
    }
}
