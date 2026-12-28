//! How far the play of its guide lets a `rail`'s carriage move and turn across its way.
//!
//! A box of places round the one it is drawn at: up to `play` mm to the side, turned by up to `turn`
//! either way. Where no place on the edge of that box is free, all along the way, what starts in the
//! box stays in it: it cannot get out but through the edge. So the guide holds the carriage over that
//! way, and a stop holds it where it is in the way at every place of the box ([`super::everywhere`]).
//! The guide stands beside the stop there, so a box that is larger than the play itself takes nothing
//! from a stop.
//!
//! The edge is shut where one section of either body meets all that passes it of the other
//! ([`Pair::all_along`]): that holds at every place of the way, not only at some.
//!
//! A carriage that tilts along its way is not judged.

use super::plan_view::Arc;
use super::wall::{Pair, Place, Proof, MAX_WORK};
use std::f64::consts::PI;

/// The smallest play (mm) tried, and how much larger the next one is.
const PLAY_MM: f64 = 0.1;
const LARGER: f64 = 1.5;
/// The turns tried (degrees).
const TURNS: [f64; 7] = [0.5, 1.0, 2.0, 4.0, 8.0, 16.0, 32.0];
/// How short (mm) a piece of the way may be that is looked at by itself.
const PIECE_MM: f64 = 0.02;

/// How long a box is looked at: in how many pieces the way at most, how much for one side of it and
/// how much in all.
#[derive(Clone, Copy)]
struct Patience {
    pieces: usize,
    side: usize,
    all: usize,
}

/// A box that is shown over the whole way at once comes before one that takes longer.
const QUICK: Patience = Patience {
    pieces: 1,
    side: MAX_WORK / 64,
    all: MAX_WORK / 8,
};
const PATIENT: Patience = Patience {
    pieces: 64,
    side: MAX_WORK / 16,
    all: MAX_WORK / 2,
};

/// How many plays and turns are tried. (What lies beside a large machine's guide by a hand's breadth
/// is read only where a small box is not shown.)
#[derive(Clone, Copy)]
pub(super) struct Size {
    plays: i32,
    turns: usize,
}

/// The sizes to try, one after the other.
pub(super) const SIZES: [Size; 2] = [
    Size { plays: 7, turns: 4 },
    Size {
        plays: 12,
        turns: TURNS.len(),
    },
];

impl Size {
    /// The largest play (mm) and turn (rad) of such a box.
    pub(super) fn most(self) -> (f64, f64) {
        let turn = if self.turns == TURNS.len() {
            PI
        } else {
            TURNS[self.turns - 1].to_radians()
        };
        (PLAY_MM * LARGER.powi(self.plays - 1), turn)
    }
}

/// Pieces of a way (mm), and what each rests on.
pub(super) type Proofs = Vec<((f64, f64), Vec<Proof>)>;

/// A box that the moving body of `pair` does not leave over the first [`Self::over`] mm of its way.
pub(super) struct Kept {
    pair: Pair,
    /// Up to so far to the side (mm), turned by so much either way (rad; `PI`: by any angle).
    pub play: f64,
    pub turn: f64,
    over: f64,
    /// From here on (mm) it is not shown to.
    ends: f64,
    work: usize,
    patience: Patience,
    proofs: Proofs,
}

/// Which boxes are looked for.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(super) enum Sought {
    Any,
    /// One that the body cannot turn round in.
    Bounded,
    /// The one of this play (mm) and turn (rad), over the whole way.
    This(f64, f64),
}

impl Kept {
    /// A box of `size` that lasts over `to` mm, else the one that lasts longest. `None`: not even
    /// where the body stands.
    pub(super) fn find(pair: Pair, to: f64, (size, sought): (Size, Sought)) -> Option<Kept> {
        let mut kept = Kept {
            pair,
            play: 0.0,
            turn: 0.0,
            over: 0.0,
            ends: f64::INFINITY,
            work: 0,
            patience: PATIENT,
            proofs: Vec::new(),
        };
        if let Sought::This(play, turn) = sought {
            (kept.play, kept.turn) = (play, turn);
            return kept.reaches(to).then_some(kept);
        }
        let any = sought == Sought::Any;
        kept.patience = QUICK;
        if kept.look(to, size, any).is_none() {
            kept.patience = PATIENT;
            let (best, proofs) = kept.look(to, size, any)?;
            [kept.play, kept.turn, kept.over, kept.ends] = best;
            kept.proofs = proofs;
        }
        kept.patience = PATIENT;
        Some(kept)
    }

    /// Tries one box after the other. Those numbers of the one that lasts longest, and what it rests
    /// on; with the first one that lasts over `to` it stops. Without patience: that one or none. `any`:
    /// also one it can turn round in.
    fn look(&mut self, to: f64, size: Size, any: bool) -> Option<([f64; 4], Proofs)> {
        let mut turns: Vec<f64> = TURNS[..size.turns].iter().map(|t| t.to_radians()).collect();
        turns.extend(Some(size.most().1).filter(|turn| any && *turn >= PI));
        let here = (0.0, 0.0);
        let mut best: Option<([f64; 4], Proofs)> = None;
        let mut least = 0;
        self.work = 0;
        for n in 0..size.plays {
            self.play = PLAY_MM * LARGER.powi(n);
            if !self.side(here, &[(0.0, 0.0)], true) {
                continue;
            }
            // (A turn that is free in a small box is free in a larger one.)
            while (turns.get(least)).is_some_and(|&turn| !self.ends_at(here, turn)) {
                least += 1;
            }
            // (Farther on the guide may leave it more play or turn than here.)
            for &turn in &turns[least..] {
                if self.work > self.patience.all {
                    return best;
                }
                (self.turn, self.over, self.ends) = (turn, 0.0, f64::INFINITY);
                self.proofs.clear();
                if !self.side(here, &[(-turn, turn)], true) {
                    break;
                }
                if !self.ends_at(here, turn) {
                    continue;
                }
                let lasts = self.reaches(to);
                let this = [self.play, self.turn, self.over, self.ends];
                if lasts {
                    return Some((this, self.proofs.clone()));
                }
                if self.patience.pieces > 1 && best.as_ref().is_none_or(|b| self.over > b.0[2]) {
                    best = Some((this, self.proofs.clone()));
                }
            }
        }
        best
    }

    /// Over how much of its way (mm) it is shown to stay in the box, so far.
    pub(super) fn over(&self) -> f64 {
        self.over
    }

    /// The pieces of its way (mm) it is shown for, each with what that rests on.
    pub(super) fn proofs(&self) -> &Proofs {
        &self.proofs
    }

    /// Whether it stays in the box over the first `s` mm of its way.
    pub(super) fn reaches(&mut self, s: f64) -> bool {
        if s >= self.ends {
            return false;
        }
        let mut left = vec![(self.over, s)];
        let mut pieces = 0;
        while let Some((from, to)) = left.pop() {
            pieces += 1;
            if from >= to || self.shut((from, to)) {
                self.over = self.over.max(to);
                continue;
            }
            let half = self.pair.halfway((from, to));
            let short = half - from < PIECE_MM || to - half < PIECE_MM;
            let Patience {
                pieces: most, all, ..
            } = self.patience;
            if short || pieces >= most || self.work > all {
                self.ends = to;
                return false;
            }
            left.extend([(half, to), (from, half)]);
        }
        true
    }

    /// Whether nothing is seen in its way after `s` mm at some place of the box where it is turned
    /// farther than any turn that is tried.
    pub(super) fn turns_round(&mut self, s: f64) -> bool {
        let far = TURNS[TURNS.len() - 1].to_radians();
        let work = (&mut self.work, self.patience.side);
        let turns = (&[(-far, -far), (far, far)][..], self.play, false);
        matches!(self.pair.all_along((s, s), turns, work), Place::Free(..))
    }

    /// Whether the edge of the box is shut all along `way`.
    fn shut(&mut self, way: (f64, f64)) -> bool {
        let turn = self.turn;
        if !self.ends_at(way, turn) {
            return false;
        }
        let mut proofs = if turn >= PI {
            Vec::new()
        } else {
            self.pair.proofs()
        };
        let shut = self.side(way, &[(-turn, turn)], true);
        if shut {
            proofs.extend(self.pair.proofs());
            self.proofs.push((way, proofs));
        }
        shut
    }

    /// Whether it cannot turn farther than by `turn` either way, all along `way`.
    fn ends_at(&mut self, way: (f64, f64), turn: f64) -> bool {
        turn >= PI || self.side(way, &[(-turn, -turn), (turn, turn)], false)
    }

    /// Whether every place of the box at `turns` is shut all along `way`; `rim`: every one as far to
    /// the side as can be.
    fn side(&mut self, way: (f64, f64), turns: &[Arc], rim: bool) -> bool {
        let work = (&mut self.work, self.patience.side);
        let place = (self.pair).all_along(way, (turns, self.play, rim), work);
        matches!(place, Place::Shut(_))
    }
}

#[cfg(test)]
mod tests {
    use super::super::wall::tests::{pair, random, tube};
    use super::*;

    /// The corners of a box `wide` by `high` from its middle on.
    fn corners(wide: f64, high: f64) -> [[f64; 2]; 4] {
        [[-wide, -high], [wide, -high], [wide, high], [-wide, high]]
    }

    // Value: protects=a carriage never gets out of the box that is said to keep it: a sled on a flat bar,
    // at every place and turn it can be brought to from where it is drawn (corner by corner in the
    // bore), as far as it is on the bar and no farther; fails_when=a side of the box is not looked at (a
    // stop is asked for too little of the play: a false pass), a larger turn than the bar allows is
    // missed, or the box is said to last past the end of the bar; why_new=the play of a rail was not
    // read; seam=none; no_claim=how much larger than the play the box is
    #[test]
    fn a_sled_stays_in_its_box_as_long_as_it_is_on_the_bar() {
        let mut seed = 5u64;
        for _ in 0..60 {
            let wide = random(&mut seed, 3.0, 20.0);
            let high = random(&mut seed, 2.0, 6.0);
            let play = [0, 1].map(|_| random(&mut seed, 0.03, 0.7));
            let long = random(&mut seed, 9.0, 30.0);
            let hole = corners(wide + play[0], high + play[1]);
            let sled = tube(&corners(wide + 5.0, high + 5.0), &hole, (0.0, 5.0));
            let hair = corners(1e-3, 1e-3);
            let bar = tube(&corners(wide, high), &hair, (-1.0, long));
            let size = SIZES[1];
            let (most, any) = size.most();
            let both = pair(vec![sled], vec![bar], most, &[(-any, any)]);
            let what = format!("bar {wide} x {high} play {play:?} long {long}");
            let mut kept = Kept::find(both, 0.5 * long, (size, Sought::Any)).expect(&what);
            assert!(kept.reaches(long - 0.1), "{what}");
            assert!(!kept.reaches(long + 0.1), "{what}");
            // The bar's corners in the frame of the sled moved by `x`, `y` and turned by `a`.
            let fits = |[x, y, a]: [f64; 3]| {
                corners(wide, high).iter().all(|c| {
                    let (s, c0) = a.sin_cos();
                    let p = [c[0] - x, c[1] - y];
                    let q = [p[0] * c0 + p[1] * s, p[1] * c0 - p[0] * s];
                    q[0].abs() <= wide + play[0] && q[1].abs() <= high + play[1]
                })
            };
            for _ in 0..3000 {
                let at = [0.8, 0.8, 0.6].map(|m| random(&mut seed, -m, m));
                // (It gets there straight from where it is drawn.)
                let way = (1..=40).all(|k| fits(at.map(|v| v * f64::from(k) / 40.0)));
                let inside = at[0].hypot(at[1]) <= kept.play && at[2].abs() <= kept.turn;
                assert!(
                    !way || inside,
                    "{what}: {at:?} is out of {} {}",
                    kept.play,
                    kept.turn
                );
            }
        }
    }
}
