//! Whether what stands on a guide can leave it: one room of places, asked of two finished rigid bodies.
//!
//! **The room** lies round the place the claimant is drawn at: up to `play` mm to the side, turned by so
//! much either way, and along its way from the stop behind it to the stop before it. **Its edge** is
//! every place just so far to the side, both ends of the turn where the room bounds it, and at both
//! stops the whole room. Where the bodies share material at every place of the edge, what starts in the room stays in
//! it, however it moves: it cannot get out but through the edge. The room is a cage.
//!
//! It is measured, and never smaller than the play: a larger one takes nothing from a stop, for the
//! guide stands beside the stop there and is in the way, too. So the first one is taken that is quick to show, and
//! a smaller one is looked for where it matters: whether the claimant is still on its guide ([`Held::Beside`]),
//! and whether a stop catches it by little. Where one size does not last all along
//! the way (a pin gets thinner), the way is cut: from there on the room has another size, and what lies in only
//! one of the two is shut there as well.
//!
//! What the edge rests on is read from meshes ([`super::wall`]) and held against exact rays at the end.
//!
//! Not judged: a part that tilts along its way. Not found: a room between two of the sizes that are tried, which
//! the walls of a thin housing may ask for. That is undecided, never held.

use super::body::Body;
use super::plan_view::{self, Arc, Extent, Solid};
use super::wall::{Between, Bore, Pair, Place, Proof, Slid, CLOSE_MM, MAX_WORK, PLACE_WORK};
use super::{merge_spans, project, spans_of};
use crate::assembly::Transform;
use crate::collide::MeshInstance;
use crate::geom::{GeometryBackend, Handle};
use std::cmp::Ordering;
use std::collections::{BTreeMap, BTreeSet};
use std::f64::consts::{PI, TAU};
use std::rc::Rc;

use super::slid::Room;
use super::slide_off::Scene;

/// The smallest play (mm) tried, and how much larger the next one is.
const PLAY_MM: f64 = 0.1;
const LARGER: f64 = 1.5;
/// The turns tried (degrees).
const TURNS: [f64; 7] = [0.5, 1.0, 2.0, 4.0, 8.0, 16.0, 32.0];
/// How short (mm) a piece of the way may be that is looked at by itself.
const PIECE_MM: f64 = 0.02;
/// How often the way is cut where one size does not last, and how far (mm) before the end of that.
const CUTS: usize = 6;
const CUT_MM: f64 = 1.0;
/// How many of the smallest rooms are tried to be cut: the very smallest is the hardest to show.
const BEGINNINGS: usize = 2;
/// How much farther (mm) than the radius of a pin and its bore material is part of that pin.
const PIN_MM: f64 = 0.5;
/// How far (mm) before the first sampled hit the stop may begin.
const BEFORE_MM: f64 = 0.5;
/// How many stops are asked by themselves, at how many places, and how long at each.
const QUICK_STOPS: usize = 6;
const QUICK_PLACES: usize = 4;
const QUICK_WORK: usize = PLACE_WORK / 4;
/// In how many directions to the side nothing may be in the way ([`Cage::open_side`]).
const SIDES: usize = 32;
/// How many steps a unit of a direction has: what is less comes from the way a locator is turned.
const STEPS: f64 = 1e12;
/// How near (mm) to a level the end of a stretch of material is on it.
const NEAR_MM: f64 = 0.02;
/// Where (mm) beside a point it is asked for with a ray.
const BESIDE_MM: [[f64; 2]; 2] = [[0.0, 0.0], [3e-3, 2e-3]];

/// How long a room is looked for: in how many pieces the way at most, how much for one side of it and
/// how much in all.
#[derive(Clone, Copy)]
struct Patience {
    pieces: usize,
    side: usize,
    all: usize,
}

/// The smallest room that is shut is the hardest one to show: one that is a little larger and quick to show over the
/// whole way at once comes before it.
const LADDER: [Patience; 2] = [QUICK, PATIENT];
const QUICK: Patience = Patience {
    pieces: 1,
    side: MAX_WORK / 100,
    all: MAX_WORK / 8,
};
const PATIENT: Patience = Patience {
    pieces: 64,
    side: MAX_WORK / 8,
    all: MAX_WORK / 2,
};

/// The most that is looked at for both ways of one carriage, however its guide is read.
pub(super) const LEFT: usize = 3 * MAX_WORK;
/// And only to tell how far its guide lets one turn that is held at any angle.
const TELLING: usize = MAX_WORK / 4;

/// For a room that is cut where one size does not last, quickly first.
const CUTTING: [Patience; 2] = [
    Patience {
        side: MAX_WORK / 256,
        ..PATIENT
    },
    PATIENT,
];

/// Which plays and how many turns are tried. (What lies beside a large machine's guide by a hand's breadth
/// is read only where a small room is not shown.)
#[derive(Clone, Copy)]
struct Size {
    plays: (i32, i32),
    turns: usize,
}

/// The sizes to try, one after the other.
const SIZES: [Size; 3] = [
    Size {
        plays: (0, 7),
        turns: 4,
    },
    Size {
        plays: (0, 12),
        turns: TURNS.len(),
    },
    Size {
        plays: (12, 16),
        turns: TURNS.len(),
    },
];

impl Size {
    /// The largest play (mm) of such a room.
    fn most(self) -> f64 {
        play(self.plays.1 - 1)
    }
}

/// How wide (mm) the smaller one of two parts is across the `z` axis of `frame`.
fn wide(source: &Source<impl GeometryBackend>, frame: &Transform, parts: (usize, usize)) -> f64 {
    let home = frame.inverse();
    let wide = [parts.0, parts.1].into_iter().filter_map(|m| {
        let b = source.scene.bboxes.get(m).copied().flatten()?;
        Some(Extent::of(&b, &home).plan.wide())
    });
    wide.fold(f64::INFINITY, f64::min)
}

/// [`CLOSE_MM`] for a part `wide` mm wide: no more than a third of that.
fn close_to(wide: f64) -> [f64; 2] {
    CLOSE_MM.map(|close| close.min(wide / 3.0))
}

/// The walls that are the guide of a part `wide` mm wide where it is drawn. `all_round`: only if they leave it open to no
/// side.
fn guide_of(pair: &Pair, wide: f64, all_round: bool) -> Option<Between> {
    let [close, most] = close_to(wide);
    pair.stands_between((0.0, [0.0; 2]), (close / 16.0, 2.0 * most), all_round)
}

/// Whether the `carriage` is by a wall of its guide after `at` mm of its way along `d`, straight on: as close as where it is
/// drawn, or as good as that.
pub(super) fn is_by_its_guide(
    source: &mut Source<impl GeometryBackend>,
    (own, theirs): (&[usize], &[usize]),
    (parts, frame, d): ((usize, usize), &Transform, [f64; 3]),
    at: f64,
) -> bool {
    let up = frame.z_axis();
    let along: f64 = (0..3).map(|i| up[i] * d[i]).sum();
    let slid = Slid {
        up: if along > 0.0 { 1.0 } else { -1.0 },
        far: at,
        back: 0.0,
        play: 2.0 * CLOSE_MM[1],
        turns: &[(0.0, 0.0)],
    };
    let pair = read(source, frame, (own, theirs), slid);
    let wide = wide(source, frame, parts);
    let walls = guide_of(&pair, wide, false);
    walls.is_some_and(|walls| pair.is_by_a_wall(at, (&walls, close_to(wide)[0])))
}

/// Whether all round a room of so much `play` (mm) there are walls that are so `close` (mm): the one that is tried next
/// is the first that shows them.
fn is_near(play: f64, close: f64) -> bool {
    plays()
        .find(|p| *p >= close)
        .is_none_or(|first| play <= first)
}

/// The place (mm) of a way just before it runs into something after `at`: there it needs its guide.
fn before(at: f64) -> (f64, f64) {
    let place = (at - BEFORE_MM).max(0.0);
    (place, place)
}

/// All plays (mm) that are tried.
fn plays() -> impl Iterator<Item = f64> {
    (0..SIZES[SIZES.len() - 1].plays.1).map(play)
}

/// The `n`th play (mm) that is tried.
fn play(n: i32) -> f64 {
    PLAY_MM * LARGER.powi(n)
}

/// The parts of a machine read in the frame of one guide: every claim on it asks for the same ones.
#[derive(Default)]
pub(super) struct Seen {
    frame: Option<Transform>,
    parts: BTreeMap<usize, Option<Rc<Solid>>>,
}

impl Seen {
    /// Whether every one of `members` that was asked for could be read.
    pub(super) fn knows<'m>(&self, mut members: impl Iterator<Item = &'m usize>) -> bool {
        members.all(|m| !matches!(self.parts.get(m), Some(None)))
    }
}

/// Where the parts of a machine are read from.
pub(super) struct Source<'a, 'b, B> {
    pub scene: &'a Scene<'b>,
    pub backend: &'a mut B,
    pub seen: &'a mut Seen,
}

/// What stands on a guide.
#[derive(Clone, Copy)]
pub(super) struct Carriage<'a> {
    /// The connector's part that slides, and the other one.
    pub parts: (usize, usize),
    /// Everything that slides with it, and everything fixed to the other one.
    pub bodies: (&'a [usize], &'a [usize]),
    /// The unit direction it slides in.
    pub d: [f64; 3],
    /// What is in its way along `d`, and the other way. `None`: that way is not asked.
    pub ways: [Option<Stops<'a>>; 2],
}

/// What is in the way of a carriage.
#[derive(Clone, Copy, Debug)]
pub(super) struct Stops<'a> {
    /// The first to be named first. None: only the room is asked, up to `from`.
    pub parts: &'a [usize],
    /// Where it runs into something as it is drawn, and how far it slides at most (mm).
    pub from: f64,
    pub to: f64,
}

/// How a guide is read.
#[derive(Clone, Copy)]
pub(super) struct Guide<'a> {
    /// The parts of either body that count as guide.
    pub parts: (&'a [usize], &'a [usize]),
    /// The frame about whose `z` axis it turns; else the middle of where those parts lie close to each other.
    pub about: Option<Transform>,
    /// The angles the machine leaves it there (rad, its own, about that frame's `+Z`).
    pub turns: &'a [Arc],
    /// Whether the guide may bound the turn itself, by less than those.
    pub measured: bool,
    pub by: By,
}

/// What a claimant is on, and what is read for it.
#[derive(Clone, Copy, Debug)]
pub(super) enum By {
    /// A pin in its bore, and nothing else.
    Pin(Bore),
    /// The same joint (its frame), with all that lies beside its pin and bore.
    BesidePin(Bore, Transform),
    /// Whatever lies close to it all round.
    Near,
    /// The same, but it may be open to a side.
    Pocket,
}

/// Where a part gets out of a room, or may.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(super) enum Gap {
    /// Moved to the side by so much (mm, in the world), and turned by some angle (rad).
    Aside([f64; 3], f64),
    /// Turned by some angle (rad).
    Turned(f64),
    /// Neither a wall nor a way past was shown.
    Open,
}

/// What holds a carriage one way.
#[derive(Clone, Debug, PartialEq)]
pub(super) enum Held {
    /// These parts, after so much (mm), wherever its guide lets it be: it stays in that [`Room`], for which
    /// it takes all of the last ones, and is on its guide wherever it gets in it ([`Walls::is_on_its_guide`]).
    By(Vec<usize>, f64, Room, Vec<usize>),
    /// The same, but it is not shown to be on its guide everywhere in that room.
    Beside(Vec<usize>, f64, Room, Vec<usize>),
    /// The same, but no one room holds it both ways: it may go back, and come on elsewhere.
    Apart(Vec<usize>, f64),
    /// It may pass them there: how.
    Passes(Gap),
    /// Its guide holds it over so much of its way (mm) only, and what it meets lies past that.
    Ends(f64),
    /// Its guide holds it to the side, but is seen to leave it free to turn, and turned it may pass.
    Turns,
    /// Nothing is shown to hold it to the side; moved in this direction (a unit vector of the world), where it
    /// stands, nothing of its guide is seen in its way.
    Unknown(Option<[f64; 3]>),
}

impl Carriage<'_> {
    /// Whether it is held every way that is asked.
    pub(super) fn is_held(&self, held: &[Held; 2]) -> bool {
        let mut ways = self.ways.iter().zip(held);
        ways.all(|(asked, held)| asked.is_none() || held.is_held())
    }
}

impl Held {
    /// Whether it is, on its guide.
    pub(super) fn is_held(&self) -> bool {
        matches!(self, Held::By(..))
    }

    /// How much is shown: 2 on its guide, 1 in the machine.
    fn shown(&self) -> u8 {
        match self {
            Held::By(..) => 2,
            Held::Beside(..) => 1,
            _ => 0,
        }
    }
}

/// One size of a room over the whole way, and how far it is shown.
#[derive(Clone, Debug)]
struct Tried {
    /// How far (rad) it turns either way; `None`: by any of the given turns.
    turn: Option<f64>,
    ways: [Shown; 2],
}

/// How far the edge to the side is shut one way.
#[derive(Clone, Debug)]
struct Shown {
    /// The plays (mm) of the room, each with where on the way (mm) it ends; the last one ends where nothing more
    /// is shown so far.
    plays: Vec<(f64, f64)>,
    /// From here on (mm) the last one is not shown to be shut.
    ends: f64,
    /// What every piece of the way rests on, and where it begins.
    proofs: Vec<(f64, Vec<Proof>)>,
}

impl Shown {
    fn new(play: f64) -> Shown {
        Shown {
            plays: vec![(play, 0.0)],
            ends: f64::INFINITY,
            proofs: Vec::new(),
        }
    }

    fn last(&self) -> (f64, f64) {
        self.plays.last().copied().unwrap_or((0.0, 0.0))
    }

    /// The play at `s`, and the most up to there.
    fn play(&self, s: f64) -> f64 {
        let at = self.plays.iter().find(|p| s <= p.1);
        at.copied().unwrap_or(self.last()).0
    }

    fn most(&self, s: f64) -> f64 {
        let to = self.plays.partition_point(|p| p.1 < s);
        let there = self.plays.iter().take(to + 1);
        there.map(|p| p.0).fold(0.0, f64::max)
    }
}

/// The search for a room that lasts over the ways asked for.
struct Cage<'a> {
    pair: Pair,
    /// Along the frame's `+Z` (1) or against it (-1) the first way goes.
    up: f64,
    given: &'a [Arc],
    /// How far each way has to be shown (mm).
    goal: [Option<f64>; 2],
    now: Tried,
    patience: Patience,
    /// How much this search has looked at so far, and how much all of them may from here on.
    work: usize,
    left: usize,
    /// The smallest play (mm) that was shown to be shut where the claimant stands.
    least: f64,
    /// The rooms (way, play and turn, their bits) that are open at the end of their way.
    open: BTreeSet<(usize, u64, Option<u64>)>,
    /// The first room that lasts over both ways, and over each by itself.
    both: Option<Tried>,
    single: [Option<Tried>; 2],
    /// The smallest room that is shut where the claimant stands, and how far it lasts if no other does.
    longest: [Option<Tried>; 2],
    /// The walls of its guide ([`guide_of`]), once they were looked up.
    guide: Option<Option<Between>>,
}

impl<'a> Cage<'a> {
    fn new(pair: Pair, up: f64, given: &'a [Arc], goal: [Option<f64>; 2]) -> Cage<'a> {
        Cage {
            pair,
            up,
            given,
            goal,
            now: Tried {
                turn: None,
                ways: [Shown::new(0.0), Shown::new(0.0)],
            },
            patience: PATIENT,
            work: 0,
            left: LEFT,
            least: f64::INFINITY,
            open: BTreeSet::new(),
            both: None,
            guide: None,
            single: [None, None],
            longest: [None, None],
        }
    }

    /// Whether it has taken as long as it may.
    fn is_tired(&self) -> bool {
        self.work > self.patience.all.min(self.left)
    }

    /// Begins another search.
    fn again(&mut self) {
        self.left = self.left.saturating_sub(self.work);
        self.work = 0;
    }

    fn turns(&self) -> Vec<Arc> {
        match self.now.turn {
            Some(turn) => vec![(-turn, turn)],
            None => self.given.to_vec(),
        }
    }

    /// Whether every place `play` to the side at `turns` is shut from `from` to `to` (mm) of way `k`; `rim`: only
    /// those just so far.
    fn side(&mut self, k: usize, way: (f64, f64), of: (&[Arc], f64, bool)) -> bool {
        matches!(self.place(k, way, of), Place::Shut(_))
    }

    /// [`Self::side`], with what is seen where it is not.
    fn place(&mut self, k: usize, way: (f64, f64), of: (&[Arc], f64, bool)) -> Place {
        self.pair.face(if k == 0 { self.up } else { -self.up });
        let work = (&mut self.work, self.patience.side);
        self.pair.all_along(way, of, work)
    }

    /// Whether it cannot turn farther than the room does all along `way`.
    fn ends_at(&mut self, k: usize, way: (f64, f64), play: f64) -> bool {
        let ends = |turn: f64| [(-turn, -turn), (turn, turn)];
        (self.now.turn).is_none_or(|turn| self.side(k, way, (&ends(turn), play, false)))
    }

    /// Whether the edge to the side is shut from `from` to `to` (mm) of way `k`.
    fn shut(&mut self, k: usize, way: (f64, f64)) -> bool {
        let play = self.now.ways[k].last().0;
        if !self.ends_at(k, way, play) {
            return false;
        }
        let mut proofs = match self.now.turn {
            Some(_) => self.pair.proofs(),
            None => Vec::new(),
        };
        let turns = self.turns();
        let shut = self.side(k, way, (&turns, play, true));
        if shut {
            proofs.extend(self.pair.proofs());
            self.now.ways[k].proofs.push((way.0, proofs));
        }
        shut
    }

    /// Whether the room lasts over the first `s` mm of way `k`, in the size it has where it is shown to last.
    fn reaches(&mut self, k: usize, s: f64) -> bool {
        if s >= self.now.ways[k].ends {
            return false;
        }
        let mut left = vec![(self.now.ways[k].last().1, s)];
        let mut pieces = 0;
        while let Some((from, to)) = left.pop() {
            pieces += 1;
            if from > to || (from == to && !self.now.ways[k].proofs.is_empty()) {
                continue;
            }
            if self.shut(k, (from, to)) {
                if let Some(last) = self.now.ways[k].plays.last_mut() {
                    last.1 = last.1.max(to);
                }
                continue;
            }
            self.pair.face(if k == 0 { self.up } else { -self.up });
            let half = self.pair.halfway((from, to));
            let short = half - from < PIECE_MM || to - half < PIECE_MM;
            if short || pieces >= self.patience.pieces || self.is_tired() {
                self.now.ways[k].ends = to;
                return false;
            }
            left.extend([(half, to), (from, half)]);
        }
        true
    }

    /// [`Self::reaches`] with the room cut where one size does not last.
    fn cut(&mut self, k: usize, s: f64) -> bool {
        // (Those that are shut at the end of the way first: the last one has to be, and mostly one cut is enough.)
        let turns = self.turns();
        let at_the_end =
            |p: &f64| self.side(k, before(s), (&turns, *p, true)) && self.ends_at(k, before(s), *p);
        let (mut others, rest): (Vec<f64>, Vec<f64>) = plays().partition(at_the_end);
        if others.is_empty() {
            return false;
        }
        others.extend(rest);
        for _ in 0..CUTS {
            let (now, over) = self.now.ways[k].last();
            let whole = self.now.ways[k].clone();
            // (Not where the guide just lets go of it, but a little before.)
            let mut before = whole.clone();
            let from = whole.plays.iter().rev().nth(1).map_or(0.0, |last| last.1);
            let at = (over - CUT_MM).max(0.5 * (from + over));
            if let Some(last) = before.plays.last_mut() {
                last.1 = at;
            }
            let mut best: Option<Shown> = None;
            for &other in others.iter().filter(|p| **p != now) {
                let between = (now.min(other), now.max(other));
                let there = (at, at);
                if !self.side(k, there, (&turns, other, true)) || !self.ends_at(k, there, other) {
                    continue;
                }
                let most = self.patience.side;
                let seam =
                    (self.pair).between(at, (&turns, between.0, between.1), (&mut self.work, most));
                if !matches!(seam, Place::Shut(_)) {
                    continue;
                }
                let seam = (at, self.pair.proofs());
                let new = &mut self.now.ways[k];
                *new = before.clone();
                new.proofs.push(seam);
                new.plays.push((other, at));
                new.ends = f64::INFINITY;
                if self.reaches(k, s) {
                    return true;
                }
                let new = &self.now.ways[k];
                if best.as_ref().is_none_or(|b| new.last().1 > b.last().1) {
                    best = Some(new.clone());
                }
                if self.is_tired() {
                    break;
                }
            }
            let farther = best.filter(|b| b.last().1 > over + PIECE_MM);
            let done = farther.is_none();
            self.now.ways[k] = farther.unwrap_or(whole);
            if done || self.is_tired() {
                break;
            }
        }
        false
    }

    /// Tries one room after the other, the smallest first, until one is shown to last over all that is asked.
    /// `any`: also those that do not bound the turn.
    fn look(&mut self, size: Size, (measured, any): (bool, bool)) {
        let turns = TURNS[..size.turns].iter().filter(|_| measured);
        let mut turns: Vec<Option<f64>> = turns.map(|t| Some(t.to_radians())).collect();
        turns.extend(any.then_some(None));
        let here = (0.0, 0.0);
        let mut least = 0;
        self.again();
        // (One that is not turned by its guide is asked for its whole way at once.)
        let at_once = !measured && self.patience.pieces == 1;
        for play in (size.plays.0..size.plays.1).map(play) {
            if at_once {
                self.now = Tried {
                    turn: None,
                    ways: [Shown::new(play), Shown::new(play)],
                };
                if self.lasts() {
                    (self.least, self.both) = (self.least.min(play), Some(self.now.clone()));
                    return;
                }
                if self.is_tired() {
                    return;
                }
                continue;
            }
            if !self.side(0, here, (&[here], play, true)) {
                continue;
            }
            // (A turn that is free in a small room is free in a larger one.)
            while let Some(turn) = turns.get(least) {
                self.now.turn = *turn;
                if self.ends_at(0, here, play) {
                    break;
                }
                least += 1;
            }
            let mut open = false;
            for &turn in &turns[least..] {
                if self.is_tired() {
                    return;
                }
                // (What is open at some turn is open where it may turn farther.)
                if open && turn.is_some() {
                    continue;
                }
                self.now = Tried {
                    turn,
                    ways: [Shown::new(play), Shown::new(play)],
                };
                let turns = self.turns();
                if !self.side(0, here, (&turns, play, true)) {
                    open = true;
                    continue;
                }
                if !self.ends_at(0, here, play) {
                    continue;
                }
                self.least = self.least.min(play);
                if self.lasts() {
                    self.both = Some(self.now.clone());
                    return;
                }
            }
        }
    }

    /// Whether the room is shut just before the end of way `k`: most of those that do not last are not. (One that is
    /// asked at once needs no such look.)
    fn may_last(&mut self, k: usize, goal: f64) -> bool {
        if self.patience.pieces == 1 {
            return true;
        }
        let (turns, play) = (self.turns(), self.now.ways[k].last().0);
        let this = (k, play.to_bits(), self.now.turn.map(f64::to_bits));
        if self.open.contains(&this) {
            return false;
        }
        let place = self.place(k, before(goal), (&turns, play, true));
        if let Place::Free(..) = place {
            self.open.insert(this);
        }
        matches!(place, Place::Shut(_))
    }

    /// Whether the room lasts over all that is asked; what lasts over one way of it is noted, else the first
    /// one that does not.
    fn lasts(&mut self) -> bool {
        let first = usize::from(self.single[0].is_some());
        let mut all = true;
        for k in [first, 1 - first] {
            let Some(goal) = self.goal[k] else { continue };
            if self.may_last(k, goal) && self.reaches(k, goal) {
                if self.single[k].is_none() {
                    self.single[k] = Some(self.now.clone());
                }
                continue;
            }
            all = false;
            if self.longest[k].is_none() {
                self.longest[k] = Some(self.now.clone());
            }
            // (Nothing new is to be learned from the other way.)
            if self.single[1 - k].is_some() {
                break;
            }
        }
        all
    }

    /// One room of the two that hold each way by itself, of a size of its own to either side of where the
    /// claimant stands.
    fn join(&mut self) {
        let [Some(on), Some(back)] = &self.single else {
            return;
        };
        if on.turn != back.turn {
            return;
        }
        self.now = Tried {
            turn: on.turn,
            ways: [on.ways[0].clone(), back.ways[1].clone()],
        };
        let plays = [0, 1].map(|k| self.now.ways[k].plays[0].0);
        let (inner, outer) = (plays[0].min(plays[1]), plays[0].max(plays[1]));
        if inner < outer {
            let turns = self.turns();
            let most = self.patience.side;
            let seam = (self.pair).between(0.0, (&turns, inner, outer), (&mut self.work, most));
            if !matches!(seam, Place::Shut(_)) {
                return;
            }
            let proofs = self.pair.proofs();
            self.now.ways[0].proofs.push((0.0, proofs));
        }
        self.both = Some(self.now.clone());
    }

    /// A room that lasts over all that is asked.
    fn find(&mut self, size: Size, turns: (bool, bool)) {
        for patience in LADDER {
            self.patience = patience;
            self.look(size, turns);
            if self.both.is_none() {
                self.join();
            }
            if self.both.is_some() {
                break;
            }
        }
    }

    /// What no one size lasts over: the smallest room, cut where it does not, and how far that goes. Then one that
    /// does not bound the turn (`any`): it is the same all along the way.
    fn cut_up(&mut self, any: bool) {
        for k in 0..2 {
            let Some(goal) = self.goal[k].filter(|_| self.single[k].is_none()) else {
                continue;
            };
            let Some(turn) = self.longest[k].as_ref().map(|room| room.turn) else {
                continue;
            };
            let free = (any && turn.is_some()).then_some(None);
            let turns: Vec<Option<f64>> = Some(turn).into_iter().chain(free).collect();
            let mut farthest: Option<Tried> = None;
            for (patience, turn) in CUTTING
                .iter()
                .flat_map(|p| turns.iter().map(move |t| (p, t)))
            {
                self.again();
                (self.patience, self.now.turn) = (*patience, *turn);
                for play in self.shut_here(k).into_iter().take(BEGINNINGS) {
                    self.now.ways = [Shown::new(play), Shown::new(play)];
                    if self.reaches(k, goal) || self.cut(k, goal) {
                        self.single[k] = Some(self.now.clone());
                        let other = 1 - k;
                        let both = self.goal[other]
                            .is_none_or(|goal| self.reaches(other, goal) || self.cut(other, goal));
                        if both {
                            self.both = Some(self.now.clone());
                            return;
                        }
                        continue;
                    }
                    let over = |room: &Tried| room.ways[k].last().1;
                    if farthest.as_ref().is_none_or(|f| over(&self.now) > over(f)) {
                        farthest = Some(self.now.clone());
                    }
                }
            }
            self.longest[k] = farthest.or(self.longest[k].take());
        }
        self.join();
    }

    /// The plays (mm) that are shut where the claimant stands, turned as in the room `now`.
    fn shut_here(&mut self, k: usize) -> Vec<f64> {
        let (turns, here) = (self.turns(), (0.0, 0.0));
        let shut = |p: &f64| self.side(k, here, (&turns, *p, true)) && self.ends_at(k, here, *p);
        plays().filter(shut).collect()
    }

    /// The smallest play (mm) that is shut where the claimant stands, turned as in the room `now`.
    fn smallest(&mut self) -> f64 {
        self.patience = PATIENT;
        let turns = self.turns();
        let mut shut = plays().filter(|p| self.side(0, (0.0, 0.0), (&turns, *p, true)));
        shut.next().unwrap_or(f64::INFINITY)
    }

    /// A room as small as `room` is where the claimant stands, that lasts over so much of each way (mm) as well:
    /// the one that was quick to show may be larger than it has to be.
    fn snug(&mut self, room: &Tried, over: [Option<f64>; 2]) -> Option<Tried> {
        self.now = room.clone();
        self.again();
        let smallest = self.smallest();
        [smallest, LARGER * smallest].into_iter().find_map(|play| {
            self.now.ways = [Shown::new(play), Shown::new(play)];
            let mut ways = (0..2).filter_map(|k| Some((k, over[k]?)));
            let lasts =
                ways.all(|(k, over)| self.ends_at(k, (0.0, 0.0), play) && self.reaches(k, over));
            lasts.then(|| self.now.clone())
        })
    }

    /// Whether nothing is seen in its way where it stands or after `at` mm of way `k`, at some place of the room where
    /// it is turned farther than any turn that is tried.
    fn turns_round(&mut self, k: usize, at: f64) -> bool {
        let far = TURNS[TURNS.len() - 1].to_radians();
        let turns = &[(-far, -far), (far, far)][..];
        self.pair.face(if k == 0 { self.up } else { -self.up });
        [0.0, at].into_iter().any(|s| {
            let of = (turns, self.now.ways[k].play(s), false);
            let work = (&mut self.work, self.patience.side);
            matches!(self.pair.all_along((s, s), of, work), Place::Free(..))
        })
    }

    /// The unit direction across the axis in which nothing of the guide is seen in the way of the claimant where
    /// it stands, as far as they reach beside each other: the middle of the widest such side, or one of the `axes`
    /// near it.
    fn open_side(&self, axes: &[[f64; 2]]) -> Option<[f64; 2]> {
        let keep = self.pair.keep();
        let far: Vec<f64> = (0..).map(play).take_while(|p| *p < keep).collect();
        let is_free = |d: [f64; 2]| {
            let mut far = far.iter().rev();
            far.all(|r| self.pair.is_free(0.0, (0.0, d.map(|v| r * v))))
        };
        let way = |k: f64| {
            let (s, c) = (TAU * k / SIDES as f64).sin_cos();
            [c, s]
        };
        let free: Vec<bool> = (0..SIDES).map(|k| is_free(way(k as f64))).collect();
        // (From a side that is shut on: the widest run of free ones is one.)
        let first = free.iter().position(|free| !free)?;
        let mut best = (0, 0);
        let mut run = 0;
        for k in first..first + SIDES {
            run = if free[k % SIDES] { run + 1 } else { 0 };
            if run > best.0 {
                best = (run, k);
            }
        }
        let (long, last) = best;
        if long == 0 {
            return None;
        }
        let middle = way(last as f64 - 0.5 * (long as f64 - 1.0));
        let near = |axis: &&[f64; 2]| {
            let along = axis[0] * middle[0] + axis[1] * middle[1];
            along >= (TAU / SIDES as f64).cos() && is_free(**axis)
        };
        Some(axes.iter().find(near).copied().unwrap_or(middle))
    }

    /// Whether the claimant, a part `wide` mm wide, is still between the walls of its guide ([`guide_of`]) wherever it gets
    /// in the room `now` over the first `at` mm of way `k`; `all_round`: which leave it open to no side.
    fn stays_near(&mut self, (k, at): (usize, f64), wide: f64, all_round: bool) -> bool {
        let close = close_to(wide)[0];
        // (All round it, wherever it is.)
        if is_near(self.now.ways[k].most(at), close) {
            return true;
        }
        self.pair.face(if k == 0 { self.up } else { -self.up });
        if self.guide.is_none() {
            self.guide = Some(guide_of(&self.pair, wide, all_round));
        }
        let Some(Some(walls)) = self.guide.clone() else {
            return false;
        };
        let turns = self.turns();
        let mut work = 0;
        let mut known = Vec::new();
        (self.pair.places((0.0, at), 0.0).into_iter()).all(|s| {
            let this = (self.now.ways[k].play(s), self.pair.section(s));
            if known.contains(&this) {
                return true;
            }
            let on = (self.pair).stays_between(s, (&turns, this.0), (&walls, close), &mut work);
            known.push(this);
            on && work < 2 * MAX_WORK
        })
    }

    /// Whether all that was asked is shown, if only each way by itself.
    fn done(&self) -> bool {
        let shown = |k: usize| self.goal[k].is_none() || self.single[k].is_some();
        self.both.is_some() || (shown(0) && shown(1))
    }
}

/// What holds the `carriage` along `d` and the other way, on its guide read in each of these ways: small rooms are
/// looked for in all of them before larger ones. `left`: how much may be looked at for it, at first [`LEFT`].
pub(super) fn held(
    source: &mut Source<impl GeometryBackend>,
    carriage: &Carriage,
    guides: &[Guide],
    left: &mut usize,
) -> [Held; 2] {
    let mut best = [Held::Unknown(None), Held::Unknown(None)];
    let rooms = guides.iter();
    let rooms = rooms.filter_map(|guide| Reading::new(source, carriage, guide, true));
    let mut rooms: Vec<Reading> = rooms.collect();
    for step in 0..=SIZES.len() {
        for room in rooms.iter_mut().filter(|room| !room.told) {
            room.step(source, step, left);
            if room.is_done() || step == SIZES.len() {
                better(&mut best, room.tell(source, left));
            }
            if carriage.is_held(&best) {
                return best;
            }
        }
    }
    best
}

/// Takes over from `new` what says more than `best`: one reading as a whole where it holds both ways, for the room that
/// does is one; and never one way each of two.
pub(super) fn better(best: &mut [Held; 2], new: [Held; 2]) {
    if new.iter().all(Held::is_held) {
        if !best.iter().all(Held::is_held) {
            *best = new;
        }
        return;
    }
    for (k, new) in new.into_iter().enumerate() {
        let more = match new.shown() {
            0 => best[k].shown() == 0 && new != Held::Unknown(None),
            shown => shown > best[k].shown(),
        };
        if more && !(new.is_held() && best[1 - k].is_held()) {
            best[k] = new;
        }
    }
}

/// The room that the guide `parts` leave the `carriage` over its ways, if that bounds its turn at all; and
/// all parts that it rests on.
pub(super) fn turn(
    source: &mut Source<impl GeometryBackend>,
    carriage: &Carriage,
    parts: (&[usize], &[usize]),
) -> Option<(Room, Vec<usize>)> {
    let guide = Guide {
        parts,
        about: None,
        turns: &[],
        measured: true,
        by: By::Near,
    };
    let mut left = LEFT;
    let mut room = Reading::new(source, carriage, &guide, false)?;
    let found = room.all(source, &mut left);
    let mut most: Option<(Room, Vec<usize>)> = None;
    for (held, way) in found.into_iter().zip(carriage.ways) {
        if way.is_none() {
            continue;
        }
        let (Held::By(_, _, room, rests) | Held::Beside(_, _, room, rests)) = held else {
            return None;
        };
        let (most, all) = most.get_or_insert_with(|| (room, Vec::new()));
        most.play = most.play.max(room.play);
        most.turn = Some(most.turn?.max(room.turn?));
        all.extend(rests);
    }
    most
}

/// A guide read in one way, and the search for a room on it.
struct Reading<'a> {
    carriage: &'a Carriage<'a>,
    guide: &'a Guide<'a>,
    frame: Transform,
    /// Whether a room counts that does not bound the turn.
    any: bool,
    cage: Option<Cage<'a>>,
    /// It has said what holds.
    told: bool,
}

impl<'a> Reading<'a> {
    fn new(
        source: &mut Source<impl GeometryBackend>,
        carriage: &'a Carriage,
        guide: &'a Guide,
        any: bool,
    ) -> Option<Reading<'a>> {
        let middle = || across(source, carriage.parts, guide.parts, carriage.d);
        Some(Reading {
            carriage,
            guide,
            frame: guide.about.or_else(middle)?,
            any,
            cage: None,
            told: false,
        })
    }

    /// Along the frame's `+Z` (1) or against it (-1) the first way goes.
    fn up(&self) -> f64 {
        let z = self.frame.z_axis();
        let along: f64 = (0..3).map(|i| z[i] * self.carriage.d[i]).sum();
        if along > 0.0 {
            1.0
        } else {
            -1.0
        }
    }

    /// How far (mm) it slides at most, either way.
    fn far(&self) -> [f64; 2] {
        let ways = self.carriage.ways;
        ways.map(|w| w.map_or(0.0, |w| w.to.max(w.from)))
    }

    /// Whether there is a room for all that is asked; for both ways one, if there are two.
    fn is_done(&self) -> bool {
        self.cage.as_ref().is_some_and(|cage| {
            let one_way = cage.goal.iter().any(Option::is_none);
            cage.both.is_some() || (one_way && cage.done())
        })
    }

    /// Looks for a room of the `step`th size; past them all for one that is cut.
    fn step(&mut self, source: &mut Source<impl GeometryBackend>, step: usize, left: &mut usize) {
        let guide = self.guide;
        let Some(&size) = SIZES.get(step) else {
            if let Some(cage) = self.cage.as_mut().filter(|cage| !cage.done()) {
                // (How far the smallest one lasts is always looked at.)
                cage.left = (*left).max(MAX_WORK / 8);
                cage.cut_up(self.any);
                cage.again();
                *left = cage.left;
            }
            return;
        };
        // (A carriage that a room as wide as a hand's breadth holds is not on its rail there.)
        let known = self.cage.as_ref().map_or(f64::INFINITY, |cage| cage.least);
        if guide.measured && known.is_finite() && size.plays.0 > 0 {
            return;
        }
        let most = match TURNS.get(size.turns) {
            Some(_) => TURNS[size.turns - 1].to_radians(),
            None => PI,
        };
        let turns = match guide.measured {
            true => vec![(-most, most)],
            false => guide.turns.to_vec(),
        };
        let (up, far) = (self.up(), self.far());
        let slid = Slid {
            up,
            far: far[0],
            back: far[1],
            play: size.most(),
            turns: &turns,
        };
        let mut pair = read(source, &self.frame, guide.parts, slid);
        if let By::Pin(of) = guide.by {
            let wide = of.pin.max(of.bore);
            let (pin, bore) = (wide + PIN_MM, wide + 2.0 * size.most() + 1.0);
            pair = pair.within(if of.still { [pin, bore] } else { [bore, pin] }, of);
        }
        if size.plays.0 > 0 && play(size.plays.0) > pair.keep() {
            return;
        }
        let old = self.cage.take();
        let new = match old {
            Some(old) => Cage {
                pair,
                open: BTreeSet::new(),
                ..old
            },
            None => Cage::new(
                pair,
                up,
                guide.turns,
                self.carriage.ways.map(|w| w.map(|w| w.from)),
            ),
        };
        let cage = self.cage.insert(new);
        cage.left = *left;
        cage.find(size, (guide.measured, self.any));
        cage.again();
        *left = cage.left;
    }

    /// All steps, and what they show.
    fn all(&mut self, source: &mut Source<impl GeometryBackend>, left: &mut usize) -> [Held; 2] {
        for step in 0..=SIZES.len() {
            if !self.is_done() {
                self.step(source, step, left);
            }
        }
        self.tell(source, left)
    }

    /// What holds it in the rooms that were found.
    fn tell(&mut self, source: &mut Source<impl GeometryBackend>, left: &mut usize) -> [Held; 2] {
        self.told = true;
        let (found, round) = self.judge(source, left);
        let free = |held: &Held| matches!(held, Held::By(_, _, room, _) if room.turn.is_none());
        let held_free = self.guide.measured && found.iter().any(free);
        if !self.any || !(round || held_free) {
            return found;
        }
        // (A room in which it may turn round is quick to show, and says nothing of how far it does. Where that holds
        // it, how far it turns is only to be told.)
        let mut bounded = Reading {
            frame: self.frame,
            any: false,
            cage: None,
            ..*self
        };
        let mut few = (*left).min(TELLING);
        let mut bounded = match round {
            true => bounded.all(source, left),
            false => bounded.all(source, &mut few),
        };
        let count = |held: &[Held; 2]| held.iter().map(Held::shown).sum::<u8>();
        if count(&bounded) < count(&found) {
            return found;
        }
        for (new, old) in bounded.iter_mut().zip(found) {
            if old == Held::Turns && matches!(new, Held::Ends(_) | Held::Unknown(_)) {
                *new = old;
            }
        }
        bounded
    }

    /// What holds it in the rooms that were found, and whether it was not held in one that does not bound its
    /// turn, though its guide may.
    fn judge(
        &mut self,
        source: &mut Source<impl GeometryBackend>,
        left: &mut usize,
    ) -> ([Held; 2], bool) {
        let (carriage, guide, frame) = (self.carriage, self.guide, self.frame);
        let (up, far) = (self.up(), self.far());
        let Some(cage) = self.cage.as_mut() else {
            return ([Held::Unknown(None), Held::Unknown(None)], false);
        };
        cage.left = *left;
        let mut walls = Walls {
            source,
            frame: &frame,
            carriage,
            guide,
            up,
            far,
            turns: Vec::new(),
            work: 0,
            rests: Vec::new(),
            round: false,
        };
        let open = if cage.least.is_infinite() {
            // (The axes of the world across the way, as the frame has them.)
            let home = frame.inverse();
            let unit = |i: usize, sign: f64| [0, 1, 2].map(|k| if k == i { sign } else { 0.0 });
            let axes = (0..6).map(|n| home.apply_dir(unit(n % 3, if n < 3 { 1.0 } else { -1.0 })));
            let across = axes.filter(|a| a[2].abs() < 1e-9);
            let axes: Vec<[f64; 2]> = across.map(|a| [a[0], a[1]]).collect();
            let open = cage.open_side(&axes);
            // (Without the round-off of the frame.)
            open.map(|p| direction(frame.apply_dir([p[0], p[1], 0.0])))
        } else {
            None
        };
        let mut out = [Held::Unknown(open), Held::Unknown(open)];
        // Both ways in one room; else each in one of its own.
        let both = cage.both.clone();
        if let Some(room) = &both {
            out = walls.snug(cage, room, [true; 2]);
        }
        let ok = |out: &[Held; 2], k: usize| carriage.ways[k].is_none() || out[k].shown() > 0;
        if ok(&out, 0) && ok(&out, 1) {
            *left = cage.left;
            return (out, false);
        }
        let mut apart = [false; 2];
        for k in 0..2 {
            if ok(&out, k) {
                continue;
            }
            let room = cage.single[k].clone().or_else(|| cage.longest[k].clone());
            // (The room of both ways, once more.)
            let known = |r: &Tried| {
                let plays = |t: &Tried| t.ways[k].plays[0].0;
                both.as_ref()
                    .is_some_and(|b| b.turn == r.turn && plays(b) == plays(r))
            };
            // (None is shut where it stands: the open side says all.)
            let shut = cage.least.is_finite();
            let Some(room) = room.filter(|r| shut && !known(r)) else {
                continue;
            };
            let [on, back] = walls.snug(cage, &room, [k == 0, k == 1]);
            let alone = if k == 0 { on } else { back };
            apart[k] = alone.shown() > 0;
            if apart[k] || both.is_none() {
                out[k] = alone;
            }
        }
        // (One way each: that is a proof only where the other one is open.)
        if (apart[0] || apart[1]) && out.iter().all(|held| held.shown() > 0) {
            out = out.map(|held| match held {
                Held::By(by, at, ..) | Held::Beside(by, at, ..) => Held::Apart(by, at),
                other => other,
            });
        }
        cage.again();
        *left = cage.left;
        (out, walls.round)
    }
}

/// What stands in the way of a carriage in its room.
struct Walls<'a, 'b, 'c, B> {
    source: &'a mut Source<'b, 'c, B>,
    frame: &'a Transform,
    carriage: &'a Carriage<'a>,
    guide: &'a Guide<'a>,
    up: f64,
    /// How far (mm) it slides at most, either way.
    far: [f64; 2],
    turns: Vec<Arc>,
    work: usize,
    /// What the last wall that was found rests on.
    rests: Vec<Proof>,
    /// It was not held in a room that does not bound its turn, though its guide may.
    round: bool,
}

impl<B: GeometryBackend> Walls<'_, '_, '_, B> {
    /// What holds the carriage on those of its `ways` in the `room`, or in a smaller one: that one shows that it stays
    /// on its guide, and that it is stopped by what catches it by little.
    fn snug(&mut self, cage: &mut Cage, room: &Tried, ways: [bool; 2]) -> [Held; 2] {
        let mut held = |cage: &mut Cage, room: &Tried| {
            [0, 1].map(|k| match ways[k] {
                true => self.held(cage, room, k),
                false => Held::Unknown(None),
            })
        };
        let found = held(cage, room);
        let too_large = |held: &Held| matches!(held, Held::Beside(..) | Held::Passes(_));
        if !found.iter().any(too_large) {
            return found;
        }
        let over = [0, 1].map(|k| match &found[k] {
            Held::By(_, at, ..) | Held::Beside(_, at, ..) => Some(*at),
            Held::Passes(_) => cage.goal[k],
            _ => None,
        });
        let Some(snug) = cage.snug(room, over) else {
            return found;
        };
        let new = held(cage, &snug);
        let mut both = new.iter().zip(&found);
        match both.all(|(new, old)| new.shown() >= old.shown()) {
            true => new,
            false => found,
        }
    }

    /// What holds the carriage on way `k` in the `room`.
    fn held(&mut self, cage: &mut Cage, room: &Tried, k: usize) -> Held {
        let Some(stops) = self.carriage.ways[k] else {
            return Held::Unknown(None);
        };
        cage.now = room.clone();
        cage.patience = PATIENT;
        cage.again();
        self.turns = cage.turns();
        self.work = 0;
        self.rests.clear();
        let over = cage.now.ways[k].last().1;
        let wall = match stops.parts {
            [] if over >= stops.from => Ok((Vec::new(), stops.from)),
            [] => Err(Gap::Open),
            _ => self.wall(cage, stops, k),
        };
        let round = self.guide.measured && room.turn.is_none();
        let (by, at) = match wall {
            Ok(found) => found,
            Err(gap) => {
                self.round |= round;
                return match gap {
                    _ if round && cage.turns_round(k, stops.from) => Held::Turns,
                    // (Not even where it stands, or hardly farther.)
                    Gap::Open if over < PIECE_MM && stops.from > 0.0 => Held::Unknown(None),
                    Gap::Open if over < stops.from => Held::Ends(over),
                    gap => Held::Passes(gap),
                };
            }
        };
        let shown = &cage.now.ways[k];
        let mut proofs = shown.proofs.clone();
        proofs.retain(|p| p.0 <= at);
        let all: Vec<Proof> = proofs.iter().flat_map(|p| p.1.clone()).collect();
        if cage.pair.at_rest(&all) {
            return Held::Unknown(None);
        }
        let play = shown.most(at);
        let size = Room {
            play,
            turn: room.turn,
        };
        let on = self.is_on_its_guide(cage, (k, at));
        proofs.push((at, std::mem::take(&mut self.rests)));
        let still = [self.guide.parts.1, stops.parts].concat();
        let up = if k == 0 { self.up } else { -self.up };
        let bodies = (self.carriage.bodies.0, &still[..]);
        match exact(self.source, self.frame, bodies, up, &proofs) {
            Some(over) if over >= at => {
                let rests = proofs.iter().flat_map(|p| p.1.iter().map(|p| p.member));
                let rests: BTreeSet<usize> = rests.collect();
                let rests = rests.into_iter().collect();
                match on {
                    true => Held::By(by, at, size, rests),
                    false => Held::Beside(by, at, size, rests),
                }
            }
            Some(over) if over < stops.from => Held::Ends(over),
            _ => Held::Unknown(None),
        }
    }

    /// Whether the carriage is on its guide wherever it gets in the room of `cage`, for the first `at` mm of way `k`: the
    /// bore round its pin, or walls as close to it as its guide on every side on which that holds it where it is drawn. In
    /// a room that is far wider it is held by what else is there.
    fn is_on_its_guide(&mut self, cage: &mut Cage, (k, at): (usize, f64)) -> bool {
        let play = cage.now.ways[k].most(at);
        let (pin, joint) = match self.guide.by {
            By::Pin(_) => return true,
            By::BesidePin(pin, joint) => (pin, joint),
            By::Near => return cage.stays_near((k, at), self.wide(), true),
            By::Pocket => return cage.stays_near((k, at), self.wide(), false),
        };
        // (Where the bore does not hold, only what is as close to it is as good.)
        is_near(play, pin.close())
            || (play < pin.pin && self.stays_in_its_bore((pin, &joint), (k, at)))
    }

    /// Whether the bore closes round the pin at every place of the first `at` mm of way `k`.
    fn stays_in_its_bore(
        &mut self,
        (pin, joint): (Bore, &Transform),
        (k, at): (usize, f64),
    ) -> bool {
        let up = joint.z_axis();
        let along: f64 = (0..3).map(|i| up[i] * self.carriage.d[i]).sum();
        let slid = Slid {
            up: if (along > 0.0) == (k == 0) { 1.0 } else { -1.0 },
            far: self.far[k],
            back: 0.0,
            play: 0.0,
            turns: &[(0.0, 0.0)],
        };
        let near = 2.0 * pin.pin;
        let pair = read(self.source, joint, self.guide.parts, slid).within([near; 2], pin);
        (pair.places((0.0, at), 0.0).into_iter()).all(|s| pair.is_in_a_bore(s))
    }

    /// [`wide`] of the connector's two parts.
    fn wide(&self) -> f64 {
        wide(self.source, self.frame, self.carriage.parts)
    }

    /// The parts of the carriage and `stops` that may meet on way `k`.
    fn read(&mut self, stops: &[usize], (k, play): (usize, f64)) -> Pair {
        let slid = Slid {
            up: if k == 0 { self.up } else { -self.up },
            far: self.far[k],
            back: 0.0,
            play,
            turns: &self.turns,
        };
        read(
            self.source,
            self.frame,
            (self.carriage.bodies.0, stops),
            slid,
        )
    }

    /// The stops to ask by themselves: what it runs into first, then those whose boxes its own come to
    /// first after `before` (mm), those beside it from the start on last.
    fn first(&self, stops: &[usize], before: f64, (k, play): (usize, f64)) -> Vec<usize> {
        let home = self.frame.inverse();
        let extent = |m: usize| {
            let b = self.source.scene.bboxes.get(m).copied().flatten()?;
            Some(Extent::of(&b, &home))
        };
        let slid = Slid {
            up: if k == 0 { self.up } else { -self.up },
            far: self.far[k],
            back: 0.0,
            play,
            turns: &self.turns,
        };
        let moving = self.carriage.bodies.0.iter();
        let moving: Vec<Extent> = moving.filter_map(|&m| extent(m)).collect();
        let met = |&m: &usize| -> Option<(bool, f64, usize)> {
            let stop = extent(m)?;
            let ways = moving.iter().filter(|part| slid.meet(part, &stop));
            let first = ways.map(|part| slid.first(part, &stop)).reduce(f64::min)?;
            Some((first <= before, first, m))
        };
        let mut out: Vec<(bool, f64, usize)> = Vec::new();
        out.extend(stops.iter().skip(1).filter_map(met));
        out.sort_by(|a, b| a.0.cmp(&b.0).then(a.1.total_cmp(&b.1)).then(a.2.cmp(&b.2)));
        let next = out.into_iter().map(|o| o.2);
        let first = stops.first().copied().into_iter();
        first.chain(next).take(QUICK_STOPS).collect()
    }

    /// The parts that hold the carriage wherever its room lets it be, somewhere on way `k`, and where
    /// (mm); else what keeps it from being shown.
    fn wall(&mut self, cage: &mut Cage, stops: Stops, k: usize) -> Result<(Vec<usize>, f64), Gap> {
        let (before, _) = before(stops.from);
        // (No angle at all is nothing shown.)
        if before >= stops.to || self.turns.is_empty() {
            return Err(Gap::Open);
        }
        let way = (k, cage.now.ways[k].most(stops.from));
        // Each stop by itself first: a wall found so needs no other part read.
        let mut whole = None;
        for stop in self.first(stops.parts, before, way) {
            if self.work > MAX_WORK / 4 {
                break;
            }
            let alone = self.read(&[stop], way);
            let found = self.wall_of(cage, &alone, (stops, k), (QUICK_PLACES, QUICK_WORK));
            if found.is_ok() {
                return found;
            }
            if stops.parts.len() == 1 {
                whole = Some(alone);
            }
        }
        let pair = match whole {
            Some(pair) => pair,
            None => self.read(stops.parts, way),
        };
        self.wall_of(cage, &pair, (stops, k), (usize::MAX, PLACE_WORK))
    }

    /// [`Self::wall`] made of the parts of `pair`, at the first `places` places, each looked at no
    /// longer than `most`.
    fn wall_of(
        &mut self,
        cage: &mut Cage,
        pair: &Pair,
        (stops, k): (Stops, usize),
        (places, most): (usize, usize),
    ) -> Result<(Vec<usize>, f64), Gap> {
        let from = stops.from;
        let (before, _) = before(from);
        let mut gap = None;
        let start = self.work;
        // (Where it is met first: farther on its guide may let go of it.)
        let all = pair.places((before, stops.to), from).into_iter();
        for s in std::iter::once(from).chain(all.take(places)) {
            if !cage.reaches(k, s) {
                continue;
            }
            let room = cage.now.ways[k].play(s);
            match pair.at(s, (&self.turns, room), (&mut self.work, most)) {
                Place::Shut(by) => {
                    self.rests = pair.proofs();
                    if pair.at_rest(&self.rests) {
                        continue;
                    }
                    // (Several may hold it here: the one it runs into first is the one to name.)
                    let first = stops.parts.first().copied();
                    let met = first.filter(|&m| {
                        by.as_slice() != [m]
                            && gap.is_none()
                            && pair.alone(m, s, &self.turns, &mut self.work)
                    });
                    return Ok((met.map_or(by, |m| vec![m]), s));
                }
                // (Where nothing is in its way as it is drawn it is not at its stop.)
                Place::Free(..) if pair.is_free(s, (0.0, [0.0; 2])) => {}
                Place::Free(turn, [x, y]) => {
                    let to = self.frame.apply_dir([x, y, 0.0]);
                    gap.get_or_insert(match [x, y] {
                        [0.0, 0.0] => Gap::Turned(turn),
                        _ => Gap::Aside(to, turn),
                    });
                }
                Place::Open => {}
            }
            if self.work - start > MAX_WORK {
                break;
            }
        }
        // (Where it stands is no angle to turn to.)
        Err(gap.filter(|g| *g != Gap::Turned(0.0)).unwrap_or(Gap::Open))
    }
}

/// Over how much of its way (mm) the material that `proofs` rest on is there: they are read from
/// meshes, which may miss a short opening in a long face, and held against exact rays along the way.
/// `None` where that cannot be read.
fn exact(
    source: &mut Source<impl GeometryBackend>,
    frame: &Transform,
    (moving, still): (&[usize], &[usize]),
    up: f64,
    proofs: &[(f64, Vec<Proof>)],
) -> Option<f64> {
    let (handles, boxes) = (source.scene.handles, source.scene.bboxes);
    let z = frame.z_axis();
    let below = boxes.iter().flatten().map(|b| project(b, z).0);
    let below = below.fold(f64::INFINITY, f64::min) - 1.0;
    let from = below - (0..3).map(|i| frame.trans[i] * z[i]).sum::<f64>();
    let mut over = f64::INFINITY;
    let mut spent = 0;
    for (of, slides) in [(still, false), (moving, true)] {
        let mut members = of.to_vec();
        members.sort_unstable();
        members.dedup();
        let body = Body::of(members, handles, boxes)?;
        // Each point with its levels in the order the way comes to them, and where that begins.
        let mut asked: Vec<([f64; 2], (f64, f64), f64)> = Vec::new();
        for (start, rests) in proofs {
            for proof in rests {
                let (p, (lo, hi)) = if slides { proof.moving } else { proof.still };
                let on = (up > 0.0) != slides;
                asked.push((p, if on { (lo, hi) } else { (hi, lo) }, *start));
            }
        }
        let key = |a: &([f64; 2], (f64, f64), f64)| [a.0[0], a.0[1], a.1 .0, a.1 .1, a.2];
        asked.sort_by(|a, b| {
            let both = key(a).into_iter().zip(key(b));
            both.fold(Ordering::Equal, |so, (x, y)| so.then(x.total_cmp(&y)))
        });
        asked.dedup();
        // Two rays each: one that only touches an edge tells nothing.
        let ray = |a: &([f64; 2], (f64, f64), f64)| {
            BESIDE_MM.map(|by| {
                let p = frame.apply([a.0[0] + by[0], a.0[1] + by[1], from]);
                [p[0], p[1], p[2], z[0], z[1], z[2]]
            })
        };
        let rays: Vec<[f64; 6]> = asked.iter().flat_map(ray).collect();
        let hits = body.hits(source.backend, &rays, &mut spent)?;
        // How far on from the level `a` towards `b` there is material without a break.
        let runs = |hit: &Option<Vec<f64>>, (a, b): (f64, f64)| -> Option<f64> {
            let hit = hit.as_ref().filter(|hit| hit.len() % 2 == 0)?;
            let spans = merge_spans(spans_of(hit)).into_iter();
            let mut spans = spans.map(|s| (from + s.0 - NEAR_MM, from + s.1 + NEAR_MM));
            let (lo, hi) = spans.find(|s| s.0 <= a && a <= s.1)?;
            let all = lo <= b && b <= hi;
            let end = if a <= b { hi } else { lo };
            Some(if all { f64::INFINITY } else { (end - a).abs() })
        };
        for ((_, levels, start), hits) in asked.iter().zip(hits.chunks(BESIDE_MM.len())) {
            let far = hits.iter().filter_map(|hit| runs(hit, *levels));
            let far = far.reduce(f64::max).unwrap_or(-2.0 * NEAR_MM);
            over = over.min(start + far);
        }
    }
    Some(over)
}

/// The unit direction `d` without what the round-off of its locator adds to it.
pub(super) fn direction(d: [f64; 3]) -> [f64; 3] {
    let d = d.map(|v| (v * STEPS).round() / STEPS + 0.0);
    let long = (d[0] * d[0] + d[1] * d[1] + d[2] * d[2]).sqrt();
    d.map(|v| v / long)
}

/// The frame a carriage is read in: `+Z` along its way `d`, the same for either direction, in the
/// middle of where the parts `guided` of both bodies lie close to each other across it. The locators
/// have no say in it.
fn across(
    source: &mut Source<impl GeometryBackend>,
    parts: (usize, usize),
    guided: (&[usize], &[usize]),
    d: [f64; 3],
) -> Option<Transform> {
    let first = d.into_iter().find(|v| *v != 0.0)?;
    let z = d.map(|v| v * first.signum());
    let least = (0..3).fold(0, |m, i| if z[i].abs() < z[m].abs() { i } else { m });
    let (i, j) = ((least + 1) % 3, (least + 2) % 3);
    let long = z[i].hypot(z[j]);
    let mut x = [0.0; 3];
    (x[i], x[j]) = (-z[j] / long, z[i] / long);
    let y = [
        z[1] * x[2] - z[2] * x[1],
        z[2] * x[0] - z[0] * x[2],
        z[0] * x[1] - z[1] * x[0],
    ];
    let mut frame = Transform {
        rot: std::array::from_fn(|r| [x[r], y[r], z[r]]),
        trans: [0.0; 3],
    };
    let home = frame.inverse();
    let plan = |m: usize| {
        let b = source.scene.bboxes.get(m).copied().flatten()?;
        Some(Extent::of(&b, &home).plan)
    };
    let [a, b] = plan(parts.0)?.middle(&plan(parts.1)?);
    frame.trans = frame.apply([a, b, 0.0]).map(plan_view::steady);
    let [a, b] = close(source, &frame, guided)?;
    frame.trans = frame.apply([a, b, 0.0]).map(plan_view::steady);
    Some(frame)
}

/// Whether it is this pin about the `z` axis of `frame` that stands in this bore ([`Pair::is_a_pin`]).
pub(super) fn is_a_pin(
    from: &mut Source<impl GeometryBackend>,
    frame: &Transform,
    parts: (&[usize], &[usize]),
    of: Bore,
) -> bool {
    let slid = Slid {
        up: 1.0,
        far: 0.0,
        back: 0.0,
        play: SIZES[0].most(),
        turns: &[(0.0, 0.0)],
    };
    read(from, frame, parts, slid).is_a_pin(of)
}

/// The middle, across the `z` axis of `frame`, of where the parts `moving` and `still` lie close to each
/// other ([`Pair::close`]).
pub(super) fn close(
    from: &mut Source<impl GeometryBackend>,
    frame: &Transform,
    parts: (&[usize], &[usize]),
) -> Option<[f64; 2]> {
    let slid = Slid {
        up: 1.0,
        far: 0.0,
        back: 0.0,
        play: SIZES[0].most(),
        turns: &[(0.0, 0.0)],
    };
    read(from, frame, parts, slid).close()
}

/// The parts of `moving` and `stops` that may meet at all on a slide `slid`, in `frame`.
pub(super) fn read(
    from: &mut Source<impl GeometryBackend>,
    frame: &Transform,
    (moving, stops): (&[usize], &[usize]),
    slid: Slid,
) -> Pair {
    if from.seen.frame.as_ref() != Some(frame) {
        *from.seen = Seen {
            frame: Some(*frame),
            parts: BTreeMap::new(),
        };
    }
    let home = frame.inverse();
    let extents = |of: &[usize]| -> Vec<(usize, Extent)> {
        let extent = |&m: &usize| {
            let b = from.scene.bboxes.get(m).copied().flatten()?;
            Some((m, Extent::of(&b, &home)))
        };
        of.iter().filter_map(extent).collect()
    };
    let (moving, still) = (extents(moving), extents(stops));
    let meets = |a: &Extent, b: &Extent| slid.meet(a, b);
    let own: Vec<usize> = (moving.iter())
        .filter(|(_, a)| still.iter().any(|(_, b)| meets(a, b)))
        .map(|p| p.0)
        .collect();
    let other: Vec<usize> = (still.iter())
        .filter(|(_, b)| moving.iter().any(|(_, a)| meets(a, b)))
        .map(|p| p.0)
        .collect();
    let new = own.iter().chain(&other);
    let new = new.filter(|m| !from.seen.parts.contains_key(m));
    let handles: Vec<Handle> = new
        .filter_map(|&m| from.scene.handles.get(m).copied().flatten())
        .collect();
    from.backend.collision_meshes(&handles);
    // (A part without a mesh proves nothing: it is left out.)
    let mut read = |of: &[usize]| -> Vec<Rc<Solid>> {
        let mut solid = |&m: &usize| {
            let known = from.seen.parts.entry(m).or_insert_with(|| {
                let h = from.scene.handles.get(m).copied().flatten()?;
                Some(Rc::new(Solid::read(m, &mesh_of(from.backend, h)?, &home)))
            });
            known.clone()
        };
        of.iter().filter_map(&mut solid).collect()
    };
    let (a, b) = (read(&own), read(&other));
    Pair::new(a, b, slid)
}

/// The mesh of the solids of `h`, however far it is from the real surface.
fn mesh_of(backend: &mut impl GeometryBackend, h: Handle) -> Option<MeshInstance> {
    let whole = backend.coarse_mesh(h);
    whole.or_else(|| Some(backend.solids_collision_mesh(h)?.mesh))
}

#[cfg(test)]
mod tests {
    use super::super::turns::ANY;
    use super::super::wall::tests::{pair, random, ring, tube};
    use super::*;

    /// The corners of a box `wide` by `high` from its middle on.
    fn corners(wide: f64, high: f64) -> [[f64; 2]; 4] {
        [[-wide, -high], [wide, -high], [wide, high], [-wide, high]]
    }

    /// The room of the moving body of `pair` that lasts over `to` mm.
    fn room(pair: Pair, to: f64) -> Cage<'static> {
        let mut cage = Cage::new(pair, 1.0, &[ANY], [Some(to), None]);
        cage.find(SIZES[1], (true, true));
        cage.now = cage.both.clone().expect("a room");
        cage.patience = PATIENT;
        cage.work = 0;
        cage
    }

    // Value: protects=a carriage never gets out of the room that is said to keep it: a sled on a flat bar,
    // at every place and turn it can be brought to from where it is drawn (corner by corner in the
    // bore), as far as it is on the bar and no farther; fails_when=a side of the room is not looked at (a
    // stop is asked for too little of the play: a false pass), a larger turn than the bar allows is
    // missed, or the room is said to last past the end of the bar; why_new=the play of a rail was not
    // read; seam=none; no_claim=how much larger than the play the room is
    #[test]
    fn a_sled_stays_in_its_room_as_long_as_it_is_on_the_bar() {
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
            let both = pair(vec![sled], vec![bar], SIZES[1].most(), &[(-PI, PI)]);
            let what = format!("bar {wide} x {high} play {play:?} long {long}");
            let mut cage = room(both, 0.5 * long);
            // (Over less than 1 mm of height a way may share too much of so little play.)
            assert!(cage.reaches(0, long - 1.0), "{what}");
            assert!(!cage.reaches(0, long + 0.1), "{what}");
            let (most, turn) = (cage.now.ways[0].most(long), cage.now.turn.unwrap_or(PI));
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
                let inside = at[0].hypot(at[1]) <= most && at[2].abs() <= turn;
                assert!(!way || inside, "{what}: {at:?} is out of {most} {turn}");
            }
        }
    }

    // Value: protects=nothing gets out of a room that is cut but through its edge: a sled on a bar that gets thinner,
    // and thinner again, is walked about at random, and at every place of its way it is in the room that is
    // said to keep it there; fails_when=what lies in only one of two rooms next to each other is not shut
    // where they meet, or the new one is taken for shut before it is; why_new=a room had one size;
    // seam=none; no_claim=how much larger than the play the room is
    #[test]
    fn a_sled_stays_in_a_room_that_is_cut() {
        let mut seed = 9u64;
        let mut cuts = 0;
        for _ in 0..40 {
            let (wide, high) = (random(&mut seed, 5.0, 14.0), random(&mut seed, 4.0, 8.0));
            let play = [0, 1].map(|_| random(&mut seed, 0.1, 0.4));
            let mut from = -1.0;
            let mut bars: Vec<([f64; 2], (f64, f64))> = Vec::new();
            for _ in 0..3 {
                let thin = bars.last().map_or([wide, high], |bar| {
                    bar.0.map(|v| v - random(&mut seed, 0.2, 1.2))
                });
                let to = from + random(&mut seed, 7.0, 12.0);
                bars.push((thin, (from, to)));
                from = to;
            }
            let hole = corners(wide + play[0], high + play[1]);
            let sled = tube(&corners(wide + 5.0, high + 5.0), &hole, (0.0, 5.0));
            let hair = corners(1e-3, 1e-3);
            let bar =
                |bar: &([f64; 2], (f64, f64))| tube(&corners(bar.0[0], bar.0[1]), &hair, bar.1);
            let still = bars.iter().map(bar).collect();
            let what = format!("hole {hole:?} bars {bars:?}");
            let goal = from - 1.5;
            let both = pair(vec![sled], still, SIZES[1].most(), &[(-PI, PI)]);
            let mut cage = Cage::new(both, 1.0, &[ANY], [Some(goal), None]);
            cage.longest[0] = Some(cage.now.clone());
            cage.cut_up(false);
            let room = &cage.both.as_ref().expect(&what).ways[0];
            cuts += room.plays.len() - 1;
            // Whether the bars beside the sled lie in its hole.
            let fits = |[z, x, y, a]: [f64; 4]| {
                let (s, c) = a.sin_cos();
                bars.iter()
                    .filter(|b| b.1 .0 < z + 5.0 && z < b.1 .1)
                    .all(|b| {
                        corners(b.0[0], b.0[1]).iter().all(|p| {
                            let p = [p[0] - x, p[1] - y];
                            let q = [p[0] * c + p[1] * s, p[1] * c - p[0] * s];
                            q[0].abs() <= wide + play[0] && q[1].abs() <= high + play[1]
                        })
                    })
            };
            let mut at = [0.0; 4];
            for _ in 0..60_000 {
                let step = [1.5, 0.3, 0.3, 0.06];
                let next = [0, 1, 2, 3].map(|i| at[i] + random(&mut seed, -step[i], step[i]));
                if !(0.0..goal).contains(&next[0]) || !fits(next) {
                    continue;
                }
                at = next;
                let most = room.play(at[0]);
                assert!(
                    at[1].hypot(at[2]) <= most,
                    "{what}: {at:?} is out of {:?}",
                    room.plays
                );
            }
        }
        assert!(cuts > 20, "{cuts}");
    }

    // Value: protects=a room gets another size only where nothing is free between the two: a pin in the narrow end of
    // a hollow sled comes out of it, moves over and goes back beside it, where the first room has no place for
    // it; fails_when=only the edges of the two rooms are asked where they meet; why_new=on bars that
    // get thinner all between two rooms is shut anyway; seam=none
    #[test]
    fn a_room_is_cut_only_where_all_between_its_sizes_is_shut() {
        for (wall, cut) in [(2.0, false), (4.6, true)] {
            // (The pin is in the narrow end for the first 10 mm, and in the wide hollow behind it all the way.)
            let narrow = tube(&ring(wall), &ring(0.8), (0.0, 5.0));
            let hollow = tube(&ring(7.0), &ring(4.5), (-20.0, 5.0));
            let pin = tube(&ring(0.5), &ring(1e-3), (-1.0, 10.0));
            let both = pair(
                vec![narrow, hollow],
                vec![pin],
                SIZES[1].most(),
                &[(-PI, PI)],
            );
            let mut cage = Cage::new(both, 1.0, &[ANY], [Some(15.0), None]);
            cage.longest[0] = Some(cage.now.clone());
            cage.cut_up(false);
            let plays = cage.both.map(|room| room.ways[0].plays.clone());
            assert_eq!(plays.is_some(), cut, "{wall}: {plays:?}");
        }
    }
}
