//! Whether a stop is in the way at EVERY angle and at EVERY place a part can be in.
//!
//! A part that slides off its pin / guide can turn on it, and the play lets it move to the side.
//! It cannot get past a place `s` of its slide where it runs into the other body however it is
//! turned and wherever in its play it is: that is a wall, and one before the guide ends holds the
//! part. The pin is a part of the other body: where it does not let the part go, no stop is needed.
//!
//! The proof: seen along the axis, a part and a stop meet if one point lies in both. Turned about
//! the axis, a point of the part runs along a circle, and the circle's arcs in the part and in the
//! stop ([`Outline::arcs`]) say for a whole range of angles that some point of it lies in both.
//! Moved to the side by up to `e`, a point that has `e` of material round it (half in the part, half
//! in the stop) still lies in both, so one place in the play settles all those within `e` of it. What
//! is not settled is halved, each place with the angles that are still open there.
//!
//! Only what is shown counts: the outlines are under-read, and what takes too long stays open.

use super::plan_view::{spread, Arc, Extent, Outline, Point, Solid};
use crate::insertion::MOTION_CLEARANCE_ALLOWANCE;
use std::cell::{OnceCell, RefCell};
use std::collections::{BTreeMap, BTreeSet, VecDeque};
use std::f64::consts::TAU;
use std::rc::Rc;

/// Bodies that lie in each other by less than this (mm) are a tight fit, no stop.
pub(super) const LEAST_MM: f64 = 0.02;
/// The smallest stretch (mm) of the play that is looked at by itself.
const FINE_MM: f64 = 4e-3;
/// How often one place is looked at again for the angles that are still open.
const TRIES: usize = 64;
/// How many of the points that settled something are tried first at the next place, and how much of
/// what is needed one of them must have round it to be good enough for the next smaller stretch.
const KNOWN: usize = 12;
const NEARLY: f64 = 0.35;
/// How many of them are tried at every turn that is open.
const AGAIN: usize = 3;
/// Of so many meetings at most it is looked up first how deep any point can lie in both bodies.
const FEW: usize = 16;
/// The most levels at which two parts are looked at, how many more where one has just come beside the
/// other, and the least height (mm) of one.
const LEVELS: usize = 8;
const FRESH: usize = 4;
pub(super) const LEVEL_MM: f64 = 4e-3;
/// The most places of a slide, how many of them are the first ones from the first touch on, and how
/// far (mm) apart they are at least where nothing changes between.
const PLACES: usize = 48;
const FIRST: usize = 8;
const APART_MM: f64 = 1.0;
/// How near (mm) to each other two bodies are close; the second where nothing is as near as the first.
pub(super) const CLOSE_MM: [f64; 2] = [1.0, 4.0];
/// How far beside a bore's own radius it is looked for its wall (parts of [`Bore::wider`]), for one may be thin.
const RINGS: [f64; 7] = [0.02, 0.05, 0.12, 0.25, 0.45, 0.7, 1.0];
/// How many times as far as its guide may be a wall is looked for: between two pairs of those it is that much farther across.
const LOOKED: f64 = 1.5;
/// How far (mm) a part is moved first to look for a wall beside it.
const STEP_MM: f64 = 0.05;
/// In how many directions a wall on both sides is looked for.
const AXES: usize = 8;
/// Where more faces than this pass each other on a way, it is cut in its middle ([`Pair::halfway`]) and looked
/// at in equal steps ([`Pair::places`]).
const CHANGES: usize = 30_000;
/// The most stretches of two bodies that are listed as passing each other ([`Pair::passing`]).
const PASSING: usize = 500_000;
/// In how many pieces the rim of a play is looked at first.
const RIM: usize = 8;
/// At how many distances to the side a room is asked for what is round the part there.
const PLAYS: usize = 8;
/// The most outlines kept at once.
const KEPT: usize = 1000;
/// The most pieces of outline looked at for one slide, and for one place of it.
pub(super) const MAX_WORK: usize = 50_000_000;
pub(super) const PLACE_WORK: usize = MAX_WORK / 8;
/// And at one side of it, for a place where the part gets there.
const PIECE_WORK: usize = MAX_WORK / 512;

/// A part of the still body (`true`) or of the moving one, and the levels (their bits) it is cut at.
type Cut = (bool, usize, [u64; 2]);

/// The levels of a part that are looked at at once, from the first to the last: one, or all between.
pub(super) type Band = (f64, f64);

/// The two bodies in the frame of the axis: the part that slides, along `+z` (`up` = 1) or against
/// it (-1), and what may stop it.
pub(super) struct Pair {
    moving: Vec<Rc<Solid>>,
    still: Vec<Rc<Solid>>,
    up: f64,
    /// How far (mm) from the axis the moving and the still body are read: what lies farther out in one of them
    /// is no material of it.
    keep: [f64; 2],
    /// Which part of the still and which of the moving body come as near to the axis as each other.
    near: Vec<(usize, usize)>,
    /// Only where this bore closes round the axis material of the body that has it counts.
    bore: Option<Bore>,
    /// The levels (their bits) of that body that were asked for it.
    closed: RefCell<BTreeMap<[u64; 2], bool>>,
    /// The walls that it is drawn between, for the part turned ([`Pair::turned_between`]).
    turned: RefCell<BTreeMap<i64, Option<Between>>>,
    cuts: RefCell<BTreeMap<Cut, Option<Rc<Outline>>>>,
    /// What the last answer rests on.
    proofs: RefCell<Vec<Proof>>,
}

/// The bore of a pin about the axis: whether the still body has it, and its radius and that of the pin (mm).
#[derive(Clone, Copy, Debug)]
pub(super) struct Bore {
    pub still: bool,
    pub bore: f64,
    pub pin: f64,
}

impl Bore {
    /// How near (mm) to the pin something beside its bore has to be to hold it as the bore would.
    pub(super) fn close(&self) -> f64 {
        CLOSE_MM[0].min(2.0 / 3.0 * self.pin)
    }

    /// How far (mm) beyond the bore its wall may begin, where that is wider (a counterbore): the pin that gets to it
    /// does not leave the place it is drawn at.
    fn wider(&self) -> f64 {
        (2.0 * self.pin - self.bore).max(self.close())
    }
}

/// A point of the still and the one of the moving part that lies on it at some place and turn, each
/// with the levels at which it is material. The still one is of that member.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(super) struct Proof {
    pub member: usize,
    pub still: (Point, Band),
    pub moving: (Point, Band),
}

/// The walls that a part stands between ([`Pair::stands_between`]).
#[derive(Clone, Debug)]
pub(super) struct Between {
    /// Where the first of the [`AXES`] points (rad): along a flat side ([`Look::flat_side`]), for a guide that lies askew
    /// between two of them is not seen to open.
    first: f64,
    /// How far (mm) apart they are at most in each of the [`AXES`] where others are as good; `None`: it is open there.
    most: [Option<f64>; AXES],
    /// How far (mm) apart they are at most to be its guide, and how much farther away others may be.
    guide: (f64, f64),
    /// Their middle (mm).
    middle: Point,
    /// Where it is open in some axis: whether it goes round something of the other body, and that round something of it
    /// ([`Look::go_round`]).
    round: [bool; 2],
}

/// How far (mm) apart two flat walls that far apart are in an axis so many steps (of half a turn / [`AXES`]) beside the one
/// that lies across them.
fn beside(far: f64, steps: f64) -> f64 {
    let turn = std::f64::consts::PI / AXES as f64 * steps;
    match turn < 0.999 * std::f64::consts::FRAC_PI_2 {
        true => far / turn.cos(),
        false => f64::INFINITY,
    }
}

/// How far (mm) apart walls may be in each axis that are as good as those that are `far` apart in them, as `guide` says: each
/// pair of those by so much farther, or so much away at both sides.
fn as_good(far: &[f64; AXES], (apart, close): (f64, f64)) -> [Option<f64>; AXES] {
    let steps = |a: usize, b: usize| a.abs_diff(b).min(AXES - a.abs_diff(b)) as f64;
    // Two flat walls across an axis, or up to half way to the next one: then nothing is seen farther than they allow.
    let is_wall = |&wall: &usize| {
        // (Farther than so much nothing was looked for.)
        let seen = |k: usize| {
            let most = beside(far[wall], steps(k, wall) + 0.5);
            far[k].min(LOOKED * apart) <= 1.02 * most
        };
        far[wall] <= apart && (0..AXES).all(|k| k == wall || seen(k))
    };
    let walls: Vec<usize> = (0..AXES).filter(is_wall).collect();
    // (Not those that are only seen because of others.)
    let own = |&&wall: &&usize| {
        let mut others = walls.iter().filter(|&&other| other != wall);
        others.all(|&other| far[wall] < 0.96 * beside(far[other], steps(wall, other)))
    };
    let walls: Vec<usize> = walls.iter().filter(own).copied().collect();
    std::array::from_fn(|k| {
        let across = |wall: usize, more: f64| beside(1.0, (steps(k, wall) + more).max(0.0));
        let near = |a: &&usize, b: &&usize| {
            let [a, b] = [a, b].map(|&&wall| far[wall] * across(wall, 0.0));
            a.total_cmp(&b)
        };
        // (What none of them allows is a wall of its own: they need not be flat.)
        let of_them = walls
            .iter()
            .filter(|&&wall| steps(k, wall) < 0.5 * AXES as f64);
        let wall = of_them.min_by(near).copied().unwrap_or(k);
        // (As they go apart, it is as much farther between them there as it is across them.)
        let much = (far[wall] + close).max(2.0 * close);
        let there = far[k] / far[wall].max(f64::MIN_POSITIVE);
        let most = much * there.max(across(wall, -0.5)).min(across(wall, 0.5));
        (far[k] <= apart).then_some(most)
    })
}

/// What a place of the slide is.
#[derive(Clone, Debug, PartialEq)]
pub(super) enum Place {
    /// A wall; the parts that make it where the part is not moved to the side.
    Shut(Vec<usize>),
    /// Turned by the first (rad) and moved aside by so much (mm) nothing is seen in its way.
    Free(f64, Point),
    /// Neither is shown.
    Open,
}

/// A part of the still and one of the moving body side by side, and the levels of the moving and of
/// the still one that are beside each other: where one point lies in both, they meet.
#[derive(Clone, Copy, Debug)]
pub(super) struct Meet {
    pub still: usize,
    pub moving: usize,
    pub levels: (Band, Band),
    /// The levels that these stand for ([`Solid::same_over`]).
    pub all: (Band, Band),
    /// How far (mm) from its rim a point has to lie in both, for what they share round it to be more than a way
    /// may share.
    pub least: f64,
}

pub(super) fn turned([x, y]: Point, by: f64) -> Point {
    let (s, c) = by.sin_cos();
    [x * c - y * s, x * s + y * c]
}

/// How much farther (mm) in both bodies a point has to lie where they share only `high` mm of height: a disc
/// round it has to be more than a way may share. Over 1 mm and more any touch is a wall: what two parts share there
/// is a strip, far longer than it is deep.
fn least(high: f64) -> f64 {
    let disc = |high: f64| (MOTION_CLEARANCE_ALLOWANCE / (std::f64::consts::PI * high)).sqrt();
    (disc(high.max(LEVEL_MM)) - disc(1.0)).max(0.0)
}

/// `open` without the angles `(from, to)`, a full turn on or back.
pub(super) fn without(open: &[Arc], (from, to): Arc) -> Vec<Arc> {
    if to - from >= TAU {
        return Vec::new();
    }
    let mut left = open.to_vec();
    let reach = open.iter().map(|a| (a.0.min(from), a.1.max(to)));
    let (lo, hi) = reach.fold((from, to), |r, a| (r.0.min(a.0), r.1.max(a.1)));
    let first = ((lo - to) / TAU).floor() as i64;
    let last = ((hi - from) / TAU).ceil() as i64;
    for k in first..=last {
        let (a, b) = (from + TAU * k as f64, to + TAU * k as f64);
        left = left
            .into_iter()
            .flat_map(|(x, y)| {
                if b < x || a > y {
                    return vec![(x, y)];
                }
                let mut rest = Vec::new();
                if a > x {
                    rest.push((x, a));
                }
                if b < y {
                    rest.push((b, y));
                }
                rest
            })
            .collect();
    }
    left
}

/// How a body slides: along `+z` (`up` = 1) or against it (-1), `far` mm on and `back` mm the other way, moved
/// to the side by `play` at most, turned by any of `turns` (the moving body's own).
#[derive(Clone, Copy)]
pub(super) struct Slid<'a> {
    pub up: f64,
    pub far: f64,
    pub back: f64,
    pub play: f64,
    pub turns: &'a [Arc],
}

impl Slid<'_> {
    /// Whether the moving `part` may come to the `stop` at all.
    pub(super) fn meet(&self, part: &Extent, stop: &Extent) -> bool {
        let ends = [self.up * self.far, -self.up * self.back];
        let (down, on) = (ends[0].min(ends[1]), ends[0].max(ends[1]));
        let along = part.span.0 + down <= stop.span.1 && stop.span.0 <= part.span.1 + on;
        let play = self.play;
        let round = part.radii.0 <= stop.radii.1 + play && stop.radii.0 <= part.radii.1 + play;
        // (A turn moves no point of the part that comes to the stop farther than this.)
        let turn = self.turns.iter().map(|a| a.0.abs().max(a.1.abs()));
        let aside = play + turn.fold(0.0, f64::max) * part.radii.1.min(stop.radii.1 + play);
        along && round && part.plan.common(&stop.plan) > -aside
    }

    /// How far (mm) `part` slides until it is as high as the `stop`.
    pub(super) fn first(&self, part: &Extent, stop: &Extent) -> f64 {
        let way = if self.up > 0.0 {
            stop.span.0 - part.span.1
        } else {
            part.span.0 - stop.span.1
        };
        way.max(0.0)
    }
}

impl Pair {
    pub(super) fn new(moving: Vec<Rc<Solid>>, still: Vec<Rc<Solid>>, slid: Slid) -> Pair {
        let reach = |side: &[Rc<Solid>]| side.iter().map(|s| s.extent.radii.1).fold(0.0, f64::max);
        let keep = [reach(&moving).min(reach(&still)) + 4.0 * slid.play + 1.0; 2];
        let mut near = Vec::new();
        for (j, stop) in still.iter().enumerate() {
            for (i, part) in moving.iter().enumerate() {
                if slid.meet(&part.extent, &stop.extent) {
                    near.push((j, i));
                }
            }
        }
        Pair {
            moving,
            still,
            up: slid.up,
            keep,
            near,
            bore: None,
            closed: RefCell::default(),
            turned: RefCell::default(),
            cuts: RefCell::default(),
            proofs: RefCell::default(),
        }
    }

    /// The moving parts that may meet the still ones they are listed with, and those.
    pub(super) fn beside(&self) -> impl Iterator<Item = (&Solid, &Solid)> {
        let pair = |&(j, i): &(usize, usize)| (&*self.moving[i], &*self.still[j]);
        self.near.iter().map(pair)
    }

    /// Which part of the machine a part of the still body is.
    pub(super) fn member(&self, still: usize) -> usize {
        self.still[still].member
    }

    /// Points in both bodies that the last answer rests on, where that was [`Place::Shut`].
    pub(super) fn proofs(&self) -> Vec<Proof> {
        self.proofs.take()
    }

    /// How far out (mm) from the axis the two bodies can meet.
    pub(super) fn keep(&self) -> f64 {
        self.keep[0].min(self.keep[1])
    }

    /// The same bodies, but only what lies so near (mm) to the axis in the moving and in the still one.
    /// And of the one with the `bore` only what is as high as that is.
    pub(super) fn within(mut self, near: [f64; 2], bore: Bore) -> Pair {
        self.keep = [0, 1].map(|k| self.keep[k].min(near[k]));
        self.bore = Some(bore);
        self
    }

    /// Whether the bore closes round the pin at the levels of `meet`: its wall begins close to its radius, and the pin
    /// is thicker than any opening in it.
    fn is_in_its_bore(&self, meet: &Meet) -> bool {
        let Some(own @ Bore { still, bore, pin }) = self.bore else {
            return true;
        };
        let (levels, body) = match still {
            true => (meet.all.1, &self.still),
            false => (meet.all.0, &self.moving),
        };
        if let Some(known) = self.closed.borrow().get(&bits(levels)) {
            return *known;
        }
        let walls = body.iter().enumerate().filter_map(|(k, solid)| {
            let same = match levels.0 == levels.1 {
                true => one(solid.same_as(levels.0)),
                false => solid.same_over(levels),
            };
            self.cut(still, k, same)
        });
        let walls: Vec<Rc<Outline>> = walls.collect();
        let closes = |part: f64| {
            let r = bore + part * own.wider();
            let arcs = walls.iter().flat_map(|wall| wall.arcs([0.0; 2], r, 0.0));
            let open = arcs.fold(vec![(0.0, TAU)], |open, arc| without(&open, arc));
            // (What is open over the start of the circle is one opening.)
            let over = |a: &Arc| a.0 == 0.0 || a.1 == TAU;
            let start: f64 = open.iter().filter(|a| over(a)).map(|a| a.1 - a.0).sum();
            let rest = open.iter().filter(|a| !over(a)).map(|a| a.1 - a.0);
            let widest = rest.fold(start, f64::max);
            widest < std::f64::consts::PI && r * (0.5 * widest).sin() < pin
        };
        let closed = RINGS.into_iter().any(closes);
        self.closed.borrow_mut().insert(bits(levels), closed);
        closed
    }

    /// The walls that the part stands between where it is drawn, turned (rad) and moved to the side like this: how far it
    /// gets from the one to the other, there and in their middle (at one of them it is less far). As `guide` ([`Between`])
    /// says. `None`: they are none, or it took too long.
    pub(super) fn stands_between(
        &self,
        (turn, aside): (f64, Point),
        guide: (f64, f64),
    ) -> Option<Between> {
        let mut work = 0;
        let mut look = self.look(self.meets(0.0), (&mut work, PLACE_WORK));
        let most = LOOKED * guide.0;
        let first = turn + look.flat_side();
        let mut walls_of = |at: Point, axis: usize| {
            // (Asked once for a guide.)
            look.most = *look.work + MAX_WORK / 2;
            look.walls_of((turn, at), (first, axis), most).ok()
        };
        let mut middle = aside;
        for axis in [0, AXES / 2, 0, AXES / 2] {
            if let Some([on, back]) = walls_of(middle, axis)? {
                middle = moved(middle, (first, axis), 0.5 * (on - back));
            }
        }
        let mut far = [0.0_f64; AXES];
        for (axis, far) in far.iter_mut().enumerate() {
            for at in [aside, middle] {
                let to = walls_of(at, axis)?;
                let to = to.map_or(f64::INFINITY, |[on, back]| on + back - 2.0 * LEAST_MM);
                *far = far.max(to);
            }
        }
        let most = as_good(&far, guide);
        most.iter().any(Option::is_some).then(|| Between {
            first,
            most,
            guide,
            middle,
            round: match most.iter().any(Option::is_none) {
                true => look.go_round((turn, aside)),
                false => [false; 2],
            },
        })
    }

    /// Those `walls` as they are for the part turned by so many `steps` (of half a turn / [`AXES`]) in the middle between
    /// them, if it can be there.
    fn turned_between(&self, walls: &Between, steps: i64) -> Option<Between> {
        let steps = steps.rem_euclid(2 * AXES as i64);
        if let Some(known) = self.turned.borrow().get(&steps) {
            return known.clone();
        }
        let at = (
            steps as f64 * std::f64::consts::PI / AXES as f64,
            walls.middle,
        );
        let new = self
            .is_free(0.0, at)
            .then(|| self.stands_between(at, walls.guide));
        let new = new.flatten();
        self.turned.borrow_mut().insert(steps, new.clone());
        new
    }

    /// Whether any of those `walls` still holds it at `s`, not moved to the side.
    pub(super) fn is_by_a_wall(&self, s: f64, walls: &Between) -> bool {
        let mut work = 0;
        let mut look = self.look(self.meets(s), (&mut work, PLACE_WORK));
        let mut axes = (0..AXES).filter(|&k| walls.most[k].is_some());
        axes.any(|k| look.is_held((0.0, [0.0; 2]), walls, (k, k)))
    }

    /// Whether it stands between those `walls` wherever it is seen to get at `s` at one of `turns` in a room of
    /// `play` mm to the side ([`Look::is_between`]).
    pub(super) fn stays_between(
        &self,
        s: f64,
        (turns, play): (&[Arc], f64),
        walls: &Between,
        work: &mut usize,
    ) -> bool {
        let mut look = self.look(self.meets(s), (work, PLACE_WORK));
        let mut axis = 0;
        if !look.is_between((0.0, [0.0; 2]), walls, &mut axis) {
            return false;
        }
        // (Less far than that to the side it stands as it is drawn.)
        let close = walls.guide.1;
        for k in 0..PLAYS {
            let r = close + (play - close) * k as f64 / PLAYS as f64;
            let mut shut = true;
            for piece in 0..RIM {
                look.most = *look.work + PIECE_WORK;
                match look.rim_of(turns, r, piece..piece + 1) {
                    Place::Free(turn, at) => {
                        look.most = *look.work + PLACE_WORK;
                        // (Or as they are for the part turned so.)
                        let turned = || self.turned_between(walls, turned_by(turn));
                        if !look.is_between((turn, at), walls, &mut axis)
                            && !turned()
                                .is_some_and(|walls| look.is_in((turn, at), &walls, 0, &mut axis))
                        {
                            return false;
                        }
                        shut = false;
                    }
                    Place::Shut(_) => {}
                    Place::Open => shut = false,
                }
            }
            // (Beyond it does not get here.)
            if shut {
                break;
            }
        }
        true
    }

    /// The outlines of the parts beside each other at `s`: where those are the same, all is.
    pub(super) fn section(&self, s: f64) -> Vec<(Rc<Outline>, Rc<Outline>)> {
        let meets = self.meets(s);
        meets.iter().filter_map(|m| self.outlines(m)).collect()
    }

    /// Whether anything of the pin is beside the bore at `s`.
    pub(super) fn is_in_a_bore(&self, s: f64) -> bool {
        self.meets(s).iter().any(|meet| {
            let pin = |(moving, still): (Rc<Outline>, Rc<Outline>)| {
                let of = if self.bore.is_some_and(|of| of.still) {
                    moving
                } else {
                    still
                };
                of.depth([0.0; 2]) > 0.0
            };
            self.is_in_its_bore(meet) && self.outlines(meet).is_some_and(pin)
        })
    }

    /// Whether it is this pin that stands in this bore as it is drawn, whether or not that is open to a side: the one
    /// body fills most of a circle inside the pin and little of one round it, the other one most of a circle round the
    /// bore and nothing of one inside it. (A tenth of the radius off: a coarse mesh is that near to it.)
    pub(super) fn is_a_pin(&self, of: Bore) -> bool {
        let part = |wall: &Outline, r: f64| -> f64 {
            let arcs = wall.arcs([0.0; 2], r, 0.0);
            arcs.iter().map(|a| a.1 - a.0).sum::<f64>() / TAU
        };
        self.section(0.0).iter().any(|(moving, still)| {
            let (pin, bore) = match of.still {
                true => (moving, still),
                false => (still, moving),
            };
            let rings = RINGS.map(|by| part(bore, of.bore + by * of.wider()));
            part(pin, 0.8 * of.pin) > 0.5
                && part(pin, 1.1 * of.pin) < 0.25
                && rings.into_iter().any(|part| part > 0.5)
                && part(bore, 0.9 * of.pin) == 0.0
        })
    }

    /// From now on it slides along `+z` (1) or against it (-1).
    pub(super) fn face(&mut self, up: f64) {
        self.up = up;
    }

    /// Whether one of `proofs` rests on what already lies in the other body where the part stands: that is no
    /// wall.
    pub(super) fn at_rest(&self, proofs: &[Proof]) -> bool {
        let here = (&[(0.0, 0.0)][..], 0.0);
        let stands = self.at(0.0, here, (&mut 0, PLACE_WORK));
        self.proofs.take();
        if !matches!(stands, Place::Shut(_)) {
            return false;
        }
        let lies = |proof: &Proof, &(j, i): &(usize, usize)| {
            let (point, (lo, hi)) = proof.moving;
            let level = one(0.5 * (lo + hi));
            let of = |still, k| self.cut(still, k, level).map_or(0.0, |o| o.depth(point));
            of(false, i) > 0.0 && of(true, j) > 0.0
        };
        let old = |proof: &Proof| self.near.iter().any(|pair| lies(proof, pair));
        proofs.iter().any(old)
    }

    /// Both outlines of `meet`, the moving one first.
    pub(super) fn outlines(&self, meet: &Meet) -> Option<(Rc<Outline>, Rc<Outline>)> {
        let part = self.cut(false, meet.moving, meet.levels.0)?;
        Some((part, self.cut(true, meet.still, meet.levels.1)?))
    }

    fn cut(&self, still: bool, k: usize, levels: Band) -> Option<Rc<Outline>> {
        let at = (still, k, bits(levels));
        if let Some(known) = self.cuts.borrow().get(&at) {
            return known.clone();
        }
        let solid = if still {
            &self.still[k]
        } else {
            &self.moving[k]
        };
        let new = solid
            .over(levels, self.keep[usize::from(still)])
            .map(Rc::new);
        let mut cuts = self.cuts.borrow_mut();
        if cuts.len() >= KEPT {
            cuts.clear();
        }
        cuts.insert(at, new.clone());
        new
    }

    /// The parts that come beside each other between `from` and `to` (mm) of the slide, with every
    /// two stretches between their level faces that do; `None`: they are too many.
    pub(super) fn passing(&self, (from, to): (f64, f64)) -> Option<Vec<Meet>> {
        let mut out = Vec::new();
        for &(j, i) in &self.near {
            let (stop, part) = (&self.still[j], &self.moving[i]);
            let (owns, others) = (stretches(part), stretches(stop));
            if out.len() + owns.len() * others.len() > PASSING {
                return None;
            }
            for &own in &owns {
                for &other in &others {
                    // Where on the slide the two are beside each other, and a level there.
                    let ways = [(other.0 - own.1) * self.up, (other.1 - own.0) * self.up];
                    let (a, b) = (ways[0].min(ways[1]), ways[0].max(ways[1]));
                    let (a, b) = (a.max(from), b.min(to));
                    if a > b {
                        continue;
                    }
                    let by = 0.5 * (a + b) * self.up;
                    let (lo, hi) = (other.0.max(own.0 + by), other.1.min(own.1 + by));
                    if hi - lo > LEVEL_MM {
                        let u = 0.5 * (lo + hi);
                        out.push(Meet {
                            still: j,
                            moving: i,
                            levels: (one(part.same_as(u - by)), one(stop.same_as(u))),
                            all: (one(u - by), one(u)),
                            least: 0.0,
                        });
                    }
                }
            }
        }
        Some(out)
    }

    /// The places of the slide `from..=to` (mm) worth looking at, those from `met` on first: between
    /// two of them where faces of the two pass each other nothing changes for bodies of straight walls.
    pub(super) fn places(&self, (from, to): (f64, f64), met: f64) -> Vec<f64> {
        // (Of too many faces none is asked where it passes: places as far from each other then.)
        let even = |k: usize| from + (to - from) * k as f64 / PLACES as f64;
        let mut at = match self.many() {
            true => (0..=PLACES).map(even).chain([met]).collect(),
            false => self.changes((from, to)),
        };
        at.extend([from, to]);
        at.retain(|s| (from..=to).contains(s));
        at.sort_by(f64::total_cmp);
        at.dedup_by(|b, a| *b - *a <= 1e-6);
        let mut out = within(&at, PLACES, Some(met));
        let order = |s: &f64| {
            if *s < met {
                (true, met - s)
            } else {
                (false, s - met)
            }
        };
        out.sort_by(|a, b| {
            let (a, b) = (order(a), order(b));
            a.0.cmp(&b.0).then(a.1.total_cmp(&b.1))
        });
        out
    }

    /// Whether more faces of the two bodies pass each other than are listed ([`CHANGES`]).
    fn many(&self) -> bool {
        let faces = |of: &Solid| of.levels.len() + 2;
        let pairs = self.near.iter();
        let most = pairs.map(|&(j, i)| faces(&self.still[j]) * faces(&self.moving[i]));
        most.sum::<usize>() > CHANGES
    }

    /// Where between `from` and `to` (mm) of the slide faces of the two bodies pass each other.
    fn changes(&self, (from, to): (f64, f64)) -> Vec<f64> {
        let mut at = Vec::new();
        for &(j, i) in &self.near {
            for e in heights(&self.still[j]) {
                let passes = heights(&self.moving[i]).map(|c| (e - c) * self.up);
                at.extend(passes.filter(|s| (from..=to).contains(s)));
            }
        }
        at
    }

    /// The middle, across the axis, of where the two bodies lie close to each other as they stand:
    /// what holds the one on the other is round it.
    pub(super) fn close(&self) -> Option<Point> {
        let mut gaps: Vec<(f64, Point)> = Vec::new();
        for (part, stop) in (self.meets(0.0).iter()).filter_map(|m| self.outlines(m)) {
            for (of, other) in [(&part, &stop), (&stop, &part)] {
                // (Near the rim of what is read nothing is known of what lies beyond.)
                let known = |p: &&Point| p[0].hypot(p[1]) + CLOSE_MM[1] < self.keep();
                let marks = of.marks.iter().filter(known);
                gaps.extend(marks.map(|p| (other.depth(*p).abs(), *p)));
            }
        }
        CLOSE_MM.into_iter().find_map(|most| {
            let near = gaps.iter().filter(|g| g.0 <= most).map(|g| g.1);
            let ends = near.fold(None, |ends: Option<(Point, Point)>, p| {
                let (lo, hi) = ends.unwrap_or((p, p));
                Some((
                    [0, 1].map(|i| lo[i].min(p[i])),
                    [0, 1].map(|i| hi[i].max(p[i])),
                ))
            });
            let (lo, hi) = ends?;
            Some([0, 1].map(|i| 0.5 * (lo[i] + hi[i])))
        })
    }

    /// The parts beside each other once the part has slid `s`, with the levels there: each two at the
    /// level that says most, then those that are left.
    fn meets(&self, s: f64) -> Vec<Meet> {
        let by = s * self.up;
        let mut out: Vec<(usize, Meet)> = Vec::new();
        for &(j, i) in &self.near {
            let (stop, part) = (&self.still[j], &self.moving[i]);
            let lo = stop.extent.span.0.max(part.extent.span.0 + by);
            let hi = stop.extent.span.1.min(part.extent.span.1 + by);
            if hi - lo <= LEVEL_MM {
                continue;
            }
            let mut at = vec![lo, hi];
            at.extend(part.levels.iter().map(|u| u + by));
            at.extend(&stop.levels);
            at.retain(|u| (lo..=hi).contains(u));
            at.sort_by(f64::total_cmp);
            let mut known: Vec<(Band, Band)> = Vec::new();
            let levels = self.fresh((part, by), stop).into_iter();
            for u in levels.chain(within(&at, LEVELS, None)) {
                let levels = (one(part.same_as(u - by)), one(stop.same_as(u)));
                if !known.contains(&levels) {
                    let all = (one(u - by), one(u));
                    let meet = Meet {
                        still: j,
                        moving: i,
                        levels,
                        all,
                        least: least(high(part, stop, all, (by, by))),
                    };
                    out.push((known.len(), meet));
                    known.push(levels);
                }
            }
        }
        out.sort_by_key(|m| m.0);
        out.into_iter().map(|m| m.1).collect()
    }

    /// The middles of the stretches in which the `part`, moved by `by`, has just come beside the `stop`:
    /// from a face of the one to the next one, of the other, that has passed it; the shortest first.
    fn fresh(&self, (part, by): (&Solid, f64), stop: &Solid) -> Vec<f64> {
        let mut at: Vec<(f64, bool)> = heights(part).map(|u| (u + by, true)).collect();
        at.extend(heights(stop).map(|u| (u, false)));
        at.sort_by(|a, b| a.0.total_cmp(&b.0).then(a.1.cmp(&b.1)));
        let order = if self.up > 0.0 {
            (false, true)
        } else {
            (true, false)
        };
        let new = at.windows(2).filter(|w| (w[0].1, w[1].1) == order);
        let mut new: Vec<(f64, f64)> = new.map(|w| (w[0].0, w[1].0)).collect();
        new.retain(|(a, b)| b - a > LEVEL_MM);
        new.sort_by(|p, q| {
            let long = |w: &(f64, f64)| w.1 - w.0;
            long(p).total_cmp(&long(q)).then(p.0.total_cmp(&q.0))
        });
        new.truncate(FRESH);
        new.into_iter().map(|(a, b)| 0.5 * (a + b)).collect()
    }

    /// The parts beside each other all the way from `from` to `to` (mm) of the slide: a level of one
    /// of them, and of the other all those that it passes.
    fn lasting(&self, (from, to): (f64, f64)) -> Vec<Meet> {
        let by = [from * self.up, to * self.up];
        let by = (by[0].min(by[1]), by[0].max(by[1]));
        let mut out: Vec<(usize, Meet)> = Vec::new();
        for &(j, i) in &self.near {
            let (stop, part) = (&self.still[j], &self.moving[i]);
            let (own, other) = (part.extent.span, stop.extent.span);
            let mut known: Vec<(Band, Band)> = Vec::new();
            let mut add =
                |(lo, hi): Band, faces: Vec<f64>, levels: &dyn Fn(f64) -> (Band, Band)| {
                    if hi - lo <= LEVEL_MM {
                        return;
                    }
                    let mut at = faces;
                    at.retain(|u| (lo..=hi).contains(u));
                    at.extend([lo, hi]);
                    at.sort_by(f64::total_cmp);
                    for u in within(&at, LEVELS / 2, None) {
                        let all = levels(u);
                        let levels = (part.same_over(all.0), stop.same_over(all.1));
                        if !known.contains(&levels) {
                            let meet = Meet {
                                still: j,
                                moving: i,
                                levels,
                                all,
                                least: least(high(part, stop, all, by)),
                            };
                            out.push((known.len(), meet));
                            known.push(levels);
                        }
                    }
                };
            let faces = |of: &Solid, by: f64| of.levels.iter().map(|u| u + by).collect::<Vec<_>>();
            add(
                (own.0.max(other.0 - by.0), own.1.min(other.1 - by.1)),
                [faces(part, 0.0), faces(stop, -by.0), faces(stop, -by.1)].concat(),
                &|u| (one(u), (u + by.0, u + by.1)),
            );
            add(
                (other.0.max(own.0 + by.1), other.1.min(own.1 + by.0)),
                [faces(stop, 0.0), faces(part, by.0), faces(part, by.1)].concat(),
                &|u| ((u - by.1, u - by.0), one(u)),
            );
        }
        out.sort_by_key(|m| m.0);
        out.into_iter().map(|m| m.1).collect()
    }

    /// Whether every place between `inner` and `outer` (mm) to the side is shut at `s` at each of `turns`.
    pub(super) fn between(
        &self,
        s: f64,
        (turns, inner, outer): (&[Arc], f64, f64),
        (work, most): (&mut usize, usize),
    ) -> Place {
        let mut look = self.look(self.meets(s), (work, most));
        look.shut(turns, (inner, outer))
    }

    /// Whether every place at most `play` to the side is shut all the way from `from` to `to` (mm) of
    /// the slide at each of `turns`: `rim`: only those just so far to the side.
    pub(super) fn all_along(
        &self,
        way: (f64, f64),
        (turns, play, rim): (&[Arc], f64, bool),
        (work, most): (&mut usize, usize),
    ) -> Place {
        let mut look = self.look(self.lasting(way), (work, most));
        if rim {
            look.rim(turns, play)
        } else {
            look.shut(turns, (0.0, play))
        }
    }

    /// Where between `from` and `to` (mm) of the slide to cut it in two: between two places where
    /// faces of the bodies pass each other, as near to the middle as can be.
    pub(super) fn halfway(&self, (from, to): (f64, f64)) -> f64 {
        let middle = 0.5 * (from + to);
        if self.many() {
            return middle;
        }
        let mut at = self.changes((from, to));
        at.extend([from, to]);
        at.sort_by(f64::total_cmp);
        let between = at.windows(2).filter(|w| w[1] - w[0] > 2.0 * LEVEL_MM);
        let off = |s: &f64| (s - middle).abs();
        let best = between.map(|w| {
            if (w[0]..=w[1]).contains(&middle) {
                middle
            } else {
                0.5 * (w[0] + w[1])
            }
        });
        best.min_by(|a, b| off(a).total_cmp(&off(b)))
            .unwrap_or(middle)
    }

    /// Whether the slide is shut at `s` for a part turned by any of `turns` and moved to the side by
    /// up to `play`. `work` counts what has been looked at; it may grow by `most`.
    pub(super) fn at(
        &self,
        s: f64,
        (turns, play): (&[Arc], f64),
        (work, most): (&mut usize, usize),
    ) -> Place {
        self.shut_by(self.meets(s), (turns, play), (work, most))
    }

    /// Whether nothing is seen in the way at `s` of a part that is turned and moved to the side like this.
    pub(super) fn is_free(&self, s: f64, (turn, aside): (f64, Point)) -> bool {
        let mut work = 0;
        let mut look = self.look(self.meets(s), (&mut work, PLACE_WORK));
        look.is_met(turn, aside) == Ok(false)
    }

    /// Whether the part `stop` alone is in the way at `s` at each of `turns` of a part that is not
    /// moved to the side.
    pub(super) fn alone(&self, stop: usize, s: f64, turns: &[Arc], work: &mut usize) -> bool {
        let mut meets = self.meets(s);
        meets.retain(|m| self.member(m.still) == stop);
        let shut = self.shut_by(meets, (turns, 0.0), (work, PLACE_WORK));
        matches!(shut, Place::Shut(by) if !by.is_empty())
    }

    fn shut_by(
        &self,
        meets: Vec<Meet>,
        (turns, play): (&[Arc], f64),
        work: (&mut usize, usize),
    ) -> Place {
        self.look(meets, work).shut(turns, (0.0, play))
    }

    fn look<'a>(&'a self, meets: Vec<Meet>, (work, most): (&'a mut usize, usize)) -> Look<'a> {
        *work += self.near.len();
        self.proofs.take();
        let mut meets = meets;
        meets.retain(|meet| self.is_in_its_bore(meet));
        Look {
            pair: self,
            shapes: meets.iter().map(|_| OnceCell::new()).collect(),
            meets,
            cut: BTreeSet::new(),
            known: Vec::new(),
            most: *work + most,
            work,
            deepest: None,
        }
    }
}

/// How high (mm) at least both parts go on without a level face round the levels `all` of theirs, the first one
/// moved up by any of `by`.
fn high(part: &Solid, stop: &Solid, all: (Band, Band), by: (f64, f64)) -> f64 {
    let (own, other) = (round_it(part, all.0), round_it(stop, all.1));
    let both = |by: f64| (own.1 + by).min(other.1) - (own.0 + by).max(other.0);
    both(by.0).min(both(by.1))
}

/// From which to which of its level faces a part goes on without one round the `levels`.
fn round_it(part: &Solid, levels: Band) -> Band {
    let below = part.levels.partition_point(|u| *u <= levels.0);
    let above = part.levels.partition_point(|u| *u < levels.1);
    let span = part.extent.span;
    let below = below.checked_sub(1).map_or(span.0, |k| part.levels[k]);
    let above = part.levels.get(above).copied().unwrap_or(span.1);
    (below.max(span.0), above.min(span.1))
}

/// One level by itself.
fn one(level: f64) -> Band {
    (level, level)
}

fn bits(levels: Band) -> [u64; 2] {
    [levels.0.to_bits(), levels.1.to_bits()]
}

/// The heights at which a part begins, ends or has a level face.
fn heights(part: &Solid) -> impl Iterator<Item = f64> + '_ {
    let ends = [part.extent.span.0, part.extent.span.1];
    let all = part.levels.iter().copied().chain(ends);
    all.filter(|u| u.is_finite())
}

/// The stretches between two of [`heights`], long ones cut up.
fn stretches(part: &Solid) -> Vec<(f64, f64)> {
    let mut at: Vec<f64> = heights(part).collect();
    at.sort_by(f64::total_cmp);
    let mut out = Vec::new();
    for w in at.windows(2).filter(|w| w[1] - w[0] > LEVEL_MM) {
        let middle = 0.5 * (w[0] + w[1]);
        // (Walls that all stand upright are the same all along.)
        let n = if part.same_as(middle) == part.same_as(w[0] + 0.3 * (w[1] - w[0])) {
            1
        } else {
            LEVELS
        };
        let at = |k: usize| w[0] + (w[1] - w[0]) * k as f64 / n as f64;
        out.extend((0..n).map(|k| (at(k), at(k + 1))));
    }
    out
}

/// Middles of the stretches between the sorted `ends`, of the longest ones first, no more than
/// `most`; a long one has several. The [`FIRST`] ones past `from` are among them.
fn within(ends: &[f64], most: usize, from: Option<f64>) -> Vec<f64> {
    let gaps = ends.windows(2).map(|w| (w[0], w[1]));
    let mut gaps: Vec<(f64, f64)> = gaps.filter(|g| g.1 - g.0 > LEVEL_MM).collect();
    let past = from.map_or(gaps.len(), |from| gaps.partition_point(|g| g.1 <= from));
    let first: Vec<(f64, f64)> = gaps.drain(past..).collect();
    let (first, rest) = first.split_at(first.len().min(FIRST));
    gaps.extend(rest);
    gaps.sort_by(|p, q| {
        (q.1 - q.0)
            .total_cmp(&(p.1 - p.0))
            .then(p.0.total_cmp(&q.0))
    });
    gaps.splice(0..0, first.iter().copied());
    gaps.truncate(most);
    let spare = (most / gaps.len().max(1)).clamp(1, 5);
    let parts = |&(a, b): &(f64, f64)| {
        let n = (((b - a) / APART_MM).ceil() as usize).clamp(1, spare);
        // (On round numbers, so that a part is cut at the same levels beside each of the others.)
        let grid = ((b - a) / (2 * n) as f64).log2().floor().exp2();
        let round = move |u: f64| (u / grid).round() * grid;
        (0..n).map(move |k| round(a + (b - a) * (k as f64 + 0.5) / n as f64))
    };
    gaps.iter().flat_map(parts).collect()
}

/// A point that lies in both bodies, for so much (mm) all round.
#[derive(Clone, Copy)]
struct Common {
    meet: usize,
    at: Point,
    /// Beyond [`Meet::least`].
    depth: f64,
}

/// What [`Look::common`] saw.
enum Seen {
    /// The point deepest in both, or one deep enough.
    Point(Common),
    Nothing,
    /// It took too long.
    Short,
}

/// A question about one place that took too long.
#[derive(Clone, Copy, Debug, PartialEq)]
struct Short;

/// How far (mm) `p` lies to the left of the line from `a` to `b`.
fn side(a: Point, b: Point, p: Point) -> f64 {
    let [x, y] = [b[0] - a[0], b[1] - a[1]];
    (x * (p[1] - a[1]) - y * (p[0] - a[0])) / x.hypot(y).max(f64::MIN_POSITIVE)
}

/// The corners of the convex hull of some points, leftwards round it.
fn hull(mut points: Vec<Point>) -> Vec<Point> {
    points.sort_by(|a, b| a[0].total_cmp(&b[0]).then(a[1].total_cmp(&b[1])));
    points.dedup();
    let mut out: Vec<Point> = Vec::new();
    for way in 0..2 {
        let from = out.len();
        for &p in &points {
            while out.len() > from + 1 && side(out[out.len() - 2], out[out.len() - 1], p) <= 0.0 {
                out.pop();
            }
            out.push(p);
        }
        // (The last one begins the way back.)
        out.pop();
        if way == 0 {
            points.reverse();
        }
    }
    out
}

/// By how many of the steps from one of the [`AXES`] to the next a part is turned by `turn` (rad).
fn turned_by(turn: f64) -> i64 {
    (turn / std::f64::consts::PI * AXES as f64).round() as i64
}

/// `at`, so far (mm) along one of the [`AXES`], the first of which points there (rad).
fn moved(at: Point, (first, axis): (f64, usize), by: f64) -> Point {
    let (y, x) = (first + std::f64::consts::PI * axis as f64 / AXES as f64).sin_cos();
    [at[0] + by * x, at[1] + by * y]
}

/// Both outlines of a [`Meet`], the moving one first.
type Shapes = Option<(Rc<Outline>, Rc<Outline>)>;

/// One place of the slide.
struct Look<'a> {
    pair: &'a Pair,
    meets: Vec<Meet>,
    shapes: Vec<OnceCell<Shapes>>,
    /// The outlines in them, as [`Pair::cuts`] has them.
    cut: BTreeSet<Cut>,
    /// Points that settled something, the last one first.
    known: Vec<Common>,
    work: &'a mut usize,
    /// The most `work` may become here.
    most: usize,
    /// How deep (mm) any point can lie in both bodies, once that was looked up.
    deepest: Option<f64>,
}

/// A square of places: its middle, half its side, and the angles still open there.
struct Square {
    middle: Point,
    half: f64,
    open: Vec<Arc>,
}

impl Look<'_> {
    /// Whether all places from `inner` to `play` (mm) to the side are shut.
    fn shut(&mut self, turns: &[Arc], (inner, play): (f64, f64)) -> Place {
        let mut by: Vec<usize> = Vec::new();
        // (The largest first: a way through is seen before its edge is searched.)
        let mut left = VecDeque::from([Square {
            middle: [0.0; 2],
            half: play,
            open: turns.to_vec(),
        }]);
        while let Some(Square { middle, half, open }) = left.pop_front() {
            let far = middle[0].hypot(middle[1]);
            let round = half * std::f64::consts::SQRT_2;
            // (Its nearest place to the middle.)
            let off = middle.map(|v| (v.abs() - half).max(0.0));
            let end = middle.map(|v| v.abs() + half);
            if off[0].hypot(off[1]) > play || end[0].hypot(end[1]) < inner {
                continue;
            }
            let mut found = Vec::new();
            let (open, free) = self.settle(middle, round, open, &mut found);
            // (A free angle seen beside the play is none of the part's.)
            if let Some(turn) = free.filter(|_| (inner..=play).contains(&far)) {
                return Place::Free(turn, middle);
            }
            if off == [0.0; 2] {
                by.extend(&found);
            }
            if open.is_empty() {
                continue;
            }
            if half < FINE_MM || *self.work > self.most {
                return Place::Open;
            }
            let h = 0.5 * half;
            for (x, y) in [(1.0, 1.0), (-1.0, 1.0), (-1.0, -1.0), (1.0, -1.0)] {
                let part = Square {
                    middle: [middle[0] + x * h, middle[1] + y * h],
                    half: h,
                    open: open.clone(),
                };
                if h > play / 32.0 {
                    left.push_back(part);
                } else {
                    left.push_front(part);
                }
            }
        }
        by.sort_unstable();
        by.dedup();
        Place::Shut(by)
    }

    /// [`Self::shut`] for the places just `play` to the side.
    fn rim(&mut self, turns: &[Arc], play: f64) -> Place {
        self.rim_of(turns, play, 0..RIM)
    }

    /// Whether something is in its way, turned and moved to the side like this. `Err`: it took too long.
    fn is_met(&mut self, turn: f64, aside: Point) -> Result<bool, Short> {
        match self.common(turn, aside, LEAST_MM) {
            Seen::Point(_) => Ok(true),
            Seen::Nothing => Ok(false),
            Seen::Short => Err(Short),
        }
    }

    /// How far (mm) along that axis the part, turned and moved to the side like this, meets a wall, and how far back
    /// another one, if no more than `most` together.
    fn walls_of(
        &mut self,
        (turn, aside): (f64, Point),
        axis: (f64, usize),
        most: f64,
    ) -> Result<Option<[f64; 2]>, Short> {
        let mut to = [0.0; 2];
        for k in 0..2 {
            let mut is_met = |by: f64| {
                let by = if k == 0 { by } else { -by };
                self.is_met(turn, moved(aside, axis, by))
            };
            let most = most - to[0];
            // (In steps that get longer: 1, 2, 3, 4, 5, 7, 9, 13, … and the last one.)
            let next = |k: &usize| Some(k + 1.max(k.next_power_of_two() / 4));
            let steps = std::iter::successors(Some(1), next).map(|k| k as f64 * STEP_MM);
            let (mut free, mut wall) = (0.0, None);
            for by in steps.take_while(|by| *by < most).chain([most]) {
                if is_met(by)? {
                    wall = Some(by);
                    break;
                }
                free = by;
            }
            let Some(mut wall) = wall else {
                return Ok(None);
            };
            while wall - free > FINE_MM {
                let half = 0.5 * (free + wall);
                match is_met(half)? {
                    true => wall = half,
                    false => free = half,
                }
            }
            to[k] = wall;
        }
        Ok(Some(to))
    }

    /// Whether the part, turned and moved to the side like this, is between two walls in that axis that are no farther apart
    /// than those that are as good as `walls`, of which `was` was there; if those hold it in that one at all.
    fn is_held(
        &mut self,
        (turn, aside): (f64, Point),
        walls: &Between,
        (axis, was): (usize, usize),
    ) -> bool {
        let Some(most) = walls.most[was] else {
            return true;
        };
        // (What touches them lies in them by a little; and a wall may lie a little less across.)
        let most = 1.02 * most + 2.0 * LEAST_MM;
        let axis = (walls.first, axis);
        let to = moved([0.0; 2], axis, 1.0);
        let middle: f64 = (0..2).map(|i| (walls.middle[i] - aside[i]) * to[i]).sum();
        // Any two that are no farther apart do: where those of its guide are, or at one of them, or in their middle.
        let step = STEP_MM.min(0.25 * most);
        for on in [middle + 0.5 * most, step, most - step, 0.5 * most] {
            let on = on.max(step).min(most - step);
            let mut is_met = |by: f64| self.is_met(turn, moved(aside, axis, by));
            if is_met(on) == Ok(true) && is_met(on - most) == Ok(true) {
                return true;
            }
        }
        matches!(self.walls_of((turn, aside), axis, most), Ok(Some(_)))
    }

    /// Whether it is still between those `walls`: held in every axis in which they hold it as it is drawn, or in every one
    /// of these as it turned with the part. `first`: the axis to ask first, and the last one asked.
    fn is_between(&mut self, at: (f64, Point), walls: &Between, first: &mut usize) -> bool {
        let by = turned_by(at.0);
        self.is_in(at, walls, 0, first) || (by != 0 && self.is_in(at, walls, by, first))
    }

    /// [`Self::is_between`] for those `walls` turned by so many steps from one of the [`AXES`] to the next.
    fn is_in(&mut self, at: (f64, Point), walls: &Between, by: i64, first: &mut usize) -> bool {
        let start = *first;
        let mut axes = (0..AXES).map(|k| (start + k) % AXES);
        let is_held = axes.all(|k| {
            *first = k;
            let was = (k as i64 - by).rem_euclid(AXES as i64) as usize;
            self.is_held(at, walls, (k, was))
        });
        is_held
            && (walls.round == [false; 2] || {
                let now = self.go_round(at);
                (0..2).all(|k| !walls.round[k] || now[k])
            })
    }

    /// Where the longest flat side of the part points (rad), as it is drawn; where it is round, that of what is beside it.
    fn flat_side(&mut self) -> f64 {
        let mut longest = [(0.0, 0.0); 2];
        let mut wide = 0.0_f64;
        for k in 0..self.meets.len() {
            if let Some((part, stop)) = self.shapes(k) {
                wide = wide.max(part.plan.wide());
                for (longest, of) in longest.iter_mut().zip([part.clone(), stop]) {
                    let side = of.longest(&part.plan, CLOSE_MM[1]);
                    *longest = side.filter(|side| side.0 > longest.0).unwrap_or(*longest);
                }
            }
        }
        let flat = longest.iter().find(|side| side.0 > 0.3 * wide);
        flat.unwrap_or(&longest[0]).1
    }

    /// Whether the part, turned and moved to the side like this, goes round something of the other body, as a clip does
    /// round its bar, and whether that goes round something of the part: a point of the one lies between two of the other.
    fn go_round(&mut self, (turn, aside): (f64, Point)) -> [bool; 2] {
        let (mut own, mut other) = (Vec::new(), Vec::new());
        for k in 0..self.meets.len() {
            if let Some((part, stop)) = self.shapes(k) {
                own.extend(part.marks.iter().map(|p| {
                    let [x, y] = turned(*p, turn);
                    [x + aside[0], y + aside[1]]
                }));
                other.extend(stop.marks.iter().copied());
            }
        }
        *self.work += own.len() + other.len();
        [(&own, &other), (&other, &own)].map(|(round, of)| {
            let hull = hull(round.clone());
            let inside = |p: &Point| {
                let mut edges = hull.iter().zip(hull.iter().cycle().skip(1));
                hull.len() > 2 && edges.all(|(a, b)| side(*a, *b, *p) > LEAST_MM)
            };
            of.iter().any(inside)
        })
    }

    /// [`Self::rim`] for some of the [`RIM`] pieces of it.
    fn rim_of(&mut self, turns: &[Arc], play: f64, pieces: std::ops::Range<usize>) -> Place {
        // (Pieces of the circle: where the middle of each lies on it, and half as long as it is.)
        let half = std::f64::consts::PI / RIM as f64;
        let mut left: VecDeque<(f64, f64, Vec<Arc>)> = pieces
            .map(|k| (2.0 * half * k as f64, half, turns.to_vec()))
            .collect();
        let mut by = Vec::new();
        while let Some((at, half, open)) = left.pop_front() {
            let (s, c) = at.sin_cos();
            let middle = [play * c, play * s];
            let (open, free) = self.settle(middle, play * half, open, &mut by);
            if let Some(turn) = free {
                return Place::Free(turn, middle);
            }
            if open.is_empty() {
                continue;
            }
            if play * half < FINE_MM || *self.work > self.most {
                return Place::Open;
            }
            let half = 0.5 * half;
            for at in [at + half, at - half] {
                // (The large ones all round first: a way through is seen before its edge is searched. Then one
                // after the other: what shuts a small one often shuts the next.)
                if half > std::f64::consts::PI / (4 * RIM) as f64 {
                    left.push_back((at, half, open.clone()));
                } else {
                    left.push_front((at, half, open.clone()));
                }
            }
        }
        by.sort_unstable();
        by.dedup();
        Place::Shut(by)
    }

    /// What of `open` is left at the places within `round` of `aside`; the parts that shut the rest
    /// go to `by`. With the first angle at which nothing at all is seen in the way at `aside`.
    fn settle(
        &mut self,
        aside: Point,
        round: f64,
        mut open: Vec<Arc>,
        by: &mut Vec<usize>,
    ) -> (Vec<Arc>, Option<f64>) {
        // (The other ones are looked at in one turn only, and that costs less.)
        for known in self.known.iter().take(AGAIN).copied().collect::<Vec<_>>() {
            if open.is_empty() {
                return (open, None);
            }
            self.shuts(&known, aside, round, &mut open, by);
        }
        let need = round.max(LEAST_MM);
        for _ in 0..TRIES {
            let widest = open
                .iter()
                .copied()
                .max_by(|a, b| (a.1 - a.0).total_cmp(&(b.1 - b.0)));
            let Some((from, to)) = widest else { break };
            let turn = 0.5 * (from + to);
            // (What nothing can do is not searched for: any point says as much then.)
            let deepest = self.deepest();
            let common = match self.common(turn, aside, need.min(deepest)) {
                Seen::Point(common) => common,
                Seen::Nothing => return (open, Some(turn)),
                Seen::Short => break,
            };
            // (What is too little here may do for a smaller stretch.)
            self.known.insert(0, common);
            self.known.truncate(KNOWN);
            if common.depth < 0.6 * need || !self.shuts(&common, aside, round, &mut open, by) {
                break;
            }
        }
        (open, None)
    }

    /// How deep (mm) at most a point can lie in both bodies: as deep as in the middle of the thinner one.
    fn deepest(&mut self) -> f64 {
        if let Some(known) = self.deepest {
            return known;
        }
        let mut deepest = f64::INFINITY;
        if self.meets.len() <= FEW {
            deepest = LEAST_MM;
            for k in 0..self.meets.len() {
                if let Some((part, stop)) = self.shapes(k) {
                    let core = |of: &Outline| of.cores().first().map_or(0.0, |c| c.0);
                    let both = core(&part).min(core(&stop)) - self.meets[k].least;
                    deepest = deepest.max(1.2 * both);
                }
            }
        }
        *self.deepest.insert(deepest)
    }

    /// The outlines of the parts of meet `k`.
    fn shapes(&mut self, k: usize) -> Shapes {
        if let Some(known) = self.shapes[k].get() {
            return known.clone();
        }
        let meet = self.meets[k];
        let shapes = self.pair.outlines(&meet);
        // (Counted as if it was cut here, so that the answer hangs on this place alone.)
        *self.work += 16;
        if let Some((part, stop)) = &shapes {
            let own = (false, meet.moving, bits(meet.levels.0));
            let other = (true, meet.still, bits(meet.levels.1));
            for (new, of) in [(own, part), (other, stop)] {
                if self.cut.insert(new) {
                    *self.work += 8 * of.size();
                }
            }
        }
        self.shapes[k].get_or_init(|| shapes).clone()
    }

    /// Takes from `open` the angles at which the circle through `common` lies in both bodies
    /// for all places within `round` of `aside`. Whether it took any.
    fn shuts(
        &mut self,
        common: &Common,
        aside: Point,
        round: f64,
        open: &mut Vec<Arc>,
        by: &mut Vec<usize>,
    ) -> bool {
        let Some((part, stop)) = self.shapes(common.meet) else {
            return false;
        };
        let from = [common.at[0] - aside[0], common.at[1] - aside[1]];
        let least = self.meets[common.meet].least;
        let margin = (0.5 * round + least).max(0.5 * LEAST_MM);
        let before = open.clone();
        if open.iter().all(|a| a.0 == a.1) {
            // (One angle needs no circle.)
            *self.work += part.few() + stop.few();
            if stop.depth(common.at) >= margin {
                open.retain(|a| {
                    let own = turned(from, -a.0);
                    let free = part.depth(own) < margin;
                    if !free {
                        self.rests_on(common.meet, common.at, own);
                    }
                    free
                });
            }
        } else {
            *self.work += part.size() + stop.size();
            let r = from[0].hypot(from[1]);
            let there = stop.arcs(aside, r, margin);
            if there.is_empty() {
                return false;
            }
            for (a0, a1) in part.arcs([0.0; 2], r, margin) {
                for &(b0, b1) in &there {
                    // (All of a circle meets any point of it.)
                    let all = a1 - a0 >= TAU || b1 - b0 >= TAU;
                    let turns = if all { (0.0, TAU) } else { (b0 - a1, b1 - a0) };
                    let left = without(open, turns);
                    if left != *open {
                        // (At both ends of those turns and between them, where on the circle they meet.)
                        for turn in [turns.0, 0.5 * (turns.0 + turns.1), turns.1] {
                            let own = (a0 + turn, a1 + turn);
                            let at = match (a1 - a0 >= TAU, b1 - b0 >= TAU) {
                                (true, _) => 0.5 * (b0 + b1),
                                (_, true) => 0.5 * (own.0 + own.1),
                                _ => 0.5 * (b0.max(own.0) + b1.min(own.1)),
                            };
                            let on = |angle: f64| turned([r, 0.0], angle);
                            let still = on(at);
                            let still = [still[0] + aside[0], still[1] + aside[1]];
                            self.rests_on(common.meet, still, on(at - turn));
                        }
                    }
                    *open = left;
                }
            }
        }
        let took = *open != before;
        if took {
            by.push(self.pair.member(self.meets[common.meet].still));
        }
        took
    }

    /// Notes the point `still` of meet `k` and the one `own` of the moving part that came on it.
    fn rests_on(&self, k: usize, still: Point, own: Point) {
        let (own_at, still_at) = self.meets[k].all;
        let proof = Proof {
            member: self.pair.member(self.meets[k].still),
            still: (still, still_at),
            moving: (own, own_at),
        };
        let mut proofs = self.pair.proofs.borrow_mut();
        if proofs.last() != Some(&proof) {
            proofs.push(proof);
        }
    }

    /// The point deepest in both bodies, the part turned by `turn` and moved by `aside`, or the
    /// first one found with `enough` round it.
    fn common(&mut self, turn: f64, aside: Point, enough: f64) -> Seen {
        let mut best: Option<Common> = None;
        let back = |p: Point| turned([p[0] - aside[0], p[1] - aside[1]], -turn);
        // What is too little here, but not by much, does for a smaller stretch.
        let good = if enough > LEAST_MM {
            NEARLY * enough
        } else {
            enough
        };
        // What settled something before is often not far.
        let mut near: Vec<(f64, Common)> = Vec::new();
        for known in self.known.clone() {
            if let Some((part, stop)) = self.shapes(known.meet) {
                *self.work += part.few() + stop.few();
                let deep = part.depth(back(known.at)).min(stop.depth(known.at));
                near.push((deep - self.meets[known.meet].least, known));
            }
        }
        near.sort_by(|p, q| q.0.total_cmp(&p.0));
        for (_, known) in near.iter().take(2) {
            let Some((part, stop)) = self.shapes(known.meet) else {
                continue;
            };
            let least = self.meets[known.meet].least;
            let both = |p: Point| part.depth(back(p)).min(stop.depth(p)) - least;
            let (depth, at, looks) = climb(&both, known.at, enough, enough);
            *self.work += looks * (part.few() + stop.few());
            if depth > best.map_or(0.0, |b| b.depth) {
                best = Some(Common {
                    at,
                    depth,
                    ..*known
                });
            }
            if let Some(best) = best.filter(|b| b.depth >= good) {
                return Seen::Point(best);
            }
        }
        // Those whose boxes have enough in common first.
        let meets = self.meets.iter().enumerate();
        let boxes = meets.map(|(k, m)| {
            let part = self.pair.moving[m.moving].extent.plan.moved(turn, aside);
            let deep = part.common(&self.pair.still[m.still].extent.plan);
            (deep - m.least, k)
        });
        let boxes: Vec<(f64, usize)> = boxes.filter(|b| b.0 > 0.0).collect();
        *self.work += self.meets.len();
        let (wide, thin): (Vec<_>, Vec<_>) = boxes.into_iter().partition(|b| b.0 >= enough);
        for (most, k) in wide.into_iter().chain(thin) {
            let known = best.map_or(0.0, |b| b.depth);
            if most <= known {
                continue;
            }
            if *self.work > self.most {
                return Seen::Short;
            }
            let Some((part, stop)) = self.shapes(k) else {
                continue;
            };
            let least = self.meets[k].least;
            if part.plan.moved(turn, aside).common(&stop.plan) - least <= known {
                continue;
            }
            let (work, better) = scan(
                (&part, &stop),
                (turn, aside),
                (enough + least, good + least),
            );
            let better = better.map(|(depth, at)| (depth - least, at));
            *self.work += work;
            if let Some((depth, at)) = better.filter(|b| b.0 > known) {
                let found = Common { meet: k, at, depth };
                if depth >= good {
                    return Seen::Point(found);
                }
                best = Some(found);
            }
        }
        best.map_or(Seen::Nothing, Seen::Point)
    }
}

/// The point deepest in both outlines, the part turned and moved aside, or one of the first found with
/// `enough` round it, or `good` in the middle of one of them; and how much was looked at for it. The outline of one lies in the other there,
/// or the two are the same: then the middle of one lies in the other.
fn scan(
    (part, stop): (&Outline, &Outline),
    (turn, aside): (f64, Point),
    (enough, good): (f64, f64),
) -> (usize, Option<(f64, Point)>) {
    let there = |p: Point| {
        let q = turned(p, turn);
        [q[0] + aside[0], q[1] + aside[1]]
    };
    let back = |p: Point| turned([p[0] - aside[0], p[1] - aside[1]], -turn);
    let both = |p: Point| part.depth(back(p)).min(stop.depth(p));
    let few = part.few() + stop.few();
    let mut work = 0;
    // Every start with how deep in both it is.
    let mut starts: Vec<(f64, Point)> = Vec::new();
    for (cores, own) in [(stop.cores(), false), (part.cores(), true)] {
        for &(deep, p) in cores {
            let (at, other) = if own {
                (there(p), stop.depth(there(p)))
            } else {
                (p, part.depth(back(p)))
            };
            work += few;
            let deep = deep.min(other);
            if deep >= enough {
                return (work, Some((deep, at)));
            }
            if deep > 0.0 {
                starts.push((deep, at));
            }
        }
    }
    let mut best: Option<(f64, Point)> = starts.iter().copied().max_by(|a, b| a.0.total_cmp(&b.0));
    if best.is_some_and(|b| b.0 >= good) {
        return (work, best);
    }
    let mut try_from = |start: Point, deep: f64, work: &mut usize| {
        let (depth, at, looks) = climb(&both, start, deep, enough);
        *work += looks * few;
        if depth > best.map_or(0.0, |b| b.0) {
            best = Some((depth, at));
        }
        depth >= enough
    };
    // (A point that is not in the other outline is seen fast.)
    let marks = part.marks.iter().map(|p| (there(*p), true));
    for (p, own) in marks.chain(stop.marks.iter().map(|p| (*p, false))) {
        work += 2;
        let deep = match own {
            true if stop.holds(p) => stop.depth(p),
            false if part.holds(back(p)) => part.depth(back(p)),
            _ => continue,
        };
        work += few;
        if deep > 0.0 {
            starts.push((deep, p));
        }
        if deep > 1.5 * enough && try_from(p, deep, &mut work) {
            return (work, best);
        }
    }
    starts.sort_by(|p, q| q.0.total_cmp(&p.0));
    for (deep, start) in spread(&starts, 4) {
        if try_from(start, deep, &mut work) {
            break;
        }
    }
    (work, best)
}

/// From `start` uphill to where `depth` is largest, or `enough`; and how often it looked.
fn climb(
    depth: &dyn Fn(Point) -> f64,
    start: Point,
    first: f64,
    enough: f64,
) -> (f64, Point, usize) {
    let (mut best, mut at) = (depth(start), start);
    let (mut step, mut looks) = (0.5 * first, 1);
    while best < enough && step > 0.02 * first.min(enough) && looks < 100 {
        let mut moved = false;
        for k in 0..8 {
            let (s, c) = (std::f64::consts::FRAC_PI_4 * f64::from(k)).sin_cos();
            let p = [at[0] + step * c, at[1] + step * s];
            let d = depth(p);
            looks += 1;
            if d > best {
                (best, at, moved) = (d, p, true);
            }
        }
        if !moved {
            step *= 0.5;
        }
    }
    (best, at, looks)
}

#[cfg(test)]
pub(super) mod tests {
    use super::*;
    use crate::assembly::Transform;
    use crate::collide::{CollisionMesh, MeshInstance};
    use std::sync::Arc as Shared;

    // Value: protects=in every axis a guide of two pairs of flat walls, however they are turned, allows what the same walls
    // may be farther apart, and in some axis less than what one pair that opens lets it go; fails_when=a pocket that is
    // tight one way hides that the other way opens, or the corner of a wider one counts as open; why_new=both happened
    // (attack on the rule); seam=none; no_claim=that a guide is seen at all
    #[test]
    fn other_walls_are_as_good_until_one_pair_opens() {
        let step = std::f64::consts::PI / AXES as f64;
        // How far it gets in each axis between walls (across which they lie, rad, and how far apart, mm).
        // (Farther than 12 mm nothing is looked for.)
        let seen = |walls: [(f64, f64); 2]| -> [f64; AXES] {
            std::array::from_fn(|k| {
                let far = |(turn, far): (f64, f64)| far / (turn - k as f64 * step).cos().abs();
                let near = walls.map(far).into_iter().fold(f64::INFINITY, f64::min);
                if near > 12.0 {
                    f64::INFINITY
                } else {
                    near
                }
            })
        };
        let right = std::f64::consts::FRAC_PI_2;
        for (a, b) in [
            (0.1, 0.1),
            (0.1, 2.4),
            (0.4, 7.9),
            (1.0, 1.4),
            (3.0, 3.0),
            (7.5, 0.2),
            (4.0, 20.0),
            (7.5, 20.0),
        ] {
            // (Along the first axis, and a little askew: a part need not lie flat at its walls.)
            for turn in [0.0, 0.005, -0.005] {
                let walls = |a: f64, b: f64| seen([(turn, a), (turn + right, b)]);
                let most = as_good(&walls(a, b), (8.0, 1.0));
                let holds = |now: [f64; AXES]| {
                    (0..AXES).all(|k| most[k].is_none_or(|most| now[k] <= 1.02 * most))
                };
                let more = |far: f64| (far + 1.0).max(2.0);
                assert!(holds(walls(a, b)), "{a} {b} {turn}: as drawn");
                assert!(holds(walls(more(a), more(b))), "{a} {b} {turn}: 1 mm");
                for open in [walls(1.3 * more(a), b), walls(20.0, 20.0)] {
                    assert!(!holds(open), "{a} {b} {turn}: open");
                }
                // (Where it is open as drawn nothing is asked.)
                let other = walls(a, 1.3 * more(b));
                assert_eq!(holds(other), b > 8.0, "{a} {b} {turn}: open the other way");
            }
        }
    }

    /// The upright prism between the rings of points `outer` and `inner` (as many, anticlockwise).
    pub(in crate::retention) fn tube(outer: &[Point], inner: &[Point], span: (f64, f64)) -> Solid {
        funnel((outer, outer), inner, span)
    }

    /// [`tube`] with the outer ring `low` at its lower end and `high` at its upper one.
    pub(in crate::retention) fn funnel(
        (low, high): (&[Point], &[Point]),
        inner: &[Point],
        (from, to): (f64, f64),
    ) -> Solid {
        let n = low.len() as u32;
        let mut at = Vec::new();
        for (ring, z) in [(low, from), (high, to), (inner, from), (inner, to)] {
            at.extend(ring.iter().map(|p| [p[0], p[1], z]));
        }
        let mut faces = Vec::new();
        for k in 0..n {
            let next = (k + 1) % n;
            let mut side = |a: u32, b: u32, c: u32, d: u32| {
                faces.push([a, b, c]);
                faces.push([a, c, d]);
            };
            side(k, next, n + next, n + k);
            side(2 * n + next, 2 * n + k, 3 * n + k, 3 * n + next);
            side(n + k, n + next, 3 * n + next, 3 * n + k);
            side(next, k, 2 * n + k, 2 * n + next);
        }
        let mesh = CollisionMesh::new(&at, &faces, 1e-3).expect("closed");
        let mesh = MeshInstance {
            mesh: Shared::new(mesh),
            pose: Transform::IDENTITY,
        };
        Solid::read(1, &mesh, &Transform::IDENTITY)
    }

    pub(in crate::retention) fn pair(
        moving: Vec<Solid>,
        still: Vec<Solid>,
        play: f64,
        turns: &[Arc],
    ) -> Pair {
        let [moving, still] = [moving, still].map(|all| all.into_iter().map(Rc::new).collect());
        let slid = Slid {
            up: 1.0,
            far: 40.0,
            back: 0.0,
            play,
            turns,
        };
        Pair::new(moving, still, slid)
    }

    pub(in crate::retention) fn ring(r: f64) -> Vec<Point> {
        (0..96)
            .map(|k| turned([r, 0.0], TAU * f64::from(k) / 96.0))
            .collect()
    }

    /// A bar `wide` across from `from` to `to` mm along the direction `angle`.
    fn bar((from, to): (f64, f64), wide: f64, angle: f64, span: (f64, f64)) -> Solid {
        let (h, m) = (0.5 * wide, 0.5 * (from + to));
        let corners = [(from, -h), (to, -h), (to, h), (from, h)];
        // (A hair of a hole: the prism is a tube.)
        let hole = [(-1e-3, -1e-3), (1e-3, -1e-3), (1e-3, 1e-3), (-1e-3, 1e-3)];
        let corners = corners.map(|(x, y)| turned([x, y], angle));
        tube(
            &corners,
            &hole.map(|(x, y)| turned([m + x, y], angle)),
            span,
        )
    }

    pub(in crate::retention) fn random(seed: &mut u64, lo: f64, hi: f64) -> f64 {
        *seed = seed
            .wrapping_mul(6364136223846793005)
            .wrapping_add(1442695040888963407);
        lo + (hi - lo) * ((*seed >> 33) as f64 / f64::from(1u32 << 31))
    }

    // Value: protects=what is read of a part over several levels at once is material at each of them,
    // and all of it: a funnel turned about a hole is there as far as at its thin end, between any two of
    // its levels; fails_when=a slanted or a level face between the two is overlooked (a play is held by
    // material that ends on the way), or takes more than it lies over (a guide with a tapered part reads
    // as open); why_new=parts were read at one level at a time; seam=none; no_claim=0.02 mm at the faces
    #[test]
    fn material_over_a_stretch_is_material_at_every_level_of_it() {
        let mut seed = 11u64;
        for _ in 0..40 {
            let (low, high) = (random(&mut seed, 6.0, 12.0), random(&mut seed, 6.0, 12.0));
            let (hole, tall) = (random(&mut seed, 1.0, 5.0), random(&mut seed, 2.0, 20.0));
            let part = funnel((&ring(low), &ring(high)), &ring(hole), (0.0, tall));
            let from = random(&mut seed, 0.0, 0.6 * tall);
            let to = random(&mut seed, from + 0.1 * tall, tall);
            let over = part.over((from, to), 40.0).expect("material");
            let thin = [from, to].map(|u| low + (high - low) * u / tall);
            let thin = thin[0].min(thin[1]);
            for _ in 0..50 {
                let (r, a) = (random(&mut seed, 0.0, 13.0), random(&mut seed, 0.0, TAU));
                let deep = over.depth(turned([r, 0.0], a));
                let want = (r - hole).min(thin - r);
                // (A ring of 96 sides, and a wall that leans.)
                let near = (deep - want).abs() < 0.03 + 0.15 * want.max(0.0);
                assert!(
                    if want > 0.02 { near && deep < want + 0.02 } else { deep < 0.02 },
                    "{deep} for {want}: r {r} low {low} high {high} hole {hole}, {from}..{to} of {tall}"
                );
            }
        }
    }

    // Value: protects=a way past a stop is found wherever it lies and however narrow: a tab from any
    // side that reaches over a round flange by less than the play of its pin does not hold it, one that
    // reaches farther does, at every angle; fails_when=the play counts only from some size on (a
    // false pass), only a few places in it are tried, or a stop farther in than the play is refused;
    // why_new=the play of an ordinary fit was not looked at; seam=none; no_claim=a tab that reaches
    // over it by 0 to 0.1 mm more than the play
    #[test]
    fn a_tab_holds_a_flange_exactly_when_it_reaches_farther_than_the_play() {
        let mut seed = 1u64;
        for _ in 0..150 {
            let play = random(&mut seed, 0.05, 1.5);
            let over = random(&mut seed, 0.0, 2.0 * play + 0.3);
            let room = play + random(&mut seed, 0.0, 1.0);
            let (wide, angle) = (random(&mut seed, 2.0, 9.0), random(&mut seed, 0.0, TAU));
            let bore = 4.0;
            let pair = pair(
                vec![tube(&ring(10.0), &ring(bore), (0.0, 5.0))],
                vec![
                    bar((10.0 - over, 20.0), wide, angle, (7.0, 9.0)),
                    tube(&ring(bore - play), &ring(1.0), (-1.0, 9.0)),
                ],
                room,
                &[(0.0, TAU)],
            );
            let what = format!("over {over} play {play} room {room} wide {wide} at {angle}");
            let mut work = 0;
            let places = pair.places((1.0, 6.0), 2.0);
            let shut = |s: &f64| {
                matches!(
                    pair.at(*s, (&[(0.0, TAU)], room), (&mut work, MAX_WORK)),
                    Place::Shut(_)
                )
            };
            let held = places.iter().any(shut);
            // (The flange has 96 sides: it is up to 0.006 mm less wide, and so is the pin.)
            assert!(!held || over > play - 0.02, "falsely held: {what}");
            assert!(held || over < play + 0.1, "not held: {what}");
        }
    }

    // Value: protects=what is no wall for a way out is none for a room: a collar that catches a thin shim all round
    // holds it only where the two share more than a way may, however wide the collar is; fails_when=any touch
    // counts (a part is held that a certified way takes out); why_new=only the depth was asked;
    // seam=insertion::MOTION_CLEARANCE_ALLOWANCE; no_claim=what is caught by 0.15 mm more than that takes
    #[test]
    fn a_shim_holds_only_by_more_than_a_way_may_share() {
        let mut seed = 3u64;
        let (mut held, mut free) = (0, 0);
        for _ in 0..80 {
            let high = 10.0_f64.powf(random(&mut seed, -2.3, 0.3));
            let over = random(&mut seed, 0.0, 0.8);
            let pair = pair(
                vec![tube(&ring(10.0), &ring(4.0), (0.0, 5.0))],
                vec![tube(&ring(14.0), &ring(10.0 - over), (7.0, 7.0 + high))],
                0.0,
                &[(0.0, 0.0)],
            );
            let place = pair.at(4.0, (&[(0.0, 0.0)], 0.0), (&mut 0, MAX_WORK));
            let shut = matches!(place, Place::Shut(_));
            let shared = std::f64::consts::PI * (100.0 - (10.0 - over).powi(2)) * high;
            let what = format!("{over} of a shim of {high}: {shared} mm³");
            assert!(!shut || shared > MOTION_CLEARANCE_ALLOWANCE, "{what}");
            let enough = 2.0 * (MOTION_CLEARANCE_ALLOWANCE / high).sqrt() + 0.15;
            assert!(shut || over < enough, "{what}");
            (held, free) = (held + i32::from(shut), free + i32::from(!shut));
        }
        assert!(held > 10 && free > 10, "{held} {free}");
    }

    // Value: protects=the places of a slide past thousands of faces are few and lie all over it: a bar and a
    // sleeve with hundreds of ribs each; fails_when=every two faces that pass each other are listed (gigabytes,
    // #567), or only the first ones are; why_new=the list was cut after it was made; seam=none; no_claim=time
    #[test]
    fn many_ribs_are_asked_at_even_places() {
        let ribs = |n: u32, wide: f64, from: f64| -> Vec<Solid> {
            let at = |k: u32| from + 0.2 * f64::from(k);
            let rib = |k| tube(&ring(wide), &ring(2.0), (at(k), at(k) + 0.1));
            (0..n).map(rib).collect()
        };
        let pair = pair(
            ribs(150, 9.0, 0.0),
            ribs(150, 10.0, 8.0),
            0.0,
            &[(0.0, 0.0)],
        );
        assert!(pair.many());
        let places = pair.places((0.0, 38.0), 5.0);
        assert!(
            (20..=5 * PLACES).contains(&places.len()),
            "{}",
            places.len()
        );
        assert!(places[0] >= 5.0, "{places:?}");
        let mut sorted = places;
        sorted.sort_by(f64::total_cmp);
        let widest = sorted.windows(2).map(|w| w[1] - w[0]).fold(0.0, f64::max);
        assert!(widest < 2.0 && sorted[0] < 1.0 && sorted[sorted.len() - 1] > 37.0);
    }

    // Value: protects=a part whose turn is asked for is held only if every one of those angles is
    // shut: the angles an arm meets a tab at are read as plan geometry says, to a tenth of a degree;
    // fails_when=angles are only tried (a gap between two of them is missed), or added up wrongly
    // over a full turn; why_new=nothing turned a part before; seam=none; no_claim=none
    #[test]
    fn an_arm_is_held_exactly_over_the_angles_the_tab_covers() {
        let mut seed = 7u64;
        for _ in 0..60 {
            let (at, long) = (random(&mut seed, 0.0, TAU), random(&mut seed, 12.0, 18.0));
            let (inner, wide, arm) = (
                random(&mut seed, 6.0, 10.0),
                random(&mut seed, 2.0, 5.0),
                random(&mut seed, 2.0, 5.0),
            );
            // The tab's inner corner leaves the arm's side last.
            let reach = (0.5 * wide).atan2(inner) + (0.5 * arm / inner.hypot(0.5 * wide)).asin();
            let pair = pair(
                vec![bar((1.0, long), arm, at, (0.0, 5.0))],
                vec![bar((inner, 20.0), wide, at, (7.0, 9.0))],
                0.0,
                &[(0.0, TAU)],
            );
            let (mut work, hair) = (0, 0.1_f64.to_radians());
            let mut held = |turns: (f64, f64)| {
                pair.at(3.0, (&[turns], 0.0), (&mut work, MAX_WORK)) == Place::Shut(vec![1])
            };
            let near = 0.03 / inner;
            let what =
                format!("at {at} long {long} inner {inner} wide {wide} arm {arm} reach {reach}");
            assert!(held((-reach + near + hair, reach - near - hair)), "{what}");
            assert!(!held((0.0, reach + hair)), "{what}");
            assert!(!held((-reach - hair, 0.0)), "{what}");
            assert!(!held((0.0, TAU)), "{what}");
        }
    }

    // Value: protects=the work of one question hangs on the parts that come near each other, not on all
    // there are: a carriage on three rods with a hundred screws under a tab, beside thirty screws of
    // the base; fails_when=every part is asked against every other one at every place (a large machine
    // turns undecided); why_new=the budget was spent on parts far from each other; seam=none;
    // no_claim=time
    #[test]
    fn many_parts_beside_the_stop_cost_little() {
        let shifted = |ring: Vec<Point>, x: f64, y: f64| -> Vec<Point> {
            ring.iter().map(|p| [p[0] + x, p[1] + y]).collect()
        };
        let at = |r: (f64, f64), (x, y): (f64, f64), span: (f64, f64)| {
            tube(&shifted(ring(r.0), x, y), &shifted(ring(r.1), x, y), span)
        };
        let rods = [(0.0, 0.0), (60.0, 0.0), (30.0, 50.0)];
        let screws = |n: usize, z: f64| -> Vec<Solid> {
            let place = |k: usize| {
                (
                    -37.0 + 11.0 * (k % 12) as f64,
                    -34.0 + 12.0 * (k / 12) as f64,
                )
            };
            let free = |p: &(f64, f64)| rods.iter().all(|r| (r.0 - p.0).hypot(r.1 - p.1) > 12.0);
            let places = (0..).map(place).filter(free).take(n);
            places.map(|p| at((3.0, 1.0), p, (z, z + 10.0))).collect()
        };
        let mut moving: Vec<Solid> = rods.map(|r| at((8.0, 4.2), r, (2.0, 10.0))).into();
        moving.extend(screws(100, 10.0));
        let mut still: Vec<Solid> = rods.map(|r| at((4.0, 1.0), r, (-1.0, 40.0))).into();
        still.extend(screws(30, -12.0));
        still.push(bar((5.0, 40.0), 8.0, 1.0, (24.0, 30.0)));
        let pair = pair(moving, still, 1.0, &[(0.0, 0.0)]);
        let mut work = 0;
        let mut held = |s: &f64| {
            matches!(
                pair.at(*s, (&[(0.0, 0.0)], 1.0), (&mut work, MAX_WORK)),
                Place::Shut(_)
            )
        };
        assert!(pair.places((3.5, 30.0), 4.0).iter().any(&mut held));
        assert!(work < 1_000_000, "{work}");
    }
}
