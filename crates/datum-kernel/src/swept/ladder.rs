//! The attempts, one after the other. None passes unchecked.
//!
//! Which curves come out as one in the map depends on how close points are taken as one ([`SNAPS`]). So a sweep that does
//! not come out as a valid solid is made again with another such distance.
//!
//! There can be a few places that no attempt gets right. These are mended (`mend.rs`): one sheet is carried on over the
//! others there, and the sweep is made again, until it passes the same checks, for [`ROUNDS`] rounds and over [`SPOTS`]
//! places at most. A place over which no sheet can be carried on ends it; the caller is told where, and, if that is seen at
//! once, how wide a flat post would have to be ([`Limits::flat`]). [`order`] says when a part is mended.
//!
//! All of that together has a limit of work that grows with the faces of the part ([`STEPS`]). Where it runs out, the caller
//! is told what was wrong until then, and where.

use std::collections::VecDeque;

use occt_check::Analyzer;
use occt_gp::{Ax3, Dir, Pnt, Trsf};
use occt_parallel::work;
use occt_topo::brep::tool;
use occt_topo::{topods, Explorer, Shape, ShapeEnum};

use super::cavity::no_cavity;
use super::check::{differences, located};
use super::corners::NOTHING;
use super::gaps::TOUCHING;
use super::grow::{face_count, grown, ways, Source, Way};
use super::mend::{gathered, Fault, Limits, Post};
use super::play::{too_near, Given, Near};
use super::settle::{loosest, settle};
use super::spots::{spots, without_extent, Spot};
use super::{Options, Place, Step, Stop, Sweep, SCAN};
use crate::context::private_copy;
use crate::error::{fail, message, steps_for, too_much, within, Answer, Failure};
use crate::meshed::{faces_missing, mesh_coarsely};
use crate::transforms::transformed;

const ORIGIN: Pnt = Pnt::new(0.0, 0.0, 0.0);

/// mm. How close points of the map are one, in the order they are tried.
const SNAPS: [f64; 5] = [1e-8, 1e-9, 3e-8, 1e-7, 1e-6];
/// Moved faces meet only as exactly as they are fitted: there the finer distance does better.
const SNAPS_GROWN: [f64; 5] = [1e-9, 1e-8, 3e-8, 1e-7, 1e-6];
/// Places on all curves together: at first for a part of [`FEW`] faces, and at most.
const PLACES: usize = 40_000;
const MANY: usize = 6_000_000;
const FEW: usize = 1000;
/// mm that an edge of the result may be from its faces.
const LOOSE: f64 = 1e-2;
/// mm: the deflection of the mesh that shows whether a result can be meshed.
const DEFLECTION: f64 = 0.05;
/// So many attempts of every way to grow the part come before the rest: what fails with one distance mostly fails with the
/// next.
const AT_FIRST: usize = 2;
/// With more than [`SCAN`] faces so many attempts come before the best of them is mended.
const AT_FIRST_SCAN: usize = 1;
/// The steps of work for an attempt, and for all attempts with the growing and the mending: as those of an operation on so
/// many faces and edges for each face of the part. All of it is enough for one attempt with all [`ROUNDS`] of mending at 2.5
/// a face each.
const STEPS_ATTEMPT: usize = 4;
const STEPS: usize = 20;
/// So often a result that is wrong at some places is mended and made again, at so many places at most.
const ROUNDS: usize = 6;
const SPOTS: usize = 40;
/// mm. What is wrong at two closer places is one fault. What is wrong so close to a spot is so because of it.
const TOGETHER: f64 = 1.5e-2;
const BESIDE_POST: f64 = 6e-3;
/// mm. Two closer places can be in each other's way.
const IN_THE_WAY: f64 = 5e-2;
/// mm. How wide a flat post would have to be is told of these.
const FLAT: [f64; 4] = [0.02, 0.05, 0.1, 0.2];
/// The search for the spots of a round of mending may take this part of what the attempt took, and the advice on a post this
/// one. (A step of a search takes four times as long as others.)
const SEARCH: u64 = 4;
const ADVICE: u64 = 100;
/// And so many steps more, for a small part.
const SEARCH_LEAST: u64 = 200_000_000;
const ADVICE_LEAST: u64 = 20_000_000;

impl From<Failure> for Stop {
    fn from(failure: Failure) -> Stop {
        match failure {
            Failure::Said(what)
            | Failure::Coded(_, what)
            | Failure::Whole(what)
            | Failure::Kernel(what) => Stop::Wrong(what, None),
            Failure::Between(_, _, why) => Stop::from(*why),
        }
    }
}

#[derive(Clone, Copy, Debug)]
struct Attempt {
    snap: f64,
    spread: bool,
    places: usize,
}

/// A part to sweep, turned so that the move is along +z, and what is left to try with it.
struct Trial {
    source: Source,
    way: Way,
    /// The part as it was, if that one was grown.
    given: Option<Given>,
    few: bool,
    loose: f64,
    steps: u64,
    left: VecDeque<Attempt>,
    /// Of the attempts that are wrong at single places the one with the fewest, if it was not mended yet.
    best: Option<(Attempt, Made)>,
    /// The first place of the part at which an attempt stopped before it had a map of it, and why.
    stuck: Option<(Pnt, String)>,
}

enum Outcome {
    Done(Shape),
    Failed(String),
    /// Its steps of work ran out.
    Stopped(Failure),
}

/// A place of a swept volume where borders did not come out and one sheet was carried on over the others, or that was covered.
#[derive(Clone, Copy, Debug)]
pub struct Mend {
    /// Where it is, in the result.
    pub at: [f64; 3],
    /// Its longest way across (mm).
    pub width: f64,
    /// How far (mm) the result is outside of the exact volume there, at most.
    pub outside: f64,
    /// It is covered by the level end of a post: see [`Limits::flat`].
    pub is_flat: bool,
}

/// The volume that `solid`, grown by `clearance`, passes through on a straight move of `travel` along `direction`, and the
/// places where it is not the exact one. Lengths in mm.
pub(crate) fn swept_volume(
    solid: &Shape,
    direction: Dir,
    travel: f64,
    clearance: f64,
    limits: &Limits,
) -> Answer<(Shape, Vec<Mend>)> {
    let mut turn = Trsf::default();
    if !is_upwards(direction, travel) {
        turn.set_transformation_to(&Ax3::from_pnt_dir(ORIGIN, direction));
    }
    let faces = face_count(solid);
    let ladder = Ladder {
        solid,
        turn,
        travel,
        clearance,
        limits: *limits,
        scan: faces > SCAN,
        steps: steps_for(STEPS * faces),
        trials: Vec::new(),
        cannot: None,
        why: None,
        place: None,
        unmended: None,
        stopped: None,
        tried: Vec::new(),
    };
    ladder.run()
}

/// Whether a move so far (mm) along `direction` is one along +z: it ends no farther aside than is nothing to the kernel.
fn is_upwards(direction: Dir, travel: f64) -> bool {
    direction.z() > 0.0 && travel * direction.x().hypot(direction.y()) <= NOTHING
}

/// What is done with every way to grow the part before the next.
#[derive(Clone, Copy, Debug, PartialEq)]
enum Try {
    /// With more than [`SCAN`] faces only with the first way to grow.
    First(usize),
    Mend,
    All,
}

/// A scan is mended after one attempt, and refused if that fails: the others hardly ever come out then, and each takes as
/// long as the first. They follow only if there was no place to mend. Of any other part all attempts come before the
/// mending.
fn order(scan: bool) -> &'static [Try] {
    if scan {
        &[Try::First(AT_FIRST_SCAN), Try::Mend, Try::All, Try::Mend]
    } else {
        &[Try::First(AT_FIRST), Try::All, Try::Mend]
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
enum Tried {
    Exact,
    Mended,
}

struct Ladder<'a> {
    solid: &'a Shape,
    /// Turns the move onto +z.
    turn: Trsf,
    travel: f64,
    clearance: f64,
    limits: Limits,
    scan: bool,
    /// The steps of work for all of it.
    steps: u64,
    /// Per way to grow the part.
    trials: Vec<Option<Trial>>,
    /// Why it could not be grown.
    cannot: Option<String>,
    /// What was wrong with the first attempt that did not come out, and the first place where one was wrong, and how.
    why: Option<String>,
    place: Option<(Pnt, String)>,
    /// Why the first one that was mended did not come out then either, and whether that says where.
    unmended: Option<(String, bool)>,
    stopped: Option<Failure>,
    tried: Vec<Tried>,
}

impl Ladder<'_> {
    fn run(mut self) -> Answer<(Shape, Vec<Mend>)> {
        // On top of what every operation on such a part may do. So this limit is met first, and there are steps left to say
        // what was wrong.
        work::allow(self.steps);
        let ran_out = match work::limited(self.steps, || self.climb()) {
            Ok(done) => match done? {
                Some(made) => return Ok(made),
                None => None,
            },
            Err(stopped) => Some(stopped),
        };
        Err(self.refusal(ran_out))
    }

    /// None if no attempt comes out.
    fn climb(&mut self) -> Answer<Option<(Shape, Vec<Mend>)>> {
        let back = self.turn.inverted()?;
        let ways = ways(self.solid, self.clearance);
        for &step in order(self.scan) {
            if self.scan && self.unmended.is_some() {
                break;
            }
            for (i, &way) in ways.iter().enumerate() {
                if i == self.trials.len() {
                    if step == Try::Mend {
                        break;
                    }
                    let trial = self.grow(way);
                    self.trials.push(trial);
                }
                let Some(trial) = &mut self.trials[i] else {
                    continue;
                };
                if step == Try::Mend {
                    if trial.best.is_some() {
                        // Ends here if there are no steps left.
                        work::tick();
                        self.tried.push(Tried::Mended);
                    }
                    match trial.mend(self.travel, &self.limits) {
                        Some(Ok(mended)) => return mended.told(&back, self.travel).map(Some),
                        Some(Err(what)) => {
                            let has_place = !what.places.is_empty();
                            (self.unmended).get_or_insert_with(|| (what.said(&back), has_place));
                        }
                        None => {}
                    }
                    continue;
                }
                let count = match step {
                    Try::First(count) => count,
                    _ => usize::MAX,
                };
                for _ in 0..count {
                    let Some(now) = trial.left.pop_front() else {
                        break;
                    };
                    work::tick();
                    self.tried.push(Tried::Exact);
                    match trial.attempt(now, self.travel)? {
                        Outcome::Done(shape) => {
                            return Ok(Some((moved(shape, &back)?, Vec::new())));
                        }
                        Outcome::Failed(what) => {
                            self.why.get_or_insert(what);
                            // Last, for this takes steps as well.
                            if self.place.is_none() {
                                self.place = trial.place(&back);
                            }
                        }
                        Outcome::Stopped(why) => {
                            self.stopped.get_or_insert(why);
                        }
                    }
                }
                if matches!(step, Try::First(_)) && self.scan {
                    break;
                }
            }
        }
        Ok(None)
    }

    /// None if the part cannot be grown in this way.
    fn grow(&mut self, way: Way) -> Option<Trial> {
        let made = message("the clearance", || {
            let source = grown(self.solid, self.clearance, way)?;
            let source = source.map(|s| turned(s, &self.turn)).transpose()?;
            let Some(source) = source else {
                return Ok(None);
            };
            let given = match way {
                Way::Itself => None,
                _ => Some(Given::new(
                    self.solid,
                    self.clearance,
                    self.turn.inverted()?,
                )),
            };
            Ok(Some(Trial {
                given,
                ..Trial::new(source, way, self.steps)
            }))
        });
        made.unwrap_or_else(|why| {
            self.cannot = Some(why);
            None
        })
    }

    /// Why there is no volume. `ran_out`: the steps for all of it did, before everything was tried.
    fn refusal(self, ran_out: Option<work::TooMuchWork>) -> Failure {
        let stopped = ran_out.map(too_much);
        let Some(why) = self.why else {
            return match (stopped.or(self.stopped), self.cannot) {
                (Some(stopped), _) => stopped,
                (None, Some(cannot)) => Failure::Said(format!(
                    "the clearance cannot be added to this part: {cannot}"
                )),
                (None, None) => {
                    Failure::Said("the clearance cannot be added to this part".to_string())
                }
            };
        };
        let mut said = format!("the swept volume could not be built exactly: {why}");
        // Unless what follows says it of every place.
        let is_told = self.unmended.as_ref().is_some_and(|x| x.1);
        if let Some((at, how)) = self.place.filter(|_| !is_told) {
            let (x, y, z) = (at.x(), at.y(), at.z());
            // Some say where in the map, which nobody else knows.
            let how = if why.contains(&how) {
                String::new()
            } else {
                format!(": {how}")
            };
            said += &format!(" (in space near {x:.3} {y:.3} {z:.3}{how})");
        }
        if stopped.is_some() {
            let count = self.tried.iter().filter(|t| **t == Tried::Exact).count();
            let mending = if self.tried.last() == Some(&Tried::Mended) {
                ", while it was mended"
            } else {
                ""
            };
            said += &format!(
                "; the steps of work for a part of this size ran out after {count} attempt(s){mending}"
            );
        }
        if let Some((unmended, _)) = self.unmended {
            said += &format!("; {unmended}");
        }
        Failure::Said(said)
    }
}

fn turned(source: Source, by: &Trsf) -> Answer<Source> {
    if *by == Trsf::default() {
        return Ok(source);
    }
    source.turned(by)
}

impl Trial {
    fn new(source: Source, way: Way, steps: u64) -> Trial {
        let few = face_count(&source.shape) <= FEW;
        // The kernel calls a solid valid however loose an edge says it is. What the source leaves loose cannot be tighter
        // here; beyond that a loose place is a wrong one.
        let loose = (4.0 * loosest(&source.shape)).max(LOOSE);
        // Two curves that nearly coincide, such as a rounding's edge and its outline, can take 100,000 places to tell apart
        // at the finest distance and none at a coarser one. So all are tried with few places first. Spreading tangent curves
        // is the exact way to keep them in order, but it looks for company along every curve: not first with many faces.
        let places = if few { PLACES } else { MANY };
        let snaps = if source.grown { SNAPS_GROWN } else { SNAPS };
        let attempt = |snap, spread| Attempt {
            snap,
            spread,
            places,
        };
        let left: VecDeque<Attempt> = (snaps.into_iter())
            .flat_map(|snap| [few, !few].map(|spread| attempt(snap, spread)))
            .collect();
        Trial {
            source,
            way,
            given: None,
            few,
            loose,
            steps,
            left,
            best: None,
            stuck: None,
        }
    }

    /// An error is one that no other attempt mends.
    fn attempt(&mut self, now: Attempt, travel: f64) -> Answer<Outcome> {
        let mut made = self.swept(now, travel, Vec::new(), None);
        if crate::error::is_logged() {
            let end = made.result.as_ref().map(|_| "comes out");
            eprintln!("{now:?}: {end:?}");
        }
        if let Err(stop) = &made.result {
            if let (Some(Place::Part(at)), None) = (stop.place(), &self.stuck) {
                self.stuck = Some((at, said(stop.clone())));
            }
        }
        let what = match made.result {
            Ok(shape) => return Ok(Outcome::Done(shape)),
            Err(Stop::Gap(width)) => {
                fail!(
                    "the part has a gap of {} mm along the move; it must travel at least that far",
                    rounded_up(width)
                )
            }
            Err(Stop::Unusable(what, _)) => {
                self.left.clear();
                return Ok(Outcome::Failed(what));
            }
            Err(Stop::TooFine(what)) => {
                if now.places < MANY {
                    self.left.push_back(Attempt {
                        places: MANY,
                        ..now
                    });
                }
                return Ok(Outcome::Failed(what));
            }
            Err(Stop::TooMuch(what)) => {
                return Ok(Outcome::Stopped(Failure::Coded("E0519", what)));
            }
            Err(Stop::Wrong(ref what, _)) => what.clone(),
        };
        // One fault can be seen at many places.
        let count = |made: &Made| gathered(made.faults.clone(), TOGETHER).len();
        let faults = count(&made);
        if faults > 0 && (self.best.as_ref()).is_none_or(|(_, best)| faults < count(best)) {
            made.sweep.shed();
            self.best = Some((now, made));
        }
        Ok(Outcome::Failed(what))
    }

    /// None if there is no attempt that is wrong at single places only.
    fn mend(&mut self, travel: f64, limits: &Limits) -> Option<Result<Mended, Unmended>> {
        let (now, made) = self.best.take()?;
        Some(self.mended(now, travel, made, limits))
    }

    /// The first place where the best attempt is wrong, in space, or where one stopped before.
    fn place(&self, back: &Trsf) -> Option<(Pnt, String)> {
        let of_best = || {
            let (_, made) = self.best.as_ref()?;
            let fault = made.faults.first()?;
            let at = made.sweep.place_of(fault);
            let is_known = [at.x(), at.y(), at.z()].iter().all(|x| x.is_finite());
            is_known.then(|| (at, fault.why.clone()))
        };
        let (at, why) = of_best().or_else(|| self.stuck.clone())?;
        Some((at.transformed(back), why))
    }

    /// [`Trial::sweep`] with a limit of work of its own, or what is left of that of the ladder.
    fn swept(&self, now: Attempt, travel: f64, posts: Vec<Post>, before: Option<&Sweep>) -> Made {
        let used = work::used();
        let left = self.steps.saturating_sub(used);
        let steps = steps_for(STEPS_ATTEMPT * face_count(&self.source.shape)).min(left);
        let made = within("an attempt", steps, || {
            Ok(self.sweep(now, travel, posts, before))
        });
        let made = made.unwrap_or_else(|why| Made {
            sweep: Sweep::default(),
            result: Err(match why {
                Failure::Coded(_, what) => Stop::TooMuch(what),
                other => Stop::Wrong(other.told("an attempt"), None),
            }),
            faults: Vec::new(),
            steps: 0,
        });
        Made {
            steps: work::used() - used,
            ..made
        }
    }

    /// One sweep, checked. `before`: a sweep of the same source, whose curves are cut already.
    fn sweep(&self, now: Attempt, travel: f64, posts: Vec<Post>, before: Option<&Sweep>) -> Made {
        let source = &self.source;
        let mut sweep = Sweep {
            options: Options {
                snap: now.snap,
                spread: now.spread,
                places: now.places,
                grown: source.grown,
                folded: self.way == Way::Left || !source.crossings.is_empty(),
                crossings: source.crossings.clone(),
                posts,
                ..Options::default()
            },
            ..Sweep::default()
        };
        if let Some(before) = before {
            sweep.take_known(before);
        }
        let mut faults = Vec::new();
        let result = match sweep.run(&source.shape, travel) {
            Ok(result) => self.checked(&sweep, result, travel, &mut faults),
            Err(stop) => {
                if let Stop::Wrong(why, Some(Place::Seen(at, seen))) = &stop {
                    faults.push(Fault::new(*at, *seen, why.clone()));
                }
                Err(stop)
            }
        };
        let undrawn = sweep.undrawn();
        let places = undrawn.iter().filter_map(|stop| match stop {
            Stop::Wrong(why, Some(Place::Seen(at, seen))) => {
                Some(Fault::new(*at, *seen, why.clone()))
            }
            _ => None,
        });
        let faults: Vec<Fault> = places.chain(faults).collect();
        let result = match (result, undrawn.into_iter().next()) {
            (Ok(_) | Err(Stop::Wrong(..)), Some(stop)) => Err(stop),
            (result, _) => result,
        };
        Made {
            sweep,
            result,
            faults,
            steps: 0,
        }
    }

    /// None unless the result is a valid solid, also as a cavity, with an extent everywhere, and the volume of the part, and
    /// a block can be cut with it. `faults` gets the places where it is wrong.
    fn checked(
        &self,
        sweep: &Sweep,
        result: Shape,
        travel: f64,
        faults: &mut Vec<Fault>,
    ) -> Step<Shape> {
        let mut wrong = None;
        if !settle(&result)? {
            wrong = Some("the result is not a valid solid");
        } else if loosest(&result) > self.loose {
            wrong = Some("an edge of the result does not lie on its faces");
        }
        // The volume is cut out of something. The cavity has the same faces, seen from the other side, and they can be wrong
        // from there alone: where a border runs back on itself round a face without an area, the kernel finds all of the
        // border only one way round.
        let cavity = result.reversed();
        if wrong.is_none() && !Analyzer::new(&cavity, true)?.is_valid_shape()? {
            wrong = Some("a cavity of this shape is not a valid solid");
        }
        // A solid that has a face without extent is valid, and nothing can be cut out with it.
        let mut found = without_extent(&result)?;
        if !found.is_empty() {
            wrong.get_or_insert("a part of the result has no extent");
        }
        if let Some(why) = wrong {
            // From both sides at once: what is wrong from the other one alone would take a round of its own.
            found.extend(spots(&result, self.loose, SPOTS)?);
            found.extend(spots(&cavity, self.loose, SPOTS)?);
            for spot in found {
                let at = [spot.at.x(), spot.at.y()];
                faults.push(Fault::new(at, sweep.sides_of(&spot.at), spot.why.into()));
            }
            return Err(Stop::Wrong(why.into(), None));
        }
        let is = located(sweep, &result)?;
        let (places, all) = differences(sweep, &is, travel)?;
        if !places.is_empty() {
            let wrong = places.len();
            faults.extend(
                (places.into_iter().take(SPOTS))
                    .map(|at| Fault::new(at, [true, true], "the result differs".into())),
            );
            let why = format!("the result differs from the part at {wrong} of {all} places");
            return Err(Stop::Wrong(why, None));
        }
        if let Some(given) = &self.given {
            let (near, all) = too_near(sweep, &is, given)?;
            if let Some(nearest) = near.first() {
                let what = if nearest.on_face {
                    "the grown part"
                } else {
                    "a wall"
                };
                let why = format!(
                    "{what} is {:.4} mm from the part, less than the clearance, at {} of {all} places",
                    nearest.gap,
                    near.len()
                );
                // Another attempt has the same grown part.
                if let Some(wrong) = near.iter().find(|x| x.on_face) {
                    return Err(Stop::Unusable(why, Some(Place::Part(wrong.at))));
                }
                let fault = |x: Near| {
                    let at = [x.at.x(), x.at.y()];
                    Fault::new(at, x.seen, "a wall too near to the part".into())
                };
                faults.extend(near.into_iter().take(SPOTS).map(fault));
                return Err(Stop::Wrong(why, None));
            }
        }
        // Splinters can be valid and still be of no use.
        if self.few {
            let copy = private_copy(&result)?;
            mesh_coarsely(&copy, DEFLECTION)?;
            if let Some(face) = faces_missing(&copy)?.first() {
                let why = "a face of the result cannot be meshed";
                let mut corners = Explorer::find(face, ShapeEnum::Vertex);
                if let Some(corner) = Iterator::next(&mut corners) {
                    let p = tool::pnt(&topods::vertex(&corner)?);
                    faults.push(Fault::new([p.x(), p.y()], sweep.sides_of(&p), why.into()));
                }
                return Err(Stop::Wrong(why.into(), None));
            }
        }
        // Last: with what is wrong for another reason nothing has to be cut.
        let around = [sweep.lo, sweep.hi];
        if let Some(no) = no_cavity(&result, around, travel, (self.loose, SPOTS))? {
            let fault = |x: Spot| {
                let at = [x.at.x(), x.at.y()];
                Fault::new(at, sweep.sides_of(&x.at), x.why.into())
            };
            faults.extend(no.at.into_iter().map(fault));
            return Err(Stop::Wrong(no.why, None));
        }
        Ok(result)
    }

    /// Mends in rounds. `first` did not come out.
    fn mended(
        &self,
        now: Attempt,
        travel: f64,
        first: Made,
        limits: &Limits,
    ) -> Result<Mended, Unmended> {
        let Made {
            sweep: mut look,
            result,
            faults,
            steps,
        } = first;
        let mut why = match result {
            Ok(shape) => {
                return Ok(Mended {
                    shape,
                    posts: Vec::new(),
                })
            }
            Err(stop) => said(stop),
        };
        look.shed();
        let mut known = gathered(faults, TOGETHER);
        for round in 0..ROUNDS {
            tell(|| format!("round {round}: {why}"));
            if known.is_empty() || known.len() > SPOTS {
                break;
            }
            // Where there is a spot, it takes a hundredth of that at most.
            let until = work::used() + steps / SEARCH + SEARCH_LEAST;
            let (posts, open) = posts_for(&look, &mut known, limits, until);
            if !open.is_empty() {
                // Only a word of advice: it may take next to nothing.
                let until = work::used() + steps / ADVICE + ADVICE_LEAST;
                let place = |fault: Fault| {
                    let has_room = |wide: &f64| look.flat_post(&fault, &[], *wide, until).is_some();
                    let flat = FLAT.into_iter().find(has_room);
                    Unmendable {
                        at: look.place_of(&fault),
                        why: fault.why,
                        flat,
                    }
                };
                let places = open.into_iter().map(place).collect();
                return Err(Unmended { why, places });
            }
            let made = self.swept(now, travel, posts.clone(), Some(&look));
            why = match made.result {
                Ok(shape) => return Ok(Mended { shape, posts }),
                Err(stop) => said(stop),
            };
            let mut new = made.faults;
            if new.is_empty() {
                break;
            }
            // What is wrong beside a post belongs to its place.
            for (fault, post) in known.iter_mut().zip(&posts) {
                let (here, rest): (Vec<Fault>, Vec<Fault>) = (new.into_iter())
                    .partition(|f| f.points.iter().any(|p| post.depth(*p) > -BESIDE_POST));
                new = rest;
                if !here.is_empty() {
                    fault.still(post, here);
                }
            }
            known.extend(new);
            known = gathered(known, TOGETHER);
        }
        let places = Vec::new();
        Err(Unmended { why, places })
    }
}

/// The posts for these places, one for each in their order, and the places that have none.
fn posts_for(
    look: &Sweep,
    known: &mut Vec<Fault>,
    limits: &Limits,
    until: u64,
) -> (Vec<Post>, Vec<Fault>) {
    'again: loop {
        let (mut posts, mut open): (Vec<Post>, Vec<Fault>) = (Vec::new(), Vec::new());
        for i in 0..known.len() {
            let post = look.post(&known[i], &posts, limits, until);
            if let Some(post) = post {
                posts.push(post);
                continue;
            }
            // Two that are in each other's way become one, and so do two of which one alone has no spot: often they are the
            // two ends of one tangle, and a side of any spot round one of them runs through it.
            let next = (0..known.len())
                .filter(|&j| j != i)
                .map(|j| (known[i].apart(&known[j]), j))
                .min_by(|a, b| a.0.total_cmp(&b.0))
                .filter(|next| next.0 < IN_THE_WAY);
            match next {
                Some((_, j)) => {
                    let other = known.remove(i.max(j));
                    known[i.min(j)].join(other);
                    continue 'again;
                }
                None => open.push(known[i].clone()),
            }
        }
        return (posts, open);
    }
}

struct Made {
    sweep: Sweep,
    result: Step<Shape>,
    faults: Vec<Fault>,
    /// The steps of work that it took.
    steps: u64,
}

struct Mended {
    shape: Shape,
    posts: Vec<Post>,
}

impl Mended {
    /// The result turned back by `by`, and where it was mended.
    fn told(self, by: &Trsf, travel: f64) -> Answer<(Shape, Vec<Mend>)> {
        let mend = |post: Post| {
            let at = post.place(travel).transformed(by);
            Mend {
                at: [at.x(), at.y(), at.z()],
                width: post.width(),
                outside: post.outside,
                is_flat: post.is_flat,
            }
        };
        Ok((
            moved(self.shape, by)?,
            self.posts.into_iter().map(mend).collect(),
        ))
    }
}

/// The places over which no sheet can be carried on come with the width (mm) of a post that has room there.
struct Unmended {
    why: String,
    places: Vec<Unmendable>,
}

struct Unmendable {
    at: Pnt,
    why: String,
    flat: Option<f64>,
}

impl Unmended {
    fn said(&self, by: &Trsf) -> String {
        if self.places.is_empty() {
            return format!("mended it still fails: {}", self.why);
        }
        let place = |place: &Unmendable| {
            let at = place.at.transformed(by);
            let post = place.flat.map_or_else(String::new, |wide| {
                format!("; a flat post {wide} mm wide would cover it")
            });
            let (x, y, z) = (at.x(), at.y(), at.z());
            format!("near {x:.3} {y:.3} {z:.3} ({}{post})", place.why)
        };
        let places: Vec<String> = self.places.iter().map(place).collect();
        format!(
            "the borders of its faces do not come out, and no face can be carried on over the others {}",
            places.join(", ")
        )
    }
}

fn moved(shape: Shape, by: &Trsf) -> Answer<Shape> {
    if *by == Trsf::default() {
        return Ok(shape);
    }
    transformed(&shape, by)
}

fn said(stop: Stop) -> String {
    match stop {
        Stop::Wrong(what, _)
        | Stop::Unusable(what, _)
        | Stop::TooFine(what)
        | Stop::TooMuch(what) => what,
        Stop::Gap(width) => format!("a gap of {width} mm"),
    }
}

fn tell(what: impl FnOnce() -> String) {
    if crate::error::is_logged() {
        eprintln!("{}", what());
    }
}

/// `width` in thousandths, rounded up: somebody who lets the part travel as far as they are told gets a result. What the
/// numbers leave over a thousandth is less than [`TOUCHING`].
fn rounded_up(width: f64) -> f64 {
    ((width - TOUCHING / 2.0) * 1e3).ceil() / 1e3
}

#[cfg(test)]
pub(super) mod tests {
    use super::super::cavity::tests::with_a_tongue;
    use super::super::mend::tests::pyramid;
    use super::super::Vec2;
    use super::*;
    use occt_brepbuilder::make_solid::MakeSolid;
    use occt_brepbuilder2::brep_lib::orient_closed_solid;
    use occt_gp::Ax1;
    use occt_sewing::Sewing;
    use occt_topo::Builder;

    /// A cube of 6 mm whose six sides are spline patches that do not quite meet: every pole is up to `off` (mm) beside its
    /// place, another way for each number `seed`. Seen along a side it has places that do not come out.
    pub(in crate::swept) fn rough_cube(off: f64, seed: u64) -> Shape {
        let mut state = seed.wrapping_mul(0x9E37_79B9_7F4A_7C15) | 1;
        let mut aside = || {
            state ^= state << 13;
            state ^= state >> 7;
            state ^= state << 17;
            off * ((state >> 11) as f64 / (1u64 << 52) as f64 - 1.0)
        };
        let mut ctx = crate::context::empty_ctx();
        let mut ctx = ctx.pin_mut();
        let mut sewing = Sewing::new(3.0 * off, true, true, true, false);
        sewing.set_max_tolerance(6.0 * off);
        for side in 0..6 {
            let mut poles = Vec::new();
            for (i, j) in (0..4).flat_map(|j| (0..4).map(move |i| (i, j))) {
                let [a, b] = [i, j].map(|k| f64::from(k) * 2.0 - 3.0);
                let at = match side {
                    0 => [3.0, a, b],
                    1 => [-3.0, b, a],
                    2 => [b, 3.0, a],
                    3 => [a, -3.0, b],
                    4 => [a, b, 3.0],
                    _ => [b, a, -3.0],
                };
                poles.extend(at.map(|x| x + aside()));
            }
            let patch = ctx.surface_patch(4, &poles).unwrap();
            sewing.add(ctx.shape(patch).unwrap()).unwrap();
        }
        sewing.perform().unwrap();
        let sewn = sewing.sewed_shape().clone();
        assert_eq!(sewn.shape_type(), ShapeEnum::Shell);
        let shells = [occt_topo::Shell::from_shape_unchecked(sewn)];
        let mut solid = MakeSolid::from_shells(&shells).unwrap().solid().clone();
        assert!(orient_closed_solid(&mut solid).unwrap());
        solid.into_shape()
    }

    fn ladder<'a>(solid: &'a Shape, scan: bool, steps: u64) -> Ladder<'a> {
        Ladder {
            solid,
            turn: Trsf::default(),
            travel: 20.0,
            clearance: 0.0,
            limits: Limits::default(),
            scan,
            steps,
            trials: Vec::new(),
            cannot: None,
            why: None,
            place: None,
            unmended: None,
            stopped: None,
            tried: Vec::new(),
        }
    }

    /// That cube, seen nearly along its sides: the first exact attempts do not come out right.
    const ROUGH: (f64, u64) = (1.2e-2, 7);

    fn rough_ladder(solid: &Shape, scan: bool, steps: u64) -> Ladder<'_> {
        let mut ladder = ladder(solid, scan, steps);
        let way = Dir::new(0.01, 0.02, 1.0).unwrap();
        ladder
            .turn
            .set_transformation_to(&Ax3::from_pnt_dir(ORIGIN, way));
        ladder
    }

    /// At a corner of loose edges the curves miss it by as much as the edges are loose. So near to it their sides are
    /// chance.
    #[test]
    fn a_rough_part_comes_out_at_its_first_attempt() {
        for seed in [7, 10, 14] {
            let cube = rough_cube(5e-3, seed);
            let mut ladder = rough_ladder(&cube, false, u64::MAX);
            assert!(ladder.climb().unwrap().is_some());
            assert_eq!(ladder.tried, [Tried::Exact], "{seed}");
        }
    }

    #[test]
    fn a_scan_is_mended_after_its_first_attempt() {
        assert_eq!(order(true), [Try::First(1), Try::Mend, Try::All, Try::Mend]);
        assert_eq!(order(false), [Try::First(2), Try::All, Try::Mend]);
        let cube = rough_cube(ROUGH.0, ROUGH.1);
        let mut scan = rough_ladder(&cube, true, 4_000_000);
        assert!(work::limited(scan.steps, || scan.climb()).is_err());
        assert_eq!(scan.tried, [Tried::Exact, Tried::Mended]);
        let mut small = rough_ladder(&cube, false, 4_000_000);
        assert!(work::limited(small.steps, || small.climb()).is_err());
        assert!(small.tried.len() > 1);
        assert!(small.tried.iter().all(|t| *t == Tried::Exact));
    }

    #[test]
    fn nothing_is_tried_at_a_scan_after_its_mending_failed() {
        let part = pyramid();
        let tried = |scan: bool| {
            let mut ladder = ladder(&part, scan, u64::MAX);
            ladder.unmended = Some(("no sheet can be carried on".into(), true));
            let comes_out = ladder.climb().unwrap().is_some();
            (comes_out, ladder.tried.len())
        };
        assert_eq!(tried(true), (false, 0));
        assert_eq!(tried(false), (true, 1));
    }

    #[test]
    fn the_steps_are_enough_for_one_attempt_and_all_rounds_of_mending() {
        // For a part of 16,000 faces with a clearance. The growing, and an attempt or a round, take less than this.
        let (growing, attempt) = (820_000_000, 40_000_000_000);
        let all = growing + (1 + ROUNDS as u64) * attempt;
        let limit = steps_for(STEPS * 15_917);
        assert_eq!(limit, 319_340_000_000);
        assert!(limit > all + all / 10);
        assert!(steps_for(STEPS_ATTEMPT * 15_917) > attempt + attempt / 2);
    }

    #[test]
    fn what_was_wrong_is_said_where_the_steps_run_out() {
        let cube = rough_cube(ROUGH.0, ROUGH.1);
        // Enough for the attempt, but not for the mending; and not even for the attempt.
        let Err(Failure::Said(said)) = rough_ladder(&cube, true, 4_000_000).run() else {
            panic!("no fault of the geometry");
        };
        let why = "a face's border jumps by ";
        assert!(said.contains(why), "{said}");
        assert!(said.contains(" (in space near "), "{said}");
        let ran_out = "ran out after 1 attempt(s), while it was mended";
        assert!(said.ends_with(ran_out), "{said}");
        let few = rough_ladder(&cube, true, 100_000).run();
        let Err(Failure::Coded("E0519", said)) = few else {
            panic!("it was not stopped");
        };
        assert!(said.contains("the geometry kernel was stopped"), "{said}");
        // An attempt that has a fault of its own and no steps left is still told by the fault, and nothing else is tried.
        let small = rough_ladder(&cube, false, 4_000_000).run();
        let Err(Failure::Said(said)) = small else {
            panic!("no fault of the geometry");
        };
        assert!(said.contains("(in space near "), "{said}");
        assert!(
            !said.contains("E0519") && !said.contains("a panic"),
            "{said}"
        );
    }

    /// Two sides of a box on its corner, moved along +z, as if the first attempt had been wrong at `at`.
    fn mended_box(at: Vec2, seen: [bool; 2], limits: &Limits) -> Result<Mended, Unmended> {
        let mut turn = Trsf::default();
        let axis = Dir::new(1.0, 0.4, 0.0).unwrap();
        turn.set_rotation(&Ax1::new(ORIGIN, axis), 0.5);
        let shape = occt_prim::api::MakeBox::new(10.0, 8.0, 6.0)
            .solid()
            .unwrap();
        let source = Source {
            shape: transformed(&shape.into_shape(), &turn).unwrap(),
            grown: false,
            crossings: Vec::new(),
        };
        let trial = Trial::new(source, Way::Itself, u64::MAX);
        let now = trial.left[0];
        let mut first = trial.swept(now, 20.0, Vec::new(), None);
        assert!(first.result.is_ok());
        first.result = Err(Stop::Wrong("a test".into(), None));
        first.faults = vec![Fault::new(at, seen, "a test".into())];
        trial.mended(now, 20.0, first, limits)
    }

    #[test]
    fn what_is_wrong_at_a_place_is_mended() {
        let limits = Limits::default();
        let mended =
            mended_box([4.0, 1.0], [false, true], &limits).unwrap_or_else(|e| panic!("{}", e.why));
        assert_eq!(mended.posts.len(), 1);
        let (shape, mends) = mended.told(&Trsf::default(), 20.0).unwrap();
        assert!(Analyzer::new(&shape, true)
            .unwrap()
            .is_valid_shape()
            .unwrap());
        assert!(!mends[0].is_flat && mends[0].outside < 1.1e-3 && mends[0].width < 0.02);
        assert!((mends[0].at[0] - 4.0).abs() < 0.01 && (mends[0].at[1] - 1.0).abs() < 0.01);
    }

    #[test]
    fn a_grown_part_that_is_too_near_is_not_tried_again() {
        let sized = |more: f64| -> Shape {
            let made = occt_prim::api::MakeBox::new(10.0, 8.0, 6.0 + more).solid();
            made.unwrap().into_shape()
        };
        let with = |more: f64| {
            let source = grown(&sized(0.0), 0.3, Way::Exact).unwrap().unwrap();
            let mut trial = Trial::new(source, Way::Exact, u64::MAX);
            trial.given = Some(Given::new(&sized(more), 0.3, Trsf::default()));
            let now = trial.left.pop_front().unwrap();
            (trial.attempt(now, 20.0).unwrap(), trial)
        };
        // 0.3 mm less 1 % is too far off, 0.002 mm are the most.
        assert!(matches!(with(1.9e-3).0, Outcome::Done(_)));
        let (Outcome::Failed(why), trial) = with(5e-3) else {
            panic!("it was handed out");
        };
        assert!(
            why.starts_with("the grown part is 0.2950 mm from the part, less than the clearance"),
            "{why}"
        );
        assert!(trial.left.is_empty());
        let (at, _) = trial.place(&Trsf::default()).unwrap();
        assert!((at.z() - 6.3).abs() < 1e-3, "{}", at.z());
    }

    #[test]
    fn a_volume_that_nothing_can_be_cut_with_is_not_handed_out() {
        let part = occt_prim::api::MakeBox::new(10.0, 8.0, 6.0)
            .solid()
            .unwrap();
        let source = Source {
            shape: part.into_shape(),
            grown: false,
            crossings: Vec::new(),
        };
        let trial = Trial::new(source, Way::Itself, u64::MAX);
        let mut sweep = Sweep::default();
        let volume = sweep.run(&trial.source.shape, 20.0).unwrap();
        let mut faults = Vec::new();
        assert!(trial.checked(&sweep, volume, 20.0, &mut faults).is_ok());
        assert!(faults.is_empty());
        // Every other check takes this one for the volume of the box: what is wrong is 0.0002 mm wide.
        let wrong = with_a_tongue();
        let refused = trial.checked(&sweep, wrong, 20.0, &mut faults);
        let Err(Stop::Wrong(why, None)) = refused else {
            panic!("it was handed out");
        };
        assert!(why.starts_with("a block cannot be cut with it: "), "{why}");
        let [fault] = &faults[..] else {
            panic!("{} places", faults.len());
        };
        assert!((fault.points[0][0] - 10.0).abs() < 1e-3);
    }

    #[test]
    fn a_place_without_a_spot_is_joined_to_the_one_beside_it() {
        let mut look = Sweep::default();
        look.run(&pyramid(), 20.0).unwrap();
        for (aside, left) in [(0.03, 1), (0.06, 2)] {
            let at = |x: f64| Fault::new([x, 0.0], [false, true], "a test".into());
            let mut known = vec![at(0.0), at(aside)];
            let (posts, open) = posts_for(&look, &mut known, &Limits::default(), u64::MAX);
            assert_eq!((known.len(), posts.len() + open.len()), (left, left));
        }
    }

    #[test]
    fn a_place_that_cannot_be_mended_is_told_with_the_post_it_needs() {
        let source = Source {
            shape: pyramid(),
            grown: false,
            crossings: Vec::new(),
        };
        let trial = Trial::new(source, Way::Itself, u64::MAX);
        let now = trial.left[0];
        let mut first = trial.swept(now, 20.0, Vec::new(), None);
        first.result = Err(Stop::Wrong("a test".into(), None));
        first.faults = vec![Fault::new([0.0, 0.0], [false, true], "a test".into())];
        let limits = Limits::default();
        let Err(unmended) = trial.mended(now, 20.0, first, &limits) else {
            panic!("it was mended");
        };
        let said = unmended.said(&Trsf::default());
        assert!(said.contains("near 0.000 0.000 25.000"), "{said}");
        assert!(
            said.contains("a flat post 0.05 mm wide would cover it"),
            "{said}"
        );
    }

    /// The rim of a funnel, moved almost in its own plane, turns over within a thousandth of a mm: a face without an area,
    /// valid as it is, and every block it is cut out of is wrong.
    #[test]
    fn what_moves_almost_in_the_plane_of_its_rim_can_be_cut_out() {
        let mut ctx = crate::new_ctx(crate::Digests {
            mesh_key: |_, _| false,
            face_key: |_| [0; 32],
        });
        let mut c = ctx.pin_mut();
        let outside = c.cone(20.0, 8.0, 24.0).unwrap();
        let inside = c.cone(17.0, 5.0, 26.0).unwrap();
        let inside = c.translate(inside, 0.0, 0.0, -1.0).unwrap();
        let funnel = c.cut(outside, inside).unwrap();
        let swept = c.swept_volume(funnel, [0.0, -1.0, 8e-5], 90.0, 0.0);
        let swept = swept.unwrap_or_else(|e| panic!("{}", e.what()));
        assert!(c.brep_check_valid(swept).unwrap() && c.swept_mends(swept).is_empty());
        let block = c.box3(50.0, 50.0, 34.0).unwrap();
        let block = c.translate(block, -25.0, -25.0, -5.0).unwrap();
        let cavity = c.cut(block, swept).unwrap();
        assert!(c.brep_check_valid(cavity).unwrap());
    }

    #[test]
    fn a_part_that_is_open_is_refused_with_the_place() {
        let whole = occt_prim::api::MakeBox::new(10.0, 8.0, 6.0)
            .solid()
            .unwrap();
        let (shell, open) = (Builder.make_shell(), Builder.make_solid());
        for face in Explorer::find(&whole, ShapeEnum::Face) {
            let (_, _, z0, _, _, z1) = crate::bounds::wide_box(&face).unwrap().get().unwrap();
            if z1 - z0 > 1.0 || z0 > 1.0 {
                Builder.add(&shell, &face).unwrap();
            }
        }
        Builder.add(&open, &shell).unwrap();
        let open = open.into_shape();
        let Err(Failure::Said(said)) = ladder(&open, false, u64::MAX).run() else {
            panic!("an open box was swept");
        };
        let at = said.split_once("not a closed manifold solid (in space near ");
        let at = at.unwrap_or_else(|| panic!("{said}")).1;
        let at: Vec<f64> = at
            .trim_end_matches(')')
            .split(' ')
            .map(|x| x.parse().unwrap())
            .collect();
        assert!(at.len() == 3 && at[2].abs() < 1e-3, "{said}");
    }

    #[test]
    fn a_stop_keeps_the_first_place_it_got() {
        let stop = || Stop::Wrong("a test".into(), None);
        let seen = stop()
            .seen_at([1.0, 2.0], [true, false])
            .seen_at([3.0, 4.0], [true, true])
            .on_part(Some(ORIGIN));
        assert_eq!(seen.place(), Some(Place::Seen([1.0, 2.0], [true, false])));
        assert_eq!(said(seen), "a test near 1.00000 2.00000");
        assert_eq!(stop().seen_at([f64::NAN, 0.0], [true, true]).place(), None);
        assert_eq!(
            Stop::Unusable("a test".into(), None)
                .on_part(Some(ORIGIN))
                .place(),
            Some(Place::Part(ORIGIN))
        );
    }

    #[test]
    fn a_long_move_a_hair_beside_z_ends_beside_it() {
        // Up to 4.5e-8 there is no telling from the z of the direction, which is 1.
        for lean in [4e-8f64, -3e-9] {
            let mut ctx = crate::context::empty_ctx();
            let mut c = ctx.pin_mut();
            let part = c.box3(10.0, 12.0, 3.0).unwrap();
            let swept = c.swept_volume(part, [lean, 0.0, 1.0], 1e5, 0.0).unwrap();
            let wide = c.bounding_extent(swept, 1.0, 0.0, 0.0).unwrap();
            let aside = lean.abs() * 1e5;
            assert!((wide - 10.0 - aside).abs() < 0.02 * aside, "{lean}: {wide}");
        }
        let lean = Dir::new(1e-9, 0.0, 1.0).unwrap();
        assert!(is_upwards(lean, 100.0) && !is_upwards(lean, 1000.0));
        assert!(!is_upwards(Dir::new(0.0, 0.0, -1.0).unwrap(), 1.0));
    }

    #[test]
    fn a_gap_is_told_as_a_travel_that_closes_it() {
        assert_eq!(rounded_up(10.0 + 2e-10).to_string(), "10");
        assert_eq!(rounded_up(3.30012).to_string(), "3.301");
        assert_eq!(rounded_up(0.25).to_string(), "0.25");
    }
}
