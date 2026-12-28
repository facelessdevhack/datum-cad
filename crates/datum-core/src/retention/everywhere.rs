//! What holds a part on its pin / guide wherever it can be: at every angle it can turn to
//! ([`super::turns`]) and at every place its play leaves it ([`super::wall`]). And where nothing
//! does, an angle at which it comes off.

use super::bore::{placed, Rod};
use super::kept::{Kept, Proofs, Sought, SIZES};
use super::plan_view::{Arc, Extent, Solid};
use super::slide_off::Scene;
use super::wall::{Pair, Place, Proof, Slid, MAX_WORK, PLACE_WORK};
use super::{boxes_overlap, round, way_round};
use crate::assembly::Transform;
use crate::assembly_collision::PRESS_FIT_ALLOWANCE;
use crate::collide::{judge_verdict, MeshInstance, Verdict};
use crate::geom::{BBox, GeometryBackend, Handle};
use std::collections::BTreeMap;
use std::f64::consts::{PI, TAU};
use std::rc::Rc;

/// How far (mm) before the first sampled hit the stop may begin.
const BEFORE_MM: f64 = 0.5;
/// So far (mm) after a slide begins what a part only touches where it is drawn is no longer beside it, and
/// so far before the first sampled hit it may touch what it runs into.
const TOUCH_MM: f64 = 0.1;
const STOP_MM: f64 = 1.0;
/// Of how many angles at which nothing is seen in the way the way off is certified.
const TRIED: usize = 3;
/// How many parts are asked by themselves, at how many places, and how long at each.
const QUICK_STOPS: usize = 6;
const QUICK_PLACES: usize = 4;
const QUICK_WORK: usize = PLACE_WORK / 4;
/// The largest step (rad) in which a part is turned to such an angle, the farthest (mm) any point of
/// it moves in one, and the most steps.
const TURN_STEP: f64 = 3.0 * PI / 180.0;
const STEP_MM: f64 = 0.5;
const STEPS: usize = 2000;

/// The slide that is asked about: the claimant's body `moving` along `d` past `stops`.
#[derive(Clone, Copy)]
pub(super) struct Slide<'a> {
    /// The pin / guide in its bore, if that holds it, and what it turns about.
    pub rod: Option<&'a Rod>,
    pub frame: &'a Transform,
    /// The hub / carriage slides, not the pin / guide.
    pub hub: bool,
    pub moving: &'a [usize],
    pub stops: &'a [usize],
    pub d: [f64; 3],
}

/// Every part of a machine: its solid and its box, by member.
pub(super) struct Solids {
    pub handles: Vec<Option<Handle>>,
    pub boxes: Vec<Option<BBox>>,
}

/// The parts read in the frame of one pin / guide: every claim on it asks for the same ones.
#[derive(Default)]
pub(super) struct Seen {
    frame: Option<Transform>,
    parts: BTreeMap<usize, Option<Rc<Solid>>>,
}

/// What was found where the slide has no wall.
#[derive(Clone, Debug, PartialEq)]
pub(super) enum Gap {
    /// Moved to the side it may pass.
    Aside,
    /// Turned by some angle (rad) it may pass.
    Turned(f64),
    /// Neither a wall nor a way past was shown.
    Open,
}

/// The slide, and what is known of it.
pub(super) struct Everywhere<'a> {
    slide: Slide<'a>,
    /// The angles it can turn to, and how far (mm) it slides at most.
    turns: Vec<Arc>,
    to: f64,
    /// The play of a `rail`'s carriage, where that was looked for ([`Self::keep`]).
    kept: Option<Kept>,
    /// What the last wall that was found rests on.
    rests: Vec<Proof>,
    /// Both bodies, once all of them were read.
    pair: Option<Pair>,
    pub(super) work: usize,
}

/// Where the parts of a machine are read from.
pub(super) struct Source<'a, 'b, B> {
    pub scene: &'a Scene<'b>,
    pub backend: &'a mut B,
    pub seen: &'a mut Seen,
}

impl<'a> Everywhere<'a> {
    pub(super) fn new(slide: Slide<'a>, turns: Vec<Arc>, to: f64) -> Everywhere<'a> {
        Everywhere {
            slide,
            turns,
            to,
            kept: None,
            rests: Vec::new(),
            pair: None,
            work: 0,
        }
    }

    /// Reads how far the play of a `rail` lets the claimant move and turn, on its parts `moving` and
    /// the partner's parts `still`, over the first `to` mm of its way: from now on it can take all of
    /// that. How far it moves (mm) and turns (rad) at most, and over how much of its way (mm) that is
    /// shown; `None` where it is not.
    pub(super) fn keep(
        &mut self,
        source: &mut Source<impl GeometryBackend>,
        (moving, still): (&[usize], &[usize]),
        (to, sought): (f64, Sought),
    ) -> Option<((f64, f64), f64)> {
        let sizes = if let Sought::This(..) = sought {
            &SIZES[..1]
        } else {
            &SIZES[..]
        };
        for &size in sizes {
            let (play, turn) = match sought {
                Sought::This(play, turn) => (play, turn),
                _ => size.most(),
            };
            let slid = Slid {
                up: self.slide.up(),
                far: self.to,
                play,
                turns: &[(-turn, turn)],
            };
            let pair = read(source, self.slide.frame, (moving, still), slid);
            let farther = |new: &Kept| self.kept.as_ref().is_none_or(|k| new.over() > k.over());
            if let Some(kept) = Kept::find(pair, to, (size, sought)).filter(farther) {
                self.turns = vec![(-kept.turn, kept.turn)];
                self.kept = Some(kept);
            }
            if self.kept.as_ref().is_some_and(|k| k.over() >= to) {
                break;
            }
        }
        let kept = self.kept.as_ref()?;
        Some(((kept.play, kept.turn), kept.over()))
    }

    /// Whether the play that was looked for lets it turn round, where it stands or after `at` mm.
    pub(super) fn turns_round(&mut self, at: f64) -> bool {
        let kept = self.kept.as_mut();
        kept.is_some_and(|kept| kept.turn >= PI && [0.0, at].iter().any(|s| kept.turns_round(*s)))
    }

    /// What the wall found after `at` mm rests on, piece by piece of the way: the box, then the wall.
    pub(super) fn rests_on(&self, at: f64) -> Proofs {
        let kept = self.kept.iter().flat_map(|kept| kept.proofs());
        let wall = ((at, at), self.rests.clone());
        kept.cloned().chain([wall]).collect()
    }

    /// The claimant's body and the `stops`: the parts of both that may meet at all.
    fn read(&self, from: &mut Source<impl GeometryBackend>, stops: &[usize]) -> Pair {
        let own = self.own_turns();
        read(
            from,
            self.slide.frame,
            (self.slide.moving, stops),
            self.slid(&own),
        )
    }

    /// How the claimant slides, turned by any of `turns`.
    fn slid<'b>(&self, turns: &'b [Arc]) -> Slid<'b> {
        Slid {
            up: self.slide.up(),
            far: self.to,
            play: match &self.kept {
                Some(kept) => kept.play,
                None => self.slide.most_room(self.to),
            },
            turns,
        }
    }

    /// How far (mm) at most the claimant can move to the side once it has slid `s`.
    fn room(&mut self, s: f64) -> Option<f64> {
        match &mut self.kept {
            Some(kept) => kept.reaches(s).then_some(kept.play),
            None => self.slide.room(s),
        }
    }

    /// The stops to ask by themselves: what it runs into first, then those whose boxes its own come to
    /// first after `before` (mm), those beside it from the start on last.
    fn first(&self, from: &Source<impl GeometryBackend>, before: f64) -> Vec<usize> {
        let home = self.slide.frame.inverse();
        let extent = |m: usize| {
            let b = from.scene.bboxes.get(m).copied().flatten()?;
            Some(Extent::of(&b, &home))
        };
        let own = self.own_turns();
        let slid = self.slid(&own);
        let moving: Vec<Extent> = self
            .slide
            .moving
            .iter()
            .filter_map(|&m| extent(m))
            .collect();
        let met = |&m: &usize| -> Option<(bool, f64, usize)> {
            let stop = extent(m)?;
            let ways = moving.iter().filter(|part| slid.meet(part, &stop));
            let first = ways.map(|part| slid.first(part, &stop)).reduce(f64::min)?;
            Some((first <= before, first, m))
        };
        let mut out: Vec<(bool, f64, usize)> = Vec::new();
        out.extend(self.slide.stops.iter().skip(1).filter_map(met));
        out.sort_by(|a, b| a.0.cmp(&b.0).then(a.1.total_cmp(&b.1)).then(a.2.cmp(&b.2)));
        let first = self.slide.stops.first().copied();
        let next = out.into_iter().map(|o| o.2);
        first.into_iter().chain(next).take(QUICK_STOPS).collect()
    }

    /// The part that holds the claimant wherever it can be, somewhere on its slide from `from` (mm)
    /// on, and where (mm); else what keeps it from being shown.
    pub(super) fn wall(
        &mut self,
        source: &mut Source<impl GeometryBackend>,
        from: f64,
    ) -> Result<(Vec<usize>, f64), Gap> {
        let before = (from - BEFORE_MM).max(0.0);
        // (No angle at all is nothing shown.)
        if before >= self.to || self.turns.is_empty() {
            return Err(Gap::Open);
        }
        // Each stop by itself first: a wall found so needs no other part read.
        for stop in self.first(source, before) {
            if self.work > MAX_WORK / 4 {
                break;
            }
            let alone = self.read(source, &[stop]);
            let found = self.wall_of(&alone, (before, from), (QUICK_PLACES, QUICK_WORK));
            if found.is_ok() {
                return found;
            }
            if self.slide.stops.len() == 1 {
                self.pair = Some(alone);
            }
        }
        let pair = match self.pair.take() {
            Some(pair) => pair,
            None => self.read(source, self.slide.stops),
        };
        let found = self.wall_of(&pair, (before, from), (usize::MAX, PLACE_WORK));
        self.pair = Some(pair);
        found
    }

    /// [`Self::wall`] made of the parts of `pair`, at the first `places` places, each looked at no
    /// longer than `most`.
    fn wall_of(
        &mut self,
        pair: &Pair,
        (before, from): (f64, f64),
        (places, most): (usize, usize),
    ) -> Result<(Vec<usize>, f64), Gap> {
        let hub = self.slide.hub;
        let turns = self.own_turns();
        let mut gap = None;
        let start = self.work;
        for s in pair
            .places((before, self.to), from)
            .into_iter()
            .take(places)
        {
            let Some(room) = self.room(s) else {
                continue;
            };
            match pair.at(s, (&turns, room), (&mut self.work, most)) {
                Place::Shut(by) => {
                    self.rests = pair.proofs();
                    // (Several may hold it here: the one it runs into first is the one to name.)
                    let first = self.slide.stops.first().copied();
                    let met = first.filter(|&m| {
                        by.as_slice() != [m]
                            && gap.is_none()
                            && pair.alone(m, s, &turns, &mut self.work)
                    });
                    return Ok((met.map_or(by, |m| vec![m]), s));
                }
                Place::Free(turn, [x, y]) => {
                    let aside = x != 0.0 || y != 0.0;
                    let turn = self.shown(if hub { turn } else { -turn });
                    // (Past the stop nothing is in its way where it stands either.)
                    if aside || turn != 0.0 || gap.is_none() {
                        gap = Some(if aside { Gap::Aside } else { Gap::Turned(turn) });
                    }
                }
                Place::Open => gap = Some(Gap::Open),
            }
            if self.work - start > MAX_WORK {
                break;
            }
        }
        // (Where it stands is no angle to turn to.)
        Err(gap.filter(|g| *g != Gap::Turned(0.0)).unwrap_or(Gap::Open))
    }

    /// The angles the moving body itself can take.
    fn own_turns(&self) -> Vec<Arc> {
        match self.slide.hub {
            true => self.turns.clone(),
            false => self.turns.iter().map(|&(a, b)| (-b, -a)).collect(),
        }
    }

    /// Whether any angle is one the claimant can turn to.
    fn turns_freely(&self) -> bool {
        self.turns.iter().any(|a| a.1 - a.0 >= TAU)
    }

    /// A turn (rad) as it is written: the shorter way round where it turns freely.
    fn shown(&self, turn: f64) -> f64 {
        if self.turns_freely() {
            turn - TAU * (turn / TAU - 1e-9).round()
        } else {
            turn
        }
    }

    /// The angles (rad, of the hub against the pin, from where it is drawn) at which nothing is
    /// seen in the way of the claimant between `from` and `to` (mm), those with the most room to
    /// either side first; and the part that keeps it from turning to one, where it stands.
    pub(super) fn free_turns(
        &mut self,
        source: &mut Source<impl GeometryBackend>,
        slid: (f64, f64),
    ) -> Vec<(f64, Option<usize>)> {
        let mut turns = self.own_turns();
        if turns.iter().all(|a| a.0 == a.1) {
            return Vec::new();
        }
        let pair = match self.pair.take() {
            Some(pair) => pair,
            None => self.read(source, self.slide.stops),
        };
        let freely = self.turns_freely();
        if freely {
            turns = vec![(-PI, PI)];
        }
        let pair = &*self.pair.insert(pair);
        let blocked = |slid| way_round::blocked(pair, &pair.passing(slid));
        let Some((there, here)) = blocked(slid).zip(blocked((0.0, 0.0))) else {
            return Vec::new();
        };
        let ((back, on), ends) = way_round::reach(&here);
        let mut free = way_round::free(&turns, &there);
        // (The two pieces beside the half turn are one.)
        if let (true, [first, .., last]) = (freely, &free[..]) {
            if first.0 == -PI && last.1 == PI {
                let whole = (last.0, first.1 + TAU);
                free.pop();
                free[0] = whole;
            }
        }
        free.sort_by(|p, q| {
            (q.1 - q.0)
                .total_cmp(&(p.1 - p.0))
                .then(p.0.total_cmp(&q.0))
        });
        free.truncate(TRIED);
        let middle = |&(a, b): &Arc| {
            let turn = 0.5 * (a + b);
            let ways = if freely {
                vec![turn, turn - TAU, turn + TAU]
            } else {
                vec![turn]
            };
            let way = ways.iter().find(|t| back < **t && **t < on);
            let stop = ends[usize::from(turn > 0.0)].filter(|_| way.is_none());
            let turn = way.copied().unwrap_or(turn);
            (if self.slide.hub { turn } else { -turn }, stop)
        };
        free.iter().map(middle).collect()
    }

    /// `turn` as [`Self::free_turns`] gives it, as it is written.
    pub(super) fn written(&self, turn: f64) -> f64 {
        self.shown(turn)
    }

    /// The machine with `own` (the claimant's body, all of it) turned to `turn`: the parts' solids
    /// and boxes. `None` where it cannot be built.
    pub(super) fn turned(
        &self,
        scene: &Scene,
        backend: &mut impl GeometryBackend,
        own: &[usize],
        turn: f64,
    ) -> Option<Solids> {
        let to = self.slide.turn_by(turn);
        let (mut handles, mut boxes) = (scene.handles.to_vec(), scene.bboxes.to_vec());
        for &m in own {
            let h = placed(backend, (*handles.get(m)?)?, &to)?;
            *boxes.get_mut(m)? = Some(backend.measure_bbox(h).ok()?);
            *handles.get_mut(m)? = Some(h);
        }
        Some(Solids { handles, boxes })
    }

    /// Whether the claimant can turn to `turn` where it stands without running into anything, looked
    /// at in small steps. The part in the way, if not; `None` for one where the steps are too many.
    pub(super) fn turns_to(&self, turn: f64) -> Result<(), Option<usize>> {
        let pair = self.pair.as_ref().ok_or(None)?;
        let far = (turn.abs() * pair.keep() / STEP_MM).max(turn.abs() / TURN_STEP);
        if far > STEPS as f64 {
            return Err(None);
        }
        let steps = far.ceil().max(1.0) as usize;
        let beside: Vec<_> = pair
            .beside()
            .map(|(part, stop)| (part, stop, stop.mesh.world_box()))
            .collect();
        let runs_into = |by: f64| -> Option<usize> {
            let to = self.slide.turn_by(by);
            let hit = |(part, stop, b): &&(&Solid, &Solid, BBox)| {
                let part = part.mesh.moved(&to);
                boxes_overlap(&part.world_box(), b)
                    && judge_verdict(&part, &stop.mesh, PRESS_FIT_ALLOWANCE, 1.0)
                        == Verdict::Collide
            };
            beside.iter().find(hit).map(|(_, stop, _)| stop.member)
        };
        let hit = (1..=steps).find_map(|k| runs_into(turn * k as f64 / steps as f64));
        hit.map_or(Ok(()), |m| Err(Some(m)))
    }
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
        play: SIZES[0].most().0,
        turns: &[(0.0, 0.0)],
    };
    read(from, frame, parts, slid).close()
}

/// Whether the claimant can turn all the way round its pin / guide, past everything of `slide`, from
/// where it is drawn until it comes to its stop after `at` mm ([`round`]).
pub(super) fn turns_round(from: &mut Source<impl GeometryBackend>, slide: Slide, at: f64) -> bool {
    let to = (at - STOP_MM).max(0.0);
    let slid = Slid {
        up: slide.up(),
        far: to,
        play: 0.0,
        turns: &[(-PI, PI)],
    };
    let pair = read(from, slide.frame, (slide.moving, slide.stops), slid);
    // (Of a part that cannot be read nothing is known.)
    let known = |m: &usize| {
        let boxed = from.scene.bboxes.get(*m).is_some_and(Option::is_some);
        boxed && !matches!(from.seen.parts.get(m), Some(None))
    };
    let way = [to.min(TOUCH_MM), to].map(|s| s * slide.up());
    let way = (way[0].min(way[1]), way[0].max(way[1]));
    slide.moving.iter().chain(slide.stops).all(known) && round::free(pair.beside(), way)
}

/// The parts of `moving` and `stops` that may meet at all on a slide `slid`, in `frame`.
fn read(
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

impl Slide<'_> {
    /// Along the pin frame's `+Z` (1) or against it (-1).
    pub(super) fn up(&self) -> f64 {
        let z = self.frame.z_axis();
        let along: f64 = (0..3).map(|i| z[i] * self.d[i]).sum();
        if along > 0.0 {
            1.0
        } else {
            -1.0
        }
    }

    /// The hub's move against the pin once the claimant has slid `s` (mm, along the pin's `+Z`).
    fn moved(&self, s: f64) -> f64 {
        s * if self.hub { self.up() } else { -self.up() }
    }

    /// How far (mm) at most the claimant can move to the side once it has slid `s`.
    fn room(&self, s: f64) -> Option<f64> {
        self.rod?.room(self.moved(s))
    }

    /// The most [`Self::room`] anywhere up to `to`.
    fn most_room(&self, to: f64) -> f64 {
        let (a, b) = (self.moved(0.0), self.moved(to));
        self.rod.map_or(0.0, |r| r.most_room((a.min(b), a.max(b))))
    }

    /// The claimant's turn when hub and pin turn by `turn` against each other.
    fn turn_by(&self, turn: f64) -> Transform {
        let own = if self.hub { turn } else { -turn };
        let frame = self.frame;
        let about = frame.compose(&crate::mechanism::rot_z_transform(own));
        about.compose(&frame.inverse())
    }
}
