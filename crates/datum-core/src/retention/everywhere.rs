//! What holds a part on its pin / guide wherever it can be: at every angle it can turn to
//! ([`super::turns`]) and at every place its play leaves it ([`super::wall`]). And where nothing
//! does, an angle at which it comes off.

use super::bore::{placed, Rod};
use super::plan_view::{Arc, Solid};
use super::slide_off::Scene;
use super::wall::{Pair, Place, MAX_WORK};
use super::{boxes_overlap, way_round};
use crate::assembly::Transform;
use crate::assembly_collision::PRESS_FIT_ALLOWANCE;
use crate::collide::{judge_verdict, MeshInstance, Verdict};
use crate::geom::{BBox, GeometryBackend, Handle};
use std::collections::BTreeMap;
use std::f64::consts::{PI, TAU};
use std::rc::Rc;

/// How far (mm) before the first sampled hit the stop may begin.
const BEFORE_MM: f64 = 0.5;
/// Of how many angles at which nothing is seen in the way the way off is certified.
const TRIED: usize = 3;
/// The largest step (rad) in which a part is turned to such an angle, the farthest (mm) any point of
/// it moves in one, and the most steps.
const TURN_STEP: f64 = 3.0 * PI / 180.0;
const STEP_MM: f64 = 0.5;
const STEPS: usize = 2000;

/// The slide that is asked about: the claimant's body `moving` along `d` past `stops`, on `rod`.
#[derive(Clone, Copy)]
pub(super) struct Slide<'a> {
    pub rod: &'a Rod,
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

/// The slide with both bodies read, and what is known of it.
pub(super) struct Everywhere<'a> {
    slide: Slide<'a>,
    pair: Pair,
    /// The angles it can turn to.
    turns: Vec<Arc>,
    pub(super) work: usize,
}

impl<'a> Everywhere<'a> {
    /// `turns`: the angles the claimant's joint can take; `to`: how far (mm) it slides at most.
    pub(super) fn read(
        scene: &Scene,
        backend: &mut impl GeometryBackend,
        seen: &mut Seen,
        slide: Slide<'a>,
        (turns, to): (Vec<Arc>, f64),
    ) -> Everywhere<'a> {
        let frame = slide.rod.frame();
        if seen.frame.as_ref() != Some(frame) {
            *seen = Seen {
                frame: Some(*frame),
                parts: BTreeMap::new(),
            };
        }
        let home = frame.inverse();
        // (A part without a mesh proves nothing: it is left out.)
        let mut read = |of: &[usize]| -> Vec<Rc<Solid>> {
            let mut solid = |&m: &usize| {
                let known = seen.parts.entry(m).or_insert_with(|| {
                    let h = scene.handles.get(m).copied().flatten()?;
                    Some(Rc::new(Solid::read(m, &mesh_of(backend, h)?, &home)))
                });
                known.clone()
            };
            of.iter().filter_map(&mut solid).collect()
        };
        let (moving, still) = (read(slide.moving), read(slide.stops));
        let play = slide.most_room(to);
        Everywhere {
            pair: Pair::new(moving, still, slide.up(), play),
            slide,
            turns,
            work: 0,
        }
    }

    /// The part that holds the claimant wherever it can be, somewhere on its slide between `from`
    /// and `to` (mm); else what keeps it from being shown.
    pub(super) fn wall(&mut self, (from, to): (f64, f64)) -> Result<Vec<usize>, Gap> {
        let before = (from - BEFORE_MM).max(0.0);
        // (No angle at all is nothing shown.)
        if before >= to || self.turns.is_empty() {
            return Err(Gap::Open);
        }
        let hub = self.slide.hub;
        let turns = self.own_turns();
        let mut gap = None;
        for s in self.pair.places((before, to), from) {
            let Some(room) = self.slide.room(s) else {
                continue;
            };
            match self.pair.at(s, &turns, room, &mut self.work) {
                Place::Shut(by) => {
                    // (Several may hold it here: the one it runs into first is the one to name.)
                    let first = self.slide.stops.first().copied();
                    let met = first.filter(|&m| {
                        by.as_slice() != [m]
                            && gap.is_none()
                            && self.pair.alone(m, s, &turns, &mut self.work)
                    });
                    return Ok(met.map_or(by, |m| vec![m]));
                }
                Place::Free(turn, [x, y]) => {
                    let aside = x != 0.0 || y != 0.0;
                    let turn = self.shown(if hub { turn } else { -turn });
                    gap = Some(if aside { Gap::Aside } else { Gap::Turned(turn) });
                }
                Place::Open => gap = Some(Gap::Open),
            }
            if self.work > MAX_WORK {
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
    pub(super) fn free_turns(&self, slid: (f64, f64)) -> Vec<(f64, Option<usize>)> {
        let mut turns = self.own_turns();
        if self.turns_freely() {
            turns = vec![(-PI, PI)];
        }
        let blocked = |slid| way_round::blocked(&self.pair, &self.pair.passing(slid));
        let Some((there, here)) = blocked(slid).zip(blocked((0.0, 0.0))) else {
            return Vec::new();
        };
        let ((back, on), ends) = way_round::reach(&here);
        let mut free = way_round::free(&turns, &there);
        // (The two pieces beside the half turn are one.)
        if let (true, [first, .., last]) = (self.turns_freely(), &free[..]) {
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
            let ways = if self.turns_freely() {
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
    pub(super) fn turns_to(
        &self,
        scene: &Scene,
        backend: &mut impl GeometryBackend,
        turn: f64,
    ) -> Result<(), Option<usize>> {
        let far = (turn.abs() * self.pair.keep() / STEP_MM).max(turn.abs() / TURN_STEP);
        if far > STEPS as f64 {
            return Err(None);
        }
        let steps = far.ceil().max(1.0) as usize;
        let mut read = |of: &[usize]| -> Vec<(usize, MeshInstance)> {
            let mesh = |&m: &usize| {
                let h = scene.handles.get(m).copied().flatten()?;
                Some((m, mesh_of(backend, h)?))
            };
            of.iter().filter_map(mesh).collect()
        };
        let own = read(self.slide.moving);
        let other: Vec<(usize, MeshInstance, BBox)> = (read(self.slide.stops).into_iter())
            .map(|(m, stop)| {
                let b = stop.world_box();
                (m, stop, b)
            })
            .collect();
        let runs_into = |by: f64| -> Option<usize> {
            let to = self.slide.turn_by(by);
            own.iter().find_map(|(_, part)| {
                let part = part.moved(&to);
                let b = part.world_box();
                let hit = |stop: &&(usize, MeshInstance, BBox)| {
                    boxes_overlap(&b, &stop.2)
                        && judge_verdict(&part, &stop.1, PRESS_FIT_ALLOWANCE, 1.0)
                            == Verdict::Collide
                };
                other.iter().find(hit).map(|stop| stop.0)
            })
        };
        let hit = (1..=steps).find_map(|k| runs_into(turn * k as f64 / steps as f64));
        hit.map_or(Ok(()), |m| Err(Some(m)))
    }
}

/// The mesh of the solids of `h`, however far it is from the real surface.
fn mesh_of(backend: &mut impl GeometryBackend, h: Handle) -> Option<MeshInstance> {
    let whole = backend.coarse_mesh(h);
    whole.or_else(|| Some(backend.solids_collision_mesh(h)?.mesh))
}

impl Slide<'_> {
    /// Along the pin frame's `+Z` (1) or against it (-1).
    fn up(&self) -> f64 {
        let z = self.rod.frame().z_axis();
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
        self.rod.room(self.moved(s))
    }

    /// The most [`Self::room`] anywhere up to `to`.
    fn most_room(&self, to: f64) -> f64 {
        let (a, b) = (self.moved(0.0), self.moved(to));
        self.rod.most_room((a.min(b), a.max(b)))
    }

    /// The claimant's turn when hub and pin turn by `turn` against each other.
    fn turn_by(&self, turn: f64) -> Transform {
        let own = if self.hub { turn } else { -turn };
        let frame = self.rod.frame();
        let about = frame.compose(&crate::mechanism::rot_z_transform(own));
        about.compose(&frame.inverse())
    }
}
