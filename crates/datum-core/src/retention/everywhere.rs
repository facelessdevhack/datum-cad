//! What holds a part on its pin / guide wherever it can be: at every angle it can turn to
//! ([`super::turns`]) and at every place its play leaves it ([`super::wall`]). And where nothing
//! does, an angle at which it comes off.

use super::bore::{placed, Rod};
use super::plan_view::{Arc, Solid};
use super::slide_off::Scene;
use super::wall::{meets, Pair, Place, MAX_WORK};
use super::{boxes_overlap, turns};
use crate::assembly::Transform;
use crate::assembly_collision::PRESS_FIT_ALLOWANCE;
use crate::collide::{judge_verdict, MeshInstance, Verdict};
use crate::geom::{BBox, GeometryBackend, Handle};
use std::f64::consts::TAU;

/// How far (mm) before the first sampled hit the stop may begin.
const BEFORE_MM: f64 = 0.5;
/// How many angles are looked at for one at which nothing is in the way, and of how many of those
/// the way is then certified.
const ANGLES: usize = 24;
const TRIED: usize = 3;
/// The steps (rad) in which a part is turned to such an angle.
const TURN_STEP: f64 = 3.0 * std::f64::consts::PI / 180.0;

/// The slide that is asked about: the claimant's body `moving` along `d` past `stops`, on `rod`.
pub(super) struct Slide<'a> {
    pub rod: &'a Rod,
    pub connector: usize,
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
    pub(super) turns: Vec<Arc>,
    pub(super) work: usize,
}

impl<'a> Everywhere<'a> {
    pub(super) fn read(
        scene: &Scene,
        backend: &mut impl GeometryBackend,
        slide: Slide<'a>,
    ) -> Everywhere<'a> {
        let home = slide.rod.frame().inverse();
        // (A part without a mesh proves nothing: it is left out.)
        let mut read = |of: &[usize]| -> Vec<Solid> {
            let mesh = |&m: &usize| {
                let h = scene.handles.get(m).copied().flatten()?;
                Some(Solid::read(m, &mesh_of(backend, h)?, &home))
            };
            of.iter().filter_map(mesh).collect()
        };
        let pair = Pair {
            moving: read(slide.moving),
            still: read(slide.stops),
            up: slide.up(),
        };
        let turns = turns::declared(scene, slide.connector);
        Everywhere {
            slide,
            pair,
            turns,
            work: 0,
        }
    }

    /// The part that holds the claimant wherever it can be, somewhere on its slide between `from`
    /// and `to` (mm); else what keeps it from being shown.
    pub(super) fn wall(
        &mut self,
        scene: &Scene,
        (from, to): (f64, f64),
    ) -> Result<Vec<usize>, Gap> {
        let before = (from - BEFORE_MM).max(0.0);
        if before >= to {
            return Err(Gap::Open);
        }
        let places = self.pair.places((before, to), from);
        let gap = match self.wall_for(&places, &self.turns.clone()) {
            Ok(by) => return Ok(by),
            Err(gap) => gap,
        };
        let fixed = self.turns.iter().all(|a| a.0 == a.1);
        // Perhaps the machine does not let it turn that far.
        let Some(driven) = (!fixed)
            .then(|| turns::driven(scene, self.slide.connector))
            .flatten()
        else {
            return Err(gap);
        };
        let within = |a: &Arc| {
            let cut = self.turns.iter().map(|b| (a.0.max(b.0), a.1.min(b.1)));
            cut.filter(|c| c.0 <= c.1).collect::<Vec<_>>()
        };
        let any = self.turns == [turns::ANY];
        self.turns = match any {
            true => driven,
            false => driven.iter().flat_map(within).collect(),
        };
        self.wall_for(&places, &self.turns.clone())
    }

    fn wall_for(&mut self, places: &[f64], turns: &[Arc]) -> Result<Vec<usize>, Gap> {
        self.work = 0;
        let hub = self.slide.hub;
        let turns: Vec<Arc> = match hub {
            true => turns.to_vec(),
            false => turns.iter().map(|&(a, b)| (-b, -a)).collect(),
        };
        let mut gap = None;
        // (No angle at all is nothing shown.)
        let places = if turns.is_empty() { &[] } else { places };
        for &s in places {
            let Some(room) = self.slide.room(s) else {
                continue;
            };
            match self.pair.at(s, &turns, room, &mut self.work) {
                Place::Shut(by) => {
                    // (Several may hold it here: the one it runs into first is the one to name.)
                    let first = self.pair.still.first().map(|s| s.member);
                    let met = first.filter(|&m| {
                        gap.is_none() && self.pair.alone(m, s, &turns, &mut self.work)
                    });
                    return Ok(met.map_or(by, |m| vec![m]));
                }
                Place::Free(turn, [x, y]) => {
                    let aside = x != 0.0 || y != 0.0;
                    let turn = back(if hub { turn } else { -turn });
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

    /// The angles (rad, of the hub against the pin, from where it is drawn) at which nothing is
    /// seen in the way of the claimant between `from` and `to` (mm), the best first.
    pub(super) fn free_turns(&mut self, (from, to): (f64, f64)) -> Vec<f64> {
        let layers = self.pair.passing(from, to);
        let mut out: Vec<(usize, f64)> = Vec::new();
        for (a, b) in self.turns.clone() {
            if a == b {
                continue;
            }
            let full = b - a >= TAU;
            let step = (b - a) / (ANGLES - usize::from(!full)) as f64;
            let mut work = 0;
            let mut free = |k: usize| {
                let turn = a + step * k as f64;
                let own = if self.slide.hub { turn } else { -turn };
                !meets(&layers, own, &mut work) && work <= MAX_WORK
            };
            let free: Vec<bool> = (0..ANGLES).map(&mut free).collect();
            // The runs of free angles, and the middle of each.
            let first = free.iter().position(|f| !f).filter(|_| full).unwrap_or(0);
            let mut run: Vec<usize> = Vec::new();
            for k in (first..first + ANGLES).map(Some).chain([None]) {
                match k.filter(|k| free[k % ANGLES]) {
                    Some(k) => run.push(k),
                    None if run.is_empty() => {}
                    None => {
                        out.push((run.len(), a + step * run[run.len() / 2] as f64));
                        run.clear();
                    }
                }
            }
        }
        out.sort_by(|p, q| q.0.cmp(&p.0).then(p.1.total_cmp(&q.1)));
        out.truncate(TRIED);
        out.into_iter().map(|t| back(t.1)).collect()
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

    /// Whether the claimant can turn to `turn` where it stands, one way round or the other, without
    /// running into anything; a declared range says so by itself. The part in the way, if not.
    pub(super) fn turns_to(
        &self,
        scene: &Scene,
        backend: &mut impl GeometryBackend,
        turn: f64,
    ) -> Result<(), usize> {
        if self.turns != [turns::ANY] {
            return Ok(());
        }
        let mut read = |of: &[usize]| -> Vec<(usize, MeshInstance)> {
            let mesh = |&m: &usize| {
                let h = scene.handles.get(m).copied().flatten()?;
                Some((m, mesh_of(backend, h)?))
            };
            of.iter().filter_map(mesh).collect()
        };
        let (own, other) = (read(self.slide.moving), read(self.slide.stops));
        let runs_into = |by: f64| -> Option<usize> {
            let to = self.slide.turn_by(by);
            own.iter().find_map(|(_, part)| {
                let part = part.moved(&to);
                let near = |stop: &&(usize, MeshInstance)| {
                    boxes_overlap(&part.world_box(), &stop.1.world_box())
                };
                let hit = |stop: &&(usize, MeshInstance)| {
                    judge_verdict(&part, &stop.1, PRESS_FIT_ALLOWANCE, 1.0) == Verdict::Collide
                };
                other.iter().filter(near).find(hit).map(|stop| stop.0)
            })
        };
        let way = |by: f64| {
            let steps = (by.abs() / TURN_STEP).ceil().max(1.0) as usize;
            (1..=steps).find_map(|k| runs_into(by * k as f64 / steps as f64))
        };
        let round = if turn > 0.0 { turn - TAU } else { turn + TAU };
        match (way(turn), way(round)) {
            (Some(stop), Some(_)) => Err(stop),
            _ => Ok(()),
        }
    }
}

/// The mesh of the solids of `h`, however far it is from the real surface.
fn mesh_of(backend: &mut impl GeometryBackend, h: Handle) -> Option<MeshInstance> {
    let whole = backend.coarse_mesh(h);
    whole.or_else(|| Some(backend.solids_collision_mesh(h)?.mesh))
}

/// The same angle (rad) the shorter way round.
fn back(turn: f64) -> f64 {
    turn - TAU * (turn / TAU).round()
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

    /// How far (mm) at most the claimant can move to the side once it has slid `s`.
    fn room(&self, s: f64) -> Option<f64> {
        // (The hub's move against the pin.)
        let by = if self.hub { self.up() } else { -self.up() };
        self.rod.room(s * by)
    }

    /// The claimant's turn when hub and pin turn by `turn` against each other.
    fn turn_by(&self, turn: f64) -> Transform {
        let own = if self.hub { turn } else { -turn };
        let frame = self.rod.frame();
        let about = frame.compose(&crate::mechanism::rot_z_transform(own));
        about.compose(&frame.inverse())
    }
}
