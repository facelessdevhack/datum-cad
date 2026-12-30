//! An angle at which a part comes off its pin / guide, past what is in its way as it is drawn. The angles are
//! read from outlines at some levels (rad, of the moving body from where it is drawn): one that nothing is seen
//! at is only a proposal, and has to be certified.

use super::bore::placed;
use super::boxes_overlap;
use super::cage::{self, Source};
use super::plan_view::{Arc, Point, Solid};
use super::slide_off::Scene;
use super::wall::{without, Meet, Pair, Slid, LEAST_MM, MAX_WORK};
use crate::assembly::Transform;
use crate::assembly_collision::PRESS_FIT_ALLOWANCE;
use crate::collide::{judge_verdict, Verdict};
use crate::geom::{BBox, GeometryBackend, Handle};
use std::f64::consts::{PI, TAU};

/// Of how many angles at which nothing is seen in the way the way off is certified.
const TRIED: usize = 3;
/// The largest step (rad) in which a part is turned to such an angle, the farthest (mm) any point of
/// it moves in one, and the most steps.
const TURN_STEP: f64 = 3.0 * PI / 180.0;
const STEP_MM: f64 = 0.5;
const STEPS: usize = 2000;
/// How near (mm) to each other parts are that count as beside each other.
const BESIDE_MM: f64 = 1.0;

/// Every part of a machine: its solid and its box, by member.
pub(super) struct Solids {
    pub handles: Vec<Option<Handle>>,
    pub boxes: Vec<Option<BBox>>,
}

/// The claimant's body `moving` on its way along `d` past `stops`, and turned about the `z` axis of `frame`.
pub(super) struct WayRound<'a> {
    frame: &'a Transform,
    /// The hub / carriage slides, not the pin / guide.
    hub: bool,
    moving: &'a [usize],
    stops: &'a [usize],
    d: [f64; 3],
    /// The angles the hub can turn to against the pin, and how far (mm) it slides at most.
    turns: Vec<Arc>,
    to: f64,
    /// Both bodies, once they were read.
    pair: Option<Pair>,
}

impl<'a> WayRound<'a> {
    pub(super) fn new(
        (frame, hub): (&'a Transform, bool),
        (moving, stops): (&'a [usize], &'a [usize]),
        (d, to): ([f64; 3], f64),
        turns: Vec<Arc>,
    ) -> WayRound<'a> {
        WayRound {
            frame,
            hub,
            moving,
            stops,
            d,
            turns,
            to,
            pair: None,
        }
    }

    fn read(&mut self, source: &mut Source<impl GeometryBackend>) -> Pair {
        if let Some(pair) = self.pair.take() {
            return pair;
        }
        let z = self.frame.z_axis();
        let along: f64 = (0..3).map(|i| z[i] * self.d[i]).sum();
        let turns = self.own_turns();
        let slid = Slid {
            up: if along > 0.0 { 1.0 } else { -1.0 },
            far: self.to,
            back: 0.0,
            play: BESIDE_MM,
            turns: &turns,
        };
        cage::read(source, self.frame, (self.moving, self.stops), slid)
    }

    /// [`Self::turns_to`], once both bodies are read; a part that cannot be read is in the way.
    pub(super) fn is_free_to(
        &mut self,
        source: &mut Source<impl GeometryBackend>,
        turn: f64,
    ) -> bool {
        self.pair = Some(self.read(source));
        let all = self.moving.iter().chain(self.stops);
        source.seen.knows(all) && self.turns_to(turn).is_ok()
    }

    /// The angles the moving body itself can take.
    fn own_turns(&self) -> Vec<Arc> {
        match self.hub {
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
        let pair = self.read(source);
        let freely = self.turns_freely();
        if freely {
            turns = vec![(-PI, PI)];
        }
        let pair = &*self.pair.insert(pair);
        let blocked = |slid| blocked(pair, &pair.passing(slid)?);
        let Some((there, here)) = blocked(slid).zip(blocked((0.0, 0.0))) else {
            return Vec::new();
        };
        let ((back, on), ends) = reach(&here);
        let mut free = free(&turns, &there);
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
            (if self.hub { turn } else { -turn }, stop)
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
        let to = self.turn_by(turn);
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
            let to = self.turn_by(by);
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

    /// The claimant's turn when hub and pin turn by `turn` against each other.
    fn turn_by(&self, turn: f64) -> Transform {
        let own = if self.hub { turn } else { -turn };
        let frame = self.frame;
        let about = frame.compose(&crate::mechanism::rot_z_transform(own));
        about.compose(&frame.inverse())
    }
}

/// Angles that a part of the machine blocks.
type Blocked = (Arc, usize);

/// The angles at which some part is in the way at one of the `meets`; `None`: that takes too long.
fn blocked(pair: &Pair, meets: &[Meet]) -> Option<Vec<Blocked>> {
    let mut work = 0;
    let mut out: Vec<Blocked> = Vec::new();
    for meet in meets {
        let Some((part, stop)) = pair.outlines(meet) else {
            continue;
        };
        let member = pair.member(meet.still);
        let margin = 0.5 * LEAST_MM;
        let mut add = |arc: Arc| match out.last_mut() {
            Some(last) if last.1 == member && last.0 .0 <= arc.0 && arc.1 <= last.0 .1 => {}
            _ => out.push((arc, member)),
        };
        let polar = |p: &Point| (p[0].hypot(p[1]), p[1].atan2(p[0]));
        let points = |of: &super::plan_view::Outline| -> Vec<Point> {
            let cores = of.cores().iter().map(|c| c.1);
            cores.chain(of.marks.iter().copied()).collect()
        };
        for p in points(&stop) {
            let (r, at) = polar(&p);
            work += 1;
            if r <= part.reach {
                work += part.size();
                for (a, b) in part.arcs([0.0; 2], r, margin) {
                    add((at - b, at - a));
                }
            }
        }
        for p in points(&part) {
            let (r, at) = polar(&p);
            work += 1;
            if r <= stop.reach {
                work += stop.size();
                for (a, b) in stop.arcs([0.0; 2], r, margin) {
                    add((a - at, b - at));
                }
            }
        }
        if work > MAX_WORK {
            return None;
        }
    }
    Some(out)
}

/// What of `turns` none of `blocked` takes, sorted.
fn free(turns: &[Arc], blocked: &[Blocked]) -> Vec<Arc> {
    let mut left = turns.to_vec();
    for (arc, _) in blocked {
        left = without(&left, *arc);
    }
    left.retain(|a| a.1 > a.0);
    left.sort_by(|a, b| a.0.total_cmp(&b.0));
    left
}

/// How far the moving body can turn from where it is drawn, one way and the other, up to a full turn,
/// and the part at each end.
fn reach(blocked: &[Blocked]) -> (Arc, [Option<usize>; 2]) {
    let (mut arc, mut ends) = ((-TAU, TAU), [None; 2]);
    for &((from, to), member) in blocked {
        if to - from >= TAU {
            return ((0.0, 0.0), [Some(member); 2]);
        }
        // The first turn of the block that ends past 0.
        let on = TAU * (-to / TAU).ceil();
        let (from, to) = (from + on, to + on);
        if from <= 0.0 {
            return ((0.0, 0.0), [Some(member); 2]);
        }
        if from < arc.1 {
            (arc.1, ends[1]) = (from, Some(member));
        }
        if to - TAU > arc.0 {
            (arc.0, ends[0]) = (to - TAU, Some(member));
        }
    }
    (arc, ends)
}

#[cfg(test)]
mod tests {
    use super::*;

    // Value: protects=how far a part can turn is counted from where it is drawn, whichever turn its
    // blocks are written in; fails_when=a block written a turn on or back is missed, or the wrong side
    // of it ends the way (an angle behind a post would be named); why_new=the way round was only
    // sampled; seam=none; no_claim=none
    #[test]
    fn the_way_round_ends_at_the_first_block_on_either_side() {
        for on in [-TAU, 0.0, TAU] {
            let blocks = [((1.0 + on, 1.5 + on), 3), ((4.0 + on, 5.0 + on), 7)];
            let ((from, to), ends) = reach(&blocks);
            assert!((from - (5.0 - TAU)).abs() < 1e-12 && (to - 1.0).abs() < 1e-12);
            assert_eq!(ends, [Some(7), Some(3)]);
        }
        assert_eq!(reach(&[((-0.1, 0.2), 1)]).0, (0.0, 0.0));
        assert_eq!(reach(&[]).0, (-TAU, TAU));
    }
}
