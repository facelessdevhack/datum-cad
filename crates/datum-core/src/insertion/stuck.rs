//! When the search with springs ([`SpringSearch`]) goes back, and which parts go in in no order.
//!
//! It takes the machine apart, and what has left is in the way of nothing. So where nothing more gets
//! out, the same steps in another order end with the same parts, and there is nothing to go back to. An
//! earlier state holds more than a later one only by what a part does while it is there, beside being
//! in the way ([`SpringSearch::does_more`] is the one place that says so):
//!
//! - a spring asks for it ([`crate::spring_mount::Scene::asks_for`]): it bears on it, is guided or kept by
//!   it, or is let go against it (its closing member is held by hand without it, and only one is at a time);
//! - it holds others together that leave as one: a group, a unit of a carry;
//! - a printed screw can be tilted out of it as long as it is there;
//! - it leaves the nut behind that it is screwed into, which would have left with it and its panel.
//!
//! What gets out in no order at all is found in one go ([`SpringSearch::left_in_every_order`]): each of
//! these is taken to be granted, so everything leaves that might, and more is only ever let out than
//! gets out in truth. With something left then no step is worth going back for, and no dear work is.

use super::fastener_path::Met;
use super::{
    between, continuous_slide_status, group_axes, place, retraction_along, rigid_path,
    spring_judge, GeometryBackend, Handle, ScrewCut, SpringScrew, SpringSearch, Status, StepRec,
    Wanted, FASTENER_EXIT_CLEARANCE_MM,
};
use crate::diag::{Diagnostic, Severity};
use crate::geom::BBox;
use crate::mounting::and_list;
use std::collections::BTreeSet;

/// How many parts a message names.
const SAID: usize = 6;

/// How every order from a state on ends, once one of them says it for all.
pub(super) type Ends = Option<Diagnostic>;

/// Whether that is all there is to say of the state: a warning is what it ends with whatever else is
/// found there. (For an error what else is refused there is still looked at.)
pub(super) fn is_said(ends: &Ends) -> bool {
    ends.as_ref()
        .is_some_and(|d| d.severity == Severity::Warning)
}

/// What is known of the parts that get out in no order, in one search: of the machine, or of a group on
/// the bench.
#[derive(Default)]
pub(super) struct Stuck {
    /// What is [`SpringSearch::left_in_every_order`].
    left: Option<Vec<bool>>,
    /// Whether some part gets out in no order, on no path with turns either where those are searched.
    certain: bool,
}

impl Stuck {
    /// More ways are looked at from here on.
    pub(super) fn look_again(&mut self) {
        self.certain = false;
    }
}

/// A way out of a part by itself.
#[derive(Clone, Copy, PartialEq)]
enum Alone {
    Straight,
    RoundACorner,
    /// A screw whose thread gets free.
    Tilted,
}

/// What became of the last search for paths with turns out of one state.
#[derive(Default)]
pub(super) struct Paths {
    /// Whether it asked every part and every group that may have one.
    pub asked: bool,
    /// The first part or base of a group that it led out.
    pub found: Option<usize>,
}

/// What kept a screw from being tilted out in one state.
pub(super) struct Blocked {
    /// It is not tilted out as long as all of these are there,
    by: BTreeSet<Handle>,
    /// and these springs, when it ran into one.
    springs: Option<Vec<BBox>>,
}

impl Blocked {
    /// Whether all of that is still there, among the bodies `there` and the `springs`.
    fn still(&self, there: &BTreeSet<Handle>, springs: &[BBox]) -> bool {
        let same = |own: &Vec<BBox>| own.iter().all(|b| springs.contains(b));
        self.by.is_subset(there) && self.springs.as_ref().is_none_or(same)
    }
}

/// A part that finds no way out even past nothing but what is there in every order.
pub(super) struct NeverIn {
    pub(super) member: usize,
    /// The members in the straight way of its that has the fewest of them.
    past: Vec<usize>,
    /// Whether paths with turns were searched for it there and none was found.
    no_turns: bool,
    /// The pairs of it with parts that it collides with where it stands: nothing else is said of it then.
    collides: Vec<(usize, usize)>,
}

impl NeverIn {
    /// The pairs that collide among all of these.
    pub(super) fn collisions(all: &[NeverIn]) -> BTreeSet<(usize, usize)> {
        all.iter()
            .flat_map(|n| n.collides.iter().copied())
            .collect()
    }

    pub(super) fn members(self) -> impl Iterator<Item = usize> {
        std::iter::once(self.member).chain(self.past)
    }
}

impl SpringSearch<'_> {
    /// Go on without what `step` took out of the state `present`: what is there `after` it. Where another
    /// order of the same parts ends no better, how this one does is how all of them `ends`.
    pub(super) fn go_on(
        &mut self,
        backend: &mut impl GeometryBackend,
        present: &[bool],
        step: StepRec,
        after: Vec<bool>,
        ends: &mut Ends,
    ) -> Result<(), Diagnostic> {
        if let Some(d) = ends {
            return Err(d.clone());
        }
        let does_more = self.does_more(&step, present, &after);
        self.steps.push(step);
        let result = self.withdraw(backend, after);
        if result.is_ok() || self.exhausted {
            return result;
        }
        self.steps.pop();
        if self.stuck.certain || !does_more {
            *ends = result.as_ref().err().cloned();
        }
        result
    }

    /// Whether what leaves the state `present` with `step` does more there than being in the way of what
    /// stays (`after`): then what stays may get out in another order although it does not in this one.
    fn does_more(&self, step: &StepRec, present: &[bool], after: &[bool]) -> bool {
        let geom = &*self.geom.clone();
        let members = geom.graph.parts.len();
        let gone = |m: usize| m < members && present[m] && !after[m];
        let stays = |m: usize| m < members && after[m];
        if step.carry.is_some() || (0..members).any(|m| gone(m) && self.scene.asks_for(m)) {
            return true;
        }
        let mut threads = self.screws.iter().flatten();
        if threads.any(|s| gone(s.hole) && stays(s.thread)) {
            return true;
        }
        let left_behind = |h: usize| self.is_left_behind(h, after) && !geom.loose(h, present);
        if geom.hardware().any(|h| after[h] && left_behind(h)) {
            return true;
        }
        // (Nothing is fastened to a group: it is all that is fastened together.)
        if step.group.is_some() {
            return false;
        }
        let own = step.member;
        let mut mates: BTreeSet<usize> = BTreeSet::new();
        for e in &geom.graph.edges {
            let other = match (gone(e.a), gone(e.b)) {
                (true, false) => e.b,
                (false, true) => e.a,
                _ => continue,
            };
            mates.extend(geom.aboard.part(other));
        }
        let mut taken = step.hardware.iter().filter_map(|&(h, _)| geom.item(h));
        if mates.len() > 1
            || taken.any(|i| i.mounted.iter().any(|m| *m != own && !mates.contains(m)))
        {
            return true;
        }
        // What hangs on one part alone holds nothing together, and leaves along no way that the part does
        // not have. But a group is put together on its largest part.
        let mate = mates.first().filter(|&&m| !self.fixed[m]);
        let size = |m: usize| super::pieces::volume(&geom.boxes[m]);
        mate.is_some_and(|&m| size(own) >= size(m))
    }

    /// Nothing gets out of the state `present`: whether that is so in every order.
    pub(super) fn at_a_dead_end(&mut self, backend: &mut impl GeometryBackend, present: &[bool]) {
        if !self.stuck.certain {
            let stuck = self.some_stay(backend, present);
            self.stuck.certain = stuck && (!self.widen || self.no_path_was_found());
        }
    }

    /// Whether a screw is not tilted out of the state `present`, although it might be: some part gets
    /// out in no order, so that changes nothing. (It takes minutes on a large machine; and so does the
    /// question, which is only asked where a screw stayed in or a bought part is around.)
    pub(super) fn waits_for_the_verdict(
        &mut self,
        backend: &mut impl GeometryBackend,
        present: &[bool],
    ) -> bool {
        let geom = &*self.geom.clone();
        let bought = |m: usize| geom.bought(m) || geom.aboard.goes_along(m);
        let doubt = !self.judged.tilts_blocked.borrow().is_empty()
            || (1..geom.graph.parts.len()).any(|m| present[m] && bought(m));
        // (Where paths with turns are looked at some of what stays may yet leave.)
        let asked = doubt && !self.tilt_always && !self.widen;
        let waits = asked && self.some_stay(backend, present);
        self.tilt_left_out |= waits;
        waits
    }

    /// Whether something of the state `present` gets out in no order.
    fn some_stay(&mut self, backend: &mut impl GeometryBackend, present: &[bool]) -> bool {
        // (On a path with turns some of it may have left since that was asked.)
        let known = self.stuck.left.take();
        let known = known.filter(|left| left.iter().zip(present).all(|(x, there)| !x || *there));
        let left = known.unwrap_or_else(|| {
            let began = std::time::Instant::now();
            let left = self.left_in_every_order(backend, present);
            if crate::ride_assembly::profiling() {
                let stays = self.stays(&left).map(|x| self.in_words(x));
                let stays = stays.collect::<Vec<_>>().join(", ");
                let what = format!("  mounting search: what gets out in no order ({stays})");
                crate::ride_assembly::note(&what, began);
            }
            left
        });
        let some = self.stays(&left).next().is_some();
        self.stuck.left = Some(left);
        some
    }

    /// What gets out of the state `present` in no order.
    pub(super) fn what_stays(
        &mut self,
        backend: &mut impl GeometryBackend,
        present: &[bool],
    ) -> Vec<bool> {
        self.some_stay(backend, present);
        self.stuck.left.clone().unwrap_or_default()
    }

    /// The parts and the hardware of the state `left` that would have to leave.
    fn stays<'s>(&'s self, left: &'s [bool]) -> impl Iterator<Item = usize> + 's {
        let hardware = self.geom.hardware();
        let members = (1..self.geom.graph.parts.len()).filter(|&m| !self.fixed[m]);
        members.chain(hardware).filter(|&x| left[x])
    }

    /// What of the state `present` is left when everything has left that gets out in some order. Maybe
    /// more has left than does: what the springs ask for is not looked at, nor whether a group can be put
    /// together on its own, nor a screw tilted once its thread is out.
    fn left_in_every_order(
        &mut self,
        backend: &mut impl GeometryBackend,
        present: &[bool],
    ) -> Vec<bool> {
        let geom = &*self.geom.clone();
        let mut left = present.to_vec();
        loop {
            let mut out: Vec<usize> = Vec::new();
            for h in geom.hardware().filter(|&h| present[h]) {
                if left[h] && self.hardware_gets_out(backend, h, &left) {
                    left[h] = false;
                    out.push(h);
                }
            }
            if geom.the_place().any(|p| left[p]) && !self.stays_there && self.sub_base.is_none() {
                let judge = self.judge.get_or_insert_with(|| spring_judge(geom));
                if place::waiting(geom, judge, backend, &left).is_empty() {
                    out.extend(geom.the_place());
                    left = geom.outside(&left);
                }
            }
            // (What costs more is only asked of what is still in then.)
            for way in [Alone::Straight, Alone::Tilted, Alone::RoundACorner] {
                if !out.is_empty() {
                    break;
                }
                for m in 1..geom.graph.parts.len() {
                    if left[m] && !self.fixed[m] && self.gets_out_alone(backend, m, &left, way) {
                        geom.with_load(&[m])
                            .into_iter()
                            .for_each(|x| left[x] = false);
                        out.push(m);
                    }
                }
            }
            if out.is_empty() {
                out = self.gets_out_as_one(backend, &left);
                out.iter().for_each(|&x| left[x] = false);
            }
            if out.is_empty() {
                return left;
            }
        }
    }

    /// Whether `h` is a nut that lies loose in the state `present`, for its part is out, and that might have
    /// left with that and its panel as one.
    fn is_left_behind(&self, h: usize, present: &[bool]) -> bool {
        let geom = &*self.geom.clone();
        let panel = geom.item(h).and_then(|i| geom.aboard.part(i.members[0]));
        let leaves_with_others = |m: usize| {
            !self.fixed[m]
                && (!self.carry_plans.is_empty() || self.plain(m) && !self.scene.is_spring_seat(m))
        };
        geom.loose(h, present) && panel.is_some_and(leaves_with_others)
    }

    /// Whether the hardware `h` leaves the state `left`.
    fn hardware_gets_out(
        &mut self,
        backend: &mut impl GeometryBackend,
        h: usize,
        left: &[bool],
    ) -> bool {
        // (A leaf that stands there relaxed is another body than with more parts in.)
        self.is_left_behind(h, left)
            || match self.hardware_way(backend, left, h) {
                Ok(way) => way.is_some(),
                Err(_) => self.scene.a_leaf_stands_relaxed(left),
            }
    }

    /// Whether nothing but what is in its way keeps `m` in the state `left`.
    pub(super) fn may_leave_alone(&self, m: usize, left: &[bool]) -> bool {
        let own = &self.attached[m];
        let there = |o: usize| o != m && left[o] && !own.contains(&o);
        let mated = |&r: &usize| self.joint_neighbors[r].iter().any(|&o| there(o));
        self.plain(m)
            && !self.geom.held(m, left)
            && !self.scene.comes_after(left, m)
            && !own.iter().any(mated)
    }

    /// Whether `m` leaves the state `left` by itself, that `way`.
    fn gets_out_alone(
        &mut self,
        backend: &mut impl GeometryBackend,
        m: usize,
        left: &[bool],
        way: Alone,
    ) -> bool {
        if !self.may_leave_alone(m, left) {
            return false;
        }
        if way == Alone::Tilted {
            return self.may_be_tilted_out(backend, m, left);
        }
        let mut there = left.to_vec();
        for &r in &self.attached[m] {
            there[r] = false;
        }
        let seat = self.scene.is_spring_seat(m);
        let everything = vec![true; left.len()];
        for k in 0..self.geom.cands[m].len() {
            let bent = self.geom.cands[m][k].pre.is_some();
            let asked = bent == (way == Alone::RoundACorner) && !(bent && seat);
            if !asked || self.out_of_the_thread(left, (m, k)).is_err() {
                continue;
            }
            let hub =
                !bent && self.attached[m].is_empty() && self.scene.torsion_hub(&everything, m);
            let way = self.rigid_way(backend, (m, k), &there);
            let clear = hub || way.is_ok_and(|[rigid, _]| rigid == Status::Pass);
            if clear && self.clears_the_springs(backend, (m, k), left) {
                return true;
            }
        }
        false
    }

    /// Whether `m`, with what goes along, clears the springs of the state `left` on its way `k`, as far as
    /// they stand there the same with more parts in: not where a spring is put in or let go with it.
    fn clears_the_springs(
        &mut self,
        backend: &mut impl GeometryBackend,
        (m, k): (usize, usize),
        left: &[bool],
    ) -> bool {
        let bodies = self.geom.with_load(&[m]);
        if bodies.iter().any(|&x| self.scene.installs(x)) || self.scene.a_leaf_stands_relaxed(left)
        {
            return true;
        }
        let way = self.geom.cands[m][k];
        let (axis, travel) = way.pre.unwrap_or((way.axis, way.retraction));
        let mark = backend.arena_mark();
        let clear = bodies.into_iter().filter(|&x| left[x]).all(|x| {
            let first = self.scene.transition(backend, left, x, axis, travel, true);
            let then = way.pre.map_or(Ok(()), |pre| {
                let (axis, travel) = (way.axis, way.retraction);
                self.scene
                    .check_departure(backend, left, x, pre, axis, travel)
            });
            first.is_ok() && then.is_ok()
        });
        backend.arena_truncate(mark).is_err() || clear
    }

    /// Whether the thread of screw `m` gets free past what is `left` ([`SpringSearch::fastener_lead`]).
    fn gets_out_of_its_thread(
        &mut self,
        backend: &mut impl GeometryBackend,
        m: usize,
        left: &[bool],
    ) -> bool {
        if !self.attached[m].is_empty() || self.scene.is_spring_seat(m) || !self.geom.both_ways[m] {
            return false;
        }
        let engaged = |s: &SpringScrew| left[s.hole] && left[s.thread];
        for s in self.screws[m].clone() {
            let other = |o: &&SpringScrew| o.hole != s.hole || o.thread != s.thread;
            if self.screws[m].iter().filter(other).any(engaged) {
                continue;
            }
            let Some((cut, way)) = self.lead_of(m, &s) else {
                continue;
            };
            let mut others = (0..left.len()).filter(|&o| o != m && left[o]);
            if others.all(|o| self.lead_past(backend, m, o, (&cut, way)) == Status::Pass) {
                return true;
            }
        }
        false
    }

    /// Whether screw `m` may be tilted out past what is `left`, as far as that is known.
    fn may_be_tilted_out(
        &mut self,
        backend: &mut impl GeometryBackend,
        m: usize,
        left: &[bool],
    ) -> bool {
        !self.still_blocks_the_tilt(m, left) && self.gets_out_of_its_thread(backend, m, left)
    }

    /// The straight way of screw `m` out of its thread, and that thread.
    pub(super) fn lead_of(
        &self,
        m: usize,
        screw: &SpringScrew,
    ) -> Option<(ScrewCut, between::Straight)> {
        if !screw.turns || screw.thread != m {
            return None;
        }
        let mut cuts = self.geom.screw_cuts.iter();
        let cut = *cuts.find(|c| c.hole == screw.hole && c.screw == m)?;
        let lead = screw.disengagement?[0] + FASTENER_EXIT_CLEARANCE_MM;
        (lead.is_finite() && lead > 0.0).then_some((cut, (cut.axis.map(|x| -x), lead)))
    }

    /// The verdict of screw `m` against `o` on that `way` out of the thread `cut`, certified
    /// continuously.
    pub(super) fn lead_past(
        &mut self,
        backend: &mut impl GeometryBackend,
        m: usize,
        o: usize,
        (cut, way): (&ScrewCut, between::Straight),
    ) -> Status {
        if o != cut.hole {
            return self.slides_past(backend, m, o, way);
        }
        let geom = &*self.geom.clone();
        let known = self.own_leads.entry(cut.connector);
        *known.or_insert_with(|| match (geom.sboxes[m], cut.out.1) {
            (Some(own), Some(its)) => {
                let (axis, travel) = way;
                let shares = geom.shares(m, o);
                let body = geom.handles[m];
                continuous_slide_status(backend, body, &own, cut.out.0, &its, axis, travel, shares)
            }
            _ => Status::Indeterminate,
        })
    }

    /// The bodies that leave the state `left` together: the most of what is fastened together that
    /// nothing else keeps in, straight along one axis, or along the stroke of a carry. Empty: none.
    fn gets_out_as_one(&mut self, backend: &mut impl GeometryBackend, left: &[bool]) -> Vec<usize> {
        if self.sub_base.is_some() {
            return Vec::new();
        }
        let geom = &*self.geom.clone();
        let free = |search: &Self, m: usize| {
            !search.fixed[m] && search.plain(m) && !search.scene.is_spring_seat(m)
        };
        let units = self.fastened_together(&|m| free(self, m)).into_iter();
        for unit in units.filter(|u| u.len() > 1) {
            for axis in group_axes(geom, &unit) {
                let travel = |x: usize| retraction_along(&geom.boxes, &geom.boxes[x], axis);
                let out = self.moves_as_one(backend, &unit, left, (axis, &travel), true);
                if !out.is_empty() {
                    return out;
                }
            }
        }
        let plans: Vec<_> = self.carry_plans.values().cloned().collect();
        for plan in plans {
            // (The closing member with what is fastened to it, and its guides with what is to them.)
            let carried = |m: &usize| *m == plan.closer || plan.carriers.contains(m);
            let units = self.fastened_together(&|m| !self.fixed[m]).into_iter();
            let goes =
                |m: &usize| self.attached[*m].is_empty() && (*m == plan.closer || free(self, *m));
            let units = units.filter(|u| u.iter().any(carried)).flatten();
            let unit: Vec<usize> = units.filter(goes).collect();
            let stroke = |_: usize| plan.stroke;
            let out = self.moves_as_one(backend, &unit, left, (plan.axis, &stroke), false);
            if !out.is_empty() {
                return out;
            }
        }
        Vec::new()
    }

    /// The members that `may` leave together, by what fastens them to each other in the finished machine:
    /// what is fastened together in any state is part of one of these.
    fn fastened_together(&self, may: &dyn Fn(usize) -> bool) -> Vec<Vec<usize>> {
        let geom = &*self.geom.clone();
        let n = geom.graph.parts.len();
        let all: Vec<bool> = (0..geom.handles.len())
            .map(|x| x < n || geom.is_in(x))
            .collect();
        let edges = geom
            .graph
            .edges
            .iter()
            .filter_map(|e| geom.fastened(e, &all));
        let edges: Vec<[usize; 2]> = edges.filter(|e| e.iter().all(|&m| may(m))).collect();
        let mut label: Vec<usize> = (0..n).collect();
        for [a, b] in edges {
            let (keep, gone) = (label[a].min(label[b]), label[a].max(label[b]));
            label
                .iter_mut()
                .filter(|l| **l == gone)
                .for_each(|l| *l = keep);
        }
        let units = (1..n).map(|l| (1..n).filter(|&m| label[m] == l && may(m)).collect());
        units.filter(|u: &Vec<usize>| !u.is_empty()).collect()
    }

    /// The most of `unit` that moves as one, with what goes along, out of the state `left`: nothing that
    /// stays is in the way of any of it on its way (`travel`: how far, by body), and nothing that stays is
    /// fastened to it (`loose`), or on the other end of a printed screw.
    fn moves_as_one(
        &mut self,
        backend: &mut impl GeometryBackend,
        unit: &[usize],
        left: &[bool],
        (axis, travel): ([f64; 3], &dyn Fn(usize) -> f64),
        loose: bool,
    ) -> Vec<usize> {
        let geom = &*self.geom.clone();
        let mut unit: Vec<usize> = unit.iter().copied().filter(|&m| left[m]).collect();
        while !unit.is_empty() {
            let inside = self.unit(&unit, left);
            let outside: Vec<bool> = left.iter().zip(&inside).map(|(l, i)| *l && !i).collect();
            let stays = unit.iter().position(|&m| {
                let screwed = self.screws[m]
                    .iter()
                    .any(|s| outside[s.hole] || outside[s.thread]);
                let bolted = geom.fittings(m, left).iter().any(|&h| !inside[h]);
                let fastened = || geom.fastened_to(m, left).iter().any(|&o| outside[o]);
                screwed
                    || bolted
                    || loose && (fastened() || geom.aboard.turns(m, left))
                    || geom.with_load(&[m]).into_iter().any(|x| {
                        left[x]
                            && self
                                .translation_clear(backend, x, axis, travel(x), &outside)
                                .is_ok_and(|(status, _)| status != Status::Pass)
                    })
            });
            let Some(at) = stays else {
                return (0..left.len()).filter(|&x| inside[x]).collect();
            };
            unit.remove(at);
        }
        unit
    }

    /// The state in which there is nothing but what is there in every order, of the finished machine
    /// `whole`.
    fn what_is_always_there(&self, whole: &[bool]) -> Vec<bool> {
        let geom = &*self.geom.clone();
        let of_the_place = |x: usize| {
            let lies = |part: usize| geom.lies_there_first(part);
            geom.is_of_the_place(x) || lies(geom.aboard.part(x).unwrap_or(x))
        };
        let comes_later = |x: usize| of_the_place(x) && !self.stays_there;
        let members = geom.graph.parts.len();
        (0..whole.len())
            .map(|x| {
                x < members && whole[x] && self.fixed[x] && !comes_later(x) && {
                    geom.aboard.part(x).is_none_or(|part| self.fixed[part])
                }
            })
            .collect()
    }

    /// The parts that go in in no order even past nothing but what is there in every order, by the
    /// search so far, each with that state and it.
    fn stay_on_their_own(
        &mut self,
        backend: &mut impl GeometryBackend,
        whole: &[bool],
    ) -> Vec<(usize, Vec<bool>)> {
        let Some(left) = self.stuck.left.clone() else {
            return Vec::new();
        };
        let always = self.what_is_always_there(whole);
        let members = self.stays(&left).filter(|&x| self.geom.item(x).is_none());
        let members: Vec<usize> = members.collect();
        let mut out = Vec::new();
        for m in members {
            let mut there = always.clone();
            for x in self.geom.with_load(&[m]) {
                there[x] = whole[x];
            }
            if self.left_in_every_order(backend, &there)[m] {
                out.push((m, there));
            }
        }
        out
    }

    /// Whether nothing of what is left in every order leaves on a path with turns either. It is asked where
    /// everything else has left: with more in the way there is none all the less. Then there is no order.
    /// (`false`: there may be one, or that is not known.) Also whether that is so wherever the bought parts
    /// go in that go along with another one: without them there is no more room for a step of their own.
    /// (Not asked where only an order is `wanted`.)
    pub(super) fn has_no_order(
        &mut self,
        backend: &mut impl GeometryBackend,
        wanted: Wanted,
    ) -> [bool; 2] {
        let Some(left) = self.stuck.left.clone() else {
            return [false; 2];
        };
        let geom = &*self.geom.clone();
        let bought = |x: usize| match geom.item(x) {
            Some(item) => item.members.iter().any(|&m| geom.aboard.goes_along(m)),
            None => geom.aboard.goes_along(x),
        };
        let mut without = left.clone();
        (0..left.len())
            .filter(|&x| bought(x))
            .for_each(|x| without[x] = false);
        if without == left || wanted == Wanted::Order {
            return [self.leaves_on_no_path(backend, &left); 2];
        }
        let attached = vec![Vec::new(); self.attached.len()];
        let attached = std::mem::replace(&mut self.attached, attached);
        let without = self.left_in_every_order(backend, &without);
        let for_all = self.leaves_on_no_path(backend, &without);
        self.attached = attached;
        [for_all || self.leaves_on_no_path(backend, &left), for_all]
    }

    /// Whether something stays in the state `left`, and no path with turns leads any of it out.
    fn leaves_on_no_path(&mut self, backend: &mut impl GeometryBackend, left: &[bool]) -> bool {
        let stays: Vec<usize> = self.stays(left).collect();
        let bodies = (0..left.len()).filter(|&x| left[x]);
        let bodies: Vec<Handle> = bodies.map(|x| self.geom.handles[x]).collect();
        if stays.is_empty() || self.judged.no_path.borrow().contains(&bodies) {
            return !stays.is_empty();
        }
        let members = stays.into_iter().filter(|&x| self.geom.item(x).is_none());
        let members: Vec<usize> = members.collect();
        // (A limit of its own: what is spent here is not missing where there is an order.)
        let limit = std::mem::replace(&mut self.rigid_budget, rigid_path::Budget::full());
        let mut ends = Some(self.warning("no step is taken"));
        let tried = (&vec![false; left.len()][..], &[][..]);
        let found = self.withdraw_rigid_paths(backend, left, &members, tried, &mut ends);
        let none = found.is_ok() && self.no_path_was_found();
        self.rigid_budget = limit;
        if none {
            self.judged.no_path.borrow_mut().insert(bodies);
        }
        none
    }

    /// Whether the last search for paths with turns asked for all there may be, or came to its limit, and
    /// found none.
    fn no_path_was_found(&self) -> bool {
        self.paths.found.is_none() && (self.paths.asked || self.rigid_budget.spent())
    }

    /// Whether a bought part with a step of its own gets out in no order, as far as what is there in
    /// every order and the other ones say.
    pub(super) fn a_bought_part_stays(
        &mut self,
        backend: &mut impl GeometryBackend,
        whole: &[bool],
    ) -> bool {
        let geom = &*self.geom.clone();
        let mut there = self.what_is_always_there(whole);
        for m in (1..geom.graph.parts.len()).filter(|&m| geom.bought(m)) {
            for x in geom.with_load(&[m]) {
                there[x] = whole[x];
            }
        }
        let left = self.left_in_every_order(backend, &there);
        self.leaves_on_no_path(backend, &left)
    }

    /// The parts that find no way out, and what is in their way. Paths with turns are searched for the
    /// first [`SAID`] of those a message would name, and one that leaves on such a path is not among them.
    pub(super) fn never_in(
        &mut self,
        backend: &mut impl GeometryBackend,
        whole: &[bool],
    ) -> Vec<NeverIn> {
        let mut out = Vec::new();
        let mut asked = 0;
        for (member, there) in self.stay_on_their_own(backend, whole) {
            let past = self.least_in_the_way(backend, member, &there);
            let mut collides = self.geom.colliding(backend, &there);
            collides.retain(|&(a, b)| a == member || b == member);
            let mut no_turns = false;
            // (The search has no such paths for a part that takes a spring.)
            let asks = collides.is_empty() && !self.scene.is_spring_seat(member);
            if !past.is_empty() && asked < SAID && asks {
                asked += 1;
                no_turns = self.leaves_on_no_path(backend, &there);
                if !no_turns && self.paths.found.is_some() {
                    continue;
                }
            }
            out.push(NeverIn {
                member,
                past,
                no_turns,
                collides,
            });
        }
        out
    }

    /// The members of the state `there` in the way of `m`, on the straight way of its where that is
    /// least. None: it is not they that keep it in.
    fn least_in_the_way(
        &mut self,
        backend: &mut impl GeometryBackend,
        m: usize,
        there: &[bool],
    ) -> Vec<usize> {
        let own = self.geom.with_load(&[m]);
        let members = 0..self.geom.graph.parts.len();
        let others: Vec<usize> = members.filter(|o| there[*o] && !own.contains(o)).collect();
        let ways = 0..self.geom.cands[m].len();
        let straight = |k: &usize| {
            let bent = self.geom.cands[m][*k].pre.is_some();
            !bent && self.plain(m) && self.out_of_the_thread(there, (m, *k)).is_ok()
        };
        let ways: Vec<usize> = ways.filter(straight).collect();
        let mut in_way = |k: usize| {
            let blocks = |o: &usize| {
                let mut alone = vec![false; there.len()];
                (alone[m], alone[*o]) = (true, true);
                let way = self.rigid_way(backend, (m, k), &alone);
                way.is_ok_and(|[rigid, _]| rigid != Status::Pass)
            };
            others
                .iter()
                .copied()
                .filter(blocks)
                .collect::<Vec<usize>>()
        };
        let found: Vec<Vec<usize>> = ways.into_iter().map(&mut in_way).collect();
        // (Into what it sits on is no way.)
        let mates = |o: &usize| {
            let mut edges = self.geom.graph.edges.iter();
            edges.any(|e| (e.a, e.b) == (m, *o) || (e.a, e.b) == (*o, m))
        };
        let into = |past: &Vec<usize>| (past.iter().any(mates), past.len());
        found.into_iter().min_by_key(into).unwrap_or_default()
    }

    /// That in words, but for the collisions ([`NeverIn::collisions`]). Where no part stays by itself: which ones
    /// keep each other out. `carried`: why the parts of a carry do not go in is said already.
    pub(super) fn why_never_in(&self, never_in: &[NeverIn], carried: bool) -> Option<String> {
        const HOW: &str = "neither straight nor round a corner in any order";
        const PAST: &str = "the straight way out with the fewest parts in it does not get past";
        let list = |all: &[usize]| -> String {
            let names = all.iter().take(SAID).map(|&x| self.in_words(x));
            let more = all.len().saturating_sub(SAID);
            let more = (more > 0).then(|| format!("{more} more"));
            and_list(&names.chain(more).collect::<Vec<_>>())
        };
        let of_a_carry = |m: usize| {
            let mut plans = self.carry_plans.values();
            plans.any(|p| p.closer == m || p.carriers.contains(&m))
        };
        if never_in.is_empty() {
            let left: Vec<usize> = self.stays(self.stuck.left.as_deref()?).collect();
            let with_a_carry = carried && left.iter().any(|&m| of_a_carry(m));
            return (left.len() > 1 && !with_a_carry)
                .then(|| format!("{} go in {HOW}: they keep each other out", list(&left)));
        }
        let said = |n: &&NeverIn| {
            (!n.past.is_empty() || !n.collides.is_empty()) && !(carried && of_a_carry(n.member))
        };
        let kept: Vec<&NeverIn> = never_in.iter().filter(said).collect();
        let each = kept.iter().take(SAID).map(|n| {
            let [own, past] = [&[n.member][..], &n.past].map(list);
            // (With which parts is told once for all.)
            if !n.collides.is_empty() {
                return format!("{own} finds no way in");
            }
            let turns = match n.no_turns {
                true => "ways with turns were tried without finding one",
                false => "ways with turns were not looked for",
            };
            format!("{own} finds no way in: {PAST} {past}, and {turns}")
        });
        let more = kept.len().saturating_sub(SAID);
        let more = (more > 0).then(|| format!("{more} more parts find no straight way in either"));
        let all: Vec<String> = each.chain(more).collect();
        (!all.is_empty()).then(|| all.join("; "))
    }

    fn in_words(&self, x: usize) -> String {
        super::dismantle::called(&self.geom, &self.names, x).1
    }

    /// Whether what kept screw `m` from being tilted out in an earlier state still does in the state
    /// `present`.
    pub(super) fn still_blocks_the_tilt(&self, m: usize, present: &[bool]) -> bool {
        let known = self.judged.tilts_blocked.borrow();
        let Some(known) = known.get(&m) else {
            return false;
        };
        let there = present.iter().zip(&self.geom.handles);
        let there: BTreeSet<Handle> = there.filter_map(|(p, h)| p.then_some(*h)).collect();
        let springs = self.scene.departure_spring_bounds(present);
        known.iter().any(|b| b.still(&there, &springs))
    }

    /// Screw `m` was not tilted out past `obstacles` and `springs`: what it `met`. (Where that search
    /// reached a limit, less in its way may let it out.)
    pub(super) fn no_tilt_past(
        &mut self,
        m: usize,
        (met, limited): (Met, bool),
        (obstacles, springs): (&[(Handle, BBox)], &[BBox]),
    ) {
        let all = limited || met.cut_short;
        let by = match all {
            true => obstacles.iter().map(|o| o.0).collect(),
            false => met.obstacles,
        };
        let springs = (all || met.springs).then(|| springs.to_vec());
        let mut known = self.judged.tilts_blocked.borrow_mut();
        known.entry(m).or_default().push(Blocked { by, springs });
        // (It was taken for one that may get out.)
        self.stuck.left = None;
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    // Value: protects=a screw that ran into two parts, or a spring, is not looked at again as long as all of
    // them are there, whatever else left, and is as soon as one is gone; fails_when=the search of minutes is
    // done in every state, or a screw stays in for a part that has left; why_new=nothing was kept of it (#452);
    // seam=none; no_claim=what such a search runs into (`fastener_path`).
    #[test]
    fn a_screw_stays_in_as_long_as_what_it_ran_into_is_there() {
        let of = |all: &[usize]| -> BTreeSet<Handle> { all.iter().map(|&h| Handle(h)).collect() };
        let spring = |x: f64| BBox {
            min: [x, 0.0, 0.0],
            max: [x + 1.0, 1.0, 1.0],
        };
        let blocked = |springs| Blocked {
            by: of(&[3, 5]),
            springs,
        };
        assert!(blocked(None).still(&of(&[1, 3, 5]), &[]));
        assert!(blocked(None).still(&of(&[3, 5]), &[spring(0.0)]));
        assert!(!blocked(None).still(&of(&[1, 2, 3, 4]), &[]));
        let by_a_spring = blocked(Some(vec![spring(0.0)]));
        assert!(by_a_spring.still(&of(&[3, 5]), &[spring(4.0), spring(0.0)]));
        assert!(!by_a_spring.still(&of(&[3, 5]), &[spring(4.0)]));
    }
}
