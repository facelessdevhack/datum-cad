//! What is fastened from the FAR SIDE of the place the machine stands in (`place(…)`).
//!
//! The machine is put together outside of its place and set into it as one ([`super::place`]). A disc under the
//! table does not come along. So what a connector joins to the place, what a bolt or a printed screw through a
//! hole of the place holds, and what those parts carry, is asked whether it gets out of the place as one with
//! the ground part. What does not goes in when the machine stands there, as a bolt into the place does.
//!
//! There may be several ways out, and the design does not say which one it is: the one with the least left on it
//! is taken first, and the next one where that finds no order. How the machine as a whole gets in is not asked, nor
//! what else of it is on the far side.

use super::aboard::{Aboard, Count};
use super::aside::{each_once, Asked, Legs, Purse, LONG_MM};
use super::fastener_path::dot;
use super::no_way::NoWay;
use super::{
    box_union, extent, first_leg_length, retraction_along, shifted_box, InPlace, InsertionOrder,
    Judge, LocatedGeom, OrderOutcome, OrderSearch, Wanted, WORLD,
};
use crate::accessibility::build_tool_volume;
use crate::assembly::{AssemblyEdge, AssemblyGraph, SolveResult};
use crate::assembly_collision::{box_separation, member_box};
use crate::discharge::Status;
use crate::geom::{BBox, GeometryBackend, Handle};
use crate::ir::Design;
use std::cell::RefCell;
use std::collections::BTreeSet;

/// What may be spent on ways round a corner for one part (judgements of a pose, about 10 µs).
const MOST_WORK: usize = 100_000;

/// So many ways out of the place that differ in what stays there are searched for an order at most.
const MOST_WAYS: usize = 4;

/// A level of a place: an axis, and from where to where along that (mm).
type Level = ([f64; 3], (f64, f64));

/// [`Out::stays`].
pub(super) type Stays = (Vec<usize>, Vec<usize>);

fn is_one_level((a, (low, high)): &Level, (b, (from, to)): &Level) -> bool {
    dot(*a, *b) > 1.0 - 1e-9 && (low - from).abs().max((high - to).abs()) < 1e-6
}

/// How the machine leaves its place where something does not come along.
#[derive(Clone, Default)]
pub(super) struct Out {
    /// How many ways there are that leave the least behind, and how many in all. (0: nothing is asked, or all of it
    /// comes along on one.)
    pub(super) ways: [usize; 2],
    /// What does not come along on the one that is taken, the last one that goes in first.
    pub(super) left: Vec<usize>,
    /// What lies in the place before the machine is set into it, over that, each with its way out of the place: the
    /// last one that goes in first.
    pub(super) first: Vec<(usize, Legs)>,
    /// The members of the places that come last ([`super::place::that_come_last`]).
    pub(super) last: Vec<usize>,
}

impl Out {
    /// What stays, and what lies there first: all that an order depends on.
    pub(super) fn stays(&self) -> Stays {
        let first = self.first.iter().map(|(x, _)| *x);
        (self.left.clone(), first.collect())
    }

    /// The `order` with what it says of the place.
    pub(super) fn told(self, mut order: InsertionOrder) -> InsertionOrder {
        if order.is_ordered() && self.ways[0] > 0 {
            // (Something may lie there first, and nothing go in after that.)
            order.in_place.get_or_insert(InPlace {
                members: order.order.len(),
                hardware: order.hardware.len(),
            });
            order.there_first = self.first.iter().rev().map(|(x, _)| *x).collect();
            order.there_last = self.last;
        }
        order
    }
}

/// A way of the machine out of its place.
struct Way {
    legs: Legs,
    /// What does not come along: that is shown, or, where it is more than on another way, only as the meshes say.
    left: Vec<usize>,
    is_shown: bool,
    /// What is only left because the rest of that carries it, but is in the closed room that the machine is in.
    inside: Vec<usize>,
}

/// The first whole order that a search finds `on` one of these `ways`, as long as few enough are `tried`.
pub(super) fn another(
    mut ways: std::ops::Range<usize>,
    tried: &RefCell<Vec<Stays>>,
    mut on: impl FnMut(usize, Wanted) -> ([usize; 2], InsertionOrder),
) -> Option<InsertionOrder> {
    ways.find_map(|way| {
        let may = tried.borrow().len() < MOST_WAYS;
        let order = may.then(|| on(way, Wanted::Order).1);
        order.filter(InsertionOrder::is_ordered)
    })
}

/// The ground part and what may come along with it, asked for ways out of the place that all of it takes as one.
struct Unit<'a> {
    ground: Asked<'a>,
    riders: Vec<(usize, Asked<'a>)>,
    /// Nothing gets out of a closed room. How far the ground part gets in that.
    room: Option<BBox>,
    /// The ways that the ground part has.
    found: Vec<Way>,
}

impl<'a> Unit<'a> {
    /// Whether something does not come along in a closed `room`: it cannot go a bit where it is in there with the
    /// `ground` part, else not as far with that as it is long, for in a hole of a wall they are held before.
    fn stays_in(
        (room, ground): (&BBox, &mut Asked<'_>),
        own: &mut Asked<'_>,
        backend: &mut impl GeometryBackend,
        ((_, axis), surely): (Legs, bool),
    ) -> bool {
        let there = own.its_box();
        let is_in = |i: usize| {
            there.min[i] >= room.min[i] - LONG_MM && there.max[i] <= room.max[i] + LONG_MM
        };
        if (0..3).all(is_in) {
            return own.is_held(backend, (axis, LONG_MM), surely);
        }
        let leg = (axis, first_leg_length(&there, axis));
        ground.is_held(backend, leg, surely) || own.is_held(backend, leg, surely)
    }

    fn fewest(&self) -> Option<&Vec<usize>> {
        let all = self.found.iter().map(|way| &way.left);
        all.min_by_key(|left| left.len())
    }

    /// Ask that way of the `machine`. What the meshes show to stay is counted first: that the rest comes along takes
    /// long to prove.
    fn ask(&mut self, machine: &LocatedGeom<'_>, backend: &mut impl GeometryBackend, legs: Legs) {
        let room = self.room;
        let goes = match room {
            Some(_) => !self.ground.is_held(backend, (legs.1, LONG_MM), false),
            None => self.ground.gets_out(backend, legs),
        };
        if !goes {
            return;
        }
        let held = self.riders.iter_mut().filter_map(|(x, own)| {
            let is_held = match &room {
                Some(room) => Self::stays_in((room, &mut self.ground), own, backend, (legs, true)),
                None => own.runs_into_it(backend, legs),
            };
            is_held.then_some(*x)
        });
        let left = machine.with_what_it_holds(held.collect());
        let fewest = self.fewest().map_or(usize::MAX, Vec::len);
        let way = Way {
            legs,
            left,
            is_shown: false,
            inside: Vec::new(),
        };
        let way = match way.left.len() > fewest {
            true => way,
            false => self.shown(machine, backend, way),
        };
        self.found.push(way);
    }

    /// That `way` with all that does not come along.
    fn shown(
        &mut self,
        machine: &LocatedGeom<'_>,
        backend: &mut impl GeometryBackend,
        way: Way,
    ) -> Way {
        if way.is_shown {
            return way;
        }
        let room = self.room;
        let held = self.riders.iter_mut().filter_map(|(x, own)| {
            let is_held = match &room {
                Some(room) => {
                    Self::stays_in((room, &mut self.ground), own, backend, (way.legs, false))
                }
                None => !own.gets_out(backend, way.legs),
            };
            is_held.then_some(*x)
        });
        let held: Vec<usize> = held.collect();
        let left = machine.with_what_it_holds(held.clone());
        let inside = left.iter().filter(|x| room.is_some() && !held.contains(x));
        Way {
            inside: inside.copied().collect(),
            left,
            is_shown: true,
            ..way
        }
    }
}

impl<'a> LocatedGeom<'a> {
    /// Take the machine out of its place on that one of its ways, by how much they leave behind ([`Out`]). What bears
    /// on a spring's `seats` does not come last, nor what a bolt goes through.
    pub(super) fn leave_the_place(
        &mut self,
        way: usize,
        (solved, parents): (&SolveResult, &[Option<usize>]),
        seats: &[usize],
        backend: &mut impl GeometryBackend,
    ) {
        let began = std::time::Instant::now();
        let is_needed = |body: &[usize]| {
            seats.iter().any(|m| body.contains(m)) || !self.through(body, backend).is_empty()
        };
        self.out.last = super::place::that_come_last(self.design, self.graph, is_needed);
        crate::ride_assembly::note("  out of the place: what comes last", began);
        let (ways, taken) = self.ways_out(way, (solved, parents), backend);
        self.out.ways = ways;
        let Some(Way {
            legs, left, inside, ..
        }) = taken
        else {
            // (Without that all of the place is there at once.)
            self.out.last.clear();
            return;
        };
        for cluster in self.aboard.clusters(self.design, self.graph) {
            if left.contains(&cluster[0]) {
                self.reload(|aboard| {
                    aboard.set_apart(&cluster, false);
                });
            }
        }
        // (What is farther from the ground part comes out first.)
        let steps = left.iter().map(|&x| self.aboard.part(x).unwrap_or(x));
        let mut left: Vec<usize> = steps.collect();
        left.sort_by_key(|&x| std::cmp::Reverse((self.aboard.depth(x), x)));
        self.out.left = left;
        self.stay_in_the_room(&inside);
        self.come_round(legs, solved, backend);
        let Out { left, first, .. } = &self.out;
        let how =
            format!("  out of the place along {legs:?}: {left:?} stay, {first:?} lie there first");
        crate::ride_assembly::note(&how, began);
    }

    /// These parts are in the closed room of the machine, how is not asked, like of that: they come out of the machine,
    /// and not through the walls.
    fn stay_in_the_room(&mut self, inside: &[usize]) {
        let machine = (0..self.boxes.len()).filter(|&x| !self.is_of_the_place(x));
        let machine: Vec<BBox> = machine.map(|x| self.boxes[x]).collect();
        for x in inside.iter().map(|&x| self.aboard.part(x).unwrap_or(x)) {
            let own = box_union(&self.boxes, &self.with_load(&[x]));
            for way in &mut self.cands[x] {
                let from = way
                    .pre
                    .map_or(own, |(along, far)| shifted_box(&own, along, far));
                way.retraction = retraction_along(&machine, &from, way.axis);
            }
        }
    }

    /// How many ways out of the place leave the least behind, and how many there are; the `nth` one of them, by how
    /// much they leave there, with that. None: nothing is asked, or all of it comes along on one.
    fn ways_out(
        &self,
        nth: usize,
        (solved, parents): (&SolveResult, &[Option<usize>]),
        backend: &mut impl GeometryBackend,
    ) -> ([usize; 2], Option<Way>) {
        let there: Vec<usize> = self.the_place().collect();
        let stands = |m: usize| self.aboard.stands(m);
        let edges = self.graph.edges.iter();
        let of_place = edges.filter(|e| stands(e.a) != stands(e.b));
        let of_place = of_place.map(|e| if stands(e.a) { e.b } else { e.a });
        let began = std::time::Instant::now();
        let joined: BTreeSet<usize> = of_place.chain(self.through(&there, backend)).collect();
        crate::ride_assembly::note("  out of the place: what a bolt holds through it", began);
        let riders = self.riders(parents, &joined);
        if riders.is_empty() {
            return Default::default();
        }
        // (Lifted first: of two ways that leave as little behind the first one counts.)
        let of_the_place = there.iter().flat_map(|&o| self.asides(solved, o));
        let along = each_once(WORLD.into_iter().chain(of_the_place));
        let (known, enough) = (self.poses.clone(), Purse::of(usize::MAX));
        let mut asked = |bodies: &[usize]| {
            Asked::with_the_ground(self, backend, (bodies, &there), (&known, &enough))
        };
        let mut unit = Unit {
            ground: asked(&[0]),
            riders: riders.iter().map(|(x, own)| (*x, asked(own))).collect(),
            room: None,
            found: Vec::new(),
        };
        let straight = along.iter().map(|&axis| (None, axis));
        straight
            .clone()
            .for_each(|way| unit.ask(self, backend, way));
        // Round a corner, off a hook: the ground part where it has no way straight out, else with each of those
        // that would be left behind.
        for alone in [true, false] {
            let asks = match unit.fewest() {
                None if alone => vec![0],
                Some(left) if !alone => left.clone(),
                _ => Vec::new(),
            };
            for x in asks {
                let load = riders.iter().filter(|(r, _)| *r == x);
                let load = load.flat_map(|(_, bodies)| bodies.iter().copied());
                let bodies: Vec<usize> = load.chain([0]).collect();
                let work = Purse::of(MOST_WORK);
                let own = (&bodies[..], &there[..]);
                let mut both = Asked::with_the_ground(self, backend, own, (&known, &work));
                let ways = both.ways_aside(backend, (&along, &along), (1, LONG_MM));
                ways.iter()
                    .for_each(|way| unit.ask(self, backend, (way.pre, way.axis)));
            }
        }
        if unit.found.is_empty() {
            let mut room = unit.ground.its_box();
            for axis in WORLD {
                let far = unit.ground.room(backend, axis).unwrap_or(0.0);
                room = box_union(&[room, shifted_box(&room, axis, far)], &[0, 1]);
            }
            unit.room = Some(room);
            straight.for_each(|way| unit.ask(self, backend, way));
        }
        let fewest = unit.fewest().map_or(0, Vec::len);
        if fewest == 0 {
            return Default::default();
        }
        let mut found = std::mem::take(&mut unit.found);
        found.sort_by_key(|way| way.left.len());
        let least = found.iter().filter(|way| way.left.len() == fewest);
        let ways = [least.count(), found.len()];
        let taken = found.into_iter().nth(nth);
        let taken = taken.map(|way| unit.shown(self, backend, way));
        (ways, taken)
    }

    /// The parts that a bolt or a printed screw holds to each other through a hole of these bodies of the place: one
    /// that is closed round it, however wide, and that the machine does not get out of along it.
    fn through(&self, there: &[usize], backend: &mut impl GeometryBackend) -> Vec<usize> {
        let mut all = Vec::new();
        if there.is_empty() {
            return all;
        }
        let bolts = self.hardware().filter_map(|h| {
            let own = self.item(h)?;
            Some((h, own.off, own.mounted.clone()))
        });
        let cuts = self.screw_cuts.iter();
        let screws = cuts.map(|c| (c.screw, c.axis, vec![c.screw, c.hole]));
        // (Several bolts are at one level of it.)
        let mut known: Vec<((Level, bool), bool)> = Vec::new();
        for (x, axis, holds) in bolts.chain(screws) {
            let into_it = holds.iter().any(|&m| self.aboard.stands(m));
            if into_it {
                continue;
            }
            let Some(near) = self.is_closed_in((x, axis), there, backend) else {
                continue;
            };
            let level = (axis, extent(&self.boxes[x], axis));
            let mut of_it = known.iter().filter(|((_, other), _)| *other == near);
            let of_it = of_it.find(|((other, _), _)| is_one_level(other, &level));
            let gets_off = of_it.map(|(_, gets_off)| *gets_off).unwrap_or_else(|| {
                let gets_off = self.gets_off((level, near), there, backend);
                known.push(((level, near), gets_off));
                gets_off
            });
            if !gets_off {
                all.extend(holds);
            }
        }
        all
    }

    /// Whether what is `there` is on every side of `x`, which stands along `axis`, and if so, whether it is nearer
    /// than `x` is wide.
    fn is_closed_in(
        &self,
        (x, axis): (usize, [f64; 3]),
        there: &[usize],
        backend: &mut impl GeometryBackend,
    ) -> Option<bool> {
        let all = [box_union(&self.boxes, there)];
        let (u, v) = crate::inspect::transverse(axis);
        let own = self.boxes[x];
        let sides = [0, 1, 2, 3, 4, 5, 6, 7].map(|k| {
            let (sin, cos) = (f64::from(k) * std::f64::consts::FRAC_PI_4).sin_cos();
            let side: [f64; 3] = std::array::from_fn(|i| cos * u[i] + sin * v[i]);
            (side, retraction_along(&all, &own, side))
        });
        // (The boxes say it soon where nothing is on one side.)
        let is_open = |&(side, far): &([f64; 3], f64)| {
            let swept = box_union(&[own, shifted_box(&own, side, far)], &[0, 1]);
            let mut there = there.iter();
            there.all(|&o| box_separation(&swept, &self.boxes[o]).is_some())
        };
        if sides.iter().any(is_open) {
            return None;
        }
        let work = Purse::of(usize::MAX);
        let mut own = Asked::with_the_ground(self, backend, (&[x], there), (&self.poses, &work));
        let near = |own: &mut Asked<'_>, backend: &mut _, side| {
            let (lo, hi) = extent(&self.boxes[x], side);
            own.is_held(backend, (side, hi - lo), true)
        };
        if sides.iter().all(|&(side, _)| near(&mut own, backend, side)) {
            return Some(true);
        }
        let mut sides = sides.into_iter();
        let closed = sides.all(|side| own.is_held(backend, side, false));
        closed.then_some(false)
    }

    /// Whether the machine as one gets off that level of what is `there`, one way or the other along its axis: off all
    /// of it, or, where the walls are not `near` a bolt, so that this may be a room with a roof, at least off that.
    fn gets_off(
        &self,
        ((axis, (lo, hi)), near): (Level, bool),
        there: &[usize],
        backend: &mut impl GeometryBackend,
    ) -> bool {
        let machine = self.what_comes_along();
        let gets_off = |level: &LocatedGeom<'_>, there: &[usize], backend: &mut _| {
            let (own, work) = ((&machine[..], there), Purse::of(usize::MAX));
            let mut unit = Asked::with_the_ground(level, backend, own, (&self.poses, &work));
            [axis, axis.map(|d| -d)].into_iter().any(|along| {
                let way = (None, along);
                !unit.runs_into_it(backend, way) && unit.gets_out(backend, way)
            })
        };
        if gets_off(self, there, backend) {
            return true;
        }
        if near {
            return false;
        }
        // (A disc that all of it is in, as far as it is at that level.)
        let all = box_union(&self.boxes, there);
        let centre: [f64; 3] = std::array::from_fn(|i| 0.5 * (all.min[i] + all.max[i]));
        let corner: [f64; 3] = std::array::from_fn(|i| all.max[i] - centre[i]);
        let across = 2.1 * dot(corner, corner).sqrt();
        let up = lo - dot(centre, axis);
        let from = std::array::from_fn(|i| centre[i] + up * axis[i]);
        let mut level = self.clone();
        let mut at_it = Vec::new();
        for &o in there {
            let (low, high) = extent(&self.boxes[o], axis);
            if low >= hi || high <= lo {
                continue;
            }
            let disc = build_tool_volume(backend, across, hi - lo, from, axis).ok();
            let part = disc.and_then(|disc| backend.intersect(self.handles[o], disc).ok());
            let Some((part, volume)) = part.and_then(|h| Some((h, backend.volume(h).ok()?))) else {
                return false;
            };
            if volume <= 0.0 {
                continue;
            }
            let Some(own) = member_box(backend, part) else {
                return false;
            };
            (level.handles[o], level.boxes[o], level.sboxes[o]) = (part, own, Some(own));
            at_it.push(o);
        }
        gets_off(&level, &at_it, backend)
    }

    /// The machine without its place and what goes in there.
    fn what_comes_along(&self) -> Vec<usize> {
        let everything = self.everything();
        let later = self.with_load(&self.for_the_place(&everything));
        let own = |m: &usize| everything[*m] && !self.is_of_the_place(*m) && !later.contains(m);
        (0..everything.len()).filter(own).collect()
    }

    /// What is `joined` to the place, what those parts carry, and the hardware on them, each with what moves with
    /// it. (Not what is bolted or screwed into the place, which goes in there anyway.)
    fn riders(
        &self,
        parents: &[Option<usize>],
        joined: &BTreeSet<usize>,
    ) -> Vec<(usize, Vec<usize>)> {
        // (Bought bodies that go along with a part, but are joined to the place themselves, by themselves.)
        let mut held = self.aboard.clusters(self.design, self.graph);
        held.retain(|cluster| cluster.iter().any(|m| joined.contains(m)));
        let mut parts = BTreeSet::new();
        let mut next: Vec<usize> = joined.iter().copied().collect();
        while let Some(m) = next.pop() {
            if m == 0 || !self.aboard.has_a_step(m) || !parts.insert(m) {
                continue;
            }
            let steps = 1..self.graph.parts.len();
            next.extend(steps.filter(|&c| self.leans_on(parents, c) == Some(m)));
        }
        let goes_in_there = self.aboard.turned_into_the_place();
        let of_those = |h: &usize| {
            let item = self.item(*h).filter(|i| !i.into_the_place);
            item.is_some_and(|i| i.mounted.iter().any(|m| parts.contains(m)))
        };
        let steps = parts.iter().filter(|x| !goes_in_there.contains(x)).copied();
        let steps = steps.chain(self.hardware().filter(of_those)).map(|x| {
            let load = self.with_load(&[x]).into_iter();
            let load = load.filter(|m| !held.iter().any(|cluster| cluster.contains(m)));
            (x, load.collect())
        });
        let steps: Vec<(usize, Vec<usize>)> = steps.collect();
        let whole = held.iter().map(|cluster| (cluster[0], cluster.clone()));
        whole.chain(steps).collect()
    }

    /// `left`, if that is something, with the parts that nothing else holds to the machine: outside of its place they
    /// would hang in the air.
    fn with_what_it_holds(&self, mut left: Vec<usize>) -> Vec<usize> {
        if left.is_empty() {
            return left;
        }
        let bolts = left.iter().filter_map(|&x| self.item(x));
        let bolts: Vec<usize> = bolts.map(|i| i.connector).collect();
        let is_left = |m: usize| {
            left.contains(&m) || self.aboard.part(m).is_none_or(|part| left.contains(&part))
        };
        let holds = |e: &AssemblyEdge, _| !bolts.contains(&e.connector);
        let held = super::threading::joined(self.graph, &[0], &|m| !is_left(m), &holds);
        let steps = (1..self.graph.parts.len()).filter(|&m| self.aboard.has_a_step(m));
        let lost: Vec<usize> = steps.filter(|&m| !held[m] && !left.contains(&m)).collect();
        left.extend(lost);
        left
    }

    /// A part that is left behind and gets out of the state `present` by itself.
    pub(super) fn free_of_the_left(
        &self,
        judge: &mut Judge,
        backend: &mut impl GeometryBackend,
        present: &[bool],
    ) -> Option<usize> {
        let left = self.out.left.iter().copied();
        let mut left = left.filter(|&x| present[x] && self.item(x).is_none());
        left.find(|&x| judge.leave(self, backend, x, present).status == Status::Pass)
    }

    /// Give what is left behind when the machine leaves its place along `way`, but comes out along none of its own
    /// ways, one that turns aside, past what is left when those that come out before it have. What has none either,
    /// but may lie there before the machine is set over it, does.
    fn come_round(&mut self, way: Legs, solved: &SolveResult, backend: &mut impl GeometryBackend) {
        let mut judge = Judge::new(self, OrderSearch::Pruned);
        let mut present = self.everything();
        loop {
            let still = self.out.left.iter().copied();
            let still = still.filter(|&x| present[x] && self.item(x).is_none());
            let still: Vec<usize> = still.collect();
            if let Some(x) = self.free_of_the_left(&mut judge, backend, &present) {
                let left = judge.leave(self, backend, x, &present).left;
                present = self.without(x, &left);
                continue;
            }
            let asked = (still.clone(), &present[..]);
            if !still.is_empty() && self.turn_aside(solved, &mut judge, backend, asked) {
                continue;
            }
            // (What fastens it to the machine goes in after that.)
            let on = |h: usize, parts: &[usize]| self.is_on(h).iter().any(|m| parts.contains(m));
            let single = |h: &usize| {
                let item = self.item(*h).filter(|_| !self.aboard.goes_along(*h));
                item.is_some_and(|i| !i.into_the_place)
            };
            let fastens = self.hardware().filter(|&h| on(h, &still));
            let fastens: Vec<usize> = fastens.filter(single).collect();
            let mut rest = self.what_comes_along();
            rest.retain(|x| !fastens.contains(x));
            let lying = still.into_iter();
            let lying = lying.filter(|&x| self.passes((&rest, x), way, backend));
            let lying: Vec<usize> = lying.collect();
            let first = self.first_of_all(lying, solved, backend);
            let lies: Vec<usize> = first.iter().map(|(x, _)| *x).collect();
            let fastens = fastens.into_iter().filter(|&h| on(h, &lies));
            let late: Vec<usize> = fastens.filter(|h| !self.out.left.contains(h)).collect();
            self.out.first = first;
            self.out.left.extend(late);
            self.out.left.retain(|x| !lies.contains(x));
            break;
        }
    }

    /// Whether the `rest` of the machine gets out of the place along `way` past `x`, which stays there.
    fn passes(
        &self,
        (rest, x): (&[usize], usize),
        way: Legs,
        backend: &mut impl GeometryBackend,
    ) -> bool {
        let (own, work) = (self.with_load(&[x]), Purse::of(usize::MAX));
        let bodies = (rest, &own[..]);
        Asked::with_the_ground(self, backend, bodies, (&self.poses, &work)).gets_out(backend, way)
    }

    /// Those that are `lying` in the place without the machine, as far as they get out of that one after the other,
    /// in this order, each with its way.
    fn first_of_all(
        &self,
        mut lying: Vec<usize>,
        solved: &SolveResult,
        backend: &mut impl GeometryBackend,
    ) -> Vec<(usize, Legs)> {
        let mut out = Vec::new();
        loop {
            let free = (0..lying.len()).find_map(|at| {
                let others: Vec<usize> =
                    lying.iter().copied().filter(|&x| x != lying[at]).collect();
                let there: Vec<usize> = self.the_place().chain(self.with_load(&others)).collect();
                Some((at, self.way_past(lying[at], &there, solved, backend)?))
            });
            let Some((at, way)) = free else { break out };
            out.push((lying.remove(at), way));
        }
    }

    /// A way of `x` out of a place where nothing but that is `there`.
    fn way_past(
        &self,
        x: usize,
        there: &[usize],
        solved: &SolveResult,
        backend: &mut impl GeometryBackend,
    ) -> Option<Legs> {
        let own = self.with_load(&[x]);
        let along = self.asides(solved, x);
        let (enough, work) = (Purse::of(usize::MAX), Purse::of(MOST_WORK));
        let bodies = (&own[..], there);
        let mut alone = Asked::with_the_ground(self, backend, bodies, (&self.poses, &enough));
        let mut straight = along.iter().map(|&axis| (None, axis));
        straight
            .find(|&way| alone.gets_out(backend, way))
            .or_else(|| {
                let mut alone = Asked::with_the_ground(self, backend, bodies, (&self.poses, &work));
                let ways = alone.ways_aside(backend, (&along, &along), (1, LONG_MM));
                ways.first().map(|way| (way.pre, way.axis))
            })
    }
}

/// What does not come along out of the place of a machine whose parts have no locators, or a living hinge: these
/// searches do not look for a way in from there.
pub(crate) fn left_behind(
    design: &Design,
    graph: &AssemblyGraph,
    solved: &SolveResult,
    handles: Vec<Handle>,
    backend: &mut impl GeometryBackend,
) -> Vec<usize> {
    if design.places.is_empty() {
        return Vec::new();
    }
    let boxes = handles.iter().map(|&h| member_box(backend, h));
    let Some(boxes) = boxes.collect::<Option<Vec<_>>>() else {
        // (What cannot be measured is not shown to come along.)
        return (1..graph.parts.len()).collect();
    };
    let mut geom = super::bare_geom(design, graph, handles, boxes);
    geom.reload(|aboard| *aboard = Aboard::counted(design, graph, Count::Each));
    let known = (solved, &crate::assembly::parent_edges(graph)[..]);
    let (_, taken) = geom.ways_out(0, known, backend);
    taken.map(|way| way.left).unwrap_or_default()
}

/// The order of a machine without locators that would leave these parts `behind`.
pub(super) fn not_lowered(
    design: &Design,
    graph: &AssemblyGraph,
    behind: Vec<usize>,
) -> InsertionOrder {
    let names = crate::assembly::member_display_names(design, graph);
    let words = |&m: &usize| crate::assembly::member_in_words(&names, m);
    let parts: Vec<String> = behind.iter().map(words).collect();
    let why = format!(
        "joined to the place the machine stands in (`place`), and not to be set into it with the machine: {}; \
         what goes in there from another side than above is only looked for where the parts have locators",
        crate::mounting::and_list(&parts)
    );
    InsertionOrder {
        outcome: OrderOutcome::Indeterminate,
        blocked: behind,
        detail: why.clone(),
        no_way: Some(NoWay {
            tried: super::FROM_ABOVE.into(),
            notes: vec![why],
            ..NoWay::default()
        }),
        ..Default::default()
    }
}
