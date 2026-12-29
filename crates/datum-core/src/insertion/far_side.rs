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
use super::aside::{Asked, Legs, Purse, LONG_MM};
use super::no_way::NoWay;
use super::{extent, InPlace, InsertionOrder, Judge, LocatedGeom, OrderOutcome, OrderSearch};
use crate::assembly::{AssemblyGraph, SolveResult};
use crate::discharge::Status;
use crate::geom::{GeometryBackend, Handle};
use crate::ir::Design;
use std::collections::BTreeSet;

/// What may be spent on ways round a corner for one part (judgements of a pose, about 10 µs).
const MOST_WORK: usize = 100_000;

/// So many ways out of the place are taken at most, one after the other.
const MOST_WAYS: usize = 4;

/// How the machine leaves its place where something does not come along.
#[derive(Clone, Default)]
pub(super) struct Out {
    /// How many ways there are. (0: nothing is asked, or all of it comes along on one.)
    pub(super) ways: usize,
    /// What does not come along on the one that is taken, the last one that goes in first.
    pub(super) left: Vec<usize>,
    /// What lies in the place before the machine is set into it, over that.
    pub(super) first: Vec<usize>,
    /// The members of the places that come last ([`super::place::that_come_last`]).
    pub(super) last: Vec<usize>,
}

impl Out {
    /// The `order` with what it says of the place.
    pub(super) fn told(self, mut order: InsertionOrder) -> InsertionOrder {
        if order.is_ordered() && self.ways > 0 {
            // (Something may lie there first, and nothing go in after that.)
            order.in_place.get_or_insert(InPlace {
                members: order.order.len(),
                hardware: order.hardware.len(),
            });
            order.there_first = self.first;
            order.there_last = self.last;
        }
        order
    }
}

/// What of the `unit` does not get out along `way` with the first of it, the ground part. `None`: nor does that.
fn stays(
    unit: &mut [(usize, Asked<'_>)],
    way: Legs,
    backend: &mut impl GeometryBackend,
) -> Option<Vec<usize>> {
    let ((_, ground), riders) = unit.split_first_mut()?;
    if !ground.gets_out(backend, way) {
        return None;
    }
    let left = riders.iter_mut();
    let left = left.filter_map(|(x, own)| (!own.gets_out(backend, way)).then_some(*x));
    Some(left.collect())
}

impl<'a> LocatedGeom<'a> {
    /// Take the machine out of its place on that `way`, by how little it leaves behind ([`Out`]). What bears on a
    /// spring's `seats` does not come last, nor what a bolt goes through.
    pub(super) fn leave_the_place(
        &mut self,
        way: usize,
        (solved, parents): (&SolveResult, &[Option<usize>]),
        seats: &[usize],
        backend: &mut impl GeometryBackend,
    ) {
        let last = super::place::that_come_last(self.design, self.graph);
        if !seats.iter().any(|m| last.contains(m)) && self.through(&last, backend).is_empty() {
            self.out.last = last;
        }
        let ways = self.ways_out((solved, parents), backend);
        self.out.ways = ways.len().min(MOST_WAYS);
        let Some((legs, left)) = ways.into_iter().nth(way) else {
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
        self.out.left = self.with_what_it_holds(left);
        self.come_round(legs, solved, backend);
    }

    /// The ways out of the place, each with what does not come along: the one that leaves the least behind first.
    /// None: nothing is asked, or all of it comes along on one.
    fn ways_out(
        &self,
        (solved, parents): (&SolveResult, &[Option<usize>]),
        backend: &mut impl GeometryBackend,
    ) -> Vec<(Legs, Vec<usize>)> {
        let there: Vec<usize> = self.the_place().collect();
        let stands = |m: usize| self.aboard.stands(m);
        let edges = self.graph.edges.iter();
        let of_place = edges.filter(|e| stands(e.a) != stands(e.b));
        let of_place = of_place.map(|e| if stands(e.a) { e.b } else { e.a });
        let joined = of_place.chain(self.through(&there, backend)).collect();
        let riders = self.riders(parents, &joined);
        if riders.is_empty() {
            return Vec::new();
        }
        let along = self.along_the_place(solved);
        let (known, enough) = (self.poses.clone(), Purse::of(usize::MAX));
        let ground = std::iter::once((0, vec![0]));
        let unit = ground.chain(riders.iter().cloned()).map(|(x, own)| {
            let own = (&own[..], &there[..]);
            (
                x,
                Asked::with_the_ground(self, backend, own, (&known, &enough)),
            )
        });
        let mut unit: Vec<(usize, Asked<'_>)> = unit.collect();
        let mut found: Vec<(Legs, Vec<usize>)> = Vec::new();
        for &axis in &along {
            let way = (None, axis);
            found.extend(stays(&mut unit, way, backend).map(|left| (way, left)));
        }
        // Round a corner, off a hook: the ground part where it has no way straight out, else with each of those
        // that would be left behind.
        for alone in [true, false] {
            let asks = match found
                .iter()
                .map(|(_, left)| left)
                .min_by_key(|left| left.len())
            {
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
                for way in both.ways_aside(backend, (&along, &along), (1, LONG_MM)) {
                    let way = (way.pre, way.axis);
                    found.extend(stays(&mut unit, way, backend).map(|left| (way, left)));
                }
            }
        }
        let mut closed = Vec::new();
        // Out of a closed room nothing gets: what cannot begin to move with the ground part is behind.
        for &axis in along.iter().filter(|_| found.is_empty()) {
            let held = unit
                .iter_mut()
                .filter_map(|(x, own)| own.is_held(backend, axis, LONG_MM).then_some(*x));
            let held: Vec<usize> = held.collect();
            if !held.contains(&0) {
                closed.push(((None, axis), held));
            }
        }
        found.extend(closed);
        if found.iter().any(|(_, left)| left.is_empty()) {
            return Vec::new();
        }
        found.sort_by_key(|(_, left)| left.len());
        found
    }

    /// The directions along which something may get out of the place.
    fn along_the_place(&self, solved: &SolveResult) -> Vec<[f64; 3]> {
        self.along_the_frames(
            solved,
            &|e| match [e.a, e.b].map(|m| self.aboard.stands(m)) {
                [false, true] => Some(e.a),
                [true, false] => Some(e.b),
                _ => None,
            },
        )
    }

    /// The parts that a bolt or a printed screw through a hole of these bodies of the place holds to each other.
    fn through(&self, there: &[usize], backend: &mut impl GeometryBackend) -> Vec<usize> {
        let bolts = self.hardware().filter_map(|h| {
            let own = self.item(h)?;
            Some((h, own.off, own.mounted.clone()))
        });
        let cuts = self.screw_cuts.iter();
        let screws = cuts.map(|c| (c.screw, c.axis, vec![c.screw, c.hole]));
        let mut all = Vec::new();
        for (x, axis, holds) in bolts.chain(screws) {
            let into_it = holds.iter().any(|&m| self.aboard.stands(m));
            if !into_it && self.stands_in_a_hole((x, axis), there, backend) {
                all.extend(holds);
            }
        }
        all
    }

    /// Whether what is `there` is all round `x`, which stands along `axis`: nearer on every side than `x` is
    /// wide.
    fn stands_in_a_hole(
        &self,
        (x, axis): (usize, [f64; 3]),
        there: &[usize],
        backend: &mut impl GeometryBackend,
    ) -> bool {
        let work = Purse::of(usize::MAX);
        let mut own = Asked::with_the_ground(self, backend, (&[x], there), (&self.poses, &work));
        let (u, v) = crate::inspect::transverse(axis);
        (0..8).all(|k| {
            let (sin, cos) = (f64::from(k) * std::f64::consts::FRAC_PI_4).sin_cos();
            let side = std::array::from_fn(|i| cos * u[i] + sin * v[i]);
            let (lo, hi) = extent(&self.boxes[x], side);
            own.is_held(backend, side, hi - lo)
        })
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

    /// `left` with the parts that nothing else holds, neither to the machine nor to the place; what is farther
    /// from the ground part comes out first.
    fn with_what_it_holds(&self, left: Vec<usize>) -> Vec<usize> {
        let steps = left.iter().map(|&x| self.aboard.part(x).unwrap_or(x));
        let mut left: Vec<usize> = steps.collect();
        let members = 0..self.graph.parts.len();
        let from = members.filter(|&m| m == 0 || self.aboard.stands(m));
        let from: Vec<usize> = from.collect();
        let bolts = left.iter().filter_map(|&x| self.item(x));
        let bolts: Vec<usize> = bolts.map(|i| i.connector).collect();
        let is_out =
            |m: usize| [Some(m), self.aboard.part(m)].map(|x| x.is_some_and(|x| left.contains(&x)));
        let held = |without: bool| {
            super::threading::joined(
                self.graph,
                &from,
                &|m| !(without && is_out(m).contains(&true)),
                &|e, _| !(without && bolts.contains(&e.connector)),
            )
        };
        let (all, others) = (held(false), held(true));
        let only = 1..self.graph.parts.len();
        let only = only.filter(|&m| all[m] && !others[m] && self.aboard.has_a_step(m));
        let only: Vec<usize> = only.filter(|m| !left.contains(m)).collect();
        left.extend(only);
        left.sort_by_key(|&x| std::cmp::Reverse((self.aboard.depth(x), x)));
        left.dedup();
        left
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
            let free = still.iter().find_map(|&x| {
                let out = judge.leave(self, backend, x, &present);
                (out.status == Status::Pass).then(|| self.without(x, &out.left))
            });
            if let Some(without) = free {
                present = without;
                continue;
            }
            let asked = (still.clone(), &present[..]);
            if !still.is_empty() && self.turn_aside(solved, &mut judge, backend, asked) {
                continue;
            }
            let mut still = still.into_iter();
            let first = still.find(|&x| self.may_lie_there_first(x, way, solved, backend));
            let Some(x) = first else { break };
            self.out.left.retain(|&m| m != x);
            self.out.first.push(x);
        }
    }

    /// Whether `x`, which is left behind, may lie in the place before the machine does: it gets out of the bare place,
    /// and all that comes along gets out past it along `way`.
    fn may_lie_there_first(
        &self,
        x: usize,
        way: Legs,
        solved: &SolveResult,
        backend: &mut impl GeometryBackend,
    ) -> bool {
        let own = self.with_load(&[x]);
        let later = self.with_load(&self.out.left);
        let goes_later = |m: usize| {
            let on = |i: &super::hardware::Item| {
                i.into_the_place || i.mounted.iter().any(|m| later.contains(m))
            };
            later.contains(&m) || self.item(m).is_some_and(on)
        };
        let everything = self.everything();
        let rest = (0..everything.len()).filter(|&m| everything[m] && !self.is_of_the_place(m));
        let rest: Vec<usize> = rest.filter(|&m| !goes_later(m)).collect();
        let there: Vec<usize> = self.the_place().collect();
        let along = self.along_the_place(solved);
        let (enough, work) = (Purse::of(usize::MAX), Purse::of(MOST_WORK));
        let known = (&self.poses, &enough);
        let mut rest = Asked::with_the_ground(self, backend, (&rest, &own), known);
        let known = (&self.poses, &work);
        let mut alone = Asked::with_the_ground(self, backend, (&own, &there), known);
        let mut straight = along.iter();
        rest.gets_out(backend, way)
            && (straight.any(|&axis| alone.gets_out(backend, (None, axis)))
                || !(alone.ways_aside(backend, (&along, &along), (1, LONG_MM))).is_empty())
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
    let boxes = handles
        .iter()
        .map(|&h| crate::assembly_collision::member_box(backend, h));
    let Some(boxes) = boxes.collect::<Option<Vec<_>>>() else {
        return Vec::new();
    };
    let mut geom = super::bare_geom(design, graph, handles, boxes);
    geom.reload(|aboard| *aboard = Aboard::counted(design, graph, Count::Each));
    let known = (solved, &crate::assembly::parent_edges(graph)[..]);
    let mut ways = geom.ways_out(known, backend).into_iter();
    ways.next().map(|(_, left)| left).unwrap_or_default()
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
