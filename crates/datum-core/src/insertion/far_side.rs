//! What is fastened from the FAR SIDE of the place the machine stands in (`place(…)`).
//!
//! The machine is put together outside of its place and set into it as a whole ([`super::place`]). A disc under
//! the table does not come along: it is there only when the machine is. So everything that a connector joins to
//! the place, and what that carries, is asked whether it gets out of the place as one with the ground part,
//! along one way. What does not is left behind, and goes in when the machine stands there, as a bolt into the
//! place does. A bolt or a printed screw that stands in a hole of the place joins what it holds to that, too.
//!
//! Which way that is, the design does not say: the one that leaves the fewest behind, and the next one where
//! those do not go in there ([`LocatedGeom::left_behind`]). Where the ground part itself has no way out (a
//! closed room), what cannot even begin to move with it is left behind. How the machine as a whole gets in is
//! not asked, nor what else of it is on the far side. Nor is a place that is only not open to the ground part:
//! that comes last ([`super::place::that_come_last`]).

use super::aside::{Asked, Legs, Purse, LONG_MM};
use super::no_way::NoWay;
use super::{
    extent, member_box, retraction_along, sample_count, sweep_pair, CoaxialPairs, InsertionOrder,
    LocatedGeom, OrderOutcome, Shares, WORLD,
};
use crate::assembly::{AssemblyEdge, AssemblyGraph, SolveResult};
use crate::assembly_collision::box_separation;
use crate::discharge::Status;
use crate::geom::{BBox, GeometryBackend, Handle};
use crate::ir::Design;
use std::collections::BTreeSet;

/// So many ways to set the machine into its place are tried at most, by what they leave behind.
const MOST_WAYS: usize = 4;

/// What may be spent on ways round a corner, for all that are asked and for each (judgements of a pose, about
/// 10 µs).
const ALL_WORK: usize = 500_000;
const MOST_WORK: usize = 100_000;

/// Something that is joined to the place, or carried by such a part.
struct Rider {
    /// A part, the first body of a bought one that goes along with a part, or a piece of hardware.
    x: usize,
    /// What moves with it.
    bodies: Vec<usize>,
}

/// The ground part and the riders, asked for ways out of the place that all of them take as one.
struct Unit<'a> {
    ground: Asked<'a>,
    riders: Vec<(usize, Asked<'a>)>,
    /// What stays behind, by the way that the ground part has.
    left: Vec<Vec<usize>>,
    /// Whether only the way counts that leaves the fewest behind, and whether others were left out for that.
    fewest_only: bool,
    others: bool,
}

/// What is left behind when the machine leaves its place ([`LocatedGeom::left_behind`]).
#[derive(Default)]
pub(super) struct Left {
    /// By the way it takes: the fewest first, the same only once.
    pub(super) by_way: Vec<Vec<usize>>,
    /// Whether there may be other ways, which were not looked at to the end.
    pub(super) others: bool,
}

impl Unit<'_> {
    /// Ask a way that the ground part is not held on: which of the others it `leads` out, all the way. (How the
    /// machine as a whole gets out is not proven; its answer says that.) Whether that is all of them. A way
    /// that leaves behind what another one does, and more, is no better: what is in the way of that comes out
    /// before it.
    fn goes<B>(
        &mut self,
        backend: &mut B,
        mut is_held: impl FnMut(&mut Asked<'_>, &mut B) -> bool,
        mut leads: impl FnMut(&mut Asked<'_>, &mut B) -> bool,
    ) -> bool {
        let known = |x: usize| self.left.iter().any(|left| left.contains(&x));
        self.riders.sort_by_key(|(x, _)| (!known(*x), *x));
        let mut stays: Vec<usize> = Vec::new();
        for proven in [false, true] {
            if proven && is_held(&mut self.ground, backend) {
                return false;
            }
            for (x, own) in &mut self.riders {
                let out = match proven {
                    false => !is_held(own, backend),
                    true => stays.contains(x) || leads(own, backend),
                };
                if out {
                    continue;
                }
                stays.push(*x);
                let no_better = |left: &Vec<usize>| left.iter().all(|x| stays.contains(x));
                if self.left.iter().any(no_better) {
                    return false;
                }
                let most = self.left.iter().map(Vec::len).min();
                if self.fewest_only && most.is_some_and(|most| stays.len() >= most) {
                    self.others = true;
                    return false;
                }
            }
        }
        let all = stays.is_empty();
        self.left.push(stays);
        all
    }

    /// [`Self::goes`] out along `way`.
    fn goes_out(&mut self, backend: &mut impl GeometryBackend, way: Legs) -> bool {
        self.goes(
            backend,
            |own, backend| own.runs_into_it(backend, way),
            |own, backend| own.gets_out(backend, way),
        )
    }

    /// What the first of the ways that leave the fewest behind does.
    fn fewest(&self) -> Option<&Vec<usize>> {
        self.left.iter().min_by_key(|left| left.len())
    }
}

impl<'a> LocatedGeom<'a> {
    /// What is left behind when the machine leaves its place: on the way that leaves the `fewest`, or on all of
    /// them. Nothing at all: everything comes along on one.
    pub(super) fn left_behind(
        &self,
        (solved, parents): (&SolveResult, &[Option<usize>]),
        fewest: bool,
        backend: &mut impl GeometryBackend,
    ) -> Left {
        if self.the_place().next().is_none() {
            return Left::default();
        }
        let (machine, there) = self.by_the_solids(backend);
        machine.left_by((solved, parents), &there, fewest, backend)
    }

    /// This machine with every body of the place that has no mesh as a whole in its solids ([`super::pieces`]), and
    /// what the place is then.
    pub(super) fn by_the_solids(
        &self,
        backend: &mut impl GeometryBackend,
    ) -> (LocatedGeom<'a>, Vec<usize>) {
        let mut out = self.clone();
        let mut there = Vec::new();
        for o in self.the_place() {
            let seat = (0..self.graph.parts.len()).any(|m| self.coax.contains(m, o));
            let solids = match seat {
                true => Vec::new(),
                false => self.pieces.solids(backend, self.handles[o]),
            };
            if solids.is_empty() {
                there.push(o);
            }
            for (solid, bounds) in solids {
                there.push(out.handles.len());
                out.aboard.stands_too(out.handles.len());
                out.handles.push(solid);
                out.boxes.push(bounds);
                out.sboxes.push(Some(bounds));
            }
        }
        (out, there)
    }

    /// [`Self::left_behind`] past what is `there`.
    fn left_by(
        &self,
        (solved, parents): (&SolveResult, &[Option<usize>]),
        there: &[usize],
        fewest: bool,
        backend: &mut impl GeometryBackend,
    ) -> Left {
        let riders = self.riders(parents, &self.through(there, backend));
        if riders.is_empty() {
            return Left::default();
        }
        let full = Purse::of(usize::MAX);
        let mut asked = |bodies: &[usize]| {
            Asked::with_the_ground(self, backend, (bodies, there), (&self.poses, &full))
        };
        let mut unit = Unit {
            ground: asked(&[0]),
            riders: riders.iter().map(|r| (r.x, asked(&r.bodies))).collect(),
            left: Vec::new(),
            fewest_only: fewest,
            others: false,
        };
        let along = self.along_the_place(solved);
        for &axis in &along {
            if unit.goes_out(backend, (None, axis)) {
                return Left::default();
            }
        }
        // Round a corner, off a hook (what is no more than play leads nowhere): the ground part alone where it
        // has no way straight out, then with each of those that would be left behind.
        for alone in [true, false] {
            let asks = match unit.fewest() {
                None if alone => vec![0],
                Some(left) if !alone => left.clone(),
                _ => continue,
            };
            let work = (ALL_WORK / asks.len()).min(MOST_WORK);
            for x in asks {
                let work = Purse::of(work);
                let load = riders.iter().filter(|r| r.x == x);
                let load = load.flat_map(|r| r.bodies.iter().copied());
                // (The ground part last: it lies on the place all the way, which takes long to judge.)
                let bodies: Vec<usize> = load.chain([0]).collect();
                let known = (&self.poses, &work);
                let mut both = Asked::with_the_ground(self, backend, (&bodies, there), known);
                if !both.has_meshes(backend) {
                    continue;
                }
                let ways = both.ways_aside(backend, (&along, &along), (1, LONG_MM));
                for way in ways {
                    if unit.goes_out(backend, (way.pre, way.axis)) {
                        return Left::default();
                    }
                }
            }
        }
        if unit.left.is_empty() {
            for &axis in &along {
                let held =
                    |own: &mut Asked<'_>, backend: &mut _| own.is_held(backend, axis, LONG_MM);
                if unit.goes(backend, held, |own, backend| {
                    own.goes(backend, axis, LONG_MM)
                }) {
                    return Left::default();
                }
            }
        }
        // (The first of the fewest stays the first one, whatever only that holds.)
        unit.left.sort_by_key(Vec::len);
        let left = unit.left.into_iter();
        let mut by_way: Vec<Vec<usize>> = left.map(|l| self.with_what_it_holds(l)).collect();
        let mut seen = BTreeSet::new();
        by_way.retain(|l| seen.insert(l.clone()));
        by_way.truncate(if fewest { 1 } else { MOST_WAYS });
        Left {
            others: unit.others || seen.len() > by_way.len(),
            by_way,
        }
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

    /// Whether `x`, which goes into the place (what is `there`), may lie in it before the machine does: it gets out
    /// of the bare place, and all that comes along gets out past it on one way, and out of the place as well.
    pub(super) fn may_lie_there_first(
        &self,
        solved: &SolveResult,
        (x, there): (usize, &[usize]),
        backend: &mut impl GeometryBackend,
    ) -> bool {
        let along = self.along_the_place(solved);
        let full = Purse::of(usize::MAX);
        let known = (&self.poses, &full);
        let own = self.with_load(&[x]);
        let later = self.with_load(&self.left_behind);
        let goes_later = |m: usize| {
            let on = |i: &super::hardware::Item| i.mounted.iter().any(|m| later.contains(m));
            later.contains(&m) || own.contains(&m) || self.item(m).is_some_and(on)
        };
        let everything = self.everything();
        let rest = (0..everything.len()).filter(|&m| everything[m] && !self.is_of_the_place(m));
        let rest: Vec<usize> = rest.filter(|&m| !goes_later(m)).collect();
        let parents = crate::assembly::parent_edges(self.graph);
        let riders = self.riders(&parents, &self.through(there, backend));
        let riders = riders.into_iter().filter(|r| !goes_later(r.x));
        let riders: Vec<Rider> = riders.collect();
        let mut past = |bodies: &[usize], there: &[usize]| {
            Asked::with_the_ground(self, backend, (bodies, there), known)
        };
        let mut alone = past(&own, there);
        let mut others = past(&rest, &own);
        let mut unit = Unit {
            ground: past(&[0], there),
            riders: riders
                .iter()
                .map(|r| (r.x, past(&r.bodies, there)))
                .collect(),
            left: Vec::new(),
            fewest_only: true,
            others: false,
        };
        let ways = || along.iter().map(|&axis| (None, axis));
        let over_it = ways().any(|way| {
            !others.runs_into_it(backend, way)
                && others.gets_out(backend, way)
                && unit.goes_out(backend, way)
        });
        if !over_it {
            return false;
        }
        if ways().any(|way| !alone.runs_into_it(backend, way) && alone.gets_out(backend, way)) {
            return true;
        }
        let work = Purse::of(MOST_WORK);
        let known = (&self.poses, &work);
        let mut alone = Asked::with_the_ground(self, backend, (&own, there), known);
        alone.has_meshes(backend)
            && !(alone.ways_aside(backend, (&along, &along), (1, LONG_MM))).is_empty()
    }

    /// From here on `left` goes in when the machine stands in its place: the last one first. (What of it goes
    /// along with a part that comes along has a step of its own now.)
    pub(super) fn leave_behind(&mut self, left: &[usize]) {
        for cluster in self.aboard.clusters(self.design, self.graph) {
            if cluster.iter().any(|m| left.contains(m)) {
                self.reload(|aboard| {
                    aboard.set_apart(&cluster, false);
                });
            }
        }
        let steps = left.iter().map(|&x| self.aboard.part(x).unwrap_or(x));
        self.left_behind = steps.collect();
        let depth = |&x: &usize| self.aboard.depth(x);
        (self.left_behind).sort_by_key(|x| std::cmp::Reverse((depth(x), *x)));
    }

    /// The parts that a bolt or a printed screw through a hole of the place, what is `there`, holds to each other.
    fn through(&self, there: &[usize], backend: &mut impl GeometryBackend) -> Vec<usize> {
        let bolts = self.hardware().filter_map(|h| {
            let own = self.item(h).filter(|_| !self.by_tool_alone(h))?;
            (!own.into_the_place).then(|| (h, own.off, own.mounted.clone()))
        });
        let cuts = self.screw_cuts.iter();
        let screws = cuts.map(|c| (c.screw, c.axis, vec![c.screw, c.hole]));
        let mut out = Vec::new();
        for (x, axis, holds) in bolts.chain(screws) {
            if !holds.iter().any(|&m| self.aboard.stands(m))
                && self.stands_in_a_hole(x, axis, there, backend)
            {
                out.extend(holds);
            }
        }
        out
    }

    /// Whether what is `there` is all round `x`, which stands along `axis`: nearer on every side than `x` is
    /// wide.
    fn stands_in_a_hole(
        &self,
        x: usize,
        axis: [f64; 3],
        there: &[usize],
        backend: &mut impl GeometryBackend,
    ) -> bool {
        let meets = |&o: &usize| box_separation(&self.boxes[x], &self.boxes[o]).is_none();
        let near: Vec<usize> = there.iter().copied().filter(meets).collect();
        if near.is_empty() {
            return false;
        }
        let work = Purse::of(usize::MAX);
        let known = (&self.poses, &work);
        let mut own = Asked::with_the_ground(self, backend, (&[x], &near), known);
        let (u, v) = crate::inspect::transverse(axis);
        (0..8).all(|k| {
            let (sin, cos) = (f64::from(k) * std::f64::consts::FRAC_PI_4).sin_cos();
            let side = std::array::from_fn(|i| cos * u[i] + sin * v[i]);
            let (lo, hi) = extent(&self.boxes[x], side);
            own.is_held(backend, side, hi - lo)
        })
    }

    /// What a connector joins to the place, or a bolt `through` it, and what those parts carry. (Not what is
    /// bolted or screwed into it, which goes in there anyway.)
    fn riders(&self, parents: &[Option<usize>], through: &[usize]) -> Vec<Rider> {
        let stands = |m: usize| self.aboard.stands(m);
        let edges = self.graph.edges.iter();
        let of_place = edges.filter(|e| stands(e.a) != stands(e.b));
        let of_place = of_place.map(|e| if stands(e.a) { e.b } else { e.a });
        let joined: BTreeSet<usize> = of_place.chain(through.iter().copied()).collect();
        // (Bought bodies that go along with a part, but are joined to the place themselves, by themselves.)
        let mut held = self.aboard.clusters(self.design, self.graph);
        held.retain(|cluster| cluster.iter().any(|m| joined.contains(m)));
        let goes_in_there = self.aboard.turned_into_the_place();
        let mut parts = BTreeSet::new();
        let mut next: Vec<usize> = joined.into_iter().collect();
        while let Some(m) = next.pop() {
            if m == 0 || !self.aboard.has_a_step(m) || !parts.insert(m) {
                continue;
            }
            let steps = 1..self.graph.parts.len();
            next.extend(steps.filter(|&c| self.leans_on(parents, c) == Some(m)));
        }
        let whole = |cluster: &Vec<usize>| Rider {
            x: cluster[0],
            bodies: cluster.clone(),
        };
        let mut riders: Vec<Rider> = held.iter().map(whole).collect();
        for &x in parts.iter().filter(|x| !goes_in_there.contains(x)) {
            let load = self.aboard.on(x).iter().copied();
            let load = load.filter(|m| !held.iter().any(|cluster| cluster.contains(m)));
            riders.push(Rider {
                x,
                bodies: std::iter::once(x).chain(load).collect(),
            });
        }
        let of_those = |h: &usize| {
            let item = self.item(*h).filter(|i| !i.into_the_place);
            item.is_some_and(|i| i.mounted.iter().any(|m| parts.contains(m)))
        };
        riders.extend(self.hardware().filter(of_those).map(|h| Rider {
            x: h,
            bodies: vec![h],
        }));
        riders
    }

    /// The members that connectors hold to one of `roots` without what is `left` behind.
    fn held_to(&self, roots: &[usize], left: &[usize]) -> BTreeSet<usize> {
        let part = |m: usize| self.aboard.part(m).unwrap_or(m);
        let is_out = |m: usize| {
            [m, part(m)].iter().any(|x| left.contains(x))
                || self.aboard.stands(m) && !roots.contains(&m)
        };
        let bolts = left.iter().filter_map(|&x| self.item(x));
        let out: Vec<usize> = bolts.map(|i| i.connector).collect();
        let edges = self.graph.edges.iter();
        let edges: Vec<_> = edges.filter(|e| !out.contains(&e.connector)).collect();
        let mut found = BTreeSet::new();
        let mut next = roots.to_vec();
        while let Some(m) = next.pop() {
            if is_out(m) || !found.insert(m) {
                continue;
            }
            let own = edges.iter().filter(|e| e.a == m || e.b == m);
            next.extend(own.map(|e| if e.a == m { e.b } else { e.a }));
        }
        found
    }

    /// `left` with the parts that nothing else holds to the machine, nor to it and its place.
    fn with_what_it_holds(&self, mut left: Vec<usize>) -> Vec<usize> {
        let members = 0..self.graph.parts.len();
        let place = members.filter(|&m| self.aboard.stands(m));
        let both: Vec<usize> = std::iter::once(0).chain(place).collect();
        let own = left.clone();
        for roots in [&[0][..], &both] {
            let (all, others) = (self.held_to(roots, &[]), self.held_to(roots, &own));
            let only = all.difference(&others).copied();
            left.extend(only.filter(|&m| m != 0 && self.aboard.has_a_step(m)));
        }
        left.sort_unstable();
        left.dedup();
        left
    }
}

/// The same for the searches that take a machine apart in straight lines, without locators or with a living hinge:
/// of the parts `outside`, which it has before it is set into its place, those that a connector joins to that, and
/// what is mounted on them, that do not come out along the axis of the world that leaves the fewest behind.
/// (Nothing where the ground part has no such way out itself.)
pub(crate) fn behind_straight(
    design: &Design,
    graph: &AssemblyGraph,
    (handles, outside): (&[Option<Handle>], &[usize]),
    backend: &mut impl GeometryBackend,
) -> Vec<usize> {
    let stands = |m: usize| design.is_place(graph.parts[m].shape);
    let parents = crate::assembly::parent_edges(graph);
    let other = |e: &AssemblyEdge, m: usize| if e.a == m { e.b } else { e.a };
    let on = |m: usize| Some(other(graph.edges.get(parents[m]?)?, m));
    let mut asked: BTreeSet<usize> = BTreeSet::new();
    for e in graph.edges.iter().filter(|e| stands(e.a) != stands(e.b)) {
        asked.insert(if stands(e.a) { e.b } else { e.a });
    }
    asked.remove(&0);
    // (Each round adds one at least.)
    while let Some(m) = (1..graph.parts.len())
        .find(|&m| !stands(m) && !asked.contains(&m) && on(m).is_some_and(|o| asked.contains(&o)))
    {
        asked.insert(m);
    }
    asked.retain(|m| outside.contains(m));
    if asked.is_empty() {
        return Vec::new();
    }
    let bodies: Option<Vec<Handle>> = handles.iter().copied().collect();
    let boxes: Option<Vec<BBox>> = bodies.as_ref().and_then(|bodies| {
        let boxes = bodies.iter().map(|&h| member_box(backend, h));
        boxes.collect()
    });
    let Some((bodies, boxes)) = bodies.zip(boxes) else {
        return asked.into_iter().collect();
    };
    let coax = CoaxialPairs::new(design, graph);
    let place: Vec<usize> = (0..graph.parts.len()).filter(|&m| stands(m)).collect();
    let mut gets_out = |m: usize, axis: [f64; 3]| {
        let far = retraction_along(&boxes, &boxes[m], axis);
        place.iter().all(|&o| {
            let ([moving, still], seat) = ([m, o], Shares::of_parts(coax.contains(m, o)));
            let past = sweep_pair(
                backend,
                bodies[moving],
                Some(&boxes[moving]),
                axis,
                far,
                sample_count(far),
                bodies[still],
                Some(&boxes[still]),
                seat,
            );
            past == Status::Pass
        })
    };
    let ways = WORLD.into_iter().filter_map(|axis| {
        let leaves = gets_out(0, axis);
        leaves.then(|| {
            let stays = asked.iter().copied().filter(|&m| !gets_out(m, axis));
            stays.collect::<Vec<usize>>()
        })
    });
    ways.min_by_key(Vec::len).unwrap_or_default()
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
