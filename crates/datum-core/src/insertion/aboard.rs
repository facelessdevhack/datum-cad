//! What is BOUGHT and fixed to a part goes where that part goes, and is in the way wherever that is.
//!
//! Environment geometry (`reference(…)`, an import in a mechanism design) is never mounted, so no
//! step says when it goes on. What stays where it is on a part ([`stays_on`]: glue, `attach`, a
//! bolt, a nut, a printed screw, a pocket it is nested in; directly or through more of it) is taken
//! to be on that part from the start: it is ABOARD. In the search's states an aboard body is
//! `present` as long as its part is, an obstacle like any other body, but nothing takes it out by
//! itself: it moves along with its part ([`LocatedGeom::along`]), in every step the searches know.
//! So every place that asks what moves asks [`LocatedGeom::with_hardware`] or
//! [`LocatedGeom::along`], and every place that asks what is in the way reads `present`.
//!
//! Fixed to several parts it goes along with the one nearest to the ground, and the others go onto
//! it like onto a part. But where it joins parts that are held without it (a bridge over two walls),
//! it is on none of them: it is a part like the others, with a step of its own. So is one that nothing
//! fixes: a battery that rests in its tray, a horn on a shaft.
//!
//! Only the place the machine stands in is no part of the machine ([`super::place`]): a design names it
//! with a word of its own (`place(…)`, [`Design::is_place`]), and nothing else says so. What is fixed to the place and to no
//! part is taken to be on the ground part, whose seat in the place is known. A machine that does not go
//! together may stand in something the design does not name: what keeps it from that is then named, with
//! the word ([`in_a_place`]).
//!
//! A bolt between two bought bodies on one part is a piece of them: nobody puts it in, and it is aboard
//! like them.
//!
//! Where nothing gets out with all of it aboard, a bought part may still go on later than its part,
//! or the part be led out from under it: it is taken for a part like the others then
//! ([`set_apart_where_it_helps`]) and has a step of its own, first with what is fixed to it, and in
//! the end every body by itself: then the bolts between them are put in like any other, and have to
//! reach their thread. That changes what goes along with what, and with it the ways, the hardware and
//! what an earlier maneuver moved: all of it is brought up to date in one place
//! ([`LocatedGeom::reload`]). A bought part that turns with a printed screw is not followed round, so
//! such a step is INDETERMINATE.

use super::hardware::Hardware;
use super::threading::{fixes, joined};
use super::{
    box_union, retraction_along, shifted_box, worst, Handle, InsertionOrder, Judge, LocatedGeom,
    Maneuver, PairMemo, SweepSpec,
};
use crate::assembly::{AssemblyEdge, AssemblyGraph};
use crate::discharge::Status;
use crate::geom::{BBox, GeometryBackend, GeometryResult};
use crate::ir::{ConnectorKind, Design};
use std::collections::BTreeSet;

/// Which environment geometry is aboard which part.
#[derive(Clone, Default, PartialEq)]
pub(super) struct Aboard {
    /// What goes along with a member, by member.
    on: Vec<Vec<usize>>,
    /// The part a body goes along with: by member, then by piece of hardware.
    of: Vec<Option<usize>>,
    /// The two members of every piece of hardware the search knows (`None`: not measured).
    hardware: Vec<Option<[usize; 2]>>,
    /// Whether a member is of the place the machine stands in, which has no step ([`super::place`]).
    stands: Vec<bool>,
    /// The printed screws: `(the part that turns, the other one)`.
    turning: Vec<[usize; 2]>,
    /// How many connectors every member is away from the ground.
    depth: Vec<usize>,
    /// The bought bodies the machine may stand in though the design does not say so: what the ground
    /// part is attached to, goes through, is screwed to or sits in, what several parts stand on, and
    /// what nothing fixes and no joint moves.
    maybe_the_place: Vec<usize>,
}

/// Whether `e` keeps two bodies in one place to each other: it holds them, or one sits in a pocket of
/// the other. (What only lies there, turns or slides does not stay.)
fn stays_on(design: &Design, e: &AssemblyEdge) -> bool {
    let kind = design.connectors.get(e.connector).map(|c| c.kind);
    let nested = matches!(
        kind,
        Some(ConnectorKind::Nested | ConnectorKind::Dovetail { .. })
    );
    fixes(design, e) || nested
}

/// The bought bodies counted in one search.
#[derive(Clone, Copy, PartialEq)]
pub(super) enum Count {
    /// On their parts.
    Aboard,
    /// Every one with a step of its own, together with what is fixed to it.
    Apart,
    /// Every body with a step of its own.
    Each,
}

impl Aboard {
    /// [`Self::read`], with the bought bodies `count`ed so.
    pub(super) fn counted(design: &Design, graph: &AssemblyGraph, count: Count) -> Aboard {
        let read = Aboard::read(design, graph);
        match count {
            Count::Aboard => read,
            Count::Apart => read.all_apart(design, graph, false),
            Count::Each => read.all_apart(design, graph, true),
        }
    }

    pub(super) fn read(design: &Design, graph: &AssemblyGraph) -> Aboard {
        let n = graph.parts.len();
        let place = |m: usize| design.is_place(graph.parts[m].shape);
        let env = |m: usize| m != 0 && !place(m) && design.is_environment(graph.parts[m].shape);
        let mut read = Aboard {
            on: vec![Vec::new(); n],
            of: vec![None; n],
            hardware: Vec::new(),
            // (The checker refuses a place that is the ground part.)
            stands: (0..n).map(|m| m != 0 && place(m)).collect(),
            turning: Vec::new(),
            depth: depths(graph),
            maybe_the_place: Vec::new(),
        };
        let mut seen = vec![false; n];
        for start in (1..n).filter(|&m| env(m)) {
            if seen[start] {
                continue;
            }
            let body = joined(graph, &[start], &env, &|e, _| stays_on(design, e));
            // (A part it only holds itself, a horn on a servo, says nothing about where it is.)
            let held = joined(graph, &[0], &|k| !body[k], &|_, _| true);
            let ties = graph.edges.iter().filter(|e| stays_on(design, e));
            let ties = ties.flat_map(|e| [(e, e.a, e.b), (e, e.b, e.a)]);
            let mut maybe_the_place = false;
            let mut holders: BTreeSet<usize> = BTreeSet::new();
            let mut fixed_to: BTreeSet<usize> = BTreeSet::new();
            for (e, _, to) in ties.filter(|(_, from, to)| body[*from] && !body[*to]) {
                let kind = design.connectors.get(e.connector).map(|c| c.kind);
                // (Nor does what lies in a pocket of its own, in a tray.)
                if kind == Some(ConnectorKind::Nested) && to == e.b && !held[to] {
                    continue;
                }
                let second = to == e.b;
                // (What is fixed to the place is where that is, like on the ground part.)
                let to = if place(to) { 0 } else { to };
                holders.insert(to);
                if fixes(design, e) {
                    fixed_to.insert(to);
                }
                // The ground part is attached to it, or is the second one: the first is the panel, or has
                // the thread or the pocket, and the other goes through it, or into it.
                maybe_the_place |= to == 0
                    && match kind {
                        Some(ConnectorKind::Attach) => true,
                        Some(
                            ConnectorKind::PanelMount
                            | ConnectorKind::Nested
                            | ConnectorKind::Bolted { .. }
                            | ConnectorKind::BoltedWithWasher { .. },
                        ) => second,
                        _ => false,
                    };
            }
            let several = |all: &BTreeSet<usize>| all.iter().filter(|&&h| held[h]).count() > 1;
            let between = several(&holders);
            // (What slides or turns on the machine belongs to it; the machine may slide on what it stands in.)
            let moves = graph.edges.iter().any(|e| {
                let kind = design.connectors.get(e.connector).map(|c| c.kind);
                let joint = kind.filter(|k| !matches!(k, ConnectorKind::Rest { .. }));
                joint.is_some_and(|k| k.mech_joint().is_some())
                    && body[e.a] != body[e.b]
                    && !(place(e.a) || place(e.b) || e.b == 0)
            });
            maybe_the_place |= (holders.is_empty() && !moves) || several(&fixed_to);
            let body: Vec<usize> = (start..n).filter(|&m| body[m]).collect();
            if maybe_the_place {
                read.maybe_the_place.extend(&body);
            }
            body.iter().for_each(|&m| seen[m] = true);
            match read.nearest(holders).filter(|_| !between) {
                Some(owner) => {
                    body.iter().for_each(|&m| read.of[m] = Some(owner));
                    read.on[owner].extend(&body);
                }
                None => {
                    read.set_apart(&body, false);
                }
            }
        }
        for (turns, _, connector) in crate::mechanism::screwed_members(design, graph) {
            let mut edges = graph.edges.iter();
            if let Some(e) = edges.find(|e| e.connector == connector) {
                read.turning
                    .push([turns, if e.a == turns { e.b } else { e.a }]);
            }
        }
        read
    }

    /// How many connectors `x` is away from the ground (hardware: as far as can be).
    pub(super) fn depth(&self, x: usize) -> usize {
        self.depth.get(x).copied().unwrap_or(usize::MAX)
    }

    /// The one of `members` nearest to the ground.
    fn nearest(&self, members: impl IntoIterator<Item = usize>) -> Option<usize> {
        let members = members.into_iter();
        members.min_by_key(|&m| (self.depth[m], m))
    }

    /// Which bought bodies the machine may stand in though the design does not say so, of those that
    /// were still there when nothing but the ground part and the members `stuck` was.
    fn maybe_the_place(
        &self,
        design: &Design,
        graph: &AssemblyGraph,
        stuck: &[usize],
    ) -> Vec<usize> {
        let maybe = self.maybe_the_place.iter().copied();
        let own: Vec<usize> = maybe.clone().filter(|m| stuck.contains(m)).collect();
        if !own.is_empty() {
            return own;
        }
        // (The search with springs says nothing of what goes along with a part; and a chain goes in
        // last, past all of them, as the last part does where they are lowered one by one.)
        let past_all = !design.rides.is_empty() || !super::along_the_mates(design, graph);
        let there = |m: usize| match self.of[m] {
            Some(part) => part == 0 || stuck.contains(&part),
            None => past_all,
        };
        maybe.filter(|&m| there(m)).collect()
    }

    /// What is aboard, by the bodies that go along together.
    pub(super) fn clusters(&self, design: &Design, graph: &AssemblyGraph) -> Vec<Vec<usize>> {
        let mut out = Vec::new();
        let mut seen = vec![false; self.on.len()];
        for m in 0..self.on.len() {
            if self.of[m].is_none() || seen[m] {
                continue;
            }
            let aboard = |k: usize| self.of[k] == self.of[m];
            let body = joined(graph, &[m], &aboard, &|e, _| stays_on(design, e));
            let body: Vec<usize> = (0..body.len()).filter(|&k| body[k]).collect();
            body.iter().for_each(|&k| seen[k] = true);
            out.push(body);
        }
        out
    }

    /// The part that the hardware between `members` goes along with, a piece of the two: both are
    /// aboard that.
    fn carries(&self, [a, b]: [usize; 2]) -> Option<usize> {
        let both = self.goes_along(a) && self.goes_along(b) && self.part(a) == self.part(b);
        self.part(a).filter(|_| both)
    }

    /// Read again which hardware is aboard.
    fn load_hardware(&mut self) {
        let n = self.on.len();
        self.of.truncate(n);
        self.on.iter_mut().for_each(|on| on.retain(|&k| k < n));
        for (i, members) in std::mem::take(&mut self.hardware).into_iter().enumerate() {
            let part = members.and_then(|members| self.carries(members));
            self.of.push(part);
            if let Some(part) = part {
                self.on[part].push(n + i);
            }
            self.hardware.push(members);
        }
    }

    /// For the search with springs, which takes no bought part off its part while it runs: each piece
    /// of the hardware that is aboard is made one body with the first of its members.
    pub(super) fn bolt_together(
        &self,
        hardware: &[Hardware],
        (handles, boxes): (&mut [Handle], &mut [BBox]),
        backend: &mut impl GeometryBackend,
    ) -> GeometryResult<()> {
        for h in hardware {
            if self.carries(h.members).is_none() {
                continue;
            }
            let a = h.members[0];
            // (One that could not be measured leaves the whole order undecided.)
            for (solid, bounds) in h.pieces.iter().filter_map(|p| p.solid) {
                handles[a] = backend.compound(&[handles[a], solid])?;
                boxes[a] = box_union(&[boxes[a], bounds], &[0, 1]);
            }
        }
        Ok(())
    }

    /// The part `m` is, or goes along with; `None`: it stands, or it is no member.
    pub(super) fn part(&self, m: usize) -> Option<usize> {
        match self.of.get(m)? {
            Some(owner) => Some(*owner),
            None => (!self.stands(m)).then_some(m),
        }
    }

    /// The parts the hardware between `members` joins. None: nobody puts it in. (Between two that
    /// are bought and go together it is a piece of them.)
    pub(super) fn joins(&self, members: [usize; 2]) -> Vec<usize> {
        let bought = |m: &usize| self.goes_along(*m) || self.stands(*m);
        let [a, b] = members.map(|m| self.part(m));
        if a == b && members.iter().all(bought) {
            return Vec::new();
        }
        let mut parts: Vec<usize> = [a, b].into_iter().flatten().collect();
        parts.dedup();
        parts
    }

    /// Whether member `m` is of the place the machine stands in.
    pub(super) fn stands(&self, m: usize) -> bool {
        self.stands.get(m).copied().unwrap_or(false)
    }

    /// The body `x` is of the place too: a solid of one of its members.
    pub(super) fn stands_too(&mut self, x: usize) {
        self.stands.resize(self.stands.len().max(x), false);
        self.stands.push(true);
    }

    /// Whether `x` goes along with a part, and has no step of its own.
    pub(super) fn goes_along(&self, x: usize) -> bool {
        self.of.get(x).is_some_and(Option::is_some)
    }

    /// Whether `x` goes in by itself. (The ground part is one of these.)
    pub(super) fn has_a_step(&self, x: usize) -> bool {
        !self.goes_along(x) && !self.stands(x)
    }

    /// The parts, but for the ground, with a printed screw into the place the machine stands in, or a
    /// nut on a thread of that.
    pub(super) fn turned_into_the_place(&self) -> BTreeSet<usize> {
        let ends = self.turning.iter().filter_map(|&[turns, mate]| {
            let own = match (self.stands(turns), self.stands(mate)) {
                (false, true) => turns,
                (true, false) => mate,
                _ => return None,
            };
            self.part(own).filter(|&m| m != 0)
        });
        ends.collect()
    }

    /// The bodies that go along with `x`, whether they are in or not.
    pub(super) fn on(&self, x: usize) -> &[usize] {
        self.on.get(x).map_or(&[], Vec::as_slice)
    }

    /// What is aboard a part in the state `present`.
    pub(super) fn all_present(&self, present: &[bool]) -> Vec<usize> {
        let aboard = (0..self.of.len()).filter(|&m| self.goes_along(m));
        aboard.filter(|&m| present[m]).collect()
    }

    /// Whether anything is aboard a part.
    pub(super) fn any(&self) -> bool {
        self.of.iter().any(Option::is_some)
    }

    /// Whether some of it is of several bodies that go along together.
    pub(super) fn of_several_bodies(&self, design: &Design, graph: &AssemblyGraph) -> bool {
        let aboard = self.clusters(design, graph);
        let own = (0..self.on.len()).any(|m| {
            let part = &graph.parts[m];
            m != 0 && design.is_environment(part.shape) && !self.on[m].is_empty()
        });
        own || aboard.iter().any(|c| c.len() > 1)
    }

    /// Take the bodies of a cluster for a part like the others: the one nearest to the ground, and
    /// the others go along with that. Or, with `each`, every one of them. Which ones have a step then.
    pub(super) fn set_apart(&mut self, cluster: &[usize], each: bool) -> Vec<usize> {
        let Some(first) = self.nearest(cluster.iter().copied()) else {
            return Vec::new();
        };
        for &m in cluster {
            if let Some(owner) = self.of[m].take() {
                self.on[owner].retain(|&k| k != m);
            }
            if m != first && !each {
                self.of[m] = Some(first);
                self.on[first].push(m);
            }
        }
        match each {
            true => cluster.to_vec(),
            false => vec![first],
        }
    }

    /// Every bought part with a step of its own, or, with `each`, every body of them.
    fn all_apart(mut self, design: &Design, graph: &AssemblyGraph, each: bool) -> Aboard {
        for cluster in self.clusters(design, graph) {
            self.set_apart(&cluster, each);
        }
        if each {
            // (What was a part like the others from the start, with what is fixed to it.)
            for cluster in self.clusters(design, graph) {
                self.set_apart(&cluster, each);
            }
        }
        self
    }

    /// Which members stay in one place to each other (`clusters`: a number for each), with what is
    /// aboard: that stays on its part, whatever holds it there.
    pub(super) fn with_what_is_on_them(&self, mut clusters: Vec<usize>) -> Vec<usize> {
        for m in 0..clusters.len() {
            let Some(part) = self.of[m] else { continue };
            let (own, its) = (clusters[m], clusters[part]);
            let (keep, gone) = (own.min(its), own.max(its));
            clusters
                .iter_mut()
                .filter(|c| **c == gone)
                .for_each(|c| *c = keep);
        }
        clusters
    }

    /// Every member's box with what goes along with it.
    pub(super) fn reach(&self, boxes: &[BBox]) -> Vec<BBox> {
        let mut out = boxes.to_vec();
        for (m, on) in self.on.iter().enumerate().filter(|(_, on)| !on.is_empty()) {
            let all: Vec<usize> = std::iter::once(m).chain(on.iter().copied()).collect();
            out[m] = box_union(boxes, &all);
        }
        out
    }

    /// Whether something aboard would turn when `m` leaves the state `present`: `m` or its mate in
    /// a printed screw turns, and carries it.
    pub(super) fn turns(&self, m: usize, present: &[bool]) -> bool {
        self.turning.iter().any(|&[turns, mate]| {
            (m == turns && present[mate] || m == mate && present[turns])
                && self.on(turns).iter().any(|&r| present[r])
        })
    }
}

/// The bought parts that every way in was checked with, by the part they are on. `mounted`: what
/// has a step of its own in the order. (Not those that are merely `attach`ed: that may be the room a
/// plug needs, and nobody puts it there.)
pub(crate) fn on_the_parts(
    design: &Design,
    graph: &AssemblyGraph,
    mounted: &dyn Fn(usize) -> bool,
) -> Vec<Vec<usize>> {
    if !super::along_the_mates(design, graph) {
        // (Along `+Z` a bought part goes in like the others.)
        return vec![Vec::new(); graph.parts.len()];
    }
    let mut aboard = Aboard::read(design, graph);
    for cluster in aboard.clusters(design, graph) {
        if cluster.iter().any(|&m| mounted(m)) {
            aboard.set_apart(&cluster, false);
        }
    }
    let fastened = |k: usize| {
        let mut ties = graph.edges.iter().filter(|e| e.a == k || e.b == k);
        !mounted(k)
            && ties.any(|e| {
                let kind = design.connectors.get(e.connector).map(|c| c.kind);
                kind != Some(ConnectorKind::Attach) && stays_on(design, e)
            })
    };
    let each = aboard.on.iter_mut();
    each.for_each(|on| on.retain(|&k| fastened(k)));
    aboard.on
}

/// How many connectors every member is away from the ground (unjoined ones last).
fn depths(graph: &AssemblyGraph) -> Vec<usize> {
    let mut depth = vec![usize::MAX; graph.parts.len()];
    let mut next: Vec<usize> = (0..graph.parts.len().min(1)).collect();
    let mut at = 0;
    while !next.is_empty() {
        for m in std::mem::take(&mut next) {
            if depth[m] != usize::MAX {
                continue;
            }
            depth[m] = at;
            let edges = graph.edges.iter().filter(|e| e.a == m || e.b == m);
            next.extend(edges.map(|e| if e.a == m { e.b } else { e.a }));
        }
        at += 1;
    }
    depth
}

/// The verdict `order` of a machine that does not go together, with a word on the bought parts that
/// keep it from that and that it may stand in though the design does not say so: `solve` says whether
/// there is an order for a design that names them. `in_the_way`: the members that go in in no order, and
/// those that keep them out.
pub(super) fn in_a_place(
    design: &Design,
    graph: &AssemblyGraph,
    (mut order, in_the_way): (InsertionOrder, &BTreeSet<usize>),
    mut solve: impl FnMut(&Design) -> InsertionOrder,
) -> InsertionOrder {
    if order.is_ordered() {
        return order;
    }
    let placed = |named: &[usize]| {
        let mut placed = design.clone();
        placed.places.extend(named.iter().map(|&m| {
            let shape = graph.parts[m].shape;
            crate::ir::Place {
                shape,
                members: vec![shape],
                span: crate::span::Span::new(0, 0),
            }
        }));
        placed
    };
    let mut named: Vec<usize> = Vec::new();
    let mut without: Option<InsertionOrder> = None;
    // (Every round names one more at least.)
    while without.as_ref().is_none_or(|w| !w.is_ordered()) {
        let stuck = without.as_ref().map_or(&order.blocked, |w| &w.blocked);
        let more = Aboard::read(&placed(&named), graph).maybe_the_place(design, graph, stuck);
        if more.is_empty() {
            break;
        }
        named.extend(more);
        without = Some(solve(&placed(&named)));
    }
    // (Nothing says which of all that stands about a chain is in its way.)
    if !design.rides.is_empty() && without.as_ref().is_some_and(InsertionOrder::is_ordered) {
        for m in named.clone() {
            let others: Vec<usize> = named.iter().copied().filter(|&k| k != m).collect();
            if !others.is_empty() && solve(&placed(&others)).is_ordered() {
                named = others;
            }
        }
    }
    let there_is = match without {
        // (The search that lowers the parts one by one does not try every order.)
        Some(w) if w.is_ordered() && !super::along_the_mates(design, graph) => "there is an order",
        Some(w) if w.is_ordered() => "there is an order only",
        Some(w) if !w.is_stuck() && order.is_stuck() => "that is not proven",
        // It does not go together for another reason. What gets in in no order for the sake of a bought
        // part is said all the same.
        _ => {
            let maybe = Aboard::read(design, graph).maybe_the_place;
            let bought = in_the_way.iter().copied().filter(|m| maybe.contains(m));
            let bought: Vec<usize> = bought.collect();
            if !bought.is_empty() {
                let (all, calls) = named_places(design, graph, &bought);
                order.note(format!("if the machine stands in {all}, write {calls}"));
            }
            return order;
        }
    };
    named.sort_unstable();
    let (all, calls) = named_places(design, graph, &named);
    let (counts, one) = match named[..] {
        [_] => ("counts as a part", "it"),
        _ => ("count as parts", "one of them"),
    };
    // (They keep nothing else out: that they do not go in themselves may be for want of trying.)
    let alone = order.blocked.iter().all(|m| named.contains(m));
    let alone = match alone && !order.blocked.is_empty() {
        true => "for which no way in was found and ",
        false => "",
    };
    order.note(format!(
        "{there_is} without {all}, {alone}which {counts} of the machine: if the machine stands in {one}, write {calls}"
    ));
    order
}

/// The members `named` in words, and how a design names them as the place.
fn named_places(design: &Design, graph: &AssemblyGraph, named: &[usize]) -> (String, String) {
    let names = crate::assembly::member_display_names(design, graph);
    let words = |&m: &usize| crate::assembly::member_in_words(&names, m);
    let all: Vec<String> = named.iter().map(words).collect();
    let mut calls: Vec<String> = named.iter().map(|&m| place_call(&names[m])).collect();
    calls.dedup();
    (crate::mounting::and_list(&all), calls.join(" "))
}

impl InsertionOrder {
    /// This order with a word on the place the machine stands in: what goes in there.
    pub(super) fn outside_the_place(mut self, design: &Design, graph: &AssemblyGraph) -> Self {
        let members = 0..graph.parts.len();
        let place: Vec<usize> = members
            .filter(|&m| design.is_place(graph.parts[m].shape))
            .collect();
        if self.is_ordered() && !place.is_empty() {
            let names = crate::assembly::member_display_names(design, graph);
            let last = match self.in_place.is_some_and(|p| p.some_last) {
                true => super::place::that_come_last(design, graph),
                false => Vec::new(),
            };
            let named = |all: &[usize]| {
                let all: Vec<String> = all.iter().map(|&m| format!("`{}`", names[m])).collect();
                crate::mounting::and_list(&all)
            };
            self.detail.push_str(&format!(
                "; the machine is put together outside {}, where it stands in the end (`place`), and how \
                 it gets in there is not searched",
                named(&place)
            ));
            let there = self.in_place.map_or(&[][..], |p| &self.order[p.members..]);
            let there: Vec<String> = there
                .iter()
                .map(|&m| crate::assembly::member_in_words(&names, m))
                .collect();
            if !there.is_empty() {
                self.detail.push_str(&format!(
                    "; it stands there when {} {} in, past all of that",
                    crate::mounting::and_list(&there),
                    if there.len() == 1 { "goes" } else { "go" }
                ));
            }
            if !self.there_first.is_empty() {
                let first = self.there_first.iter();
                let first: Vec<String> = first
                    .map(|&m| crate::assembly::member_in_words(&names, m))
                    .collect();
                self.detail.push_str(&format!(
                    "; before that {} {} there: the machine is set into its place over it",
                    crate::mounting::and_list(&first),
                    if first.len() == 1 { "lies" } else { "lie" }
                ));
            }
            if !last.is_empty() {
                self.detail.push_str(&format!(
                    "; the machine is set into {} last, with all the rest",
                    named(&last)
                ));
            }
        }
        self
    }
}

/// How a design names the member `name` as the place, as far as that is a name in the source.
pub(super) fn place_call(name: &str) -> String {
    let own = name.rsplit('/').next().unwrap_or(name);
    let word = |c: char| c == '_' || c.is_ascii_alphanumeric();
    match own.chars().all(word) && !own.starts_with(|c: char| c.is_ascii_digit()) {
        true => format!("`place({own});`"),
        false => "`place(…);`".to_string(),
    }
}

impl LocatedGeom<'_> {
    /// What goes along when `x` leaves the state `present`.
    pub(super) fn along(&self, x: usize, present: &[bool]) -> Vec<usize> {
        let on = self.aboard.on(x).iter().copied();
        on.filter(|&r| present[r]).collect()
    }

    /// The state `present` without what goes along with `x`: what `x` has to pass.
    pub(super) fn to_pass(&self, x: usize, present: &[bool]) -> Vec<bool> {
        let mut out = present.to_vec();
        for &r in self.aboard.on(x) {
            out[r] = false;
        }
        out
    }

    /// The state `present` once `x` has left it, with what goes along.
    pub(super) fn without(&self, x: usize, present: &[bool]) -> Vec<bool> {
        let mut out = self.to_pass(x, present);
        out[x] = false;
        out
    }

    /// The two parts that connector edge `e` fastens into one unit in the state `present`: its
    /// members, or what those go along with.
    pub(super) fn fastened(&self, e: &AssemblyEdge, present: &[bool]) -> Option<[usize; 2]> {
        let kind = self.design.connectors.get(e.connector)?.kind;
        // (Nothing is one unit with the place the machine stands in.)
        let stands = self.aboard.stands(e.a) || self.aboard.stands(e.b);
        let fastens = !stands && (kind == ConnectorKind::Attach || super::binds(kind));
        let there = present[e.a] && present[e.b] && self.joined(e, present);
        let [a, b] = [e.a, e.b].map(|m| self.aboard.part(m).unwrap_or(m));
        (fastens && there && a != b).then_some([a, b])
    }

    /// The parts fastened to `m` in the state `present` ([`Self::fastened`]).
    pub(super) fn fastened_to(&self, m: usize, present: &[bool]) -> Vec<usize> {
        let edges = self.graph.edges.iter();
        let pairs = edges.filter_map(|e| self.fastened(e, present));
        pairs
            .filter_map(|[a, b]| match (a == m, b == m) {
                (true, _) => Some(b),
                (_, true) => Some(a),
                _ => None,
            })
            .collect()
    }

    /// The part that member `c` is mounted onto: the other end of its edge towards the ground
    /// (`parents`), or what that goes along with.
    pub(super) fn leans_on(&self, parents: &[Option<usize>], c: usize) -> Option<usize> {
        let e = self.graph.edges.get((*parents.get(c)?)?)?;
        let onto = self.aboard.part(if e.a == c { e.b } else { e.a })?;
        (onto != c).then_some(onto)
    }

    /// Whether one of `steps` is mounted onto `m`.
    pub(super) fn has_dependents(
        &self,
        parents: &[Option<usize>],
        steps: &[usize],
        m: usize,
    ) -> bool {
        steps.iter().any(|&c| self.leans_on(parents, c) == Some(m))
    }

    /// `members` with everything that is aboard them.
    pub(super) fn with_load(&self, members: &[usize]) -> Vec<usize> {
        let load = members.iter().flat_map(|&m| self.aboard.on(m));
        members.iter().chain(load).copied().collect()
    }

    /// The members in the state `present` that have a step of their own: not the ground, nor the place
    /// the machine stands in.
    pub(super) fn steps(&self, present: &[bool]) -> Vec<usize> {
        let members = 1..self.graph.parts.len();
        let steps = members.filter(|&m| present[m] && self.aboard.has_a_step(m));
        steps.collect()
    }

    /// Whether `m` is a bought part with a step of its own. Those are tried first, so that they go
    /// on as late as they can: the machine is put together before it is set on its plate.
    pub(super) fn bought(&self, m: usize) -> bool {
        let part = self.graph.parts.get(m);
        let own = !self.aboard.goes_along(m) && !self.aboard.stands(m);
        own && part.is_some_and(|p| self.design.is_environment(p.shape))
    }

    /// How `r` moves along with `lead`: straight, after the turn into its seat `lead` makes.
    pub(super) fn mover_along(
        &self,
        backend: &mut impl GeometryBackend,
        r: usize,
        lead: usize,
    ) -> super::Mover {
        let mut mv = super::Mover {
            moving: self.handles[r],
            bbox: self.sboxes[r],
            taint: false,
            twist: None,
            carved_partner: None,
        };
        if let super::JointMotion::Keyed { axis, loc, angle } = &self.motions[lead] {
            self.turn(backend, &mut mv, r, (*axis, *loc, *angle));
        }
        mv
    }

    /// The verdict of what goes along with `m` on its way `k` out of the state `present`, each
    /// body judged past every other one there as a part of its own is. `memo`: the pair verdicts of
    /// that slot; the rows of what is aboard are about the ways of its part.
    pub(super) fn status_of_the_load(
        &self,
        backend: &mut impl GeometryBackend,
        memo: &mut PairMemo,
        (m, k): (usize, usize),
        present: &[bool],
    ) -> Status {
        let load = self.along(m, present);
        if load.is_empty() {
            return Status::Pass;
        }
        let there = self.without(m, present);
        let mut status = Status::Pass;
        for r in load {
            let mv = self.mover_along(backend, r, m);
            let taint = if mv.taint {
                Status::Indeterminate
            } else {
                Status::Pass
            };
            let row = self.row_verdict(backend, memo, r, &there, taint, &|o| {
                self.specs_along(&mv, r, (m, k), o)
            });
            status = worst(status, row);
            if status == Status::Fail {
                break;
            }
        }
        status
    }

    /// [`Self::status_of_the_load`] of the exhaustive reference search: every sample by the kernel.
    pub(super) fn status_of_the_load_exhaustive(
        &self,
        backend: &mut impl GeometryBackend,
        (m, k): (usize, usize),
        present: &[bool],
    ) -> Status {
        let there = self.without(m, present);
        let mut status = Status::Pass;
        for r in self.along(m, present) {
            let mv = self.mover_along(backend, r, m);
            if mv.taint {
                status = worst(status, Status::Indeterminate);
            }
            for o in (0..there.len()).filter(|&o| there[o]) {
                let pair = self.specs_along(&mv, r, (m, k), o);
                let turn = pair.twist.map_or(Status::Pass, |t| t.status(backend));
                status = worst(status, turn);
                status = worst(status, self.every_sample(backend, &pair.sweeps));
                if status == Status::Fail {
                    return status;
                }
            }
        }
        status
    }

    /// The worst of the `sweeps`, each at every sample by the kernel, up to the first collision.
    pub(super) fn every_sample(
        &self,
        backend: &mut impl GeometryBackend,
        sweeps: &[SweepSpec],
    ) -> Status {
        let mut status = Status::Pass;
        for spec in sweeps {
            let swept = match spec.from.build(backend) {
                Ok(moving) => super::sweep_overlap_status(
                    backend,
                    moving,
                    spec.axis,
                    spec.travel,
                    spec.samples,
                    &[(spec.stat, spec.shares)],
                    false,
                ),
                Err(()) => Status::Indeterminate,
            };
            status = worst(status, swept);
            if status == Status::Fail {
                break;
            }
        }
        status
    }

    /// The state `left` of parts alone with what is aboard those that are in.
    pub(super) fn loaded(&self, left: &[bool]) -> Vec<bool> {
        let mut out = left.to_vec();
        for m in (0..self.graph.parts.len()).filter(|&m| left[m]) {
            for &r in self.aboard.on(m) {
                out[r] = true;
            }
        }
        out
    }
}

impl LocatedGeom<'_> {
    /// Read off the measured hardware which of it is a piece of two bought bodies.
    pub(super) fn reload_hardware(&mut self) {
        let members = |i: &Option<super::hardware::Item>| i.as_ref().map(|i| i.members);
        let hardware = self.items.iter().map(members).collect();
        self.reload(|aboard| aboard.hardware = hardware);
    }

    /// Change what is aboard, and bring up to date what depends on that: which hardware is a piece of
    /// two bought bodies and which is put in, and the ways of every part whose load is another one now
    /// (how far it has to go to be past everything with all that goes along, and how far out of its
    /// seat before it turns aside). The bodies whose ways, or whose part's ways, are others now.
    pub(super) fn reload(&mut self, change: impl FnOnce(&mut Aboard)) -> Vec<usize> {
        let (of, reach) = (self.aboard.of.clone(), self.aboard.reach(&self.boxes));
        change(&mut self.aboard);
        self.aboard.load_hardware();
        for item in self.items.iter_mut().flatten() {
            item.bind(&self.aboard);
        }
        let now = self.aboard.reach(&self.boxes);
        let other: Vec<bool> = (0..now.len()).map(|m| now[m] != reach[m]).collect();
        for m in (0..now.len()).filter(|&m| other[m]) {
            self.lead_past_everything(m, &now[m], Some(&reach[m]));
        }
        let stale = |&x: &usize| {
            let lead = self.aboard.part(x).unwrap_or(x);
            self.aboard.of.get(x) != of.get(x) || other[x] || other[lead]
        };
        (0..now.len()).filter(stale).collect()
    }

    /// How far each way of `m`, which reaches as far as `reach` with what goes along, has to lead to
    /// be past everything, as it all stands now; and how far its first leg, where that went by how far
    /// it `reached` before. (A lock collar's slide is what it is, and so is where a part was found to
    /// turn aside, [`super::aside`].)
    pub(super) fn lead_past_everything(&mut self, m: usize, reach: &BBox, reached: Option<&BBox>) {
        if self.slid.get(m).copied().unwrap_or(false) {
            return;
        }
        for c in &mut self.cands[m] {
            if let (Some((axis, length)), Some(reached)) = (c.pre.as_mut(), reached) {
                if *length == super::first_leg_length(reached, *axis) {
                    *length = super::first_leg_length(reach, *axis);
                }
            }
            let from = match c.pre {
                Some((axis, length)) => shifted_box(reach, axis, length),
                None => *reach,
            };
            c.retraction = retraction_along(&self.boxes, &from, c.axis);
        }
    }

    /// Take the bodies `cluster`, which are aboard, for parts like the others ([`Aboard::set_apart`]):
    /// which have a step of their own now.
    fn set_apart(&mut self, judge: &mut Judge, cluster: &[usize], each: bool) -> Vec<usize> {
        let mut steps = Vec::new();
        let stale = self.reload(|aboard| steps = aboard.set_apart(cluster, each));
        judge.forget(&stale);
        steps
    }
}

/// What was on a part and has a step of its own now: `(the part, those bodies)`.
type SetApart = (usize, Vec<usize>);

/// `steps` were on `part` when the `maneuvers` moved it, and moved along.
fn were_moved_along(maneuvers: &mut [Maneuver], (part, steps): &SetApart) {
    for mv in maneuvers.iter_mut().filter(|mv| mv.members.contains(part)) {
        mv.members.extend(steps);
    }
}

/// Take every bought part in the state `present` for a part like the others: which ones have a step
/// of their own now. First each with what is fixed to it, then, asked again, every body of it.
/// `maneuvers`: those made so far.
pub(super) fn set_all_apart(
    geom: &mut LocatedGeom<'_>,
    judge: &mut Judge,
    present: &[bool],
    maneuvers: &mut [Maneuver],
) -> Vec<usize> {
    let clusters = geom.aboard.clusters(geom.design, geom.graph).into_iter();
    let clusters: Vec<Vec<usize>> = clusters.filter(|c| present[c[0]]).collect();
    let mut all = Vec::new();
    for cluster in clusters {
        let Some(part) = geom.aboard.part(cluster[0]) else {
            continue;
        };
        let rest_of_one = geom.bought(part);
        let apart = (part, geom.set_apart(judge, &cluster, rest_of_one));
        were_moved_along(maneuvers, &apart);
        all.extend(apart.1);
    }
    all
}

/// Nothing leaves the state `present`, in which the member `stays` does whatever happens. Where that
/// is for a bought part that goes along with its part, and either of the two could leave without the
/// other, it is a part like the others from here on, whole or in its bodies: which ones.
/// `maneuvers`: those made so far.
pub(super) fn set_apart_where_it_helps(
    geom: &mut LocatedGeom<'_>,
    judge: &mut Judge,
    backend: &mut impl GeometryBackend,
    (stays, present): (usize, &[bool]),
    maneuvers: &mut [Maneuver],
) -> Vec<usize> {
    for cluster in geom.aboard.clusters(geom.design, geom.graph) {
        let part = geom.aboard.part(cluster[0]);
        let Some(part) = part.filter(|_| present[cluster[0]]) else {
            continue;
        };
        for each in [false, true] {
            if each && cluster.len() == 1 {
                continue;
            }
            let before = (geom.aboard.clone(), geom.items.clone(), geom.cands.clone());
            let apart = (part, geom.set_apart(judge, &cluster, each));
            if frees(geom, judge, backend, (stays, present), &apart) {
                were_moved_along(maneuvers, &apart);
                return apart.1;
            }
            // (What was asked meanwhile is about other ways.)
            let stale = geom.reload(|aboard| *aboard = before.0);
            (geom.items, geom.cands) = (before.1, before.2);
            judge.forget(&stale);
        }
    }
    Vec::new()
}

/// Whether the part gets out from under the bought bodies that were on it, or something gets out once
/// those of them are off that can leave.
fn frees(
    geom: &LocatedGeom<'_>,
    judge: &mut Judge,
    backend: &mut impl GeometryBackend,
    (stays, present): (usize, &[bool]),
    (part, bought): &SetApart,
) -> bool {
    let mut out = |m: usize, state: &[bool]| {
        let leave = judge.leave(geom, backend, m, state);
        (leave.status == Status::Pass).then(|| geom.without(m, &leave.left))
    };
    if *part != stays && out(*part, present).is_some() {
        return true;
    }
    let mut left = present.to_vec();
    let mut waiting = bought.clone();
    while let Some((at, now)) =
        (waiting.iter().enumerate()).find_map(|(i, &m)| Some((i, out(m, &left)?)))
    {
        waiting.remove(at);
        left = now;
    }
    let others = geom.steps(&left).into_iter();
    let mut others = others.filter(|m| *m != stays && !waiting.contains(m));
    waiting.len() < bought.len() && others.any(|m| out(m, &left).is_some())
}

#[cfg(test)]
mod tests {
    use super::*;

    /// The servo is member 3, 1 an arm that stands on the `base` by itself, 2 a horn, 4 the `field` if
    /// the `joins` make one.
    fn machine(base: &str, joins: &str) -> (Design, AssemblyGraph) {
        let field = if joins.contains("let field") {
            ", field"
        } else {
            ""
        };
        let src = format!(
            "struct S {{ d: Length }}
             fn main() {{
                 process fdm;
                 let m = cylinder(3mm, 1mm, datum_z());
                 let base = {base}(box(40mm, 40mm, 4mm));
                 let arm = move(box(10mm, 10mm, 20mm), 0mm, 0mm, 4mm);
                 let horn = move(box(4mm, 4mm, 4mm), 20mm, 20mm, 14mm);
                 let servo = reference(move(box(10mm, 10mm, 10mm), 20mm, 20mm, 4mm));
                 provide(base.s, S {{ d: 3mm }}, m);
                 provide(arm.s, S {{ d: 3mm }}, m);
                 provide(horn.s, S {{ d: 3mm }}, m);
                 provide(servo.s, S {{ d: 3mm }}, m);
                 glue(provide(base.arm, S {{ d: 3mm }}, m), provide(arm.base, S {{ d: 3mm }}, m));
                 {joins}
                 emit assembly(base, arm, horn, servo{field});
             }}"
        );
        let compiled = crate::pipeline::compile(&src);
        assert!(compiled.accepted(), "{:?}", compiled.diagnostics);
        let design = compiled.design.expect("a design");
        let graph = crate::assembly::build_graph(&design);
        (design, graph)
    }

    /// Which part the servo goes along with, itself where it has a step of its own: `None` where it
    /// is left out.
    fn servo_is_on(base: &str, joins: &str) -> Option<usize> {
        let (design, graph) = machine(base, joins);
        let aboard = Aboard::read(&design, &graph);
        assert_eq!(aboard.stands(3), aboard.part(3).is_none());
        aboard.part(3)
    }

    // Value: protects=every bought part counts in the insertion order, and with which part it goes: fixed to
    // one or nested in it, it is on it, whatever else is fixed to it alone, and on a bought ground part as on
    // an own one; between two that hold without it, or fixed to none, it is a part of its own; only what a
    // `place(…)` names is left out; fails_when=a servo that is attached to the base, or that the base goes
    // through, is taken for the field (#189: parts go through it); why_new=the rule was new; seam=Aboard::read,
    // no kernel
    #[test]
    fn a_bought_part_is_on_the_part_it_is_fixed_to() {
        let on = [
            ("glue(base.s, servo.s);", 0),
            ("bolt(base.s, servo.s, cap_screw(M3, 8));", 0),
            ("attach(arm.s, servo.s);", 1),
            ("bolt(servo.s, arm.s, cap_screw(M3, 8));", 1),
            ("glue(arm.s, servo.s); glue(servo.s, horn.s);", 1),
            ("glue(base.s, servo.s); glue(arm.s, servo.s);", 3),
            ("attach(base.s, servo.s);", 0),
            ("attach(base.s, servo.s); glue(arm.s, servo.s);", 3),
            ("bolt(servo.s, base.s, cap_screw(M3, 8));", 0),
            // (Whichever of the two has the pocket.)
            ("nest(arm.s, servo.s);", 1),
            ("nest(servo.s, arm.s);", 1),
            ("nest(servo.s, base.s);", 0),
            // (Whichever of the two is the panel.)
            ("panel_mount(servo.s, base.s);", 0),
            ("panel_mount(base.s, servo.s);", 0),
            // (A bought tray with a horn in it is on no part.)
            ("nest(servo.s, horn.s);", 3),
            ("nest(servo.s, horn.s); glue(arm.s, servo.s);", 1),
            ("rest(arm.s, servo.s);", 3),
            ("rest(arm.s, servo.s); nest(servo.s, horn.s);", 3),
            ("", 3),
        ];
        for (joins, wanted) in on {
            for base in ["", "reference"] {
                let what = format!("{joins}, base: {base}");
                assert_eq!(servo_is_on(base, joins), Some(wanted), "{what}");
                let placed = format!("{joins} place(servo);");
                assert_eq!(servo_is_on(base, &placed), None, "{what}, the place");
            }
        }
    }

    // Value: protects=what is fixed to the place alone is on the ground part, whose seat in the place is
    // known; fails_when=it is left out with the place though no `place(…)` names it; why_new=only the place
    // itself is exempt; seam=Aboard::read, no kernel
    #[test]
    fn what_is_fixed_to_the_place_alone_counts_like_on_the_ground_part() {
        let field = "let field = reference(move(box(90mm, 90mm, 2mm), 0mm, 0mm, -2mm));
                     provide(field.s, S { d: 3mm }, m);
                     attach(base.s, field.s);
                     attach(field.s, servo.s);
                     place(field);";
        let (design, graph) = machine("", field);
        let read = Aboard::read(&design, &graph);
        assert!(read.stands(4) && !read.stands(3));
        assert_eq!(read.part(3), Some(0));
        assert_eq!(read.maybe_the_place(&design, &graph, &[]), [3]);
    }

    // Value: protects=which bought parts are named where a machine does not go together, as what it may stand
    // in: the ground part is attached to them, goes through them, is screwed to them or sits in them, or
    // nothing fixes them; never one that is fixed ON a part, and none once the design has named it;
    // fails_when=the message tells the author to write `place(…)` for a servo on a sled; why_new=nothing in a
    // design but `place` tells the two apart; seam=Aboard::read, no kernel; no_claim=the verdict
    // (bought_parts.rs)
    #[test]
    fn what_the_machine_may_stand_in_is_named() {
        let maybe = |base: &str, joins: &str| {
            let (design, graph) = machine(base, joins);
            let read = Aboard::read(&design, &graph);
            read.maybe_the_place(&design, &graph, &[1, 3])
        };
        for (joins, wanted) in [
            ("attach(base.s, servo.s);", true),
            ("panel_mount(servo.s, base.s);", true),
            ("bolt(servo.s, base.s, cap_screw(M3, 8));", true),
            ("nest(servo.s, base.s);", true),
            ("rest(base.s, servo.s);", true),
            ("glue(base.s, servo.s); glue(arm.s, servo.s);", true),
            ("panel_mount(base.s, servo.s);", false),
            ("bolt(base.s, servo.s, cap_screw(M3, 8));", false),
            ("glue(base.s, servo.s);", false),
            ("attach(arm.s, servo.s);", false),
            ("attach(base.s, servo.s); place(servo);", false),
            // (A pump on a rail of the machine is a part of it; the machine may slide on a bought one.)
            ("rail(base.s, servo.s, 0mm, 1mm);", false),
            ("rail(arm.s, servo.s, 0mm, 1mm);", false),
            ("rail(servo.s, base.s, 0mm, 1mm);", true),
        ] {
            let all: &[usize] = if wanted { &[3] } else { &[] };
            assert_eq!(maybe("", joins), all, "{joins}");
        }
    }
}
