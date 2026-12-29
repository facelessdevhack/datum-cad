//! The PLACE the machine stands in (`place(…)`): how the machine as a whole gets into it is not
//! searched. A bolt or a panel nut into it, and a printed screw turned into it, go in when the machine
//! stands there. So, taking the machine apart, the place is `present` as long as one of those is in:
//! what leaves before them has all of it in its way, and goes in after them.
//!
//! First they are taken out with everything on. Where something is in their way that leaves first, and
//! as little else as that needs ([`next`]).

use super::dismantle::{called, cannot_leave, Dismantling};
use super::{Judge, LocatedGeom, StuckHardware};
use crate::assembly::AssemblyGraph;
use crate::discharge::Status;
use crate::geom::GeometryBackend;
use crate::ir::{ConnectorKind, Design};

/// What to do next with a machine that stands in its place.
#[derive(Debug, PartialEq)]
pub(super) enum Next {
    /// Nothing holds to the place any more.
    Leave,
    /// Take this hardware out along this way of its.
    Hardware(usize, usize),
    /// Take this member out.
    Member(usize),
    /// Nothing that would help gets out along its ways.
    Stuck,
}

impl LocatedGeom<'_> {
    /// Whether `x` is a member of the place, or hardware between two of those.
    pub(super) fn is_of_the_place(&self, x: usize) -> bool {
        match self.item(x) {
            Some(item) => item.members.iter().all(|&m| self.aboard.stands(m)),
            None => self.aboard.stands(x),
        }
    }

    /// Whether one of the `movers` is of the place. No way, of whatever kind, moves one.
    pub(super) fn moves_the_place(&self, movers: impl IntoIterator<Item = usize>) -> bool {
        movers.into_iter().any(|m| self.aboard.stands(m))
    }

    /// The bodies of the place, but for what comes last ([`that_come_last`]).
    pub(super) fn the_place(&self) -> impl Iterator<Item = usize> + '_ {
        (0..self.handles.len()).filter(|&x| self.is_of_the_place(x) && !self.comes_last(x))
    }

    /// Whether `x` is of a place that the machine is set into when all of it is together.
    fn comes_last(&self, x: usize) -> bool {
        match self.item(x) {
            Some(item) => item.members.iter().any(|m| self.out.last.contains(m)),
            None => self.out.last.contains(&x),
        }
    }

    /// The whole machine in its place, but for what comes last: every member, and the hardware that joins a
    /// mounted one.
    pub(super) fn everything(&self) -> Vec<bool> {
        let members = self.graph.parts.len();
        let is_in = |x: usize| x < members || self.is_in(x) || self.is_of_the_place(x);
        let all = (0..self.handles.len()).map(|x| is_in(x) && !self.comes_last(x));
        all.collect()
    }

    /// What is `present` and goes in when the machine stands in its place, the last one first.
    pub(super) fn for_the_place(&self, present: &[bool]) -> Vec<usize> {
        let hardware = self.hardware();
        let hardware = hardware.filter(|&h| self.item(h).is_some_and(|i| i.into_the_place));
        let mut all: Vec<usize> = hardware.filter(|&h| present[h]).collect();
        all.sort_by_key(|&h| std::cmp::Reverse(self.rank(h)));
        let turned = self.aboard.turned_into_the_place().into_iter();
        all.extend(turned.filter(|&m| present[m]));
        all.extend(self.out.left.iter().filter(|&&x| present[x]));
        all
    }

    /// The state `present` without the place, and what lies in that before the machine does.
    pub(super) fn outside(&self, present: &[bool]) -> Vec<bool> {
        let mut out = present.to_vec();
        let first: Vec<usize> = self.out.first.iter().map(|(x, _)| *x).collect();
        let gone = self.the_place().chain(self.with_load(&first));
        gone.for_each(|p| out[p] = false);
        out
    }

    /// Whether `m` lies in the place as long as that is there: the machine is set into it over that.
    pub(super) fn lies_there_first(&self, m: usize) -> bool {
        self.out.first.iter().any(|(x, _)| *x == m)
    }
}

/// The members of the places that come last where something goes into another one from its far side
/// ([`super::far_side`]): the machine is put together in that, and set into these with it. They are joined to
/// nothing but the ground part, which only lies there, and nothing of the machine is kept in by them
/// (`is_needed`). (Bodies of the place that are joined to each other are one.) Nothing where all of them are like
/// that.
pub(super) fn that_come_last(
    design: &Design,
    graph: &AssemblyGraph,
    mut is_needed: impl FnMut(&[usize]) -> bool,
) -> Vec<usize> {
    let stands = |m: usize| design.is_place(graph.parts[m].shape);
    let lies = |e: &crate::assembly::AssemblyEdge| {
        use ConnectorKind::{Attach, Glued, Rest};
        let kind = design.connectors.get(e.connector).map(|c| c.kind);
        matches!(kind, Some(Attach | Glued | Rest { .. })) && [e.a, e.b].contains(&0)
    };
    let mut place: Vec<usize> = (0..graph.parts.len()).filter(|&m| stands(m)).collect();
    let mut bodies = Vec::new();
    while let Some(&m) = place.first() {
        let of_it = super::threading::joined(graph, &[m], &stands, &|_, _| true);
        let (body, others): (Vec<usize>, _) = place.into_iter().partition(|&o| of_it[o]);
        let mut edges = graph.edges.iter();
        let is_free = edges.all(|e| of_it[e.a] == of_it[e.b] || lies(e));
        bodies.push((body, is_free));
        place = others;
    }
    if bodies.len() > 1 {
        for (body, is_free) in &mut bodies {
            *is_free = *is_free && !is_needed(body);
        }
    }
    if bodies.iter().all(|(_, is_free)| *is_free) {
        return Vec::new();
    }
    let last = bodies.into_iter().filter(|(_, is_free)| *is_free);
    let mut last: Vec<usize> = last.flat_map(|(body, _)| body).collect();
    last.sort_unstable();
    last
}

/// The search in one state of a machine that stands in its place.
struct Ask<'a, 'g, B> {
    geom: &'a LocatedGeom<'g>,
    judge: &'a mut Judge,
    backend: &'a mut B,
    present: &'a [bool],
}

impl<B: GeometryBackend> Ask<'_, '_, B> {
    /// `x` taken out, if it has a way.
    fn out(&mut self, x: usize) -> Option<Next> {
        let (geom, present) = (self.geom, self.present);
        if geom.item(x).is_some() {
            let way = self.judge.first_clear(geom, self.backend, x, present)?;
            return Some(Next::Hardware(x, way));
        }
        let leave = self.judge.leave(geom, self.backend, x, present);
        (leave.status == Status::Pass).then_some(Next::Member(x))
    }

    /// Whether `o` is there as long as `x` is, whatever else leaves: the ground part, the place, and
    /// what a bolt joins.
    fn stays(&self, x: usize, o: usize) -> bool {
        let geom = self.geom;
        let part = geom.aboard.part(o).unwrap_or(o);
        let joins = |i: &super::hardware::Item| i.mounted.contains(&part);
        let there = geom.is_of_the_place(o) || geom.lies_there_first(part);
        part == 0 || there || geom.item(x).is_some_and(joins)
    }

    fn blocks(&mut self, way: (usize, usize), o: usize) -> bool {
        self.judge.past(self.geom, self.backend, way, o) != Status::Pass
    }

    /// Whether something of the state `there` that stays ([`Self::stays`]) is in the way `k` of `x`.
    fn is_closed(&mut self, (x, k): (usize, usize), there: &[bool]) -> bool {
        let mut stay = (0..there.len()).filter(|&o| o != x && there[o]);
        stay.any(|o| self.stays(x, o) && self.blocks((x, k), o))
    }

    /// What of the state `there` is in the way `k` of `x`, by the parts and hardware that would have
    /// to leave. `None`: something that stays.
    fn in_way(&mut self, (x, k): (usize, usize), there: &[bool]) -> Option<Vec<usize>> {
        if self.is_closed((x, k), there) {
            return None;
        }
        let part = |o: usize| self.geom.aboard.part(o).unwrap_or(o);
        let others = (0..there.len()).filter(|&o| o != x && there[o] && !self.stays(x, o));
        let others: Vec<usize> = others.collect();
        let found = others.into_iter().filter(|&o| self.blocks((x, k), o));
        let mut found: Vec<usize> = found.map(part).collect();
        found.sort_unstable();
        found.dedup();
        Some(found)
    }

    /// The state that `x` has to pass once its own hardware is out, and what of that hardware holds
    /// it and stays.
    fn without_its_hardware(&mut self, x: usize) -> (Vec<bool>, Vec<usize>) {
        let (geom, present) = (self.geom, self.present);
        if geom.item(x).is_some() {
            let there = geom.with_own_reference(x, present);
            return (there, Vec::new());
        }
        let left = self.judge.leave(geom, self.backend, x, present).left;
        let held = match geom.held(x, &left) {
            true => geom.fittings(x, &left),
            false => Vec::new(),
        };
        (geom.to_pass(x, &left), held)
    }

    /// What has to leave before `x`, on the way of its where that is least.
    fn keeps_in(&mut self, x: usize) -> Vec<usize> {
        let (there, held) = self.without_its_hardware(x);
        if !held.is_empty() {
            return held;
        }
        let ways = 0..self.geom.cands[x].len();
        let ways = ways.filter_map(|k| self.in_way((x, k), &there));
        ways.min_by_key(Vec::len).unwrap_or_default()
    }

    /// What is in the way of `x`, on the way of its where that is least.
    fn least_in_way(&mut self, x: usize) -> Vec<usize> {
        let (there, _) = self.without_its_hardware(x);
        let ways = (0..self.geom.cands[x].len()).map(|k| {
            let others = (0..there.len()).filter(|&o| o != x && there[o]);
            let others = others.filter(|&o| self.blocks((x, k), o));
            others.collect::<Vec<usize>>()
        });
        ways.min_by_key(Vec::len).unwrap_or_default()
    }

    /// Whether the printed screw `x` can only be in the place before the machine is, which is put over it:
    /// it has no way out, but where the place is.
    fn is_there_before(&mut self, x: usize) -> bool {
        let geom = self.geom;
        let there = geom.to_pass(x, self.present);
        let ways = 0..geom.cands[x].len();
        if geom.item(x).is_some() || ways.clone().any(|k| !self.is_closed((x, k), &there)) {
            return false;
        }
        // (Along its thread, farther in.)
        let part = |m: usize| geom.aboard.part(m) == Some(x);
        let cuts = geom.screw_cuts.iter();
        let deeper = cuts.filter_map(|c| match (part(c.screw), part(c.hole)) {
            (true, false) if geom.aboard.stands(c.hole) => Some(c.axis),
            (false, true) if geom.aboard.stands(c.screw) => Some(c.axis.map(|d| -d)),
            _ => None,
        });
        let deeper: Vec<[f64; 3]> = deeper.collect();
        let outside = geom.outside(&there);
        ways.into_iter().any(|k| {
            let first = geom.first_leg((x, k));
            let along = |d: &[f64; 3]| super::fastener_path::dot(*d, first) > 1.0 - 1e-9;
            deeper.iter().any(along) && !self.is_closed((x, k), &outside)
        })
    }

    /// What goes into the place and is still in.
    fn waiting(&mut self) -> Vec<usize> {
        let mut all = self.geom.for_the_place(self.present);
        all.retain(|&x| !self.is_there_before(x));
        all
    }

    /// `m`, or what is mounted onto it and can leave first.
    fn last_on(&mut self, parents: &[Option<usize>], m: usize) -> Next {
        let steps = self.geom.steps(self.present);
        let mut last = m;
        for _ in 0..steps.len() {
            let on_it = |&c: &usize| self.geom.leans_on(parents, c) == Some(last);
            let on_it: Vec<usize> = steps.iter().copied().filter(on_it).collect();
            match on_it.into_iter().find(|&c| self.out(c).is_some()) {
                Some(c) => last = c,
                None => break,
            }
        }
        Next::Member(last)
    }
}

/// The next step out of the state `present`, in which the machine stands in its place. `parents`: the
/// connector each member is mounted with.
pub(super) fn next(
    geom: &LocatedGeom<'_>,
    judge: &mut Judge,
    backend: &mut impl GeometryBackend,
    parents: &[Option<usize>],
    present: &[bool],
) -> Next {
    let mut ask = Ask {
        geom,
        judge,
        backend,
        present,
    };
    let mut asked = ask.waiting();
    if asked.is_empty() {
        return Next::Leave;
    }
    if let Some(out) = asked.iter().find_map(|&x| ask.out(x)) {
        return out;
    }
    let mut known = vec![false; present.len()];
    asked.iter().for_each(|&x| known[x] = true);
    let mut at = 0;
    while let Some(&x) = asked.get(at) {
        at += 1;
        for b in ask.keeps_in(x) {
            if std::mem::replace(&mut known[b], true) {
                continue;
            }
            match ask.out(b) {
                Some(Next::Member(m)) => return ask.last_on(parents, m),
                Some(out) => return out,
                None => asked.push(b),
            }
        }
    }
    Next::Stuck
}

/// What goes into the place and is still in the state `present`, the last one first.
pub(super) fn waiting(
    geom: &LocatedGeom<'_>,
    judge: &mut Judge,
    backend: &mut impl GeometryBackend,
    present: &[bool],
) -> Vec<usize> {
    let mut ask = Ask {
        geom,
        judge,
        backend,
        present,
    };
    ask.waiting()
}

/// The parts of the state `present` that go into the place or are in the way of something that does, then
/// those in the way of one of these, and so on.
pub(super) fn over(
    geom: &LocatedGeom<'_>,
    judge: &mut Judge,
    backend: &mut impl GeometryBackend,
    present: &[bool],
) -> Vec<usize> {
    let mut ask = Ask {
        geom,
        judge,
        backend,
        present,
    };
    let mut near = ask.waiting();
    let mut known = vec![false; present.len()];
    near.iter().for_each(|&x| known[x] = true);
    let mut at = 0;
    while let Some(&x) = near.get(at) {
        at += 1;
        for b in ask.keeps_in(x) {
            if !std::mem::replace(&mut known[b], true) {
                near.push(b);
            }
        }
    }
    near.retain(|&x| geom.item(x).is_none());
    near
}

/// Why the state `present`, in which the machine stands in its place and nothing gets out, is one: what
/// is in the way of something that goes into the place, and would have to go in after that.
pub(super) fn why_stuck(
    geom: &LocatedGeom<'_>,
    judge: &mut Judge,
    backend: &mut impl GeometryBackend,
    present: &[bool],
) -> Option<String> {
    let mut ask = Ask {
        geom,
        judge,
        backend,
        present,
    };
    let names = crate::assembly::member_display_names(geom.design, geom.graph);
    let who = |x: usize| called(geom, &names, x).1;
    let waiting = ask.waiting();
    let covered = waiting
        .iter()
        .find_map(|&x| Some((x, *ask.keeps_in(x).first()?)));
    let Some((x, over)) = covered else {
        // (What keeps a bolt out is said of that itself.)
        let x = waiting.into_iter().find(|&x| geom.item(x).is_none())?;
        let there = ask.least_in_way(x);
        let all: Vec<String> = there.iter().copied().map(who).collect();
        return Some(goes_in_there(&who(x), &all) + all_at_once(geom, &there));
    };
    let there = ask.least_in_way(over);
    let all: Vec<String> = there.iter().copied().map(who).collect();
    Some(would_go_in_after([who(over), who(x)], &all) + all_at_once(geom, &there))
}

/// A word on several places, where one of them is in the way.
fn all_at_once(geom: &LocatedGeom<'_>, in_the_way: &[usize]) -> &'static str {
    let several = geom.design.places.len() > 1 && geom.out.last.is_empty();
    match several && in_the_way.iter().any(|&o| geom.is_of_the_place(o)) {
        true => {
            "; all that the design names with `place` is there at once, and whether it goes in where the machine \
             is set into one after the other is not searched"
        }
        false => "",
    }
}

/// Why there is no order where the part `x` goes into the place, and what is `there` is in its way.
fn goes_in_there(x: &str, there: &[String]) -> String {
    format!(
        "{x} goes in when the machine stands in its place (`place`){}",
        in_its_way(there)
    )
}

fn in_its_way(there: &[String]) -> String {
    match there {
        [] => String::new(),
        [one] => format!(": {one} is in its way then"),
        more => format!(": {} are in its way then", crate::mounting::and_list(more)),
    }
}

/// Why there is no order where `over` is in the way of `x`, which goes into the place: what is `there`,
/// in the way of `over`, when that would have to go in.
pub(super) fn would_go_in_after([over, x]: [String; 2], there: &[String]) -> String {
    format!(
        "{over}, in the way of {x}, would have to go in after that, when the machine stands in its place \
         (`place`){}",
        in_its_way(there)
    )
}

/// What is said of bolts and nuts that do not go in, and of parts.
type Kept = (Vec<(Status, StuckHardware)>, Vec<(Status, String)>);

/// What goes into the place and stays in while the chain of a ride is, taken out of the `state` with the
/// place all the same: what is said of it. (A chain goes in last of all, outside of the place.)
pub(super) fn kept_in_by_the_chain(
    geom: &LocatedGeom<'_>,
    judge: &mut Judge,
    backend: &mut impl GeometryBackend,
    state: &mut Dismantling,
) -> Kept {
    let open =
        "when the chain is in, and whether that goes in where the machine stands (`place`) is \
                not searched";
    let present = state.present.clone();
    let names = crate::assembly::member_display_names(geom.design, geom.graph);
    let (mut hardware, mut parts) = (Vec::new(), Vec::new());
    for x in geom.for_the_place(&present) {
        let Some(item) = geom.item(x) else {
            let who = called(geom, &names, x).1;
            parts.push((
                Status::Indeterminate,
                format!("{who} is not shown to go in {open}"),
            ));
            continue;
        };
        state.present[x] = false;
        let found = cannot_leave(geom, judge, backend, x, &present);
        let (status, mut stuck) = found.unwrap_or_else(|| {
            let stuck = StuckHardware {
                connector: item.connector,
                kind: item.kind,
                blocker: None,
                why: format!("`{}` is not shown to go in", item.name),
            };
            (Status::Indeterminate, stuck)
        });
        // (Past what stays whatever leaves.)
        let stays = |o: usize| o == 0 || o == x || item.mounted.contains(&o);
        let bare: Vec<bool> = (0..present.len()).map(stays).collect();
        let hopeless =
            status == Status::Fail && judge.status(geom, backend, x, &bare) == Status::Fail;
        if !hopeless {
            stuck.why = format!("{} {open}", stuck.why);
        }
        let status = match hopeless {
            true => Status::Fail,
            false => Status::Indeterminate,
        };
        hardware.push((status, stuck));
    }
    state.leave_the_place(geom);
    (hardware, parts)
}
