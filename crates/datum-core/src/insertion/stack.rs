//! The bolts of an assembly WITHOUT located connectors, brought into the order of its parts.
//!
//! Such a bolt has no position, but a list of places it may be in ([`super::spots`]). At each of them it is
//! judged by its tool room and the way of its head and shank, past every other part that is in when it goes in,
//! and by its head, which is in the way of the parts that come down after it. An order counts when it holds
//! wherever the bolts are, and there is none when there is none wherever they are ([`judged`]).
//! It also has to be long enough to get to the lower one of its two parts ([`reach::Stacked`]).

mod judged;

use super::reach::{self, Reach};
use super::spots::seats::Rod;
use super::spots::{called, settle, told, too_few, Loose};
use super::{
    sweep_pair, worst, HardwareKind, HardwareStep, InsertionOrder, OrderOutcome, Shares,
    StuckHardware, Sweep, RETRACTION_MARGIN_MM,
};
use crate::accessibility::ToolRoom;
use crate::assembly::{AssemblyGraph, SolveResult};
use crate::assembly_collision::{member_box, PRESS_FIT_ALLOWANCE};
use crate::discharge::Status;
use crate::geom::{BBox, GeometryBackend, Handle};
use crate::ir::Design;
use crate::stacked_bolt::Spot;
use judged::{Asked, Judged, Table, Verdicts, View};

const UP: [f64; 3] = [0.0, 0.0, 1.0];

type Boxed = (Handle, Option<BBox>);

/// A member that is in the way of a bolt, of what of it, and at which places.
type Shut = (usize, &'static str, Vec<[f64; 2]>);

struct Bolt {
    connector: usize,
    kind: HardwareKind,
    name: String,
    members: [usize; 2],
    /// At each of its places. `Err`: why they are not known.
    bodies: Result<Vec<Bodies>, String>,
    reach: Reach,
    its: Loose,
}

/// What of a bolt other parts may be in the way of.
struct Bodies {
    tool: Boxed,
    head: Boxed,
    /// The way of its head, as long as the tool room is.
    way: Boxed,
    /// Its shank and its washer.
    rest: Vec<Boxed>,
}

/// How the bolts fit into an order of the members.
pub(super) enum Fitted {
    /// The members' order (the given one, unless a bolt asked for another) with the bolts.
    Order(Vec<usize>, Vec<HardwareStep>),
    /// Not at all: the verdict, the members still there, and the bolts that cannot go in.
    Stuck(Status, Vec<usize>, Vec<StuckHardware>),
    /// Some bolts are too short, or not shown to be long enough: what the search says of that.
    Short(Box<InsertionOrder>),
}

/// The bodies of one search: the members' solids, their boxes where the search gates on them.
pub(super) struct Stack<'a> {
    pub design: &'a Design,
    pub graph: &'a AssemblyGraph,
    pub solved: &'a SolveResult,
    pub handles: Vec<Option<Handle>>,
    pub gated: bool,
    pub sweep: Sweep,
}

impl Stack<'_> {
    fn bolts(&self, loose: &[Loose], backend: &mut impl GeometryBackend) -> Vec<Bolt> {
        let bolt = |its: &Loose| Bolt {
            connector: its.connector,
            kind: its.kind,
            name: its.name.clone(),
            members: its.members,
            bodies: match &its.open {
                Some(_) => Ok(Vec::new()),
                None => (its.spots.iter().enumerate())
                    .take(if its.clear { 1 } else { usize::MAX })
                    .map(|(k, spot)| self.bodies(backend, its, (*spot, its.rods.get(k))))
                    .collect(),
            },
            reach: its.reach.clone(),
            its: its.clone(),
        };
        loose.iter().map(bolt).collect()
    }

    /// The bolt at this place.
    fn bodies(
        &self,
        backend: &mut impl GeometryBackend,
        its: &Loose,
        (spot, rod): (Spot, Option<&Rod>),
    ) -> Result<Bodies, String> {
        let [a, b] = its.members;
        let solids = [a, b].map(|m| self.handles.get(m).copied().flatten());
        let room = crate::accessibility::tool_room(
            self.design,
            self.graph,
            self.solved,
            (its.connector, Some(spot)),
            (a, b),
            solids,
            backend,
        )?;
        let HardwareKind::Bolt { screw, .. } = its.kind else {
            return Err("it is no bolt".into());
        };
        let dims = &self.design.standard_parts[screw].dimensions;
        let head = ["head_diameter", "head_height"].map(|k| dims.get(k).map(|q| q.value));
        let [Some(diameter), Some(height)] = head else {
            return Err("its head has no dimensions".into());
        };
        let head = ToolRoom {
            length: height,
            ..room
        };
        let way = room.build(backend, diameter)?;
        let mut rest = Vec::new();
        for [r, low, high] in rod.iter().flat_map(|rod| &rod.pieces[..2]) {
            if high - low > 0.0 {
                let piece = ToolRoom {
                    origin: [spot.at[0], spot.at[1], *low],
                    length: high - low,
                    ..room
                };
                rest.push(piece.build(backend, 2.0 * r)?);
            }
        }
        let head = head.build(backend, diameter)?;
        let tool = room.build(backend, room.diameter)?;
        let mut boxed = |h: Handle| (h, self.boxed(backend, h));
        Ok(Bodies {
            tool: boxed(tool),
            head: boxed(head),
            way: boxed(way),
            rest: rest.into_iter().map(boxed).collect(),
        })
    }

    fn boxed(&self, backend: &mut impl GeometryBackend, h: Handle) -> Option<BBox> {
        self.gated.then(|| member_box(backend, h)).flatten()
    }

    fn is_place(&self, m: usize) -> bool {
        self.design.is_place(self.graph.parts[m].shape)
    }

    /// Whether `bolt` meets member `m` where the parts `present` are in: one into the place the machine
    /// stands in goes in there, and all of that is there.
    fn meets(&self, bolt: &Bolt, m: usize, present: &[bool]) -> bool {
        present[m] || self.is_place(m) && bolt.members.iter().any(|&own| self.is_place(own))
    }

    /// `body` lifted by the sweep's whole height (or not at all) past `other`.
    fn past(
        &self,
        backend: &mut impl GeometryBackend,
        (body, bounds): Boxed,
        (other, others): Boxed,
        lifted: bool,
        shares: Shares,
    ) -> Status {
        let (travel, samples) = if lifted {
            (self.sweep.retraction, self.sweep.samples)
        } else {
            (0.0, 1)
        };
        sweep_pair(
            backend,
            body,
            bounds.as_ref(),
            UP,
            travel,
            samples,
            other,
            others.as_ref(),
            shares,
        )
    }

    /// Bring the bolts into the members' `order`: taking the stack apart from its end, each
    /// part once its own bolts are out, and a bolt before its time only where its head keeps
    /// the parts above it in. `status` is the members' own verdict: whether one leaves the
    /// others that are in.
    pub(super) fn fit<B: GeometryBackend>(
        &self,
        backend: &mut B,
        order: Vec<usize>,
        mut status: impl FnMut(&mut B, usize, &[bool]) -> Status,
    ) -> Fitted {
        let settled = settle(self.design, self.graph, self.solved, &self.handles, backend);
        // (What holds the place the machine stands in together is in from the start.)
        let is_there = |b: &Loose| b.members.iter().all(|&m| self.is_place(m));
        let loose: Vec<Loose> = settled
            .bolts
            .iter()
            .filter(|b| !is_there(b))
            .cloned()
            .collect();
        if loose.is_empty() {
            return Fitted::Order(order, Vec::new());
        }
        let bolts = self.bolts(&loose, backend);
        let names = crate::assembly::member_display_names(self.design, self.graph);
        let short = why_stuck(&bolts, |b| b.reach.refused(&b.name, b.members, &names));
        if !short.is_empty() {
            return Fitted::Short(Box::new(reach::no_order(short)));
        }
        let of_the_machine = |i: &usize| !is_there(&settled.bolts[*i]);
        let wrong = (settled.wrong.as_ref()).filter(|w| w.bolts.iter().any(of_the_machine));
        let wrong = wrong.map(|w| (w.status, w.order(&settled.bolts)));
        if let Some((Status::Fail, order)) = wrong {
            return Fitted::Short(Box::new(order));
        }
        let table = self.judge(&bolts, backend);
        let mut fit = |asked: Asked| {
            self.fit_as_asked(backend, &bolts, table.view(asked), &order, &mut status)
        };
        let found = fit(Asked::Everywhere);
        if let Some((_, order)) =
            wrong.filter(|_| !matches!(found, Fitted::Stuck(Status::Fail, ..)))
        {
            return Fitted::Short(Box::new(order));
        }
        if !matches!(found, Fitted::Stuck(Status::Indeterminate, ..)) || !table.several() {
            return found;
        }
        let somewhere = fit(Asked::Somewhere);
        if matches!(somewhere, Fitted::Stuck(Status::Fail, ..)) {
            return somewhere;
        }
        let usable = table.usable(|asked| !matches!(fit(asked), Fitted::Stuck(Status::Fail, ..)));
        let too_few = usable.and_then(|usable| self.too_few(&bolts, &table, &usable));
        too_few.unwrap_or(found)
    }

    /// That there are too few `usable` places for some of the bolts, where that is so.
    fn too_few(&self, bolts: &[Bolt], table: &Table, usable: &[Vec<bool>]) -> Option<Fitted> {
        let (of, places, beside) = table.too_few(usable)?;
        let names: Vec<String> = of.iter().map(|&i| bolts[i].name.clone()).collect();
        let mut why = match places.is_empty() {
            true => format!("{} cannot be put in", called(&names)),
            false => too_few(&names, &places, beside),
        };
        let of_members = crate::assembly::member_display_names(self.design, self.graph);
        let mut blocker = None;
        for (m, at) in self.in_the_way(bolts, table, &of, usable) {
            blocker = blocker.or(Some(m));
            let part = crate::assembly::member_in_words(&of_members, m);
            why.push_str(&format!("; {part} is in the way at {}", told(&at)));
        }
        let stuck = of.iter().map(|&i| StuckHardware {
            connector: bolts[i].connector,
            kind: bolts[i].kind,
            blocker,
            why: why.clone(),
        });
        Some(Fitted::Short(Box::new(InsertionOrder {
            outcome: OrderOutcome::Blocked,
            order: vec![0],
            detail: format!("no insertion order: {why}"),
            stuck_hardware: stuck.collect(),
            ..Default::default()
        })))
    }

    /// The members in the way of these bolts at the places that are not `usable`, and at which.
    fn in_the_way(
        &self,
        bolts: &[Bolt],
        table: &Table,
        of: &[usize],
        usable: &[Vec<bool>],
    ) -> Vec<(usize, Vec<[f64; 2]>)> {
        let mut out: Vec<(usize, Vec<[f64; 2]>)> = Vec::new();
        for &i in of {
            let others = (0..self.handles.len()).filter(|m| !bolts[i].members.contains(m));
            for (place, spot) in bolts[i].its.spots.iter().enumerate() {
                let blocker = table.blocker((i, place), others.clone());
                let Some((m, _)) = blocker.filter(|_| !usable[i][place]) else {
                    continue;
                };
                match out.iter_mut().find(|(o, _)| *o == m) {
                    Some((_, at)) if !at.contains(&spot.at) => at.push(spot.at),
                    Some(_) => {}
                    None => out.push((m, vec![spot.at])),
                }
            }
        }
        out
    }

    /// Each bolt past each member, at each of its places.
    fn judge(&self, bolts: &[Bolt], backend: &mut impl GeometryBackend) -> Table {
        let members: Vec<Option<Boxed>> = self
            .handles
            .iter()
            .map(|h| h.map(|h| (h, self.boxed(backend, h))))
            .collect();
        let n = members.len();
        let mut of: Vec<Judged> = Vec::new();
        for (i, b) in bolts.iter().enumerate() {
            let own = |m: &usize| b.members.contains(m);
            let alike = bolts[..i].iter().position(|o| o.its.like == b.its.like);
            let nothing = vec![[Status::Pass; 4]; n];
            let at = match (&b.bodies, alike) {
                (_, Some(k)) => of[k].at.clone(),
                (Err(_), _) => vec![vec![[Status::Indeterminate; 4]; n]],
                // (One of which the places are not known, and other parts are near.)
                (Ok(all), _) if all.is_empty() => {
                    vec![(0..n).map(|m| self.anywhere(b, m, backend)).collect()]
                }
                (Ok(_), _) if b.its.clear => vec![nothing],
                (Ok(all), _) => {
                    let mut past = |its: &Bodies| -> Vec<Verdicts> {
                        let others = (0..n).map(|m| match members[m] {
                            _ if own(&m) => [Status::Pass; 4],
                            Some(body) => self.judge_at(its, body, backend),
                            None => [Status::Indeterminate; 4],
                        });
                        others.collect()
                    };
                    all.iter().map(&mut past).collect()
                }
            };
            let known = b
                .bodies
                .as_ref()
                .is_ok_and(|all| all.len() == b.its.rods.len());
            of.push(Judged {
                like: b.its.like,
                at,
                rods: if known {
                    b.its.rods.clone()
                } else {
                    Vec::new()
                },
            });
        }
        Table::new(of)
    }

    /// A bolt at one place past one member.
    fn judge_at(&self, its: &Bodies, body: Boxed, backend: &mut impl GeometryBackend) -> Verdicts {
        let (room, head) = (Shares::AtMost(PRESS_FIT_ALLOWANCE), Shares::HARDWARE);
        let tool = self.past(backend, its.tool, body, false, room);
        let past_its_head = self.past(backend, body, its.head, true, head);
        let way = self.past(backend, its.way, body, false, head);
        let mut rest = Status::Pass;
        for piece in &its.rest {
            rest = worst(rest, self.past(backend, *piece, body, false, head));
        }
        [tool, past_its_head, way, rest]
    }

    /// A bolt whose places are not known past one member: nothing is known of that, unless it is all below the bolt.
    fn anywhere(&self, b: &Bolt, m: usize, backend: &mut impl GeometryBackend) -> Verdicts {
        if b.members.contains(&m) {
            return [Status::Pass; 4];
        }
        let mut ends = |m: usize| {
            let solid = self.handles.get(m).copied().flatten()?;
            member_box(backend, solid).map(|b| [b.min[2], b.max[2]])
        };
        let HardwareKind::Bolt { screw, .. } = b.kind else {
            return [Status::Indeterminate; 4];
        };
        let length = self.design.standard_parts[screw].dimensions.get("length");
        let below = match (ends(b.members[0]), ends(b.members[1]), ends(m), length) {
            (Some(a), Some(b), Some(of_m), Some(length)) => {
                of_m[1] <= a[0].min(b[0]) - length.value
            }
            _ => false,
        };
        match below {
            true => {
                let mut found = [Status::Pass; 4];
                found[1] = Status::Indeterminate;
                found
            }
            false => [Status::Indeterminate; 4],
        }
    }

    /// [`Self::fit`], where the bolts are `asked` for.
    fn fit_as_asked<B: GeometryBackend>(
        &self,
        backend: &mut B,
        bolts: &[Bolt],
        view: View<'_>,
        order: &[usize],
        status: &mut impl FnMut(&mut B, usize, &[bool]) -> Status,
    ) -> Fitted {
        let n = self.handles.len();
        let there = |i: usize, present: &[bool]| -> Vec<usize> {
            (0..n)
                .filter(|&m| self.meets(&bolts[i], m, present))
                .collect()
        };
        let tool = |i: usize, present: &[bool], fitted: &[bool]| {
            view.leaves(i, there(i, present).iter().copied(), fitted)
        };
        let take_out = |its: &[usize], present: &[bool], fitted: &[bool]| {
            view.take_out(its, |i| there(i, present), fitted)
        };
        // The bolts in the reverse of the order they go in.
        let all: Vec<_> = bolts.iter().map(|b| (b.kind, b.members)).collect();
        let ranks = super::hardware::ranks(self.design, &all);
        let mut backwards: Vec<usize> = (0..bolts.len()).collect();
        backwards.sort_by_key(|&i| std::cmp::Reverse((ranks[i], i)));
        // (Not the place the machine stands in.)
        let mut present: Vec<bool> = (0..n).map(|m| !self.is_place(m)).collect();
        let mut fitted = vec![true; bolts.len()];
        let mut taken: Vec<Result<usize, usize>> = Vec::new(); // a member, or (`Err`) a bolt
        let mut open = false;
        loop {
            let left: Vec<usize> = order
                .iter()
                .rev()
                .copied()
                .filter(|&m| m != 0 && present[m])
                .collect();
            // (A bolt between the ground part and the place is still in then.)
            if left.is_empty() && !fitted.contains(&true) {
                break;
            }
            open = false;
            let mut leaves = None;
            let mut in_the_way = None;
            for &m in &left {
                let own = |i: &usize| fitted[*i] && bolts[*i].members.contains(&m);
                let its: Vec<usize> = backwards.iter().copied().filter(own).collect();
                let (own_out, _) = take_out(&its, &present, &fitted);
                let mut others = present.clone();
                others[m] = false;
                let st = worst(own_out, status(backend, m, &others));
                let heads: Vec<usize> = (0..bolts.len())
                    .filter(|&i| fitted[i] && !own(&i))
                    .filter(|&i| view.past(i, m)[1] != Status::Pass)
                    .collect();
                open |= st == Status::Indeterminate
                    || heads
                        .iter()
                        .any(|&i| view.past(i, m)[1] == Status::Indeterminate);
                if st == Status::Pass && heads.is_empty() {
                    leaves = Some(m);
                    break;
                }
                if st == Status::Pass && in_the_way.is_none() {
                    in_the_way = heads
                        .into_iter()
                        .find(|&i| tool(i, &present, &fitted) == Status::Pass);
                }
            }
            if let Some(m) = leaves {
                let own = |i: &usize| fitted[*i] && bolts[*i].members.contains(&m);
                let its: Vec<usize> = backwards.iter().copied().filter(own).collect();
                for i in take_out(&its, &present, &fitted).1 {
                    fitted[i] = false;
                    taken.push(Err(i));
                }
                present[m] = false;
                taken.push(Ok(m));
                continue;
            }
            let free = in_the_way.or_else(|| {
                backwards
                    .iter()
                    .copied()
                    .find(|&i| fitted[i] && tool(i, &present, &fitted) == Status::Pass)
            });
            let Some(i) = free else {
                return self.stuck(bolts, &fitted, &present, open, view);
            };
            fitted[i] = false;
            taken.push(Err(i));
        }
        let _ = open;
        let mut mounted = vec![0usize];
        let mut steps = Vec::new();
        for t in taken.into_iter().rev() {
            match t {
                Ok(m) => mounted.push(m),
                Err(i) => {
                    let b = &bolts[i];
                    let length = match b.kind {
                        HardwareKind::Bolt { screw, .. } => self.design.standard_parts[screw]
                            .dimensions
                            .get("length")
                            .map_or(0.0, |q| q.value),
                        HardwareKind::PanelNut => 0.0,
                    };
                    let ([engaged, turning], hold) = b.reach.engaged();
                    steps.push(HardwareStep {
                        connector: b.connector,
                        kind: b.kind,
                        members: b.members,
                        after: mounted.len(),
                        bench: false,
                        displaced: 0,
                        legs: vec![(UP, self.sweep.retraction + length + RETRACTION_MARGIN_MM)],
                        hold,
                        engaged,
                        turning,
                        path: None,
                    });
                }
            }
        }
        let unknown = why_stuck(bolts, |b| Some((None, b.reach.unknown(&b.name)?)));
        if unknown.is_empty() {
            return Fitted::Order(mounted, steps);
        }
        let why: Vec<&str> = unknown.iter().map(|s| s.why.as_str()).collect();
        Fitted::Short(Box::new(InsertionOrder {
            outcome: OrderOutcome::Indeterminate,
            detail: format!(
                "insertion order is indeterminate: {}; not silently reported as assemblable",
                why.join("; ")
            ),
            order: vec![0],
            stuck_hardware: unknown,
            ..Default::default()
        }))
    }

    fn stuck(
        &self,
        bolts: &[Bolt],
        fitted: &[bool],
        present: &[bool],
        open: bool,
        view: View<'_>,
    ) -> Fitted {
        let names = crate::assembly::member_display_names(self.design, self.graph);
        let mut verdict = if open {
            Status::Indeterminate
        } else {
            Status::Fail
        };
        let mut out = Vec::new();
        for (i, b) in bolts.iter().enumerate().filter(|(i, _)| fitted[*i]) {
            let there = (0..present.len()).filter(|&m| self.meets(b, m, present));
            let blocker = judged::in_the_way(there.clone(), |m| view.past(i, m));
            let (blocker, why) = if let Some((m, what)) = blocker {
                let mut why = format!(
                    "`{}` cannot be put in: `{}` (part #{m}) is in the way of its {what}",
                    b.name, names[m]
                );
                if what != "shank" && view.past(i, m)[1] == Status::Fail {
                    why.push_str(", and does not pass its head either when the bolt goes in first");
                }
                (Some(m), why)
            } else if let Some(over) = view.under(i, fitted) {
                let over = &bolts[over].name;
                let why = format!(
                    "`{}` cannot be put in: `{over}` is in the way of its tool",
                    b.name
                );
                (None, why)
            } else {
                let (free, shut) = self.by_place(b, i, view, (present, fitted));
                let at_each = |(m, what, at): &Shut| {
                    let at = told(at);
                    format!(
                        "`{}` (part #{m}) is in the way of its {what} at {at}",
                        names[*m]
                    )
                };
                let shut_at: Vec<String> = shut.iter().map(at_each).collect();
                let shut_at = shut_at.join(", ");
                let all_shut = view.leaves(i, there.clone(), fitted) == Status::Fail;
                if let Some(why) = b.its.unknown() {
                    verdict = Status::Indeterminate;
                    out.push(b.stuck(None, why));
                    continue;
                }
                let why = match &b.bodies {
                    Err(why) => why.clone(),
                    _ if all_shut && !shut.is_empty() => {
                        let why = format!("`{}` cannot be put in: {shut_at}", b.name);
                        out.push(b.stuck(shut.first().map(|s| s.0), why));
                        continue;
                    }
                    _ if !shut.is_empty() && !free.is_empty() => format!(
                        "at one of its holes something is in its way: {shut_at}, and nothing is at {}. Which one it is \
                         in is not known: give both its interfaces a locator",
                        told(&free)
                    ),
                    _ => "the room for its tool could not be measured".to_string(),
                };
                verdict = Status::Indeterminate;
                (None, format!("`{}` is not shown to go in: {why}", b.name))
            };
            out.push(b.stuck(blocker, why));
        }
        let left = (1..present.len()).filter(|&m| present[m]).collect();
        Fitted::Stuck(verdict, left, out)
    }

    /// The places at which the bolt `b` leaves, and the others: which member is in the way of what of it at which of them.
    fn by_place(
        &self,
        b: &Bolt,
        i: usize,
        view: View<'_>,
        (present, fitted): (&[bool], &[bool]),
    ) -> (Vec<[f64; 2]>, Vec<Shut>) {
        let there = (0..present.len()).filter(|&m| self.meets(b, m, present));
        let (mut free, mut shut) = (Vec::new(), Vec::<Shut>::new());
        for (place, rod) in b.its.rods.iter().enumerate() {
            if view.leaves_from((i, place), there.clone(), fitted) == Status::Pass {
                free.push(rod.at);
                continue;
            }
            let Some((m, what)) = view.table.blocker((i, place), there.clone()) else {
                continue;
            };
            match shut.iter_mut().find(|(o, of, _)| (*o, *of) == (m, what)) {
                Some((.., at)) => at.push(rod.at),
                None => shut.push((m, what, vec![rod.at])),
            }
        }
        (free, shut)
    }
}

impl Bolt {
    fn stuck(&self, blocker: Option<usize>, why: String) -> StuckHardware {
        StuckHardware {
            connector: self.connector,
            kind: self.kind,
            blocker,
            why,
        }
    }
}

/// The bolts of which there is something to tell.
fn why_stuck(bolts: &[Bolt], why: impl Fn(&Bolt) -> Option<reach::Wrong>) -> Vec<StuckHardware> {
    let stuck = |b: &Bolt| why(b).map(|(blocker, why)| b.stuck(blocker, why));
    bolts.iter().filter_map(stuck).collect()
}
