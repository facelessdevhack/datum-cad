//! The bolts of an assembly WITHOUT located connectors, brought into the order of its parts.
//!
//! Such a bolt has no position. The room for its tool is on the `+Z` stack axis, over the two
//! parts it clamps ([`crate::accessibility::tool_room`]), and its head where it is drawn: in the hole
//! it was measured in, where that is known ([`crate::stacked_bolt::Stands::drawn`]). So its place says
//! nothing about another bolt, and it is judged by two things alone: its tool room and the way of its
//! head, past every other part that is in when it goes in, and its head, which is in the way of the
//! parts that come down after it. It also has to be long enough to get to the lower one of its two
//! parts ([`reach::Stacked`]).

use super::place::would_go_in_after;
use super::reach::{self, Reach};
use super::{
    sweep_pair, worst, HardwareKind, HardwareStep, InPlace, InsertionOrder, OrderOutcome, Shares,
    StuckHardware, Sweep, RETRACTION_MARGIN_MM,
};
use crate::assembly::{AssemblyGraph, SolveResult};
use crate::assembly_collision::{member_box, PRESS_FIT_ALLOWANCE};
use crate::discharge::Status;
use crate::geom::{BBox, GeometryBackend, Handle};
use crate::ir::Design;

const UP: [f64; 3] = [0.0, 0.0, 1.0];

type Boxed = (Handle, Option<BBox>);

struct Bolt {
    connector: usize,
    kind: HardwareKind,
    name: String,
    members: [usize; 2],
    /// `Err`: why they are not known.
    bodies: Result<Bodies, String>,
    reach: Reach,
}

/// What of a bolt other parts may be in the way of.
struct Bodies {
    tool: Boxed,
    head: Boxed,
    /// The way of its head, as long as the tool room is. `None`: it is in that.
    way: Option<Boxed>,
    /// Whether its head may be at another place than the one it is looked for at.
    or_elsewhere: bool,
}

/// What is known of a bolt and another part: whether that leaves its tool room free, whether that is past the bolt's head,
/// and whether that is not in the way of its head.
type Verdicts = [Status; 3];

/// How the bolts fit into an order of the members.
pub(super) enum Fitted {
    /// The members' order (the given one, unless a bolt asked for another) with the bolts, and from
    /// where on the machine stands in its place.
    Order(Vec<usize>, Vec<HardwareStep>, Option<InPlace>),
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

/// Whether a bolt joins the machine to the place it stands in.
pub(super) fn goes_into_the_place(design: &Design, graph: &AssemblyGraph) -> bool {
    graph.edges.iter().any(|e| {
        let is_place = |m: usize| design.is_place(graph.parts[m].shape);
        let bolt = design.connectors.get(e.connector);
        bolt.is_some_and(|c| c.fastener().is_some()) && is_place(e.a) != is_place(e.b)
    })
}

impl Stack<'_> {
    fn bolts(&self, backend: &mut impl GeometryBackend) -> Vec<Bolt> {
        let named = crate::assembly_export::hardware(self.design, self.graph, vec![]);
        let mut bolts: Vec<Bolt> = Vec::new();
        let mut stacked = reach::Stacked::default();
        for f in named.fasteners {
            let e = &self.graph.edges[f.edge];
            let conn = &self.design.connectors[e.connector];
            // (What holds the place the machine stands in together is in from the start.)
            let known = bolts.iter().any(|b| b.connector == e.connector)
                || self.is_place(e.a) && self.is_place(e.b);
            let (Some(screw), false) = (conn.fastener(), known) else {
                continue;
            };
            let kind = HardwareKind::Bolt {
                screw,
                washer: conn.washer(),
                nut: conn.nut,
            };
            let members = [e.a, e.b];
            let parts = members.map(|m| {
                let solid = self.handles.get(m).copied().flatten();
                crate::stacked_bolt::level(self.design, self.graph, self.solved, m, solid, backend)
            });
            let (reach, head) = stacked.reach(self.design, conn, parts, backend);
            bolts.push(Bolt {
                connector: e.connector,
                kind,
                name: f.name,
                members,
                bodies: self.bodies(backend, e.connector, members, (screw, head)),
                reach,
            });
        }
        bolts
    }

    fn bodies(
        &self,
        backend: &mut impl GeometryBackend,
        connector: usize,
        [a, b]: [usize; 2],
        (screw, its_head): (usize, reach::Head),
    ) -> Result<Bodies, String> {
        let solids = [a, b].map(|m| self.handles.get(m).copied().flatten());
        let room = crate::accessibility::tool_room(
            self.design,
            self.graph,
            self.solved,
            connector,
            (a, b),
            solids,
            backend,
        )?;
        let dims = &self.design.standard_parts[screw].dimensions;
        let head = ["head_diameter", "head_height"].map(|k| dims.get(k).map(|q| q.value));
        let [Some(diameter), Some(height)] = head else {
            return Err("its head has no dimensions".into());
        };
        // (Where it is drawn.)
        let on = room.stands.ok_or("its place is not known")?;
        let drawn = on.drawn(its_head.first);
        let [x, y] = drawn.at;
        let its = crate::accessibility::ToolRoom {
            origin: [x, y, room.origin[2] + drawn.seat - on.seat],
            ..room
        };
        let head = crate::accessibility::ToolRoom {
            length: height,
            ..its
        };
        let head = head.build(backend, diameter)?;
        let boxed = |h: Handle, backend: &mut _| (h, self.boxed(backend, h));
        let is_beside = drawn.at != on.at;
        let way = is_beside.then(|| its.build(backend, diameter));
        let way = way.transpose()?.map(|h| boxed(h, backend));
        let tool = room.build(backend, room.diameter)?;
        Ok(Bodies {
            tool: boxed(tool, backend),
            head: boxed(head, backend),
            way,
            or_elsewhere: !on.is_its_place && !its_head.alone,
        })
    }

    fn boxed(&self, backend: &mut impl GeometryBackend, h: Handle) -> Option<BBox> {
        self.gated.then(|| member_box(backend, h)).flatten()
    }

    fn is_place(&self, m: usize) -> bool {
        self.design.is_place(self.graph.parts[m].shape)
    }

    fn goes_into_the_place(&self, bolt: &Bolt) -> bool {
        bolt.members.iter().any(|&m| self.is_place(m))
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

    /// The members `present` that are in the way of a `fitted` bolt into the place, then those in the way of
    /// one of these, and so on: the rank of every one in that row (`usize::MAX`: not in it), and how many
    /// there are. `past` is the verdict of a member (or, `Err`, a bolt) past a member.
    fn over_the_bolts(
        &self,
        bolts: &[Bolt],
        fitted: &[bool],
        present: &[bool],
        past: &mut dyn FnMut(Result<usize, usize>, usize) -> Status,
    ) -> (Vec<usize>, usize) {
        let first = (0..bolts.len()).filter(|&i| fitted[i] && self.goes_into_the_place(&bolts[i]));
        let mut near: Vec<Result<usize, usize>> = first.map(Err).collect();
        let mut rank = vec![usize::MAX; present.len()];
        let mut found = 0;
        let mut at = 0;
        while let Some(&x) = near.get(at) {
            at += 1;
            let own = |m: usize| match x {
                Err(i) => bolts[i].members.contains(&m),
                Ok(o) => o == m,
            };
            for m in (1..present.len()).filter(|&m| present[m] && !self.is_place(m) && !own(m)) {
                if rank[m] == usize::MAX && past(x, m) != Status::Pass {
                    near.push(Ok(m));
                    rank[m] = found;
                    found += 1;
                }
            }
        }
        (rank, found)
    }

    /// Bring the bolts into the members' `order`: taking the stack apart from its end, each
    /// part once its own bolts are out, and a bolt before its time only where its head keeps
    /// the parts above it in. The place the machine stands in is there as long as a bolt into it is
    /// ([`super::place`]). `status` is the members' own verdict: whether one leaves the others that
    /// are in.
    pub(super) fn fit<B: GeometryBackend>(
        &self,
        backend: &mut B,
        order: Vec<usize>,
        mut status: impl FnMut(&mut B, usize, &[bool]) -> Status,
    ) -> Fitted {
        let bolts = self.bolts(backend);
        if bolts.is_empty() {
            return Fitted::Order(order, Vec::new(), None);
        }
        let names = crate::assembly::member_display_names(self.design, self.graph);
        let told = |why: &dyn Fn(&Bolt) -> Option<reach::Wrong>| {
            let stuck = |b: &Bolt| {
                let (blocker, why) = why(b)?;
                Some(StuckHardware {
                    connector: b.connector,
                    kind: b.kind,
                    blocker,
                    why,
                })
            };
            bolts.iter().filter_map(stuck).collect::<Vec<_>>()
        };
        let short = told(&|b| b.reach.refused(&b.name, b.members, &names));
        if !short.is_empty() {
            return Fitted::Short(Box::new(reach::no_order(short)));
        }
        let members: Vec<Option<Boxed>> = self
            .handles
            .iter()
            .map(|h| h.map(|h| (h, self.boxed(backend, h))))
            .collect();
        let room = Shares::AtMost(PRESS_FIT_ALLOWANCE);
        // Per bolt and member.
        let n = members.len();
        let mut verdicts: Vec<Verdicts> = vec![[Status::Pass; 3]; bolts.len() * n];
        for (i, b) in bolts.iter().enumerate() {
            for m in (0..n).filter(|m| !b.members.contains(m)) {
                verdicts[i * n + m] = match (&b.bodies, members[m]) {
                    (Ok(its), Some(body)) => {
                        // A part comes down after the bolt. The place stands: the bolt and its tool
                        // come down past that, from outside of everything.
                        let stands = self.is_place(m) && self.goes_into_the_place(b);
                        let head = Shares::HARDWARE;
                        let way = its.way;
                        let way = way.map(|way| self.past(backend, way, body, stands, head));
                        let way = way.unwrap_or(Status::Pass);
                        let way = match stands {
                            true => worst(way, self.past(backend, its.head, body, true, head)),
                            false => way,
                        };
                        let head = self.past(backend, body, its.head, true, head);
                        // (At another place it may not be in the way.)
                        let known = |st: Status| match st {
                            Status::Fail if its.or_elsewhere => Status::Indeterminate,
                            st => st,
                        };
                        [
                            self.past(backend, its.tool, body, stands, room),
                            known(head),
                            known(way),
                        ]
                    }
                    _ => [Status::Indeterminate; 3],
                };
            }
            if b.bodies.is_err() {
                // (Nothing is known about it, whatever else is in.)
                for &m in &b.members {
                    verdicts[i * n + m][0] = Status::Indeterminate;
                }
            }
        }
        let tool = |i: usize, present: &[bool]| -> Status {
            (0..n)
                .filter(|&m| present[m])
                .map(|m| worst(verdicts[i * n + m][0], verdicts[i * n + m][2]))
                .fold(Status::Pass, worst)
        };
        // The bolts in the reverse of the order they go in.
        let all: Vec<_> = bolts.iter().map(|b| (b.kind, b.members)).collect();
        let ranks = super::hardware::ranks(self.design, &all);
        let mut backwards: Vec<usize> = (0..bolts.len()).collect();
        backwards.sort_by_key(|&i| std::cmp::Reverse((ranks[i], i)));
        let into_the_place = |i: &usize| self.goes_into_the_place(&bolts[*i]);
        let mut stands_there = (0..bolts.len()).any(|i| into_the_place(&i));
        let mut present: Vec<bool> = (0..n).map(|m| stands_there || !self.is_place(m)).collect();
        let mut fitted = vec![true; bolts.len()];
        let mut taken: Vec<Result<usize, usize>> = Vec::new(); // a member, or (`Err`) a bolt
        let mut in_the_place = 0;
        let mut open = false;
        // Whether a member leaves past another one alone, by the pair.
        let mut alone_past: Vec<Option<Status>> = vec![None; n * n];
        // Whether `m` leaves with its own bolts, and the others whose head is in its way.
        let mut asked = |backend: &mut B, m: usize, fitted: &[bool], present: &[bool]| {
            let own = |i: &usize| fitted[*i] && bolts[*i].members.contains(&m);
            let own_out = (0..bolts.len())
                .filter(own)
                .map(|i| tool(i, present))
                .fold(Status::Pass, worst);
            let mut others = present.to_vec();
            others[m] = false;
            let st = worst(own_out, status(backend, m, &others));
            let heads: Vec<usize> = (0..bolts.len())
                .filter(|&i| fitted[i] && !own(&i))
                .filter(|&i| verdicts[i * n + m][1] != Status::Pass)
                .collect();
            (st, heads)
        };
        loop {
            if stands_there {
                let first = |i: &usize| fitted[*i] && into_the_place(i);
                let first: Vec<usize> = backwards.iter().copied().filter(first).collect();
                if first.is_empty() {
                    (0..n)
                        .filter(|&m| self.is_place(m))
                        .for_each(|m| present[m] = false);
                    (stands_there, in_the_place) = (false, taken.len());
                    continue;
                }
                if let Some(&i) = first.iter().find(|&&i| tool(i, &present) == Status::Pass) {
                    fitted[i] = false;
                    taken.push(Err(i));
                    continue;
                }
            }
            let mut left: Vec<usize> = order
                .iter()
                .rev()
                .copied()
                .filter(|&m| m != 0 && present[m])
                .collect();
            // (A bolt between the ground part and the place is still in then.)
            if left.is_empty() && !fitted.contains(&true) {
                break;
            }
            let mut first = left.len();
            if stands_there {
                // What is in the way of a bolt into the place first, and what is on top of that.
                let (rank, near) =
                    self.over_the_bolts(&bolts, &fitted, &present, &mut |x, m| match x {
                        Err(i) => worst(verdicts[i * n + m][0], verdicts[i * n + m][2]),
                        Ok(o) => *alone_past[o * n + m].get_or_insert_with(|| {
                            let alone: Vec<bool> = (0..n).map(|x| x == m).collect();
                            asked(backend, o, &vec![false; bolts.len()], &alone).0
                        }),
                    });
                left.sort_by_key(|&m| rank[m]);
                first = near;
            }
            open = false;
            let mut leaves = None;
            let mut in_the_way = None;
            for (at, &m) in left.iter().enumerate() {
                if at == first && in_the_way.is_some() {
                    break;
                }
                let (st, heads) = asked(backend, m, &fitted, &present);
                open |= st == Status::Indeterminate
                    || heads
                        .iter()
                        .any(|&i| verdicts[i * n + m][1] == Status::Indeterminate);
                if st == Status::Pass && heads.is_empty() {
                    leaves = Some(m);
                    break;
                }
                if st == Status::Pass && in_the_way.is_none() {
                    in_the_way = heads
                        .into_iter()
                        .find(|&i| tool(i, &present) == Status::Pass);
                }
            }
            if let Some(m) = leaves {
                for &i in &backwards {
                    if fitted[i] && bolts[i].members.contains(&m) {
                        fitted[i] = false;
                        taken.push(Err(i));
                    }
                }
                present[m] = false;
                taken.push(Ok(m));
                continue;
            }
            let free = in_the_way.or_else(|| {
                backwards
                    .iter()
                    .copied()
                    .find(|&i| fitted[i] && tool(i, &present) == Status::Pass)
            });
            let Some(i) = free else {
                let mut in_its_way = |m: usize, o: usize| {
                    let alone: Vec<bool> = (0..n).map(|x| x == o).collect();
                    status(backend, m, &alone) != Status::Pass
                };
                let verdicts = |i: usize, m: usize| verdicts[i * n + m];
                return self.stuck(&bolts, &fitted, &present, open, verdicts, &mut in_its_way);
            };
            fitted[i] = false;
            taken.push(Err(i));
        }
        let _ = open;
        let into = |t: &Result<usize, usize>| t.as_ref().is_err_and(into_the_place);
        let into = taken[..in_the_place].iter().rposition(into);
        let mut mounted = vec![0usize];
        let mut steps = Vec::new();
        let mut in_place = None;
        for (at, t) in taken.into_iter().enumerate().rev() {
            if into == Some(at) {
                in_place = Some(InPlace {
                    members: mounted.len(),
                    hardware: steps.len(),
                });
            }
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
        let unknown = told(&|b| Some((None, b.reach.unknown(&b.name)?)));
        if unknown.is_empty() {
            return Fitted::Order(mounted, steps, in_place);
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
        verdicts: impl Fn(usize, usize) -> Verdicts,
        in_its_way: &mut dyn FnMut(usize, usize) -> bool,
    ) -> Fitted {
        let names = crate::assembly::member_display_names(self.design, self.graph);
        let mut verdict = if open {
            Status::Indeterminate
        } else {
            Status::Fail
        };
        let mut out = Vec::new();
        for (i, b) in bolts.iter().enumerate().filter(|(i, _)| fitted[*i]) {
            // (The place first, which goes nowhere.)
            let there = || {
                let of = |place| (0..present.len()).filter(move |&m| self.is_place(m) == place);
                of(true).chain(of(false)).filter(|&m| present[m])
            };
            let blocks = |what: usize, st| there().find(|&m| verdicts(i, m)[what] == st);
            let blocker = (blocks(0, Status::Fail).map(|m| (m, "tool")))
                .or_else(|| blocks(2, Status::Fail).map(|m| (m, "head")));
            let (blocker, why) = if let Some((m, what)) = blocker {
                let mut why = format!(
                    "`{}` cannot be put in: `{}` (part #{m}) is in the way of its {what}",
                    b.name, names[m]
                );
                if verdicts(i, m)[1] == Status::Fail {
                    why.push_str(", and does not pass its head either when the bolt goes in first");
                } else if self.goes_into_the_place(b) && !self.is_place(m) && m != 0 {
                    let word = |m: usize| crate::assembly::member_in_words(&names, m);
                    let then = there().filter(|&o| o != m && in_its_way(m, o));
                    let then: Vec<String> = then.map(word).collect();
                    let after = [word(m), format!("`{}`", b.name)];
                    why.push_str("; ");
                    why.push_str(&would_go_in_after(after, &then));
                }
                (Some(m), why)
            } else {
                verdict = Status::Indeterminate;
                let why = match (&b.bodies, blocks(2, Status::Indeterminate)) {
                    (Err(why), _) => why.clone(),
                    (Ok(its), Some(m)) if its.or_elsewhere => format!(
                        "`{}` (part #{m}) is in the way of its head at one of its holes, and which one it \
                         is in is not known: give both its interfaces a locator",
                        names[m]
                    ),
                    (Ok(_), _) => "the room for its tool could not be measured".to_string(),
                };
                (None, format!("`{}` is not shown to go in: {why}", b.name))
            };
            out.push(StuckHardware {
                connector: b.connector,
                kind: b.kind,
                blocker,
                why,
            });
        }
        let left = (1..present.len()).filter(|&m| present[m] && !self.is_place(m));
        let left = left.collect();
        Fitted::Stuck(verdict, left, out)
    }
}
