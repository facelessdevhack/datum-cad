//! Writes the steps of a verified order: every sentence with the motion it is about, from the
//! same part of the order ([`super::motions`]).

mod chain;
mod hardware;
mod references;
mod springs;
mod threading;

use std::collections::BTreeMap;

use hardware::Fastening;
use springs::carrier_groups;
use threading::put_on_first;

use super::motions::Motions;
use super::moves::{scale, Come, Item, Move, Place, Step};
use super::{action, also, direction_words, fmt, group_name, offset_words, rank, rigid_path_line};
use crate::assembly::{AssemblyGraph, SolveResult};
use crate::insertion::{Carry, InsertionOrder, Subassembly};
use crate::ir::{ConnectorKind, Design};
use crate::spring_mount::MountAction;

/// What a line of the mounting instructions is, for its place and its step number.
#[derive(Clone, Copy, PartialEq, Eq)]
enum LineKind {
    /// A part's own line.
    Part,
    /// A pre-assembled group going in as one unit.
    Group,
    /// Bolts or a panel nut ([`Fastening`]).
    Hardware {
        number: usize,
        displaced: usize,
        bench: bool,
    },
    /// The machine set into its place (`place(…)`), before what goes into that: hardware that goes in
    /// `displaced` maneuvers after the solved pose, or a part.
    IntoPlace {
        displaced: Option<usize>,
    },
    /// The undoing of a maneuver (its number).
    Undo(usize),
    /// The links of a ride's chain snapped together.
    Snapped,
    /// The open chain going into its track.
    Chain,
    /// Its last joint closed, and the chain then run on to its place.
    Closing,
    Running,
}

/// One line on its way into the instructions. In its text a step is referred to as `\0n\0`: a
/// part's own line by its place `p` in the order, the insertion of a pre-assembled group by
/// `r + 1 + p` (`r` parts besides the base, `p` its last member's place), hardware by its number.
struct Line {
    /// The place in the order it stands at.
    at: usize,
    kind: LineKind,
    step: Step,
}

impl Step {
    fn said(text: String) -> Self {
        Step {
            text,
            ..Step::default()
        }
    }

    /// Something done to `items` that moves none of them.
    fn about(text: String, items: Vec<Item>) -> Self {
        Step {
            stages: vec![vec![Move::still(items)]],
            ..Self::said(text)
        }
    }
}

impl Come {
    fn onto(item: Item, onto: Option<usize>) -> Self {
        Come {
            item,
            onto: onto.map(Item::Member),
            bench: None,
            fixed: false,
        }
    }
}

pub(super) struct Writer<'a> {
    design: &'a Design,
    graph: &'a AssemblyGraph,
    solved: &'a SolveResult,
    order: &'a InsertionOrder,
    motions: Motions<'a>,
    /// What every member is called. A named part shows its name beside its member name
    /// (LANGUAGE.md §7.5).
    names: Vec<String>,
    /// Every member's place in the order.
    position: Vec<Option<usize>>,
    /// The pre-assembled group ([`InsertionOrder::subassemblies`]) every member is in.
    group_of: Vec<Option<usize>>,
    /// The members of the rides' chains, which go in as chains, link by link: the link, then what
    /// it carries.
    links: Vec<Vec<usize>>,
    /// [`crate::fitted::panel_nuts`].
    panel_nuts: BTreeMap<usize, String>,
    fastening: Vec<Fastening>,
    lines: Vec<Line>,
    /// The release lines of the carries' holds, by the place they stand at.
    releases: Vec<(usize, Step)>,
}

impl<'a> Writer<'a> {
    pub(super) fn new(
        design: &'a Design,
        graph: &'a AssemblyGraph,
        solved: &'a SolveResult,
        order: &'a InsertionOrder,
    ) -> Self {
        let names = crate::assembly::member_display_names(design, graph);
        let panel_nuts = crate::fitted::panel_nuts(design, graph, &names);
        let names = graph.parts.iter().zip(names);
        let names = names.map(|(p, n)| crate::assembly::labelled(design, p.shape, &n));
        let position: Vec<Option<usize>> = (0..graph.parts.len())
            .map(|m| order.order.iter().position(|&x| x == m))
            .collect();
        let mut group_of: Vec<Option<usize>> = vec![None; graph.parts.len()];
        for (g, sub) in order.subassemblies.iter().enumerate() {
            for &m in &sub.members {
                if let Some(x) = group_of.get_mut(m) {
                    *x = Some(g);
                }
            }
        }
        let links = match order.chain_ways.is_empty() {
            true => Vec::new(),
            false => crate::ride_assembly::chain_links(design, graph),
        };
        let mounted = |m: usize| position[m].is_some();
        let on = crate::insertion::aboard::on_the_parts(design, graph, &mounted);
        Writer {
            design,
            graph,
            solved,
            order,
            motions: Motions {
                design,
                graph,
                solved,
                order,
                position: position.clone(),
                on,
                springs: crate::spring_pose::resolve_poses(design, graph, solved),
            },
            names: names.collect(),
            position,
            group_of,
            links,
            panel_nuts,
            fastening: Vec::new(),
            lines: Vec::new(),
            releases: Vec::new(),
        }
    }

    pub(super) fn write(mut self) -> Vec<Step> {
        let Some(&ground) = self.order.order.first() else {
            return Vec::new();
        };
        let hinges = crate::part_plan::hinge_prints(self.design, self.graph);
        if !hinges.is_empty() {
            return self.hinge_prints(&hinges);
        }
        let mut base = Step::said(format!("Place `{}` (the base).", self.name(ground)));
        base.brings = vec![Come::onto(Item::Member(ground), None)];
        self.fastening = self.fastenings();
        self.with_all_joints_brought(0, ground, &mut base);
        self.with_what_is_on(ground, &mut base);
        for (at, &m) in self.order.order.iter().enumerate().skip(1) {
            if self.link(m).is_none() || self.group(m).is_some() {
                self.member(at, m);
            } else if self.put_on_a_link(m) {
                let mut step = Step {
                    place: Place::Bench,
                    ..self.part(at, m, None)
                };
                self.with_what_is_on(m, &mut step);
                self.lines.push(Line {
                    at,
                    kind: LineKind::Part,
                    step,
                });
            }
        }
        self.chain_lines();
        // (On the bench: what was not written with its part above.)
        for f in &self.fastening {
            let own = |l: &Line| matches!(l.kind, LineKind::Hardware { number, .. } if number == f.number);
            if !self.lines.iter().any(own) {
                self.lines.extend(self.set_in_place(Some(f)));
                self.lines.push(f.line());
            }
        }
        self.lines.extend(self.set_in_place(None));
        self.undo_lines();
        let mut steps = vec![base];
        steps.extend(self.numbered());
        steps.extend(self.set_in_last());
        self.say_what_lies_there_first(&mut steps);
        references::go_along(&mut steps);
        steps
    }

    /// Whether `m` is of the place the machine stands in, and that is there when what is at place `at` in
    /// the order goes in.
    fn is_there(&self, m: usize, at: usize) -> bool {
        let stands = self.order.in_place.is_some_and(|p| p.members <= at);
        stands
            && self.design.is_place(self.graph.parts[m].shape)
            && !self.order.there_last.contains(&m)
    }

    /// The line of the machine set into its place, right before the hardware `next`, or, `None`, before
    /// a part.
    fn set_in_place(&self, next: Option<&Fastening>) -> Option<Line> {
        let at = self.order.in_place?;
        let hardware = self.order.hardware.get(at.hardware);
        let hardware = hardware.filter(|h| h.after == at.members);
        if hardware.is_some() != next.is_some()
            || next.is_some_and(|f| !hardware.is_some_and(|h| f.connectors.contains(&h.connector)))
        {
            return None;
        }
        let place = self.first_place();
        let text = format!(
            "Set the machine, as it is now, into its place in {}, where it stands from here on (how it \
             gets in there is not searched).",
            self.named(&place)
        );
        Some(Line {
            at: at.members.saturating_sub(1),
            kind: LineKind::IntoPlace {
                displaced: hardware.map(|h| h.displaced),
            },
            step: self.into(text, &place),
        })
    }

    /// The members of the place that the machine is set into first.
    fn first_place(&self) -> Vec<usize> {
        let members = 0..self.graph.parts.len();
        let place = members.filter(|&m| self.design.is_place(self.graph.parts[m].shape));
        let first = place.filter(|m| !self.order.there_last.contains(m));
        first.collect()
    }

    /// What lies in the place before the machine is set into it is brought to that, not to the machine.
    fn say_what_lies_there_first(&self, steps: &mut [Step]) {
        let place = self.named(&self.first_place());
        for step in steps {
            let mut brings = step.brings.iter().filter_map(|c| match c.item {
                Item::Member(m) => Some(m),
                _ => None,
            });
            if let Some(m) = brings.find(|m| self.order.there_first.contains(m)) {
                step.text = format!(
                    "Put `{}` where it goes in {place}, and hold it there: the machine is set into that over it.",
                    self.name(m)
                );
            }
        }
    }

    /// The step of the machine set into the places that come last, with all that it stands in by then.
    fn set_in_last(&self) -> Option<Step> {
        let last = &self.order.there_last;
        let text = format!(
            "Set the machine, with all that it stands in, into its place in {} (how it gets in there is not \
             searched).",
            self.named(last)
        );
        (!last.is_empty()).then(|| self.into(text, last))
    }

    /// The step `text` in which the machine gets to these bodies of its place.
    fn into(&self, text: String, place: &[usize]) -> Step {
        let ground = self.order.order.first().copied().map(Item::Member);
        Step {
            references: self.not_mounted(place),
            ..Step::about(text, ground.into_iter().collect())
        }
    }

    fn named(&self, members: &[usize]) -> String {
        let names = members.iter().map(|&m| format!("`{}`", self.name(m)));
        super::and_list(&names.collect::<Vec<String>>())
    }

    fn name(&self, m: usize) -> String {
        let known = self.names.get(m);
        known.cloned().unwrap_or_else(|| format!("part #{m}"))
    }

    fn place(&self, m: usize) -> Option<usize> {
        self.position.get(m).copied().flatten()
    }

    fn group(&self, m: usize) -> Option<usize> {
        self.group_of.get(m).copied().flatten()
    }

    /// The link of a ride's chain that member `m` is on, or is itself.
    fn in_group(&self, group: Option<usize>, member: usize) -> bool {
        group.is_none_or(|id| {
            self.order
                .subassemblies
                .get(id)
                .is_some_and(|s| s.members.contains(&member))
        })
    }

    fn link(&self, m: usize) -> Option<usize> {
        let link = self.links.iter().find(|l| l.contains(&m));
        link?.first().copied()
    }

    /// The first part of what `item` is put together with, when that is done on the bench. (A group
    /// on a link of a chain goes to the machine with that.)
    fn begins(&self, item: Item) -> Option<usize> {
        let first = |m: usize| {
            let group = self.group(m).and_then(|g| self.order.subassemblies.get(g));
            let base = || group.and_then(|sub| sub.members.first().copied());
            self.link(m).or_else(base)
        };
        match item {
            Item::Member(m) => first(m),
            // (It may hold something that is not mounted.)
            Item::Hardware(c) => {
                let mut hardware = self.order.hardware.iter();
                let own = hardware.find(|h| h.connector == c)?;
                own.members.into_iter().find_map(first)
            }
            Item::Spring(site) => {
                let mut springs = self.order.spring_steps.iter();
                first(springs.find(|s| s.site == site)?.seat)
            }
        }
    }

    /// `come` on the bench, onto what is there of the same.
    fn on_the_bench(&self, come: Come) -> Come {
        let first = self.begins(come.item).map(Item::Member);
        let Some(bench) = first.filter(|b| *b != come.item) else {
            return come;
        };
        let with_it = |o: &Item| self.begins(*o).map(Item::Member) == Some(bench);
        Come {
            onto: come.onto.filter(with_it).or(Some(bench)),
            bench: Some(bench),
            ..come
        }
    }

    /// Whether `m`, a part of a chain, has a step of its own before the chain goes in: it is
    /// known how it goes onto its link, before or after the link's bolts.
    fn put_on_a_link(&self, m: usize) -> bool {
        let straight = self.order.withdrawals.get(m).is_some_and(Option::is_some);
        straight || self.order.rigid_paths.contains_key(&m)
    }

    /// Whether `m` is on a link that gets what has a step of its own when the chain is together.
    fn loaded_later(&self, m: usize) -> bool {
        let mut ways = self.order.chain_ways.iter();
        let link = self.link(m);
        link.is_some_and(|l| !ways.any(|way| way.loaded.contains(&l)))
    }

    /// Parts besides the base.
    fn mounted(&self) -> usize {
        self.order.order.len().saturating_sub(1)
    }

    fn kind(&self, connector: usize) -> Option<ConnectorKind> {
        self.design.connectors.get(connector).map(|c| c.kind)
    }

    /// The connectors of member `m`, each with the member across it.
    fn joins(&self, m: usize) -> impl Iterator<Item = (usize, usize)> + '_ {
        let edges = self.graph.edges.iter();
        edges
            .filter(move |e| e.a == m || e.b == m)
            .map(move |e| (e.connector, if e.a == m { e.b } else { e.a }))
    }

    /// The first line of the hardware of connector `c`, when it goes in on its own.
    fn fastened(&self, c: usize) -> Option<&Fastening> {
        self.fastening.iter().find(|f| f.connectors.contains(&c))
    }

    /// Where a later partner at place `p` comes in for a part outside its group, and what refers
    /// to that line: a member of a pre-assembled group comes in with the whole group, once its
    /// last member is done.
    fn entry(&self, p: usize) -> (usize, usize) {
        let member = self.order.order.get(p);
        let group = member.and_then(|&x| self.group(x));
        let last = group
            .and_then(|g| self.order.subassemblies.get(g))
            .and_then(|sub| sub.members.last())
            .and_then(|&last| self.place(last));
        match last {
            Some(q) => (q, self.mounted() + 1 + q),
            None => (p, p),
        }
    }

    /// The line of member `m`, the one at place `at`, and what goes with it.
    fn member(&mut self, at: usize, m: usize) {
        let group = self.group(m);
        let order = self.order;
        // A CARRY (`InsertionOrder::carries`): the closing member held one stroke short, its
        // guides in through it until their stops meet it, then all of them home together.
        let carry = order
            .carries
            .iter()
            .find(|c| group.is_none() && (c.closer == m || c.carriers.contains(&m)));
        if let Some(c) = carry {
            let mut step = self.carried(at, m, c);
            self.with_all_joints_brought(at, m, &mut step);
            self.with_what_is_on(m, &mut step);
            self.lines.push(Line {
                at,
                kind: LineKind::Part,
                step,
            });
            return;
        }
        let sub = group.and_then(|g| order.subassemblies.get(g));
        let mut step = match sub.filter(|sub| sub.members.first() == Some(&m)) {
            Some(sub) => self.bench_base(at, m, sub),
            None => self.part(at, m, group),
        };
        self.with_what_is_on(m, &mut step);
        self.lines.push(Line {
            at,
            kind: LineKind::Part,
            step,
        });
        let mut pending: Vec<_> = self
            .fastening
            .iter()
            .filter(|f| f.bench && f.at == at)
            .map(|f| (f.holds.clone(), f.line()))
            .collect();
        for sub in order
            .subassemblies
            .iter()
            .rev()
            .filter(|sub| sub.members.last() == Some(&m))
        {
            // The innermost unit containing both sides takes this fitting.
            let (own, outer): (Vec<_>, Vec<_>) = pending
                .into_iter()
                .partition(|(holds, _)| holds.iter().all(|m| sub.members.contains(m)));
            self.lines.extend(own.into_iter().map(|(_, line)| line));
            pending = outer;
            let mut step = self.unit(at, sub);
            if self.link(m).is_some() || sub.parent.is_some() {
                step.place = Place::Bench;
            }
            self.lines.push(Line {
                at,
                kind: LineKind::Group,
                step,
            });
        }
        self.lines.extend(pending.into_iter().map(|(_, line)| line));
    }

    /// The first member of a group that is put together on its own.
    fn bench_base(&self, at: usize, m: usize, sub: &Subassembly) -> Step {
        let who: Vec<String> = sub
            .members
            .iter()
            .map(|&x| format!("`{}`", self.name(x)))
            .collect();
        // What it goes onto on the machine: bolts that hold it there come later, and join it too.
        let last = sub.members.last().and_then(|&x| self.place(x));
        let mut joins = sub.members.iter().flat_map(|&x| self.joins(x));
        let onto = joins.find(|&(_, o)| {
            !sub.members.contains(&o)
                && self.in_group(sub.parent, o)
                && self.place(o).zip(last).is_some_and(|(p, at)| p < at)
        });
        let onto = onto.map(|(_, o)| o);
        let begin = match who.as_slice() {
            // (With the nut of a bought part.)
            [one] => {
                format!("Take {one} on its own: it goes in later, with what is put on it before.")
            }
            _ => format!(
                "Pre-assemble {} on their own (they go in together later): start with `{}`.",
                who.join(", "),
                self.name(m)
            ),
        };
        let bought = |k: usize| self.bought_on(k, m, &sub.members);
        let threading = self.order.threadings.get(&m);
        let with = threading.map_or(&[][..], |th| &th.with);
        let first = put_on_first("The way in", with, &bought);
        let mut step = Step {
            place: Place::Bench,
            brings: vec![Come::onto(Item::Member(m), onto)],
            references: self.not_mounted(with),
            ..Step::said(begin + &first)
        };
        self.with_all_joints_brought(at, m, &mut step);
        step
    }

    /// How the group whose last member is at place `at` joins what is in: `(connector, member,
    /// other)`, but for what hardware of its own line joins.
    fn unit_joins(&self, at: usize, sub: &Subassembly) -> Vec<(usize, usize, usize)> {
        let mut joins: Vec<(usize, usize, usize)> = Vec::new();
        for e in self.graph.edges.iter().filter(|e| self.says_joint(e)) {
            for (x, other) in [(e.a, e.b), (e.b, e.a)] {
                let [from, by] = [x, other].map(|k| self.brought_by(k));
                let outside = sub.members.contains(&from)
                    && !sub.members.contains(&by)
                    && self.in_group(sub.parent, by);
                let is_in = self.place(by).is_some_and(|p| p < at);
                if outside && is_in && self.fastened(e.connector).is_none() {
                    joins.push((e.connector, x, other));
                }
            }
        }
        joins.sort_by_key(|&(c, x, o)| (rank(self.design, c), c, x, o));
        joins
    }

    /// A pre-assembled group goes in.
    fn unit(&mut self, at: usize, sub: &Subassembly) -> Step {
        let order = self.order;
        let name = |x: usize| self.name(x);
        let d = direction_words(sub.axis.map(|x| -x));
        // Threaded onto its path as one (or its track over the carriage), led by its base.
        let threaded = sub.members.first().and_then(|b| order.threadings.get(b));
        let mut joins = self.unit_joins(at, sub);
        joins.retain(|j| threaded.is_none_or(|th| th.connector != j.0));
        let threading = threaded.and_then(|th| self.threading_line(th, &sub.members));
        let what = group_name(&sub.members, &name);
        let items = self.motions.group(&sub.members);
        // A CARRIER GROUP goes in as one through the closing member; what it is fastened
        // to outside the group comes with the home stroke, as a single guide's does.
        let carrier = order
            .carries
            .iter()
            .find(|c| carrier_groups(c).contains(&sub.members));
        let closer = order
            .carries
            .iter()
            .find(|c| sub.members.contains(&c.closer));
        let path = sub
            .path
            .as_ref()
            .or_else(|| sub.members.first().and_then(|b| order.rigid_paths.get(b)));
        let held = |c: &Carry| scale(sub.axis, c.stroke);
        let mut step = match (closer, carrier) {
            (Some(c), _) => Step {
                stages: vec![vec![Move::coming(items, sub.axis, held(c))]],
                ..Step::said(self.carry_closer_line(c, &what, &d))
            },
            (None, Some(c)) => Step {
                stages: vec![vec![Move::coming(items, sub.axis, held(c))]],
                ..Step::said(self.carry_guide_line(c, &what, &d, &sub.members))
            },
            (None, None) => match (threading, path) {
                (Some(line), _) => Step {
                    stages: self.motions.unit_threading(&sub.members),
                    ..Step::said(line)
                },
                (None, None)
                    if sub.axis == [0.; 3]
                        && (sub.parent.is_some() || sub.members.first() == Some(&0)) =>
                {
                    Step::about(
                        format!("Keep {what} as one unit for the base of the next assembly."),
                        items,
                    )
                }
                (None, None) => Step {
                    stages: vec![vec![Move::coming(items, sub.axis, [0.0; 3])]],
                    ..Step::said(format!("Insert {what} as one unit, moving {d}."))
                },
                (None, Some(path)) => Step {
                    stages: self.motions.group_path(&sub.members, path),
                    ..Step::said(rigid_path_line(&format!("{what} as one unit"), path, &name))
                },
            },
        };
        if sub.path.is_some() && {
            let clusters = crate::retention::rigid_clusters(self.design, self.graph);
            sub.members
                .windows(2)
                .any(|p| clusters.get(p[0]) != clusters.get(p[1]))
        } {
            step.text
                .insert_str(0, "Hold the loose members of the group together by hand. ");
        }
        if let Some(c) = closer {
            self.with_relaxed_springs(&mut step, c);
        }
        let with = threaded.map_or(&[][..], |th| &th.with);
        let on_it = |k: usize| sub.members.contains(&k) || with.contains(&k);
        let glued = |e: &crate::assembly::AssemblyEdge| {
            on_it(e.a) && on_it(e.b) && self.kind(e.connector) == Some(ConnectorKind::Glued)
        };
        if (carrier.is_some() || threaded.is_some()) && self.graph.edges.iter().any(glued) {
            step.text
                .insert_str(0, "Allow the group's adhesive joints to cure. ");
        }
        match carrier {
            Some(c) => {
                if carrier_groups(c).last() == Some(&sub.members) {
                    self.carry_home(c, &d, at, &mut step);
                }
            }
            None => {
                for (c, x, o) in joins {
                    let more = also(self.design, self.graph, c, x, o, &name);
                    step.text.push_str(&format!(" {more}."));
                    step.references.extend(self.not_mounted(&[x, o]));
                }
            }
        }
        step
    }

    /// Whether the part `m` only lies in the place `o`, like a washer: it is made, so it has no panel nut of its
    /// own, and none is drawn.
    fn only_lies(&self, c: usize, m: usize, o: usize) -> bool {
        let shape = |m: usize| self.graph.parts[m].shape;
        self.kind(c) == Some(ConnectorKind::PanelMount)
            && self.fastened(c).is_none()
            && self.design.is_place(shape(o))
            && !self.design.is_environment(shape(m))
    }

    /// How a member goes to a placed one: [`action`], but for what its hardware's own line says.
    fn action(&self, c: usize, m: usize, o: usize) -> String {
        let name = |x: usize| self.name(x);
        match (self.fastened(c), self.kind(c)) {
            (Some(f), Some(ConnectorKind::PanelMount)) => {
                let (who, onto) = (self.name(m), self.name(o));
                let nut = if f.before_its_part {
                    ", into its nut, and tighten it"
                } else {
                    ""
                };
                let is_part = |e: &crate::assembly::AssemblyEdge| e.connector == c && e.b == m;
                if self.graph.edges.iter().any(is_part) {
                    format!("Mount `{who}` through `{onto}`{nut}")
                } else {
                    format!("Put `{who}` over `{onto}`{nut}")
                }
            }
            (Some(_), Some(_)) => format!("Place `{}` on `{}`", self.name(m), self.name(o)),
            _ if self.only_lies(c, m, o) => {
                format!("Put `{}` in place in `{}`", self.name(m), self.name(o))
            }
            _ => action(self.design, self.graph, c, m, o, &name),
        }
    }

    /// Member `m` at place `at` goes in, onto what is there of its own `group`.
    fn part(&self, at: usize, m: usize, group: Option<usize>) -> Step {
        let (design, graph, order) = (self.design, self.graph, self.order);
        let name = |x: usize| self.name(x);
        // The connectors to parts already placed, and to parts that come later — inside a
        // pre-assembled group only to its own members (it joins the rest as one unit).
        let mut now: Vec<(usize, usize)> = Vec::new(); // (connector, other member)
        let mut later: Vec<(usize, usize)> = Vec::new(); // (when the later partner comes in, the step reference for it)
                                                         // The bought parts that are on a threaded unit before its own parts go on.
        let base = group.and_then(|g| order.subassemblies.get(g)?.members.first());
        let bought = base.and_then(|b| order.threadings.get(b));
        let bought = bought.map_or(&[][..], |th| &th.with);
        for (c, other) in self.joins(m) {
            if bought.contains(&other) {
                // (`attach` is no step: it only says where a bought part is. One that does not fix
                // the two to each other may lead to a bought part on what stands.)
                let rigid = |k| k != ConnectorKind::Attach && crate::retention::is_rigid(k);
                if self.kind(c).is_some_and(rigid) {
                    now.push((c, other));
                }
                continue;
            }
            // (What goes in when the machine stands in its place finds that there.)
            if self.is_there(other, at) && self.kind(c) != Some(ConnectorKind::Attach) {
                now.push((c, other));
                continue;
            }
            // What is not mounted comes with the part that it is on: the later of the two says it.
            let not_mounted = self.is_reference(other);
            if not_mounted && !self.says_joint_to(c, other) {
                continue;
            }
            let by = self.brought_by(other);
            if !self.in_group(group, by) {
                continue;
            }
            match self.place(by) {
                _ if not_mounted && by == m => now.push((c, other)),
                Some(p) if p < at => now.push((c, other)),
                Some(p) if group.is_some() => later.push((p, p)),
                Some(p) => later.push(self.entry(p)),
                None => {}
            }
        }
        let placed: Vec<usize> = now.iter().map(|&(_, o)| o).collect();
        let dir = order
            .withdrawals
            .get(m)
            .copied()
            .flatten()
            .map(|w| direction_words([-w[0], -w[1], -w[2]]));
        // An L-shaped path: in along the reversed second leg, then the first leg reversed.
        let pre = order.withdrawal_pre.get(m).copied().flatten();
        let mut parts = Vec::new();
        if let Some(path) = order.fastener_paths.get(&m) {
            let vector = |v: [f64; 3]| format!("({:.6}, {:.6}, {:.6})", v[0], v[1], v[2]);
            let poses = path
                .poses
                .iter()
                .rev()
                .map(|pose| {
                    format!(
                        "{} mm at {:.6}°",
                        vector(pose.offset),
                        pose.angle.to_degrees(),
                    )
                })
                .collect::<Vec<_>>()
                .join(" → ");
            parts.push(format!(
                "Bring `{}` in tilted. Rotate about axis {} through {} mm while following the offsets from the seated pose. {poses}.",
                name(m), vector(path.axis), vector(path.pivot),
            ));
        }
        // (A pre-assembled group's own path is kept under its base, whose line is written
        // above: any other member of it was turned in on the bench.)
        if let Some(path) = order.rigid_paths.get(&m) {
            parts.push(rigid_path_line(&format!("`{}`", name(m)), path, &name));
        }
        let spring = order
            .spring_steps
            .iter()
            .find(|s| s.closer == m && s.action == MountAction::CompressCoil);
        let moving = match (dir, pre, spring) {
            (Some(d), _, Some(s)) => {
                self.against_coil(m, s, &d, &mut now, &mut parts);
                String::new()
            }
            (Some(d), Some((a, l)), _) => format!(
                ", moving {d}, then {} mm {} into place",
                fmt(l),
                direction_words([-a[0], -a[1], -a[2]])
            ),
            (Some(d), None, _) => format!(", moving {d}"),
            _ => String::new(),
        };
        // A carriage threaded in along its path from an open end, or its track over it.
        let threaded = order.threadings.get(&m);
        // What the words below fix something to, that is no step's own.
        let with = threaded.map_or(&[][..], |th| &th.with);
        let others = now.iter().map(|&(_, o)| o);
        let brought = self.joins_brought(at, m, false);
        let others = others.chain(brought.iter().flat_map(|&(_, x, o)| [x, o]));
        let others: Vec<usize> = others.chain(with.iter().copied()).collect();
        let references = self.not_mounted(&others);
        // The primary action: the strongest connector to a placed part (the one a threaded part
        // is led by, of several paths it rides).
        let led = |c: usize| threaded.is_some_and(|th| th.connector == c);
        // (Not to what it brings itself.)
        let own = |o: usize| self.brought_by(o) == m;
        now.sort_by_key(|&(c, o)| (own(o), rank(design, c), !led(c), c, o));
        let onto = now.iter().map(|&(_, o)| o);
        let onto = onto.chain(placed.iter().copied());
        let onto = onto.map(|o| self.brought_by(o)).filter(|&o| o != m);
        // (On the bench it goes along with the base when nothing there holds it yet.)
        let onto = onto
            .filter(|&o| self.place(o).is_some())
            .chain(base.copied())
            .next();
        let is_dovetail = |c: usize| matches!(self.kind(c), Some(ConnectorKind::Dovetail { .. }));
        // A part slid into dovetail sockets: one sentence for all its tails into one part, then
        // the screws / bolts that hold the slide.
        let dovetail_onto = now
            .first()
            .filter(|&&(c, _)| is_dovetail(c))
            .map(|&(_, o)| o);
        for (i, &(c, o)) in now.iter().enumerate() {
            if i == 0 {
                let threading = threaded.filter(|th| th.connector == c);
                let line = threading.and_then(|th| self.threading_line(th, &[m]));
                let first = || put_on_first("The way in", with, &|k| format!("`{}`", name(k)));
                parts.push(match line {
                    Some(line) => line + &first(),
                    None => {
                        let hold = match self.only_lies(c, m, o) {
                            true => ", and hold it there until something else holds it",
                            false => "",
                        };
                        format!("{}{moving}{hold}.", self.action(c, m, o))
                    }
                });
            } else if dovetail_onto == Some(o) && is_dovetail(c) {
                continue;
            } else if dovetail_onto.is_some()
                && matches!(
                    self.kind(c),
                    Some(
                        ConnectorKind::Bolted { .. }
                            | ConnectorKind::BoltedWithWasher { .. }
                            | ConnectorKind::Screw { .. }
                    )
                )
            {
                let fix = match self.kind(c) {
                    Some(ConnectorKind::Screw { .. }) => "screw",
                    _ => "bolt",
                };
                parts.push(format!(
                    "Then {fix} `{}` to `{}`: that holds the tail in its socket.",
                    name(m),
                    name(o)
                ));
            } else if self.fastened(c).is_none() {
                parts.push(format!("{}.", also(design, graph, c, m, o, &name)));
            }
        }
        if now.is_empty() && spring.is_none_or(|s| s.guide_entries.is_empty()) {
            // A held closing member: its spring step already says how long it is held.
            let held = order
                .spring_steps
                .iter()
                .any(|s| s.closer == m && s.held_until.is_some());
            let first_later = later
                .iter()
                .min()
                .map(|&(_, reference)| reference)
                .filter(|_| !held);
            let supported = order.spring_steps.iter().any(|s| {
                s.seat == m
                    && matches!(
                        s.action,
                        MountAction::CompressPrintedCoil
                            | MountAction::CompressDisc
                            | MountAction::CompressWave
                            | MountAction::CompressCoil
                    )
            });
            parts.push(match first_later {
                Some(_) if supported => format!("Put `{}` in place{moving}. Keep its first seat on its support during compression.", name(m)),
                Some(p) => format!(
                    "Put `{}` in place{moving}, and hold it there: nothing holds it until step \u{0}{p}\u{0}.",
                    name(m)
                ),
                None => format!("Put `{}` in place{moving}.", name(m)),
            });
        }
        for (c, x, o) in brought {
            parts.push(format!("{}.", also(design, graph, c, x, o, &name)));
        }
        // Bolts that would be in the way of a part first go in after it.
        let loose = |&(c, _): &(usize, usize)| {
            let later = |f: &&Fastening| !f.bench && !f.before_its_part && f.at > at;
            self.fastened(c).filter(later)
        };
        let waits: Vec<_> = now.iter().map(loose).collect();
        if let Some(until) = waits.iter().flatten().map(|f| (f.at, f.number)).min() {
            if waits.iter().all(Option::is_some) {
                parts.push(format!(
                    "Hold it there: nothing holds it until step \u{0}{}\u{0}.",
                    until.1
                ));
            }
        }
        if let Some(off) = self.motions.displaced(m) {
            let len = (off[0] * off[0] + off[1] * off[1] + off[2] * off[2]).sqrt();
            let u = [off[0] / len, off[1] / len, off[2] / len];
            parts.push(format!(
                "It goes in {} mm {} its final place (it is moved there in a later step).",
                fmt(len),
                offset_words(u)
            ));
        }
        Step {
            text: parts.join(" "),
            place: match group {
                Some(_) => Place::Bench,
                None => Place::Machine,
            },
            brings: vec![Come::onto(Item::Member(m), onto)],
            references,
            stages: self.motions.member(m, |o| placed.contains(&o)),
        }
    }

    /// The maneuvers' undo steps, last maneuver first at the same place.
    fn undo_lines(&mut self) {
        for (i, mv) in self.order.maneuvers.iter().enumerate().rev() {
            // The undo of one that came after `k` removals goes right after the place `r − k`.
            let at = self.mounted().saturating_sub(mv.after_removed);
            let who: Vec<String> = mv
                .members
                .iter()
                .map(|&m| format!("`{}`", self.name(m)))
                .collect();
            let back = [-mv.axis[0], -mv.axis[1], -mv.axis[2]];
            let how = match self.kind(mv.connector) {
                Some(ConnectorKind::Rest { .. }) => {
                    let onto = self
                        .graph
                        .edges
                        .iter()
                        .find(|e| e.connector == mv.connector)
                        .map(|e| format!("`{}`", self.name(e.a)))
                        .unwrap_or_default();
                    format!(" until it rests on {onto}")
                }
                Some(ConnectorKind::Slide { .. } | ConnectorKind::Rail { .. }) => {
                    " along its guides".into()
                }
                _ => String::new(),
            };
            let text = format!(
                "Move {} together {} mm {}{how}.",
                who.join(", "),
                fmt(mv.distance),
                direction_words(back)
            );
            self.lines.push(Line {
                at,
                kind: LineKind::Undo(i),
                step: Step {
                    stages: self.motions.undo(i),
                    ..Step::said(text)
                },
            });
        }
    }

    /// All lines in their order, their references to each other as step numbers.
    fn numbered(&mut self) -> Vec<Step> {
        // Stable order: by assembly position; a part's line before an undo at the same place, and
        // hardware between the undo steps it went in between. A chain goes in after what was
        // fastened to its links on the bench, before or after they were snapped together, and
        // before what goes in after it.
        let last = self.order.maneuvers.len();
        let end = self.order.order.len().saturating_sub(1);
        let chain_at = if crate::insertion::has_stated_order(self.design, self.graph) {
            self.lines
                .iter()
                .find(|line| matches!(line.kind, LineKind::Chain))
                .map(|line| line.at)
        } else {
            (!self.links.is_empty()).then_some(end)
        };
        let on_links: Vec<_> = self
            .fastening
            .iter()
            .filter(|f| f.holds.iter().any(|&m| self.link(m).is_some()))
            .map(|f| f.number)
            .collect();
        let fastened = self.fastening.iter();
        let later = fastened.filter(|f| f.holds.iter().any(|&m| self.loaded_later(m)));
        let later: Vec<usize> = later.map(|f| f.number).collect();
        self.lines.sort_by_key(|line| {
            let step = match line.kind {
                LineKind::Part | LineKind::Group => (0, 0),
                LineKind::Hardware {
                    bench: true,
                    number,
                    ..
                } if chain_at != Some(line.at) || on_links.contains(&number) => {
                    (0, 2 * usize::from(later.contains(&number)))
                }
                LineKind::Snapped => (0, 1),
                LineKind::IntoPlace { displaced: None } => (4, 0),
                LineKind::Hardware { .. } | LineKind::IntoPlace { .. }
                    if chain_at == Some(line.at) =>
                {
                    (3, 0)
                }
                LineKind::Hardware { displaced, .. }
                | LineKind::IntoPlace {
                    displaced: Some(displaced),
                } => (1, 2 * (last - displaced.min(last))),
                LineKind::Undo(i) => (1, 2 * (last - i) - 1),
                LineKind::Chain => (2, 0),
                LineKind::Closing => (2, 1),
                LineKind::Running => (2, 2),
            };
            (line.at, step)
        });
        let springs = self.spring_lines();
        let line_kind: Vec<LineKind> = self.lines.iter().map(|l| l.kind).collect();
        // (A preload is released before the machine is set into its place, where nothing goes in after that
        // but what goes into the place.)
        let into_place = |k: &LineKind| matches!(k, LineKind::IntoPlace { .. });
        let there = line_kind.iter().position(into_place);
        let there = there.map(|i| (i, self.lines[i].at));
        let parts = self.order.order.len();
        let at = |i: usize, at: usize| match there {
            Some((first, there)) if i >= first && at == there => {
                (if at == end { parts } else { at }, 3)
            }
            _ => (at, 1),
        };
        let lines = self.lines.drain(..).enumerate();
        let lines = lines.map(|(i, l)| (at(i, l.at), Some(i), l.step));
        let mut indexed: Vec<_> = lines
            .map(|((p, phase), i, step)| (p, phase, i, step))
            .collect();
        let releases = self.releases.drain(..);
        indexed.extend(releases.map(|(at, step)| (at, 2, None, step)));
        indexed.extend(
            springs
                .into_iter()
                .map(|(at, when, step)| (at, when, None, step)),
        );
        indexed.sort_by_key(|(p, phase, i, _)| (*p, *phase, *i));
        // The final step number of each part's line (the ground is step 1).
        let r = self.mounted();
        let mut number: Vec<usize> = vec![0; 2 * self.order.order.len() + self.fastening.len()];
        for (k, (p, _, i, _)) in indexed.iter().enumerate() {
            let slots = match i.and_then(|i| line_kind.get(i)) {
                Some(LineKind::Part) => vec![*p],
                Some(LineKind::Group) => vec![r + 1 + *p],
                Some(LineKind::Hardware { number, .. }) => vec![*number],
                // Every part of the chain is in with the chain.
                Some(LineKind::Chain) => {
                    let chained = self.links.iter().flatten();
                    chained.filter_map(|&m| self.place(m)).collect()
                }
                _ => Vec::new(),
            };
            for slot in slots {
                if let Some(n) = number.get_mut(slot) {
                    *n = k + 2;
                }
            }
        }
        let with_numbers = |text: &str| {
            let mut out = String::new();
            for (i, piece) in text.split('\u{0}').enumerate() {
                if i % 2 == 0 {
                    out.push_str(piece);
                } else {
                    let p: usize = piece.parse().unwrap_or(0);
                    out.push_str(&number.get(p).copied().unwrap_or(p + 1).to_string());
                }
            }
            out
        };
        let brings = |step: &Step| match step.place {
            Place::Bench => step.brings.iter().map(|c| self.on_the_bench(*c)).collect(),
            _ => step.brings.clone(),
        };
        let steps = indexed.into_iter().map(|(_, _, _, step)| Step {
            text: with_numbers(&step.text),
            brings: brings(&step),
            ..step
        });
        steps.collect()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn bench_bolt_after_the_chain_stays_after_closing() {
        let d = Design::default();
        let g = crate::assembly::build_graph(&d);
        let solved = crate::assembly::solve(&d, &g);
        let order = InsertionOrder {
            order: vec![0, 1],
            ..Default::default()
        };
        let mut writer = Writer::new(&d, &g, &solved, &order);
        writer.links = vec![vec![1]];
        // An external fitting at the position of the final link was inserted after closure.
        for (kind, text) in [
            (
                LineKind::Hardware {
                    number: 4,
                    displaced: 0,
                    bench: true,
                },
                "post bolt",
            ),
            (LineKind::Chain, "lower"),
            (LineKind::Closing, "close"),
        ] {
            writer.lines.push(Line {
                at: 1,
                kind,
                step: Step::said(text.into()),
            });
        }
        let lines: Vec<_> = writer.numbered().into_iter().map(|s| s.text).collect();
        assert_eq!(lines, ["lower", "close", "post bolt"]);
    }
}
