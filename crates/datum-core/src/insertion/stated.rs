//! A prescribed walk of the located dismantler. Indices in a bench state
//! are the indices of the full machine, including the hardware after its parts.
use super::*;
use crate::ir::{Leg, ShapeId, Step, StepMember};
use crate::span::Span;
use crate::spring_mount::Scene;

pub fn applies(design: &Design, graph: &AssemblyGraph) -> bool {
    design
        .stated_orders
        .iter()
        .any(|o| graph.groups.contains(&o.root))
}

fn root_of(d: &Design, graph: &AssemblyGraph) -> Option<ShapeId> {
    graph
        .groups
        .iter()
        .rev()
        .copied()
        .find(|r| d.manufacturing.assemblies.contains(r))
}

pub(crate) fn validate_steps(
    d: &Design,
    graph: &AssemblyGraph,
    span: Span,
) -> Result<(), (String, Span)> {
    if !applies(d, graph) {
        return Ok(());
    }
    let root = root_of(d, graph);
    let chain = crate::ride_assembly::chain_links(d, graph);
    let mut listed = false;
    let orders = d
        .stated_orders
        .iter()
        .filter(|o| graph.groups.contains(&o.root));
    let mut given = BTreeMap::new();
    for (owner, step) in orders.flat_map(|o| o.members.iter().map(move |step| (o.root, step))) {
        if let StepMember::Chain(ids) = &step.member {
            if Some(owner) != root {
                return Err(("cannot certify installing a chain on the bench and moving it in a group. Put the link list in the outer assembly".into(),step.span));
            }
            let links = chain.iter().filter_map(|l| l.first());
            let expected = links.map(|&m| graph.parts[m].shape);
            let mut all: BTreeSet<_> = chain
                .iter()
                .flatten()
                .map(|&m| graph.parts[m].shape)
                .collect();
            let actual: Vec<_> = ids
                .iter()
                .map(|id| d.seated.get(id).copied().unwrap_or(*id))
                .collect();
            if listed
                || !actual.iter().copied().take(chain.len()).eq(expected)
                || !actual.iter().all(|id| all.remove(id))
                || !all.is_empty()
            {
                return Err(("give the complete list of ride links in chain order, followed by any parts they carry".into(), step.span));
            }
            listed = true;
        }
        for &(id, at) in &step.springs {
            if given.insert(id.0, at).is_some() {
                return Err((format!("spring #{} occurs in two groups", id.0), at));
            }
        }
    }
    if !chain.is_empty() && !listed {
        return Err(("give the ride's links as one list in `steps:`".into(), span));
    }
    if d.spring_sites.is_empty() {
        return Ok(());
    }
    let bindings = crate::spring::SpringBindings::new(d, graph);
    let benches: Vec<BTreeSet<_>> = graph
        .groups
        .iter()
        .copied()
        .filter(|id| Some(*id) != root && d.manufacturing.assemblies.contains(id))
        .map(|id| {
            crate::assembly::leaf_members(d, id)
                .into_iter()
                .map(|leaf| d.seated.get(&leaf).copied().unwrap_or(leaf))
                .collect()
        })
        .collect();
    for (i, site) in d.spring_sites.iter().enumerate() {
        if let Ok(Some(ends)) = bindings.resolve(site) {
            for group in &benches {
                let inside =
                    |m: usize| graph.parts.get(m).is_some_and(|p| group.contains(&p.shape));
                if inside(0) {
                    continue;
                }
                if inside(ends.a) && inside(ends.b) {
                    return Err((format!("cannot certify a moving bench group with loaded spring #{i}. Install its closing part in the outer order"), site.span));
                }
                if inside(ends.b) {
                    return Err((format!("cannot close spring #{i} between groups by moving a whole group. Give its closing part a separate step"), site.span));
                }
            }
            if matches!(site.mount, crate::spring::SpringMount::Flexure { .. }) {
                return Err((format!("spring #{i} is part of a living-hinge print and has no separate mounting step"), site.span));
            }
            if given.remove(&i).is_none() {
                let site_id = crate::spring::SpringSiteId(i);
                let name = graph
                    .groups
                    .iter()
                    .find_map(|r| d.assembly_springs.get(r)?.get(&site_id));
                let put =
                    name.map_or_else(|| "its SpringSite".to_string(), |name| format!("`{name}`"));
                return Err((format!("spring #{i} is missing from `steps:`. Put {put} immediately before the closing member"), site.span));
            }
        }
    }
    if let Some((i, at)) = given.into_iter().next() {
        return Err((
            format!("spring #{i} has no pair of seats in this assembly"),
            at,
        ));
    }
    Ok(())
}

struct Walk<'a, 'g, B> {
    geom: &'a LocatedGeom<'g>,
    solved: &'a SolveResult,
    backend: &'a mut B,
    judge: Judge,
    state: Dismantling,
    result: InsertionOrder,
    names: Vec<String>,
    bench_hardware: BTreeSet<usize>,
    solids: crate::mounting_pose::Solids<'g>,
    benches: Vec<Bench>,
    springs: Option<Box<SpringSearch<'a>>>,
    search: OrderSearch,
    collars: &'a [links::Park],
    releases: BTreeMap<usize, usize>,
}

#[derive(Clone)]
struct Entry {
    step: Step,
    number: usize,
    members: Vec<usize>,
}

impl Entry {
    fn is_group(&self, design: &Design) -> bool {
        self.members.len() > 1
            || matches!(self.step.member, StepMember::Part(id) if design.manufacturing.assemblies.contains(&id))
    }
}

struct Bench {
    stated: bool,
    entries: Vec<Entry>,
    fittings: Vec<usize>,
}

struct Start {
    pose: crate::assembly::Transform,
    turning: Option<usize>,
}

enum Job {
    Scope(ShapeId, Option<usize>),
    Move(Entry, Option<usize>),
    Choose(Vec<Entry>, Option<usize>),
    Restore(Vec<bool>, usize),
}

fn unknown(what: &str) -> InsertionOrder {
    InsertionOrder {
        outcome: OrderOutcome::Indeterminate,
        detail: format!("stated order is indeterminate: {what}"),
        ..Default::default()
    }
}

pub(super) fn check(
    geom: &LocatedGeom<'_>,
    solved: &SolveResult,
    search: OrderSearch,
    springs: Option<Box<SpringSearch<'_>>>,
    collars: &[links::Park],
    backend: &mut impl GeometryBackend,
) -> InsertionOrder {
    let n = geom.graph.parts.len();
    let mut walk = Walk {
        geom,
        solved,
        backend,
        judge: Judge::new(geom, search),
        state: Dismantling::new(geom.everything()),
        bench_hardware: BTreeSet::new(),
        names: crate::assembly::member_display_names(geom.design, geom.graph),
        solids: crate::mounting_pose::Solids::new(geom.design),
        benches: Vec::new(),
        springs,
        search,
        collars,
        releases: BTreeMap::new(),
        result: InsertionOrder {
            withdrawals: vec![None; n],
            withdrawal_pre: vec![None; n],
            joint_ways: geom.joint_ways(&[]),
            ..Default::default()
        },
    };
    let Some(root) = root_of(geom.design, geom.graph) else {
        return unknown("cannot identify the assembly");
    };
    let mut jobs = vec![Job::Scope(root, None)];
    while let Some(job) = jobs.pop() {
        let next = match job {
            Job::Scope(root, parent) => walk.scope(root, parent, &mut jobs),
            Job::Move(entry, parent) => walk.remove(entry, parent, &mut jobs),
            Job::Choose(mut entries, parent) => {
                let mut selected = None;
                let start = jobs.len();
                for (i, entry) in entries.iter().enumerate().skip(1) {
                    let before = walk.state.clone();
                    if walk.remove(entry.clone(), parent, &mut jobs).is_ok() {
                        selected = Some(i);
                        break;
                    }
                    walk.state = before;
                }
                let Some(i) = selected else {
                    return unknown("no way found to mount the groups together");
                };
                entries.remove(i);
                let next = if entries.len() == 1 {
                    Job::Move(entries.remove(0), parent)
                } else {
                    Job::Choose(entries, parent)
                };
                jobs.insert(start, next);
                Ok(())
            }
            Job::Restore(out, id) => {
                walk.settle();
                let sub = &mut walk.result.subassemblies[id];
                let ground = sub.members.contains(&0);
                let count = sub.members.len() - usize::from(ground);
                let Some(start) = walk.state.removed.len().checked_sub(count) else {
                    return unknown("a bench member has no mounting step");
                };
                sub.members = ground
                    .then_some(0)
                    .into_iter()
                    .chain(walk.state.removed[start..].iter().rev().copied())
                    .collect();
                walk.state.present = out;
                Ok(())
            }
        };
        if let Err(why) = next {
            return walk.failure(why);
        }
    }
    walk.settle();
    let (order, hardware, _) = walk.state.mounted();
    if geom
        .hardware()
        .any(|h| walk.state.present[h] && !geom.aboard.goes_along(h))
        || !geom.steps(&walk.state.present).is_empty()
    {
        return unknown("a member or fastening has no step");
    }
    let detail = order_detail(&order_excluding_ground(&order));
    walk.result.detail.insert_str(0, &detail);
    if !crate::ride_assembly::chain_links(geom.design, geom.graph).is_empty()
        && walk.result.chain_ways.is_empty()
    {
        return unknown("the chain has no verified mounting step");
    }
    if let Some(springs) = &walk.springs {
        let steps = &mut walk.result.spring_steps;
        if steps.len() != springs.scene.site_count() {
            return unknown("a spring has no verified mounting step");
        }
        steps.reverse();
        finish_holds(steps, &walk.releases, &order, &mut walk.result.detail);
    }
    walk.result.order = order;
    walk.result.hardware = hardware;
    walk.result
}

fn hardware_way(
    g: &LocatedGeom<'_>,
    springs: Option<&mut SpringSearch<'_>>,
    judge: &mut Judge,
    backend: &mut impl GeometryBackend,
    h: usize,
    present: &[bool],
) -> Result<Option<usize>, crate::Diagnostic> {
    match springs {
        Some(search) => search.hardware_way(backend, present, h),
        None => Ok(judge.first_clear(g, backend, h, present)),
    }
}

enum Obstruction {
    Rigid(rigid_path::Stop),
    Spring(Failure),
}

impl From<rigid_path::Stop> for Obstruction {
    fn from(stop: rigid_path::Stop) -> Self {
        Self::Rigid(stop)
    }
}

struct Failure {
    at: Option<(usize, Span)>,
    detail: String,
    blocked: bool,
}
fn missing(why: &str) -> Failure {
    Failure {
        at: None,
        detail: why.into(),
        blocked: false,
    }
}

impl<B: GeometryBackend> Walk<'_, '_, B> {
    fn settle(&mut self) {
        // A fastening must stay at the state where its spring clearance and release were checked.
        if self.springs.is_none() {
            self.state.settle(self.geom, &mut self.judge, self.backend);
        }
    }

    fn failure(&self, why: Failure) -> InsertionOrder {
        let Some((m, span)) = why.at else {
            return unknown(&why.detail);
        };
        if !why.blocked {
            return unknown(&why.detail);
        }
        let d = crate::Diagnostic::error(&why.detail, span).with_code("E0615");
        InsertionOrder {
            outcome: OrderOutcome::StatedBlocked,
            detail: why.detail,
            blocked: vec![m],
            chain_diagnostics: vec![d],
            ..Default::default()
        }
    }

    /// Reuse a translated bench only when the solids, relative poses, allowed
    /// directions, stated legs and located fasteners match.
    fn repeat_bench(&mut self, entries: &[Entry], stated: bool) -> bool {
        let g = self.geom;
        let fittings: Vec<_> = g.hardware().filter(|&h| self.state.present[h]).collect();
        if self.state.present.iter().filter(|&&p| p).count() != entries.len() + fittings.len()
            || entries.iter().any(|e| {
                e.members.len() != 1
                    || !advanced::plain(g, e.members[0])
                    || !matches!(e.step.member, StepMember::Part(id) if !g.design.manufacturing.assemblies.contains(&id))
            })
            || g.graph.edges.iter().any(|e| {
                self.state.present[e.a]
                    && self.state.present[e.b]
                    && !matches!(
                        g.design.connectors[e.connector].kind,
                        ConnectorKind::Glued
                            | ConnectorKind::Bolted { .. }
                            | ConnectorKind::BoltedWithWasher { .. }
                    )
            })
        {
            return false;
        }
        let shape = |m: usize| g.graph.parts[m].shape;
        for old in &self.benches {
            let previous = &old.entries;
            if old.stated != stated
                || previous.len() != entries.len()
                || old.fittings.len() != fittings.len()
            {
                continue;
            }
            let mut shift = None;
            let mut matched = BTreeMap::new();
            let same = previous.iter().zip(entries).all(|(a, b)| {
                let (x, y) = (a.members[0], b.members[0]);
                let Some((at, to)) = self.solved.placement(x).zip(self.solved.placement(y)) else {
                    return false;
                };
                let delta: [f64; 3] = std::array::from_fn(|i| to.trans[i] - at.trans[i]);
                let axes = |m: usize| g.cands[m].iter().map(|c| c.axis);
                matched.insert(x, y);
                at.rot == to.rot
                    && *shift.get_or_insert(delta) == delta
                    && a.step.legs == b.step.legs
                    && axes(x).eq(axes(y))
                    && self.solids.same_part(shape(x), shape(y))
            });
            if !same {
                continue;
            }
            let Some(delta) = shift else { continue };
            let edge = |connector| g.graph.edges.iter().find(|e| e.connector == connector);
            let same = old.fittings.iter().zip(&fittings).all(|(&x, &y)| {
                let Some((a, b)) = g.item(x).zip(g.item(y)) else {
                    return false;
                };
                let Some((ea, eb)) = edge(a.connector).zip(edge(b.connector)) else {
                    return false;
                };
                a.members
                    .iter()
                    .zip(b.members)
                    .all(|(m, n)| matched.get(m) == Some(&n))
                    && a.same_seat(b, delta)
                    && self.solids.same_connector((g.graph, ea), (g.graph, eb))
            });
            if !same {
                continue;
            }
            matched.extend(old.fittings.iter().copied().zip(fittings.iter().copied()));
            let Some(pieces) = self.state.bench_copy(g, &matched) else {
                continue;
            };
            for (&m, &next) in matched.iter().filter(|(m, _)| **m < g.graph.parts.len()) {
                self.result.withdrawals[next] = self.result.withdrawals[m];
                if let Some(mut path) = self.result.rigid_paths.get(&m).cloned() {
                    path.pivot = std::array::from_fn(|i| path.pivot[i] + delta[i]);
                    self.result.rigid_paths.insert(next, path);
                }
            }
            for piece in pieces {
                self.take_on_bench(piece);
            }
            return true;
        }
        self.benches.push(Bench {
            stated,
            entries: entries.to_vec(),
            fittings,
        });
        false
    }

    fn take_on_bench(&mut self, piece: Piece) {
        let g = self.geom;
        match piece {
            Piece::Member(m, k) => {
                self.state.take(g, m, k);
                if let Some(k) = k {
                    self.result.withdrawals[m] = Some(g.cands[m][k].axis);
                }
            }
            Piece::Hardware(h, k) => self.state.take_bench_hardware(g, h, k, 0),
        }
    }

    fn scope(
        &mut self,
        root: ShapeId,
        parent: Option<usize>,
        jobs: &mut Vec<Job>,
    ) -> Result<(), Failure> {
        let g = self.geom;
        let d = g.design;
        let plan = d.stated_orders.iter().find(|o| o.root == root);
        let shape = d
            .shapes
            .get(root.0)
            .ok_or_else(|| missing("group has no geometry"))?;
        let steps = match plan {
            Some(plan) => plan.members.clone(),
            None => shape
                .inputs
                .iter()
                .map(|&member| Step {
                    member: StepMember::Part(member),
                    springs: vec![],
                    legs: vec![],
                    span: shape.span,
                })
                .collect(),
        };
        let mut entries = Vec::new();
        let mut seen = BTreeSet::new();
        let mut next = 0;
        for step in steps {
            let number = next + step.springs.len();
            next = number + 1;
            let mut members = Vec::new();
            let leaves = match &step.member {
                StepMember::Part(id) => crate::assembly::leaf_members(d, *id),
                StepMember::Chain(links) => links.clone(),
            };
            for id in leaves {
                let built = d.seated.get(&id).copied().unwrap_or(id);
                let Some(m) = g.graph.parts.iter().position(|p| p.shape == built) else {
                    return Err(missing("member has no solved position"));
                };
                if !seen.insert(m) {
                    return Err(missing("member occurs in more than one group"));
                }
                if m == 0 || g.aboard.has_a_step(m) {
                    members.push(m);
                } else if !step.legs.is_empty()
                    && matches!(step.member, StepMember::Part(id) if !d.manufacturing.assemblies.contains(&id))
                {
                    return Err(missing(
                        "a member carried with another part cannot take a separate way",
                    ));
                }
            }
            if !members.is_empty() {
                entries.push(Entry {
                    step,
                    number,
                    members,
                });
            }
        }
        // A fitting inside a child is unavailable until we are on that child's bench.
        for h in g.hardware().filter(|&h| self.state.present[h]) {
            self.bench_hardware.remove(&h);
        }
        for e in entries.iter().filter(|e| e.is_group(d)) {
            let unit = g.bench_unit(&e.members, &self.state.present);
            self.bench_hardware
                .extend(unit.into_iter().filter(|&x| g.item(x).is_some()));
        }
        let Some(base) = entries.first().and_then(|e| e.members.first()).copied() else {
            return Err(missing("no ground part"));
        };
        if parent.is_some()
            && self.springs.is_none()
            && !OrderPolicy::skip(d, g.graph)
            && self.repeat_bench(&entries, plan.is_some())
        {
            return Ok(());
        }
        if plan.is_none() && OrderPolicy::skip(d, g.graph) {
            self.result.outcome = OrderOutcome::NotChecked;
            for h in g.hardware().filter(|h| !self.bench_hardware.contains(h)) {
                self.state.present[h] = false;
            }
            // Descend into any specified child orders even on an unchecked bench.
            for mut entry in entries {
                entry.number = 0;
                jobs.push(Job::Move(entry, parent));
            }
            return Ok(());
        }
        if plan.is_none()
            && self.springs.as_ref().is_some_and(|s| {
                self.state
                    .present
                    .iter()
                    .enumerate()
                    .any(|(m, &there)| there && s.scene.installs(m))
            })
        {
            return Err(missing(
                "state the order of the group containing the spring seats",
            ));
        }
        if plan.is_none()
            && entries.len() > 1
            && entries
                .iter()
                .any(|e| e.members.len() > 1 || !advanced::plain(g, e.members[0]))
        {
            jobs.push(Job::Choose(entries, parent));
            return Ok(());
        }
        if plan.is_none() && entries.iter().all(|e| e.members.len() == 1) {
            let unit: Vec<_> = advanced::remaining(&self.state.present, &[]).collect();
            let mut bench = bench::Workbench::new(g, base, &unit, vec![]);
            if !bench.take_apart(self.backend) {
                return Err(missing("no mounting order found on the bench"));
            }
            for piece in bench.off {
                self.take_on_bench(piece);
            }
            if base != 0 {
                self.state.take(g, base, None);
            }
            return Ok(());
        }
        for entry in entries {
            jobs.push(Job::Move(entry, parent));
        }
        Ok(())
    }

    fn remove(
        &mut self,
        entry: Entry,
        parent: Option<usize>,
        jobs: &mut Vec<Job>,
    ) -> Result<(), Failure> {
        let g = self.geom;
        let m = entry.members[0];
        let StepMember::Part(part) = entry.step.member else {
            return self.chain(&entry, parent);
        };
        let full = self.springs.as_ref().map(|_| self.state.present.clone());
        let group = entry.is_group(g.design);
        let bench = group.then(|| g.bench_unit(&entry.members, &self.state.present));
        let held = if let Some(unit) = &bench {
            g.holding(&entry.members, &self.state.present)
                .into_iter()
                .filter(|h| !unit.contains(h))
                .collect()
        } else {
            g.fittings(m, &self.state.present)
        };
        let mut spring_issue = None;
        let mut way = |h, left: &[bool]| match hardware_way(
            g,
            self.springs.as_deref_mut(),
            &mut self.judge,
            self.backend,
            h,
            left,
        ) {
            Ok(k) => k,
            Err(d) => {
                spring_issue = Some(d);
                None
            }
        };
        let unfasten = hardware::take_off(held, &self.state.present, &mut way);
        let Some((first, _)) = unfasten else {
            if let Some(d) = spring_issue {
                return Err(self.spring_failure(&entry, d));
            }
            let stuck = stuck_hardware(g, &mut self.judge, self.backend, &self.state.present);
            let why = stuck
                .first()
                .map_or("hardware cannot be measured", |s| &s.why);
            let fail = hardware_status(g, &mut self.judge, self.backend, &self.state.present)
                != Status::Indeterminate
                && !stuck.is_empty();
            return Err(Failure {
                at: Some((m, entry.step.span)),
                detail: format!("step {} for {}: {why}", entry.number, self.names[m]),
                blocked: fail,
            });
        };
        for (h, k) in first {
            self.hardware(h, k, parent);
        }
        let unit = bench.unwrap_or_else(|| g.with_hardware(&entry.members, &self.state.present));
        if !self.state.present[m] {
            return Err(missing("a member left with another step"));
        }
        let mut path = None;
        let mut way = None;
        if entry.number != 0 {
            let began = std::time::Instant::now();
            let mut tried = 1;
            if let Some(search) = &self.springs {
                self.check_sites(&search.scene, &entry, &unit, group)?;
            }
            let mut result = self.motion(&entry, &unit);
            for _ in 0..g.items.len() {
                let Err(Obstruction::Rigid(stop)) = &result else {
                    break;
                };
                let Some(h) = stop
                    .other
                    .and_then(|h| g.whose(h))
                    .filter(|&x| g.item(x).is_some() && !self.bench_hardware.contains(&x))
                else {
                    break;
                };
                let Some(k) = hardware_way(
                    g,
                    self.springs.as_deref_mut(),
                    &mut self.judge,
                    self.backend,
                    h,
                    &self.state.present,
                )
                .map_err(|d| self.spring_failure(&entry, d))?
                else {
                    break;
                };
                self.hardware(h, k, parent);
                tried += 1;
                result = self.motion(&entry, &unit);
            }
            if crate::ride_assembly::profiling() {
                crate::ride_assembly::note(
                    &format!(
                        "  structure: stated step {} ({tried} candidates tried)",
                        entry.number
                    ),
                    began,
                );
            }
            match result {
                Ok((k, p)) => {
                    way = k;
                    path = p;
                }
                Err(Obstruction::Spring(why)) => return Err(why),
                Err(Obstruction::Rigid(stop)) => {
                    let other = stop
                        .other
                        .and_then(|h| g.whose(h))
                        .map(|o| dismantle::called(g, &self.names, o).1)
                        .unwrap_or_else(|| {
                            if stop.spring_envelope {
                                "the spring envelope".into()
                            } else {
                                "the joint or its surroundings".into()
                            }
                        });
                    let who = crate::assembly::member_in_words(&self.names, m);
                    let verb = if stop.blocked {
                        "meets"
                    } else {
                        "could not be measured past"
                    };
                    let detail = format!(
                        "step {}: {who} {verb} {other} on leg {} after {:.3} mm",
                        entry.number,
                        stop.leg.max(1),
                        stop.distance
                    );
                    return Err(Failure {
                        at: Some((m, entry.step.span)),
                        detail,
                        blocked: stop.blocked,
                    });
                }
            }
        }
        if let (Some(search), Some(full)) = (&self.springs, full) {
            let mut before = self.state.present.clone();
            for &x in &unit {
                before[x] = false;
            }
            let released = search
                .scene
                .hold_transition(&full, &before)
                .map_err(|d| self.spring_failure(&entry, d))?;
            for site in released {
                self.releases.insert(site, m);
            }
        }
        if group {
            self.settle();
            let id = self.result.subassemblies.len();
            self.result.subassemblies.push(Subassembly {
                members: entry.members,
                axis: way.map_or([0.; 3], |k| g.cands[m][k].axis),
                parent,
                path,
            });
            let mut outside = self.state.present.clone();
            self.state.present.fill(false);
            for x in unit {
                outside[x] = false;
                self.state.present[x] = true;
            }
            jobs.push(Job::Restore(outside, id));
            jobs.push(Job::Scope(part, Some(id)));
        } else {
            if entry.members.len() != 1 {
                return Err(missing("a compound solid has more than one mounting step"));
            }
            let straight = path.is_none().then_some(way).flatten();
            if let Some(path) = path {
                self.result.rigid_paths.insert(m, path);
            }
            if let Some(k) = way {
                self.result.withdrawals[m] = Some(g.cands[m][k].axis);
            }
            if m != 0 {
                self.state.take(g, m, straight);
            }
        }
        Ok(())
    }

    fn chain(&mut self, entry: &Entry, parent: Option<usize>) -> Result<(), Failure> {
        let g = self.geom;
        let m = entry.members[0];
        let fail = |detail: String, blocked| Failure {
            at: Some((m, entry.step.span)),
            detail: format!("step {} for the chain: {detail}", entry.number),
            blocked,
        };
        let setups = crate::ride::setups(g.design, g.graph);
        let [Ok(ride)] = setups.as_slice() else {
            return Err(fail("cannot identify the ride".into(), false));
        };
        let required = std::iter::once((ride.track_member, "track"))
            .chain(ride.idler_member.map(|m| (m, "tensioner")))
            .chain(ride.wheels.iter().map(|wheel| (wheel.member, "wheel")));
        let supports = crate::ride_motion::ride_groups(g.design, g.graph, ride);
        let seats = supports
            .slide_seat
            .into_iter()
            .chain(supports.bearings.iter().flatten().copied());
        let prerequisites = |present: &[bool]| {
            for (m, role) in required.clone() {
                if !present[m] {
                    return Err(fail(
                        format!("the {role} `{}` must go in before the chain", self.names[m]),
                        false,
                    ));
                }
            }
            for i in seats.clone() {
                let edge = &g.graph.edges[i];
                for m in [edge.a, edge.b] {
                    if !present[m] || !g.joined(edge, present) {
                        return Err(fail(
                            format!(
                                "the ride support `{}` must be fastened before the chain",
                                self.names[m]
                            ),
                            false,
                        ));
                    }
                }
            }
            Ok(())
        };
        prerequisites(&self.state.present)?;
        let links = crate::ride_assembly::chain_links(g.design, g.graph);
        if !links.iter().flatten().all(|&x| self.state.present[x]) {
            return Err(fail("a link or load is missing".into(), false));
        }
        self.state.settle(g, &mut self.judge, self.backend);
        let mut present = self.state.present.clone();
        let mut bench = ChainBench::default();
        let mut table = g.clone();
        bench.take_chain(
            (&mut table, self.solved),
            (&mut self.judge, self.search, true),
            self.backend,
            &mut self.state,
            (&links, self.collars),
            (
                &mut self.result.withdrawals,
                &mut self.result.withdrawal_pre,
            ),
        );
        if let Some((status, why)) = bench.shut_in.first() {
            return Err(fail(why.clone(), *status == Status::Fail));
        }
        if let Some((status, hardware)) = bench.stuck.first() {
            return Err(fail(hardware.why.clone(), *status == Status::Fail));
        }
        let (checked, last) = chain_assemblies(
            &table,
            self.solved,
            (&g.seated.0, &bench.loads),
            Some((&present, &self.bench_hardware)),
            &mut self.judge,
            self.backend,
        )
        .map_err(|why| fail(why.message, false))?;
        let [ca] = checked.as_slice() else {
            return Err(fail("the ride could not be measured".into(), false));
        };
        let summary = ca.summary(&self.names);
        if ca.status() != Status::Pass {
            return Err(fail(summary, ca.status() == Status::Fail));
        }
        let Some(mut way) = ca.way.clone() else {
            return Err(fail("the chain's path could not be measured".into(), false));
        };
        if let Some(on) = bench.loads.get(&ca.ride) {
            way.loaded.clone_from(&on.first);
        }
        for &(h, _) in &last {
            present[h] = false;
        }
        prerequisites(&present)?;
        for (h, k) in last {
            self.state.take_after_chain(g, h, k, parent.is_some());
        }
        self.result.chain_ways.push(way);
        self.result.detail.push_str(&format!("; {summary}"));
        self.result.rigid_paths.extend(bench.paths);
        self.result.subassemblies.extend(bench.groups);
        self.settle();
        Ok(())
    }

    fn hardware(&mut self, h: usize, k: usize, parent: Option<usize>) {
        if parent.is_some() {
            self.state.take_bench_hardware(self.geom, h, k, 0);
        } else {
            self.state.take_hardware(self.geom, h, k, 0);
        }
    }

    fn check_sites(
        &self,
        scene: &Scene<'_>,
        entry: &Entry,
        unit: &[usize],
        group: bool,
    ) -> Result<(), Failure> {
        let m = entry.members[0];
        let present = &self.state.present;
        let mut before = present.clone();
        for &x in unit {
            before[x] = false;
        }
        let sites = scene.closing_sites(&before, present);
        let named = &entry.step.springs;
        let wrong = named
            .iter()
            .enumerate()
            .find(|(_, (id, _))| !sites.contains(&id.0));
        if let Some((i, (id, at))) = wrong {
            return Err(Failure {
                        at: Some((m, *at)),
                        detail: format!("step {}: spring #{} cannot be installed here. {} is not its closing member at this step",
                            entry.number - named.len() + i, id.0, self.names[m]),
                        blocked: false,
                    });
        }
        if let Some(site) = sites
            .iter()
            .find(|&&site| !named.iter().any(|(id, _)| id.0 == site))
        {
            return Err(Failure {
                at: Some((m, entry.step.span)),
                detail: format!(
                    "step {}: spring #{site} must be seated immediately before {}",
                    entry.number, self.names[m]
                ),
                blocked: false,
            });
        }
        if (group || !entry.step.legs.is_empty() || unit.len() > 1)
            && !scene.springs_unchanged(present, &before)
        {
            return Err(missing(
                "a spring closure needs a single closing member on a straight approach",
            ));
        }
        if let Some(site) = scene.installed_coil_guided_by(present, m) {
            return Err(missing(&format!(
                "step {}: {} guides spring #{site} and must be in before its closing member",
                entry.number, self.names[m]
            )));
        }
        Ok(())
    }

    fn spring_failure(&self, e: &Entry, d: crate::Diagnostic) -> Failure {
        let m = e.members[0];
        let spring = e.step.springs.iter().enumerate().find(|(_, (id, _))| {
            self.geom
                .design
                .spring_sites
                .get(id.0)
                .is_some_and(|site| site.span == d.span)
        });
        let (number, span) = spring.map_or((e.number, e.step.span), |(i, (_, at))| {
            (e.number - e.step.springs.len() + i, *at)
        });
        let mut detail = format!("step {number} for {}: ", self.names[m]);
        if let Some((_, (id, _))) = spring {
            if !d.message.starts_with("spring #") {
                detail.push_str(&format!("spring #{}: ", id.0));
            }
        }
        detail.push_str(&d.message);
        Failure {
            at: Some((m, span)),
            detail,
            blocked: d.code.as_deref() == Some("E0615"),
        }
    }

    fn motion(
        &mut self,
        e: &Entry,
        unit: &[usize],
    ) -> Result<(Option<usize>, Option<RigidPath>), Obstruction> {
        let g = self.geom;
        let m = e.members[0];
        let legs = &e.step.legs;
        let present = &self.state.present;
        let active = self
            .springs
            .as_ref()
            .map(|s| &s.scene)
            .filter(|s| !s.standing_springs(present).is_empty());
        if active.is_some() && e.members.len() == 1 && !advanced::plain(g, m) {
            return Err(Obstruction::Spring(missing(
                "cannot bound this joint motion past the springs",
            )));
        }
        let special = g.graph.edges.iter().filter(|edge| {
            present[edge.a] && present[edge.b] && (unit.contains(&edge.a) != unit.contains(&edge.b))
        });
        let mut screw = false;
        let mut retained = false;
        for edge in special {
            let kind = g.design.connectors[edge.connector].kind;
            screw |= kind.screw().is_some();
            retained |= kind.joint().is_some() || kind.lock().is_some();
            if matches!(kind, ConnectorKind::PathRail { .. }) {
                if active.is_some() {
                    return Err(Obstruction::Spring(missing(
                        "cannot bound threading past the springs",
                    )));
                }
                let thread = threading::thread_member(
                    g,
                    self.solved,
                    &mut self.judge,
                    self.backend,
                    present,
                    &[],
                    Some(m),
                );
                if let threading::Thread::Out(r) = thread {
                    if r.base == m
                        && r.bench.is_empty()
                        && r.first.is_empty()
                        && e.members.len() == 1
                    {
                        let path = if legs.is_empty() {
                            None
                        } else {
                            let missing = rigid_path::Stop::default;
                            let (_, th) = r
                                .threadings
                                .iter()
                                .find(|(k, _)| *k == m)
                                .ok_or_else(missing)?;
                            let replay = threading::Replay::new(
                                g.design,
                                g.graph,
                                self.solved,
                                present,
                                (m, th),
                            )
                            .ok_or_else(missing)?;
                            let at = replay.at(replay.from).ok_or_else(missing)?;
                            let from = at.get(m).copied().flatten().ok_or_else(missing)?;
                            let back = from
                                .compose(&self.solved.placement(m).ok_or_else(missing)?.inverse());
                            Some(self.path(
                                unit,
                                legs,
                                Some(Start {
                                    pose: back,
                                    turning: None,
                                }),
                                None,
                            )?)
                        };
                        self.result.threadings.extend(r.threadings);
                        return Ok((None, path));
                    }
                }
                return Err(rigid_path::Stop::default().into());
            }
        }
        let helical = teeth::helical(g.design, g.graph);
        let gears = teeth::screws(g.design, self.solved, &helical, (unit, present));
        let joint = screw || retained || (e.members.len() == 1 && !advanced::plain(g, m));
        let is_unit = unit.iter().any(|&x| x != m && !g.aboard.on(m).contains(&x));
        if !is_unit && (legs.is_empty() || joint) {
            let mut status = Status::Fail;
            let mut refused = None;
            let mut short = (!legs.is_empty()).then(|| g.clone());
            let mut lead_judge = short
                .as_ref()
                .map(|view| Judge::new(view, OrderSearch::Pruned));
            for k in 0..g.cands[m].len() {
                let mut c = g.cands[m][k];
                let thread =
                    crate::mounting::helix(g.design, g.graph, self.solved, m, c.axis, |x| {
                        present[x]
                    });
                let st = if let (Some(view), Some(judge)) = (&mut short, &mut lead_judge) {
                    let travel = if screw {
                        thread.as_ref().map(|h| h.release)
                    } else {
                        g.joint_release(m, present)
                    };
                    let Some(travel) = travel.filter(|v| v.is_finite() && *v > 0.) else {
                        status = better(status, Status::Indeterminate);
                        continue;
                    };
                    c.retraction = travel;
                    view.cands[m][k] = c;
                    judge.along(view, self.backend, (m, k), present)
                } else {
                    self.judge.along(g, self.backend, (m, k), present)
                };
                let hub = active.is_some_and(|s| unit.len() == 1 && s.torsion_hub(present, m));
                if st == Status::Pass || hub {
                    if let Some(scene) = active {
                        let mark = self.backend.arena_mark();
                        let result = spring_transition(
                            scene,
                            self.backend,
                            (&g.to_pass(m, present), present),
                            (m, &g.along(m, present)),
                            c,
                            st == Status::Pass,
                            e.step.span,
                        );
                        self.backend
                            .arena_truncate(mark)
                            .map_err(|e| Obstruction::Spring(missing(&e.message)))?;
                        match result {
                            Ok(actions) => {
                                let named = e.step.springs.iter().map(|(id, _)| id.0);
                                if !actions.iter().map(|s| s.site).eq(named) {
                                    return Err(Obstruction::Spring(missing(
                                        "could not match the stated spring actions",
                                    )));
                                }
                                self.result.spring_steps.extend(actions.into_iter().rev());
                            }
                            Err(d) => {
                                let why = self.spring_failure(e, d);
                                if refused
                                    .as_ref()
                                    .is_none_or(|old: &Failure| why.blocked && !old.blocked)
                                {
                                    refused = Some(why);
                                }
                                continue;
                            }
                        }
                    }
                    if legs.is_empty() {
                        return Ok((Some(k), None));
                    }
                    let offset = c.axis.map(|x| x * c.retraction);
                    let start = match thread {
                        Some(h) if h.by == m => Start {
                            pose: h.pose(c.retraction),
                            turning: Some(m),
                        },
                        _ => {
                            let pose = match g.motions[m] {
                                JointMotion::Keyed { axis, loc, angle } => {
                                    crate::mounting::moves::turned(loc, axis, angle, offset)
                                }
                                _ => crate::assembly::Transform {
                                    trans: offset,
                                    ..crate::assembly::Transform::IDENTITY
                                },
                            };
                            Start {
                                pose,
                                turning: None,
                            }
                        }
                    };
                    return self
                        .path(unit, legs, Some(start), None)
                        .map(|mut p| {
                            p.threaded_lead = screw;
                            (Some(k), Some(p))
                        })
                        .map_err(Into::into);
                }
                status = better(status, st);
            }
            if let Some(why) = refused {
                return Err(Obstruction::Spring(why));
            }
            if gears.is_empty() || joint {
                if !joint && status == Status::Fail {
                    if let Some(first) = g.cands[m].first() {
                        let leg = Leg {
                            delta: first.axis.map(|x| -x * first.retraction),
                            rotation: [0.; 3],
                        };
                        if let Err(stop) = self.path(unit, &[leg], None, None) {
                            if stop.blocked {
                                return Err(stop.into());
                            }
                        }
                    }
                }
                let o = self
                    .judge
                    .in_the_way_of(g, self.backend, m, &self.state.present);
                let (far, _) = g.farthest(self.backend, m, &self.state.present);
                return Err(rigid_path::Stop {
                    other: o.map(|x| g.handles[x]),
                    spring_envelope: false,
                    leg: 1,
                    distance: far.map_or(0., |p| p.0),
                    blocked: status == Status::Fail,
                }
                .into());
            }
        }
        if joint {
            return Err(rigid_path::Stop::default().into());
        }
        let mut failed = None;
        for screw in &gears {
            match self.path(unit, legs, None, Some(screw)) {
                Ok(p) => return Ok((None, Some(p))),
                Err(s) => failed = Some(s),
            }
        }
        if let Some(s) = failed {
            return Err(s.into());
        }
        if !legs.is_empty() {
            return Ok((None, Some(self.path(unit, legs, None, None)?)));
        }
        let mut fail = None;
        for &x in &e.members {
            for c in &g.cands[x] {
                let leg = Leg {
                    delta: c.axis.map(|v| -v),
                    rotation: [0.; 3],
                };
                match self.path(unit, &[leg], None, None) {
                    Ok(p) => return Ok((None, Some(p))),
                    Err(s) => {
                        if fail.is_none() || !s.blocked {
                            fail = Some(s);
                        }
                    }
                }
            }
        }
        Err(fail.unwrap_or_default().into())
    }

    fn path(
        &mut self,
        unit: &[usize],
        legs: &[Leg],
        start: Option<Start>,
        gear: Option<&rigid_path::Screw>,
    ) -> Result<RigidPath, rigid_path::Stop> {
        let g = self.geom;
        let missing = rigid_path::Stop::default;
        let mut moving = advanced::solids(g, unit.iter().copied()).ok_or_else(missing)?;
        if let Some(m) = start.as_ref().and_then(|s| s.turning) {
            if let Some(body) = g.seated.1.at_entry(m) {
                let i = unit.iter().position(|&x| x == m).ok_or_else(missing)?;
                moving[i] = (
                    body,
                    self.backend.measure_bbox(body).map_err(|_| missing())?,
                );
            }
        }
        let fixed = advanced::solids(g, advanced::remaining(&self.state.present, unit))
            .ok_or_else(missing)?;
        let centre = rigid_path::center(&moving).ok_or_else(missing)?;
        let pivot = gear.map_or(centre, |s| s.point);
        let search = rigid_path::Search {
            moving: &moving,
            fixed: &fixed,
            shares: &|m, o| g.shares_of(m, o),
            envelopes: &self.springs.as_ref().map_or_else(Vec::new, |s| {
                s.scene.departure_spring_bounds(&self.state.present)
            }),
            joints: &[],
            pivot,
            preferred: &[],
            budget: &rigid_path::Budget::full_ones(legs.len().max(1)),
            turned: None,
            unmeasured: &Default::default(),
        };
        if let Some(s) = gear {
            if let Some(other) = search.in_the_way(self.backend, s) {
                return Err(rigid_path::Stop {
                    other: Some(other),
                    ..missing()
                });
            }
            if legs.is_empty() {
                return search.on_from(self.backend, s).ok_or_else(missing);
            }
        }
        let mut poses = Vec::new();
        let mut along_teeth = 0;
        if let Some(screw) = gear {
            poses = rigid_path::Search::along(screw);
            along_teeth = poses.len().saturating_sub(1);
            let entry = poses.last().copied().ok_or_else(missing)?;
            poses.push(entry.about(screw.point, centre));
        } else if let Some(start) = start {
            poses.push(RigidWaypoint::at(start.pose, centre).ok_or_else(missing)?);
        } else {
            poses.push(RigidWaypoint::default());
        }
        let path = RigidPath {
            pivot: centre,
            tooth_pivot: gear.map(|s| s.point),
            joints: vec![],
            threaded_lead: false,
            along_teeth,
            poses,
        };
        let approach = rigid_path::Search {
            pivot: centre,
            ..search
        };
        approach.stated(self.backend, legs, &g.boxes, path)
    }
}
