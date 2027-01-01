//! A prescribed walk of the located dismantler. Indices in a bench state
//! are the indices of the full machine, including the hardware after its parts.
use super::*;
use crate::ir::{Leg, ShapeId, Step};

pub fn applies(design: &Design, graph: &AssemblyGraph) -> bool {
    design
        .stated_orders
        .iter()
        .any(|o| graph.groups.contains(&o.root))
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
}

#[derive(Clone)]
struct Entry {
    step: Step,
    number: usize,
    members: Vec<usize>,
}

impl Entry {
    fn is_group(&self, design: &Design) -> bool {
        self.members.len() > 1 || design.manufacturing.assemblies.contains(&self.step.member)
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
        result: InsertionOrder {
            withdrawals: vec![None; n],
            withdrawal_pre: vec![None; n],
            joint_ways: geom.joint_ways(&[]),
            ..Default::default()
        },
    };
    let Some(&root) = geom
        .graph
        .groups
        .iter()
        .rev()
        .find(|r| geom.design.manufacturing.assemblies.contains(r))
    else {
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
                walk.state.settle(geom, &mut walk.judge, walk.backend);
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
    walk.state.settle(geom, &mut walk.judge, walk.backend);
    let (order, hardware, _) = walk.state.mounted();
    if geom
        .hardware()
        .any(|h| walk.state.present[h] && !geom.aboard.goes_along(h))
        || !geom.steps(&walk.state.present).is_empty()
    {
        return unknown("a member or fastening has no step");
    }
    walk.result.detail = order_detail(&order_excluding_ground(&order));
    walk.result.order = order;
    walk.result.hardware = hardware;
    walk.result
}

struct Failure {
    at: Option<(usize, Step)>,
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
    fn failure(&self, why: Failure) -> InsertionOrder {
        let Some((m, step)) = why.at else {
            return unknown(&why.detail);
        };
        if !why.blocked {
            return unknown(&why.detail);
        }
        let d = crate::Diagnostic::error(&why.detail, step.span).with_code("E0615");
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
                    || g.design.manufacturing.assemblies.contains(&e.step.member)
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
                    member,
                    legs: vec![],
                    span: shape.span,
                })
                .collect(),
        };
        let mut entries = Vec::new();
        let mut seen = BTreeSet::new();
        for (number, step) in steps.into_iter().enumerate() {
            let mut members = Vec::new();
            for id in crate::assembly::leaf_members(d, step.member) {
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
                    && !d.manufacturing.assemblies.contains(&step.member)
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
        let unfasten = hardware::take_off(held, &self.state.present, &mut |h, left| {
            self.judge.first_clear(g, self.backend, h, left)
        });
        let Some((first, _)) = unfasten else {
            let stuck = stuck_hardware(g, &mut self.judge, self.backend, &self.state.present);
            let why = stuck
                .first()
                .map_or("hardware cannot be measured", |s| &s.why);
            let fail = hardware_status(g, &mut self.judge, self.backend, &self.state.present)
                != Status::Indeterminate
                && !stuck.is_empty();
            return Err(Failure {
                at: Some((m, entry.step)),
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
            let mut result = self.motion(&entry, &unit);
            for _ in 0..g.items.len() {
                let Err(stop) = &result else { break };
                let Some(h) = stop
                    .other
                    .and_then(|h| g.whose(h))
                    .filter(|&x| g.item(x).is_some() && !self.bench_hardware.contains(&x))
                else {
                    break;
                };
                let Some(k) = self
                    .judge
                    .first_clear(g, self.backend, h, &self.state.present)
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
                Err(stop) => {
                    let other = stop
                        .other
                        .and_then(|h| g.whose(h))
                        .map(|o| dismantle::called(g, &self.names, o).1)
                        .unwrap_or_else(|| "the joint or its surroundings".into());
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
                        at: Some((m, entry.step)),
                        detail,
                        blocked: stop.blocked,
                    });
                }
            }
        }
        if group {
            self.state.settle(g, &mut self.judge, self.backend);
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
            jobs.push(Job::Scope(entry.step.member, Some(id)));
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

    fn hardware(&mut self, h: usize, k: usize, parent: Option<usize>) {
        if parent.is_some() {
            self.state.take_bench_hardware(self.geom, h, k, 0);
        } else {
            self.state.take_hardware(self.geom, h, k, 0);
        }
    }

    fn motion(
        &mut self,
        e: &Entry,
        unit: &[usize],
    ) -> Result<(Option<usize>, Option<RigidPath>), rigid_path::Stop> {
        let g = self.geom;
        let m = e.members[0];
        let legs = &e.step.legs;
        let present = &self.state.present;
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
                return Err(Default::default());
            }
        }
        let helical = teeth::helical(g.design, g.graph);
        let gears = teeth::screws(g.design, self.solved, &helical, (unit, present));
        let joint = screw || retained || (e.members.len() == 1 && !advanced::plain(g, m));
        let is_unit = unit.iter().any(|&x| x != m && !g.aboard.on(m).contains(&x));
        if !is_unit && (legs.is_empty() || joint) {
            let mut status = Status::Fail;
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
                if st == Status::Pass {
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
                    return self.path(unit, legs, Some(start), None).map(|mut p| {
                        p.threaded_lead = screw;
                        (Some(k), Some(p))
                    });
                }
                status = better(status, st);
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
                                return Err(stop);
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
                    leg: 1,
                    distance: far.map_or(0., |p| p.0),
                    blocked: status == Status::Fail,
                });
            }
        }
        if joint {
            return Err(Default::default());
        }
        let mut failed = None;
        for screw in &gears {
            match self.path(unit, legs, None, Some(screw)) {
                Ok(p) => return Ok((None, Some(p))),
                Err(s) => failed = Some(s),
            }
        }
        if let Some(s) = failed {
            return Err(s);
        }
        if !legs.is_empty() {
            return self.path(unit, legs, None, None).map(|p| (None, Some(p)));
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
        Err(fail.unwrap_or_default())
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
            envelopes: &[],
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
