//! An obligation over all the poses the motion check used and its bounds between them.

use super::{
    indeterminate_obligation, trim, At, Held, ObligationResult, Piece, Poses, Reading, Status,
    Views,
};
use crate::assembly::{AssemblyGraph, Transform};
use crate::basis::{Basis, OpenKind, OpenPoint};
use crate::geom::{GeometryBackend, GeometryError, GeometryResult, Handle};
use crate::ir::{Calculation, CompareOp, Design, Measurement, Metric, Obligation, ShapeId};
use crate::motion_check::{self, MotionReport, Samples, Shown, Sweep};
use std::collections::{BTreeMap, BTreeSet};
use std::sync::Arc;

/// From the built placements to one position of this machine, in world coordinates.
pub(super) struct Sample {
    pub root: ShapeId,
    delta: BTreeMap<ShapeId, Transform>,
}

impl Sample {
    fn new(
        root: ShapeId,
        graph: &AssemblyGraph,
        base: &[Option<Transform>],
        at: &[Option<Transform>],
    ) -> Self {
        let delta = graph
            .parts
            .iter()
            .zip(base)
            .zip(at)
            .filter_map(|((m, home), now)| {
                Some((m.shape, now.as_ref()?.compose(&home.as_ref()?.inverse())))
            })
            .collect();
        Self { root, delta }
    }

    pub(super) fn member(
        &self,
        shape: ShapeId,
        h: Handle,
        backend: &mut impl GeometryBackend,
    ) -> GeometryResult<Handle> {
        let unknown =
            || GeometryError::new("could not place the measured part at this drive position");
        let delta = self.delta.get(&shape).ok_or_else(unknown)?;
        let (axis, angle) = delta.axis_angle().ok_or_else(unknown)?;
        backend.locate(h, axis, angle, delta.trans)
    }

    pub(super) fn place(
        &self,
        design: &Design,
        held: &Held,
        piece: Piece,
        h: Handle,
        backend: &mut impl GeometryBackend,
    ) -> Option<Handle> {
        use super::held::With;
        let part = match piece.at {
            At::Placed => return self.member(piece.shape, h, backend).ok(),
            At::Built if held.is_free(design, piece.shape) => return Some(h),
            At::Built => piece.shape,
            At::Seated(p) | At::With(With::Pocket(p)) => p,
            At::With(With::Member(m) | With::Copies { member: m, .. }) => m,
        };
        let owner = if self.delta.contains_key(&part) {
            part
        } else {
            let mut owners = self
                .delta
                .keys()
                .filter(|&&m| crate::seating::construction_of(design, &[m])[part.0]);
            let &one = owners.next()?;
            if owners.next().is_some() {
                return None;
            }
            one
        };
        self.member(owner, h, backend).ok()
    }
}

impl Poses {
    pub(super) fn at_physical(
        &self,
        design: &Design,
        part: ShapeId,
        original: &Reading,
    ) -> Reading {
        let mut reading = original.clone();
        let Some(sample) = self.sample.as_ref() else {
            return reading;
        };
        let separate = super::bodies(design, &[part]).iter().any(|body| {
            let mut deltas = body.iter().map(|m| sample.delta.get(m));
            deltas
                .next()
                .is_some_and(|first| deltas.any(|delta| delta != first))
        });
        if separate {
            reading.range = None;
            reading.note = "the pieces of the measured body move relative to one another".into();
        }
        reading
    }

    /// Compounds are placed at the current sample. Only the handles at home survive the arena mark.
    fn sampling(&mut self, sample: Option<Arc<Sample>>) {
        self.sample = sample;
        self.compounds.clear();
    }
}

impl Views<'_, '_> {
    fn sampling(&mut self, sample: Option<Arc<Sample>>) {
        self.poses.sampling(sample.clone());
        if let Some((_, poses, _)) = &mut self.checked {
            poses.sampling(sample);
        }
    }

    fn at(
        &mut self,
        requirement: &Requirement<'_>,
        backend: &mut impl GeometryBackend,
    ) -> ObligationResult {
        let Requirement {
            calc,
            obligation,
            built,
            ..
        } = *requirement;
        let readings = self.readings(calc, Some(built), backend);
        let mut result = calc.evaluate(obligation, readings);
        if let Some((op, limit)) = calc.gap_limit() {
            let gap = result
                .computed
                .as_ref()
                .and_then(|c| c.readings.first()?.range);
            let Some(range) = gap else {
                result.status = Status::Indeterminate;
                return result;
            };
            let mut pred = calc.calls[0].predicate.clone();
            pred.op = op;
            pred.threshold = crate::ir::Quantity::mm(limit);
            result.status = super::evaluate_between(range, &pred);
            if op == CompareOp::Ge && limit == 0. && range[0] <= super::NEAR_BOUNDARY_EPSILON {
                pred.metric = Metric::Interference;
                pred.op = CompareOp::Le;
                pred.threshold = crate::ir::Quantity::count(0.);
                let mut check = Measurement {
                    name: calc.calls[0].name.replacen("clearance", "interference", 1),
                    predicate: pred,
                };
                let original = [[check.predicate.a, check.predicate.b]];
                let pairs = requirement.distinct.as_deref().unwrap_or(&original);
                for &[a, b] in pairs {
                    check.predicate.a = a;
                    check.predicate.b = b;
                    let volume = self.read(&check, backend).range;
                    match volume.map(|band| super::evaluate_between(band, &check.predicate)) {
                        Some(Status::Pass) => {}
                        Some(Status::Fail) => {
                            result.status = Status::Fail;
                            let amount = volume.map(|v| trim(v[0])).unwrap_or_default();
                            if let Some(call) =
                                result.computed.as_ref().and_then(|c| c.readings.first())
                            {
                                result.detail = format!(
                                    "{}, {amount}mm³ overlap violates the clearance limit",
                                    call.text()
                                );
                            }
                            break;
                        }
                        _ => {
                            if result.status != Status::Indeterminate {
                                result.detail.push_str(" (overlap could not be ruled out)");
                            }
                            result.status = Status::Indeterminate;
                        }
                    }
                }
            }
        }
        result
    }
}

struct Motion {
    support: crate::retention::Support,
    graph: AssemblyGraph,
    report: Arc<MotionReport>,
    rigid: Vec<usize>,
}

pub(super) struct Motions {
    known: BTreeMap<ShapeId, Arc<MotionReport>>,
    machines: BTreeMap<ShapeId, Motion>,
}

impl Motions {
    pub(super) fn new(opts: &super::DischargeOptions) -> Self {
        Self {
            known: opts.motions.clone(),
            machines: BTreeMap::new(),
        }
    }

    pub(super) fn judge(
        &mut self,
        views: &mut Views<'_, '_>,
        backend: &mut impl GeometryBackend,
        obligation: &Obligation,
        calc: &Calculation,
        built: Vec<Reading>,
    ) -> ObligationResult {
        let design = views.design;
        let mut worst: Option<ObligationResult> = None;
        for i in 0..views.poses.poses.len() {
            let pose = &views.poses.poses[i];
            let Some(root) = pose.root else { continue };
            if !calc.calls.iter().all(|m| {
                m.predicate.metric.is_physical()
                    || views
                        .poses
                        .held
                        .told_in(design, pose.root, &pose.frames, &m.predicate)
                        .is_some()
            }) {
                continue;
            }
            let motion = self.machines.entry(root).or_insert_with(|| {
                let scoped = crate::joint::scoped_design(design, Some(root));
                let graph = crate::assembly::build_graph(&scoped);
                let rigid = crate::retention::rigid_clusters(&scoped, &graph);
                let report = self.known.get(&root).cloned().unwrap_or_else(|| {
                    let check = (!scoped.check_view).then(|| crate::mechanism::check_view(&scoped));
                    Arc::new(motion_check::check_motion_in_view(
                        check.as_ref().unwrap_or(&scoped),
                        &scoped,
                        &graph,
                        backend,
                    ))
                });
                let mut held = crate::retention::RetentionReport::default();
                if scoped.mech_joints.iter().any(|m| {
                    m.assumption.is_some() || matches!(m.kind, crate::ir::MechKind::Motions(_))
                }) {
                    let solved = crate::assembly::solve(&scoped, &graph);
                    let loose = crate::assembly::loose_parts_with_preload(
                        &scoped,
                        &graph,
                        &solved,
                        &report.statics.stops,
                    );
                    let view = crate::mechanism::retention_view(&scoped);
                    let mark = backend.arena_mark();
                    held =
                        crate::retention::prove_retention(&view, &graph, &solved, &loose, backend);
                    let _ = backend.arena_truncate(mark);
                }
                Motion {
                    support: held.support(&scoped, &graph),
                    graph,
                    report,
                    rigid,
                }
            });
            let req = Requirement::new(views, motion, root, obligation, calc, &built);
            let mut r = motion.judge(views, backend, &req);
            req.qualify(&mut r);
            if views.poses.poses.len() > 1 {
                r.detail.push_str(&format!(" (emit #{})", i + 1));
            }
            if r.status == Status::Fail {
                return r;
            }
            let basis = |x: &ObligationResult| {
                x.computed
                    .as_ref()
                    .and_then(|c| c.basis)
                    .unwrap_or_default()
            };
            if worst.as_ref().is_none_or(|old| {
                old.status == Status::Pass
                    && (r.status == Status::Indeterminate || basis(&r) > basis(old))
            }) {
                worst = Some(r);
            }
        }
        worst.unwrap_or_else(|| {
            indeterminate_obligation(
                obligation,
                "no emitted machine holds all the measured parts",
            )
        })
    }
}

struct Requirement<'a> {
    root: ShapeId,
    obligation: &'a Obligation,
    calc: &'a Calculation,
    built: &'a [Reading],
    pairs: BTreeSet<(usize, usize)>,
    complete: bool,
    distinct: Option<Vec<[ShapeId; 2]>>,
    fixed: bool,
    basis: Basis,
}

impl<'a> Requirement<'a> {
    fn new(
        views: &Views<'_, '_>,
        motion: &Motion,
        root: ShapeId,
        obligation: &'a Obligation,
        calc: &'a Calculation,
        built: &'a [Reading],
    ) -> Self {
        let design = views.design;
        let external = &motion.report.trace.external;
        let shape = |i: usize| {
            motion.graph.parts.get(i).map(|p| p.shape).or_else(|| {
                external
                    .get(i.checked_sub(motion.graph.parts.len())?)
                    .copied()
            })
        };
        let accounted = |i: usize| {
            i < motion.graph.parts.len()
                || shape(i).is_some_and(|s| views.poses.held.is_free(design, s))
        };
        let mut pairs = BTreeSet::new();
        let mut complete = true;
        let mut fixed = true;
        for call in &calc.calls {
            let p = &call.predicate;
            if p.metric.is_physical() {
                fixed &= super::bodies(design, &[p.a])
                    .iter()
                    .all(|body| body.len() <= 1);
                continue;
            }
            let (all, represented) =
                motion_check::pairs_of(design, &motion.graph, &motion.report.trace.external, p);
            complete &= represented && all.iter().all(|&(a, b)| accounted(a) && accounted(b));
            fixed &= complete && all.iter().all(|&(a, b)| motion.together(a, b));
            pairs.extend(all);
        }
        let distinct =
            (calc.gap_limit().is_some() && pairs.iter().any(|(a, b)| a == b)).then(|| {
                pairs
                    .iter()
                    .filter(|(a, b)| a != b)
                    .filter_map(|&(a, b)| Some([shape(a)?, shape(b)?]))
                    .collect()
            });
        let fixed = fixed && !calc.calls.iter().all(|m| m.predicate.metric.is_physical());
        let mut basis = motion
            .support
            .bodies(pairs.iter().flat_map(|&(a, b)| [a, b]));
        if !fixed {
            for sweep in &motion.report.sweeps {
                basis = basis.and(motion.support.motion(design, &motion.graph, sweep));
            }
        }
        Self {
            basis,
            root,
            obligation,
            calc,
            built,
            pairs,
            complete,
            distinct,
            fixed,
        }
    }

    fn qualify(&self, result: &mut ObligationResult) {
        let Some(c) = &mut result.computed else {
            return;
        };
        if self.basis == Basis::Proven {
            return;
        }
        let basis = c.basis.unwrap_or_default().and(self.basis);
        c.basis = Some(basis);
        let kind = if basis == Basis::Assumed {
            OpenKind::Assumed
        } else {
            OpenKind::Tested
        };
        if let Some(point) = &mut c.open {
            point.kind = kind;
        } else if result.status == Status::Pass {
            c.open = Some(OpenPoint {
                kind,
                what: self.obligation.description.clone(),
                why: Some("depends on the listed joint holds".into()),
            });
        }
    }

    fn as_built(
        &self,
        views: &mut Views<'_, '_>,
        backend: &mut impl GeometryBackend,
    ) -> ObligationResult {
        let mut result = self.calc.evaluate(self.obligation, self.built.to_vec());
        if let [call] = &self.calc.calls[..] {
            if let Some(limit) = self.calc.single_limit() {
                let mut p = call.predicate.clone();
                p.threshold.value = limit;
                let direct = Obligation {
                    description: call.name.clone(),
                    target: self.obligation.target.clone(),
                    span: p.span,
                    predicate: Some(p.clone()),
                    calculation: None,
                    way_out: None,
                };
                let single = views.measure(&direct, &p, backend);
                result.status = single.status;
                result.detail = single.detail;
            }
        }
        if result.status == Status::Pass {
            if let Some(c) = &mut result.computed {
                c.basis = Some(Basis::Proven);
            }
            result
                .detail
                .push_str(&format!(" ({} in one fixed pose)", self.basis.tag()));
        }
        result
    }

    fn covered(
        &self,
        motion: &Motion,
        sweep: &Sweep,
        samples: &Samples,
        limit: f64,
    ) -> Option<f64> {
        if !self.complete || !sweep.others_apart {
            return None;
        }
        let mut least = f64::INFINITY;
        let mut pred = self.calc.calls.first()?.predicate.clone();
        pred.threshold = crate::ir::Quantity::mm(limit);
        for &(a, b) in &self.pairs {
            let gap = if a == b {
                0.
            } else if motion.together(a, b) {
                self.built.first()?.range?[0]
            } else {
                let same = |x: usize, y: usize| (x.min(y), x.max(y)) == (a, b);
                if sweep
                    .pairs
                    .iter()
                    .chain(&samples.pairs)
                    .filter(|p| same(p.a, p.b))
                    .any(|p| p.status != Status::Pass || !p.certified)
                {
                    return None;
                }
                let g = sweep
                    .gaps
                    .iter()
                    .chain(&samples.gaps)
                    .find(|g| same(g.a, g.b))?;
                g.nearest.least()
            };
            if super::evaluate_predicate(gap, &pred) != Status::Pass {
                return None;
            }
            least = least.min(gap);
        }
        least.is_finite().then_some(least)
    }
}

impl Motion {
    fn together(&self, a: usize, b: usize) -> bool {
        let body = |i| self.rigid.get(i).or_else(|| self.rigid.first());
        body(a) == body(b)
    }

    fn judge(
        &self,
        views: &mut Views<'_, '_>,
        backend: &mut impl GeometryBackend,
        req: &Requirement<'_>,
    ) -> ObligationResult {
        let report = &self.report;
        let design = views.design;
        let unresolved = report.error.is_some()
            || !report.unswept.is_empty()
            || !report.unswept_free.is_empty()
            || !report.unturned.is_empty()
            || report.sweeps.iter().any(|s| {
                let samples = report.trace.samples.get(&(s.joint, s.component));
                !s.unsolved.is_empty()
                    || !s.undecided.is_empty()
                    || !s.unsettled.is_empty()
                    || !s.out_of_range.is_empty()
                    || !s.partly.is_empty()
                    || samples.is_none_or(|seen| {
                        seen.positions.is_empty() || seen.positions.iter().any(|(_, p)| p.is_none())
                    })
            });
        let multi = (report.independent > 1).then(|| {
            let drives = report
                .sweeps
                .iter()
                .map(|s| format!("{} #{}", design.mech_joints[s.joint].kind.form(), s.joint))
                .collect::<Vec<_>>()
                .join(", ");
            let why = format!(
                "{drives} swept one at a time with the others parked, combinations moving together untested"
            );
            OpenPoint {
                kind: OpenKind::Tested,
                what: req.obligation.description.clone(),
                why: Some(why),
            }
        });
        let unsupported = views.poses.poses.iter().any(|p| {
            p.root == Some(req.root)
                && (p.error.is_some()
                    || !p.left_out.is_empty()
                    || !p.untraced.is_empty()
                    || !design.printed_leaves.is_empty())
        });
        if !unresolved && (report.sweeps.is_empty() || req.fixed && !unsupported) {
            return req.as_built(views, backend);
        }
        let mut r = if unsupported {
            indeterminate_obligation(
                req.obligation,
                "the moving parts could not all be placed as rigid bodies",
            )
        } else {
            self.over_travel(views, backend, req, unresolved)
        };
        if let Some(point) = multi {
            if r.computed.is_none() {
                r.computed = req
                    .calc
                    .evaluate(req.obligation, req.built.to_vec())
                    .computed;
            }
            if let Some(c) = &mut r.computed {
                c.basis = Some(Basis::Tested);
                c.open = Some(point);
            }
        }
        r
    }

    fn over_travel(
        &self,
        views: &mut Views<'_, '_>,
        backend: &mut impl GeometryBackend,
        req: &Requirement<'_>,
        missing: bool,
    ) -> ObligationResult {
        let report = &self.report;
        let design = views.design;
        let mut open =
            missing.then(|| "the machine has an unresolved or unswept motion".to_owned());
        let limit = req.calc.gap_limit();
        let mut count = 0;
        let mut least = f64::INFINITY;
        let mut example: Option<ObligationResult> = None;
        let mut uncertain = None;
        for sweep in &report.sweeps {
            let joint = sweep.joint;
            let name = format!("{} #{joint}", design.mech_joints[joint].kind.form());
            let Some(samples) = report.trace.samples.get(&(joint, sweep.component)) else {
                open = Some(format!("no positions retained for {name}"));
                continue;
            };
            if let Some((op, value)) = limit {
                match req.covered(self, sweep, samples, value) {
                    Some(gap) if matches!(op, CompareOp::Ge | CompareOp::Gt) => {
                        least = least.min(gap)
                    }
                    _ => {
                        open.get_or_insert_with(|| {
                            format!(
                            "the sweep does not bound this comparison on the whole travel of {name}"
                        )
                        });
                    }
                }
            }
            for (q, placements) in &samples.positions {
                let Some(at) = placements else {
                    open = Some(format!("a position of {name} could not be measured"));
                    continue;
                };
                count += 1;
                let sample = Sample::new(req.root, &self.graph, &report.trace.base, at);
                let mark = backend.arena_mark();
                views.sampling(Some(Arc::new(sample)));
                let mut r = views.at(req, backend);
                views.sampling(None);
                let _ = backend.arena_truncate(mark);
                let shown = Shown::component(design, joint, sweep.component);
                let position = shown.value(*q);
                let value = |x: &ObligationResult| {
                    x.computed
                        .as_ref()?
                        .readings
                        .first()?
                        .range
                        .map(|range| range[0])
                };
                let keep = example
                    .as_ref()
                    .is_none_or(|old| limit.is_some() && value(&r) < value(old));
                if r.status != Status::Pass || keep {
                    r.detail
                        .push_str(&format!(", {name} at {}", shown.text(*q)));
                    if let Some(c) = &mut r.computed {
                        c.at = Some((joint, position));
                        if r.status == Status::Fail {
                            c.basis = Some(Basis::Tested);
                        }
                    }
                }
                match r.status {
                    Status::Fail => return r,
                    Status::Indeterminate if uncertain.is_none() => uncertain = Some(r),
                    _ if keep => example = Some(r),
                    _ => {}
                }
            }
        }
        if let Some(r) = uncertain {
            return r;
        }
        let Some(mut r) = example else {
            return indeterminate_obligation(
                req.obligation,
                open.as_deref().unwrap_or("no motion samples"),
            );
        };
        if let Some(why) = open {
            r.status = Status::Indeterminate;
            r.detail.push_str(&format!(" ({why})"));
            return r;
        }
        if let Some(c) = &mut r.computed {
            if report.independent > 1 || limit.is_none() {
                c.basis = Some(Basis::Tested);
                c.open = Some(OpenPoint {
                    kind: OpenKind::Tested,
                    what: req.obligation.description.clone(),
                    why: Some(format!("{count} samples, between samples untested")),
                });
                r.detail.push_str(&format!(
                    " ({} at {count} samples)",
                    req.basis.and(Basis::Tested).tag()
                ));
            } else {
                c.basis = Some(Basis::Proven);
                r.detail.push_str(&format!(
                    " ({}, gap at least {}mm over the whole motion)",
                    req.basis.tag(),
                    trim(least)
                ));
            }
        }
        r
    }
}
