//! A requirement on an emitted machine, at the poses and with the bounds of its motion check.

use super::{
    indeterminate_obligation, measure, trim, At, ObligationResult, Poses, Reading, Status, Sure,
};
use crate::assembly::{AssemblyGraph, Transform};
use crate::basis::{Basis, OpenKind, OpenPoint};
use crate::geom::{GeometryBackend, Handle};
use crate::ir::{Calculation, CompareOp, Design, Measurement, Obligation, ShapeId};
use crate::motion_check::{self, MotionReport, Nearest, Shown, Sweep};
use std::collections::{BTreeMap, BTreeSet};

type Pairs = BTreeSet<(usize, usize)>;

struct Motion {
    graph: AssemblyGraph,
    report: MotionReport,
    base: Vec<Option<Transform>>,
    pairs: BTreeMap<(ShapeId, ShapeId), Pairs>,
}

#[derive(Default)]
pub(super) struct Motions(BTreeMap<usize, Motion>);

impl Motions {
    pub(super) fn judge(
        &mut self,
        design: &Design,
        poses: &mut Poses,
        backend: &mut impl GeometryBackend,
        obligation: &Obligation,
        calc: &Calculation,
        built: Vec<Reading>,
    ) -> ObligationResult {
        let mut worst: Option<ObligationResult> = None;
        for i in 0..poses.poses.len() {
            let pose = &poses.poses[i];
            let asks = |m: &Measurement| {
                let p = &m.predicate;
                p.metric.is_physical()
                    || poses
                        .held
                        .told_in(design, pose.root, &pose.frames, p)
                        .is_some()
            };
            if !calc.calls.iter().all(asks) {
                continue;
            }
            let motion = self.0.entry(i).or_insert_with(|| {
                let scoped = crate::joint::scoped_design(design, pose.root);
                let graph = crate::assembly::build_graph(&scoped);
                let pairs = motion_check::required_gaps(&scoped, &graph);
                let (report, base) = motion_check::for_requirements(&scoped, &graph, backend);
                Motion {
                    graph,
                    report,
                    base,
                    pairs,
                }
            });
            let unsupported = pose.error.is_some()
                || !pose.left_out.is_empty()
                || !pose.untraced.is_empty()
                || !design.printed_leaves.is_empty();
            let mut r = if unsupported {
                indeterminate_obligation(
                    obligation,
                    "the moving parts could not all be placed as rigid bodies",
                )
            } else {
                let calls = calc
                    .calls
                    .iter()
                    .zip(&built)
                    .map(|(call, fixed)| motion.input(design, poses, backend, i, call, fixed))
                    .collect::<Vec<_>>();
                motion.judge(design, backend, obligation, calc, &calls)
            };
            if poses.poses.len() > 1 {
                r.detail.push_str(&format!(" (emit #{})", i + 1));
            }
            if r.status == Status::Fail {
                return r;
            }
            let tested =
                |x: &ObligationResult| x.computed.as_ref().is_some_and(|c| c.open.is_some());
            if worst.as_ref().is_none_or(|old| {
                old.status == Status::Pass
                    && (r.status == Status::Indeterminate || tested(&r) && !tested(old))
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

struct Body {
    handle: Handle,
    member: Option<usize>,
}

enum Input {
    Fixed(Reading),
    Moving([Vec<Body>; 2]),
    Unknown,
}

impl Motion {
    fn input(
        &self,
        design: &Design,
        poses: &mut Poses,
        backend: &mut impl GeometryBackend,
        i: usize,
        call: &Measurement,
        fixed: &Reading,
    ) -> Input {
        let p = &call.predicate;
        if p.metric.is_physical() {
            let moves_apart = super::bodies(design, &[p.a]).iter().any(|body| {
                body.len() > 1
                    && body
                        .iter()
                        .any(|&part| self.graph.parts.iter().any(|m| m.shape == part))
            });
            return if moves_apart {
                Input::Unknown
            } else {
                Input::Fixed(fixed.clone())
            };
        }
        let pose = &poses.poses[i];
        let Some(super::Answer {
            some: false,
            told: Ok(told),
            own: None,
        }) = poses.held.told_in(design, pose.root, &pose.frames, p)
        else {
            return Input::Unknown;
        };
        if told.sure != Sure::Exactly {
            return Input::Unknown;
        }
        let mut side = |id| {
            let pieces = super::one_by_one(design, told.of(id));
            if pieces.is_empty() {
                return None;
            }
            pieces
                .into_iter()
                .map(|piece| {
                    let member = match piece.at {
                        At::Placed => Some(
                            self.graph
                                .parts
                                .iter()
                                .position(|m| m.shape == piece.shape)?,
                        ),
                        At::Built if poses.held.is_free(design, piece.shape) => None,
                        _ => return None,
                    };
                    let handle = poses.handle(design, told.root, piece, backend)?;
                    Some(Body { handle, member })
                })
                .collect::<Option<Vec<_>>>()
        };
        match (side(p.a), side(p.b)) {
            (Some(a), Some(b)) => Input::Moving([a, b]),
            _ => Input::Unknown,
        }
    }

    fn judge(
        &self,
        design: &Design,
        backend: &mut impl GeometryBackend,
        obligation: &Obligation,
        calc: &Calculation,
        calls: &[Input],
    ) -> ObligationResult {
        let report = &self.report;
        let mut open = report.error.clone();
        if report.sweeps.is_empty()
            || !report.unswept.is_empty()
            || !report.unswept_free.is_empty()
            || !report.unturned.is_empty()
        {
            open = Some("no complete sweep of the machine's drives".into());
        }
        let limit = calc.gap_limit();
        let lower = matches!(limit, Some((CompareOp::Ge | CompareOp::Gt, _)));
        let mut samples = 0;
        let mut least = f64::INFINITY;
        let mut example: Option<ObligationResult> = None;
        let mut uncertain = None;
        let mut drives = Vec::new();
        for sweep in &report.sweeps {
            let joint = sweep.joint;
            let name = format!("{} #{joint}", design.mech_joints[joint].kind.form());
            drives.push(name.clone());
            let shown = Shown::of(design, joint);
            if sweep.poses.len() != sweep.samples
                || !sweep.unsolved.is_empty()
                || !sweep.undecided.is_empty()
                || !sweep.unsettled.is_empty()
                || !sweep.out_of_range.is_empty()
                || !sweep.partly.is_empty()
            {
                open = Some(format!("some positions of {name} were not resolved"));
            }
            if let Some((op, threshold)) = limit {
                let call = &calc.calls[0];
                let p = &call.predicate;
                let pairs = self.pairs.get(&(p.a, p.b));
                let gap = Bound::of(sweep, pairs, calls.first());
                least = least.min(gap.least);
                if let Some((value, at, collision)) = gap.seen.filter(|_| lower) {
                    let mut r = calc.evaluate(obligation, vec![reading(call, Some([value; 2]))]);
                    if collision && threshold >= 0. {
                        overlap_failure(&mut r, None);
                    }
                    if r.status == Status::Fail {
                        return at_position(r, design, joint, at);
                    }
                }
                let covers = gap.complete
                    && match op {
                        CompareOp::Ge => gap.least >= threshold,
                        CompareOp::Gt => gap.least > threshold,
                        _ => false,
                    };
                if !covers {
                    open = Some(format!(
                        "the sweep does not bound this comparison on the whole travel of {name}"
                    ));
                }
            }
            for sample in &sweep.poses {
                let Ok(placements) = &sample.placements else {
                    open = Some(format!("a position of {name} could not be measured"));
                    continue;
                };
                samples += 1;
                let mark = backend.arena_mark();
                let mut overlap = None;
                let readings = calls
                    .iter()
                    .zip(&calc.calls)
                    .map(|(input, call)| {
                        input.at(
                            call,
                            &self.base,
                            placements,
                            backend,
                            limit.is_some_and(|(_, v)| lower && v == 0.),
                            &mut overlap,
                        )
                    })
                    .collect();
                let _ = backend.arena_truncate(mark);
                let mut r = calc.evaluate(obligation, readings);
                if let Some(volume) = overlap {
                    overlap_failure(&mut r, Some(volume));
                }
                let at = shown.value(sample.q);
                match r.status {
                    Status::Fail => return at_position(r, design, joint, at),
                    Status::Indeterminate if uncertain.is_none() => {
                        uncertain = Some(at_position(r.clone(), design, joint, at));
                    }
                    _ => {}
                }
                let smaller = |old: &ObligationResult| {
                    let value = |x: &ObligationResult| match calc.left.as_slice() {
                        [crate::ir::Term::Call(_)] => x.measured,
                        _ => x.threshold,
                    };
                    lower && value(&r) < value(old)
                };
                if example.as_ref().is_none_or(smaller) {
                    example = Some(at_position(r, design, joint, at));
                }
            }
        }
        if !lower || open.is_some() {
            if let Some(r) = uncertain {
                return r;
            }
        }
        let Some(mut r) = example else {
            return indeterminate_obligation(
                obligation,
                open.as_deref().unwrap_or("no motion samples"),
            );
        };
        if let Some(why) = open {
            r.status = Status::Indeterminate;
            r.detail.push_str(&format!(" ({why})"));
            return r;
        }
        let multi = report.independent > 1;
        let basis = if lower && !multi {
            Basis::Proven
        } else {
            Basis::Tested
        };
        r.status = Status::Pass;
        if let Some(c) = &mut r.computed {
            c.basis = Some(basis);
            if basis == Basis::Tested {
                let reason = if multi {
                    format!("{samples} samples, {} swept one at a time with the others parked, combinations moving together untested", drives.join(", "))
                } else {
                    format!("{samples} samples, between samples untested")
                };
                c.open = Some(OpenPoint {
                    kind: OpenKind::Tested,
                    what: obligation.description.clone(),
                    why: Some(reason),
                });
                r.detail
                    .push_str(&format!(" (TESTED at {samples} samples)"));
            } else {
                r.detail.push_str(&format!(
                    " (PROVEN, gap at least {}mm over the whole motion)",
                    trim(least)
                ));
            }
        }
        r
    }
}

fn reading(call: &Measurement, range: Option<[f64; 2]>) -> Reading {
    Reading {
        name: call.name.clone(),
        metric: call.predicate.metric,
        range,
        note: String::new(),
    }
}

impl Input {
    fn at(
        &self,
        call: &Measurement,
        base: &[Option<Transform>],
        placements: &[Option<Transform>],
        backend: &mut impl GeometryBackend,
        check_overlap: bool,
        overlap: &mut Option<f64>,
    ) -> Reading {
        let sides = match self {
            Self::Fixed(value) => return value.clone(),
            Self::Unknown => return reading(call, None),
            Self::Moving(sides) => sides,
        };
        let mut place = |parts: &[Body]| {
            let mut handles = Vec::new();
            for body in parts {
                let handle = if let Some(i) = body.member {
                    let delta = placements
                        .get(i)?
                        .as_ref()?
                        .compose(&base.get(i)?.as_ref()?.inverse());
                    let (axis, angle) = delta.axis_angle()?;
                    backend.locate(body.handle, axis, angle, delta.trans).ok()?
                } else {
                    body.handle
                };
                handles.push(handle);
            }
            match handles.as_slice() {
                [one] => Some(*one),
                _ => backend.compound(&handles).ok(),
            }
        };
        let (Some(a), Some(b)) = (place(&sides[0]), place(&sides[1])) else {
            return reading(call, None);
        };
        let measured = measure(call.predicate.metric, a, b, backend);
        let mut range = match measured {
            Ok(v) if v.is_finite() && v >= 0. => Some([v; 2]),
            Ok(_) => None,
            Err(e) => e.between,
        };
        if check_overlap && range.is_some_and(|[lo, _]| lo <= super::NEAR_BOUNDARY_EPSILON) {
            match backend.common_volume(a, b) {
                Ok(v) if v > super::NEAR_BOUNDARY_EPSILON => *overlap = Some(v),
                Ok(0.) => {}
                _ => range = None,
            }
        }
        reading(call, range)
    }
}

fn overlap_failure(r: &mut ObligationResult, volume: Option<f64>) {
    r.status = Status::Fail;
    let amount = volume
        .map(|v| format!("{}mm³ ", trim(v)))
        .unwrap_or_default();
    if let Some(call) = r.computed.as_ref().and_then(|c| c.readings.first()) {
        r.detail = format!(
            "{}, {amount}overlap violates the clearance limit",
            call.text()
        );
    }
}

fn at_position(
    mut r: ObligationResult,
    design: &Design,
    joint: usize,
    at: f64,
) -> ObligationResult {
    let shown = Shown::of(design, joint);
    let position = shown.text(at - shown.value(0.));
    let form = design.mech_joints[joint].kind.form();
    r.detail
        .push_str(&format!(", {form} #{joint} at {position}"));
    if let Some(c) = &mut r.computed {
        c.at = Some((joint, at));
        if r.status == Status::Fail {
            c.basis = Some(Basis::Tested);
        }
    }
    r
}

struct Bound {
    least: f64,
    seen: Option<(f64, f64, bool)>,
    complete: bool,
}

impl Bound {
    fn of(sweep: &Sweep, pairs: Option<&Pairs>, input: Option<&Input>) -> Self {
        let mut out = Self {
            least: f64::INFINITY,
            seen: None,
            complete: false,
        };
        let (Some(pairs), Some(Input::Moving(parts))) = (pairs, input) else {
            return out;
        };
        out.complete = sweep.others_apart
            && !pairs.is_empty()
            && parts.iter().flatten().all(|body| body.member.is_some());
        for &(a, b) in pairs {
            let same = |i: usize, j: usize| (i.min(j), i.max(j)) == (a, b);
            for p in sweep.pairs.iter().filter(|p| same(p.a, p.b)) {
                if p.status == Status::Fail {
                    out.seen = p.at.map(|at| (0., at, true));
                    out.complete = false;
                    return out;
                }
                out.complete &= p.status == Status::Pass && p.certified;
            }
            let Some(gap) = sweep.gaps.iter().find(|g| same(g.a, g.b)) else {
                out.complete = false;
                continue;
            };
            out.least = out.least.min(gap.nearest.least());
            if let Nearest::Seen { gap, at, .. } = gap.nearest {
                if out.seen.is_none_or(|(v, _, _)| gap < v) {
                    out.seen = Some((gap, at, false));
                }
            }
        }
        out
    }
}
