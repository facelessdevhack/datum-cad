//! Every motion with its pairs, and where everything stands at even steps of a drive.

use std::collections::BTreeSet;

use datum_core::diag::Severity;
use datum_core::discharge::Status;
use datum_core::ir::MechKind;
use datum_core::machine::Displacement;
use datum_core::motion_check::{MotionReport, Nearest, SteppedPose, Sweep, NO_REST};

use super::{
    exact, exact_all, status, AssemblyMotion, AssemblyPose, MotionPair, MotionTravel, NearHardware,
    OutsideRange, PoseBody, PoseJoint, Records, Scale, UndecidedTravel,
};
use crate::gaps;
use datum_core::Span;

/// Why the motion of a machine, or that of some of its drives, was not swept; `None` where it was, or
/// where nothing drives it.
fn why_not_swept(m: &MotionReport) -> Option<String> {
    if let Some(why) = &m.error {
        return Some(why.clone());
    }
    if let Some((_, why)) = m.unturned.first() {
        return Some(why.clone());
    }
    if !m.sweeps.is_empty() {
        // (Swept are as many as the budget lets.)
        let left_out = m.spring_diagnostics.first();
        return left_out.filter(|_| !m.unswept.is_empty()).map(coded);
    }
    if m.status() == Status::Pass {
        return None;
    }
    let fails = m.status() == Status::Fail;
    let all = m.statics.diagnostics.iter().chain(&m.spring_diagnostics);
    let mut worst = all.filter(|d| !fails || d.severity == Severity::Error);
    worst.next().map(coded)
}

fn coded(d: &datum_core::Diagnostic) -> String {
    match &d.code {
        Some(code) => format!("[{code}] {}", d.message),
        None => d.message.clone(),
    }
}

impl Records<'_> {
    fn drive_span(&self, drive: Option<usize>) -> Span {
        drive.map_or_else(
            || self.span(0),
            |j| self.design.mech_joints[self.design.motion_ref(j).joint].span,
        )
    }

    fn unswept(
        &self,
        motion: Option<&MotionReport>,
        poses: bool,
        mut emit: impl FnMut(Option<usize>, Status, &str),
    ) {
        let why = motion.and_then(why_not_swept);
        let Some(m) = motion else {
            if poses {
                emit(None, Status::Indeterminate, "no joint drives it");
            }
            return;
        };
        if !poses && why.is_none() {
            return;
        }
        let why = why.as_deref().unwrap_or("no joint drives it");
        let verdict = if poses || !m.sweeps.is_empty() {
            Status::Indeterminate
        } else {
            m.status()
        };
        if m.sweeps.is_empty() && m.unswept.is_empty() {
            emit(None, verdict, why);
        }
        for &drive in &m.unswept {
            let own = m.unturned.iter().find(|u| u.0 == drive);
            emit(Some(drive), verdict, own.map_or(why, |u| &u.1));
        }
    }

    pub fn motions(
        &self,
        motion: &MotionReport,
        brief: bool,
        mut emit: impl FnMut(Span, AssemblyMotion),
    ) {
        for s in &motion.sweeps {
            emit(
                self.drive_span(Some(s.driver().slot(self.design))),
                self.motion(s, brief),
            );
        }
        self.unswept(Some(motion), false, |drive, verdict, why| {
            let scale = drive.map(|j| Scale::of(self.design, j));
            let range = drive.and_then(|j| self.design.mech_joints[j].range);
            let end = |of: fn((f64, f64)) -> f64| Some(scale?.value(of(range?)));
            emit(
                self.drive_span(drive),
                AssemblyMotion {
                    assumptions: datum_core::mechanism::couple::assumptions(
                        self.design,
                        self.graph,
                    )
                    .iter()
                    .map(|p| p.line())
                    .collect(),
                    basis: self.support.overall().name().into(),
                    drive: drive.map(|j| self.joint_name(j)),
                    unit: scale.map(|s| s.unit().into()),
                    from_: end(|r| r.0),
                    to: end(|r| r.1),
                    samples: 0,
                    status: status(verdict),
                    reason: Some(why.into()),
                    joints: Vec::new(),
                    pairs_left_out: 0,
                    pairs: Vec::new(),
                    near_hardware: Vec::new(),
                    out_of_range: Vec::new(),
                    not_closed_at_drive: Vec::new(),
                    not_settled_at_drive: Vec::new(),
                    undecided: Vec::new(),
                },
            );
        });
    }

    fn motion(&self, s: &Sweep, brief: bool) -> AssemblyMotion {
        let scale = Scale::of(self.design, s.driver().slot(self.design));
        let mut pairs: Vec<(usize, usize)> = (s.pairs.iter().map(|p| (p.a, p.b)))
            .chain(s.gaps.iter().map(|g| (g.a, g.b)))
            .map(|(a, b)| (a.min(b), a.max(b)))
            .collect();
        pairs.sort_unstable();
        pairs.dedup();
        let all = pairs.len();
        let in_text: Option<BTreeSet<(usize, usize)>> = brief.then(|| {
            let others = gaps::Others::of(s, &self.held_apart);
            let mut named = gaps::told(s, &self.required);
            named.extend(others.in_short());
            named
        });
        let listed: Vec<MotionPair> = (pairs.into_iter())
            .filter_map(|pair| self.pair(s, scale, pair, in_text.as_ref()))
            .collect();

        AssemblyMotion {
            assumptions: self
                .support
                .laws(self.design, self.graph, s)
                .map(|law| law.assumption().line())
                .collect(),
            basis: self
                .support
                .motion(self.design, self.graph, s)
                .name()
                .into(),
            drive: Some(self.joint_name(s.driver().slot(self.design))),
            unit: Some(scale.unit().into()),
            from_: Some(scale.value(s.lo)),
            to: Some(scale.value(s.hi)),
            samples: s.samples,
            status: status(s.status()),
            reason: self.why(s, scale),
            joints: s
                .travels
                .iter()
                .map(|&(k, lo, hi)| {
                    let other = Scale::of(self.design, k);
                    MotionTravel {
                        joint: self.joint_name(k),
                        lowest: other.value(lo),
                        highest: other.value(hi),
                        unit: other.unit().into(),
                    }
                })
                .collect(),
            pairs_left_out: all - listed.len(),
            pairs: listed,
            near_hardware: s
                .fitted_gaps
                .iter()
                .map(|g| NearHardware {
                    between: g.names.clone(),
                    smallest_gap_mm: exact(g.gap),
                    smallest_gap_at_drive: scale.counted(g.at),
                })
                .collect(),
            out_of_range: s
                .out_of_range
                .iter()
                .map(|&(k, q, v)| {
                    let other = Scale::of(self.design, k);
                    OutsideRange {
                        joint: self.joint_name(k),
                        at_drive: scale.value(q),
                        value: other.value(v),
                        unit: other.unit().into(),
                    }
                })
                .collect(),
            not_closed_at_drive: s.unsolved.iter().map(|&q| scale.value(q)).collect(),
            not_settled_at_drive: s.unsettled.iter().map(|u| scale.value(u.0)).collect(),
            undecided: s
                .undecided
                .iter()
                .map(|u| UndecidedTravel {
                    from_drive: scale.value(u.from),
                    to_drive: scale.value(u.to),
                    samples: u.samples,
                    reason: u.text(|q| scale.shown.text(q)),
                })
                .collect(),
        }
    }

    /// What keeps the sweep from passing: the first of the worst.
    fn why(&self, s: &Sweep, scale: Scale) -> Option<String> {
        let worst = s.status();
        if worst == Status::Pass {
            return None;
        }
        if let Some(&q) = s.unsolved.first() {
            let at = scale.shown.text(q);
            return Some(match s.unsolved.len() - 1 {
                0 => format!("the loops do not close at driver {at}"),
                n => format!("the loops do not close at driver {at}, and at {n} more"),
            });
        }
        if let Some((q, why)) = s.unsettled.first() {
            return Some(format!(
                "{NO_REST} at driver {}: {why}",
                scale.shown.text(*q)
            ));
        }
        if let Some(&(k, ..)) = s.out_of_range.first() {
            return Some(format!("{} leaves its range", self.joint_name(k)));
        }
        if let (Status::Indeterminate, Some(u)) = (worst, s.undecided.first()) {
            return Some(u.text(|q| scale.shown.text(q)));
        }
        if let Some(p) = s.pairs.iter().find(|p| p.status == worst) {
            let [a, b] = [p.a, p.b].map(|m| self.name(m));
            return Some(format!("`{a}` / `{b}`: {}", p.detail));
        }
        let spring = |d: &&datum_core::Diagnostic| {
            (d.severity == Severity::Error) == (worst == Status::Fail)
        };
        s.spring_diagnostics.iter().find(spring).map(coded)
    }

    /// `in_text`: with `--brief`, the pairs whose gap the text tells; any other one that passed is
    /// counted, not listed (`None`).
    fn pair(
        &self,
        s: &Sweep,
        scale: Scale,
        (a, b): (usize, usize),
        in_text: Option<&BTreeSet<(usize, usize)>>,
    ) -> Option<MotionPair> {
        let is = |x: usize, y: usize| (x.min(y), x.max(y)) == (a, b);
        let judged = s.pairs.iter().find(|p| is(p.a, p.b));
        let gap = s.gaps.iter().find(|g| is(g.a, g.b));
        let (verdict, certified) = match judged {
            Some(p) => (p.status, p.status == Status::Pass && p.certified),
            None if s.others_apart => (Status::Pass, true),
            None => (Status::Indeterminate, false),
        };
        let asked = self.held_apart.contains(&(a, b));
        // Smallest seen and where, and what it is nowhere below.
        let (seen, at, least) = match gap.map(|g| g.nearest) {
            Some(Nearest::Seen { gap, at, least }) => (Some(gap), Some(at), Some(least)),
            Some(Nearest::Beyond { least } | Nearest::Unmeasured { least }) => {
                (None, None, Some(least).filter(|l| *l > 0.0))
            }
            None => (None, None, None),
        };
        if verdict == Status::Pass && in_text.is_some_and(|told| !told.contains(&(a, b))) {
            return None;
        }
        let reason = match judged {
            Some(p) => (p.status != Status::Pass).then(|| p.detail.clone()),
            None => (!s.others_apart).then(|| "not judged over the whole travel".to_string()),
        };
        let collides = judged.filter(|p| p.status == Status::Fail);
        let measured_as = gap.map_or(Vec::new(), |g| gaps::measured_as(g, &|m| self.name(m)));
        Some(MotionPair {
            a: self.name(a),
            b: self.name(b),
            status: status(verdict),
            reason,
            collides_at_drive: collides.and_then(|p| p.at).map(|q| scale.value(q)),
            clear_between_samples: certified,
            clearance_required: asked,
            smallest_gap_mm: seen.map(exact),
            smallest_gap_at_drive: at.map(|at| scale.counted(at)),
            gap_at_least_mm: least.map(exact),
            measured_as,
        })
    }

    /// Axis components in plain text have nine decimal places, in data twelve.
    pub fn poses(
        &self,
        motion: Option<&MotionReport>,
        plain: bool,
        mut emit: impl FnMut(Span, AssemblyPose),
    ) {
        let missing = |drive: Option<usize>, why: &str| AssemblyPose {
            drive: drive.map(|j| self.joint_name(j)),
            step: None,
            steps: None,
            drive_value: None,
            unit: drive.map(|j| Scale::of(self.design, j).unit().into()),
            status: status(Status::Indeterminate),
            reason: Some(why.into()),
            joints: Vec::new(),
            bodies: Vec::new(),
        };
        for s in motion.into_iter().flat_map(|m| &m.sweeps) {
            let span = self.drive_span(Some(s.driver().slot(self.design)));
            for (i, pose) in s.poses.iter().enumerate() {
                emit(span, self.pose(s, i + 1, pose, plain));
            }
            if s.poses.is_empty() {
                emit(
                    span,
                    missing(
                        Some(s.driver().slot(self.design)),
                        "the motion was not swept",
                    ),
                );
            }
        }
        self.unswept(motion, true, |drive, _, why| {
            emit(self.drive_span(drive), missing(drive, why))
        });
    }

    fn pose(&self, s: &Sweep, step: usize, pose: &SteppedPose, plain: bool) -> AssemblyPose {
        let scale = Scale::of(self.design, s.driver().slot(self.design));
        let joints = (pose.values.iter().enumerate())
            .filter_map(|(k, v)| {
                let scale = Scale::of(self.design, k);
                (*v).filter(|_| {
                    self.design.mech_joints[self.design.motion_ref(k).joint].kind != MechKind::Rest
                })
                .map(|v| PoseJoint {
                    joint: self.joint_name(k),
                    unit: scale.unit().into(),
                    value: scale.value(v),
                })
            })
            .collect();
        let outside: Vec<String> = (pose.out_of_range(self.design).into_iter())
            .map(|(k, _)| format!("{} is out of its range", self.joint_name(k)))
            .collect();
        let placed = |m: usize| match &pose.placements {
            Ok(at) => at.get(m).copied().flatten().is_some(),
            Err(_) => true,
        };
        let unplaced: Vec<String> = (0..self.graph.parts.len())
            .filter(|&m| !placed(m))
            .map(|m| format!("`{}`", self.name(m)))
            .collect();
        let (verdict, reason) = match &pose.placements {
            Err(no) if no.shown => (Status::Fail, Some(no.why.clone())),
            Err(no) => (Status::Indeterminate, Some(no.why.clone())),
            Ok(_) if !outside.is_empty() => (Status::Fail, Some(outside.join(", "))),
            Ok(_) if !unplaced.is_empty() => {
                let why = format!("nothing places {}", unplaced.join(", "));
                (Status::Indeterminate, Some(why))
            }
            Ok(_) => (Status::Pass, None),
        };

        let bodies = match &pose.placements {
            Err(_) => Vec::new(),
            Ok(at) => self
                .bodies
                .iter()
                .map(|b| {
                    let m = b.members[0];
                    let to = at.get(m).copied().flatten();
                    let way = to
                        .as_ref()
                        .and_then(|to| Some(Displacement::between(&self.solved.placement(m)?, to)));
                    PoseBody {
                        body: b.name.clone(),
                        shift_mm: way.map(|d| exact_all(d.shift)),
                        turn_deg: way.map(|d| exact(d.angle.to_degrees())),
                        turn_axis: way.map(|d| {
                            if plain {
                                exact_all(d.axis)
                            } else {
                                d.axis.map(|x| (x * 1e12).round() / 1e12 + 0.0)
                            }
                        }),
                    }
                })
                .collect(),
        };
        AssemblyPose {
            drive: Some(self.joint_name(s.driver().slot(self.design))),
            step: Some(step),
            steps: Some(s.poses.len()),
            drive_value: Some(scale.value(pose.q)),
            unit: Some(scale.unit().into()),
            status: status(verdict),
            reason,
            joints,
            bodies,
        }
    }
}
