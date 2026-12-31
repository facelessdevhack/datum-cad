//! Every motion with its pairs, and where everything stands at even steps of a drive.

use std::collections::BTreeSet;

use datum_core::diag::Severity;
use datum_core::discharge::Status;
use datum_core::ir::MechKind;
use datum_core::machine::Displacement;
use datum_core::motion_check::{MotionReport, Nearest, SteppedPose, Sweep, NO_REST};
use serde_json::{json, Value};

use super::{exact, exact_all, status, Body, Machine, Scale};
use crate::{gaps, report};

/// Why the motion of a machine, or that of some of its drives, was not swept; `None` where it was, or
/// where nothing drives it.
pub(super) fn why_not_swept(m: &MotionReport) -> Option<String> {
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

impl Machine<'_> {
    /// The record of a motion that was not swept.
    pub(super) fn no_motion(&self, drive: Option<usize>, verdict: Status, why: &str) {
        let scale = drive.map(|j| Scale::of(self.design, j));
        let range = drive.and_then(|j| self.design.motion_coordinate(j).range);
        let end = |of: fn((f64, f64)) -> f64| Some(scale?.value(of(range?)));
        let value = json!({
            "drive": drive.map(|j| self.joint_name(j)),
            "unit": scale.map(Scale::unit),
            "from": end(|r| r.0),
            "to": end(|r| r.1),
            "samples": 0,
            "status": status(verdict),
            "reason": why,
            "joints": [],
            "pairs_left_out": 0,
            "pairs": [],
            "near_hardware": [],
            "out_of_range": [],
            "not_closed_at_drive": [],
            "not_settled_at_drive": [],
            "undecided": [],
        });
        let span = drive.map_or(self.span(0), |j| {
            self.design.mech_joints[self.design.motion_ref(j).joint].span
        });
        self.record("motion", span, value);
    }

    /// (In text the sweep has its lines already: `print_motion`.)
    pub(super) fn motion(&self, s: &Sweep) {
        if !report::json() {
            return;
        }
        let scale = Scale::of(self.design, s.driver().slot(self.design));
        let mut pairs: Vec<(usize, usize)> = (s.pairs.iter().map(|p| (p.a, p.b)))
            .chain(s.gaps.iter().map(|g| (g.a, g.b)))
            .map(|(a, b)| (a.min(b), a.max(b)))
            .collect();
        pairs.sort_unstable();
        pairs.dedup();
        let all = pairs.len();
        let in_text: Option<BTreeSet<(usize, usize)>> = report::brief().then(|| {
            let others = gaps::Others::of(s, &self.held_apart);
            let mut named = gaps::told(s, &self.required);
            named.extend(others.in_short());
            named
        });
        let listed: Vec<Value> = (pairs.into_iter())
            .filter_map(|pair| self.pair(s, scale, pair, in_text.as_ref()))
            .collect();
        let hardware: Vec<Value> = (s.fitted_gaps.iter())
            .map(|g| {
                json!({
                    "between": g.names,
                    "smallest_gap_mm": exact(g.gap),
                    "smallest_gap_at_drive": scale.counted(g.at),
                })
            })
            .collect();
        let out_of_range: Vec<Value> = (s.out_of_range.iter())
            .map(|&(k, q, v)| {
                let other = Scale::of(self.design, k);
                json!({
                    "joint": self.joint_name(k),
                    "at_drive": scale.value(q),
                    "value": other.value(v),
                    "unit": other.unit(),
                })
            })
            .collect();
        let joints: Vec<Value> = (s.travels.iter())
            .map(|&(k, lo, hi)| {
                let other = Scale::of(self.design, k);
                json!({
                    "joint": self.joint_name(k),
                    "lowest": other.value(lo),
                    "highest": other.value(hi),
                    "unit": other.unit(),
                })
            })
            .collect();
        let undecided: Vec<Value> = (s.undecided.iter())
            .map(|u| {
                json!({
                    "from_drive": scale.value(u.from),
                    "to_drive": scale.value(u.to),
                    "samples": u.samples,
                    "reason": u.text(|q| scale.shown.text(q)),
                })
            })
            .collect();
        let mut value = json!({
            "drive": self.joint_name(s.driver().slot(self.design)),
            "unit": scale.unit(),
            "from": scale.value(s.lo),
            "to": scale.value(s.hi),
            "samples": s.samples,
            "status": status(s.status()),
            "reason": self.why(s, scale),
            "joints": joints,
            "pairs_left_out": all - listed.len(),
            "pairs": listed,
            "near_hardware": hardware,
            "out_of_range": out_of_range,
            "not_closed_at_drive": s.unsolved.iter().map(|&q| scale.value(q)).collect::<Vec<_>>(),
            "not_settled_at_drive": s.unsettled.iter().map(|u| scale.value(u.0)).collect::<Vec<_>>(),
            "undecided": undecided,
        });
        let points = datum_core::mechanism::couple::assumptions(self.design, self.graph);
        if !points.is_empty() {
            value["assumptions"] = json!(points.iter().map(|p| p.line()).collect::<Vec<_>>());
        }
        self.record("motion", self.design.mech_joints[s.joint].span, value);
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
    ) -> Option<Value> {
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
        Some(json!({
            "a": self.name(a),
            "b": self.name(b),
            "status": status(verdict),
            "reason": reason,
            "collides_at_drive": collides.and_then(|p| p.at).map(|q| scale.value(q)),
            "clear_between_samples": certified,
            "clearance_required": asked,
            "smallest_gap_mm": seen.map(exact),
            "smallest_gap_at_drive": at.map(|at| scale.counted(at)),
            "gap_at_least_mm": least.map(exact),
            "measured_as": measured_as,
        }))
    }

    pub(super) fn poses(&self, s: &Sweep) {
        for (i, pose) in s.poses.iter().enumerate() {
            self.pose(s, (i + 1, s.poses.len()), pose);
        }
        if s.poses.is_empty() {
            self.no_poses(
                Some(s.driver().slot(self.design)),
                "the motion was not swept",
            );
        }
    }

    pub(super) fn no_poses(&self, drive: Option<usize>, why: &str) {
        if report::json() {
            let value = json!({
                "drive": drive.map(|j| self.joint_name(j)),
                "step": Value::Null,
                "steps": Value::Null,
                "drive_value": Value::Null,
                "unit": drive.map(|j| Scale::of(self.design, j).unit()),
                "status": status(Status::Indeterminate),
                "reason": why,
                "joints": [],
                "bodies": [],
            });
            let span = drive.map_or(self.span(0), |j| {
                self.design.mech_joints[self.design.motion_ref(j).joint].span
            });
            self.record("pose", span, value);
        } else {
            let of = drive.map_or(String::new(), |j| format!(" of {}", self.joint_name(j)));
            report::line(format_args!("no poses{of}: {why}"));
        }
    }

    fn pose(&self, s: &Sweep, (step, steps): (usize, usize), pose: &SteppedPose) {
        let scale = Scale::of(self.design, s.driver().slot(self.design));
        let joints: Vec<(usize, Scale, f64)> = (pose.values.iter().enumerate())
            .filter_map(|(k, v)| {
                let scale = Scale::of(self.design, k);
                (*v).filter(|_| {
                    self.design.mech_joints[self.design.motion_ref(k).joint].kind != MechKind::Rest
                })
                .map(|v| (k, scale, scale.value(v)))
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
        let moved: Vec<(&Body, Option<Displacement>)> = match &pose.placements {
            Err(_) => Vec::new(),
            Ok(at) => (self.bodies.iter())
                .map(|b| {
                    let m = b.members[0];
                    let to = at.get(m).copied().flatten();
                    let way = |to| Some(Displacement::between(&self.solved.placement(m)?, to));
                    (b, to.as_ref().and_then(way))
                })
                .collect(),
        };
        if report::json() {
            let joints: Vec<Value> = (joints.iter())
                .map(|(k, scale, v)| {
                    json!({ "joint": self.joint_name(*k), "value": v, "unit": scale.unit() })
                })
                .collect();
            let bodies: Vec<Value> = (moved.iter())
                .map(|(b, way)| {
                    let axis = |d: &Displacement| d.axis.map(|x| (x * 1e12).round() / 1e12 + 0.0);
                    json!({
                        "body": b.name,
                        "shift_mm": way.map(|d| exact_all(d.shift)),
                        "turn_deg": way.map(|d| exact(d.angle.to_degrees())),
                        "turn_axis": way.as_ref().map(axis),
                    })
                })
                .collect();
            let value = json!({
                "drive": self.joint_name(s.driver().slot(self.design)),
                "step": step,
                "steps": steps,
                "drive_value": scale.value(pose.q),
                "unit": scale.unit(),
                "status": status(verdict),
                "reason": reason,
                "joints": joints,
                "bodies": bodies,
            });
            self.record("pose", self.design.mech_joints[s.joint].span, value);
            return;
        }
        let others: Vec<String> = (joints.iter())
            .filter(|(k, ..)| *k != s.driver().slot(self.design))
            .map(|(k, scale, v)| format!("{} {v}{}", self.joint_name(*k), scale.sign()))
            .collect();
        report::line(format_args!(
            "pose {step} of {steps}, {} at {}{}: {}",
            self.joint_name(s.driver().slot(self.design)),
            scale.value(pose.q),
            scale.sign(),
            match &reason {
                Some(why) => why.clone(),
                None if others.is_empty() => "no other joint".to_string(),
                None => others.join(", "),
            }
        ));
        for (b, way) in &moved {
            let text = match way {
                None => "nothing places it".to_string(),
                Some(d) => {
                    let [x, y, z] = exact_all(d.shift);
                    let [u, v, w] = exact_all(d.axis);
                    let turn = exact(d.angle.to_degrees());
                    format!("shift ({x}, {y}, {z}) mm, turn {turn}° about ({u}, {v}, {w})")
                }
            };
            report::line(format_args!("  `{}`: {text}", b.name));
        }
    }
}
