//! Every motion with its pairs, and where everything stands at even steps of a drive.

use datum_core::diag::Severity;
use datum_core::discharge::Status;
use datum_core::ir::MechKind;
use datum_core::machine::Displacement;
use datum_core::motion_check::{Nearest, SteppedPose, Sweep, GAP_MM, NEAR_MM};
use serde_json::{json, Value};

use super::{exact, exact_all, status, Body, Machine, Scale};
use crate::report;

impl Machine<'_> {
    /// (In text the sweep has its lines already: `print_motion`.)
    pub(super) fn motion(&self, s: &Sweep) {
        if !report::json() {
            return;
        }
        let scale = Scale::of(self.design, s.joint);
        let mut pairs: Vec<(usize, usize)> = (s.pairs.iter().map(|p| (p.a, p.b)))
            .chain(s.gaps.iter().map(|g| (g.a, g.b)))
            .map(|(a, b)| (a.min(b), a.max(b)))
            .collect();
        pairs.sort_unstable();
        pairs.dedup();
        let all = pairs.len();
        let listed: Vec<Value> = (pairs.into_iter())
            .filter_map(|pair| self.pair(s, scale, pair))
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
        let value = json!({
            "drive": self.joint_name(s.joint),
            "unit": scale.unit(),
            "from": scale.value(s.lo),
            "to": scale.value(s.hi),
            "samples": s.samples,
            "status": status(s.status()),
            "reason": self.why(s),
            "joints": joints,
            "pairs_left_out": all - listed.len(),
            "pairs": listed,
            "out_of_range": out_of_range,
            "not_closed_at_drive": s.unsolved.iter().map(|&q| scale.value(q)).collect::<Vec<_>>(),
        });
        self.record("motion", self.design.mech_joints[s.joint].span, value);
    }

    /// What keeps the sweep from passing: the first of the worst.
    fn why(&self, s: &Sweep) -> Option<String> {
        let worst = s.status();
        if worst == Status::Pass {
            return None;
        }
        if !s.unsolved.is_empty() {
            let (n, of) = (s.unsolved.len(), s.samples);
            return Some(format!("the loops do not close at {n} of {of} samples"));
        }
        if let Some(&(k, ..)) = s.out_of_range.first() {
            return Some(format!("{} leaves its range", self.joint_name(k)));
        }
        if let Some(p) = s.pairs.iter().find(|p| p.status == worst) {
            let [a, b] = [p.a, p.b].map(|m| self.name(m));
            return Some(format!("`{a}` / `{b}`: {}", p.detail));
        }
        let spring = |d: &&datum_core::Diagnostic| {
            (d.severity == Severity::Error) == (worst == Status::Fail)
        };
        let d = s.spring_diagnostics.iter().find(spring)?;
        Some(match &d.code {
            Some(code) => format!("[{code}] {}", d.message),
            None => d.message.clone(),
        })
    }

    /// `None`: with `--brief` it is counted, not listed.
    fn pair(&self, s: &Sweep, scale: Scale, (a, b): (usize, usize)) -> Option<Value> {
        let is = |x: usize, y: usize| (x.min(y), x.max(y)) == (a, b);
        let judged = s.pairs.iter().find(|p| is(p.a, p.b));
        let gap = s.gaps.iter().find(|g| is(g.a, g.b));
        let (verdict, certified) = match judged {
            Some(p) => (p.status, p.status == Status::Pass && p.certified),
            None if s.others_apart => (Status::Pass, true),
            None => (Status::Indeterminate, false),
        };
        let asked = self.held_apart.contains(&(a, b));
        // Smallest seen and where, and what no sample is below.
        let (seen, at, least) = match gap.map(|g| g.nearest) {
            Some(Nearest::Seen { gap, at, least }) => (Some(gap), Some(at), Some(least)),
            Some(Nearest::Beyond) => (None, None, Some(GAP_MM)),
            Some(Nearest::Unmeasured) | None => (None, None, None),
        };
        let told = asked || least.is_none() || seen.is_some_and(|g| g < NEAR_MM);
        if report::brief() && verdict == Status::Pass && !told {
            return None;
        }
        let reason = match judged {
            Some(p) => (p.status != Status::Pass).then(|| p.detail.clone()),
            None => (!s.others_apart).then(|| "not judged over the whole travel".to_string()),
        };
        let collides = judged.filter(|p| p.status == Status::Fail);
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
        }))
    }

    pub(super) fn poses(&self, s: &Sweep) {
        for (i, pose) in s.poses.iter().enumerate() {
            self.pose(s, (i + 1, s.poses.len()), pose);
        }
        if s.poses.is_empty() {
            self.no_poses("the motion was not swept");
        }
    }

    pub(super) fn no_poses(&self, why: &str) {
        if report::json() {
            let value = json!({
                "drive": Value::Null,
                "step": Value::Null,
                "steps": Value::Null,
                "drive_value": Value::Null,
                "unit": Value::Null,
                "status": status(Status::Indeterminate),
                "reason": why,
                "joints": [],
                "bodies": [],
            });
            self.record("pose", self.span(0), value);
        } else {
            report::line(format_args!("no poses: {why}"));
        }
    }

    fn pose(&self, s: &Sweep, (step, steps): (usize, usize), pose: &SteppedPose) {
        let scale = Scale::of(self.design, s.joint);
        let joints: Vec<(usize, Scale, f64)> = (pose.values.iter().enumerate())
            .filter_map(|(k, v)| {
                let scale = Scale::of(self.design, k);
                (*v).filter(|_| self.design.mech_joints[k].kind != MechKind::Rest)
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
                "drive": self.joint_name(s.joint),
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
            .filter(|(k, ..)| *k != s.joint)
            .map(|(k, scale, v)| format!("{} {v}{}", self.joint_name(*k), scale.sign()))
            .collect();
        report::line(format_args!(
            "pose {step} of {steps}, {} at {}{}: {}",
            self.joint_name(s.joint),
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
