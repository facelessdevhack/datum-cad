//! What `datum assembly` knows of a machine beside its verdicts, handed out for a program: how it
//! can move, its joints and bodies, every motion with its pairs, and where everything stands at
//! even steps of a drive (`--poses`). With `--json` one record each, else a line.

use std::path::Path;

use datum_core::assembly::{AssemblyGraph, LooseReport, SolveResult};
use datum_core::diag::SourceMap;
use datum_core::discharge::Status;
use datum_core::ir::{Design, MechKind};
use datum_core::machine::{self, Displacement, Joint};
use datum_core::motion_check::{MotionReport, Nearest, Shown, SteppedPose, Sweep, GAP_MM, NEAR_MM};
use datum_core::Span;
use serde_json::{json, Value};

use crate::bodies::Written;
use crate::report;

mod retention;

/// What the command was asked to hand out.
#[derive(Clone, Copy, Debug, Default)]
pub(crate) struct Asked<'a> {
    /// How many even steps of every drive; 0: none.
    pub(crate) poses: usize,
    /// The folder for one STL per body.
    pub(crate) bodies: Option<&'a Path>,
}

impl Asked<'_> {
    /// Joints and bodies are listed for whoever wants numbers of the machine, and in a full report.
    fn parts_list(&self) -> bool {
        self.poses > 0 || self.bodies.is_some() || !report::brief()
    }
}

/// The parts that move as one.
pub(crate) struct Body {
    pub(crate) name: String,
    /// The stem of its file.
    pub(crate) stem: String,
    pub(crate) members: Vec<usize>,
}

/// One emitted assembly.
pub(crate) struct Machine<'a> {
    pub(crate) design: &'a Design,
    pub(crate) graph: &'a AssemblyGraph,
    /// The machine as it is emitted.
    pub(crate) solved: &'a SolveResult,
    pub(crate) source: &'a SourceMap,
    assembly: &'a str,
    asked: Asked<'a>,
    /// By member.
    names: Vec<String>,
    pub(crate) bodies: Vec<Body>,
}

/// Every digit that means something: a nanometre, a billionth of a degree. (No `-0`.)
fn exact(v: f64) -> f64 {
    (v * 1e9).round() / 1e9 + 0.0
}

fn exact_all(v: [f64; 3]) -> [f64; 3] {
    v.map(exact)
}

fn status(s: Status) -> String {
    s.tag().to_lowercase()
}

/// How a driver or joint value is told: in the unit of the source.
#[derive(Clone, Copy)]
struct Scale {
    shown: Shown,
    angular: bool,
}

impl Scale {
    fn of(design: &Design, joint: usize) -> Scale {
        Scale {
            shown: Shown::of(design, joint),
            angular: design.mech_joints[joint].kind.is_angular(),
        }
    }

    fn unit(self) -> &'static str {
        if self.angular {
            "deg"
        } else {
            "mm"
        }
    }

    /// Of a value that already counts as the source does.
    fn counted(self, v: f64) -> f64 {
        exact(if self.angular { v.to_degrees() } else { v })
    }

    fn value(self, q: f64) -> f64 {
        self.counted(self.shown.value(q))
    }

    fn sign(self) -> &'static str {
        if self.angular {
            "°"
        } else {
            "mm"
        }
    }
}

impl<'a> Machine<'a> {
    pub(crate) fn new(
        (design, graph, solved): (&'a Design, &'a AssemblyGraph, &'a SolveResult),
        source: &'a SourceMap,
        assembly: &'a str,
        asked: Asked<'a>,
    ) -> Machine<'a> {
        let names = datum_core::assembly::member_display_names(design, graph);
        let members = machine::bodies(design, graph);
        let first: Vec<String> = members.iter().map(|m| names[m[0]].clone()).collect();
        let stems = datum_core::part_plan::file_stems(&first);
        let bodies = (first.into_iter().zip(stems).zip(members))
            .map(|((name, stem), members)| Body {
                name,
                stem,
                members,
            })
            .collect();
        Machine {
            design,
            graph,
            solved,
            source,
            assembly,
            asked,
            names,
            bodies,
        }
    }

    pub(crate) fn name(&self, member: usize) -> String {
        let name = self.names.get(member).cloned();
        name.unwrap_or_else(|| format!("part #{member}"))
    }

    /// Where a part is made in the source.
    pub(crate) fn span(&self, member: usize) -> Span {
        let shape = self.graph.parts.get(member).map(|p| p.shape.0);
        let node = shape.and_then(|s| self.design.shapes.get(s));
        node.map_or(Span::new(0, 0), |n| n.span)
    }

    fn body_of(&self, member: usize) -> &str {
        let body = self.bodies.iter().find(|b| b.members.contains(&member));
        body.map_or("", |b| &b.name)
    }

    fn record(&self, kind: &str, span: Span, mut value: Value) {
        value["assembly"] = self.assembly.into();
        report::record(kind, Some((self.source, span)), value);
    }

    fn joint_name(&self, joint: usize) -> String {
        format!("{} #{joint}", self.design.mech_joints[joint].kind.form())
    }

    fn joint_id(&self, joint: usize) -> Value {
        json!({ "joint": joint, "form": self.design.mech_joints[joint].kind.form() })
    }

    /// How it can move, its joints, its motions and its poses, once the motion check is through
    /// (`None`: nothing in it can move).
    pub(crate) fn report(&self, motion: Option<&MotionReport>, loose: &LooseReport) {
        let none = Vec::new();
        let sweeps = motion.map_or(&none, |m| &m.sweeps);
        let drives: Vec<usize> = sweeps.iter().map(|s| s.joint).collect();
        let settled = motion.is_some_and(|m| m.statics.applies());
        self.freedom(&drives, settled, loose);
        if self.asked.parts_list() {
            for joint in machine::joints(self.design, self.graph, self.solved) {
                self.joint(&joint, &drives);
            }
        }
        let error = motion.and_then(|m| m.error.as_deref());
        if let Some(why) = error {
            let value = json!({ "status": status(Status::Indeterminate), "reason": why });
            self.record("motion", self.span(0), value);
        }
        for sweep in sweeps {
            self.motion(sweep);
        }
        if self.asked.poses > 0 {
            for sweep in sweeps {
                self.poses(sweep);
            }
            if sweeps.is_empty() {
                self.no_poses(match (error, motion) {
                    (Some(why), _) => why,
                    (None, Some(m)) if m.status() != Status::Pass => "the motion was not swept",
                    _ => "no joint drives it",
                });
            }
        }
    }

    fn freedom(&self, drives: &[usize], settled: bool, loose: &LooseReport) {
        let found = machine::freedom(self.design, self.graph, drives);
        if report::json() {
            let not_held: Vec<Value> = (loose.loose.iter())
                .map(|l| json!({ "part": self.name(l.member), "status": status(l.reason.status()), "reason": l.reason.label() }))
                .collect();
            let ids = |all: &[usize]| all.iter().map(|&j| self.joint_id(j)).collect::<Vec<_>>();
            let value = json!({
                "degrees_of_freedom": found.degrees,
                "drives": ids(drives),
                "free": ids(&found.free),
                "held_by_springs": settled,
                "not_held": not_held,
            });
            self.record("freedom", self.span(0), value);
            return;
        }
        if found.degrees == 0 && drives.is_empty() {
            return;
        }
        let list = |all: &[usize]| {
            let names: Vec<String> = all.iter().map(|&j| self.joint_name(j)).collect();
            names.join(", ")
        };
        let ways = match found.degrees {
            1 => "1 degree of freedom".to_string(),
            n => format!("{n} degrees of freedom"),
        };
        let driven = match drives {
            [] => "nothing drives it".to_string(),
            _ => format!("driven by {}", list(drives)),
        };
        let free = match (found.free.as_slice(), settled) {
            ([], _) => "nothing else is free".to_string(),
            (free, false) => format!("still free: {}", list(free)),
            (free, true) => format!("where springs and stops settle it: {}", list(free)),
        };
        report::line(format_args!("can move: {ways}, {driven}; {free}"));
    }

    fn joint(&self, j: &Joint, drives: &[usize]) {
        let spec = &self.design.mech_joints[j.joint];
        let scale = Scale::of(self.design, j.joint);
        let range = spec
            .range
            .map(|(lo, hi)| (scale.value(lo), scale.value(hi)));
        let drives_it = drives.contains(&j.joint);
        let [a, b] = [0, 1].map(|i| self.name(j.members[i]));
        if report::json() {
            let side = |i: usize| {
                json!({
                    "part": self.name(j.members[i]),
                    "interface": j.interfaces[i],
                    "body": self.body_of(j.members[i]),
                })
            };
            let value = json!({
                "joint": j.joint,
                "form": j.kind.form(),
                "a": side(0),
                "b": side(1),
                "unit": scale.unit(),
                "range": range.map(|(lo, hi)| [lo, hi]),
                "drive": drives_it,
                "point_mm": j.point.map(exact_all),
                "axis": j.axis.map(exact_all),
            });
            self.record("joint", j.span, value);
            return;
        }
        let sign = scale.sign();
        let range = match range {
            Some((lo, hi)) => format!("{lo}{sign} to {hi}{sign}"),
            None if j.kind == MechKind::Rest => "set down".to_string(),
            None => "no range".to_string(),
        };
        let triple = |v: [f64; 3]| {
            let [x, y, z] = v.map(|x| (x * 1e6).round() / 1e6 + 0.0);
            format!("({x}, {y}, {z})")
        };
        let place = match (j.point, j.axis) {
            (Some(p), Some(n)) => format!(", at {} along {}", triple(p), triple(n)),
            (Some(p), None) => format!(", at {}", triple(p)),
            _ => String::new(),
        };
        report::line(format_args!(
            "joint {}: `{a}.{}` / `{b}.{}`, {range}{}{place}",
            self.joint_name(j.joint),
            j.interfaces[0],
            j.interfaces[1],
            if drives_it { ", the drive" } else { "" },
        ));
    }

    /// (In text the sweep has its lines already: `print_motion`.)
    fn motion(&self, s: &Sweep) {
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
        let mut listed = Vec::new();
        let mut left_out = 0;
        for (a, b) in pairs {
            let is = |x: usize, y: usize| (x.min(y), x.max(y)) == (a, b);
            let judged = s.pairs.iter().find(|p| is(p.a, p.b));
            let gap = s.gaps.iter().find(|g| is(g.a, g.b));
            let verdict = judged.map_or(Status::Pass, |p| p.status);
            let near = |g: &Nearest| matches!(g, Nearest::Seen { gap, .. } if *gap < NEAR_MM);
            let told = verdict != Status::Pass
                || gap.is_some_and(|g| {
                    g.asked || near(&g.nearest) || g.nearest == Nearest::Unmeasured
                });
            if report::brief() && !told {
                left_out += 1;
                continue;
            }
            let mut pair = json!({
                "a": self.name(a),
                "b": self.name(b),
                "status": status(verdict),
                "required": gap.is_some_and(|g| g.asked),
            });
            // (A pair the sweep has no verdict on: its boxes stay apart over the whole of it.)
            if verdict == Status::Pass {
                pair["between_samples"] = judged
                    .map_or(s.status() == Status::Pass, |p| p.certified)
                    .into();
            }
            if let Some(p) = judged.filter(|p| p.status != Status::Pass) {
                pair["reason"] = p.detail.clone().into();
                if let Some(q) = p.at {
                    pair["collides_at"] = scale.value(q).into();
                }
            }
            match gap.map(|g| g.nearest) {
                Some(Nearest::Seen { gap, at, least }) => {
                    pair["gap"] = "seen".into();
                    pair["gap_mm"] = exact(gap).into();
                    pair["gap_at"] = scale.counted(at).into();
                    pair["no_sample_below_mm"] = exact(least).into();
                }
                Some(Nearest::Beyond) => {
                    pair["gap"] = "beyond".into();
                    pair["gap_more_than_mm"] = GAP_MM.into();
                }
                Some(Nearest::Unmeasured) | None => pair["gap"] = "not measured".into(),
            }
            listed.push(pair);
        }
        let out_of_range: Vec<Value> = (s.out_of_range.iter())
            .map(|&(k, q, v)| {
                let other = Scale::of(self.design, k);
                json!({
                    "joint": k,
                    "at": scale.value(q),
                    "value": other.value(v),
                    "unit": other.unit(),
                })
            })
            .collect();
        let mut value = json!({
            "drive": self.joint_id(s.joint),
            "unit": scale.unit(),
            "from": scale.value(s.lo),
            "to": scale.value(s.hi),
            "samples": s.samples,
            "status": status(s.status()),
            "moves_with_it": s.moved_with,
            "pairs": listed,
            "out_of_range": out_of_range,
            "not_closed_at": s.unsolved.iter().map(|&q| scale.value(q)).collect::<Vec<_>>(),
        });
        if left_out > 0 {
            value["pairs_left_out"] = left_out.into();
        }
        self.record("motion", self.design.mech_joints[s.joint].span, value);
    }

    fn poses(&self, s: &Sweep) {
        for (i, pose) in s.poses.iter().enumerate() {
            self.pose(s, (i + 1, s.poses.len()), pose);
        }
        if s.poses.is_empty() {
            self.no_poses("the motion was not swept");
        }
    }

    fn no_poses(&self, why: &str) {
        if report::json() {
            let value = json!({ "status": status(Status::Indeterminate), "reason": why });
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
        let outside: Vec<String> = (pose.values.iter().enumerate())
            .filter(|&(k, v)| {
                let range = self.design.mech_joints[k].range;
                matches!((v, range), (Some(v), Some((lo, hi))) if *v < lo - 1e-6 || *v > hi + 1e-6)
            })
            .map(|(k, _)| format!("{} is out of its range", self.joint_name(k)))
            .collect();
        let (verdict, reason) = match &pose.placements {
            // (Whether another way round would close is not said.)
            None => (
                Status::Fail,
                Some("no pose found: the machine does not close here".to_string()),
            ),
            Some(_) if !outside.is_empty() => (Status::Fail, Some(outside.join(", "))),
            Some(_) => (Status::Pass, None),
        };
        let moved: Vec<(&Body, Option<Displacement>)> = match &pose.placements {
            None => Vec::new(),
            Some(at) => (self.bodies.iter())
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
                .map(|(k, scale, v)| json!({ "joint": k, "value": v, "unit": scale.unit() }))
                .collect();
            let bodies: Vec<Value> = (moved.iter())
                .map(|(b, way)| match way {
                    Some(d) => json!({
                        "body": b.name,
                        "shift_mm": exact_all(d.shift),
                        "turn_deg": exact(d.angle.to_degrees()),
                        "turn_axis": d.axis.map(|x| (x * 1e12).round() / 1e12 + 0.0),
                    }),
                    None => json!({ "body": b.name, "reason": "nothing places it" }),
                })
                .collect();
            let mut value = json!({
                "drive": self.joint_id(s.joint),
                "step": step,
                "steps": steps,
                "at": scale.value(pose.q),
                "unit": scale.unit(),
                "status": status(verdict),
                "joints": joints,
                "bodies": bodies,
            });
            if let Some(why) = reason {
                value["reason"] = why.into();
            }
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

    /// The bodies, with what became of their files.
    pub(crate) fn list_bodies(&self, written: Option<&[Written]>) {
        if !self.asked.parts_list() {
            return;
        }
        // (A machine that cannot move needs no list of what moves as one.)
        let moves = self
            .design
            .mech_joints
            .iter()
            .any(|j| j.kind != MechKind::Rest);
        for (i, b) in self.bodies.iter().enumerate() {
            let file = written.and_then(|w| w.get(i));
            let parts: Vec<String> = b.members.iter().map(|&m| self.name(m)).collect();
            // `parts[0]` of the graph is the ground.
            let ground = b.members.contains(&0);
            if report::json() {
                let mut value = json!({ "body": b.name, "parts": parts, "ground": ground });
                match file {
                    Some(Written::File {
                        path,
                        volume,
                        triangles,
                        ..
                    }) => {
                        value["stl"] = path.display().to_string().into();
                        value["volume_mm3"] = (*volume).into();
                        value["triangles"] = (*triangles).into();
                    }
                    Some(Written::Left { why }) => {
                        value["stl"] = Value::Null;
                        value["reason"] = why.clone().into();
                    }
                    None => {}
                }
                self.record("body", self.span(b.members[0]), value);
                continue;
            }
            if !moves && self.asked.bodies.is_none() {
                continue;
            }
            let file = match file {
                Some(Written::File { path, .. }) => format!(", in {}", path.display()),
                Some(Written::Left { why }) => format!(", NOT WRITTEN: {why}"),
                None => String::new(),
            };
            let parts: Vec<String> = parts.iter().map(|p| format!("`{p}`")).collect();
            report::line(format_args!(
                "body `{}`{}: {}{file}",
                b.name,
                if ground { " (ground)" } else { "" },
                parts.join(", ")
            ));
        }
    }
}
