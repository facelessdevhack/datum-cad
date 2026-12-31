//! What `datum assembly` knows of a machine beside its verdicts, handed out for a program: how it
//! can move, its joints and bodies, every motion with its pairs, and where everything stands at
//! even steps of a drive (`--poses`). With `--json` one record each, else a line.

use std::collections::BTreeSet;
use std::path::{Path, PathBuf};

use datum_core::assembly::{AssemblyGraph, LooseReport, SolveResult};
use datum_core::diag::SourceMap;
use datum_core::discharge::Status;
use datum_core::ir::{Design, MechKind};
use datum_core::machine::{self, Joint};
use datum_core::motion_check::{MotionReport, Shown};
use datum_core::Span;
use serde_json::{json, Value};

use crate::bodies::{Own, Written};
use crate::{gaps, report};

mod motion;
mod retention;

/// What the command was asked to hand out.
#[derive(Clone, Copy, Debug, Default)]
pub(crate) struct Asked<'a> {
    /// How many even steps of every drive; 0: none.
    pub(crate) poses: usize,
    /// The file for the assembled STEP, and what may be written over.
    pub(crate) step: Option<(&'a Path, Own<'a>)>,
    /// The folder for one STL per body, and what may be written over.
    pub(crate) bodies: Option<(&'a Path, Own<'a>)>,
    /// Which `emit` of the program it is, from 1.
    pub(crate) number: usize,
    /// A part is known not to be where it is required to be: no file is written.
    pub(crate) misplaced: bool,
    pub(crate) left_out: LeftOut,
}

/// The connectors that the checks do not look at, which the last line does not call reachable.
#[derive(Clone, Copy, Debug, Default)]
pub(crate) struct LeftOut {
    pub(crate) not_checked: usize,
    /// Those of W0368.
    pub(crate) joins_nothing: usize,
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

impl Body {
    pub(crate) fn file(&self) -> String {
        format!("{}.stl", self.stem)
    }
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
    /// The pairs of every `clearance` requirement.
    required: gaps::Required,
    /// All of them together, the smaller index first.
    held_apart: BTreeSet<(usize, usize)>,
    pub(crate) bodies: Vec<Body>,
}

/// Every digit that means something: a nanometre, a billionth of a degree. (No `-0`.)
pub(crate) fn exact(v: f64) -> f64 {
    (v * 1e9).round() / 1e9 + 0.0
}

fn exact_all(v: [f64; 3]) -> [f64; 3] {
    v.map(exact)
}

pub(crate) fn status(s: Status) -> String {
    s.tag().to_lowercase()
}

/// How a driver or joint value is told: in the unit of the source.
#[derive(Clone, Copy)]
pub(crate) struct Scale {
    shown: Shown,
    angular: bool,
}

impl Scale {
    pub(crate) fn of(design: &Design, joint: usize) -> Scale {
        Scale {
            shown: Shown::of(design, joint),
            angular: design.mech_joints[joint].kind.is_angular(),
        }
    }

    pub(crate) fn unit(self) -> &'static str {
        if self.angular {
            "deg"
        } else {
            "mm"
        }
    }

    /// Of a value that already counts as the source does.
    pub(crate) fn counted(self, v: f64) -> f64 {
        exact(if self.angular { v.to_degrees() } else { v })
    }

    pub(crate) fn value(self, q: f64) -> f64 {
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

/// A joint as the texts name it: `rail #0`.
pub(crate) fn joint_name(design: &Design, joint: usize) -> String {
    format!("{} #{joint}", design.mech_joints[joint].kind.form())
}

impl<'a> Machine<'a> {
    pub(crate) fn new(
        (design, graph, solved): (&'a Design, &'a AssemblyGraph, &'a SolveResult),
        source: &'a SourceMap,
        assembly: &'a str,
        asked: Asked<'a>,
    ) -> Machine<'a> {
        let names = datum_core::assembly::member_display_names(design, graph);
        let required = datum_core::motion_check::required_gaps(design, graph);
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
            held_apart: required.values().flatten().copied().collect(),
            required,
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

    /// Where `--bodies dir` has its files.
    pub(crate) fn body_files(&self, dir: &Path) -> Vec<PathBuf> {
        self.bodies.iter().map(|b| dir.join(b.file())).collect()
    }

    fn body_of(&self, member: usize) -> &str {
        let body = self.bodies.iter().find(|b| b.members.contains(&member));
        body.map_or("", |b| &b.name)
    }

    fn record(&self, kind: &str, span: Span, mut value: Value) {
        value["assembly"] = self.assembly.into();
        value["assembly_number"] = self.asked.number.into();
        report::record(kind, Some((self.source, span)), value);
    }

    fn joint_name(&self, joint: usize) -> String {
        joint_name(self.design, joint)
    }

    /// How it can move, its joints, its motions and its poses, once the motion check is through
    /// (`None`: nothing in it can move).
    pub(crate) fn report(&self, motion: Option<&MotionReport>, loose: &LooseReport) {
        let none = Vec::new();
        let sweeps = motion.map_or(&none, |m| &m.sweeps);
        let unswept = motion.map_or(&[][..], |m| &m.unswept);
        let drives: Vec<usize> = (sweeps.iter().map(|s| s.joint))
            .chain(unswept.iter().copied())
            .collect();
        self.freedom(&drives, motion, loose);
        if self.asked.parts_list() {
            for joint in machine::joints(self.design, self.graph, self.solved) {
                self.joint(&joint, &drives);
            }
        }
        for sweep in sweeps {
            self.motion(sweep);
        }
        let why = motion.and_then(motion::why_not_swept);
        if let (Some(why), Some(m)) = (&why, motion) {
            let verdict = match sweeps.is_empty() {
                true => m.status(),
                false => Status::Indeterminate,
            };
            if sweeps.is_empty() && unswept.is_empty() {
                self.no_motion(None, verdict, why);
            }
            for &drive in unswept {
                let own = m.unturned.iter().find(|u| u.0 == drive);
                self.no_motion(Some(drive), verdict, own.map_or(why, |u| &u.1));
            }
        }
        if self.asked.poses > 0 {
            for sweep in sweeps {
                self.poses(sweep);
            }
            let why = why.as_deref().unwrap_or("no joint drives it");
            if sweeps.is_empty() && unswept.is_empty() {
                self.no_poses(None, why);
            }
            for &drive in unswept {
                self.no_poses(Some(drive), why);
            }
        }
    }

    fn freedom(&self, drives: &[usize], motion: Option<&MotionReport>, loose: &LooseReport) {
        let found = machine::freedom(self.design, self.graph, drives);
        let statics = motion.map(|m| &m.statics);
        let balance =
            (statics.filter(|s| s.status() == Status::Pass)).and_then(|s| s.equilibrium.as_ref());
        // Those a spring or a stop holds where they are, and those that nothing does.
        let (settled, loosely): (Vec<usize>, Vec<usize>) = (found.free.iter())
            .partition(|j| balance.is_some_and(|b| !b.neutral_joints.contains(j)));
        if report::json() {
            let not_held: Vec<Value> = (loose.loose.iter())
                .map(|l| json!({ "part": self.name(l.member), "status": status(l.reason.status()), "reason": l.reason.label(), "detail": l.detail }))
                .collect();
            let ids = |all: &[usize]| all.iter().map(|&j| self.joint_name(j)).collect::<Vec<_>>();
            let value = json!({
                "degrees_of_freedom": found.degrees,
                "drives": ids(drives),
                "free_joints": ids(&found.free),
                "free_joints_settled_by_springs": ids(&settled),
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
        let still = format!("still free: {}", list(&loosely));
        let settles = format!("where springs and stops settle it: {}", list(&settled));
        let free = match (settled.as_slice(), loosely.as_slice()) {
            ([], []) => "nothing else is free".to_string(),
            ([], _) => still,
            (_, []) => settles,
            _ => format!("{settles}; {still}"),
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
                "joint": self.joint_name(j.joint),
                "form": j.kind.form(),
                "a": side(0),
                "b": side(1),
                "unit": scale.unit(),
                "range": range.map(|(lo, hi)| [lo, hi]),
                "value": j.value.map(|v| scale.value(v)),
                "is_drive": drives_it,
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

    /// The bodies, with what became of their files (`Err`: why there is none).
    pub(crate) fn list_bodies(&self, written: Option<Result<&[Written], &str>>) {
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
            let none = |why: &str| Written::Left {
                why: format!("no file was written: {why}"),
            };
            let file = match written {
                Some(Ok(all)) => all.get(i).cloned(),
                Some(Err(why)) => Some(none(why)),
                None => None,
            };
            let parts: Vec<String> = b.members.iter().map(|&m| self.name(m)).collect();
            // `parts[0]` of the graph is the ground.
            let ground = b.members.contains(&0);
            if report::json() {
                let mut value = json!({
                    "body": b.name,
                    "parts": parts,
                    "part_numbers": b.members,
                    "ground": ground,
                    "stl": Value::Null,
                    "volume_mm3": Value::Null,
                    "triangles": Value::Null,
                    "reason": Value::Null,
                });
                match file {
                    Some(Written::File {
                        path,
                        volume,
                        triangles,
                        ..
                    }) => {
                        value["stl"] = path.display().to_string().into();
                        value["volume_mm3"] = exact(volume).into();
                        value["triangles"] = triangles.into();
                    }
                    Some(Written::Left { why }) => value["reason"] = why.into(),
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
