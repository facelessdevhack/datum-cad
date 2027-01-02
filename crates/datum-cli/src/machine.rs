//! What `datum assembly` knows of a machine beside its verdicts, handed out for a program: how it
//! can move, its joints and bodies, every motion with its pairs, and where everything stands at
//! even steps of a drive (`--poses`). With `--json` one record each, else a line.

use std::ops::Deref;
use std::path::{Path, PathBuf};

use datum_core::assembly::{AssemblyGraph, LooseReport, SolveResult};
use datum_core::diag::SourceMap;
use datum_core::discharge::Status;
use datum_core::ir::{Design, MechKind};
use datum_core::machine::{self, Joint};
use datum_core::motion_check::MotionReport;
use datum_core::Span;
pub(crate) use datum_gate::records::Body;
use datum_gate::records::{drives, Records};
use datum_gate::told::{exact, status, Scale};
use serde_json::{json, Value};

use crate::bodies::{Own, Written};
use crate::report;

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
    pub(crate) holds_rejected: bool,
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

/// One emitted assembly.
pub(crate) struct Machine<'a> {
    records: Records<'a>,
    pub(crate) source: &'a SourceMap,
    assembly: &'a str,
    asked: Asked<'a>,
}

impl<'a> Deref for Machine<'a> {
    type Target = Records<'a>;

    fn deref(&self) -> &Self::Target {
        &self.records
    }
}

impl<'a> Machine<'a> {
    pub(crate) fn new(
        (design, graph, solved): (&'a Design, &'a AssemblyGraph, &'a SolveResult),
        source: &'a SourceMap,
        assembly: &'a str,
        asked: Asked<'a>,
        support: &'a datum_core::retention::Support,
    ) -> Machine<'a> {
        Machine {
            records: Records::new(design, graph, solved, support),
            source,
            assembly,
            asked,
        }
    }

    /// Where `--bodies dir` has its files.
    pub(crate) fn body_files(&self, dir: &Path) -> Vec<PathBuf> {
        self.bodies.iter().map(|b| dir.join(b.file())).collect()
    }

    fn record(&self, kind: &str, span: Span, mut value: Value) {
        value["assembly"] = self.assembly.into();
        value["assembly_number"] = self.asked.number.into();
        report::record(kind, Some((self.source, span)), value);
    }

    /// How it can move, its joints, its motions and its poses, once the motion check is through
    /// (`None`: nothing in it can move).
    pub(crate) fn report(&self, motion: Option<&MotionReport>, loose: &LooseReport) {
        let drives = drives(self.design, motion);
        self.freedom(&drives, motion, loose);
        if self.asked.parts_list() {
            for joint in machine::joints(self.design, self.graph, self.solved) {
                self.joint(&joint, &drives);
            }
        }
        if let Some(m) = motion.filter(|_| report::json()) {
            self.records.motions(m, report::brief(), |span, record| {
                self.record("motion", span, json!(record));
            });
        }
        if self.asked.poses > 0 {
            self.records.poses(motion, !report::json(), |span, pose| {
                if report::json() {
                    self.record("pose", span, json!(pose));
                } else {
                    motion::print_pose(&pose);
                }
            });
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
        let scale = Scale::of(
            self.design,
            datum_core::ir::MotionRef {
                joint: j.joint,
                component: j.component,
            }
            .slot(self.design),
        );
        let record = self.records.joint(j, drives);
        if report::json() {
            self.record("joint", j.span, json!(record));
            return;
        }
        let a = &record.a.part;
        let b = &record.b.part;
        let sign = scale.sign();
        let range = match record.range {
            Some([lo, hi]) => format!("{lo}{sign} to {hi}{sign}"),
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
            record.joint,
            record.a.interface,
            record.b.interface,
            if record.is_drive { ", the drive" } else { "" },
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
            let mut value = self.records.body(b);
            if report::json() {
                match file {
                    Some(Written::File {
                        path,
                        volume,
                        triangles,
                        ..
                    }) => {
                        value.stl = Some(path.display().to_string());
                        value.volume_mm3 = Some(exact(volume));
                        value.triangles = Some(triangles);
                    }
                    Some(Written::Left { why }) => value.reason = Some(why),
                    None => {}
                }
                self.record("body", self.span(b.members[0]), json!(value));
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
            let parts: Vec<String> = value.parts.iter().map(|p| format!("`{p}`")).collect();
            report::line(format_args!(
                "body `{}`{}: {}{file}",
                b.name,
                if value.ground { " (ground)" } else { "" },
                parts.join(", ")
            ));
        }
    }
}
