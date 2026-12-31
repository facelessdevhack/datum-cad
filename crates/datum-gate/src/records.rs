//! Machine records in the units of the source, shared by assembly JSON and Python.
//! Every position is relative to the emitted assembly.

use std::collections::BTreeSet;

use datum_core::assembly::{AssemblyGraph, SolveResult};
use datum_core::ir::Design;
use datum_core::machine::{self, Joint};
use datum_core::motion_check::MotionReport;
use datum_core::Span;

use crate::gaps;
use crate::told::{exact, joint_name, status, Scale};

mod motion;
mod retention;
pub use retention::way_out;

macro_rules! records {
    ($($name:ident { $($(#[$attr:meta])* $field:ident: $ty:ty,)* })*) => {
        $(
            #[cfg_attr(feature = "python", pyo3::pyclass(module = "datum._native", frozen, get_all, from_py_object))]
            #[derive(Clone, Debug, serde::Serialize)]
            pub struct $name {
                $($(#[$attr])* pub $field: $ty,)*
            }
        )*

        #[cfg(feature = "python")]
        pub fn register(module: &pyo3::Bound<'_, pyo3::types::PyModule>) -> pyo3::PyResult<()> {
            use pyo3::types::PyModuleMethods;
            $(module.add_class::<$name>()?;)*
            Ok(())
        }
    };
}

records! {
    JointSide {
        part: String,
        interface: String,
        body: String,
    }
    AssemblyJoint {
        joint: String,
        form: String,
        a: JointSide,
        b: JointSide,
        unit: String,
        range: Option<[f64; 2]>,
        value: Option<f64>,
        is_drive: bool,
        point_mm: Option<[f64; 3]>,
        axis: Option<[f64; 3]>,
    }
    AssemblyBody {
        #[serde(skip_serializing_if="Option::is_none")]
        basis: Option<String>,
        body: String,
        parts: Vec<String>,
        part_numbers: Vec<usize>,
        ground: bool,
        stl: Option<String>,
        volume_mm3: Option<f64>,
        triangles: Option<usize>,
        reason: Option<String>,
    }
    PoseJoint {
        joint: String,
        value: f64,
        unit: String,
    }
    PoseBody {
        body: String,
        shift_mm: Option<[f64; 3]>,
        turn_deg: Option<f64>,
        turn_axis: Option<[f64; 3]>,
    }
    AssemblyPose {
        drive: Option<String>,
        step: Option<usize>,
        steps: Option<usize>,
        drive_value: Option<f64>,
        unit: Option<String>,
        status: String,
        reason: Option<String>,
        joints: Vec<PoseJoint>,
        bodies: Vec<PoseBody>,
    }
    MotionTravel {
        joint: String,
        lowest: f64,
        highest: f64,
        unit: String,
    }
    MotionPair {
        a: String,
        b: String,
        status: String,
        reason: Option<String>,
        collides_at_drive: Option<f64>,
        clear_between_samples: bool,
        clearance_required: bool,
        smallest_gap_mm: Option<f64>,
        smallest_gap_at_drive: Option<f64>,
        gap_at_least_mm: Option<f64>,
        measured_as: Vec<String>,
    }
    NearHardware {
        between: [String; 2],
        smallest_gap_mm: f64,
        smallest_gap_at_drive: f64,
    }
    OutsideRange {
        joint: String,
        at_drive: f64,
        value: f64,
        unit: String,
    }
    UndecidedTravel {
        from_drive: f64,
        to_drive: f64,
        samples: usize,
        reason: String,
    }
    AssemblyMotion {
        basis: String,
        #[serde(skip_serializing_if="Vec::is_empty")]
        assumptions: Vec<String>,
        drive: Option<String>,
        unit: Option<String>,
        #[serde(rename = "from")]
        from_: Option<f64>,
        to: Option<f64>,
        samples: usize,
        status: String,
        reason: Option<String>,
        joints: Vec<MotionTravel>,
        pairs_left_out: usize,
        pairs: Vec<MotionPair>,
        near_hardware: Vec<NearHardware>,
        out_of_range: Vec<OutsideRange>,
        not_closed_at_drive: Vec<f64>,
        not_settled_at_drive: Vec<f64>,
        undecided: Vec<UndecidedTravel>,
    }
    RetentionObstacle {
        part: String,
        met_within_mm: Option<f64>,
    }
    RetentionClaim {
        basis: String,
        part: String,
        partner: String,
        connector: Option<String>,
        joint: Option<String>,
        way_out: String,
        direction: [f64; 3],
        status: String,
        reason: String,
        held_by: Option<String>,
        in_the_way: Vec<RetentionObstacle>,
        passes_turned_deg: Option<f64>,
        passes_aside: bool,
        on_guide_for_mm: Option<f64>,
        off_after_mm: Option<f64>,
        room_mm: Option<f64>,
        room_deg: Option<f64>,
        open_towards: Option<[f64; 3]>,
        tested_mm: Option<f64>,
        tested_deg: Option<f64>,
    }
}

/// The parts that move as one.
pub struct Body {
    pub name: String,
    /// The stem of its file.
    pub stem: String,
    pub members: Vec<usize>,
}

impl Body {
    pub fn file(&self) -> String {
        format!("{}.stl", self.stem)
    }
}

/// One emitted assembly.
pub struct Records<'a> {
    support: &'a datum_core::retention::Support,
    pub design: &'a Design,
    pub graph: &'a AssemblyGraph,
    /// The machine as it is emitted.
    pub solved: &'a SolveResult,
    /// By member.
    names: Vec<String>,
    /// The pairs of every `clearance` requirement.
    required: gaps::Required,
    /// All of them together, the smaller index first.
    held_apart: BTreeSet<(usize, usize)>,
    pub bodies: Vec<Body>,
}

fn exact_all(v: [f64; 3]) -> [f64; 3] {
    v.map(exact)
}

impl<'a> Records<'a> {
    pub fn new(
        design: &'a Design,
        graph: &'a AssemblyGraph,
        solved: &'a SolveResult,
        support: &'a datum_core::retention::Support,
    ) -> Records<'a> {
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
        Records {
            support,
            design,
            graph,
            solved,
            names,
            held_apart: required.values().flatten().copied().collect(),
            required,
            bodies,
        }
    }

    pub fn name(&self, member: usize) -> String {
        let name = self.names.get(member).cloned();
        name.unwrap_or_else(|| format!("part #{member}"))
    }

    /// Where a part is made in the source.
    pub fn span(&self, member: usize) -> Span {
        let shape = self.graph.parts.get(member).map(|p| p.shape.0);
        let node = shape.and_then(|s| self.design.shapes.get(s));
        node.map_or(Span::new(0, 0), |n| n.span)
    }

    fn body_of(&self, member: usize) -> &str {
        let body = self.bodies.iter().find(|b| b.members.contains(&member));
        body.map_or("", |b| &b.name)
    }

    pub fn joint_name(&self, joint: usize) -> String {
        joint_name(self.design, joint)
    }

    pub fn body(&self, b: &Body) -> AssemblyBody {
        let basis = self.support.bodies(b.members.iter().copied());
        AssemblyBody {
            basis: (basis != datum_core::basis::Basis::Proven).then(|| basis.name().to_owned()),
            body: b.name.clone(),
            parts: b.members.iter().map(|&m| self.name(m)).collect(),
            part_numbers: b.members.clone(),
            ground: b.members.contains(&0),
            stl: None,
            volume_mm3: None,
            triangles: None,
            reason: None,
        }
    }

    pub fn joint(&self, j: &Joint, drives: &[usize]) -> AssemblyJoint {
        let slot = datum_core::ir::MotionRef {
            joint: j.joint,
            component: j.component,
        }
        .slot(self.design);
        let scale = Scale::of(self.design, slot);
        let side = |i: usize| JointSide {
            part: self.name(j.members[i]),
            interface: j.interfaces[i].clone(),
            body: self.body_of(j.members[i]).into(),
        };
        AssemblyJoint {
            joint: self.joint_name(slot),
            form: j.kind.form().into(),
            a: side(0),
            b: side(1),
            unit: scale.unit().into(),
            range: self
                .design
                .motion_coordinate(slot)
                .range
                .map(|(lo, hi)| [scale.value(lo), scale.value(hi)]),
            value: j.value.map(|v| scale.value(v)),
            is_drive: drives.contains(&slot),
            point_mm: j.point.map(exact_all),
            axis: j.axis.map(exact_all),
        }
    }
}

pub fn drives(design: &Design, motion: Option<&MotionReport>) -> Vec<usize> {
    motion
        .into_iter()
        .flat_map(|m| {
            m.sweeps
                .iter()
                .map(|s| s.driver().slot(design))
                .chain(m.unswept.iter().copied())
        })
        .collect()
}
