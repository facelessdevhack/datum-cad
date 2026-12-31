//! Composable, structured assembly checks (`CollisionCheckReport`,
//! `RetentionCheckReport`, `InsertionCheckReport`, `AccessibilityCheckReport`,
//! `MotionCheckReport`) sharing a single cached [`OcctBackend`] per [`PyDesign`].
//!
//! Each check mirrors `datum assembly`'s analysis views (`mechanism::check_view` /
//! `mechanism::retention_view` when printed threads are present) and runs with the
//! Python GIL released (`py.detach`).

use datum_core::gear_drive::meshing::Meshed;
use std::collections::{BTreeMap, BTreeSet};

use datum_core::accessibility::{self, AccessibilityReport, Reach};
use datum_core::assembly::{
    self, member_display_names, AssemblyGraph, ClaimKind, LooseReport, SolveResult,
};
use datum_core::assembly_collision::{
    self, CollisionReport, PairFilter, SpringObstacle, PREFILTER_MARGIN_MM, PRESS_FIT_ALLOWANCE,
};
use datum_core::bodies;
use datum_core::diag::{render_all_mapped, Diagnostic, Style};
use datum_core::discharge::{Status, NEAR_BOUNDARY_EPSILON};
use datum_core::geom::{BBox, GeometryBackend, GeometryResult, Handle};
use datum_core::insertion::{self, HardwareKind, InsertionOrder, OrderOutcome};
use datum_core::ir::{Design, ShapeId};
use datum_core::mechanism;
use datum_core::motion_check::{self, MotionReport, Nearest, Shown};
use datum_core::retention::{self, RetentionReport};
use datum_gate::records::{
    self, AssemblyBody, AssemblyJoint, AssemblyMotion, AssemblyPose, Records, RetentionClaim,
};
use datum_occt::OcctBackend;
use pyo3::exceptions::{PyKeyError, PyRuntimeError, PyTypeError, PyValueError};
use pyo3::prelude::*;
use pyo3::types::{PyMapping, PyString};

use crate::design::PyDiagnostic;
use crate::session::{
    extract_angle_deg_or_qty, extract_vec3_mm, extract_vec3_scalar, DesignShared, GeometryError,
    LoweredSession,
};

// ---------------------------------------------------------------------------
// 1. Collision check report types
// ---------------------------------------------------------------------------

#[pyclass(name = "CollisionPairInfo", module = "datum._native", from_py_object)]
#[derive(Clone, Debug)]
pub struct PyCollisionPairInfo {
    #[pyo3(get)]
    pub part_a: String,
    #[pyo3(get)]
    pub part_b: String,
    /// Measured common volume in mm³, when obtained.
    #[pyo3(get)]
    pub overlap_mm3: Option<f64>,
    /// `"PASS"`, `"FAIL"`, or `"INDETERMINATE"`: not measured.
    #[pyo3(get)]
    pub status: String,
    #[pyo3(get)]
    pub detail: String,
}

#[pymethods]
impl PyCollisionPairInfo {
    fn __repr__(&self) -> String {
        match self.overlap_mm3 {
            Some(v) => format!(
                "CollisionPairInfo({} / {}: {}, overlap={:.4} mm³)",
                self.part_a, self.part_b, self.status, v
            ),
            None => format!(
                "CollisionPairInfo({} / {}: {})",
                self.part_a, self.part_b, self.status
            ),
        }
    }
}

#[pyclass(
    name = "HardwareCollisionInfo",
    module = "datum._native",
    from_py_object
)]
#[derive(Clone, Debug)]
pub struct PyHardwareCollisionInfo {
    /// Hardware kind: `"nut"`, `"washer"`, `"bolt_hardware"`, or `"spring"`.
    #[pyo3(get)]
    pub kind: String,
    #[pyo3(get)]
    pub part: String,
    #[pyo3(get)]
    pub other: String,
    /// Measured common volume in mm³, when obtained.
    #[pyo3(get)]
    pub overlap_mm3: Option<f64>,
    #[pyo3(get)]
    pub status: String,
    #[pyo3(get)]
    pub detail: String,
}

#[pymethods]
impl PyHardwareCollisionInfo {
    fn __repr__(&self) -> String {
        match self.overlap_mm3 {
            Some(v) => format!(
                "HardwareCollisionInfo({}: {} vs {}: {}, overlap={:.4} mm³)",
                self.kind, self.part, self.other, self.status, v
            ),
            None => format!(
                "HardwareCollisionInfo({}: {} vs {}: {})",
                self.kind, self.part, self.other, self.status
            ),
        }
    }
}

#[pyclass(
    name = "CollisionCheckReport",
    module = "datum._native",
    from_py_object
)]
#[derive(Clone, Debug)]
pub struct PyCollisionCheckReport {
    /// `False` also where something could not be measured.
    #[pyo3(get)]
    pub passed: bool,
    /// A pair overlaps by more than contact.
    #[pyo3(get)]
    pub has_collision: bool,
    /// Every pair of parts, also those that passed.
    #[pyo3(get)]
    pub pairs: Vec<PyCollisionPairInfo>,
    /// The pairs that collide.
    #[pyo3(get)]
    pub failed_pairs: Vec<PyCollisionPairInfo>,
    #[pyo3(get)]
    pub nuts: Vec<PyHardwareCollisionInfo>,
    #[pyo3(get)]
    pub washers: Vec<PyHardwareCollisionInfo>,
    #[pyo3(get)]
    pub bolt_hardware: Vec<PyHardwareCollisionInfo>,
    #[pyo3(get)]
    pub springs: Vec<PyHardwareCollisionInfo>,
    #[pyo3(get)]
    pub warnings: Vec<PyDiagnostic>,
    #[pyo3(get)]
    pub rendered: String,
}

#[pymethods]
impl PyCollisionCheckReport {
    fn __bool__(&self) -> bool {
        self.passed
    }

    fn __repr__(&self) -> String {
        format!(
            "CollisionCheckReport(passed={}, has_collision={}, pairs={}, failed_pairs={}, nuts={}, washers={}, bolt_hardware={})",
            self.passed,
            self.has_collision,
            self.pairs.len(),
            self.failed_pairs.len(),
            self.nuts.len(),
            self.washers.len(),
            self.bolt_hardware.len()
        )
    }
}

// ---------------------------------------------------------------------------
// 1b. Rigid-sweep check report types
// ---------------------------------------------------------------------------

#[pyclass(name = "SweepCollisionInfo", module = "datum._native", from_py_object)]
#[derive(Clone, Debug)]
pub struct PySweepCollisionInfo {
    /// Step index (`1..=steps`, or `0..=steps` when `include_start=True`).
    #[pyo3(get)]
    pub step: usize,
    /// Sweep fraction `step / steps` in `[0.0, 1.0]`.
    #[pyo3(get)]
    pub fraction: f64,
    #[pyo3(get)]
    pub part_a: String,
    #[pyo3(get)]
    pub part_b: String,
    /// Measured common volume in mm³, when obtained.
    #[pyo3(get)]
    pub overlap_mm3: Option<f64>,
    #[pyo3(get)]
    pub status: String,
    #[pyo3(get)]
    pub detail: String,
}

#[pymethods]
impl PySweepCollisionInfo {
    fn __repr__(&self) -> String {
        match self.overlap_mm3 {
            Some(v) => format!(
                "SweepCollisionInfo(step={}, t={:.3}, {} / {}: {}, overlap={:.4} mm³)",
                self.step, self.fraction, self.part_a, self.part_b, self.status, v
            ),
            None => format!(
                "SweepCollisionInfo(step={}, t={:.3}, {} / {}: {})",
                self.step, self.fraction, self.part_a, self.part_b, self.status
            ),
        }
    }
}

#[pyclass(name = "SweepCheckReport", module = "datum._native", from_py_object)]
#[derive(Clone, Debug)]
pub struct PySweepCheckReport {
    /// `False` also where a step could not be measured. Between the steps nothing is measured.
    #[pyo3(get)]
    pub passed: bool,
    #[pyo3(get)]
    pub has_collision: bool,
    #[pyo3(get)]
    pub steps_checked: usize,
    #[pyo3(get)]
    pub first_collision_step: Option<usize>,
    #[pyo3(get)]
    pub first_collision_fraction: Option<f64>,
    /// One entry for each pair and step that did not pass.
    #[pyo3(get)]
    pub collisions: Vec<PySweepCollisionInfo>,
    #[pyo3(get)]
    pub rendered: String,
}

#[pymethods]
impl PySweepCheckReport {
    fn __bool__(&self) -> bool {
        self.passed
    }

    fn __repr__(&self) -> String {
        format!(
            "SweepCheckReport(passed={}, has_collision={}, steps_checked={}, first_collision_step={:?}, collisions={})",
            self.passed,
            self.has_collision,
            self.steps_checked,
            self.first_collision_step,
            self.collisions.len()
        )
    }
}

// ---------------------------------------------------------------------------
// 2. Retention check report types
// ---------------------------------------------------------------------------

#[pyclass(name = "LoosePartInfo", module = "datum._native", from_py_object)]
#[derive(Clone, Debug)]
pub struct PyLoosePartInfo {
    #[pyo3(get)]
    pub name: String,
    #[pyo3(get)]
    pub reason: String,
    /// The directions in which nothing holds it.
    #[pyo3(get)]
    pub free_dofs: Vec<String>,
}

#[pymethods]
impl PyLoosePartInfo {
    fn __repr__(&self) -> String {
        format!(
            "LoosePartInfo(name={:?}, reason={:?}, free_dofs={:?})",
            self.name, self.reason, self.free_dofs
        )
    }
}

#[pyclass(name = "RetentionClaimInfo", module = "datum._native", from_py_object)]
#[derive(Clone, Debug)]
pub struct PyRetentionClaimInfo {
    #[pyo3(get)]
    pub basis: String,
    #[pyo3(get)]
    pub part: String,
    /// Claim kind: `"lift"`, `"spin"`, `"axial"`, or `"travel"`.
    #[pyo3(get)]
    pub kind: String,
    #[pyo3(get)]
    pub status: String,
    #[pyo3(get)]
    pub blockers: Vec<String>,
    #[pyo3(get)]
    pub holder: Option<String>,
    #[pyo3(get)]
    pub detail: String,
}

#[pymethods]
impl PyRetentionClaimInfo {
    fn __repr__(&self) -> String {
        format!(
            "RetentionClaimInfo(part={:?}, kind={:?}, status={}, holder={:?})",
            self.part, self.kind, self.status, self.holder
        )
    }
}

#[pyclass(name = "RestContactInfo", module = "datum._native", from_py_object)]
#[derive(Clone, Debug)]
pub struct PyRestContactInfo {
    #[pyo3(get)]
    pub basis: String,
    #[pyo3(get)]
    pub part: String,
    #[pyo3(get)]
    pub support: String,
    #[pyo3(get)]
    pub status: String,
    /// Measured separation in mm, when obtained.
    #[pyo3(get)]
    pub gap_mm: Option<f64>,
    #[pyo3(get)]
    pub detail: String,
}

#[pymethods]
impl PyRestContactInfo {
    fn __repr__(&self) -> String {
        format!(
            "RestContactInfo(part={:?}, support={:?}, status={}, gap_mm={:?})",
            self.part, self.support, self.status, self.gap_mm
        )
    }
}

#[pyclass(
    name = "RetentionCheckReport",
    module = "datum._native",
    from_py_object
)]
#[derive(Clone, Debug)]
pub struct PyRetentionCheckReport {
    /// `False` also where something could not be measured.
    #[pyo3(get)]
    pub passed: bool,
    /// Parts that no connector joins to the rest.
    #[pyo3(get)]
    pub disconnected: Vec<String>,
    /// Parts that can come off or move.
    #[pyo3(get)]
    pub loose: Vec<PyLoosePartInfo>,
    /// What holds each part that a joint leaves movable.
    #[pyo3(get)]
    pub claims: Vec<PyRetentionClaimInfo>,
    /// The contact of each `rest(…)`.
    #[pyo3(get)]
    pub rests: Vec<PyRestContactInfo>,
    #[pyo3(get)]
    pub diagnostics: Vec<PyDiagnostic>,
    #[pyo3(get)]
    pub rendered: String,
}

#[pymethods]
impl PyRetentionCheckReport {
    fn __bool__(&self) -> bool {
        self.passed
    }

    fn __repr__(&self) -> String {
        format!(
            "RetentionCheckReport(passed={}, disconnected={}, loose={}, claims={}, rests={})",
            self.passed,
            self.disconnected.len(),
            self.loose.len(),
            self.claims.len(),
            self.rests.len()
        )
    }
}

// ---------------------------------------------------------------------------
// 3. Insertion check report types
// ---------------------------------------------------------------------------

#[pyclass(name = "InsertionStepInfo", module = "datum._native", from_py_object)]
#[derive(Clone, Debug)]
pub struct PyInsertionStepInfo {
    /// 0-based step index in mounting order.
    #[pyo3(get)]
    pub step: usize,
    #[pyo3(get)]
    pub part: String,
    /// Unit world withdrawal direction (`None` for ground or non-straight paths).
    #[pyo3(get)]
    pub withdrawal_dir: Option<Vec<f64>>,
    /// Step kind: `"ground"`, `"straight"`, `"two_step"`, `"threading"`,
    /// `"rigid_path"`, `"joint"`, or `"part"`.
    #[pyo3(get)]
    pub kind: String,
}

#[pymethods]
impl PyInsertionStepInfo {
    fn __repr__(&self) -> String {
        format!(
            "InsertionStepInfo(step={}, part={:?}, kind={:?}, withdrawal_dir={:?})",
            self.step, self.part, self.kind, self.withdrawal_dir
        )
    }
}

#[pyclass(
    name = "InsertionCheckReport",
    module = "datum._native",
    from_py_object
)]
#[derive(Clone, Debug)]
pub struct PyInsertionCheckReport {
    #[pyo3(get)]
    pub basis: String,
    /// An order was found. `False` also where none was found and none ruled out.
    #[pyo3(get)]
    pub passed: bool,
    /// `"ORDERED"`, `"BLOCKED"`, or `"INDETERMINATE"`.
    #[pyo3(get)]
    pub outcome: String,
    /// The parts in the order they are put together.
    #[pyo3(get)]
    pub order: Vec<String>,
    /// Parts that have no way in, or none was found.
    #[pyo3(get)]
    pub blocked: Vec<String>,
    #[pyo3(get)]
    pub steps: Vec<PyInsertionStepInfo>,
    /// Screws and nuts that have no way in, or none was found, each with the reason.
    #[pyo3(get)]
    pub stuck_hardware: Vec<String>,
    #[pyo3(get)]
    pub warnings: Vec<PyDiagnostic>,
    #[pyo3(get)]
    pub detail: String,
    #[pyo3(get)]
    pub rendered: String,
}

#[pymethods]
impl PyInsertionCheckReport {
    fn __bool__(&self) -> bool {
        self.passed
    }

    fn __repr__(&self) -> String {
        format!(
            "InsertionCheckReport(passed={}, outcome={:?}, order={}, blocked={}, stuck_hardware={})",
            self.passed,
            self.outcome,
            self.order.len(),
            self.blocked.len(),
            self.stuck_hardware.len()
        )
    }
}

// ---------------------------------------------------------------------------
// 4. Accessibility check report types
// ---------------------------------------------------------------------------

#[pyclass(name = "FastenerAccessInfo", module = "datum._native", from_py_object)]
#[derive(Clone, Debug)]
pub struct PyFastenerAccessInfo {
    /// Its designation.
    #[pyo3(get)]
    pub fastener: String,
    #[pyo3(get)]
    pub part_a: String,
    #[pyo3(get)]
    pub part_b: String,
    /// `"PASS"`, `"FAIL"`, or `"INDETERMINATE"`: not measured.
    #[pyo3(get)]
    pub status: String,
    #[pyo3(get)]
    pub reachable: bool,
    /// The part that is in the way of the tool.
    #[pyo3(get)]
    pub blocker: Option<String>,
    #[pyo3(get)]
    pub detail: String,
}

#[pymethods]
impl PyFastenerAccessInfo {
    fn __repr__(&self) -> String {
        format!(
            "FastenerAccessInfo(fastener={:?}, {} / {}: {}, reachable={}, blocker={:?})",
            self.fastener, self.part_a, self.part_b, self.status, self.reachable, self.blocker
        )
    }
}

#[pyclass(
    name = "AccessibilityCheckReport",
    module = "datum._native",
    from_py_object
)]
#[derive(Clone, Debug)]
pub struct PyAccessibilityCheckReport {
    /// `False` also where something could not be measured.
    #[pyo3(get)]
    pub passed: bool,
    /// A tool cannot reach a screw.
    #[pyo3(get)]
    pub has_obstruction: bool,
    #[pyo3(get)]
    pub fasteners: Vec<PyFastenerAccessInfo>,
    #[pyo3(get)]
    pub warnings: Vec<PyDiagnostic>,
    #[pyo3(get)]
    pub rendered: String,
}

#[pymethods]
impl PyAccessibilityCheckReport {
    fn __bool__(&self) -> bool {
        self.passed
    }

    fn __repr__(&self) -> String {
        format!(
            "AccessibilityCheckReport(passed={}, has_obstruction={}, fasteners={})",
            self.passed,
            self.has_obstruction,
            self.fasteners.len()
        )
    }
}

// ---------------------------------------------------------------------------
// 5. Motion check report types
// ---------------------------------------------------------------------------

#[pyclass(name = "MotionPairInfo", module = "datum._native", from_py_object)]
#[derive(Clone, Debug)]
pub struct PyMotionPairInfo {
    #[pyo3(get)]
    pub part_a: String,
    #[pyo3(get)]
    pub part_b: String,
    /// `"PASS"`, `"FAIL"`, or `"INDETERMINATE"`: not measured.
    #[pyo3(get)]
    pub status: String,
    /// Driver value (mm or rad) at the first collision, when applicable.
    #[pyo3(get)]
    pub at_value: Option<f64>,
    /// Measured collision overlap volume in mm³, when available.
    #[pyo3(get)]
    pub overlap_mm3: Option<f64>,
    #[pyo3(get)]
    pub detail: String,
}

#[pymethods]
impl PyMotionPairInfo {
    fn __repr__(&self) -> String {
        format!(
            "MotionPairInfo({} / {}: {}, at_value={:?}, overlap_mm3={:?})",
            self.part_a, self.part_b, self.status, self.at_value, self.overlap_mm3
        )
    }
}

#[pyclass(name = "MotionGapInfo", module = "datum._native", from_py_object)]
#[derive(Clone, Debug)]
pub struct PyMotionGapInfo {
    #[pyo3(get)]
    pub part_a: String,
    #[pyo3(get)]
    pub part_b: String,
    /// Smallest gap (or certified lower bound) in mm.
    #[pyo3(get)]
    pub min_gap_mm: f64,
    /// Driver coordinate (mm or rad) where the gap occurs (or sweep start for lower-bound-only entries).
    #[pyo3(get)]
    pub at_value: f64,
}

#[pymethods]
impl PyMotionGapInfo {
    fn __repr__(&self) -> String {
        format!(
            "MotionGapInfo({} / {}: min_gap_mm={:.4}, at_value={:.4})",
            self.part_a, self.part_b, self.min_gap_mm, self.at_value
        )
    }
}

#[pyclass(name = "MotionSweepInfo", module = "datum._native", from_py_object)]
#[derive(Clone, Debug)]
pub struct PyMotionSweepInfo {
    #[pyo3(get)]
    pub basis: String,
    /// The joint that drives, such as `"rail #0"`.
    #[pyo3(get)]
    pub joint: String,
    /// Lower sweep bound in canonical joint units (mm or rad).
    #[pyo3(get)]
    pub lo: f64,
    /// Upper sweep bound in canonical joint units (mm or rad).
    #[pyo3(get)]
    pub hi: f64,
    #[pyo3(get)]
    pub samples: usize,
    /// `"PASS"`, `"FAIL"`, or `"INDETERMINATE"`: not measured.
    #[pyo3(get)]
    pub status: String,
    /// The pairs that did not pass, with where the drive stands.
    #[pyo3(get)]
    pub colliding_pairs: Vec<PyMotionPairInfo>,
    /// The smallest gap of each pair that the drive moves.
    #[pyo3(get)]
    pub gaps: Vec<PyMotionGapInfo>,
    /// Joints that are driven past their range.
    #[pyo3(get)]
    pub out_of_range: Vec<String>,
    /// Where a linkage does not close (mm or rad of the drive).
    #[pyo3(get)]
    pub unsolved: Vec<f64>,
    #[pyo3(get)]
    pub unsettled: Vec<f64>,
}

#[pymethods]
impl PyMotionSweepInfo {
    fn __repr__(&self) -> String {
        format!(
            "MotionSweepInfo(joint={:?}, range=[{:.4}, {:.4}], samples={}, status={}, colliding_pairs={}, gaps={})",
            self.joint,
            self.lo,
            self.hi,
            self.samples,
            self.status,
            self.colliding_pairs.len(),
            self.gaps.len()
        )
    }
}

#[pyclass(name = "MotionCheckReport", module = "datum._native", from_py_object)]
#[derive(Clone, Debug)]
pub struct PyMotionCheckReport {
    /// `False` also where something could not be measured.
    #[pyo3(get)]
    pub passed: bool,
    /// `"PASS"`, `"FAIL"`, or `"INDETERMINATE"`: not measured.
    #[pyo3(get)]
    pub status: String,
    /// How many drives there are. Each is moved with the others standing still.
    #[pyo3(get)]
    pub independent_dofs: usize,
    /// Joints whose motion was not checked.
    #[pyo3(get)]
    pub unswept: Vec<String>,
    /// One for each drive.
    #[pyo3(get)]
    pub sweeps: Vec<PyMotionSweepInfo>,
    #[pyo3(get)]
    pub diagnostics: Vec<PyDiagnostic>,
    #[pyo3(get)]
    pub rendered: String,
}

#[pymethods]
impl PyMotionCheckReport {
    fn __bool__(&self) -> bool {
        self.passed
    }

    fn __repr__(&self) -> String {
        format!(
            "MotionCheckReport(passed={}, status={}, independent_dofs={}, sweeps={}, unswept={})",
            self.passed,
            self.status,
            self.independent_dofs,
            self.sweeps.len(),
            self.unswept.len()
        )
    }
}

// ---------------------------------------------------------------------------
// Internal helpers
// ---------------------------------------------------------------------------

fn member_name(names: &[String], idx: usize) -> String {
    names
        .get(idx)
        .cloned()
        .unwrap_or_else(|| format!("part-{idx}"))
}

fn claim_kind_label(kind: ClaimKind) -> &'static str {
    match kind {
        ClaimKind::Lift => "lift",
        ClaimKind::Spin => "spin",
        ClaimKind::Axial => "axial",
        ClaimKind::Travel => "travel",
    }
}

fn order_outcome_label(outcome: &OrderOutcome) -> &'static str {
    match outcome {
        OrderOutcome::Ordered => "ORDERED",
        OrderOutcome::Blocked(_) => "BLOCKED",
        _ => outcome.label(),
    }
}

fn extract_motion_overlap_mm3(detail: &str) -> Option<f64> {
    let marker = "mm³ overlap";
    let end = detail.find(marker)?;
    let prefix = &detail[..end];
    let start = prefix.rfind('(')?.checked_add(1)?;
    prefix[start..].trim().parse::<f64>().ok()
}

pub(crate) fn append_rendered(diag_text: String, lines: &[String]) -> String {
    let mut out = diag_text;
    if !lines.is_empty() {
        if !out.is_empty() && !out.ends_with('\n') {
            out.push('\n');
        }
        out.push_str(&lines.join("\n"));
    }
    out
}

// ---------------------------------------------------------------------------
// Core check runners (shared between standalone methods and `check_assembly`)
// ---------------------------------------------------------------------------

pub(crate) fn run_collisions(
    shared: &DesignShared,
    scoped: &Design,
    graph: &AssemblyGraph,
    names: &[String],
    backend: &mut OcctBackend,
    exhaustive: bool,
) -> (PyCollisionCheckReport, CollisionReport) {
    let filter = if exhaustive {
        PairFilter::Exhaustive
    } else {
        PairFilter::BoundingBox
    };
    let report = if !scoped.threads.is_empty() {
        let view = mechanism::check_view(scoped);
        assembly_collision::check_collisions_in_view(&view, scoped, graph, backend, filter)
    } else {
        assembly_collision::check_collisions_with(scoped, graph, backend, filter)
    };

    let mut pairs = Vec::with_capacity(report.pairs.len());
    let mut failed_pairs = Vec::new();
    let mut lines = Vec::new();

    for p in &report.pairs {
        let part_a = member_name(names, p.a);
        let part_b = member_name(names, p.b);
        let status = p.status.tag().to_string();
        if p.status != Status::Pass {
            lines.push(format!(
                "collision {}: `{}` and `{}` — {}",
                status, part_a, part_b, p.detail
            ));
        }
        let info = PyCollisionPairInfo {
            part_a,
            part_b,
            overlap_mm3: p.measured,
            status,
            detail: p.detail.clone(),
        };
        if p.status == Status::Fail {
            failed_pairs.push(info.clone());
        }
        pairs.push(info);
    }

    let mut nuts = Vec::with_capacity(report.nuts.len());
    for hw in &report.nuts {
        let part = member_name(names, hw.part);
        let other = member_name(names, hw.member);
        let status = hw.status.tag().to_string();
        if hw.status != Status::Pass {
            lines.push(format!(
                "nut collision {}: `{}` (connector #{}) against `{}` — {}",
                status, part, hw.connector, other, hw.detail
            ));
        }
        nuts.push(PyHardwareCollisionInfo {
            kind: "nut".to_string(),
            part,
            other,
            overlap_mm3: hw.measured,
            status,
            detail: hw.detail.clone(),
        });
    }

    let mut washers = Vec::with_capacity(report.washers.len());
    for hw in &report.washers {
        let part = member_name(names, hw.part);
        let other = member_name(names, hw.member);
        let status = hw.status.tag().to_string();
        if hw.status != Status::Pass {
            lines.push(format!(
                "washer collision {}: `{}` (connector #{}) against `{}` — {}",
                status, part, hw.connector, other, hw.detail
            ));
        }
        washers.push(PyHardwareCollisionInfo {
            kind: "washer".to_string(),
            part,
            other,
            overlap_mm3: hw.measured,
            status,
            detail: hw.detail.clone(),
        });
    }

    let mut bolt_hardware = Vec::with_capacity(report.bolt_hardware.len());
    for bh in &report.bolt_hardware {
        let part = format!("connector #{}", bh.washer_connector);
        let other = format!("connector #{} ({:?})", bh.other_connector, bh.other_kind);
        let status = bh.status.tag().to_string();
        if bh.status != Status::Pass {
            lines.push(format!(
                "bolt hardware collision {}: {} vs {} — {}",
                status, part, other, bh.detail
            ));
        }
        bolt_hardware.push(PyHardwareCollisionInfo {
            kind: "bolt_hardware".to_string(),
            part,
            other,
            overlap_mm3: bh.measured,
            status,
            detail: bh.detail.clone(),
        });
    }

    let mut springs = Vec::with_capacity(report.springs.pairs.len());
    for sp in &report.springs.pairs {
        let part = format!("spring #{}", sp.site.0);
        let other = match &sp.obstacle {
            SpringObstacle::Member(m) => member_name(names, *m),
            SpringObstacle::Hardware(h) => h.clone(),
            SpringObstacle::Spring(s) => format!("spring #{}", s.0),
        };
        let overlap_mm3 = sp.overlap.or(sp.bow_overlap);
        let status = sp.status.tag().to_string();
        let detail = match (sp.overlap, sp.bow_overlap) {
            (Some(v), _) => format!("spring clearance overlap {v:.4} mm³"),
            (None, Some(v)) => format!("spring bow overlap {v:.4} mm³"),
            (None, None) => format!("spring clearance {status}"),
        };
        if sp.status != Status::Pass {
            lines.push(format!(
                "spring collision {}: {} vs {} — {}",
                status, part, other, detail
            ));
        }
        springs.push(PyHardwareCollisionInfo {
            kind: "spring".to_string(),
            part,
            other,
            overlap_mm3,
            status,
            detail,
        });
    }

    let mut core_warnings = report.warnings.clone();
    core_warnings.extend(report.springs.diagnostics.clone());
    let warnings: Vec<PyDiagnostic> = core_warnings
        .iter()
        .map(|d| PyDiagnostic::from_core(d, &shared.source_map))
        .collect();

    let has_collision = report.has_collision();
    let passed = !has_collision && report.indeterminate() == 0;
    let diag_text = render_all_mapped(&core_warnings, &shared.source_map, Style::Plain);
    let rendered = append_rendered(diag_text, &lines);

    let py_report = PyCollisionCheckReport {
        passed,
        has_collision,
        pairs,
        failed_pairs,
        nuts,
        washers,
        bolt_hardware,
        springs,
        warnings,
        rendered,
    };
    (py_report, report)
}

pub(crate) fn verdict(status: Status, basis: datum_core::basis::Basis) -> &'static str {
    if status == Status::Pass && basis != datum_core::basis::Basis::Proven {
        basis.tag()
    } else {
        status.tag()
    }
}

pub(crate) fn run_retention(
    shared: &DesignShared,
    scoped: &Design,
    graph: &AssemblyGraph,
    solved: &SolveResult,
    names: &[String],
    backend: &mut OcctBackend,
) -> (PyRetentionCheckReport, LooseReport, RetentionReport) {
    let mut loose = assembly::loose_parts(scoped, graph, solved);
    let body_loose = bodies::loose_bodies(scoped, graph, solved, &[], &loose, &mut |pts| {
        bodies::nearest(scoped, pts, backend)
    });
    let ret = if !scoped.threads.is_empty() {
        let view = mechanism::retention_view(scoped);
        retention::prove_retention(&view, graph, solved, &loose, backend)
    } else {
        retention::prove_retention(scoped, graph, solved, &loose, backend)
    };
    retention::apply_retention(&mut loose, &ret);
    loose.loose.extend(body_loose);
    loose.loose.sort_by_key(|l| l.member);

    let ret_diags = retention::retention_diagnostics(scoped, &ret);
    let disconnected: Vec<String> = solved
        .disconnected
        .iter()
        .map(|&i| member_name(names, i))
        .collect();

    let mut lines = Vec::new();
    for name in &disconnected {
        lines.push(format!(
            "FAIL: part `{name}` is disconnected from the assembly"
        ));
    }

    let mut loose_infos = Vec::with_capacity(loose.loose.len());
    for l in &loose.loose {
        let name = member_name(names, l.member);
        let reason = match &l.detail {
            Some(d) if !d.is_empty() => format!("{}: {d}", l.reason.label()),
            _ => l.reason.label().to_string(),
        };
        let free_dofs: Vec<String> = l.residual.iter().map(|d| d.name().to_string()).collect();
        lines.push(format!("FAIL: loose part `{name}`: {reason}"));
        loose_infos.push(PyLoosePartInfo {
            name,
            reason,
            free_dofs,
        });
    }

    let mut claims = Vec::with_capacity(ret.results.len());
    for c in &ret.results {
        let part = member_name(names, c.member);
        let kind = claim_kind_label(c.claim.kind).to_string();
        let status = verdict(c.status, c.basis);
        let blockers: Vec<String> = c.blockers.iter().map(|&b| member_name(names, b)).collect();
        let holder = c.holder.map(|h| member_name(names, h));
        match &holder {
            Some(h) => lines.push(format!(
                "retention [{status}]: `{part}` ({kind}) held by `{h}` — {}",
                c.detail
            )),
            None => lines.push(format!(
                "retention [{status}]: `{part}` ({kind}) — {}",
                c.detail
            )),
        }
        claims.push(PyRetentionClaimInfo {
            basis: c.basis.name().to_string(),
            part,
            kind,
            status: c.status.tag().to_string(),
            blockers,
            holder,
            detail: c.detail.clone(),
        });
    }

    let mut rests = Vec::with_capacity(ret.rests.len());
    for r in &ret.rests {
        let part = member_name(names, r.member);
        let support = member_name(names, r.support);
        let status = verdict(r.status, r.basis);
        lines.push(format!(
            "rest [{status}]: `{part}` on `{support}` — {}",
            r.detail
        ));
        rests.push(PyRestContactInfo {
            basis: r.basis.name().to_string(),
            part,
            support,
            status: r.status.tag().to_string(),
            gap_mm: r.gap,
            detail: r.detail.clone(),
        });
    }

    let diagnostics: Vec<PyDiagnostic> = ret_diags
        .iter()
        .map(|d| PyDiagnostic::from_core(d, &shared.source_map))
        .collect();
    let passed = disconnected.is_empty()
        && !loose.has_loose()
        && ret.results.iter().all(|c| c.status == Status::Pass)
        && ret.rests.iter().all(|r| r.status == Status::Pass);

    let diag_text = render_all_mapped(&ret_diags, &shared.source_map, Style::Plain);
    let rendered = append_rendered(diag_text, &lines);

    let py_report = PyRetentionCheckReport {
        passed,
        disconnected,
        loose: loose_infos,
        claims,
        rests,
        diagnostics,
        rendered,
    };
    (py_report, loose, ret)
}

pub(crate) fn insertion_line(names: &[String], basis: datum_core::basis::Basis) -> String {
    let order = names.join(" -> ");
    if basis == datum_core::basis::Basis::Proven {
        format!("insertion order: {order}")
    } else {
        format!("insertion order ({}): {order}", basis.tag())
    }
}

pub(crate) fn run_insertion(
    shared: &DesignShared,
    scoped: &Design,
    graph: &AssemblyGraph,
    solved: &SolveResult,
    names: &[String],
    backend: &mut OcctBackend,
    basis: datum_core::basis::Basis,
) -> (PyInsertionCheckReport, InsertionOrder) {
    let view = (!scoped.threads.is_empty()).then(|| mechanism::check_view(scoped));
    let active = view.as_ref().unwrap_or(scoped);
    let order = insertion::solve_order(active, graph, solved, backend);

    let outcome = order_outcome_label(&order.outcome).to_string();
    let order_names: Vec<String> = order.order.iter().map(|&i| member_name(names, i)).collect();
    let blocked_names: Vec<String> = order
        .blocked
        .iter()
        .map(|&i| member_name(names, i))
        .collect();

    let mut steps = Vec::with_capacity(order.order.len());
    for (step_idx, &m) in order.order.iter().enumerate() {
        let withdrawal_dir = order
            .withdrawals
            .get(m)
            .copied()
            .flatten()
            .map(|v| v.to_vec());
        let kind = if step_idx == 0 && m == 0 && withdrawal_dir.is_none() {
            "ground"
        } else if order.threadings.contains_key(&m) {
            "threading"
        } else if order.rigid_paths.contains_key(&m) {
            "rigid_path"
        } else if order.joint_ways.contains_key(&m) {
            "joint"
        } else if order.withdrawal_pre.get(m).and_then(|x| *x).is_some() {
            "two_step"
        } else if withdrawal_dir.is_some() {
            "straight"
        } else {
            "part"
        }
        .to_string();
        steps.push(PyInsertionStepInfo {
            step: step_idx,
            part: member_name(names, m),
            withdrawal_dir,
            kind,
        });
    }

    let stuck_hardware: Vec<String> = order
        .stuck_hardware
        .iter()
        .map(|sh| {
            let hw_label = match sh.kind {
                HardwareKind::Bolt { screw, .. } => scoped
                    .standard_parts
                    .get(screw)
                    .map(|sp| format!("bolt {}", sp.designation))
                    .unwrap_or_else(|| format!("bolt (connector #{})", sh.connector)),
                HardwareKind::PanelNut => format!("panel nut (connector #{})", sh.connector),
            };
            match sh.blocker {
                Some(b) => format!(
                    "{hw_label} blocked by `{}`: {}",
                    member_name(names, b),
                    sh.why
                ),
                None => format!("{hw_label}: {}", sh.why),
            }
        })
        .collect();

    let mut core_warnings = order.grip_warnings(scoped, graph);
    core_warnings.extend(order.chain_diagnostics.clone());
    let warnings: Vec<PyDiagnostic> = core_warnings
        .iter()
        .map(|d| PyDiagnostic::from_core(d, &shared.source_map))
        .collect();

    let mut lines = Vec::new();
    if order.is_ordered() {
        lines.push(insertion_line(&order_names, basis));
    } else {
        lines.push(format!("insertion order {}: {}", outcome, order.detail));
    }
    for sh in &stuck_hardware {
        lines.push(format!("stuck hardware: {sh}"));
    }

    let diag_text = render_all_mapped(&core_warnings, &shared.source_map, Style::Plain);
    let rendered = append_rendered(diag_text, &lines);

    let py_report = PyInsertionCheckReport {
        basis: basis.name().into(),
        passed: order.is_ordered(),
        outcome,
        order: order_names,
        blocked: blocked_names,
        steps,
        stuck_hardware,
        warnings,
        detail: order.detail.clone(),
        rendered,
    };
    (py_report, order)
}

#[allow(clippy::too_many_arguments)]
pub(crate) fn run_accessibility(
    shared: &DesignShared,
    scoped: &Design,
    graph: &AssemblyGraph,
    solved: &SolveResult,
    names: &[String],
    backend: &mut OcctBackend,
    existing_order: Option<&InsertionOrder>,
    in_order: bool,
) -> (
    PyAccessibilityCheckReport,
    AccessibilityReport,
    Vec<Diagnostic>,
) {
    let view = (!scoped.threads.is_empty()).then(|| mechanism::check_view(scoped));
    let active = view.as_ref().unwrap_or(scoped);
    let mut access = accessibility::check_accessibility(active, graph, solved, backend);

    let covered = if in_order {
        if let Some(ord) = existing_order {
            access.judge_in_order(active, graph, ord)
        } else {
            let ord = insertion::solve_order(active, graph, solved, backend);
            access.judge_in_order(active, graph, &ord)
        }
    } else {
        Vec::new()
    };

    let mut fasteners = Vec::with_capacity(access.fasteners.len());
    let mut lines = Vec::new();
    for f in &access.fasteners {
        let fastener_name = scoped
            .standard_parts
            .get(f.fastener)
            .map(|sp| sp.designation.clone())
            .unwrap_or_else(|| format!("fastener #{}", f.fastener));
        let part_a = member_name(names, f.joined.0);
        let part_b = member_name(names, f.joined.1);
        let status = f.status.tag().to_string();
        let reachable = f.status == Status::Pass;
        let blocker = match f.reach {
            Reach::Obstructed { blocker } => Some(member_name(names, blocker)),
            Reach::Reachable => None,
        };
        lines.push(format!(
            "screw access {}: {} ({} / {}, connector #{}) — {}",
            status, fastener_name, part_a, part_b, f.connector, f.detail
        ));
        fasteners.push(PyFastenerAccessInfo {
            fastener: fastener_name,
            part_a,
            part_b,
            status,
            reachable,
            blocker,
            detail: f.detail.clone(),
        });
    }

    let warnings: Vec<PyDiagnostic> = covered
        .iter()
        .map(|d| PyDiagnostic::from_core(d, &shared.source_map))
        .collect();
    let has_obstruction = access.has_obstruction();
    let passed = !has_obstruction && access.indeterminate() == 0;

    let diag_text = render_all_mapped(&covered, &shared.source_map, Style::Plain);
    let rendered = append_rendered(diag_text, &lines);

    let py_report = PyAccessibilityCheckReport {
        passed,
        has_obstruction,
        fasteners,
        warnings,
        rendered,
    };
    (py_report, access, covered)
}

/// What the motion report says beside its sweeps: the teeth of every `gear_drive` and `rack_drive`, and the trains of gears that were
/// not turned. Each is a line, and a diagnostic where it is no pass.
pub(crate) fn gear_findings(
    scoped: &Design,
    names: &[String],
    motion: &MotionReport,
) -> Vec<(String, Option<Diagnostic>)> {
    let teeth = motion.teeth.iter().map(|t| {
        let [a, b] = t.members.map(|m| member_name(names, m));
        let (what, span) = match t.drive {
            Meshed::Gears(k) => ("gears", scoped.gear_drives.get(k).map(|d| d.span)),
            Meshed::Rack(k) => ("rack", scoped.rack_drives.get(k).map(|d| d.span)),
        };
        let line = format!("{what} {}: `{a}` and `{b}` — {}", t.status.tag(), t.detail);
        let found = match t.status {
            Status::Pass => None,
            Status::Fail => t.error(scoped),
            Status::Indeterminate => {
                let span = span.unwrap_or(datum_core::span::Span::new(0, 0));
                Some(Diagnostic::warning(line.clone(), span))
            }
        };
        (line, found)
    });
    let unturned = motion.unturned.iter().map(|(pivot, why)| {
        let spec = &scoped.mech_joints[*pivot];
        let line = format!("motion INDETERMINATE: {} #{pivot}: {why}", spec.kind.form());
        (line.clone(), Some(Diagnostic::warning(line, spec.span)))
    });
    teeth.chain(unturned).collect()
}

#[derive(Debug)]
pub(crate) struct AssemblyRecords {
    pub joints: Vec<AssemblyJoint>,
    pub bodies: Vec<AssemblyBody>,
    pub motions: Vec<AssemblyMotion>,
    pub held: Vec<RetentionClaim>,
    design: Design,
    root: ShapeId,
}

impl AssemblyRecords {
    pub fn new(
        design: Design,
        root: ShapeId,
        graph: &AssemblyGraph,
        solved: &SolveResult,
        motion: &MotionReport,
        retention: &RetentionReport,
    ) -> Self {
        let support = retention.support(&design, graph);
        let records = Records::new(&design, graph, solved, &support);
        let drives = records::drives(&design, Some(motion));
        let joints = datum_core::machine::joints(&design, graph, solved)
            .iter()
            .map(|j| records.joint(j, &drives))
            .collect();
        let bodies = records.bodies.iter().map(|b| records.body(b)).collect();
        let mut motions = Vec::new();
        records.motions(motion, false, |_, m| motions.push(m));
        let held = retention
            .results
            .iter()
            .map(|r| records.claim(r).1)
            .collect();
        Self {
            joints,
            bodies,
            motions,
            held,
            design,
            root,
        }
    }

    pub fn poses(&self, n: usize) -> Vec<AssemblyPose> {
        let graph = assembly::build_graph_for(&self.design, self.root);
        let solved = assembly::solve(&self.design, &graph);
        let motion = measure_motion(&self.design, &graph, &mut OcctBackend::new(), n);
        let support = RetentionReport::default().support(&self.design, &graph);
        let records = Records::new(&self.design, &graph, &solved, &support);
        let mut poses = Vec::new();
        records.poses(Some(&motion), false, |_, pose| poses.push(pose));
        poses
    }
}

fn measure_motion(
    scoped: &Design,
    graph: &AssemblyGraph,
    backend: &mut OcctBackend,
    steps: usize,
) -> MotionReport {
    let view = (!scoped.threads.is_empty()).then(|| mechanism::check_view(scoped));
    let active = view.as_ref().unwrap_or(scoped);
    if steps > 0 {
        motion_check::check_motion_with_poses::<datum_core::geom::StubBackend>(
            active, scoped, graph, backend, None, steps,
        )
    } else {
        motion_check::check_motion_in_view(active, scoped, graph, backend)
    }
}

pub(crate) fn run_motion(
    shared: &DesignShared,
    scoped: &Design,
    graph: &AssemblyGraph,
    names: &[String],
    backend: &mut OcctBackend,
    steps: usize,
    support: &retention::Support,
) -> (PyMotionCheckReport, MotionReport) {
    let motion = measure_motion(scoped, graph, backend, steps);
    let status = motion.status().tag().to_string();
    let passed = motion.status() == Status::Pass;
    let mut lines = Vec::new();
    let mut core_diags = Vec::new();

    if let Some(err) = &motion.error {
        let msg = format!("motion INDETERMINATE: {err}");
        lines.push(msg.clone());
        core_diags.push(Diagnostic::warning(msg, datum_core::span::Span::new(0, 0)));
    }

    for (line, found) in gear_findings(scoped, names, &motion) {
        lines.push(line);
        core_diags.extend(found);
    }

    let mut unswept = Vec::new();
    for &j in motion.unswept.iter().chain(&motion.unswept_free) {
        let label = scoped.motion_name(j);
        if !unswept.contains(&label) {
            unswept.push(label);
        }
    }

    let mut sweeps = Vec::with_capacity(motion.sweeps.len());
    for s in &motion.sweeps {
        let spec = &scoped.mech_joints[s.joint];
        let shown = Shown::of(scoped, s.driver().slot(scoped));
        let joint_label = scoped.motion_name(s.driver().slot(scoped));
        let basis = support.motion(scoped, graph, s);
        let sweep_status = s.status().tag().to_string();

        let certified = s
            .pairs
            .iter()
            .filter(|p| p.status == Status::Pass && p.certified)
            .count();
        let sampled = s
            .pairs
            .iter()
            .filter(|p| p.status == Status::Pass && !p.certified)
            .count();
        lines.push(format!(
            "motion [{}] of {} from {} to {} ({} samples): {} pair(s) certified clear, {} clear at every sample",
            verdict(s.status(),basis),
            joint_label,
            shown.text(s.lo),
            shown.text(s.hi),
            s.samples,
            certified,
            sampled
        ));

        let mut colliding_pairs = Vec::new();
        for p in &s.pairs {
            if p.status != Status::Pass {
                let part_a = member_name(names, p.a);
                let part_b = member_name(names, p.b);
                let p_status = p.status.tag().to_string();
                let overlap_mm3 = if p.status == Status::Fail {
                    extract_motion_overlap_mm3(&p.detail)
                } else {
                    None
                };
                let msg = format!(
                    "motion {}: `{}` and `{}` on {} — {}",
                    p_status, part_a, part_b, joint_label, p.detail
                );
                lines.push(format!("  {msg}"));
                if p.status == Status::Fail {
                    core_diags.push(Diagnostic::error(msg, spec.span));
                } else {
                    core_diags.push(Diagnostic::warning(msg, spec.span));
                }
                colliding_pairs.push(PyMotionPairInfo {
                    part_a,
                    part_b,
                    status: p_status,
                    at_value: p.at,
                    overlap_mm3,
                    detail: p.detail.clone(),
                });
            }
        }

        let mut out_of_range = Vec::with_capacity(s.out_of_range.len());
        for &(j_idx, drive_v, coord_v) in &s.out_of_range {
            let jspec = &scoped.mech_joints[scoped.motion_ref(j_idx).joint];
            let msg = format!(
                "{} #{} reaches {} (out of range) at driver {}",
                jspec.kind.form(),
                scoped.motion_ref(j_idx).number(scoped),
                Shown::of(scoped, j_idx).text(coord_v),
                shown.text(drive_v)
            );
            lines.push(format!("  motion FAIL: {msg}"));
            core_diags.push(Diagnostic::error(format!("motion FAIL: {msg}"), jspec.span));
            out_of_range.push(msg);
        }

        let unsolved: Vec<f64> = s.unsolved.iter().map(|&v| shown.value(v)).collect();
        for &drive_v in &s.unsolved {
            let msg = format!(
                "motion FAIL: loop does not close at {} = {}",
                joint_label,
                shown.text(drive_v)
            );
            lines.push(format!("  {msg}"));
            core_diags.push(Diagnostic::error(msg, spec.span));
        }

        let unsettled: Vec<f64> = s.unsettled.iter().map(|(v, _)| shown.value(*v)).collect();
        for (drive_v, why) in &s.unsettled {
            let msg = format!(
                "motion FAIL: unsettled at {} = {}: {why}",
                joint_label,
                shown.text(*drive_v)
            );
            lines.push(format!("  {msg}"));
            core_diags.push(Diagnostic::error(msg, spec.span));
        }

        let lo_shown = shown.value(s.lo);
        let hi_shown = shown.value(s.hi);
        let mut gaps = Vec::with_capacity(s.gaps.len());
        for g in &s.gaps {
            let part_a = member_name(names, g.a);
            let part_b = member_name(names, g.b);
            let (min_gap_mm, at_value, gap_line) = match g.nearest {
                Nearest::Seen { gap, at, least } => (
                    gap,
                    at,
                    format!(
                        "gap: `{}` / `{}` nearest {:.3}mm at {} (bound >= {:.3}mm)",
                        part_a,
                        part_b,
                        gap,
                        shown.text(at),
                        least
                    ),
                ),
                Nearest::Beyond { least } => (
                    least,
                    lo_shown,
                    format!(
                        "gap: `{}` / `{}` >= {:.3}mm over full travel",
                        part_a, part_b, least
                    ),
                ),
                Nearest::Unmeasured { least } => (
                    least,
                    lo_shown,
                    format!(
                        "gap: `{}` / `{}` >= {:.3}mm (unmeasured)",
                        part_a, part_b, least
                    ),
                ),
            };
            lines.push(gap_line);
            gaps.push(PyMotionGapInfo {
                part_a,
                part_b,
                min_gap_mm,
                at_value,
            });
        }

        core_diags.extend(s.spring_diagnostics.clone());

        sweeps.push(PyMotionSweepInfo {
            basis: basis.name().to_string(),
            joint: joint_label,
            lo: lo_shown,
            hi: hi_shown,
            samples: s.samples,
            status: sweep_status,
            colliding_pairs,
            gaps,
            out_of_range,
            unsolved,
            unsettled,
        });
    }

    core_diags.extend(motion.spring_diagnostics.clone());
    core_diags.extend(motion.statics.diagnostics.clone());

    let diagnostics: Vec<PyDiagnostic> = core_diags
        .iter()
        .map(|d| PyDiagnostic::from_core(d, &shared.source_map))
        .collect();
    let diag_text = render_all_mapped(&core_diags, &shared.source_map, Style::Plain);
    let rendered = append_rendered(diag_text, &lines);

    let py_report = PyMotionCheckReport {
        passed,
        status,
        independent_dofs: motion.independent,
        unswept,
        sweeps,
        diagnostics,
        rendered,
    };
    (py_report, motion)
}

// ---------------------------------------------------------------------------
// Standalone entrypoints for `PyDesign::check_*`
// ---------------------------------------------------------------------------

pub(crate) struct AssemblyMachine<'a> {
    shared: &'a DesignShared,
    pub scoped: Design,
    pub root: ShapeId,
    pub graph: AssemblyGraph,
    pub names: Vec<String>,
}

impl<'a> AssemblyMachine<'a> {
    pub fn new(shared: &'a DesignShared, emits: &[datum_core::eval::EmittedDeliverable]) -> Self {
        let (mut scoped, listed) = datum_core::pipeline::machine_form(&shared.design, emits);
        // Listing a moved group can replace the selected emit's root.
        let root = emits
            .iter()
            .zip(&listed)
            .find(|(source, _)| source.shape == Some(shared.root))
            .and_then(|(_, machine)| machine.shape)
            .unwrap_or(shared.root);
        scoped.scope_root = Some(root);
        let graph = assembly::build_graph_for(&scoped, root);
        let names = member_display_names(&scoped, &graph);
        Self {
            shared,
            scoped,
            root,
            graph,
            names,
        }
    }

    pub fn collisions(
        &self,
        backend: &mut OcctBackend,
        exhaustive: bool,
    ) -> PyCollisionCheckReport {
        run_collisions(
            self.shared,
            &self.scoped,
            &self.graph,
            &self.names,
            backend,
            exhaustive,
        )
        .0
    }

    pub fn retention(&self, backend: &mut OcctBackend) -> PyRetentionCheckReport {
        let solved = assembly::solve(&self.scoped, &self.graph);
        run_retention(
            self.shared,
            &self.scoped,
            &self.graph,
            &solved,
            &self.names,
            backend,
        )
        .0
    }

    pub fn insertion(&self, backend: &mut OcctBackend) -> PyInsertionCheckReport {
        let solved = assembly::solve(&self.scoped, &self.graph);
        let basis = self.support(backend).overall();
        run_insertion(
            self.shared,
            &self.scoped,
            &self.graph,
            &solved,
            &self.names,
            backend,
            basis,
        )
        .0
    }

    pub fn accessibility(
        &self,
        backend: &mut OcctBackend,
        in_order: bool,
    ) -> PyAccessibilityCheckReport {
        let solved = assembly::solve(&self.scoped, &self.graph);
        run_accessibility(
            self.shared,
            &self.scoped,
            &self.graph,
            &solved,
            &self.names,
            backend,
            None,
            in_order,
        )
        .0
    }

    fn support(&self, backend: &mut OcctBackend) -> datum_core::retention::Support {
        let ret = if self
            .scoped
            .mech_joints
            .iter()
            .any(|m| m.assumption.is_some())
        {
            let solved = assembly::solve(&self.scoped, &self.graph);
            run_retention(
                self.shared,
                &self.scoped,
                &self.graph,
                &solved,
                &self.names,
                backend,
            )
            .2
        } else {
            RetentionReport::default()
        };
        ret.support(&self.scoped, &self.graph)
    }

    pub fn motion(&self, backend: &mut OcctBackend, steps: usize) -> PyMotionCheckReport {
        let support = self.support(backend);
        run_motion(
            self.shared,
            &self.scoped,
            &self.graph,
            &self.names,
            backend,
            steps,
            &support,
        )
        .0
    }
}

// ---------------------------------------------------------------------------
// Rigid-override collision & pull-out sweep checks (zero re-lowering)
// ---------------------------------------------------------------------------

/// Error returned by rigid-override collision / sweep checks so unknown body names
/// surface as `KeyError` (matching `Design.body(name)`) and kernel failures as `RuntimeError`.
pub(crate) enum CheckError {
    Key(String),
    Runtime(String),
    Geometry(GeometryError),
}

impl From<GeometryError> for CheckError {
    fn from(error: GeometryError) -> Self {
        CheckError::Geometry(error)
    }
}

impl From<CheckError> for PyErr {
    fn from(err: CheckError) -> Self {
        match err {
            CheckError::Key(msg) => PyKeyError::new_err(msg),
            CheckError::Runtime(msg) => PyRuntimeError::new_err(msg),
            CheckError::Geometry(error) => error.into(),
        }
    }
}

/// Rigid override applied to a single body in `check_collisions(move=...)` or
/// `check_sweep(move=...)`. Rotation (if any) is applied first, then translation.
#[derive(Clone, Debug, Default)]
pub(crate) struct RigidTransformSpec {
    pub translate: [f64; 3],
    pub rotate_axis: Option<[f64; 3]>,
    pub rotate_angle_rad: f64,
    pub rotate_origin: Option<[f64; 3]>,
}

impl RigidTransformSpec {
    pub(crate) fn is_identity(&self) -> bool {
        self.translate == [0.0, 0.0, 0.0] && self.rotate_angle_rad == 0.0
    }
}

/// Parse `move: Mapping[str, TransformSpec] | None` from Python.
pub(crate) fn extract_move_map(
    obj: Option<&Bound<'_, PyAny>>,
) -> PyResult<BTreeMap<String, RigidTransformSpec>> {
    let Some(any) = obj else {
        return Ok(BTreeMap::new());
    };
    let mapping = any
        .cast::<PyMapping>()
        .map_err(|_| PyTypeError::new_err("`move` must be a mapping of body name to transform"))?;
    let mut out = BTreeMap::new();
    for item in mapping.items()?.iter() {
        let (k, v): (Bound<'_, PyAny>, Bound<'_, PyAny>) = item.extract()?;
        if !k.is_instance_of::<PyString>() {
            return Err(PyTypeError::new_err(
                "`move` keys must be body name strings",
            ));
        }
        let body_name: String = k.extract()?;
        let spec = extract_transform_spec(&v, &body_name)?;
        out.insert(body_name, spec);
    }
    Ok(out)
}

fn extract_transform_spec(obj: &Bound<'_, PyAny>, body_name: &str) -> PyResult<RigidTransformSpec> {
    if let Ok(mapping) = obj.cast::<PyMapping>() {
        let mut translate: Option<[f64; 3]> = None;
        let mut seen_translate_key = false;
        let mut rotate_axis: Option<[f64; 3]> = None;
        let mut rotate_angle_rad: f64 = 0.0;
        let mut rotate_origin: Option<[f64; 3]> = None;

        for item in mapping.items()?.iter() {
            let (k, v): (Bound<'_, PyAny>, Bound<'_, PyAny>) = item.extract()?;
            if !k.is_instance_of::<PyString>() {
                return Err(PyTypeError::new_err(format!(
                    "move[{body_name:?}] dict keys must be strings"
                )));
            }
            let key: String = k.extract()?;
            if v.is_none() {
                continue;
            }
            match key.as_str() {
                "translate" | "move" => {
                    if seen_translate_key {
                        return Err(PyValueError::new_err(format!(
                            "move[{body_name:?}] cannot specify both 'translate' and 'move'"
                        )));
                    }
                    seen_translate_key = true;
                    translate = Some(extract_vec3_mm(
                        &v,
                        &format!("move[{body_name:?}][{key:?}]"),
                    )?);
                }
                "rotate_axis" => {
                    let ax =
                        extract_vec3_scalar(&v, &format!("move[{body_name:?}]['rotate_axis']"))?;
                    let norm = (ax[0] * ax[0] + ax[1] * ax[1] + ax[2] * ax[2]).sqrt();
                    if !norm.is_finite() || norm <= 1e-12 {
                        return Err(PyValueError::new_err(format!(
                            "move[{body_name:?}]['rotate_axis'] must be a finite non-zero 3-vector"
                        )));
                    }
                    rotate_axis = Some(ax);
                }
                "rotate_angle" => {
                    rotate_angle_rad = extract_angle_deg_or_qty(
                        &v,
                        &format!("move[{body_name:?}]['rotate_angle']"),
                    )?;
                }
                "rotate_origin" => {
                    rotate_origin = Some(extract_vec3_mm(
                        &v,
                        &format!("move[{body_name:?}]['rotate_origin']"),
                    )?);
                }
                other => {
                    return Err(PyValueError::new_err(format!(
                        "move[{body_name:?}] has unknown key {other:?}; allowed keys: \
                         'translate', 'move', 'rotate_axis', 'rotate_angle', 'rotate_origin'"
                    )));
                }
            }
        }

        if rotate_angle_rad != 0.0 && rotate_axis.is_none() {
            rotate_axis = Some([0.0, 0.0, 1.0]);
        }

        return Ok(RigidTransformSpec {
            translate: translate.unwrap_or([0.0, 0.0, 0.0]),
            rotate_axis,
            rotate_angle_rad,
            rotate_origin,
        });
    }

    let translate = extract_vec3_mm(obj, &format!("move[{body_name:?}]"))?;
    Ok(RigidTransformSpec {
        translate,
        rotate_axis: None,
        rotate_angle_rad: 0.0,
        rotate_origin: None,
    })
}

/// Extract a list of body names from Python. When `allow_single_str` is `true`, a bare
/// `str` is accepted as a single-element list; otherwise a bare `str` raises `TypeError`
/// to prevent accidentally iterating characters.
pub(crate) fn extract_body_name_list(
    obj: Option<&Bound<'_, PyAny>>,
    arg_name: &str,
    allow_single_str: bool,
) -> PyResult<Vec<String>> {
    let Some(any) = obj else {
        return Ok(Vec::new());
    };
    if any.is_instance_of::<PyString>() {
        if allow_single_str {
            return Ok(vec![any.extract::<String>()?]);
        }
        return Err(PyTypeError::new_err(format!(
            "`{arg_name}` must be a sequence of body names, not a bare str"
        )));
    }
    let iter = any.try_iter().map_err(|_| {
        PyTypeError::new_err(format!(
            "`{arg_name}` must be a sequence of body name strings"
        ))
    })?;
    let mut names = Vec::new();
    for item_res in iter {
        let item = item_res?;
        if !item.is_instance_of::<PyString>() {
            return Err(PyTypeError::new_err(format!(
                "every entry in `{arg_name}` must be a str"
            )));
        }
        names.push(item.extract::<String>()?);
    }
    Ok(names)
}

fn resolve_name_list(sess: &LoweredSession, names: &[String]) -> Result<Vec<String>, CheckError> {
    names
        .iter()
        .map(|w| sess.resolve_body_name(w).map_err(CheckError::Key))
        .collect()
}

fn resolve_move_map(
    sess: &LoweredSession,
    move_map: &BTreeMap<String, RigidTransformSpec>,
) -> Result<BTreeMap<String, RigidTransformSpec>, CheckError> {
    let mut resolved = BTreeMap::new();
    for (k, v) in move_map {
        let canonical = sess.resolve_body_name(k).map_err(CheckError::Key)?;
        resolved.insert(canonical, v.clone());
    }
    Ok(resolved)
}

fn apply_rigid_spec(
    sess: &mut LoweredSession,
    handle: Handle,
    spec: &RigidTransformSpec,
) -> Result<Handle, String> {
    let mut h = handle;
    if spec.rotate_angle_rad != 0.0 {
        let axis = spec.rotate_axis.unwrap_or([0.0, 0.0, 1.0]);
        h = sess.locate_rotated(h, axis, spec.rotate_angle_rad, spec.rotate_origin)?;
    }
    if spec.translate != [0.0, 0.0, 0.0] {
        h = sess.locate_translated(h, spec.translate[0], spec.translate[1], spec.translate[2])?;
    }
    Ok(h)
}

fn conservative_bbox(backend: &mut OcctBackend, handle: Handle) -> Option<BBox> {
    let b = backend.measure_bbox(handle).ok()?;
    let sane = (0..3).all(|k| b.min[k].is_finite() && b.max[k].is_finite() && b.min[k] <= b.max[k]);
    sane.then_some(b)
}

fn shift_bbox(b: BBox, shift: [f64; 3]) -> BBox {
    BBox {
        min: [
            b.min[0] + shift[0],
            b.min[1] + shift[1],
            b.min[2] + shift[2],
        ],
        max: [
            b.max[0] + shift[0],
            b.max[1] + shift[1],
            b.max[2] + shift[2],
        ],
    }
}

fn bbox_prefilter_gap(a: Option<BBox>, b: Option<BBox>) -> Option<f64> {
    let (a, b) = (a?, b?);
    let gap = (0..3)
        .map(|k| (a.min[k] - b.max[k]).max(b.min[k] - a.max[k]))
        .fold(f64::NEG_INFINITY, f64::max);
    (gap.is_finite() && gap > PREFILTER_MARGIN_MM).then_some(gap)
}

fn judge_common_volume(res: GeometryResult<f64>) -> (Option<f64>, Status, String) {
    match res {
        Ok(vol) if vol.is_finite() => {
            let status = if (vol - PRESS_FIT_ALLOWANCE).abs() <= NEAR_BOUNDARY_EPSILON {
                Status::Indeterminate
            } else if vol <= PRESS_FIT_ALLOWANCE {
                Status::Pass
            } else {
                Status::Fail
            };
            let detail = match status {
                Status::Pass => format!(
                    "common volume {vol:.4} mm³ within allowance ({PRESS_FIT_ALLOWANCE:.1} mm³): no collision"
                ),
                Status::Fail => format!(
                    "common volume {vol:.4} mm³ exceeds allowance ({PRESS_FIT_ALLOWANCE:.1} mm³): parts collide"
                ),
                Status::Indeterminate => format!(
                    "common volume {vol:.4} mm³ is within the determinism band of the {PRESS_FIT_ALLOWANCE:.1} mm³ allowance (indeterminate)"
                ),
            };
            (Some(vol), status, detail)
        }
        Ok(vol) => (
            None,
            Status::Indeterminate,
            format!("non-finite common volume ({vol}); left indeterminate"),
        ),
        Err(e) => (
            None,
            Status::Indeterminate,
            format!(
                "could not measure common volume: {}; left indeterminate",
                e.message
            ),
        ),
    }
}

fn prefilter_apart_detail(gap: f64) -> String {
    format!(
        "bounding boxes {gap:.4} mm apart (prefilter margin {PREFILTER_MARGIN_MM:.1} mm): \
         common volume provably 0 mm³: no collision"
    )
}

/// Evaluate pairwise collisions directly against `sess.bodies` with rigid overrides and
/// exclusions, reclaiming all temporary displaced handles via `arena_mark`/`arena_truncate`.
pub(crate) fn check_collisions_override(
    sess: &mut LoweredSession,
    exhaustive: bool,
    move_map: &BTreeMap<String, RigidTransformSpec>,
    exclude: &[String],
    include_hardware: bool,
) -> Result<PyCollisionCheckReport, CheckError> {
    let resolved_moves = resolve_move_map(sess, move_map)?;
    let resolved_exclude = resolve_name_list(sess, exclude)?;

    let mark = sess.backend.arena_mark();
    let res = check_collisions_override_inner(
        sess,
        exhaustive,
        &resolved_moves,
        &resolved_exclude,
        include_hardware,
    );
    let _ = sess.backend.arena_truncate(mark);
    res
}

fn check_collisions_override_inner(
    sess: &mut LoweredSession,
    exhaustive: bool,
    move_map: &BTreeMap<String, RigidTransformSpec>,
    exclude: &[String],
    include_hardware: bool,
) -> Result<PyCollisionCheckReport, CheckError> {
    struct ActiveBody {
        name: String,
        kind: String,
        is_hardware: bool,
        handle: Handle,
        bbox: Option<BBox>,
        moved: bool,
    }

    let exclude_set: BTreeSet<&str> = exclude.iter().map(String::as_str).collect();
    let body_snapshots: Vec<_> = sess
        .bodies
        .iter()
        .filter(|b| !exclude_set.contains(b.name.as_str()) && (!b.is_hardware || include_hardware))
        .map(|b| (b.name.clone(), b.kind.clone(), b.is_hardware, b.handle))
        .collect();

    let mut active = Vec::with_capacity(body_snapshots.len());
    for (name, kind, is_hardware, base_handle) in body_snapshots {
        let (handle, moved) = match move_map.get(&name) {
            Some(spec) if !spec.is_identity() => {
                let h = apply_rigid_spec(sess, base_handle, spec).map_err(CheckError::Runtime)?;
                (h, true)
            }
            _ => (base_handle, false),
        };
        let bbox = if exhaustive {
            None
        } else {
            conservative_bbox(&mut sess.backend, handle)
        };
        active.push(ActiveBody {
            name,
            kind,
            is_hardware,
            handle,
            bbox,
            moved,
        });
    }

    let mut pairs = Vec::new();
    let mut failed_pairs = Vec::new();
    let mut nuts = Vec::new();
    let mut washers = Vec::new();
    let mut bolt_hardware = Vec::new();
    let mut springs = Vec::new();
    let mut lines = Vec::new();
    let mut has_collision = false;
    let mut has_indeterminate = false;

    for i in 0..active.len() {
        for j in (i + 1)..active.len() {
            let a = &active[i];
            let b = &active[j];

            if !a.is_hardware && !b.is_hardware {
                let (overlap_mm3, status, detail) =
                    if let Some(gap) = bbox_prefilter_gap(a.bbox, b.bbox) {
                        (Some(0.0), Status::Pass, prefilter_apart_detail(gap))
                    } else {
                        judge_common_volume(sess.backend.common_volume(a.handle, b.handle))
                    };
                let status_str = status.tag().to_string();
                if status == Status::Fail {
                    has_collision = true;
                } else if status == Status::Indeterminate {
                    has_indeterminate = true;
                }
                if status != Status::Pass {
                    lines.push(format!(
                        "collision {}: `{}` and `{}` — {}",
                        status_str, a.name, b.name, detail
                    ));
                }
                let info = PyCollisionPairInfo {
                    part_a: a.name.clone(),
                    part_b: b.name.clone(),
                    overlap_mm3,
                    status: status_str,
                    detail,
                };
                if status == Status::Fail {
                    failed_pairs.push(info.clone());
                }
                pairs.push(info);
            } else {
                // Only check hardware pairs when at least one of the two bodies was displaced;
                // an unmoved fastener threaded into its unmoved tapped hole is intentional.
                if !(a.moved || b.moved) {
                    continue;
                }
                let (overlap_mm3, status, detail) =
                    if let Some(gap) = bbox_prefilter_gap(a.bbox, b.bbox) {
                        (Some(0.0), Status::Pass, prefilter_apart_detail(gap))
                    } else {
                        judge_common_volume(sess.backend.common_volume(a.handle, b.handle))
                    };
                let status_str = status.tag().to_string();
                if status == Status::Fail {
                    has_collision = true;
                } else if status == Status::Indeterminate {
                    has_indeterminate = true;
                }

                let (hw, other) = if a.is_hardware { (a, b) } else { (b, a) };
                let hw_kind = match hw.kind.as_str() {
                    "nut" => "nut",
                    "washer" => "washer",
                    "spring" => "spring",
                    _ => "bolt_hardware",
                };
                if status != Status::Pass {
                    lines.push(format!(
                        "{hw_kind} collision {status_str}: `{}` vs `{}` — {detail}",
                        hw.name, other.name
                    ));
                }
                let hw_info = PyHardwareCollisionInfo {
                    kind: hw_kind.to_string(),
                    part: hw.name.clone(),
                    other: other.name.clone(),
                    overlap_mm3,
                    status: status_str,
                    detail,
                };
                match hw_kind {
                    "nut" => nuts.push(hw_info),
                    "washer" => washers.push(hw_info),
                    "spring" => springs.push(hw_info),
                    _ => bolt_hardware.push(hw_info),
                }
            }
        }
    }

    let passed = !has_collision && !has_indeterminate;
    let rendered = lines.join("\n");

    Ok(PyCollisionCheckReport {
        passed,
        has_collision,
        pairs,
        failed_pairs,
        nuts,
        washers,
        bolt_hardware,
        springs,
        warnings: Vec::new(),
        rendered,
    })
}

/// Sweep `swept_names` linearly by `delta` across `steps` steps against all non-excluded
/// non-swept bodies in `sess`, reclaiming temporary handles after every step.
#[allow(clippy::too_many_arguments)]
pub(crate) fn check_sweep_on(
    sess: &mut LoweredSession,
    swept_names: &[String],
    delta: [f64; 3],
    steps: usize,
    exclude: &[String],
    move_map: &BTreeMap<String, RigidTransformSpec>,
    include_hardware: bool,
    stop_on_collision: bool,
    include_start: bool,
) -> Result<PySweepCheckReport, CheckError> {
    let resolved_swept = resolve_name_list(sess, swept_names)?;
    let resolved_exclude = resolve_name_list(sess, exclude)?;
    let resolved_moves = resolve_move_map(sess, move_map)?;

    let outer_mark = sess.backend.arena_mark();
    let res = check_sweep_on_inner(
        sess,
        &resolved_swept,
        delta,
        steps,
        &resolved_exclude,
        &resolved_moves,
        include_hardware,
        stop_on_collision,
        include_start,
    );
    let _ = sess.backend.arena_truncate(outer_mark);
    res
}

#[allow(clippy::too_many_arguments)]
fn check_sweep_on_inner(
    sess: &mut LoweredSession,
    swept_names: &[String],
    delta: [f64; 3],
    steps: usize,
    exclude: &[String],
    move_map: &BTreeMap<String, RigidTransformSpec>,
    include_hardware: bool,
    stop_on_collision: bool,
    include_start: bool,
) -> Result<PySweepCheckReport, CheckError> {
    struct PreparedBody {
        name: String,
        is_hardware: bool,
        handle: Handle,
        bbox: Option<BBox>,
        static_moved: bool,
    }

    let swept_set: BTreeSet<&str> = swept_names.iter().map(String::as_str).collect();
    let exclude_set: BTreeSet<&str> = exclude.iter().map(String::as_str).collect();

    let body_snapshots: Vec<_> = sess
        .bodies
        .iter()
        .filter(|b| !exclude_set.contains(b.name.as_str()))
        .map(|b| (b.name.clone(), b.is_hardware, b.handle))
        .collect();

    let mut swept = Vec::new();
    let mut obstacles = Vec::new();

    for (name, is_hardware, orig_handle) in body_snapshots {
        let is_swept = swept_set.contains(name.as_str());
        if !is_swept && is_hardware && !include_hardware {
            continue;
        }
        let (handle, static_moved) = match move_map.get(&name) {
            Some(spec) if !spec.is_identity() => {
                let h = apply_rigid_spec(sess, orig_handle, spec).map_err(CheckError::Runtime)?;
                (h, true)
            }
            _ => (orig_handle, false),
        };
        let bbox = conservative_bbox(&mut sess.backend, handle);
        let prepared = PreparedBody {
            name,
            is_hardware,
            handle,
            bbox,
            static_moved,
        };
        if is_swept {
            swept.push(prepared);
        } else {
            obstacles.push(prepared);
        }
    }

    let start_step = if include_start { 0 } else { 1 };
    let mut collisions = Vec::new();
    let mut lines = Vec::new();
    let mut steps_checked = 0usize;
    let mut first_collision_step: Option<usize> = None;
    let mut first_collision_fraction: Option<f64> = None;
    let mut has_collision = false;
    let mut has_indeterminate = false;

    for step_idx in start_step..=steps {
        let fraction = step_idx as f64 / steps as f64;
        let shift = [
            delta[0] * fraction,
            delta[1] * fraction,
            delta[2] * fraction,
        ];
        let step_moved = shift[0] != 0.0 || shift[1] != 0.0 || shift[2] != 0.0;

        let step_mark = sess.backend.arena_mark();
        let mut step_had_fail = false;

        let step_res: Result<(), CheckError> = (|| {
            for s in &swept {
                let s_moved = s.static_moved || step_moved;
                let s_bbox = s.bbox.map(|b| shift_bbox(b, shift));
                let mut displaced_handle: Option<Handle> = None;

                for o in &obstacles {
                    // At t == 0 with no static pre-displacement, skip unmoved hardware pairs
                    // (e.g. a bolt threaded into an unmoved part's tapped hole).
                    if (s.is_hardware || o.is_hardware) && !(s_moved || o.static_moved) {
                        continue;
                    }
                    if bbox_prefilter_gap(s_bbox, o.bbox).is_some() {
                        continue;
                    }
                    let h_s = match displaced_handle {
                        Some(h) => h,
                        None => {
                            let h = if step_moved {
                                sess.locate_translated(s.handle, shift[0], shift[1], shift[2])
                                    .map_err(CheckError::Runtime)?
                            } else {
                                s.handle
                            };
                            displaced_handle = Some(h);
                            h
                        }
                    };
                    let (overlap_mm3, status, detail) =
                        judge_common_volume(sess.backend.common_volume(h_s, o.handle));
                    if status != Status::Pass {
                        let status_str = status.tag().to_string();
                        if status == Status::Fail {
                            has_collision = true;
                            step_had_fail = true;
                            if first_collision_step.is_none() {
                                first_collision_step = Some(step_idx);
                                first_collision_fraction = Some(fraction);
                            }
                        } else if status == Status::Indeterminate {
                            has_indeterminate = true;
                        }
                        lines.push(format!(
                            "sweep step {step_idx}/{steps} (t={fraction:.3}) {status_str}: \
                             `{}` and `{}` — {detail}",
                            s.name, o.name
                        ));
                        collisions.push(PySweepCollisionInfo {
                            step: step_idx,
                            fraction,
                            part_a: s.name.clone(),
                            part_b: o.name.clone(),
                            overlap_mm3,
                            status: status_str,
                            detail,
                        });
                    }
                }
            }
            Ok(())
        })();

        let _ = sess.backend.arena_truncate(step_mark);
        step_res?;

        steps_checked += 1;
        if stop_on_collision && step_had_fail {
            break;
        }
    }

    let passed = !has_collision && !has_indeterminate;
    let rendered = lines.join("\n");

    Ok(PySweepCheckReport {
        passed,
        has_collision,
        steps_checked,
        first_collision_step,
        first_collision_fraction,
        collisions,
        rendered,
    })
}

// ---------------------------------------------------------------------------
// Tests
// ---------------------------------------------------------------------------

#[cfg(all(test, not(feature = "extension-module")))]
mod tests {
    use std::ffi::CString;

    use pyo3::prelude::*;
    use pyo3::types::PyDict;

    use crate::datum_mod::module_from_source;
    use crate::design::compile_datum;

    #[test]
    fn structured_checks_and_assembly_subreports() {
        Python::initialize();
        Python::attach(|py| {
            let clean_src = r#"
struct Pad { d: Length }
fn main() {
    process fdm;
    let base = box(40mm, 40mm, 10mm);
    let lid = box(20mm, 20mm, 5mm);
    let m_base = move(cylinder(1mm, 1mm, datum_z()), 20mm, 20mm, 10mm);
    let m_lid = move(cylinder(1mm, 1mm, datum_z()), 10mm, 10mm, 0mm);
    let fit = Pad { d: 1mm };
    glue(provide(base.top, fit, m_base), provide(lid.bot, fit, m_lid));
    emit assembly(base, lid);
}
"#;
            let colliding_src = r#"
struct Pad { d: Length }
fn main() {
    process fdm;
    let base = box(40mm, 40mm, 10mm);
    let lid = box(20mm, 20mm, 10mm);
    let m_base = move(cylinder(1mm, 1mm, datum_z()), 20mm, 20mm, 5mm);
    let m_lid = move(cylinder(1mm, 1mm, datum_z()), 10mm, 10mm, 0mm);
    let fit = Pad { d: 1mm };
    glue(provide(base.top, fit, m_base), provide(lid.bot, fit, m_lid));
    emit assembly(base, lid);
}
"#;
            let motion_src = r#"
struct Fit { d: Length }
fn mark(x: Length, y: Length, z: Length) -> Solid {
    return move(cylinder(1mm, 1mm, datum_z()), x, y, z);
}
fn bar(w: Length, h: Length, z: Length) -> Solid {
    return move(box(w, w, h), -w / 2, -w / 2, z);
}
fn main() {
    process fdm;
    let base = fuse(bar(60mm, 5mm, 0mm), bar(12mm, 45mm, 5mm));
    let table = cut(bar(40mm, 12mm, 5mm), bar(12.6mm, 14mm, 4mm));
    let cap = bar(20mm, 4mm, 50mm);
    let foot = mark(0mm, 0mm, 5mm);
    let top = mark(0mm, 0mm, 50mm);
    let any = Fit { d: 1mm };
    let guide = provide(base.guide, Fit { d: 12mm }, foot);
    let hub = provide(table.hub, Fit { d: 12.6mm }, foot);
    rail(guide, hub, 0mm, 33mm, 0mm);
    glue(provide(base.top, any, top), provide(cap.under, any, top));
    emit assembly(base, table, cap);
}
"#;
            let loose_src = r#"
fn main() {
    process fdm;
    let base = box(20mm, 20mm, 10mm);
    let orphan = move(box(10mm, 10mm, 5mm), 40mm, 0mm, 0mm);
    emit assembly(base, orphan);
}
"#;
            let clean = compile_datum(py, clean_src, None, false, None).unwrap();
            let colliding = compile_datum(py, colliding_src, None, false, None).unwrap();
            let sliding = compile_datum(py, motion_src, None, false, None).unwrap();
            let loose_asm = compile_datum(py, loose_src, None, false, None).unwrap();

            let locals = PyDict::new(py);
            locals
                .set_item("clean", Py::new(py, clean).unwrap())
                .unwrap();
            locals
                .set_item("colliding", Py::new(py, colliding).unwrap())
                .unwrap();
            locals
                .set_item("sliding", Py::new(py, sliding).unwrap())
                .unwrap();
            locals
                .set_item("loose_asm", Py::new(py, loose_asm).unwrap())
                .unwrap();

            let script = CString::new(
                r#"
assert clean.check().accepted
assert colliding.check().accepted
assert sliding.check().accepted

# 1. Clean assembly: all 5 composable checks pass and return structured reports.
col = clean.check_collisions()
assert col.passed is True
assert bool(col) is True
assert col.has_collision is False
assert len(col.pairs) == 1
assert len(col.failed_pairs) == 0
assert col.pairs[0].part_a == "base"
assert col.pairs[0].part_b == "lid"
assert col.pairs[0].status == "PASS"

col_ex = clean.check_collisions(exhaustive=True)
assert col_ex.passed is True
assert len(col_ex.pairs) == 1

ret = clean.check_retention()
assert ret.passed is True
assert len(ret.disconnected) == 0
assert len(ret.loose) == 0

ins = clean.check_insertion()
assert ins.passed is True
assert ins.outcome == "ORDERED"
assert ins.order == ["base", "lid"]
assert len(ins.blocked) == 0
assert len(ins.steps) == 2
assert ins.steps[0].step == 0 and ins.steps[0].part == "base" and ins.steps[0].kind == "ground"
assert ins.steps[1].step == 1 and ins.steps[1].part == "lid"

acc_in = clean.check_accessibility(in_order=True)
assert acc_in.passed is True
assert acc_in.has_obstruction is False

acc_final = clean.check_accessibility(in_order=False)
assert acc_final.passed is True

mot = clean.check_motion()
assert mot.passed is True
assert mot.status == "PASS"
assert len(mot.sweeps) == 0

# Full check_assembly exposes all legacy fields AND all 5 structured sub-reports.
asm = clean.check_assembly()
assert asm.passed is True
assert asm.collisions_failed == 0
assert asm.insertion_ordered is True
assert asm.collisions_report is not None and asm.collisions_report.passed
assert asm.retention_report is not None and asm.retention_report.passed
assert asm.insertion_report is not None and asm.insertion_report.passed
assert asm.accessibility_report is not None and asm.accessibility_report.passed
assert asm.motion_report is not None and asm.motion_report.passed

# 2. Colliding assembly: structured failure with overlap_mm3 > 0.
bad_col = colliding.check_collisions()
assert bad_col.passed is False
assert bad_col.has_collision is True
assert len(bad_col.failed_pairs) == 1
assert bad_col.failed_pairs[0].status == "FAIL"
assert bad_col.failed_pairs[0].overlap_mm3 is not None
assert bad_col.failed_pairs[0].overlap_mm3 > 100.0

bad_asm = colliding.check_assembly()
assert bad_asm.passed is False
assert bad_asm.collisions_failed == 1
assert bad_asm.collisions_report is not None
assert bad_asm.collisions_report.has_collision is True
assert len(bad_asm.collisions_report.failed_pairs) == 1

# 3. Disconnected assembly: check_retention reports structured disconnected/loose info.
lret = loose_asm.check_retention()
assert lret.passed is False
assert "orphan" in lret.disconnected
assert any(p.name == "orphan" for p in lret.loose)

# 4. Rail mechanism: motion sweep produces structured sweep info and passes.
sm = sliding.check_motion(steps=5)
assert sm.passed is True
assert sm.status == "PASS"
assert len(sm.sweeps) == 1
sw = sm.sweeps[0]
assert sw.status == "PASS"
assert sw.samples > 0
assert abs(sw.lo - 0.0) < 1e-6
assert abs(sw.hi - 33.0) < 1e-6
assert len(sw.colliding_pairs) == 0
"#,
            )
            .unwrap();
            py.run(&script, Some(&locals), Some(&locals)).unwrap();
        });
    }

    #[test]
    fn gil_released_parallel_threadpool_sweeps() {
        Python::initialize();
        Python::attach(|py| {
            let src = r#"
pub fn plate(w: Length = 20mm) -> Solid {
    let b = box(w, 20mm, 5mm);
    let h = move(cylinder(4mm, 10mm, datum_z()), w / 2, 10mm, -2mm);
    return cut(b, h);
}
"#;
            let module = module_from_source(py, src, "plate.datum").unwrap();
            let locals = PyDict::new(py);
            locals
                .set_item("mod", Py::new(py, module).unwrap())
                .unwrap();
            locals
                .set_item(
                    "unit",
                    pyo3::wrap_pyfunction!(crate::quantity::unit, py).unwrap(),
                )
                .unwrap();

            let script = CString::new(
                r#"
from concurrent.futures import ThreadPoolExecutor

mm = unit(1.0, "mm")

def eval_one(w_mm):
    d = mod.plate(w_mm * mm)
    chk = d.check()
    assert chk.accepted
    ver = d.verify()
    assert ver.passed
    brep = d.brep()
    step = d.to_step_bytes()
    stl = d.to_stl_bytes(0.1)
    assert brep.num_solids == 1
    assert step.startswith(b"ISO-10303-21;")
    assert len(stl) > 84
    return ver.volume

widths = [15.0, 20.0, 25.0, 30.0]
with ThreadPoolExecutor(max_workers=4) as ex:
    vols = list(ex.map(eval_one, widths))

assert len(vols) == 4
for a, b in zip(vols, vols[1:]):
    assert b > a
"#,
            )
            .unwrap();
            py.run(&script, Some(&locals), Some(&locals)).unwrap();
        });
    }

    #[test]
    fn rigid_override_collisions_sweep_and_arena_stability() {
        Python::initialize();
        Python::attach(|py| {
            // Bolted assembly: base has a tapped 2.5mm hole (smaller than M3 3.0mm shank),
            // top has a 3.4mm clearance hole, M3x10 cap screw sits on top of `top` and
            // threads into `base`.
            let bolted_src = r#"
struct BoltSite { d: Length }
fn main() {
    process fdm;
    let base = box(30mm, 30mm, 8mm);
    let top = box(30mm, 30mm, 4mm);
    let hb = move(cylinder(2.5mm, 12mm, datum_z()), 15mm, 15mm, -2mm);
    let ht = move(cylinder(3.4mm, 8mm, datum_z()), 15mm, 15mm, -2mm);
    let base_p = cut(base, hb);
    let top_p = cut(top, ht);
    base_p.material = pla;
    top_p.material = pla;
    let mb = move(cylinder(1mm, 1mm, datum_z()), 15mm, 15mm, 8mm);
    let mt = move(cylinder(1mm, 1mm, datum_z()), 15mm, 15mm, 0mm);
    let s = BoltSite { d: 3.4mm };
    bolt(provide(base_p.top, s, mb), provide(top_p.bot, s, mt), cap_screw(M3, 10));
    emit assembly(base_p, top_p);
}
"#;
            let colliding_src = r#"
struct Pad { d: Length }
fn main() {
    process fdm;
    let base = box(40mm, 40mm, 10mm);
    let lid = box(20mm, 20mm, 10mm);
    let m_base = move(cylinder(1mm, 1mm, datum_z()), 20mm, 20mm, 5mm);
    let m_lid = move(cylinder(1mm, 1mm, datum_z()), 10mm, 10mm, 0mm);
    let fit = Pad { d: 1mm };
    glue(provide(base.top, fit, m_base), provide(lid.bot, fit, m_lid));
    emit assembly(base, lid);
}
"#;
            let bolted = compile_datum(py, bolted_src, None, false, None).unwrap();
            let colliding = compile_datum(py, colliding_src, None, false, None).unwrap();

            // Capture baseline arena length after initial lowering
            let (_, session) = bolted.get_or_init_session().unwrap();
            let arena_before = {
                let sess = crate::session::lock_session(&session).unwrap();
                datum_core::geom::GeometryBackend::arena_len(&*sess.backend)
            };

            let py_bolted = Py::new(py, bolted).unwrap();
            let py_colliding = Py::new(py, colliding).unwrap();
            let locals = PyDict::new(py);
            locals.set_item("bolted", py_bolted.clone_ref(py)).unwrap();
            locals.set_item("colliding", py_colliding).unwrap();
            locals
                .set_item(
                    "unit",
                    pyo3::wrap_pyfunction!(crate::quantity::unit, py).unwrap(),
                )
                .unwrap();

            let script = CString::new(
                r#"
from array import array
mm = unit(1.0, "mm")
deg = unit(1.0, "deg")

# Identify hardware body name in bolted assembly
hw_bodies = [b for b in bolted.bodies(include_hardware=True) if b.is_hardware]
assert len(hw_bodies) == 1
bolt_name = hw_bodies[0].name

# 1. Unmoved bolt vs tapped base_p must NOT report a false collision when excluding top_p
#    or applying an identity move.
r_excl_top = bolted.check_collisions(exclude=["top_p"])
assert r_excl_top.passed is True
assert r_excl_top.has_collision is False

r_zero_move = bolted.check_collisions(move={"top_p": (0.0, 0.0, 0.0)})
assert r_zero_move.passed is True

# 2. Moving top_p upward by +2mm hits the cap screw head (bolt_hardware collision)
r_hit_bolt = bolted.check_collisions(move={"top_p": (0, 0, 2 * mm)})
assert r_hit_bolt.passed is False
assert r_hit_bolt.has_collision is True
assert len(r_hit_bolt.bolt_hardware) == 1
assert r_hit_bolt.bolt_hardware[0].status == "FAIL"
assert r_hit_bolt.bolt_hardware[0].overlap_mm3 > 1.0

# 3. Same move with bolt excluded OR include_hardware=False passes cleanly
r_excl_bolt = bolted.check_collisions(move={"top_p": (0, 0, 2 * mm)}, exclude=[bolt_name])
assert r_excl_bolt.passed is True
r_no_hw = bolted.check_collisions(move={"top_p": (0, 0, 2 * mm)}, include_hardware=False)
assert r_no_hw.passed is True

# 4. Moving a colliding part out of collision & excluding it
assert colliding.check_collisions().has_collision is True
r_fixed = colliding.check_collisions(move={"lid": array("d", [0.0, 0.0, 5.0])})
assert r_fixed.passed is True and r_fixed.has_collision is False
r_excluded = colliding.check_collisions(exclude=["lid"])
assert r_excluded.passed is True

# 5. Moving a clean part INTO collision using dict rotation + translation
r_rot_hit = bolted.check_collisions(
    move={
        "top_p": {
            "rotate_axis": (1, 0, 0),
            "rotate_angle": 180.0,  # float degrees
            "rotate_origin": (15 * mm, 15 * mm, 8 * mm),
            "translate": (0, 0, 0),
        }
    },
    include_hardware=False,
)
assert r_rot_hit.passed is False
assert r_rot_hit.has_collision is True
assert len(r_rot_hit.failed_pairs) == 1

# Same using Angle Quantity for rotate_angle
r_rot_qty = bolted.check_collisions(
    move={
        "top_p": {
            "rotate_axis": (1, 0, 0),
            "rotate_angle": 180 * deg,
            "rotate_origin": (15, 15, 8),
        }
    },
    include_hardware=False,
)
assert r_rot_qty.has_collision is True

# 6. Unknown body name raises KeyError listing available names
try:
    bolted.check_collisions(move={"no_such_part": (1, 0, 0)})
    assert False, "expected KeyError"
except KeyError as e:
    assert "no_such_part" in str(e) and "base_p" in str(e)

try:
    bolted.check_collisions(exclude=["no_such_part"])
    assert False, "expected KeyError"
except KeyError as e:
    assert "no_such_part" in str(e)

# 7. Sweep: pulling top_p straight up (+Z) hits the bolt at step 1
sw_blocked = bolted.check_sweep("top_p", (0, 0, 20 * mm), steps=10)
assert sw_blocked.passed is False
assert bool(sw_blocked) is False
assert sw_blocked.has_collision is True
assert sw_blocked.steps_checked == 10
assert sw_blocked.first_collision_step == 1
assert abs(sw_blocked.first_collision_fraction - 0.1) < 1e-9
assert any(c.part_b == bolt_name and c.status == "FAIL" for c in sw_blocked.collisions)

# stop_on_collision=True stops at first colliding step
sw_stop = bolted.check_sweep("top_p", (0, 0, 20), steps=10, stop_on_collision=True)
assert sw_stop.passed is False
assert sw_stop.steps_checked == 1
assert sw_stop.first_collision_step == 1

# Removing the blocking bolt makes the pull-out sweep pass
sw_clear = bolted.check_sweep("top_p", (0, 0, 20 * mm), steps=10, exclude=[bolt_name])
assert sw_clear.passed is True
assert bool(sw_clear) is True
assert sw_clear.has_collision is False
assert sw_clear.steps_checked == 10
assert sw_clear.first_collision_step is None
assert sw_clear.first_collision_fraction is None
assert sw_clear.collisions == []

# Sweeping multiple times in a loop to verify arena stability
for k in range(15):
    r = bolted.check_collisions(move={"top_p": (0, 0, float(k + 1))}, exclude=[bolt_name])
    assert r.passed is True
    s = bolted.check_sweep(["top_p"], (0, 0, 10), steps=5, exclude=[bolt_name])
    assert s.passed is True
"#,
            )
            .unwrap();
            py.run(&script, Some(&locals), Some(&locals)).unwrap();

            let arena_after = {
                let sess = crate::session::lock_session(&session).unwrap();
                datum_core::geom::GeometryBackend::arena_len(&*sess.backend)
            };
            assert_eq!(
                arena_before, arena_after,
                "temporary handles leaked in kernel arena: before={arena_before:?}, after={arena_after:?}"
            );
        });
    }

    #[test]
    fn datum_module_memory_brep_cache_reuses_unchanged_parts() {
        Python::initialize();
        Python::attach(|py| {
            let src = r#"
pub fn gear_widget(theta: Angle = 0deg) -> Solid {
    let gear = spur_gear(2mm, 16, 20deg, 6mm);
    let bore = move(cylinder(6mm, 10mm, datum_z()), 0mm, 0mm, -2mm);
    let bored = cut(gear, bore);
    return rotate(bored, 0, 0, 1, theta);
}
"#;
            let module = module_from_source(py, src, "gear_widget.datum").unwrap();
            let locals = PyDict::new(py);
            locals
                .set_item("mod", Py::new(py, module).unwrap())
                .unwrap();
            locals
                .set_item(
                    "unit",
                    pyo3::wrap_pyfunction!(crate::quantity::unit, py).unwrap(),
                )
                .unwrap();

            let script = CString::new(
                r#"
deg = unit(1.0, "deg")
mod.clear_cache()
s0 = mod.cache_stats()
assert s0["hits"] == 0 and s0["entries"] == 0

d0 = mod.gear_widget(theta=0 * deg)
m0 = d0.measure()
f0 = d0.face_origins()
s1 = mod.cache_stats()
assert s1["entries"] > 0

d30 = mod.gear_widget(theta=30 * deg)
m30 = d30.measure()
f30 = d30.face_origins()
s2 = mod.cache_stats()
assert s2["hits"] > s1["hits"], f"expected cache hits on second angle: {s1} -> {s2}"

# Exact geometry, face count, and face origins must match across cache hit
assert abs(m30.volume_mm3 - m0.volume_mm3) < 1e-4
assert len(f30) == len(f0)
assert any(f.shape_kind == "cylinder" and f.exact for f in f30)
assert any(f.shape_kind == "gear" and f.exact for f in f30)

mod.clear_cache()
assert mod.cache_stats()["entries"] == 0
"#,
            )
            .unwrap();
            py.run(&script, Some(&locals), Some(&locals)).unwrap();
        });
    }
}
