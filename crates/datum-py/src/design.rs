//! The compiled/built `Design` object exposed to Python:
//! - static checks (`check`) and DFM checks
//! - full geometry lowering, measurement (`measure`), and obligation discharge (`verify`)
//! - assembly solving, collision detection, retention, mounting order, tool access, and
//!   full-range motion sweep (`check_assembly`)
//! - STEP, STL, and parametric Fusion 360 export (`export_step`, `export_stl`, `export_fusion`)
//! - symbolic expression / parameter inspection, guard evaluation, and perturbation checks
//! - face-origin provenance (`face_origins`) and 3D point lookup (`lookup`) back to Python
//!   `file:line` and source text
//! - native `.datum` file / source compilation (`compile`, `load`)

use std::collections::{BTreeMap, BTreeSet};
use std::ffi::CString;
use std::fs;
use std::path::{Path, PathBuf};
use std::sync::{Arc, Mutex};

use datum_core::assembly;
use datum_core::assembly_export;
use datum_core::ast::Program;
use datum_core::calibration::discover;
use datum_core::diag::{render_all_mapped, Diagnostic, Severity, SourceMap, Style};
use datum_core::discharge::{self, Status};
use datum_core::eval::EmittedDeliverable;
use datum_core::export_files::{cannot_make, in_export_dir, Staging};
use datum_core::geom::display::FaceSurface;
use datum_core::geom::{lower_shape_to_memoized, GeometryBackend, Handle, StlOptions};
use datum_core::ir::{format_quantity, Design, ShapeId, ShapeKind};
use datum_core::joint;
use datum_core::material::Material;
use datum_core::motion_check::{Nearest, Shown};
use datum_core::param::check::{
    CountSlot, DependencyReport, Frozen, Mismatch, ParamCheck, StructuralParam, StructuralReason,
    ABS_FLOOR, REL_TOL,
};
use datum_core::param::slots::{ir_numbers, skeleton, Slot};
use datum_core::param::{
    compile_parametric, compile_parametric_calibrated, coverage, ExprEval, GuardKind, ParamKind,
    ParamOrigin, ParametricCompile, Sym,
};
use datum_core::part_plan::{plan_parts, NOTHING_TO_EXPORT};
use datum_core::pipeline::{
    check_evaluated_design, compile_path_up_to_calibrated, compile_up_to_with_overrides,
    machine_form, CompileInput, Phase,
};
use datum_core::printed_thread::iso_step_view;
use datum_core::retention;
use datum_core::units::Quantity;
use datum_core::writes::{self, MadeFrom, NotWritten};
use datum_gate::export::admit;
use datum_gate::gate::{names_gate, Checks};
use datum_gate::joints::{gate_verdict, insertion_verdict};
use datum_gate::records::{
    AssemblyBody, AssemblyJoint, AssemblyMotion, AssemblyPose, RetentionClaim,
};
use datum_gate::report::hear;
use datum_gate::{laser, Undecided};
use datum_occt::part_files::{build_parts, stage_parts, Folders, NotStaged};
use datum_occt::{MemoryGeomCache, OcctBackend};
use datum_param::lower::assembly::{lower_deliverable, plan_deliverable, DeliverableOptions};
use datum_param::lower::cx::LowerCx;
use datum_param::target::{EmitOptions, ParamTarget, Scope};
use datum_param::targets::fusion::FusionTarget;
use pyo3::exceptions::{PyKeyError, PyOSError, PyRuntimeError, PyUserWarning, PyValueError};
use pyo3::prelude::*;

use crate::builder::{pop_builder, push_builder};
use crate::checks::{
    check_collisions_override, check_sweep_on, extract_body_name_list, extract_move_map,
    gear_findings, run_accessibility, run_collisions, run_insertion, run_motion, run_retention,
    AssemblyMachine, AssemblyRecords, CheckError, PyAccessibilityCheckReport,
    PyCollisionCheckReport, PyInsertionCheckReport, PyMotionCheckReport, PyRetentionCheckReport,
    PySweepCheckReport,
};
use crate::quantity::PyQuantity;
use crate::session::{
    extract_length_mm, extract_vec3_mm, lock_session, DesignShared, GeometryError, LoweredSession,
    PyBody, SharedSession,
};
use crate::solid::PySolid;
pub(crate) use crate::source::resolve_span;

// ---------------------------------------------------------------------------
// Python-facing report & introspection classes
// ---------------------------------------------------------------------------

/// Another place a message points to, with a text of its own.
#[pyclass(name = "DiagnosticLabel", module = "datum._native", from_py_object)]
#[derive(Clone, Debug)]
pub struct PyDiagnosticLabel {
    #[pyo3(get)]
    pub message: String,
    #[pyo3(get)]
    pub file: String,
    #[pyo3(get)]
    pub line: usize,
    #[pyo3(get)]
    pub column: usize,
    #[pyo3(get)]
    pub source_line: String,
}

#[pymethods]
impl PyDiagnosticLabel {
    fn __repr__(&self) -> String {
        format!("{}:{}: {}", self.file, self.line, self.message)
    }
}

#[pyclass(name = "DiagnosticInfo", module = "datum._native", from_py_object)]
#[derive(Clone, Debug)]
pub struct PyDiagnostic {
    /// `"error"`, `"warning"` or `"advice"`.
    #[pyo3(get)]
    pub severity: String,
    /// Such as `"E0422"`: `datum.help(code)` says what fires it and how to repair it.
    #[pyo3(get)]
    pub code: Option<String>,
    #[pyo3(get)]
    pub message: String,
    #[pyo3(get)]
    pub file: String,
    #[pyo3(get)]
    pub line: usize,
    #[pyo3(get)]
    pub column: usize,
    #[pyo3(get)]
    pub source_line: String,
    /// The other places the message points to; empty when there are none.
    #[pyo3(get)]
    pub labels: Vec<PyDiagnosticLabel>,
}

impl PyDiagnostic {
    pub(crate) fn from_core(d: &Diagnostic, map: &SourceMap) -> Self {
        let (file, line, column, source_line) = resolve_span(map, d.span);
        PyDiagnostic {
            severity: d.severity.name().to_lowercase(),
            code: d.code.clone(),
            message: d.message.clone(),
            file,
            line,
            column,
            source_line,
            labels: d
                .labels
                .iter()
                .map(|l| {
                    let (file, line, column, source_line) = resolve_span(map, l.span);
                    PyDiagnosticLabel {
                        message: l.message.clone(),
                        file,
                        line,
                        column,
                        source_line,
                    }
                })
                .collect(),
        }
    }
}

#[pymethods]
impl PyDiagnostic {
    fn __repr__(&self) -> String {
        let code = self
            .code
            .as_deref()
            .map(|c| format!("[{c}] "))
            .unwrap_or_default();
        format!(
            "{} {}{}:{}: {}",
            self.severity, code, self.file, self.line, self.message
        )
    }
}

#[pyclass(name = "CheckReport", module = "datum._native", from_py_object)]
#[derive(Clone, Debug)]
pub struct PyCheckReport {
    /// No errors. Says nothing about obligations: they are only counted here.
    #[pyo3(get)]
    pub accepted: bool,
    /// How many `obligation`s are left to measure, by `verify` or `check_assembly`.
    #[pyo3(get)]
    pub deferred_obligations: usize,
    #[pyo3(get)]
    pub diagnostics: Vec<PyDiagnostic>,
    /// The messages as `datum check` prints them.
    #[pyo3(get)]
    pub rendered: String,
}

#[pymethods]
impl PyCheckReport {
    #[getter]
    pub fn errors(&self) -> Vec<PyDiagnostic> {
        self.diagnostics
            .iter()
            .filter(|d| d.severity == "error")
            .cloned()
            .collect()
    }

    #[getter]
    pub fn warnings(&self) -> Vec<PyDiagnostic> {
        self.diagnostics
            .iter()
            .filter(|d| d.severity == "warning")
            .cloned()
            .collect()
    }

    fn __bool__(&self) -> bool {
        self.accepted
    }

    fn __repr__(&self) -> String {
        format!(
            "CheckReport(accepted={}, errors={}, deferred_obligations={})",
            self.accepted,
            self.errors().len(),
            self.deferred_obligations
        )
    }
}

#[pyclass(name = "ObligationOutcome", module = "datum._native", from_py_object)]
#[derive(Clone, Debug)]
pub struct PyObligationOutcome {
    #[pyo3(get)]
    pub basis: Option<String>,
    /// `"PASS"`, `"FAIL"`, or `"INDETERMINATE"`: not measured.
    #[pyo3(get)]
    pub status: String,
    /// The requirement as the source words it.
    #[pyo3(get)]
    pub description: String,
    #[pyo3(get)]
    pub target: String,
    /// In mm, rad or N, as `threshold` is. `None`: not measured.
    #[pyo3(get)]
    pub measured: Option<f64>,
    #[pyo3(get)]
    pub threshold: Option<f64>,
    #[pyo3(get)]
    pub detail: String,
    #[pyo3(get)]
    pub file: String,
    #[pyo3(get)]
    pub line: usize,
    #[pyo3(get)]
    pub source_line: String,
}

impl PyObligationOutcome {
    fn from_result(
        shared: &DesignShared,
        r: &discharge::ObligationResult,
        basis: datum_core::basis::Basis,
    ) -> Self {
        let (file, line, _, source_line) = resolve_span(&shared.source_map, r.span);
        Self {
            basis: datum_gate::requirements::basis_name(r, basis).map(String::from),
            status: r.status.tag().into(),
            description: r.description.clone(),
            target: r.target.clone(),
            measured: r.measured,
            threshold: r.threshold,
            detail: r.detail.clone(),
            file,
            line,
            source_line,
        }
    }
}

#[pymethods]
impl PyObligationOutcome {
    #[getter]
    pub fn passed(&self) -> bool {
        self.status == "PASS"
    }

    fn __repr__(&self) -> String {
        format!(
            "ObligationOutcome({}: {} — {})",
            self.status, self.description, self.detail
        )
    }
}

#[pyclass(name = "Measurements", module = "datum._native", from_py_object)]
#[derive(Clone, Debug)]
pub struct PyMeasurements {
    #[pyo3(get)]
    pub volume_mm3: f64,
    #[pyo3(get)]
    pub surface_area_mm2: f64,
    /// `None` if a part has no `material`.
    #[pyo3(get)]
    pub mass_g: Option<f64>,
    #[pyo3(get)]
    pub centroid_mm: [f64; 3],
    #[pyo3(get)]
    pub bbox_min_mm: [f64; 3],
    #[pyo3(get)]
    pub bbox_max_mm: [f64; 3],
}

#[pymethods]
impl PyMeasurements {
    /// The extent of the bounding box along X, Y and Z.
    #[getter]
    pub fn size_mm(&self) -> [f64; 3] {
        [
            self.bbox_max_mm[0] - self.bbox_min_mm[0],
            self.bbox_max_mm[1] - self.bbox_min_mm[1],
            self.bbox_max_mm[2] - self.bbox_min_mm[2],
        ]
    }

    fn __repr__(&self) -> String {
        let size = self.size_mm();
        format!(
            "Measurements(volume={:.2} mm³, area={:.2} mm², size=[{:.2}, {:.2}, {:.2}] mm, mass_g={:?})",
            self.volume_mm3, self.surface_area_mm2, size[0], size[1], size[2], self.mass_g
        )
    }
}

#[pyclass(name = "VerifyReport", module = "datum._native", from_py_object)]
#[derive(Clone, Debug)]
pub struct PyVerifyReport {
    /// `False` also where something could not be measured.
    #[pyo3(get)]
    pub passed: bool,
    #[pyo3(get)]
    pub obligations: Vec<PyObligationOutcome>,
    /// Of all parts together. `None` if the geometry could not be built.
    #[pyo3(get)]
    pub measurements: Option<PyMeasurements>,
    /// `None` for a single part.
    #[pyo3(get)]
    pub assembly: Option<PyAssemblyReport>,
    /// What failed or could not be measured, one line each. `rendered` also has the warnings.
    #[pyo3(get)]
    pub failures: Vec<String>,
    #[pyo3(get)]
    pub diagnostics: Vec<PyDiagnostic>,
    /// The messages and results as text.
    #[pyo3(get)]
    pub rendered: String,
}

#[pymethods]
impl PyVerifyReport {
    /// In grams. `None` if a part has no `material`.
    #[getter]
    pub fn mass(&self) -> Option<f64> {
        self.measurements.as_ref().and_then(|m| m.mass_g)
    }

    /// In mm³.
    #[getter]
    pub fn volume(&self) -> Option<f64> {
        self.measurements.as_ref().map(|m| m.volume_mm3)
    }

    fn __bool__(&self) -> bool {
        self.passed
    }

    fn __repr__(&self) -> String {
        format!(
            "VerifyReport(passed={}, obligations={}, failures={}, volume={:?})",
            self.passed,
            self.obligations.len(),
            self.failures.len(),
            self.volume()
        )
    }
}

#[pyclass(name = "AssemblyReport", module = "datum._native", from_py_object)]
#[derive(Clone, Debug)]
pub struct PyAssemblyReport {
    records: Option<Arc<AssemblyRecords>>,
    /// `False` also where something could not be measured.
    #[pyo3(get)]
    pub passed: bool,
    /// The parts in the order of `assembly(…)`. The first is the ground.
    #[pyo3(get)]
    pub member_names: Vec<String>,
    /// Parts that no connector joins to the rest.
    #[pyo3(get)]
    pub disconnected: Vec<String>,
    /// Parts that can come off or move, each with the reason.
    #[pyo3(get)]
    pub loose_parts: Vec<String>,
    /// What stops each part that a joint leaves movable, one line for each proof.
    #[pyo3(get)]
    pub held_by: Vec<String>,
    #[pyo3(get)]
    pub collisions_passed: usize,
    #[pyo3(get)]
    pub collisions_failed: usize,
    #[pyo3(get)]
    pub collisions_indeterminate: usize,
    /// One line for each pair that did not pass.
    #[pyo3(get)]
    pub collision_details: Vec<String>,
    /// An order was found in which everything can be put together.
    #[pyo3(get)]
    pub insertion_ordered: bool,
    /// The parts in the order they are put together.
    #[pyo3(get)]
    pub insertion_order: Vec<String>,
    #[pyo3(get)]
    pub insertion_detail: String,
    /// Screws that a tool reaches when they go in.
    #[pyo3(get)]
    pub accessibility_reachable: usize,
    /// Screws that no tool reaches when they go in.
    #[pyo3(get)]
    pub accessibility_obstructed: usize,
    #[pyo3(get)]
    pub accessibility_indeterminate: usize,
    /// One line for each screw.
    #[pyo3(get)]
    pub accessibility_details: Vec<String>,
    /// `"PASS"`, `"FAIL"`, or `"INDETERMINATE"`: not measured.
    #[pyo3(get)]
    pub motion_status: String,
    /// How many drives were moved over their range.
    #[pyo3(get)]
    pub motion_sweeps: usize,
    /// One line for each drive, and one for each pair that did not pass.
    #[pyo3(get)]
    pub motion_details: Vec<String>,
    /// The smallest gap of each pair that a drive moves, one line each. As numbers: `motion_report.sweeps`.
    #[pyo3(get)]
    pub gaps: Vec<String>,
    #[pyo3(get)]
    pub obligations: Vec<PyObligationOutcome>,
    /// What failed or could not be measured, one line each. `rendered` also has the warnings.
    #[pyo3(get)]
    pub failures: Vec<String>,
    #[pyo3(get)]
    pub diagnostics: Vec<PyDiagnostic>,
    /// The messages and results as text.
    #[pyo3(get)]
    pub rendered: String,
    #[pyo3(get)]
    pub collisions_report: Option<PyCollisionCheckReport>,
    #[pyo3(get)]
    pub retention_report: Option<PyRetentionCheckReport>,
    #[pyo3(get)]
    pub insertion_report: Option<PyInsertionCheckReport>,
    #[pyo3(get)]
    pub accessibility_report: Option<PyAccessibilityCheckReport>,
    #[pyo3(get)]
    pub motion_report: Option<PyMotionCheckReport>,
}

impl PyAssemblyReport {
    fn include(&mut self, r: Self) {
        self.passed &= r.passed;
        self.failures.extend(r.failures);
        self.member_names.extend(r.member_names);
        self.disconnected.extend(r.disconnected);
        self.loose_parts.extend(r.loose_parts);
        self.held_by.extend(r.held_by);
        self.collisions_passed += r.collisions_passed;
        self.collisions_failed += r.collisions_failed;
        self.collisions_indeterminate += r.collisions_indeterminate;
        self.collision_details.extend(r.collision_details);
        self.insertion_ordered &= r.insertion_ordered;
        self.insertion_order.extend(r.insertion_order);
        self.insertion_detail.push('\n');
        self.insertion_detail.push_str(&r.insertion_detail);
        self.accessibility_reachable += r.accessibility_reachable;
        self.accessibility_obstructed += r.accessibility_obstructed;
        self.accessibility_indeterminate += r.accessibility_indeterminate;
        self.accessibility_details.extend(r.accessibility_details);
        if r.motion_status == "FAIL" || self.motion_status == "PASS" {
            self.motion_status = r.motion_status;
        }
        self.motion_sweeps += r.motion_sweeps;
        self.motion_details.extend(r.motion_details);
        self.gaps.extend(r.gaps);
        if let (Some(a), Some(b)) = (&mut self.collisions_report, r.collisions_report) {
            a.passed &= b.passed;
            a.has_collision |= b.has_collision;
            a.pairs.extend(b.pairs);
            a.failed_pairs.extend(b.failed_pairs);
            a.nuts.extend(b.nuts);
            a.washers.extend(b.washers);
            a.bolt_hardware.extend(b.bolt_hardware);
            a.springs.extend(b.springs);
            a.warnings.extend(b.warnings);
            a.rendered.push('\n');
            a.rendered.push_str(&b.rendered);
        }
        if let (Some(a), Some(b)) = (&mut self.retention_report, r.retention_report) {
            a.passed &= b.passed;
            a.disconnected.extend(b.disconnected);
            a.loose.extend(b.loose);
            a.claims.extend(b.claims);
            a.rests.extend(b.rests);
            a.diagnostics.extend(b.diagnostics);
            a.rendered.push('\n');
            a.rendered.push_str(&b.rendered);
        }
        if let (Some(a), Some(b)) = (&mut self.insertion_report, r.insertion_report) {
            if a.passed || b.outcome == "BLOCKED" {
                a.outcome = b.outcome;
            }
            a.passed &= b.passed;
            a.order.extend(b.order);
            a.blocked.extend(b.blocked);
            a.steps.extend(b.steps);
            a.stuck_hardware.extend(b.stuck_hardware);
            a.warnings.extend(b.warnings);
            a.detail.push('\n');
            a.detail.push_str(&b.detail);
            a.rendered.push('\n');
            a.rendered.push_str(&b.rendered);
        }
        if let (Some(a), Some(b)) = (&mut self.accessibility_report, r.accessibility_report) {
            a.passed &= b.passed;
            a.has_obstruction |= b.has_obstruction;
            a.fasteners.extend(b.fasteners);
            a.warnings.extend(b.warnings);
            a.rendered.push('\n');
            a.rendered.push_str(&b.rendered);
        }
        if let (Some(a), Some(b)) = (&mut self.motion_report, r.motion_report) {
            a.passed &= b.passed;
            a.status = self.motion_status.clone();
            a.independent_dofs += b.independent_dofs;
            a.unswept.extend(b.unswept);
            a.sweeps.extend(b.sweeps);
            a.diagnostics.extend(b.diagnostics);
            a.rendered.push('\n');
            a.rendered.push_str(&b.rendered);
        }
    }
}

#[pymethods]
impl PyAssemblyReport {
    #[getter]
    fn joints(&self) -> Vec<AssemblyJoint> {
        self.records
            .as_ref()
            .map_or_else(Vec::new, |r| r.joints.clone())
    }

    #[getter]
    fn bodies(&self) -> Vec<AssemblyBody> {
        self.records
            .as_ref()
            .map_or_else(Vec::new, |r| r.bodies.clone())
    }

    #[getter]
    fn motions(&self) -> Vec<AssemblyMotion> {
        self.records
            .as_ref()
            .map_or_else(Vec::new, |r| r.motions.clone())
    }

    #[getter]
    fn held(&self) -> Vec<RetentionClaim> {
        self.records
            .as_ref()
            .map_or_else(Vec::new, |r| r.held.clone())
    }

    /// Take each drive through n evenly spaced positions, including both ends.
    fn poses(&self, py: Python<'_>, n: i64) -> PyResult<Vec<AssemblyPose>> {
        if !(2..=1000).contains(&n) {
            return Err(PyValueError::new_err("poses requires 2 to 1000 positions"));
        }
        let records = self.records.as_ref().ok_or_else(|| {
            PyValueError::new_err("no poses available because the assembly check was skipped")
        })?;
        Ok(py.detach(|| records.poses(n as usize)))
    }

    fn __bool__(&self) -> bool {
        self.passed
    }

    fn __repr__(&self) -> String {
        format!(
            "AssemblyReport(passed={}, members={}, loose={}, collisions_failed={}, insertion_ordered={}, motion={}, obligations={}, failures={})",
            self.passed,
            self.member_names.len(),
            self.loose_parts.len(),
            self.collisions_failed,
            self.insertion_ordered,
            self.motion_status,
            self.obligations.len(),
            self.failures.len()
        )
    }
}

/// What a report says: its diagnostics, and its own lines under them.
struct Said {
    diagnostics: Vec<Diagnostic>,
    lines: Vec<String>,
}

impl Said {
    fn rendered(&self, map: &SourceMap) -> String {
        render_all_mapped(&self.diagnostics, map, Style::Plain) + &self.lines.join("\n")
    }
}

/// Adds those of `found` that are not in `all`.
fn add_new(all: &mut Vec<Diagnostic>, found: Vec<Diagnostic>) {
    for d in found {
        if !all.contains(&d) {
            all.push(d);
        }
    }
}

#[pyclass(name = "ParamInfo", module = "datum._native", from_py_object)]
#[derive(Clone, Debug)]
pub struct PyParamInfo {
    #[pyo3(get)]
    pub name: String,
    #[pyo3(get)]
    pub dimension: String,
    #[pyo3(get)]
    pub value: PyQuantity,
    #[pyo3(get)]
    pub default: Option<PyQuantity>,
    #[pyo3(get)]
    pub is_free: bool,
    #[pyo3(get)]
    pub expr: Option<String>,
    #[pyo3(get)]
    pub structural: bool,
    #[pyo3(get)]
    pub origin: String,
    #[pyo3(get)]
    pub description: Option<String>,
    #[pyo3(get)]
    pub file: Option<String>,
    #[pyo3(get)]
    pub line: Option<usize>,
}

#[pymethods]
impl PyParamInfo {
    fn __repr__(&self) -> String {
        format!(
            "ParamInfo({}: {} = {}, free={}, structural={})",
            self.name,
            self.dimension,
            format_quantity(&self.value.inner),
            self.is_free,
            self.structural
        )
    }
}

#[pyclass(name = "SlotBinding", module = "datum._native", from_py_object)]
#[derive(Clone, Debug)]
pub struct PySlotBinding {
    #[pyo3(get)]
    pub slot: String,
    #[pyo3(get)]
    pub value: Option<PyQuantity>,
    #[pyo3(get)]
    pub tracking: String,
    #[pyo3(get)]
    pub expr: Option<String>,
    #[pyo3(get)]
    pub reads: Vec<String>,
    #[pyo3(get)]
    pub file: String,
    #[pyo3(get)]
    pub line: usize,
    #[pyo3(get)]
    pub source_line: String,
}

#[pymethods]
impl PySlotBinding {
    fn __repr__(&self) -> String {
        let expr_s = self.expr.as_deref().unwrap_or(self.tracking.as_str());
        format!("SlotBinding({} = {})", self.slot, expr_s)
    }
}

#[pyclass(name = "GuardInfo", module = "datum._native", from_py_object)]
#[derive(Clone, Debug)]
pub struct PyGuardInfo {
    #[pyo3(get)]
    pub kind: String,
    #[pyo3(get)]
    pub condition: Option<String>,
    #[pyo3(get)]
    pub outcome: bool,
    #[pyo3(get)]
    pub structural: bool,
    #[pyo3(get)]
    pub file: String,
    #[pyo3(get)]
    pub line: usize,
    #[pyo3(get)]
    pub source_line: String,
}

#[pymethods]
impl PyGuardInfo {
    fn __repr__(&self) -> String {
        format!(
            "GuardInfo({}: {} == {}, structural={})",
            self.kind,
            self.condition.as_deref().unwrap_or("<untracked>"),
            self.outcome,
            self.structural
        )
    }
}

#[pyclass(name = "OriginStepInfo", module = "datum._native", from_py_object)]
#[derive(Clone, Debug)]
pub struct PyOriginStep {
    #[pyo3(get)]
    pub shape_id: usize,
    #[pyo3(get)]
    pub kind: String,
    #[pyo3(get)]
    pub copy: Option<u32>,
    #[pyo3(get)]
    pub file: String,
    #[pyo3(get)]
    pub line: usize,
    #[pyo3(get)]
    pub source_line: String,
}

#[pymethods]
impl PyOriginStep {
    fn __repr__(&self) -> String {
        format!(
            "OriginStep(#{} {} at {}:{})",
            self.shape_id, self.kind, self.file, self.line
        )
    }
}

#[pyclass(name = "FaceOriginInfo", module = "datum._native", from_py_object)]
#[derive(Clone, Debug)]
pub struct PyFaceOrigin {
    #[pyo3(get)]
    pub part: String,
    #[pyo3(get)]
    pub face_index: usize,
    #[pyo3(get)]
    pub exact: bool,
    #[pyo3(get)]
    pub surface_kind: String,
    #[pyo3(get)]
    pub surface_detail: String,
    #[pyo3(get)]
    pub area_mm2: f64,
    #[pyo3(get)]
    pub centroid_mm: [f64; 3],
    #[pyo3(get)]
    pub shape_id: usize,
    #[pyo3(get)]
    pub shape_kind: String,
    #[pyo3(get)]
    pub file: String,
    #[pyo3(get)]
    pub line: usize,
    #[pyo3(get)]
    pub column: usize,
    #[pyo3(get)]
    pub source_line: String,
    #[pyo3(get)]
    pub path: Vec<PyOriginStep>,
}

#[pymethods]
impl PyFaceOrigin {
    fn __repr__(&self) -> String {
        format!(
            "FaceOrigin(part={}, face={}, {}, {} at {}:{}: `{}`)",
            self.part,
            self.face_index,
            self.surface_kind,
            self.shape_kind,
            self.file,
            self.line,
            self.source_line
        )
    }
}

#[pyclass(name = "LookupHit", module = "datum._native", from_py_object)]
#[derive(Clone, Debug)]
pub struct PyLookupHit {
    #[pyo3(get)]
    pub distance_mm: f64,
    #[pyo3(get)]
    pub closest_point_mm: [f64; 3],
    #[pyo3(get)]
    pub face: PyFaceOrigin,
}

#[pymethods]
impl PyLookupHit {
    #[getter]
    pub fn file(&self) -> &str {
        &self.face.file
    }

    #[getter]
    pub fn line(&self) -> usize {
        self.face.line
    }

    #[getter]
    pub fn source_line(&self) -> &str {
        &self.face.source_line
    }

    #[getter]
    pub fn shape_kind(&self) -> &str {
        &self.face.shape_kind
    }

    #[getter]
    pub fn part(&self) -> &str {
        &self.face.part
    }

    fn __repr__(&self) -> String {
        format!(
            "LookupHit(dist={:.4}mm, part={}, {} ({}) at {}:{}: `{}`)",
            self.distance_mm,
            self.face.part,
            self.face.surface_kind,
            self.face.shape_kind,
            self.face.file,
            self.face.line,
            self.face.source_line
        )
    }
}

#[pyclass(name = "FusionExportResult", module = "datum._native", from_py_object)]
#[derive(Clone, Debug)]
pub struct PyFusionExportResult {
    #[pyo3(get)]
    pub files: Vec<String>,
    #[pyo3(get)]
    pub parameters: Vec<String>,
    #[pyo3(get)]
    pub structural_parameters: Vec<String>,
    #[pyo3(get)]
    pub frozen_slots: usize,
    #[pyo3(get)]
    pub diagnostics: Vec<PyDiagnostic>,
}

#[pymethods]
impl PyFusionExportResult {
    fn __repr__(&self) -> String {
        format!(
            "FusionExportResult(files={}, params={}, structural={}, frozen={})",
            self.files.len(),
            self.parameters.len(),
            self.structural_parameters.len(),
            self.frozen_slots
        )
    }
}

#[pyclass(name = "BomItem", module = "datum._native", from_py_object)]
#[derive(Clone, Debug)]
pub struct PyBomItem {
    #[pyo3(get)]
    pub kind: String,
    #[pyo3(get)]
    pub norm: String,
    #[pyo3(get)]
    pub designation: String,
    #[pyo3(get)]
    pub count: usize,
}

#[pymethods]
impl PyBomItem {
    fn __repr__(&self) -> String {
        format!(
            "BomItem({}x {} {} {})",
            self.count, self.kind, self.norm, self.designation
        )
    }
}

// ---------------------------------------------------------------------------
// The `Design` class
// ---------------------------------------------------------------------------

/// A compiled or Python-built datum CAD design, carrying its normalized IR,
/// parametric expression record (`Design::param`), source map, and an optional
/// Python re-evaluator callback for perturbation checking and parameter sweeps.
#[pyclass(name = "Design", module = "datum._native")]
pub struct PyDesign {
    pub(crate) shared: Arc<DesignShared>,
    /// All emitted deliverable roots from the evaluation that built `design`
    /// (for multi-emit `.datum` files, `check()` must see every emitted root
    /// so connectors belonging to sibling deliverables do not trigger E0368).
    pub emitted_roots: Vec<ShapeId>,
    /// The `emit`s of `fn main` with their names, for a design that came from `.datum` source.
    /// Empty otherwise: the design is then one deliverable.
    emits: Vec<EmittedDeliverable>,
    pub compile_diagnostics: Vec<Diagnostic>,
    /// Optional Python callback `re_eval(overrides: dict[str, Quantity]) -> Design`
    /// set by `@part` / `@assembly` so perturbation checks can re-run the Python model!
    pub re_eval: Option<Py<PyAny>>,
    /// When this `Design` was produced by calling a function on a `.datum` module,
    /// remembers its module & replayable call so it can be passed directly into
    /// another function on the same module (e.g. `mod.gripper(mod.adapter(), ...)`).
    pub datum_origin: Option<crate::datum_mod::DatumCallOrigin>,
    /// Optional module-level in-memory B-rep cache shared across calls on the same
    /// `.datum` module so unchanged parts reuse cached B-rep geometry.
    module_cache: Option<Arc<MemoryGeomCache>>,
    /// Lazily initialized cached lowered geometry session (`OcctBackend` + placed bodies
    /// + display mesh / face-origin / intermediate caches).
    session: Mutex<Option<SharedSession>>,
}

impl PyDesign {
    fn new_internal(
        shared: DesignShared,
        emitted_roots: Vec<ShapeId>,
        compile_diagnostics: Vec<Diagnostic>,
        re_eval: Option<Py<PyAny>>,
        datum_origin: Option<crate::datum_mod::DatumCallOrigin>,
    ) -> Self {
        let emitted_roots = if emitted_roots.is_empty() {
            vec![shared.root]
        } else {
            emitted_roots
        };
        PyDesign {
            shared: Arc::new(shared),
            emitted_roots,
            emits: Vec::new(),
            compile_diagnostics,
            re_eval,
            datum_origin,
            module_cache: None,
            session: Mutex::new(None),
        }
    }

    pub fn from_datum_call(
        name: String,
        design: Design,
        root: ShapeId,
        source_map: SourceMap,
        compile_diagnostics: Vec<Diagnostic>,
        datum_origin: Option<crate::datum_mod::DatumCallOrigin>,
        made_from: MadeFrom,
    ) -> Self {
        Self::new_internal(
            DesignShared {
                name,
                design,
                root,
                source_map,
                made_from,
            },
            vec![root],
            compile_diagnostics,
            None,
            datum_origin,
        )
    }

    pub fn with_emitted_roots(mut self, roots: Vec<ShapeId>) -> Self {
        if !roots.is_empty() {
            self.emitted_roots = roots;
        }
        self
    }

    pub(crate) fn with_emits(mut self, emits: Vec<EmittedDeliverable>) -> Self {
        self.emits = emits;
        self
    }

    pub fn with_module_cache(mut self, cache: Arc<MemoryGeomCache>) -> Self {
        self.module_cache = Some(cache);
        self
    }

    #[allow(dead_code)]
    pub(crate) fn shared_data(&self) -> Arc<DesignShared> {
        Arc::clone(&self.shared)
    }

    /// Return this design's cached [`SharedSession`], lowering the geometry once on first use.
    pub(crate) fn get_or_init_session(
        &self,
    ) -> Result<(Arc<DesignShared>, SharedSession), GeometryError> {
        self.require_built()?;
        let mut slot = self
            .session
            .lock()
            .map_err(|_| "design geometry session lock poisoned".to_string())?;
        if let Some(ref existing) = *slot {
            return Ok((Arc::clone(&self.shared), Arc::clone(existing)));
        }
        let built = LoweredSession::build_with_cache(&self.shared, self.module_cache.as_ref())?;
        let shared_session = Arc::new(Mutex::new(built));
        *slot = Some(Arc::clone(&shared_session));
        Ok((Arc::clone(&self.shared), shared_session))
    }

    /// The compiler's message as the error, where it rejected the source and so left no shape.
    fn require_built(&self) -> Result<(), GeometryError> {
        let built = self.shared.design.shapes.get(self.shared.root.0).is_some();
        let rejected = self
            .compile_diagnostics
            .iter()
            .any(|d| d.severity == Severity::Error);
        if built || !rejected {
            return Ok(());
        }
        Err(GeometryError::Rejected(render_all_mapped(
            &self.compile_diagnostics,
            &self.shared.source_map,
            Style::Plain,
        )))
    }

    fn emitted_deliverables(&self) -> Vec<EmittedDeliverable> {
        let roots: &[ShapeId] = if self.emitted_roots.is_empty() {
            std::slice::from_ref(&self.shared.root)
        } else {
            &self.emitted_roots
        };
        roots
            .iter()
            .map(|&sid| {
                let name = self
                    .shared
                    .design
                    .part_name(sid)
                    .map(str::to_string)
                    .unwrap_or_else(|| self.effective_name());
                EmittedDeliverable {
                    name,
                    shape: Some(sid),
                    part: None,
                    standard_part: None,
                    process: self.shared.design.manufacturing.default_process.clone(),
                    span: datum_core::span::Span::new(0, 0),
                }
            })
            .collect()
    }

    fn assembly_machine(&self) -> AssemblyMachine<'_> {
        AssemblyMachine::new(&self.shared, &self.emitted_deliverables())
    }

    pub fn is_assembly(&self) -> bool {
        self.shared.is_assembly()
    }

    /// The same design with another of its deliverables as the one that is looked at.
    fn at_root(&self, root: ShapeId) -> PyDesign {
        let shared = DesignShared {
            name: self.shared.name.clone(),
            design: self.shared.design.clone(),
            root,
            source_map: self.shared.source_map.clone(),
            made_from: self.shared.made_from.clone(),
        };
        let roots = self.emitted_roots.clone();
        let mut design = PyDesign::new_internal(shared, roots, Vec::new(), None, None);
        design.module_cache.clone_from(&self.module_cache);
        design
    }

    fn as_query_target(&self, py: Python<'_>) -> PyResult<crate::queries::QueryTarget> {
        let (shared, session) = py.detach(|| self.get_or_init_session())?;
        Ok(crate::queries::QueryTarget::Design { shared, session })
    }

    fn resolve_query_target(
        &self,
        py: Python<'_>,
        obj: &Bound<'_, PyAny>,
        what: &str,
    ) -> PyResult<crate::queries::QueryTarget> {
        if let Ok(name) = obj.extract::<String>() {
            let body = self.body(py, &name, true, true)?;
            return Ok(crate::queries::QueryTarget::Body(body));
        }
        crate::queries::extract_target(obj, what)
    }

    fn effective_name(&self) -> String {
        self.shared.effective_name()
    }

    /// Run `f` against this design's cached [`OcctBackend`] (initializing the session on
    /// first use). A rejected source is an error. If the deliverable session itself cannot be lowered (for example, a
    /// broken or disconnected assembly), falls back to a fresh backend so diagnostic checks
    /// can still report structured failures.
    pub(crate) fn with_design_backend<R>(
        &self,
        f: impl FnOnce(&DesignShared, &mut OcctBackend) -> R,
    ) -> Result<R, GeometryError> {
        match self.get_or_init_session() {
            Ok((shared, session)) => {
                let mut sess = lock_session(&session)?;
                Ok(f(&shared, &mut sess.backend))
            }
            Err(rejected @ GeometryError::Rejected(_)) => Err(rejected),
            Err(GeometryError::Failed(_)) => {
                let mut backend = OcctBackend::new();
                if let Some(ref cache) = self.module_cache {
                    backend.set_memory_cache(Some(Arc::clone(cache)));
                }
                Ok(f(&self.shared, &mut backend))
            }
        }
    }

    /// The files of [`Self::export_parts`], made from the part plan of `datum export` on a fresh
    /// kernel and behind its gate, as the command does; and what the gate found that `undecided` let
    /// through. `Err`: what the command says.
    fn write_parts(
        &self,
        dir: &Path,
        format: &str,
        options: StlOptions,
        undecided: &Undecided,
        proven: bool,
    ) -> Result<(BTreeMap<String, String>, String), String> {
        // With the files of the project.
        let mut map = self.shared.source_map.clone();
        let made_from = &self.shared.made_from;
        let (project, of_project) = made_from.project(&mut map).unzip();
        let render = |diags: &[Diagnostic]| render_all_mapped(diags, &map, Style::Plain);
        let emits = if self.emits.is_empty() {
            self.emitted_deliverables()
        } else {
            self.emits.clone()
        };
        let mut diags = self.compile_diagnostics.clone();
        let mut found = Vec::new();
        check_evaluated_design(
            &self.shared.design,
            &emits,
            made_from.program(),
            project.as_ref(),
            &mut found,
        );
        found.extend(of_project.unwrap_or_default());
        add_new(&mut diags, found);
        if diags.iter().any(|d| d.severity == Severity::Error) {
            return Err(render(&diags));
        }
        let (registered, said) = hear(|| names_gate(&diags, &map));
        registered.map_err(|_| said)?;
        let (design, emits) = machine_form(&self.shared.design, &emits);
        let plan = plan_parts(&design, &emits);
        if plan.parts.is_empty() {
            let (code, why) = NOTHING_TO_EXPORT;
            return Err(format!("[{code}] Error: {why}"));
        }
        let extensions: &[&str] = match format {
            "stl" => &["stl"],
            "step" => &["step"],
            _ => &["stl", "step"],
        };
        let mut written = BTreeMap::new();
        let mut targets = Vec::new();
        for part in &plan.parts {
            for &ext in extensions {
                let path = dir.join(format!("{}.{ext}", part.stem));
                let key = if format == "both" {
                    format!("{}.{ext}", part.stem)
                } else {
                    part.stem.clone()
                };
                written.insert(key, path.display().to_string());
                targets.push(path);
            }
        }
        let iso = iso_step_view(&design).map_err(|ds| render(&ds))?;
        let mut backend = OcctBackend::new();
        let built = build_parts(&design, iso.as_ref(), &plan, &mut backend)
            .map_err(|why| format!("{}{}", render(&why.diags), why.message))?;

        let inputs = self.shared.inputs();
        let roots: Vec<ShapeId> = emits.iter().filter_map(|e| e.shape).collect();
        let checks = Checks {
            proven: proven || datum_gate::report::proven(project.as_ref()),
            obligations: true,
            fem: false,
        };
        let (admitted, said) = hear(|| {
            let to = (dir, &targets[..], &inputs);
            admit(&design, &roots, &map, to, checks, undecided)
        });
        admitted.map_err(|why| format!("{said}{}{}", render(&why.diags), why.message))?;

        let step_design = iso.as_ref().map_or(&design, |view| &view.design);
        let failed = |why: String| format!("[E0510] Error: {why}");
        in_export_dir(
            dir,
            |e| cannot_make(dir, &e),
            || {
                let staging = Staging::new(dir, &inputs).map_err(failed)?;
                stage_parts(
                    &mut backend,
                    &design,
                    &built.lowered,
                    (format != "stl").then_some((step_design, &built.step_handles[..])),
                    (format != "step").then_some(options),
                    Folders {
                        staged: &staging.new_dir,
                        dir,
                    },
                    |_, _| Ok::<(), NotStaged>(()),
                    |_, (), _, _| Ok(()),
                )
                .map_err(|not| {
                    format!("{}[{}] Error: {}", render(&not.diags), not.code, not.why)
                })?;
                staging.commit(&targets).map_err(failed)?;
                Ok((written, said))
            },
        )
    }

    /// Every diagnostic of the static checks once, and how many obligations they leave open.
    fn check_diagnostics(&self) -> (Vec<Diagnostic>, usize) {
        let mut all_diags = self.compile_diagnostics.clone();
        let emits = self.emitted_deliverables();
        let mut phase_diags = Vec::new();
        let deferred_obligations = check_evaluated_design(
            &self.shared.design,
            &emits,
            &Program::default(),
            None,
            &mut phase_diags,
        );
        add_new(&mut all_diags, phase_diags);
        (all_diags, deferred_obligations)
    }

    fn evidence(&self, stage: datum_gate::evidence::Stage, roots: &[ShapeId]) -> (bool, String) {
        self.evidence_with(stage, roots, &[])
    }

    fn evidence_with(
        &self,
        stage: datum_gate::evidence::Stage,
        roots: &[ShapeId],
        measured: &[datum_core::basis::OpenPoint],
    ) -> (bool, String) {
        let mut map = self.shared.source_map.clone();
        let (project, errors) = self.shared.made_from.project(&mut map).unzip();
        let checks = Checks {
            proven: datum_gate::report::proven(project.as_ref()),
            obligations: true,
            fem: false,
        };
        if let Some(errors) = errors.filter(|all| all.iter().any(|d| d.severity == Severity::Error))
        {
            return (false, render_all_mapped(&errors, &map, Style::Plain));
        }
        let (code, said) = hear(|| {
            let code =
                datum_gate::evidence::assess(&self.shared.design, roots, &map, stage, checks);
            datum_gate::evidence::conclude(code, checks.proven, measured)
        });
        (code == std::process::ExitCode::SUCCESS, said)
    }

    fn before_write(&self, py: Python<'_>, proven: bool) -> PyResult<()> {
        let (ok, said) = py.detach(|| {
            let mut map = self.shared.source_map.clone();
            let (project, errors) = self.shared.made_from.project(&mut map).unzip();
            if let Some(errors) =
                errors.filter(|all| all.iter().any(|d| d.severity == Severity::Error))
            {
                return (false, render_all_mapped(&errors, &map, Style::Plain));
            }
            if !proven && !datum_gate::report::proven(project.as_ref()) {
                return self.evidence(datum_gate::evidence::Stage::Write, &self.emitted_roots);
            }
            let checks = Checks {
                proven: true,
                obligations: true,
                fem: false,
            };
            let (result, text) = hear(|| {
                names_gate(&self.compile_diagnostics, &map)?;
                datum_gate::gate::pre_write_gate(
                    &self.shared.design,
                    &self.emitted_roots,
                    &map,
                    checks,
                    &Undecided::default(),
                    None,
                )
            });
            (result.is_ok(), text)
        });
        if !ok {
            return Err(PyRuntimeError::new_err(format!(
                "{said}nothing was written"
            )));
        }
        if !said.is_empty() {
            let text = CString::new(said.replace('\0', ""))?;
            PyErr::warn(py, &py.get_type::<PyUserWarning>(), &text, 1)?;
        }
        Ok(())
    }

    fn check_inner(&self) -> PyCheckReport {
        let (all_diags, deferred_obligations) = self.check_diagnostics();
        self.check_report(&all_diags, deferred_obligations)
    }

    fn check_report(&self, all_diags: &[Diagnostic], deferred_obligations: usize) -> PyCheckReport {
        let accepted = !all_diags.iter().any(|d| d.severity == Severity::Error);
        let rendered = render_all_mapped(all_diags, &self.shared.source_map, Style::Plain);
        let diagnostics = all_diags
            .iter()
            .map(|d| PyDiagnostic::from_core(d, &self.shared.source_map))
            .collect();

        PyCheckReport {
            accepted,
            deferred_obligations,
            diagnostics,
            rendered,
        }
    }

    fn measure_session(
        shared: &DesignShared,
        sess: &mut LoweredSession,
        include_hardware: bool,
    ) -> Result<PyMeasurements, String> {
        let selected: Vec<(Handle, Option<f64>)> = sess
            .selected_bodies(include_hardware, false)
            .into_iter()
            .map(|b| (b.handle, b.density_kg_m3))
            .collect();
        if selected.is_empty() {
            return Err("design has no bodies to measure".to_string());
        }
        if selected.len() == 1 {
            return sess.measure_handle(selected[0].0, selected[0].1);
        }
        let compound = sess.compound_handle(include_hardware, false)?;
        let mut meas = sess.measure_handle(compound, None)?;
        if selected.iter().all(|(_, d)| d.is_some()) {
            let mut total_mass_g = 0.0;
            let mut all_ok = true;
            for &(h, dens) in &selected {
                if let (Ok(vol), Some(d)) = (sess.backend.volume(h), dens) {
                    total_mass_g += vol * d * 1e-6;
                } else {
                    all_ok = false;
                    break;
                }
            }
            if all_ok {
                meas.mass_g = Some(total_mass_g);
            }
        }
        if meas.mass_g.is_none() {
            let resolver = shared.design.manufacturing_resolver();
            meas.mass_g = resolver
                .part(shared.root)
                .material
                .map(|mat: &Material| meas.volume_mm3 * mat.density_g_per_mm3());
        }
        Ok(meas)
    }

    fn requirements(&self, backend: &mut OcctBackend) -> discharge::DischargeReport {
        discharge::discharge_with_check_view(
            &self.shared.design,
            backend,
            &discharge::DischargeOptions::on_emitted(self.emitted_roots.clone()),
        )
    }

    fn check_assembly_with_backend(
        &self,
        backend: &mut OcctBackend,
        measured: &discharge::DischargeReport,
    ) -> (PyAssemblyReport, Said) {
        let (mut combined, mut said) = self.one_assembly(backend, measured);
        let mut seen = std::collections::BTreeSet::from([self.shared.root]);
        for &root in &self.emitted_roots {
            if !seen.insert(root) || !self.shared.design.manufacturing.assemblies.contains(&root) {
                continue;
            }
            let other = self.at_root(root);
            let (r, lines) = other.one_assembly(
                &mut OcctBackend::new(),
                &discharge::DischargeReport::default(),
            );
            add_new(&mut said.diagnostics, lines.diagnostics);
            said.lines.extend(lines.lines);
            combined.include(r);
        }
        let (holds, points) = self.evidence_with(
            datum_gate::evidence::Stage::Assembly,
            &self.emitted_roots,
            &datum_gate::requirements::open_points(measured),
        );
        combined.passed &= holds;
        if let Some(retention) = &mut combined.retention_report {
            retention.passed &= holds;
            if !points.is_empty() {
                retention.rendered.push('\n');
                retention.rendered.push_str(&points);
            }
        }
        if !holds {
            combined.failures.push(points.trim_end().to_string());
        }
        said.lines.extend(points.lines().map(String::from));
        combined.rendered = said.rendered(&self.shared.source_map);
        combined.diagnostics = said
            .diagnostics
            .iter()
            .map(|d| PyDiagnostic::from_core(d, &self.shared.source_map))
            .collect();
        (combined, said)
    }

    fn one_assembly(
        &self,
        backend: &mut OcctBackend,
        oblig_report: &discharge::DischargeReport,
    ) -> (PyAssemblyReport, Said) {
        let (checked, deferred_obligations) = self.check_diagnostics();
        let check = self.check_report(&checked, deferred_obligations);
        let AssemblyMachine {
            scoped,
            root,
            graph,
            names,
            ..
        } = self.assembly_machine();
        let nm = |idx: usize| -> String {
            names
                .get(idx)
                .cloned()
                .unwrap_or_else(|| format!("part-{idx}"))
        };

        if !check.accepted {
            let failures = check
                .errors()
                .into_iter()
                .map(|e| format!("{}:{}: {}", e.file, e.line, e.message))
                .collect();
            let report = PyAssemblyReport {
                passed: false,
                member_names: names,
                disconnected: Vec::new(),
                loose_parts: Vec::new(),
                held_by: Vec::new(),
                collisions_passed: 0,
                collisions_failed: 0,
                collisions_indeterminate: 0,
                collision_details: Vec::new(),
                insertion_ordered: false,
                insertion_order: Vec::new(),
                insertion_detail: "skipped due to check errors".to_string(),
                accessibility_reachable: 0,
                accessibility_obstructed: 0,
                accessibility_indeterminate: 0,
                accessibility_details: Vec::new(),
                motion_status: "SKIPPED".to_string(),
                motion_sweeps: 0,
                motion_details: Vec::new(),
                gaps: Vec::new(),
                obligations: Vec::new(),
                failures,
                diagnostics: check.diagnostics,
                rendered: check.rendered,
                collisions_report: None,
                retention_report: None,
                insertion_report: None,
                accessibility_report: None,
                motion_report: None,
                records: None,
            };
            let said = Said {
                diagnostics: checked,
                lines: Vec::new(),
            };
            return (report, said);
        }

        let solved = assembly::solve(&scoped, &graph);
        let mut all_diags = Vec::new();
        let mut failures = Vec::new();
        let mut report_lines = Vec::new();

        // Keep non-error check diagnostics (warnings like W0770, W0370).
        let emits = self.emitted_deliverables();
        let _ = check_evaluated_design(
            &self.shared.design,
            &emits,
            &Program::default(),
            None,
            &mut all_diags,
        );

        let disconnected: Vec<String> = solved.disconnected.iter().map(|&i| nm(i)).collect();
        for (idx, part_name) in solved.disconnected.iter().zip(disconnected.iter()) {
            let span = graph
                .parts
                .get(*idx)
                .and_then(|p| scoped.shapes.get(p.shape.0))
                .map(|s| s.span)
                .unwrap_or_else(|| datum_core::span::Span::new(0, 0));
            let msg = format!("part `{part_name}` is disconnected from the assembly");
            failures.push(msg.clone());
            report_lines.push(format!("FAIL: {msg}"));
            all_diags.push(Diagnostic::error(msg, span));
        }

        // 1. Retention & loose parts
        let (retention_report, loose, ret) =
            run_retention(&self.shared, &scoped, &graph, &solved, &names, backend);
        all_diags.extend(retention::retention_diagnostics(&scoped, &ret));

        let mut held_by = Vec::new();
        for claim in &ret.results {
            let part = nm(claim.member);
            let line = match claim.holder {
                Some(h) => format!("`{part}` held by `{}` — {}", nm(h), claim.detail),
                None => format!("`{part}` [{}] — {}", claim.status.tag(), claim.detail),
            };
            let line = if claim.basis == datum_core::basis::Basis::Proven {
                line
            } else {
                format!("{}: {line}", claim.basis.tag())
            };
            report_lines.push(format!("retention: {line}"));
            held_by.push(line);
        }

        let mut loose_parts = Vec::new();
        for l in &loose.loose {
            let part = nm(l.member);
            let detail = l.detail.as_deref().unwrap_or("under-constrained");
            let msg = format!("loose part `{part}`: {detail}");
            loose_parts.push(format!("{part}: {detail}"));
            failures.push(msg.clone());
            report_lines.push(format!("FAIL: {msg}"));
            let span = graph
                .parts
                .get(l.member)
                .and_then(|p| scoped.shapes.get(p.shape.0))
                .map(|s| s.span)
                .unwrap_or_else(|| datum_core::span::Span::new(0, 0));
            all_diags.push(Diagnostic::error(msg, span));
        }

        // 2. Pairwise collision detection (members + hardware + springs)
        let (collisions_report, collisions) =
            run_collisions(&self.shared, &scoped, &graph, &names, backend, false);
        all_diags.extend(collisions.warnings.clone());
        all_diags.extend(collisions.springs.diagnostics.clone());
        let mut collision_details = Vec::new();
        for p in &collisions.pairs {
            if p.status != Status::Pass {
                let msg = format!(
                    "collision {}: `{}` and `{}` — {}",
                    p.status.tag(),
                    nm(p.a),
                    nm(p.b),
                    p.detail
                );
                collision_details.push(msg.clone());
                failures.push(msg.clone());
                report_lines.push(msg.clone());
                let span = graph
                    .parts
                    .get(p.b)
                    .and_then(|m| scoped.shapes.get(m.shape.0))
                    .map(|s| s.span)
                    .unwrap_or_else(|| datum_core::span::Span::new(0, 0));
                if p.status == Status::Fail {
                    all_diags.push(Diagnostic::error(msg, span));
                } else {
                    all_diags.push(Diagnostic::warning(msg, span));
                }
            }
        }
        for hw in collisions.nuts.iter().chain(&collisions.washers) {
            if hw.status != Status::Pass {
                let msg = format!(
                    "hardware collision {}: connector #{} against `{}` — {}",
                    hw.status.tag(),
                    hw.connector,
                    nm(hw.member),
                    hw.detail
                );
                collision_details.push(msg.clone());
                failures.push(msg.clone());
                report_lines.push(msg.clone());
                let span = scoped
                    .connectors
                    .get(hw.connector)
                    .map(|c| c.span)
                    .unwrap_or_else(|| datum_core::span::Span::new(0, 0));
                all_diags.push(Diagnostic::error(msg, span));
            }
        }
        for bh in &collisions.bolt_hardware {
            if bh.status != Status::Pass {
                let msg = format!(
                    "bolt hardware collision {}: connector #{} vs #{} — {}",
                    bh.status.tag(),
                    bh.washer_connector,
                    bh.other_connector,
                    bh.detail
                );
                collision_details.push(msg.clone());
                failures.push(msg.clone());
                report_lines.push(msg.clone());
                let span = scoped
                    .connectors
                    .get(bh.washer_connector)
                    .map(|c| c.span)
                    .unwrap_or_else(|| datum_core::span::Span::new(0, 0));
                all_diags.push(Diagnostic::error(msg, span));
            }
        }

        // 3. Insertion order & 4. Fastener accessibility judged IN MOUNTING ORDER
        let support = ret.support(&scoped, &graph);
        let (insertion_report, order) = run_insertion(
            &self.shared,
            &scoped,
            &graph,
            &solved,
            &names,
            backend,
            support.overall(),
        );
        let (accessibility_report, access, covered) = run_accessibility(
            &self.shared,
            &scoped,
            &graph,
            &solved,
            &names,
            backend,
            Some(&order),
            true,
        );
        all_diags.extend(covered);
        all_diags.extend(order.grip_warnings(&scoped, &graph));
        all_diags.extend(order.chain_diagnostics.clone());

        let insertion_order: Vec<String> = order.order.iter().map(|&i| nm(i)).collect();
        let insertion_detail = order.detail.clone();
        if !order.is_ordered() {
            let msg = format!(
                "insertion order {}: {}",
                order.outcome.label(),
                order.detail
            );
            failures.push(msg.clone());
            report_lines.push(msg.clone());
            let span = order
                .blocked
                .first()
                .and_then(|&i| graph.parts.get(i))
                .and_then(|p| scoped.shapes.get(p.shape.0))
                .map(|s| s.span)
                .unwrap_or_else(|| datum_core::span::Span::new(0, 0));
            all_diags.push(Diagnostic::error(msg, span));
        } else {
            report_lines.push(crate::checks::insertion_line(
                &insertion_order,
                support.overall(),
            ));
        }

        let mut accessibility_details = Vec::new();
        for f in &access.fasteners {
            let line = format!(
                "screw access {}: connector #{} — {}",
                f.status.tag(),
                f.connector,
                f.detail
            );
            accessibility_details.push(line.clone());
            report_lines.push(line.clone());
            if f.status != Status::Pass {
                failures.push(line.clone());
                let span = scoped
                    .connectors
                    .get(f.connector)
                    .map(|c| c.span)
                    .unwrap_or_else(|| datum_core::span::Span::new(0, 0));
                if f.status == Status::Fail {
                    all_diags.push(Diagnostic::error(line, span));
                } else {
                    all_diags.push(Diagnostic::warning(line, span));
                }
            }
        }

        // 5. Full-range mechanism motion sweep
        let (motion_report, motion) =
            run_motion(&self.shared, &scoped, &graph, &names, backend, 0, &support);
        let motion_status = motion.status().tag().to_string();
        let motion_ok = motion.status() == Status::Pass;
        let mut motion_details = Vec::new();
        let mut gaps = Vec::new();

        if let Some(err) = &motion.error {
            let msg = format!("motion INDETERMINATE: {err}");
            motion_details.push(msg.clone());
            failures.push(msg.clone());
            report_lines.push(msg.clone());
            all_diags.push(Diagnostic::warning(msg, datum_core::span::Span::new(0, 0)));
        }
        for (line, found) in gear_findings(&scoped, &names, &motion) {
            motion_details.push(line.clone());
            report_lines.push(line.clone());
            if let Some(found) = found {
                failures.push(line);
                all_diags.push(found);
            }
        }
        for s in &motion.sweeps {
            let spec = &scoped.mech_joints[s.joint];
            let shown = Shown::of(&scoped, s.driver().slot(&scoped));
            let basis = support.motion(&scoped, &graph, s);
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
            let header = format!(
                "motion [{}] of {} #{} from {} to {} ({} samples): {} pair(s) certified clear, {} clear at every sample",
                crate::checks::verdict(s.status(),basis),
                spec.kind.form(),
                s.driver().number(&scoped),
                shown.text(s.lo),
                shown.text(s.hi),
                s.samples,
                certified,
                sampled
            );
            motion_details.push(header.clone());
            report_lines.push(header);

            for p in &s.pairs {
                if p.status != Status::Pass {
                    let msg = format!(
                        "motion {}: `{}` and `{}` on {} #{} — {}",
                        p.status.tag(),
                        nm(p.a),
                        nm(p.b),
                        spec.kind.form(),
                        s.driver().number(&scoped),
                        p.detail
                    );
                    motion_details.push(msg.clone());
                    failures.push(msg.clone());
                    report_lines.push(format!("  {msg}"));
                    if p.status == Status::Fail {
                        all_diags.push(Diagnostic::error(msg, spec.span));
                    } else {
                        all_diags.push(Diagnostic::warning(msg, spec.span));
                    }
                }
            }
            for &(j_idx, drive_v, coord_v) in &s.out_of_range {
                let jspec = &scoped.mech_joints[scoped.motion_ref(j_idx).joint];
                let msg = format!(
                    "motion FAIL: {} #{} reaches {} (out of range) at driver {}",
                    jspec.kind.form(),
                    scoped.motion_ref(j_idx).number(&scoped),
                    Shown::of(&scoped, j_idx).text(coord_v),
                    shown.text(drive_v)
                );
                motion_details.push(msg.clone());
                failures.push(msg.clone());
                report_lines.push(format!("  {msg}"));
                all_diags.push(Diagnostic::error(msg, jspec.span));
            }
            for &drive_v in &s.unsolved {
                let msg = format!(
                    "motion FAIL: loop does not close at {} #{} = {}",
                    spec.kind.form(),
                    s.driver().number(&scoped),
                    shown.text(drive_v)
                );
                motion_details.push(msg.clone());
                failures.push(msg.clone());
                report_lines.push(format!("  {msg}"));
                all_diags.push(Diagnostic::error(msg, spec.span));
            }
            for (drive_v, why) in &s.unsettled {
                let msg = format!(
                    "motion FAIL: unsettled at {} #{} = {}: {why}",
                    spec.kind.form(),
                    s.driver().number(&scoped),
                    shown.text(*drive_v)
                );
                motion_details.push(msg.clone());
                failures.push(msg.clone());
                report_lines.push(format!("  {msg}"));
                all_diags.push(Diagnostic::error(msg, spec.span));
            }
            for g in &s.gaps {
                let gap_line = match g.nearest {
                    Nearest::Seen { gap, at, least } => format!(
                        "gap: `{}` / `{}` nearest {:.3}mm at {} (bound >= {:.3}mm)",
                        nm(g.a),
                        nm(g.b),
                        gap,
                        shown.text(at),
                        least
                    ),
                    Nearest::Beyond { least } => format!(
                        "gap: `{}` / `{}` >= {:.3}mm over full travel",
                        nm(g.a),
                        nm(g.b),
                        least
                    ),
                    Nearest::Unmeasured { least } => format!(
                        "gap: `{}` / `{}` >= {:.3}mm (unmeasured)",
                        nm(g.a),
                        nm(g.b),
                        least
                    ),
                };
                report_lines.push(gap_line.clone());
                gaps.push(gap_line);
            }
            all_diags.extend(s.spring_diagnostics.clone());
        }
        all_diags.extend(motion.spring_diagnostics.clone());
        all_diags.extend(motion.statics.diagnostics.clone());

        // 6. Discharge all obligations (just like `datum assembly`).
        all_diags.extend(oblig_report.warnings.clone());
        let mut obligations = Vec::with_capacity(oblig_report.results.len());
        for r in &oblig_report.results {
            let basis = datum_gate::requirements::requirement_basis(&self.shared.design, r);
            let outcome = PyObligationOutcome::from_result(&self.shared, r, basis);
            let line_msg = format!(
                "obligation {}: {} — {} ({}:{})",
                crate::checks::verdict(r.status, basis),
                r.description,
                r.detail,
                outcome.file,
                outcome.line
            );
            report_lines.push(line_msg.clone());
            if r.status != Status::Pass {
                failures.push(line_msg.clone());
                let diag = if r.status == Status::Fail {
                    Diagnostic::error(
                        format!("{}: {} — {}", r.status.tag(), r.description, r.detail),
                        r.span,
                    )
                } else {
                    Diagnostic::warning(
                        format!("{}: {} — {}", r.status.tag(), r.description, r.detail),
                        r.span,
                    )
                };
                all_diags.push(diag);
            }
            obligations.push(outcome);
        }

        let passed = disconnected.is_empty()
            && !loose.has_loose()
            && !collisions.has_collision()
            && collisions.indeterminate() == 0
            && order.is_ordered()
            && !access.has_obstruction()
            && access.indeterminate() == 0
            && motion_ok
            && oblig_report.is_all_pass()
            && !all_diags.iter().any(|d| d.severity == Severity::Error);

        let said = Said {
            diagnostics: all_diags,
            lines: report_lines,
        };
        let rendered = said.rendered(&self.shared.source_map);
        let diagnostics = said
            .diagnostics
            .iter()
            .map(|d| PyDiagnostic::from_core(d, &self.shared.source_map))
            .collect();

        let report = PyAssemblyReport {
            passed,
            member_names: names,
            disconnected,
            loose_parts,
            held_by,
            collisions_passed: collisions.passed(),
            collisions_failed: collisions.failed(),
            collisions_indeterminate: collisions.indeterminate(),
            collision_details,
            insertion_ordered: order.is_ordered(),
            insertion_order,
            insertion_detail,
            accessibility_reachable: access.reachable(),
            accessibility_obstructed: access.obstructed(),
            accessibility_indeterminate: access.indeterminate(),
            accessibility_details,
            motion_status,
            motion_sweeps: motion.sweeps.len(),
            motion_details,
            gaps,
            obligations,
            failures,
            diagnostics,
            rendered,
            collisions_report: Some(collisions_report),
            retention_report: Some(retention_report),
            insertion_report: Some(insertion_report),
            accessibility_report: Some(accessibility_report),
            motion_report: Some(motion_report),
            records: Some(Arc::new(AssemblyRecords::new(
                scoped, root, &graph, &solved, &motion, &ret,
            ))),
        };
        (report, said)
    }

    fn verify_inner(&self) -> PyVerifyReport {
        let check = self.check_inner();
        if !check.accepted {
            let failures = check
                .errors()
                .into_iter()
                .map(|e| format!("{}:{}: {}", e.file, e.line, e.message))
                .collect();
            return PyVerifyReport {
                passed: false,
                obligations: Vec::new(),
                measurements: None,
                assembly: None,
                failures,
                diagnostics: check.diagnostics,
                rendered: check.rendered,
            };
        }

        let (shared, session) = match self.get_or_init_session().map_err(|e| e.to_string()) {
            Ok(pair) => pair,
            Err(err_msg) => {
                let diag = PyDiagnostic {
                    severity: "error".to_string(),
                    code: None,
                    message: err_msg.clone(),
                    file: String::new(),
                    line: 0,
                    column: 0,
                    source_line: String::new(),
                    labels: Vec::new(),
                };
                return PyVerifyReport {
                    passed: false,
                    obligations: Vec::new(),
                    measurements: None,
                    assembly: None,
                    failures: vec![err_msg.clone()],
                    diagnostics: vec![diag],
                    rendered: err_msg,
                };
            }
        };

        let mut sess = match lock_session(&session) {
            Ok(guard) => guard,
            Err(err_msg) => {
                return PyVerifyReport {
                    passed: false,
                    obligations: Vec::new(),
                    measurements: None,
                    assembly: None,
                    failures: vec![err_msg.clone()],
                    diagnostics: Vec::new(),
                    rendered: err_msg,
                };
            }
        };

        let measurements = Self::measure_session(&shared, &mut sess, false).ok();

        let report = self.requirements(&mut sess.backend);

        let mut all_diags = self.compile_diagnostics.clone();
        all_diags.extend(report.warnings.clone());

        let mut failures = Vec::new();
        let mut obligations = Vec::with_capacity(report.results.len());
        for r in &report.results {
            let basis = datum_gate::requirements::requirement_basis(&shared.design, r);
            let outcome = PyObligationOutcome::from_result(&shared, r, basis);
            if r.status != Status::Pass {
                failures.push(format!(
                    "obligation {}: {} — {} ({}:{})",
                    r.status.tag(),
                    r.description,
                    r.detail,
                    outcome.file,
                    outcome.line
                ));
                let msg = format!("{}: {} — {}", r.status.tag(), r.description, r.detail);
                let diag = if r.status == Status::Fail {
                    Diagnostic::error(msg, r.span)
                } else {
                    Diagnostic::warning(msg, r.span)
                };
                all_diags.push(diag);
            }
            obligations.push(outcome);
        }

        // For an assembly, also verify collisions, loose parts, mounting order, tool access,
        // and motion sweeps on the same cached backend.
        let mut report_lines = Vec::new();
        let has_assembly = self.is_assembly()
            || self
                .emitted_roots
                .iter()
                .any(|root| shared.design.manufacturing.assemblies.contains(root));
        let assembly_report = if has_assembly {
            let (asm, said) = self.check_assembly_with_backend(&mut sess.backend, &report);
            // It looks at the obligations and at much of what the compiler did, too.
            add_new(&mut all_diags, said.diagnostics);
            report_lines = said.lines;
            if !asm.passed {
                for f in &asm.failures {
                    if !failures.contains(f) {
                        failures.push(f.clone());
                    }
                }
            }
            Some(asm)
        } else {
            None
        };

        // The other deliverables of a source with several `emit`s.
        let mut others_passed = true;
        for &root in self.emitted_roots.iter().filter(|&&r| r != shared.root) {
            let other = self.at_root(root);
            let mut found = Vec::new();
            if shared.design.manufacturing.assemblies.contains(&root) {
                continue;
            }
            if let Err(why) = other.get_or_init_session() {
                others_passed = false;
                found.push(why.to_string());
            }
            for f in found {
                if !failures.contains(&f) {
                    failures.push(f);
                }
            }
        }

        // What `datum verify` asks of every design: plates that a laser can cut, joints that are proven.
        let (roots, map) = (&self.emitted_roots[..], &shared.source_map);
        let (plates, said) = hear(|| laser::verify(&shared.design, roots, map));
        if plates.is_err() {
            let said = said.trim_end().to_string();
            report_lines.push(said.clone());
            failures.push(said);
        }
        let ((joints, orders), _) = hear(|| gate_verdict(&shared.design, roots));
        let (order_status, order_diags) = insertion_verdict(&joints, &orders);
        let joint_status = joint::worst(joints.status(), order_status);
        let mut found = joints.kernel_diagnostics();
        found.extend(order_diags);
        if joint_status != Status::Pass {
            let mut why = joints.unjoined_lines();
            why.extend(found.iter().map(|d| d.message.clone()));
            let line = format!("joint proofs {}: {}", joint_status.tag(), why.join("; "));
            report_lines.push(line.clone());
            failures.push(line);
        }
        add_new(&mut all_diags, found);

        let passed = report.is_all_pass()
            && assembly_report.as_ref().is_none_or(|a| a.passed)
            && others_passed
            && plates.is_ok()
            && joint_status == Status::Pass;

        let diagnostics = all_diags
            .iter()
            .map(|d| PyDiagnostic::from_core(d, &shared.source_map))
            .collect();
        let said = Said {
            diagnostics: all_diags,
            lines: report_lines,
        };
        let rendered = said.rendered(&shared.source_map);

        PyVerifyReport {
            passed,
            obligations,
            measurements,
            assembly: assembly_report,
            failures,
            diagnostics,
            rendered,
        }
    }

    /// Build a [`DependencyReport`] by running perturbation checks when `re_eval` is
    /// present, or coverage-only checks otherwise.
    fn build_dependency_report(&self, py: Python<'_>) -> PyResult<DependencyReport> {
        self.require_built()?;
        let Some(rec) = self.shared.design.param.as_ref() else {
            return Err(PyRuntimeError::new_err(
                "design has no parametric record (was not built with parameter tracking)",
            ));
        };

        let cov = coverage(&self.shared.design);
        let base_nums = ir_numbers(&self.shared.design);
        let base_skel = skeleton(&self.shared.design);
        let binding_map = rec.binding_map();

        let mut tracked_count = 0usize;
        let mut const_count = 0usize;
        let mut untracked_count = 0usize;
        let mut counts = Vec::new();

        for (slot, _) in &base_nums {
            match binding_map.get(slot).map(|b| b.sym) {
                Some(Sym::Tracked(id)) => {
                    tracked_count += 1;
                    if slot.is_count() {
                        counts.push(CountSlot {
                            slot: slot.clone(),
                            expr: rec.arena.display(id),
                            reads: rec.arena.reads(id).into_iter().collect(),
                        });
                    }
                }
                Some(Sym::Const | Sym::Written(_)) => const_count += 1,
                _ => untracked_count += 1,
            }
        }

        let mut params_report = Vec::new();
        let mut structural: BTreeMap<String, BTreeSet<StructuralReason>> = BTreeMap::new();
        let mut frozen_map: BTreeMap<Slot, (Quantity, bool, Vec<String>, datum_core::span::Span)> =
            BTreeMap::new();
        let mut mismatches = Vec::new();

        for decl in &rec.params {
            if decl.structural {
                structural
                    .entry(decl.name.clone())
                    .or_default()
                    .insert(StructuralReason::Recorded);
            }
        }

        // If we have a Python re-evaluator callback, run real perturbation checks!
        if let Some(re_eval) = &self.re_eval {
            let base_point = rec.point();
            for decl in &rec.params {
                if !matches!(decl.kind, ParamKind::Free { .. }) {
                    continue;
                }
                let steps: Vec<f64> = if decl.dim == datum_core::units::Dimension::Count
                    && decl.value.value.fract() == 0.0
                {
                    vec![1.0, -1.0]
                } else {
                    let s = 1e-3 * decl.value.value.abs().max(1.0);
                    vec![s, -s, s / 32.0, -s / 32.0, s / 1024.0, -s / 1024.0]
                };

                let mut chosen_step: Option<f64> = None;
                let mut rejected = 0usize;
                let mut fail_reasons = BTreeSet::new();

                for step in steps {
                    let moved_val = Quantity::new(decl.value.value + step, decl.value.dim);
                    let mut moved_point = base_point.clone();
                    moved_point.insert(decl.name.clone(), moved_val);

                    // 1. Check recorded guards symbolically first.
                    let mut guard_eval = ExprEval::new(&rec.arena, &moved_point);
                    let guard_flipped = rec.guards.iter().any(|g| {
                        g.cond
                            .is_some_and(|c| c.evaluate(&mut guard_eval).ok() != Some(g.outcome))
                    });
                    if guard_flipped {
                        rejected += 1;
                        fail_reasons.insert(StructuralReason::GuardFlip);
                        continue;
                    }

                    // 2. Re-invoke the Python function with moved parameter.
                    let overrides = pyo3::types::PyDict::new(py);
                    for (k, v) in &moved_point {
                        overrides.set_item(k, PyQuantity::constant(*v))?;
                    }
                    let moved_obj = match re_eval.bind(py).call1((overrides,)) {
                        Ok(o) => o,
                        Err(_) => {
                            rejected += 1;
                            fail_reasons.insert(StructuralReason::EvaluationFailed);
                            continue;
                        }
                    };
                    let moved_design_ref: PyRef<'_, PyDesign> = match moved_obj.extract() {
                        Ok(r) => r,
                        Err(_) => {
                            rejected += 1;
                            fail_reasons.insert(StructuralReason::EvaluationFailed);
                            continue;
                        }
                    };

                    // 3. Check IR skeleton matches.
                    if skeleton(&moved_design_ref.shared.design) != base_skel {
                        rejected += 1;
                        fail_reasons.insert(StructuralReason::StructureChanged);
                        continue;
                    }

                    // 4. Compare every IR slot against its symbolic prediction!
                    let moved_nums: BTreeMap<Slot, Quantity> =
                        ir_numbers(&moved_design_ref.shared.design)
                            .into_iter()
                            .collect();
                    let mut eval = ExprEval::new(&rec.arena, &moved_point);

                    for (slot, base_q) in &base_nums {
                        let Some(&actual) = moved_nums.get(slot) else {
                            continue;
                        };
                        let binding = binding_map.get(slot);
                        let span = binding
                            .map(|b| b.span)
                            .unwrap_or_else(|| datum_core::span::Span::new(0, 0));
                        match binding.map(|b| b.sym) {
                            Some(Sym::Tracked(id)) => {
                                let pred = eval.value(id);
                                let ok = pred.as_ref().is_ok_and(|p| approx_eq_slot(*p, actual));
                                if !ok {
                                    mismatches.push(Mismatch {
                                        slot: slot.clone(),
                                        param: decl.name.clone(),
                                        expr: rec.arena.display(id),
                                        predicted: pred.map_err(|e| e.to_string()),
                                        actual,
                                        span,
                                    });
                                }
                            }
                            Some(Sym::Const | Sym::Written(_)) => {
                                if !approx_eq_slot(*base_q, actual) {
                                    let entry = frozen_map.entry(slot.clone()).or_insert((
                                        *base_q,
                                        true,
                                        Vec::new(),
                                        span,
                                    ));
                                    if !entry.2.contains(&decl.name) {
                                        entry.2.push(decl.name.clone());
                                    }
                                }
                            }
                            _ => {
                                if !approx_eq_slot(*base_q, actual) {
                                    let entry = frozen_map.entry(slot.clone()).or_insert((
                                        *base_q,
                                        false,
                                        Vec::new(),
                                        span,
                                    ));
                                    if !entry.2.contains(&decl.name) {
                                        entry.2.push(decl.name.clone());
                                    }
                                }
                            }
                        }
                    }

                    chosen_step = Some(step);
                    break;
                }

                if chosen_step.is_none() && !fail_reasons.is_empty() {
                    structural
                        .entry(decl.name.clone())
                        .or_default()
                        .extend(fail_reasons);
                }

                params_report.push(ParamCheck {
                    name: decl.name.clone(),
                    step: chosen_step,
                    rejected_steps: rejected,
                });
            }
        }

        let structural_vec: Vec<StructuralParam> = structural
            .into_iter()
            .map(|(name, reasons)| StructuralParam {
                name,
                reasons: reasons.into_iter().collect(),
            })
            .collect();

        let frozen: Vec<Frozen> = frozen_map
            .into_iter()
            .map(|(slot, (value, constant, depends_on, span))| Frozen {
                slot,
                value,
                constant,
                text_width: false,
                depends_on,
                span,
            })
            .collect();

        let mut diagnostics = Vec::new();
        for m in &mismatches {
            diagnostics.push(
                Diagnostic::error(
                    format!(
                        "symbolic expression `{}` for {} predicted {:?}, got {}",
                        m.expr,
                        m.slot.describe(&self.shared.design),
                        m.predicted,
                        format_quantity(&m.actual)
                    ),
                    m.span,
                )
                .with_code("E0902"),
            );
        }
        if !cov.is_complete() {
            diagnostics.push(
                Diagnostic::error(
                    format!(
                        "incomplete slot coverage: {} unbound, {} duplicate, {} stray",
                        cov.unbound.len(),
                        cov.duplicate.len(),
                        cov.stray.len()
                    ),
                    datum_core::span::Span::new(0, 0),
                )
                .with_code("E0903"),
            );
        }

        Ok(DependencyReport {
            function: Some(rec.function.clone()),
            slots: base_nums.len(),
            tracked: tracked_count,
            constant: const_count,
            untracked: untracked_count,
            params: params_report,
            structural: structural_vec,
            frozen,
            mismatches,
            counts,
            texts: Vec::new(),
            measured: Vec::new(),
            coverage: cov,
            diagnostics,
        })
    }
}

#[pymethods]
impl PyDesign {
    #[getter]
    pub fn name(&self) -> String {
        self.effective_name()
    }

    #[getter]
    pub fn shape_count(&self) -> usize {
        self.shared.design.shapes.len()
    }

    /// Whether the parametric slot record covers 100% of IR numbers.
    #[getter]
    pub fn slot_coverage_complete(&self) -> bool {
        coverage(&self.shared.design).is_complete()
    }

    /// Every tracked parameter of this design.
    #[getter]
    pub fn parameters(&self) -> Vec<PyParamInfo> {
        let Some(rec) = self.shared.design.param.as_ref() else {
            return Vec::new();
        };
        rec.params
            .iter()
            .map(|p| {
                let (is_free, expr) = match p.kind {
                    ParamKind::Free { leaf } => (true, Some(rec.arena.display(leaf))),
                    ParamKind::Derived {
                        expr: Sym::Tracked(id),
                    } => (false, Some(rec.arena.display(id))),
                    ParamKind::Derived { .. } => (false, None),
                };
                let origin = match &p.origin {
                    ParamOrigin::Default => "default",
                    ParamOrigin::Pinned => "pinned",
                    ParamOrigin::Emitted { .. } => "emitted",
                    ParamOrigin::Derived => "derived",
                }
                .to_string();
                let (file, line) = match p.declared_at {
                    Some(sp) => {
                        let (f, l, _, _) = resolve_span(&self.shared.source_map, sp);
                        (Some(f), Some(l))
                    }
                    None => (None, None),
                };
                PyParamInfo {
                    name: p.name.clone(),
                    dimension: p.dim.type_name().into_owned(),
                    value: PyQuantity::constant(p.value),
                    default: p.default.map(PyQuantity::constant),
                    is_free,
                    expr,
                    structural: p.structural,
                    origin,
                    description: p.description.clone(),
                    file,
                    line,
                }
            })
            .collect()
    }

    /// Every IR numeric slot with its symbolic expression and source location.
    #[getter]
    pub fn bindings(&self) -> Vec<PySlotBinding> {
        let Some(rec) = self.shared.design.param.as_ref() else {
            return Vec::new();
        };
        let values: BTreeMap<Slot, Quantity> =
            ir_numbers(&self.shared.design).into_iter().collect();
        rec.bindings
            .iter()
            .map(|b| {
                let (tracking, expr, reads) = match b.sym {
                    Sym::Tracked(id) => (
                        "tracked".to_string(),
                        Some(rec.arena.display(id)),
                        rec.arena.reads(id).into_iter().collect(),
                    ),
                    Sym::WithLetters(id) => (
                        "with_letters".to_string(),
                        Some(rec.arena.display(id)),
                        rec.arena.reads(id).into_iter().collect(),
                    ),
                    Sym::Const | Sym::Written(_) => ("const".to_string(), None, Vec::new()),
                    Sym::Untracked => ("untracked".to_string(), None, Vec::new()),
                };
                let (file, line, _, source_line) = resolve_span(&self.shared.source_map, b.span);
                PySlotBinding {
                    slot: b.slot.describe(&self.shared.design),
                    value: values.get(&b.slot).copied().map(PyQuantity::constant),
                    tracking,
                    expr,
                    reads,
                    file,
                    line,
                    source_line,
                }
            })
            .collect()
    }

    /// Every parameter-dependent control-flow / constraint guard recorded during evaluation.
    #[getter]
    pub fn guards(&self) -> Vec<PyGuardInfo> {
        let Some(rec) = self.shared.design.param.as_ref() else {
            return Vec::new();
        };
        rec.guards
            .iter()
            .map(|g| {
                let (file, line, _, source_line) = resolve_span(&self.shared.source_map, g.span);
                PyGuardInfo {
                    kind: guard_kind_label(g.kind).to_string(),
                    condition: g.cond.map(|c| c.display(&rec.arena)),
                    outcome: g.outcome,
                    structural: g.kind.is_structural(),
                    file,
                    line,
                    source_line,
                }
            })
            .collect()
    }

    /// Evaluate every tracked IR slot's symbolic expression at a new parameter point
    /// without re-running Python, and report whether all recorded guards still hold.
    pub fn evaluate_expressions(
        &self,
        overrides: BTreeMap<String, Py<PyAny>>,
        py: Python<'_>,
    ) -> PyResult<(BTreeMap<String, PyQuantity>, bool)> {
        let Some(rec) = self.shared.design.param.as_ref() else {
            return Err(PyRuntimeError::new_err(
                "design has no parametric expression record",
            ));
        };
        let mut point = rec.point();
        for (k, v) in overrides {
            let q = PyQuantity::from_py(v.bind(py))?;
            point.insert(k, q.inner);
        }
        py.detach(|| {
            let mut eval = ExprEval::new(&rec.arena, &point);
            let mut evaluated = BTreeMap::new();
            for b in &rec.bindings {
                if let Sym::Tracked(id) = b.sym {
                    let val = eval.value(id).map_err(|e| e.to_string())?;
                    evaluated.insert(
                        b.slot.describe(&self.shared.design),
                        PyQuantity::constant(val),
                    );
                }
            }
            let mut guards_hold = true;
            for g in &rec.guards {
                if let Some(c) = g.cond {
                    if c.evaluate(&mut eval).ok() != Some(g.outcome) {
                        guards_hold = false;
                    }
                }
            }
            Ok::<(BTreeMap<String, PyQuantity>, bool), String>((evaluated, guards_hold))
        })
        .map_err(PyValueError::new_err)
    }

    /// Run the checks that need no geometry. These are the static composition, `require` and
    /// `ensure`, located frames, seating, unjoined connectors, mechanism fits, part names,
    /// process settings and design for manufacture. An `obligation` is counted, not measured.
    pub fn check(&self, py: Python<'_>) -> PyCheckReport {
        py.detach(|| {
            let mut r = self.check_inner();
            let (holds, said) =
                self.evidence(datum_gate::evidence::Stage::Check, &self.emitted_roots);
            r.accepted &= holds;
            r.rendered = crate::checks::append_rendered(
                r.rendered,
                &said.lines().map(String::from).collect::<Vec<_>>(),
            );
            r
        })
    }

    /// Return the live lowered [`Body`] handles of this design from its cached geometry session.
    /// By default returns fabricated parts; set `include_hardware=True` to include fasteners,
    /// panel nuts, and springs, and `include_environment=True` to include environment/reference
    /// bodies.
    #[pyo3(signature = (include_hardware=false, include_environment=false))]
    pub fn bodies(
        &self,
        py: Python<'_>,
        include_hardware: bool,
        include_environment: bool,
    ) -> PyResult<Vec<PyBody>> {
        py.detach(|| -> Result<_, GeometryError> {
            let (shared, session) = self.get_or_init_session()?;
            let sess = lock_session(&session)?;
            Ok::<Vec<PyBody>, GeometryError>(
                sess.selected_bodies(include_hardware, include_environment)
                    .into_iter()
                    .map(|entry| PyBody::from_entry(&shared, &session, entry))
                    .collect(),
            )
        })
        .map_err(PyErr::from)
    }

    /// Look up one lowered [`Body`] by name (raises `KeyError` if not found, listing available names).
    #[pyo3(signature = (name, include_hardware=true, include_environment=true))]
    pub fn body(
        &self,
        py: Python<'_>,
        name: &str,
        include_hardware: bool,
        include_environment: bool,
    ) -> PyResult<PyBody> {
        let wanted = name.to_string();
        let res = py.detach(|| {
            let (shared, session) = self.get_or_init_session().map_err(Err)?;
            let sess = lock_session(&session).map_err(|e| Err(e.into()))?;
            let selected = sess.selected_bodies(include_hardware, include_environment);
            if let Some(entry) = selected
                .iter()
                .find(|b| b.name == wanted || b.connector.as_deref() == Some(wanted.as_str()))
            {
                return Ok(PyBody::from_entry(&shared, &session, entry));
            }
            let avail: Vec<String> = selected.iter().map(|b| format!("{:?}", b.name)).collect();
            Err(Ok(format!(
                "no body named {wanted:?}; available: [{}]",
                avail.join(", ")
            )))
        });
        match res {
            Ok(body) => Ok(body),
            Err(Ok(key_msg)) => Err(PyKeyError::new_err(key_msg)),
            Err(Err(no_geometry)) => Err(no_geometry.into()),
        }
    }

    /// Construction history DAG for this design (lazy geometry lowering per node).
    #[getter]
    pub fn history(&self, py: Python<'_>) -> PyResult<crate::history::PyDesignHistory> {
        py.detach(|| -> Result<_, GeometryError> {
            let (shared, session) = self.get_or_init_session()?;
            Ok::<crate::history::PyDesignHistory, GeometryError>(
                crate::history::PyDesignHistory::for_design(shared, session),
            )
        })
        .map_err(PyErr::from)
    }

    /// Exact minimum distance.
    ///
    /// - `d.distance(other)`: distance between this design and `other` (`Body`, `Design`,
    ///   `HistoryNode`, `FaceRef`, sequence of `FaceRef`, 3D point, or named body `str` on `d`).
    /// - `d.distance(a, b)`: distance between `a` and `b` (any `str` resolves to `d.body(name)`).
    #[pyo3(signature = (a, b=None))]
    pub fn distance(
        &self,
        py: Python<'_>,
        a: &Bound<'_, PyAny>,
        b: Option<&Bound<'_, PyAny>>,
    ) -> PyResult<crate::queries::PyDistanceResult> {
        let (ta, tb) = match b {
            Some(b_obj) => (
                self.resolve_query_target(py, a, "distance target a")?,
                self.resolve_query_target(py, b_obj, "distance target b")?,
            ),
            None => (
                self.as_query_target(py)?,
                self.resolve_query_target(py, a, "distance target")?,
            ),
        };
        crate::queries::distance_targets(py, ta, tb)
    }

    /// Exact boolean overlap volume.
    ///
    /// - `d.overlap_volume(other)`: overlap between this design and `other` (`Body`, `Design`,
    ///   `HistoryNode`, or named body `str` on `d`).
    /// - `d.overlap_volume(a, b)`: overlap between `a` and `b` (any `str` resolves to `d.body(name)`).
    #[pyo3(signature = (a, b=None))]
    pub fn overlap_volume(
        &self,
        py: Python<'_>,
        a: &Bound<'_, PyAny>,
        b: Option<&Bound<'_, PyAny>>,
    ) -> PyResult<crate::queries::PyOverlapResult> {
        let (ta, tb) = match b {
            Some(b_obj) => (
                self.resolve_query_target(py, a, "overlap_volume target a")?,
                self.resolve_query_target(py, b_obj, "overlap_volume target b")?,
            ),
            None => (
                self.as_query_target(py)?,
                self.resolve_query_target(py, a, "overlap_volume target")?,
            ),
        };
        crate::queries::overlap_volume_targets(py, ta, tb)
    }

    /// Exact planar cross-section of this design.
    #[allow(clippy::too_many_arguments)]
    #[pyo3(signature = (plane=None, offset=None, x=None, y=None, z=None, origin=None, normal=None, include_hardware=false))]
    pub fn section(
        &self,
        py: Python<'_>,
        plane: Option<&str>,
        offset: Option<&Bound<'_, PyAny>>,
        x: Option<&Bound<'_, PyAny>>,
        y: Option<&Bound<'_, PyAny>>,
        z: Option<&Bound<'_, PyAny>>,
        origin: Option<&Bound<'_, PyAny>>,
        normal: Option<&Bound<'_, PyAny>>,
        include_hardware: bool,
    ) -> PyResult<crate::queries::PySectionResult> {
        let target = self.as_query_target(py)?;
        crate::queries::section_target(
            py,
            target,
            plane,
            offset,
            x,
            y,
            z,
            origin,
            normal,
            include_hardware,
        )
    }

    /// Cast one or many rays against this design.
    #[allow(clippy::too_many_arguments)]
    #[pyo3(signature = (origins, dirs, include_hardware=false, max_distance=None, all_hits=false, mode="exact", with_origins=false, deflection=0.05))]
    pub fn raycast(
        &self,
        py: Python<'_>,
        origins: &Bound<'_, PyAny>,
        dirs: &Bound<'_, PyAny>,
        include_hardware: bool,
        max_distance: Option<&Bound<'_, PyAny>>,
        all_hits: bool,
        mode: &str,
        with_origins: bool,
        deflection: f64,
    ) -> PyResult<Py<PyAny>> {
        let target = self.as_query_target(py)?;
        crate::queries::raycast_target(
            py,
            target,
            origins,
            dirs,
            include_hardware,
            max_distance,
            all_hits,
            mode,
            with_origins,
            deflection,
        )
    }

    /// Analyze watertightness, manifoldness, bed-adhesion stability, and unsupported overhangs
    /// across this design's bodies (each body uses its declared `print_up` when `build_dir=None`).
    #[allow(clippy::too_many_arguments)]
    #[pyo3(signature = (max_overhang_deg=45.0, build_dir=None, deflection=0.05, bed_tol_mm=0.05, include_hardware=false, max_stability_ratio=2.5))]
    pub fn printability(
        &self,
        py: Python<'_>,
        max_overhang_deg: f64,
        build_dir: Option<&Bound<'_, PyAny>>,
        deflection: f64,
        bed_tol_mm: f64,
        include_hardware: bool,
        max_stability_ratio: f64,
    ) -> PyResult<crate::printability::PyPrintabilityReport> {
        let dir = crate::printability::extract_optional_build_dir(build_dir)?;
        crate::printability::printability_for_design(
            py,
            self,
            max_overhang_deg,
            dir,
            deflection,
            bed_tol_mm,
            include_hardware,
            max_stability_ratio,
        )
    }

    /// Return grouped unsupported overhang regions exceeding `max_angle` degrees from
    /// vertical across this design's bodies (each body uses its declared `print_up` when
    /// `build_dir=None`).
    #[pyo3(signature = (max_angle=45.0, build_dir=None, deflection=0.05, bed_tol_mm=0.05, include_hardware=false))]
    pub fn overhangs(
        &self,
        py: Python<'_>,
        max_angle: f64,
        build_dir: Option<&Bound<'_, PyAny>>,
        deflection: f64,
        bed_tol_mm: f64,
        include_hardware: bool,
    ) -> PyResult<Vec<crate::printability::PyOverhangRegion>> {
        let dir = crate::printability::extract_optional_build_dir(build_dir)?;
        crate::printability::overhangs_for_design(
            py,
            self,
            max_angle,
            dir,
            deflection,
            bed_tol_mm,
            include_hardware,
        )
    }

    /// Return all solid walls thinner than `min_mm` mm across this design's bodies with
    /// exact `file:line` provenance for both opposing faces.
    #[pyo3(signature = (min_mm=2.0, include_hardware=false, exclude=None, deflection=0.05))]
    pub fn thin_walls(
        &self,
        py: Python<'_>,
        min_mm: f64,
        include_hardware: bool,
        exclude: Option<Vec<String>>,
        deflection: f64,
    ) -> PyResult<Vec<crate::audit::PyThinWallInfo>> {
        Ok(crate::audit::audit_walls_for_design(
            py,
            self,
            min_mm,
            include_hardware,
            exclude,
            deflection,
        )?
        .findings)
    }

    /// Audit all bodies in this design for solid walls thinner than `min_mm` mm, returning
    /// a [`WallAuditReport`] with `.passed`, `.worst_thickness_mm`, `.findings`, and `.rendered`.
    #[pyo3(signature = (min_mm=2.0, include_hardware=false, exclude=None, deflection=0.05))]
    pub fn audit_walls(
        &self,
        py: Python<'_>,
        min_mm: f64,
        include_hardware: bool,
        exclude: Option<Vec<String>>,
        deflection: f64,
    ) -> PyResult<crate::audit::PyWallAuditReport> {
        crate::audit::audit_walls_for_design(
            py,
            self,
            min_mm,
            include_hardware,
            exclude,
            deflection,
        )
    }

    /// Audit all volume-modifying history operations across this design for silent no-ops
    /// (`|volume_delta| <= tol_mm3`), returning a [`NoopAuditReport`].
    #[pyo3(signature = (tol_mm3=1e-4))]
    pub fn audit_noops(
        &self,
        py: Python<'_>,
        tol_mm3: f64,
    ) -> PyResult<crate::audit::PyNoopAuditReport> {
        crate::audit::audit_noops_for_design(py, self, tol_mm3)
    }

    /// Build/reuse the cached B-rep geometry and measure volume, area, mass, centroid,
    /// and tight bounding box. Pass `include_hardware=True` to include fasteners, nuts,
    /// and springs in the measurement.
    #[pyo3(signature = (include_hardware=false))]
    pub fn measure(&self, py: Python<'_>, include_hardware: bool) -> PyResult<PyMeasurements> {
        py.detach(|| -> Result<_, GeometryError> {
            let (shared, session) = self.get_or_init_session()?;
            let mut sess = lock_session(&session)?;
            Ok::<_, GeometryError>(Self::measure_session(&shared, &mut sess, include_hardware)?)
        })
        .map_err(PyErr::from)
    }

    /// Run static checks, build/reuse cached geometry, discharge all obligations, compute
    /// physical measurements, and — for assemblies — run full assembly verification
    /// (collisions, retention, insertion order, tool accessibility, and motion sweeps) so a
    /// colliding or broken machine never reports `passed = True`.
    pub fn verify(&self, py: Python<'_>) -> PyResult<PyVerifyReport> {
        self.require_built()?;
        Ok(py.detach(|| self.verify_inner()))
    }

    /// Run full assembly verification matching `datum assembly`: static checks, connector
    /// solve, no-loose-parts & retention proofs, pairwise collision detection, collision-free
    /// mounting order, tool access judged IN MOUNTING ORDER (`judge_in_order`), grip warnings
    /// (`W0560`), full-range mechanism motion sweep, and obligation discharge.
    pub fn check_assembly(&self, py: Python<'_>) -> PyResult<PyAssemblyReport> {
        self.require_built()?;
        Ok(py.detach(|| {
            self.with_design_backend(|_, backend| {
                let measured = self.requirements(backend);
                self.check_assembly_with_backend(backend, &measured).0
            })
            .map_err(|e| e.to_string())
            .unwrap_or_else(|err_msg| PyAssemblyReport {
                passed: false,
                member_names: Vec::new(),
                disconnected: Vec::new(),
                loose_parts: Vec::new(),
                held_by: Vec::new(),
                collisions_passed: 0,
                collisions_failed: 0,
                collisions_indeterminate: 0,
                collision_details: Vec::new(),
                insertion_ordered: false,
                insertion_order: Vec::new(),
                insertion_detail: err_msg.clone(),
                accessibility_reachable: 0,
                accessibility_obstructed: 0,
                accessibility_indeterminate: 0,
                accessibility_details: Vec::new(),
                motion_status: "INDETERMINATE".to_string(),
                motion_sweeps: 0,
                motion_details: Vec::new(),
                gaps: Vec::new(),
                obligations: Vec::new(),
                failures: vec![err_msg.clone()],
                diagnostics: Vec::new(),
                rendered: err_msg,
                collisions_report: None,
                retention_report: None,
                insertion_report: None,
                accessibility_report: None,
                motion_report: None,
                records: None,
            })
        }))
    }

    /// Run pairwise assembly collision detection reusing this design's cached kernel session.
    ///
    /// When `move` and `exclude` are omitted (or empty) and `include_hardware=True`, runs the
    /// full assembly collision check (members, panel nuts, washers, bolt hardware, springs,
    /// and thread check-view).
    ///
    /// When `move` or `exclude` is non-empty or `include_hardware=False`, applies rigid
    /// overrides directly to the already-lowered session bodies with zero re-lowering,
    /// checking member-vs-member pairs and (when `include_hardware=True`) any hardware pair
    /// where at least one body was moved.
    ///
    /// `move` maps a body name to `(dx, dy, dz)`, or to a dict that turns the body and then
    /// moves it: `{"rotate_axis": (0, 0, 1), "rotate_angle": 30 * deg, "rotate_origin": (x, y, z),
    /// "translate": (dx, dy, dz)}`. Each key may be left out: the axis is then Z, through the
    /// origin. Bare numbers are mm and degrees. Give all bodies of one position in one `move`.
    ///
    /// `.passed` counts every hit. `.failed_pairs` holds member pairs only; hits on screws, nuts
    /// and washers are in `.bolt_hardware`, `.nuts` and `.washers`.
    #[pyo3(signature = (exhaustive=false, r#move=None, exclude=None, include_hardware=true))]
    pub fn check_collisions(
        &self,
        py: Python<'_>,
        exhaustive: bool,
        r#move: Option<&Bound<'_, PyAny>>,
        exclude: Option<&Bound<'_, PyAny>>,
        include_hardware: bool,
    ) -> PyResult<PyCollisionCheckReport> {
        let move_map = extract_move_map(r#move)?;
        let exclude_names = extract_body_name_list(exclude, "exclude", false)?;

        if move_map.is_empty() && exclude_names.is_empty() && include_hardware {
            return py
                .detach(|| {
                    self.with_design_backend(|_, backend| {
                        self.assembly_machine().collisions(backend, exhaustive)
                    })
                })
                .map_err(PyErr::from);
        }

        let res = py.detach(|| {
            let (_, session) = self.get_or_init_session().map_err(CheckError::from)?;
            let mut sess = lock_session(&session).map_err(CheckError::Runtime)?;
            check_collisions_override(
                &mut sess,
                exhaustive,
                &move_map,
                &exclude_names,
                include_hardware,
            )
        });
        res.map_err(PyErr::from)
    }

    /// Sweep one or more rigid bodies linearly by `delta = (dx, dy, dz)` across `steps`
    /// fractions against all other non-excluded bodies in this design's cached session
    /// (zero re-lowering). `move` places or turns other bodies for the whole sweep, as in
    /// `check_collisions`.
    #[allow(clippy::too_many_arguments)]
    #[pyo3(signature = (bodies, delta, steps=10, exclude=None, r#move=None, include_hardware=true, stop_on_collision=false, include_start=false))]
    pub fn check_sweep(
        &self,
        py: Python<'_>,
        bodies: &Bound<'_, PyAny>,
        delta: &Bound<'_, PyAny>,
        steps: isize,
        exclude: Option<&Bound<'_, PyAny>>,
        r#move: Option<&Bound<'_, PyAny>>,
        include_hardware: bool,
        stop_on_collision: bool,
        include_start: bool,
    ) -> PyResult<PySweepCheckReport> {
        if steps < 1 {
            return Err(PyValueError::new_err(format!(
                "`steps` must be >= 1, got {steps}"
            )));
        }
        let swept_names = extract_body_name_list(Some(bodies), "bodies", true)?;
        if swept_names.is_empty() {
            return Err(PyValueError::new_err(
                "`bodies` must contain at least one body name",
            ));
        }
        let delta_vec = extract_vec3_mm(delta, "delta")?;
        if !delta_vec.iter().all(|v| v.is_finite()) {
            return Err(PyValueError::new_err("`delta` components must be finite"));
        }
        let exclude_names = extract_body_name_list(exclude, "exclude", false)?;
        let move_map = extract_move_map(r#move)?;

        let res = py.detach(|| {
            let (_, session) = self.get_or_init_session().map_err(CheckError::from)?;
            let mut sess = lock_session(&session).map_err(CheckError::Runtime)?;
            check_sweep_on(
                &mut sess,
                &swept_names,
                delta_vec,
                steps as usize,
                &exclude_names,
                &move_map,
                include_hardware,
                stop_on_collision,
                include_start,
            )
        });
        res.map_err(PyErr::from)
    }

    /// Run connectivity, no-loose-parts (including multi-body groups), nest/joint retention,
    /// and `rest` contact proofs reusing this design's cached kernel session.
    pub fn check_retention(&self, py: Python<'_>) -> PyResult<PyRetentionCheckReport> {
        let mut r = py
            .detach(|| {
                self.with_design_backend(|_, backend| self.assembly_machine().retention(backend))
            })
            .map_err(PyErr::from)?;
        let (holds, said) =
            py.detach(|| self.evidence(datum_gate::evidence::Stage::Assembly, &[self.shared.root]));
        r.passed &= holds;
        r.rendered = crate::checks::append_rendered(
            r.rendered,
            &said.lines().map(String::from).collect::<Vec<_>>(),
        );
        Ok(r)
    }

    /// Solve a collision-free mounting / disassembly order reusing this design's cached
    /// kernel session.
    pub fn check_insertion(&self, py: Python<'_>) -> PyResult<PyInsertionCheckReport> {
        py.detach(|| {
            self.with_design_backend(|_, backend| self.assembly_machine().insertion(backend))
        })
        .map_err(PyErr::from)
    }

    /// Check tool accessibility for every bolted fastener reusing this design's cached kernel
    /// session. When `in_order=True` (default), solves mounting order on the same backend and
    /// judges access at the moment each bolt goes in (`judge_in_order`).
    #[pyo3(signature = (in_order=true))]
    pub fn check_accessibility(
        &self,
        py: Python<'_>,
        in_order: bool,
    ) -> PyResult<PyAccessibilityCheckReport> {
        py.detach(|| {
            self.with_design_backend(|_, backend| {
                self.assembly_machine().accessibility(backend, in_order)
            })
        })
        .map_err(PyErr::from)
    }

    /// Sweep every declared mechanism motion range reusing this design's cached kernel
    /// session, returning structured pair collisions, gaps, and range diagnostics.
    #[pyo3(signature = (steps=0))]
    pub fn check_motion(&self, py: Python<'_>, steps: usize) -> PyResult<PyMotionCheckReport> {
        py.detach(|| {
            self.with_design_backend(|_, backend| self.assembly_machine().motion(backend, steps))
        })
        .map_err(PyErr::from)
    }

    /// Export this design (single part or multi-part assembly) to a STEP file. A file that the design
    /// was made from is not written over (`E0510`).
    #[pyo3(signature=(path,*,proven=false))]
    pub fn export_step(&self, py: Python<'_>, path: &str, proven: bool) -> PyResult<String> {
        self.before_write(py, proven)?;
        let out_path = Path::new(path).to_path_buf();
        py.detach(|| -> Result<_, GeometryError> {
            let target = self.shared.target(&out_path)?;
            let (shared, session) = self.get_or_init_session()?;
            let mut sess = lock_session(&session)?;
            if shared.is_assembly() {
                let scoped = shared.design.scoped_to(shared.root);
                let graph = assembly::build_graph_for(&scoped, shared.root);
                let solved = assembly::solve(&scoped, &graph);
                let top = shared.effective_name();
                let render =
                    |ds: Vec<Diagnostic>| render_all_mapped(&ds, &shared.source_map, Style::Plain);
                let backend = &mut *sess.backend;
                let plan = assembly_export::plan_assembly_export(&scoped, &graph, &solved, backend)
                    .map_err(render)?;
                target.keep()?;
                assembly_export::write_assembly_plan(&plan, &top, &out_path, backend)
                    .map_err(render)?;
            } else {
                let h = match sess.bodies.first() {
                    Some(b) if b.shape_id == Some(shared.root) => b.handle,
                    _ => {
                        lower_shape_to_memoized(&shared.design, &mut *sess.backend, shared.root)
                            .map_err(|ds| render_all_mapped(&ds, &shared.source_map, Style::Plain))?
                            .handle
                    }
                };
                target.keep()?;
                sess.backend
                    .write_step(h, &out_path)
                    .map_err(|e| e.message)?;
            }
            Ok::<String, GeometryError>(out_path.display().to_string())
        })
        .map_err(PyErr::from)
    }

    /// Export this design to an STL mesh file (binary STL by default, matching `datum build`;
    /// pass `ascii=True` for ASCII STL) and return its triangle count. A single part is written
    /// as it is printed: its `print_up` points to +Z and, with `on_bed=True`, its lowest point is
    /// at z = 0 (3-D printed parts; X and Y stay). An assembly is written as it stands, with its
    /// fabricated parts only (no purchased fasteners), and is never moved. A file that the design was
    /// made from is not written over (`E0510`).
    #[pyo3(signature = (path, deflection=0.05, ascii=false, on_bed=true,*,proven=false))]
    pub fn export_stl(
        &self,
        py: Python<'_>,
        path: &str,
        deflection: f64,
        ascii: bool,
        on_bed: bool,
        proven: bool,
    ) -> PyResult<usize> {
        crate::interop::check_deflection(deflection)?;
        self.before_write(py, proven)?;
        let out_path = Path::new(path).to_path_buf();
        py.detach(|| -> Result<_, GeometryError> {
            let target = self.shared.target(&out_path)?;
            let (shared, session) = self.get_or_init_session()?;
            let mut sess = lock_session(&session)?;
            let options = StlOptions {
                deflection,
                ascii,
                on_bed,
            };
            let (h, options) = sess.stl_of_design(&shared, options)?;
            target.keep()?;
            let written = datum_occt::write_print_stl(&mut *sess.backend, h, &out_path, options)
                .map_err(|e| e.message)?;
            Ok::<usize, GeometryError>(written.mesh.tris.len())
        })
        .map_err(PyErr::from)
    }

    /// Render this design (single part or multi-part assembly) to a PNG image reusing
    /// datum's offscreen renderer (`color_by="body" | "flat" | "plain"`) or pure-CPU
    /// engineering drawing sheet (`color_by="wireframe"`).
    ///
    /// Returns raw PNG `bytes` when `path` is `None`, or writes the PNG file (creating parent
    /// directories as needed; `E0510` for a file that the design was made from) and returns the
    /// resolved path `str`.
    #[allow(clippy::too_many_arguments)]
    #[pyo3(signature = (path=None, views=None, section=None, color_by="body", include_hardware=true, width=1200, height=900, exclude=None, frame=None, zoom=1.0))]
    pub fn render_png(
        &self,
        py: Python<'_>,
        path: Option<&Bound<'_, PyAny>>,
        views: Option<&Bound<'_, PyAny>>,
        section: Option<&Bound<'_, PyAny>>,
        color_by: &str,
        include_hardware: bool,
        width: i64,
        height: i64,
        exclude: Option<Vec<String>>,
        frame: Option<&Bound<'_, PyAny>>,
        zoom: f64,
    ) -> PyResult<Py<PyAny>> {
        let opts = crate::render::parse_render_options(
            path,
            views,
            section,
            color_by,
            include_hardware,
            width,
            height,
            exclude,
            frame,
            zoom,
        )?;
        crate::render::render_design_png(py, self, opts)
    }

    /// Tessellate this design into an in-memory world-space `Mesh` with zero-copy
    /// PEP 3118 / NumPy buffers (`vertices`, `normals`, `triangles`, `triangle_face_ids`)
    /// plus exact per-face and per-edge metadata. Pass `include_hardware=True` to include
    /// fasteners, nuts, and springs.
    #[pyo3(signature = (deflection=0.05, include_hardware=false))]
    pub fn mesh(
        &self,
        py: Python<'_>,
        deflection: f64,
        include_hardware: bool,
    ) -> PyResult<crate::interop::PyMesh> {
        crate::interop::check_deflection(deflection)?;
        py.detach(|| -> Result<_, GeometryError> {
            let (_, session) = self.get_or_init_session()?;
            let mut sess = lock_session(&session)?;
            let handles: Vec<Handle> = sess
                .selected_bodies(include_hardware, false)
                .into_iter()
                .map(|b| b.handle)
                .collect();
            if handles.is_empty() {
                return Ok(crate::interop::PyMesh::empty());
            }
            let mut placed_list = Vec::with_capacity(handles.len());
            for h in handles {
                placed_list.push(sess.display_mesh_for(h, deflection)?);
            }
            Ok(crate::interop::placed_meshes_to_world_mesh(&placed_list)?)
        })
        .map_err(PyErr::from)
    }

    /// Tessellate each body of this design into an in-memory `PlacedMesh` carrying its part
    /// name, own-frame `Mesh`, and 4x4 row-major placement transform. Pass
    /// `include_hardware=True` to include fasteners, nuts, and springs.
    #[pyo3(signature = (deflection=0.05, include_hardware=false))]
    pub fn meshes(
        &self,
        py: Python<'_>,
        deflection: f64,
        include_hardware: bool,
    ) -> PyResult<Vec<crate::interop::PyPlacedMesh>> {
        crate::interop::check_deflection(deflection)?;
        py.detach(|| -> Result<_, GeometryError> {
            let (_, session) = self.get_or_init_session()?;
            let mut sess = lock_session(&session)?;
            let items: Vec<(String, Handle)> = sess
                .selected_bodies(include_hardware, false)
                .into_iter()
                .map(|b| (b.name.clone(), b.handle))
                .collect();
            let mut out = Vec::with_capacity(items.len());
            for (name, h) in items {
                let placed = sess.display_mesh_for(h, deflection)?;
                out.push(crate::interop::PyPlacedMesh::from_placed(name, placed));
            }
            Ok::<Vec<crate::interop::PyPlacedMesh>, GeometryError>(out)
        })
        .map_err(PyErr::from)
    }

    /// Extract the exact, kernel-neutral boundary representation (`Brep`) of this design
    /// in memory: analytic & NURBS surfaces, 3D curves, 2D pcurves, and full topology.
    pub fn brep(&self, py: Python<'_>) -> PyResult<crate::interop::PyBrep> {
        py.detach(|| -> Result<_, GeometryError> {
            let (_, session) = self.get_or_init_session()?;
            let mut sess = lock_session(&session)?;
            Ok(crate::interop::session_brep(&mut sess)?)
        })
        .map_err(PyErr::from)
    }

    /// Serialize this design to STEP (ISO 10303-21) bytes in memory without touching disk.
    pub fn to_step_bytes<'py>(
        &self,
        py: Python<'py>,
    ) -> PyResult<Bound<'py, pyo3::types::PyBytes>> {
        let top = self.effective_name();
        let bytes = py
            .detach(|| -> Result<_, GeometryError> {
                let (shared, session) = self.get_or_init_session()?;
                let mut sess = lock_session(&session)?;
                Ok(crate::interop::session_to_step_bytes(
                    &shared, &mut sess, &top,
                )?)
            })
            .map_err(PyErr::from)?;
        Ok(pyo3::types::PyBytes::new(py, &bytes))
    }

    /// Serialize this design to a UTF-8 STEP string in memory without touching disk.
    pub fn to_step_str(&self, py: Python<'_>) -> PyResult<String> {
        let top = self.effective_name();
        py.detach(|| -> Result<_, GeometryError> {
            let (shared, session) = self.get_or_init_session()?;
            let mut sess = lock_session(&session)?;
            let bytes = crate::interop::session_to_step_bytes(&shared, &mut sess, &top)?;
            Ok(String::from_utf8(bytes)
                .map_err(|e| format!("STEP output is not valid UTF-8: {e}"))?)
        })
        .map_err(PyErr::from)
    }

    /// Serialize this design to STL bytes in memory (binary STL by default; `ascii=True`
    /// for ASCII STL) without touching disk. A single part is turned and put on the bed as by
    /// `export_stl` (`on_bed=False` leaves it at its height); an assembly is written as it stands.
    #[pyo3(signature = (deflection=0.05, ascii=false, on_bed=true))]
    pub fn to_stl_bytes<'py>(
        &self,
        py: Python<'py>,
        deflection: f64,
        ascii: bool,
        on_bed: bool,
    ) -> PyResult<Bound<'py, pyo3::types::PyBytes>> {
        crate::interop::check_deflection(deflection)?;
        let bytes = py
            .detach(|| -> Result<_, GeometryError> {
                let (shared, session) = self.get_or_init_session()?;
                let mut sess = lock_session(&session)?;
                let options = StlOptions {
                    deflection,
                    ascii,
                    on_bed,
                };
                Ok(crate::interop::session_to_stl_bytes(
                    &shared, &mut sess, options,
                )?)
            })
            .map_err(PyErr::from)?;
        Ok(pyo3::types::PyBytes::new(py, &bytes))
    }

    /// Write the parts that `datum export` writes for this design, one `<stem>.stl` and/or
    /// `<stem>.step` for each of its parts in `out_dir`, under the command's names, each in the
    /// part's own frame. Purchased and reference parts are left out.
    /// Each STL is turned so that the part's `print_up` points to +Z and, with `on_bed=True`,
    /// moved along Z until its lowest point is at z = 0 (3-D printed parts only; X and Y stay).
    /// A STEP is never turned or moved. A design with nothing to fabricate raises `E0509`, a folder
    /// where a file that the design was made from would be written over `E0510`.
    ///
    /// What `datum export` refuses before it writes is refused here with the same text, and nothing is
    /// written: a retained joint that fails or cannot be put together, a spring that fails, also in its
    /// motion, a required force, a chain that does not go round, a part that is not where it is required
    /// to be, a name that is not registered, a plate that no laser can cut. So is a proof that could not
    /// be decided, unless `allow_indeterminate=True`. A `UserWarning` lists open points.
    /// Use `proven=True` to refuse them before writing. Run `check_assembly()` for all assembly checks.
    ///
    /// Returns a mapping of `{stem: written_path}` (or `{stem.ext: path}` for `"both"`).
    #[allow(clippy::too_many_arguments)]
    #[pyo3(signature = (out_dir, format="stl", deflection=0.05, ascii=false, on_bed=true, *, allow_indeterminate=false, proven=false))]
    pub fn export_parts(
        &self,
        py: Python<'_>,
        out_dir: &str,
        format: &str,
        deflection: f64,
        ascii: bool,
        on_bed: bool,
        allow_indeterminate: bool,
        proven: bool,
    ) -> PyResult<BTreeMap<String, String>> {
        if !matches!(format, "stl" | "step" | "both") {
            return Err(PyValueError::new_err(format!(
                "unknown format `{format}`; expected \"stl\", \"step\", or \"both\""
            )));
        }
        if matches!(format, "stl" | "both") {
            crate::interop::check_deflection(deflection)?;
        }
        self.require_built()?;
        let dir = Path::new(out_dir);
        let options = StlOptions {
            deflection,
            ascii,
            on_bed,
        };
        let undecided = Undecided::new(allow_indeterminate);
        let (written, said) = py
            .detach(|| self.write_parts(dir, format, options, &undecided, proven))
            .map_err(PyRuntimeError::new_err)?;
        if undecided.written() || !said.is_empty() {
            let said = CString::new(said.replace('\0', ""))?;
            PyErr::warn(py, &py.get_type::<PyUserWarning>(), &said, 1)?;
        }
        Ok(written)
    }

    /// Export this design as a parametric Fusion 360 TypeScript script via `datum-param`,
    /// preserving all tracked symbolic parameters and expressions! A file that the design was made from
    /// is not written over (`E0510`).
    #[pyo3(signature = (out_dir, stem=None,*,proven=false))]
    pub fn export_fusion(
        &self,
        py: Python<'_>,
        out_dir: &str,
        stem: Option<String>,
        proven: bool,
    ) -> PyResult<PyFusionExportResult> {
        self.require_built()?;
        self.before_write(py, proven)?;
        let stem = stem.unwrap_or_else(|| self.effective_name());
        if Path::new(&stem).file_name() != Some(stem.as_ref()) {
            return Err(pyo3::exceptions::PyValueError::new_err(format!(
                "`stem` is the name of the files in `out_dir`, without a folder; got `{stem}`"
            )));
        }
        // Perturbation checks may invoke the Python `re_eval` callback, so run while holding GIL.
        let report = self.build_dependency_report(py)?;
        let dir = Path::new(out_dir).to_path_buf();

        py.detach(|| -> Result<_, GeometryError> {
            if report.has_internal_errors() {
                let rendered =
                    render_all_mapped(&report.diagnostics, &self.shared.source_map, Style::Plain);
                return Err(format!("parametric verification failed:\n{rendered}").into());
            }

            let model_name = self.effective_name();
            let mut compile = ParametricCompile::default();
            compile.design = Some(self.shared.design.clone());
            compile.diagnostics = self.compile_diagnostics.clone();
            compile.root = Some(self.shared.root);
            compile.deliverables = vec![self.shared.root];
            compile.source = self.shared.source_map.text.clone();
            compile.files = self.shared.source_map.files.clone();

            let (model, lower_diags) = self.with_design_backend(|shared, backend| {
                let plan = plan_deliverable(
                    &shared.design,
                    Some(&report),
                    shared.root,
                    &model_name,
                    backend,
                )
                .map_err(|ds| render_all_mapped(&ds, &shared.source_map, Style::Plain))?;

                let mut cx = LowerCx::new(&compile, &report, backend, &model_name)
                    .map_err(|ds| render_all_mapped(&ds, &shared.source_map, Style::Plain))?;
                lower_deliverable(&mut cx, &plan, &DeliverableOptions::default())
                    .map_err(|ds| render_all_mapped(&ds, &shared.source_map, Style::Plain))?;
                cx.finish()
                    .map_err(|ds| render_all_mapped(&ds, &shared.source_map, Style::Plain))
            })??;

            let target = FusionTarget;
            let opts = EmitOptions {
                stem,
                scope: Scope::Assembly,
                report: true,
                parameters: None,
            };
            let output_files = target
                .emit(&model, &opts)
                .map_err(|e| format!("Fusion emit failed: {e:?}"))?;

            let files: Vec<(PathBuf, &[u8])> = (output_files.iter())
                .map(|f| (dir.join(&f.path), f.contents.as_bytes()))
                .collect();
            let targets: Vec<PathBuf> = files.iter().map(|(path, _)| path.clone()).collect();
            let inputs = self.shared.inputs();
            // Before a folder is made for them; `write` asks again.
            writes::keep(&inputs, &targets, "folder").map_err(|why| kept_in(&dir, why))?;
            let folders = targets.iter().filter_map(|path| path.parent());
            for folder in folders.chain([dir.as_path()]) {
                fs::create_dir_all(folder)
                    .map_err(|e| format!("cannot create {}: {e}", folder.display()))?;
            }
            writes::write(&inputs, &files, "folder").map_err(|e| match e {
                NotWritten::Source(why) => kept_in(&dir, why),
                NotWritten::Failed(path, e) => format!("cannot write {}: {e}", path.display()),
            })?;
            let written_paths = targets.iter().map(|p| p.display().to_string()).collect();

            let parameters = model.params.iter().map(|p| p.name.clone()).collect();
            let structural_parameters = report.structural.iter().map(|s| s.name.clone()).collect();
            let diagnostics = lower_diags
                .iter()
                .map(|d| PyDiagnostic::from_core(d, &self.shared.source_map))
                .collect();

            Ok(PyFusionExportResult {
                files: written_paths,
                parameters,
                structural_parameters,
                frozen_slots: report.frozen.len(),
                diagnostics,
            })
        })
        .map_err(PyErr::from)
    }

    /// Map every face of the built B-rep back through construction history to the exact
    /// Python source file and line that created it.
    pub fn face_origins(&self, py: Python<'_>) -> PyResult<Vec<PyFaceOrigin>> {
        py.detach(|| -> Result<_, GeometryError> {
            let (shared, session) = self.get_or_init_session()?;
            let mut sess = lock_session(&session)?;
            let bodies: Vec<(String, Option<ShapeId>, Handle)> = sess
                .selected_bodies(false, false)
                .into_iter()
                .map(|b| (b.name.clone(), b.shape_id, b.handle))
                .collect();
            let mut all = Vec::new();
            for (name, sid, handle) in bodies {
                all.extend(sess.face_origins_for(&shared, &name, sid, handle)?);
            }
            Ok::<Vec<PyFaceOrigin>, GeometryError>(all)
        })
        .map_err(PyErr::from)
    }

    /// Find the face(s) at or nearest to `(x, y, z)` (in mm, or `Quantity` Lengths) on the
    /// built B-rep and map them back to the exact Python source file and line!
    #[pyo3(signature = (x, y, z, tol_mm=1e-3))]
    pub fn lookup(
        &self,
        py: Python<'_>,
        x: &Bound<'_, PyAny>,
        y: &Bound<'_, PyAny>,
        z: &Bound<'_, PyAny>,
        tol_mm: f64,
    ) -> PyResult<Vec<PyLookupHit>> {
        let pt = [
            extract_length_mm(x, "lookup x")?,
            extract_length_mm(y, "lookup y")?,
            extract_length_mm(z, "lookup z")?,
        ];
        py.detach(|| -> Result<_, GeometryError> {
            let (shared, session) = self.get_or_init_session()?;
            let mut sess = lock_session(&session)?;
            let bodies: Vec<(String, Option<ShapeId>, Handle)> = sess
                .selected_bodies(false, false)
                .into_iter()
                .map(|b| (b.name.clone(), b.shape_id, b.handle))
                .collect();
            let mut best_dist = f64::INFINITY;
            let mut hits: Vec<PyLookupHit> = Vec::new();
            for (name, sid, handle) in bodies {
                sess.lookup_faces_near_point(
                    &shared,
                    &name,
                    sid,
                    handle,
                    pt,
                    tol_mm,
                    &mut best_dist,
                    &mut hits,
                )?;
            }
            hits.sort_by(|a, b| a.distance_mm.total_cmp(&b.distance_mm));
            Ok::<Vec<PyLookupHit>, GeometryError>(hits)
        })
        .map_err(PyErr::from)
    }

    /// Bill of Materials of all purchased standard parts in this design.
    pub fn bom(&self) -> Vec<PyBomItem> {
        let mut counts: BTreeMap<(String, String, String), usize> = BTreeMap::new();
        for sp in &self.shared.design.standard_parts {
            let norm = match &sp.process {
                datum_core::ir::Process::Purchased { norm } => norm.clone(),
                datum_core::ir::Process::Fabricated { target } => target.clone(),
            };
            let key = (format!("{:?}", sp.kind), norm, sp.designation.clone());
            *counts.entry(key).or_insert(0) += 1;
        }
        counts
            .into_iter()
            .map(|((kind, norm, designation), count)| PyBomItem {
                kind,
                norm,
                designation,
                count,
            })
            .collect()
    }

    fn __repr__(&self) -> String {
        format!(
            "Design(name={:?}, shapes={}, params={}, obligations={})",
            self.effective_name(),
            self.shared.design.shapes.len(),
            self.shared
                .design
                .param
                .as_ref()
                .map_or(0, |r| r.params.len()),
            self.shared.design.obligations.len(),
        )
    }
}

/// The `OSError` of a `.datum` file or module directory that cannot be read, with its path.
pub(crate) fn require_readable(path: &Path) -> PyResult<()> {
    let read = || -> std::io::Result<()> {
        if fs::metadata(path)?.is_dir() {
            fs::read_dir(path)?;
        } else {
            fs::File::open(path)?;
        }
        Ok(())
    };
    read().map_err(|e| {
        let why = e.to_string();
        let why = why
            .split(" (os error")
            .next()
            .unwrap_or_default()
            .to_string();
        PyOSError::new_err((e.raw_os_error(), why, path.display().to_string()))
    })
}

/// The `E0510` of the command for a file of the design in the folder of the output.
fn kept_in(dir: &Path, why: String) -> String {
    format!(
        "[E0510] Error: {why} — nothing was written to `{}`",
        dir.display()
    )
}

// ---------------------------------------------------------------------------
// Context lifecycle & native `.datum` compilation functions
// ---------------------------------------------------------------------------

#[pyfunction]
pub fn begin_design(name: &str) -> u64 {
    push_builder(name)
}

#[pyfunction]
#[pyo3(signature = (root, re_eval=None))]
pub fn finish_design(root: &PySolid, re_eval: Option<Py<PyAny>>) -> PyResult<PyDesign> {
    let bldr = pop_builder().ok_or_else(|| {
        PyRuntimeError::new_err("finish_design called with no active design context")
    })?;
    if root.builder_id != bldr.id {
        return Err(PyValueError::new_err(
            "returned Solid does not belong to the active design context",
        ));
    }
    let name = bldr.tracker.function.clone();
    let (design, root_id, source_map, compile_diagnostics) = bldr.finish(root.id);
    let sources = source_map.files.iter();
    let made_from = MadeFrom::files(sources.filter_map(|file| file.disk_path().map(PathBuf::from)));
    Ok(PyDesign::new_internal(
        DesignShared {
            name,
            design,
            root: root_id,
            source_map,
            made_from,
        },
        vec![root_id],
        compile_diagnostics,
        re_eval,
        None,
    ))
}

#[pyfunction]
pub fn abort_design() {
    let _ = pop_builder();
}

/// Compile native `.datum` source text directly in-process via `datum-core`.
#[pyfunction]
#[pyo3(signature = (source, overrides=None, parametric=true, target_fn=None))]
pub fn compile_datum(
    py: Python<'_>,
    source: &str,
    overrides: Option<BTreeMap<String, Py<PyAny>>>,
    parametric: bool,
    target_fn: Option<&str>,
) -> PyResult<PyDesign> {
    let mut ov = BTreeMap::new();
    if let Some(map) = overrides {
        for (k, v) in map {
            ov.insert(k, PyQuantity::from_py(v.bind(py))?.inner);
        }
    }
    Ok(py.detach(|| {
        if parametric {
            let pc = compile_parametric(CompileInput::Source(source), target_fn, &ov);
            if let (Some(design), Some(root)) = (pc.design, pc.root) {
                let name = design
                    .part_name(root)
                    .map(str::to_string)
                    .or_else(|| pc.model.as_ref().map(|m| m.fn_name.clone()))
                    .unwrap_or_else(|| "design".to_string());
                let source_map = SourceMap::new("<datum>", pc.source, pc.files);
                return PyDesign::new_internal(
                    DesignShared {
                        name,
                        design,
                        root,
                        source_map,
                        made_from: pc.made_from,
                    },
                    pc.deliverables,
                    pc.diagnostics,
                    None,
                    None,
                )
                .with_emits(match target_fn {
                    Some(_) => Vec::new(),
                    None => pc.emits,
                });
            }
        }
        let res = compile_up_to_with_overrides(source, Phase::Check, &ov);
        let source_map = res.source_map("<datum>");
        let emitted_roots: Vec<ShapeId> = res.emits.iter().filter_map(|e| e.shape).collect();
        let root = emitted_roots.first().copied().unwrap_or(ShapeId(0));
        let name = res.part_name().unwrap_or("design").to_string();
        let design = res.design.unwrap_or_default();
        PyDesign::new_internal(
            DesignShared {
                name,
                design,
                root,
                source_map,
                made_from: MadeFrom::default(),
            },
            emitted_roots,
            res.diagnostics,
            None,
            None,
        )
        .with_emits(res.emits)
    }))
}

/// Load and compile a native `.datum` file or module directory directly in-process.
#[pyfunction]
#[pyo3(signature = (path, overrides=None, parametric=true, target_fn=None))]
pub fn load_datum(
    py: Python<'_>,
    path: &str,
    overrides: Option<BTreeMap<String, Py<PyAny>>>,
    parametric: bool,
    target_fn: Option<&str>,
) -> PyResult<PyDesign> {
    let mut ov = BTreeMap::new();
    if let Some(map) = overrides {
        for (k, v) in map {
            ov.insert(k, PyQuantity::from_py(v.bind(py))?.inner);
        }
    }
    let p = Path::new(path);
    require_readable(p)?;
    Ok(py.detach(|| {
        // As `datum` does: the printer file of the project, and no design where it is broken.
        let printers = discover::load(p, None);
        if printers.has_errors() {
            return PyDesign::new_internal(
                DesignShared {
                    name: path.to_string(),
                    design: Design::default(),
                    root: ShapeId(0),
                    source_map: printers.source_map(),
                    made_from: MadeFrom::entry(p, &[], &[], Arc::default()),
                },
                Vec::new(),
                printers.diagnostics,
                None,
                None,
            );
        }
        let calibration = printers.calibration;
        if parametric {
            let pc = compile_parametric_calibrated(
                CompileInput::Path(p),
                target_fn,
                &ov,
                None,
                &calibration,
            );
            if let (Some(design), Some(root)) = (pc.design, pc.root) {
                let name = design
                    .part_name(root)
                    .map(str::to_string)
                    .or_else(|| pc.model.as_ref().map(|m| m.fn_name.clone()))
                    .unwrap_or_else(|| path.to_string());
                let source_map = SourceMap::new(path, pc.source, pc.files);
                return PyDesign::new_internal(
                    DesignShared {
                        name,
                        design,
                        root,
                        source_map,
                        made_from: pc.made_from,
                    },
                    pc.deliverables,
                    pc.diagnostics,
                    None,
                    None,
                )
                .with_emits(match target_fn {
                    Some(_) => Vec::new(),
                    None => pc.emits,
                });
            }
        }
        let mut res = compile_path_up_to_calibrated(p, Phase::Check, &ov, &calibration);
        let program = Arc::new(std::mem::take(&mut res.program));
        let made_from = MadeFrom::entry(p, &res.module_paths, &res.asset_paths, program);
        let source_map = res.source_map(path);
        let emitted_roots: Vec<ShapeId> = res.emits.iter().filter_map(|e| e.shape).collect();
        let root = emitted_roots.first().copied().unwrap_or(ShapeId(0));
        let name = res.part_name().unwrap_or(path).to_string();
        let design = res.design.unwrap_or_default();
        PyDesign::new_internal(
            DesignShared {
                name,
                design,
                root,
                source_map,
                made_from,
            },
            emitted_roots,
            res.diagnostics,
            None,
            None,
        )
        .with_emits(res.emits)
    }))
}

// ---------------------------------------------------------------------------
// Formatting helpers
// ---------------------------------------------------------------------------

fn approx_eq_slot(a: Quantity, b: Quantity) -> bool {
    if a.dim != b.dim {
        return false;
    }
    let diff = (a.value - b.value).abs();
    let scale = a.value.abs().max(b.value.abs());
    diff <= ABS_FLOOR || diff <= REL_TOL * scale
}

fn guard_kind_label(k: GuardKind) -> &'static str {
    match k {
        GuardKind::IfBranch => "if",
        GuardKind::LoopBound => "loop_bound",
        GuardKind::ComprehensionBound => "comprehension_bound",
        GuardKind::Index => "index",
        GuardKind::SegmentShape => "segment_shape",
        GuardKind::RackPhase => "rack_phase",
        GuardKind::Require => "require",
        GuardKind::Ensure => "ensure",
    }
}

pub(crate) fn shape_kind_label(kind: &ShapeKind) -> String {
    match kind {
        ShapeKind::Box { .. } => "box",
        ShapeKind::Cylinder { .. } => "cylinder",
        ShapeKind::Cone { .. } => "cone",
        ShapeKind::Sphere { .. } => "sphere",
        ShapeKind::Revolve { .. } | ShapeKind::RevolveProfile { .. } => "revolve",
        ShapeKind::BoreHole { .. } => "bore_hole",
        ShapeKind::Fillet { .. } | ShapeKind::FilletIn { .. } | ShapeKind::FilletEdges { .. } => {
            "fillet"
        }
        ShapeKind::Chamfer { .. }
        | ShapeKind::ChamferIn { .. }
        | ShapeKind::ChamferEdges { .. } => "chamfer",
        ShapeKind::Translate { .. } => "move",
        ShapeKind::Rotate { .. } => "rotate",
        ShapeKind::Mirror { .. } => "mirror",
        ShapeKind::Extrude { .. } => "extrude",
        ShapeKind::Shell { .. } => "shell",
        ShapeKind::Sweep { .. } | ShapeKind::SweepSections { .. } => "sweep",
        ShapeKind::Loft { .. } | ShapeKind::PlacedLoft { .. } => "loft",
        ShapeKind::Gear { .. } => "gear",
        ShapeKind::RingGear { .. } => "ring_gear",
        ShapeKind::Worm { .. } => "worm",
        ShapeKind::BevelGear { .. } => "bevel_gear",
        ShapeKind::Union => "union",
        ShapeKind::Cut => "cut",
        ShapeKind::CutOpt => "cut_opt",
        ShapeKind::Intersect => "intersect",
        ShapeKind::Fuse => "fuse",
        ShapeKind::LinearPattern { .. } => "linear_pattern",
        ShapeKind::CircularPattern { .. } => "circular_pattern",
        ShapeKind::Axis => "axis",
        _ => "shape",
    }
    .to_string()
}

pub(crate) fn describe_surface(s: &FaceSurface) -> (String, String) {
    match s {
        FaceSurface::Plane { normal, .. } => (
            "plane".to_string(),
            format!(
                "plane normal=[{:.3}, {:.3}, {:.3}]",
                normal[0], normal[1], normal[2]
            ),
        ),
        FaceSurface::Cylinder {
            origin,
            axis,
            radius,
            internal,
        } => (
            "cylinder".to_string(),
            format!(
                "cylinder D={:.3}mm ({}) axis=[{:.3}, {:.3}, {:.3}] origin=[{:.3}, {:.3}, {:.3}]",
                2.0 * radius,
                if *internal { "hole" } else { "outer" },
                axis[0],
                axis[1],
                axis[2],
                origin[0],
                origin[1],
                origin[2]
            ),
        ),
        FaceSurface::Cone {
            radius,
            semi_angle,
            internal,
            ..
        } => (
            "cone".to_string(),
            format!(
                "cone R={:.3}mm angle={:.2}deg ({})",
                radius,
                semi_angle.to_degrees(),
                if *internal { "inner" } else { "outer" }
            ),
        ),
        FaceSurface::Sphere {
            center,
            radius,
            internal,
        } => (
            "sphere".to_string(),
            format!(
                "sphere D={:.3}mm ({}) center=[{:.3}, {:.3}, {:.3}]",
                2.0 * radius,
                if *internal { "inner" } else { "outer" },
                center[0],
                center[1],
                center[2]
            ),
        ),
        FaceSurface::Torus {
            major_radius,
            minor_radius,
            ..
        } => (
            "torus".to_string(),
            format!("torus R={:.3}mm r={:.3}mm", major_radius, minor_radius),
        ),
        FaceSurface::Other { kind } => (kind.clone(), kind.clone()),
    }
}
