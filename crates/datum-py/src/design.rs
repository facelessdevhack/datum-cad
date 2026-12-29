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
use std::fs;
use std::path::Path;

use datum_core::accessibility;
use datum_core::assembly::{self, member_display_names};
use datum_core::assembly_collision;
use datum_core::assembly_export;
use datum_core::ast::Program;
use datum_core::diag::{render_all_mapped, Diagnostic, Severity, SourceMap, Style};
use datum_core::discharge::{self, Status};
use datum_core::eval::EmittedDeliverable;
use datum_core::geom::display::{FaceSurface, SubShape};
use datum_core::geom::{
    face_origins as core_face_origins, lower_shape_to, GeometryBackend, Handle,
};
use datum_core::insertion;
use datum_core::ir::{format_quantity, Design, ShapeId, ShapeKind};
use datum_core::material::Material;
use datum_core::motion_check::{self, Nearest, Shown};
use datum_core::param::check::{
    CountSlot, DependencyReport, Frozen, Mismatch, ParamCheck, StructuralParam, StructuralReason,
    ABS_FLOOR, REL_TOL,
};
use datum_core::param::slots::{ir_numbers, skeleton, Slot};
use datum_core::param::{
    compile_parametric, coverage, ExprEval, GuardKind, ParamKind, ParamOrigin, ParametricCompile,
    Sym,
};
use datum_core::pipeline::{
    check_evaluated_design, compile_path_up_to_with_overrides, compile_up_to_with_overrides,
    CompileInput, Phase,
};
use datum_core::retention;
use datum_core::units::Quantity;
use datum_occt::OcctBackend;
use datum_param::lower::assembly::{lower_deliverable, plan_deliverable, DeliverableOptions};
use datum_param::lower::cx::LowerCx;
use datum_param::target::{EmitOptions, ParamTarget, Scope};
use datum_param::targets::fusion::FusionTarget;
use pyo3::exceptions::{PyRuntimeError, PyValueError};
use pyo3::prelude::*;

use crate::builder::{pop_builder, push_builder};
use crate::quantity::PyQuantity;
use crate::solid::PySolid;
use crate::source::resolve_span;

// ---------------------------------------------------------------------------
// Python-facing report & introspection classes
// ---------------------------------------------------------------------------

#[pyclass(name = "DiagnosticInfo", module = "datum._native", from_py_object)]
#[derive(Clone, Debug)]
pub struct PyDiagnostic {
    #[pyo3(get)]
    pub severity: String,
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
}

impl PyDiagnostic {
    fn from_core(d: &Diagnostic, map: &SourceMap) -> Self {
        let (file, line, column, source_line) = resolve_span(map, d.span);
        PyDiagnostic {
            severity: d.severity.name().to_lowercase(),
            code: d.code.clone(),
            message: d.message.clone(),
            file,
            line,
            column,
            source_line,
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
    #[pyo3(get)]
    pub accepted: bool,
    #[pyo3(get)]
    pub deferred_obligations: usize,
    #[pyo3(get)]
    pub diagnostics: Vec<PyDiagnostic>,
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
    pub status: String,
    #[pyo3(get)]
    pub description: String,
    #[pyo3(get)]
    pub target: String,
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
    #[pyo3(get)]
    pub passed: bool,
    #[pyo3(get)]
    pub obligations: Vec<PyObligationOutcome>,
    #[pyo3(get)]
    pub measurements: Option<PyMeasurements>,
    #[pyo3(get)]
    pub assembly: Option<PyAssemblyReport>,
    #[pyo3(get)]
    pub failures: Vec<String>,
    #[pyo3(get)]
    pub diagnostics: Vec<PyDiagnostic>,
    #[pyo3(get)]
    pub rendered: String,
}

#[pymethods]
impl PyVerifyReport {
    #[getter]
    pub fn mass(&self) -> Option<f64> {
        self.measurements.as_ref().and_then(|m| m.mass_g)
    }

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
    #[pyo3(get)]
    pub passed: bool,
    #[pyo3(get)]
    pub member_names: Vec<String>,
    #[pyo3(get)]
    pub disconnected: Vec<String>,
    #[pyo3(get)]
    pub loose_parts: Vec<String>,
    #[pyo3(get)]
    pub held_by: Vec<String>,
    #[pyo3(get)]
    pub collisions_passed: usize,
    #[pyo3(get)]
    pub collisions_failed: usize,
    #[pyo3(get)]
    pub collisions_indeterminate: usize,
    #[pyo3(get)]
    pub collision_details: Vec<String>,
    #[pyo3(get)]
    pub insertion_ordered: bool,
    #[pyo3(get)]
    pub insertion_order: Vec<String>,
    #[pyo3(get)]
    pub insertion_detail: String,
    #[pyo3(get)]
    pub accessibility_reachable: usize,
    #[pyo3(get)]
    pub accessibility_obstructed: usize,
    #[pyo3(get)]
    pub accessibility_indeterminate: usize,
    #[pyo3(get)]
    pub accessibility_details: Vec<String>,
    #[pyo3(get)]
    pub motion_status: String,
    #[pyo3(get)]
    pub motion_sweeps: usize,
    #[pyo3(get)]
    pub motion_details: Vec<String>,
    #[pyo3(get)]
    pub gaps: Vec<String>,
    #[pyo3(get)]
    pub obligations: Vec<PyObligationOutcome>,
    #[pyo3(get)]
    pub failures: Vec<String>,
    #[pyo3(get)]
    pub diagnostics: Vec<PyDiagnostic>,
    #[pyo3(get)]
    pub rendered: String,
}

#[pymethods]
impl PyAssemblyReport {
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
    pub name: String,
    pub design: Design,
    pub root: ShapeId,
    /// All emitted deliverable roots from the evaluation that built `design`
    /// (for multi-emit `.datum` files, `check()` must see every emitted root
    /// so connectors belonging to sibling deliverables do not trigger E0368).
    pub emitted_roots: Vec<ShapeId>,
    pub source_map: SourceMap,
    pub compile_diagnostics: Vec<Diagnostic>,
    /// Optional Python callback `re_eval(overrides: dict[str, Quantity]) -> Design`
    /// set by `@part` / `@assembly` so perturbation checks can re-run the Python model!
    pub re_eval: Option<Py<PyAny>>,
    /// When this `Design` was produced by calling a function on a `.datum` module,
    /// remembers its module & replayable call so it can be passed directly into
    /// another function on the same module (e.g. `mod.gripper(mod.adapter(), ...)`).
    pub datum_origin: Option<crate::datum_mod::DatumCallOrigin>,
}

type LoweredPart = (String, ShapeId, Handle);
type PartFaces = (String, ShapeId, Handle, Vec<PyFaceOrigin>);

impl PyDesign {
    pub fn from_datum_call(
        name: String,
        design: Design,
        root: ShapeId,
        source_map: SourceMap,
        compile_diagnostics: Vec<Diagnostic>,
        datum_origin: Option<crate::datum_mod::DatumCallOrigin>,
    ) -> Self {
        PyDesign {
            name,
            design,
            root,
            emitted_roots: vec![root],
            source_map,
            compile_diagnostics,
            re_eval: None,
            datum_origin,
        }
    }

    pub fn with_emitted_roots(mut self, roots: Vec<ShapeId>) -> Self {
        if !roots.is_empty() {
            self.emitted_roots = roots;
        }
        self
    }

    fn emitted_deliverables(&self) -> Vec<EmittedDeliverable> {
        let roots: &[ShapeId] = if self.emitted_roots.is_empty() {
            std::slice::from_ref(&self.root)
        } else {
            &self.emitted_roots
        };
        roots
            .iter()
            .map(|&sid| {
                let name = self
                    .design
                    .part_name(sid)
                    .map(str::to_string)
                    .unwrap_or_else(|| self.effective_name());
                EmittedDeliverable {
                    name,
                    shape: Some(sid),
                    part: None,
                    standard_part: None,
                    process: self.design.manufacturing.default_process.clone(),
                    span: datum_core::span::Span::new(0, 0),
                }
            })
            .collect()
    }
    pub fn is_assembly(&self) -> bool {
        self.design.manufacturing.assemblies.contains(&self.root)
            || !self.design.connectors.is_empty()
    }

    fn effective_name(&self) -> String {
        self.design
            .part_name(self.root)
            .map(str::to_string)
            .unwrap_or_else(|| self.name.clone())
    }

    fn lower_single_or_assembly(
        &self,
        backend: &mut OcctBackend,
    ) -> Result<(Handle, Vec<LoweredPart>), Vec<Diagnostic>> {
        if self.is_assembly() {
            let scoped = self.design.scoped_to(self.root);
            let graph = assembly::build_graph_for(&scoped, self.root);
            let solved = assembly::solve(&scoped, &graph);
            let plan = assembly_export::plan_assembly_export(&scoped, &graph, &solved, backend)?;
            // Only compound the assembly's actual fabricated members — exclude purchased
            // fasteners, panel nuts, and environment references so measure() and export_stl()
            // match `datum build -o x.stl`.
            let mut items = Vec::new();
            let mut member_handles = Vec::new();
            for (idx, item) in plan.items.iter().take(plan.members).enumerate() {
                let sid = graph
                    .parts
                    .get(idx)
                    .map(|p| p.shape)
                    .unwrap_or(self.root);
                if scoped.is_environment(sid) {
                    continue;
                }
                member_handles.push(item.handle);
                items.push((item.name.clone(), sid, item.handle));
            }
            let compound = backend.compound(&member_handles).map_err(|e| {
                vec![Diagnostic::error(
                    e.message,
                    datum_core::span::Span::new(0, 0),
                )]
            })?;
            Ok((compound, items))
        } else {
            let (h, _) = lower_shape_to(&self.design, backend, self.root)?;
            let name = self.effective_name();
            Ok((h, vec![(name, self.root, h)]))
        }
    }

    fn compute_measurements(
        &self,
        backend: &mut OcctBackend,
        h: Handle,
    ) -> Result<PyMeasurements, String> {
        let volume_mm3 = backend.volume(h).map_err(|e| e.message)?;
        let surface_area_mm2 = backend.surface_area(h).unwrap_or(0.0);
        let centroid_mm = backend.centroid(h).unwrap_or([0.0, 0.0, 0.0]);
        let bbox = backend
            .measure_bbox_tight(h)
            .map_err(|e| e.message)?;

        // Compute mass if material is resolved on the root part.
        let resolver = self.design.manufacturing_resolver();
        let mass_g = resolver
            .part(self.root)
            .material
            .map(|mat: &Material| volume_mm3 * mat.density_g_per_mm3());

        Ok(PyMeasurements {
            volume_mm3,
            surface_area_mm2,
            mass_g,
            centroid_mm,
            bbox_min_mm: bbox.min,
            bbox_max_mm: bbox.max,
        })
    }

    /// Build a [`DependencyReport`] by running perturbation checks when `re_eval` is
    /// present, or coverage-only checks otherwise.
    fn build_dependency_report(&self, py: Python<'_>) -> PyResult<DependencyReport> {
        let Some(rec) = self.design.param.as_ref() else {
            return Err(PyRuntimeError::new_err(
                "design has no parametric record (was not built with parameter tracking)",
            ));
        };

        let cov = coverage(&self.design);
        let base_nums = ir_numbers(&self.design);
        let base_skel = skeleton(&self.design);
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
                    if skeleton(&moved_design_ref.design) != base_skel {
                        rejected += 1;
                        fail_reasons.insert(StructuralReason::StructureChanged);
                        continue;
                    }

                    // 4. Compare every IR slot against its symbolic prediction!
                    let moved_nums: BTreeMap<Slot, Quantity> =
                        ir_numbers(&moved_design_ref.design).into_iter().collect();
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
                        m.slot.describe(&self.design),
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

    fn collect_face_origins_with_meshes(
        &self,
        backend: &mut OcctBackend,
    ) -> PyResult<Vec<PartFaces>> {
        let (_, items) = self
            .lower_single_or_assembly(backend)
            .map_err(|ds| PyRuntimeError::new_err(render_all_mapped(&ds, &self.source_map, Style::Plain)))?;

        let handles: Vec<Handle> = items.iter().map(|(_, _, h)| *h).collect();
        let meshes = backend.display_meshes(&handles, &|diag| (diag * 0.002).clamp(0.01, 0.5));

        let mut out = Vec::with_capacity(items.len());
        for ((part_name, root_sid, handle), mesh_res) in items.into_iter().zip(meshes) {
            let origins = core_face_origins(&self.design, backend, root_sid, handle)
                .map_err(|e| PyRuntimeError::new_err(e.message))?;
            let placed = mesh_res.map_err(|e| PyRuntimeError::new_err(e.message))?;

            let mut py_faces = Vec::with_capacity(origins.len());
            for (face_idx, origin) in origins.iter().enumerate() {
                let leaf_sid = origin.node().unwrap_or(root_sid);
                let leaf_shape = self.design.shapes.get(leaf_sid.0);
                let leaf_span = leaf_shape
                    .map(|s| s.span)
                    .unwrap_or_else(|| datum_core::span::Span::new(0, 0));
                let leaf_kind = leaf_shape
                    .map(|s| shape_kind_label(&s.kind))
                    .unwrap_or_else(|| "unknown".to_string());
                let (file, line, column, source_line) = resolve_span(&self.source_map, leaf_span);

                let (surface_kind, surface_detail, area_mm2, centroid_mm) =
                    match placed.mesh.faces.get(face_idx) {
                        Some(f) => {
                            let (sk, sd) = describe_surface(&f.surface);
                            (sk, sd, f.area, placed.at.apply(f.centroid))
                        }
                        None => (
                            "unknown".to_string(),
                            "unknown".to_string(),
                            0.0,
                            [0.0, 0.0, 0.0],
                        ),
                    };

                let path = origin
                    .path
                    .iter()
                    .map(|step| {
                        let s = self.design.shapes.get(step.shape.0);
                        let span = s
                            .map(|sh| sh.span)
                            .unwrap_or_else(|| datum_core::span::Span::new(0, 0));
                        let kind = s
                            .map(|sh| shape_kind_label(&sh.kind))
                            .unwrap_or_else(|| "unknown".to_string());
                        let (pf, pl, _, ps) = resolve_span(&self.source_map, span);
                        PyOriginStep {
                            shape_id: step.shape.0,
                            kind,
                            copy: step.copy,
                            file: pf,
                            line: pl,
                            source_line: ps,
                        }
                    })
                    .collect();

                py_faces.push(PyFaceOrigin {
                    part: part_name.clone(),
                    face_index: face_idx,
                    exact: origin.exact,
                    surface_kind,
                    surface_detail,
                    area_mm2,
                    centroid_mm,
                    shape_id: leaf_sid.0,
                    shape_kind: leaf_kind,
                    file,
                    line,
                    column,
                    source_line,
                    path,
                });
            }
            out.push((part_name, root_sid, handle, py_faces));
        }
        Ok(out)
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
        self.design.shapes.len()
    }

    /// Whether the parametric slot record covers 100% of IR numbers.
    #[getter]
    pub fn slot_coverage_complete(&self) -> bool {
        coverage(&self.design).is_complete()
    }

    /// Every tracked parameter of this design.
    #[getter]
    pub fn parameters(&self) -> Vec<PyParamInfo> {
        let Some(rec) = self.design.param.as_ref() else {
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
                        let (f, l, _, _) = resolve_span(&self.source_map, sp);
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
        let Some(rec) = self.design.param.as_ref() else {
            return Vec::new();
        };
        let values: BTreeMap<Slot, Quantity> = ir_numbers(&self.design).into_iter().collect();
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
                let (file, line, _, source_line) = resolve_span(&self.source_map, b.span);
                PySlotBinding {
                    slot: b.slot.describe(&self.design),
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
        let Some(rec) = self.design.param.as_ref() else {
            return Vec::new();
        };
        rec.guards
            .iter()
            .map(|g| {
                let (file, line, _, source_line) = resolve_span(&self.source_map, g.span);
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
        let Some(rec) = self.design.param.as_ref() else {
            return Err(PyRuntimeError::new_err(
                "design has no parametric expression record",
            ));
        };
        let mut point = rec.point();
        for (k, v) in overrides {
            let q = PyQuantity::from_py(v.bind(py))?;
            point.insert(k, q.inner);
        }
        let mut eval = ExprEval::new(&rec.arena, &point);
        let mut evaluated = BTreeMap::new();
        for b in &rec.bindings {
            if let Sym::Tracked(id) = b.sym {
                let val = eval
                    .value(id)
                    .map_err(|e| PyValueError::new_err(e.to_string()))?;
                evaluated.insert(b.slot.describe(&self.design), PyQuantity::constant(val));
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
        Ok((evaluated, guards_hold))
    }

    /// Run every kernel-free `Phase::Check` pass (shared with `.datum` via
    /// `datum_core::pipeline::check_evaluated_design`): static composition, requirements,
    /// ensures, located frames, seating, unjoined connectors, mechanism fits, part names,
    /// manufacturing validity (E0702/E0707/E0708), and DFM.
    pub fn check(&self) -> PyCheckReport {
        let mut all_diags = self.compile_diagnostics.clone();
        let emits = self.emitted_deliverables();
        let mut phase_diags = Vec::new();
        let deferred_obligations = check_evaluated_design(
            &self.design,
            &emits,
            &Program::default(),
            None,
            &mut phase_diags,
        );
        for d in phase_diags {
            if !all_diags.contains(&d) {
                all_diags.push(d);
            }
        }

        let accepted = !all_diags.iter().any(|d| d.severity == Severity::Error);
        let rendered = render_all_mapped(&all_diags, &self.source_map, Style::Plain);
        let diagnostics = all_diags
            .iter()
            .map(|d| PyDiagnostic::from_core(d, &self.source_map))
            .collect();

        PyCheckReport {
            accepted,
            deferred_obligations,
            diagnostics,
            rendered,
        }
    }

    /// Build the geometry with the Rust B-rep kernel and measure volume, area, mass,
    /// centroid, and tight bounding box.
    pub fn measure(&self) -> PyResult<PyMeasurements> {
        let mut backend = OcctBackend::new();
        let (h, _) = self.lower_single_or_assembly(&mut backend).map_err(|ds| {
            PyRuntimeError::new_err(render_all_mapped(&ds, &self.source_map, Style::Plain))
        })?;
        self.compute_measurements(&mut backend, h)
            .map_err(PyRuntimeError::new_err)
    }

    /// Run static checks, build geometry, discharge all obligations, compute physical
    /// measurements, and — for assemblies — run full assembly verification (collisions,
    /// retention, insertion order, tool accessibility, and motion sweeps) so a colliding
    /// or broken machine never reports `passed = True`.
    pub fn verify(&self) -> PyVerifyReport {
        let check = self.check();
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

        let mut backend = OcctBackend::new();
        let lowered = self.lower_single_or_assembly(&mut backend);
        let measurements = match &lowered {
            Ok((h, _)) => self.compute_measurements(&mut backend, *h).ok(),
            Err(_) => None,
        };
        if let Err(ds) = lowered {
            let rendered = render_all_mapped(&ds, &self.source_map, Style::Plain);
            let diagnostics: Vec<PyDiagnostic> = ds
                .iter()
                .map(|d| PyDiagnostic::from_core(d, &self.source_map))
                .collect();
            let failures = diagnostics
                .iter()
                .map(|e| format!("{}:{}: {}", e.file, e.line, e.message))
                .collect();
            return PyVerifyReport {
                passed: false,
                obligations: Vec::new(),
                measurements: None,
                assembly: None,
                failures,
                diagnostics,
                rendered,
            };
        }

        let report = discharge::discharge_with(
            &self.design,
            &mut backend,
            &discharge::DischargeOptions::on_emitted(vec![self.root]),
        );

        let mut all_diags = self.compile_diagnostics.clone();
        all_diags.extend(report.warnings.clone());

        let mut failures = Vec::new();
        let mut obligations = Vec::with_capacity(report.results.len());
        for r in &report.results {
            let (file, line, _, source_line) = resolve_span(&self.source_map, r.span);
            if r.status != Status::Pass {
                failures.push(format!(
                    "obligation {}: {} — {} ({}:{})",
                    r.status.tag(),
                    r.description,
                    r.detail,
                    file,
                    line
                ));
                let msg = format!("{}: {} — {}", r.status.tag(), r.description, r.detail);
                let diag = if r.status == Status::Fail {
                    Diagnostic::error(msg, r.span)
                } else {
                    Diagnostic::warning(msg, r.span)
                };
                all_diags.push(diag);
            }
            obligations.push(PyObligationOutcome {
                status: r.status.tag().to_string(),
                description: r.description.clone(),
                target: r.target.clone(),
                measured: r.measured,
                threshold: r.threshold,
                detail: r.detail.clone(),
                file,
                line,
                source_line,
            });
        }

        // For an assembly, also verify collisions, loose parts, mounting order, tool access,
        // and motion sweeps so `verify()` never silently passes a broken machine.
        let assembly_report = if self.is_assembly() {
            let asm = self.check_assembly();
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

        let passed = report.is_all_pass()
            && assembly_report.as_ref().is_none_or(|a| a.passed);

        let mut diagnostics: Vec<PyDiagnostic> = all_diags
            .iter()
            .map(|d| PyDiagnostic::from_core(d, &self.source_map))
            .collect();
        if let Some(ref asm) = assembly_report {
            for d in &asm.diagnostics {
                if !diagnostics
                    .iter()
                    .any(|x| x.message == d.message && x.line == d.line && x.file == d.file)
                {
                    diagnostics.push(d.clone());
                }
            }
        }

        let mut rendered = render_all_mapped(&all_diags, &self.source_map, Style::Plain);
        if let Some(ref asm) = assembly_report {
            if !asm.rendered.is_empty() {
                if !rendered.is_empty() && !rendered.ends_with('\n') {
                    rendered.push('\n');
                }
                rendered.push_str(&asm.rendered);
            }
        }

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

    /// Run full assembly verification matching `datum assembly`: static checks, connector
    /// solve, no-loose-parts & retention proofs, pairwise collision detection, collision-free
    /// mounting order, tool access judged IN MOUNTING ORDER (`judge_in_order`), grip warnings
    /// (`W0560`), full-range mechanism motion sweep, and obligation discharge.
    pub fn check_assembly(&self) -> PyAssemblyReport {
        let check = self.check();
        let scoped = self.design.scoped_to(self.root);
        let graph = assembly::build_graph_for(&scoped, self.root);
        let names = member_display_names(&scoped, &graph);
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
            return PyAssemblyReport {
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
            };
        }

        let solved = assembly::solve(&scoped, &graph);
        let mut all_diags = Vec::new();
        let mut failures = Vec::new();
        let mut report_lines = Vec::new();

        // Keep non-error check diagnostics (warnings like W0770, W0370).
        let emits = self.emitted_deliverables();
        let _ = check_evaluated_design(
            &self.design,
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

        let mut backend = OcctBackend::new();
        let mut loose = assembly::loose_parts(&scoped, &graph, &solved);
        let ret = retention::prove_retention(&scoped, &graph, &solved, &loose, &mut backend);
        retention::apply_retention(&mut loose, &ret);
        all_diags.extend(retention::retention_diagnostics(&scoped, &ret));

        let mut held_by = Vec::new();
        for claim in &ret.results {
            let part = nm(claim.member);
            let line = match claim.holder {
                Some(h) => format!("`{part}` held by `{}` — {}", nm(h), claim.detail),
                None => format!("`{part}` [{}] — {}", claim.status.tag(), claim.detail),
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

        // Pairwise collision detection (members + hardware + springs).
        let collisions = assembly_collision::check_collisions(&scoped, &graph, &mut backend);
        all_diags.extend(collisions.warnings.clone());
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

        // Insertion order & fastener accessibility judged IN MOUNTING ORDER (matching `datum assembly`).
        let order = insertion::solve_order(&scoped, &graph, &solved, &mut backend);
        let mut access = accessibility::check_accessibility(&scoped, &graph, &solved, &mut backend);
        let covered = access.judge_in_order(&scoped, &graph, &order);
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
            report_lines.push(format!("insertion order: {}", insertion_order.join(" -> ")));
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

        // Full-range mechanism motion sweep with detailed collisions, certified counts, and gaps.
        let motion = motion_check::check_motion(&scoped, &graph, &mut backend);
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
        for s in &motion.sweeps {
            let spec = &scoped.mech_joints[s.joint];
            let shown = Shown::of(&scoped, s.joint);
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
                s.status().tag(),
                spec.kind.form(),
                s.joint,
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
                        s.joint,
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
                let jspec = &scoped.mech_joints[j_idx];
                let msg = format!(
                    "motion FAIL: {} #{} reaches {} (out of range) at driver {}",
                    jspec.kind.form(),
                    j_idx,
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
                    s.joint,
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
                    s.joint,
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

        // Discharge all obligations (just like `datum assembly` — never ignore failed or
        // indeterminate obligations!).
        let oblig_report = discharge::discharge_with(
            &self.design,
            &mut backend,
            &discharge::DischargeOptions::on_emitted(vec![self.root]),
        );
        all_diags.extend(oblig_report.warnings.clone());
        let mut obligations = Vec::with_capacity(oblig_report.results.len());
        for r in &oblig_report.results {
            let (file, line, _, source_line) = resolve_span(&self.source_map, r.span);
            let line_msg = format!(
                "obligation {}: {} — {} ({}:{})",
                r.status.tag(),
                r.description,
                r.detail,
                file,
                line
            );
            report_lines.push(line_msg.clone());
            if r.status != Status::Pass {
                failures.push(line_msg.clone());
                let diag = if r.status == Status::Fail {
                    Diagnostic::error(format!("{}: {} — {}", r.status.tag(), r.description, r.detail), r.span)
                } else {
                    Diagnostic::warning(format!("{}: {} — {}", r.status.tag(), r.description, r.detail), r.span)
                };
                all_diags.push(diag);
            }
            obligations.push(PyObligationOutcome {
                status: r.status.tag().to_string(),
                description: r.description.clone(),
                target: r.target.clone(),
                measured: r.measured,
                threshold: r.threshold,
                detail: r.detail.clone(),
                file,
                line,
                source_line,
            });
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

        let mut rendered = render_all_mapped(&all_diags, &self.source_map, Style::Plain);
        if !report_lines.is_empty() {
            if !rendered.is_empty() && !rendered.ends_with('\n') {
                rendered.push('\n');
            }
            rendered.push_str(&report_lines.join("\n"));
        }
        let diagnostics = all_diags
            .iter()
            .map(|d| PyDiagnostic::from_core(d, &self.source_map))
            .collect();

        PyAssemblyReport {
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
        }
    }

    /// Export this design (single part or multi-part assembly) to a STEP file.
    pub fn export_step(&self, path: &str) -> PyResult<String> {
        let out_path = Path::new(path);
        let mut backend = OcctBackend::new();
        if self.is_assembly() {
            let scoped = self.design.scoped_to(self.root);
            let graph = assembly::build_graph_for(&scoped, self.root);
            let solved = assembly::solve(&scoped, &graph);
            let top = self.effective_name();
            assembly_export::write_assembly_step(
                &scoped,
                &graph,
                &solved,
                &top,
                out_path,
                &mut backend,
            )
            .map_err(|ds| {
                PyRuntimeError::new_err(render_all_mapped(&ds, &self.source_map, Style::Plain))
            })?;
        } else {
            let (h, _) = lower_shape_to(&self.design, &mut backend, self.root).map_err(|ds| {
                PyRuntimeError::new_err(render_all_mapped(&ds, &self.source_map, Style::Plain))
            })?;
            backend
                .write_step(h, out_path)
                .map_err(|e| PyRuntimeError::new_err(e.message))?;
        }
        Ok(out_path.display().to_string())
    }

    /// Export this design to an STL mesh file (binary STL by default, matching `datum build`;
    /// pass `ascii=True` for ASCII STL). For assemblies, exports only fabricated parts
    /// (excluding purchased fasteners).
    #[pyo3(signature = (path, deflection=0.05, ascii=false))]
    pub fn export_stl(&self, path: &str, deflection: f64, ascii: bool) -> PyResult<usize> {
        let out_path = Path::new(path);
        let mut backend = OcctBackend::new();
        let (h, _) = self.lower_single_or_assembly(&mut backend).map_err(|ds| {
            PyRuntimeError::new_err(render_all_mapped(&ds, &self.source_map, Style::Plain))
        })?;
        let written = datum_occt::write_print_stl(&mut backend, h, out_path, deflection, ascii)
            .map_err(|e| PyRuntimeError::new_err(e.message))?;
        Ok(written.mesh.tris.len())
    }

    /// Tessellate this design into an in-memory world-space `Mesh` with zero-copy
    /// PEP 3118 / NumPy buffers (`vertices`, `normals`, `triangles`, `triangle_face_ids`)
    /// plus exact per-face and per-edge metadata.
    #[pyo3(signature = (deflection=0.05))]
    pub fn mesh(&self, deflection: f64) -> PyResult<crate::interop::PyMesh> {
        crate::interop::design_mesh(&self.design, self.root, deflection)
    }

    /// Tessellate each fabricated body of this design into an in-memory `PlacedMesh`
    /// carrying its part name, own-frame `Mesh`, and 4x4 row-major placement transform.
    #[pyo3(signature = (deflection=0.05))]
    pub fn meshes(&self, deflection: f64) -> PyResult<Vec<crate::interop::PyPlacedMesh>> {
        crate::interop::design_meshes(&self.design, self.root, deflection)
    }

    /// Extract the exact, kernel-neutral boundary representation (`Brep`) of this design
    /// in memory: analytic & NURBS surfaces, 3D curves, 2D pcurves, and full topology.
    pub fn brep(&self) -> PyResult<crate::interop::PyBrep> {
        crate::interop::design_brep(&self.design, self.root)
    }

    /// Serialize this design to STEP (ISO 10303-21) bytes in memory without touching disk.
    pub fn to_step_bytes<'py>(
        &self,
        py: Python<'py>,
    ) -> PyResult<Bound<'py, pyo3::types::PyBytes>> {
        let top = self.effective_name();
        let bytes = crate::interop::design_to_step_bytes(&self.design, self.root, &top)?;
        Ok(pyo3::types::PyBytes::new(py, &bytes))
    }

    /// Serialize this design to a UTF-8 STEP string in memory without touching disk.
    pub fn to_step_str(&self) -> PyResult<String> {
        let top = self.effective_name();
        let bytes = crate::interop::design_to_step_bytes(&self.design, self.root, &top)?;
        String::from_utf8(bytes)
            .map_err(|e| PyRuntimeError::new_err(format!("STEP output is not valid UTF-8: {e}")))
    }

    /// Serialize this design to STL bytes in memory (binary STL by default; `ascii=True`
    /// for ASCII STL) without touching disk.
    #[pyo3(signature = (deflection=0.05, ascii=false))]
    pub fn to_stl_bytes<'py>(
        &self,
        py: Python<'py>,
        deflection: f64,
        ascii: bool,
    ) -> PyResult<Bound<'py, pyo3::types::PyBytes>> {
        let bytes = crate::interop::design_to_stl_bytes(&self.design, self.root, deflection, ascii)?;
        Ok(pyo3::types::PyBytes::new(py, &bytes))
    }

    /// Export each fabricated body of a part or assembly as its own file (`<part>.stl`
    /// and/or `<part>.step`) in `out_dir`, excluding purchased fasteners and reference parts.
    /// Returns a mapping of `{part_name: written_path}` (or `{part_name.ext: path}` for `"both"`).
    #[pyo3(signature = (out_dir, format="stl", deflection=0.05, ascii=false))]
    pub fn export_parts(
        &self,
        out_dir: &str,
        format: &str,
        deflection: f64,
        ascii: bool,
    ) -> PyResult<BTreeMap<String, String>> {
        if !matches!(format, "stl" | "step" | "both") {
            return Err(PyValueError::new_err(format!(
                "unknown format `{format}`; expected \"stl\", \"step\", or \"both\""
            )));
        }
        let dir = Path::new(out_dir);
        fs::create_dir_all(dir)
            .map_err(|e| PyRuntimeError::new_err(format!("cannot create {out_dir}: {e}")))?;

        let mut backend = OcctBackend::new();
        let (_, items) = self.lower_single_or_assembly(&mut backend).map_err(|ds| {
            PyRuntimeError::new_err(render_all_mapped(&ds, &self.source_map, Style::Plain))
        })?;

        let mut written = BTreeMap::new();
        let mut seen_names: BTreeMap<String, usize> = BTreeMap::new();
        for (raw_name, _, handle) in items {
            let safe: String = raw_name
                .chars()
                .map(|c| {
                    if c.is_alphanumeric() || c == '-' || c == '_' {
                        c
                    } else {
                        '_'
                    }
                })
                .collect();
            let base = if safe.is_empty() {
                "part".to_string()
            } else {
                safe
            };
            let count = seen_names.entry(base.clone()).or_insert(0);
            *count += 1;
            let stem = if *count == 1 {
                base
            } else {
                format!("{base}-{count}")
            };

            if matches!(format, "stl" | "both") {
                let p = dir.join(format!("{stem}.stl"));
                datum_occt::write_print_stl(&mut backend, handle, &p, deflection, ascii)
                    .map_err(|e| PyRuntimeError::new_err(e.message))?;
                let key = if format == "both" {
                    format!("{stem}.stl")
                } else {
                    stem.clone()
                };
                written.insert(key, p.display().to_string());
            }
            if matches!(format, "step" | "both") {
                let p = dir.join(format!("{stem}.step"));
                backend
                    .write_step(handle, &p)
                    .map_err(|e| PyRuntimeError::new_err(e.message))?;
                let key = if format == "both" {
                    format!("{stem}.step")
                } else {
                    stem.clone()
                };
                written.insert(key, p.display().to_string());
            }
        }
        Ok(written)
    }

    /// Export this design as a parametric Fusion 360 TypeScript script via `datum-param`,
    /// preserving all tracked symbolic parameters and expressions!
    #[pyo3(signature = (out_dir, stem=None))]
    pub fn export_fusion(
        &self,
        py: Python<'_>,
        out_dir: &str,
        stem: Option<String>,
    ) -> PyResult<PyFusionExportResult> {
        let report = self.build_dependency_report(py)?;
        if report.has_internal_errors() {
            let rendered = render_all_mapped(&report.diagnostics, &self.source_map, Style::Plain);
            return Err(PyRuntimeError::new_err(format!(
                "parametric verification failed:\n{rendered}"
            )));
        }

        let model_name = self.effective_name();
        let mut compile = ParametricCompile::default();
        compile.design = Some(self.design.clone());
        compile.diagnostics = self.compile_diagnostics.clone();
        compile.root = Some(self.root);
        compile.deliverables = vec![self.root];
        compile.source = self.source_map.text.clone();
        compile.files = self.source_map.files.clone();

        let mut backend = OcctBackend::new();
        let plan = plan_deliverable(
            &self.design,
            Some(&report),
            self.root,
            &model_name,
            &mut backend,
        )
        .map_err(|ds| {
            PyRuntimeError::new_err(render_all_mapped(&ds, &self.source_map, Style::Plain))
        })?;

        let mut cx = LowerCx::new(&compile, &report, &mut backend, &model_name).map_err(|ds| {
            PyRuntimeError::new_err(render_all_mapped(&ds, &self.source_map, Style::Plain))
        })?;
        lower_deliverable(&mut cx, &plan, &DeliverableOptions::default()).map_err(|ds| {
            PyRuntimeError::new_err(render_all_mapped(&ds, &self.source_map, Style::Plain))
        })?;
        let (model, lower_diags) = cx.finish().map_err(|ds| {
            PyRuntimeError::new_err(render_all_mapped(&ds, &self.source_map, Style::Plain))
        })?;

        let target = FusionTarget;
        let opts = EmitOptions {
            stem: stem.unwrap_or_else(|| model_name.clone()),
            scope: Scope::Assembly,
            report: true,
            parameters: None,
        };
        let output_files = target
            .emit(&model, &opts)
            .map_err(|e| PyRuntimeError::new_err(format!("Fusion emit failed: {e:?}")))?;

        let dir = Path::new(out_dir);
        fs::create_dir_all(dir)
            .map_err(|e| PyRuntimeError::new_err(format!("cannot create {out_dir}: {e}")))?;

        let mut written_paths = Vec::with_capacity(output_files.len());
        for f in output_files {
            let full = dir.join(&f.path);
            if let Some(parent) = full.parent() {
                fs::create_dir_all(parent).map_err(|e| {
                    PyRuntimeError::new_err(format!("cannot create {}: {e}", parent.display()))
                })?;
            }
            fs::write(&full, f.contents.as_bytes()).map_err(|e| {
                PyRuntimeError::new_err(format!("cannot write {}: {e}", full.display()))
            })?;
            written_paths.push(full.display().to_string());
        }

        let parameters = model.params.iter().map(|p| p.name.clone()).collect();
        let structural_parameters = report.structural.iter().map(|s| s.name.clone()).collect();
        let diagnostics = lower_diags
            .iter()
            .map(|d| PyDiagnostic::from_core(d, &self.source_map))
            .collect();

        Ok(PyFusionExportResult {
            files: written_paths,
            parameters,
            structural_parameters,
            frozen_slots: report.frozen.len(),
            diagnostics,
        })
    }

    /// Map every face of the built B-rep back through construction history to the exact
    /// Python source file and line that created it.
    pub fn face_origins(&self) -> PyResult<Vec<PyFaceOrigin>> {
        let mut backend = OcctBackend::new();
        let per_body = self.collect_face_origins_with_meshes(&mut backend)?;
        Ok(per_body.into_iter().flat_map(|(_, _, _, f)| f).collect())
    }

    /// Find the face(s) at or nearest to `(x, y, z)` (in mm, or `Quantity` Lengths) on the
    /// built B-rep and map them back to the exact Python source file and line!
    #[pyo3(signature = (x, y, z, tol_mm=1e-3))]
    pub fn lookup(
        &self,
        x: &Bound<'_, PyAny>,
        y: &Bound<'_, PyAny>,
        z: &Bound<'_, PyAny>,
        tol_mm: f64,
    ) -> PyResult<Vec<PyLookupHit>> {
        let to_mm = |v: &Bound<'_, PyAny>| -> PyResult<f64> {
            let q = PyQuantity::from_py(v)?;
            if q.inner.dim == datum_core::units::Dimension::Length || q.inner.dim.is_scalar_like() {
                Ok(q.inner.value)
            } else {
                Err(PyValueError::new_err(
                    "lookup coordinates must be Length quantities or floats (mm)",
                ))
            }
        };
        let pt = [to_mm(x)?, to_mm(y)?, to_mm(z)?];

        let mut backend = OcctBackend::new();
        let per_body = self.collect_face_origins_with_meshes(&mut backend)?;

        let mut best_dist = f64::INFINITY;
        let mut hits: Vec<PyLookupHit> = Vec::new();

        for (_, _, handle, faces) in per_body {
            for face in faces {
                let cp = match backend.closest_points(
                    SubShape::Face(handle, face.face_index as u32),
                    SubShape::Point(pt),
                ) {
                    Ok(c) => c,
                    Err(_) => continue,
                };
                if cp.distance < best_dist - tol_mm {
                    best_dist = cp.distance;
                    hits.clear();
                    hits.push(PyLookupHit {
                        distance_mm: cp.distance,
                        closest_point_mm: cp.a,
                        face,
                    });
                } else if (cp.distance - best_dist).abs() <= tol_mm {
                    if cp.distance < best_dist {
                        best_dist = cp.distance;
                    }
                    hits.push(PyLookupHit {
                        distance_mm: cp.distance,
                        closest_point_mm: cp.a,
                        face,
                    });
                }
            }
        }

        hits.sort_by(|a, b| a.distance_mm.total_cmp(&b.distance_mm));
        Ok(hits)
    }

    /// Bill of Materials of all purchased standard parts in this design.
    pub fn bom(&self) -> Vec<PyBomItem> {
        let mut counts: BTreeMap<(String, String, String), usize> = BTreeMap::new();
        for sp in &self.design.standard_parts {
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
            self.design.shapes.len(),
            self.design
                .param
                .as_ref()
                .map_or(0, |r| r.params.len()),
            self.design.obligations.len(),
        )
    }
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
    Ok(PyDesign {
        name,
        design,
        root: root_id,
        emitted_roots: vec![root_id],
        source_map,
        compile_diagnostics,
        re_eval,
        datum_origin: None,
    })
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
    if parametric {
        let pc = compile_parametric(CompileInput::Source(source), target_fn, &ov);
        if let (Some(design), Some(root)) = (pc.design, pc.root) {
            let name = design
                .part_name(root)
                .map(str::to_string)
                .or_else(|| pc.model.as_ref().map(|m| m.fn_name.clone()))
                .unwrap_or_else(|| "design".to_string());
            let source_map = SourceMap::new("<datum>", pc.source, pc.files);
            let emitted_roots = if pc.deliverables.is_empty() {
                vec![root]
            } else {
                pc.deliverables
            };
            return Ok(PyDesign {
                name,
                design,
                root,
                emitted_roots,
                source_map,
                compile_diagnostics: pc.diagnostics,
                re_eval: None,
                datum_origin: None,
            });
        }
    }
    let res = compile_up_to_with_overrides(source, Phase::Check, &ov);
    let source_map = res.source_map("<datum>");
    let emitted_roots: Vec<ShapeId> = res.emits.iter().filter_map(|e| e.shape).collect();
    let root = emitted_roots.first().copied().unwrap_or(ShapeId(0));
    let emitted_roots = if emitted_roots.is_empty() {
        vec![root]
    } else {
        emitted_roots
    };
    let name = res.part_name().unwrap_or("design").to_string();
    let design = res.design.unwrap_or_default();
    Ok(PyDesign {
        name,
        design,
        root,
        emitted_roots,
        source_map,
        compile_diagnostics: res.diagnostics,
        re_eval: None,
        datum_origin: None,
    })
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
    let p = Path::new(path);
    let mut ov = BTreeMap::new();
    if let Some(map) = overrides {
        for (k, v) in map {
            ov.insert(k, PyQuantity::from_py(v.bind(py))?.inner);
        }
    }
    if parametric {
        let pc = compile_parametric(CompileInput::Path(p), target_fn, &ov);
        if let (Some(design), Some(root)) = (pc.design, pc.root) {
            let name = design
                .part_name(root)
                .map(str::to_string)
                .or_else(|| pc.model.as_ref().map(|m| m.fn_name.clone()))
                .unwrap_or_else(|| path.to_string());
            let source_map = SourceMap::new(path, pc.source, pc.files);
            let emitted_roots = if pc.deliverables.is_empty() {
                vec![root]
            } else {
                pc.deliverables
            };
            return Ok(PyDesign {
                name,
                design,
                root,
                emitted_roots,
                source_map,
                compile_diagnostics: pc.diagnostics,
                re_eval: None,
                datum_origin: None,
            });
        }
    }
    let res = compile_path_up_to_with_overrides(p, Phase::Check, &ov);
    let source_map = res.source_map(path);
    let emitted_roots: Vec<ShapeId> = res.emits.iter().filter_map(|e| e.shape).collect();
    let root = emitted_roots.first().copied().unwrap_or(ShapeId(0));
    let emitted_roots = if emitted_roots.is_empty() {
        vec![root]
    } else {
        emitted_roots
    };
    let name = res.part_name().unwrap_or(path).to_string();
    let design = res.design.unwrap_or_default();
    Ok(PyDesign {
        name,
        design,
        root,
        emitted_roots,
        source_map,
        compile_diagnostics: res.diagnostics,
        re_eval: None,
        datum_origin: None,
    })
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

fn shape_kind_label(kind: &ShapeKind) -> String {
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

fn describe_surface(s: &FaceSurface) -> (String, String) {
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
