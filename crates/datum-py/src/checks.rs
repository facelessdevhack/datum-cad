//! Composable, structured assembly checks (`CollisionCheckReport`,
//! `RetentionCheckReport`, `InsertionCheckReport`, `AccessibilityCheckReport`,
//! `MotionCheckReport`) sharing a single cached [`OcctBackend`] per [`PyDesign`].
//!
//! Each check mirrors `datum assembly`'s analysis views (`mechanism::check_view` /
//! `mechanism::retention_view` when printed threads are present) and runs with the
//! Python GIL released (`py.detach`).

use datum_core::accessibility::{self, AccessibilityReport, Reach};
use datum_core::assembly::{
    self, member_display_names, AssemblyGraph, ClaimKind, LooseReport, SolveResult,
};
use datum_core::assembly_collision::{
    self, CollisionReport, PairFilter, SpringObstacle,
};
use datum_core::bodies;
use datum_core::diag::{render_all_mapped, Diagnostic, Style};
use datum_core::discharge::Status;
use datum_core::insertion::{self, HardwareKind, InsertionOrder, OrderOutcome};
use datum_core::ir::Design;
use datum_core::mechanism;
use datum_core::motion_check::{self, MotionReport, Nearest, Shown};
use datum_core::retention::{self, RetentionReport};
use datum_occt::OcctBackend;
use pyo3::prelude::*;

use crate::design::PyDiagnostic;
use crate::session::DesignShared;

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

#[pyclass(name = "HardwareCollisionInfo", module = "datum._native", from_py_object)]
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

#[pyclass(name = "CollisionCheckReport", module = "datum._native", from_py_object)]
#[derive(Clone, Debug)]
pub struct PyCollisionCheckReport {
    #[pyo3(get)]
    pub passed: bool,
    #[pyo3(get)]
    pub has_collision: bool,
    #[pyo3(get)]
    pub pairs: Vec<PyCollisionPairInfo>,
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
// 2. Retention check report types
// ---------------------------------------------------------------------------

#[pyclass(name = "LoosePartInfo", module = "datum._native", from_py_object)]
#[derive(Clone, Debug)]
pub struct PyLoosePartInfo {
    #[pyo3(get)]
    pub name: String,
    #[pyo3(get)]
    pub reason: String,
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

#[pyclass(name = "RetentionCheckReport", module = "datum._native", from_py_object)]
#[derive(Clone, Debug)]
pub struct PyRetentionCheckReport {
    #[pyo3(get)]
    pub passed: bool,
    #[pyo3(get)]
    pub disconnected: Vec<String>,
    #[pyo3(get)]
    pub loose: Vec<PyLoosePartInfo>,
    #[pyo3(get)]
    pub claims: Vec<PyRetentionClaimInfo>,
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

#[pyclass(name = "InsertionCheckReport", module = "datum._native", from_py_object)]
#[derive(Clone, Debug)]
pub struct PyInsertionCheckReport {
    #[pyo3(get)]
    pub passed: bool,
    /// `"ORDERED"`, `"BLOCKED"`, or `"INDETERMINATE"`.
    #[pyo3(get)]
    pub outcome: String,
    #[pyo3(get)]
    pub order: Vec<String>,
    #[pyo3(get)]
    pub blocked: Vec<String>,
    #[pyo3(get)]
    pub steps: Vec<PyInsertionStepInfo>,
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
    #[pyo3(get)]
    pub fastener: String,
    #[pyo3(get)]
    pub part_a: String,
    #[pyo3(get)]
    pub part_b: String,
    #[pyo3(get)]
    pub status: String,
    #[pyo3(get)]
    pub reachable: bool,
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

#[pyclass(name = "AccessibilityCheckReport", module = "datum._native", from_py_object)]
#[derive(Clone, Debug)]
pub struct PyAccessibilityCheckReport {
    #[pyo3(get)]
    pub passed: bool,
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
    pub joint: String,
    /// Lower sweep bound in canonical joint units (mm or rad).
    #[pyo3(get)]
    pub lo: f64,
    /// Upper sweep bound in canonical joint units (mm or rad).
    #[pyo3(get)]
    pub hi: f64,
    #[pyo3(get)]
    pub samples: usize,
    #[pyo3(get)]
    pub status: String,
    #[pyo3(get)]
    pub colliding_pairs: Vec<PyMotionPairInfo>,
    #[pyo3(get)]
    pub gaps: Vec<PyMotionGapInfo>,
    #[pyo3(get)]
    pub out_of_range: Vec<String>,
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
    #[pyo3(get)]
    pub passed: bool,
    #[pyo3(get)]
    pub status: String,
    #[pyo3(get)]
    pub independent_dofs: usize,
    #[pyo3(get)]
    pub unswept: Vec<String>,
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

fn order_outcome_label(outcome: OrderOutcome) -> &'static str {
    match outcome {
        OrderOutcome::Ordered => "ORDERED",
        OrderOutcome::Blocked => "BLOCKED",
        OrderOutcome::Indeterminate => "INDETERMINATE",
    }
}

fn extract_motion_overlap_mm3(detail: &str) -> Option<f64> {
    let marker = "mm³ overlap";
    let end = detail.find(marker)?;
    let prefix = &detail[..end];
    let start = prefix.rfind('(')?.checked_add(1)?;
    prefix[start..].trim().parse::<f64>().ok()
}

fn append_rendered(diag_text: String, lines: &[String]) -> String {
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

pub(crate) fn run_retention(
    shared: &DesignShared,
    scoped: &Design,
    graph: &AssemblyGraph,
    solved: &SolveResult,
    names: &[String],
    backend: &mut OcctBackend,
) -> (PyRetentionCheckReport, LooseReport, RetentionReport) {
    let mut loose = assembly::loose_parts(scoped, graph, solved);
    let body_loose =
        bodies::loose_bodies(scoped, graph, solved, &[], &loose, &mut |pts| {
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
        lines.push(format!("FAIL: part `{name}` is disconnected from the assembly"));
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
        let status = c.status.tag().to_string();
        let blockers: Vec<String> = c
            .blockers
            .iter()
            .map(|&b| member_name(names, b))
            .collect();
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
            part,
            kind,
            status,
            blockers,
            holder,
            detail: c.detail.clone(),
        });
    }

    let mut rests = Vec::with_capacity(ret.rests.len());
    for r in &ret.rests {
        let part = member_name(names, r.member);
        let support = member_name(names, r.support);
        let status = r.status.tag().to_string();
        lines.push(format!(
            "rest [{status}]: `{part}` on `{support}` — {}",
            r.detail
        ));
        rests.push(PyRestContactInfo {
            part,
            support,
            status,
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

pub(crate) fn run_insertion(
    shared: &DesignShared,
    scoped: &Design,
    graph: &AssemblyGraph,
    solved: &SolveResult,
    names: &[String],
    backend: &mut OcctBackend,
) -> (PyInsertionCheckReport, InsertionOrder) {
    let view = (!scoped.threads.is_empty()).then(|| mechanism::check_view(scoped));
    let active = view.as_ref().unwrap_or(scoped);
    let order = insertion::solve_order(active, graph, solved, backend);

    let outcome = order_outcome_label(order.outcome).to_string();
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
                Some(b) => format!("{hw_label} blocked by `{}`: {}", member_name(names, b), sh.why),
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
        lines.push(format!("insertion order: {}", order_names.join(" -> ")));
    } else {
        lines.push(format!("insertion order {}: {}", outcome, order.detail));
    }
    for sh in &stuck_hardware {
        lines.push(format!("stuck hardware: {sh}"));
    }

    let diag_text = render_all_mapped(&core_warnings, &shared.source_map, Style::Plain);
    let rendered = append_rendered(diag_text, &lines);

    let py_report = PyInsertionCheckReport {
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
) -> (PyAccessibilityCheckReport, AccessibilityReport, Vec<Diagnostic>) {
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

pub(crate) fn run_motion(
    shared: &DesignShared,
    scoped: &Design,
    graph: &AssemblyGraph,
    names: &[String],
    backend: &mut OcctBackend,
    steps: usize,
) -> (PyMotionCheckReport, MotionReport) {
    let view = (!scoped.threads.is_empty()).then(|| mechanism::check_view(scoped));
    let active = view.as_ref().unwrap_or(scoped);
    let motion = if steps > 0 {
        motion_check::check_motion_with_poses::<datum_core::geom::StubBackend>(
            active, scoped, graph, backend, None, steps,
        )
    } else {
        motion_check::check_motion_in_view(active, scoped, graph, backend)
    };

    let status = motion.status().tag().to_string();
    let passed = motion.status() == Status::Pass;
    let mut lines = Vec::new();
    let mut core_diags = Vec::new();

    if let Some(err) = &motion.error {
        let msg = format!("motion INDETERMINATE: {err}");
        lines.push(msg.clone());
        core_diags.push(Diagnostic::warning(msg, datum_core::span::Span::new(0, 0)));
    }

    let mut unswept = Vec::new();
    for &j in motion.unswept.iter().chain(&motion.unswept_free) {
        let label = scoped
            .mech_joints
            .get(j)
            .map(|spec| format!("{} #{j}", spec.kind.form()))
            .unwrap_or_else(|| format!("joint #{j}"));
        if !unswept.contains(&label) {
            unswept.push(label);
        }
    }

    let mut sweeps = Vec::with_capacity(motion.sweeps.len());
    for s in &motion.sweeps {
        let spec = &scoped.mech_joints[s.joint];
        let shown = Shown::of(scoped, s.joint);
        let joint_label = format!("{} #{}", spec.kind.form(), s.joint);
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
            sweep_status,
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
            let jspec = &scoped.mech_joints[j_idx];
            let msg = format!(
                "{} #{} reaches {} (out of range) at driver {}",
                jspec.kind.form(),
                j_idx,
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

pub(crate) fn check_collisions_on(
    shared: &DesignShared,
    backend: &mut OcctBackend,
    exhaustive: bool,
) -> PyCollisionCheckReport {
    let scoped = shared.design.scoped_to(shared.root);
    let graph = assembly::build_graph_for(&scoped, shared.root);
    let names = member_display_names(&scoped, &graph);
    run_collisions(shared, &scoped, &graph, &names, backend, exhaustive).0
}

pub(crate) fn check_retention_on(
    shared: &DesignShared,
    backend: &mut OcctBackend,
) -> PyRetentionCheckReport {
    let scoped = shared.design.scoped_to(shared.root);
    let graph = assembly::build_graph_for(&scoped, shared.root);
    let solved = assembly::solve(&scoped, &graph);
    let names = member_display_names(&scoped, &graph);
    run_retention(shared, &scoped, &graph, &solved, &names, backend).0
}

pub(crate) fn check_insertion_on(
    shared: &DesignShared,
    backend: &mut OcctBackend,
) -> PyInsertionCheckReport {
    let scoped = shared.design.scoped_to(shared.root);
    let graph = assembly::build_graph_for(&scoped, shared.root);
    let solved = assembly::solve(&scoped, &graph);
    let names = member_display_names(&scoped, &graph);
    run_insertion(shared, &scoped, &graph, &solved, &names, backend).0
}

pub(crate) fn check_accessibility_on(
    shared: &DesignShared,
    backend: &mut OcctBackend,
    in_order: bool,
) -> PyAccessibilityCheckReport {
    let scoped = shared.design.scoped_to(shared.root);
    let graph = assembly::build_graph_for(&scoped, shared.root);
    let solved = assembly::solve(&scoped, &graph);
    let names = member_display_names(&scoped, &graph);
    run_accessibility(shared, &scoped, &graph, &solved, &names, backend, None, in_order).0
}

pub(crate) fn check_motion_on(
    shared: &DesignShared,
    backend: &mut OcctBackend,
    steps: usize,
) -> PyMotionCheckReport {
    let scoped = shared.design.scoped_to(shared.root);
    let graph = assembly::build_graph_for(&scoped, shared.root);
    let names = member_display_names(&scoped, &graph);
    run_motion(shared, &scoped, &graph, &names, backend, steps).0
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
            locals.set_item("clean", Py::new(py, clean).unwrap()).unwrap();
            locals.set_item("colliding", Py::new(py, colliding).unwrap()).unwrap();
            locals.set_item("sliding", Py::new(py, sliding).unwrap()).unwrap();
            locals.set_item("loose_asm", Py::new(py, loose_asm).unwrap()).unwrap();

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
            locals.set_item("mod", Py::new(py, module).unwrap()).unwrap();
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
}
