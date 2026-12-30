//! High-level 1-call geometry & history audits:
//!
//! - **Wall thickness audit** (`Body.thin_walls`, `Design.thin_walls`, `Design.audit_walls`,
//!   `datum.thin_walls`, `datum.audit_walls`): AABB-filtered exact B-rep face-pair wall
//!   measurement with opposing-normal and BVH midpoint-in-solid verification, returning exact
//!   `file:line` provenance for both walls.
//! - **No-op operation audit** (`Body.audit_noops`, `Design.audit_noops`,
//!   `DesignHistory.audit_noops`, `datum.audit_noops`): detects silent zero-effect cuts,
//!   booleans, and modifiers across the construction history DAG.

use std::collections::{BTreeMap, BTreeSet};
use std::fmt::Write as _;
use std::sync::Arc;

use datum_core::geom::display::{FaceSurface, PlacedMesh, SubShape};
use datum_core::geom::{GeometryBackend, Handle};
use datum_core::ir::{ShapeId, ShapeKind};
use pyo3::exceptions::{PyKeyError, PyRuntimeError, PyTypeError, PyValueError};
use pyo3::prelude::*;
use pyo3::types::PyList;

use crate::bvh::{BvhTriHit, MeshBvh};
use crate::design::{PyDesign, PyFaceOrigin};
use crate::history::{is_volume_modifying_kind, PyDesignHistory, PyHistoryNode};
use crate::interop::{check_deflection, transform_face_surface};
use crate::queries::outward_normal_on_face;
use crate::session::{
    lock_session, DesignShared, LoweredSession, PyBody, SharedSession, DEFAULT_DEFLECTION,
};

/// Minimum wall distance below which two faces are treated as touching / adjacent (mm).
const TOUCH_TOL_MM: f64 = 1e-4;

/// Cosine threshold for opposing outward normals (`cos(120°) = -0.5`): rejects 90° corner
/// fillets/chamfers (`dot ≈ 0`) while admitting parallel and gently tapered walls.
const OPPOSING_COS: f64 = -0.5;

/// Three irrational-ratio unit directions used for majority-vote ray-parity point-in-solid
/// classification on the cached triangle BVH.
const PARITY_DIRS: [[f64; 3]; 3] = [
    [0.371_390_676_354_103_7, 0.557_086_014_531_155_6, 0.742_781_352_708_207_4],
    [0.801_783_725_737_273_2, -0.534_522_483_824_848_8, 0.267_261_241_912_424_4],
    [-0.294_883_912_309_794_3, 0.442_325_868_464_691_4, -0.847_392_399_133_952],
];

// ---------------------------------------------------------------------------
// Python-facing classes: ThinWallInfo & WallAuditReport
// ---------------------------------------------------------------------------

/// One thin-wall finding between two opposing faces of a solid body, with exact witness
/// points, outward normals, and source `file:line` provenance for both faces.
#[pyclass(name = "ThinWallInfo", module = "datum._native", from_py_object)]
#[derive(Clone, Debug)]
pub struct PyThinWallInfo {
    #[pyo3(get)]
    pub body: String,
    #[pyo3(get)]
    pub thickness_mm: f64,
    #[pyo3(get)]
    pub point_a_mm: Vec<f64>,
    #[pyo3(get)]
    pub point_b_mm: Vec<f64>,
    #[pyo3(get)]
    pub normal_a: Vec<f64>,
    #[pyo3(get)]
    pub normal_b: Vec<f64>,
    #[pyo3(get)]
    pub face_index_a: usize,
    #[pyo3(get)]
    pub face_index_b: usize,
    #[pyo3(get)]
    pub face_a_origin: Option<PyFaceOrigin>,
    #[pyo3(get)]
    pub face_b_origin: Option<PyFaceOrigin>,
}

fn origin_label(origin: Option<&PyFaceOrigin>, face_index: usize) -> String {
    origin
        .filter(|o| !o.file.is_empty() && o.line > 0)
        .map(|o| {
            let short = std::path::Path::new(&o.file)
                .file_name()
                .and_then(|n| n.to_str())
                .unwrap_or(&o.file);
            format!("{short}:{} ({})", o.line, o.shape_kind)
        })
        .unwrap_or_else(|| format!("face#{face_index}"))
}

#[pymethods]
impl PyThinWallInfo {
    fn __repr__(&self) -> String {
        format!(
            "ThinWallInfo(body={:?}, thickness={:.3} mm, a={}, b={})",
            self.body,
            self.thickness_mm,
            origin_label(self.face_a_origin.as_ref(), self.face_index_a),
            origin_label(self.face_b_origin.as_ref(), self.face_index_b),
        )
    }
}

/// Summary report returned by `Design.audit_walls(...)` / `datum.audit_walls(...)`.
#[pyclass(name = "WallAuditReport", module = "datum._native", from_py_object)]
#[derive(Clone, Debug)]
pub struct PyWallAuditReport {
    #[pyo3(get)]
    pub passed: bool,
    #[pyo3(get)]
    pub min_mm: f64,
    #[pyo3(get)]
    pub worst_thickness_mm: Option<f64>,
    #[pyo3(get)]
    pub bodies_checked: usize,
    #[pyo3(get)]
    pub findings: Vec<PyThinWallInfo>,
    #[pyo3(get)]
    pub rendered: String,
}

#[pymethods]
impl PyWallAuditReport {
    fn __len__(&self) -> usize {
        self.findings.len()
    }

    fn __iter__(&self, py: Python<'_>) -> PyResult<Py<PyAny>> {
        let list = PyList::new(py, self.findings.clone())?;
        Ok(list.try_iter()?.into_any().unbind())
    }

    fn __repr__(&self) -> String {
        match self.worst_thickness_mm {
            Some(w) => format!(
                "WallAuditReport(passed={}, min_mm={:.2}, findings={}, worst={:.3} mm)",
                self.passed,
                self.min_mm,
                self.findings.len(),
                w
            ),
            None => format!(
                "WallAuditReport(passed={}, min_mm={:.2}, findings=0)",
                self.passed, self.min_mm
            ),
        }
    }
}

// ---------------------------------------------------------------------------
// Python-facing classes: NoopFinding & NoopAuditReport
// ---------------------------------------------------------------------------

/// One silent no-op boolean or modifier discovered by `audit_noops()`.
#[pyclass(name = "NoopFinding", module = "datum._native", from_py_object)]
#[derive(Clone)]
pub struct PyNoopFinding {
    #[pyo3(get)]
    pub body: Option<String>,
    #[pyo3(get)]
    pub shape_id: usize,
    #[pyo3(get)]
    pub kind: String,
    #[pyo3(get)]
    pub detail: String,
    #[pyo3(get)]
    pub volume_delta_mm3: f64,
    #[pyo3(get)]
    pub file: Option<String>,
    #[pyo3(get)]
    pub line: Option<usize>,
    #[pyo3(get)]
    pub column: Option<usize>,
    #[pyo3(get)]
    pub source_line: Option<String>,
    #[pyo3(get)]
    pub node: PyHistoryNode,
}

#[pymethods]
impl PyNoopFinding {
    fn __repr__(&self) -> String {
        let loc = match (self.file.as_deref(), self.line) {
            (Some(f), Some(l)) => {
                let short = std::path::Path::new(f)
                    .file_name()
                    .and_then(|n| n.to_str())
                    .unwrap_or(f);
                format!("{short}:{l}")
            }
            _ => format!("#{}", self.shape_id),
        };
        format!(
            "NoopFinding(body={:?}, kind={:?}, delta={:.4} mm³, at={})",
            self.body, self.kind, self.volume_delta_mm3, loc
        )
    }
}

/// Summary report returned by `Design.audit_noops(...)`, `Body.audit_noops(...)`,
/// `DesignHistory.audit_noops(...)`, and `datum.audit_noops(...)`.
#[pyclass(name = "NoopAuditReport", module = "datum._native", from_py_object)]
#[derive(Clone)]
pub struct PyNoopAuditReport {
    #[pyo3(get)]
    pub passed: bool,
    #[pyo3(get)]
    pub tol_mm3: f64,
    #[pyo3(get)]
    pub checked_count: usize,
    #[pyo3(get)]
    pub findings: Vec<PyNoopFinding>,
    #[pyo3(get)]
    pub rendered: String,
}

#[pymethods]
impl PyNoopAuditReport {
    fn __len__(&self) -> usize {
        self.findings.len()
    }

    fn __iter__(&self, py: Python<'_>) -> PyResult<Py<PyAny>> {
        let list = PyList::new(py, self.findings.clone())?;
        Ok(list.try_iter()?.into_any().unbind())
    }

    fn __repr__(&self) -> String {
        format!(
            "NoopAuditReport(passed={}, checked={}, findings={})",
            self.passed,
            self.checked_count,
            self.findings.len()
        )
    }
}

// ---------------------------------------------------------------------------
// Math & geometry helpers
// ---------------------------------------------------------------------------

fn dot3(a: [f64; 3], b: [f64; 3]) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}

fn normalize3(v: [f64; 3]) -> Option<[f64; 3]> {
    let l = dot3(v, v).sqrt();
    if l.is_finite() && l > 1e-12 {
        Some([v[0] / l, v[1] / l, v[2] / l])
    } else {
        None
    }
}

fn aabb_min_distance(a_min: [f64; 3], a_max: [f64; 3], b_min: [f64; 3], b_max: [f64; 3]) -> f64 {
    let mut sq = 0.0_f64;
    for k in 0..3 {
        let gap = if a_max[k] < b_min[k] {
            b_min[k] - a_max[k]
        } else if b_max[k] < a_min[k] {
            a_min[k] - b_max[k]
        } else {
            0.0
        };
        sq += gap * gap;
    }
    sq.sqrt()
}

/// Majority-vote ray-parity inside-solid test on a closed body's cached triangle BVH.
fn point_inside_bvh(placed: &PlacedMesh, bvh: &MeshBvh, world_pt: [f64; 3]) -> bool {
    let local_pt = placed.at.inverse().apply(world_pt);
    let mut hits: Vec<BvhTriHit> = Vec::with_capacity(16);
    let mut inside_votes = 0usize;

    for dir in PARITY_DIRS {
        hits.clear();
        bvh.ray_all(&placed.mesh, local_pt, dir, f64::INFINITY, &mut hits);
        hits.sort_by(|a, b| a.t.total_cmp(&b.t));

        // Deduplicate shared-edge hits at identical ray parameter `t`.
        let mut unique = 0usize;
        let mut prev_t = f64::NEG_INFINITY;
        for h in &hits {
            if h.t > 1e-7 && (h.t - prev_t) > 1e-5 {
                unique += 1;
                prev_t = h.t;
            }
        }
        if unique % 2 == 1 {
            inside_votes += 1;
        }
    }
    inside_votes >= 2
}

/// True when `mid` lies inside the closed solid (including when `closest_points` selects
/// endpoints on a shared top/bottom cap plane, where `mid` sits right on that boundary
/// face and nudging slightly inward along `-face_normal` lands strictly inside the solid).
fn midpoint_in_solid(placed: &PlacedMesh, bvh: &MeshBvh, mid: [f64; 3], span_d: f64) -> bool {
    if point_inside_bvh(placed, bvh, mid) {
        return true;
    }
    let local_mid = placed.at.inverse().apply(mid);
    let Some((tri_idx, u, v)) = bvh.nearest_triangle(&placed.mesh, local_mid) else {
        return false;
    };
    let mesh = &placed.mesh;
    let Some(&[i0, i1, i2]) = mesh.tris.get(tri_idx) else {
        return false;
    };
    let (Some(&p0), Some(&p1), Some(&p2)) = (
        mesh.positions.get(i0 as usize),
        mesh.positions.get(i1 as usize),
        mesh.positions.get(i2 as usize),
    ) else {
        return false;
    };
    let w = (1.0 - u - v).max(0.0);
    let near_local = [
        w * p0[0] as f64 + u * p1[0] as f64 + v * p2[0] as f64,
        w * p0[1] as f64 + u * p1[1] as f64 + v * p2[1] as f64,
        w * p0[2] as f64 + u * p1[2] as f64 + v * p2[2] as f64,
    ];
    let dist = ((local_mid[0] - near_local[0]).powi(2)
        + (local_mid[1] - near_local[1]).powi(2)
        + (local_mid[2] - near_local[2]).powi(2))
    .sqrt();
    if dist > 1e-2 {
        return false;
    }
    let Some(f_idx) = mesh.tri_face.get(tri_idx).map(|&f| f as usize) else {
        return false;
    };
    let Some(n_cap) = outward_normal_on_face(placed, f_idx, mid, Some((tri_idx, u, v))) else {
        return false;
    };
    let eps = (0.05 * span_d).clamp(1e-3, 0.25);
    let nudged = [
        mid[0] - eps * n_cap[0],
        mid[1] - eps * n_cap[1],
        mid[2] - eps * n_cap[2],
    ];
    point_inside_bvh(placed, bvh, nudged)
}

/// Quantize a direction vector into an antipodal-invariant bucket so opposite faces from
/// the same source node along distinct wall axes (e.g. a thin box's X wall vs Y wall) are
/// preserved separately, while split seam faces along the same wall normal deduplicate.
fn direction_bucket(u: [f64; 3]) -> [i32; 3] {
    // Canonicalize sign so `u` and `-u` map to the same bucket.
    let sign = if u[0].abs() > 1e-6 {
        u[0].signum()
    } else if u[1].abs() > 1e-6 {
        u[1].signum()
    } else {
        u[2].signum()
    };
    [
        (u[0] * sign * 4.0).round() as i32,
        (u[1] * sign * 4.0).round() as i32,
        (u[2] * sign * 4.0).round() as i32,
    ]
}

#[derive(Clone, Debug, PartialEq, Eq, PartialOrd, Ord)]
struct FeatureKey {
    file: String,
    line: usize,
    shape_id: usize,
    fallback_face: usize,
}

fn feature_key(origin: Option<&PyFaceOrigin>, face_idx: usize) -> FeatureKey {
    match origin {
        Some(o) => FeatureKey {
            file: o.file.clone(),
            line: o.line,
            shape_id: o.shape_id,
            fallback_face: 0,
        },
        None => FeatureKey {
            file: String::new(),
            line: 0,
            shape_id: 0,
            fallback_face: face_idx,
        },
    }
}

#[derive(Clone, Debug, PartialEq, Eq, PartialOrd, Ord)]
struct WallGroupKey {
    a: FeatureKey,
    b: FeatureKey,
    dir_bucket: [i32; 3],
}

// ---------------------------------------------------------------------------
// Core wall-thickness detector (GIL-free)
// ---------------------------------------------------------------------------

struct WallBodyItem {
    name: String,
    shape_id: Option<ShapeId>,
    handle: Handle,
}

fn validate_min_mm(min_mm: f64) -> PyResult<f64> {
    if !min_mm.is_finite() || min_mm <= 0.0 {
        return Err(PyValueError::new_err(format!(
            "min_mm must be finite and positive, got {min_mm}"
        )));
    }
    Ok(min_mm)
}

fn validate_tol_mm3(tol_mm3: f64) -> PyResult<f64> {
    if !tol_mm3.is_finite() || tol_mm3 < 0.0 {
        return Err(PyValueError::new_err(format!(
            "tol_mm3 must be finite and non-negative, got {tol_mm3}"
        )));
    }
    Ok(tol_mm3)
}

fn analyze_body_thin_walls(
    shared: &DesignShared,
    sess: &mut LoweredSession,
    item: &WallBodyItem,
    min_mm: f64,
    deflection: f64,
) -> Result<Vec<PyThinWallInfo>, String> {
    let (placed, bvh) = sess.bvh_for(item.handle, deflection)?;
    let n_faces = placed.mesh.faces.len();
    if n_faces < 2 {
        return Ok(Vec::new());
    }
    let origins = sess.face_origins_for(shared, &item.name, item.shape_id, item.handle)?;

    // Build tight world-space per-face AABBs from display mesh triangles and record planar
    // face outward normals for fast O(1) rejection before touching the B-rep kernel.
    let mut face_min = vec![[f64::INFINITY; 3]; n_faces];
    let mut face_max = vec![[f64::NEG_INFINITY; 3]; n_faces];
    let mut face_has_tris = vec![false; n_faces];

    for (t_idx, tri) in placed.mesh.tris.iter().enumerate() {
        let f_idx = placed.mesh.tri_face.get(t_idx).copied().unwrap_or(0) as usize;
        if f_idx >= n_faces {
            continue;
        }
        face_has_tris[f_idx] = true;
        for &vi in tri {
            if let Some(&p) = placed.mesh.positions.get(vi as usize) {
                let wp = placed.at.apply([p[0] as f64, p[1] as f64, p[2] as f64]);
                for k in 0..3 {
                    face_min[f_idx][k] = face_min[f_idx][k].min(wp[k]);
                    face_max[f_idx][k] = face_max[f_idx][k].max(wp[k]);
                }
            }
        }
    }

    let planar_normals: Vec<Option<[f64; 3]>> = placed
        .mesh
        .faces
        .iter()
        .map(|f| match transform_face_surface(&f.surface, &placed.at) {
            FaceSurface::Plane { normal, .. } => normalize3(normal),
            _ => None,
        })
        .collect();

    // Group candidate findings by canonical feature-origin pair + chord axis so split seam
    // faces deduplicate to their thinnest witness while distinct walls stay separate.
    let mut grouped: BTreeMap<WallGroupKey, PyThinWallInfo> = BTreeMap::new();

    for i in 0..n_faces {
        if !face_has_tris[i] {
            continue;
        }
        for j in (i + 1)..n_faces {
            if !face_has_tris[j] {
                continue;
            }
            if aabb_min_distance(face_min[i], face_max[i], face_min[j], face_max[j]) >= min_mm {
                continue;
            }
            if let (Some(na), Some(nb)) = (planar_normals[i], planar_normals[j]) {
                if dot3(na, nb) > OPPOSING_COS {
                    continue;
                }
            }

            let (Ok(fi), Ok(fj)) = (u32::try_from(i), u32::try_from(j)) else {
                continue;
            };
            let Ok(cp) = sess
                .backend
                .closest_points(SubShape::Face(item.handle, fi), SubShape::Face(item.handle, fj))
            else {
                continue;
            };
            let d = cp.distance;
            if !d.is_finite() || d <= TOUCH_TOL_MM || d >= min_mm {
                continue;
            }

            let chord = [cp.b[0] - cp.a[0], cp.b[1] - cp.a[1], cp.b[2] - cp.a[2]];
            let Some(u) = normalize3(chord) else {
                continue;
            };

            let Some(na) = outward_normal_on_face(&placed, i, cp.a, None) else {
                continue;
            };
            let Some(nb) = outward_normal_on_face(&placed, j, cp.b, None) else {
                continue;
            };

            // Real wall: outward normals point away from each other and away from the solid
            // span connecting `cp.a` to `cp.b`, AND the midpoint lies inside the solid.
            if dot3(na, u) >= OPPOSING_COS
                || dot3(nb, u) <= -OPPOSING_COS
                || dot3(na, nb) >= OPPOSING_COS
            {
                continue;
            }

            let mid = [
                0.5 * (cp.a[0] + cp.b[0]),
                0.5 * (cp.a[1] + cp.b[1]),
                0.5 * (cp.a[2] + cp.b[2]),
            ];
            if !midpoint_in_solid(&placed, &bvh, mid, d) {
                continue;
            }

            let oa = origins.get(i).cloned();
            let ob = origins.get(j).cloned();
            let ka = feature_key(oa.as_ref(), i);
            let kb = feature_key(ob.as_ref(), j);
            let (gk_a, gk_b) = if ka <= kb { (ka, kb) } else { (kb, ka) };
            let gkey = WallGroupKey {
                a: gk_a,
                b: gk_b,
                dir_bucket: direction_bucket(u),
            };

            let candidate = PyThinWallInfo {
                body: item.name.clone(),
                thickness_mm: d,
                point_a_mm: cp.a.to_vec(),
                point_b_mm: cp.b.to_vec(),
                normal_a: na.to_vec(),
                normal_b: nb.to_vec(),
                face_index_a: i,
                face_index_b: j,
                face_a_origin: oa,
                face_b_origin: ob,
            };

            match grouped.get(&gkey) {
                Some(prev) if prev.thickness_mm <= candidate.thickness_mm => {}
                _ => {
                    grouped.insert(gkey, candidate);
                }
            }
        }
    }

    let mut findings: Vec<PyThinWallInfo> = grouped.into_values().collect();
    findings.sort_by(|a, b| {
        a.thickness_mm
            .total_cmp(&b.thickness_mm)
            .then_with(|| a.face_index_a.cmp(&b.face_index_a))
            .then_with(|| a.face_index_b.cmp(&b.face_index_b))
    });
    Ok(findings)
}

fn render_wall_report(
    passed: bool,
    min_mm: f64,
    bodies_checked: usize,
    findings: &[PyThinWallInfo],
) -> String {
    let mut out = String::new();
    let _ = writeln!(
        out,
        "Wall audit (min={:.2} mm): {} ({} body/bodies checked, {} thin wall(s))",
        min_mm,
        if passed { "PASS" } else { "FAIL" },
        bodies_checked,
        findings.len()
    );
    for (idx, w) in findings.iter().enumerate() {
        let _ = writeln!(
            out,
            "  #{:<2} {:<16} thickness={:>6.3} mm  {} <-> {}",
            idx + 1,
            w.body,
            w.thickness_mm,
            origin_label(w.face_a_origin.as_ref(), w.face_index_a),
            origin_label(w.face_b_origin.as_ref(), w.face_index_b),
        );
    }
    out
}

fn render_noop_report(
    passed: bool,
    tol_mm3: f64,
    checked_count: usize,
    findings: &[PyNoopFinding],
) -> String {
    let mut out = String::new();
    let _ = writeln!(
        out,
        "No-op audit (tol={:.4} mm³): {} ({} operation(s) checked, {} no-op(s))",
        tol_mm3,
        if passed { "PASS" } else { "FAIL" },
        checked_count,
        findings.len()
    );
    for (idx, f) in findings.iter().enumerate() {
        let loc = match (f.file.as_deref(), f.line) {
            (Some(file), Some(line)) => {
                let short = std::path::Path::new(file)
                    .file_name()
                    .and_then(|n| n.to_str())
                    .unwrap_or(file);
                format!("{short}:{line}")
            }
            _ => format!("#{}", f.shape_id),
        };
        let body = f.body.as_deref().unwrap_or("<shared>");
        let _ = writeln!(
            out,
            "  #{:<2} {:<16} {:<14} delta={:>+8.4} mm³  {}",
            idx + 1,
            body,
            f.kind,
            f.volume_delta_mm3,
            loc
        );
    }
    out
}

// ---------------------------------------------------------------------------
// Core no-op detector (GIL-free)
// ---------------------------------------------------------------------------

fn audit_noops_nodes(
    nodes: &[PyHistoryNode],
    tol_mm3: f64,
) -> Result<PyNoopAuditReport, String> {
    let mut checked_count = 0usize;
    let mut findings = Vec::new();

    for node in nodes {
        let Some(shape) = node.shared.design.shapes.get(node.shape_id.0) else {
            continue;
        };
        if !is_volume_modifying_kind(&shape.kind) {
            continue;
        }
        // Do not flag assembly grouping containers or single-input `union(x)` wrappers.
        if matches!(shape.kind, ShapeKind::Union)
            && (node.input_ids.len() <= 1
                || node
                    .shared
                    .design
                    .manufacturing
                    .assemblies
                    .contains(&node.shape_id))
        {
            continue;
        }

        let Some(delta) = node.compute_volume_delta()? else {
            continue;
        };
        checked_count += 1;
        if delta.abs() <= tol_mm3 {
            findings.push(PyNoopFinding {
                body: node.body_name.clone(),
                shape_id: node.shape_id.0,
                kind: node.kind.clone(),
                detail: node.kind_detail.clone(),
                volume_delta_mm3: delta,
                file: node.file.clone(),
                line: node.line,
                column: node.column,
                source_line: node.source_line.clone(),
                node: node.clone(),
            });
        }
    }

    let passed = findings.is_empty();
    let rendered = render_noop_report(passed, tol_mm3, checked_count, &findings);
    Ok(PyNoopAuditReport {
        passed,
        tol_mm3,
        checked_count,
        findings,
        rendered,
    })
}

// ---------------------------------------------------------------------------
// Public `pub(crate)` entry points
// ---------------------------------------------------------------------------

pub(crate) fn thin_walls_for_body(
    py: Python<'_>,
    body: &PyBody,
    min_mm: f64,
    deflection: f64,
) -> PyResult<Vec<PyThinWallInfo>> {
    let min_mm = validate_min_mm(min_mm)?;
    check_deflection(deflection)?;
    let shared = Arc::clone(&body.shared);
    let session = Arc::clone(&body.session);
    let item = WallBodyItem {
        name: body.name.clone(),
        shape_id: body.shape_id,
        handle: body.handle,
    };
    py.detach(move || {
        let mut sess = lock_session(&session)?;
        analyze_body_thin_walls(&shared, &mut sess, &item, min_mm, deflection)
    })
    .map_err(PyRuntimeError::new_err)
}

pub(crate) fn audit_walls_for_design(
    py: Python<'_>,
    design: &PyDesign,
    min_mm: f64,
    include_hardware: bool,
    exclude: Option<Vec<String>>,
    deflection: f64,
) -> PyResult<PyWallAuditReport> {
    let min_mm = validate_min_mm(min_mm)?;
    check_deflection(deflection)?;
    let exclude_list = exclude.unwrap_or_default();

    enum AuditErr {
        Key(String),
        Runtime(String),
    }

    let report = py
        .detach(move || -> Result<PyWallAuditReport, AuditErr> {
            let (shared, session): (Arc<DesignShared>, SharedSession) = design
                .get_or_init_session()
                .map_err(AuditErr::Runtime)?;
            let mut sess = lock_session(&session).map_err(AuditErr::Runtime)?;

            if !exclude_list.is_empty() {
                let all_names: BTreeSet<&str> =
                    sess.bodies.iter().map(|b| b.name.as_str()).collect();
                for name in &exclude_list {
                    if !all_names.contains(name.as_str()) {
                        let avail: Vec<String> =
                            all_names.iter().map(|n| format!("{n:?}")).collect();
                        return Err(AuditErr::Key(format!(
                            "unknown body {name:?} in exclude; available: [{}]",
                            avail.join(", ")
                        )));
                    }
                }
            }
            let excluded: BTreeSet<&str> = exclude_list.iter().map(String::as_str).collect();
            let items: Vec<WallBodyItem> = sess
                .selected_bodies(include_hardware, false)
                .into_iter()
                .filter(|b| !excluded.contains(b.name.as_str()))
                .map(|b| WallBodyItem {
                    name: b.name.clone(),
                    shape_id: b.shape_id,
                    handle: b.handle,
                })
                .collect();

            let mut findings = Vec::new();
            for item in &items {
                let body_walls =
                    analyze_body_thin_walls(&shared, &mut sess, item, min_mm, deflection)
                        .map_err(AuditErr::Runtime)?;
                findings.extend(body_walls);
            }
            findings.sort_by(|a, b| {
                a.thickness_mm
                    .total_cmp(&b.thickness_mm)
                    .then_with(|| a.body.cmp(&b.body))
                    .then_with(|| a.face_index_a.cmp(&b.face_index_a))
                    .then_with(|| a.face_index_b.cmp(&b.face_index_b))
            });

            let passed = findings.is_empty();
            let worst_thickness_mm = findings.first().map(|f| f.thickness_mm);
            let bodies_checked = items.len();
            let rendered = render_wall_report(passed, min_mm, bodies_checked, &findings);
            Ok(PyWallAuditReport {
                passed,
                min_mm,
                worst_thickness_mm,
                bodies_checked,
                findings,
                rendered,
            })
        })
        .map_err(|e| match e {
            AuditErr::Key(msg) => PyKeyError::new_err(msg),
            AuditErr::Runtime(msg) => PyRuntimeError::new_err(msg),
        })?;

    Ok(report)
}

pub(crate) fn audit_noops_for_history(
    py: Python<'_>,
    history: &PyDesignHistory,
    tol_mm3: f64,
) -> PyResult<PyNoopAuditReport> {
    let tol_mm3 = validate_tol_mm3(tol_mm3)?;
    let nodes = history.nodes.clone();
    py.detach(move || audit_noops_nodes(&nodes, tol_mm3))
        .map_err(PyRuntimeError::new_err)
}

pub(crate) fn audit_noops_for_body(
    py: Python<'_>,
    body: &PyBody,
    tol_mm3: f64,
) -> PyResult<PyNoopAuditReport> {
    let history = PyDesignHistory::for_body(body);
    audit_noops_for_history(py, &history, tol_mm3)
}

pub(crate) fn audit_noops_for_design(
    py: Python<'_>,
    design: &PyDesign,
    tol_mm3: f64,
) -> PyResult<PyNoopAuditReport> {
    let tol_mm3 = validate_tol_mm3(tol_mm3)?;
    let (shared, session) = py
        .detach(|| design.get_or_init_session())
        .map_err(PyRuntimeError::new_err)?;
    let history = PyDesignHistory::for_design(shared, session);
    audit_noops_for_history(py, &history, tol_mm3)
}

// ---------------------------------------------------------------------------
// Top-level Python functions
// ---------------------------------------------------------------------------

/// Top-level `datum.thin_walls(target, min_mm=2.0, ...)` for `Design` or `Body`.
#[pyfunction]
#[pyo3(signature = (target, min_mm=2.0, include_hardware=false, exclude=None, deflection=DEFAULT_DEFLECTION))]
pub fn thin_walls(
    py: Python<'_>,
    target: &Bound<'_, PyAny>,
    min_mm: f64,
    include_hardware: bool,
    exclude: Option<Vec<String>>,
    deflection: f64,
) -> PyResult<Vec<PyThinWallInfo>> {
    if let Ok(design) = target.cast::<PyDesign>() {
        return Ok(audit_walls_for_design(
            py,
            &design.borrow(),
            min_mm,
            include_hardware,
            exclude,
            deflection,
        )?
        .findings);
    }
    if let Ok(body) = target.cast::<PyBody>() {
        if exclude.as_ref().is_some_and(|e| !e.is_empty()) {
            return Err(PyValueError::new_err(
                "exclude is only supported for a Design, not a single Body",
            ));
        }
        return thin_walls_for_body(py, &body.borrow(), min_mm, deflection);
    }
    Err(PyTypeError::new_err(format!(
        "thin_walls() target must be a Design or Body, got {}",
        target.get_type().name()?
    )))
}

/// Top-level `datum.audit_walls(target, min_mm=2.0, ...)` for `Design` or `Body`.
#[pyfunction]
#[pyo3(signature = (target, min_mm=2.0, include_hardware=false, exclude=None, deflection=DEFAULT_DEFLECTION))]
pub fn audit_walls(
    py: Python<'_>,
    target: &Bound<'_, PyAny>,
    min_mm: f64,
    include_hardware: bool,
    exclude: Option<Vec<String>>,
    deflection: f64,
) -> PyResult<PyWallAuditReport> {
    if let Ok(design) = target.cast::<PyDesign>() {
        return audit_walls_for_design(
            py,
            &design.borrow(),
            min_mm,
            include_hardware,
            exclude,
            deflection,
        );
    }
    if let Ok(body) = target.cast::<PyBody>() {
        if exclude.as_ref().is_some_and(|e| !e.is_empty()) {
            return Err(PyValueError::new_err(
                "exclude is only supported for a Design, not a single Body",
            ));
        }
        let findings = thin_walls_for_body(py, &body.borrow(), min_mm, deflection)?;
        let passed = findings.is_empty();
        let worst_thickness_mm = findings.first().map(|f| f.thickness_mm);
        let rendered = render_wall_report(passed, min_mm, 1, &findings);
        return Ok(PyWallAuditReport {
            passed,
            min_mm,
            worst_thickness_mm,
            bodies_checked: 1,
            findings,
            rendered,
        });
    }
    Err(PyTypeError::new_err(format!(
        "audit_walls() target must be a Design or Body, got {}",
        target.get_type().name()?
    )))
}

/// Top-level `datum.audit_noops(target, tol_mm3=1e-4)` for `Design`, `Body`, or `DesignHistory`.
#[pyfunction]
#[pyo3(signature = (target, tol_mm3=1e-4))]
pub fn audit_noops(
    py: Python<'_>,
    target: &Bound<'_, PyAny>,
    tol_mm3: f64,
) -> PyResult<PyNoopAuditReport> {
    if let Ok(design) = target.cast::<PyDesign>() {
        return audit_noops_for_design(py, &design.borrow(), tol_mm3);
    }
    if let Ok(body) = target.cast::<PyBody>() {
        return audit_noops_for_body(py, &body.borrow(), tol_mm3);
    }
    if let Ok(hist) = target.cast::<PyDesignHistory>() {
        return audit_noops_for_history(py, &hist.borrow(), tol_mm3);
    }
    Err(PyTypeError::new_err(format!(
        "audit_noops() target must be a Design, Body, or DesignHistory, got {}",
        target.get_type().name()?
    )))
}

// ---------------------------------------------------------------------------
// Rust unit tests
// ---------------------------------------------------------------------------

#[cfg(test)]
mod tests {
    use super::*;
    use datum_core::pipeline::compile;

    fn compile_shared(src: &str) -> Arc<DesignShared> {
        let res = compile(src);
        assert!(res.accepted(), "compile failed: {:?}", res.diagnostics);
        let root = res
            .emits
            .first()
            .and_then(|e| e.shape)
            .expect("emitted shape");
        let source_map = res.source_map("<test>");
        let name = res.part_name().unwrap_or("test").to_string();
        Arc::new(DesignShared {
            name,
            design: res.design.expect("design"),
            root,
            source_map,
        })
    }

    #[test]
    fn catches_thin_screw_seat_and_bored_wall_without_slot_false_positives() {
        // 20x10x6 block with a counterbore leaving a 1.4 mm floor AND a 1.0 mm air slot
        // cut all the way through (the 1.0 mm slot is AIR, not a thin wall!).
        let shared = compile_shared(
            r#"
            fn main() {
                process fdm;
                let base = box(20mm, 14mm, 6mm);
                let seat = move(cylinder(6mm, 10mm, datum_z()), 6mm, 7mm, 1.4mm);
                let slot = move(box(1.0mm, 6mm, 10mm), 15mm, 4mm, -2mm);
                let part = cut(cut(base, seat), slot);
                part.material = pla;
                emit part;
            }
            "#,
        );
        let mut sess = LoweredSession::build(&shared).expect("build");
        let item = WallBodyItem {
            name: sess.bodies[0].name.clone(),
            shape_id: sess.bodies[0].shape_id,
            handle: sess.bodies[0].handle,
        };
        let walls = analyze_body_thin_walls(&shared, &mut sess, &item, 2.0, DEFAULT_DEFLECTION)
            .expect("thin walls");
        assert!(
            !walls.is_empty(),
            "expected to catch the 1.4 mm counterbore seat floor"
        );
        assert!(
            (walls[0].thickness_mm - 1.4).abs() < 1e-2,
            "expected 1.4 mm floor as thinnest wall (not the 1.0 mm air slot!), got {:?}",
            walls
        );

        // Through-bored block (20x10x6, Ø4 bore at (10,5)) has exact 3.0 mm radial wall even
        // when closest_points picks endpoints on the Z=0 or Z=6 cap boundary.
        let bored = compile_shared(
            r#"
            fn main() {
                process fdm;
                let b = box(20mm, 10mm, 6mm);
                let h = move(cylinder(4mm, 10mm, datum_z()), 10mm, 5mm, -2mm);
                let p = cut(b, h);
                p.material = pla;
                emit p;
            }
            "#,
        );
        let mut bsess = LoweredSession::build(&bored).expect("build bored");
        let bitem = WallBodyItem {
            name: bsess.bodies[0].name.clone(),
            shape_id: bsess.bodies[0].shape_id,
            handle: bsess.bodies[0].handle,
        };
        let b_pass =
            analyze_body_thin_walls(&bored, &mut bsess, &bitem, 2.5, DEFAULT_DEFLECTION)
                .expect("bored 2.5");
        assert!(b_pass.is_empty(), "{b_pass:?}");
        let b_fail =
            analyze_body_thin_walls(&bored, &mut bsess, &bitem, 3.5, DEFAULT_DEFLECTION)
                .expect("bored 3.5");
        assert!(!b_fail.is_empty(), "expected 3.0 mm bore wall to be caught");
        assert!(
            (b_fail[0].thickness_mm - 3.0).abs() < 1e-2,
            "expected 3.0 mm bore wall, got {:?}",
            b_fail
        );
    }

    #[test]
    fn audit_noops_catches_silent_cut_opt() {
        let shared = compile_shared(
            r#"
            fn main() {
                process fdm;
                let block = box(20mm, 10mm, 6mm);
                let bore = move(cylinder(4mm, 10mm, datum_z()), 10mm, 5mm, -2mm);
                let drilled = cut(block, bore);
                let miss = move(cylinder(2mm, 6mm, datum_z()), 90mm, 90mm, 0mm);
                let final_part = cut_opt(drilled, miss);
                final_part.material = pla;
                emit final_part;
            }
            "#,
        );
        let sess = Arc::new(std::sync::Mutex::new(
            LoweredSession::build(&shared).expect("build"),
        ));
        let hist = PyDesignHistory::for_design(shared, sess);
        let report = audit_noops_nodes(&hist.nodes, 1e-4).expect("audit_noops");
        assert!(!report.passed);
        assert_eq!(report.findings.len(), 1);
        assert_eq!(report.findings[0].kind, "cut_opt");
        assert!(report.findings[0].volume_delta_mm3.abs() <= 1e-4);
    }
}
