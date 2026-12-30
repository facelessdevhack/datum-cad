//! Printability, watertightness, per-part `print_up`, bed-adhesion stability, and overhang
//! analysis on live lowered B-rep geometry, with face-origin source-line attribution and full
//! GIL release.

use std::collections::{BTreeMap, BTreeSet};
use std::fmt::Write as _;
use std::sync::Arc;

use datum_core::geom::display::FaceSurface;
use datum_core::geom::{GeometryBackend, Handle};
use datum_core::ir::ShapeId;
use pyo3::exceptions::{PyRuntimeError, PyValueError};
use pyo3::prelude::*;

use crate::design::{PyDesign, PyFaceOrigin};
use crate::interop::{check_deflection, transform_face_surface};
use crate::session::{
    extract_vec3_scalar, lock_session, DesignShared, GeometryError, PyBody, SharedSession,
};

/// Default bed-adhesion slenderness threshold (`height_mm / sqrt(bed_contact_mm2)`).
///
/// Above `2.5`, tall slender parts with small bed contact (such as narrow knobs or pins)
/// are flagged with `low_bed_adhesion = True`.
pub(crate) const DEFAULT_MAX_STABILITY_RATIO: f64 = 2.5;

/// Minimum bed-contact area (mm²) below which a part is flagged with `low_bed_adhesion`.
const MIN_BED_CONTACT_MM2: f64 = 1.0;

// ---------------------------------------------------------------------------
// Python-facing classes
// ---------------------------------------------------------------------------

/// One grouped unsupported overhang region attributed to a specific body and source
/// feature (`file:line`).
#[pyclass(name = "OverhangRegion", module = "datum._native", from_py_object)]
#[derive(Clone, Debug)]
pub struct PyOverhangRegion {
    #[pyo3(get)]
    pub body: String,
    #[pyo3(get)]
    pub area_mm2: f64,
    /// Steepest overhang angle measured from vertical (0° = vertical wall,
    /// 45° = 45° overhang, 90° = flat horizontal ceiling).
    #[pyo3(get)]
    pub max_angle_deg: f64,
    /// Minimum coordinate along the normalized build axis (mm).
    #[pyo3(get)]
    pub min_z_mm: f64,
    /// Maximum coordinate along the normalized build axis (mm).
    #[pyo3(get)]
    pub max_z_mm: f64,
    /// Clearance above the build plate (`min_z_mm - bed_z_mm`, mm).
    #[pyo3(get)]
    pub height_above_bed_mm: f64,
    #[pyo3(get)]
    pub centroid_mm: Vec<f64>,
    #[pyo3(get)]
    pub face_indices: Vec<usize>,
    #[pyo3(get)]
    pub face_origin: Option<PyFaceOrigin>,
}

#[pymethods]
impl PyOverhangRegion {
    fn __repr__(&self) -> String {
        let loc = self
            .face_origin
            .as_ref()
            .filter(|f| !f.file.is_empty() && f.line > 0)
            .map(|f| format!("{}:{}", f.file, f.line))
            .unwrap_or_else(|| format!("faces{:?}", self.face_indices));
        format!(
            "OverhangRegion(body={:?}, origin={}, area={:.2} mm², max_angle={:.1}°, height_above_bed={:.2} mm)",
            self.body, loc, self.area_mm2, self.max_angle_deg, self.height_above_bed_mm
        )
    }
}

/// Per-part printability, bed-adhesion stability, and overhang breakdown in that part's
/// resolved `print_up` (or explicit `build_dir`) orientation.
#[pyclass(name = "PartPrintability", module = "datum._native", from_py_object)]
#[derive(Clone, Debug)]
pub struct PyPartPrintability {
    #[pyo3(get)]
    pub body: String,
    #[pyo3(get)]
    pub print_up: Vec<f64>,
    #[pyo3(get)]
    pub watertight: bool,
    #[pyo3(get)]
    pub manifold: bool,
    #[pyo3(get)]
    pub open_shells: usize,
    #[pyo3(get)]
    pub loose_faces: usize,
    #[pyo3(get)]
    pub free_edges: usize,
    #[pyo3(get)]
    pub unbalanced_edges: usize,
    #[pyo3(get)]
    pub self_intersections: usize,
    #[pyo3(get)]
    pub components: usize,
    #[pyo3(get)]
    pub solids: usize,
    #[pyo3(get)]
    pub faces: usize,
    #[pyo3(get)]
    pub edges: usize,
    #[pyo3(get)]
    pub volume_mm3: f64,
    #[pyo3(get)]
    pub surface_area_mm2: f64,
    #[pyo3(get)]
    pub bbox_min: Vec<f64>,
    #[pyo3(get)]
    pub bbox_max: Vec<f64>,
    #[pyo3(get)]
    pub bed_z_mm: f64,
    #[pyo3(get)]
    pub bed_contact_mm2: f64,
    /// Part height along its build direction (`max_z_mm - bed_z_mm`, mm).
    #[pyo3(get)]
    pub height_mm: f64,
    /// Bed-adhesion slenderness metric `height_mm / sqrt(bed_contact_mm2)` (`inf` if no bed contact).
    #[pyo3(get)]
    pub stability_ratio: f64,
    /// Whether the part's center of mass projects inside the 2D convex hull of its bed contact.
    #[pyo3(get)]
    pub cg_over_footprint: bool,
    /// True when bed contact is tiny (`< 1 mm²`), CG falls outside the footprint, or
    /// `stability_ratio > max_stability_ratio`.
    #[pyo3(get)]
    pub low_bed_adhesion: bool,
    #[pyo3(get)]
    pub max_overhang_deg: f64,
    #[pyo3(get)]
    pub worst_overhang_deg: f64,
    #[pyo3(get)]
    pub overhang_area_mm2: f64,
    #[pyo3(get)]
    pub overhangs: Vec<PyOverhangRegion>,
    #[pyo3(get)]
    pub warnings: Vec<String>,
}

#[pymethods]
impl PyPartPrintability {
    fn __repr__(&self) -> String {
        format!(
            "PartPrintability(body={:?}, watertight={}, contact={:.2} mm², height={:.2} mm, \
             stability={:.2}, low_adhesion={}, overhangs={})",
            self.body,
            self.watertight,
            self.bed_contact_mm2,
            self.height_mm,
            self.stability_ratio,
            self.low_bed_adhesion,
            self.overhangs.len(),
        )
    }
}

/// Complete printability, topology/watertightness, bed-adhesion stability, per-part
/// `print_up`, and overhang summary for a `Body` or `Design`.
#[pyclass(name = "PrintabilityReport", module = "datum._native", from_py_object)]
#[derive(Clone, Debug)]
pub struct PyPrintabilityReport {
    /// Every part is a closed solid.
    #[pyo3(get)]
    pub watertight: bool,
    #[pyo3(get)]
    pub manifold: bool,
    #[pyo3(get)]
    pub open_shells: usize,
    #[pyo3(get)]
    pub loose_faces: usize,
    #[pyo3(get)]
    pub free_edges: usize,
    #[pyo3(get)]
    pub unbalanced_edges: usize,
    #[pyo3(get)]
    pub self_intersections: usize,
    #[pyo3(get)]
    pub components: usize,
    #[pyo3(get)]
    pub solids: usize,
    #[pyo3(get)]
    pub faces: usize,
    #[pyo3(get)]
    pub edges: usize,
    #[pyo3(get)]
    pub volume_mm3: f64,
    #[pyo3(get)]
    pub surface_area_mm2: f64,
    #[pyo3(get)]
    pub bbox_min: Vec<f64>,
    #[pyo3(get)]
    pub bbox_max: Vec<f64>,
    #[pyo3(get)]
    pub build_dir: Vec<f64>,
    #[pyo3(get)]
    pub bed_z_mm: f64,
    /// All parts together.
    #[pyo3(get)]
    pub bed_contact_mm2: f64,
    #[pyo3(get)]
    pub height_mm: f64,
    #[pyo3(get)]
    pub stability_ratio: f64,
    #[pyo3(get)]
    pub cg_over_footprint: bool,
    #[pyo3(get)]
    pub low_bed_adhesion: bool,
    #[pyo3(get)]
    pub max_stability_ratio: f64,
    /// The limit that was asked for.
    #[pyo3(get)]
    pub max_overhang_deg: f64,
    /// The steepest that was found: 0 a wall, 90 a ceiling.
    #[pyo3(get)]
    pub worst_overhang_deg: f64,
    #[pyo3(get)]
    pub overhang_area_mm2: f64,
    /// The faces that are steeper than `max_overhang_deg` and stand on nothing.
    #[pyo3(get)]
    pub overhangs: Vec<PyOverhangRegion>,
    /// The same numbers for each part.
    #[pyo3(get)]
    pub parts: Vec<PyPartPrintability>,
    #[pyo3(get)]
    pub warnings: Vec<String>,
    #[pyo3(get)]
    pub rendered: String,
}

#[pymethods]
impl PyPrintabilityReport {
    fn __repr__(&self) -> String {
        format!(
            "PrintabilityReport(watertight={}, manifold={}, components={}, bed_contact={:.2} mm², \
             stability={:.2}, low_adhesion={}, overhangs={} ({:.2} mm², worst={:.1}°))",
            self.watertight,
            self.manifold,
            self.components,
            self.bed_contact_mm2,
            self.stability_ratio,
            self.low_bed_adhesion,
            self.overhangs.len(),
            self.overhang_area_mm2,
            self.worst_overhang_deg,
        )
    }
}

// ---------------------------------------------------------------------------
// Input validation & geometry helpers
// ---------------------------------------------------------------------------

/// Extract optional explicit `build_dir` 3-vector (`None` means use each part's `print_up`).
pub(crate) fn extract_optional_build_dir(
    build_dir: Option<&Bound<'_, PyAny>>,
) -> PyResult<Option<[f64; 3]>> {
    match build_dir {
        Some(obj) => Ok(Some(extract_vec3_scalar(obj, "build_dir")?)),
        None => Ok(None),
    }
}

fn dot3(a: [f64; 3], b: [f64; 3]) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}

fn cross3(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    ]
}

fn det3(m: &[[f64; 3]; 3]) -> f64 {
    m[0][0] * (m[1][1] * m[2][2] - m[1][2] * m[2][1])
        - m[0][1] * (m[1][0] * m[2][2] - m[1][2] * m[2][0])
        + m[0][2] * (m[1][0] * m[2][1] - m[1][1] * m[2][0])
}

fn normalize_unit_dir(dir: [f64; 3]) -> Result<[f64; 3], String> {
    if !dir.iter().all(|v| v.is_finite()) {
        return Err("build_dir components must be finite".to_string());
    }
    let len = dot3(dir, dir).sqrt();
    if !len.is_finite() || len <= 1e-12 {
        return Err("build_dir must be non-zero".to_string());
    }
    Ok([dir[0] / len, dir[1] / len, dir[2] / len])
}

fn validate_params(
    max_overhang_deg: f64,
    build_dir: Option<[f64; 3]>,
    deflection: f64,
    bed_tol_mm: f64,
    max_stability_ratio: f64,
) -> PyResult<Option<[f64; 3]>> {
    check_deflection(deflection)?;
    if !max_overhang_deg.is_finite() || !(0.0..=90.0).contains(&max_overhang_deg) {
        return Err(PyValueError::new_err(format!(
            "max_overhang_deg must be finite and in [0, 90], got {max_overhang_deg}"
        )));
    }
    if !bed_tol_mm.is_finite() || bed_tol_mm < 0.0 {
        return Err(PyValueError::new_err(format!(
            "bed_tol_mm must be finite and non-negative, got {bed_tol_mm}"
        )));
    }
    if !max_stability_ratio.is_finite() || max_stability_ratio <= 0.0 {
        return Err(PyValueError::new_err(format!(
            "max_stability_ratio must be finite and positive, got {max_stability_ratio}"
        )));
    }
    match build_dir {
        Some(dir) => normalize_unit_dir(dir)
            .map(Some)
            .map_err(PyValueError::new_err),
        None => Ok(None),
    }
}

/// Build an orthonormal 2D basis `(e1, e2)` perpendicular to unit vector `u`.
fn bed_plane_basis(u: [f64; 3]) -> ([f64; 3], [f64; 3]) {
    let seed = if u[0].abs() < 0.9 {
        [1.0, 0.0, 0.0]
    } else {
        [0.0, 1.0, 0.0]
    };
    let raw1 = cross3(u, seed);
    let l1 = dot3(raw1, raw1).sqrt().max(1e-12);
    let e1 = [raw1[0] / l1, raw1[1] / l1, raw1[2] / l1];
    let raw2 = cross3(u, e1);
    let l2 = dot3(raw2, raw2).sqrt().max(1e-12);
    let e2 = [raw2[0] / l2, raw2[1] / l2, raw2[2] / l2];
    (e1, e2)
}

fn cross2d(o: [f64; 2], a: [f64; 2], b: [f64; 2]) -> f64 {
    (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0])
}

/// Deterministic 2D convex hull (CCW, without closing duplicate) using Andrew's monotone chain.
fn convex_hull_2d(mut pts: Vec<[f64; 2]>) -> Vec<[f64; 2]> {
    if pts.len() < 3 {
        return pts;
    }
    pts.sort_by(|a, b| a[0].total_cmp(&b[0]).then_with(|| a[1].total_cmp(&b[1])));
    pts.dedup_by(|a, b| (a[0] - b[0]).abs() <= 1e-9 && (a[1] - b[1]).abs() <= 1e-9);
    if pts.len() < 3 {
        return pts;
    }

    let mut lower: Vec<[f64; 2]> = Vec::with_capacity(pts.len());
    for p in &pts {
        while lower.len() >= 2 && cross2d(lower[lower.len() - 2], lower[lower.len() - 1], *p) <= 0.0
        {
            lower.pop();
        }
        lower.push(*p);
    }

    let mut upper: Vec<[f64; 2]> = Vec::with_capacity(pts.len());
    for p in pts.iter().rev() {
        while upper.len() >= 2 && cross2d(upper[upper.len() - 2], upper[upper.len() - 1], *p) <= 0.0
        {
            upper.pop();
        }
        upper.push(*p);
    }

    lower.pop();
    upper.pop();
    lower.extend(upper);
    lower
}

/// Signed polygon area of a CCW 2D hull.
fn polygon_area_2d(hull: &[[f64; 2]]) -> f64 {
    if hull.len() < 3 {
        return 0.0;
    }
    let mut sum = 0.0_f64;
    for i in 0..hull.len() {
        let a = hull[i];
        let b = hull[(i + 1) % hull.len()];
        sum += a[0] * b[1] - b[0] * a[1];
    }
    0.5 * sum.abs()
}

/// True when `pt` lies inside (or within `tol` mm of) the non-degenerate CCW convex hull.
fn point_in_convex_hull_2d(hull: &[[f64; 2]], pt: [f64; 2], tol: f64) -> bool {
    if hull.len() < 3 || polygon_area_2d(hull) <= 1e-6 {
        return false;
    }
    for i in 0..hull.len() {
        let a = hull[i];
        let b = hull[(i + 1) % hull.len()];
        let edge_len = (b[0] - a[0]).hypot(b[1] - a[1]);
        if edge_len <= 1e-12 {
            continue;
        }
        let signed_dist = cross2d(a, b, pt) / edge_len;
        if signed_dist < -tol {
            return false;
        }
    }
    true
}

// ---------------------------------------------------------------------------
// Core per-part & aggregate printability analyzer
// ---------------------------------------------------------------------------

struct BodyWorkItem {
    name: String,
    shape_id: Option<ShapeId>,
    handle: Handle,
    build_dir: [f64; 3],
}

#[derive(Clone, Debug, PartialEq, Eq, PartialOrd, Ord)]
struct OverhangGroupKey {
    body: String,
    file: String,
    line: usize,
    shape_id: usize,
}

struct OverhangGroupAccum {
    area_mm2: f64,
    max_angle_deg: f64,
    min_z_mm: f64,
    max_z_mm: f64,
    weighted_centroid: [f64; 3],
    face_indices: BTreeSet<usize>,
    face_areas: BTreeMap<usize, f64>,
    origins_by_face: BTreeMap<usize, PyFaceOrigin>,
}

fn analyze_one_part(
    shared: &DesignShared,
    sess: &mut crate::session::LoweredSession,
    item: &BodyWorkItem,
    max_overhang_deg: f64,
    deflection: f64,
    bed_tol_mm: f64,
    max_stability_ratio: f64,
) -> Result<(PyPartPrintability, bool), String> {
    let unit_build_dir = normalize_unit_dir(item.build_dir)?;
    let survey = sess.backend.survey(item.handle).map_err(|e| e.message)?;
    let has_open = sess
        .backend
        .has_open_surface(item.handle)
        .unwrap_or(false);
    let pieces = sess
        .backend
        .connected_pieces(item.handle)
        .unwrap_or_else(|_| survey.solids.max(1));

    let open_shells = survey.open.shells;
    let loose_faces = survey.open.loose_faces;
    let free_edges = survey.open.free_edges;
    let unbalanced_edges = survey.open.unbalanced_edges;
    let self_intersections = usize::from(survey.open.through_itself);
    let any_open_surface = has_open || !survey.open.is_empty();

    let placed = sess.display_mesh_for(item.handle, deflection)?;
    let origins = sess.face_origins_for(shared, &item.name, item.shape_id, item.handle)?;

    let mut bed_z_mm = f64::INFINITY;
    let mut max_z_mm = f64::NEG_INFINITY;
    if placed.mesh.positions.is_empty() {
        for &xs in &[survey.bbox_min[0], survey.bbox_max[0]] {
            for &ys in &[survey.bbox_min[1], survey.bbox_max[1]] {
                for &zs in &[survey.bbox_min[2], survey.bbox_max[2]] {
                    let z = dot3([xs, ys, zs], unit_build_dir);
                    bed_z_mm = bed_z_mm.min(z);
                    max_z_mm = max_z_mm.max(z);
                }
            }
        }
    } else {
        for p in &placed.mesh.positions {
            let wp = placed.at.apply([p[0] as f64, p[1] as f64, p[2] as f64]);
            let z = dot3(wp, unit_build_dir);
            bed_z_mm = bed_z_mm.min(z);
            max_z_mm = max_z_mm.max(z);
        }
    }
    if !bed_z_mm.is_finite() {
        bed_z_mm = 0.0;
        max_z_mm = 0.0;
    }
    let height_mm = (max_z_mm - bed_z_mm).max(0.0);

    let (e1, e2) = bed_plane_basis(unit_build_dir);
    let neg_u = [-unit_build_dir[0], -unit_build_dir[1], -unit_build_dir[2]];
    let mut bed_contact_mm2 = 0.0_f64;
    let mut bed_footprint_pts: Vec<[f64; 2]> = Vec::new();
    let mut worst_overhang_deg = 0.0_f64;
    let mut overhang_area_mm2 = 0.0_f64;
    let mut groups: BTreeMap<OverhangGroupKey, OverhangGroupAccum> = BTreeMap::new();
    let mut exact_bed_faces: BTreeSet<usize> = BTreeSet::new();

    for (face_idx, face) in placed.mesh.faces.iter().enumerate() {
        let world_surf = transform_face_surface(&face.surface, &placed.at);
        if let FaceSurface::Plane { origin, normal } = world_surf {
            let n_len = dot3(normal, normal).sqrt();
            if n_len > 1e-12 {
                let un = [normal[0] / n_len, normal[1] / n_len, normal[2] / n_len];
                if dot3(un, neg_u) > 0.999
                    && dot3(origin, unit_build_dir) <= bed_z_mm + bed_tol_mm
                {
                    bed_contact_mm2 += face.area;
                    exact_bed_faces.insert(face_idx);
                }
            }
        }
    }

    let flip_winding = det3(&placed.at.rot) < 0.0;
    let mesh = &placed.mesh;

    for (t_idx, tri) in mesh.tris.iter().enumerate() {
        let p0 = mesh.positions[tri[0] as usize];
        let p1 = mesh.positions[tri[1] as usize];
        let p2 = mesh.positions[tri[2] as usize];
        let v0 = placed.at.apply([p0[0] as f64, p0[1] as f64, p0[2] as f64]);
        let v1 = placed.at.apply([p1[0] as f64, p1[1] as f64, p1[2] as f64]);
        let v2 = placed.at.apply([p2[0] as f64, p2[1] as f64, p2[2] as f64]);

        let e_1 = [v1[0] - v0[0], v1[1] - v0[1], v1[2] - v0[2]];
        let e_2 = [v2[0] - v0[0], v2[1] - v0[1], v2[2] - v0[2]];
        let mut cr = cross3(e_1, e_2);
        if flip_winding {
            cr = [-cr[0], -cr[1], -cr[2]];
        }
        let cr_len = dot3(cr, cr).sqrt();
        if !cr_len.is_finite() || cr_len <= 1e-18 {
            continue;
        }
        let tri_area = 0.5 * cr_len;
        let n_geom = [cr[0] / cr_len, cr[1] / cr_len, cr[2] / cr_len];

        let vertex_down = |vi: usize| -> f64 {
            if let Some(&ln) = mesh.normals.get(vi) {
                let wn = placed
                    .at
                    .apply_dir([ln[0] as f64, ln[1] as f64, ln[2] as f64]);
                let l = dot3(wn, wn).sqrt();
                if l.is_finite() && l > 1e-9 {
                    let sign = if flip_winding { -1.0 } else { 1.0 };
                    return -sign * dot3([wn[0] / l, wn[1] / l, wn[2] / l], unit_build_dir);
                }
            }
            -dot3(n_geom, unit_build_dir)
        };

        let z0 = dot3(v0, unit_build_dir);
        let z1 = dot3(v1, unit_build_dir);
        let z2 = dot3(v2, unit_build_dir);
        let tri_min_z = z0.min(z1).min(z2);
        let tri_max_z = z0.max(z1).max(z2);

        let face_idx = mesh.tri_face.get(t_idx).copied().unwrap_or(0) as usize;
        let on_bed = tri_max_z <= bed_z_mm + bed_tol_mm;
        let down = (vertex_down(tri[0] as usize)
            + vertex_down(tri[1] as usize)
            + vertex_down(tri[2] as usize))
            / 3.0;

        if on_bed {
            let is_bed_face = exact_bed_faces.contains(&face_idx) || down > 0.9;
            if is_bed_face {
                if !exact_bed_faces.contains(&face_idx) {
                    bed_contact_mm2 += tri_area;
                }
                for v in [v0, v1, v2] {
                    bed_footprint_pts.push([dot3(v, e1), dot3(v, e2)]);
                }
            }
            continue;
        }

        if down <= 1e-6 {
            continue;
        }

        let angle_deg = down.clamp(0.0, 1.0).asin().to_degrees();
        if angle_deg <= max_overhang_deg {
            continue;
        }

        worst_overhang_deg = worst_overhang_deg.max(angle_deg);
        overhang_area_mm2 += tri_area;

        let tri_centroid = [
            (v0[0] + v1[0] + v2[0]) / 3.0,
            (v0[1] + v1[1] + v2[1]) / 3.0,
            (v0[2] + v1[2] + v2[2]) / 3.0,
        ];

        let origin_opt = origins.get(face_idx);
        let key = match origin_opt {
            Some(o) => OverhangGroupKey {
                body: item.name.clone(),
                file: o.file.clone(),
                line: o.line,
                shape_id: o.shape_id,
            },
            None => OverhangGroupKey {
                body: item.name.clone(),
                file: String::new(),
                line: 0,
                shape_id: face_idx,
            },
        };

        let entry = groups.entry(key).or_insert_with(|| OverhangGroupAccum {
            area_mm2: 0.0,
            max_angle_deg: 0.0,
            min_z_mm: f64::INFINITY,
            max_z_mm: f64::NEG_INFINITY,
            weighted_centroid: [0.0; 3],
            face_indices: BTreeSet::new(),
            face_areas: BTreeMap::new(),
            origins_by_face: BTreeMap::new(),
        });
        entry.area_mm2 += tri_area;
        entry.max_angle_deg = entry.max_angle_deg.max(angle_deg);
        entry.min_z_mm = entry.min_z_mm.min(tri_min_z);
        entry.max_z_mm = entry.max_z_mm.max(tri_max_z);
        for k in 0..3 {
            entry.weighted_centroid[k] += tri_centroid[k] * tri_area;
        }
        entry.face_indices.insert(face_idx);
        *entry.face_areas.entry(face_idx).or_insert(0.0) += tri_area;
        if let Some(o) = origin_opt {
            entry
                .origins_by_face
                .entry(face_idx)
                .or_insert_with(|| o.clone());
        }
    }

    let mut overhangs: Vec<(OverhangGroupKey, PyOverhangRegion)> = groups
        .into_iter()
        .map(|(key, acc)| {
            let centroid = if acc.area_mm2 > 1e-12 {
                vec![
                    acc.weighted_centroid[0] / acc.area_mm2,
                    acc.weighted_centroid[1] / acc.area_mm2,
                    acc.weighted_centroid[2] / acc.area_mm2,
                ]
            } else {
                vec![0.0, 0.0, 0.0]
            };
            let best_face = acc
                .face_areas
                .iter()
                .max_by(|a, b| a.1.total_cmp(b.1).then_with(|| b.0.cmp(a.0)))
                .map(|(&f, _)| f);
            let face_origin = best_face.and_then(|f| acc.origins_by_face.get(&f).cloned());
            let region = PyOverhangRegion {
                body: key.body.clone(),
                area_mm2: acc.area_mm2,
                max_angle_deg: acc.max_angle_deg,
                min_z_mm: acc.min_z_mm,
                max_z_mm: acc.max_z_mm,
                height_above_bed_mm: (acc.min_z_mm - bed_z_mm).max(0.0),
                centroid_mm: centroid,
                face_indices: acc.face_indices.into_iter().collect(),
                face_origin,
            };
            (key, region)
        })
        .collect();
    overhangs.sort_by(|a, b| {
        b.1.area_mm2
            .total_cmp(&a.1.area_mm2)
            .then_with(|| a.0.cmp(&b.0))
    });
    let overhangs: Vec<PyOverhangRegion> = overhangs.into_iter().map(|(_, r)| r).collect();

    let hull = convex_hull_2d(bed_footprint_pts);
    let cg_2d = [dot3(survey.centroid, e1), dot3(survey.centroid, e2)];
    let cg_over_footprint =
        point_in_convex_hull_2d(&hull, cg_2d, bed_tol_mm.max(1e-3));

    let stability_ratio = if bed_contact_mm2 > 1e-9 {
        height_mm / bed_contact_mm2.sqrt()
    } else {
        f64::INFINITY
    };
    let low_bed_adhesion = bed_contact_mm2 < MIN_BED_CONTACT_MM2
        || !cg_over_footprint
        || stability_ratio > max_stability_ratio;

    let watertight = open_shells == 0 && loose_faces == 0 && !any_open_surface;
    let manifold = free_edges == 0 && unbalanced_edges == 0 && self_intersections == 0;

    let mut warnings = Vec::new();
    if !watertight {
        warnings.push(format!("{}: not watertight", item.name));
    }
    if !manifold {
        warnings.push(format!("{}: non-manifold or self-intersecting", item.name));
    }
    if bed_contact_mm2 < MIN_BED_CONTACT_MM2 {
        warnings.push(format!(
            "{}: low bed adhesion (bed_contact={:.2} mm² < {:.1} mm²)",
            item.name, bed_contact_mm2, MIN_BED_CONTACT_MM2
        ));
    } else if stability_ratio > max_stability_ratio {
        warnings.push(format!(
            "{}: low bed adhesion (contact={:.2} mm², height={:.2} mm, stability_ratio={:.2} > {:.2})",
            item.name, bed_contact_mm2, height_mm, stability_ratio, max_stability_ratio
        ));
    }
    if !cg_over_footprint {
        warnings.push(format!(
            "{}: center of mass lies outside bed-contact footprint",
            item.name
        ));
    }

    let part = PyPartPrintability {
        body: item.name.clone(),
        print_up: unit_build_dir.to_vec(),
        watertight,
        manifold,
        open_shells,
        loose_faces,
        free_edges,
        unbalanced_edges,
        self_intersections,
        components: pieces,
        solids: survey.solids,
        faces: survey.faces,
        edges: survey.edges,
        volume_mm3: survey.volume,
        surface_area_mm2: survey.area,
        bbox_min: survey.bbox_min.to_vec(),
        bbox_max: survey.bbox_max.to_vec(),
        bed_z_mm,
        bed_contact_mm2,
        height_mm,
        stability_ratio,
        cg_over_footprint,
        low_bed_adhesion,
        max_overhang_deg,
        worst_overhang_deg,
        overhang_area_mm2,
        overhangs,
        warnings,
    };
    Ok((part, any_open_surface))
}

#[allow(clippy::too_many_arguments)]
fn analyze_bodies(
    shared: &DesignShared,
    session: &SharedSession,
    items: &[BodyWorkItem],
    max_overhang_deg: f64,
    explicit_build_dir: Option<[f64; 3]>,
    deflection: f64,
    bed_tol_mm: f64,
    max_stability_ratio: f64,
) -> Result<PyPrintabilityReport, String> {
    if items.is_empty() {
        return Err("no bodies selected for printability analysis".to_string());
    }

    let mut sess = lock_session(session)?;

    let mut parts = Vec::with_capacity(items.len());
    let mut open_shells = 0usize;
    let mut loose_faces = 0usize;
    let mut free_edges = 0usize;
    let mut unbalanced_edges = 0usize;
    let mut self_intersections = 0usize;
    let mut any_open_surface = false;
    let mut components = 0usize;
    let mut solids = 0usize;
    let mut faces = 0usize;
    let mut edges = 0usize;
    let mut volume_mm3 = 0.0_f64;
    let mut surface_area_mm2 = 0.0_f64;
    let mut bbox_min = [f64::INFINITY; 3];
    let mut bbox_max = [f64::NEG_INFINITY; 3];
    let mut bed_z_mm = f64::INFINITY;
    let mut bed_contact_mm2 = 0.0_f64;
    let mut height_mm = 0.0_f64;
    let mut stability_ratio = 0.0_f64;
    let mut cg_over_footprint = true;
    let mut low_bed_adhesion = false;
    let mut worst_overhang_deg = 0.0_f64;
    let mut overhang_area_mm2 = 0.0_f64;
    let mut overhangs: Vec<PyOverhangRegion> = Vec::new();
    let mut warnings: Vec<String> = Vec::new();

    for item in items {
        let (part, part_open) = analyze_one_part(
            shared,
            &mut sess,
            item,
            max_overhang_deg,
            deflection,
            bed_tol_mm,
            max_stability_ratio,
        )?;
        open_shells += part.open_shells;
        loose_faces += part.loose_faces;
        free_edges += part.free_edges;
        unbalanced_edges += part.unbalanced_edges;
        self_intersections += part.self_intersections;
        any_open_surface |= part_open;
        components += part.components;
        solids += part.solids;
        faces += part.faces;
        edges += part.edges;
        volume_mm3 += part.volume_mm3;
        surface_area_mm2 += part.surface_area_mm2;
        for k in 0..3 {
            bbox_min[k] = bbox_min[k].min(part.bbox_min[k]);
            bbox_max[k] = bbox_max[k].max(part.bbox_max[k]);
        }
        bed_z_mm = bed_z_mm.min(part.bed_z_mm);
        bed_contact_mm2 += part.bed_contact_mm2;
        height_mm = height_mm.max(part.height_mm);
        stability_ratio = stability_ratio.max(part.stability_ratio);
        cg_over_footprint &= part.cg_over_footprint;
        low_bed_adhesion |= part.low_bed_adhesion;
        worst_overhang_deg = worst_overhang_deg.max(part.worst_overhang_deg);
        overhang_area_mm2 += part.overhang_area_mm2;
        overhangs.extend(part.overhangs.clone());
        warnings.extend(part.warnings.clone());
        parts.push(part);
    }

    if !bed_z_mm.is_finite() {
        bed_z_mm = 0.0;
    }
    if !bbox_min[0].is_finite() {
        bbox_min = [0.0; 3];
        bbox_max = [0.0; 3];
    }

    overhangs.sort_by(|a, b| {
        b.area_mm2
            .total_cmp(&a.area_mm2)
            .then_with(|| a.body.cmp(&b.body))
    });

    let build_dir = match explicit_build_dir {
        Some(d) => d.to_vec(),
        None if parts.len() == 1 => parts[0].print_up.clone(),
        None => vec![0.0, 0.0, 1.0],
    };

    let watertight = open_shells == 0 && loose_faces == 0 && !any_open_surface;
    let manifold = free_edges == 0 && unbalanced_edges == 0 && self_intersections == 0;

    let rendered = render_report(
        watertight,
        manifold,
        components,
        solids,
        faces,
        edges,
        volume_mm3,
        surface_area_mm2,
        bbox_min,
        bbox_max,
        bed_z_mm,
        bed_contact_mm2,
        height_mm,
        stability_ratio,
        cg_over_footprint,
        low_bed_adhesion,
        max_stability_ratio,
        max_overhang_deg,
        worst_overhang_deg,
        overhang_area_mm2,
        &overhangs,
        &parts,
        &warnings,
    );

    Ok(PyPrintabilityReport {
        watertight,
        manifold,
        open_shells,
        loose_faces,
        free_edges,
        unbalanced_edges,
        self_intersections,
        components,
        solids,
        faces,
        edges,
        volume_mm3,
        surface_area_mm2,
        bbox_min: bbox_min.to_vec(),
        bbox_max: bbox_max.to_vec(),
        build_dir,
        bed_z_mm,
        bed_contact_mm2,
        height_mm,
        stability_ratio,
        cg_over_footprint,
        low_bed_adhesion,
        max_stability_ratio,
        max_overhang_deg,
        worst_overhang_deg,
        overhang_area_mm2,
        overhangs,
        parts,
        warnings,
        rendered,
    })
}

#[allow(clippy::too_many_arguments)]
fn render_report(
    watertight: bool,
    manifold: bool,
    components: usize,
    solids: usize,
    faces: usize,
    edges: usize,
    volume_mm3: f64,
    surface_area_mm2: f64,
    bbox_min: [f64; 3],
    bbox_max: [f64; 3],
    bed_z_mm: f64,
    bed_contact_mm2: f64,
    height_mm: f64,
    stability_ratio: f64,
    cg_over_footprint: bool,
    low_bed_adhesion: bool,
    max_stability_ratio: f64,
    max_overhang_deg: f64,
    worst_overhang_deg: f64,
    overhang_area_mm2: f64,
    overhangs: &[PyOverhangRegion],
    parts: &[PyPartPrintability],
    warnings: &[String],
) -> String {
    let mut out = String::new();
    let _ = writeln!(
        out,
        "Printability: watertight={} manifold={} components={} (solids={}, faces={}, edges={})",
        watertight, manifold, components, solids, faces, edges
    );
    let _ = writeln!(
        out,
        "Geometry:     volume={:.2} mm³  area={:.2} mm²  size=[{:.2}, {:.2}, {:.2}] mm",
        volume_mm3,
        surface_area_mm2,
        bbox_max[0] - bbox_min[0],
        bbox_max[1] - bbox_min[1],
        bbox_max[2] - bbox_min[2],
    );
    let _ = writeln!(
        out,
        "Build plate:  bed_z={:.2} mm  contact={:.2} mm²  height={:.2} mm  stability={:.2} (max {:.2})  cg_over_footprint={}  low_bed_adhesion={}",
        bed_z_mm,
        bed_contact_mm2,
        height_mm,
        stability_ratio,
        max_stability_ratio,
        cg_over_footprint,
        low_bed_adhesion,
    );
    if parts.len() > 1 {
        let _ = writeln!(out, "Parts ({}):", parts.len());
        for p in parts {
            let _ = writeln!(
                out,
                "  {:<18} up=[{:.2},{:.2},{:.2}]  contact={:>7.2} mm²  h={:>6.2} mm  stab={:>5.2}  ov={:>6.2} mm²{}",
                p.body,
                p.print_up[0],
                p.print_up[1],
                p.print_up[2],
                p.bed_contact_mm2,
                p.height_mm,
                p.stability_ratio,
                p.overhang_area_mm2,
                if p.low_bed_adhesion { "  [LOW ADHESION]" } else { "" },
            );
        }
    }
    let _ = writeln!(
        out,
        "Overhangs (>{:.1}°): {} region(s), total_area={:.2} mm², worst={:.1}°",
        max_overhang_deg,
        overhangs.len(),
        overhang_area_mm2,
        worst_overhang_deg
    );
    for (i, ov) in overhangs.iter().enumerate() {
        let loc = ov
            .face_origin
            .as_ref()
            .filter(|f| !f.file.is_empty() && f.line > 0)
            .map(|f| format!("{}:{} ({})", f.file, f.line, f.shape_kind))
            .unwrap_or_else(|| format!("faces {:?}", ov.face_indices));
        let _ = writeln!(
            out,
            "  #{:<2} {:<16} area={:>8.2} mm²  max={:>5.1}°  z_above_bed={:>6.2} mm  {}",
            i + 1,
            ov.body,
            ov.area_mm2,
            ov.max_angle_deg,
            ov.height_above_bed_mm,
            loc
        );
    }
    if !warnings.is_empty() {
        let _ = writeln!(out, "Warnings ({}):", warnings.len());
        for w in warnings {
            let _ = writeln!(out, "  - {w}");
        }
    }
    out
}

// ---------------------------------------------------------------------------
// Public `pub(crate)` entry points
// ---------------------------------------------------------------------------

/// Compute a full [`PyPrintabilityReport`] for one live [`PyBody`] (releases the GIL).
///
/// When `build_dir` is `None`, uses the body's resolved `print_up` orientation.
pub(crate) fn printability_for_body(
    py: Python<'_>,
    body: &PyBody,
    max_overhang_deg: f64,
    build_dir: Option<[f64; 3]>,
    deflection: f64,
    bed_tol_mm: f64,
    max_stability_ratio: f64,
) -> PyResult<PyPrintabilityReport> {
    let explicit_dir = validate_params(
        max_overhang_deg,
        build_dir,
        deflection,
        bed_tol_mm,
        max_stability_ratio,
    )?;
    let shared = Arc::clone(&body.shared);
    let session = Arc::clone(&body.session);
    let item = BodyWorkItem {
        name: body.name.clone(),
        shape_id: body.shape_id,
        handle: body.handle,
        build_dir: explicit_dir.unwrap_or(body.print_up),
    };
    py.detach(move || {
        analyze_bodies(
            &shared,
            &session,
            &[item],
            max_overhang_deg,
            explicit_dir,
            deflection,
            bed_tol_mm,
            max_stability_ratio,
        )
    })
    .map_err(PyRuntimeError::new_err)
}

/// Compute a full [`PyPrintabilityReport`] for a [`PyDesign`] (releases the GIL).
///
/// When `build_dir` is `None`, analyzes each body in its own declared `print_up` frame.
#[allow(clippy::too_many_arguments)]
pub(crate) fn printability_for_design(
    py: Python<'_>,
    design: &PyDesign,
    max_overhang_deg: f64,
    build_dir: Option<[f64; 3]>,
    deflection: f64,
    bed_tol_mm: f64,
    include_hardware: bool,
    max_stability_ratio: f64,
) -> PyResult<PyPrintabilityReport> {
    let explicit_dir = validate_params(
        max_overhang_deg,
        build_dir,
        deflection,
        bed_tol_mm,
        max_stability_ratio,
    )?;
    py.detach(move || -> Result<_, GeometryError> {
        let (shared, session) = design.get_or_init_session()?;
        let items: Vec<BodyWorkItem> = {
            let sess = lock_session(&session)?;
            sess.selected_bodies(include_hardware, false)
                .into_iter()
                .map(|b| BodyWorkItem {
                    name: b.name.clone(),
                    shape_id: b.shape_id,
                    handle: b.handle,
                    build_dir: explicit_dir.unwrap_or(b.print_up),
                })
                .collect()
        };
        Ok(analyze_bodies(
            &shared,
            &session,
            &items,
            max_overhang_deg,
            explicit_dir,
            deflection,
            bed_tol_mm,
            max_stability_ratio,
        )?)
    })
    .map_err(PyErr::from)
}

/// Convenience wrapper returning only the grouped unsupported [`PyOverhangRegion`]s for a
/// [`PyBody`].
pub(crate) fn overhangs_for_body(
    py: Python<'_>,
    body: &PyBody,
    max_overhang_deg: f64,
    build_dir: Option<[f64; 3]>,
    deflection: f64,
    bed_tol_mm: f64,
) -> PyResult<Vec<PyOverhangRegion>> {
    Ok(printability_for_body(
        py,
        body,
        max_overhang_deg,
        build_dir,
        deflection,
        bed_tol_mm,
        DEFAULT_MAX_STABILITY_RATIO,
    )?
    .overhangs)
}

/// Convenience wrapper returning only the grouped unsupported [`PyOverhangRegion`]s for a
/// [`PyDesign`].
pub(crate) fn overhangs_for_design(
    py: Python<'_>,
    design: &PyDesign,
    max_overhang_deg: f64,
    build_dir: Option<[f64; 3]>,
    deflection: f64,
    bed_tol_mm: f64,
    include_hardware: bool,
) -> PyResult<Vec<PyOverhangRegion>> {
    Ok(printability_for_design(
        py,
        design,
        max_overhang_deg,
        build_dir,
        deflection,
        bed_tol_mm,
        include_hardware,
        DEFAULT_MAX_STABILITY_RATIO,
    )?
    .overhangs)
}

// ---------------------------------------------------------------------------
// Tests
// ---------------------------------------------------------------------------

#[cfg(test)]
mod tests {
    use super::*;
    use crate::session::LoweredSession;
    use datum_core::pipeline::compile;
    use std::sync::Mutex;

    fn build_session(src: &str) -> (Arc<DesignShared>, SharedSession) {
        let res = compile(src);
        assert!(res.accepted(), "compile failed: {:?}", res.diagnostics);
        let root = res
            .emits
            .first()
            .and_then(|e| e.shape)
            .expect("emitted shape");
        let source_map = res.source_map("part.datum");
        let name = res.part_name().unwrap_or("part").to_string();
        let shared = Arc::new(DesignShared {
            name,
            design: res.design.expect("design"),
            root,
            source_map,
            made_from: Default::default(),
        });
        let sess = LoweredSession::build(&shared).expect("build session");
        (shared, Arc::new(Mutex::new(sess)))
    }

    fn all_items(
        session: &SharedSession,
        include_hardware: bool,
        explicit_dir: Option<[f64; 3]>,
    ) -> Vec<BodyWorkItem> {
        let sess = lock_session(session).expect("lock");
        sess.selected_bodies(include_hardware, false)
            .into_iter()
            .map(|b| BodyWorkItem {
                name: b.name.clone(),
                shape_id: b.shape_id,
                handle: b.handle,
                build_dir: explicit_dir.unwrap_or(b.print_up),
            })
            .collect()
    }

    #[test]
    fn plain_box_is_watertight_with_full_bed_contact_and_no_overhangs() {
        let (sh, sess) = build_session(
            r#"
            fn main() {
                process fdm;
                let b = box(20mm, 10mm, 8mm);
                emit b;
            }
            "#,
        );
        let items = all_items(&sess, false, None);
        let rep = analyze_bodies(
            &sh,
            &sess,
            &items,
            45.0,
            None,
            0.05,
            0.05,
            DEFAULT_MAX_STABILITY_RATIO,
        )
        .expect("analyze");
        assert!(rep.watertight);
        assert!(rep.manifold);
        assert_eq!(rep.components, 1);
        assert_eq!(rep.solids, 1);
        assert_eq!(rep.faces, 6);
        assert!((rep.volume_mm3 - 1600.0).abs() < 1e-2);
        assert!((rep.bed_z_mm - 0.0).abs() < 1e-4);
        assert!((rep.bed_contact_mm2 - 200.0).abs() < 1e-2);
        assert!((rep.height_mm - 8.0).abs() < 1e-3);
        assert!(rep.cg_over_footprint);
        assert!(!rep.low_bed_adhesion);
        assert!((rep.stability_ratio - 8.0 / 200.0_f64.sqrt()).abs() < 1e-2);
        assert_eq!(rep.overhangs.len(), 0);
        assert_eq!(rep.overhang_area_mm2, 0.0);
        assert_eq!(rep.worst_overhang_deg, 0.0);
        assert_eq!(rep.parts.len(), 1);
        assert!(rep.warnings.is_empty());
    }

    #[test]
    fn inverted_l_bracket_detects_90deg_overhang_with_line_provenance() {
        // Stem [0..10, 0..10, 0..10] + overhanging arm [0..25, 0..10, 10..15]
        // Unsupported ceiling under the arm is [10..25, 0..10] at Z = 10 -> area = 150 mm²
        let (sh, sess) = build_session(
            r#"
            fn main() {
                process fdm;
                let stem = box(10mm, 10mm, 10mm);
                let arm = move(box(25mm, 10mm, 5mm), 0mm, 0mm, 10mm);
                let bracket = fuse(stem, arm);
                emit bracket;
            }
            "#,
        );
        let items = all_items(&sess, false, None);
        let rep = analyze_bodies(
            &sh,
            &sess,
            &items,
            45.0,
            None,
            0.05,
            0.05,
            DEFAULT_MAX_STABILITY_RATIO,
        )
        .expect("analyze");
        assert!(rep.watertight);
        assert!(rep.manifold);
        assert_eq!(rep.components, 1);
        assert!((rep.bed_contact_mm2 - 100.0).abs() < 1e-2, "{rep:?}");
        assert!((rep.worst_overhang_deg - 90.0).abs() < 0.5, "{rep:?}");
        assert!((rep.overhang_area_mm2 - 150.0).abs() < 0.5, "{rep:?}");
        assert_eq!(rep.overhangs.len(), 1, "{:?}", rep.overhangs);
        let ov = &rep.overhangs[0];
        assert!((ov.height_above_bed_mm - 10.0).abs() < 1e-2, "{ov:?}");
        assert_eq!(
            ov.face_origin.as_ref().map(|f| f.line),
            Some(5),
            "overhang should point to arm box on line 5: {ov:?}"
        );
        assert!(rep.rendered.contains("part.datum:5"), "{}", rep.rendered);

        // Printing upside down (build_dir = [0, 0, -1]): arm top (25x10=250 mm²) is on the
        // bed, and there are ZERO overhangs!
        let flipped = Some([0.0, 0.0, -1.0]);
        let items_flipped = all_items(&sess, false, flipped);
        let rep_flipped = analyze_bodies(
            &sh,
            &sess,
            &items_flipped,
            45.0,
            flipped,
            0.05,
            0.05,
            DEFAULT_MAX_STABILITY_RATIO,
        )
        .expect("analyze flipped");
        assert!(
            (rep_flipped.bed_contact_mm2 - 250.0).abs() < 1e-2,
            "{rep_flipped:?}"
        );
        assert_eq!(rep_flipped.overhangs.len(), 0, "{rep_flipped:?}");
    }

    #[test]
    fn slanted_extrusion_threshold_discriminates_overhang_angle() {
        let (sh, sess) = build_session(
            r#"
            fn main() {
                process fdm;
                let flare = cone(10mm, 30mm, 10mm, datum_z());
                emit flare;
            }
            "#,
        );
        let items = all_items(&sess, false, None);
        let rep_50 = analyze_bodies(
            &sh,
            &sess,
            &items,
            50.0,
            None,
            0.05,
            0.05,
            DEFAULT_MAX_STABILITY_RATIO,
        )
        .expect("analyze 50");
        assert_eq!(rep_50.overhangs.len(), 0, "{rep_50:?}");

        let rep_40 = analyze_bodies(
            &sh,
            &sess,
            &items,
            40.0,
            None,
            0.05,
            0.05,
            DEFAULT_MAX_STABILITY_RATIO,
        )
        .expect("analyze 40");
        assert_eq!(rep_40.overhangs.len(), 1, "{rep_40:?}");
        assert!(
            (rep_40.worst_overhang_deg - 45.0).abs() < 1.0,
            "{rep_40:?}"
        );
        assert!(rep_40.overhang_area_mm2 > 100.0);
        assert_eq!(
            rep_40.overhangs[0].face_origin.as_ref().map(|f| f.line),
            Some(4)
        );
    }

    #[test]
    fn tall_slender_knob_flags_low_bed_adhesion_and_part_print_up_is_honored() {
        // 1. Tall slender knob: 8x8 mm base (64 mm²) x 26.5 mm tall => ratio = 3.31 > 2.5
        let (sh_knob, sess_knob) = build_session(
            r#"
            fn main() {
                process fdm;
                let knob = box(8mm, 8mm, 26.5mm);
                knob.material = pla;
                emit knob;
            }
            "#,
        );
        let items_knob = all_items(&sess_knob, false, None);
        let rep_knob = analyze_bodies(
            &sh_knob,
            &sess_knob,
            &items_knob,
            45.0,
            None,
            0.05,
            0.05,
            DEFAULT_MAX_STABILITY_RATIO,
        )
        .expect("analyze knob");
        assert!(rep_knob.low_bed_adhesion, "{rep_knob:?}");
        assert!(rep_knob.stability_ratio > 3.2, "{rep_knob:?}");
        assert!(!rep_knob.warnings.is_empty());

        // 2. Inverted L-bracket that prints flat on its back via `print_up = (0, 0, -1)`
        let (sh_up, sess_up) = build_session(
            r#"
            fn main() {
                process fdm;
                let stem = box(10mm, 10mm, 10mm);
                let arm = move(box(25mm, 10mm, 5mm), 0mm, 0mm, 10mm);
                let bracket = fuse(stem, arm);
                bracket.material = pla;
                bracket.print_up = (0, 0, -1);
                emit bracket;
            }
            "#,
        );
        let items_up = all_items(&sess_up, false, None);
        let rep_up = analyze_bodies(
            &sh_up,
            &sess_up,
            &items_up,
            45.0,
            None,
            0.05,
            0.05,
            DEFAULT_MAX_STABILITY_RATIO,
        )
        .expect("analyze print_up");
        assert_eq!(rep_up.build_dir, vec![0.0, 0.0, -1.0]);
        assert!((rep_up.bed_contact_mm2 - 250.0).abs() < 1e-2, "{rep_up:?}");
        assert_eq!(rep_up.overhangs.len(), 0, "{rep_up:?}");
        assert!(!rep_up.low_bed_adhesion, "{rep_up:?}");
    }
}
