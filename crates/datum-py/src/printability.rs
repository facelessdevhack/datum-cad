//! Printability, watertightness, bed-contact, and overhang analysis on live lowered
//! B-rep geometry, with face-origin source-line attribution and full GIL release.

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
    extract_vec3_scalar, lock_session, DesignShared, PyBody, SharedSession,
};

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
    /// Minimum coordinate along the normalized `build_dir` axis (mm).
    #[pyo3(get)]
    pub min_z_mm: f64,
    /// Maximum coordinate along the normalized `build_dir` axis (mm).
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

/// Complete printability, topology/watertightness, bed-contact, and overhang summary for
/// a `Body` or `Design`.
#[pyclass(name = "PrintabilityReport", module = "datum._native", from_py_object)]
#[derive(Clone, Debug)]
pub struct PyPrintabilityReport {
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
    #[pyo3(get)]
    pub max_overhang_deg: f64,
    #[pyo3(get)]
    pub worst_overhang_deg: f64,
    #[pyo3(get)]
    pub overhang_area_mm2: f64,
    #[pyo3(get)]
    pub overhangs: Vec<PyOverhangRegion>,
    #[pyo3(get)]
    pub rendered: String,
}

#[pymethods]
impl PyPrintabilityReport {
    fn __repr__(&self) -> String {
        format!(
            "PrintabilityReport(watertight={}, manifold={}, components={}, bed_contact={:.2} mm², overhangs={} ({:.2} mm², worst={:.1}°))",
            self.watertight,
            self.manifold,
            self.components,
            self.bed_contact_mm2,
            self.overhangs.len(),
            self.overhang_area_mm2,
            self.worst_overhang_deg,
        )
    }
}

// ---------------------------------------------------------------------------
// Input validation & helpers
// ---------------------------------------------------------------------------

/// Extract optional `build_dir` 3-vector (defaults to `[0.0, 0.0, 1.0]`).
pub(crate) fn extract_build_dir(build_dir: Option<&Bound<'_, PyAny>>) -> PyResult<[f64; 3]> {
    match build_dir {
        Some(obj) => extract_vec3_scalar(obj, "build_dir"),
        None => Ok([0.0, 0.0, 1.0]),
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

fn validate_params(
    max_overhang_deg: f64,
    build_dir: [f64; 3],
    deflection: f64,
    bed_tol_mm: f64,
) -> PyResult<[f64; 3]> {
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
    if !build_dir.iter().all(|v| v.is_finite()) {
        return Err(PyValueError::new_err(
            "build_dir components must be finite",
        ));
    }
    let len = dot3(build_dir, build_dir).sqrt();
    if !len.is_finite() || len <= 1e-12 {
        return Err(PyValueError::new_err("build_dir must be non-zero"));
    }
    Ok([build_dir[0] / len, build_dir[1] / len, build_dir[2] / len])
}

// ---------------------------------------------------------------------------
// Core printability analyzer
// ---------------------------------------------------------------------------

struct BodyWorkItem {
    name: String,
    shape_id: Option<ShapeId>,
    handle: Handle,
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

fn analyze_bodies(
    shared: &DesignShared,
    session: &SharedSession,
    items: &[BodyWorkItem],
    max_overhang_deg: f64,
    unit_build_dir: [f64; 3],
    deflection: f64,
    bed_tol_mm: f64,
) -> Result<PyPrintabilityReport, String> {
    if items.is_empty() {
        return Err("no bodies selected for printability analysis".to_string());
    }

    let mut sess = lock_session(session)?;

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

    let mut body_data = Vec::with_capacity(items.len());
    let mut bed_z_mm = f64::INFINITY;

    // Pass 1: exact topology surveys, meshes, origins, and global build-plate height `bed_z_mm`.
    for item in items {
        let survey = sess
            .backend
            .survey(item.handle)
            .map_err(|e| e.message)?;
        let has_open = sess
            .backend
            .has_open_surface(item.handle)
            .unwrap_or(false);
        let pieces = sess
            .backend
            .connected_pieces(item.handle)
            .unwrap_or_else(|_| survey.solids.max(1));

        open_shells += survey.open.shells;
        loose_faces += survey.open.loose_faces;
        free_edges += survey.open.free_edges;
        unbalanced_edges += survey.open.unbalanced_edges;
        if survey.open.through_itself {
            self_intersections += 1;
        }
        if has_open || !survey.open.is_empty() {
            any_open_surface = true;
        }
        components += pieces;
        solids += survey.solids;
        faces += survey.faces;
        edges += survey.edges;
        volume_mm3 += survey.volume;
        surface_area_mm2 += survey.area;
        for k in 0..3 {
            bbox_min[k] = bbox_min[k].min(survey.bbox_min[k]);
            bbox_max[k] = bbox_max[k].max(survey.bbox_max[k]);
        }

        let placed = sess.display_mesh_for(item.handle, deflection)?;
        let origins =
            sess.face_origins_for(shared, &item.name, item.shape_id, item.handle)?;

        if placed.mesh.positions.is_empty() {
            // Fallback to bbox corners when mesh has no positions.
            for &xs in &[survey.bbox_min[0], survey.bbox_max[0]] {
                for &ys in &[survey.bbox_min[1], survey.bbox_max[1]] {
                    for &zs in &[survey.bbox_min[2], survey.bbox_max[2]] {
                        let z = dot3([xs, ys, zs], unit_build_dir);
                        bed_z_mm = bed_z_mm.min(z);
                    }
                }
            }
        } else {
            for p in &placed.mesh.positions {
                let wp = placed.at.apply([p[0] as f64, p[1] as f64, p[2] as f64]);
                let z = dot3(wp, unit_build_dir);
                bed_z_mm = bed_z_mm.min(z);
            }
        }

        body_data.push((item.name.clone(), placed, origins));
    }

    if !bed_z_mm.is_finite() {
        bed_z_mm = 0.0;
    }
    if !bbox_min[0].is_finite() {
        bbox_min = [0.0; 3];
        bbox_max = [0.0; 3];
    }

    let neg_u = [-unit_build_dir[0], -unit_build_dir[1], -unit_build_dir[2]];
    let mut bed_contact_mm2 = 0.0_f64;
    let mut worst_overhang_deg = 0.0_f64;
    let mut overhang_area_mm2 = 0.0_f64;
    let mut groups: BTreeMap<OverhangGroupKey, OverhangGroupAccum> = BTreeMap::new();

    // Pass 2: bed-contact area and overhang classification per triangle with exact face attribution.
    for (body_name, placed, origins) in &body_data {
        let mut exact_bed_faces: BTreeSet<usize> = BTreeSet::new();

        for (face_idx, face) in placed.mesh.faces.iter().enumerate() {
            let world_surf = transform_face_surface(&face.surface, &placed.at);
            if let FaceSurface::Plane { origin, normal } = world_surf {
                let n_len = dot3(normal, normal).sqrt();
                if n_len > 1e-12 {
                    let un = [normal[0] / n_len, normal[1] / n_len, normal[2] / n_len];
                    if dot3(un, neg_u) > 0.999 && dot3(origin, unit_build_dir) <= bed_z_mm + bed_tol_mm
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

            let e1 = [v1[0] - v0[0], v1[1] - v0[1], v1[2] - v0[2]];
            let e2 = [v2[0] - v0[0], v2[1] - v0[1], v2[2] - v0[2]];
            let mut cr = cross3(e1, e2);
            if flip_winding {
                cr = [-cr[0], -cr[1], -cr[2]];
            }
            let cr_len = dot3(cr, cr).sqrt();
            if !cr_len.is_finite() || cr_len <= 1e-18 {
                continue;
            }
            let tri_area = 0.5 * cr_len;
            let n_geom = [cr[0] / cr_len, cr[1] / cr_len, cr[2] / cr_len];

            // Use exact outward surface normals from `DisplayMesh::normals` (with
            // geometric triangle normal fallback) so curved surfaces like cones do not
            // suffer chord-shortening bias in their overhang angle.
            let vertex_down = |vi: usize| -> f64 {
                if let Some(&ln) = mesh.normals.get(vi) {
                    let wn = placed.at.apply_dir([ln[0] as f64, ln[1] as f64, ln[2] as f64]);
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

            // Curved-face bed contact fallback for triangles sitting flat on the build plate.
            if on_bed {
                if !exact_bed_faces.contains(&face_idx) && down > 0.9 {
                    bed_contact_mm2 += tri_area;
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
                    body: body_name.clone(),
                    file: o.file.clone(),
                    line: o.line,
                    shape_id: o.shape_id,
                },
                None => OverhangGroupKey {
                    body: body_name.clone(),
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
            // Pick the face with the largest overhang area in this group as representative origin.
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
        max_overhang_deg,
        worst_overhang_deg,
        overhang_area_mm2,
        &overhangs,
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
        bed_z_mm,
        bed_contact_mm2,
        max_overhang_deg,
        worst_overhang_deg,
        overhang_area_mm2,
        overhangs,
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
    max_overhang_deg: f64,
    worst_overhang_deg: f64,
    overhang_area_mm2: f64,
    overhangs: &[PyOverhangRegion],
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
        "Build plate:  bed_z={:.2} mm  contact={:.2} mm²",
        bed_z_mm, bed_contact_mm2
    );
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
    out
}

// ---------------------------------------------------------------------------
// Public `pub(crate)` entry points
// ---------------------------------------------------------------------------

/// Compute a full [`PyPrintabilityReport`] for one live [`PyBody`] (releases the GIL).
pub(crate) fn printability_for_body(
    py: Python<'_>,
    body: &PyBody,
    max_overhang_deg: f64,
    build_dir: [f64; 3],
    deflection: f64,
    bed_tol_mm: f64,
) -> PyResult<PyPrintabilityReport> {
    let unit_dir = validate_params(max_overhang_deg, build_dir, deflection, bed_tol_mm)?;
    let shared = Arc::clone(&body.shared);
    let session = Arc::clone(&body.session);
    let item = BodyWorkItem {
        name: body.name.clone(),
        shape_id: body.shape_id,
        handle: body.handle,
    };
    py.detach(move || {
        analyze_bodies(
            &shared,
            &session,
            &[item],
            max_overhang_deg,
            unit_dir,
            deflection,
            bed_tol_mm,
        )
    })
    .map_err(PyRuntimeError::new_err)
}

/// Compute a full [`PyPrintabilityReport`] for a [`PyDesign`] (releases the GIL).
pub(crate) fn printability_for_design(
    py: Python<'_>,
    design: &PyDesign,
    max_overhang_deg: f64,
    build_dir: [f64; 3],
    deflection: f64,
    bed_tol_mm: f64,
    include_hardware: bool,
) -> PyResult<PyPrintabilityReport> {
    let unit_dir = validate_params(max_overhang_deg, build_dir, deflection, bed_tol_mm)?;
    py.detach(move || {
        let (shared, session) = design.get_or_init_session()?;
        let items: Vec<BodyWorkItem> = {
            let sess = lock_session(&session)?;
            sess.selected_bodies(include_hardware, false)
                .into_iter()
                .map(|b| BodyWorkItem {
                    name: b.name.clone(),
                    shape_id: b.shape_id,
                    handle: b.handle,
                })
                .collect()
        };
        analyze_bodies(
            &shared,
            &session,
            &items,
            max_overhang_deg,
            unit_dir,
            deflection,
            bed_tol_mm,
        )
    })
    .map_err(PyRuntimeError::new_err)
}

/// Convenience wrapper returning only the grouped unsupported [`PyOverhangRegion`]s for a
/// [`PyBody`].
pub(crate) fn overhangs_for_body(
    py: Python<'_>,
    body: &PyBody,
    max_overhang_deg: f64,
    build_dir: [f64; 3],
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
    )?
    .overhangs)
}

/// Convenience wrapper returning only the grouped unsupported [`PyOverhangRegion`]s for a
/// [`PyDesign`].
pub(crate) fn overhangs_for_design(
    py: Python<'_>,
    design: &PyDesign,
    max_overhang_deg: f64,
    build_dir: [f64; 3],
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
        });
        let sess = LoweredSession::build(&shared).expect("build session");
        (shared, Arc::new(Mutex::new(sess)))
    }

    fn all_items(session: &SharedSession, include_hardware: bool) -> Vec<BodyWorkItem> {
        let sess = lock_session(session).expect("lock");
        sess.selected_bodies(include_hardware, false)
            .into_iter()
            .map(|b| BodyWorkItem {
                name: b.name.clone(),
                shape_id: b.shape_id,
                handle: b.handle,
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
        let items = all_items(&sess, false);
        let rep = analyze_bodies(&sh, &sess, &items, 45.0, [0.0, 0.0, 1.0], 0.05, 0.05)
            .expect("analyze");
        assert!(rep.watertight);
        assert!(rep.manifold);
        assert_eq!(rep.components, 1);
        assert_eq!(rep.solids, 1);
        assert_eq!(rep.faces, 6);
        assert!((rep.volume_mm3 - 1600.0).abs() < 1e-2);
        assert!((rep.bed_z_mm - 0.0).abs() < 1e-4);
        assert!((rep.bed_contact_mm2 - 200.0).abs() < 1e-2);
        assert_eq!(rep.overhangs.len(), 0);
        assert_eq!(rep.overhang_area_mm2, 0.0);
        assert_eq!(rep.worst_overhang_deg, 0.0);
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
        let items = all_items(&sess, false);
        let rep = analyze_bodies(&sh, &sess, &items, 45.0, [0.0, 0.0, 1.0], 0.05, 0.05)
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
        let rep_flipped =
            analyze_bodies(&sh, &sess, &items, 45.0, [0.0, 0.0, -1.0], 0.05, 0.05)
                .expect("analyze flipped");
        assert!(
            (rep_flipped.bed_contact_mm2 - 250.0).abs() < 1e-2,
            "{rep_flipped:?}"
        );
        assert_eq!(rep_flipped.overhangs.len(), 0, "{rep_flipped:?}");
    }

    #[test]
    fn slanted_extrusion_threshold_discriminates_overhang_angle() {
        // Cone with bottom r=5mm, top r=15mm, height=10mm -> outward slope is 45° from vertical!
        // At threshold 50° -> no overhang; at threshold 40° -> flagged as ~45° overhang.
        let (sh, sess) = build_session(
            r#"
            fn main() {
                process fdm;
                let flare = cone(10mm, 30mm, 10mm, datum_z());
                emit flare;
            }
            "#,
        );
        let items = all_items(&sess, false);
        let rep_50 = analyze_bodies(&sh, &sess, &items, 50.0, [0.0, 0.0, 1.0], 0.05, 0.05)
            .expect("analyze 50");
        assert_eq!(rep_50.overhangs.len(), 0, "{rep_50:?}");

        let rep_40 = analyze_bodies(&sh, &sess, &items, 40.0, [0.0, 0.0, 1.0], 0.05, 0.05)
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
}
