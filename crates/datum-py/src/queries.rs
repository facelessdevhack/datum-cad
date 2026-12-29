//! Direct exact geometry queries on live lowered B-rep geometry with face-origin
//! source-line provenance and full GIL release:
//!
//! - [`distance`] / [`distance_targets`] → [`PyDistanceResult`]
//! - [`overlap_volume`] / [`overlap_volume_targets`] → [`PyOverlapResult`]
//! - [`section`] / [`section_target`] → [`PySectionResult`]
//! - [`raycast`] / [`raycast_target`] → [`PyRayHit`] (or list / nested list)
//!
//! Every cross-design query imports foreign solids lazily under a scratch [`ArenaMark`]
//! and truncates the arena before returning, and never holds two [`SharedSession`] mutexes
//! simultaneously (eliminating AB/BA deadlocks under multi-threaded Python execution).

use std::collections::BTreeMap;
use std::f64::consts::PI;
use std::sync::Arc;

use datum_core::assembly::Transform;
use datum_core::assembly_export;
use datum_core::diag::{render_all_mapped, Style};
use datum_core::geom::display::{FaceSurface, PlacedMesh, SubShape};
use datum_core::geom::{lower_shape_to_memoized, GeometryBackend, Handle};
use datum_core::inspect::{classify_curve, Planar};
use datum_core::ir::ShapeId;
use pyo3::buffer::PyBuffer;
use pyo3::exceptions::{PyRuntimeError, PyTypeError, PyValueError};
use pyo3::prelude::*;
use pyo3::types::{PyBytes, PyDict, PyList, PySequence, PyString, PyTuple};

use crate::design::{PyDesign, PyFaceOrigin};
use crate::interop::{transform_face_surface, PyArrayBuffer};
use crate::session::{
    extract_length_mm, extract_vec3_mm, extract_vec3_scalar, lock_session, DesignShared,
    LoweredSession, PyBody, PyFaceRef, SharedSession, DEFAULT_DEFLECTION,
};

// ---------------------------------------------------------------------------
// Python-facing result classes
// ---------------------------------------------------------------------------

fn fmt_origin_side(body: Option<&str>, face: Option<&PyFaceOrigin>) -> String {
    match (body, face) {
        (Some(b), Some(f)) if !f.file.is_empty() && f.line > 0 => {
            format!("{b}[f{} {}:{}]", f.face_index, f.file, f.line)
        }
        (Some(b), Some(f)) => format!("{b}[f{}]", f.face_index),
        (Some(b), None) => b.to_string(),
        (None, Some(f)) if !f.file.is_empty() && f.line > 0 => {
            format!("f{} {}:{}", f.face_index, f.file, f.line)
        }
        (None, Some(f)) => format!("f{}", f.face_index),
        (None, None) => "point".to_string(),
    }
}

/// Exact minimum distance between two geometry targets (bodies, designs, faces, face
/// sets, intermediate solids, or 3D points), with closest points and source-line
/// provenance on both sides.
#[pyclass(name = "DistanceResult", module = "datum._native", from_py_object)]
#[derive(Clone, Debug)]
pub struct PyDistanceResult {
    #[pyo3(get)]
    pub distance_mm: f64,
    #[pyo3(get)]
    pub point_a: Vec<f64>,
    #[pyo3(get)]
    pub point_b: Vec<f64>,
    #[pyo3(get)]
    pub body_a: Option<String>,
    #[pyo3(get)]
    pub body_b: Option<String>,
    #[pyo3(get)]
    pub face_a: Option<PyFaceOrigin>,
    #[pyo3(get)]
    pub face_b: Option<PyFaceOrigin>,
}

#[pymethods]
impl PyDistanceResult {
    fn __float__(&self) -> f64 {
        self.distance_mm
    }

    fn __repr__(&self) -> String {
        format!(
            "DistanceResult({:.4} mm, a={}, b={})",
            self.distance_mm,
            fmt_origin_side(self.body_a.as_deref(), self.face_a.as_ref()),
            fmt_origin_side(self.body_b.as_deref(), self.face_b.as_ref()),
        )
    }
}

/// Exact boolean overlap volume between two solid targets, with intersection centroid,
/// bounding box, and source-line provenance on both sides when `overlaps` is `True`.
#[pyclass(name = "OverlapResult", module = "datum._native", from_py_object)]
#[derive(Clone, Debug)]
pub struct PyOverlapResult {
    #[pyo3(get)]
    pub volume_mm3: f64,
    #[pyo3(get)]
    pub overlaps: bool,
    #[pyo3(get)]
    pub body_a: Option<String>,
    #[pyo3(get)]
    pub body_b: Option<String>,
    #[pyo3(get)]
    pub centroid_mm: Option<Vec<f64>>,
    #[pyo3(get)]
    pub bbox_min: Option<Vec<f64>>,
    #[pyo3(get)]
    pub bbox_max: Option<Vec<f64>>,
    #[pyo3(get)]
    pub face_a: Option<PyFaceOrigin>,
    #[pyo3(get)]
    pub face_b: Option<PyFaceOrigin>,
}

#[pymethods]
impl PyOverlapResult {
    fn __float__(&self) -> f64 {
        self.volume_mm3
    }

    fn __bool__(&self) -> bool {
        self.overlaps
    }

    fn __repr__(&self) -> String {
        format!(
            "OverlapResult({:.4} mm³, overlaps={}, a={}, b={})",
            self.volume_mm3,
            self.overlaps,
            fmt_origin_side(self.body_a.as_deref(), self.face_a.as_ref()),
            fmt_origin_side(self.body_b.as_deref(), self.face_b.as_ref()),
        )
    }
}

/// One classified exact curve where a section plane intersects a body's boundary.
#[pyclass(name = "SectionCurveInfo", module = "datum._native", from_py_object)]
#[derive(Clone, Debug)]
pub struct PySectionCurveInfo {
    #[pyo3(get)]
    pub body: String,
    #[pyo3(get)]
    pub kind: String,
    #[pyo3(get)]
    pub start_2d: Vec<f64>,
    #[pyo3(get)]
    pub end_2d: Vec<f64>,
    #[pyo3(get)]
    pub points_2d: Vec<Vec<f64>>,
    #[pyo3(get)]
    pub points_3d: Vec<Vec<f64>>,
    #[pyo3(get)]
    pub center_2d: Option<Vec<f64>>,
    #[pyo3(get)]
    pub radius_mm: Option<f64>,
    #[pyo3(get)]
    pub length_mm: f64,
    #[pyo3(get)]
    pub face_origin: Option<PyFaceOrigin>,
}

#[pymethods]
impl PySectionCurveInfo {
    fn __repr__(&self) -> String {
        let loc = self
            .face_origin
            .as_ref()
            .filter(|f| !f.file.is_empty() && f.line > 0)
            .map(|f| format!(" at {}:{}", f.file, f.line))
            .unwrap_or_default();
        if let Some(r) = self.radius_mm {
            format!(
                "SectionCurveInfo(body={:?}, kind={:?}, r={:.3} mm, len={:.3} mm{})",
                self.body, self.kind, r, self.length_mm, loc
            )
        } else {
            format!(
                "SectionCurveInfo(body={:?}, kind={:?}, len={:.3} mm{})",
                self.body, self.kind, self.length_mm, loc
            )
        }
    }
}

/// One stitched 2D/3D contour loop from a planar cross-section.
#[pyclass(name = "SectionLoopInfo", module = "datum._native", from_py_object)]
#[derive(Clone, Debug)]
pub struct PySectionLoopInfo {
    #[pyo3(get)]
    pub body: String,
    #[pyo3(get)]
    pub closed: bool,
    #[pyo3(get)]
    pub points_2d: PyArrayBuffer,
    #[pyo3(get)]
    pub points_3d: PyArrayBuffer,
    #[pyo3(get)]
    pub area_mm2: f64,
    #[pyo3(get)]
    pub perimeter_mm: f64,
    #[pyo3(get)]
    pub centroid_2d: Vec<f64>,
}

#[pymethods]
impl PySectionLoopInfo {
    fn __repr__(&self) -> String {
        format!(
            "SectionLoopInfo(body={:?}, closed={}, area={:.3} mm², perimeter={:.3} mm, pts={})",
            self.body,
            self.closed,
            self.area_mm2,
            self.perimeter_mm,
            self.points_2d.size() / 2
        )
    }
}

/// Complete planar cross-section of a body or design: plane basis, exact curves with
/// face provenance, stitched loops, and net cross-sectional material area.
#[pyclass(name = "SectionResult", module = "datum._native", from_py_object)]
#[derive(Clone, Debug)]
pub struct PySectionResult {
    #[pyo3(get)]
    pub plane_origin: Vec<f64>,
    #[pyo3(get)]
    pub plane_normal: Vec<f64>,
    #[pyo3(get)]
    pub u_axis: Vec<f64>,
    #[pyo3(get)]
    pub v_axis: Vec<f64>,
    #[pyo3(get)]
    pub bodies: Vec<String>,
    #[pyo3(get)]
    pub curves: Vec<PySectionCurveInfo>,
    #[pyo3(get)]
    pub loops: Vec<PySectionLoopInfo>,
    #[pyo3(get)]
    pub total_area_mm2: f64,
}

#[pymethods]
impl PySectionResult {
    fn __repr__(&self) -> String {
        format!(
            "SectionResult(bodies={}, curves={}, loops={}, total_area={:.3} mm²)",
            self.bodies.len(),
            self.curves.len(),
            self.loops.len(),
            self.total_area_mm2
        )
    }
}

/// One exact ray–B-rep surface intersection with outward surface normal and source-line
/// provenance.
#[pyclass(name = "RayHit", module = "datum._native", from_py_object)]
#[derive(Clone, Debug)]
pub struct PyRayHit {
    #[pyo3(get)]
    pub ray_index: usize,
    #[pyo3(get)]
    pub distance_mm: f64,
    #[pyo3(get)]
    pub point_mm: Vec<f64>,
    #[pyo3(get)]
    pub normal: Option<Vec<f64>>,
    #[pyo3(get)]
    pub body: String,
    #[pyo3(get)]
    pub face_index: Option<usize>,
    #[pyo3(get)]
    pub face_origin: Option<PyFaceOrigin>,
}

#[pymethods]
impl PyRayHit {
    fn __float__(&self) -> f64 {
        self.distance_mm
    }

    fn __repr__(&self) -> String {
        let loc = self
            .face_origin
            .as_ref()
            .filter(|f| !f.file.is_empty() && f.line > 0)
            .map(|f| format!(" {}:{}", f.file, f.line))
            .unwrap_or_default();
        format!(
            "RayHit(ray={}, dist={:.4} mm, body={:?}, face={:?}{})",
            self.ray_index, self.distance_mm, self.body, self.face_index, loc
        )
    }
}

// ---------------------------------------------------------------------------
// Flexible QueryTarget extraction
// ---------------------------------------------------------------------------

/// Any geometry operand accepted by exact query functions (`distance`, `overlap_volume`,
/// `section`, `raycast`).
#[derive(Clone)]
pub(crate) enum QueryTarget {
    Body(PyBody),
    Design {
        shared: Arc<DesignShared>,
        session: SharedSession,
    },
    Face(Box<PyFaceRef>),
    Faces(Vec<PyFaceRef>),
    Point([f64; 3]),
    /// An intermediate IR solid (`HistoryNode`) lazily lowered in `session`.
    Intermediate {
        shared: Arc<DesignShared>,
        session: SharedSession,
        shape_id: ShapeId,
        name: String,
    },
}

impl QueryTarget {
    pub(crate) fn from_history_node(node: &crate::history::PyHistoryNode) -> Self {
        let name = match node.body_name.as_deref() {
            Some(b) => format!("{b}#{}", node.shape_id.0),
            None => format!("#{} {}", node.shape_id.0, node.kind),
        };
        Self::Intermediate {
            shared: Arc::clone(&node.shared),
            session: Arc::clone(&node.session),
            shape_id: node.shape_id,
            name,
        }
    }
}

/// Extract a [`QueryTarget`] from a Python `Body`, `Design`, `HistoryNode`, `FaceRef`,
/// sequence of `FaceRef`, or 3D point `(x, y, z)` (in mm / Length `Quantity`).
pub(crate) fn extract_target(obj: &Bound<'_, PyAny>, what: &str) -> PyResult<QueryTarget> {
    if let Ok(body) = obj.extract::<PyBody>() {
        return Ok(QueryTarget::Body(body));
    }
    if let Ok(design) = obj.cast::<PyDesign>() {
        let d_ref = design.borrow();
        let design_ref: &PyDesign = &d_ref;
        let (shared, session) = obj
            .py()
            .detach(|| design_ref.get_or_init_session())
            .map_err(PyRuntimeError::new_err)?;
        return Ok(QueryTarget::Design { shared, session });
    }
    if let Ok(node) = obj.extract::<crate::history::PyHistoryNode>() {
        return Ok(QueryTarget::from_history_node(&node));
    }
    if let Ok(face) = obj.extract::<PyFaceRef>() {
        return Ok(QueryTarget::Face(Box::new(face)));
    }

    // Reject strings/bytes/dicts before treating as a sequence.
    if obj.is_instance_of::<PyString>()
        || obj.is_instance_of::<PyBytes>()
        || obj.is_instance_of::<PyDict>()
    {
        return Err(PyTypeError::new_err(format!(
            "{what} must be a Body, Design, HistoryNode, FaceRef, sequence of FaceRef, or 3D point, got {}",
            obj.get_type().name()?
        )));
    }

    // Try sequence/iterable: either a non-empty list of FaceRefs or a 3D point.
    if let Ok(seq) = obj.cast::<PySequence>() {
        let len = seq.len()?;
        if len == 0 {
            return Err(PyValueError::new_err(format!(
                "{what} cannot be an empty sequence"
            )));
        }
        let first = seq.get_item(0)?;
        if first.extract::<PyFaceRef>().is_ok() {
            let mut faces = Vec::with_capacity(len);
            for i in 0..len {
                let item = seq.get_item(i)?;
                let f = item.extract::<PyFaceRef>().map_err(|_| {
                    PyTypeError::new_err(format!(
                        "{what}[{i}] must be a FaceRef when passing a face sequence"
                    ))
                })?;
                faces.push(f);
            }
            return Ok(QueryTarget::Faces(faces));
        }
        if len == 3 {
            let pt = [
                extract_length_mm(&seq.get_item(0)?, what)?,
                extract_length_mm(&seq.get_item(1)?, what)?,
                extract_length_mm(&seq.get_item(2)?, what)?,
            ];
            if !pt.iter().all(|v| v.is_finite()) {
                return Err(PyValueError::new_err(format!(
                    "{what} coordinates must be finite"
                )));
            }
            return Ok(QueryTarget::Point(pt));
        }
        return Err(PyValueError::new_err(format!(
            "{what} must be a Body, Design, FaceRef, sequence of FaceRef, or 3-element point (got sequence of length {len})"
        )));
    }

    // Fallback for 1D NumPy/ArrayBuffer 3D points that implement iteration but not PySequence.
    if let Ok(iter) = obj.try_iter() {
        let mut items = Vec::new();
        for item in iter {
            items.push(item?);
            if items.len() > 4 && items[0].extract::<PyFaceRef>().is_err() {
                break;
            }
        }
        if items.is_empty() {
            return Err(PyValueError::new_err(format!(
                "{what} cannot be an empty iterable"
            )));
        }
        if items[0].extract::<PyFaceRef>().is_ok() {
            let mut faces = Vec::with_capacity(items.len());
            for (i, it) in items.iter().enumerate() {
                let f = it.extract::<PyFaceRef>().map_err(|_| {
                    PyTypeError::new_err(format!(
                        "{what}[{i}] must be a FaceRef when passing a face sequence"
                    ))
                })?;
                faces.push(f);
            }
            return Ok(QueryTarget::Faces(faces));
        }
        if items.len() == 3 {
            let pt = [
                extract_length_mm(&items[0], what)?,
                extract_length_mm(&items[1], what)?,
                extract_length_mm(&items[2], what)?,
            ];
            if !pt.iter().all(|v| v.is_finite()) {
                return Err(PyValueError::new_err(format!(
                    "{what} coordinates must be finite"
                )));
            }
            return Ok(QueryTarget::Point(pt));
        }
    }

    Err(PyTypeError::new_err(format!(
        "{what} must be a Body, Design, FaceRef, sequence of FaceRef, or 3D point, got {}",
        obj.get_type().name()?
    )))
}

// ---------------------------------------------------------------------------
// Internal geometry, AABB, and cross-design lowering helpers
// ---------------------------------------------------------------------------

#[derive(Clone)]
struct SolidDescriptor {
    shared: Arc<DesignShared>,
    session: SharedSession,
    name: String,
    shape_id: Option<ShapeId>,
    handle: Handle,
    bbox_min: [f64; 3],
    bbox_max: [f64; 3],
    /// Rigid placement (`placed.at`) captured from the body's home session for
    /// cross-session transfer without ever locking two sessions at once.
    home_at: Option<Transform>,
    /// Index in `session.bodies` when the handle is an unmoved body entry.
    body_index: Option<usize>,
    /// True if this body is the unmodified single-part root in a non-assembly design.
    is_unmoved_single: bool,
    /// Relative move/rotate delta from the original body entry (for moved hardware bodies).
    hardware_delta: Option<Transform>,
}

#[derive(Clone)]
enum ResolvedItem {
    Solid(Box<SolidDescriptor>),
    Face {
        solid: Box<SolidDescriptor>,
        face_index: usize,
        bbox_min: [f64; 3],
        bbox_max: [f64; 3],
        origin: Box<PyFaceOrigin>,
    },
    Point([f64; 3]),
}

impl ResolvedItem {
    fn bbox(&self) -> ([f64; 3], [f64; 3]) {
        match self {
            Self::Solid(s) => (s.bbox_min, s.bbox_max),
            Self::Face {
                bbox_min, bbox_max, ..
            } => (*bbox_min, *bbox_max),
            Self::Point(p) => (*p, *p),
        }
    }

    fn body_name(&self) -> Option<&str> {
        match self {
            Self::Solid(s) => Some(&s.name),
            Self::Face { solid, .. } => Some(&solid.name),
            Self::Point(_) => None,
        }
    }
}

fn session_key(session: &SharedSession) -> usize {
    Arc::as_ptr(session) as usize
}

/// Exact Euclidean distance between two axis-aligned bounding boxes (0.0 if overlapping).
fn aabb_to_aabb_dist(amin: [f64; 3], amax: [f64; 3], bmin: [f64; 3], bmax: [f64; 3]) -> f64 {
    let mut d2 = 0.0;
    for k in 0..3 {
        let gap = if amax[k] < bmin[k] {
            bmin[k] - amax[k]
        } else if bmax[k] < amin[k] {
            amin[k] - bmax[k]
        } else {
            0.0
        };
        d2 += gap * gap;
    }
    d2.sqrt()
}

fn dist3(a: [f64; 3], b: [f64; 3]) -> f64 {
    let dx = a[0] - b[0];
    let dy = a[1] - b[1];
    let dz = a[2] - b[2];
    (dx * dx + dy * dy + dz * dz).sqrt()
}

fn dist2(a: [f64; 2], b: [f64; 2]) -> f64 {
    let dx = a[0] - b[0];
    let dy = a[1] - b[1];
    (dx * dx + dy * dy).sqrt()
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

fn norm3(v: [f64; 3]) -> f64 {
    dot3(v, v).sqrt()
}

fn normalize3(v: [f64; 3]) -> Option<[f64; 3]> {
    if !v.iter().all(|c| c.is_finite()) {
        return None;
    }
    let len = norm3(v);
    if !len.is_finite() || len <= 1e-12 {
        return None;
    }
    Some([v[0] / len, v[1] / len, v[2] / len])
}

/// Build a [`SolidDescriptor`] by inspecting `handle` in its home session (acquires
/// `session` lock once and releases it). If `need_transfer_info` is true, also captures
/// `home_at` so the solid can later be accurately imported into another session without
/// deadlocking.
fn describe_solid_in_home(
    shared: Arc<DesignShared>,
    session: SharedSession,
    name: String,
    shape_id: Option<ShapeId>,
    handle: Handle,
    need_transfer_info: bool,
) -> Result<SolidDescriptor, String> {
    let (bbox_min, bbox_max, body_index, is_unmoved_single, home_at, hardware_delta) = {
        let mut sess = lock_session(&session)?;
        let (bbox_min, bbox_max) = sess.bbox_for(handle)?;
        let body_index = sess.bodies.iter().position(|b| b.handle == handle);
        let is_unmoved_single =
            !sess.is_assembly && shared.design.spring_sites.is_empty() && body_index == Some(0);

        let mut home_at = None;
        let mut hardware_delta = None;
        if need_transfer_info && !is_unmoved_single {
            let placed = sess.display_mesh_for(handle, DEFAULT_DEFLECTION)?;
            home_at = Some(placed.at);
            if shape_id.is_none() && body_index.is_none() {
                // Moved hardware body: find original hardware entry with matching name to
                // extract the rigid move/rotate delta.
                if let Some(orig_idx) = sess
                    .bodies
                    .iter()
                    .position(|b| b.is_hardware && b.name == name)
                {
                    let orig_h = sess.bodies[orig_idx].handle;
                    let orig_placed = sess.display_mesh_for(orig_h, DEFAULT_DEFLECTION)?;
                    hardware_delta = Some(placed.at.compose(&orig_placed.at.inverse()));
                }
            }
        }
        (
            bbox_min,
            bbox_max,
            body_index,
            is_unmoved_single,
            home_at,
            hardware_delta,
        )
    };

    Ok(SolidDescriptor {
        shared,
        session,
        name,
        shape_id,
        handle,
        bbox_min,
        bbox_max,
        home_at,
        body_index,
        is_unmoved_single,
        hardware_delta,
    })
}

/// Expand a [`QueryTarget`] into [`ResolvedItem`]s (acquiring at most one session lock
/// at a time).
fn expand_target(
    target: &QueryTarget,
    include_hardware: bool,
    primary_session: Option<&SharedSession>,
) -> Result<Vec<ResolvedItem>, String> {
    match target {
        QueryTarget::Point(p) => Ok(vec![ResolvedItem::Point(*p)]),
        QueryTarget::Body(b) => {
            let need_transfer = primary_session.is_some_and(|p| !Arc::ptr_eq(p, &b.session));
            let desc = describe_solid_in_home(
                Arc::clone(&b.shared),
                Arc::clone(&b.session),
                b.name.clone(),
                b.shape_id,
                b.handle,
                need_transfer,
            )?;
            Ok(vec![ResolvedItem::Solid(Box::new(desc))])
        }
        QueryTarget::Intermediate {
            shared,
            session,
            shape_id,
            name,
        } => {
            let handle = {
                let mut sess = lock_session(session)?;
                sess.lower_intermediate(shared, *shape_id)?
            };
            let need_transfer = primary_session.is_some_and(|p| !Arc::ptr_eq(p, session));
            let desc = describe_solid_in_home(
                Arc::clone(shared),
                Arc::clone(session),
                name.clone(),
                Some(*shape_id),
                handle,
                need_transfer,
            )?;
            Ok(vec![ResolvedItem::Solid(Box::new(desc))])
        }
        QueryTarget::Design { shared, session } => {
            let need_transfer = primary_session.is_some_and(|p| !Arc::ptr_eq(p, session));
            let mut sess = lock_session(session)?;
            let selected: Vec<(usize, String, Option<ShapeId>, Handle)> = sess
                .bodies
                .iter()
                .enumerate()
                .filter(|(_, b)| (!b.is_hardware || include_hardware) && !b.is_environment)
                .map(|(idx, b)| (idx, b.name.clone(), b.shape_id, b.handle))
                .collect();
            if selected.is_empty() {
                return Err("design has no matching bodies".to_string());
            }
            let is_asm = sess.is_assembly || !shared.design.spring_sites.is_empty();
            let mut out = Vec::with_capacity(selected.len());
            for (idx, name, shape_id, handle) in selected {
                let (bbox_min, bbox_max) = sess.bbox_for(handle)?;
                let is_unmoved_single = !is_asm && idx == 0;
                let home_at = if need_transfer && !is_unmoved_single {
                    Some(sess.display_mesh_for(handle, DEFAULT_DEFLECTION)?.at)
                } else {
                    None
                };
                out.push(ResolvedItem::Solid(Box::new(SolidDescriptor {
                    shared: Arc::clone(shared),
                    session: Arc::clone(session),
                    name,
                    shape_id,
                    handle,
                    bbox_min,
                    bbox_max,
                    home_at,
                    body_index: Some(idx),
                    is_unmoved_single,
                    hardware_delta: None,
                })));
            }
            Ok(out)
        }
        QueryTarget::Face(f) => {
            let need_transfer = primary_session.is_some_and(|p| !Arc::ptr_eq(p, &f.session));
            let sid = resolve_face_shape_id(f);
            let solid = describe_solid_in_home(
                Arc::clone(&f.shared),
                Arc::clone(&f.session),
                f.body_name.clone(),
                sid,
                f.handle,
                need_transfer,
            )?;
            Ok(vec![ResolvedItem::Face {
                solid: Box::new(solid),
                face_index: f.face_index,
                bbox_min: f.bbox_min,
                bbox_max: f.bbox_max,
                origin: Box::new(f.origin.clone()),
            }])
        }
        QueryTarget::Faces(faces) => {
            if faces.is_empty() {
                return Err("face list cannot be empty".to_string());
            }
            // Cache solid descriptors per (session_ptr, handle) so a face set from one
            // body only queries its home session once.
            let mut desc_cache: BTreeMap<(usize, usize), SolidDescriptor> = BTreeMap::new();
            let mut out = Vec::with_capacity(faces.len());
            for f in faces {
                let key = (session_key(&f.session), f.handle.0);
                let solid = if let Some(existing) = desc_cache.get(&key) {
                    existing.clone()
                } else {
                    let need_transfer =
                        primary_session.is_some_and(|p| !Arc::ptr_eq(p, &f.session));
                    let sid = resolve_face_shape_id(f);
                    let d = describe_solid_in_home(
                        Arc::clone(&f.shared),
                        Arc::clone(&f.session),
                        f.body_name.clone(),
                        sid,
                        f.handle,
                        need_transfer,
                    )?;
                    desc_cache.insert(key, d.clone());
                    d
                };
                out.push(ResolvedItem::Face {
                    solid: Box::new(solid),
                    face_index: f.face_index,
                    bbox_min: f.bbox_min,
                    bbox_max: f.bbox_max,
                    origin: Box::new(f.origin.clone()),
                });
            }
            Ok(out)
        }
    }
}

fn resolve_face_shape_id(f: &PyFaceRef) -> Option<ShapeId> {
    if f.origin.shape_kind == "hardware" {
        return None;
    }
    // Check if the owning body is in the session to recover its root ShapeId (rather than
    // a leaf feature ShapeId).
    if let Ok(sess) = lock_session(&f.session) {
        if let Some(entry) = sess
            .bodies
            .iter()
            .find(|b| b.handle == f.handle || b.name == f.body_name)
        {
            return entry.shape_id;
        }
    }
    Some(f.shared.root)
}

fn target_primary_session(target: &QueryTarget) -> Option<SharedSession> {
    match target {
        QueryTarget::Body(b) => Some(Arc::clone(&b.session)),
        QueryTarget::Design { session, .. } => Some(Arc::clone(session)),
        QueryTarget::Face(f) => Some(Arc::clone(&f.session)),
        QueryTarget::Faces(fs) => fs.first().map(|f| Arc::clone(&f.session)),
        QueryTarget::Intermediate { session, .. } => Some(Arc::clone(session)),
        QueryTarget::Point(_) => None,
    }
}

/// Apply rigid transform `t` to `handle` via `backend.locate` (no-op when identity).
fn locate_transform(
    backend: &mut dyn GeometryBackend,
    handle: Handle,
    t: &Transform,
) -> Result<Handle, String> {
    let trans_zero = t.trans.iter().all(|v| v.abs() <= 1e-12);
    if trans_zero && t.rot_is_identity_within(1e-12) {
        return Ok(handle);
    }
    let (axis, angle) = t
        .axis_angle()
        .ok_or_else(|| "cross-design body transform is not a proper rigid motion".to_string())?;
    backend
        .locate(handle, axis, angle, t.trans)
        .map_err(|e| e.message)
}

/// Return a [`Handle`] valid inside `sess` (representing `primary_session`) for `solid`.
/// If `solid` already lives in `primary_session`, returns `solid.handle` directly;
/// otherwise lowers `solid` into `sess`'s backend under the caller's scratch `ArenaMark`,
/// applies any rigid assembly/move placement delta, and caches it in `foreign_cache`.
fn import_solid_handle(
    sess: &mut LoweredSession,
    primary_session: &SharedSession,
    solid: &SolidDescriptor,
    foreign_cache: &mut BTreeMap<(usize, usize), Handle>,
) -> Result<Handle, String> {
    if Arc::ptr_eq(primary_session, &solid.session) {
        return Ok(solid.handle);
    }
    let key = (session_key(&solid.session), solid.handle.0);
    if let Some(&cached) = foreign_cache.get(&key) {
        return Ok(cached);
    }

    let imported = if let Some(sid) = solid.shape_id {
        let lowered = lower_shape_to_memoized(&solid.shared.design, &mut *sess.backend, sid)
            .map_err(|ds| render_all_mapped(&ds, &solid.shared.source_map, Style::Plain))?;
        let raw_h = lowered.handle;
        if solid.is_unmoved_single {
            raw_h
        } else if let Some(home_at) = solid.home_at {
            // Compute exact rigid delta from the freshly lowered handle's own-frame
            // placement to `solid`'s world placement captured in its home session.
            let raw_placed = sess
                .backend
                .display_meshes(&[raw_h], &|_| DEFAULT_DEFLECTION)
                .into_iter()
                .next()
                .ok_or_else(|| "display_meshes returned no result during cross-design import".to_string())?
                .map_err(|e| e.message)?;
            let delta = home_at.compose(&raw_placed.at.inverse());
            locate_transform(&mut *sess.backend, raw_h, &delta)?
        } else {
            raw_h
        }
    } else {
        // Hardware body (fastener / nut / spring) from an assembly: lower via
        // `plan_deliverable` and pick the matching item.
        let scoped = solid.shared.design.scoped_to(solid.shared.root);
        let dplan =
            assembly_export::plan_deliverable(&scoped, solid.shared.root, &mut *sess.backend)
                .map_err(|ds| render_all_mapped(&ds, &solid.shared.source_map, Style::Plain))?;
        let item = solid
            .body_index
            .and_then(|i| dplan.plan.items.get(i))
            .or_else(|| {
                dplan.plan.items.iter().find(|it| {
                    let clean = it.name.split_once('\t').map_or(it.name.as_str(), |(_, inst)| inst);
                    clean == solid.name
                })
            })
            .ok_or_else(|| {
                format!(
                    "could not locate hardware body {:?} during cross-design import",
                    solid.name
                )
            })?;
        let raw_h = item.handle;
        if let Some(delta) = solid.hardware_delta {
            locate_transform(&mut *sess.backend, raw_h, &delta)?
        } else {
            raw_h
        }
    };

    foreign_cache.insert(key, imported);
    Ok(imported)
}

/// Resolve `face_origin_at_point` for a [`SolidDescriptor`], reusing `sess` if it already
/// owns `solid`, or locking `solid.session` separately afterwards.
fn resolve_face_origin_for_solid(
    solid: &SolidDescriptor,
    pt: [f64; 3],
    active: Option<(&SharedSession, &mut LoweredSession)>,
) -> Option<PyFaceOrigin> {
    if let Some((active_key, sess)) = active {
        if Arc::ptr_eq(active_key, &solid.session) {
            return sess
                .face_origin_at_point(&solid.shared, &solid.name, solid.shape_id, solid.handle, pt)
                .ok()
                .flatten()
                .map(|(_, o)| o);
        }
    }
    let mut foreign = lock_session(&solid.session).ok()?;
    foreign
        .face_origin_at_point(&solid.shared, &solid.name, solid.shape_id, solid.handle, pt)
        .ok()
        .flatten()
        .map(|(_, o)| o)
}

// ---------------------------------------------------------------------------
// 1. Exact Distance Query
// ---------------------------------------------------------------------------

/// Compute exact minimum distance between two [`QueryTarget`]s with face-origin
/// provenance and full GIL release.
pub(crate) fn distance_targets(
    py: Python<'_>,
    a: QueryTarget,
    b: QueryTarget,
) -> PyResult<PyDistanceResult> {
    py.detach(move || distance_targets_inner(&a, &b))
        .map_err(PyRuntimeError::new_err)
}

fn distance_targets_inner(a: &QueryTarget, b: &QueryTarget) -> Result<PyDistanceResult, String> {
    // Pure-Rust fast path: Point vs Point.
    if let (QueryTarget::Point(pa), QueryTarget::Point(pb)) = (a, b) {
        return Ok(PyDistanceResult {
            distance_mm: dist3(*pa, *pb),
            point_a: pa.to_vec(),
            point_b: pb.to_vec(),
            body_a: None,
            body_b: None,
            face_a: None,
            face_b: None,
        });
    }

    let primary_session = target_primary_session(a)
        .or_else(|| target_primary_session(b))
        .ok_or_else(|| "internal error: expected at least one geometry session".to_string())?;

    // Gather descriptors one session at a time (never lock two sessions concurrently).
    let items_a = expand_target(a, false, Some(&primary_session))?;
    let items_b = expand_target(b, false, Some(&primary_session))?;

    // Build all candidate pairs sorted ascending by exact AABB lower-bound distance.
    let mut pairs: Vec<(f64, usize, usize)> = Vec::with_capacity(items_a.len() * items_b.len());
    for (i, ia) in items_a.iter().enumerate() {
        let (amin, amax) = ia.bbox();
        for (j, ib) in items_b.iter().enumerate() {
            let (bmin, bmax) = ib.bbox();
            pairs.push((aabb_to_aabb_dist(amin, amax, bmin, bmax), i, j));
        }
    }
    pairs.sort_by(|x, y| {
        x.0.total_cmp(&y.0)
            .then_with(|| x.1.cmp(&y.1))
            .then_with(|| x.2.cmp(&y.2))
    });

    let mut best_dist = f64::INFINITY;
    let mut best_pt_a = [0.0; 3];
    let mut best_pt_b = [0.0; 3];
    let mut best_pair: Option<(usize, usize)> = None;
    let mut face_a_same: Option<PyFaceOrigin> = None;
    let mut face_b_same: Option<PyFaceOrigin> = None;

    {
        let mut sess = lock_session(&primary_session)?;
        let mark = sess.backend.arena_mark();
        let mut foreign_cache: BTreeMap<(usize, usize), Handle> = BTreeMap::new();
        let mut query_err: Option<String> = None;

        for (box_dist, i, j) in pairs {
            if box_dist > best_dist + 1e-6 {
                break;
            }
            let sub_a = match &items_a[i] {
                ResolvedItem::Point(p) => SubShape::Point(*p),
                ResolvedItem::Solid(s) => {
                    match import_solid_handle(&mut sess, &primary_session, s, &mut foreign_cache) {
                        Ok(h) => SubShape::Whole(h),
                        Err(e) => {
                            query_err = Some(e);
                            break;
                        }
                    }
                }
                ResolvedItem::Face {
                    solid, face_index, ..
                } => match import_solid_handle(&mut sess, &primary_session, solid, &mut foreign_cache)
                {
                    Ok(h) => SubShape::Face(h, *face_index as u32),
                    Err(e) => {
                        query_err = Some(e);
                        break;
                    }
                },
            };

            let sub_b = match &items_b[j] {
                ResolvedItem::Point(p) => SubShape::Point(*p),
                ResolvedItem::Solid(s) => {
                    match import_solid_handle(&mut sess, &primary_session, s, &mut foreign_cache) {
                        Ok(h) => SubShape::Whole(h),
                        Err(e) => {
                            query_err = Some(e);
                            break;
                        }
                    }
                }
                ResolvedItem::Face {
                    solid, face_index, ..
                } => match import_solid_handle(&mut sess, &primary_session, solid, &mut foreign_cache)
                {
                    Ok(h) => SubShape::Face(h, *face_index as u32),
                    Err(e) => {
                        query_err = Some(e);
                        break;
                    }
                },
            };

            let (d, pa, pb) = match (sub_a, sub_b) {
                (SubShape::Whole(ha), SubShape::Whole(hb)) => {
                    // Check BOTH separation (handles solid-nested-inside-solid where
                    // boundary-to-boundary closest_points can report > 0) and closest_points
                    // (supplies closest boundary witness points for face attribution).
                    let sep = sess.backend.separation(ha, hb);
                    let cp = sess.backend.closest_points(sub_a, sub_b);
                    match (sep, cp) {
                        (Ok(s), Ok(c)) => {
                            if s <= 1e-9 {
                                (0.0, c.a, c.b)
                            } else {
                                (s.min(c.distance).max(0.0), c.a, c.b)
                            }
                        }
                        (Ok(s), Err(_)) => {
                            let ca = sess.backend.centroid(ha).unwrap_or([0.0; 3]);
                            let cb = sess.backend.centroid(hb).unwrap_or([0.0; 3]);
                            (s.max(0.0), ca, cb)
                        }
                        (Err(_), Ok(c)) => (c.distance.max(0.0), c.a, c.b),
                        (Err(e), Err(_)) => {
                            query_err = Some(e.message);
                            break;
                        }
                    }
                }
                _ => match sess.backend.closest_points(sub_a, sub_b) {
                    Ok(c) => (c.distance.max(0.0), c.a, c.b),
                    Err(e) => {
                        query_err = Some(e.message);
                        break;
                    }
                },
            };

            if d < best_dist {
                best_dist = d;
                best_pt_a = pa;
                best_pt_b = pb;
                best_pair = Some((i, j));
                if best_dist <= 1e-12 {
                    break;
                }
            }
        }

        if !foreign_cache.is_empty() {
            let _ = sess.backend.arena_truncate(mark);
        }
        if let Some(e) = query_err {
            return Err(e);
        }

        // Resolve face origins for winning sides that belong to `primary_session` while we
        // already hold its lock.
        if let Some((bi, bj)) = best_pair {
            if let ResolvedItem::Solid(s) = &items_a[bi] {
                if Arc::ptr_eq(&primary_session, &s.session) {
                    face_a_same = resolve_face_origin_for_solid(
                        s,
                        best_pt_a,
                        Some((&primary_session, &mut sess)),
                    );
                }
            }
            if let ResolvedItem::Solid(s) = &items_b[bj] {
                if Arc::ptr_eq(&primary_session, &s.session) {
                    face_b_same = resolve_face_origin_for_solid(
                        s,
                        best_pt_b,
                        Some((&primary_session, &mut sess)),
                    );
                }
            }
        }
    }

    let (bi, bj) = best_pair.ok_or_else(|| "no valid target pairs to measure".to_string())?;

    let face_a = match &items_a[bi] {
        ResolvedItem::Point(_) => None,
        ResolvedItem::Face { origin, .. } => Some((**origin).clone()),
        ResolvedItem::Solid(s) => {
            if Arc::ptr_eq(&primary_session, &s.session) {
                face_a_same
            } else {
                resolve_face_origin_for_solid(s, best_pt_a, None)
            }
        }
    };
    let face_b = match &items_b[bj] {
        ResolvedItem::Point(_) => None,
        ResolvedItem::Face { origin, .. } => Some((**origin).clone()),
        ResolvedItem::Solid(s) => {
            if Arc::ptr_eq(&primary_session, &s.session) {
                face_b_same
            } else {
                resolve_face_origin_for_solid(s, best_pt_b, None)
            }
        }
    };

    Ok(PyDistanceResult {
        distance_mm: best_dist,
        point_a: best_pt_a.to_vec(),
        point_b: best_pt_b.to_vec(),
        body_a: items_a[bi].body_name().map(str::to_string),
        body_b: items_b[bj].body_name().map(str::to_string),
        face_a,
        face_b,
    })
}

/// Exact minimum distance between `a` and `b` (`Body`, `Design`, `HistoryNode`, `FaceRef`,
/// list of `FaceRef`, or 3D point `(x, y, z)` in mm).
#[pyfunction]
#[pyo3(signature = (a, b))]
pub fn distance(
    py: Python<'_>,
    a: &Bound<'_, PyAny>,
    b: &Bound<'_, PyAny>,
) -> PyResult<PyDistanceResult> {
    let ta = extract_target(a, "distance target a")?;
    let tb = extract_target(b, "distance target b")?;
    distance_targets(py, ta, tb)
}

// ---------------------------------------------------------------------------
// 2. Exact Overlap Volume Query
// ---------------------------------------------------------------------------

fn require_solids(
    target: &QueryTarget,
    what: &str,
    include_hardware: bool,
    primary_session: Option<&SharedSession>,
) -> Result<Vec<SolidDescriptor>, String> {
    match target {
        QueryTarget::Body(_) | QueryTarget::Design { .. } | QueryTarget::Intermediate { .. } => {
            let items = expand_target(target, include_hardware, primary_session)?;
            Ok(items
                .into_iter()
                .filter_map(|it| match it {
                    ResolvedItem::Solid(s) => Some(*s),
                    _ => None,
                })
                .collect())
        }
        QueryTarget::Face(_) | QueryTarget::Faces(_) | QueryTarget::Point(_) => Err(format!(
            "{what} must be a solid target (Body or Design), not a FaceRef or Point"
        )),
    }
}

/// Compute exact boolean overlap volume between two solid [`QueryTarget`]s with
/// intersection centroid, bounding box, and face-origin provenance.
pub(crate) fn overlap_volume_targets(
    py: Python<'_>,
    a: QueryTarget,
    b: QueryTarget,
) -> PyResult<PyOverlapResult> {
    // Reject non-solid targets with TypeError before detaching.
    for (t, label) in [(&a, "overlap_volume target a"), (&b, "overlap_volume target b")] {
        if matches!(
            t,
            QueryTarget::Face(_) | QueryTarget::Faces(_) | QueryTarget::Point(_)
        ) {
            return Err(PyTypeError::new_err(format!(
                "{label} must be a solid target (Body, Design, or HistoryNode)"
            )));
        }
    }
    py.detach(move || overlap_volume_targets_inner(&a, &b))
        .map_err(PyRuntimeError::new_err)
}

fn overlap_volume_targets_inner(
    a: &QueryTarget,
    b: &QueryTarget,
) -> Result<PyOverlapResult, String> {
    const OVERLAP_EPS: f64 = 1e-6;

    let primary_session = target_primary_session(a)
        .ok_or_else(|| "overlap_volume target a has no geometry session".to_string())?;

    let solids_a = require_solids(a, "overlap_volume target a", false, Some(&primary_session))?;
    let solids_b = require_solids(b, "overlap_volume target b", false, Some(&primary_session))?;
    if solids_a.is_empty() || solids_b.is_empty() {
        return Err("overlap_volume targets must contain at least one body".to_string());
    }

    let mut total_vol = 0.0_f64;
    let mut weighted_centroid = [0.0_f64; 3];
    let mut centroid_weight = 0.0_f64;
    let mut union_min: Option<[f64; 3]> = None;
    let mut union_max: Option<[f64; 3]> = None;

    let mut best_pair_vol = 0.0_f64;
    let mut best_pair: Option<(usize, usize)> = None;
    let mut best_ref_pt: Option<[f64; 3]> = None;

    let mut face_a_same: Option<PyFaceOrigin> = None;
    let mut face_b_same: Option<PyFaceOrigin> = None;

    {
        let mut sess = lock_session(&primary_session)?;
        let outer_mark = sess.backend.arena_mark();
        let mut foreign_cache: BTreeMap<(usize, usize), Handle> = BTreeMap::new();
        let mut query_err: Option<String> = None;

        'outer: for (i, sa) in solids_a.iter().enumerate() {
            for (j, sb) in solids_b.iter().enumerate() {
                if aabb_to_aabb_dist(sa.bbox_min, sa.bbox_max, sb.bbox_min, sb.bbox_max) > 1e-6 {
                    continue;
                }
                let ha = match import_solid_handle(
                    &mut sess,
                    &primary_session,
                    sa,
                    &mut foreign_cache,
                ) {
                    Ok(h) => h,
                    Err(e) => {
                        query_err = Some(e);
                        break 'outer;
                    }
                };
                let hb = match import_solid_handle(
                    &mut sess,
                    &primary_session,
                    sb,
                    &mut foreign_cache,
                ) {
                    Ok(h) => h,
                    Err(e) => {
                        query_err = Some(e);
                        break 'outer;
                    }
                };
                let vol = match sess.backend.common_volume(ha, hb) {
                    Ok(v) => v.max(0.0),
                    Err(e) => {
                        query_err = Some(e.message);
                        break 'outer;
                    }
                };
                if vol > OVERLAP_EPS {
                    total_vol += vol;
                    let inner_mark = sess.backend.arena_mark();
                    let mut pair_centroid: Option<[f64; 3]> = None;
                    let mut pair_bbox: Option<([f64; 3], [f64; 3])> = None;
                    if let Ok(h_inter) = sess.backend.intersect(ha, hb) {
                        if let Ok(c) = sess.backend.centroid(h_inter) {
                            if c.iter().all(|v| v.is_finite()) {
                                pair_centroid = Some(c);
                            }
                        }
                        if let Ok(bb) = sess.backend.measure_bbox_tight(h_inter) {
                            pair_bbox = Some((bb.min, bb.max));
                        }
                    }
                    let _ = sess.backend.arena_truncate(inner_mark);

                    if let Some(c) = pair_centroid {
                        for k in 0..3 {
                            weighted_centroid[k] += c[k] * vol;
                        }
                        centroid_weight += vol;
                    }
                    if let Some((bmin, bmax)) = pair_bbox {
                        union_min = Some(match union_min {
                            Some(cur) => [
                                cur[0].min(bmin[0]),
                                cur[1].min(bmin[1]),
                                cur[2].min(bmin[2]),
                            ],
                            None => bmin,
                        });
                        union_max = Some(match union_max {
                            Some(cur) => [
                                cur[0].max(bmax[0]),
                                cur[1].max(bmax[1]),
                                cur[2].max(bmax[2]),
                            ],
                            None => bmax,
                        });
                    }

                    if vol > best_pair_vol {
                        best_pair_vol = vol;
                        best_pair = Some((i, j));
                        best_ref_pt = pair_centroid.or_else(|| {
                            pair_bbox.map(|(lo, hi)| {
                                [
                                    0.5 * (lo[0] + hi[0]),
                                    0.5 * (lo[1] + hi[1]),
                                    0.5 * (lo[2] + hi[2]),
                                ]
                            })
                        });
                    }
                }
            }
        }

        if !foreign_cache.is_empty() {
            let _ = sess.backend.arena_truncate(outer_mark);
        }
        if let Some(e) = query_err {
            return Err(e);
        }

        if let (Some((bi, bj)), Some(ref_pt)) = (best_pair, best_ref_pt) {
            if Arc::ptr_eq(&primary_session, &solids_a[bi].session) {
                face_a_same = resolve_face_origin_for_solid(
                    &solids_a[bi],
                    ref_pt,
                    Some((&primary_session, &mut sess)),
                );
            }
            if Arc::ptr_eq(&primary_session, &solids_b[bj].session) {
                face_b_same = resolve_face_origin_for_solid(
                    &solids_b[bj],
                    ref_pt,
                    Some((&primary_session, &mut sess)),
                );
            }
        }
    }

    let overlaps = total_vol > OVERLAP_EPS;
    let centroid_mm = if centroid_weight > 0.0 {
        Some(vec![
            weighted_centroid[0] / centroid_weight,
            weighted_centroid[1] / centroid_weight,
            weighted_centroid[2] / centroid_weight,
        ])
    } else {
        None
    };

    let (body_a, body_b, face_a, face_b) = if let Some((bi, bj)) = best_pair {
        let fa = match best_ref_pt {
            Some(pt) if !Arc::ptr_eq(&primary_session, &solids_a[bi].session) => {
                resolve_face_origin_for_solid(&solids_a[bi], pt, None)
            }
            _ => face_a_same,
        };
        let fb = match best_ref_pt {
            Some(pt) if !Arc::ptr_eq(&primary_session, &solids_b[bj].session) => {
                resolve_face_origin_for_solid(&solids_b[bj], pt, None)
            }
            _ => face_b_same,
        };
        (
            Some(solids_a[bi].name.clone()),
            Some(solids_b[bj].name.clone()),
            fa,
            fb,
        )
    } else if solids_a.len() == 1 && solids_b.len() == 1 {
        (
            Some(solids_a[0].name.clone()),
            Some(solids_b[0].name.clone()),
            None,
            None,
        )
    } else {
        (None, None, None, None)
    };

    Ok(PyOverlapResult {
        volume_mm3: total_vol,
        overlaps,
        body_a,
        body_b,
        centroid_mm,
        bbox_min: union_min.map(|v| v.to_vec()),
        bbox_max: union_max.map(|v| v.to_vec()),
        face_a,
        face_b,
    })
}

/// Exact boolean overlap volume between two solid targets (`Body`, `Design`, or `HistoryNode`).
#[pyfunction]
#[pyo3(signature = (a, b))]
pub fn overlap_volume(
    py: Python<'_>,
    a: &Bound<'_, PyAny>,
    b: &Bound<'_, PyAny>,
) -> PyResult<PyOverlapResult> {
    let ta = extract_target(a, "overlap_volume target a")?;
    let tb = extract_target(b, "overlap_volume target b")?;
    overlap_volume_targets(py, ta, tb)
}

// ---------------------------------------------------------------------------
// 3. Exact Planar Cross-Section Query
// ---------------------------------------------------------------------------

#[derive(Clone, Copy, Debug)]
struct SectionPlaneSpec {
    origin: [f64; 3],
    normal: [f64; 3],
    u_axis: [f64; 3],
    v_axis: [f64; 3],
    /// `Some((axis, offset))` when directly axis-aligned (`0=X, 1=Y, 2=Z`), else `None`
    /// for an arbitrary plane solved via `locate` into `Z=0`.
    axis_aligned: Option<(usize, f64)>,
}

fn parse_section_plane(
    plane: Option<&str>,
    offset: Option<&Bound<'_, PyAny>>,
    x: Option<&Bound<'_, PyAny>>,
    y: Option<&Bound<'_, PyAny>>,
    z: Option<&Bound<'_, PyAny>>,
    origin: Option<&Bound<'_, PyAny>>,
    normal: Option<&Bound<'_, PyAny>>,
) -> PyResult<SectionPlaneSpec> {
    let has_xyz = usize::from(x.is_some()) + usize::from(y.is_some()) + usize::from(z.is_some());
    let has_plane = plane.is_some();
    let has_custom = origin.is_some() || normal.is_some();

    let mode_count = has_xyz + usize::from(has_plane) + usize::from(has_custom);
    if mode_count == 0 {
        return Err(PyValueError::new_err(
            "section requires a plane specification: pass one of x=, y=, z=, plane='xy'|'yz'|'xz', or normal= (with optional origin=)",
        ));
    }
    if mode_count > 1 {
        return Err(PyValueError::new_err(
            "section accepts only one plane specification at a time (x, y, z, plane, or origin/normal)",
        ));
    }

    let offset_mm = match offset {
        Some(o) => {
            let v = extract_length_mm(o, "section offset")?;
            if !v.is_finite() {
                return Err(PyValueError::new_err("section offset must be finite"));
            }
            Some(v)
        }
        None => None,
    };

    if let Some(xv) = x {
        if offset_mm.is_some() {
            return Err(PyValueError::new_err(
                "cannot combine x= with offset= in section()",
            ));
        }
        let c = extract_length_mm(xv, "section x")?;
        if !c.is_finite() {
            return Err(PyValueError::new_err("section x must be finite"));
        }
        return Ok(SectionPlaneSpec {
            origin: [c, 0.0, 0.0],
            normal: [1.0, 0.0, 0.0],
            u_axis: [0.0, 1.0, 0.0],
            v_axis: [0.0, 0.0, 1.0],
            axis_aligned: Some((0, c)),
        });
    }
    if let Some(yv) = y {
        if offset_mm.is_some() {
            return Err(PyValueError::new_err(
                "cannot combine y= with offset= in section()",
            ));
        }
        let c = extract_length_mm(yv, "section y")?;
        if !c.is_finite() {
            return Err(PyValueError::new_err("section y must be finite"));
        }
        return Ok(SectionPlaneSpec {
            origin: [0.0, c, 0.0],
            normal: [0.0, 1.0, 0.0],
            u_axis: [1.0, 0.0, 0.0],
            v_axis: [0.0, 0.0, 1.0],
            axis_aligned: Some((1, c)),
        });
    }
    if let Some(zv) = z {
        if offset_mm.is_some() {
            return Err(PyValueError::new_err(
                "cannot combine z= with offset= in section()",
            ));
        }
        let c = extract_length_mm(zv, "section z")?;
        if !c.is_finite() {
            return Err(PyValueError::new_err("section z must be finite"));
        }
        return Ok(SectionPlaneSpec {
            origin: [0.0, 0.0, c],
            normal: [0.0, 0.0, 1.0],
            u_axis: [1.0, 0.0, 0.0],
            v_axis: [0.0, 1.0, 0.0],
            axis_aligned: Some((2, c)),
        });
    }
    if let Some(p) = plane {
        let c = offset_mm.unwrap_or(0.0);
        return match p.to_ascii_lowercase().as_str() {
            "xy" | "yx" => Ok(SectionPlaneSpec {
                origin: [0.0, 0.0, c],
                normal: [0.0, 0.0, 1.0],
                u_axis: [1.0, 0.0, 0.0],
                v_axis: [0.0, 1.0, 0.0],
                axis_aligned: Some((2, c)),
            }),
            "yz" | "zy" => Ok(SectionPlaneSpec {
                origin: [c, 0.0, 0.0],
                normal: [1.0, 0.0, 0.0],
                u_axis: [0.0, 1.0, 0.0],
                v_axis: [0.0, 0.0, 1.0],
                axis_aligned: Some((0, c)),
            }),
            "xz" | "zx" => Ok(SectionPlaneSpec {
                origin: [0.0, c, 0.0],
                normal: [0.0, 1.0, 0.0],
                u_axis: [1.0, 0.0, 0.0],
                v_axis: [0.0, 0.0, 1.0],
                axis_aligned: Some((1, c)),
            }),
            _ => Err(PyValueError::new_err(format!(
                "unknown section plane {p:?}; expected 'xy', 'yz', or 'xz'"
            ))),
        };
    }

    // Custom plane: origin + normal
    let normal_any = normal.ok_or_else(|| {
        PyValueError::new_err("section with origin= also requires normal=(nx, ny, nz)")
    })?;
    let raw_n = extract_vec3_scalar(normal_any, "section normal")?;
    let n = normalize3(raw_n)
        .ok_or_else(|| PyValueError::new_err("section normal must be finite and non-zero"))?;
    let mut orig = match origin {
        Some(o) => extract_vec3_mm(o, "section origin")?,
        None => [0.0, 0.0, 0.0],
    };
    if !orig.iter().all(|v| v.is_finite()) {
        return Err(PyValueError::new_err("section origin must be finite"));
    }
    if let Some(off) = offset_mm {
        for k in 0..3 {
            orig[k] += off * n[k];
        }
    }

    let ref_v = if n[2].abs() < 0.9 {
        [0.0, 0.0, 1.0]
    } else {
        [0.0, 1.0, 0.0]
    };
    let u = normalize3(cross3(ref_v, n))
        .ok_or_else(|| PyValueError::new_err("failed to construct orthonormal basis for section"))?;
    let v = cross3(n, u);

    Ok(SectionPlaneSpec {
        origin: orig,
        normal: n,
        u_axis: u,
        v_axis: v,
        axis_aligned: None,
    })
}

impl SectionPlaneSpec {
    fn plane_2d_to_world_3d(&self, uv: [f64; 2]) -> [f64; 3] {
        [
            self.origin[0] + uv[0] * self.u_axis[0] + uv[1] * self.v_axis[0],
            self.origin[1] + uv[0] * self.u_axis[1] + uv[1] * self.v_axis[1],
            self.origin[2] + uv[0] * self.u_axis[2] + uv[1] * self.v_axis[2],
        ]
    }

    fn world_from_plane(&self) -> Transform {
        Transform {
            rot: [
                [self.u_axis[0], self.v_axis[0], self.normal[0]],
                [self.u_axis[1], self.v_axis[1], self.normal[1]],
                [self.u_axis[2], self.v_axis[2], self.normal[2]],
            ],
            trans: self.origin,
        }
    }
}

/// Internal curve representation for stitching into loops.
struct CurveForLoop {
    pts_2d: Vec<[f64; 2]>,
    is_full_circle: bool,
    circle_center: [f64; 2],
    circle_radius: f64,
}

fn polyline_length_2d(pts: &[[f64; 2]]) -> f64 {
    pts.windows(2).map(|w| dist2(w[0], w[1])).sum()
}

fn discretize_circle_2d(center: [f64; 2], radius: f64, start_angle: f64, segments: usize) -> Vec<[f64; 2]> {
    let mut pts = Vec::with_capacity(segments);
    for i in 0..segments {
        let theta = start_angle + 2.0 * PI * (i as f64) / (segments as f64);
        let (s, c) = theta.sin_cos();
        pts.push([center[0] + radius * c, center[1] + radius * s]);
    }
    pts
}

fn shoelace_area_and_centroid(pts: &[[f64; 2]]) -> (f64, [f64; 2]) {
    let n = pts.len();
    if n < 3 {
        let c = if n == 0 {
            [0.0, 0.0]
        } else {
            let sx: f64 = pts.iter().map(|p| p[0]).sum();
            let sy: f64 = pts.iter().map(|p| p[1]).sum();
            [sx / (n as f64), sy / (n as f64)]
        };
        return (0.0, c);
    }
    let mut twice_area = 0.0_f64;
    let mut cx = 0.0_f64;
    let mut cy = 0.0_f64;
    for i in 0..n {
        let p = pts[i];
        let q = pts[(i + 1) % n];
        let cross = p[0] * q[1] - q[0] * p[1];
        twice_area += cross;
        cx += (p[0] + q[0]) * cross;
        cy += (p[1] + q[1]) * cross;
    }
    let area = 0.5 * twice_area.abs();
    let centroid = if twice_area.abs() > 1e-12 {
        [cx / (3.0 * twice_area), cy / (3.0 * twice_area)]
    } else {
        let sx: f64 = pts.iter().map(|p| p[0]).sum();
        let sy: f64 = pts.iter().map(|p| p[1]).sum();
        [sx / (n as f64), sy / (n as f64)]
    };
    (area, centroid)
}

fn open_polyline_centroid(pts: &[[f64; 2]]) -> [f64; 2] {
    if pts.is_empty() {
        return [0.0, 0.0];
    }
    if pts.len() == 1 {
        return pts[0];
    }
    let mut total = 0.0_f64;
    let mut cx = 0.0_f64;
    let mut cy = 0.0_f64;
    for w in pts.windows(2) {
        let l = dist2(w[0], w[1]);
        cx += 0.5 * (w[0][0] + w[1][0]) * l;
        cy += 0.5 * (w[0][1] + w[1][1]) * l;
        total += l;
    }
    if total > 1e-12 {
        [cx / total, cy / total]
    } else {
        pts[0]
    }
}

/// Standard 2D ray-casting point-in-polygon test.
fn point_in_polygon_2d(pt: [f64; 2], poly: &[[f64; 2]]) -> bool {
    let n = poly.len();
    if n < 3 {
        return false;
    }
    let mut inside = false;
    let mut j = n - 1;
    for i in 0..n {
        let pi = poly[i];
        let pj = poly[j];
        let crosses_y = (pi[1] > pt[1]) != (pj[1] > pt[1]);
        if crosses_y {
            let x_intersect = (pj[0] - pi[0]) * (pt[1] - pi[1]) / (pj[1] - pi[1]) + pi[0];
            if pt[0] < x_intersect {
                inside = !inside;
            }
        }
        j = i;
    }
    inside
}

struct BuiltLoop {
    info: PySectionLoopInfo,
    poly_2d: Vec<[f64; 2]>,
    closed: bool,
    area: f64,
}

fn stitch_body_loops(
    body_name: &str,
    plane: &SectionPlaneSpec,
    curves: Vec<CurveForLoop>,
) -> (Vec<PySectionLoopInfo>, f64) {
    const STITCH_TOL: f64 = 1e-3;
    const CIRCLE_SEGMENTS: usize = 64;

    let mut built: Vec<BuiltLoop> = Vec::new();
    let mut open_segs: Vec<Vec<[f64; 2]>> = Vec::new();

    for c in curves {
        if c.is_full_circle {
            let start_ang = c
                .pts_2d
                .first()
                .map(|p| (p[1] - c.circle_center[1]).atan2(p[0] - c.circle_center[0]))
                .unwrap_or(0.0);
            let poly = discretize_circle_2d(c.circle_center, c.circle_radius, start_ang, CIRCLE_SEGMENTS);
            let area = PI * c.circle_radius * c.circle_radius;
            let perim = 2.0 * PI * c.circle_radius;
            let pts_3d: Vec<[f64; 3]> = poly.iter().map(|&p| plane.plane_2d_to_world_3d(p)).collect();
            let flat_2d: Vec<f64> = poly.iter().flat_map(|p| *p).collect();
            let flat_3d: Vec<f64> = pts_3d.iter().flat_map(|p| *p).collect();
            built.push(BuiltLoop {
                info: PySectionLoopInfo {
                    body: body_name.to_string(),
                    closed: true,
                    points_2d: PyArrayBuffer::from_f64(flat_2d, &[poly.len(), 2]),
                    points_3d: PyArrayBuffer::from_f64(flat_3d, &[pts_3d.len(), 3]),
                    area_mm2: area,
                    perimeter_mm: perim,
                    centroid_2d: vec![c.circle_center[0], c.circle_center[1]],
                },
                poly_2d: poly,
                closed: true,
                area,
            });
            continue;
        }

        if c.pts_2d.len() < 2 {
            continue;
        }
        // Single self-closed curve (e.g. closed spline).
        if c.pts_2d.len() >= 4 && dist2(c.pts_2d[0], *c.pts_2d.last().unwrap()) <= STITCH_TOL {
            let mut poly = c.pts_2d;
            poly.pop();
            let (area, centroid) = shoelace_area_and_centroid(&poly);
            let mut perim = polyline_length_2d(&poly);
            if let (Some(&f), Some(&l)) = (poly.first(), poly.last()) {
                perim += dist2(l, f);
            }
            let pts_3d: Vec<[f64; 3]> = poly.iter().map(|&p| plane.plane_2d_to_world_3d(p)).collect();
            let flat_2d: Vec<f64> = poly.iter().flat_map(|p| *p).collect();
            let flat_3d: Vec<f64> = pts_3d.iter().flat_map(|p| *p).collect();
            built.push(BuiltLoop {
                info: PySectionLoopInfo {
                    body: body_name.to_string(),
                    closed: true,
                    points_2d: PyArrayBuffer::from_f64(flat_2d, &[poly.len(), 2]),
                    points_3d: PyArrayBuffer::from_f64(flat_3d, &[pts_3d.len(), 3]),
                    area_mm2: area,
                    perimeter_mm: perim,
                    centroid_2d: vec![centroid[0], centroid[1]],
                },
                poly_2d: poly,
                closed: true,
                area,
            });
        } else {
            open_segs.push(c.pts_2d);
        }
    }

    // Greedily stitch open curves end-to-end within `STITCH_TOL`.
    let mut used = vec![false; open_segs.len()];
    for seed in 0..open_segs.len() {
        if used[seed] {
            continue;
        }
        used[seed] = true;
        let mut chain = open_segs[seed].clone();

        loop {
            let tail = *chain.last().unwrap();
            let mut best_match: Option<(usize, bool, f64)> = None; // (idx, reverse, dist)
            for idx in 0..open_segs.len() {
                if used[idx] {
                    continue;
                }
                let seg = &open_segs[idx];
                let d_start = dist2(tail, seg[0]);
                let d_end = dist2(tail, *seg.last().unwrap());
                let (rev, d) = if d_start <= d_end {
                    (false, d_start)
                } else {
                    (true, d_end)
                };
                if d <= STITCH_TOL && best_match.is_none_or(|(_, _, bd)| d < bd) {
                    best_match = Some((idx, rev, d));
                }
            }
            if let Some((idx, rev, _)) = best_match {
                used[idx] = true;
                let seg = &open_segs[idx];
                if rev {
                    for &p in seg.iter().rev().skip(1) {
                        chain.push(p);
                    }
                } else {
                    for &p in seg.iter().skip(1) {
                        chain.push(p);
                    }
                }
                if chain.len() >= 3 && dist2(chain[0], *chain.last().unwrap()) <= STITCH_TOL {
                    break;
                }
            } else {
                // Also try extending backwards from chain[0] in case the seed started mid-open-chain.
                let head = chain[0];
                let mut back_match: Option<(usize, bool, f64)> = None;
                for idx in 0..open_segs.len() {
                    if used[idx] {
                        continue;
                    }
                    let seg = &open_segs[idx];
                    let d_end = dist2(head, *seg.last().unwrap());
                    let d_start = dist2(head, seg[0]);
                    let (rev, d) = if d_end <= d_start {
                        (false, d_end)
                    } else {
                        (true, d_start)
                    };
                    if d <= STITCH_TOL && back_match.is_none_or(|(_, _, bd)| d < bd) {
                        back_match = Some((idx, rev, d));
                    }
                }
                if let Some((idx, rev, _)) = back_match {
                    used[idx] = true;
                    let seg = &open_segs[idx];
                    let mut prefix: Vec<[f64; 2]> = if rev {
                        seg.iter().rev().copied().collect()
                    } else {
                        seg.clone()
                    };
                    prefix.pop(); // drop shared vertex
                    prefix.extend(chain);
                    chain = prefix;
                } else {
                    break;
                }
            }
        }

        let is_closed =
            chain.len() >= 3 && dist2(chain[0], *chain.last().unwrap()) <= STITCH_TOL;
        if is_closed {
            chain.pop(); // remove duplicate closing vertex
            let (area, centroid) = shoelace_area_and_centroid(&chain);
            let mut perim = polyline_length_2d(&chain);
            if let (Some(&f), Some(&l)) = (chain.first(), chain.last()) {
                perim += dist2(l, f);
            }
            let pts_3d: Vec<[f64; 3]> = chain
                .iter()
                .map(|&p| plane.plane_2d_to_world_3d(p))
                .collect();
            let flat_2d: Vec<f64> = chain.iter().flat_map(|p| *p).collect();
            let flat_3d: Vec<f64> = pts_3d.iter().flat_map(|p| *p).collect();
            built.push(BuiltLoop {
                info: PySectionLoopInfo {
                    body: body_name.to_string(),
                    closed: true,
                    points_2d: PyArrayBuffer::from_f64(flat_2d, &[chain.len(), 2]),
                    points_3d: PyArrayBuffer::from_f64(flat_3d, &[pts_3d.len(), 3]),
                    area_mm2: area,
                    perimeter_mm: perim,
                    centroid_2d: vec![centroid[0], centroid[1]],
                },
                poly_2d: chain,
                closed: true,
                area,
            });
        } else {
            let perim = polyline_length_2d(&chain);
            let centroid = open_polyline_centroid(&chain);
            let pts_3d: Vec<[f64; 3]> = chain
                .iter()
                .map(|&p| plane.plane_2d_to_world_3d(p))
                .collect();
            let flat_2d: Vec<f64> = chain.iter().flat_map(|p| *p).collect();
            let flat_3d: Vec<f64> = pts_3d.iter().flat_map(|p| *p).collect();
            built.push(BuiltLoop {
                info: PySectionLoopInfo {
                    body: body_name.to_string(),
                    closed: false,
                    points_2d: PyArrayBuffer::from_f64(flat_2d, &[chain.len(), 2]),
                    points_3d: PyArrayBuffer::from_f64(flat_3d, &[pts_3d.len(), 3]),
                    area_mm2: 0.0,
                    perimeter_mm: perim,
                    centroid_2d: vec![centroid[0], centroid[1]],
                },
                poly_2d: chain,
                closed: false,
                area: 0.0,
            });
        }
    }

    // Compute net material area for this body using even-odd containment (holes subtract!).
    let mut closed_indices: Vec<usize> = built
        .iter()
        .enumerate()
        .filter_map(|(i, b)| b.closed.then_some(i))
        .collect();
    closed_indices.sort_by(|&a, &b| built[b].area.total_cmp(&built[a].area));

    let mut net_area = 0.0_f64;
    for (rank, &idx) in closed_indices.iter().enumerate() {
        let Some(&sample_pt) = built[idx].poly_2d.first() else {
            continue;
        };
        let mut depth = 0usize;
        for &outer_idx in &closed_indices[..rank] {
            if point_in_polygon_2d(sample_pt, &built[outer_idx].poly_2d) {
                depth += 1;
            }
        }
        if depth.is_multiple_of(2) {
            net_area += built[idx].area;
        } else {
            net_area -= built[idx].area;
        }
    }

    let infos = built.into_iter().map(|b| b.info).collect();
    (infos, net_area.max(0.0))
}

/// Compute exact planar cross-section of a solid [`QueryTarget`].
#[allow(clippy::too_many_arguments)]
pub(crate) fn section_target(
    py: Python<'_>,
    target: QueryTarget,
    plane: Option<&str>,
    offset: Option<&Bound<'_, PyAny>>,
    x: Option<&Bound<'_, PyAny>>,
    y: Option<&Bound<'_, PyAny>>,
    z: Option<&Bound<'_, PyAny>>,
    origin: Option<&Bound<'_, PyAny>>,
    normal: Option<&Bound<'_, PyAny>>,
    include_hardware: bool,
) -> PyResult<PySectionResult> {
    if matches!(
        target,
        QueryTarget::Face(_) | QueryTarget::Faces(_) | QueryTarget::Point(_)
    ) {
        return Err(PyTypeError::new_err(
            "section target must be a Body, Design, or HistoryNode",
        ));
    }
    let spec = parse_section_plane(plane, offset, x, y, z, origin, normal)?;
    py.detach(move || section_target_inner(&target, &spec, include_hardware))
        .map_err(PyRuntimeError::new_err)
}

fn section_target_inner(
    target: &QueryTarget,
    spec: &SectionPlaneSpec,
    include_hardware: bool,
) -> Result<PySectionResult, String> {
    let solids = require_solids(target, "section target", include_hardware, None)?;
    if solids.is_empty() {
        return Err("section target has no matching bodies".to_string());
    }

    let session = Arc::clone(&solids[0].session);
    let world_from_plane = spec.world_from_plane();
    let plane_from_world = world_from_plane.inverse();

    let mut body_names = Vec::new();
    let mut all_curves = Vec::new();
    let mut all_loops = Vec::new();
    let mut total_area = 0.0_f64;

    let mut sess = lock_session(&session)?;

    for solid in &solids {
        let (raw_curves, classify_axis, transform_back) = match spec.axis_aligned {
            Some((axis, off)) => {
                // Quick AABB check: skip if plane is strictly outside the body's AABB.
                if off < solid.bbox_min[axis] - 1e-6 || off > solid.bbox_max[axis] + 1e-6 {
                    continue;
                }
                let cs = sess
                    .backend
                    .section_curves(solid.handle, axis, off)
                    .map_err(|e| e.message)?;
                (cs, axis, false)
            }
            None => {
                let mark = sess.backend.arena_mark();
                let located = locate_transform(&mut *sess.backend, solid.handle, &plane_from_world);
                let cs = match located {
                    Ok(lh) => sess.backend.section_curves(lh, 2, 0.0).map_err(|e| e.message),
                    Err(e) => Err(e),
                };
                let _ = sess.backend.arena_truncate(mark);
                (cs?, 2, true)
            }
        };

        if raw_curves.is_empty() {
            continue;
        }
        body_names.push(solid.name.clone());

        let mut loop_curves = Vec::with_capacity(raw_curves.len());
        for raw in &raw_curves {
            let classified = classify_curve(classify_axis, raw);

            let (kind, pts_2d, center_2d, radius_mm, length_mm, is_full_circle) = match classified {
                Planar::Line { from, to, .. } => {
                    let len = dist2(from, to);
                    ("line".to_string(), vec![from, to], None, None, len, false)
                }
                Planar::Arc {
                    centre,
                    radius,
                    from,
                    to,
                    ..
                } => {
                    let chord = dist2(from, to);
                    let full = radius > 1e-9 && chord <= 1e-4 * radius.max(1.0);
                    if full {
                        let start_ang = (from[1] - centre[1]).atan2(from[0] - centre[0]);
                        let mut sampled = discretize_circle_2d(centre, radius, start_ang, 64);
                        if let Some(&first) = sampled.first() {
                            sampled.push(first);
                        }
                        (
                            "circle".to_string(),
                            sampled,
                            Some(centre),
                            Some(radius),
                            2.0 * PI * radius,
                            true,
                        )
                    } else {
                        let mut sampled: Vec<[f64; 2]> = raw
                            .points
                            .iter()
                            .map(|&p| datum_core::inspect::plane_coords(classify_axis, p))
                            .collect();
                        if sampled.len() < 2 {
                            sampled = vec![from, to];
                        }
                        // Compute exact arc sweep along the sampled points around `centre`.
                        let mut sweep = 0.0_f64;
                        for w in sampled.windows(2) {
                            let a0 = (w[0][1] - centre[1]).atan2(w[0][0] - centre[0]);
                            let a1 = (w[1][1] - centre[1]).atan2(w[1][0] - centre[0]);
                            let mut da = a1 - a0;
                            while da > PI {
                                da -= 2.0 * PI;
                            }
                            while da < -PI {
                                da += 2.0 * PI;
                            }
                            sweep += da;
                        }
                        let len = (sweep.abs() * radius).max(polyline_length_2d(&sampled));
                        (
                            "arc".to_string(),
                            sampled,
                            Some(centre),
                            Some(radius),
                            len,
                            false,
                        )
                    }
                }
                Planar::Curve { points } => {
                    let len = polyline_length_2d(&points);
                    ("curve".to_string(), points, None, None, len, false)
                }
            };

            let pts_3d: Vec<[f64; 3]> = if transform_back || is_full_circle {
                pts_2d
                    .iter()
                    .map(|&uv| spec.plane_2d_to_world_3d(uv))
                    .collect()
            } else if raw.points.len() == pts_2d.len() {
                raw.points.clone()
            } else {
                pts_2d
                    .iter()
                    .map(|&uv| spec.plane_2d_to_world_3d(uv))
                    .collect()
            };

            let start_2d = pts_2d.first().copied().unwrap_or([0.0, 0.0]);
            let end_2d = pts_2d.last().copied().unwrap_or(start_2d);

            // Pick a representative interior 3D point on the curve for face-origin lookup.
            let mid_3d = if pts_3d.len() >= 3 {
                pts_3d[pts_3d.len() / 2]
            } else if pts_3d.len() == 2 {
                [
                    0.5 * (pts_3d[0][0] + pts_3d[1][0]),
                    0.5 * (pts_3d[0][1] + pts_3d[1][1]),
                    0.5 * (pts_3d[0][2] + pts_3d[1][2]),
                ]
            } else {
                pts_3d.first().copied().unwrap_or(spec.origin)
            };

            let face_origin = sess
                .face_origin_at_point(&solid.shared, &solid.name, solid.shape_id, solid.handle, mid_3d)
                .ok()
                .flatten()
                .map(|(_, o)| o);

            loop_curves.push(CurveForLoop {
                pts_2d: pts_2d.clone(),
                is_full_circle,
                circle_center: center_2d.unwrap_or([0.0, 0.0]),
                circle_radius: radius_mm.unwrap_or(0.0),
            });

            all_curves.push(PySectionCurveInfo {
                body: solid.name.clone(),
                kind,
                start_2d: start_2d.to_vec(),
                end_2d: end_2d.to_vec(),
                points_2d: pts_2d.into_iter().map(|p| p.to_vec()).collect(),
                points_3d: pts_3d.into_iter().map(|p| p.to_vec()).collect(),
                center_2d: center_2d.map(|c| c.to_vec()),
                radius_mm,
                length_mm,
                face_origin,
            });
        }

        let (body_loops, body_area) = stitch_body_loops(&solid.name, spec, loop_curves);
        total_area += body_area;
        all_loops.extend(body_loops);
    }

    Ok(PySectionResult {
        plane_origin: spec.origin.to_vec(),
        plane_normal: spec.normal.to_vec(),
        u_axis: spec.u_axis.to_vec(),
        v_axis: spec.v_axis.to_vec(),
        bodies: body_names,
        curves: all_curves,
        loops: all_loops,
        total_area_mm2: total_area,
    })
}

/// Exact planar cross-section of a `Body`, `Design`, or `HistoryNode`.
#[pyfunction]
#[allow(clippy::too_many_arguments)]
#[pyo3(signature = (target, plane=None, offset=None, x=None, y=None, z=None, origin=None, normal=None, include_hardware=false))]
pub fn section(
    py: Python<'_>,
    target: &Bound<'_, PyAny>,
    plane: Option<&str>,
    offset: Option<&Bound<'_, PyAny>>,
    x: Option<&Bound<'_, PyAny>>,
    y: Option<&Bound<'_, PyAny>>,
    z: Option<&Bound<'_, PyAny>>,
    origin: Option<&Bound<'_, PyAny>>,
    normal: Option<&Bound<'_, PyAny>>,
    include_hardware: bool,
) -> PyResult<PySectionResult> {
    let t = extract_target(target, "section target")?;
    section_target(
        py,
        t,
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

// ---------------------------------------------------------------------------
// 4. Exact Raycast Query
// ---------------------------------------------------------------------------

/// Extract either a single 3-vector `(is_batch=false, len=1)` or a batch of N 3-vectors
/// `(is_batch=true, len=N)` from tuples/lists, `Quantity` sequences, or NumPy /
/// `ArrayBuffer` 1D `(3,)` / 2D `(N, 3)` buffers.
fn extract_ray_vecs(
    obj: &Bound<'_, PyAny>,
    is_length: bool,
    what: &str,
) -> PyResult<(bool, Vec<[f64; 3]>)> {
    // Fast path: PEP 3118 buffer protocol (NumPy float64/float32 arrays, PyArrayBuffer).
    if let Ok(buf) = PyBuffer::<f64>::get(obj) {
        let shape = buf.shape();
        if shape == [3] {
            let slice = buf
                .to_vec(obj.py())
                .map_err(|e| PyValueError::new_err(format!("{what}: {e}")))?;
            return Ok((false, vec![[slice[0], slice[1], slice[2]]]));
        }
        if shape.len() == 2 && shape[1] == 3 {
            let n = shape[0];
            let slice = buf
                .to_vec(obj.py())
                .map_err(|e| PyValueError::new_err(format!("{what}: {e}")))?;
            let (chunks, _) = slice.as_chunks::<3>();
            let mut out = Vec::with_capacity(n);
            for &chunk in chunks {
                out.push(chunk);
            }
            return Ok((true, out));
        }
        return Err(PyValueError::new_err(format!(
            "{what} array must have shape (3,) or (N, 3), got {shape:?}"
        )));
    }
    if let Ok(buf) = PyBuffer::<f32>::get(obj) {
        let shape = buf.shape();
        if shape == [3] {
            let slice = buf
                .to_vec(obj.py())
                .map_err(|e| PyValueError::new_err(format!("{what}: {e}")))?;
            return Ok((
                false,
                vec![[slice[0] as f64, slice[1] as f64, slice[2] as f64]],
            ));
        }
        if shape.len() == 2 && shape[1] == 3 {
            let n = shape[0];
            let slice = buf
                .to_vec(obj.py())
                .map_err(|e| PyValueError::new_err(format!("{what}: {e}")))?;
            let (chunks, _) = slice.as_chunks::<3>();
            let mut out = Vec::with_capacity(n);
            for &chunk in chunks {
                out.push([chunk[0] as f64, chunk[1] as f64, chunk[2] as f64]);
            }
            return Ok((true, out));
        }
        return Err(PyValueError::new_err(format!(
            "{what} array must have shape (3,) or (N, 3), got {shape:?}"
        )));
    }

    if obj.is_instance_of::<PyString>()
        || obj.is_instance_of::<PyBytes>()
        || obj.is_instance_of::<PyDict>()
    {
        return Err(PyTypeError::new_err(format!(
            "{what} must be a 3-vector or sequence of 3-vectors"
        )));
    }

    let extract_one = |item: &Bound<'_, PyAny>| -> PyResult<[f64; 3]> {
        if is_length {
            extract_vec3_mm(item, what)
        } else {
            extract_vec3_scalar(item, what)
        }
    };

    // Python sequence (tuple/list or NumPy int/object array).
    if let Ok(seq) = obj.cast::<PySequence>() {
        let len = seq.len()?;
        if len == 0 {
            return Ok((true, Vec::new()));
        }
        let first = seq.get_item(0)?;
        // If element 0 is itself a sequence (not str/bytes), treat as batch of N rays.
        let first_is_nested = !first.is_instance_of::<PyString>()
            && !first.is_instance_of::<PyBytes>()
            && (first.is_instance_of::<PyTuple>()
                || first.is_instance_of::<PyList>()
                || first.cast::<PySequence>().is_ok()
                || first.try_iter().is_ok());
        if first_is_nested {
            let mut out = Vec::with_capacity(len);
            for i in 0..len {
                let item = seq.get_item(i)?;
                // Allow nested sequences of any iterable type (e.g. NumPy rows).
                let vec3 = extract_one(&item).or_else(|_| {
                    let row: Vec<Bound<'_, PyAny>> = item
                        .try_iter()?
                        .collect::<PyResult<Vec<_>>>()?;
                    if row.len() != 3 {
                        return Err(PyValueError::new_err(format!(
                            "{what}[{i}] must have 3 elements, got {}",
                            row.len()
                        )));
                    }
                    if is_length {
                        Ok([
                            extract_length_mm(&row[0], what)?,
                            extract_length_mm(&row[1], what)?,
                            extract_length_mm(&row[2], what)?,
                        ])
                    } else {
                        Ok([
                            crate::session::extract_scalar(&row[0], what)?,
                            crate::session::extract_scalar(&row[1], what)?,
                            crate::session::extract_scalar(&row[2], what)?,
                        ])
                    }
                })?;
                out.push(vec3);
            }
            return Ok((true, out));
        }
        if len == 3 {
            let v = if is_length {
                [
                    extract_length_mm(&seq.get_item(0)?, what)?,
                    extract_length_mm(&seq.get_item(1)?, what)?,
                    extract_length_mm(&seq.get_item(2)?, what)?,
                ]
            } else {
                [
                    crate::session::extract_scalar(&seq.get_item(0)?, what)?,
                    crate::session::extract_scalar(&seq.get_item(1)?, what)?,
                    crate::session::extract_scalar(&seq.get_item(2)?, what)?,
                ]
            };
            return Ok((false, vec![v]));
        }
        return Err(PyValueError::new_err(format!(
            "{what} must be a 3-vector or sequence of 3-vectors, got length {len}"
        )));
    }

    Err(PyTypeError::new_err(format!(
        "{what} must be a 3-vector or sequence/array of 3-vectors, got {}",
        obj.get_type().name()?
    )))
}

/// Slab test: returns `true` if ray `o + t * d` (`0 <= t <= max_t`) intersects the tight
/// world AABB `[bmin, bmax]` (padded slightly for grazing rays).
fn ray_intersects_aabb(
    o: [f64; 3],
    d: [f64; 3],
    bmin: [f64; 3],
    bmax: [f64; 3],
    max_t: f64,
) -> bool {
    const EPS: f64 = 1e-5;
    let mut tmin = 0.0_f64;
    let mut tmax = max_t;
    for k in 0..3 {
        let lo = bmin[k] - EPS;
        let hi = bmax[k] + EPS;
        if d[k].abs() < 1e-15 {
            if o[k] < lo || o[k] > hi {
                return false;
            }
        } else {
            let inv = 1.0 / d[k];
            let mut t1 = (lo - o[k]) * inv;
            let mut t2 = (hi - o[k]) * inv;
            if t1 > t2 {
                std::mem::swap(&mut t1, &mut t2);
            }
            tmin = tmin.max(t1);
            tmax = tmax.min(t2);
            if tmin > tmax {
                return false;
            }
        }
    }
    tmax >= 0.0
}

/// Outward unit surface normal at world point `world_pt` on face `face_idx` of `placed`.
fn outward_normal_on_face(
    placed: &PlacedMesh,
    face_idx: usize,
    world_pt: [f64; 3],
) -> Option<[f64; 3]> {
    if let Some(face) = placed.mesh.faces.get(face_idx) {
        let world_surf = transform_face_surface(&face.surface, &placed.at);
        match world_surf {
            FaceSurface::Plane { normal, .. } => {
                if let Some(n) = normalize3(normal) {
                    return Some(n);
                }
            }
            FaceSurface::Cylinder {
                origin,
                axis,
                internal,
                ..
            } => {
                let v = [
                    world_pt[0] - origin[0],
                    world_pt[1] - origin[1],
                    world_pt[2] - origin[2],
                ];
                let proj = dot3(v, axis);
                let radial = [
                    v[0] - proj * axis[0],
                    v[1] - proj * axis[1],
                    v[2] - proj * axis[2],
                ];
                if let Some(mut n) = normalize3(radial) {
                    if internal {
                        n = [-n[0], -n[1], -n[2]];
                    }
                    return Some(n);
                }
            }
            FaceSurface::Sphere {
                center, internal, ..
            } => {
                let radial = [
                    world_pt[0] - center[0],
                    world_pt[1] - center[1],
                    world_pt[2] - center[2],
                ];
                if let Some(mut n) = normalize3(radial) {
                    if internal {
                        n = [-n[0], -n[1], -n[2]];
                    }
                    return Some(n);
                }
            }
            FaceSurface::Cone { .. } | FaceSurface::Torus { .. } | FaceSurface::Other { .. } => {}
        }
    }

    // General fallback (Cone, Torus, BSpline, etc.): find the nearest triangle belonging to
    // `face_idx` in local coordinates and transform its outward normal to world space.
    let local_pt = placed.at.inverse().apply(world_pt);
    let target_f = face_idx as u32;
    let mesh = &placed.mesh;
    let mut best_d2 = f64::INFINITY;
    let mut best_local_n: Option<[f64; 3]> = None;

    for (t_idx, &tf) in mesh.tri_face.iter().enumerate() {
        if tf != target_f {
            continue;
        }
        let tri = mesh.tris[t_idx];
        let p0 = mesh.positions[tri[0] as usize];
        let p1 = mesh.positions[tri[1] as usize];
        let p2 = mesh.positions[tri[2] as usize];
        let c = [
            (p0[0] as f64 + p1[0] as f64 + p2[0] as f64) / 3.0,
            (p0[1] as f64 + p1[1] as f64 + p2[1] as f64) / 3.0,
            (p0[2] as f64 + p1[2] as f64 + p2[2] as f64) / 3.0,
        ];
        let dx = c[0] - local_pt[0];
        let dy = c[1] - local_pt[1];
        let dz = c[2] - local_pt[2];
        let d2 = dx * dx + dy * dy + dz * dz;
        if d2 < best_d2 {
            best_d2 = d2;
            // Average exact vertex normals of the triangle; fall back to geometric cross product.
            let n0 = mesh.normals[tri[0] as usize];
            let n1 = mesh.normals[tri[1] as usize];
            let n2 = mesh.normals[tri[2] as usize];
            let avg = [
                n0[0] as f64 + n1[0] as f64 + n2[0] as f64,
                n0[1] as f64 + n1[1] as f64 + n2[1] as f64,
                n0[2] as f64 + n1[2] as f64 + n2[2] as f64,
            ];
            best_local_n = normalize3(avg).or_else(|| {
                let e1 = [
                    p1[0] as f64 - p0[0] as f64,
                    p1[1] as f64 - p0[1] as f64,
                    p1[2] as f64 - p0[2] as f64,
                ];
                let e2 = [
                    p2[0] as f64 - p0[0] as f64,
                    p2[1] as f64 - p0[1] as f64,
                    p2[2] as f64 - p0[2] as f64,
                ];
                normalize3(cross3(e1, e2))
            });
        }
    }

    best_local_n.and_then(|ln| normalize3(placed.at.apply_dir(ln)))
}

/// Cast one or many rays against a `Body`, `Design`, or `HistoryNode` target with AABB
/// prefiltering, exact B-rep intersections, outward surface normals, and face-origin
/// provenance.
pub(crate) fn raycast_target(
    py: Python<'_>,
    target: QueryTarget,
    origins: &Bound<'_, PyAny>,
    dirs: &Bound<'_, PyAny>,
    include_hardware: bool,
    max_distance: Option<&Bound<'_, PyAny>>,
    all_hits: bool,
) -> PyResult<Py<PyAny>> {
    if matches!(
        target,
        QueryTarget::Face(_) | QueryTarget::Faces(_) | QueryTarget::Point(_)
    ) {
        return Err(PyTypeError::new_err(
            "raycast target must be a Body, Design, or HistoryNode",
        ));
    }

    let (orig_batch, orig_vecs) = extract_ray_vecs(origins, true, "raycast origins")?;
    let (dir_batch, dir_vecs) = extract_ray_vecs(dirs, false, "raycast dirs")?;
    if orig_batch != dir_batch {
        return Err(PyValueError::new_err(
            "raycast origins and dirs must both be a single 3-vector or both be batches of N 3-vectors",
        ));
    }
    if orig_vecs.len() != dir_vecs.len() {
        return Err(PyValueError::new_err(format!(
            "raycast origins length ({}) does not match dirs length ({})",
            orig_vecs.len(),
            dir_vecs.len()
        )));
    }

    let max_dist = match max_distance {
        Some(md) => {
            let v = extract_length_mm(md, "raycast max_distance")?;
            if !v.is_finite() || v < 0.0 {
                return Err(PyValueError::new_err(
                    "raycast max_distance must be finite and non-negative",
                ));
            }
            Some(v)
        }
        None => None,
    };

    let mut rays: Vec<([f64; 3], [f64; 3])> = Vec::with_capacity(orig_vecs.len());
    for (i, (o, d)) in orig_vecs.into_iter().zip(dir_vecs).enumerate() {
        if !o.iter().all(|v| v.is_finite()) {
            return Err(PyValueError::new_err(format!(
                "raycast origin[{i}] must have finite coordinates"
            )));
        }
        let unit_d = normalize3(d).ok_or_else(|| {
            PyValueError::new_err(format!(
                "raycast direction[{i}] must be finite and non-zero"
            ))
        })?;
        rays.push((o, unit_d));
    }

    let hits_per_ray = py
        .detach(move || raycast_target_inner(&target, &rays, include_hardware, max_dist, all_hits))
        .map_err(PyRuntimeError::new_err)?;

    // Shape Python return value according to (is_batch, all_hits).
    if !orig_batch {
        let mut single = hits_per_ray.into_iter().next().unwrap_or_default();
        if all_hits {
            Ok(single.into_pyobject(py)?.into_any().unbind())
        } else {
            let first = if single.is_empty() {
                None
            } else {
                Some(single.remove(0))
            };
            Ok(first.into_pyobject(py)?.into_any().unbind())
        }
    } else if all_hits {
        Ok(hits_per_ray.into_pyobject(py)?.into_any().unbind())
    } else {
        let nearest: Vec<Option<PyRayHit>> = hits_per_ray
            .into_iter()
            .map(|mut v| if v.is_empty() { None } else { Some(v.remove(0)) })
            .collect();
        Ok(nearest.into_pyobject(py)?.into_any().unbind())
    }
}

fn raycast_target_inner(
    target: &QueryTarget,
    rays: &[([f64; 3], [f64; 3])],
    include_hardware: bool,
    max_dist: Option<f64>,
    all_hits: bool,
) -> Result<Vec<Vec<PyRayHit>>, String> {
    const DEDUP_TOL: f64 = 1e-5;

    let n_rays = rays.len();
    if n_rays == 0 {
        return Ok(Vec::new());
    }

    let solids = require_solids(target, "raycast target", include_hardware, None)?;
    if solids.is_empty() {
        return Err("raycast target has no matching bodies".to_string());
    }

    let session = Arc::clone(&solids[0].session);
    let max_t = max_dist.unwrap_or(f64::INFINITY);

    // Raw hits per ray: `(t, body_idx)`.
    let mut raw_hits: Vec<Vec<(f64, usize)>> = vec![Vec::new(); n_rays];

    let mut sess = lock_session(&session)?;

    for (body_idx, solid) in solids.iter().enumerate() {
        let mut active_indices: Vec<usize> = Vec::new();
        let mut batch_rays: Vec<[f64; 6]> = Vec::new();
        for (ray_idx, &(o, d)) in rays.iter().enumerate() {
            if ray_intersects_aabb(o, d, solid.bbox_min, solid.bbox_max, max_t) {
                active_indices.push(ray_idx);
                batch_rays.push([o[0], o[1], o[2], d[0], d[1], d[2]]);
            }
        }
        if batch_rays.is_empty() {
            continue;
        }
        let body_hits = sess
            .backend
            .ray_hits(solid.handle, &batch_rays)
            .map_err(|e| e.message)?;

        for (local_i, mut ts) in body_hits.into_iter().enumerate() {
            let ray_idx = active_indices[local_i];
            ts.retain(|&t| t.is_finite() && t >= 0.0 && t <= max_t);
            ts.sort_by(f64::total_cmp);
            let mut prev: Option<f64> = None;
            for t in ts {
                if prev.is_some_and(|p| (t - p).abs() <= DEDUP_TOL) {
                    continue;
                }
                prev = Some(t);
                raw_hits[ray_idx].push((t, body_idx));
            }
        }
    }

    // Sort hits per ray; if `!all_hits`, keep only the nearest before face/normal lookup.
    let mut result: Vec<Vec<PyRayHit>> = Vec::with_capacity(n_rays);
    for (ray_idx, mut list) in raw_hits.into_iter().enumerate() {
        list.sort_by(|a, b| a.0.total_cmp(&b.0).then_with(|| a.1.cmp(&b.1)));
        if !all_hits && list.len() > 1 {
            list.truncate(1);
        }
        let (o, d) = rays[ray_idx];
        let mut ray_out = Vec::with_capacity(list.len());
        for (t, body_idx) in list {
            let solid = &solids[body_idx];
            let pt = [o[0] + t * d[0], o[1] + t * d[1], o[2] + t * d[2]];
            let resolved = sess
                .face_origin_at_point(&solid.shared, &solid.name, solid.shape_id, solid.handle, pt)
                .ok()
                .flatten();
            let (face_index, face_origin, normal) = match resolved {
                Some((fidx, origin)) => {
                    let n = sess
                        .display_mesh_for(solid.handle, DEFAULT_DEFLECTION)
                        .ok()
                        .and_then(|placed| outward_normal_on_face(&placed, fidx, pt))
                        .map(|v| v.to_vec());
                    (Some(fidx), Some(origin), n)
                }
                None => (None, None, None),
            };
            ray_out.push(PyRayHit {
                ray_index: ray_idx,
                distance_mm: t,
                point_mm: pt.to_vec(),
                normal,
                body: solid.name.clone(),
                face_index,
                face_origin,
            });
        }
        result.push(ray_out);
    }

    Ok(result)
}

/// Cast one or many rays against a `Body`, `Design`, or `HistoryNode`.
#[pyfunction]
#[pyo3(signature = (target, origins, dirs, include_hardware=false, max_distance=None, all_hits=false))]
pub fn raycast(
    py: Python<'_>,
    target: &Bound<'_, PyAny>,
    origins: &Bound<'_, PyAny>,
    dirs: &Bound<'_, PyAny>,
    include_hardware: bool,
    max_distance: Option<&Bound<'_, PyAny>>,
    all_hits: bool,
) -> PyResult<Py<PyAny>> {
    let t = extract_target(target, "raycast target")?;
    raycast_target(py, t, origins, dirs, include_hardware, max_distance, all_hits)
}

// ---------------------------------------------------------------------------
// Tests
// ---------------------------------------------------------------------------

#[cfg(test)]
mod tests {
    use super::*;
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
        let source_map = res.source_map("test.datum");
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

    fn first_body(shared: &Arc<DesignShared>, session: &SharedSession) -> PyBody {
        let sess = lock_session(session).expect("lock");
        PyBody::from_entry(shared, session, &sess.bodies[0])
    }

    #[test]
    fn distance_same_session_and_cross_design_with_provenance() {
        let (sh_a, sess_a) = build_session(
            r#"
            fn main() {
                process fdm;
                let a = box(10mm, 10mm, 10mm);
                emit a;
            }
            "#,
        );
        let (sh_b, sess_b) = build_session(
            r#"
            fn main() {
                process fdm;
                let b = box(10mm, 10mm, 10mm);
                emit b;
            }
            "#,
        );

        let body_a = first_body(&sh_a, &sess_a);
        // Move body_b in its own session to X = [15, 25]
        let moved_b = {
            let mut s = lock_session(&sess_b).unwrap();
            let h0 = s.bodies[0].handle;
            let h = s.locate_translated(h0, 15.0, 0.0, 0.0).unwrap();
            let mut b = PyBody::from_entry(&sh_b, &sess_b, &s.bodies[0]);
            b.handle = h;
            b
        };

        // Cross-design distance: gap along X is 15 - 10 = 5.0 mm
        let res = distance_targets_inner(&QueryTarget::Body(body_a.clone()), &QueryTarget::Body(moved_b.clone()))
            .expect("cross-design distance");
        assert!((res.distance_mm - 5.0).abs() < 1e-4, "{res:?}");
        assert!(res.face_a.as_ref().is_some_and(|f| f.line == 4), "{res:?}");
        assert!(res.face_b.as_ref().is_some_and(|f| f.line == 4), "{res:?}");

        // Nested solid-inside-solid: small box strictly inside big box -> distance_mm == 0.0
        let (sh_small, sess_small) = build_session(
            r#"
            fn main() {
                process fdm;
                let inner = move(box(2mm, 2mm, 2mm), 4mm, 4mm, 4mm);
                emit inner;
            }
            "#,
        );
        let body_small = first_body(&sh_small, &sess_small);
        let nested = distance_targets_inner(
            &QueryTarget::Body(body_a.clone()),
            &QueryTarget::Body(body_small),
        )
        .expect("nested distance");
        assert!(nested.distance_mm.abs() < 1e-6, "{nested:?}");
        assert!(nested.face_a.is_some());
        assert!(nested.face_b.is_some());

        // Solid vs point outside
        let pt_res = distance_targets_inner(
            &QueryTarget::Point([13.0, 5.0, 5.0]),
            &QueryTarget::Body(body_a.clone()),
        )
        .expect("point-to-solid");
        assert!((pt_res.distance_mm - 3.0).abs() < 1e-4, "{pt_res:?}");
        assert!(pt_res.body_a.is_none());
        assert_eq!(pt_res.body_b.as_deref(), Some("a"));
        assert!(pt_res.face_b.as_ref().is_some_and(|f| f.line == 4));

        // Point vs point
        let pp = distance_targets_inner(
            &QueryTarget::Point([0.0, 0.0, 0.0]),
            &QueryTarget::Point([3.0, 4.0, 0.0]),
        )
        .expect("point-to-point");
        assert!((pp.distance_mm - 5.0).abs() < 1e-9);
    }

    #[test]
    fn overlap_volume_cross_design_exact() {
        let (sh_a, sess_a) = build_session(
            r#"
            fn main() {
                process fdm;
                let a = box(10mm, 10mm, 10mm);
                emit a;
            }
            "#,
        );
        let (sh_b, sess_b) = build_session(
            r#"
            fn main() {
                process fdm;
                let b = box(10mm, 10mm, 10mm);
                emit b;
            }
            "#,
        );

        let body_a = first_body(&sh_a, &sess_a);
        // Move b to [6, 16] x [0, 10] x [0, 10] -> overlap is 4 * 10 * 10 = 400 mm³
        let moved_b = {
            let mut s = lock_session(&sess_b).unwrap();
            let h0 = s.bodies[0].handle;
            let h = s.locate_translated(h0, 6.0, 0.0, 0.0).unwrap();
            let mut b = PyBody::from_entry(&sh_b, &sess_b, &s.bodies[0]);
            b.handle = h;
            b
        };

        let ov = overlap_volume_targets_inner(
            &QueryTarget::Body(body_a.clone()),
            &QueryTarget::Body(moved_b),
        )
        .expect("overlap");
        assert!(ov.overlaps);
        assert!((ov.volume_mm3 - 400.0).abs() < 1e-2, "{ov:?}");
        let c = ov.centroid_mm.expect("centroid");
        assert!((c[0] - 8.0).abs() < 1e-2 && (c[1] - 5.0).abs() < 1e-2 && (c[2] - 5.0).abs() < 1e-2);
        assert!(ov.face_a.as_ref().is_some_and(|f| f.line == 4));
        assert!(ov.face_b.as_ref().is_some_and(|f| f.line == 4));

        // Disjoint: move b to X = 20
        let disjoint_b = {
            let mut s = lock_session(&sess_b).unwrap();
            let h0 = s.bodies[0].handle;
            let h = s.locate_translated(h0, 20.0, 0.0, 0.0).unwrap();
            let mut b = PyBody::from_entry(&sh_b, &sess_b, &s.bodies[0]);
            b.handle = h;
            b
        };
        let ov0 = overlap_volume_targets_inner(
            &QueryTarget::Body(body_a),
            &QueryTarget::Body(disjoint_b),
        )
        .expect("disjoint overlap");
        assert!(!ov0.overlaps);
        assert!(ov0.volume_mm3.abs() < 1e-9);
    }

    #[test]
    fn section_plate_with_hole_and_tilted_plane() {
        let (sh, sess) = build_session(
            r#"
            fn main() {
                process fdm;
                let block = box(20mm, 10mm, 6mm);
                let bore = move(cylinder(4mm, 10mm, datum_z()), 10mm, 5mm, -2mm);
                let plate = cut(block, bore);
                emit plate;
            }
            "#,
        );
        let target = QueryTarget::Design {
            shared: sh,
            session: sess,
        };

        // Z = 3mm cuts outer 20x10 rectangle AND inner Ø4 circle hole
        let z_spec = SectionPlaneSpec {
            origin: [0.0, 0.0, 3.0],
            normal: [0.0, 0.0, 1.0],
            u_axis: [1.0, 0.0, 0.0],
            v_axis: [0.0, 1.0, 0.0],
            axis_aligned: Some((2, 3.0)),
        };
        let sec = section_target_inner(&target, &z_spec, false).expect("z section");
        assert_eq!(sec.bodies.len(), 1);
        assert_eq!(sec.loops.len(), 2, "expected outer + hole loop: {:?}", sec.loops);
        let expected_net = 20.0 * 10.0 - PI * 4.0;
        assert!(
            (sec.total_area_mm2 - expected_net).abs() < 0.2,
            "got {}, expected {}",
            sec.total_area_mm2,
            expected_net
        );
        assert!(sec.curves.iter().any(|c| c.kind == "circle" && c.face_origin.as_ref().is_some_and(|f| f.line == 5)));
        assert!(sec.curves.iter().any(|c| c.kind == "line" && c.face_origin.as_ref().is_some_and(|f| f.line == 4)));

        // Arbitrary tilted plane (45° normal in XZ through (10, 5, 3))
        let n = normalize3([1.0, 0.0, 1.0]).unwrap();
        let u = normalize3(cross3([0.0, 0.0, 1.0], n)).unwrap();
        let v = cross3(n, u);
        let tilted = SectionPlaneSpec {
            origin: [10.0, 5.0, 3.0],
            normal: n,
            u_axis: u,
            v_axis: v,
            axis_aligned: None,
        };
        let sec_t = section_target_inner(&target, &tilted, false).expect("tilted section");
        assert!(!sec_t.curves.is_empty());
        assert!(sec_t.total_area_mm2 > 0.0);

        // Plane missing solid -> empty, no error
        let miss = SectionPlaneSpec {
            origin: [0.0, 0.0, 50.0],
            normal: [0.0, 0.0, 1.0],
            u_axis: [1.0, 0.0, 0.0],
            v_axis: [0.0, 1.0, 0.0],
            axis_aligned: Some((2, 50.0)),
        };
        let sec_m = section_target_inner(&target, &miss, false).expect("miss section");
        assert!(sec_m.curves.is_empty());
        assert!(sec_m.loops.is_empty());
        assert_eq!(sec_m.total_area_mm2, 0.0);
    }

    #[test]
    fn raycast_batch_hits_normals_and_provenance() {
        let (sh, sess) = build_session(
            r#"
            fn main() {
                process fdm;
                let block = box(20mm, 10mm, 6mm);
                let bore = move(cylinder(4mm, 10mm, datum_z()), 10mm, 5mm, -2mm);
                let plate = cut(block, bore);
                emit plate;
            }
            "#,
        );
        let target = QueryTarget::Design {
            shared: sh,
            session: sess,
        };

        let rays = vec![
            // Ray 0: straight down onto top face at (3, 5, 20) -> hits z=6 (t=14) and z=0 (t=20)
            ([3.0, 5.0, 20.0], [0.0, 0.0, -1.0]),
            // Ray 1: straight down through the center of the bore at (10, 5, 20) -> misses!
            ([10.0, 5.0, 20.0], [0.0, 0.0, -1.0]),
            // Ray 2: from center of bore radially along +X -> hits cylindrical bore wall at x=12 (t=2)
            ([10.0, 5.0, 3.0], [1.0, 0.0, 0.0]),
        ];

        let all = raycast_target_inner(&target, &rays, false, None, true).expect("raycast all");
        assert_eq!(all.len(), 3);
        assert_eq!(all[0].len(), 2, "{:?}", all[0]);
        assert!((all[0][0].distance_mm - 14.0).abs() < 1e-4);
        let n0 = all[0][0].normal.as_ref().expect("normal");
        assert!((n0[2] - 1.0).abs() < 1e-4, "top normal should be +Z: {n0:?}");
        assert!(all[1].is_empty(), "ray through bore center should miss");

        // Ray 2 hits bore cylinder at t=2 (normal points inward toward bore axis = -X) and outer X=20 wall at t=10
        assert_eq!(all[2].len(), 2, "{:?}", all[2]);
        assert!((all[2][0].distance_mm - 2.0).abs() < 1e-4);
        assert_eq!(
            all[2][0].face_origin.as_ref().map(|f| f.line),
            Some(5),
            "{:?}",
            all[2][0]
        );
        let n_bore = all[2][0].normal.as_ref().expect("bore normal");
        assert!(
            (n_bore[0] - (-1.0)).abs() < 1e-4,
            "internal bore normal at +X should point -X: {n_bore:?}"
        );

        // max_distance=5.0 clips ray 0 and second hit of ray 2
        let clipped =
            raycast_target_inner(&target, &rays, false, Some(5.0), true).expect("clipped");
        assert!(clipped[0].is_empty());
        assert_eq!(clipped[2].len(), 1);
    }

    #[test]
    fn distance_face_and_face_set_targets() {
        let (sh, sess) = build_session(
            r#"
            fn main() {
                process fdm;
                let block = box(20mm, 10mm, 6mm);
                let bore = move(cylinder(4mm, 10mm, datum_z()), 10mm, 5mm, -2mm);
                let plate = cut(block, bore);
                emit plate;
            }
            "#,
        );
        let faces = {
            let mut s = lock_session(&sess).unwrap();
            let b = s.bodies[0].clone();
            s.face_refs_for(&sh, &sess, &b.name, b.shape_id, b.handle)
                .expect("face refs")
        };
        let bore_faces: Vec<PyFaceRef> = faces
            .iter()
            .filter(|f| f.origin.shape_kind == "cylinder")
            .cloned()
            .collect();
        assert_eq!(bore_faces.len(), 1);

        // Find the X=0 outer planar face of the block
        let x0_face = faces
            .iter()
            .find(|f| f.origin.surface_kind == "plane" && f.centroid_mm[0].abs() < 1e-3)
            .cloned()
            .expect("x=0 face");

        // Distance from X=0 face to bore cylinder (center at X=10, radius=2) == 8.0 mm
        let r1 = distance_targets_inner(
            &QueryTarget::Face(Box::new(x0_face.clone())),
            &QueryTarget::Faces(bore_faces.clone()),
        )
        .expect("face to face-set distance");
        assert!((r1.distance_mm - 8.0).abs() < 1e-4, "{r1:?}");
        assert_eq!(r1.face_a.as_ref().map(|f| f.line), Some(4));
        assert_eq!(r1.face_b.as_ref().map(|f| f.line), Some(5));

        // Distance from bore face to a point at (10, 5, 3) (on bore axis) == radius 2.0 mm
        let r2 = distance_targets_inner(
            &QueryTarget::Face(Box::new(bore_faces[0].clone())),
            &QueryTarget::Point([10.0, 5.0, 3.0]),
        )
        .expect("face to point");
        assert!((r2.distance_mm - 2.0).abs() < 1e-4, "{r2:?}");
    }

    #[cfg(not(feature = "extension-module"))]
    #[test]
    fn python_api_queries_end_to_end() {
        use std::ffi::CString;

        let (sh, _sess) = build_session(
            r#"
            fn main() {
                process fdm;
                let block = box(20mm, 10mm, 6mm);
                let bore = move(cylinder(4mm, 10mm, datum_z()), 10mm, 5mm, -2mm);
                let plate = cut(block, bore);
                emit plate;
            }
            "#,
        );
        let py_design = PyDesign::from_datum_call(
            sh.name.clone(),
            sh.design.clone(),
            sh.root,
            sh.source_map.clone(),
            Vec::new(),
            None,
        );

        Python::initialize();
        Python::attach(|py| {
            let locals = PyDict::new(py);
            locals
                .set_item("d", Py::new(py, py_design).unwrap())
                .unwrap();
            locals
                .set_item("mm", crate::quantity::unit(1.0, "mm").unwrap())
                .unwrap();
            locals
                .set_item("distance", wrap_pyfunction!(distance, py).unwrap())
                .unwrap();
            locals
                .set_item("overlap_volume", wrap_pyfunction!(overlap_volume, py).unwrap())
                .unwrap();
            locals
                .set_item("section", wrap_pyfunction!(section, py).unwrap())
                .unwrap();
            locals
                .set_item("raycast", wrap_pyfunction!(raycast, py).unwrap())
                .unwrap();
            locals
                .set_item(
                    "ray_origs_buf",
                    PyArrayBuffer::from_f64(vec![3.0, 5.0, 20.0, 10.0, 5.0, 20.0], &[2, 3]),
                )
                .unwrap();
            locals
                .set_item(
                    "ray_dirs_buf",
                    PyArrayBuffer::from_f64(vec![0.0, 0.0, -1.0, 0.0, 0.0, -1.0], &[2, 3]),
                )
                .unwrap();

            let script = CString::new(
                r#"
b = d.body("plate")
b2 = b.moved(dx=25 * mm)

# distance: body-to-body, float conversion, provenance
dist = distance(b, b2)
assert abs(float(dist) - 5.0) < 1e-4, repr(dist)
assert dist.face_a is not None and dist.face_b is not None

# distance: face set from line 5 to point
bore_faces = b.faces_from(line=5)
assert len(bore_faces) == 1
dist_pt = distance(bore_faces, (10 * mm, 5 * mm, 3 * mm))
assert abs(dist_pt.distance_mm - 2.0) < 1e-4, repr(dist_pt)

# overlap_volume
b_ov = b.moved(dx=15 * mm)
ov = overlap_volume(b, b_ov)
assert ov.overlaps and bool(ov)
assert abs(float(ov) - 300.0) < 1.0, repr(ov)

# section: z=3mm
sec = section(d, z=3 * mm)
assert len(sec.loops) == 2
assert abs(sec.total_area_mm2 - (200.0 - 3.14159265 * 4.0)) < 0.2, repr(sec)

# section: plane='xy', offset=3mm
sec2 = section(b, plane="xy", offset=3 * mm)
assert abs(sec2.total_area_mm2 - sec.total_area_mm2) < 1e-3

# raycast: single ray & batch via ArrayBuffer (PEP 3118)
hit = raycast(b, (3 * mm, 5 * mm, 20 * mm), (0, 0, -1))
assert hit is not None and abs(hit.distance_mm - 14.0) < 1e-4
all_h = raycast(b, (3, 5, 20), (0, 0, -1), all_hits=True)
assert len(all_h) == 2
batch = raycast(b, ray_origs_buf, ray_dirs_buf)
assert len(batch) == 2
assert batch[0] is not None and abs(batch[0].distance_mm - 14.0) < 1e-4
assert batch[1] is None
"#,
            )
            .unwrap();
            py.run(&script, None, Some(&locals)).expect("python query script");
        });
    }
}
