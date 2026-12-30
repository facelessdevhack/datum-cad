//! Cached lowered geometry session (`LoweredSession`), live body handles (`Body`),
//! and live face references (`FaceRef`).
//!
//! Lowering a `Design` into the B-rep kernel once per `Design` instance and keeping the
//! live `OcctBackend` arena behind a `SharedSession` (`Arc<Mutex<LoweredSession>>`) lets
//! inspection, meshing, provenance lookup, rigid queries, and Stage 2 analyzers share one
//! lowered state without re-lowering from scratch on every call.

use std::collections::BTreeMap;
use std::ops::{Deref, DerefMut};
use std::path::{Path, PathBuf};
use std::sync::{Arc, Mutex, MutexGuard};

use datum_core::assembly::Transform;
use datum_core::assembly_export;
use datum_core::diag::{render_all_mapped, SourceMap, Style};
use datum_core::geom::display::{PlacedMesh, SubShape};
use datum_core::geom::{
    face_origins as core_face_origins, lower_shape_to_memoized, turned_to_print, BBox,
    GeometryBackend, Handle, StlOptions,
};
use datum_core::ir::{Design, ShapeId, ShapeKind};
use datum_core::part_plan::single_part_pose;
use datum_core::units::Dimension;
use datum_core::writes::{self, Inputs, MadeFrom};
use datum_occt::{MemoryGeomCache, OcctBackend};
use pyo3::buffer::PyBuffer;
use pyo3::exceptions::{PyRuntimeError, PyTypeError, PyValueError};
use pyo3::prelude::*;
use pyo3::types::{PyList, PyTuple};

use crate::bvh::MeshBvh;
use crate::design::{
    describe_surface, shape_kind_label, PyFaceOrigin, PyLookupHit, PyMeasurements, PyOriginStep,
};
use crate::interop::{
    check_deflection, placed_to_world_mesh, transform_bbox_corners, transform_face_surface, PyMesh,
    PyPlacedMesh,
};
use crate::quantity::PyQuantity;
use crate::source::resolve_span;

/// Default tessellation deflection (mm) shared between provenance/AABB lookups and
/// default `mesh()` / `meshes()` calls so both hit the same display-mesh cache entry.
pub(crate) const DEFAULT_DEFLECTION: f64 = 0.05;

/// Nominal density (kg/m³) used for standard steel hardware (fasteners, nuts, springs)
/// when no explicit material is attached.
pub(crate) const STEEL_DENSITY_KG_M3: f64 = 7850.0;

// ---------------------------------------------------------------------------
// SendBackend wrapper
// ---------------------------------------------------------------------------

/// Newtype over [`OcctBackend`] so [`LoweredSession`] can live inside
/// `Arc<Mutex<LoweredSession>>` for both the default pure-Rust kernel (already `Send`)
/// and the optional C++ OpenCASCADE backend.
pub(crate) struct SendBackend(pub(crate) OcctBackend);

impl Deref for SendBackend {
    type Target = OcctBackend;

    fn deref(&self) -> &Self::Target {
        &self.0
    }
}

impl DerefMut for SendBackend {
    fn deref_mut(&mut self) -> &mut Self::Target {
        &mut self.0
    }
}

// SAFETY: Access to `SendBackend` is serialized by the enclosing `Mutex<LoweredSession>`.
// No OCCT handle or raw pointer escapes `LoweredSession`, and all operations execute
// exclusively under the mutex lock.
#[cfg(feature = "opencascade")]
unsafe impl Send for SendBackend {}

// ---------------------------------------------------------------------------
// DesignShared & BodyEntry
// ---------------------------------------------------------------------------

/// Immutable compiled design data shared across `PyDesign`, `PyBody`, `PyFaceRef`,
/// and downstream analysis objects without cloning `Design` or `SourceMap`.
pub(crate) struct DesignShared {
    pub name: String,
    pub design: Design,
    pub root: ShapeId,
    pub source_map: SourceMap,
    /// The files that no write of this design may harm.
    pub made_from: MadeFrom,
}

/// A file to write, and the files of the design that it must not be.
pub(crate) struct Target {
    pub path: PathBuf,
    inputs: Inputs,
}

impl Target {
    /// Ask right before the write. `Err`: the `E0510` of the command, for a file of the design.
    pub(crate) fn keep(&self) -> Result<(), String> {
        writes::keep(&self.inputs, std::slice::from_ref(&self.path), "file")
            .map_err(|why| format!("[E0510] Error: {why} — nothing was written"))
    }
}

impl DesignShared {
    pub(crate) fn inputs(&self) -> Inputs {
        self.made_from.inputs(&self.design)
    }

    /// `path` as a target of this design, asked about ([`Target::keep`]) before the work begins.
    pub(crate) fn target(&self, path: &Path) -> Result<Target, String> {
        let target = Target {
            path: path.to_path_buf(),
            inputs: self.inputs(),
        };
        target.keep().map(|()| target)
    }

    pub(crate) fn effective_name(&self) -> String {
        self.design
            .part_name(self.root)
            .map(str::to_string)
            .unwrap_or_else(|| self.name.clone())
    }

    pub(crate) fn is_assembly(&self) -> bool {
        self.design.manufacturing.assemblies.contains(&self.root)
            || !self.design.connectors.is_empty()
    }
}

/// One lowered body inside a [`LoweredSession`]: a fabricated part, environment/reference
/// body, or placed hardware envelope (fastener, panel nut, spring).
#[derive(Clone, Debug)]
#[allow(dead_code)]
pub(crate) struct BodyEntry {
    pub name: String,
    pub kind: String,
    pub shape_id: Option<ShapeId>,
    pub handle: Handle,
    pub rgb: [f64; 3],
    pub is_hardware: bool,
    pub is_environment: bool,
    pub is_reference: bool,
    pub material: Option<String>,
    pub density_kg_m3: Option<f64>,
    /// The part's build direction as the body stands in the design (a unit vector).
    pub print_up: [f64; 3],
    /// Stable semantic connector identifier for hardware bodies (e.g. `"base_p.top1--top_p.bot1"`),
    /// derived from the joined member names and interface tags so it never shifts when other
    /// fasteners are added or removed. `None` for non-hardware bodies.
    pub connector: Option<String>,
    /// Display names of the assembly members joined by this hardware item (empty for parts).
    pub joins: Vec<String>,
}

fn normalize_print_up(v: [f64; 3]) -> [f64; 3] {
    let l = (v[0] * v[0] + v[1] * v[1] + v[2] * v[2]).sqrt();
    if l.is_finite() && l > 1e-12 {
        [v[0] / l, v[1] / l, v[2] / l]
    } else {
        [0.0, 0.0, 1.0]
    }
}

fn rotate_dir(v: [f64; 3], axis: [f64; 3], angle_rad: f64) -> [f64; 3] {
    let alen = (axis[0] * axis[0] + axis[1] * axis[1] + axis[2] * axis[2]).sqrt();
    if !alen.is_finite() || alen <= 1e-12 || !angle_rad.is_finite() {
        return v;
    }
    let k = [axis[0] / alen, axis[1] / alen, axis[2] / alen];
    let (s, c) = angle_rad.sin_cos();
    let k_dot_v = k[0] * v[0] + k[1] * v[1] + k[2] * v[2];
    let k_cross_v = [
        k[1] * v[2] - k[2] * v[1],
        k[2] * v[0] - k[0] * v[2],
        k[0] * v[1] - k[1] * v[0],
    ];
    normalize_print_up([
        v[0] * c + k_cross_v[0] * s + k[0] * k_dot_v * (1.0 - c),
        v[1] * c + k_cross_v[1] * s + k[1] * k_dot_v * (1.0 - c),
        v[2] * c + k_cross_v[2] * s + k[2] * k_dot_v * (1.0 - c),
    ])
}

/// Strip `<product>\t<instance>` STEP product prefix, returning the clean instance name.
fn clean_item_name(raw: &str) -> String {
    raw.split_once('\t')
        .map_or(raw, |(_, inst)| inst)
        .to_string()
}

// ---------------------------------------------------------------------------
// LoweredSession & SharedSession
// ---------------------------------------------------------------------------

pub(crate) type SharedSession = Arc<Mutex<LoweredSession>>;

/// Why a design gives no geometry.
#[derive(Clone, Debug)]
pub(crate) enum GeometryError {
    /// The compiler rejected the source: its message, a `ValueError` as for a module's function.
    Rejected(String),
    Failed(String),
}

impl From<String> for GeometryError {
    fn from(message: String) -> Self {
        GeometryError::Failed(message)
    }
}

impl std::fmt::Display for GeometryError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            GeometryError::Rejected(message) | GeometryError::Failed(message) => {
                f.write_str(message)
            }
        }
    }
}

impl From<GeometryError> for PyErr {
    fn from(error: GeometryError) -> Self {
        match error {
            GeometryError::Rejected(message) => PyValueError::new_err(message),
            GeometryError::Failed(message) => PyRuntimeError::new_err(message),
        }
    }
}

pub(crate) fn lock_session(
    session: &SharedSession,
) -> Result<MutexGuard<'_, LoweredSession>, String> {
    session
        .lock()
        .map_err(|_| "geometry session lock poisoned".to_string())
}

/// Cached lowered kernel state for a single [`DesignShared`].
#[allow(dead_code)]
pub(crate) struct LoweredSession {
    pub backend: SendBackend,
    pub bodies: Vec<BodyEntry>,
    pub is_assembly: bool,
    pub display_mesh_cache: BTreeMap<(usize, u64), Arc<PlacedMesh>>,
    pub bvh_cache: BTreeMap<(usize, u64), Arc<MeshBvh>>,
    pub face_origins_cache: BTreeMap<(usize, usize), Vec<PyFaceOrigin>>,
    pub intermediate_handles: BTreeMap<ShapeId, Handle>,
    /// Bodies turned into their print orientation, by their handle and `print_up`.
    print_handles: BTreeMap<(Handle, [u64; 3]), Handle>,
    pub painter: Option<datum_render::pictures::Painter>,
}

impl LoweredSession {
    /// Build a fresh lowered session for `shared`.
    ///
    /// Assemblies (and designs with springs) are lowered through
    /// [`assembly_export::plan_deliverable`] so every member, fastener, panel nut, and
    /// spring is placed at its solved pose. Single-part designs are lowered through
    /// [`lower_shape_to_memoized`].
    #[allow(dead_code)]
    pub(crate) fn build(shared: &DesignShared) -> Result<Self, String> {
        Self::build_with_cache(shared, None)
    }

    /// Build a lowered session for `shared`, optionally sharing an in-memory B-rep cache
    /// (`MemoryGeomCache`) across repeated calls on the same `.datum` module.
    pub(crate) fn build_with_cache(
        shared: &DesignShared,
        memory_cache: Option<&Arc<MemoryGeomCache>>,
    ) -> Result<Self, String> {
        let mut raw_backend = OcctBackend::new();
        if let Some(cache) = memory_cache {
            raw_backend.set_memory_cache(Some(Arc::clone(cache)));
        }
        let mut backend = SendBackend(raw_backend);
        let is_assembly = shared.is_assembly();
        let mut bodies = Vec::new();

        if is_assembly || !shared.design.spring_sites.is_empty() {
            let scoped = shared.design.scoped_to(shared.root);
            let dplan = assembly_export::plan_deliverable(&scoped, shared.root, &mut *backend)
                .map_err(|ds| render_all_mapped(&ds, &shared.source_map, Style::Plain))?;
            let resolver = shared.design.manufacturing_resolver();
            let plan = &dplan.plan;

            let members_end = plan.members.min(plan.items.len());
            let fasteners_end = (members_end + plan.fasteners).min(plan.items.len());
            let nuts_end = (fasteners_end + plan.nuts).min(plan.items.len());

            // Precompute stable semantic connector names and joined member pairs for all
            // fitted hardware items (`fitted::bodies` is in exact item order with `plan.items`).
            let member_names = datum_core::assembly::member_display_names(&scoped, &dplan.graph);
            let fitted_pieces = datum_core::fitted::bodies(&scoped, &dplan.graph, &member_names);
            let mut fitted_meta: BTreeMap<String, (Option<String>, Vec<String>)> = BTreeMap::new();
            for fp in &fitted_pieces {
                let part_a = member_names
                    .get(fp.joins[0])
                    .cloned()
                    .unwrap_or_else(|| format!("#{}", fp.joins[0]));
                let part_b = member_names
                    .get(fp.joins[1])
                    .cloned()
                    .unwrap_or_else(|| format!("#{}", fp.joins[1]));
                let conn_label = scoped.connectors.get(fp.connector).map(|conn| {
                    let tag_a = scoped
                        .interfaces
                        .get(conn.a)
                        .map(|i| i.face.name.as_str())
                        .unwrap_or("");
                    let tag_b = scoped
                        .interfaces
                        .get(conn.b)
                        .map(|i| i.face.name.as_str())
                        .unwrap_or("");
                    let base = if !tag_a.is_empty() && !tag_b.is_empty() {
                        format!("{part_a}.{tag_a}--{part_b}.{tag_b}")
                    } else {
                        format!("{part_a}--{part_b}")
                    };
                    match fp.piece {
                        datum_core::fitted::Piece::Washer(_) => format!("{base}:washer"),
                        datum_core::fitted::Piece::PanelNut(_) => format!("{base}:nut"),
                        _ => base,
                    }
                });
                fitted_meta.insert(fp.name.clone(), (conn_label, vec![part_a, part_b]));
            }

            bodies.reserve(plan.items.len());
            for (idx, item) in plan.items.iter().enumerate() {
                let name = clean_item_name(&item.name);
                if idx < members_end {
                    let sid = dplan
                        .graph
                        .parts
                        .get(idx)
                        .map(|p| p.shape)
                        .unwrap_or(shared.root);
                    let is_place = scoped.is_place(sid);
                    let is_reference = scoped.is_reference(sid);
                    let is_environment = scoped.is_environment(sid) || is_place;
                    let kind = if is_place {
                        "environment"
                    } else if is_reference {
                        "reference"
                    } else if is_environment {
                        "environment"
                    } else {
                        "part"
                    }
                    .to_string();
                    let pm = resolver.part(sid);
                    let mat = pm.material;
                    let material = mat.map(|m| m.ident.to_string());
                    let density_kg_m3 = mat.map(|m| m.density_g_per_cm3() * 1000.0);
                    let print_up = normalize_print_up(
                        dplan
                            .solved
                            .placements
                            .get(idx)
                            .and_then(|p| p.as_ref())
                            .map_or(pm.print_up, |t| t.apply_dir(pm.print_up)),
                    );
                    bodies.push(BodyEntry {
                        name,
                        kind,
                        shape_id: Some(sid),
                        handle: item.handle,
                        rgb: item.rgb,
                        is_hardware: false,
                        is_environment,
                        is_reference,
                        material,
                        density_kg_m3,
                        print_up,
                        connector: None,
                        joins: Vec::new(),
                    });
                } else {
                    let kind = if idx < fasteners_end {
                        "fastener"
                    } else if idx < nuts_end {
                        "nut"
                    } else {
                        "spring"
                    }
                    .to_string();
                    let (connector, joins) = fitted_meta
                        .get(&name)
                        .cloned()
                        .unwrap_or_else(|| (None, Vec::new()));
                    bodies.push(BodyEntry {
                        name,
                        kind,
                        shape_id: None,
                        handle: item.handle,
                        rgb: item.rgb,
                        is_hardware: true,
                        is_environment: false,
                        is_reference: false,
                        material: Some("steel".to_string()),
                        density_kg_m3: Some(STEEL_DENSITY_KG_M3),
                        print_up: [0.0, 0.0, 1.0],
                        connector,
                        joins,
                    });
                }
            }
        } else {
            let lowered = lower_shape_to_memoized(&shared.design, &mut *backend, shared.root)
                .map_err(|ds| render_all_mapped(&ds, &shared.source_map, Style::Plain))?;
            let sid = shared.root;
            let is_place = shared.design.is_place(sid);
            let is_reference = shared.design.is_reference(sid);
            let is_environment = shared.design.is_environment(sid) || is_place;
            let kind = if is_place {
                "environment"
            } else if is_reference {
                "reference"
            } else if is_environment {
                "environment"
            } else {
                "part"
            }
            .to_string();
            let resolver = shared.design.manufacturing_resolver();
            let pm = resolver.part(sid);
            let mat = pm.material;
            let material = mat.map(|m| m.ident.to_string());
            let density_kg_m3 = mat.map(|m| m.density_g_per_cm3() * 1000.0);
            let print_up = normalize_print_up(pm.print_up);
            bodies.push(BodyEntry {
                name: shared.effective_name(),
                kind,
                shape_id: Some(sid),
                handle: lowered.handle,
                rgb: assembly_export::MEMBER_PALETTE[0],
                is_hardware: false,
                is_environment,
                is_reference,
                material,
                density_kg_m3,
                print_up,
                connector: None,
                joins: Vec::new(),
            });
        }

        Ok(Self {
            backend,
            bodies,
            is_assembly,
            display_mesh_cache: BTreeMap::new(),
            bvh_cache: BTreeMap::new(),
            face_origins_cache: BTreeMap::new(),
            intermediate_handles: BTreeMap::new(),
            print_handles: BTreeMap::new(),
            painter: None,
        })
    }

    /// Filter session bodies according to hardware and environment inclusion flags.
    pub(crate) fn selected_bodies(
        &self,
        include_hardware: bool,
        include_environment: bool,
    ) -> Vec<&BodyEntry> {
        self.bodies
            .iter()
            .filter(|b| {
                (!b.is_hardware || include_hardware) && (!b.is_environment || include_environment)
            })
            .collect()
    }

    /// Resolve a user-supplied body name (matching either canonical `b.name` or stable
    /// semantic hardware connector name `b.connector`) to its canonical `b.name`.
    pub(crate) fn resolve_body_name(&self, wanted: &str) -> Result<String, String> {
        if let Some(b) = self.bodies.iter().find(|b| b.name == wanted) {
            return Ok(b.name.clone());
        }
        if let Some(b) = self
            .bodies
            .iter()
            .find(|b| b.connector.as_deref() == Some(wanted))
        {
            return Ok(b.name.clone());
        }
        let avail: Vec<String> = self
            .bodies
            .iter()
            .map(|b| format!("{:?}", b.name))
            .collect();
        Err(format!(
            "no body named {wanted:?}; available: [{}]",
            avail.join(", ")
        ))
    }

    /// Tight world-space bounding box `(min, max)` in mm for `handle`.
    pub(crate) fn bbox_for(&mut self, handle: Handle) -> Result<([f64; 3], [f64; 3]), String> {
        match self.backend.measure_bbox_tight(handle) {
            Ok(b) => Ok((b.min, b.max)),
            Err(_) => {
                let s = self.backend.survey(handle).map_err(|e| e.message)?;
                Ok((s.bbox_min, s.bbox_max))
            }
        }
    }

    /// Measure physical properties of `handle` (volume in mm³, surface area in mm²,
    /// centroid in mm, tight AABB in mm, and mass in grams if `density_kg_m3` is given).
    pub(crate) fn measure_handle(
        &mut self,
        handle: Handle,
        density_kg_m3: Option<f64>,
    ) -> Result<PyMeasurements, String> {
        if let Ok(s) = self.backend.survey(handle) {
            let mass_g = density_kg_m3.map(|d| s.volume * d * 1e-6);
            return Ok(PyMeasurements {
                volume_mm3: s.volume,
                surface_area_mm2: s.area,
                mass_g,
                centroid_mm: s.centroid,
                bbox_min_mm: s.bbox_min,
                bbox_max_mm: s.bbox_max,
            });
        }
        let volume_mm3 = self.backend.volume(handle).map_err(|e| e.message)?;
        let surface_area_mm2 = self.backend.surface_area(handle).unwrap_or(0.0);
        let centroid_mm = self.backend.centroid(handle).unwrap_or([0.0, 0.0, 0.0]);
        let bbox = self
            .backend
            .measure_bbox_tight(handle)
            .map_err(|e| e.message)?;
        let mass_g = density_kg_m3.map(|d| volume_mm3 * d * 1e-6);
        Ok(PyMeasurements {
            volume_mm3,
            surface_area_mm2,
            mass_g,
            centroid_mm,
            bbox_min_mm: bbox.min,
            bbox_max_mm: bbox.max,
        })
    }

    /// Return the cached [`PlacedMesh`] (body-local mesh + rigid world placement + world
    /// per-face AABBs) for `handle` at `deflection` (mm).
    pub(crate) fn display_mesh_for(
        &mut self,
        handle: Handle,
        deflection: f64,
    ) -> Result<Arc<PlacedMesh>, String> {
        if !deflection.is_finite() || deflection <= 0.0 {
            return Err(format!(
                "deflection must be finite and positive, got {deflection}"
            ));
        }
        let key = (handle.0, deflection.to_bits());
        if let Some(cached) = self.display_mesh_cache.get(&key) {
            return Ok(Arc::clone(cached));
        }
        let placed = self
            .backend
            .display_meshes(&[handle], &|_| deflection)
            .into_iter()
            .next()
            .ok_or_else(|| "display_meshes returned no result".to_string())?
            .map_err(|e| e.message)?;
        let arc = Arc::new(placed);
        self.display_mesh_cache.insert(key, Arc::clone(&arc));
        Ok(arc)
    }

    /// Return the cached [`PlacedMesh`] and body-local [`MeshBvh`] for `handle` at
    /// `deflection` (mm). Repeated queries reuse both with zero rebuild cost.
    pub(crate) fn bvh_for(
        &mut self,
        handle: Handle,
        deflection: f64,
    ) -> Result<(Arc<PlacedMesh>, Arc<MeshBvh>), String> {
        let placed = self.display_mesh_for(handle, deflection)?;
        let key = (handle.0, deflection.to_bits());
        if let Some(cached) = self.bvh_cache.get(&key) {
            return Ok((placed, Arc::clone(cached)));
        }
        let bvh = Arc::new(MeshBvh::build(&placed.mesh));
        self.bvh_cache.insert(key, Arc::clone(&bvh));
        Ok((placed, bvh))
    }

    /// Return a world-space [`PyMesh`] for `handle` at `deflection` (mm), transforming
    /// the cached [`PlacedMesh`] into world coordinates.
    pub(crate) fn world_mesh_for(
        &mut self,
        handle: Handle,
        deflection: f64,
    ) -> Result<PyMesh, String> {
        let placed = self.display_mesh_for(handle, deflection)?;
        placed_to_world_mesh(&placed)
    }

    /// Return cached per-face provenance entries for `handle`.
    ///
    /// For design shapes (`shape_id: Some(sid)`), traces kernel face history back to IR
    /// nodes and source locations. For generated hardware envelopes (`shape_id: None`),
    /// produces synthetic entries with `shape_kind = "hardware"` and `exact = false`.
    pub(crate) fn face_origins_for(
        &mut self,
        shared: &DesignShared,
        body_name: &str,
        shape_id: Option<ShapeId>,
        handle: Handle,
    ) -> Result<Vec<PyFaceOrigin>, String> {
        let cache_key = (handle.0, shape_id.map_or(usize::MAX, |s| s.0));
        if let Some(cached) = self.face_origins_cache.get(&cache_key) {
            return Ok(cached.clone());
        }

        let placed = self.display_mesh_for(handle, DEFAULT_DEFLECTION)?;
        let mut py_faces = Vec::new();

        if let Some(root_sid) = shape_id {
            let origins = core_face_origins(&shared.design, &mut *self.backend, root_sid, handle)
                .map_err(|e| e.message)?;
            py_faces.reserve(origins.len());

            for (face_idx, origin) in origins.iter().enumerate() {
                let leaf_sid = origin.node().unwrap_or(root_sid);
                let leaf_shape = shared.design.shapes.get(leaf_sid.0);
                let leaf_span = leaf_shape
                    .map(|s| s.span)
                    .unwrap_or_else(|| datum_core::span::Span::new(0, 0));
                let leaf_kind = leaf_shape
                    .map(|s| shape_kind_label(&s.kind))
                    .unwrap_or_else(|| "unknown".to_string());
                let (file, line, column, source_line) = resolve_span(&shared.source_map, leaf_span);

                let (surface_kind, surface_detail, area_mm2, centroid_mm) =
                    match placed.mesh.faces.get(face_idx) {
                        Some(f) => {
                            let world_surf = transform_face_surface(&f.surface, &placed.at);
                            let (sk, sd) = describe_surface(&world_surf);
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
                        let s = shared.design.shapes.get(step.shape.0);
                        let span = s
                            .map(|sh| sh.span)
                            .unwrap_or_else(|| datum_core::span::Span::new(0, 0));
                        let kind = s
                            .map(|sh| shape_kind_label(&sh.kind))
                            .unwrap_or_else(|| "unknown".to_string());
                        let (pf, pl, _, ps) = resolve_span(&shared.source_map, span);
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
                    part: body_name.to_string(),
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
        } else {
            py_faces.reserve(placed.mesh.faces.len());
            for (face_idx, f) in placed.mesh.faces.iter().enumerate() {
                let world_surf = transform_face_surface(&f.surface, &placed.at);
                let (surface_kind, surface_detail) = describe_surface(&world_surf);
                py_faces.push(PyFaceOrigin {
                    part: body_name.to_string(),
                    face_index: face_idx,
                    exact: false,
                    surface_kind,
                    surface_detail,
                    area_mm2: f.area,
                    centroid_mm: placed.at.apply(f.centroid),
                    shape_id: 0,
                    shape_kind: "hardware".to_string(),
                    file: String::new(),
                    line: 0,
                    column: 0,
                    source_line: String::new(),
                    path: Vec::new(),
                });
            }
        }

        self.face_origins_cache.insert(cache_key, py_faces.clone());
        Ok(py_faces)
    }

    /// Find the closest face of `handle` to world point `pt` (mm), using per-face world
    /// AABBs (`placed.boxes`) as exact lower-bound branch-and-bound pruning before calling
    /// `closest_points` on candidate faces.
    pub(crate) fn face_origin_at_point(
        &mut self,
        shared: &DesignShared,
        body_name: &str,
        shape_id: Option<ShapeId>,
        handle: Handle,
        pt: [f64; 3],
    ) -> Result<Option<(usize, PyFaceOrigin)>, String> {
        let placed = self.display_mesh_for(handle, DEFAULT_DEFLECTION)?;
        let origins = self.face_origins_for(shared, body_name, shape_id, handle)?;
        if origins.is_empty() {
            return Ok(None);
        }

        let mut candidates: Vec<(f64, usize)> = (0..origins.len())
            .map(|f| {
                let (bmin, bmax) = face_world_bbox(&placed, f);
                (point_to_aabb_dist(pt, bmin, bmax), f)
            })
            .collect();
        candidates.sort_by(|a, b| a.0.total_cmp(&b.0));

        let mut best_dist = f64::INFINITY;
        let mut best_face: Option<usize> = None;

        for (box_dist, f) in candidates {
            if box_dist > best_dist + 1e-6 {
                break;
            }
            if let Ok(cp) = self
                .backend
                .closest_points(SubShape::Face(handle, f as u32), SubShape::Point(pt))
            {
                if cp.distance < best_dist {
                    best_dist = cp.distance;
                    best_face = Some(f);
                }
            }
        }

        Ok(best_face.map(|f| (f, origins[f].clone())))
    }

    /// Accumulate all faces of `handle` tied within `tol_mm` of the running global
    /// minimum distance `current_best` to world point `pt` (mm), pruned by world AABBs.
    #[allow(clippy::too_many_arguments)]
    pub(crate) fn lookup_faces_near_point(
        &mut self,
        shared: &DesignShared,
        body_name: &str,
        shape_id: Option<ShapeId>,
        handle: Handle,
        pt: [f64; 3],
        tol_mm: f64,
        current_best: &mut f64,
        hits: &mut Vec<PyLookupHit>,
    ) -> Result<(), String> {
        let placed = self.display_mesh_for(handle, DEFAULT_DEFLECTION)?;
        let origins = self.face_origins_for(shared, body_name, shape_id, handle)?;
        if origins.is_empty() {
            return Ok(());
        }

        // Body-level AABB rejection if we already have a tighter global hit.
        if current_best.is_finite() {
            if let Some((bmin, bmax)) = union_boxes(&placed.boxes) {
                if point_to_aabb_dist(pt, bmin, bmax) > *current_best + tol_mm + 1e-6 {
                    return Ok(());
                }
            }
        }

        let mut candidates: Vec<(f64, usize)> = (0..origins.len())
            .map(|f| {
                let (bmin, bmax) = face_world_bbox(&placed, f);
                (point_to_aabb_dist(pt, bmin, bmax), f)
            })
            .collect();
        candidates.sort_by(|a, b| a.0.total_cmp(&b.0));

        for (box_dist, f) in candidates {
            if box_dist > *current_best + tol_mm + 1e-6 {
                break;
            }
            let cp = match self
                .backend
                .closest_points(SubShape::Face(handle, f as u32), SubShape::Point(pt))
            {
                Ok(c) => c,
                Err(_) => continue,
            };
            if cp.distance < *current_best - tol_mm {
                *current_best = cp.distance;
                hits.clear();
                hits.push(PyLookupHit {
                    distance_mm: cp.distance,
                    closest_point_mm: cp.a,
                    face: origins[f].clone(),
                });
            } else if (cp.distance - *current_best).abs() <= tol_mm {
                if cp.distance < *current_best {
                    *current_best = cp.distance;
                }
                hits.push(PyLookupHit {
                    distance_mm: cp.distance,
                    closest_point_mm: cp.a,
                    face: origins[f].clone(),
                });
            }
        }

        Ok(())
    }

    /// Build live [`PyFaceRef`] handles for every face of `handle`.
    pub(crate) fn face_refs_for(
        &mut self,
        shared: &Arc<DesignShared>,
        session: &SharedSession,
        body_name: &str,
        shape_id: Option<ShapeId>,
        handle: Handle,
    ) -> Result<Vec<PyFaceRef>, String> {
        let placed = self.display_mesh_for(handle, DEFAULT_DEFLECTION)?;
        let origins = self.face_origins_for(shared, body_name, shape_id, handle)?;

        let mut refs = Vec::with_capacity(origins.len());
        for (face_idx, origin) in origins.into_iter().enumerate() {
            let (bbox_min, bbox_max) = face_world_bbox(&placed, face_idx);
            refs.push(PyFaceRef {
                shared: Arc::clone(shared),
                session: Arc::clone(session),
                body_name: body_name.to_string(),
                handle,
                face_index: face_idx,
                kind: origin.surface_kind.clone(),
                area_mm2: origin.area_mm2,
                centroid_mm: origin.centroid_mm,
                bbox_min,
                bbox_max,
                origin,
            });
        }
        Ok(refs)
    }

    /// Return a rigidly translated handle for `handle` by `(dx, dy, dz)` mm via `locate`.
    pub(crate) fn locate_translated(
        &mut self,
        handle: Handle,
        dx: f64,
        dy: f64,
        dz: f64,
    ) -> Result<Handle, String> {
        if ![dx, dy, dz].iter().all(|v| v.is_finite()) {
            return Err("translation components must be finite".to_string());
        }
        if dx == 0.0 && dy == 0.0 && dz == 0.0 {
            return Ok(handle);
        }
        self.backend
            .locate(handle, [0.0, 0.0, 1.0], 0.0, [dx, dy, dz])
            .map_err(|e| e.message)
    }

    /// Return a rigidly rotated handle for `handle` by `angle_rad` (right-hand rule) about
    /// `axis` through `origin` (or the world origin `(0, 0, 0)` if `origin` is `None`).
    pub(crate) fn locate_rotated(
        &mut self,
        handle: Handle,
        axis: [f64; 3],
        angle_rad: f64,
        origin: Option<[f64; 3]>,
    ) -> Result<Handle, String> {
        if !axis.iter().all(|v| v.is_finite()) || !angle_rad.is_finite() {
            return Err("rotation axis and angle must be finite".to_string());
        }
        let len = (axis[0] * axis[0] + axis[1] * axis[1] + axis[2] * axis[2]).sqrt();
        if len <= 1e-12 {
            return Err("rotation axis must be non-zero".to_string());
        }
        let unit_axis = [axis[0] / len, axis[1] / len, axis[2] / len];
        if angle_rad == 0.0 {
            return Ok(handle);
        }
        let trans = match origin {
            Some(o) => {
                if !o.iter().all(|v| v.is_finite()) {
                    return Err("rotation origin must be finite".to_string());
                }
                let rot = Transform::rotation(unit_axis[0], unit_axis[1], unit_axis[2], angle_rad)
                    .ok_or_else(|| "invalid rotation axis or angle".to_string())?;
                let ro = rot.apply_dir(o);
                [o[0] - ro[0], o[1] - ro[1], o[2] - ro[2]]
            }
            None => [0.0, 0.0, 0.0],
        };
        self.backend
            .locate(handle, unit_axis, angle_rad, trans)
            .map_err(|e| e.message)
    }

    /// Lower an intermediate IR node `shape_id` in its own modeling frame and cache its
    /// [`Handle`]. Rejects non-solid `ShapeKind::Axis` nodes with a clear error message.
    pub(crate) fn lower_intermediate(
        &mut self,
        shared: &DesignShared,
        shape_id: ShapeId,
    ) -> Result<Handle, String> {
        if let Some(&cached) = self.intermediate_handles.get(&shape_id) {
            return Ok(cached);
        }
        let shape = shared
            .design
            .shapes
            .get(shape_id.0)
            .ok_or_else(|| format!("shape id #{} out of range", shape_id.0))?;
        if matches!(shape.kind, ShapeKind::Axis) {
            return Err(format!(
                "shape #{} is a non-solid datum axis and cannot be lowered to a solid",
                shape_id.0
            ));
        }
        let lowered = lower_shape_to_memoized(&shared.design, &mut *self.backend, shape_id)
            .map_err(|ds| render_all_mapped(&ds, &shared.source_map, Style::Plain))?;
        self.intermediate_handles.insert(shape_id, lowered.handle);
        Ok(lowered.handle)
    }

    /// `handle` turned so that `print_up` (a unit vector) points to `+Z`, as `datum export` does.
    pub(crate) fn turned_to_print(
        &mut self,
        handle: Handle,
        print_up: [f64; 3],
    ) -> Result<Handle, String> {
        let key = (handle, print_up.map(f64::to_bits));
        if let Some(turned) = self.print_handles.get(&key) {
            return Ok(*turned);
        }
        let turned =
            turned_to_print(&mut *self.backend, handle, print_up).map_err(|e| e.message)?;
        self.print_handles.insert(key, turned);
        Ok(turned)
    }

    /// What one STL of the whole design shows and how it is written: a single part as it is
    /// printed, like `datum build -o`, an assembly as it stands, which is never put on the bed.
    pub(crate) fn stl_of_design(
        &mut self,
        shared: &DesignShared,
        mut options: StlOptions,
    ) -> Result<(Handle, StlOptions), String> {
        let mut shown = self.compound_handle(false, false)?;
        let pose = single_part_pose(&shared.design, shared.root);
        if let Some(pose) = pose {
            shown = self.turned_to_print(shown, pose.up)?;
        }
        options.on_bed &= pose.is_some_and(|pose| pose.printed);
        Ok((shown, options))
    }

    /// Return a single handle representing all selected bodies (directly if 1 body, or
    /// compounded via `backend.compound` if multiple).
    pub(crate) fn compound_handle(
        &mut self,
        include_hardware: bool,
        include_environment: bool,
    ) -> Result<Handle, String> {
        let handles: Vec<Handle> = self
            .selected_bodies(include_hardware, include_environment)
            .into_iter()
            .map(|b| b.handle)
            .collect();
        match handles.as_slice() {
            [] => Err("design has no matching bodies".to_string()),
            [single] => Ok(*single),
            many => self.backend.compound(many).map_err(|e| e.message),
        }
    }
}

// ---------------------------------------------------------------------------
// Geometry & extraction helpers (reused by Stage 2 modules)
// ---------------------------------------------------------------------------

fn face_world_bbox(placed: &PlacedMesh, face_idx: usize) -> ([f64; 3], [f64; 3]) {
    if let Some(b) = placed.boxes.get(face_idx) {
        return (b.min, b.max);
    }
    if let Some(f) = placed.mesh.faces.get(face_idx) {
        return transform_bbox_corners(f.bbox_min, f.bbox_max, &placed.at);
    }
    ([0.0; 3], [0.0; 3])
}

fn union_boxes(boxes: &[BBox]) -> Option<([f64; 3], [f64; 3])> {
    let mut iter = boxes.iter();
    let first = iter.next()?;
    let mut lo = first.min;
    let mut hi = first.max;
    for b in iter {
        for k in 0..3 {
            lo[k] = lo[k].min(b.min[k]);
            hi[k] = hi[k].max(b.max[k]);
        }
    }
    Some((lo, hi))
}

/// Exact Euclidean distance from point `p` to an axis-aligned box `[bmin, bmax]`.
fn point_to_aabb_dist(p: [f64; 3], bmin: [f64; 3], bmax: [f64; 3]) -> f64 {
    let mut d2 = 0.0;
    for k in 0..3 {
        let v = if p[k] < bmin[k] {
            bmin[k] - p[k]
        } else if p[k] > bmax[k] {
            p[k] - bmax[k]
        } else {
            0.0
        };
        d2 += v * v;
    }
    d2.sqrt()
}

/// Extract a length in mm from a `Quantity(Length)` or bare float/int (canonical mm).
pub(crate) fn extract_length_mm(v: &Bound<'_, PyAny>, what: &str) -> PyResult<f64> {
    let q = PyQuantity::from_py(v)?;
    if q.inner.dim == Dimension::Length || q.inner.dim.is_scalar_like() {
        Ok(q.inner.value)
    } else {
        Err(PyValueError::new_err(format!(
            "{what} must be a Length quantity or float (mm), got {}",
            q.inner.dim.type_name()
        )))
    }
}

/// Extract an angle in radians from a `Quantity(Angle)` (`deg`/`rad`) or bare float/int (rad).
pub(crate) fn extract_angle_rad(v: &Bound<'_, PyAny>, what: &str) -> PyResult<f64> {
    let q = PyQuantity::from_py(v)?;
    if q.inner.dim == Dimension::Angle || q.inner.dim.is_scalar_like() {
        Ok(q.inner.value)
    } else {
        Err(PyValueError::new_err(format!(
            "{what} must be an Angle quantity (e.g. `90 * deg`) or float (radians), got {}",
            q.inner.dim.type_name()
        )))
    }
}

/// Extract an angle in radians from a `Quantity(Angle)` (`deg`/`rad`) or bare float/int
/// interpreted as **degrees**.
pub(crate) fn extract_angle_deg_or_qty(v: &Bound<'_, PyAny>, what: &str) -> PyResult<f64> {
    let q = PyQuantity::from_py(v)?;
    if q.inner.dim == Dimension::Angle {
        Ok(q.inner.value)
    } else if q.inner.dim.is_scalar_like() {
        Ok(q.inner.value.to_radians())
    } else {
        Err(PyValueError::new_err(format!(
            "{what} must be an Angle quantity (e.g. `90 * deg`) or float (degrees), got {}",
            q.inner.dim.type_name()
        )))
    }
}

/// Extract a dimensionless scalar float from a float/int or dimensionless `Quantity`.
pub(crate) fn extract_scalar(v: &Bound<'_, PyAny>, what: &str) -> PyResult<f64> {
    let q = PyQuantity::from_py(v)?;
    if q.inner.dim.is_scalar_like() {
        Ok(q.inner.value)
    } else {
        Err(PyValueError::new_err(format!(
            "{what} must be a dimensionless number, got {}",
            q.inner.dim.type_name()
        )))
    }
}

fn unpack_seq3<'py>(obj: &Bound<'py, PyAny>, what: &str) -> PyResult<[Bound<'py, PyAny>; 3]> {
    if let Ok(tup) = obj.cast::<PyTuple>() {
        if tup.len() != 3 {
            return Err(PyValueError::new_err(format!(
                "{what} must have 3 elements, got {}",
                tup.len()
            )));
        }
        return Ok([tup.get_item(0)?, tup.get_item(1)?, tup.get_item(2)?]);
    }
    if let Ok(list) = obj.cast::<PyList>() {
        if list.len() != 3 {
            return Err(PyValueError::new_err(format!(
                "{what} must have 3 elements, got {}",
                list.len()
            )));
        }
        return Ok([list.get_item(0)?, list.get_item(1)?, list.get_item(2)?]);
    }
    Err(PyTypeError::new_err(format!(
        "{what} must be a 3-tuple or 3-list, got {}",
        obj.get_type().name()?
    )))
}

fn try_extract_buffer_vec3(obj: &Bound<'_, PyAny>, what: &str) -> PyResult<Option<[f64; 3]>> {
    let py = obj.py();
    macro_rules! try_buf {
        ($ty:ty) => {
            if let Ok(buf) = PyBuffer::<$ty>::get(obj) {
                if buf.dimensions() != 1 {
                    return Err(PyValueError::new_err(format!(
                        "{what} buffer must be 1D with 3 elements, got {}D",
                        buf.dimensions()
                    )));
                }
                if buf.item_count() != 3 {
                    return Err(PyValueError::new_err(format!(
                        "{what} must have 3 elements, got {}",
                        buf.item_count()
                    )));
                }
                let vals = buf.to_vec(py)?;
                let out = [vals[0] as f64, vals[1] as f64, vals[2] as f64];
                if !out.iter().all(|v| v.is_finite()) {
                    return Err(PyValueError::new_err(format!(
                        "{what} elements must be finite"
                    )));
                }
                return Ok(Some(out));
            }
        };
    }
    try_buf!(f64);
    try_buf!(f32);
    try_buf!(i64);
    try_buf!(i32);
    Ok(None)
}

/// Extract a 3-element `(x, y, z)` vector in mm (each element `Length` Quantity or float mm,
/// or a 1D numeric buffer of length 3).
pub(crate) fn extract_vec3_mm(obj: &Bound<'_, PyAny>, what: &str) -> PyResult<[f64; 3]> {
    if let Some(v) = try_extract_buffer_vec3(obj, what)? {
        return Ok(v);
    }
    let [x, y, z] = unpack_seq3(obj, what)?;
    Ok([
        extract_length_mm(&x, what)?,
        extract_length_mm(&y, what)?,
        extract_length_mm(&z, what)?,
    ])
}

/// Extract a 3-element dimensionless direction/axis vector `(ax, ay, az)` (tuple, list,
/// or 1D numeric buffer of length 3).
pub(crate) fn extract_vec3_scalar(obj: &Bound<'_, PyAny>, what: &str) -> PyResult<[f64; 3]> {
    if let Some(v) = try_extract_buffer_vec3(obj, what)? {
        return Ok(v);
    }
    let [x, y, z] = unpack_seq3(obj, what)?;
    Ok([
        extract_scalar(&x, what)?,
        extract_scalar(&y, what)?,
        extract_scalar(&z, what)?,
    ])
}

fn file_matches(actual: &str, wanted: &str) -> bool {
    if actual == wanted {
        return true;
    }
    if Path::new(actual)
        .file_name()
        .and_then(|n| n.to_str())
        .is_some_and(|base| base == wanted)
    {
        return true;
    }
    actual.ends_with(&format!("/{wanted}")) || actual.ends_with(&format!("\\{wanted}"))
}

// ---------------------------------------------------------------------------
// Python-facing `Body` class
// ---------------------------------------------------------------------------

/// A live lowered body inside a `Design`'s cached geometry session (a fabricated part,
/// hardware item, or environment reference).
#[pyclass(name = "Body", module = "datum._native", from_py_object)]
#[derive(Clone)]
pub struct PyBody {
    pub(crate) shared: Arc<DesignShared>,
    pub(crate) session: SharedSession,
    pub(crate) name: String,
    pub(crate) kind: String,
    pub(crate) shape_id: Option<ShapeId>,
    pub(crate) handle: Handle,
    pub(crate) is_hardware: bool,
    pub(crate) is_environment: bool,
    pub(crate) material: Option<String>,
    pub(crate) density_kg_m3: Option<f64>,
    pub(crate) print_up: [f64; 3],
    pub(crate) connector: Option<String>,
    pub(crate) joins: Vec<String>,
}

impl PyBody {
    pub(crate) fn from_entry(
        shared: &Arc<DesignShared>,
        session: &SharedSession,
        entry: &BodyEntry,
    ) -> Self {
        Self {
            shared: Arc::clone(shared),
            session: Arc::clone(session),
            name: entry.name.clone(),
            kind: entry.kind.clone(),
            shape_id: entry.shape_id,
            handle: entry.handle,
            is_hardware: entry.is_hardware,
            is_environment: entry.is_environment,
            material: entry.material.clone(),
            density_kg_m3: entry.density_kg_m3,
            print_up: entry.print_up,
            connector: entry.connector.clone(),
            joins: entry.joins.clone(),
        }
    }
}

#[pymethods]
impl PyBody {
    /// The variable name of the part in `assembly(…)`.
    #[getter]
    pub fn name(&self) -> &str {
        &self.name
    }

    /// `"part"`, `"reference"`, `"environment"` (`place(…)`), `"fastener"`, `"nut"` or `"spring"`.
    #[getter]
    pub fn kind(&self) -> &str {
        &self.kind
    }

    /// A screw, washer, nut or spring that a connector puts in.
    #[getter]
    pub fn is_hardware(&self) -> bool {
        self.is_hardware
    }

    /// A `reference(…)` or `place(…)`: a keep-out, a workpiece or a bought part, not a part to make.
    #[getter]
    pub fn is_environment(&self) -> bool {
        self.is_environment
    }

    #[getter]
    pub fn shape_id(&self) -> Option<usize> {
        self.shape_id.map(|s| s.0)
    }

    /// `None` if the design names none.
    #[getter]
    pub fn material(&self) -> Option<&str> {
        self.material.as_deref()
    }

    /// Resolved unit print-orientation vector (`print_up`) in this body's current frame.
    #[getter]
    pub fn print_up(&self) -> Vec<f64> {
        self.print_up.to_vec()
    }

    /// Stable semantic connector identifier for hardware bodies (e.g. `"base_p.top1--top_p.bot1"`),
    /// unaffected when other bolts are added or removed. `None` for non-hardware bodies.
    #[getter]
    pub fn connector(&self) -> Option<&str> {
        self.connector.as_deref()
    }

    /// Names of the assembly members joined by this hardware item (empty for non-hardware bodies).
    #[getter]
    pub fn joins(&self) -> Vec<String> {
        self.joins.clone()
    }

    /// In mm, in the frame of the assembly.
    #[getter]
    pub fn bbox_min(&self, py: Python<'_>) -> PyResult<[f64; 3]> {
        let session = Arc::clone(&self.session);
        let handle = self.handle;
        let (min, _) = py
            .detach(move || {
                let mut sess = lock_session(&session)?;
                sess.bbox_for(handle)
            })
            .map_err(PyRuntimeError::new_err)?;
        Ok(min)
    }

    /// In mm, in the frame of the assembly.
    #[getter]
    pub fn bbox_max(&self, py: Python<'_>) -> PyResult<[f64; 3]> {
        let session = Arc::clone(&self.session);
        let handle = self.handle;
        let (_, max) = py
            .detach(move || {
                let mut sess = lock_session(&session)?;
                sess.bbox_for(handle)
            })
            .map_err(PyRuntimeError::new_err)?;
        Ok(max)
    }

    /// Measure this body's volume, surface area, centroid, tight bounding box, and mass.
    pub fn measure(&self, py: Python<'_>) -> PyResult<PyMeasurements> {
        let session = Arc::clone(&self.session);
        let handle = self.handle;
        let density = self.density_kg_m3;
        py.detach(move || {
            let mut sess = lock_session(&session)?;
            sess.measure_handle(handle, density)
        })
        .map_err(PyRuntimeError::new_err)
    }

    /// Tessellate this body into a world-space [`Mesh`].
    #[pyo3(signature = (deflection=0.05))]
    pub fn world_mesh(&self, py: Python<'_>, deflection: f64) -> PyResult<PyMesh> {
        check_deflection(deflection)?;
        let session = Arc::clone(&self.session);
        let handle = self.handle;
        py.detach(move || {
            let mut sess = lock_session(&session)?;
            sess.world_mesh_for(handle, deflection)
        })
        .map_err(PyRuntimeError::new_err)
    }

    /// Alias for [`world_mesh`](Self::world_mesh): tessellate this body in world coordinates.
    #[pyo3(signature = (deflection=0.05))]
    pub fn mesh(&self, py: Python<'_>, deflection: f64) -> PyResult<PyMesh> {
        self.world_mesh(py, deflection)
    }

    /// Return this body's own-frame [`PlacedMesh`] (body-local mesh + 4x4 world transform).
    #[pyo3(signature = (deflection=0.05))]
    pub fn local_mesh(&self, py: Python<'_>, deflection: f64) -> PyResult<PyPlacedMesh> {
        check_deflection(deflection)?;
        let session = Arc::clone(&self.session);
        let handle = self.handle;
        let name = self.name.clone();
        py.detach(move || {
            let mut sess = lock_session(&session)?;
            let placed = sess.display_mesh_for(handle, deflection)?;
            Ok::<PyPlacedMesh, String>(PyPlacedMesh::from_placed(name, placed))
        })
        .map_err(PyRuntimeError::new_err)
    }

    /// Return a new rigidly translated [`Body`] by `(dx, dy, dz)` (Length quantities or float mm).
    /// Also accepts a 3-tuple/list as `dx` when `dy` and `dz` are omitted.
    #[pyo3(signature = (dx=None, dy=None, dz=None))]
    pub fn moved(
        &self,
        py: Python<'_>,
        dx: Option<&Bound<'_, PyAny>>,
        dy: Option<&Bound<'_, PyAny>>,
        dz: Option<&Bound<'_, PyAny>>,
    ) -> PyResult<PyBody> {
        let [x, y, z] = if let Some(first) = dx {
            if first.is_instance_of::<PyTuple>() || first.is_instance_of::<PyList>() {
                if dy.is_some() || dz.is_some() {
                    return Err(PyTypeError::new_err(
                        "moved((dx, dy, dz)) does not accept separate dy/dz arguments",
                    ));
                }
                extract_vec3_mm(first, "moved offset")?
            } else {
                [
                    extract_length_mm(first, "moved dx")?,
                    match dy {
                        Some(v) => extract_length_mm(v, "moved dy")?,
                        None => 0.0,
                    },
                    match dz {
                        Some(v) => extract_length_mm(v, "moved dz")?,
                        None => 0.0,
                    },
                ]
            }
        } else {
            [
                0.0,
                match dy {
                    Some(v) => extract_length_mm(v, "moved dy")?,
                    None => 0.0,
                },
                match dz {
                    Some(v) => extract_length_mm(v, "moved dz")?,
                    None => 0.0,
                },
            ]
        };

        let session = Arc::clone(&self.session);
        let handle = self.handle;
        let new_handle = py
            .detach(move || {
                let mut sess = lock_session(&session)?;
                sess.locate_translated(handle, x, y, z)
            })
            .map_err(PyRuntimeError::new_err)?;

        let mut next = self.clone();
        next.handle = new_handle;
        Ok(next)
    }

    /// Return a new rigidly rotated [`Body`] about `axis` (default `(0, 0, 1)`) by `angle`
    /// (`Angle` quantity such as `90 * deg`, or float radians), optionally centered at `origin`.
    #[pyo3(signature = (axis=None, angle=None, origin=None))]
    pub fn rotated(
        &self,
        py: Python<'_>,
        axis: Option<&Bound<'_, PyAny>>,
        angle: Option<&Bound<'_, PyAny>>,
        origin: Option<&Bound<'_, PyAny>>,
    ) -> PyResult<PyBody> {
        let ax = match axis {
            Some(a) => extract_vec3_scalar(a, "rotated axis")?,
            None => [0.0, 0.0, 1.0],
        };
        let ang_rad = match angle {
            Some(a) => extract_angle_rad(a, "rotated angle")?,
            None => 0.0,
        };
        let orig = match origin {
            Some(o) => Some(extract_vec3_mm(o, "rotated origin")?),
            None => None,
        };

        let session = Arc::clone(&self.session);
        let handle = self.handle;
        let new_handle = py
            .detach(move || {
                let mut sess = lock_session(&session)?;
                sess.locate_rotated(handle, ax, ang_rad, orig)
            })
            .map_err(PyRuntimeError::new_err)?;

        let mut next = self.clone();
        next.handle = new_handle;
        next.print_up = rotate_dir(self.print_up, ax, ang_rad);
        Ok(next)
    }

    /// Return face-origin provenance records for every face of this body.
    pub fn face_origins(&self, py: Python<'_>) -> PyResult<Vec<PyFaceOrigin>> {
        let shared = Arc::clone(&self.shared);
        let session = Arc::clone(&self.session);
        let name = self.name.clone();
        let shape_id = self.shape_id;
        let handle = self.handle;
        py.detach(move || {
            let mut sess = lock_session(&session)?;
            sess.face_origins_for(&shared, &name, shape_id, handle)
        })
        .map_err(PyRuntimeError::new_err)
    }

    /// Return live [`FaceRef`] handles for every face of this body.
    pub fn faces(&self, py: Python<'_>) -> PyResult<Vec<PyFaceRef>> {
        let shared = Arc::clone(&self.shared);
        let session = Arc::clone(&self.session);
        let name = self.name.clone();
        let shape_id = self.shape_id;
        let handle = self.handle;
        py.detach(move || {
            let mut sess = lock_session(&session)?;
            sess.face_refs_for(&shared, &session, &name, shape_id, handle)
        })
        .map_err(PyRuntimeError::new_err)
    }

    /// Filter surviving faces of this body whose provenance (`origin` or any step in
    /// `origin.path`) matches all supplied criteria (`line`, `file`, `kind`, `node_id`).
    #[pyo3(signature = (line=None, file=None, kind=None, node_id=None))]
    pub fn faces_from(
        &self,
        py: Python<'_>,
        line: Option<usize>,
        file: Option<String>,
        kind: Option<String>,
        node_id: Option<usize>,
    ) -> PyResult<Vec<PyFaceRef>> {
        let all = self.faces(py)?;
        let matches_candidate = |c_file: &str, c_line: usize, c_kind: &str, c_id: usize| -> bool {
            if let Some(l) = line {
                if c_line != l {
                    return false;
                }
            }
            if let Some(ref f) = file {
                if !file_matches(c_file, f) {
                    return false;
                }
            }
            if let Some(ref k) = kind {
                if !c_kind.eq_ignore_ascii_case(k) {
                    return false;
                }
            }
            if let Some(nid) = node_id {
                if c_id != nid {
                    return false;
                }
            }
            true
        };

        let filtered =
            all.into_iter()
                .filter(|face| {
                    matches_candidate(
                        &face.origin.file,
                        face.origin.line,
                        &face.origin.shape_kind,
                        face.origin.shape_id,
                    ) || face.origin.path.iter().any(|step| {
                        matches_candidate(&step.file, step.line, &step.kind, step.shape_id)
                    })
                })
                .collect();
        Ok(filtered)
    }

    /// Construction history DAG for this body (empty for generated hardware bodies).
    #[getter]
    pub fn history(&self) -> crate::history::PyDesignHistory {
        crate::history::PyDesignHistory::for_body(self)
    }

    /// Exact minimum distance between this body and `other` (`Body`, `Design`,
    /// `HistoryNode`, `FaceRef`, sequence of `FaceRef`, or 3D point in mm).
    pub fn distance(
        &self,
        py: Python<'_>,
        other: &Bound<'_, PyAny>,
    ) -> PyResult<crate::queries::PyDistanceResult> {
        let a = crate::queries::QueryTarget::Body(self.clone());
        let b = crate::queries::extract_target(other, "distance target")?;
        crate::queries::distance_targets(py, a, b)
    }

    /// Exact boolean overlap volume between this body and `other` (`Body`, `Design`, or
    /// `HistoryNode`).
    pub fn overlap_volume(
        &self,
        py: Python<'_>,
        other: &Bound<'_, PyAny>,
    ) -> PyResult<crate::queries::PyOverlapResult> {
        let a = crate::queries::QueryTarget::Body(self.clone());
        let b = crate::queries::extract_target(other, "overlap_volume target")?;
        crate::queries::overlap_volume_targets(py, a, b)
    }

    /// Exact planar cross-section of this body.
    #[allow(clippy::too_many_arguments)]
    #[pyo3(signature = (plane=None, offset=None, x=None, y=None, z=None, origin=None, normal=None))]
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
    ) -> PyResult<crate::queries::PySectionResult> {
        crate::queries::section_target(
            py,
            crate::queries::QueryTarget::Body(self.clone()),
            plane,
            offset,
            x,
            y,
            z,
            origin,
            normal,
            false,
        )
    }

    /// Cast one or many rays against this body.
    #[allow(clippy::too_many_arguments)]
    #[pyo3(signature = (origins, dirs, max_distance=None, all_hits=false, mode="exact", with_origins=false, deflection=DEFAULT_DEFLECTION))]
    pub fn raycast(
        &self,
        py: Python<'_>,
        origins: &Bound<'_, PyAny>,
        dirs: &Bound<'_, PyAny>,
        max_distance: Option<&Bound<'_, PyAny>>,
        all_hits: bool,
        mode: &str,
        with_origins: bool,
        deflection: f64,
    ) -> PyResult<Py<PyAny>> {
        crate::queries::raycast_target(
            py,
            crate::queries::QueryTarget::Body(self.clone()),
            origins,
            dirs,
            false,
            max_distance,
            all_hits,
            mode,
            with_origins,
            deflection,
        )
    }

    /// Analyze watertightness, manifoldness, bed-adhesion stability, and unsupported overhangs
    /// for this body (defaults to this body's declared `print_up` when `build_dir=None`).
    #[pyo3(signature = (max_overhang_deg=45.0, build_dir=None, deflection=0.05, bed_tol_mm=0.05, max_stability_ratio=2.5))]
    pub fn printability(
        &self,
        py: Python<'_>,
        max_overhang_deg: f64,
        build_dir: Option<&Bound<'_, PyAny>>,
        deflection: f64,
        bed_tol_mm: f64,
        max_stability_ratio: f64,
    ) -> PyResult<crate::printability::PyPrintabilityReport> {
        let dir = crate::printability::extract_optional_build_dir(build_dir)?;
        crate::printability::printability_for_body(
            py,
            self,
            max_overhang_deg,
            dir,
            deflection,
            bed_tol_mm,
            max_stability_ratio,
        )
    }

    /// Return grouped unsupported overhang regions exceeding `max_angle` degrees from
    /// vertical for this body (defaults to this body's declared `print_up` when `build_dir=None`).
    #[pyo3(signature = (max_angle=45.0, build_dir=None, deflection=0.05, bed_tol_mm=0.05))]
    pub fn overhangs(
        &self,
        py: Python<'_>,
        max_angle: f64,
        build_dir: Option<&Bound<'_, PyAny>>,
        deflection: f64,
        bed_tol_mm: f64,
    ) -> PyResult<Vec<crate::printability::PyOverhangRegion>> {
        let dir = crate::printability::extract_optional_build_dir(build_dir)?;
        crate::printability::overhangs_for_body(py, self, max_angle, dir, deflection, bed_tol_mm)
    }

    /// Find all solid walls thinner than `min_mm` mm on this body with exact `file:line`
    /// provenance for both opposing faces.
    #[pyo3(signature = (min_mm=2.0, deflection=DEFAULT_DEFLECTION))]
    pub fn thin_walls(
        &self,
        py: Python<'_>,
        min_mm: f64,
        deflection: f64,
    ) -> PyResult<Vec<crate::audit::PyThinWallInfo>> {
        crate::audit::thin_walls_for_body(py, self, min_mm, deflection)
    }

    /// Audit all volume-modifying history operations on this body for silent no-ops
    /// (`|volume_delta| <= tol_mm3`).
    #[pyo3(signature = (tol_mm3=1e-4))]
    pub fn audit_noops(
        &self,
        py: Python<'_>,
        tol_mm3: f64,
    ) -> PyResult<crate::audit::PyNoopAuditReport> {
        crate::audit::audit_noops_for_body(py, self, tol_mm3)
    }

    /// Render this body (including any `moved()` / `rotated()` transform) to a PNG image.
    ///
    /// Returns raw PNG `bytes` when `path` is `None`, or writes the PNG file (creating parent
    /// directories as needed; `E0510` for a file that the design was made from) and returns the
    /// resolved path `str`.
    #[allow(clippy::too_many_arguments)]
    #[pyo3(signature = (path=None, views=None, section=None, color_by="body", width=1200, height=900, zoom=1.0))]
    pub fn render_png(
        &self,
        py: Python<'_>,
        path: Option<&Bound<'_, PyAny>>,
        views: Option<&Bound<'_, PyAny>>,
        section: Option<&Bound<'_, PyAny>>,
        color_by: &str,
        width: i64,
        height: i64,
        zoom: f64,
    ) -> PyResult<Py<PyAny>> {
        let opts = crate::render::parse_render_options(
            path, views, section, color_by, true, width, height, None, None, zoom,
        )?;
        crate::render::render_body_png(py, self, opts)
    }

    fn __repr__(&self) -> String {
        format!(
            "Body(name={:?}, kind={:?}, hardware={}, material={:?})",
            self.name, self.kind, self.is_hardware, self.material
        )
    }
}

// ---------------------------------------------------------------------------
// Python-facing `FaceRef` class
// ---------------------------------------------------------------------------

/// Live handle to one face of a lowered [`Body`], carrying exact geometry summaries and
/// source-provenance information.
#[pyclass(name = "FaceRef", module = "datum._native", from_py_object)]
#[derive(Clone)]
pub struct PyFaceRef {
    pub(crate) shared: Arc<DesignShared>,
    pub(crate) session: SharedSession,
    pub(crate) body_name: String,
    pub(crate) handle: Handle,
    pub(crate) face_index: usize,
    pub(crate) kind: String,
    pub(crate) area_mm2: f64,
    pub(crate) centroid_mm: [f64; 3],
    pub(crate) bbox_min: [f64; 3],
    pub(crate) bbox_max: [f64; 3],
    pub(crate) origin: PyFaceOrigin,
}

#[pymethods]
impl PyFaceRef {
    #[getter]
    pub fn body(&self) -> &str {
        &self.body_name
    }

    #[getter]
    pub fn face_index(&self) -> usize {
        self.face_index
    }

    /// The surface: `"plane"`, `"cylinder"`, …
    #[getter]
    pub fn kind(&self) -> &str {
        &self.kind
    }

    #[getter]
    pub fn area_mm2(&self) -> f64 {
        self.area_mm2
    }

    #[getter]
    pub fn centroid_mm(&self) -> [f64; 3] {
        self.centroid_mm
    }

    #[getter]
    pub fn bbox_min(&self) -> [f64; 3] {
        self.bbox_min
    }

    #[getter]
    pub fn bbox_max(&self) -> [f64; 3] {
        self.bbox_max
    }

    /// The source line and operation that made the face.
    #[getter]
    pub fn origin(&self) -> PyFaceOrigin {
        self.origin.clone()
    }

    #[getter]
    pub fn file(&self) -> &str {
        &self.origin.file
    }

    #[getter]
    pub fn line(&self) -> usize {
        self.origin.line
    }

    #[getter]
    pub fn source_line(&self) -> &str {
        &self.origin.source_line
    }

    #[getter]
    pub fn shape_kind(&self) -> &str {
        &self.origin.shape_kind
    }

    /// Exact minimum distance between this face and `other` (`Body`, `Design`,
    /// `HistoryNode`, `FaceRef`, sequence of `FaceRef`, or 3D point in mm).
    pub fn distance(
        &self,
        py: Python<'_>,
        other: &Bound<'_, PyAny>,
    ) -> PyResult<crate::queries::PyDistanceResult> {
        let a = crate::queries::QueryTarget::Face(Box::new(self.clone()));
        let b = crate::queries::extract_target(other, "distance target")?;
        crate::queries::distance_targets(py, a, b)
    }

    fn __repr__(&self) -> String {
        format!(
            "FaceRef(body={:?}, face_index={}, kind={:?}, area={:.3} mm², origin={}:{})",
            self.body_name,
            self.face_index,
            self.kind,
            self.area_mm2,
            self.origin.file,
            self.origin.line
        )
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use datum_core::pipeline::compile;

    fn assert_send<T: Send>() {}
    fn assert_sync<T: Sync>() {}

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
            made_from: Default::default(),
        })
    }

    #[test]
    fn session_types_are_send_and_sync() {
        assert_send::<SendBackend>();
        assert_send::<LoweredSession>();
        assert_send::<SharedSession>();
        assert_sync::<SharedSession>();
        assert_send::<PyBody>();
        assert_sync::<PyBody>();
        assert_send::<PyFaceRef>();
        assert_sync::<PyFaceRef>();
    }

    #[test]
    fn single_part_session_caches_transforms_and_intermediates() {
        let shared = compile_shared(
            r#"
            fn main() {
                process fdm;
                let block = box(20mm, 10mm, 5mm);
                let hole = move(cylinder(4mm, 12mm, datum_z()), 10mm, 5mm, -2mm);
                let part = cut(block, hole);
                part.material = pla;
                emit part;
            }
            "#,
        );

        let mut sess = LoweredSession::build(&shared).expect("build session");
        assert!(!sess.is_assembly);
        assert_eq!(sess.bodies.len(), 1);
        let body = sess.bodies[0].clone();
        assert_eq!(body.kind, "part");
        assert!(!body.is_hardware);
        assert_eq!(body.material.as_deref(), Some("pla"));
        assert!((body.density_kg_m3.expect("density") - 1240.0).abs() < 1e-6);

        // Measurements & mass
        let m = sess
            .measure_handle(body.handle, body.density_kg_m3)
            .expect("measure");
        let expected_vol = 20.0 * 10.0 * 5.0 - std::f64::consts::PI * 4.0 * 5.0;
        assert!((m.volume_mm3 - expected_vol).abs() < 1.0, "{m:?}");
        let expected_mass = expected_vol * 1.24 / 1000.0;
        assert!(
            (m.mass_g.expect("mass") - expected_mass).abs() < 1e-2,
            "{m:?}"
        );

        // Display mesh cache hit returns identical Arc
        let dm1 = sess.display_mesh_for(body.handle, 0.05).expect("mesh 1");
        let dm2 = sess.display_mesh_for(body.handle, 0.05).expect("mesh 2");
        assert!(Arc::ptr_eq(&dm1, &dm2));

        // Face origins & point lookup with AABB prefiltering
        let origins = sess
            .face_origins_for(&shared, &body.name, body.shape_id, body.handle)
            .expect("face_origins");
        assert_eq!(origins.len(), 7);
        let (bore_idx, bore_origin) = sess
            .face_origin_at_point(
                &shared,
                &body.name,
                body.shape_id,
                body.handle,
                [12.0, 5.0, 2.5],
            )
            .expect("lookup")
            .expect("hit");
        assert_eq!(bore_origin.surface_kind, "cylinder");
        assert_eq!(bore_origin.shape_kind, "cylinder");
        assert_eq!(bore_idx, bore_origin.face_index);

        // Rigid translation & rotation around non-zero origin
        let moved_h = sess
            .locate_translated(body.handle, 100.0, 0.0, 0.0)
            .expect("translate");
        let (bmin, bmax) = sess.bbox_for(moved_h).expect("bbox");
        assert!((bmin[0] - 100.0).abs() < 1e-4 && (bmax[0] - 120.0).abs() < 1e-4);

        // Rotate 90 deg about +Z centered at (10, 5, 0):
        // box [0..20, 0..10, 0..5] centered at (10, 5, 0) becomes [5..15, -5..15, 0..5].
        let rot_h = sess
            .locate_rotated(
                body.handle,
                [0.0, 0.0, 2.0],
                std::f64::consts::FRAC_PI_2,
                Some([10.0, 5.0, 0.0]),
            )
            .expect("rotate");
        let (rmin, rmax) = sess.bbox_for(rot_h).expect("rot bbox");
        assert!(
            (rmin[0] - 5.0).abs() < 1e-3 && (rmax[0] - 15.0).abs() < 1e-3,
            "{rmin:?}..{rmax:?}"
        );
        assert!(
            (rmin[1] - (-5.0)).abs() < 1e-3 && (rmax[1] - 15.0).abs() < 1e-3,
            "{rmin:?}..{rmax:?}"
        );

        // Lower intermediate solid (the un-cut box) & reject Axis node
        let box_sid = shared
            .design
            .shapes
            .iter()
            .enumerate()
            .find_map(|(i, s)| matches!(s.kind, ShapeKind::Box { .. }).then_some(ShapeId(i)))
            .expect("box shape");
        let h_box_1 = sess
            .lower_intermediate(&shared, box_sid)
            .expect("lower box");
        let h_box_2 = sess
            .lower_intermediate(&shared, box_sid)
            .expect("cached box");
        assert_eq!(h_box_1, h_box_2);
        let m_box = sess.measure_handle(h_box_1, None).expect("measure box");
        assert!((m_box.volume_mm3 - 1000.0).abs() < 1e-2);

        let axis_sid = shared
            .design
            .shapes
            .iter()
            .enumerate()
            .find_map(|(i, s)| matches!(s.kind, ShapeKind::Axis).then_some(ShapeId(i)))
            .expect("axis shape");
        let axis_err = sess
            .lower_intermediate(&shared, axis_sid)
            .expect_err("axis must fail");
        assert!(axis_err.contains("axis"), "{axis_err}");
    }

    #[test]
    fn bolted_assembly_includes_hardware_and_world_mesh() {
        let shared = compile_shared(
            r#"
            struct BoltSite { d: Length }
            fn main() {
                process fdm;
                let base = box(30mm, 30mm, 8mm);
                let top = box(30mm, 30mm, 4mm);
                let hole_b = move(cylinder(3.4mm, 12mm, datum_z()), 15mm, 15mm, -2mm);
                let hole_t = move(cylinder(3.4mm, 8mm, datum_z()), 15mm, 15mm, -2mm);
                let base_p = cut(base, hole_b);
                let top_p = cut(top, hole_t);
                base_p.material = pla;
                top_p.material = pla;
                let m_b = move(cylinder(1mm, 1mm, datum_z()), 15mm, 15mm, 8mm);
                let m_t = move(cylinder(1mm, 1mm, datum_z()), 15mm, 15mm, 0mm);
                let s = BoltSite { d: 3.4mm };
                bolt(provide(base_p.top, s, m_b), provide(top_p.bot, s, m_t), cap_screw(M3, 10));
                emit assembly(base_p, top_p);
            }
            "#,
        );

        let mut sess = LoweredSession::build(&shared).expect("build assembly session");
        assert!(sess.is_assembly);
        let fab = sess.selected_bodies(false, false);
        let all = sess.selected_bodies(true, false);
        assert_eq!(fab.len(), 2);
        assert_eq!(all.len(), 3, "expected 2 parts + 1 fastener: {all:?}");

        let top: BodyEntry = (*fab[1]).clone();
        let hw: BodyEntry = (**all.iter().find(|b| b.is_hardware).expect("fastener")).clone();
        assert_eq!(hw.kind, "fastener");
        assert!(hw.shape_id.is_none());
        assert_eq!(hw.density_kg_m3, Some(STEEL_DENSITY_KG_M3));

        // Hardware face origins succeed cleanly with shape_kind = "hardware", exact = false
        let hw_faces = sess
            .face_origins_for(&shared, &hw.name, hw.shape_id, hw.handle)
            .expect("hw face_origins");
        assert!(!hw_faces.is_empty());
        assert!(hw_faces
            .iter()
            .all(|f| f.shape_kind == "hardware" && !f.exact));

        // PlacedMesh.world_mesh matches Body.world_mesh
        let placed = sess.display_mesh_for(top.handle, 0.1).expect("top placed");
        let py_placed = PyPlacedMesh::from_placed(top.name.clone(), placed);
        let world_from_placed = py_placed.world_mesh().expect("placed.world_mesh");
        let world_from_sess = sess.world_mesh_for(top.handle, 0.1).expect("sess world");
        assert_eq!(
            world_from_placed.num_vertices(),
            world_from_sess.num_vertices()
        );
        assert_eq!(
            world_from_placed.num_triangles(),
            world_from_sess.num_triangles()
        );
        assert!((world_from_placed.bbox_min[2] - 8.0).abs() < 1e-3);
        assert!((world_from_placed.bbox_max[2] - 12.0).abs() < 1e-3);
    }

    #[cfg(not(feature = "extension-module"))]
    #[test]
    fn python_body_faceref_and_pathlike_import_datum() {
        use pyo3::types::PyDict;
        use std::ffi::CString;

        let shared = compile_shared(
            r#"
            struct BoltSite { d: Length }
            fn main() {
                process fdm;
                let base = box(30mm, 30mm, 8mm);
                let top = box(30mm, 30mm, 4mm);
                let hole_b = move(cylinder(3.4mm, 12mm, datum_z()), 15mm, 15mm, -2mm);
                let hole_t = move(cylinder(3.4mm, 8mm, datum_z()), 15mm, 15mm, -2mm);
                let base_p = cut(base, hole_b);
                let top_p = cut(top, hole_t);
                base_p.material = pla;
                top_p.material = pla;
                let m_b = move(cylinder(1mm, 1mm, datum_z()), 15mm, 15mm, 8mm);
                let m_t = move(cylinder(1mm, 1mm, datum_z()), 15mm, 15mm, 0mm);
                let s = BoltSite { d: 3.4mm };
                bolt(provide(base_p.top, s, m_b), provide(top_p.bot, s, m_t), cap_screw(M3, 10));
                emit assembly(base_p, top_p);
            }
            "#,
        );
        let py_design = crate::design::PyDesign::from_datum_call(
            shared.name.clone(),
            shared.design.clone(),
            shared.root,
            shared.source_map.clone(),
            Vec::new(),
            None,
            Default::default(),
        );

        let tmp = std::env::temp_dir().join("datum_py_stage1_pathlike_test.datum");
        std::fs::write(
            &tmp,
            "pub fn cube() -> Solid { return box(10mm, 10mm, 10mm); }\n",
        )
        .expect("write tmp");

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
                .set_item("deg", crate::quantity::unit(1.0, "deg").unwrap())
                .unwrap();
            locals
                .set_item(
                    "import_datum",
                    pyo3::wrap_pyfunction!(crate::datum_mod::import_datum, py).unwrap(),
                )
                .unwrap();
            locals
                .set_item("tmp_path", tmp.to_string_lossy().as_ref())
                .unwrap();

            let script = CString::new(
                r#"
import math
from pathlib import Path

# bodies() and body()
fab = d.bodies()
assert len(fab) == 2
all_bodies = d.bodies(include_hardware=True)
assert len(all_bodies) == 3
hw_bodies = [b for b in all_bodies if b.is_hardware]
assert len(hw_bodies) == 1
assert hw_bodies[0].kind == "fastener"

top = d.body("top_p")
assert top.name == "top_p"
assert top.kind == "part"
assert top.material == "pla"
assert abs(top.bbox_min[2] - 8.0) < 1e-3
assert abs(top.bbox_max[2] - 12.0) < 1e-3

try:
    d.body("does_not_exist")
    raise AssertionError("expected KeyError")
except KeyError as e:
    assert "top_p" in str(e)

# measure(include_hardware=...)
m_fab = d.measure()
m_all = d.measure(include_hardware=True)
assert m_all.volume_mm3 > m_fab.volume_mm3
assert m_all.mass_g is not None and m_fab.mass_g is not None
assert m_all.mass_g > m_fab.mass_g

# mesh / meshes with include_hardware + PlacedMesh.world_mesh
meshes_fab = d.meshes(deflection=0.1)
meshes_all = d.meshes(deflection=0.1, include_hardware=True)
assert len(meshes_fab) == 2 and len(meshes_all) == 3
wm = meshes_fab[1].world_mesh()
assert abs(wm.bbox_min[2] - 8.0) < 1e-3
assert abs(wm.bbox_max[2] - 12.0) < 1e-3

mesh_fab = d.mesh(deflection=0.1)
mesh_all = d.mesh(deflection=0.1, include_hardware=True)
assert mesh_all.num_faces > mesh_fab.num_faces

# Body.moved & Body.rotated & Body.faces & Body.faces_from
shifted = top.moved(10 * mm, 0, 5)
assert abs(shifted.bbox_min[0] - 10.0) < 1e-3
assert abs(shifted.bbox_min[2] - 13.0) < 1e-3
shifted_tup = top.moved((10 * mm, 20 * mm, 0 * mm))
assert abs(shifted_tup.bbox_min[1] - 20.0) < 1e-3

rot_deg = top.rotated((0, 0, 1), 90 * deg, origin=(15 * mm, 15 * mm, 8 * mm))
assert abs(rot_deg.bbox_min[0] - 0.0) < 1e-2
assert abs(rot_deg.bbox_max[0] - 30.0) < 1e-2
rot_rad = top.rotated(axis=(0, 0, 1), angle=math.pi / 2)
assert abs(rot_rad.bbox_min[0] - (-30.0)) < 1e-2

faces = top.faces()
assert len(faces) == 7
cyl_faces = top.faces_from(kind="cylinder")
assert len(cyl_faces) == 1
assert cyl_faces[0].body == "top_p"
assert cyl_faces[0].kind == "cylinder"
assert cyl_faces[0].shape_kind == "cylinder"

# import_datum accepts pathlib.Path
mod = import_datum(Path(tmp_path))
assert "cube" in mod.functions
"#,
            )
            .unwrap();
            py.run(&script, None, Some(&locals)).unwrap();
        });

        let _ = std::fs::remove_file(&tmp);
    }
}
