//! Design construction history DAG (`DesignHistory`) and lazy provenance/geometry
//! nodes (`HistoryNode`).
//!
//! Exposes the normalized IR construction graph (`Design::shapes`) to Python without
//! eagerly lowering intermediate solids: every `HistoryNode` carries its IR metadata,
//! source location (`file:line:column` + excerpt), and extracted parameters, and only
//! invokes the B-rep kernel lazily (releasing the GIL via `py.detach`) when asked for
//! `measure()`, `mesh()`, `faces()`, `volume_delta()`, or `is_noop()`.

use std::collections::{BTreeMap, BTreeSet};
use std::fmt::Write as _;
use std::path::Path;
use std::sync::Arc;

use datum_core::geom::Handle;
use datum_core::ir::{
    AssetFormat, ChannelClearance, Design, Path as IrPath, Profile, ShapeId, ShapeKind,
};
use pyo3::exceptions::{PyIndexError, PyKeyError, PyRuntimeError, PyValueError};
use pyo3::prelude::*;
use pyo3::types::{PyDict, PyList};

use crate::design::{resolve_span, shape_kind_label, PyMeasurements};
use crate::interop::{check_deflection, PyMesh};
use crate::session::{
    lock_session, DesignShared, PyBody, PyFaceRef, SharedSession, DEFAULT_DEFLECTION,
};

// ---------------------------------------------------------------------------
// Parameter extraction
// ---------------------------------------------------------------------------

/// Typed parameter value extracted from a [`ShapeKind`] for Python inspection.
#[derive(Clone, Debug, PartialEq)]
pub(crate) enum ParamVal {
    Float(f64),
    Int(i64),
    Bool(bool),
    Str(String),
    VecF64(Vec<f64>),
}

impl ParamVal {
    fn to_py(&self, py: Python<'_>) -> PyResult<Py<PyAny>> {
        match self {
            Self::Float(v) => Ok(v.into_pyobject(py)?.into_any().unbind()),
            Self::Int(v) => Ok(v.into_pyobject(py)?.into_any().unbind()),
            Self::Bool(v) => Ok(v.into_pyobject(py)?.to_owned().into_any().unbind()),
            Self::Str(s) => Ok(s.into_pyobject(py)?.into_any().unbind()),
            Self::VecF64(vs) => Ok(PyList::new(py, vs)?.into_any().unbind()),
        }
    }
}

/// Canonical lowercase slug naming a [`ShapeKind`] variant.
pub(crate) fn kind_slug(kind: &ShapeKind) -> &'static str {
    match kind {
        ShapeKind::SurfacePatch { .. } => "surface_patch",
        ShapeKind::Axis => "axis",
        ShapeKind::Cylinder { .. } => "cylinder",
        ShapeKind::Cone { .. } => "cone",
        ShapeKind::TrimSurface { .. } => "trim_surface",
        ShapeKind::Box { .. } => "box",
        ShapeKind::Revolve { .. } | ShapeKind::RevolveProfile { .. } => "revolve",
        ShapeKind::Sphere { .. } => "sphere",
        ShapeKind::BoreHole { .. } => "bore_hole",
        ShapeKind::Fillet { .. } | ShapeKind::FilletIn { .. } | ShapeKind::FilletEdges { .. } => {
            "fillet"
        }
        ShapeKind::Chamfer { .. }
        | ShapeKind::ChamferIn { .. }
        | ShapeKind::ChamferEdges { .. } => "chamfer",
        ShapeKind::Translate { .. } => "translate",
        ShapeKind::Rotate { .. } => "rotate",
        ShapeKind::Mirror { .. } => "mirror",
        ShapeKind::Extrude { .. } => "extrude",
        ShapeKind::Shell { .. } => "shell",
        ShapeKind::Sweep { .. } | ShapeKind::SweepSections { .. } => "sweep",
        ShapeKind::Loft { .. } | ShapeKind::PlacedLoft { .. } => "loft",
        ShapeKind::Stitch => "stitch",
        ShapeKind::Thicken { .. } => "thicken",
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
        ShapeKind::ImportedSolid { .. } | ShapeKind::ImportedAssembly { .. } => "import",
        ShapeKind::PocketToFit { .. } => "pocket_to_fit",
        ShapeKind::InsertionBevel { .. } => "insertion_bevel",
        ShapeKind::InsertionChannel { .. } => "insertion_channel",
        ShapeKind::SweptVolume { .. } => "swept_volume",
        ShapeKind::Opaque => "opaque",
    }
}

/// Convert a float count that is effectively an integer into `ParamVal::Int`,
/// falling back to `ParamVal::Float` otherwise.
fn count_param(v: f64) -> ParamVal {
    if v.is_finite() {
        let rounded = v.round();
        if (v - rounded).abs() <= 1e-9 && rounded >= i64::MIN as f64 && rounded <= i64::MAX as f64 {
            return ParamVal::Int(rounded as i64);
        }
    }
    ParamVal::Float(v)
}

/// Extract concise key numeric/named parameters directly from a [`ShapeKind`].
/// Lengths are reported in mm, angles in degrees.
pub(crate) fn extract_params(kind: &ShapeKind) -> BTreeMap<String, ParamVal> {
    let mut out = BTreeMap::new();
    match kind {
        ShapeKind::Box { dx, dy, dz } => {
            out.insert("width_mm".to_string(), ParamVal::Float(dx.value));
            out.insert("depth_mm".to_string(), ParamVal::Float(dy.value));
            out.insert("height_mm".to_string(), ParamVal::Float(dz.value));
        }
        ShapeKind::Cylinder { diameter, height } => {
            out.insert("diameter_mm".to_string(), ParamVal::Float(diameter.value));
            out.insert(
                "radius_mm".to_string(),
                ParamVal::Float(diameter.value * 0.5),
            );
            out.insert("height_mm".to_string(), ParamVal::Float(height.value));
        }
        ShapeKind::Cone {
            base_diameter,
            top_diameter,
            height,
        } => {
            out.insert(
                "base_diameter_mm".to_string(),
                ParamVal::Float(base_diameter.value),
            );
            out.insert(
                "top_diameter_mm".to_string(),
                ParamVal::Float(top_diameter.value),
            );
            out.insert("height_mm".to_string(), ParamVal::Float(height.value));
        }
        ShapeKind::Sphere { diameter } => {
            out.insert("diameter_mm".to_string(), ParamVal::Float(diameter.value));
            out.insert(
                "radius_mm".to_string(),
                ParamVal::Float(diameter.value * 0.5),
            );
        }
        ShapeKind::Revolve {
            width,
            height,
            angle,
        } => {
            out.insert("width_mm".to_string(), ParamVal::Float(width.value));
            out.insert("height_mm".to_string(), ParamVal::Float(height.value));
            out.insert(
                "angle_deg".to_string(),
                ParamVal::Float(angle.value.to_degrees()),
            );
        }
        ShapeKind::RevolveProfile {
            profile,
            angle,
            axis_offset,
        } => {
            out.insert("profile_id".to_string(), ParamVal::Int(profile.0 as i64));
            out.insert(
                "angle_deg".to_string(),
                ParamVal::Float(angle.value.to_degrees()),
            );
            out.insert(
                "axis_offset_mm".to_string(),
                ParamVal::Float(axis_offset.value),
            );
        }
        ShapeKind::BoreHole { bore } => {
            out.insert("diameter_mm".to_string(), ParamVal::Float(bore.value));
        }
        ShapeKind::Fillet { radius } => {
            out.insert("radius_mm".to_string(), ParamVal::Float(radius.value));
        }
        ShapeKind::FilletIn { radius } => {
            out.insert("radius_mm".to_string(), ParamVal::Float(radius.value));
            out.insert("selective".to_string(), ParamVal::Bool(true));
        }
        ShapeKind::FilletEdges { edges, radius } => {
            out.insert("radius_mm".to_string(), ParamVal::Float(radius.value));
            out.insert("tag".to_string(), ParamVal::Str(edges.tag.clone()));
        }
        ShapeKind::Chamfer { distance } => {
            out.insert("distance_mm".to_string(), ParamVal::Float(distance.value));
        }
        ShapeKind::ChamferIn { distance } => {
            out.insert("distance_mm".to_string(), ParamVal::Float(distance.value));
            out.insert("selective".to_string(), ParamVal::Bool(true));
        }
        ShapeKind::ChamferEdges { edges, distance } => {
            out.insert("distance_mm".to_string(), ParamVal::Float(distance.value));
            out.insert("tag".to_string(), ParamVal::Str(edges.tag.clone()));
        }
        ShapeKind::Translate { dx, dy, dz } => {
            out.insert("dx_mm".to_string(), ParamVal::Float(dx.value));
            out.insert("dy_mm".to_string(), ParamVal::Float(dy.value));
            out.insert("dz_mm".to_string(), ParamVal::Float(dz.value));
        }
        ShapeKind::Rotate { ax, ay, az, angle } => {
            out.insert(
                "axis".to_string(),
                ParamVal::VecF64(vec![ax.value, ay.value, az.value]),
            );
            out.insert(
                "angle_deg".to_string(),
                ParamVal::Float(angle.value.to_degrees()),
            );
        }
        ShapeKind::Mirror { nx, ny, nz } => {
            out.insert(
                "normal".to_string(),
                ParamVal::VecF64(vec![nx.value, ny.value, nz.value]),
            );
        }
        ShapeKind::Extrude { profile, height } => {
            out.insert("profile_id".to_string(), ParamVal::Int(profile.0 as i64));
            out.insert("height_mm".to_string(), ParamVal::Float(height.value));
        }
        ShapeKind::Shell { open, thickness } => {
            out.insert("thickness_mm".to_string(), ParamVal::Float(thickness.value));
            out.insert("open_faces".to_string(), ParamVal::Int(open.len() as i64));
        }
        ShapeKind::Sweep { profile, path } => {
            out.insert("profile_id".to_string(), ParamVal::Int(profile.0 as i64));
            out.insert("path_id".to_string(), ParamVal::Int(path.0 as i64));
        }
        ShapeKind::SweepSections { profiles, path } => {
            out.insert(
                "section_count".to_string(),
                ParamVal::Int(profiles.len() as i64),
            );
            out.insert("path_id".to_string(), ParamVal::Int(path.0 as i64));
        }
        ShapeKind::Loft { profiles, height } => {
            out.insert(
                "section_count".to_string(),
                ParamVal::Int(profiles.len() as i64),
            );
            out.insert("height_mm".to_string(), ParamVal::Float(height.value));
        }
        ShapeKind::PlacedLoft { sections } => {
            out.insert(
                "section_count".to_string(),
                ParamVal::Int(sections.len() as i64),
            );
        }
        ShapeKind::Gear {
            module,
            teeth: count,
            pressure_angle,
            width: length,
            helix_angle: angle,
            backlash,
        }
        | ShapeKind::RingGear {
            module,
            teeth: count,
            pressure_angle,
            width: length,
            helix_angle: angle,
            backlash,
            ..
        }
        | ShapeKind::Worm {
            module,
            starts: count,
            pressure_angle,
            length,
            lead_angle: angle,
            backlash,
        } => {
            let [counted, long, turned] = match kind {
                ShapeKind::Worm { .. } => ["starts", "length_mm", "lead_angle_deg"],
                _ => ["teeth", "width_mm", "helix_angle_deg"],
            };
            let mut number = |name: &str, v: f64| out.insert(name.to_string(), ParamVal::Float(v));
            number("module_mm", module.value);
            number(long, length.value);
            number("pressure_angle_deg", pressure_angle.value.to_degrees());
            number(turned, angle.value.to_degrees());
            if let Some(backlash) = backlash {
                number("backlash_mm", backlash.value);
            }
            if let ShapeKind::RingGear { outer_diameter, .. } = kind {
                number("outer_diameter_mm", outer_diameter.value);
            }
            out.insert(counted.to_string(), count_param(count.value));
        }
        ShapeKind::BevelGear {
            module,
            teeth,
            pressure_angle,
            width,
            cone_angle,
            backlash,
        } => {
            let mut number = |name: &str, v: f64| out.insert(name.to_string(), ParamVal::Float(v));
            number("module_mm", module.value);
            number("width_mm", width.value);
            number("pressure_angle_deg", pressure_angle.value.to_degrees());
            number("cone_angle_deg", cone_angle.value.to_degrees());
            if let Some(backlash) = backlash {
                number("backlash_mm", backlash.value);
            }
            out.insert("teeth".to_string(), count_param(teeth.value));
        }
        ShapeKind::LinearPattern { count, spacing } => {
            out.insert("count".to_string(), count_param(count.value));
            out.insert("spacing_mm".to_string(), ParamVal::Float(spacing.value));
        }
        ShapeKind::CircularPattern { count, radius } => {
            out.insert("count".to_string(), count_param(count.value));
            out.insert("radius_mm".to_string(), ParamVal::Float(radius.value));
        }
        ShapeKind::Thicken { distance } => {
            out.insert("distance_mm".to_string(), ParamVal::Float(distance.value));
        }
        ShapeKind::SurfacePatch { net } => {
            out.insert("rows".to_string(), ParamVal::Int(net.len() as i64));
            out.insert(
                "cols".to_string(),
                ParamVal::Int(net.first().map_or(0, Vec::len) as i64),
            );
        }
        ShapeKind::TrimSurface { bounds } => {
            out.insert(
                "bounds".to_string(),
                ParamVal::VecF64(bounds.iter().map(|q| q.value).collect()),
            );
        }
        ShapeKind::ImportedSolid { asset } => {
            out.insert("asset_id".to_string(), ParamVal::Int(asset.0 as i64));
            out.insert("is_assembly".to_string(), ParamVal::Bool(false));
        }
        ShapeKind::ImportedAssembly { asset } => {
            out.insert("asset_id".to_string(), ParamVal::Int(asset.0 as i64));
            out.insert("is_assembly".to_string(), ParamVal::Bool(true));
        }
        ShapeKind::PocketToFit { mate, fit } => {
            out.insert("mate".to_string(), ParamVal::Str(mate.tag().to_string()));
            out.insert("fit".to_string(), ParamVal::Str(fit.as_str().to_string()));
        }
        ShapeKind::InsertionBevel {
            mouth,
            mate,
            clearance,
            lead_in,
            fit,
        } => {
            out.insert("mouth_tag".to_string(), ParamVal::Str(mouth.tag.clone()));
            out.insert("mate".to_string(), ParamVal::Str(mate.tag().to_string()));
            out.insert("clearance_mm".to_string(), ParamVal::Float(clearance.value));
            out.insert("lead_in_mm".to_string(), ParamVal::Float(lead_in.value));
            out.insert("fit".to_string(), ParamVal::Str(fit.as_str().to_string()));
        }
        ShapeKind::InsertionChannel {
            entry,
            clearance,
            mate,
            depth,
            through,
        } => {
            out.insert("entry_tag".to_string(), ParamVal::Str(entry.tag.clone()));
            out.insert("mate".to_string(), ParamVal::Str(mate.tag().to_string()));
            out.insert("depth_mm".to_string(), ParamVal::Float(depth.value));
            out.insert("through".to_string(), ParamVal::Bool(*through));
            match clearance {
                ChannelClearance::Length(q) => {
                    out.insert("clearance_mm".to_string(), ParamVal::Float(q.value));
                }
                ChannelClearance::Fit(f) => {
                    out.insert("fit".to_string(), ParamVal::Str(f.as_str().to_string()));
                }
            }
        }
        ShapeKind::SweptVolume {
            direction,
            travel,
            clearance,
        } => {
            out.insert(
                "direction".to_string(),
                ParamVal::VecF64(direction.iter().map(|q| q.value).collect()),
            );
            out.insert("travel_mm".to_string(), ParamVal::Float(travel.value));
            if let Some(c) = clearance {
                out.insert("clearance_mm".to_string(), ParamVal::Float(c.value));
            }
        }
        ShapeKind::Axis
        | ShapeKind::Union
        | ShapeKind::Cut
        | ShapeKind::CutOpt
        | ShapeKind::Intersect
        | ShapeKind::Fuse
        | ShapeKind::Stitch
        | ShapeKind::Opaque => {}
    }
    out
}

fn enrich_profile_params(out: &mut BTreeMap<String, ParamVal>, profile: &Profile) {
    match profile {
        Profile::Rect { w, h } => {
            out.insert(
                "profile_kind".to_string(),
                ParamVal::Str("rect".to_string()),
            );
            out.insert("profile_width_mm".to_string(), ParamVal::Float(w.value));
            out.insert("profile_height_mm".to_string(), ParamVal::Float(h.value));
        }
        Profile::Circle { d } => {
            out.insert(
                "profile_kind".to_string(),
                ParamVal::Str("circle".to_string()),
            );
            out.insert("profile_diameter_mm".to_string(), ParamVal::Float(d.value));
        }
        Profile::Ellipse { w, h } => {
            out.insert(
                "profile_kind".to_string(),
                ParamVal::Str("ellipse".to_string()),
            );
            out.insert("profile_width_mm".to_string(), ParamVal::Float(w.value));
            out.insert("profile_height_mm".to_string(), ParamVal::Float(h.value));
        }
        Profile::Spline { points } => {
            out.insert(
                "profile_kind".to_string(),
                ParamVal::Str("spline".to_string()),
            );
            out.insert(
                "profile_points".to_string(),
                ParamVal::Int(points.len() as i64),
            );
        }
        Profile::Regular { n, across_flats } => {
            out.insert(
                "profile_kind".to_string(),
                ParamVal::Str("regular".to_string()),
            );
            out.insert("profile_sides".to_string(), count_param(n.value));
            out.insert(
                "profile_across_flats_mm".to_string(),
                ParamVal::Float(across_flats.value),
            );
        }
        Profile::RoundedRect { w, h, r } => {
            out.insert(
                "profile_kind".to_string(),
                ParamVal::Str("rounded_rect".to_string()),
            );
            out.insert("profile_width_mm".to_string(), ParamVal::Float(w.value));
            out.insert("profile_height_mm".to_string(), ParamVal::Float(h.value));
            out.insert("profile_radius_mm".to_string(), ParamVal::Float(r.value));
        }
        Profile::Polygon { points } => {
            out.insert(
                "profile_kind".to_string(),
                ParamVal::Str("polygon".to_string()),
            );
            out.insert(
                "profile_points".to_string(),
                ParamVal::Int(points.len() as i64),
            );
        }
        Profile::Offset { distance, .. } => {
            out.insert(
                "profile_kind".to_string(),
                ParamVal::Str("offset".to_string()),
            );
            out.insert(
                "profile_offset_mm".to_string(),
                ParamVal::Float(distance.value),
            );
        }
        Profile::Fillet { .. } => {
            out.insert(
                "profile_kind".to_string(),
                ParamVal::Str("fillet".to_string()),
            );
        }
        Profile::Outline { vertices } => {
            out.insert(
                "profile_kind".to_string(),
                ParamVal::Str("outline".to_string()),
            );
            out.insert(
                "profile_vertices".to_string(),
                ParamVal::Int(vertices.len() as i64),
            );
        }
        Profile::Text(_) => {
            out.insert(
                "profile_kind".to_string(),
                ParamVal::Str("text".to_string()),
            );
        }
    }
}

fn enrich_path_params(out: &mut BTreeMap<String, ParamVal>, path: &IrPath) {
    match path {
        IrPath::Arc { radius, angle } => {
            out.insert("path_kind".to_string(), ParamVal::Str("arc".to_string()));
            out.insert("path_radius_mm".to_string(), ParamVal::Float(radius.value));
            out.insert(
                "path_angle_deg".to_string(),
                ParamVal::Float(angle.value.to_degrees()),
            );
        }
        IrPath::Helix {
            radius,
            pitch,
            turns,
        } => {
            out.insert("path_kind".to_string(), ParamVal::Str("helix".to_string()));
            out.insert("path_radius_mm".to_string(), ParamVal::Float(radius.value));
            out.insert("path_pitch_mm".to_string(), ParamVal::Float(pitch.value));
            out.insert("path_turns".to_string(), ParamVal::Float(turns.value));
        }
        IrPath::Points { points, closed, .. } => {
            out.insert("path_kind".to_string(), ParamVal::Str("points".to_string()));
            out.insert(
                "path_points".to_string(),
                ParamVal::Int(points.len() as i64),
            );
            out.insert("path_closed".to_string(), ParamVal::Bool(*closed));
        }
        IrPath::Segments { segments, .. } => {
            out.insert(
                "path_kind".to_string(),
                ParamVal::Str("segments".to_string()),
            );
            out.insert(
                "path_segments".to_string(),
                ParamVal::Int(segments.len() as i64),
            );
        }
        IrPath::Sub { from, to, .. } => {
            out.insert("path_kind".to_string(), ParamVal::Str("sub".to_string()));
            out.insert("path_from_mm".to_string(), ParamVal::Float(from.value));
            out.insert("path_to_mm".to_string(), ParamVal::Float(to.value));
        }
    }
}

/// Extract parameters from `kind` and enrich with concise summary fields from `design`'s
/// profile, path, and imported-asset arenas (without dumping large vertex tables).
fn extract_params_with_design(kind: &ShapeKind, design: &Design) -> BTreeMap<String, ParamVal> {
    let mut out = extract_params(kind);
    match kind {
        ShapeKind::Extrude { profile, .. } | ShapeKind::RevolveProfile { profile, .. } => {
            if let Some(p) = design.profiles.get(profile.0) {
                enrich_profile_params(&mut out, p);
            }
        }
        ShapeKind::Sweep { profile, path } => {
            if let Some(p) = design.profiles.get(profile.0) {
                enrich_profile_params(&mut out, p);
            }
            if let Some(pa) = design.paths.get(path.0) {
                enrich_path_params(&mut out, pa);
            }
        }
        ShapeKind::SweepSections { path, .. } => {
            if let Some(pa) = design.paths.get(path.0) {
                enrich_path_params(&mut out, pa);
            }
        }
        ShapeKind::ImportedSolid { asset } | ShapeKind::ImportedAssembly { asset } => {
            if let Some(a) = design.imported_assets.get(asset.0) {
                out.insert("path".to_string(), ParamVal::Str(a.path.clone()));
                let fmt = match a.format {
                    AssetFormat::Step => "step",
                    AssetFormat::Stl => "stl",
                };
                out.insert("format".to_string(), ParamVal::Str(fmt.to_string()));
            }
        }
        _ => {}
    }
    out
}

/// Whether `kind` represents a volume-modifying or combining operation whose primary
/// target solid is `inputs[0]` (so `volume_delta()` is meaningful and `is_noop()` does
/// not falsely flag volume-preserving rigid transforms or leaf primitives).
pub(crate) fn is_volume_modifying_kind(kind: &ShapeKind) -> bool {
    matches!(
        kind,
        ShapeKind::Cut
            | ShapeKind::CutOpt
            | ShapeKind::Fuse
            | ShapeKind::Intersect
            | ShapeKind::Union
            | ShapeKind::BoreHole { .. }
            | ShapeKind::Fillet { .. }
            | ShapeKind::FilletIn { .. }
            | ShapeKind::FilletEdges { .. }
            | ShapeKind::Chamfer { .. }
            | ShapeKind::ChamferIn { .. }
            | ShapeKind::ChamferEdges { .. }
            | ShapeKind::Shell { .. }
            | ShapeKind::LinearPattern { .. }
            | ShapeKind::CircularPattern { .. }
            | ShapeKind::PocketToFit { .. }
            | ShapeKind::InsertionBevel { .. }
            | ShapeKind::InsertionChannel { .. }
    )
}

fn is_non_solid_kind(kind: &ShapeKind) -> bool {
    matches!(
        kind,
        ShapeKind::Axis | ShapeKind::SurfacePatch { .. } | ShapeKind::TrimSurface { .. }
    )
}

fn is_boolean_slug(slug: &str) -> bool {
    matches!(
        slug,
        "cut"
            | "cut_opt"
            | "fuse"
            | "intersect"
            | "bore_hole"
            | "pocket_to_fit"
            | "insertion_channel"
    )
}

fn is_cut_slug(slug: &str) -> bool {
    matches!(
        slug,
        "cut" | "cut_opt" | "bore_hole" | "pocket_to_fit" | "insertion_channel"
    )
}

fn file_matches(actual: Option<&str>, wanted: &str) -> bool {
    let Some(actual) = actual else {
        return false;
    };
    if actual == wanted {
        return true;
    }
    let norm_actual = actual.replace('\\', "/");
    let norm_wanted = wanted.replace('\\', "/");
    norm_actual.ends_with(&norm_wanted) || norm_actual.contains(&norm_wanted)
}

fn short_file_label(file: &str) -> &str {
    Path::new(file)
        .file_name()
        .and_then(|n| n.to_str())
        .filter(|s| !s.is_empty())
        .unwrap_or(file)
}

// ---------------------------------------------------------------------------
// Body ownership metadata snapshot
// ---------------------------------------------------------------------------

#[derive(Clone, Default)]
struct BodyContext {
    name: Option<String>,
    shape_id: Option<ShapeId>,
    handle: Option<Handle>,
    density_kg_m3: Option<f64>,
}

// ---------------------------------------------------------------------------
// `HistoryNode`
// ---------------------------------------------------------------------------

/// One node in a design's normalized IR construction graph, with lazy geometry
/// lowering and face-provenance queries.
#[pyclass(name = "HistoryNode", module = "datum._native", from_py_object)]
#[derive(Clone)]
pub struct PyHistoryNode {
    pub(crate) shared: Arc<DesignShared>,
    pub(crate) session: SharedSession,
    pub(crate) shape_id: ShapeId,
    pub(crate) kind: String,
    pub(crate) kind_detail: String,
    pub(crate) params: BTreeMap<String, ParamVal>,
    pub(crate) input_ids: Vec<usize>,
    pub(crate) file: Option<String>,
    pub(crate) line: Option<usize>,
    pub(crate) column: Option<usize>,
    pub(crate) source_line: Option<String>,
    pub(crate) body_name: Option<String>,
    pub(crate) body_shape_id: Option<ShapeId>,
    pub(crate) body_handle: Option<Handle>,
    pub(crate) density_kg_m3: Option<f64>,
}

impl PyHistoryNode {
    fn from_shape(
        shared: &Arc<DesignShared>,
        session: &SharedSession,
        shape_id: ShapeId,
        ctx: BodyContext,
    ) -> Option<Self> {
        let shape = shared.design.shapes.get(shape_id.0)?;
        let kind = kind_slug(&shape.kind).to_string();
        let kind_detail = shape_kind_label(&shape.kind);
        let params = extract_params_with_design(&shape.kind, &shared.design);
        let input_ids = shape.inputs.iter().map(|s| s.0).collect();

        let (raw_file, raw_line, raw_col, raw_src) = resolve_span(&shared.source_map, shape.span);
        let file = (!raw_file.is_empty()).then_some(raw_file);
        let line = (raw_line > 0).then_some(raw_line);
        let column = (raw_col > 0).then_some(raw_col);
        let source_line = (!raw_src.is_empty()).then_some(raw_src);

        Some(Self {
            shared: Arc::clone(shared),
            session: Arc::clone(session),
            shape_id,
            kind,
            kind_detail,
            params,
            input_ids,
            file,
            line,
            column,
            source_line,
            body_name: ctx.name,
            body_shape_id: ctx.shape_id,
            body_handle: ctx.handle,
            density_kg_m3: ctx.density_kg_m3,
        })
    }

    fn body_context(&self) -> BodyContext {
        BodyContext {
            name: self.body_name.clone(),
            shape_id: self.body_shape_id,
            handle: self.body_handle,
            density_kg_m3: self.density_kg_m3,
        }
    }

    fn matches_kind(&self, wanted: &str) -> bool {
        self.kind.eq_ignore_ascii_case(wanted) || self.kind_detail.eq_ignore_ascii_case(wanted)
    }

    pub(crate) fn compute_volume_delta(&self) -> Result<Option<f64>, String> {
        let Some(shape) = self.shared.design.shapes.get(self.shape_id.0) else {
            return Ok(None);
        };
        if !is_volume_modifying_kind(&shape.kind) {
            return Ok(None);
        }
        let Some(&first_id) = self.input_ids.first() else {
            return Ok(None);
        };
        let first_sid = ShapeId(first_id);
        let Some(first_shape) = self.shared.design.shapes.get(first_sid.0) else {
            return Ok(None);
        };
        if is_non_solid_kind(&first_shape.kind) {
            return Ok(None);
        }

        let mut sess = lock_session(&self.session)?;
        let before_h = sess.lower_intermediate(&self.shared, first_sid)?;
        let after_h = sess.lower_intermediate(&self.shared, self.shape_id)?;
        let vol_before = sess.measure_handle(before_h, None)?.volume_mm3;
        let vol_after = sess.measure_handle(after_h, None)?.volume_mm3;
        Ok(Some(vol_after - vol_before))
    }
}

#[pymethods]
impl PyHistoryNode {
    #[getter]
    pub fn id(&self) -> usize {
        self.shape_id.0
    }

    #[getter]
    pub fn kind(&self) -> &str {
        &self.kind
    }

    #[getter]
    pub fn detail(&self) -> &str {
        &self.kind_detail
    }

    #[getter]
    pub fn params(&self, py: Python<'_>) -> PyResult<Py<PyDict>> {
        let dict = PyDict::new(py);
        for (k, v) in &self.params {
            dict.set_item(k, v.to_py(py)?)?;
        }
        Ok(dict.unbind())
    }

    #[getter]
    pub fn input_ids(&self) -> Vec<usize> {
        self.input_ids.clone()
    }

    /// Lazily construct child [`HistoryNode`]s for this node's direct inputs.
    #[getter]
    pub fn inputs(&self) -> Vec<PyHistoryNode> {
        let ctx = self.body_context();
        self.input_ids
            .iter()
            .filter_map(|&cid| {
                PyHistoryNode::from_shape(&self.shared, &self.session, ShapeId(cid), ctx.clone())
            })
            .collect()
    }

    #[getter]
    pub fn file(&self) -> Option<String> {
        self.file.clone()
    }

    #[getter]
    pub fn line(&self) -> Option<usize> {
        self.line
    }

    #[getter]
    pub fn column(&self) -> Option<usize> {
        self.column
    }

    #[getter]
    pub fn source_line(&self) -> Option<String> {
        self.source_line.clone()
    }

    #[getter]
    pub fn body(&self) -> Option<String> {
        self.body_name.clone()
    }

    /// Lazily lower this node in its own modeling frame and measure its volume,
    /// surface area, centroid, tight bounding box, and mass (if density is known).
    pub fn measure(&self, py: Python<'_>) -> PyResult<PyMeasurements> {
        let shared = Arc::clone(&self.shared);
        let session = Arc::clone(&self.session);
        let sid = self.shape_id;
        let density = self.density_kg_m3;
        py.detach(move || {
            let mut sess = lock_session(&session)?;
            let h = sess.lower_intermediate(&shared, sid)?;
            sess.measure_handle(h, density)
        })
        .map_err(PyRuntimeError::new_err)
    }

    /// Lazily lower this node in its own modeling frame and tessellate it at `deflection` (mm).
    #[pyo3(signature = (deflection=DEFAULT_DEFLECTION))]
    pub fn mesh(&self, py: Python<'_>, deflection: f64) -> PyResult<PyMesh> {
        check_deflection(deflection)?;
        let shared = Arc::clone(&self.shared);
        let session = Arc::clone(&self.session);
        let sid = self.shape_id;
        py.detach(move || {
            let mut sess = lock_session(&session)?;
            let h = sess.lower_intermediate(&shared, sid)?;
            sess.world_mesh_for(h, deflection)
        })
        .map_err(PyRuntimeError::new_err)
    }

    /// Return all surviving faces on the owning body (or across all design bodies if not
    /// uniquely scoped to one body) whose face-origin provenance contains this node.
    pub fn faces(&self, py: Python<'_>) -> PyResult<Vec<PyFaceRef>> {
        let shared = Arc::clone(&self.shared);
        let session = Arc::clone(&self.session);
        let target_id = self.shape_id.0;
        let scoped_target = self.body_handle.map(|h| {
            (
                self.body_name.clone().unwrap_or_default(),
                self.body_shape_id,
                h,
            )
        });

        py.detach(move || {
            let mut sess = lock_session(&session)?;
            let targets: Vec<(String, Option<ShapeId>, Handle)> = match scoped_target {
                Some(t) => vec![t],
                None => sess
                    .bodies
                    .iter()
                    .filter(|b| b.shape_id.is_some())
                    .map(|b| (b.name.clone(), b.shape_id, b.handle))
                    .collect(),
            };

            let mut matched = Vec::new();
            for (bname, bsid, bh) in targets {
                let refs = sess.face_refs_for(&shared, &session, &bname, bsid, bh)?;
                for face in refs {
                    let hit = face.origin.shape_id == target_id
                        || face
                            .origin
                            .path
                            .iter()
                            .any(|step| step.shape_id == target_id);
                    if hit {
                        matched.push(face);
                    }
                }
            }
            Ok::<Vec<PyFaceRef>, String>(matched)
        })
        .map_err(PyRuntimeError::new_err)
    }

    /// Compute `volume(after) - volume(before)` in mm³ for boolean/modifier nodes with a
    /// primary solid target (`input_ids[0]`). Returns `None` for leaf primitives and
    /// volume-preserving rigid transforms.
    pub fn volume_delta(&self, py: Python<'_>) -> PyResult<Option<f64>> {
        let node = self.clone();
        py.detach(move || node.compute_volume_delta())
            .map_err(PyRuntimeError::new_err)
    }

    /// Return `True` when `volume_delta()` is `Some(d)` with `|d| <= tol_mm3` (mm³),
    /// catching silent no-op booleans or modifiers.
    #[pyo3(signature = (tol_mm3=1e-4))]
    pub fn is_noop(&self, py: Python<'_>, tol_mm3: f64) -> PyResult<bool> {
        if !tol_mm3.is_finite() || tol_mm3 < 0.0 {
            return Err(PyValueError::new_err(format!(
                "tol_mm3 must be finite and non-negative, got {tol_mm3}"
            )));
        }
        Ok(self.volume_delta(py)?.is_some_and(|d| d.abs() <= tol_mm3))
    }

    /// Exact minimum distance between this intermediate solid (lazily lowered in its
    /// modeling frame) and `other` (`Body`, `Design`, `HistoryNode`, `FaceRef`, sequence
    /// of `FaceRef`, or 3D point in mm).
    pub fn distance(
        &self,
        py: Python<'_>,
        other: &Bound<'_, PyAny>,
    ) -> PyResult<crate::queries::PyDistanceResult> {
        let a = crate::queries::QueryTarget::from_history_node(self);
        let b = crate::queries::extract_target(other, "distance target")?;
        crate::queries::distance_targets(py, a, b)
    }

    /// Exact boolean overlap volume between this intermediate solid (lazily lowered in
    /// its modeling frame) and `other` (`Body`, `Design`, or `HistoryNode`).
    pub fn overlap_volume(
        &self,
        py: Python<'_>,
        other: &Bound<'_, PyAny>,
    ) -> PyResult<crate::queries::PyOverlapResult> {
        let a = crate::queries::QueryTarget::from_history_node(self);
        let b = crate::queries::extract_target(other, "overlap_volume target")?;
        crate::queries::overlap_volume_targets(py, a, b)
    }

    /// Cast one or many rays against this intermediate solid (lazily lowered in its
    /// modeling frame).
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
        let target = crate::queries::QueryTarget::from_history_node(self);
        crate::queries::raycast_target(
            py,
            target,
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

    fn __repr__(&self) -> String {
        match (self.file.as_deref(), self.line) {
            (Some(f), Some(l)) => {
                format!(
                    "HistoryNode(#{} {} at {}:{})",
                    self.shape_id.0,
                    self.kind,
                    short_file_label(f),
                    l
                )
            }
            (Some(f), None) => {
                format!(
                    "HistoryNode(#{} {} at {})",
                    self.shape_id.0,
                    self.kind,
                    short_file_label(f)
                )
            }
            _ => format!("HistoryNode(#{} {})", self.shape_id.0, self.kind),
        }
    }
}

// ---------------------------------------------------------------------------
// `DesignHistory`
// ---------------------------------------------------------------------------

/// Topologically ordered, deduplicated construction history DAG for a [`Design`] or [`Body`].
#[pyclass(name = "DesignHistory", module = "datum._native", from_py_object)]
#[derive(Clone)]
pub struct PyDesignHistory {
    pub(crate) nodes: Vec<PyHistoryNode>,
    pub(crate) root_ids: Vec<usize>,
}

/// Post-order DFS traversal collecting reachable `ShapeId`s (children before parents,
/// deduplicated via `visited`).
fn walk_postorder(
    design: &Design,
    sid: ShapeId,
    visited: &mut BTreeSet<ShapeId>,
    order: &mut Vec<ShapeId>,
) {
    if !visited.insert(sid) {
        return;
    }
    let Some(shape) = design.shapes.get(sid.0) else {
        return;
    };
    for &inp in &shape.inputs {
        walk_postorder(design, inp, visited, order);
    }
    order.push(sid);
}

/// Compute topological DAG roots: nodes in `nodes` that are not referenced as an input by
/// any other node in `nodes`, preserving order.
fn compute_root_ids(nodes: &[PyHistoryNode]) -> Vec<usize> {
    let mut consumed = BTreeSet::new();
    for n in nodes {
        for &cid in &n.input_ids {
            consumed.insert(cid);
        }
    }
    nodes
        .iter()
        .filter(|n| !consumed.contains(&n.shape_id.0))
        .map(|n| n.shape_id.0)
        .collect()
}

impl PyDesignHistory {
    /// Walk reachable IR shapes from `shared.root` and every body `shape_id` in `session`,
    /// tagging each node with its owning body metadata when uniquely owned by one body.
    pub(crate) fn for_design(shared: Arc<DesignShared>, session: SharedSession) -> Self {
        let body_snapshots: Vec<(String, ShapeId, Handle, Option<f64>)> =
            match lock_session(&session) {
                Ok(sess) => sess
                    .bodies
                    .iter()
                    .filter_map(|b| {
                        b.shape_id
                            .map(|sid| (b.name.clone(), sid, b.handle, b.density_kg_m3))
                    })
                    .collect(),
                Err(_) => Vec::new(),
            };

        // Determine unique body ownership per ShapeId.
        // Entry `Some(idx)` => uniquely owned by `body_snapshots[idx]`; `None` => shared.
        let mut owner: BTreeMap<ShapeId, Option<usize>> = BTreeMap::new();
        for (idx, (_, bsid, _, _)) in body_snapshots.iter().enumerate() {
            let mut visited = BTreeSet::new();
            let mut reachable = Vec::new();
            walk_postorder(&shared.design, *bsid, &mut visited, &mut reachable);
            for sid in reachable {
                owner
                    .entry(sid)
                    .and_modify(|slot| {
                        if *slot != Some(idx) {
                            *slot = None;
                        }
                    })
                    .or_insert(Some(idx));
            }
        }

        // Collect all reachable nodes across every body root and `shared.root`.
        let mut visited = BTreeSet::new();
        let mut order = Vec::new();
        for (_, bsid, _, _) in &body_snapshots {
            walk_postorder(&shared.design, *bsid, &mut visited, &mut order);
        }
        walk_postorder(&shared.design, shared.root, &mut visited, &mut order);

        let mut nodes = Vec::with_capacity(order.len());
        for sid in order {
            let ctx = match owner.get(&sid).copied().flatten() {
                Some(idx) => {
                    let (ref name, bsid, handle, density) = body_snapshots[idx];
                    BodyContext {
                        name: Some(name.clone()),
                        shape_id: Some(bsid),
                        handle: Some(handle),
                        density_kg_m3: density,
                    }
                }
                None => BodyContext::default(),
            };
            if let Some(node) = PyHistoryNode::from_shape(&shared, &session, sid, ctx) {
                nodes.push(node);
            }
        }

        let root_ids = compute_root_ids(&nodes);
        Self { nodes, root_ids }
    }

    /// Walk reachable IR shapes for a single [`PyBody`], tagging every node with that body.
    pub(crate) fn for_body(body: &PyBody) -> Self {
        let Some(root_sid) = body.shape_id else {
            return Self {
                nodes: Vec::new(),
                root_ids: Vec::new(),
            };
        };

        let mut visited = BTreeSet::new();
        let mut order = Vec::new();
        walk_postorder(&body.shared.design, root_sid, &mut visited, &mut order);

        let ctx = BodyContext {
            name: Some(body.name.clone()),
            shape_id: Some(root_sid),
            handle: Some(body.handle),
            density_kg_m3: body.density_kg_m3,
        };

        let mut nodes = Vec::with_capacity(order.len());
        for sid in order {
            if let Some(node) =
                PyHistoryNode::from_shape(&body.shared, &body.session, sid, ctx.clone())
            {
                nodes.push(node);
            }
        }

        let root_ids = compute_root_ids(&nodes);
        Self { nodes, root_ids }
    }
}

#[pymethods]
impl PyDesignHistory {
    #[getter]
    pub fn nodes(&self) -> Vec<PyHistoryNode> {
        self.nodes.clone()
    }

    #[getter]
    pub fn roots(&self) -> Vec<PyHistoryNode> {
        let root_set: BTreeSet<usize> = self.root_ids.iter().copied().collect();
        self.nodes
            .iter()
            .filter(|n| root_set.contains(&n.shape_id.0))
            .cloned()
            .collect()
    }

    #[getter]
    pub fn leaves(&self) -> Vec<PyHistoryNode> {
        self.nodes
            .iter()
            .filter(|n| n.input_ids.is_empty())
            .cloned()
            .collect()
    }

    /// Look up a node by its IR `shape_id`, raising `KeyError` if absent.
    pub fn by_id(&self, shape_id: usize) -> PyResult<PyHistoryNode> {
        self.nodes
            .iter()
            .find(|n| n.shape_id.0 == shape_id)
            .cloned()
            .ok_or_else(|| {
                PyKeyError::new_err(format!("no history node with shape_id #{shape_id}"))
            })
    }

    /// Return a filtered [`DesignHistory`] matching all supplied criteria.
    ///
    /// - `kind`: case-insensitive match against canonical kind slug or detail label
    ///   (e.g. `"cut"`, `"translate"`, `"move"`).
    /// - `line`: exact 1-based source line number.
    /// - `file`: substring/suffix match so `"gears.datum"` matches `"/abs/path/gears.datum"`.
    /// - `body`: exact owning body name.
    #[pyo3(signature = (kind=None, line=None, file=None, body=None))]
    pub fn filter(
        &self,
        kind: Option<&str>,
        line: Option<usize>,
        file: Option<&str>,
        body: Option<&str>,
    ) -> PyDesignHistory {
        let nodes: Vec<PyHistoryNode> = self
            .nodes
            .iter()
            .filter(|n| {
                if let Some(k) = kind {
                    if !n.matches_kind(k) {
                        return false;
                    }
                }
                if let Some(l) = line {
                    if n.line != Some(l) {
                        return false;
                    }
                }
                if let Some(f) = file {
                    if !file_matches(n.file.as_deref(), f) {
                        return false;
                    }
                }
                if let Some(b) = body {
                    if n.body_name.as_deref() != Some(b) {
                        return false;
                    }
                }
                true
            })
            .cloned()
            .collect();
        let root_ids = compute_root_ids(&nodes);
        PyDesignHistory { nodes, root_ids }
    }

    /// Return all nodes originating at source `line` (optionally restricted to `file`).
    #[pyo3(signature = (line, file=None))]
    pub fn at_line(&self, line: usize, file: Option<&str>) -> Vec<PyHistoryNode> {
        self.filter(None, Some(line), file, None).nodes
    }

    /// Return all nodes matching `kind` (case-insensitive).
    pub fn by_kind(&self, kind: &str) -> Vec<PyHistoryNode> {
        self.filter(Some(kind), None, None, None).nodes
    }

    /// Return all boolean nodes (`cut`, `cut_opt`, `fuse`, `intersect`, `bore_hole`,
    /// `pocket_to_fit`, `insertion_channel`).
    pub fn booleans(&self) -> Vec<PyHistoryNode> {
        self.nodes
            .iter()
            .filter(|n| is_boolean_slug(&n.kind))
            .cloned()
            .collect()
    }

    /// Return all subtractive/cut nodes (`cut`, `cut_opt`, `bore_hole`, `pocket_to_fit`,
    /// `insertion_channel`).
    pub fn cuts(&self) -> Vec<PyHistoryNode> {
        self.nodes
            .iter()
            .filter(|n| is_cut_slug(&n.kind))
            .cloned()
            .collect()
    }

    /// Audit all volume-modifying history operations in this history DAG for silent no-ops
    /// (`|volume_delta| <= tol_mm3`), returning a [`NoopAuditReport`].
    #[pyo3(signature = (tol_mm3=1e-4))]
    pub fn audit_noops(
        &self,
        py: Python<'_>,
        tol_mm3: f64,
    ) -> PyResult<crate::audit::PyNoopAuditReport> {
        crate::audit::audit_noops_for_history(py, self, tol_mm3)
    }

    /// Concise human-readable summary: node count, counts by kind, and source lines covered.
    pub fn summary(&self) -> String {
        let mut by_kind: BTreeMap<&str, usize> = BTreeMap::new();
        let mut lines: BTreeSet<(String, usize)> = BTreeSet::new();
        let mut bodies: BTreeSet<&str> = BTreeSet::new();

        for n in &self.nodes {
            *by_kind.entry(n.kind.as_str()).or_insert(0) += 1;
            if let Some(l) = n.line {
                let fname = n
                    .file
                    .as_deref()
                    .map(short_file_label)
                    .unwrap_or("<unknown>")
                    .to_string();
                lines.insert((fname, l));
            }
            if let Some(b) = n.body_name.as_deref() {
                bodies.insert(b);
            }
        }

        let mut out = format!("DesignHistory: {} node(s)", self.nodes.len());
        if !by_kind.is_empty() {
            let parts: Vec<String> = by_kind.iter().map(|(k, c)| format!("{c} {k}")).collect();
            let _ = write!(out, " ({})", parts.join(", "));
        }
        if !lines.is_empty() {
            let _ = write!(out, ", {} source line(s)", lines.len());
        }
        if !bodies.is_empty() {
            let body_list: Vec<&str> = bodies.into_iter().collect();
            let _ = write!(out, ", bodies=[{}]", body_list.join(", "));
        }
        out
    }

    fn __len__(&self) -> usize {
        self.nodes.len()
    }

    fn __iter__(&self, py: Python<'_>) -> PyResult<Py<PyAny>> {
        let list = PyList::new(py, self.nodes.clone())?;
        Ok(list.try_iter()?.into_any().unbind())
    }

    fn __getitem__(&self, idx: isize) -> PyResult<PyHistoryNode> {
        let len = self.nodes.len() as isize;
        let resolved = if idx < 0 { len + idx } else { idx };
        if resolved < 0 || resolved >= len {
            return Err(PyIndexError::new_err(format!(
                "DesignHistory index {idx} out of range (len={len})"
            )));
        }
        Ok(self.nodes[resolved as usize].clone())
    }

    fn __repr__(&self) -> String {
        format!(
            "DesignHistory(nodes={}, roots={:?})",
            self.nodes.len(),
            self.root_ids
        )
    }
}

// ---------------------------------------------------------------------------
// Tests
// ---------------------------------------------------------------------------

#[cfg(test)]
mod tests {
    use super::*;
    use std::sync::Mutex;

    use crate::session::LoweredSession;
    use datum_core::pipeline::compile;

    fn assert_send<T: Send>() {}
    fn assert_sync<T: Sync>() {}

    fn compile_and_session(src: &str) -> (Arc<DesignShared>, SharedSession) {
        let res = compile(src);
        assert!(res.accepted(), "compile failed: {:?}", res.diagnostics);
        let root = res
            .emits
            .first()
            .and_then(|e| e.shape)
            .expect("emitted shape");
        let source_map = res.source_map("/abs/path/gears.datum");
        let name = res.part_name().unwrap_or("test").to_string();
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

    #[test]
    fn history_types_are_send_and_sync() {
        assert_send::<PyHistoryNode>();
        assert_sync::<PyHistoryNode>();
        assert_send::<PyDesignHistory>();
        assert_sync::<PyDesignHistory>();
    }

    #[test]
    fn single_part_history_params_delta_and_filters() {
        let (shared, session) = compile_and_session(
            r#"
            fn main() {
                process fdm;
                let block = box(20mm, 10mm, 5mm);
                let hole = move(cylinder(4mm, 12mm, datum_z()), 10mm, 5mm, -2mm);
                let part = cut(block, hole);
                let miss = move(cylinder(2mm, 5mm, datum_z()), 100mm, 100mm, 0mm);
                let final_part = cut_opt(part, miss);
                final_part.material = pla;
                emit final_part;
            }
            "#,
        );

        let hist = PyDesignHistory::for_design(Arc::clone(&shared), Arc::clone(&session));
        assert!(!hist.nodes.is_empty());
        assert_eq!(hist.roots().len(), 1);
        assert_eq!(hist.roots()[0].kind, "cut_opt");

        // Leaves have empty input_ids (box and axis nodes).
        let leaves = hist.leaves();
        assert!(leaves.iter().all(|n| n.input_ids.is_empty()));
        assert!(leaves.iter().any(|n| n.kind == "box"));

        // Extracted params for box, cylinder, translate
        let box_node = hist.by_kind("box").into_iter().next().expect("box node");
        assert_eq!(
            box_node.params.get("width_mm"),
            Some(&ParamVal::Float(20.0))
        );
        assert_eq!(
            box_node.params.get("depth_mm"),
            Some(&ParamVal::Float(10.0))
        );
        assert_eq!(
            box_node.params.get("height_mm"),
            Some(&ParamVal::Float(5.0))
        );

        let trans_nodes = hist.by_kind("translate");
        let move_nodes = hist.by_kind("move");
        assert_eq!(trans_nodes.len(), move_nodes.len());
        assert_eq!(trans_nodes.len(), 2);

        // File substring/suffix filter
        let filtered_file = hist.filter(Some("CUT"), None, Some("gears.datum"), None);
        assert_eq!(filtered_file.nodes.len(), 1);
        let cut_node = &filtered_file.nodes[0];

        // Volume deltas: real cut removes material, missed cut_opt is a no-op, leaf/translate -> None
        let cut_delta = cut_node
            .compute_volume_delta()
            .expect("cut delta")
            .expect("some delta");
        let expected_removed = -(std::f64::consts::PI * 4.0 * 5.0);
        assert!(
            (cut_delta - expected_removed).abs() < 1.0,
            "cut_delta={cut_delta}, expected={expected_removed}"
        );

        let cut_opt_node = hist.by_kind("cut_opt").into_iter().next().expect("cut_opt");
        let noop_delta = cut_opt_node
            .compute_volume_delta()
            .expect("cut_opt delta")
            .expect("some delta");
        assert!(
            noop_delta.abs() < 1e-4,
            "expected 0 delta, got {noop_delta}"
        );

        // Leaf box, cylinder (whose only input is Axis), and translate all return None
        assert_eq!(box_node.compute_volume_delta().expect("box delta"), None);
        let cyl_node = hist.by_kind("cylinder").into_iter().next().expect("cyl");
        assert_eq!(cyl_node.compute_volume_delta().expect("cyl delta"), None);
        assert_eq!(
            trans_nodes[0].compute_volume_delta().expect("move delta"),
            None
        );

        // Booleans / cuts helpers & summary
        assert_eq!(hist.booleans().len(), 2);
        assert_eq!(hist.cuts().len(), 2);
        let summary = hist.summary();
        assert!(summary.contains("DesignHistory:"), "{summary}");
        assert!(summary.contains("cut"), "{summary}");
        assert!(summary.contains("source line(s)"), "{summary}");
    }

    #[test]
    fn assembly_unique_body_ownership_and_for_body() {
        let (shared, session) = compile_and_session(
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

        let full = PyDesignHistory::for_design(Arc::clone(&shared), Arc::clone(&session));
        let base_nodes = full.filter(None, None, None, Some("base_p"));
        let top_nodes = full.filter(None, None, None, Some("top_p"));
        assert!(!base_nodes.nodes.is_empty());
        assert!(!top_nodes.nodes.is_empty());
        assert_eq!(base_nodes.cuts().len(), 1);
        assert_eq!(top_nodes.cuts().len(), 1);

        // `for_body` on a hardware body produces empty history cleanly.
        let (part_body, hw_body) = {
            let sess = lock_session(&session).expect("lock");
            let part = sess
                .bodies
                .iter()
                .find(|b| b.name == "top_p")
                .expect("top_p body");
            let hw = sess
                .bodies
                .iter()
                .find(|b| b.is_hardware)
                .expect("fastener body");
            (
                PyBody::from_entry(&shared, &session, part),
                PyBody::from_entry(&shared, &session, hw),
            )
        };

        let body_hist = PyDesignHistory::for_body(&part_body);
        assert!(!body_hist.nodes.is_empty());
        assert!(body_hist
            .nodes
            .iter()
            .all(|n| n.body_name.as_deref() == Some("top_p")));
        let hw_hist = PyDesignHistory::for_body(&hw_body);
        assert!(hw_hist.nodes.is_empty());
    }

    #[cfg(not(feature = "extension-module"))]
    #[test]
    fn python_history_api_end_to_end() {
        use std::ffi::CString;

        let (shared, session) = compile_and_session(
            r#"
            fn main() {
                process fdm;
                let block = box(20mm, 10mm, 5mm);
                let hole = move(cylinder(4mm, 12mm, datum_z()), 10mm, 5mm, -2mm);
                let part = cut(block, hole);
                let miss = move(cylinder(2mm, 5mm, datum_z()), 100mm, 100mm, 0mm);
                let final_part = cut_opt(part, miss);
                final_part.material = pla;
                emit final_part;
            }
            "#,
        );
        let hist = PyDesignHistory::for_design(shared, session);

        Python::initialize();
        Python::attach(|py| {
            let locals = PyDict::new(py);
            locals.set_item("hist", Py::new(py, hist).unwrap()).unwrap();

            let script = CString::new(
                r#"
import math

assert len(hist) > 0
assert len(list(hist)) == len(hist)
assert hist[-1].id == hist[len(hist) - 1].id

try:
    _ = hist[9999]
    assert False, "expected IndexError"
except IndexError:
    pass

try:
    hist.by_id(999999)
    assert False, "expected KeyError"
except KeyError:
    pass

box_node = hist.by_kind("box")[0]
assert box_node.kind == "box"
assert box_node.params["width_mm"] == 20.0
assert box_node.params["depth_mm"] == 10.0
assert box_node.params["height_mm"] == 5.0
assert box_node.inputs == []
assert box_node.volume_delta() is None
assert box_node.is_noop() is False

m_box = box_node.measure()
assert abs(m_box.volume_mm3 - 1000.0) < 1e-2
mesh_box = box_node.mesh(0.1)
assert mesh_box.num_triangles > 0

# Surviving faces of box_node on final body: 6 planar faces
box_faces = box_node.faces()
assert len(box_faces) == 6
assert all(f.kind == "plane" for f in box_faces)

# Real cut vs missed cut_opt
cut_node = hist.by_kind("cut")[0]
assert len(cut_node.inputs) == 2
assert cut_node.inputs[0].id == box_node.id
delta = cut_node.volume_delta()
assert delta is not None and delta < -60.0
assert cut_node.is_noop() is False
assert len(cut_node.faces()) == 7

# Hole cylinder survives as 1 cylindrical face
cyl_node = cut_node.inputs[1].inputs[0]
assert cyl_node.kind == "cylinder"
assert cyl_node.params["diameter_mm"] == 4.0
cyl_faces = cyl_node.faces()
assert len(cyl_faces) == 1
assert cyl_faces[0].kind == "cylinder"

# Missed cut_opt is detected as a no-op
cut_opt = hist.by_kind("cut_opt")[0]
assert abs(cut_opt.volume_delta()) < 1e-4
assert cut_opt.is_noop() is True

# Line lookup & repr
assert cut_node.line is not None
at_cut_line = hist.at_line(cut_node.line, "gears.datum")
assert any(n.id == cut_node.id for n in at_cut_line)
assert "HistoryNode(#" in repr(cut_node)
assert "DesignHistory(" in repr(hist)
assert "DesignHistory:" in hist.summary()

# Axis node cannot be lowered to a solid
axis_nodes = hist.by_kind("axis")
assert len(axis_nodes) >= 1
try:
    axis_nodes[0].measure()
    assert False, "expected RuntimeError on axis.measure()"
except RuntimeError:
    pass

# Validation errors
try:
    box_node.mesh(-0.1)
    assert False, "expected ValueError on negative deflection"
except ValueError:
    pass

try:
    cut_node.is_noop(-1.0)
    assert False, "expected ValueError on negative tol_mm3"
except ValueError:
    pass
"#,
            )
            .unwrap();
            py.run(&script, Some(&locals), None)
                .expect("python history test failed");
        });
    }
}
