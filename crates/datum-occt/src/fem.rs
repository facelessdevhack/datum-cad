//! [`GeometryBackend::structural`] for the OCCT backend (wave W4b, T8): the kernel
//! half of datum's FEM.
//!
//! ```text
//! FemCase ─ precheck ─ regions usable? ─ exact overlap (part surface ∩ region) > 0?
//!   → tools (discovered once per backend)
//!   → part → STEP bytes (the byte-deterministic part writer)
//!   → each region → STEP bytes → SHA-256 → selector key (cache identity)
//!   → datum-fem Problem (FacetSelector::External per region, local mesh size boxes
//!     for regions narrower than ~3 base elements)
//!   → Engine::analyze_with(RegionClassifier) ─ gmsh h, gmsh h·r, FieldCraft, convergence gate
//!        RegionClassifier: every boundary facet's centroid + 3 corners classified
//!        against the region solid in ONE classify_points batch
//!   → selected area vs exact overlap (both levels)
//!   → FemOutcome (Measured / Indeterminate / Invalid) + optional VTU
//! ```
//!
//! ## Region rule
//!
//! EMPTINESS is geometric: the exact area of the part's surface inside-or-on the region
//! ([`OcctBackend::region_overlap`], a boolean common; a part face ON the region's
//! boundary counts). Zero is [`FemInvalid::EmptyRegion`] (A8), before any tool runs.
//!
//! SELECTION on a mesh: a boundary facet belongs to the region iff its CENTROID, or ALL
//! THREE CORNER nodes, classify INSIDE or ON the region solid
//! ([`GeometryBackend::classify_points`], the `fillet_in` `BRepClass3d` classifier) at
//! [`FEM_REGION_TOLERANCE`]. The corners lie exactly on the CAD surface: a region flush
//! with a CURVED face (sleeve on a shaft, pin in a bore) selects it although the chord
//! centroids sit ~h²/8r inside the part; the centroid keeps partial-overlap regions
//! unbiased. A region whose overlap box is narrower than [`REGION_ELEMENTS_ACROSS`]
//! base elements gets a local mesh size (width / that many) over its overlap box.
//! A selection the mesh cannot make — nothing selected, or a selected area off the exact
//! area by more than [`REGION_AREA_TOLERANCE`] on either level — is
//! [`FemIndeterminate::RegionUnderResolved`], never INVALID (the region is real). On an
//! ASSEMBLY the rule holds for the sum over the members AND for each member's own share
//! (its exact overlap vs the area selected on its facets): a member's share the mesh
//! misses is that member's load / support dropped, whatever the sum says.
//!
//! ## NON-CONVERGED guidance
//!
//! When a STRESS grows under refinement ([`FemIndeterminate::NonConverged`]), the exact
//! part is asked what lies within one refined element of the peak
//! ([`OcctBackend::surface_curvature_near`]): the smallest radius of a curved face there
//! and whether a sharp RE-ENTRANT edge is there. The answer ([`FemPeakSurface`], with the
//! base level's curvature refinement) turns the hint from "fillet the sharp corner" into
//! mesh-size advice when the peak sits on a small fillet / hole / round with no sharp corner
//! next to it. Advice only: a query that fails leaves the singularity hint.
//!
//! ## Tools, cache, scratch
//!
//! Gmsh is looked up ONCE per backend (`DATUM_GMSH` / `PATH`,
//! version-probed) and the answer — found or not — is kept until
//! [`OcctBackend::set_fem_config`]. Results are cached by content (part and region
//! STEP bytes, case, material, print model, settings, tool versions, datum-fem source
//! hash) in [`FemConfig::cache_dir`]: by default `DATUM_FEM_CACHE` when set (`off`
//! disables it), else the user cache directory (`$XDG_CACHE_HOME/datum/fem` or
//! `~/.cache/datum/fem`) — never the source tree. Scratch files (STEP, mesh, solver
//! decks) live in a fresh temporary directory, removed afterwards.

use std::collections::BTreeMap;
use std::ffi::OsString;
use std::path::{Path, PathBuf};

use datum_core::geom::{
    BBox, BrepCurve, BrepDesc, BrepEdge, BrepFace, BrepFrame, BrepSurface, FemAssemblyCase,
    FemAssemblyReport, FemBound, FemCase, FemChanges, FemCoarseCause, FemEdgeKind, FemEdgePeak,
    FemExtremum, FemFastenerKind, FemFastenerReport, FemFixtureReport, FemForceReport,
    FemGoverningEdge, FemIndeterminate, FemInterfaceModel, FemInvalid, FemJointReport,
    FemLayerPeak, FemLeafGauge, FemLeafLevel, FemLeafRun, FemLevel, FemMemberReport, FemOutcome,
    FemPeakSurface, FemQuantity, FemRegionKind, FemRemedy, FemReport, FemRun, FemSafetyFactor,
    FemStage, FemStressMode, FemTimings, FemTool, FemVtu, FemZone, GeometryBackend, GeometryError,
    GeometryResult, Handle, PointClass,
};
use datum_fem::assembly::{
    closed_gap, joint_gaps, AssemblyAnalysis, AssemblyConvergence, AssemblyProblem,
    AssemblyReported, AssemblySolution, Body, Fastener, FastenerKind, InterfaceModel,
};
use datum_fem::{
    Analysis, Bound, CoarseCause, Convergence, ConvergencePolicy, CurvatureRefinement, Engine,
    Extremum, FacetClassifier, FacetGeometry, FacetSelector, FemError, FixtureExclusion, Geometry,
    InnerRound, LayerPeak, Limits, LoadCase, LocalSize, Material, PrintModel, Problem, Quantity,
    RegionKind, Remedy, Reported, ResultCache, SafetyFactor, Settings, SingularEdge, Solution,
    Stage, StressDirection, TooCoarse, ToolKind, Toolchain, Zone, DEFAULT_DEFLECTION_TOLERANCE,
    DEFAULT_STRESS_TOLERANCE, GMSH_EDGES_PER_TURN, INSTALL_HINT,
};
use sha2::{Digest, Sha256};

use crate::OcctBackend;

/// The IN/ON tolerance (mm) of the region classification of facet centroids. Small
/// against any load region, large against the STEP round trip and gmsh's node
/// placement on a flat face (a centroid on a region's flush face is ON, so selected).
pub const FEM_REGION_TOLERANCE: f64 = 1e-3;

/// Tetrahedra per `h³` of solid volume assumed when the automatic mesh size is
/// raised to keep the REFINED mesh within half the element cap (gmsh 4.12 measured
/// about 5.1 for boxes; 6 keeps the estimate on the high side).
pub const AUTO_TETS_PER_CUBIC_SIZE: f64 = 6.0;

/// The identity of the region rule in every region's cache key. The build-time hash
/// of the region code (shim classifier + overlap, this file) is part of the key too
/// ([`FEM_SOURCE_HASH`]), so a code change invalidates cached results by itself.
const REGION_RULE: &str = "occt-facet-centroid-or-all-corners-in-or-on-v2";

/// SHA-256 of the sources that decide FEM region selection (the shim and what it calls to
/// intersect, measure and cast rays, their headers and `src/fem.rs`), computed by the build script.
pub const FEM_SOURCE_HASH: &str = env!("DATUM_OCCT_FEM_SOURCE_HASH");

/// A region overlapping less than this exact area (mm²) of the part's surface is
/// EMPTY ([`FemInvalid::EmptyRegion`]).
pub const EMPTY_OVERLAP_AREA: f64 = 1e-6;

/// A region is resolved by about this many elements across its width: when its
/// overlap box's width (second-largest extent) / this is below the base mesh size,
/// that is its local mesh size.
pub const REGION_ELEMENTS_ACROSS: f64 = 3.0;

/// The largest relative difference between a region's selected facet area and its
/// exact overlap area (on either mesh level) before the case is
/// [`FemIndeterminate::RegionUnderResolved`].
pub const REGION_AREA_TOLERANCE: f64 = 0.5;

/// Where the FEM pipeline looks for tools and keeps its cache and scratch files.
#[derive(Clone, Debug, PartialEq, Eq, Default)]
pub struct FemConfig {
    /// Variables layered OVER the process environment for the tool lookup
    /// (`DATUM_GMSH`, `PATH`). Lets a caller (or a test) pin or break a
    /// tool without touching the process environment.
    pub tool_env: BTreeMap<String, OsString>,
    /// The result-cache directory; `None` disables the cache.
    pub cache_dir: Option<PathBuf>,
    /// The scratch root (one fresh `datum-fem-*` directory per analysis); `None` =
    /// the system temporary directory.
    pub work_root: Option<PathBuf>,
    /// Keep the scratch directories (Gmsh inputs and logs) for debugging.
    pub keep_work_dirs: bool,
    /// The cache directory's size cap in bytes (least recently used entries are
    /// evicted); `None` = `datum_fem::DEFAULT_CACHE_MAX_BYTES` (256 MiB).
    pub cache_max_bytes: Option<u64>,
}

impl FemConfig {
    /// The default configuration from the process environment: the cache in
    /// `DATUM_FEM_CACHE` when set (`off` / empty disables it), else the user cache
    /// directory (`$XDG_CACHE_HOME/datum/fem`, `~/.cache/datum/fem`; none when neither
    /// variable is set), capped at `DATUM_FEM_CACHE_MAX_MB` MiB (default 256; an
    /// unparsable value keeps the default); scratch in the system temporary directory.
    pub fn from_env() -> FemConfig {
        let cache_dir = match std::env::var_os("DATUM_FEM_CACHE") {
            Some(v) if v.is_empty() || v == "off" => None,
            Some(v) => Some(PathBuf::from(v)),
            None => ResultCache::default_dir(),
        };
        // `DATUM_FEM_KEEP=1`: keep the Gmsh scratch directories (debugging).
        let keep_work_dirs = std::env::var_os("DATUM_FEM_KEEP").is_some_and(|v| v == "1");
        let cache_max_bytes = std::env::var("DATUM_FEM_CACHE_MAX_MB")
            .ok()
            .and_then(|v| v.trim().parse::<u64>().ok())
            .map(|mb| mb.saturating_mul(1024 * 1024));
        FemConfig {
            tool_env: BTreeMap::new(),
            cache_dir,
            work_root: None,
            keep_work_dirs,
            cache_max_bytes,
        }
    }

    /// Builder: set one tool-lookup variable (e.g. `DATUM_GMSH`).
    pub fn with_tool_env(mut self, var: &str, value: impl Into<OsString>) -> FemConfig {
        self.tool_env.insert(var.to_string(), value.into());
        self
    }

    /// Builder: the result-cache directory (`None` disables the cache).
    pub fn with_cache_dir(mut self, dir: Option<PathBuf>) -> FemConfig {
        self.cache_dir = dir;
        self
    }

    /// Builder: the scratch root.
    pub fn with_work_root(mut self, dir: impl Into<PathBuf>) -> FemConfig {
        self.work_root = Some(dir.into());
        self
    }

    /// Builder: the cache size cap in bytes.
    pub fn with_cache_max_bytes(mut self, max_bytes: u64) -> FemConfig {
        self.cache_max_bytes = Some(max_bytes);
        self
    }
}

/// Per-backend FEM state: the configuration and the once-per-backend tool lookup.
#[derive(Debug, Default)]
pub(crate) struct FemState {
    config: Option<FemConfig>,
    tools: Option<Result<Toolchain, FemError>>,
}

impl FemState {
    pub(crate) fn config(&mut self) -> &FemConfig {
        self.config.get_or_insert_with(FemConfig::from_env)
    }

    pub(crate) fn set_config(&mut self, config: FemConfig) {
        self.config = Some(config);
        self.tools = None;
    }

    /// The toolchain, discovered on first use and remembered (found or not).
    fn tools(&mut self) -> Result<Toolchain, FemError> {
        let env = self.config().tool_env.clone();
        self.tools
            .get_or_insert_with(|| {
                Toolchain::discover_with(|name| {
                    env.get(name).cloned().or_else(|| std::env::var_os(name))
                })
            })
            .clone()
    }
}

impl OcctBackend {
    /// Replace the FEM configuration (tool lookup overrides, cache, scratch); the
    /// remembered tool lookup is discarded, so the next analysis looks the tools up
    /// again.
    pub fn set_fem_config(&mut self, config: FemConfig) {
        self.fem.set_config(config);
    }

    /// The FEM configuration in use ([`FemConfig::from_env`] until set).
    pub fn fem_config(&mut self) -> FemConfig {
        self.fem.config().clone()
    }

    /// The EXACT overlap of shape `h`'s surface with the region solid(s) `region`:
    /// the area (mm²) of the part's faces inside-or-on the region and the tight box of
    /// that overlap (`None` when the area is 0). A boolean common of the part's faces
    /// with each region solid; a face lying ON the region's boundary counts.
    pub fn region_overlap(
        &mut self,
        h: Handle,
        region: Handle,
    ) -> GeometryResult<(f64, Option<BBox>)> {
        let mut out: Vec<f64> = Vec::new();
        self.ctx
            .pin_mut()
            .region_overlap(h.0, region.0, &mut out)
            .map_err(|e| crate::message_err(e.what()))?;
        overlap(&out)
    }

    /// The curvature of shape `h`'s surface within `reach` mm of `point` (FEM peak
    /// guidance, `W0802`): the smallest radius of curvature of a curved face in reach
    /// (`None` when every face there is flat), and whether a SHARP RE-ENTRANT edge (two
    /// non-tangent faces meeting at more than 180° of material) is in reach.
    pub fn surface_curvature_near(
        &mut self,
        h: Handle,
        point: [f64; 3],
        reach: f64,
    ) -> GeometryResult<(Option<f64>, bool)> {
        let mut out: Vec<f64> = Vec::new();
        self.ctx
            .pin_mut()
            .surface_curvature_near(h.0, point[0], point[1], point[2], reach, &mut out)
            .map_err(|e| GeometryError::new(e.what()))?;
        match out[..] {
            [r, sharp] if r.is_finite() && r >= 0.0 => Ok(((r > 0.0).then_some(r), sharp != 0.0)),
            _ => Err(GeometryError::new(
                "surface_curvature_near: malformed result buffer",
            )),
        }
    }

    /// The total face area (mm²) of shape `h` — over the exact faces, no meshing.
    pub fn surface_area(&mut self, h: Handle) -> GeometryResult<f64> {
        self.ctx
            .pin_mut()
            .surface_area(h.0)
            .map_err(|e| GeometryError::new(e.what()))
    }
}

/// `area` (mm²) where it is known to a part in a million, as a volume must be for an
/// obligation. One that is not is an error, which leaves the case INDETERMINATE: nothing may be
/// compared with it, nor printed as exact.
pub(crate) fn known_area(what: &str, area: f64, error: f64) -> GeometryResult<f64> {
    if error <= 1e-6 * area {
        return Ok(area);
    }
    Err(GeometryError::new(format!(
        "{what}: an area could not be measured closely enough ({area} mm^2, off by up to {error} \
         mm^2)"
    )))
}

/// The area and the box of the shim's `region_overlap` record.
fn overlap(out: &[f64]) -> GeometryResult<(f64, Option<BBox>)> {
    match *out {
        // Next to nothing, whatever the last digits are: the region is empty.
        [area, error, ..] if area + error <= EMPTY_OVERLAP_AREA => Ok((area, None)),
        [area, error, x0, y0, z0, x1, y1, z1] if out[2..].iter().all(|v| v.is_finite()) => {
            let bbox = BBox {
                min: [x0, y0, z0],
                max: [x1, y1, z1],
            };
            Ok((known_area("region_overlap", area, error)?, Some(bbox)))
        }
        _ => Err(GeometryError::new(
            "region_overlap: malformed result buffer",
        )),
    }
}

/// The automatic base mesh size for `part` (see [`datum_core::geom::FemMeshSpec`]):
/// `V / A`, raised so the refined mesh (`× refinement`) stays within half the element
/// cap, rounded to 3 significant digits (deterministic).
pub fn auto_mesh_size(
    backend: &mut OcctBackend,
    part: Handle,
    refinement: f64,
    element_cap: u64,
) -> GeometryResult<f64> {
    let volume = backend.volume(part)?;
    let area = backend.surface_area(part)?;
    if !(volume > 0.0 && area > 0.0) {
        return Err(GeometryError::new(format!(
            "structural: cannot size the mesh of a part without volume / area \
             (V = {volume} mm^3, A = {area} mm^2)"
        )));
    }
    let wall = volume / area;
    let budget = element_cap as f64 * 0.5 * refinement.powi(3);
    let floor = (AUTO_TETS_PER_CUBIC_SIZE * volume / budget.max(1.0)).cbrt();
    Ok(round_sig(wall.max(floor), 3))
}

/// `x` rounded to `digits` significant digits (`x > 0`, finite).
fn round_sig(x: f64, digits: i32) -> f64 {
    if !(x.is_finite() && x > 0.0) {
        return x;
    }
    let scale = 10f64.powi(digits - 1 - x.log10().floor() as i32);
    (x * scale).round() / scale
}

/// The holes and inner roundings of `part` that a curvature floor of a fraction of `mesh_size`
/// leaves to gmsh's least number of edges, with points at most that floor apart on their edges. The
/// B-rep names a radius for cylinders, cones, spheres and tori only.
fn inner_rounds(
    backend: &mut OcctBackend,
    part: Handle,
    body: usize,
    mesh_size: f64,
) -> Vec<InnerRound> {
    let floor = CurvatureRefinement::default().min_size_fraction * mesh_size;
    let Ok(brep) = backend.describe_brep(part) else {
        return Vec::new();
    };
    let mut rounds = Vec::new();
    for face in &brep.faces {
        let coedges = || face.loops.iter().flat_map(|l| &l.coedges);
        let edges: Vec<(usize, Vec<[f64; 3]>)> = coedges()
            .filter_map(|c| Some((c.edge, points_on(brep.edges.get(c.edge)?, &brep, floor))))
            .collect();
        let long = |points: &[[f64; 3]]| -> f64 {
            points.windows(2).map(|w| point_distance(w[0], w[1])).sum()
        };
        let length = edges.iter().map(|(_, p)| long(p)).fold(0.0, f64::max);
        let whole = |radius| InnerRound {
            body,
            radius,
            length,
            points: edges.iter().flat_map(|(_, p)| p.iter().copied()).collect(),
        };
        let (frame, found) = match &face.surface {
            BrepSurface::Cylinder { frame, radius } | BrepSurface::Sphere { frame, radius } => {
                (frame, vec![whole(*radius)])
            }
            BrepSurface::Torus {
                frame,
                minor_radius,
                ..
            } => (frame, vec![whole(*minor_radius)]),
            BrepSurface::Cone {
                frame, semi_angle, ..
            } => {
                // The seam runs through all radii.
                let seam = |edge: usize| coedges().filter(|c| c.edge == edge).count() > 1;
                let ends = edges.iter().filter(|(e, _)| !seam(*e));
                let points = ends.flat_map(|(_, p)| p.iter().copied());
                let rounds = by_radius(points, frame).into_iter();
                let rounds = rounds.map(|(radius, points)| InnerRound {
                    body,
                    radius,
                    length: length.min(radius / semi_angle.abs().sin()),
                    points,
                });
                (frame, rounds.collect())
            }
            BrepSurface::Plane { .. } | BrepSurface::BSpline(_) => continue,
        };
        // The natural normal of a right-handed frame points away from the axis.
        let towards_axis = face.reversed == frame.right_handed();
        let small = |radius: f64| std::f64::consts::TAU * radius < GMSH_EDGES_PER_TURN * floor;
        if towards_axis {
            let found = found.into_iter();
            rounds.extend(found.filter(|r| r.radius > 0.0 && small(r.radius)));
        }
    }
    rounds
}

/// `points` by their distance from the axis of `frame`, mm: each group up to a quarter further away
/// than the one it is listed under. Without the tip of a cone.
fn by_radius(
    points: impl Iterator<Item = [f64; 3]>,
    frame: &BrepFrame,
) -> Vec<(f64, Vec<[f64; 3]>)> {
    let from_axis = |p: [f64; 3]| {
        let v = [0, 1, 2].map(|k| p[k] - frame.origin[k]);
        let along = (0..3).map(|k| v[k] * frame.z[k]).sum::<f64>();
        let foot = [0, 1, 2].map(|k| along * frame.z[k]);
        (point_distance(v, foot), p)
    };
    let mut points: Vec<(f64, [f64; 3])> = points.map(from_axis).collect();
    points.retain(|(r, _)| *r > 1e-6);
    points.sort_by(|a, b| a.0.total_cmp(&b.0));
    let mut groups: Vec<(f64, Vec<[f64; 3]>)> = Vec::new();
    for (r, p) in points {
        match groups.last_mut() {
            Some((least, with)) if r <= 1.25 * *least => with.push(p),
            _ => groups.push((r, vec![p])),
        }
    }
    groups
}

fn point_distance(a: [f64; 3], b: [f64; 3]) -> f64 {
    (0..3).map(|k| (a[k] - b[k]).powi(2)).sum::<f64>().sqrt()
}

/// Points at most `step` mm apart on `edge`, with its ends; of a spline its poles, of a parabola or
/// hyperbola the ends only.
fn points_on(edge: &BrepEdge, brep: &BrepDesc, step: f64) -> Vec<[f64; 3]> {
    let [from, to] = edge.range;
    let (length, at): (f64, Box<dyn Fn(f64) -> [f64; 3]>) = match &edge.curve {
        Some(BrepCurve::Line { origin, dir }) => (
            to - from,
            Box::new(move |t| [0, 1, 2].map(|k| origin[k] + t * dir[k])),
        ),
        Some(BrepCurve::Circle { frame, radius }) => (
            (to - from) * radius,
            Box::new(move |t: f64| {
                let (sin, cos) = t.sin_cos();
                [0, 1, 2].map(|k| frame.origin[k] + radius * (cos * frame.x[k] + sin * frame.y[k]))
            }),
        ),
        Some(BrepCurve::Ellipse {
            frame,
            major_radius,
            minor_radius,
        }) => (
            (to - from) * major_radius,
            Box::new(move |t: f64| {
                let (x, y) = (major_radius * t.cos(), minor_radius * t.sin());
                [0, 1, 2].map(|k| frame.origin[k] + x * frame.x[k] + y * frame.y[k])
            }),
        ),
        // The poles of a spline are as near to it as they are to each other.
        Some(BrepCurve::BSpline(c)) => return c.poles.clone(),
        _ => {
            return [edge.start, edge.end]
                .iter()
                .filter_map(|&v| brep.vertices.get(v))
                .map(|v| v.point)
                .collect();
        }
    };
    let n = (length / step).ceil().clamp(1.0, 1000.0) as usize;
    (0..=n)
        .map(|i| at(from + (to - from) * i as f64 / n as f64))
        .collect()
}

/// The region selectors' classifier: one `classify_points` batch per selector and
/// mesh level over every boundary facet's centroid and three corners; a facet is
/// selected iff its centroid, or all three corners, are IN or ON.
struct RegionClassifier<'a> {
    backend: &'a mut OcctBackend,
    /// `(selector key, region handle)`, in case order.
    regions: &'a [(String, Handle)],
}

impl FacetClassifier for RegionClassifier<'_> {
    fn classify(&mut self, key: &str, facets: &[FacetGeometry]) -> Result<Vec<bool>, String> {
        let region = self
            .regions
            .iter()
            .find(|(k, _)| k == key)
            .map(|(_, h)| *h)
            .ok_or_else(|| format!("unknown region key `{key}`"))?;
        // Per facet: centroid, then the three corners (exactly on the CAD surface).
        let points: Vec<[f64; 3]> = facets
            .iter()
            .flat_map(|f| [f.centroid, f.corners[0], f.corners[1], f.corners[2]])
            .collect();
        let classes = self
            .backend
            .classify_points(region, &points, FEM_REGION_TOLERANCE)
            .map_err(|e| e.message)?;
        if classes.len() != points.len() {
            return Err(format!(
                "{} classifications for {} points",
                classes.len(),
                points.len()
            ));
        }
        let inside = |c: &PointClass| *c != PointClass::Outside;
        Ok(classes
            .as_chunks::<4>()
            .0
            .iter()
            .map(|c| inside(&c[0]) || c[1..].iter().all(inside))
            .collect())
    }
}

/// A fresh scratch directory under the configured root.
fn scratch(config: &FemConfig) -> GeometryResult<tempfile::TempDir> {
    let root = config.work_root.clone().unwrap_or_else(std::env::temp_dir);
    std::fs::create_dir_all(&root).map_err(|e| {
        GeometryError::new(format!(
            "structural: cannot create the scratch root {}: {e}",
            root.display()
        ))
    })?;
    tempfile::Builder::new()
        .prefix("datum-fem-step-")
        .tempdir_in(&root)
        .map_err(|e| {
            GeometryError::new(format!(
                "structural: cannot create a scratch directory in {}: {e}",
                root.display()
            ))
        })
}

/// `h` as STEP bytes, written under a FIXED file name (the part writer names the
/// header and product after the file, so the bytes depend only on the shape).
fn step_bytes(
    backend: &mut OcctBackend,
    h: Handle,
    dir: &Path,
    name: &str,
) -> GeometryResult<Vec<u8>> {
    let path = dir.join(name);
    backend.write_step(h, &path).map_err(|e| {
        GeometryError::new(format!("structural: STEP export failed: {}", e.message))
    })?;
    let bytes = std::fs::read(&path).map_err(|e| {
        GeometryError::new(format!(
            "structural: cannot read back {}: {e}",
            path.display()
        ))
    })?;
    let _ = std::fs::remove_file(&path);
    Ok(bytes)
}

fn hex(bytes: &[u8]) -> String {
    bytes.iter().map(|b| format!("{b:02x}")).collect()
}

/// Run `case` on the OCCT backend (the body of [`GeometryBackend::structural`]).
pub(crate) fn structural(backend: &mut OcctBackend, case: &FemCase) -> GeometryResult<FemOutcome> {
    structural_with(backend, case, None)
}

struct LeafMeasurement {
    gauge: FemLeafGauge,
    result: Option<GeometryResult<[FemLeafLevel; 2]>>,
}

pub(crate) fn structural_leaf(
    backend: &mut OcctBackend,
    case: &FemCase,
    gauge: FemLeafGauge,
) -> GeometryResult<FemLeafRun> {
    let [_, end] = gauge.stations();
    if ![
        gauge.length,
        gauge.width,
        gauge.thickness,
        gauge.nose_radius,
    ]
    .into_iter()
    .all(|v| v.is_finite() && v > 0.0)
        || end >= gauge.length - gauge.nose_radius
        || case.forces.len() != 1
    {
        return Err(GeometryError::new("printed leaf FEM needs a rectangular span clear of the root and crown and one crown load"));
    }
    let mut probe = LeafMeasurement {
        gauge,
        result: None,
    };
    let outcome = structural_with(backend, case, Some(&mut probe))?;
    let vtu = outcome.vtu().cloned();
    let levels = probe.result.unwrap_or_else(|| {
        let detail = match outcome {
            FemOutcome::Invalid(reason) => format!("{reason:?}"),
            FemOutcome::Indeterminate(reason) => reason.to_string(),
            FemOutcome::Measured(_) => "no leaf section measurements were produced".into(),
        };
        Err(GeometryError::new(detail))
    });
    Ok(FemLeafRun { levels, vtu })
}

fn structural_with(
    backend: &mut OcctBackend,
    case: &FemCase,
    leaf: Option<&mut LeafMeasurement>,
) -> GeometryResult<FemOutcome> {
    if let Err(invalid) = case.precheck() {
        return Ok(FemOutcome::Invalid(invalid));
    }

    // The part: a stale handle is a backend failure; a shape without volume is a
    // defective case (there is nothing to mesh).
    let part_volume = backend.volume(case.part)?;
    if part_volume <= 0.0 {
        return Ok(FemOutcome::Invalid(FemInvalid::InvalidInput {
            what: "the part has no volume (it is not a solid): FEM needs one closed solid"
                .to_string(),
        }));
    }

    // Every region must be a usable solid (open / inverted / a face ⇒ a defective case,
    // reported before any tool runs). `volume` first, so a stale handle stays an Err.
    let regions: Vec<(FemRegionKind, &str, Handle)> = case
        .fixtures
        .iter()
        .map(|f| (FemRegionKind::Fixture, f.name.as_str(), f.region))
        .chain(
            case.forces
                .iter()
                .map(|f| (FemRegionKind::Force, f.name.as_str(), f.region)),
        )
        .collect();
    for &(kind, name, region) in &regions {
        backend.volume(region)?;
        if let Err(e) = backend.classify_points(region, &[[0.0; 3]], FEM_REGION_TOLERANCE) {
            return Ok(FemOutcome::Invalid(FemInvalid::BadRegion {
                kind,
                name: name.to_string(),
                detail: e.message,
            }));
        }
    }

    // Emptiness on the exact geometry (A8), never on a mesh: the area of the part's
    // surface inside-or-on each region. Zero ⇒ INVALID, before any tool runs.
    let mut overlaps: Vec<(Handle, f64, Option<BBox>)> = Vec::new();
    for &(kind, name, region) in &regions {
        let (area, bbox) = match overlaps.iter().find(|(h, _, _)| *h == region) {
            Some(&(_, a, b)) => (a, b),
            None => {
                let (a, b) = backend.region_overlap(case.part, region).map_err(|e| {
                    GeometryError::new(format!(
                        "structural: {} region `{name}`: {}",
                        kind.label(),
                        e.message
                    ))
                })?;
                overlaps.push((region, a, b));
                (a, b)
            }
        };
        if area <= EMPTY_OVERLAP_AREA || bbox.is_none() {
            return Ok(FemOutcome::Invalid(FemInvalid::EmptyRegion {
                kind,
                name: name.to_string(),
            }));
        }
    }
    let exact_area = |h: Handle| {
        overlaps
            .iter()
            .find(|(r, _, _)| *r == h)
            .map(|&(_, a, _)| a)
            .unwrap_or(0.0)
    };

    if let Some((probe, force)) = leaf.as_ref().zip(case.forces.first()) {
        let gauge = probe.gauge;
        let area = 2.0 * std::f64::consts::PI * gauge.nose_radius * gauge.cap_height();
        if (exact_area(force.region) - area).abs() > 1e-4 * area {
            return Err(GeometryError::new(
                "the finished spring does not expose the full symmetric crown load cap",
            ));
        }
    }

    let tools = match backend.fem.tools() {
        Ok(t) => t,
        Err(e) => return Ok(map_error(e)),
    };
    let config = backend.fem.config().clone();

    // Geometry identities: the part's and every region's STEP bytes.
    let dir = scratch(&config)?;
    let part_step = step_bytes(backend, case.part, dir.path(), "part.step")?;
    let mut keys: Vec<(String, Handle)> = Vec::new();
    for &(_, _, region) in &regions {
        if keys.iter().any(|(_, h)| *h == region) {
            continue;
        }
        let bytes = step_bytes(backend, region, dir.path(), "region.step")?;
        let key = format!(
            "{REGION_RULE};code={FEM_SOURCE_HASH};tol={FEM_REGION_TOLERANCE:e};sha256={}",
            hex(&Sha256::digest(&bytes))
        );
        keys.push((key, region));
    }
    drop(dir);
    let key_of = |h: Handle| {
        keys.iter()
            .find(|(_, r)| *r == h)
            .map(|(k, _)| k.clone())
            .unwrap_or_default()
    };

    let mut load = LoadCase::new(case.name.clone());
    for f in &case.fixtures {
        load = load.fix(f.name.clone(), FacetSelector::external(key_of(f.region)));
    }
    for f in &case.forces {
        load = load.force(
            f.name.clone(),
            FacetSelector::external(key_of(f.region)),
            f.force,
        );
    }
    let material = Material {
        name: case.material.name.clone(),
        youngs_modulus: case.material.youngs_modulus,
        poisson_ratio: case.material.poisson_ratio,
        tensile_strength_xy: case.material.tensile_strength_xy,
        tensile_strength_z: case.material.tensile_strength_z,
    };
    let print = PrintModel {
        perimeters: case.print.perimeters,
        line_width: case.print.line_width,
        infill: case.print.infill,
        infill_exponent: case.print.infill_exponent,
        build_axis: case.print.build_axis,
    };
    let (mesh_size, auto) = match case.mesh.size {
        Some(h) => (h, false),
        None => (
            auto_mesh_size(
                backend,
                case.part,
                case.mesh.refinement,
                case.limits.element_cap,
            )?,
            true,
        ),
    };
    // Regions narrower than ~REGION_ELEMENTS_ACROSS base elements get a local size
    // over their overlap box (grown by that size so straddling facets are small too).
    let mut local_sizes: Vec<LocalSize> = overlaps
        .iter()
        .filter_map(|&(_, _, bbox)| {
            let b = bbox?;
            let mut ext = [0usize, 1, 2].map(|k| b.max[k] - b.min[k]);
            ext.sort_by(|a, b| b.total_cmp(a));
            let size = round_sig(ext[1] / REGION_ELEMENTS_ACROSS, 3);
            (size > 0.0 && size < mesh_size).then(|| LocalSize {
                min: [0usize, 1, 2].map(|k| b.min[k] - size),
                max: [0usize, 1, 2].map(|k| b.max[k] + size),
                size,
            })
        })
        .collect();
    if let Some(probe) = &leaf {
        let gauge = probe.gauge;
        let size = gauge.thickness / 3.0;
        let pad = (mesh_size + size) / 2.0;
        let [lo, hi] = gauge.stations();
        local_sizes.push(LocalSize {
            min: [
                lo - pad,
                -gauge.width / 2.0 - pad,
                -gauge.thickness / 2.0 - pad,
            ],
            max: [
                hi + pad,
                gauge.width / 2.0 + pad,
                gauge.thickness / 2.0 + pad,
            ],
            size,
        });
    }
    let settings = Settings {
        mesh_size,
        local_sizes,
        curvature: CurvatureRefinement::default(),
        inner_rounds: inner_rounds(backend, case.part, 0, mesh_size),
        limits: Limits {
            element_cap: case.limits.element_cap,
            spend_cap: case.limits.spend_cap,
            timeout: case.limits.timeout,
        },
        convergence: ConvergencePolicy {
            refinement: case.mesh.refinement,
            stress_tolerance: DEFAULT_STRESS_TOLERANCE,
            deflection_tolerance: DEFAULT_DEFLECTION_TOLERANCE,
        },
        exclusion: FixtureExclusion::MeshSize,
    };
    let geometry = Geometry::Step(part_step);
    let problem = Problem {
        geometry: &geometry,
        case: &load,
        material: &material,
        print: &print,
    };

    let mut engine = Engine::new(tools)
        .keep_work_dirs(config.keep_work_dirs)
        .cache_fields(case.vtu.is_some());
    if let Some(root) = &config.work_root {
        engine = engine.with_work_root(root.clone());
    }
    // Storing is best effort in datum-fem: an unwritable cache (a read-only home, a
    // full disk) never turns a finished analysis INDETERMINATE; it is reported as
    // FemRun::cache_warning.
    // A compact hit lacks the coarse displacement field. Keep the two
    // transient mesh fields for the leaf probe and the existing cache for
    // ordinary structural cases.
    if let Some(dir) = config.cache_dir.as_ref().filter(|_| leaf.is_none()) {
        let mut cache = ResultCache::new(dir.clone());
        if let Some(max) = config.cache_max_bytes {
            cache = cache.with_max_bytes(max);
        }
        engine = engine.with_cache(cache);
    }
    let mut classifier = RegionClassifier {
        backend,
        regions: &keys,
    };
    let analysis = match engine.analyze_with(&problem, &settings, &mut classifier) {
        Ok(a) => a,
        // A region with a positive exact overlap that no facet resolves is a mesh
        // limitation (INDETERMINATE), never INVALID.
        Err(FemError::EmptySelection { kind, name }) => {
            let region = match kind {
                RegionKind::Fixture => case
                    .fixtures
                    .iter()
                    .find(|f| f.name == name)
                    .map(|f| f.region),
                RegionKind::Force => case
                    .forces
                    .iter()
                    .find(|f| f.name == name)
                    .map(|f| f.region),
            };
            return Ok(FemOutcome::Indeterminate(Box::new(
                FemIndeterminate::RegionUnderResolved {
                    kind: region_kind(kind),
                    name,
                    member: None,
                    exact_area: region.map(exact_area).unwrap_or(0.0),
                    selected_area: None,
                    mesh_size,
                },
            )));
        }
        Err(e) => return Ok(map_error(e)),
    };

    // The selected facets must approximate the exact overlap on BOTH levels (the
    // envelope uses both): a load spread over the wrong area is not a measurement.
    let named = |kind: FemRegionKind, name: &str| match kind {
        FemRegionKind::Fixture => case
            .fixtures
            .iter()
            .find(|f| f.name == name)
            .map(|f| exact_area(f.region)),
        FemRegionKind::Force => case
            .forces
            .iter()
            .find(|f| f.name == name)
            .map(|f| exact_area(f.region)),
    };
    for level in [&analysis.coarse, &analysis.refined] {
        let selected = level
            .fixtures
            .iter()
            .map(|f| (FemRegionKind::Fixture, &f.name, f.area))
            .chain(
                level
                    .forces
                    .iter()
                    .map(|f| (FemRegionKind::Force, &f.name, f.area)),
            );
        for (kind, name, area) in selected {
            let exact = named(kind, name).unwrap_or(0.0);
            let tolerance = if leaf.is_some() && kind == FemRegionKind::Force {
                0.20
            } else {
                REGION_AREA_TOLERANCE
            };
            if exact > 0.0 && ((area - exact) / exact).abs() > tolerance {
                return Ok(FemOutcome::Indeterminate(Box::new(
                    FemIndeterminate::RegionUnderResolved {
                        kind,
                        name: name.clone(),
                        member: None,
                        exact_area: exact,
                        selected_area: Some(area),
                        mesh_size: level.mesh_size,
                    },
                )));
            }
        }
    }

    let vtu = case.vtu.as_ref().map(|path| write_vtu(&analysis, path));
    if let Some(probe) = leaf {
        probe.result = Some(
            leaf_level(&analysis.coarse, probe.gauge).and_then(|coarse| {
                leaf_level(&analysis.refined, probe.gauge).map(|refined| [coarse, refined])
            }),
        );
    }
    let run = run_of(&analysis, auto, vtu, &named);
    if let Convergence::Converged(told) = &analysis.convergence {
        if let Some(t) =
            round_told_as_a_corner(backend, case.part, told, mesh_size, case.mesh.refinement)
        {
            let refused = too_coarse(&t, None, Box::new(run));
            return Ok(FemOutcome::Indeterminate(Box::new(refused)));
        }
    }
    Ok(match &analysis.convergence {
        Convergence::Converged(r) => FemOutcome::Measured(Box::new(FemReport {
            case: analysis.case.clone(),
            max_von_mises: extremum(&r.max_von_mises),
            max_interlayer: layer_peak(&r.max_interlayer),
            max_layer_normal: extremum(&r.max_layer_normal),
            max_layer_shear: extremum(&r.max_layer_shear),
            safety_factor: safety_factor(&r.safety_factor),
            max_deflection: extremum(&r.max_deflection),
            bound: match r.bound {
                Bound::Settled => FemBound::Settled,
                Bound::MeshLimitedUpperBound {
                    von_mises,
                    interlayer,
                    deflection,
                } => FemBound::MeshLimitedUpperBound {
                    von_mises,
                    interlayer,
                    deflection,
                },
            },
            changes: FemChanges {
                von_mises: r.changes.von_mises,
                interlayer: r.changes.interlayer,
                deflection: r.changes.deflection,
            },
            governing_edge: governing_edge(r.governing_edge),
            edge_peaks: edge_peaks(r, None),
            run,
            assembly: None,
        })),
        Convergence::NonConverged(nc) => {
            // Advice only: a kernel query that fails leaves the singularity hint.
            let peak_surface = (nc.quantity != Quantity::MaxDeflection)
                .then(|| {
                    backend
                        .surface_curvature_near(case.part, nc.location, analysis.refined.mesh_size)
                        .ok()
                })
                .flatten()
                .map(|(radius, sharp_reentrant_edge)| {
                    let base = settings.curvature.at(mesh_size, 1.0);
                    FemPeakSurface {
                        radius,
                        sharp_reentrant_edge,
                        elements_per_turn: base.map_or(0, |c| c.elements_per_turn),
                        min_element: base.map_or(0.0, |c| c.min_size),
                    }
                });
            FemOutcome::Indeterminate(Box::new(FemIndeterminate::NonConverged {
                quantity: quantity(nc.quantity),
                member: None,
                coarse: nc.coarse,
                refined: nc.refined,
                relative_change: nc.relative_change,
                tolerance: nc.tolerance,
                location: nc.location,
                peak_surface,
                run: Box::new(run),
            }))
        }
        Convergence::TooCoarse(t) => {
            FemOutcome::Indeterminate(Box::new(too_coarse(t, None, Box::new(run))))
        }
    })
}

/// A free-form hole whose few elements make sharp inner edges that the part itself does not have,
/// where one of these governs or is left out as a singular peak. ([`inner_rounds`] knows the radius
/// of the other faces.)
fn round_told_as_a_corner(
    backend: &mut OcctBackend,
    part: Handle,
    told: &Reported,
    mesh_size: f64,
    refinement: f64,
) -> Option<TooCoarse> {
    let governs = told
        .governing_edge
        .filter(|g| g.edge == SingularEdge::ReentrantCorner)
        .map(|_| told.safety_factor.location);
    let peaks = told
        .edge_peaks
        .iter()
        .filter(|p| p.edge == SingularEdge::ReentrantCorner)
        .map(|p| p.safety_factor.location);
    let curvature = CurvatureRefinement::default();
    let floor = curvature.min_size_fraction * mesh_size;
    let volume = backend.volume(part).ok()?;
    governs.into_iter().chain(peaks).find_map(|location| {
        let near = backend.surface_curvature_near(part, location, 0.5 * floor);
        let Ok((Some(radius), false)) = near else {
            return None;
        };
        let around = std::f64::consts::TAU * radius;
        let size = around / f64::from(curvature.elements_per_turn) / curvature.min_size_fraction;
        let small = around < GMSH_EDGES_PER_TURN * floor;
        (small && beside_free_form(backend, part, location, floor)).then(|| TooCoarse {
            cause: CoarseCause::InnerRound { radius },
            safety_factor: told.safety_factor.value,
            settled: told.settled(),
            utilization: 1.0 / told.safety_factor.value,
            location,
            needed: Vec::new(),
            remedy: Remedy::mesh_size(size, refinement * size, volume),
        })
    })
}

/// Whether an edge of a free-form face of `part` is within `reach` of `p`.
fn beside_free_form(backend: &mut OcctBackend, part: Handle, p: [f64; 3], reach: f64) -> bool {
    let Ok(brep) = backend.describe_brep(part) else {
        return false;
    };
    let free_form = |f: &&BrepFace| matches!(f.surface, BrepSurface::BSpline(_));
    let faces = brep.faces.iter().filter(free_form);
    let mut edges = faces.flat_map(|f| &f.loops).flat_map(|l| &l.coedges);
    edges.any(|c| {
        let Some(edge) = brep.edges.get(c.edge) else {
            return false;
        };
        let near = |q: &[f64; 3]| {
            let d2: f64 = (0..3).map(|k| (q[k] - p[k]).powi(2)).sum();
            d2 <= reach * reach
        };
        points_on(edge, &brep, 0.5 * reach).iter().any(near)
    })
}

fn too_coarse(t: &TooCoarse, member: Option<String>, run: Box<FemRun>) -> FemIndeterminate {
    FemIndeterminate::TooCoarse {
        cause: match t.cause {
            CoarseCause::InfillBehindWall => FemCoarseCause::InfillBehindWall,
            CoarseCause::InnerRound { radius } => FemCoarseCause::InnerRound { radius },
            CoarseCause::BetweenEdges { gap } => FemCoarseCause::BetweenEdges { gap },
        },
        member,
        safety_factor: t.safety_factor,
        settled: t.settled,
        location: t.location,
        remedy: match t.remedy {
            Remedy::MeshSize { size, tetrahedra } => FemRemedy::MeshSize { size, tetrahedra },
            Remedy::Tetrahedra(n) => FemRemedy::Tetrahedra(n),
            Remedy::Time => FemRemedy::Time,
        },
        run,
    }
}

/// Measure the outer-fibre bending strain over a pair of finite gauge
/// lines at quarter-thickness. Small axial membrane strain is checked
/// independently. Extrapolate the nominal bending moment to the root.
fn leaf_level(level: &Solution, gauge: FemLeafGauge) -> GeometryResult<FemLeafLevel> {
    let [lo, hi] = gauge.stations();
    let mut bending = Vec::new();
    for y in [-gauge.width / 4.0, 0.0, gauge.width / 4.0] {
        let axial = |z| -> Option<_> {
            let a = level.field.displacement_in_straight_tet([lo, y, z])?;
            let b = level.field.displacement_in_straight_tet([hi, y, z])?;
            Some((b[0] - a[0]) / (hi - lo))
        };
        let z = gauge.thickness / 4.0;
        let [Some(a), Some(b)] = [-z, z].map(axial) else {
            return Err(GeometryError::new(
                "the printed leaf mesh does not resolve both gauge planes",
            ));
        };
        let moment_strain = b - a;
        if !moment_strain.is_finite() || moment_strain <= 0.0 || (a + b).abs() > 0.2 * moment_strain
        {
            return Err(GeometryError::new(
                "the printed leaf gauge does not show dominant bending",
            ));
        }
        bending.push(moment_strain);
    }
    let mean = bending.iter().sum::<f64>() / 3.0;
    if mean == 0.0 || bending.iter().any(|e| (e - mean).abs() > 0.20 * mean.abs()) {
        return Err(GeometryError::new(
            "the printed leaf gauge strain is uneven across its width",
        ));
    }
    Ok(FemLeafLevel {
        root_strain: mean.abs() * gauge.length / (gauge.length - (lo + hi) / 2.0),
        deflection: level.max_deflection.value,
        observed_safety_factor: level.safety_factor.value,
    })
}

/// Run an ASSEMBLY case on the OCCT backend (the body of
/// [`GeometryBackend::structural_assembly`]): the same region rule as [`structural`]
/// over every member's surface (a region's exact overlap is the sum over the members, and
/// each member's share is checked on its own on both levels), each member's STEP meshed
/// on its own, `datum_fem::assembly` joining them.
pub(crate) fn structural_assembly(
    backend: &mut OcctBackend,
    case: &FemAssemblyCase,
) -> GeometryResult<FemOutcome> {
    if let Err(invalid) = case.precheck() {
        return Ok(FemOutcome::Invalid(invalid));
    }
    let mut volume_total = 0.0;
    let mut area_total = 0.0;
    for m in &case.members {
        let v = backend.volume(m.part)?;
        if v <= 0.0 {
            return Ok(FemOutcome::Invalid(FemInvalid::InvalidInput {
                what: format!(
                    "member `{}` has no volume (it is not a solid): FEM needs closed solids",
                    m.name
                ),
            }));
        }
        volume_total += v;
        area_total += backend.surface_area(m.part)?;
    }
    let regions: Vec<(FemRegionKind, &str, Handle)> = case
        .fixtures
        .iter()
        .map(|f| (FemRegionKind::Fixture, f.name.as_str(), f.region))
        .chain(
            case.forces
                .iter()
                .map(|f| (FemRegionKind::Force, f.name.as_str(), f.region)),
        )
        .collect();
    for &(kind, name, region) in &regions {
        backend.volume(region)?;
        if let Err(e) = backend.classify_points(region, &[[0.0; 3]], FEM_REGION_TOLERANCE) {
            return Ok(FemOutcome::Invalid(FemInvalid::BadRegion {
                kind,
                name: name.to_string(),
                detail: e.message,
            }));
        }
    }
    // Exact overlap: per member (each member's share is checked against its selection),
    // the sum over the members; the overlap box their union.
    let mut overlaps: Vec<(Handle, f64, Option<BBox>)> = Vec::new();
    let mut member_overlaps: Vec<(Handle, Vec<f64>)> = Vec::new();
    for &(kind, name, region) in &regions {
        if overlaps.iter().any(|(h, _, _)| *h == region) {
            continue;
        }
        let mut area = 0.0;
        let mut bbox: Option<BBox> = None;
        let mut per_member = Vec::with_capacity(case.members.len());
        for m in &case.members {
            let (a, b) = backend.region_overlap(m.part, region).map_err(|e| {
                GeometryError::new(format!(
                    "structural: {} region `{name}` on member `{}`: {}",
                    kind.label(),
                    m.name,
                    e.message
                ))
            })?;
            area += a;
            per_member.push(a);
            if let Some(b) = b {
                bbox = Some(match bbox {
                    None => b,
                    Some(o) => BBox {
                        min: [0usize, 1, 2].map(|k| o.min[k].min(b.min[k])),
                        max: [0usize, 1, 2].map(|k| o.max[k].max(b.max[k])),
                    },
                });
            }
        }
        overlaps.push((region, area, bbox));
        member_overlaps.push((region, per_member));
    }
    for &(kind, name, region) in &regions {
        let empty = overlaps
            .iter()
            .find(|(h, _, _)| *h == region)
            .is_none_or(|&(_, a, b)| a <= EMPTY_OVERLAP_AREA || b.is_none());
        if empty {
            return Ok(FemOutcome::Invalid(FemInvalid::EmptyRegion {
                kind,
                name: name.to_string(),
            }));
        }
    }
    let exact_area = |h: Handle| {
        overlaps
            .iter()
            .find(|(r, _, _)| *r == h)
            .map(|&(_, a, _)| a)
            .unwrap_or(0.0)
    };

    let tools = match backend.fem.tools() {
        Ok(t) => t,
        Err(e) => return Ok(map_error(e)),
    };
    let config = backend.fem.config().clone();
    let dir = scratch(&config)?;
    let mut geometries = Vec::with_capacity(case.members.len());
    for m in &case.members {
        geometries.push(Geometry::Step(step_bytes(
            backend,
            m.part,
            dir.path(),
            "part.step",
        )?));
    }
    let mut keys: Vec<(String, Handle)> = Vec::new();
    for &(_, _, region) in &regions {
        if keys.iter().any(|(_, h)| *h == region) {
            continue;
        }
        let bytes = step_bytes(backend, region, dir.path(), "region.step")?;
        let key = format!(
            "{REGION_RULE};code={FEM_SOURCE_HASH};tol={FEM_REGION_TOLERANCE:e};sha256={}",
            hex(&Sha256::digest(&bytes))
        );
        keys.push((key, region));
    }
    drop(dir);
    let key_of = |h: Handle| {
        keys.iter()
            .find(|(_, r)| *r == h)
            .map(|(k, _)| k.clone())
            .unwrap_or_default()
    };
    let mut load = LoadCase::new(case.name.clone());
    for f in &case.fixtures {
        load = load.fix(f.name.clone(), FacetSelector::external(key_of(f.region)));
    }
    for f in &case.forces {
        load = load.force(
            f.name.clone(),
            FacetSelector::external(key_of(f.region)),
            f.force,
        );
    }
    let deflection = 0.1 * closed_gap(case.contact_distance);
    let mut surfaces: Vec<Vec<[[f64; 3]; 3]>> = Vec::with_capacity(case.members.len());
    for m in &case.members {
        let mesh = backend.triangulate(m.part, deflection).map_err(|e| {
            GeometryError::new(format!(
                "structural: the surface of member `{}`: {}",
                m.name, e.message
            ))
        })?;
        let corner = |i: u32| mesh.positions[i as usize];
        surfaces.push(mesh.tris.iter().map(|t| t.map(corner)).collect());
    }
    let materials: Vec<Material> = case
        .members
        .iter()
        .map(|m| Material {
            name: m.material.name.clone(),
            youngs_modulus: m.material.youngs_modulus,
            poisson_ratio: m.material.poisson_ratio,
            tensile_strength_xy: m.material.tensile_strength_xy,
            tensile_strength_z: m.material.tensile_strength_z,
        })
        .collect();
    let prints: Vec<PrintModel> = case
        .members
        .iter()
        .map(|m| PrintModel {
            perimeters: m.print.perimeters,
            line_width: m.print.line_width,
            infill: m.print.infill,
            infill_exponent: m.print.infill_exponent,
            build_axis: m.print.build_axis,
        })
        .collect();
    let (mesh_size, auto) = match case.mesh.size {
        Some(h) => (h, false),
        None => {
            if !(volume_total > 0.0 && area_total > 0.0) {
                return Err(GeometryError::new(
                    "structural: cannot size the mesh of members without volume / area",
                ));
            }
            let wall = volume_total / area_total;
            let budget = case.limits.element_cap as f64 * 0.5 * case.mesh.refinement.powi(3);
            let floor = (AUTO_TETS_PER_CUBIC_SIZE * volume_total / budget.max(1.0)).cbrt();
            (round_sig(wall.max(floor), 3), true)
        }
    };
    let local_sizes: Vec<LocalSize> = overlaps
        .iter()
        .filter_map(|&(_, _, bbox)| {
            let b = bbox?;
            let mut ext = [0usize, 1, 2].map(|k| b.max[k] - b.min[k]);
            ext.sort_by(|a, b| b.total_cmp(a));
            let size = round_sig(ext[1] / REGION_ELEMENTS_ACROSS, 3);
            (size > 0.0 && size < mesh_size).then(|| LocalSize {
                min: [0usize, 1, 2].map(|k| b.min[k] - size),
                max: [0usize, 1, 2].map(|k| b.max[k] + size),
                size,
            })
        })
        .collect();
    let mut rounds = Vec::new();
    for (body, m) in case.members.iter().enumerate() {
        rounds.extend(inner_rounds(backend, m.part, body, mesh_size));
    }
    let settings = Settings {
        mesh_size,
        local_sizes,
        curvature: CurvatureRefinement::default(),
        inner_rounds: rounds,
        limits: Limits {
            element_cap: case.limits.element_cap,
            spend_cap: case.limits.spend_cap,
            timeout: case.limits.timeout,
        },
        convergence: ConvergencePolicy {
            refinement: case.mesh.refinement,
            stress_tolerance: DEFAULT_STRESS_TOLERANCE,
            deflection_tolerance: DEFAULT_DEFLECTION_TOLERANCE,
        },
        exclusion: FixtureExclusion::MeshSize,
    };
    let bodies: Vec<Body<'_>> = case
        .members
        .iter()
        .enumerate()
        .map(|(i, m)| Body {
            name: &m.name,
            geometry: &geometries[i],
            material: &materials[i],
            print: &prints[i],
            surface: &surfaces[i],
        })
        .collect();
    let fasteners: Vec<Fastener> = case
        .fasteners
        .iter()
        .map(|f| Fastener {
            name: f.name.clone(),
            kind: match f.kind {
                FemFastenerKind::PrintedScrew { screw, receiver } => {
                    FastenerKind::PrintedScrew { screw, receiver }
                }
                FemFastenerKind::Bolt {
                    head,
                    base,
                    stiffness,
                    head_radius,
                    hole_radius,
                    head_offset,
                } => FastenerKind::Bolt {
                    head,
                    base,
                    stiffness,
                    head_radius,
                    hole_radius,
                    head_offset,
                },
            },
            origin: f.origin,
            axis: f.axis,
            engaged: f.engaged,
            radius: f.radius,
            tie_tolerance: f.tie_tolerance,
            preload: f.preload,
        })
        .collect();
    let problem = AssemblyProblem {
        bodies,
        case: &load,
        interface: match case.interface {
            FemInterfaceModel::Contact { friction } => InterfaceModel::Contact { friction },
            FemInterfaceModel::Tied => InterfaceModel::Tied,
        },
        bonded: case.bonded.clone(),
        joined: case.joined.clone(),
        fasteners,
        contact_distance: case.contact_distance,
    };
    let mut engine = Engine::new(tools)
        .keep_work_dirs(config.keep_work_dirs)
        .cache_fields(case.vtu.is_some());
    if let Some(root) = &config.work_root {
        engine = engine.with_work_root(root.clone());
    }
    if let Some(dir) = &config.cache_dir {
        let mut cache = ResultCache::new(dir.clone());
        if let Some(max) = config.cache_max_bytes {
            cache = cache.with_max_bytes(max);
        }
        engine = engine.with_cache(cache);
    }
    let mut classifier = RegionClassifier {
        backend,
        regions: &keys,
    };
    let analysis = match engine.analyze_assembly_with(&problem, &settings, &mut classifier) {
        Ok(a) => a,
        Err(FemError::EmptySelection { kind, name }) => {
            let region = match kind {
                RegionKind::Fixture => case
                    .fixtures
                    .iter()
                    .find(|f| f.name == name)
                    .map(|f| f.region),
                RegionKind::Force => case
                    .forces
                    .iter()
                    .find(|f| f.name == name)
                    .map(|f| f.region),
            };
            return Ok(FemOutcome::Indeterminate(Box::new(
                FemIndeterminate::RegionUnderResolved {
                    kind: region_kind(kind),
                    name,
                    member: None,
                    exact_area: region.map(exact_area).unwrap_or(0.0),
                    selected_area: None,
                    mesh_size,
                },
            )));
        }
        Err(e) => return Ok(map_error(e)),
    };
    let named = |kind: FemRegionKind, name: &str| match kind {
        FemRegionKind::Fixture => case
            .fixtures
            .iter()
            .find(|f| f.name == name)
            .map(|f| exact_area(f.region)),
        FemRegionKind::Force => case
            .forces
            .iter()
            .find(|f| f.name == name)
            .map(|f| exact_area(f.region)),
    };
    for level in [&analysis.coarse, &analysis.refined] {
        let selected = level
            .fixtures
            .iter()
            .map(|f| (FemRegionKind::Fixture, &f.name, f.area))
            .chain(
                level
                    .forces
                    .iter()
                    .map(|f| (FemRegionKind::Force, &f.name, f.area)),
            );
        for (kind, name, area) in selected {
            let exact = named(kind, name).unwrap_or(0.0);
            if exact > 0.0 && ((area - exact) / exact).abs() > REGION_AREA_TOLERANCE {
                return Ok(FemOutcome::Indeterminate(Box::new(
                    FemIndeterminate::RegionUnderResolved {
                        kind,
                        name: name.clone(),
                        member: None,
                        exact_area: exact,
                        selected_area: Some(area),
                        mesh_size: level.mesh_size,
                    },
                )));
            }
        }
    }
    // …and PER MEMBER: a member's share the mesh misses (a narrow strip between the
    // sample points next to a large face on another member) is no load / support on that
    // member, whatever the sum says — the same failure as the whole region's.
    let region_handles: Vec<Handle> = case
        .fixtures
        .iter()
        .map(|f| f.region)
        .chain(case.forces.iter().map(|f| f.region))
        .collect();
    for level in [&analysis.coarse, &analysis.refined] {
        if let Some(i) = member_coverage(level, &region_handles, &member_overlaps, case) {
            return Ok(FemOutcome::Indeterminate(Box::new(i)));
        }
    }
    let vtu = case.vtu.as_ref().map(|path| {
        let mut error = None;
        if let Some(parent) = path.parent().filter(|p| !p.as_os_str().is_empty()) {
            if let Err(e) = std::fs::create_dir_all(parent) {
                error = Some(format!("cannot create {}: {e}", parent.display()));
            }
        }
        if error.is_none() {
            match analysis.refined.combined() {
                Some(s) if s.has_field() => {
                    if let Err(e) = datum_fem::write_vtu(&s, path) {
                        error = Some(e.to_string());
                    }
                }
                _ => error = Some("the result came from the cache without its fields".into()),
            }
        }
        FemVtu {
            path: path.to_path_buf(),
            error,
        }
    });
    let level_of = |s: &AssemblySolution| FemLevel {
        mesh_size: s.mesh_size,
        nodes: s.nodes,
        elements: s.elements,
        shell_elements: s.bodies.iter().map(|b| b.shell_elements).sum(),
        infill_elements: s.bodies.iter().map(|b| b.infill_elements).sum(),
        mixed_elements: s.bodies.iter().map(|b| b.mixed_elements).sum(),
        excluded_nodes: s.bodies.iter().map(|b| b.excluded_nodes).sum(),
        max_deflection: s.max_deflection().map_or(0.0, |(_, e)| e.value),
        timings: FemTimings {
            mesh: s.timings.mesh,
            setup: s.timings.setup,
            solve: s.timings.solve,
            post: s.timings.post,
        },
    };
    let run = FemRun {
        coarse: level_of(&analysis.coarse),
        refined: level_of(&analysis.refined),
        auto_mesh_size: auto,
        finer_mesh_size: analysis.finer,
        deflects_more: analysis.deflects_more,
        exclusion_distance: analysis
            .refined
            .bodies
            .first()
            .map_or(0.0, |b| b.exclusion_distance),
        fixtures: analysis
            .refined
            .fixtures
            .iter()
            .map(|f| FemFixtureReport {
                name: f.name.clone(),
                facets: f.facets,
                nodes: f.nodes,
                area: f.area,
                exact_area: named(FemRegionKind::Fixture, &f.name).unwrap_or(0.0),
            })
            .collect(),
        forces: analysis
            .refined
            .forces
            .iter()
            .map(|f| FemForceReport {
                name: f.name.clone(),
                facets: f.facets,
                area: f.area,
                exact_area: named(FemRegionKind::Force, &f.name).unwrap_or(0.0),
                requested: f.requested,
                applied: f.applied,
                fixture_share: f.fixture_share,
            })
            .collect(),
        gmsh_version: analysis.gmsh_version.clone(),
        solver_version: analysis.solver_version.clone(),
        solver_work: analysis.solver_work.clone(),
        elapsed: analysis.elapsed,
        from_cache: analysis.from_cache,
        vtu,
        cache_warning: analysis.cache_warning.clone(),
    };
    if let AssemblyConvergence::Converged(rep) = &analysis.convergence {
        for (m, told) in case.members.iter().zip(&rep.bodies) {
            if let Some(t) =
                round_told_as_a_corner(backend, m.part, told, mesh_size, case.mesh.refinement)
            {
                let refused = too_coarse(&t, Some(m.name.clone()), Box::new(run));
                return Ok(FemOutcome::Indeterminate(Box::new(refused)));
            }
        }
    }
    match &analysis.convergence {
        AssemblyConvergence::Converged(rep) => Ok(FemOutcome::Measured(Box::new(assembly_report(
            &analysis, rep, run,
        )))),
        AssemblyConvergence::NonConverged { body, detail: nc } => {
            let peak_surface = body
                .filter(|_| {
                    nc.quantity != Quantity::MaxDeflection && nc.quantity != Quantity::JointGap
                })
                .and_then(|b| case.members.get(b))
                .and_then(|m| {
                    backend
                        .surface_curvature_near(m.part, nc.location, analysis.refined.mesh_size)
                        .ok()
                })
                .map(|(radius, sharp_reentrant_edge)| {
                    let base = settings.curvature.at(mesh_size, 1.0);
                    FemPeakSurface {
                        radius,
                        sharp_reentrant_edge,
                        elements_per_turn: base.map_or(0, |c| c.elements_per_turn),
                        min_element: base.map_or(0.0, |c| c.min_size),
                    }
                });
            Ok(FemOutcome::Indeterminate(Box::new(
                FemIndeterminate::NonConverged {
                    quantity: quantity(nc.quantity),
                    member: body
                        .and_then(|b| case.members.get(b))
                        .map(|m| m.name.clone()),
                    coarse: nc.coarse,
                    refined: nc.refined,
                    relative_change: nc.relative_change,
                    tolerance: nc.tolerance,
                    location: nc.location,
                    peak_surface,
                    run: Box::new(run),
                },
            )))
        }
        AssemblyConvergence::TooCoarse { body, detail } => {
            let member = case.members.get(*body).map(|m| m.name.clone());
            Ok(FemOutcome::Indeterminate(Box::new(too_coarse(
                detail,
                member,
                Box::new(run),
            ))))
        }
    }
}

/// The first region share of one member that level `level` does not resolve: a member
/// whose exact overlap with a region is positive (above [`EMPTY_OVERLAP_AREA`]) but whose
/// selected area is off it by more than [`REGION_AREA_TOLERANCE`] (nothing selected
/// included) — [`FemIndeterminate::RegionUnderResolved`] naming the member. `regions`
/// holds the region handles in the level's order (fixtures, then forces);
/// `member_overlaps` each region's exact overlap per member.
fn member_coverage(
    level: &AssemblySolution,
    regions: &[Handle],
    member_overlaps: &[(Handle, Vec<f64>)],
    case: &FemAssemblyCase,
) -> Option<FemIndeterminate> {
    let internal = |what: &str| {
        Some(FemIndeterminate::Failed {
            detail: format!("internal: the per-member region coverage {what}"),
        })
    };
    if level.region_areas.len() != regions.len() {
        return internal("does not list every region");
    }
    for (ra, region) in level.region_areas.iter().zip(regions) {
        let Some(exact) = member_overlaps
            .iter()
            .find(|(h, _)| h == region)
            .map(|(_, v)| v.as_slice())
        else {
            return internal("has no exact overlap of a region");
        };
        if exact.len() != ra.per_body.len() {
            return internal("does not list every member");
        }
        for (m, (&ex, &sel)) in exact.iter().zip(&ra.per_body).enumerate() {
            if ex > EMPTY_OVERLAP_AREA && ((sel - ex) / ex).abs() > REGION_AREA_TOLERANCE {
                return Some(FemIndeterminate::RegionUnderResolved {
                    kind: region_kind(ra.kind),
                    name: ra.name.clone(),
                    member: case.members.get(m).map(|mm| mm.name.clone()),
                    exact_area: ex,
                    selected_area: (sel > 0.0).then_some(sel),
                    mesh_size: level.mesh_size,
                });
            }
        }
    }
    None
}

fn quantity(q: Quantity) -> FemQuantity {
    match q {
        Quantity::MaxVonMises => FemQuantity::MaxVonMises,
        Quantity::MaxInterlayer => FemQuantity::MaxInterlayer,
        Quantity::MaxDeflection => FemQuantity::MaxDeflection,
        Quantity::JointGap => FemQuantity::JointGap,
    }
}

fn bound(b: Bound) -> FemBound {
    match b {
        Bound::Settled => FemBound::Settled,
        Bound::MeshLimitedUpperBound {
            von_mises,
            interlayer,
            deflection,
        } => FemBound::MeshLimitedUpperBound {
            von_mises,
            interlayer,
            deflection,
        },
    }
}

/// The [`FemReport`] of a converged assembly: the headline fields the governing
/// member's (stresses, safety factor) and the whole's (deflection); per member / joint /
/// fastener the details, each the envelope of both levels.
fn assembly_report(a: &AssemblyAnalysis, rep: &AssemblyReported, run: FemRun) -> FemReport {
    let members: Vec<FemMemberReport> = rep
        .bodies
        .iter()
        .enumerate()
        .map(|(i, r)| FemMemberReport {
            name: a.bodies.get(i).cloned().unwrap_or_default(),
            max_von_mises: extremum(&r.max_von_mises),
            max_interlayer: layer_peak(&r.max_interlayer),
            safety_factor: safety_factor(&r.safety_factor),
            governing_edge: governing_edge(r.governing_edge),
            max_deflection: extremum(&r.max_deflection),
            bound: bound(r.bound),
        })
        .collect();
    let g = &rep.bodies[rep.governing];
    // The assembly's peak stresses (over every member).
    let max_vm = rep
        .bodies
        .iter()
        .map(|r| r.max_von_mises)
        .fold(
            g.max_von_mises,
            |m, e| if e.value > m.value { e } else { m },
        );
    let max_il = rep
        .bodies
        .iter()
        .map(|r| r.max_interlayer)
        .fold(
            g.max_interlayer,
            |m, e| if e.value > m.value { e } else { m },
        );
    let fasteners = a
        .refined
        .fasteners
        .iter()
        .enumerate()
        .map(|(k, f)| {
            let c = a.coarse.fasteners.get(k);
            let max = |x: Option<f64>, y: Option<f64>| match (x, y) {
                (Some(x), Some(y)) => Some(x.max(y)),
                (x, None) => x,
                (None, y) => y,
            };
            FemFastenerReport {
                name: f.name.clone(),
                preload_target: f.preload_target,
                preload: f.preload,
                force: max(f.force, c.and_then(|c| c.force)),
                note: f.note.clone(),
            }
        })
        .collect();
    FemReport {
        case: a.case.clone(),
        max_von_mises: extremum(&max_vm),
        max_interlayer: layer_peak(&max_il),
        max_layer_normal: extremum(&g.max_layer_normal),
        max_layer_shear: extremum(&g.max_layer_shear),
        safety_factor: safety_factor(&g.safety_factor),
        max_deflection: extremum(&rep.max_deflection),
        bound: bound(rep.bound),
        changes: FemChanges {
            von_mises: g.changes.von_mises,
            interlayer: g.changes.interlayer,
            deflection: g.changes.deflection,
        },
        governing_edge: governing_edge(g.governing_edge),
        edge_peaks: rep
            .bodies
            .iter()
            .enumerate()
            .flat_map(|(i, r)| edge_peaks(r, Some(a.bodies.get(i).map_or("?", String::as_str))))
            .collect(),
        run,
        assembly: Some(Box::new(FemAssemblyReport {
            members,
            governing: rep.governing,
            deflection_member: rep.deflection_body,
            joint_gap: rep.joint_gap.as_ref().map(extremum),
            gaps_missed: rep.gaps_missed.clone(),
            joints: joint_reports(a),
            fasteners,
        })),
    }
}

/// The joints of the refined level, one for each two members: the sum of the areas of their places
/// and the largest gap, slip and pressure of any, on either level.
fn joint_reports(a: &AssemblyAnalysis) -> Vec<FemJointReport> {
    let mut joints: Vec<FemJointReport> = Vec::new();
    for i in &a.refined.interfaces {
        let same = |j: &FemJointReport| (j.a, j.b) == (i.a, i.b);
        match joints.iter_mut().find(|j| same(j)) {
            Some(j) => {
                j.area += i.area;
                j.exact_area += i.exact_area;
                j.closed_area += i.closed_area;
            }
            None => joints.push(FemJointReport {
                a: i.a,
                b: i.b,
                tied: i.tied,
                area: i.area,
                exact_area: i.exact_area,
                closed_area: i.closed_area,
                max_gap: None,
                max_slip: 0.0,
                max_pressure: 0.0,
            }),
        }
    }
    for j in &mut joints {
        for i in a.coarse.interfaces.iter().chain(&a.refined.interfaces) {
            if (j.a, j.b) == (i.a, i.b) {
                j.max_slip = j.max_slip.max(i.max_slip);
                j.max_pressure = j.max_pressure.max(i.max_pressure);
            }
        }
    }
    for g in joint_gaps(&a.coarse, &a.refined) {
        let gap = extremum(&g.envelope());
        for j in joints.iter_mut().filter(|j| (j.a, j.b) == g.bodies) {
            if j.max_gap.as_ref().is_none_or(|m| gap.value > m.value) {
                j.max_gap = Some(gap);
            }
        }
    }
    joints
}

/// Write the refined level's fields to `path` (parent directories created).
fn write_vtu(analysis: &Analysis, path: &Path) -> FemVtu {
    let mut error = None;
    if let Some(parent) = path.parent().filter(|p| !p.as_os_str().is_empty()) {
        if let Err(e) = std::fs::create_dir_all(parent) {
            error = Some(format!("cannot create {}: {e}", parent.display()));
        }
    }
    if error.is_none() && !analysis.refined.has_field() {
        error = Some("the result came from the cache without its fields".to_string());
    }
    if error.is_none() {
        if let Err(e) = datum_fem::write_vtu(&analysis.refined, path) {
            error = Some(e.to_string());
        }
    }
    FemVtu {
        path: path.to_path_buf(),
        error,
    }
}

fn zone(z: Zone) -> FemZone {
    match z {
        Zone::Shell => FemZone::Shell,
        Zone::Infill => FemZone::Infill,
    }
}

fn mode(d: StressDirection) -> FemStressMode {
    match d {
        StressDirection::InPlane => FemStressMode::InPlane,
        StressDirection::LayerNormal => FemStressMode::LayerNormal,
        StressDirection::LayerShear => FemStressMode::LayerShear,
    }
}

fn extremum(e: &Extremum) -> FemExtremum {
    FemExtremum {
        value: e.value,
        location: e.location,
        zone: e.zone.map(zone),
    }
}

fn layer_peak(p: &LayerPeak) -> FemLayerPeak {
    FemLayerPeak {
        value: p.value,
        normal: p.normal,
        shear: p.shear,
        location: p.location,
        zone: zone(p.zone),
        mode: mode(p.mode()),
    }
}

fn safety_factor(s: &SafetyFactor) -> FemSafetyFactor {
    FemSafetyFactor {
        value: s.value,
        location: s.location,
        zone: zone(s.zone),
        mode: mode(s.direction),
        stress: s.stress,
        strength: s.strength,
    }
}

fn edge_kind(e: datum_fem::SingularEdge) -> FemEdgeKind {
    match e {
        datum_fem::SingularEdge::FixtureRim => FemEdgeKind::FixtureRim,
        datum_fem::SingularEdge::JointRim => FemEdgeKind::JointRim,
        datum_fem::SingularEdge::ReentrantCorner => FemEdgeKind::ReentrantCorner,
    }
}

fn governing_edge(g: Option<datum_fem::GoverningEdge>) -> Option<FemGoverningEdge> {
    g.map(|g| FemGoverningEdge {
        edge: edge_kind(g.edge),
        hot_spot: g.hot_spot,
    })
}

/// The singular edge peaks of one part / member (`member`: its name in an assembly).
fn edge_peaks(r: &Reported, member: Option<&str>) -> Vec<FemEdgePeak> {
    r.edge_peaks
        .iter()
        .map(|p| FemEdgePeak {
            member: member.map(str::to_string),
            edge: edge_kind(p.edge),
            safety_factor: safety_factor(&p.safety_factor),
            growth: p.growth,
        })
        .collect()
}

fn level(s: &Solution) -> FemLevel {
    FemLevel {
        mesh_size: s.mesh_size,
        nodes: s.nodes,
        elements: s.elements,
        shell_elements: s.shell_elements,
        infill_elements: s.infill_elements,
        mixed_elements: s.mixed_elements,
        excluded_nodes: s.excluded_nodes,
        max_deflection: s.max_deflection.value,
        timings: FemTimings {
            mesh: s.timings.mesh,
            setup: s.timings.setup,
            solve: s.timings.solve,
            post: s.timings.post,
        },
    }
}

fn run_of(
    a: &Analysis,
    auto_mesh_size: bool,
    vtu: Option<FemVtu>,
    exact: &dyn Fn(FemRegionKind, &str) -> Option<f64>,
) -> FemRun {
    FemRun {
        coarse: level(&a.coarse),
        refined: level(&a.refined),
        auto_mesh_size,
        finer_mesh_size: a.finer,
        deflects_more: a.deflects_more,
        exclusion_distance: a.refined.exclusion_distance,
        fixtures: a
            .refined
            .fixtures
            .iter()
            .map(|f| FemFixtureReport {
                name: f.name.clone(),
                facets: f.facets,
                nodes: f.nodes,
                area: f.area,
                exact_area: exact(FemRegionKind::Fixture, &f.name).unwrap_or(0.0),
            })
            .collect(),
        forces: a
            .refined
            .forces
            .iter()
            .map(|f| FemForceReport {
                name: f.name.clone(),
                facets: f.facets,
                area: f.area,
                exact_area: exact(FemRegionKind::Force, &f.name).unwrap_or(0.0),
                requested: f.requested,
                applied: f.applied,
                fixture_share: f.fixture_share,
            })
            .collect(),
        gmsh_version: a.gmsh_version.clone(),
        solver_version: a.solver_version.clone(),
        solver_work: a.solver_work.clone(),
        elapsed: a.elapsed,
        from_cache: a.from_cache,
        vtu,
        cache_warning: a.cache_warning.clone(),
    }
}

fn region_kind(k: RegionKind) -> FemRegionKind {
    match k {
        RegionKind::Fixture => FemRegionKind::Fixture,
        RegionKind::Force => FemRegionKind::Force,
    }
}

fn tool(t: ToolKind) -> FemTool {
    match t {
        ToolKind::Gmsh => FemTool::Gmsh,
    }
}

/// Map every `datum-fem` failure to the outcome lattice: "could not measure" ⇒
/// INDETERMINATE, a defect of the supplied case ⇒ INVALID (exhaustive: a new
/// `FemError` variant must be classified here).
pub(crate) fn map_error(e: FemError) -> FemOutcome {
    let message = e.to_string();
    let indeterminate = |i: FemIndeterminate| FemOutcome::Indeterminate(Box::new(i));
    match e {
        FemError::ToolNotFound {
            tool: t,
            searched,
            hint,
        } => indeterminate(FemIndeterminate::ToolMissing {
            tool: tool(t),
            searched,
            hint: hint.to_string(),
        }),
        FemError::ToolUnusable {
            tool: t,
            path,
            detail,
        } => indeterminate(FemIndeterminate::ToolUnusable {
            tool: tool(t),
            path,
            detail,
            hint: INSTALL_HINT.to_string(),
        }),
        FemError::Timeout { stage, limit } => indeterminate(FemIndeterminate::Timeout {
            stage: match stage {
                Stage::VersionProbe => FemStage::VersionProbe,
                Stage::Mesh => FemStage::Mesh,
                Stage::Solve => FemStage::Solve,
            },
            limit,
        }),
        FemError::ElementCapExceeded {
            count,
            cap,
            estimated,
        } => indeterminate(FemIndeterminate::ElementCap {
            count,
            cap,
            estimated,
        }),
        FemError::MeshFailed { detail } => indeterminate(FemIndeterminate::MeshFailed { detail }),
        FemError::SolverFailed { detail } => {
            indeterminate(FemIndeterminate::SolverFailed { detail })
        }
        FemError::Parse { .. }
        | FemError::Io { .. }
        | FemError::Cache { .. }
        | FemError::Export { .. }
        | FemError::SelectorFailed { .. } => {
            indeterminate(FemIndeterminate::Failed { detail: message })
        }
        FemError::InvalidInput { what } => FemOutcome::Invalid(FemInvalid::InvalidInput { what }),
        FemError::EmptySelection { kind, name } => FemOutcome::Invalid(FemInvalid::EmptyRegion {
            kind: region_kind(kind),
            name,
        }),
        FemError::NoFixture => FemOutcome::Invalid(FemInvalid::NoFixture),
        FemError::NoLoad => FemOutcome::Invalid(FemInvalid::NoLoad),
        FemError::LoadAbsorbedByFixture {
            name,
            applied_fraction,
        } => FemOutcome::Invalid(FemInvalid::LoadAbsorbedByFixture {
            name,
            applied_fraction,
        }),
        FemError::Unconstrained {
            component,
            elements,
            location,
        } => FemOutcome::Invalid(FemInvalid::Unconstrained {
            component,
            elements,
            location,
        }),
        FemError::ExclusionCoversModel { distance } => {
            FemOutcome::Invalid(FemInvalid::ExclusionCoversModel { distance })
        }
        FemError::Fastener { name, detail } => {
            FemOutcome::Invalid(FemInvalid::Fastener { name, detail })
        }
        FemError::ContactNotConverged { detail } => {
            indeterminate(FemIndeterminate::ContactNotConverged { detail })
        }
        FemError::PreloadNotApplied {
            name,
            detail,
            mesh_size,
        } => indeterminate(FemIndeterminate::PreloadNotApplied {
            fastener: name,
            detail,
            mesh_size,
        }),
        FemError::JointUnderResolved { needed, .. } => {
            indeterminate(FemIndeterminate::JointMissed {
                detail: message,
                needed: Some(needed),
            })
        }
        FemError::JointOutOfReach { .. } => indeterminate(FemIndeterminate::JointMissed {
            detail: message,
            needed: None,
        }),
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn core_defaults_mirror_datum_fem() {
        use datum_core::geom::fem::*;
        assert_eq!(FEM_DEFAULT_REFINEMENT, datum_fem::DEFAULT_REFINEMENT);
        assert_eq!(FEM_DEFAULT_ELEMENT_CAP, datum_fem::DEFAULT_ELEMENT_CAP);
        assert_eq!(
            FEM_DEFLECTION_TOLERANCE,
            datum_fem::DEFAULT_DEFLECTION_TOLERANCE
        );
        assert_eq!(
            datum_core::fem_run::DEFAULT_FRICTION,
            datum_fem::assembly::DEFAULT_FRICTION
        );
        assert_eq!(FEM_DEFAULT_TIMEOUT, datum_fem::DEFAULT_TIMEOUT);
        assert_eq!(
            FEM_DEFAULT_INFILL_EXPONENT,
            datum_fem::DEFAULT_INFILL_STIFFNESS_EXPONENT
        );
    }

    #[test]
    fn a_tapered_hole_is_as_small_as_its_narrow_end() {
        // The radii, with the height of their points, of a hole in a plate of 20 × 20 × 4 mm that is
        // cut by a cone from z = 0 to `height`, for a mesh of 2 mm.
        let holes = |base: f64, top: f64, height: f64| {
            let mut b = OcctBackend::new();
            let plate = b.box3(20.0, 20.0, 4.0).unwrap();
            let cone = b.cone(base, top, height).unwrap();
            let cone = b.translate(cone, 10.0, 10.0, 0.0).unwrap();
            let part = b.cut(plate, cone).unwrap();
            let rounds = inner_rounds(&mut b, part, 3, 2.0);
            assert!(rounds.iter().all(|r| r.body == 3));
            let mut ends = Vec::new();
            for r in &rounds {
                let z = r.points[0][2];
                assert!(r.points.iter().all(|p| (p[2] - z).abs() < 1e-9), "{r:?}");
                ends.push((r.radius, z));
            }
            ends.sort_by(|a, b| a.0.total_cmp(&b.0));
            ends
        };
        let near = |found: Vec<(f64, f64)>, wanted: &[(f64, f64)]| {
            assert_eq!(found.len(), wanted.len(), "{found:?}");
            for (f, w) in found.iter().zip(wanted) {
                assert!(
                    (f.0 - w.0).abs() < 1e-6 && (f.1 - w.1).abs() < 1e-6,
                    "{found:?}"
                );
            }
        };
        // gmsh's eight edges are 0.5 mm long, the least at that mesh size, at 0.64 mm.
        near(holes(1.6, 0.2, 4.0), &[(0.1, 4.0)]);
        near(holes(1.0, 0.2, 4.0), &[(0.1, 4.0), (0.5, 0.0)]);
        // The tip of a drill has no radius.
        near(holes(1.0, 0.0, 2.0), &[(0.5, 0.0)]);
        near(holes(1.6, 0.0, 2.0), &[]);
    }

    #[test]
    fn the_region_code_hash_is_a_sha256() {
        assert_eq!(FEM_SOURCE_HASH.len(), 64);
        assert!(FEM_SOURCE_HASH.chars().all(|c| c.is_ascii_hexdigit()));
    }

    // Value: protects=a region's area is only compared, and printed as exact, where it is known: one
    // that could be measured but not said how well is an error (the case is INDETERMINATE), and a
    // region is only called empty when it is; fails_when=the error of the measure is dropped
    // between the shim and the case, or a tiny area whose last digits are open is an error instead
    // of an empty region; why_new=the overlap had no error; seam=overlap (the shim's record), since
    // the kernel measures every region of the tests and examples to 1e-12 of its area; no_claim=how
    // the area is measured (region_overlap.rs).
    #[test]
    fn a_region_area_that_is_not_known_closely_is_no_area() {
        let of = |area: f64, error: f64| overlap(&[area, error, 0.0, 0.0, 0.0, 1.0, 1.0, 1.0]);
        assert_eq!(of(188.5, 1e-10).unwrap().0, 188.5);
        assert!(of(188.5, 1e-10).unwrap().1.is_some());
        for error in [1e-3, f64::INFINITY, f64::NAN] {
            let e = of(188.5, error).expect_err("not known closely");
            assert!(e.message.contains("closely enough"), "{}", e.message);
        }
        assert_eq!(of(0.0, 0.0), Ok((0.0, None)));
        assert_eq!(of(1e-9, 1e-12), Ok((1e-9, None)));
        assert!(of(1e-9, 1e-3).is_err(), "it may not be empty");
        assert!(overlap(&[188.5, 1e-10, f64::NAN, 0.0, 0.0, 1.0, 1.0, 1.0]).is_err());
    }

    #[test]
    fn round_sig_is_three_significant_digits() {
        assert_eq!(round_sig(2.380952, 3), 2.38);
        assert_eq!(round_sig(0.0123456, 3), 0.0123);
        assert_eq!(round_sig(1234.5, 3), 1230.0);
    }

    #[test]
    fn every_fem_error_maps_to_the_lattice() {
        let ind = |e: FemError| matches!(map_error(e), FemOutcome::Indeterminate(_));
        let inv = |e: FemError| matches!(map_error(e), FemOutcome::Invalid(_));
        assert!(ind(FemError::ToolNotFound {
            tool: ToolKind::Gmsh,
            searched: "PATH".into(),
            hint: INSTALL_HINT,
        }));
        assert!(ind(FemError::Timeout {
            stage: Stage::Solve,
            limit: std::time::Duration::from_secs(1),
        }));
        assert!(ind(FemError::SelectorFailed {
            kind: RegionKind::Force,
            name: "tip".into(),
            detail: "x".into(),
        }));
        assert!(inv(FemError::NoFixture));
        assert!(inv(FemError::EmptySelection {
            kind: RegionKind::Fixture,
            name: "root".into(),
        }));
        assert!(inv(FemError::InvalidInput { what: "x".into() }));
        // The datum-fem split and ours agree.
        for e in [
            FemError::MeshFailed { detail: "x".into() },
            FemError::NoLoad,
            FemError::ExclusionCoversModel { distance: 1.0 },
            FemError::Cache { detail: "x".into() },
        ] {
            assert_eq!(e.is_indeterminate(), ind(e.clone()), "{e:?}");
        }
    }
}
