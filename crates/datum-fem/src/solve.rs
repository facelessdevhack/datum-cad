//! ## Stress recovery
//!
//! FieldCraft evaluates the stress tensor at the four integration points of each
//! C3D10; they are extrapolated linearly to its nodes. The nodal material
//! stress is `Σ σ_e / Σ (E_e / E)` over the sharing elements (see
//! [`crate::material`]).
//!
//! ## Strength checks (three modes)
//!
//! * **In-plane** ([`StressDirection::InPlane`]): von Mises of the material
//!   stress against the XY tensile strength.
//! * **Interlayer**: the traction on the layer plane (normal = build axis)
//!   splits into the normal stress `σn` and the in-plane shear `τ`; the
//!   interlayer equivalent stress `√(max(σn, 0)² + 3·τ²)` (von Mises form of
//!   the interface traction) is checked against the Z tensile strength. It is
//!   reported as [`StressDirection::LayerNormal`] when the tension term
//!   dominates (`σn² ≥ 3τ²`), else [`StressDirection::LayerShear`]. The shear
//!   allowable is thus `S_z / √3`: an assumption, no interlayer shear strength
//!   is cited for the generic FDM materials.
//!
//! ## Edge zones (singular-edge candidates)
//!
//! Three kinds of candidate edge are recognised ([`SingularEdge`]):
//!
//! * **fixture rims** — where an idealized all-DOF fixture ends on free surface;
//! * **joint rims** (assemblies) — where a contact / tied interface face or a
//!   fastener's tied thread zone / head bearing ends (the start of a thread's
//!   tie, a contact pair's boundary, a screw head's bearing edge);
//! * **sharp re-entrant edges** — concave boundary edges whose outward facet
//!   normals turn by more than [`REENTRANT_TURN_DEG`] (interior angle above
//!   240°: an unfilleted step, a dovetail root). A meshed fillet of at
//!   most 90° turns by at most about 45° between two facets, so it is judged like
//!   any stress; a hole or slot end on few facets (a hole of 0.4 mm radius at
//!   h = 1.6 mm) is taken for a sharp edge.
//!
//! The candidate edges of a kind that touch or come within about one exclusion
//! distance ([`FixtureExclusion`]) of each other are one EDGE GROUP: a fixture's
//! rim, one side of a joint face, one re-entrant corner. The nodes within that
//! distance of a group's edges are its EDGE ZONE ([`Solution::edge_zones`]);
//! [`crate::analysis`] decides which of them count. The clamp face interior is
//! evaluated like any other surface.

use std::collections::BTreeMap;
use std::path::PathBuf;
use std::time::{Duration, Instant};

use rayon::prelude::*;
use rstar::primitives::GeomWithData;
use rstar::RTree;

use crate::case::{resolve, FacetClassifier, FixtureReport, ForceReport, LoadCase};
use crate::error::FemError;
use crate::geom::{dot, norm, sub, Chains, SegmentIndex, TriangleIndex, Vec3};
use crate::material::{
    check as check_material, level_fraction, sub_tet_centroids, Material, PrintModel, Zone,
    SHELL_SAMPLES,
};
use crate::mesh::{
    count_tetrahedra, mesh_geometry, BoundaryFacet, CurvatureSizing, Geometry, LocalSize,
    MeshOptions, TetMesh,
};
use crate::settled::Estimate;
use crate::tools::Toolchain;

/// Default cap on tetrahedra per mesh (A4; the plan's estimated value).
pub const DEFAULT_ELEMENT_CAP: u64 = 1_000_000;

pub const DEFAULT_TIMEOUT: Duration = Duration::from_secs(600);

/// Barycentric coordinates of the C3D10 4-point integration rule: point `i`
/// has weight `A` on corner `i` and `B` on the other three (CalculiX
/// `gauss3d5` ordering: point `i` is nearest corner `i`).
const IP_A: f64 = 0.585_410_196_624_968_5;
const IP_B: f64 = 0.138_196_601_125_010_5;

#[derive(Debug, Clone, Copy, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Limits {
    pub element_cap: u64,
    /// Whether a mesh that is made finer because the first one was too coarse may have as many
    /// tetrahedra as [`Self::element_cap`], not only twice as many as before or as take seconds.
    pub spend_cap: bool,
    pub timeout: Duration,
}

impl Default for Limits {
    fn default() -> Limits {
        Limits {
            element_cap: DEFAULT_ELEMENT_CAP,
            spend_cap: false,
            timeout: DEFAULT_TIMEOUT,
        }
    }
}

/// A concave boundary edge is a sharp RE-ENTRANT edge (a stress singularity,
/// [`SingularEdge::ReentrantCorner`]) when the outward normals of its two facets
/// turn by more than this, degrees (interior angle above 180° + this).
pub const REENTRANT_TURN_DEG: f64 = 60.0;

/// A node near several kinds belongs to the first in this order.
#[derive(
    Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash, serde::Serialize, serde::Deserialize,
)]
pub enum SingularEdge {
    FixtureRim,
    JointRim,
    ReentrantCorner,
}

#[derive(Debug, Clone, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct EdgeZone {
    pub edge: SingularEdge,
    /// Where the group's edges lie: points along them, one per cubic cell of half
    /// the exclusion distance, in cell order. The first point is the zones' sort
    /// key after the kind.
    pub trace: Vec<Vec3>,
    pub nodes: usize,
    /// Max von Mises stress in the zone, MPa.
    pub max_von_mises: Extremum,
    pub max_interlayer: LayerPeak,
    pub safety_factor: SafetyFactor,
    /// The HOT-SPOT von Mises stress at the edge (see [`hot_spot`]). `None`: no
    /// node in the first band outside the zone; then nothing stands in for a
    /// singular peak.
    pub hot_spot_von_mises: Option<Extremum>,
    /// The hot-spot interlayer equivalent stress (its normal / shear scaled
    /// alike).
    pub hot_spot_interlayer: Option<LayerPeak>,
    /// What the zone carries away from its edge: every node's utilization times the square root of
    /// its distance over the zone's width. A singular stress falls no faster than that square root,
    /// so of one that is nothing else this is no more than the stress at the zone's border.
    pub held: Option<Estimate>,
    /// The same of the nodes that have no node beyond the zone's border on their side of the edge:
    /// nothing else tells the stress there.
    pub hidden: Option<Estimate>,
    /// The same between this edge and another one, or another stretch of it, that are less than two
    /// zone widths apart: there a zone ends half-way between them.
    pub between: Option<Between>,
    /// Whether the hot spot has a value from the second band, too.
    pub read_twice: bool,
}

#[derive(Debug, Clone, Copy, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Between {
    /// How far the two edges are apart, mm.
    pub gap: f64,
    pub held: Estimate,
}

impl Between {
    /// The largest of `(utilization, place, gap)`, ties to the first.
    fn of(found: &[(f64, Vec3, f64)], width: f64) -> Option<Between> {
        let &(_, _, gap) = found.iter().reduce(|a, b| if b.0 > a.0 { b } else { a })?;
        let values: Vec<(f64, Vec3)> = found.iter().map(|&(u, p, _)| (u, p)).collect();
        let held = Estimate::of(&values, width)?;
        Some(Between { gap, held })
    }
}

impl EdgeZone {
    /// mm.
    pub(crate) fn width(&self) -> f64 {
        self.held.map_or(0.0, |h| h.mesh_size)
    }
}

/// The hot-spot (structural) stress at an edge: extrapolated linearly to it from
/// the peak `s1` at distance `r1` in the first band outside the edge zone
/// (`(d, 2d]`) and the peak `s2` at `r2` in the second (`(2d, 3d]`), as in the IIW
/// structural hot-spot method, whose reference points lie at 0.4 and 1.0 plate
/// thicknesses instead. `r1` and `r2` count as at least `d / 2` apart. Without a
/// second-band value, or with one of at least `s1`, it is `s1`.
pub fn hot_spot(s1: f64, r1: f64, second: Option<(f64, f64)>, d: f64) -> f64 {
    match second {
        Some((s2, r2)) if s1 > s2 => {
            let spacing = (r2 - r1).max(0.5 * d).max(f64::MIN_POSITIVE);
            s1 + (s1 - s2) * r1.max(0.0) / spacing
        }
        _ => s1,
    }
}

#[derive(Debug, Clone, Copy, PartialEq, serde::Serialize, serde::Deserialize)]
pub enum FixtureExclusion {
    /// Nodes within one BASE mesh size of the edge (the default).
    MeshSize,
    /// Nodes within this distance (mm) of the edge.
    Distance(f64),
    /// No edge zones (every stress judged as it is).
    Off,
}

impl FixtureExclusion {
    /// The exclusion distance for a base mesh size `h`, mm.
    pub fn distance(self, h: f64) -> f64 {
        match self {
            FixtureExclusion::MeshSize => h,
            FixtureExclusion::Distance(d) => d,
            FixtureExclusion::Off => 0.0,
        }
    }
}

#[derive(Debug, Clone, Copy)]
pub struct Problem<'a> {
    /// The part geometry (mm).
    pub geometry: &'a Geometry,
    pub case: &'a LoadCase,
    pub material: &'a Material,
    pub print: &'a PrintModel,
}

#[derive(Debug, Clone, Copy, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Extremum {
    /// The value (MPa for stress, mm for deflection).
    pub value: f64,
    /// Where (undeformed node position), mm.
    pub location: Vec3,
    /// Zone label at that node (`None` for deflection).
    pub zone: Option<Zone>,
}

#[derive(Debug, Clone, Copy, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct LayerPeak {
    /// `√(max(σn, 0)² + 3·τ²)`, MPa (checked against the Z strength).
    pub value: f64,
    /// Normal stress on the layer plane `σn` there, MPa (signed).
    pub normal: f64,
    /// Shear stress on the layer plane `τ` there, MPa.
    pub shear: f64,
    /// Where, mm.
    pub location: Vec3,
    pub zone: Zone,
}

impl LayerPeak {
    /// [`StressDirection::LayerNormal`] when the tension term dominates
    /// (`max(σn, 0)² ≥ 3τ²`), else [`StressDirection::LayerShear`].
    pub fn mode(&self) -> StressDirection {
        let t = self.normal.max(0.0);
        if t * t >= 3.0 * self.shear * self.shear {
            StressDirection::LayerNormal
        } else {
            StressDirection::LayerShear
        }
    }
}

#[derive(
    Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash, serde::Serialize, serde::Deserialize,
)]
pub enum StressDirection {
    /// von Mises stress against the in-plane (XY) tensile strength.
    InPlane,
    /// Interlayer criterion, tension across the layers dominating, against
    /// the Z strength.
    LayerNormal,
    /// Interlayer criterion, shear along the layer plane dominating, against
    /// the Z strength.
    LayerShear,
}

#[derive(Debug, Clone, Copy, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct SafetyFactor {
    /// `strength / stress`, dimensionless.
    pub value: f64,
    /// Where it occurs, mm.
    pub location: Vec3,
    /// Zone label at that node (shell when the mean shell fraction of the
    /// elements sharing it is ≥ 1/2).
    pub zone: Zone,
    pub direction: StressDirection,
    /// The stress used (von Mises or interlayer equivalent), MPa.
    pub stress: f64,
    /// The strength used (XY or Z tensile strength), MPa.
    pub strength: f64,
}

// gstack-shortcut(dec-1f1d6b27): no enforced budgets, upgrade when measured timings exceed the aims
#[derive(Debug, Clone, Copy, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Timings {
    pub mesh: Duration,
    pub setup: Duration,
    pub solve: Duration,
    pub post: Duration,
}

impl Timings {
    pub fn total(&self) -> Duration {
        self.mesh + self.setup + self.solve + self.post
    }
}

#[derive(Debug, Clone, Default, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Field {
    /// The mesh (Tet10, CalculiX / VTK node order).
    pub mesh: TetMesh,
    /// Shell volume fraction per element, in `1 / SHELL_SAMPLES` steps
    /// ([`crate::material::level_fraction`]).
    pub shell_level: Vec<u8>,
    /// Per ELEMENT (mesh element order), not per node.
    pub zones: Vec<Zone>,
    /// Displacement per node, mm.
    pub displacement: Vec<Vec3>,
    /// Recovered material stress per node `[sxx, syy, szz, sxy, sxz, syz]`, MPa.
    pub stress: Vec<[f64; 6]>,
    /// von Mises of the material stress per node, MPa.
    pub von_mises: Vec<f64>,
    /// Material normal stress on the layer plane per node, MPa (signed).
    pub layer_normal: Vec<f64>,
    /// Material shear stress on the layer plane per node, MPa.
    pub layer_shear: Vec<f64>,
    /// Interlayer equivalent stress `√(max(σn,0)² + 3τ²)` per node, MPa.
    pub interlayer: Vec<f64>,
    /// Safety factor per node, min over the in-plane and interlayer checks.
    pub safety_factor: Vec<f64>,
    /// `true` for nodes inside an edge zone of any kind ([`SingularEdge`]).
    pub excluded: Vec<bool>,
    /// The pieces of the clamped and the sharp edges, mm.
    pub edges: Vec<[Vec3; 2]>,
}

impl Field {
    /// Evaluate CalculiX's quadratic displacement field at an interior point in a straight-sided
    /// Tet10. A curved element supplies no evidence here.
    pub fn displacement_in_straight_tet(&self, point: Vec3) -> Option<Vec3> {
        use crate::geom::{cross, dot, norm, sub};

        const EDGES: [(usize, usize); 6] = [(0, 1), (1, 2), (2, 0), (0, 3), (1, 3), (2, 3)];
        for ids in &self.mesh.elements {
            let [Some(a), Some(b), Some(c), Some(d)] =
                [0, 1, 2, 3].map(|i| self.mesh.nodes.get(ids[i] as usize).copied())
            else {
                return None;
            };
            let corners = [a, b, c, d];
            if point.into_iter().enumerate().any(|(axis, v)| {
                let (lo, hi) = corners
                    .iter()
                    .map(|p| p[axis])
                    .fold((f64::INFINITY, f64::NEG_INFINITY), |(lo, hi), x| {
                        (lo.min(x), hi.max(x))
                    });
                v < lo - 1e-9 || v > hi + 1e-9
            }) {
                continue;
            }
            let [u, v, w, r] = [b, c, d, point].map(|p| sub(p, a));
            let det = dot(u, cross(v, w));
            if !det.is_finite() || det <= 0.0 {
                continue;
            }
            let [l1, l2, l3] = [
                dot(r, cross(v, w)),
                dot(u, cross(r, w)),
                dot(u, cross(v, r)),
            ]
            .map(|x| x / det);
            let l = [1.0 - l1 - l2 - l3, l1, l2, l3];
            if !l.iter().all(|v| (-1e-8..=1.0 + 1e-8).contains(v)) {
                continue;
            }
            if !EDGES.into_iter().zip(&ids[4..]).all(|((i, j), &id)| {
                let midpoint = std::array::from_fn(|k| (corners[i][k] + corners[j][k]) / 2.0);
                let length = norm(sub(corners[i], corners[j]));
                self.mesh
                    .nodes
                    .get(id as usize)
                    .is_some_and(|&p| norm(sub(p, midpoint)) <= 1e-6 * length)
            }) {
                continue;
            }
            let weights = l
                .map(|v| v * (2.0 * v - 1.0))
                .into_iter()
                .chain(EDGES.into_iter().map(|(i, j)| 4.0 * l[i] * l[j]));
            let mut displacement = [0.0; 3];
            for (&id, weight) in ids.iter().zip(weights) {
                for (u, x) in displacement
                    .iter_mut()
                    .zip(self.displacement.get(id as usize)?)
                {
                    *u += weight * x;
                }
            }
            return displacement
                .into_iter()
                .all(f64::is_finite)
                .then_some(displacement);
        }
        None
    }
}

#[derive(Debug, Clone, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Solution {
    /// The mesh size h used, mm.
    pub mesh_size: f64,
    pub nodes: usize,
    pub elements: usize,
    /// Elements entirely within the shell depth (shell fraction 1).
    pub shell_elements: usize,
    /// Elements entirely deeper than the shell depth (shell fraction 0).
    pub infill_elements: usize,
    /// Elements that straddle the shell depth (0 < shell fraction < 1).
    pub mixed_elements: usize,
    /// The edge-zone distance used, mm.
    pub exclusion_distance: f64,
    /// Nodes in an edge zone (any kind).
    pub excluded_nodes: usize,
    /// Maximum von Mises material stress outside every edge zone, MPa (gated).
    pub max_von_mises: Extremum,
    /// Maximum interlayer equivalent stress outside every edge zone (gated).
    pub max_interlayer: LayerPeak,
    /// Maximum layer-normal stress outside the edge zones, MPa (`≤ 0`: no
    /// tension across the layers there).
    pub max_layer_normal: Extremum,
    /// Maximum layer-plane shear stress outside the edge zones, MPa.
    pub max_layer_shear: Extremum,
    /// The lowest safety factor over the nodes OUTSIDE every edge zone.
    pub safety_factor: SafetyFactor,
    /// Per edge group present, sorted by kind, then by location (the first
    /// [`EdgeZone::trace`] point): the zone's maxima, lowest safety factor and
    /// hot-spot stress (empty: no zone).
    pub edge_zones: Vec<EdgeZone>,
    /// What the infill behind a wall carries at least, where the mesh does not resolve the wall.
    pub infill_behind_wall: Option<Estimate>,
    /// Maximum displacement magnitude, mm (all nodes).
    pub max_deflection: Extremum,
    pub fixtures: Vec<FixtureReport>,
    pub forces: Vec<ForceReport>,
    pub timings: Timings,
    pub field: Field,
}

impl Solution {
    /// This solution with an empty [`Field`].
    pub fn without_field(&self) -> Solution {
        Solution {
            mesh_size: self.mesh_size,
            nodes: self.nodes,
            elements: self.elements,
            shell_elements: self.shell_elements,
            infill_elements: self.infill_elements,
            mixed_elements: self.mixed_elements,
            exclusion_distance: self.exclusion_distance,
            excluded_nodes: self.excluded_nodes,
            max_von_mises: self.max_von_mises,
            max_interlayer: self.max_interlayer,
            max_layer_normal: self.max_layer_normal,
            max_layer_shear: self.max_layer_shear,
            safety_factor: self.safety_factor,
            edge_zones: self.edge_zones.clone(),
            infill_behind_wall: self.infill_behind_wall,
            max_deflection: self.max_deflection,
            fixtures: self.fixtures.clone(),
            forces: self.forces.clone(),
            timings: self.timings,
            field: Field::default(),
        }
    }

    pub fn has_field(&self) -> bool {
        !self.field.mesh.nodes.is_empty()
    }
}

pub(crate) fn von_mises(s: &[f64; 6]) -> f64 {
    let [xx, yy, zz, xy, xz, yz] = *s;
    (0.5 * ((xx - yy).powi(2) + (yy - zz).powi(2) + (zz - xx).powi(2))
        + 3.0 * (xy * xy + xz * xz + yz * yz))
        .sqrt()
}

/// Traction `σ·n` on the plane with unit normal `n`.
pub(crate) fn traction(s: &[f64; 6], n: Vec3) -> Vec3 {
    let [xx, yy, zz, xy, xz, yz] = *s;
    [
        xx * n[0] + xy * n[1] + xz * n[2],
        xy * n[0] + yy * n[1] + yz * n[2],
        xz * n[0] + yz * n[1] + zz * n[2],
    ]
}

/// Normal stress `σn` and shear magnitude `τ` on the plane with unit normal `n`.
pub(crate) fn plane_stress(s: &[f64; 6], n: Vec3) -> (f64, f64) {
    let t = traction(s, n);
    let sn = t[0] * n[0] + t[1] * n[1] + t[2] * n[2];
    let shear = [t[0] - sn * n[0], t[1] - sn * n[1], t[2] - sn * n[2]];
    (sn, norm(shear))
}

/// The interlayer equivalent stress `√(max(σn, 0)² + 3τ²)`.
pub(crate) fn interlayer_stress(sn: f64, tau: f64) -> f64 {
    let t = sn.max(0.0);
    (t * t + 3.0 * tau * tau).sqrt()
}

/// Shell volume fraction level (`0..=SHELL_SAMPLES`) of every element:
/// how many of its 64 equal-volume sub-tetrahedron centroids lie within
/// `shell_depth` of a boundary facet.
pub(crate) fn shell_levels(mesh: &TetMesh, boundary: &TriangleIndex, shell_depth: f64) -> Vec<u8> {
    let samples = sub_tet_centroids();
    (0..mesh.elements.len())
        .into_par_iter()
        .with_min_len(256)
        .map(|e| {
            let el = &mesh.elements[e];
            let p = [
                mesh.nodes[el[0] as usize],
                mesh.nodes[el[1] as usize],
                mesh.nodes[el[2] as usize],
                mesh.nodes[el[3] as usize],
            ];
            let c = mesh.centroid(e);
            let reach = p
                .iter()
                .map(|q| norm([q[0] - c[0], q[1] - c[1], q[2] - c[2]]))
                .fold(0.0, f64::max);
            if !boundary.within(c, shell_depth + reach) {
                return 0; // no point within the shell depth
            }
            if shell_depth > reach && boundary.within(c, shell_depth - reach) {
                return SHELL_SAMPLES as u8; // every point within the shell depth
            }
            let mut inside = 0u8;
            for b in &samples {
                let mut x = [0.0; 3];
                for (k, q) in p.iter().enumerate() {
                    for d in 0..3 {
                        x[d] += b[k] * q[d];
                    }
                }
                if boundary.within(x, shell_depth) {
                    inside += 1;
                }
            }
            inside
        })
        .collect()
}

pub(crate) fn fixture_rim_edges(
    facets: &[BoundaryFacet],
    fixture_facets: &[usize],
) -> Vec<[u32; 2]> {
    let mut edges: Vec<[u32; 2]> = Vec::with_capacity(fixture_facets.len() * 3);
    for &i in fixture_facets {
        let c = &facets[i].nodes;
        for (a, b) in [(c[0], c[1]), (c[1], c[2]), (c[2], c[0])] {
            edges.push(if a < b { [a, b] } else { [b, a] });
        }
    }
    edges.sort_unstable();
    let mut rim = Vec::new();
    let mut i = 0;
    while i < edges.len() {
        let mut j = i + 1;
        while j < edges.len() && edges[j] == edges[i] {
            j += 1;
        }
        if j - i == 1 {
            rim.push(edges[i]);
        }
        i = j;
    }
    rim
}

/// Sharp re-entrant edges among the boundary facets `subset` (see the module
/// docs), sorted.
pub(crate) fn reentrant_edges(
    nodes: &[Vec3],
    facets: &[BoundaryFacet],
    subset: impl IntoIterator<Item = usize>,
) -> Vec<[u32; 2]> {
    let cos_max = REENTRANT_TURN_DEG.to_radians().cos();
    // (edge, facet, the facet's corner opposite the edge)
    let mut edges: Vec<([u32; 2], usize, u32)> = Vec::new();
    for i in subset {
        let c = &facets[i].nodes;
        for (a, b, o) in [(c[0], c[1], c[2]), (c[1], c[2], c[0]), (c[2], c[0], c[1])] {
            edges.push((if a < b { [a, b] } else { [b, a] }, i, o));
        }
    }
    edges.sort_unstable();
    let at = |k: u32| nodes.get(k as usize).copied();
    let mut out = Vec::new();
    let mut i = 0;
    while i < edges.len() {
        let mut j = i + 1;
        while j < edges.len() && edges[j].0 == edges[i].0 {
            j += 1;
        }
        if j - i == 2 {
            let ((e, f1, o1), (_, f2, o2)) = (edges[i], edges[i + 1]);
            let (n1, n2) = (facets[f1].normal, facets[f2].normal);
            if let (Some(p), Some(q1), Some(q2)) = (at(e[0]), at(o1), at(o2)) {
                let concave = dot(sub(q2, p), n1) > 0.0 && dot(sub(q1, p), n2) > 0.0;
                if concave && dot(n1, n2) < cos_max {
                    out.push(e);
                }
            }
        }
        i = j;
    }
    out
}

/// Where a node lies relative to the edge zones (zone width `d`). Groups are
/// indices into [`EdgeZoneMap::groups`].
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub(crate) struct NodeEdge {
    /// In the zone of this edge group (within `d` of one of its edges).
    pub zone: Option<usize>,
    /// Outside every zone, within `3 d` of an edge: the group of an edge, the band
    /// (1: `(d, 2d]`, 2: `(2d, 3d]`), the distance to that edge, mm, and the edge point
    /// nearest to the node — the reference points of that group's hot-spot
    /// extrapolation (see [`EdgeZone`]). In reach of several edges: band 1 before band 2,
    /// then the kind that comes first in the list of edges, then the nearest edge; an edge
    /// of a later kind can be nearer and does not get the node.
    pub band: Option<(usize, u8, f64, Vec3)>,
    /// Of a node in a zone: the square root of its distance to the nearest edge (or to the corner
    /// of the infill behind one) over that edge's zone width.
    pub fall: f64,
    /// Of a node in a zone, between two edges that are less than two widths of it apart: how far
    /// they are apart, mm, and `fall` with half of that for the width.
    pub between: Option<(f64, f64)>,
    /// Of a node in a zone: whether a node of the first band lies on the same side of the same place
    /// of the edge.
    pub read: bool,
}

#[derive(Debug, Clone, PartialEq)]
pub(crate) struct EdgeGroup {
    pub edge: SingularEdge,
    /// The width of the group's zone (without a corner's depth), mm.
    pub width: f64,
    pub trace: Vec<Vec3>,
}

#[derive(Debug, Clone, Default, PartialEq)]
pub(crate) struct EdgeZoneMap {
    pub nodes: Vec<NodeEdge>,
    pub groups: Vec<EdgeGroup>,
    /// The pieces of the edges, without those of joints.
    pub edges: Vec<[Vec3; 2]>,
}

/// The edge groups of `segs`: a group index per segment, numbered in the order of
/// each group's first segment. Gaps are measured from points at most `link` apart
/// along each segment (at most 16): one of nearly `link` can be missed.
fn edge_groups(segs: &[[Vec3; 2]], index: &SegmentIndex, link: f64) -> Vec<usize> {
    fn root(parent: &mut [usize], mut i: usize) -> usize {
        while parent[i] != i {
            parent[i] = parent[parent[i]];
            i = parent[i];
        }
        i
    }
    let mut parent: Vec<usize> = (0..segs.len()).collect();
    for (i, &[a, b]) in segs.iter().enumerate() {
        let n = ((norm(sub(b, a)) / link).ceil().clamp(1.0, 16.0) as usize).max(1);
        for k in 0..=n {
            let t = k as f64 / n as f64;
            let p = [
                a[0] + t * (b[0] - a[0]),
                a[1] + t * (b[1] - a[1]),
                a[2] + t * (b[2] - a[2]),
            ];
            for j in index.ids_within(p, link) {
                let (ri, rj) = (root(&mut parent, i), root(&mut parent, j));
                parent[ri.max(rj)] = ri.min(rj);
            }
        }
    }
    let mut number: BTreeMap<usize, usize> = BTreeMap::new();
    (0..segs.len())
        .map(|i| {
            let r = root(&mut parent, i);
            let next = number.len();
            *number.entry(r).or_insert(next)
        })
        .collect()
}

/// Where the segments `segs` lie (see [`EdgeZone::trace`]).
fn edge_trace<'a>(segs: impl Iterator<Item = &'a [Vec3; 2]>, cell: f64) -> Vec<Vec3> {
    let mut cells: BTreeMap<[i64; 3], Vec3> = BTreeMap::new();
    for &[a, b] in segs {
        let n = ((norm(sub(b, a)) / cell).ceil().clamp(1.0, 1024.0) as usize).max(1);
        for k in 0..=n {
            let t = k as f64 / n as f64;
            let p = [
                a[0] + t * (b[0] - a[0]),
                a[1] + t * (b[1] - a[1]),
                a[2] + t * (b[2] - a[2]),
            ];
            let key = p.map(|x| (x / cell).floor() as i64);
            cells.entry(key).or_insert(p);
        }
    }
    cells.into_values().collect()
}

/// Lexicographic order of two optional points (total order on the coordinates; no
/// point first): the edge zones' location key.
pub(crate) fn cmp_point(a: Option<&Vec3>, b: Option<&Vec3>) -> std::cmp::Ordering {
    match (a, b) {
        (Some(a), Some(b)) => a
            .iter()
            .zip(b)
            .map(|(x, y)| x.total_cmp(y))
            .find(|o| o.is_ne())
            .unwrap_or(std::cmp::Ordering::Equal),
        _ => a.is_some().cmp(&b.is_some()),
    }
}

/// Per node: the edge group whose zone it lies in, or, outside every zone, the
/// extrapolation band it lies in; and the edge groups of every kind (see the module
/// docs). Zones are `distance` wide, or as wide as the `finer` size of the box an edge
/// lies in, a re-entrant corner's `corner_depth` more. No zones when `distance = 0`.
pub(crate) fn classify_edge_zone(
    points: &[Vec3],
    edges: &[(SingularEdge, Vec<[Vec3; 2]>)],
    distance: f64,
    corner_depth: f64,
    finer: &[LocalSize],
) -> EdgeZoneMap {
    let none = || EdgeZoneMap {
        nodes: vec![NodeEdge::default(); points.len()],
        groups: Vec::new(),
        edges: Vec::new(),
    };
    if distance.is_nan() || distance <= 0.0 {
        return none();
    }
    let mut groups: Vec<EdgeGroup> = Vec::new();
    let mut indices: Vec<(SegmentIndex, Vec<usize>, f64, f64)> = Vec::new();
    let width_at = |[a, b]: &[Vec3; 2]| {
        let middle = [0, 1, 2].map(|k| 0.5 * (a[k] + b[k]));
        let boxes = finer.iter().filter(|l| l.holds(middle));
        boxes.map(|l| l.size).fold(distance, f64::min)
    };
    let by_width = edges.iter().flat_map(|(kind, segs)| {
        let mut widths: Vec<(f64, Vec<[Vec3; 2]>)> = Vec::new();
        for s in segs {
            let w = width_at(s);
            match widths.iter_mut().find(|(have, _)| *have == w) {
                Some((_, with)) => with.push(*s),
                None => widths.push((w, vec![*s])),
            }
        }
        widths.sort_by(|a, b| a.0.total_cmp(&b.0));
        widths.into_iter().map(move |(w, segs)| (kind, w, segs))
    });
    for (kind, distance, segs) in by_width {
        let d = if *kind == SingularEdge::ReentrantCorner {
            distance + corner_depth.max(0.0)
        } else {
            distance
        };
        let index = SegmentIndex::new(segs.iter().copied());
        let local = edge_groups(&segs, &index, distance);
        let count = local.iter().max().map_or(0, |m| m + 1);
        let base = groups.len();
        for g in 0..count {
            let own = segs.iter().zip(&local).filter(|(_, &l)| l == g);
            groups.push(EdgeGroup {
                edge: *kind,
                width: distance,
                trace: edge_trace(own.map(|(s, _)| s), 0.5 * distance),
            });
        }
        let of_group = local.into_iter().map(|l| base + l).collect();
        indices.push((index, of_group, d, distance));
    }
    if indices.is_empty() {
        return none();
    }
    let kept = edges.iter().filter(|(k, _)| *k != SingularEdge::JointRim);
    let kept: Vec<[Vec3; 2]> = kept.flat_map(|(_, segs)| segs.iter().copied()).collect();
    let all = Chains::new(&kept);
    let in_a_zone = |p: Vec3| {
        let mut zones = indices.iter();
        zones.any(|(idx, _, d, _)| idx.nearest_within_id(p, *d).is_some())
    };
    let band_of = |p: Vec3| {
        [(1u8, 2.0), (2u8, 3.0)].into_iter().find_map(|(band, k)| {
            indices.iter().find_map(|(idx, group, d, _)| {
                idx.nearest_within_id(p, k * d)
                    .and_then(|(r, foot, s)| Some((*group.get(s)?, band, r, foot)))
            })
        })
    };
    // The places on the edges that the nodes of the first band belong to, with the way to them.
    let first_band: Vec<GeomWithData<Vec3, Vec3>> = points
        .par_iter()
        .filter(|&&p| !in_a_zone(p))
        .filter_map(|&p| match band_of(p)? {
            (_, 1, _, foot) => Some(GeomWithData::new(foot, sub(p, foot))),
            _ => None,
        })
        .collect();
    let first_band = RTree::bulk_load(first_band);
    let nodes = points
        .par_iter()
        .map(|&p| {
            type Near = (usize, f64, f64, Vec3);
            let zones = indices.iter().filter_map(|(idx, group, d, width)| {
                let (r, foot, s) = idx.nearest_within_id(p, *d)?;
                let from_corner = r.min((r - (d - width)).abs());
                Some((*group.get(s)?, from_corner, *width, foot))
            });
            let nearer = |a: Near, b: Near| {
                let (_, r, width, foot) = if b.1 / b.2 < a.1 / a.2 { b } else { a };
                (a.0, r, width, foot)
            };
            if let Some((zone, r, width, foot)) = zones.reduce(nearer) {
                let side = sub(p, foot);
                let mut near = first_band.locate_within_distance(foot, (0.5 * width).powi(2));
                let read = near.any(|q| dot(q.data, side) > 0.7 * norm(q.data) * norm(side));
                // Half-way between them, or nearly.
                let between = all.on_both_sides(p, 2.0 * width, 2.5).and_then(|[a, b]| {
                    let gap = norm(sub(a, p)) + norm(sub(b, p));
                    let fall = (2.0 * r / gap).min(1.0).sqrt();
                    (gap < 2.0 * width).then_some((gap, fall))
                });
                return NodeEdge {
                    zone: Some(zone),
                    band: None,
                    fall: (r / width).sqrt(),
                    between,
                    read,
                };
            }
            NodeEdge {
                band: band_of(p),
                ..NodeEdge::default()
            }
        })
        .collect();
    EdgeZoneMap {
        nodes,
        groups,
        edges: kept,
    }
}

/// How far a re-entrant corner's edge zone reaches beyond the mesh size, mm: `√2 ×` the shell
/// depth when the infill is softer than the shell, else 0. (The shell / infill boundary itself
/// runs round the edge as an arc at ONE shell depth.)
pub(crate) fn corner_zone_depth(print: &PrintModel) -> f64 {
    if print.infill_ratio() < 1.0 {
        std::f64::consts::SQRT_2 * print.shell_depth()
    } else {
        0.0
    }
}

/// One band's peaks, each with its distance to the edge (mm) and the edge
/// point nearest to it.
#[derive(Default, Clone, Copy)]
struct BandPeaks {
    vm: Option<(Extremum, f64, Vec3)>,
    layer: Option<(LayerPeak, f64, Vec3)>,
}

#[derive(Default)]
struct ZoneAcc {
    peaks: Peaks,
    sf: Option<SafetyFactor>,
    nodes: usize,
    bands: [BandPeaks; 2],
    held: Vec<(f64, Vec3)>,
    hidden: Vec<(f64, Vec3)>,
    /// With how far the edges are apart there, mm.
    between: Vec<(f64, Vec3, f64)>,
}

#[derive(Default)]
struct Peaks {
    vm: Option<Extremum>,
    layer: Option<LayerPeak>,
    normal: Option<Extremum>,
    shear: Option<Extremum>,
}

impl Peaks {
    fn add(&mut self, loc: Vec3, zone: Zone, vm: f64, sn: f64, tau: f64, il: f64) {
        let ext = |value| Extremum {
            value,
            location: loc,
            zone: Some(zone),
        };
        if self.vm.is_none_or(|b| vm > b.value) {
            self.vm = Some(ext(vm));
        }
        if self.normal.is_none_or(|b| sn > b.value) {
            self.normal = Some(ext(sn));
        }
        if self.shear.is_none_or(|b| tau > b.value) {
            self.shear = Some(ext(tau));
        }
        if self.layer.is_none_or(|b| il > b.value) {
            self.layer = Some(LayerPeak {
                value: il,
                normal: sn,
                shear: tau,
                location: loc,
                zone,
            });
        }
    }
}

pub(crate) struct Level {
    pub h: f64,
    /// `h` over the base level's.
    pub refinement: f64,
    pub local: Vec<LocalSize>,
    pub curvature: Option<CurvatureSizing>,
    pub work_dir: PathBuf,
}

pub(crate) type Meshed = Result<(TetMesh, Duration), FemError>;

impl Level {
    pub(crate) fn mesh(self, tools: &Toolchain, geometry: &Geometry, limits: &Limits) -> Meshed {
        let start = Instant::now();
        let opts = self.options(limits)?;
        let mesh = mesh_geometry(tools, geometry, &opts, &self.work_dir)?;
        Ok((mesh, start.elapsed()))
    }

    /// See [`count_tetrahedra`].
    pub(crate) fn count(
        &self,
        tools: &Toolchain,
        geometry: &Geometry,
        limits: &Limits,
    ) -> Result<u64, FemError> {
        count_tetrahedra(tools, geometry, &self.options(limits)?, &self.work_dir)
    }

    /// With the work directory made.
    fn options(&self, limits: &Limits) -> Result<MeshOptions, FemError> {
        std::fs::create_dir_all(&self.work_dir)
            .map_err(|e| FemError::io(format!("create {}", self.work_dir.display()), e))?;
        Ok(MeshOptions {
            size: self.h,
            refinement: self.refinement,
            finer_from: self.refinement,
            local: self.local.clone(),
            curvature: self.curvature,
            element_cap: limits.element_cap,
            timeout: limits.timeout,
        })
    }
}

pub(crate) fn solve_level(
    problem: &Problem<'_>,
    h: f64,
    mesh: impl FnOnce() -> Meshed,
    exclusion_distance: f64,
    finer: &[LocalSize],
    timeout: Duration,
    classifier: &mut dyn FacetClassifier,
) -> Result<Solution, FemError> {
    let build_axis = check_material(problem.material, problem.print)?;
    crate::case::precheck(problem.case)?;
    if !(exclusion_distance.is_finite() && exclusion_distance >= 0.0) {
        return Err(FemError::invalid(format!(
            "fixture exclusion distance must be ≥ 0 mm, got {exclusion_distance}"
        )));
    }

    let (mesh, t_mesh) = mesh()?;
    let t1 = Instant::now();
    let facets = mesh.boundary_facets();
    let tri = |f: &BoundaryFacet| {
        [
            mesh.nodes[f.nodes[0] as usize],
            mesh.nodes[f.nodes[1] as usize],
            mesh.nodes[f.nodes[2] as usize],
        ]
    };
    let boundary = TriangleIndex::new(facets.iter().map(tri));
    let levels = shell_levels(&mesh, &boundary, problem.print.shell_depth());
    let resolved = resolve(problem.case, &mesh, &facets, classifier)?;
    let t_setup = t1.elapsed();

    let t2 = Instant::now();
    let raw = crate::native::solve(
        &mesh,
        &levels,
        &resolved,
        problem.material,
        problem.print,
        timeout,
    )?;
    let t_solve = t2.elapsed();

    let t3 = Instant::now();
    let seg = |[a, b]: [u32; 2]| [mesh.nodes[a as usize], mesh.nodes[b as usize]];
    let rims: Vec<[Vec3; 2]> = fixture_rim_edges(&facets, &resolved.fixture_facets)
        .into_iter()
        .map(seg)
        .collect();
    let corners: Vec<[Vec3; 2]> = reentrant_edges(&mesh.nodes, &facets, 0..facets.len())
        .into_iter()
        .map(seg)
        .collect();
    let edges = classify_edge_zone(
        &mesh.nodes,
        &[
            (SingularEdge::FixtureRim, rims),
            (SingularEdge::ReentrantCorner, corners),
        ],
        exclusion_distance,
        corner_zone_depth(problem.print),
        finer,
    );

    post_process(
        PostInput {
            mesh,
            levels,
            ip_stress: raw.ip_stress,
            displacement: raw.displacement,
            edges,
            exclusion_distance,
            h,
            fixtures: resolved.fixtures,
            forces: resolved.forces,
        },
        problem.material,
        problem.print,
        build_axis,
        t3,
        (t_mesh, t_setup, t_solve),
    )
}

/// What [`post_process`] turns into a [`Solution`]: one body's mesh, its shell levels,
/// the solver's integration-point stresses and nodal displacements (the body's own
/// slices, local node / element numbering) and its singular-edge zones
/// ([`classify_edge_zone`]).
pub(crate) struct PostInput {
    pub mesh: TetMesh,
    pub levels: Vec<u8>,
    pub ip_stress: Vec<[[f64; 6]; 4]>,
    pub displacement: Vec<Vec3>,
    pub edges: EdgeZoneMap,
    pub exclusion_distance: f64,
    pub h: f64,
    pub fixtures: Vec<FixtureReport>,
    pub forces: Vec<ForceReport>,
}

pub(crate) fn post_process(
    input: PostInput,
    material: &Material,
    print: &PrintModel,
    build_axis: Vec3,
    t3: Instant,
    (t_mesh, t_setup, t_solve): (Duration, Duration, Duration),
) -> Result<Solution, FemError> {
    let PostInput {
        mesh,
        levels,
        ip_stress,
        displacement,
        edges,
        exclusion_distance,
        h,
        fixtures,
        forces,
    } = input;
    let EdgeZoneMap {
        nodes: edges,
        groups,
        edges: singular,
    } = edges;
    let excluded: Vec<bool> = edges.iter().map(|e| e.zone.is_some()).collect();

    let n = mesh.nodes.len();
    let mut acc = vec![[0.0f64; 6]; n];
    let mut weight = vec![0.0f64; n];
    let mut phi_sum = vec![0.0f64; n];
    let mut cnt = vec![0u32; n];
    const EDGES: [(usize, usize); 6] = [(0, 1), (1, 2), (2, 0), (0, 3), (1, 3), (2, 3)];
    for (e, el) in mesh.elements.iter().enumerate() {
        let phi = level_fraction(levels[e]);
        let ratio = print.stiffness_ratio(phi);
        let ips = &ip_stress[e];
        let mut corner = [[0.0f64; 6]; 4];
        for k in 0..6 {
            let sum: f64 = ips.iter().map(|s| s[k]).sum();
            for i in 0..4 {
                corner[i][k] = (ips[i][k] - IP_B * sum) / (IP_A - IP_B);
            }
        }
        for (j, &node) in el.iter().enumerate() {
            let v = if j < 4 {
                corner[j]
            } else {
                let (a, b) = EDGES[j - 4];
                let mut m = [0.0; 6];
                for k in 0..6 {
                    m[k] = 0.5 * (corner[a][k] + corner[b][k]);
                }
                m
            };
            let slot = &mut acc[node as usize];
            for k in 0..6 {
                slot[k] += v[k];
            }
            weight[node as usize] += ratio;
            phi_sum[node as usize] += phi;
            cnt[node as usize] += 1;
        }
    }

    let (s_xy, s_z) = (material.tensile_strength_xy, material.tensile_strength_z);
    let mut stress = vec![[0.0f64; 6]; n];
    let mut vm_field = vec![0.0f64; n];
    let mut ln_field = vec![0.0f64; n];
    let mut ls_field = vec![0.0f64; n];
    let mut il_field = vec![0.0f64; n];
    let mut sf_field = vec![f64::INFINITY; n];
    let mut gated = Peaks::default();
    let mut best_sf: Option<SafetyFactor> = None;
    let mut zone_acc: Vec<ZoneAcc> = groups.iter().map(|_| ZoneAcc::default()).collect();
    for node in 0..n {
        let c = cnt[node].max(1) as f64;
        let mut s = acc[node];
        // σ* = Σσ_e / Σ(E_e/E): strain equivalence (see crate::material).
        let w = weight[node].max(f64::MIN_POSITIVE);
        for v in s.iter_mut() {
            *v /= w;
        }
        let zone = if 2.0 * phi_sum[node] >= c {
            Zone::Shell
        } else {
            Zone::Infill
        };
        let vm = von_mises(&s);
        let (sn, tau) = plane_stress(&s, build_axis);
        let il = interlayer_stress(sn, tau);
        let sf_vm = if vm > 0.0 { s_xy / vm } else { f64::INFINITY };
        let sf_il = if il > 0.0 { s_z / il } else { f64::INFINITY };
        stress[node] = s;
        vm_field[node] = vm;
        ln_field[node] = sn;
        ls_field[node] = tau;
        il_field[node] = il;
        sf_field[node] = sf_vm.min(sf_il);
        let loc = mesh.nodes[node];
        let at = edges.get(node).copied().unwrap_or_default();
        if let Some((slot, band, r, foot)) = at
            .band
            .and_then(|(g, band, r, foot)| Some((zone_acc.get_mut(g)?, band, r, foot)))
        {
            let b = &mut slot.bands[usize::from(band == 2)];
            if b.vm.is_none_or(|(e, _, _)| vm > e.value) {
                b.vm = Some((
                    Extremum {
                        value: vm,
                        location: loc,
                        zone: Some(zone),
                    },
                    r,
                    foot,
                ));
            }
            if b.layer.is_none_or(|(e, _, _)| il > e.value) {
                b.layer = Some((
                    LayerPeak {
                        value: il,
                        normal: sn,
                        shear: tau,
                        location: loc,
                        zone,
                    },
                    r,
                    foot,
                ));
            }
        }
        let (peaks, best) = match at.zone.and_then(|g| zone_acc.get_mut(g)) {
            Some(slot) => {
                slot.nodes += 1;
                slot.held.push((at.fall / sf_field[node], loc));
                if !at.read {
                    slot.hidden.push((at.fall / sf_field[node], loc));
                }
                if let Some((gap, fall)) = at.between {
                    slot.between.push((fall / sf_field[node], loc, gap));
                }
                (&mut slot.peaks, &mut slot.sf)
            }
            None => (&mut gated, &mut best_sf),
        };
        peaks.add(loc, zone, vm, sn, tau, il);
        let layer_mode = LayerPeak {
            value: il,
            normal: sn,
            shear: tau,
            location: loc,
            zone,
        }
        .mode();
        for (sf, direction, st, strength) in [
            (sf_vm, StressDirection::InPlane, vm, s_xy),
            (sf_il, layer_mode, il, s_z),
        ] {
            if best.is_none_or(|b| sf < b.value) {
                *best = Some(SafetyFactor {
                    value: sf,
                    location: loc,
                    zone,
                    direction,
                    stress: st,
                    strength,
                });
            }
        }
    }
    let mut edge_zones: Vec<EdgeZone> = zone_acc
        .into_iter()
        .zip(groups)
        .filter_map(|(z, group)| {
            let [b1, b2] = z.bands;
            let read_twice = b2.vm.is_some();
            let d = group.width;
            // Located at the edge point nearest to the first band's peak.
            let hot_spot_von_mises = b1.vm.map(|(e, r1, foot)| Extremum {
                value: hot_spot(e.value, r1, b2.vm.map(|(e2, r2, _)| (e2.value, r2)), d),
                location: foot,
                zone: e.zone,
            });
            let hot_spot_interlayer = b1.layer.map(|(p, r1, foot)| {
                let v = hot_spot(p.value, r1, b2.layer.map(|(p2, r2, _)| (p2.value, r2)), d);
                let k = if p.value > 0.0 { v / p.value } else { 1.0 };
                LayerPeak {
                    value: v,
                    normal: p.normal * k,
                    shear: p.shear * k,
                    location: foot,
                    zone: p.zone,
                }
            });
            Some(EdgeZone {
                edge: group.edge,
                trace: group.trace,
                nodes: z.nodes,
                max_von_mises: z.peaks.vm?,
                max_interlayer: z.peaks.layer?,
                safety_factor: z.sf?,
                hot_spot_von_mises,
                hot_spot_interlayer,
                held: Estimate::of(&z.held, d),
                hidden: Estimate::of(&z.hidden, d),
                between: Between::of(&z.between, d),
                read_twice,
            })
        })
        .collect();
    edge_zones.sort_by(|a, b| {
        a.edge
            .cmp(&b.edge)
            .then_with(|| cmp_point(a.trace.first(), b.trace.first()))
    });
    let (Some(max_von_mises), Some(max_interlayer), Some(max_layer_normal), Some(max_layer_shear)) =
        (gated.vm, gated.layer, gated.normal, gated.shear)
    else {
        return Err(FemError::ExclusionCoversModel {
            distance: exclusion_distance,
        });
    };
    let Some(safety_factor) = best_sf else {
        return Err(FemError::ExclusionCoversModel {
            distance: exclusion_distance,
        });
    };
    let mut max_deflection = Extremum {
        value: 0.0,
        location: mesh.nodes[0],
        zone: None,
    };
    for (i, u) in displacement.iter().enumerate() {
        let d = norm(*u);
        if d > max_deflection.value {
            max_deflection = Extremum {
                value: d,
                location: mesh.nodes[i],
                zone: None,
            };
        }
    }
    let infill_behind_wall = crate::settled::infill_behind_wall(
        &mesh, &levels, &ip_stress, &excluded, material, print, build_axis,
    );
    let full = SHELL_SAMPLES as u8;
    let shell_elements = levels.iter().filter(|&&k| k == full).count();
    let infill_elements = levels.iter().filter(|&&k| k == 0).count();
    let zones: Vec<Zone> = levels.iter().map(|&k| Zone::of_level(k)).collect();
    let t_post = t3.elapsed();

    Ok(Solution {
        mesh_size: h,
        nodes: mesh.nodes.len(),
        elements: mesh.elements.len(),
        shell_elements,
        infill_elements,
        mixed_elements: mesh.elements.len() - shell_elements - infill_elements,
        exclusion_distance,
        excluded_nodes: excluded.iter().filter(|x| **x).count(),
        max_von_mises,
        max_interlayer,
        max_layer_normal,
        max_layer_shear,
        safety_factor,
        edge_zones,
        infill_behind_wall,
        max_deflection,
        fixtures,
        forces,
        timings: Timings {
            mesh: t_mesh,
            setup: t_setup,
            solve: t_solve,
            post: t_post,
        },
        field: Field {
            mesh,
            shell_level: levels,
            zones,
            displacement,
            stress,
            von_mises: vm_field,
            layer_normal: ln_field,
            layer_shear: ls_field,
            interlayer: il_field,
            safety_factor: sf_field,
            excluded,
            edges: singular,
        },
    })
}

#[cfg(test)]
pub(crate) mod tests {
    use super::*;
    use crate::analysis::tests::material;

    /// An element's ten nodes, its shell level and its four integration points' stresses.
    type Element = ([u32; 10], u8, [[f64; 6]; 4]);

    /// A body put together by hand, post-processed. `(h, d)`: base mesh size and zone width.
    pub(crate) fn post(
        (h, d): (f64, f64),
        nodes: Vec<Vec3>,
        elements: &[Element],
        displacement: Vec<Vec3>,
        edges: EdgeZoneMap,
        print: &PrintModel,
    ) -> Solution {
        post_process(
            PostInput {
                mesh: TetMesh {
                    nodes,
                    elements: elements.iter().map(|e| e.0).collect(),
                },
                levels: elements.iter().map(|e| e.1).collect(),
                ip_stress: elements.iter().map(|e| e.2).collect(),
                displacement,
                edges,
                exclusion_distance: d,
                h,
                fixtures: Vec::new(),
                forces: Vec::new(),
            },
            &material(),
            print,
            [0.0, 0.0, 1.0],
            Instant::now(),
            (Duration::ZERO, Duration::ZERO, Duration::ZERO),
        )
        .unwrap()
    }

    /// 20 % infill: `0.2² = 0.04` of the solid's stiffness.
    pub(crate) fn sparse() -> PrintModel {
        PrintModel {
            infill: 0.2,
            ..PrintModel::solid()
        }
    }

    fn pull(s: f64) -> [[f64; 6]; 4] {
        [[s, 0.0, 0.0, 0.0, 0.0, 0.0]; 4]
    }

    /// Numbers in `0..1`, the same on every run.
    pub(crate) fn random() -> impl FnMut() -> f64 {
        let mut state = 1u64;
        move || {
            state = state.wrapping_mul(6364136223846793005).wrapping_add(1);
            (state >> 33) as f64 / (1u64 << 31) as f64
        }
    }

    #[test]
    fn wall_and_infill_break_at_the_same_strain() {
        // Hooke: strained to S_xy / E a solid strand carries S_xy, so it is at its limit, in
        // the wall (E), in the infill (0.04 E) and in an element half of each (0.52 E).
        let m = material();
        let strain = m.tensile_strength_xy / m.youngs_modulus;
        for (level, stiffness) in [(64, 1.0), (32, 0.52), (0, 0.04)] {
            let smeared = m.youngs_modulus * stiffness * strain;
            let element = (std::array::from_fn(|i| i as u32), level, pull(smeared));
            let s = post(
                (1.0, 0.0),
                vec![[0.0; 3]; 10],
                &[element],
                vec![[0.0; 3]; 10],
                EdgeZoneMap::default(),
                &sparse(),
            );
            assert!(
                (s.safety_factor.value - 1.0).abs() < 1e-12,
                "an element of {stiffness} times the solid's stiffness is about to break and gets \
                 safety factor {} from {} MPa",
                s.safety_factor.value,
                s.max_von_mises.value
            );
        }
    }

    #[test]
    fn soft_infill_moves_the_wall_stress_by_its_share_of_the_stiffness() {
        // A wall element at 20 MPa and an infill element (4 % of its stiffness) on the same
        // nodes. `strand`: the stress in the infill's strands, 4 % of it smeared. Two springs
        // side by side share one strain: (20 + 0.04 strand) / (1 + 0.04).
        for (strand, shared) in [(0.0, 19.230_769), (20.0, 20.0), (100.0, 23.076_923)] {
            let nodes: [u32; 10] = std::array::from_fn(|i| i as u32);
            let s = post(
                (1.0, 0.0),
                vec![[0.0; 3]; 10],
                &[
                    (nodes, SHELL_SAMPLES as u8, pull(20.0)),
                    (nodes, 0, pull(0.04 * strand)),
                ],
                vec![[0.0; 3]; 10],
                EdgeZoneMap::default(),
                &sparse(),
            );
            let wall = s.max_von_mises.value;
            assert!(
                (wall - shared).abs() < 1e-6,
                "a wall at 20 MPa on infill strands at {strand} MPa is reported at {wall} MPa \
                 instead of {shared}"
            );
        }
    }

    #[test]
    fn deflection_next_to_an_edge_is_reported() {
        let rim = [(
            SingularEdge::FixtureRim,
            vec![[[0.0, 0.0, 0.0], [0.0, 0.0, 10.0]]],
        )];
        let nodes: Vec<Vec3> = [[0.0, 1.0, 5.0], [0.0, 20.0, 5.0]]
            .into_iter()
            .flat_map(|p| [p; 10])
            .collect();
        let edges = classify_edge_zone(&nodes, &rim, 2.0, 0.0, &[]);
        let mut displacement = vec![[0.0, 0.0, 0.1]; 20];
        displacement[3] = [0.0, 0.0, 2.0];
        let element = |first: u32| (std::array::from_fn(|i| first + i as u32), 64, pull(1.0));
        let s = post(
            (2.0, 2.0),
            nodes,
            &[element(0), element(10)],
            displacement,
            edges,
            &PrintModel::solid(),
        );
        assert_eq!(s.excluded_nodes, 10);
        assert_eq!(
            s.max_deflection.value, 2.0,
            "a part that gives way right at its support passes a deflection limit"
        );
    }

    #[test]
    fn one_solves_safety_factor_is_that_outside_the_zones() {
        // XY strength 50 MPa: 40 MPa in a clamp edge's zone, 10 MPa outside it.
        let rim = [(
            SingularEdge::FixtureRim,
            vec![[[0.0, 0.0, 0.0], [0.0, 0.0, 10.0]]],
        )];
        let nodes: Vec<Vec3> = [[0.0, 1.0, 5.0], [0.0, 20.0, 5.0]]
            .into_iter()
            .flat_map(|p| [p; 10])
            .collect();
        let edges = classify_edge_zone(&nodes, &rim, 2.0, 0.0, &[]);
        let element = |first: u32, s: f64| (std::array::from_fn(|i| first + i as u32), 64, pull(s));
        let s = post(
            (2.0, 2.0),
            nodes,
            &[element(0, 40.0), element(10, 10.0)],
            vec![[0.0; 3]; 20],
            edges,
            &PrintModel::solid(),
        );
        assert_eq!(
            (s.safety_factor.value, s.edge_zones[0].safety_factor.value),
            (5.0, 1.25),
            "the safety factor observed on one mesh mixes a clamp edge's peak into the part's"
        );
    }

    #[test]
    fn an_elements_shell_share_is_the_share_of_its_volume_next_to_the_wall() {
        use crate::geom::{add, cross, scale};
        // A plane parallel to a face cuts a tetrahedron at the fraction t of its height below the
        // opposite corner: t³ of the volume lies above it. At 1/4 and 1/2 it runs between the 64
        // equal parts of the element, so that they count that volume exactly, in slivers, too.
        let mut random = random();
        let mut checked = 0;
        for k in 0..300 {
            let flat = [0.05, 1.0, 4.0][k % 3];
            let p: [Vec3; 4] =
                std::array::from_fn(|_| [4.0 * random(), 4.0 * random(), flat * random()]);
            let mesh = TetMesh {
                nodes: p.to_vec(),
                elements: vec![std::array::from_fn(|i| i as u32 % 4)],
            };
            for apex in 0..4 {
                let [a, b, c] = [1, 2, 3].map(|i| p[(apex + i) % 4]);
                let across = cross(sub(b, a), sub(c, a));
                let normal = scale(across, 1.0 / norm(across));
                let height = dot(sub(p[apex], a), normal).abs();
                if height < 1e-3 {
                    continue;
                }
                checked += 1;
                let u = scale(sub(b, a), 1e3 / norm(sub(b, a)));
                let v = cross(normal, u);
                let wall = |at: Vec3| [sub(sub(at, u), v), sub(add(at, u), v), add(at, v)];
                // The wall lies on the corner or on the face opposite to it.
                for (at, depth, solid) in [
                    (p[apex], 0.25, 1),
                    (p[apex], 0.5, 8),
                    (a, 0.5, 64 - 8),
                    (a, 0.75, 64 - 1),
                ] {
                    let boundary = TriangleIndex::new([wall(at)]);
                    let level = shell_levels(&mesh, &boundary, depth * height)[0];
                    assert_eq!(
                        level, solid,
                        "64ths of the element {p:?} that are solid wall: the model gets the \
                         stiffness of infill where the print has a wall, or the other way round"
                    );
                }
            }
        }
        assert!(checked > 1000, "{checked}");
    }

    #[test]
    fn a_node_lies_in_the_zone_of_a_rim_before_a_corners_and_of_the_nearest_edge_of_that_kind() {
        use SingularEdge::{FixtureRim, ReentrantCorner};
        let mut random = random();
        let mut point = |size: f64| -> Vec3 { std::array::from_fn(|_| size * random()) };
        let mut segments = |n: usize| -> Vec<[Vec3; 2]> {
            (0..n)
                .map(|_| {
                    let (a, b) = (point(30.0), point(4.0));
                    [a, [a[0] + b[0], a[1] + b[1], a[2] - b[2]]]
                })
                .collect()
        };
        let edges = [(FixtureRim, segments(25)), (ReentrantCorner, segments(25))];
        // (zone width, corner depth): a corner's zone is 2 + 0.7 mm wide.
        let (d, depth) = (2.0, 0.7);
        let own: Vec<Vec<usize>> = edges
            .iter()
            .map(|(_, segs)| {
                let middle: Vec<Vec3> = segs
                    .iter()
                    .map(|[a, b]| std::array::from_fn(|k| 0.5 * (a[k] + b[k])))
                    .collect();
                let only = [(FixtureRim, segs.clone())];
                let map = classify_edge_zone(&middle, &only, d, 0.0, &[]);
                map.nodes.iter().map(|n| n.zone.unwrap()).collect()
            })
            .collect();
        // Two edges are one group when a chain of gaps of at most `d` joins them. The gap is
        // taken between points along the edges, so one just below `d` may be missed.
        for (segs, group) in edges.iter().map(|e| &e.1).zip(&own) {
            let along = |[a, b]: [Vec3; 2], t: f64| -> Vec3 {
                std::array::from_fn(|k| a[k] + t * (b[k] - a[k]))
            };
            let gap = |i: usize, j: usize| {
                (0..=400)
                    .map(|k| {
                        let p = along(segs[i], f64::from(k) / 400.0);
                        crate::geom::point_segment_dist2(p, segs[j][0], segs[j][1]).sqrt()
                    })
                    .fold(f64::INFINITY, f64::min)
            };
            let joined = |limit: f64| {
                let mut g: Vec<usize> = (0..segs.len()).collect();
                for i in 0..segs.len() {
                    for j in 0..i {
                        if gap(i, j) <= limit && g[i] != g[j] {
                            let (from, to) = (g[i], g[j]);
                            g.iter_mut().filter(|x| **x == from).for_each(|x| *x = to);
                        }
                    }
                }
                g
            };
            let (near, reach) = (joined(0.86 * d), joined(d + 1e-3));
            for i in 0..segs.len() {
                for j in 0..i {
                    assert!(near[i] != near[j] || group[i] == group[j], "{i} {j} apart");
                    assert!(
                        group[i] != group[j] || reach[i] == reach[j],
                        "edges {i} and {j} have nothing to do with each other and are judged \
                         together: one singular edge takes the other's real stress out"
                    );
                }
            }
        }
        let points: Vec<Vec3> = (0..4000).map(|_| point(34.0)).collect();
        let map = classify_edge_zone(&points, &edges, d, depth, &[]);
        let (mut seen, mut corner_nearer) = ([0; 3], 0);
        for (p, node) in points.iter().zip(&map.nodes) {
            let nearest = |k: usize| {
                let segs = edges[k].1.iter().enumerate();
                segs.map(|(i, &[a, b])| {
                    let (u, v) = (sub(b, a), sub(*p, a));
                    let t = (dot(u, v) / dot(u, u)).clamp(0.0, 1.0);
                    let foot = std::array::from_fn(|k| a[k] + t * u[k]);
                    (norm(sub(*p, foot)), i)
                })
                .min_by(|a, b| a.0.total_cmp(&b.0))
                .unwrap()
            };
            let ((rim, r), (corner, c)) = (nearest(0), nearest(1));
            let rims = own[0].iter().max().unwrap() + 1;
            let expected = if rim <= d {
                seen[0] += 1;
                corner_nearer += usize::from(corner < rim);
                Some(own[0][r])
            } else if corner <= d + depth {
                seen[1] += 1;
                Some(rims + own[1][c])
            } else {
                seen[2] += 1;
                None
            };
            assert_eq!(
                node.zone, expected,
                "a node {rim} mm from a clamp edge and {corner} mm from a corner: its stress is \
                 judged with the wrong edge's, or left out of the gate"
            );
        }
        assert!(seen.iter().all(|&n| n > 100), "{seen:?}");
        assert!(
            corner_nearer > 0,
            "no node lies nearer to a corner than to its rim"
        );
    }

    #[test]
    fn a_corners_zone_is_as_wide_as_documented_with_a_soft_infill_and_with_a_solid_one() {
        use crate::{FacetSelector, NoClassifier};
        // An L 8 mm long and 4 mm wide, its inner corner at x = y = 4 mm; nodes every 0.5 mm.
        let full = crate::assembly::tests::block([0.0; 3], [8.0, 8.0, 1.0], [8, 8, 1]);
        let outside = |e: usize| full.centroid(e)[..2].iter().all(|&x| x > 4.0);
        let mut number = BTreeMap::new();
        let mut mesh = TetMesh::default();
        for (_, el) in full.elements.iter().enumerate().filter(|e| !outside(e.0)) {
            mesh.elements.push(el.map(|n| {
                *number.entry(n).or_insert_with(|| {
                    mesh.nodes.push(full.nodes[n as usize]);
                    mesh.nodes.len() as u32 - 1
                })
            }));
        }
        let plane = |d: usize| {
            let (mut lo, mut hi) = ([-1.0; 3], [9.0; 3]);
            (lo[d], hi[d]) = (8.0 - 1e-6, 8.0 + 1e-6);
            FacetSelector::in_box(lo, hi)
        };
        let case =
            LoadCase::new("bend")
                .fix("clamp", plane(1))
                .force("push", plane(0), [0.0, -1.0, 0.0]);
        let geometry = Geometry::Step(Vec::new());
        // The crate docs: one mesh size (1 mm), and with a softer infill √2 x the shell depth
        // (two lines of 0.45 mm) more: 1 + 1.41 x 0.9 = 2.27 mm.
        for (infill, width) in [(1.0, 1.0), (0.2, 2.27)] {
            let print = PrintModel {
                perimeters: 2,
                line_width: 0.45,
                infill,
                ..PrintModel::solid()
            };
            let problem = Problem {
                geometry: &geometry,
                case: &case,
                material: &material(),
                print: &print,
            };
            let meshed = || Ok((mesh.clone(), Duration::ZERO));
            let limit = Duration::from_secs(600);
            let s = solve_level(&problem, 1.0, meshed, 1.0, &[], limit, &mut NoClassifier).unwrap();
            let mut near = [0; 2];
            for (p, &excluded) in s.field.mesh.nodes.iter().zip(&s.field.excluded) {
                let r = (p[0] - 4.0).hypot(p[1] - 4.0);
                // Not the clamp's own zone, and not on the border.
                if p[1] > 6.9 || (r - width).abs() < 1e-6 {
                    continue;
                }
                assert_eq!(
                    excluded,
                    r < width,
                    "{infill} infill, {r} mm from the inner corner: its singular stress decides \
                     the safety factor, or a real stress beside it is left out"
                );
                near[usize::from(r > width)] += usize::from((r - width).abs() < 0.3);
            }
            assert!(
                near.iter().all(|&n| n > 0),
                "{near:?} nodes near the border"
            );
        }
    }

    #[test]
    fn edges_of_a_kind_form_groups_and_each_band_node_refers_to_its_own_edge() {
        // Three corner edges along z: two touching segments at x = 0 (one corner), a
        // segment at x = 1.5 (within one zone width of it: the same group) and one at
        // x = 20 (its own group); a fixture rim far away.
        let seg = |x: f64, z0: f64, z1: f64| [[x, 0.0, z0], [x, 0.0, z1]];
        let edges = [
            (
                SingularEdge::FixtureRim,
                vec![[[0.0, 50.0, 0.0], [10.0, 50.0, 0.0]]],
            ),
            (
                SingularEdge::ReentrantCorner,
                vec![
                    seg(20.0, 0.0, 10.0),
                    seg(0.0, 0.0, 5.0),
                    seg(1.5, 0.0, 10.0),
                    seg(0.0, 5.0, 10.0),
                ],
            ),
        ];
        let pts = [
            [0.5, 1.0, 5.0],  // the x = 0 corner's zone
            [20.0, 1.0, 5.0], // the x = 20 corner's zone
            [20.0, 3.0, 5.0], // its first band, 3 mm from it
            [20.0, 5.0, 2.0], // its second band, 5 mm from it
            [10.0, 3.0, 5.0], // nothing within 6 mm
            [5.0, 51.0, 0.0], // the rim's zone
        ];
        let map = classify_edge_zone(&pts, &edges, 2.0, 0.0, &[]);
        let kinds: Vec<SingularEdge> = map.groups.iter().map(|g| g.edge).collect();
        assert_eq!(
            kinds,
            [
                SingularEdge::FixtureRim,
                SingularEdge::ReentrantCorner,
                SingularEdge::ReentrantCorner
            ]
        );
        // Groups numbered by their first segment: the x = 20 corner, then x = 0 / 1.5.
        let (rim, far, near) = (0, 1, 2);
        assert_eq!(map.nodes[0].zone, Some(near));
        assert_eq!(map.nodes[1].zone, Some(far));
        assert_eq!(map.nodes[2].band, Some((far, 1, 3.0, [20.0, 0.0, 5.0])));
        assert_eq!(map.nodes[3].band, Some((far, 2, 5.0, [20.0, 0.0, 2.0])));
        assert_eq!(map.nodes[4], NodeEdge::default());
        assert_eq!(map.nodes[5].zone, Some(rim));
        // Traces: one point per 1 mm cell along the group's edges, the lowest cell first.
        assert_eq!(map.groups[far].trace.first(), Some(&[20.0, 0.0, 0.0]));
        assert_eq!(map.groups[far].trace.len(), 11);
        assert_eq!(map.groups[near].trace.first(), Some(&[0.0, 0.0, 0.0]));
        assert_eq!(map.groups[near].trace.len(), 22);
        let off = classify_edge_zone(&pts, &edges, 0.0, 0.0, &[]);
        assert!(off.groups.is_empty() && off.nodes.iter().all(|n| *n == NodeEdge::default()));
    }

    #[test]
    fn a_stress_that_rises_to_the_surface_is_reported_as_high_as_it_is_there() {
        // One tetrahedron in the field σxx = 30 + 2x − y + 3z MPa. The solver knows it at the
        // four integration points only, at (5 + 3√5) / 20 and (5 − √5) / 20 (Zienkiewicz &
        // Taylor, 4-point rule of degree 2).
        let field = |p: Vec3| 30.0 + 2.0 * p[0] - p[1] + 3.0 * p[2];
        let corners: [Vec3; 4] = [
            [0.0, 0.0, 0.0],
            [4.0, 1.0, 0.0],
            [1.0, 3.0, 0.5],
            [0.5, 1.0, 5.0],
        ];
        let at = |weights: [f64; 4]| -> Vec3 {
            std::array::from_fn(|k| (0..4).map(|i| weights[i] * corners[i][k]).sum())
        };
        let root5 = 5f64.sqrt();
        let (near, far) = ((5.0 + 3.0 * root5) / 20.0, (5.0 - root5) / 20.0);
        let points = std::array::from_fn(|i| {
            let mut weights = [far; 4];
            weights[i] = near;
            [field(at(weights)), 0.0, 0.0, 0.0, 0.0, 0.0]
        });
        let middle = |i: usize, j: usize| {
            let mut weights = [0.0; 4];
            (weights[i], weights[j]) = (0.5, 0.5);
            at(weights)
        };
        let mut nodes = corners.to_vec();
        nodes.extend([(0, 1), (1, 2), (2, 0), (0, 3), (1, 3), (2, 3)].map(|(i, j)| middle(i, j)));
        let s = post(
            (1.0, 0.0),
            nodes.clone(),
            &[(std::array::from_fn(|i| i as u32), 64, points)],
            vec![[0.0; 3]; 10],
            EdgeZoneMap::default(),
            &PrintModel::solid(),
        );
        for (p, stress) in nodes.iter().zip(&s.field.stress) {
            assert!(
                (stress[0] - field(*p)).abs() < 1e-9,
                "{} MPa at the surface point {p:?} are reported as {} MPa",
                field(*p),
                stress[0]
            );
        }
    }

    #[test]
    fn stress_measures() {
        let uniaxial = [10.0, 0.0, 0.0, 0.0, 0.0, 0.0];
        assert!((von_mises(&uniaxial) - 10.0).abs() < 1e-12);
        let shear = [0.0, 0.0, 0.0, 5.0, 0.0, 0.0];
        assert!((von_mises(&shear) - 5.0 * 3f64.sqrt()).abs() < 1e-12);
        let x = [1.0, 0.0, 0.0];
        let z = [0.0, 0.0, 1.0];
        assert_eq!(plane_stress(&uniaxial, x), (10.0, 0.0));
        assert_eq!(plane_stress(&uniaxial, z), (0.0, 0.0));
        let d = std::f64::consts::FRAC_1_SQRT_2;
        let (sn, tau) = plane_stress(&shear, [d, d, 0.0]);
        assert!((sn - 5.0).abs() < 1e-12 && tau.abs() < 1e-12);
    }

    #[test]
    fn layer_plane_shear_and_interlayer_criterion() {
        // Torsion-like state: τ_xz = 10 on a part printed along +Z.
        let s = [0.0, 0.0, 0.0, 0.0, 10.0, 0.0];
        let (sn, tau) = plane_stress(&s, [0.0, 0.0, 1.0]);
        assert_eq!((sn, tau), (0.0, 10.0));
        assert!((interlayer_stress(sn, tau) - 10.0 * 3f64.sqrt()).abs() < 1e-12);
        assert_eq!(interlayer_stress(7.0, 0.0), 7.0);
        assert_eq!(interlayer_stress(-7.0, 0.0), 0.0);
        let peak = |normal, shear| LayerPeak {
            value: interlayer_stress(normal, shear),
            normal,
            shear,
            location: [0.0; 3],
            zone: Zone::Shell,
        };
        assert_eq!(peak(10.0, 1.0).mode(), StressDirection::LayerNormal);
        assert_eq!(peak(1.0, 10.0).mode(), StressDirection::LayerShear);
    }

    #[test]
    fn rim_edges_of_a_fixture_patch() {
        // Two facets sharing the edge (1,2): the patch rim is the 4 outer edges.
        let f = |a: u32, b: u32, c: u32| BoundaryFacet {
            element: 0,
            nodes: [a, b, c, 0, 0, 0],
            centroid: [0.0; 3],
            normal: [0.0; 3],
            area: 1.0,
        };
        let facets = [f(0, 1, 2), f(2, 1, 3)];
        let rim = fixture_rim_edges(&facets, &[0, 1]);
        assert_eq!(rim, vec![[0, 1], [0, 2], [1, 3], [2, 3]]);
    }

    #[test]
    fn a_singular_stress_counts_no_more_than_at_the_border_of_its_zone() {
        // A clamp's edge at x = 0 and a corner at x = 3, zones of 2 mm. The stress of a crack, the
        // steepest there is, goes with one over the square root of the distance to its edge.
        let along_z = |x: f64| vec![[[x, 0.0, 0.0], [x, 0.0, 10.0]]];
        let edges = [
            (SingularEdge::FixtureRim, along_z(0.0)),
            (SingularEdge::ReentrantCorner, along_z(3.0)),
        ];
        let places = [(0.5, 0.5), (1.4, 1.4), (1.6, 1.4), (2.9, 0.1), (4.0, 1.0)];
        let points: Vec<Vec3> = places.iter().map(|(x, _)| [*x, 0.0, 5.0]).collect();
        let map = classify_edge_zone(&points, &edges, 2.0, 0.0, &[]);
        for (node, (x, to_edge)) in map.nodes.iter().zip(places) {
            let crack = 1.0 / f64::sqrt(to_edge);
            let border = 1.0 / f64::sqrt(2.0);
            assert!((crack * node.fall - border).abs() < 1e-12, "at x = {x}");
        }
    }

    #[test]
    fn a_zone_hides_a_stress_only_where_nothing_beyond_it_is_read() {
        // An edge along z with a zone of 2 mm, and one 3 mm from it: no node between them is outside
        // both zones.
        let along_z = |x: f64| [[x, 0.0, 0.0], [x, 0.0, 10.0]];
        let hidden = |edges: Vec<[Vec3; 2]>, beyond: Vec3| {
            let points = [[1.0, 0.0, 5.0], beyond];
            let edges = [(SingularEdge::ReentrantCorner, edges)];
            let map = classify_edge_zone(&points, &edges, 2.0, 0.0, &[]);
            !map.nodes[0].read
        };
        let one = || vec![along_z(0.0)];
        assert!(!hidden(one(), [3.0, 0.0, 5.0]));
        assert!(hidden(one(), [-3.0, 0.0, 5.0]), "on the other side");
        assert!(hidden(one(), [3.0, 0.0, 8.0]), "3 mm along the edge");
        assert!(hidden(vec![along_z(0.0), along_z(3.0)], [5.5, 0.0, 5.0]));
    }

    #[test]
    fn an_edge_in_a_finer_box_has_a_zone_of_that_size() {
        let edges = [(
            SingularEdge::FixtureRim,
            vec![
                [[0.0, 0.0, 0.0], [0.0, 0.0, 10.0]],
                [[0.0, 0.0, 10.0], [0.0, 0.0, 20.0]],
            ],
        )];
        let finer = LocalSize {
            min: [-1.0, -1.0, -1.0],
            max: [1.0, 1.0, 11.0],
            size: 0.5,
        };
        let points = [[0.4, 0.0, 5.0], [0.6, 0.0, 5.0], [0.6, 0.0, 15.0]];
        let map = classify_edge_zone(&points, &edges, 2.0, 0.0, &[finer]);
        let zones: Vec<bool> = map.nodes.iter().map(|n| n.zone.is_some()).collect();
        assert_eq!(zones, [true, false, true]);
        let widths: Vec<f64> = map.groups.iter().map(|g| g.width).collect();
        assert_eq!(widths, [0.5, 2.0]);
    }

    #[test]
    fn hot_spot_extrapolates_the_outside_field_linearly_to_the_edge() {
        // A linear field σ(r) = 12 − 0.6 r sampled at r = 2.1 and 4.1 (zone 2 mm):
        // the edge value 12 back.
        let s = |r: f64| 12.0 - 0.6 * r;
        let hs = hot_spot(s(2.1), 2.1, Some((s(4.1), 4.1)), 2.0);
        assert!((hs - 12.0).abs() < 1e-12, "{hs}");
        // A flat (or rising-outward) field: the first band's value, never below.
        assert_eq!(hot_spot(10.0, 2.1, Some((10.0, 4.1)), 2.0), 10.0);
        assert_eq!(hot_spot(10.0, 2.1, Some((11.0, 4.1)), 2.0), 10.0);
        assert_eq!(hot_spot(10.0, 2.1, None, 2.0), 10.0);
        // Two reference points closer than d / 2 use d / 2 as spacing (bounded).
        let close = hot_spot(10.0, 3.9, Some((9.9, 4.0)), 2.0);
        assert!((close - (10.0 + 0.1 * 3.9 / 1.0)).abs() < 1e-12, "{close}");
    }

    #[test]
    fn sharp_reentrant_edges_are_concave_and_turn_more_than_the_threshold() {
        // The edge (0,1) along z at the origin; facet A in the plane y = 0 (x > 0),
        // facet B turned about the edge by `turn` from A, away from A's normal side.
        let nodes = |turn: f64| -> Vec<Vec3> {
            let t = turn.to_radians();
            vec![
                [0.0, 0.0, 0.0],
                [0.0, 0.0, 1.0],
                [1.0, 0.0, 0.0],
                // B's far corner: A's direction (+x) rotated by 180° − turn toward +y.
                [-(t.cos()), t.sin(), 0.0],
            ]
        };
        let facet = |n: [u32; 3], normal: Vec3| BoundaryFacet {
            element: 0,
            nodes: [n[0], n[1], n[2], 0, 0, 0],
            centroid: [0.0; 3],
            normal,
            area: 1.0,
        };
        // Re-entrant (solid below A, i.e. y < 0, and behind B): outward normals +y on A and
        // B's normal pointing to A's side.
        let case = |turn: f64, sign: f64| {
            let p = nodes(turn);
            let t = turn.to_radians();
            // B lies along (−cos t, sin t); its normal perpendicular, toward +x side.
            let nb = [sign * t.sin(), sign * t.cos(), 0.0];
            let na = [0.0, sign, 0.0];
            let facets = [facet([0, 1, 2], na), facet([1, 0, 3], nb)];
            reentrant_edges(&p, &facets, 0..2)
        };
        // A 90° step (interior 270°): re-entrant.
        assert_eq!(case(90.0, 1.0), vec![[0, 1]]);
        assert!(case(90.0, -1.0).is_empty());
        // A fillet-like 45° turn stays below the threshold.
        assert!(case(45.0, 1.0).is_empty());
        // A 75° turn (a dovetail root) is above it.
        assert_eq!(case(75.0, 1.0), vec![[0, 1]]);
    }
}
