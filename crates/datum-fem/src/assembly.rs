//! FEM of an ASSEMBLY: several bodies, each meshed on its own, joined by interface
//! models instead of being fused.
//!
//! ```text
//! bodies (STEP, placed in ONE frame) ─ gmsh per body (same h / local sizes / curvature)
//!   → combined mesh (node / element offsets per body) → load case resolved on all facets
//!   → interfaces found GEOMETRICALLY: facets of two bodies that face each other (normals
//!     opposed within ~45°) where they overlap closer than the contact distance (the fit
//!     play); each is held against the bodies' exact surfaces (`joints`)
//!       contact model: quadrature over the slave faces (normal penalty, Coulomb friction)
//!       tied model / bonded pair: eliminate the slave interpolation equations
//!   → fasteners
//!       printed screw (a meshed member): thread zone TIED to the hole over the engaged
//!         length, head contact found like any interface, preload = thermal shrink of the
//!         free shank (step 1), screw force = ∫σ_axial dV / L over the shank
//!       bolt (bought, not meshed): an axial spring of the bolt's stiffness between two
//!         positions, each the area-weighted mean of the head-bearing
//!         ring on the clamped body and the thread engagement in the base body; preload =
//!         a force pair on those positions (step 1); then lock the achieved rest length
//!   → step 1 (preload, when any) → step 2 (+ the external forces); one bounded FieldCraft solve
//!   → per body: the single-part stress recovery (strength checks, singular-edge zone at
//!     fixture, interface and fastener rims and sharp re-entrant edges, out of the safety
//!     factor), deflection = step 2 − step 1 (the LOAD's deflection)
//!   → per interface: largest opening of faces that touched in the design (joint gap),
//!     largest slip, largest contact pressure
//! analysis = both mesh levels + the per-body convergence gate (+ the joint gap's)
//! ```
//!
//! ## What is never reported as measured
//!
//! * The JOINT GAP is measured only where a CONTACT interface has faces that touch in the
//!   design (modelled gap ≤ [`CLOSED_GAP`], or a third of the contact distance when less).
//!   [`AssemblyReported::joint_gap`] is the largest over the places measured on both mesh
//!   levels, [`AssemblyReported::gaps_missed`] names the others that touch.
//!
//! ## Why geometric interfaces
//!
//! A connector says how the parts are PLACED, not where they touch: a dovetail's flanks,
//! a split plane, a screw head on a plate are all just faces of two bodies that coincide
//! (or nearly — the modelled fit play). Only what geometry cannot
//! show comes from a connector: a fastener's thread engagement and preload, a bond.
//!
//! ## Defaults (documented in LANGUAGE.md §9.2)
//!
//! * [unverified] Friction [`DEFAULT_FRICTION`] = 0.3 (printed PLA / PETG on itself is
//!   0.3–0.5; the lower value slips more — the compliant side for stiffness).
//! * Penalty stiffness `K = 10 · E_min / h` (MPa/mm), stick slope `K / 10`: a 10 MPa
//!   contact pressure penetrates `h · p / (10 E)` ≈ 1 µm on PETG at h = 2 mm.

use std::collections::{BTreeMap, BTreeSet};
mod equilibrium;
mod joints;
use equilibrium::StepResults;
use std::time::{Duration, Instant};

use crate::analysis::{
    convergence_scaled, governing_utilization, Bound, Convergence, Engine, NonConvergence,
    Quantity, Reported, Settings,
};
use crate::case::{resolve_with, FacetClassifier, FixtureReport, ForceReport, LoadCase};
use crate::error::{FemError, RegionKind};
use crate::geom::{add, dot, norm, scale, sub, Vec3};
use crate::material::{check as check_material, level_fraction, Material, PrintModel};
use crate::mesh::{mesh_geometry, BoundaryFacet, Geometry, LocalSize, MeshOptions, TetMesh};
use crate::settled::{passes, work_and_more, Agreed, CoarseCause, Found, Levels, TooCoarse};
use crate::solve::{
    classify_edge_zone, fixture_rim_edges, post_process, reentrant_edges, shell_levels, Extremum,
    Level, PostInput, SingularEdge, Solution, Timings,
};
use crate::tools::Toolchain;

pub const DEFAULT_FRICTION: f64 = 0.3;

/// Two facets face each other when their outward normals are opposed within this
/// cosine (`n_a · n_b ≤ −0.7`, about 45°).
pub const OPPOSED_COS: f64 = 0.7;

/// Penalty stiffness factor: `K = PENALTY_FACTOR · E_min / h`.
pub const PENALTY_FACTOR: f64 = 10.0;

pub const STICK_SLOPE_FRACTION: f64 = 0.1;

pub const MAX_INCREMENTS: u32 = 200;

/// A face point counts as TOUCHING in the design (its opening is a joint gap) when its
/// modelled gap is at most this, mm (capped further at a third of the contact distance).
pub const CLOSED_GAP: f64 = 0.1;

/// The least scale, mm, a change of the joint gap between the mesh levels is judged on: an
/// opening of a few µm (penalty-contact noise at a joint's edge) is no signal.
pub const JOINT_GAP_FLOOR: f64 = 0.5 * CLOSED_GAP;

/// How many times both levels are meshed again with finer elements at joints that a mesh lacks.
pub const JOINT_REFINEMENTS: u32 = 2;

/// The thermal expansion coefficient given to a printed screw's shank for its preload.
const PRELOAD_ALPHA: f64 = 1e-5;

/// One body of an assembly analysis: its geometry already placed in the ASSEMBLY frame
/// (the frame of the regions and forces), its material and its print model (the build
/// axis in the assembly frame).
#[derive(Debug, Clone, Copy)]
pub struct Body<'a> {
    pub name: &'a str,
    /// The placed geometry (one solid).
    pub geometry: &'a Geometry,
    pub material: &'a Material,
    pub print: &'a PrintModel,
    /// The surface of the geometry as triangles, counter-clockwise from outside, at most a
    /// tenth of the closed gap ([`closed_gap`]) off it.
    pub surface: &'a [[Vec3; 3]],
}

/// The play up to which two faces count as touching in the design, mm.
pub fn closed_gap(contact_distance: f64) -> f64 {
    CLOSED_GAP.min(contact_distance / 3.0)
}

#[derive(Debug, Clone, Copy, PartialEq, serde::Serialize, serde::Deserialize)]
pub enum InterfaceModel {
    /// Surface-to-surface contact.
    Contact {
        /// The friction coefficient, `≥ 0`.
        friction: f64,
    },
    /// Every interface tied (bonded).
    Tied,
}

#[derive(Debug, Clone, PartialEq, serde::Serialize, serde::Deserialize)]
pub enum FastenerKind {
    PrintedScrew {
        screw: usize,
        /// The body with the threaded hole.
        receiver: usize,
    },
    /// A bought bolt (not meshed): its head bears on body `head` (the clamped part)
    /// at `head_offset` before the thread origin, its thread engages body `base`.
    Bolt {
        head: usize,
        base: usize,
        /// Axial stiffness of the bolt, N/mm.
        stiffness: f64,
        /// Outer radius of the head's bearing ring, mm.
        head_radius: f64,
        /// Inner radius of the bearing ring (the clearance hole), mm.
        hole_radius: f64,
        /// Distance from the head's bearing face to the thread origin, mm (> 0).
        head_offset: f64,
    },
}

impl FastenerKind {
    /// The two bodies it joins.
    pub fn bodies(&self) -> (usize, usize) {
        match *self {
            FastenerKind::PrintedScrew { screw, receiver } => (screw, receiver),
            FastenerKind::Bolt { head, base, .. } => (head, base),
        }
    }
}

#[derive(Debug, Clone, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Fastener {
    pub name: String,
    pub kind: FastenerKind,
    /// The point on the axis where the thread engagement starts (the hole's entry), mm.
    pub origin: Vec3,
    /// Unit axis INTO the thread (from the head toward the thread's end).
    pub axis: Vec3,
    /// Engaged thread length from `origin` along `axis`, mm.
    pub engaged: f64,
    /// Radius of the thread zone around the axis, mm.
    pub radius: f64,
    /// How far apart the thread surfaces may be and still be tied, mm (the printed
    /// thread's flank gap plus the facets' chord).
    pub tie_tolerance: f64,
    /// Preload target, N (`0`: none). Not applied under [`InterfaceModel::Tied`]
    /// ([`FastenerReport::note`] then says so).
    pub preload: f64,
}

#[derive(Debug, Clone)]
pub struct AssemblyProblem<'a> {
    /// At least two.
    pub bodies: Vec<Body<'a>>,
    /// Fixtures and forces, selected on the facets of ALL bodies (assembly frame).
    pub case: &'a LoadCase,
    pub interface: InterfaceModel,
    /// Body pairs whose touching faces are always tied (glued, panel-mounted).
    pub bonded: Vec<(usize, usize)>,
    /// Body pairs that a connector of the design joins, and the connector's name.
    pub joined: Vec<(usize, usize, String)>,
    pub fasteners: Vec<Fastener>,
    /// Faces of two bodies closer than this (and facing each other) form an interface, mm.
    pub contact_distance: f64,
}

/// One place where two bodies face each other. Two bodies can have several.
#[derive(Debug, Clone, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct InterfaceReport {
    /// The first body.
    pub a: usize,
    /// The second body.
    pub b: usize,
    /// The number of the place in the geometry, the same on every mesh.
    pub place: usize,
    pub tied: bool,
    /// The area on this mesh, mm².
    pub area: f64,
    /// The area in the geometry, mm².
    pub exact_area: f64,
    /// The part of the geometry's area that touches in the design ([`closed_gap`]), mm².
    pub closed_area: f64,
    /// It touches in the design and has no point on this mesh that measures its gap.
    pub gap_missed: bool,
    /// The points of it that touch in the design (modelled gap ≤ the closed gap): where
    /// [`InterfaceReport::max_gap`] is measured. `0`: this interface measures no gap at all.
    pub closed_points: usize,
    /// The largest OPENING of a point that touches in the design (preload + load), mm,
    /// and where (`0` when nothing opens; meaningless when
    /// [`InterfaceReport::closed_points`] is `0` or the interface is tied).
    pub max_gap: Extremum,
    /// The largest slip along the faces under the load (step 2 − step 1), mm.
    pub max_slip: f64,
    /// The largest contact pressure, MPa (`0` for a tied interface or no contact).
    pub max_pressure: f64,
}

#[derive(Debug, Clone, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct FastenerReport {
    pub name: String,
    /// The preload target, N.
    pub preload_target: f64,
    /// The measured axial force after preloading (step 1), N; `None` when unmeasured.
    pub preload: Option<f64>,
    /// The measured axial force under preload + load, N; `None` when unmeasured.
    pub force: Option<f64>,
    /// Why it is unmeasured / the preload not applied (`None` when both are).
    pub note: Option<String>,
}

#[derive(Debug, Clone, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct RegionAreas {
    pub kind: RegionKind,
    pub name: String,
    /// Per body (problem order): the area of its facets the region selected, mm².
    pub per_body: Vec<f64>,
}

#[derive(Debug, Clone, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct AssemblySolution {
    /// The mesh size h, mm.
    pub mesh_size: f64,
    pub nodes: usize,
    pub elements: usize,
    /// Per body: the single-part solution (deflection = the load's: step 2 − step 1).
    pub bodies: Vec<Solution>,
    /// The interfaces found, one for each place, in body-pair order.
    pub interfaces: Vec<InterfaceReport>,
    /// The fasteners, in problem order.
    pub fasteners: Vec<FastenerReport>,
    pub fixtures: Vec<FixtureReport>,
    pub forces: Vec<ForceReport>,
    /// Per region (the fixtures in case order, then the forces): the selected area on each body.
    pub region_areas: Vec<RegionAreas>,
    pub timings: Timings,
}

impl AssemblySolution {
    pub fn without_field(&self) -> AssemblySolution {
        AssemblySolution {
            bodies: self.bodies.iter().map(Solution::without_field).collect(),
            ..self.clone()
        }
    }

    /// The largest load deflection over all bodies, and the body.
    pub fn max_deflection(&self) -> Option<(usize, Extremum)> {
        let mut best: Option<(usize, Extremum)> = None;
        for (b, s) in self.bodies.iter().enumerate() {
            if best.is_none_or(|(_, e)| s.max_deflection.value > e.value) {
                best = Some((b, s.max_deflection));
            }
        }
        best
    }

    /// `None`: no interface measured a gap.
    pub fn max_joint_gap(&self) -> Option<Extremum> {
        let mut best: Option<Extremum> = None;
        for i in self.interfaces.iter().filter(|i| measures_gap(i)) {
            if best.is_none_or(|b| i.max_gap.value > b.value) {
                best = Some(i.max_gap);
            }
        }
        best
    }

    /// All bodies' fields as ONE [`Solution`] (for the VTU export); the headline numbers are
    /// body 0's.
    pub fn combined(&self) -> Option<Solution> {
        let first = self.bodies.first()?;
        let mut out = first.clone();
        let f = &mut out.field;
        *f = Default::default();
        for s in &self.bodies {
            let off = f.mesh.nodes.len() as u32;
            let g = &s.field;
            f.mesh.nodes.extend_from_slice(&g.mesh.nodes);
            f.mesh
                .elements
                .extend(g.mesh.elements.iter().map(|el| el.map(|n| n + off)));
            f.shell_level.extend_from_slice(&g.shell_level);
            f.zones.extend_from_slice(&g.zones);
            f.displacement.extend_from_slice(&g.displacement);
            f.stress.extend_from_slice(&g.stress);
            f.von_mises.extend_from_slice(&g.von_mises);
            f.layer_normal.extend_from_slice(&g.layer_normal);
            f.layer_shear.extend_from_slice(&g.layer_shear);
            f.interlayer.extend_from_slice(&g.interlayer);
            f.safety_factor.extend_from_slice(&g.safety_factor);
            f.excluded.extend_from_slice(&g.excluded);
        }
        Some(out)
    }
}

fn measures_gap(i: &InterfaceReport) -> bool {
    !i.tied && i.closed_points > 0
}

#[derive(Debug, Clone, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct AssemblyReported {
    pub bodies: Vec<Reported>,
    pub governing: usize,
    /// The largest load deflection (envelope) and its body.
    pub max_deflection: Extremum,
    pub deflection_body: usize,
    /// The largest joint gap over the interfaces that both levels measured; `None` without one.
    pub joint_gap: Option<Extremum>,
    /// The contact interfaces (`a`, `b`) that touch in the design and whose gap was not measured
    /// on both levels.
    pub gaps_missed: Vec<(usize, usize)>,
    /// Settled, or a mesh-limited upper bound (any body's flags).
    pub bound: Bound,
}

#[derive(Debug, Clone, PartialEq, serde::Serialize, serde::Deserialize)]
pub enum AssemblyConvergence {
    Converged(Box<AssemblyReported>),
    /// A quantity of body `body` (or the joint gap: `body` = `None`) grew under
    /// refinement.
    NonConverged {
        body: Option<usize>,
        detail: NonConvergence,
    },
    /// The meshes agree on a stress in body `body` that is too low.
    TooCoarse {
        body: usize,
        detail: TooCoarse,
    },
}

#[derive(Debug, Clone, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct AssemblyAnalysis {
    pub case: String,
    /// The body names, in problem order.
    pub bodies: Vec<String>,
    pub convergence: AssemblyConvergence,
    pub coarse: AssemblySolution,
    pub refined: AssemblySolution,
    /// The base mesh size in the box the meshes had to be finer in, mm.
    pub finer: Option<f64>,
    /// See [`crate::Analysis::deflects_more`]: of any body.
    pub deflects_more: bool,
    pub gmsh_version: String,
    pub solver_version: String,
    pub solver_work: String,
    pub elapsed: Duration,
    pub from_cache: bool,
    pub cache_warning: Option<String>,
}

impl AssemblyAnalysis {
    /// The reported values, when the gate passed.
    pub fn result(&self) -> Option<&AssemblyReported> {
        match &self.convergence {
            AssemblyConvergence::Converged(r) => Some(r),
            AssemblyConvergence::NonConverged { .. } | AssemblyConvergence::TooCoarse { .. } => {
                None
            }
        }
    }

    fn compact(&self, keep_refined_fields: bool) -> AssemblyAnalysis {
        AssemblyAnalysis {
            coarse: self.coarse.without_field(),
            refined: if keep_refined_fields {
                self.refined.clone()
            } else {
                self.refined.without_field()
            },
            from_cache: false,
            cache_warning: None,
            ..self.clone()
        }
    }
}

/// The gap of one place that both mesh levels measured.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct JointGap {
    pub bodies: (usize, usize),
    /// On the base level.
    pub coarse: Extremum,
    /// On the refined level.
    pub refined: Extremum,
}

impl JointGap {
    /// The larger of the two.
    pub fn envelope(&self) -> Extremum {
        if self.coarse.value > self.refined.value {
            self.coarse
        } else {
            self.refined
        }
    }
}

/// The gap of every place that measured one on both levels.
pub fn joint_gaps(coarse: &AssemblySolution, refined: &AssemblySolution) -> Vec<JointGap> {
    let gap = |i: &InterfaceReport| {
        let same = |c: &&InterfaceReport| c.place == i.place && (c.a, c.b) == (i.a, i.b);
        let other = coarse.interfaces.iter().find(same);
        let other = other.filter(|c| measures_gap(c) && measures_gap(i))?;
        Some(JointGap {
            bodies: (i.a, i.b),
            coarse: other.max_gap,
            refined: i.max_gap,
        })
    };
    refined.interfaces.iter().filter_map(gap).collect()
}

/// The bodies of the contact places that touch in the design and lack a gap on one of the levels.
fn gaps_missed(coarse: &AssemblySolution, refined: &AssemblySolution) -> Vec<(usize, usize)> {
    let lacks = |of: &AssemblySolution, on: &AssemblySolution| {
        let measured = |i: &InterfaceReport| {
            let same = |c: &InterfaceReport| c.place == i.place && (c.a, c.b) == (i.a, i.b);
            on.interfaces.iter().any(|c| same(c) && measures_gap(c))
        };
        let missed =
            |i: &&InterfaceReport| !i.tied && (i.gap_missed || (measures_gap(i) && !measured(i)));
        let missed = of.interfaces.iter().filter(missed);
        missed.map(|i| (i.a, i.b)).collect::<Vec<_>>()
    };
    let mut out = lacks(coarse, refined);
    out.extend(lacks(refined, coarse));
    out.sort_unstable();
    out.dedup();
    out
}

/// See [`governing_utilization`]: of all bodies.
fn governing(
    coarse: &AssemblySolution,
    refined: &AssemblySolution,
    materials: &[&Material],
) -> f64 {
    let bodies = coarse.bodies.iter().zip(&refined.bodies).zip(materials);
    bodies
        .map(|((c, r), m)| governing_utilization(c, r, m))
        .fold(0.0, f64::max)
}

pub fn assembly_convergence(
    coarse: &AssemblySolution,
    refined: &AssemblySolution,
    policy: &crate::analysis::ConvergencePolicy,
    materials: &[&Material],
) -> AssemblyConvergence {
    let floor = governing(coarse, refined, materials);
    let mut bodies = Vec::with_capacity(coarse.bodies.len());
    let mut grows: Vec<(usize, NonConvergence)> = Vec::new();
    for (b, (c, r)) in coarse.bodies.iter().zip(&refined.bodies).enumerate() {
        let Some(m) = materials.get(b) else {
            continue;
        };
        match convergence_scaled(c, r, policy, m, floor) {
            Convergence::Converged(rep) => bodies.push(*rep),
            Convergence::TooCoarse(detail) => {
                return AssemblyConvergence::TooCoarse { body: b, detail }
            }
            Convergence::NonConverged(nc) => grows.push((b, nc)),
        }
    }
    // Whatever the order of the bodies: a stress before a deflection, of stresses the one that grows
    // most, of deflections the largest.
    let size = |d: &NonConvergence| match d.quantity {
        Quantity::MaxDeflection => d.refined,
        _ => d.relative_change,
    };
    let before = |a: &NonConvergence, b: &NonConvergence| {
        let of_one = size(b).total_cmp(&size(a));
        a.quantity.cmp(&b.quantity).then(of_one)
    };
    if let Some((b, detail)) = grows.into_iter().min_by(|a, b| before(&a.1, &b.1)) {
        return AssemblyConvergence::NonConverged {
            body: Some(b),
            detail,
        };
    }
    let gaps = joint_gaps(coarse, refined);
    let largest = gaps.iter().flat_map(|g| [g.coarse.value, g.refined.value]);
    let largest = largest.fold(0.0, f64::max);
    let deflection = |s: &AssemblySolution| s.max_deflection().map_or(0.0, |(_, e)| e.value);
    let displacement = deflection(coarse).max(deflection(refined)).max(largest);
    let scale = largest.max(JOINT_GAP_FLOOR.min(displacement));
    let change = |g: &JointGap| {
        if g.refined.value == g.coarse.value {
            0.0
        } else {
            (g.refined.value - g.coarse.value) / scale.max(f64::MIN_POSITIVE)
        }
    };
    let worst = gaps.iter().map(|g| (change(g), g));
    let worst = worst.max_by(|x, y| x.0.total_cmp(&y.0));
    if let Some((change, g)) =
        worst.filter(|(change, _)| !change.is_finite() || *change > policy.deflection_tolerance)
    {
        return AssemblyConvergence::NonConverged {
            body: None,
            detail: NonConvergence {
                quantity: Quantity::JointGap,
                coarse: g.coarse.value,
                refined: g.refined.value,
                relative_change: change,
                tolerance: policy.deflection_tolerance,
                location: g.refined.location,
            },
        };
    }
    let joint_gap =
        gaps.iter()
            .map(JointGap::envelope)
            .reduce(|x, y| if y.value > x.value { y } else { x });
    let gaps_missed = gaps_missed(coarse, refined);
    let mut governing = 0;
    let mut deflection_body = 0;
    for (b, r) in bodies.iter().enumerate() {
        if r.safety_factor.value < bodies[governing].safety_factor.value {
            governing = b;
        }
        if r.max_deflection.value > bodies[deflection_body].max_deflection.value {
            deflection_body = b;
        }
    }
    let mut flags = (false, false, false);
    for r in &bodies {
        if let Bound::MeshLimitedUpperBound {
            von_mises,
            interlayer,
            deflection,
        } = r.bound
        {
            flags.0 |= von_mises;
            flags.1 |= interlayer;
            flags.2 |= deflection;
        }
    }
    let bound = if flags.0 || flags.1 || flags.2 {
        Bound::MeshLimitedUpperBound {
            von_mises: flags.0,
            interlayer: flags.1,
            deflection: flags.2,
        }
    } else {
        Bound::Settled
    };
    let Some(max_deflection) = bodies.get(deflection_body).map(|r| r.max_deflection) else {
        return AssemblyConvergence::NonConverged {
            body: None,
            detail: NonConvergence {
                quantity: Quantity::MaxDeflection,
                coarse: 0.0,
                refined: 0.0,
                relative_change: f64::INFINITY,
                tolerance: policy.deflection_tolerance,
                location: [0.0; 3],
            },
        };
    };
    AssemblyConvergence::Converged(Box::new(AssemblyReported {
        governing,
        deflection_body,
        max_deflection,
        joint_gap,
        gaps_missed,
        bound,
        bodies,
    }))
}

struct BodyMesh {
    mesh: TetMesh,
    node_off: usize,
    elem_off: usize,
    levels: Vec<u8>,
    build_axis: Vec3,
}

/// A point of a facet: the facet's nodes and their weights.
type Hold = ([u32; 6], [f64; 6]);

/// A point of one body and its partner on the other one (undeformed pairing).
#[derive(Debug, Clone, Copy)]
struct NodePair {
    slave: Hold,
    master: Hold,
    /// From the master to the slave.
    normal: Vec3,
    g0: f64,
    location: Vec3,
}

struct Interface {
    a: usize,
    b: usize,
    /// The number of the place in the geometry.
    place: usize,
    tied: bool,
    master: Vec<usize>,
    slave: Vec<usize>,
    /// Facet by facet (their numbers in the model).
    overlaps: Vec<joints::Overlap>,
    /// Where its gap and its slip are measured.
    pairs: Vec<NodePair>,
    /// The slave nodes that a tie binds.
    held: BTreeMap<u32, Hold>,
    joint: joints::OnMesh,
}

impl Interface {
    fn new(a: usize, b: usize, tied: bool, overlaps: Vec<joints::Overlap>) -> Interface {
        let facets = |of: &dyn Fn(&joints::Overlap) -> usize| {
            let used: BTreeSet<usize> = overlaps.iter().map(of).collect();
            used.into_iter().collect::<Vec<_>>()
        };
        Interface {
            a,
            b,
            place: 0,
            tied,
            master: facets(&|o| o.a),
            slave: facets(&|o| o.b),
            overlaps,
            pairs: Vec::new(),
            held: BTreeMap::new(),
            joint: joints::OnMesh::default(),
        }
    }
}

struct PlacedFastener {
    /// Tie (printed screw) or coupling surfaces (bolt): (slave/head facets, master/thread facets).
    zone_a: Vec<usize>,
    zone_b: Vec<usize>,
    /// Printed screw: elements of the free shank (global) and its length, mm.
    shank: Vec<usize>,
    shank_length: f64,
    /// Thermal pre-strain of the shank (`ΔT`), when preloaded.
    delta_t: Option<f64>,
    note: Option<String>,
}

fn axial(f: &Fastener, p: Vec3) -> (f64, f64, Vec3) {
    let d = sub(p, f.origin);
    let s = dot(d, f.axis);
    let r = sub(d, scale(f.axis, s));
    (s, norm(r), r)
}

/// Quadratic 6-node triangle shape functions at barycentric `l` (corners, then the
/// mid-edge nodes on (0,1), (1,2), (2,0)).
fn tri6_weights(l: [f64; 3]) -> [f64; 6] {
    [
        l[0] * (2.0 * l[0] - 1.0),
        l[1] * (2.0 * l[1] - 1.0),
        l[2] * (2.0 * l[2] - 1.0),
        4.0 * l[0] * l[1],
        4.0 * l[1] * l[2],
        4.0 * l[2] * l[0],
    ]
}

fn facet_tri(nodes: &[Vec3], f: &BoundaryFacet) -> [Vec3; 3] {
    [
        nodes[f.nodes[0] as usize],
        nodes[f.nodes[1] as usize],
        nodes[f.nodes[2] as usize],
    ]
}

fn bbox_of(points: impl Iterator<Item = Vec3>) -> Option<(Vec3, Vec3)> {
    let mut out: Option<(Vec3, Vec3)> = None;
    for p in points {
        out = Some(match out {
            None => (p, p),
            Some((lo, hi)) => (
                [lo[0].min(p[0]), lo[1].min(p[1]), lo[2].min(p[2])],
                [hi[0].max(p[0]), hi[1].max(p[1]), hi[2].max(p[2])],
            ),
        });
    }
    out
}

fn root(parent: &mut [usize], mut x: usize) -> usize {
    while parent[x] != x {
        parent[x] = parent[parent[x]];
        x = parent[x];
    }
    x
}

struct Model {
    bodies: Vec<BodyMesh>,
    mesh: TetMesh,
    facets: Vec<BoundaryFacet>,
    facet_body: Vec<usize>,
    interfaces: Vec<Interface>,
    fasteners: Vec<PlacedFastener>,
}

/// The members of an assembly are small against its mesh size, and a contact takes dozens of solves:
/// only a refined member that would be nearly the base one again is made finer
/// ([`MeshOptions::finer_from`]).
const MEMBER_FINER_FROM: f64 = 0.85;

pub(crate) fn solve_assembly_level(
    tools: &Toolchain,
    problem: &AssemblyProblem<'_>,
    places: &[joints::Place],
    settings: &Settings,
    level: &Level,
    finer: &[LocalSize],
    classifier: &mut dyn FacetClassifier,
) -> Result<AssemblySolution, FemError> {
    let h = level.h;
    let limits = &settings.limits;
    let exclusion_distance = settings.exclusion.distance(settings.mesh_size);
    check_problem(problem)?;
    crate::case::precheck(problem.case)?;
    let mut axes = Vec::with_capacity(problem.bodies.len());
    for b in &problem.bodies {
        axes.push(check_material(b.material, b.print)?);
    }

    let t0 = Instant::now();
    let mut bodies: Vec<BodyMesh> = Vec::with_capacity(problem.bodies.len());
    let (mut node_off, mut elem_off) = (0usize, 0usize);
    for (i, b) in problem.bodies.iter().enumerate() {
        let left = limits.element_cap.saturating_sub(elem_off as u64).max(1);
        let opts = MeshOptions {
            size: h,
            refinement: level.refinement,
            finer_from: MEMBER_FINER_FROM,
            local: level.local.clone(),
            curvature: level.curvature,
            element_cap: left,
            timeout: limits.timeout,
        };
        let dir = level.work_dir.join(format!("body-{i}"));
        std::fs::create_dir_all(&dir)
            .map_err(|e| FemError::io(format!("create {}", dir.display()), e))?;
        let mesh = mesh_geometry(tools, b.geometry, &opts, &dir).map_err(|e| match e {
            FemError::ElementCapExceeded {
                count, estimated, ..
            } => FemError::ElementCapExceeded {
                count: count + elem_off as u64,
                cap: limits.element_cap,
                estimated,
            },
            other => other,
        })?;
        let n = mesh.nodes.len();
        let m = mesh.elements.len();
        bodies.push(BodyMesh {
            mesh,
            node_off,
            elem_off,
            levels: Vec::new(),
            build_axis: axes[i],
        });
        node_off += n;
        elem_off += m;
    }
    let t_mesh = t0.elapsed();

    let t1 = Instant::now();
    // The combined mesh and its boundary facets (global node / element numbers).
    let mut mesh = TetMesh {
        nodes: Vec::with_capacity(node_off),
        elements: Vec::with_capacity(elem_off),
    };
    let mut facets: Vec<BoundaryFacet> = Vec::new();
    let mut facet_body: Vec<usize> = Vec::new();
    for (i, bm) in bodies.iter_mut().enumerate() {
        let off = bm.node_off as u32;
        mesh.nodes.extend_from_slice(&bm.mesh.nodes);
        mesh.elements
            .extend(bm.mesh.elements.iter().map(|el| el.map(|n| n + off)));
        let local_facets = bm.mesh.boundary_facets();
        let tri = |f: &BoundaryFacet| facet_tri(&bm.mesh.nodes, f);
        let boundary = crate::geom::TriangleIndex::new(local_facets.iter().map(tri));
        bm.levels = shell_levels(&bm.mesh, &boundary, problem.bodies[i].print.shell_depth());
        for f in local_facets {
            facets.push(BoundaryFacet {
                element: f.element + bm.elem_off as u32,
                nodes: f.nodes.map(|n| n + off),
                ..f
            });
            facet_body.push(i);
        }
    }
    let resolved = resolve_with(problem.case, &mesh, &facets, classifier, false)?;

    let mut model = Model {
        bodies,
        mesh,
        facets,
        facet_body,
        interfaces: Vec::new(),
        fasteners: Vec::new(),
    };
    let in_zone = place_fasteners(problem, &mut model, h)?;
    find_interfaces(problem, &mut model, &in_zone)?;
    joints::measure(problem, &mut model, places, h, &level.local)?;
    measure_shanks(problem, &mut model, h)?;
    check_held(problem, &model, &resolved.fixed)?;
    let region_areas: Vec<RegionAreas> = problem
        .case
        .fixtures
        .iter()
        .map(|f| (RegionKind::Fixture, &f.name))
        .chain(
            problem
                .case
                .forces
                .iter()
                .map(|f| (RegionKind::Force, &f.name)),
        )
        .zip(&resolved.selections)
        .map(|((kind, name), sel)| {
            let mut per_body = vec![0.0; model.bodies.len()];
            for &k in sel {
                per_body[model.facet_body[k]] += model.facets[k].area;
            }
            RegionAreas {
                kind,
                name: name.clone(),
                per_body,
            }
        })
        .collect();

    let preloaded = problem
        .fasteners
        .iter()
        .zip(&model.fasteners)
        .any(|(f, p)| {
            p.delta_t.is_some()
                || (matches!(f.kind, FastenerKind::Bolt { .. }) && bolt_preload(problem, f) > 0.0)
        });
    if matches!(problem.interface, InterfaceModel::Tied) {
        for (f, p) in problem.fasteners.iter().zip(&mut model.fasteners) {
            if f.preload > 0.0 && p.note.is_none() {
                p.note = Some("tied interfaces: no preload (it changes nothing tied)".into());
            }
        }
    }
    let steps = if preloaded { 2 } else { 1 };
    let t_setup = t1.elapsed();
    let t2 = Instant::now();
    let results = crate::native::bounded(limits.timeout, || {
        equilibrium::solve(problem, &model, &resolved, h, steps)
    })?;
    let t_solve = t2.elapsed();

    let t3 = Instant::now();
    let last = &results[steps - 1];
    let first = (steps == 2).then(|| &results[0]);
    let load_disp: Vec<Vec3> = match first {
        Some(f) => last
            .displacement
            .iter()
            .zip(&f.displacement)
            .map(|(a, b)| sub(*a, *b))
            .collect(),
        None => last.displacement.clone(),
    };

    let n_bodies = model.bodies.len();
    let mut fixture_groups: Vec<Vec<Vec<usize>>> = vec![Vec::new(); n_bodies];
    let mut joint_groups: Vec<Vec<Vec<usize>>> = vec![Vec::new(); n_bodies];
    let add_group = |groups: &mut Vec<Vec<Vec<usize>>>, facets: &[usize]| {
        let mut per: BTreeMap<usize, Vec<usize>> = BTreeMap::new();
        for &f in facets {
            per.entry(model.facet_body[f]).or_default().push(f);
        }
        for (b, mut fs) in per {
            fs.sort_unstable();
            fs.dedup();
            groups[b].push(fs);
        }
    };
    add_group(&mut fixture_groups, &resolved.fixture_facets);
    let mut joined: BTreeMap<(usize, usize), Vec<usize>> = BTreeMap::new();
    for i in &model.interfaces {
        let facets = joined.entry((i.a, i.b)).or_default();
        facets.extend(i.master.iter().chain(&i.slave));
    }
    for facets in joined.values() {
        add_group(&mut joint_groups, facets);
    }
    for p in &model.fasteners {
        add_group(&mut joint_groups, &p.zone_a);
        add_group(&mut joint_groups, &p.zone_b);
    }
    let mut body_solutions = Vec::with_capacity(n_bodies);
    for (b, bm) in model.bodies.iter().enumerate() {
        let n0 = bm.node_off;
        let n1 = n0 + bm.mesh.nodes.len();
        let e0 = bm.elem_off;
        let e1 = e0 + bm.mesh.elements.len();
        let seg = |[a, c]: [u32; 2]| [model.mesh.nodes[a as usize], model.mesh.nodes[c as usize]];
        let rims = |groups: &[Vec<usize>]| -> Vec<[Vec3; 2]> {
            groups
                .iter()
                .flat_map(|g| fixture_rim_edges(&model.facets, g))
                .map(seg)
                .collect()
        };
        let own = (0..model.facets.len()).filter(|&f| model.facet_body[f] == b);
        let corners: Vec<[Vec3; 2]> = reentrant_edges(&model.mesh.nodes, &model.facets, own)
            .into_iter()
            .map(seg)
            .collect();
        let edges = classify_edge_zone(
            &bm.mesh.nodes,
            &[
                (SingularEdge::FixtureRim, rims(&fixture_groups[b])),
                (SingularEdge::JointRim, rims(&joint_groups[b])),
                (SingularEdge::ReentrantCorner, corners),
            ],
            exclusion_distance,
            crate::solve::corner_zone_depth(problem.bodies[b].print),
            finer,
        );
        let body = &problem.bodies[b];
        let sol = post_process(
            PostInput {
                mesh: bm.mesh.clone(),
                levels: bm.levels.clone(),
                ip_stress: last.ip_stress[e0..e1].to_vec(),
                displacement: load_disp[n0..n1].to_vec(),
                edges,
                exclusion_distance,
                h,
                fixtures: Vec::new(),
                forces: Vec::new(),
            },
            body.material,
            body.print,
            bm.build_axis,
            t3,
            (t_mesh, t_setup, t_solve),
        )?;
        body_solutions.push(sol);
    }

    let interfaces = model
        .interfaces
        .iter()
        .map(|i| interface_report(problem, &model, i, &results, steps))
        .collect();
    let fasteners: Vec<FastenerReport> = problem
        .fasteners
        .iter()
        .zip(&model.fasteners)
        .enumerate()
        .map(|(k, (f, p))| fastener_report(&model, f, p, k, &results, steps))
        .collect();
    if matches!(problem.interface, InterfaceModel::Contact { .. }) {
        for (f, r) in problem.fasteners.iter().zip(&fasteners) {
            if f.preload > 0.0 && (r.preload.is_none() || r.force.is_none()) {
                return Err(FemError::PreloadNotApplied {
                    name: f.name.clone(),
                    detail: format!(
                        "its {} was not measured{}; give the load case a smaller mesh size",
                        if r.preload.is_none() {
                            "force after preloading"
                        } else {
                            "force under the load"
                        },
                        r.note.as_ref().map_or(String::new(), |n| format!(" ({n})"))
                    ),
                    mesh_size: h,
                });
            }
        }
    }
    let t_post = t3.elapsed();
    let timings = Timings {
        mesh: t_mesh,
        setup: t_setup,
        solve: t_solve,
        post: t_post,
    };
    for s in &mut body_solutions {
        s.timings = timings;
    }
    Ok(AssemblySolution {
        mesh_size: h,
        nodes: model.mesh.nodes.len(),
        elements: model.mesh.elements.len(),
        bodies: body_solutions,
        interfaces,
        fasteners,
        fixtures: resolved.fixtures,
        forces: resolved.forces,
        region_areas,
        timings,
    })
}

fn check_problem(p: &AssemblyProblem<'_>) -> Result<(), FemError> {
    let n = p.bodies.len();
    if n < 2 {
        return Err(FemError::invalid(format!(
            "an assembly analysis needs at least two bodies, got {n}"
        )));
    }
    if !(p.contact_distance.is_finite() && p.contact_distance > 0.0) {
        return Err(FemError::invalid(format!(
            "the contact distance must be > 0 mm, got {}",
            p.contact_distance
        )));
    }
    if let InterfaceModel::Contact { friction } = p.interface {
        if !(friction.is_finite() && friction >= 0.0) {
            return Err(FemError::invalid(format!(
                "the friction coefficient must be >= 0, got {friction}"
            )));
        }
    }
    for &(a, b) in &p.bonded {
        if a >= n || b >= n || a == b {
            return Err(FemError::invalid(format!(
                "bonded pair ({a}, {b}) is not two bodies"
            )));
        }
    }
    for f in &p.fasteners {
        let (x, y) = f.kind.bodies();
        if x >= n || y >= n || x == y {
            return Err(FemError::invalid(format!(
                "fastener `{}` does not join two bodies",
                f.name
            )));
        }
        let unit = (norm(f.axis) - 1.0).abs() <= 1e-6;
        let finite = f.origin.iter().chain(&f.axis).all(|v| v.is_finite());
        let pos = |v: f64| v.is_finite() && v > 0.0;
        if !(unit
            && finite
            && pos(f.engaged)
            && pos(f.radius)
            && pos(f.tie_tolerance)
            && f.preload.is_finite()
            && f.preload >= 0.0)
        {
            return Err(FemError::invalid(format!(
                "fastener `{}` has a malformed axis / thread zone / preload",
                f.name
            )));
        }
        if let FastenerKind::Bolt {
            stiffness,
            head_radius,
            hole_radius,
            head_offset,
            ..
        } = f.kind
        {
            if !(pos(stiffness)
                && pos(head_radius)
                && hole_radius.is_finite()
                && hole_radius >= 0.0
                && hole_radius < head_radius
                && pos(head_offset))
            {
                return Err(FemError::invalid(format!(
                    "bolt `{}` has a malformed stiffness / head ring",
                    f.name
                )));
            }
        }
    }
    Ok(())
}

/// Resolve every fastener's surfaces; returns per facet whether it lies in a fastener's thread
/// zone.
fn place_fasteners(
    problem: &AssemblyProblem<'_>,
    model: &mut Model,
    h: f64,
) -> Result<Vec<bool>, FemError> {
    let mut in_zone = vec![false; model.facets.len()];
    for f in &problem.fasteners {
        let tol = f.tie_tolerance;
        let mut zone_a = Vec::new();
        let mut zone_b = Vec::new();
        match f.kind {
            FastenerKind::PrintedScrew { screw, receiver } => {
                for (k, fc) in model.facets.iter().enumerate() {
                    let body = model.facet_body[k];
                    if body != screw && body != receiver {
                        continue;
                    }
                    let (s, r, _) = axial(f, fc.centroid);
                    if s >= -tol && s <= f.engaged + tol && r <= f.radius + tol {
                        if body == screw {
                            zone_a.push(k);
                        } else {
                            zone_b.push(k);
                        }
                        in_zone[k] = true;
                    }
                }
                for (zone, body, face) in [(&zone_a, screw, "screw"), (&zone_b, receiver, "hole")] {
                    if zone.is_empty() {
                        let lacking = joints::Lacking {
                            fastener: f,
                            body,
                            along: [-tol, f.engaged + tol],
                            radius: [0.0, f.radius + tol],
                            face: &format!("the {face} surface in the thread zone"),
                        };
                        let detail = format!(
                            "its thread zone holds no {face} surface (the screw does not sit in \
                             its hole where the connector says)"
                        );
                        return Err(lacking.error(problem, h, |_, _| true, detail));
                    }
                }
            }
            FastenerKind::Bolt {
                head,
                base,
                head_radius,
                hole_radius,
                head_offset,
                ..
            } => {
                let band = (0.25 * h).max(0.3);
                for (k, fc) in model.facets.iter().enumerate() {
                    let body = model.facet_body[k];
                    let (s, r, rv) = axial(f, fc.centroid);
                    if body == head
                        && (s + head_offset).abs() <= band
                        && r >= hole_radius - 0.1
                        && r <= head_radius + 0.1
                        && dot(fc.normal, f.axis) <= -0.9
                    {
                        zone_a.push(k);
                    }
                    let toward_axis = r > 1e-9 && dot(fc.normal, scale(rv, 1.0 / r)) <= -0.5;
                    if body == base
                        && s >= -0.1
                        && s <= f.engaged + 0.1
                        && r <= f.radius
                        && toward_axis
                    {
                        zone_b.push(k);
                        in_zone[k] = true;
                    }
                }
                let unit = |r: Vec3| scale(r, 1.0 / norm(r).max(1e-9));
                if zone_a.is_empty() {
                    let lacking = joints::Lacking {
                        fastener: f,
                        body: head,
                        along: [-head_offset - 0.3, -head_offset + 0.3],
                        radius: [hole_radius, head_radius],
                        face: "the face under the head",
                    };
                    let detail = "no head-bearing (the clamped part's face under the head) \
                                  surface found";
                    let faces = |n: Vec3, _: Vec3| dot(n, f.axis) <= -0.9;
                    return Err(lacking.error(problem, h, faces, detail.into()));
                }
                if zone_b.is_empty() {
                    let lacking = joints::Lacking {
                        fastener: f,
                        body: base,
                        along: [-0.1, f.engaged + 0.1],
                        radius: [0.0, f.radius],
                        face: "the thread engagement",
                    };
                    let detail = "no thread engagement (the base part's hole wall) surface found";
                    let faces = |n: Vec3, r: Vec3| dot(n, unit(r)) <= -0.5;
                    return Err(lacking.error(problem, h, faces, detail.into()));
                }
            }
        }
        model.fasteners.push(PlacedFastener {
            zone_a,
            zone_b,
            shank: Vec::new(),
            shank_length: 0.0,
            delta_t: None,
            note: None,
        });
    }
    Ok(in_zone)
}

/// The faces of two bodies that look at each other on the mesh: one interface for each pair of
/// bodies, whatever the geometry has there.
fn find_interfaces(
    problem: &AssemblyProblem<'_>,
    model: &mut Model,
    in_zone: &[bool],
) -> Result<(), FemError> {
    let d = problem.contact_distance;
    let nb = model.bodies.len();
    let nodes = &model.mesh.nodes;
    let per_body: Vec<Vec<usize>> = (0..nb)
        .map(|b| {
            (0..model.facets.len())
                .filter(|&k| model.facet_body[k] == b && !in_zone[k])
                .collect()
        })
        .collect();
    let boxes: Vec<Option<(Vec3, Vec3)>> = per_body
        .iter()
        .map(|ks| bbox_of(ks.iter().flat_map(|&k| facet_tri(nodes, &model.facets[k]))))
        .collect();
    let of = |body: usize| {
        let triangle = |&k: &usize| (k, facet_tri(nodes, &model.facets[k]));
        per_body[body].iter().map(triangle)
    };
    for a in 0..nb {
        for b in a + 1..nb {
            let (Some(ba), Some(bb)) = (boxes[a], boxes[b]) else {
                continue;
            };
            let reach = joints::reach(d);
            if (0..3).any(|k| ba.0[k] - reach > bb.1[k] || bb.0[k] - reach > ba.1[k]) {
                continue;
            }
            let (ka, ta) = joints::near(of(a), bb, reach);
            let (kb, tb) = joints::near(of(b), ba, reach);
            let mut overlaps = joints::overlaps(&ta, &tb, d);
            if overlaps.is_empty() {
                continue;
            }
            for o in &mut overlaps {
                (o.a, o.b) = (ka[o.a], kb[o.b]);
            }
            let tied = matches!(problem.interface, InterfaceModel::Tied)
                || problem
                    .bonded
                    .iter()
                    .any(|&(x, y)| (x, y) == (a, b) || (y, x) == (a, b));
            let mut i = Interface::new(a, b, tied, overlaps);
            i.pairs = joints::node_pairs(model, [&i.slave, &i.master], d);
            if tied {
                i.held = equilibrium::tied(model, &i.slave, &i.master, 2.0 * d)?;
            }
            model.interfaces.push(i);
        }
    }
    Ok(())
}

/// For each printed screw: its free shank (between the head's bearing face and the hole
/// entry) — where the preload strain goes and where the axial force is measured.
fn measure_shanks(
    problem: &AssemblyProblem<'_>,
    model: &mut Model,
    h: f64,
) -> Result<(), FemError> {
    let contact = matches!(problem.interface, InterfaceModel::Contact { .. });
    for (k, f) in problem.fasteners.iter().enumerate() {
        let FastenerKind::PrintedScrew { screw, .. } = f.kind else {
            continue;
        };
        let mut touches = false;
        let mut head_s: Option<f64> = None;
        for i in &model.interfaces {
            for &fk in i.master.iter().chain(&i.slave) {
                if model.facet_body[fk] != screw {
                    continue;
                }
                let fc = &model.facets[fk];
                let (s, _, _) = axial(f, fc.centroid);
                if s > f.tie_tolerance {
                    continue;
                }
                touches = true;
                if dot(fc.normal, f.axis) >= 0.9 && s < -f.tie_tolerance {
                    head_s = Some(head_s.map_or(s, |m: f64| m.max(s)));
                }
            }
        }
        if !touches {
            return Err(FemError::Fastener {
                name: f.name.clone(),
                detail: "the screw touches no other member: no face of it at or before the \
                         hole entry (its head, shoulder or shank outside the thread zone) lies \
                         within the contact distance of a member, so it clamps nothing — seat \
                         the head on the clamped member"
                    .to_string(),
            });
        }
        let place = &mut model.fasteners[k];
        let Some(s_head) = head_s else {
            let why = "no flat head-bearing face found ahead of the hole entry (the screw \
                       touches a member there, but no face of it facing along its axis bears \
                       on one before the thread: a conical / countersunk head, a shoulder \
                       seated at the hole entry, a headless stud), so there is no free shank \
                       to pre-strain";
            if contact && f.preload > 0.0 {
                return Err(FemError::PreloadNotApplied {
                    name: f.name.clone(),
                    detail: format!(
                        "{why} (no preload) and its force is not measured; a flat head \
                         seated on the clamped member ahead of the hole entry can be \
                         preloaded, or analyse the case with `tied()` (no preload by design)"
                    ),
                    mesh_size: h,
                });
            }
            place.note = Some(format!("{why}: no preload, no force measured"));
            continue;
        };
        let margin = 0.1 * s_head.abs();
        let (lo, hi) = (s_head + margin, -margin);
        let length = hi - lo;
        let bm = &model.bodies[screw];
        let shank: Vec<usize> = (0..bm.mesh.elements.len())
            .filter(|&e| {
                let (s, r, _) = axial(f, bm.mesh.centroid(e));
                s >= lo && s <= hi && r <= f.radius + f.tie_tolerance
            })
            .map(|e| e + bm.elem_off)
            .collect();
        if length < 0.5 * h || shank.is_empty() {
            let why = format!(
                "the free shank ({:.3} mm between the head and the hole) is shorter than \
                 half an element",
                length.max(0.0)
            );
            if contact && f.preload > 0.0 {
                return Err(FemError::PreloadNotApplied {
                    name: f.name.clone(),
                    detail: format!(
                        "{why}, so it cannot be pre-strained (no preload) and its force is \
                         not measured; give the load case a mesh size of at most {:.3} mm \
                         (twice the free shank)",
                        2.0 * length.max(0.0)
                    ),
                    mesh_size: h,
                });
            }
            place.note = Some(format!("{why}: no force measured"));
            continue;
        }
        let volume: f64 = shank
            .iter()
            .map(|&e| model.mesh.corner_volume(e).abs())
            .sum();
        let area = volume / length;
        place.shank = shank;
        place.shank_length = length;
        if contact && f.preload > 0.0 && area > 0.0 {
            // F ≈ k_s k_c / (k_s + k_c) · α ΔT L with the clamped plastic about as stiff as
            // the plastic screw (k_c ≈ k_s, measured on the split-block fixture: 0.71 of
            // the target with k_c = 3 k_s): α ΔT = −2 F / (E A).
            let e = problem.bodies[screw].material.youngs_modulus;
            let strain = 2.0 * f.preload / (e * area);
            place.delta_t = Some(-strain / PRELOAD_ALPHA);
        } else if contact && f.preload > 0.0 {
            return Err(FemError::PreloadNotApplied {
                name: f.name.clone(),
                detail: "its free shank has no volume on this mesh, so it cannot be \
                         pre-strained (no preload); give the load case a smaller mesh size"
                    .to_string(),
                mesh_size: h,
            });
        }
    }
    Ok(())
}

fn check_held(
    problem: &AssemblyProblem<'_>,
    model: &Model,
    fixed: &[bool],
) -> Result<(), FemError> {
    let nb = model.bodies.len();
    let mut parent: Vec<usize> = (0..nb).collect();
    let join = |x: usize, y: usize, parent: &mut Vec<usize>| {
        let (rx, ry) = (root(parent, x), root(parent, y));
        if rx != ry {
            parent[rx.max(ry)] = rx.min(ry);
        }
    };
    for i in &model.interfaces {
        join(i.a, i.b, &mut parent);
    }
    for f in &problem.fasteners {
        let (x, y) = f.kind.bodies();
        join(x, y, &mut parent);
    }
    let mut held = vec![false; nb];
    for (b, bm) in model.bodies.iter().enumerate() {
        let n0 = bm.node_off;
        if fixed[n0..n0 + bm.mesh.nodes.len()].iter().any(|&x| x) {
            let r = root(&mut parent, b);
            held[r] = true;
        }
    }
    for (b, bm) in model.bodies.iter().enumerate() {
        let r = root(&mut parent, b);
        if !held[r] {
            return Err(FemError::Unconstrained {
                component: b,
                elements: bm.mesh.elements.len(),
                location: bm.mesh.nodes.first().copied().unwrap_or([0.0; 3]),
            });
        }
    }
    Ok(())
}

fn interface_report(
    problem: &AssemblyProblem<'_>,
    model: &Model,
    i: &Interface,
    results: &[StepResults],
    steps: usize,
) -> InterfaceReport {
    let last = &results[steps - 1].displacement;
    let first = (steps == 2).then(|| &results[0].displacement);
    let closed = closed_gap(problem.contact_distance) + joints::ROUNDING;
    let at = |u: &[Vec3], (nodes, weights): &Hold| {
        let terms = nodes.iter().zip(weights);
        terms.fold([0.0; 3], |sum, (n, &w)| add(sum, scale(u[*n as usize], w)))
    };
    let rel = |u: &[Vec3], p: &NodePair| sub(at(u, &p.slave), at(u, &p.master));
    let mut max_gap = Extremum {
        value: 0.0,
        location: [0.0; 3],
        zone: None,
    };
    let mut max_slip: f64 = 0.0;
    for p in &i.pairs {
        let d = rel(last, p);
        // The gap grows when the slave moves along the master's outward normal.
        let opening = dot(d, p.normal);
        if p.g0 <= closed && opening > max_gap.value {
            max_gap = Extremum {
                value: opening,
                location: p.location,
                zone: None,
            };
        }
        let d_load = match first {
            Some(u1) => sub(d, rel(u1, p)),
            None => d,
        };
        let tangential = sub(d_load, scale(p.normal, dot(d_load, p.normal)));
        max_slip = max_slip.max(norm(tangential));
    }
    let slave_faces: Vec<(u32, u8)> = i
        .slave
        .iter()
        .filter_map(|&k| {
            let f = &model.facets[k];
            Some((f.element + 1, model.mesh.facet_face_number(f)?))
        })
        .collect();
    let mut sorted = slave_faces.clone();
    sorted.sort_unstable();
    let max_pressure = if i.tied {
        0.0
    } else {
        results[steps - 1]
            .contact
            .iter()
            .filter(|(e, f, _)| sorted.binary_search(&(*e, *f)).is_ok())
            .map(|&(_, _, p)| p)
            .fold(0.0, f64::max)
    };
    let closed_points = i.pairs.iter().filter(|p| p.g0 <= closed).count();
    InterfaceReport {
        a: i.a,
        b: i.b,
        place: i.place,
        tied: i.tied,
        area: i.joint.area,
        exact_area: i.joint.exact_area,
        closed_area: i.joint.closed_area,
        gap_missed: i.joint.gap_missed,
        closed_points,
        max_gap,
        max_slip,
        max_pressure,
    }
}

/// A bolt's undeformed head and thread reference positions.
fn bolt_points(f: &Fastener) -> Option<(Vec3, Vec3)> {
    let FastenerKind::Bolt { head_offset, .. } = f.kind else {
        return None;
    };
    Some((
        add(f.origin, scale(f.axis, -head_offset)),
        add(f.origin, scale(f.axis, 0.5 * f.engaged)),
    ))
}

/// The preload force pair a bolt gets: its preload under contact, none when tied.
fn bolt_preload(problem: &AssemblyProblem<'_>, f: &Fastener) -> f64 {
    match problem.interface {
        InterfaceModel::Contact { .. } => f.preload,
        InterfaceModel::Tied => 0.0,
    }
}

fn fastener_report(
    model: &Model,
    f: &Fastener,
    p: &PlacedFastener,
    k: usize,
    results: &[StepResults],
    steps: usize,
) -> FastenerReport {
    let force = |r: &StepResults| fastener_force(model, f, p, k, r);
    FastenerReport {
        name: f.name.clone(),
        preload_target: f.preload,
        preload: if steps == 2 { force(&results[0]) } else { None },
        force: force(&results[steps - 1]),
        note: p.note.clone(),
    }
}

/// The axial force of fastener `k` in result `r` (tension positive), N.
fn fastener_force(
    model: &Model,
    f: &Fastener,
    p: &PlacedFastener,
    k: usize,
    r: &StepResults,
) -> Option<f64> {
    match f.kind {
        FastenerKind::PrintedScrew { .. } => {
            if p.shank.is_empty() || p.shank_length <= 0.0 {
                return None;
            }
            let mut sum = 0.0;
            for &e in &p.shank {
                let ips = r.ip_stress.get(e)?;
                let mean: f64 = ips
                    .iter()
                    .map(|s| dot(crate::solve::traction(s, f.axis), f.axis))
                    .sum::<f64>()
                    / 4.0;
                sum += mean * model.mesh.corner_volume(e).abs();
            }
            Some(sum / p.shank_length)
        }
        FastenerKind::Bolt { .. } => r.bolt_force.get(k).copied().flatten(),
    }
}

impl Engine {
    pub fn analyze_assembly_with(
        &self,
        problem: &AssemblyProblem<'_>,
        settings: &Settings,
        classifier: &mut dyn FacetClassifier,
    ) -> Result<AssemblyAnalysis, FemError> {
        crate::analysis::check_settings(settings)?;
        check_problem(problem)?;
        let key = self
            .cache
            .as_ref()
            .map(|_| crate::cache::assembly_cache_key(problem, settings, &self.tools));
        if let (Some(cache), Some(key)) = (&self.cache, &key) {
            if let Some(hit) = cache.load_assembly(key) {
                let has_field = hit.refined.bodies.iter().all(Solution::has_field);
                if !self.cache_fields || has_field {
                    return Ok(hit);
                }
            }
        }
        let before = datum_cudss::usage();
        let start = Instant::now();
        let places = joints::places(problem);
        joints::check_joined(problem, &places)?;
        let mut settings = settings.clone();
        let joints = joints::local_sizes(problem, &places, settings.mesh_size);
        settings.local_sizes.extend(joints);
        let scratch = self.scratch()?;
        let geometries: Vec<&Geometry> = problem.bodies.iter().map(|b| b.geometry).collect();
        let rounds = self.resolve_rounds(&geometries, &settings, scratch.path())?;
        let settings = rounds.resolved.as_ref().unwrap_or(&settings);
        let passed = passes(
            |finer| {
                let dir = scratch.path();
                self.two_assembly_levels(problem, &places, settings, finer, dir, classifier)
            },
            |levels| levels.found(settings).finer(),
        )?;
        let worst = passed.answer.found(settings).worst(&rounds, &passed);
        let out_of_time = passed.out_of_time(&rounds);
        let levels = passed.answer;
        let work = datum_cudss::usage().since(before);
        let mut analysis = AssemblyAnalysis {
            case: problem.case.name.clone(),
            bodies: problem.bodies.iter().map(|b| b.name.to_string()).collect(),
            convergence: match worst {
                Some((body, detail)) => AssemblyConvergence::TooCoarse { body, detail },
                None => levels.convergence,
            },
            deflects_more: levels.deflects_more,
            coarse: levels.coarse,
            refined: levels.refined,
            finer: passed.finer,
            gmsh_version: self.tools.gmsh.version.clone(),
            solver_version: self.tools.solver_version.clone(),
            solver_work: crate::tools::describe_work(work),
            elapsed: start.elapsed(),
            from_cache: false,
            cache_warning: None,
        };
        if work.fallbacks > 0 {
            analysis.solver_version.push_str(" (CPU fallback)");
        } else if let (Some(cache), Some(key), false) = (&self.cache, &key, out_of_time) {
            if let Err(e) = cache.store_assembly(key, &analysis.compact(self.cache_fields)) {
                analysis.cache_warning = Some(e.to_string());
            }
        }
        Ok(analysis)
    }

    /// Both levels and their verdict, with the mesh as fine as `finer` in its boxes, and finer where
    /// a joint needs it.
    fn two_assembly_levels(
        &self,
        problem: &AssemblyProblem<'_>,
        places: &[joints::Place],
        settings: &Settings,
        finer: &[LocalSize],
        dir: &std::path::Path,
        classifier: &mut dyn FacetClassifier,
    ) -> Result<Levels<AssemblySolution, AssemblyConvergence>, FemError> {
        let mut level = |settings: &Settings, name: &str, refinement: f64| {
            let level = solve_assembly_level(
                &self.tools,
                problem,
                places,
                settings,
                &settings.level(refinement, finer, dir.join(name)),
                finer,
                classifier,
            );
            level.map_err(|mut e| {
                if let FemError::JointUnderResolved { refine, .. } = &mut e {
                    refine.iter_mut().for_each(|l| l.size /= refinement);
                }
                e
            })
        };
        let mut joined = settings.clone();
        let mut again = 0;
        let (coarse, refined) = loop {
            let both = level(&joined, "h0", 1.0).and_then(|c| {
                level(&joined, "h1", settings.convergence.refinement).map(|r| (c, r))
            });
            match both {
                Err(FemError::JointUnderResolved { refine, .. })
                    if again < JOINT_REFINEMENTS && !refine.is_empty() =>
                {
                    again += 1;
                    joined.local_sizes.extend(refine);
                }
                other => break other?,
            }
        };
        let materials: Vec<&Material> = problem.bodies.iter().map(|b| b.material).collect();
        let convergence =
            assembly_convergence(&coarse, &refined, &settings.convergence, &materials);
        let bodies = || coarse.bodies.iter().zip(&refined.bodies);
        let places: Vec<(usize, TooCoarse)> = match &convergence {
            AssemblyConvergence::Converged(r) => {
                let weakest = r.bodies.get(r.governing);
                let reported = weakest.map_or(0.0, |b| 1.0 / b.safety_factor.value);
                let settled = weakest.is_some_and(|b| b.settled());
                let agreed = bodies().zip(&r.bodies).enumerate();
                let agreed = agreed.map(|(body, ((coarse, refined), told))| Agreed {
                    body,
                    coarse,
                    refined,
                    told,
                    reported,
                    settled,
                    settings: &joined,
                    finer,
                });
                let of = |a: Agreed<'_>| a.too_coarse().into_iter().map(move |t| (a.body, t));
                agreed.flat_map(of).collect()
            }
            _ => Vec::new(),
        };
        let stiff_infill = match &convergence {
            AssemblyConvergence::Converged(_) => {
                let infill = |(_, t): &(usize, TooCoarse)| t.cause == CoarseCause::InfillBehindWall;
                places.iter().any(infill)
            }
            _ => {
                let bodies = refined.bodies.iter().zip(&problem.bodies);
                let [work, more] = bodies
                    .map(|(s, b)| work_and_more(s, b.material, b.print))
                    .fold([0.0; 2], |a, b| [a[0] + b[0], a[1] + b[1]]);
                more > settings.convergence.deflection_tolerance * work
            }
        };
        Ok(Levels {
            deflects_more: stiff_infill,
            places,
            coarse,
            refined,
            convergence,
        })
    }
}

impl Levels<AssemblySolution, AssemblyConvergence> {
    fn found<'a>(&'a self, settings: &'a Settings) -> Found<'a> {
        Found {
            places: &self.places,
            refined: self.refined.bodies.iter().map(|b| &b.field.mesh).collect(),
            settings,
        }
    }
}

#[cfg(test)]
pub(crate) mod tests {
    use super::*;
    use crate::analysis::tests::{material, sol};
    use crate::analysis::ConvergencePolicy;

    /// The interface of two faces `play` mm apart in the design that the load opens by
    /// 0.02 mm, as the solver reports it.
    fn joint(play: f64, contact_distance: f64, tied: bool) -> InterfaceReport {
        let case = LoadCase::default();
        let problem = AssemblyProblem {
            bodies: Vec::new(),
            case: &case,
            interface: InterfaceModel::Contact { friction: 0.3 },
            bonded: Vec::new(),
            joined: Vec::new(),
            fasteners: Vec::new(),
            contact_distance,
        };
        let model = Model {
            bodies: Vec::new(),
            mesh: TetMesh::default(),
            facets: Vec::new(),
            facet_body: Vec::new(),
            interfaces: Vec::new(),
            fasteners: Vec::new(),
        };
        let node = |n: u32| ([n; 6], [1.0, 0.0, 0.0, 0.0, 0.0, 0.0]);
        let mut interface = Interface::new(0, 1, tied, Vec::new());
        interface.pairs.push(NodePair {
            slave: node(1),
            master: node(0),
            normal: [0.0, 0.0, 1.0],
            g0: play,
            location: [0.0; 3],
        });
        let opened = StepResults {
            displacement: vec![[0.0; 3], [0.0, 0.0, 0.02]],
            ip_stress: Vec::new(),
            contact: Vec::new(),
            bolt_force: Vec::new(),
        };
        interface_report(&problem, &model, &interface, &[opened], 1)
    }

    pub(super) fn level(
        bodies: Vec<Solution>,
        interfaces: Vec<InterfaceReport>,
    ) -> AssemblySolution {
        AssemblySolution {
            mesh_size: 1.0,
            nodes: 0,
            elements: 0,
            timings: bodies[0].timings,
            bodies,
            interfaces,
            fasteners: Vec::new(),
            fixtures: Vec::new(),
            forces: Vec::new(),
            region_areas: Vec::new(),
        }
    }

    pub(super) fn judge(
        coarse: &AssemblySolution,
        refined: &AssemblySolution,
    ) -> AssemblyConvergence {
        let m = material();
        let materials = vec![&m; coarse.bodies.len()];
        assembly_convergence(coarse, refined, &ConvergencePolicy::default(), &materials)
    }

    #[test]
    fn the_quantity_that_grows_is_the_same_in_every_order_of_the_bodies() {
        // One body's stress grows, another's deflection, a third's stress more than the first's.
        let base = || sol(10.0, 1.0, 1.0, 0.0);
        let grown = [
            sol(12.0, 1.0, 1.0, 1.0),
            sol(10.0, 1.0, 1.2, 2.0),
            sol(14.0, 1.0, 1.0, 3.0),
        ];
        for order in [[0, 1, 2], [1, 2, 0], [2, 0, 1], [1, 0, 2]] {
            let refined = order.map(|i: usize| grown[i].clone()).to_vec();
            let said = judge(&level(vec![base(); 3], vec![]), &level(refined, vec![]));
            let AssemblyConvergence::NonConverged { body, detail } = said else {
                panic!("{said:?}");
            };
            assert_eq!(detail.quantity, Quantity::MaxVonMises, "{order:?}");
            assert_eq!(body.map(|b| order[b]), Some(2), "{order:?}");
        }
        // Of two deflections that grow, the largest: 1 to 1.2 mm, not 0.1 to 0.2 mm.
        let small = |defl: f64| sol(10.0, 1.0, defl, 0.0);
        for order in [[0, 1], [1, 0]] {
            let bodies = |of: [Solution; 2]| order.map(|i: usize| of[i].clone()).to_vec();
            let coarse = level(bodies([small(1.0), small(0.1)]), vec![]);
            let refined = level(bodies([small(1.2), small(0.2)]), vec![]);
            let AssemblyConvergence::NonConverged { body, .. } = judge(&coarse, &refined) else {
                panic!("a deflection that grows by a fifth has not settled");
            };
            assert_eq!(body.map(|b| order[b]), Some(0), "{order:?}");
        }
    }

    #[test]
    fn a_joint_gap_is_reported_only_when_each_level_has_touching_faces() {
        let gap = |coarse: Vec<InterfaceReport>, refined: Vec<InterfaceReport>| {
            let bodies = || vec![sol(10.0, 1.0, 1.0, 0.0); 2];
            match judge(&level(bodies(), coarse), &level(bodies(), refined)) {
                AssemblyConvergence::Converged(rep) => rep.joint_gap.map(|g| g.value),
                other => panic!("expected converged: {other:?}"),
            }
        };
        let touching = || joint(0.08, 0.3, false);
        assert_eq!(gap(vec![touching()], vec![touching()]), Some(0.02));
        for (what, coarse, refined) in [
            ("tied", joint(0.0, 0.3, true), joint(0.0, 0.3, true)),
            (
                "0.12 mm apart in the design",
                joint(0.12, 0.3, false),
                joint(0.12, 0.3, false),
            ),
            // LANGUAGE.md: a play of at most 0.1 mm, or a third of the contact distance
            // when less.
            (
                "0.08 mm apart, contact distance 0.15 mm",
                joint(0.08, 0.15, false),
                joint(0.08, 0.15, false),
            ),
            (
                "touching on the base mesh only",
                touching(),
                joint(0.12, 0.3, false),
            ),
            (
                "touching on the refined mesh only",
                joint(0.12, 0.3, false),
                touching(),
            ),
        ] {
            assert_eq!(
                gap(vec![coarse], vec![refined]),
                None,
                "faces {what}: a required `joint_gap <= x` would pass on a joint nobody measured"
            );
        }
        assert_eq!(gap(Vec::new(), Vec::new()), None, "no joint at all");
    }

    #[test]
    fn the_joint_gap_is_the_largest_of_the_joints_that_both_meshes_measured() {
        let on = |b: usize, play: f64, gap: f64| {
            let mut i = joint(play, 0.3, false);
            (i.b, i.max_gap.value) = (b, gap);
            i
        };
        let judged = |coarse: Vec<InterfaceReport>, refined: Vec<InterfaceReport>| {
            let bodies = || vec![sol(10.0, 1.0, 1.0, 0.0); 3];
            match judge(&level(bodies(), coarse), &level(bodies(), refined)) {
                AssemblyConvergence::Converged(r) => {
                    Ok((r.joint_gap.map(|g| g.value), r.gaps_missed))
                }
                AssemblyConvergence::NonConverged { detail, .. } => Err(detail.quantity),
                other => panic!("{other:?}"),
            }
        };
        // The other joint is measured on one mesh, and opens further there.
        for (coarse, refined) in [(0.0, 0.2), (0.2, 0.0)] {
            let other = |play| on(2, play, 0.07);
            let answer = judged(
                vec![on(1, 0.0, 0.035), other(coarse)],
                vec![on(1, 0.0, 0.035), other(refined)],
            );
            assert_eq!(answer, Ok((Some(0.035), vec![(0, 2)])));
        }
        // Each joint is measured on one mesh only, both open equally far.
        let answer = judged(vec![on(1, 0.0, 0.05)], vec![on(2, 0.0, 0.05)]);
        assert_eq!(answer, Ok((None, vec![(0, 1), (0, 2)])));
        // The joint that is the widest on the fine mesh was half as wide on the coarse one.
        let answer = judged(
            vec![on(1, 0.0, 0.2), on(2, 0.0, 0.1)],
            vec![on(1, 0.0, 0.1), on(2, 0.0, 0.2)],
        );
        assert_eq!(answer, Err(Quantity::JointGap));
    }

    #[test]
    fn a_member_far_below_the_governing_one_does_not_refuse_the_assembly() {
        // XY strength 50 MPa. The arm carries 20 MPa (utilization 0.4) on both meshes; the
        // cover's stress grows from `c` to `r` MPa.
        let arm = || sol(20.0, 0.2, 1.0, 0.0);
        let cover = |vm: f64| sol(vm, 0.0, 0.1, 5.0);
        let two = |c: f64, r: f64| {
            judge(
                &level(vec![arm(), cover(c)], Vec::new()),
                &level(vec![arm(), cover(r)], Vec::new()),
            )
        };
        // 0.5 → 0.9 MPa: 44 % of its own stress, (0.9 − 0.5) / 20 = 2 % of the arm's.
        match two(0.5, 0.9) {
            AssemblyConvergence::Converged(rep) => {
                assert_eq!(rep.governing, 0);
                assert_eq!(rep.bodies[0].safety_factor.value, 50.0 / 20.0);
            }
            other => panic!(
                "a cover at 0.9 MPa leaves an assembly whose arm carries 20 MPa without a \
                 safety factor: {other:?}"
            ),
        }
        // 5 → 10 MPa: (10 − 5) / 20 = 25 % of the arm's.
        assert!(
            matches!(
                two(5.0, 10.0),
                AssemblyConvergence::NonConverged { body: Some(1), .. }
            ),
            "a cover stress that doubles to half the governing one is reported as measured"
        );
    }

    /// A box of straight Tet10 elements, six to a cell.
    pub(crate) fn block(lo: Vec3, size: Vec3, cells: [usize; 3]) -> TetMesh {
        let [nx, ny, nz] = cells.map(|n| 2 * n + 1);
        let mut mesh = TetMesh::default();
        for n in 0..nx * ny * nz {
            let at = [n % nx, n / nx % ny, n / nx / ny];
            let p = |d: usize| lo[d] + size[d] * at[d] as f64 / (2 * cells[d]) as f64;
            mesh.nodes.push([p(0), p(1), p(2)]);
        }
        for n in 0..cells.iter().product() {
            let cell = [
                n % cells[0],
                n / cells[0] % cells[1],
                n / cells[0] / cells[1],
            ];
            for path in [
                [0, 1, 2],
                [1, 2, 0],
                [2, 0, 1],
                [1, 0, 2],
                [0, 2, 1],
                [2, 1, 0],
            ] {
                let mut c = [cell.map(|i| 2 * i); 4];
                for (step, axis) in path.into_iter().enumerate() {
                    c[step + 1..].iter_mut().for_each(|p| p[axis] += 2);
                }
                if (path[1] + 3 - path[0]) % 3 == 2 {
                    c.swap(1, 2);
                }
                let id = |i: usize, j: usize| {
                    let [x, y, z] = [0, 1, 2].map(|d| (c[i][d] + c[j][d]) / 2);
                    (x + nx * (y + ny * z)) as u32
                };
                let ends = [(0, 0), (1, 1), (2, 2), (3, 3)];
                let edges = [(0, 1), (1, 2), (2, 0), (0, 3), (1, 3), (2, 3)];
                let mut el = [0; 10];
                for (slot, (i, j)) in el.iter_mut().zip(ends.into_iter().chain(edges)) {
                    *slot = id(i, j);
                }
                mesh.elements.push(el);
            }
        }
        mesh
    }

    /// The meshed bodies side by side, no interface or fastener looked for yet.
    pub(super) fn bodies(meshes: Vec<TetMesh>) -> Model {
        let mut model = Model {
            bodies: Vec::new(),
            mesh: TetMesh::default(),
            facets: Vec::new(),
            facet_body: Vec::new(),
            interfaces: Vec::new(),
            fasteners: Vec::new(),
        };
        for (body, mesh) in meshes.into_iter().enumerate() {
            let (node_off, elem_off) = (model.mesh.nodes.len(), model.mesh.elements.len());
            let global = |n: u32| n + node_off as u32;
            model.mesh.nodes.extend(&mesh.nodes);
            let elements = mesh.elements.iter().map(|el| el.map(global));
            model.mesh.elements.extend(elements);
            for f in mesh.boundary_facets() {
                model.facet_body.push(body);
                model.facets.push(BoundaryFacet {
                    element: f.element + elem_off as u32,
                    nodes: f.nodes.map(global),
                    ..f
                });
            }
            model.bodies.push(BodyMesh {
                levels: vec![crate::material::SHELL_SAMPLES as u8; mesh.elements.len()],
                mesh,
                node_off,
                elem_off,
                build_axis: [0.0, 0.0, 1.0],
            });
        }
        model
    }

    pub(super) struct Parts {
        geometry: Geometry,
        pub(super) material: Material,
        print: PrintModel,
        pub(super) case: LoadCase,
    }

    impl Parts {
        /// Without a Poisson effect, so that a bar is exactly a spring of stiffness EA/L.
        pub(super) fn new(case: LoadCase) -> Parts {
            Parts {
                geometry: Geometry::Step(Vec::new()),
                material: Material {
                    poisson_ratio: 0.0,
                    ..material()
                },
                print: PrintModel::solid(),
                case,
            }
        }

        pub(super) fn problem(&self, n: usize, interface: InterfaceModel) -> AssemblyProblem<'_> {
            let body = Body {
                name: "part",
                geometry: &self.geometry,
                material: &self.material,
                print: &self.print,
                surface: &[],
            };
            AssemblyProblem {
                bodies: vec![body; n],
                case: &self.case,
                interface,
                bonded: Vec::new(),
                joined: Vec::new(),
                fasteners: Vec::new(),
                contact_distance: 0.3,
            }
        }
    }

    pub(super) fn plane_x(x: f64) -> crate::FacetSelector {
        crate::FacetSelector::in_box([x - 1e-6, -1e3, -1e3], [x + 1e-6, 1e3, 1e3])
    }

    fn solve_bars(problem: &AssemblyProblem<'_>, model: &Model, steps: usize) -> Vec<StepResults> {
        let (mesh, facets) = (&model.mesh, &model.facets);
        let held = resolve_with(problem.case, mesh, facets, &mut crate::NoClassifier, false);
        equilibrium::solve(problem, model, &held.unwrap(), 1.0, steps).unwrap()
    }

    /// The force through a bar along x: the mean axial stress of its elements times its area.
    fn section_force(model: &Model, body: usize, area: f64, r: &StepResults) -> f64 {
        let from = model.bodies[body].elem_off;
        let to = from + model.bodies[body].mesh.elements.len();
        let mut mean = [0.0; 2];
        for (e, points) in r.ip_stress.iter().enumerate().take(to).skip(from) {
            let v = model.mesh.corner_volume(e);
            mean[0] += v * points.iter().map(|s| s[0]).sum::<f64>() / 4.0;
            mean[1] += v;
        }
        area * mean[0] / mean[1]
    }

    const CONTACT: InterfaceModel = InterfaceModel::Contact { friction: 0.3 };

    fn close(what: &str, measured: f64, expected: f64) {
        assert!(
            (measured - expected).abs() <= 1e-6 * expected.abs().max(1.0),
            "{what}: {measured} instead of {expected}"
        );
    }

    #[test]
    fn two_bars_with_play_share_a_push_like_springs_once_the_play_is_used_up() {
        // Both 10 mm long and clamped at their far ends, 2 x 2 mm, their free ends 0.1 mm apart;
        // the first one is pushed (or pulled) at its free end.
        let (area, play) = (4.0, 0.1);
        for force in [-300.0, 100.0, 700.0] {
            let parts = Parts::new(
                LoadCase::new("push")
                    .fix("first", plane_x(0.0))
                    .fix("second", plane_x(20.0 + play))
                    .force("push", plane_x(10.0), [force, 0.0, 0.0]),
            );
            let mut model = bodies(vec![
                block([0.0; 3], [10.0, 2.0, 2.0], [4, 1, 1]),
                block([10.0 + play, 0.0, 0.0], [10.0, 2.0, 2.0], [4, 1, 1]),
            ]);
            let problem = parts.problem(2, CONTACT);
            let no_thread = vec![false; model.facets.len()];
            find_interfaces(&problem, &mut model, &no_thread).unwrap();
            let result = &solve_bars(&problem, &model, 1)[0];
            // LANGUAGE.md: the contact itself gives by p / (10 E / h), here h = 1 mm.
            let e = parts.material.youngs_modulus;
            let bar = e * area / 10.0;
            let give = 2.0 / bar + 1.0 / (10.0 * e * area);
            let passed = ((force / bar - play) / give).max(0.0);
            let what = format!("{force} N on a joint with {play} mm play");
            let first = section_force(&model, 0, area, result);
            let second = section_force(&model, 1, area, result);
            close(&format!("{what}, the pushed bar"), first, force - passed);
            close(&format!("{what}, the bar behind it"), second, -passed);
            assert!(
                !result.contact.is_empty(),
                "{what}: no pressure is measured"
            );
            for &(_, _, pressure) in &result.contact {
                close(&format!("{what}, pressure"), pressure, passed / area);
            }
        }
    }

    fn fastener(kind: FastenerKind, preload: f64) -> Fastener {
        Fastener {
            name: "fastener".into(),
            kind,
            origin: [12.0, 1.0, 1.0],
            axis: [1.0, 0.0, 0.0],
            engaged: 4.0,
            radius: 3.0,
            tie_tolerance: 0.3,
            preload,
        }
    }

    pub(super) const BOLT: FastenerKind = FastenerKind::Bolt {
        head: 0,
        base: 1,
        stiffness: 5000.0,
        head_radius: 3.0,
        hole_radius: 0.0,
        head_offset: 2.0,
    };

    /// Two clamped 10 x 2 x 2 mm bars, their free ends 4 mm apart and joined by a bolt alone.
    pub(super) fn bolted_bars() -> (Model, Fastener) {
        let mut model = bodies(vec![
            block([0.0; 3], [10.0, 2.0, 2.0], [4, 1, 1]),
            block([14.0, 0.0, 0.0], [10.0, 2.0, 2.0], [4, 1, 1]),
        ]);
        let end = |x: f64| {
            let at = |&k: &usize| (model.facets[k].centroid[0] - x).abs() < 1e-9;
            (0..model.facets.len()).filter(at).collect::<Vec<_>>()
        };
        let placed = PlacedFastener {
            zone_a: end(10.0),
            zone_b: end(14.0),
            shank: Vec::new(),
            shank_length: 0.0,
            delta_t: None,
            note: None,
        };
        model.fasteners.push(placed);
        (model, fastener(BOLT, 30.0))
    }

    #[test]
    fn a_bolt_pulls_both_parts_with_the_force_it_reports() {
        let pull = -200.0;
        let parts = Parts::new(
            LoadCase::new("pull")
                .fix("first", plane_x(0.0))
                .fix("second", plane_x(24.0))
                .force("pull", plane_x(10.0), [pull, 0.0, 0.0]),
        );
        let (model, bolt) = bolted_bars();
        let mut problem = parts.problem(2, CONTACT);
        problem.fasteners.push(bolt);
        let results = solve_bars(&problem, &model, 2);
        // Springs in a row: each bar EA/L, the bolt 5000 N/mm. The pull shortens the first bar by
        // pull / bar; the locked bolt takes its share of that.
        let bar = parts.material.youngs_modulus * 4.0 / 10.0;
        let share = 5000.0 * (-pull / bar) / (1.0 + 5000.0 * 2.0 / bar);
        for (step, tension, load) in [(0, 30.0, 0.0), (1, 30.0 + share, pull)] {
            let force = |body| section_force(&model, body, 4.0, &results[step]);
            let reported = results[step].bolt_force[0].unwrap();
            close("the reported bolt force", reported, tension);
            close(
                "the force in the part under the head",
                force(0),
                tension + load,
            );
            close("the force in the threaded part", force(1), tension);
        }
    }

    #[test]
    fn a_printed_screws_shrinking_shank_pulls_with_the_reported_force() {
        // One 10 x 2 x 2 mm bar clamped at both ends; its middle 5 mm shrinks by 0.4 %.
        let parts = Parts::new(LoadCase::new("tighten"));
        let mut model = bodies(vec![block([0.0; 3], [10.0, 2.0, 2.0], [4, 1, 1])]);
        let elements = 0..model.mesh.elements.len();
        let shank = |&e: &usize| (model.mesh.centroid(e)[0] - 5.0).abs() < 2.5;
        let placed = PlacedFastener {
            zone_a: Vec::new(),
            zone_b: Vec::new(),
            shank: elements.filter(shank).collect(),
            shank_length: 5.0,
            delta_t: Some(-0.004 / PRELOAD_ALPHA),
            note: None,
        };
        model.fasteners.push(placed);
        let mut problem = parts.problem(1, CONTACT);
        let kind = FastenerKind::PrintedScrew {
            screw: 0,
            receiver: 1,
        };
        problem.fasteners.push(fastener(kind, 50.0));
        let resolved = crate::case::ResolvedCase {
            fixed: model
                .mesh
                .nodes
                .iter()
                .map(|p| p[0] % 10.0 == 0.0)
                .collect(),
            fixture_facets: Vec::new(),
            nodal_forces: Vec::new(),
            fixtures: Vec::new(),
            forces: Vec::new(),
            selections: Vec::new(),
        };
        let results = equilibrium::solve(&problem, &model, &resolved, 1.0, 2).unwrap();
        // The bar cannot get shorter: E A times the mean shrinkage, 0.4 % over half its length.
        let expected = parts.material.youngs_modulus * 4.0 * 0.004 * 0.5;
        close(
            "whole bar",
            section_force(&model, 0, 4.0, &results[0]),
            expected,
        );
        let (f, p) = (&problem.fasteners[0], &model.fasteners[0]);
        let report = fastener_report(&model, f, p, 0, &results, 2);
        assert_eq!(report.preload_target, 50.0);
        close("the reported preload", report.preload.unwrap(), expected);
        close("the reported force", report.force.unwrap(), expected);
    }

    #[test]
    fn faces_tilted_up_to_about_45_degrees_are_found_as_a_joint_in_either_order() {
        // A 1 mm wide post stands tilted 0.3 mm above a plate; the contact distance is 0.5 mm.
        // The documented cosine 0.7 is 45.57 degrees.
        for (degrees, joint) in [(0.0, true), (45.0, true), (46.0, false)] {
            let (sin, cos) = f64::to_radians(degrees).sin_cos();
            let mut post = block([-0.5, -0.5, 0.0], [1.0, 1.0, 4.0], [1, 1, 1]);
            // Upright sides: a turned block's side would face the plate at 90° less the angle.
            for p in &mut post.nodes {
                p[2] += 0.3 + p[1] * sin / cos;
            }
            let plate = block([-4.0, -4.0, -1.0], [8.0, 8.0, 1.0], [16, 16, 1]);
            let parts = Parts::new(LoadCase::new("tilt"));
            let problem = AssemblyProblem {
                contact_distance: 0.5,
                ..parts.problem(2, CONTACT)
            };
            for (order, meshes) in [
                ("plate first", vec![plate.clone(), post.clone()]),
                ("post first", vec![post, plate]),
            ] {
                let mut model = bodies(meshes);
                let no_thread = vec![false; model.facets.len()];
                find_interfaces(&problem, &mut model, &no_thread).unwrap();
                assert_eq!(
                    model.interfaces.len(),
                    usize::from(joint),
                    "faces at {degrees} degrees, {order}: a joint is found where there is none, or \
                     missed"
                );
            }
        }
    }

    #[test]
    fn only_points_over_the_other_face_measure_the_joint_gap() {
        // An 8 x 4 mm face lies 0.1 mm above a 3.7 x 4 mm one; its element edges are at x = 2, 4,
        // the row at 4 mm in reach of the other face (0.6 mm), but not over it.
        let parts = Parts::new(LoadCase::new("overhang"));
        let problem = parts.problem(2, InterfaceModel::Tied);
        let mut model = bodies(vec![
            block([0.0, 0.0, -1.0], [3.7, 4.0, 1.0], [2, 2, 1]),
            block([0.0, 0.0, 0.1], [8.0, 4.0, 1.0], [4, 2, 1]),
        ]);
        let no_thread = vec![false; model.facets.len()];
        find_interfaces(&problem, &mut model, &no_thread).unwrap();
        let joint = &model.interfaces[0];
        let x = |n: u32| model.mesh.nodes[n as usize][0];
        let on_joined_facets = joint.slave.iter().flat_map(|&k| model.facets[k].nodes);
        assert!(on_joined_facets.map(x).any(|x| x > 3.7));
        let over = joint.pairs.iter().filter(|p| x(p.slave.0[0]) < 3.7).count();
        assert_eq!(over, 4 * 5, "a point over the face measures no gap");
        for pair in &joint.pairs {
            assert!(
                x(pair.slave.0[0]) < 3.7,
                "a point {} mm beyond the edge of the face counts in the joint gap",
                x(pair.slave.0[0]) - 3.7
            );
            assert!((pair.g0 - 0.1).abs() < 1e-12, "play {}", pair.g0);
        }
    }

    #[test]
    fn a_member_that_nothing_holds_is_refused_with_its_number_and_place() {
        let parts = Parts::new(LoadCase::new("held"));
        let cube = |z: f64| block([0.0, 0.0, z], [1.0; 3], [1, 1, 1]);
        // The first is clamped, the second touches it, the third stands `z` mm up.
        let held = |z: f64, screwed_to: Option<usize>| {
            let mut problem = parts.problem(3, CONTACT);
            if let Some(receiver) = screwed_to {
                let kind = FastenerKind::PrintedScrew { screw: 2, receiver };
                problem.fasteners.push(fastener(kind, 0.0));
            }
            let mut model = bodies(vec![cube(0.0), cube(1.0), cube(z)]);
            let no_thread = vec![false; model.facets.len()];
            find_interfaces(&problem, &mut model, &no_thread).unwrap();
            let fixed: Vec<bool> = model.mesh.nodes.iter().map(|p| p[2] == 0.0).collect();
            check_held(&problem, &model, &fixed)
        };
        assert_eq!(held(2.0, None), Ok(()), "a stack on a clamped member");
        assert_eq!(held(5.0, Some(1)), Ok(()), "held by a fastener");
        match held(5.0, None) {
            Err(FemError::Unconstrained {
                component,
                location,
                ..
            }) => assert_eq!((component, location[2]), (2, 5.0)),
            other => panic!("a loose member was let through to the solver: {other:?}"),
        }
    }

    #[test]
    fn a_member_that_slides_or_lifts_off_gets_no_result() {
        // A block pressed on the ground with 10 N at friction 0.3 holds a push of up to 3 N, at
        // 0.5 up to 5 N; glued to it, it holds a pull, too.
        let contact = |friction| InterfaceModel::Contact { friction };
        for (force, interface, holds) in [
            ([2.0, 0.0, -10.0], contact(0.3), true),
            ([4.0, 0.0, -10.0], contact(0.3), false),
            ([4.0, 0.0, -10.0], contact(0.5), true),
            ([0.0, 0.0, 1.0], contact(0.3), false),
            ([0.0, 0.0, 1.0], InterfaceModel::Tied, true),
        ] {
            let flat = |z: f64| {
                crate::FacetSelector::in_box([-1.0, -1.0, z - 1e-6], [21.0, 21.0, z + 1e-6])
            };
            let case =
                LoadCase::new("push")
                    .fix("ground", flat(0.0))
                    .force("push", flat(10.0), force);
            let parts = Parts::new(case);
            let problem = parts.problem(2, interface);
            let mut model = bodies(vec![
                block([0.0; 3], [20.0, 20.0, 5.0], [4, 4, 1]),
                block([5.0; 3], [10.0, 10.0, 5.0], [2, 2, 1]),
            ]);
            let no_thread = vec![false; model.facets.len()];
            find_interfaces(&problem, &mut model, &no_thread).unwrap();
            let (mesh, facets) = (&model.mesh, &model.facets);
            let held = resolve_with(problem.case, mesh, facets, &mut crate::NoClassifier, false);
            match equilibrium::solve(&problem, &model, &held.unwrap(), 5.0, 1) {
                Ok(_) => assert!(
                    holds,
                    "{force:?} N moves the block away, yet it gets a stress"
                ),
                // Nothing resists the motion: a singular stiffness, or no equilibrium found.
                Err(FemError::ContactNotConverged { .. }) if !holds => {}
                Err(FemError::SolverFailed { detail })
                    if !holds && detail.contains("NotPositiveDefinite") => {}
                Err(e) => panic!("{force:?} N, {interface:?}: {e}"),
            }
        }
    }

    #[test]
    fn an_assembly_of_one_member_is_refused() {
        let parts = Parts::new(LoadCase::new("one"));
        for members in [0, 1] {
            assert!(
                matches!(
                    check_problem(&parts.problem(members, CONTACT)),
                    Err(FemError::InvalidInput { .. })
                ),
                "{members} member(s) analysed as an assembly: a joint nobody modelled"
            );
        }
        assert_eq!(check_problem(&parts.problem(2, CONTACT)), Ok(()));
    }

    #[test]
    fn quadratic_triangle_weights_partition_unity() {
        for l in [[1.0, 0.0, 0.0], [0.2, 0.3, 0.5], [1.0 / 3.0; 3]] {
            let w = tri6_weights(l);
            assert!((w.iter().sum::<f64>() - 1.0).abs() < 1e-12);
        }
        assert_eq!(tri6_weights([0.0, 1.0, 0.0])[1], 1.0);
        let w = tri6_weights([0.5, 0.5, 0.0]);
        assert!((w[3] - 1.0).abs() < 1e-12 && w[0].abs() < 1e-12);
    }
}
