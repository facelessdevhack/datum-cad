//! Where two meshes agree on a stress that neither of them can show.

use std::f64::consts::TAU;

use rayon::prelude::*;
use rstar::primitives::GeomWithData;
use rstar::RTree;

use crate::analysis::Settings;
use crate::error::FemError;
use crate::geom::{dot, norm, sub, NearestTriangles, Vec3};
use crate::material::{level_fraction, Material, PrintModel};
use crate::mesh::{LocalSize, TetMesh};
use crate::solve::{interlayer_stress, plane_stress, traction, von_mises, Solution};

/// A stress the reported one has to be at least as high as.
#[derive(Debug, Clone, Copy, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Estimate {
    /// Stress / strength.
    pub utilization: f64,
    /// Where, mm.
    pub location: Vec3,
    /// The box round every place with at least half of it, mm.
    pub min: Vec3,
    pub max: Vec3,
    /// The base mesh size that can show it, mm.
    pub mesh_size: f64,
}

impl Estimate {
    /// The largest of `(utilization, place)`, ties to the first.
    fn of(found: &[(f64, Vec3)], mesh_size: f64) -> Option<Estimate> {
        let &(utilization, location) = found.iter().reduce(|a, b| if b.0 > a.0 { b } else { a })?;
        let (mut min, mut max) = (location, location);
        for (_, p) in found.iter().filter(|(u, _)| 2.0 * u >= utilization) {
            for k in 0..3 {
                min[k] = min[k].min(p[k]);
                max[k] = max[k].max(p[k]);
            }
        }
        Some(Estimate {
            utilization,
            location,
            min,
            max,
            mesh_size,
        })
    }
}

#[derive(Debug, Clone, Copy, PartialEq, serde::Serialize, serde::Deserialize)]
pub enum CoarseCause {
    /// Elements hold wall and infill at once and are pressed or sheared through both.
    InfillBehindWall,
    /// A hole or an inner rounding of this radius (mm) has as few edges as gmsh makes.
    InnerRound { radius: f64 },
}

/// The two meshes agree, but are too coarse for the stress at `location`.
#[derive(Debug, Clone, Copy, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct TooCoarse {
    pub cause: CoarseCause,
    /// The safety factor the meshes agree on. The part's is lower.
    pub safety_factor: f64,
    pub location: Vec3,
    /// The base mesh size (mm) that can show the stress, and the box it is needed in.
    pub needed: LocalSize,
}

/// How far an [`Estimate`] may exceed what is reported.
const SLACK: f64 = 1.1;

/// Tetrahedra per `size³` of a finer box, with those on the way to the larger ones round it.
const TETS_PER_BOX: f64 = 9.0;

/// The shear beside a stiff wall is told too high by up to this factor's inverse.
const SHEAR_SHARE: f64 = 0.5;

/// An element holding wall and infill has the mean stiffness of both. Where the load goes through
/// the one into the other, the infill's stress is not that mean's: it is the stress on the wall's
/// plane over the infill's own stiffness. Told for infill that is held sideways, which is the
/// least it can be. Told where the middle of such an element lies in the infill. Elements smaller
/// than what resolves the wall, and those at two walls (which carry the load past the infill), are
/// left out, and those with every corner in an edge zone.
pub(crate) fn infill_behind_wall(
    mesh: &TetMesh,
    levels: &[u8],
    ip_stress: &[[[f64; 6]; 4]],
    in_zone: &[bool],
    material: &Material,
    print: &PrintModel,
    build_axis: Vec3,
) -> Option<Estimate> {
    let ratio = print.infill_ratio();
    if ratio >= 1.0 {
        return None;
    }
    let facets = mesh.boundary_facets();
    let corners = |f: &crate::mesh::BoundaryFacet| {
        [f.nodes[0], f.nodes[1], f.nodes[2]].map(|n| mesh.nodes[n as usize])
    };
    let index = NearestTriangles::new(facets.iter().enumerate().map(|(i, f)| (i, corners(f))));
    let around = mean_around_nodes(mesh, ip_stress);
    let depth = print.shell_depth();
    // A body without edge zones has no entry at all.
    let zoned = |n: u32| in_zone.get(n as usize).copied().unwrap_or(false);
    let sideways = material.poisson_ratio / (1.0 - material.poisson_ratio);
    let found: Vec<(f64, Vec3)> = (0..mesh.elements.len())
        .into_par_iter()
        .filter_map(|e| {
            let phi = level_fraction(levels[e]);
            let ids = &mesh.elements[e][..4];
            if phi <= 0.0 || phi >= 1.0 || ids.iter().all(|&n| zoned(n)) {
                return None;
            }
            let p = [ids[0], ids[1], ids[2], ids[3]].map(|n| mesh.nodes[n as usize]);
            let c = mesh.centroid(e);
            let reach = depth + p.iter().map(|q| norm(sub(*q, c))).fold(0.0, f64::max);
            let wall = index.nearest(c, reach).filter(|w| w.distance > depth)?;
            let n = facets[wall.id].normal;
            // The edge of a regular tetrahedron of this volume.
            let edge = (6.0 * 2f64.sqrt() * mesh.corner_volume(e).abs()).cbrt();
            if edge <= print.resolving_mesh_size()
                || index
                    .within(c, reach)
                    .any(|i| dot(facets[i].normal, n).abs() < 0.9)
            {
                return None;
            }
            let mean: [f64; 6] = std::array::from_fn(|k| {
                ids.iter().map(|&n| around[n as usize][k]).sum::<f64>() / 4.0
            });
            let t = traction(&mean, n).map(|v| v / ratio);
            let normal = dot(t, n);
            let shear = [0, 1, 2].map(|k| t[k] - normal * n[k]);
            let utilization = |shear: Vec3| {
                let at = |i: usize, j: usize| {
                    let held = if i == j { sideways * normal } else { 0.0 };
                    (1.0 - sideways) * normal * n[i] * n[j]
                        + held
                        + n[i] * shear[j]
                        + n[j] * shear[i]
                };
                let s = [at(0, 0), at(1, 1), at(2, 2), at(0, 1), at(0, 2), at(1, 2)];
                let (sn, tau) = plane_stress(&s, build_axis);
                let in_plane = von_mises(&s) / material.tensile_strength_xy;
                in_plane.max(interlayer_stress(sn, tau) / material.tensile_strength_z)
            };
            let pressed = utilization([0.0; 3]);
            Some((pressed.max(SHEAR_SHARE * utilization(shear)), c))
        })
        .collect();
    Estimate::of(&found, depth)
}

/// The mean stress of the elements at each node, by volume: a single element that is stiffer than
/// its neighbours carries more than its part of the load.
fn mean_around_nodes(mesh: &TetMesh, ip_stress: &[[[f64; 6]; 4]]) -> Vec<[f64; 6]> {
    let mut sum = vec![([0.0; 6], 0.0); mesh.nodes.len()];
    for (e, ids) in mesh.elements.iter().enumerate() {
        let volume = mesh.corner_volume(e).abs();
        for &n in &ids[..4] {
            let (stress, total) = &mut sum[n as usize];
            for (k, s) in stress.iter_mut().enumerate() {
                *s += volume * ip_stress[e].iter().map(|s| s[k]).sum::<f64>() / 4.0;
            }
            *total += volume;
        }
    }
    sum.into_iter()
        .map(|(s, v)| s.map(|s| s / v.max(f64::MIN_POSITIVE)))
        .collect()
}

/// Whether the refined mesh shows less than it has to. `reported` is the utilization the safety
/// factor comes from (of an assembly: of its weakest member).
pub(crate) fn too_coarse(refined: &Solution, reported: f64) -> Option<TooCoarse> {
    let e = refined
        .infill_behind_wall
        .filter(|e| e.utilization > SLACK * reported)?;
    let size = e.mesh_size;
    Some(TooCoarse {
        cause: CoarseCause::InfillBehindWall,
        safety_factor: 1.0 / reported,
        location: e.location,
        needed: LocalSize {
            min: e.min.map(|v| v - size),
            max: e.max.map(|v| v + size),
            size,
        },
    })
}

/// The stress at a hole or rounding with as few edges as gmsh makes is told too low by up to this
/// factor.
const ROUND_PEAK: f64 = 2.0;

/// Whether a round that no size of `settings` reaches ([`Settings::pinned_rounds`]) lies in stressed
/// material: its peak can be above what is `reported`.
pub(crate) fn round_too_coarse(
    refined: &Solution,
    settings: &Settings,
    reported: f64,
) -> Option<TooCoarse> {
    let near = 0.5 * settings.mesh_size;
    let rounds: Vec<_> = settings.pinned_rounds().collect();
    let points: Vec<GeomWithData<Vec3, f64>> = rounds
        .iter()
        .flat_map(|r| r.points.iter().map(|&p| GeomWithData::new(p, r.radius)))
        .collect();
    if points.is_empty() {
        return None;
    }
    let tree = RTree::bulk_load(points);
    let (nodes, factors) = (&refined.field.mesh.nodes, &refined.field.safety_factor);
    let mut worst: Option<(f64, Vec3, f64)> = None;
    for (&p, factor) in nodes.iter().zip(factors) {
        let utilization = ROUND_PEAK / factor;
        if utilization <= SLACK * reported || worst.is_some_and(|w| w.0 >= utilization) {
            continue;
        }
        let radius = tree
            .locate_within_distance(p, near * near)
            .map(|q| q.data)
            .reduce(f64::min);
        if let Some(radius) = radius {
            worst = Some((utilization, p, radius));
        }
    }
    let (_, location, radius) = worst?;
    let elements = f64::from(settings.curvature.elements_per_turn.max(1));
    let floor = settings.curvature.min_size_fraction;
    Some(TooCoarse {
        cause: CoarseCause::InnerRound { radius },
        safety_factor: 1.0 / reported,
        location,
        needed: LocalSize {
            min: location,
            max: location,
            size: TAU * radius / elements / floor,
        },
    })
}

/// `pass` without a finer box, and once more with the one `finer` asks for. The first answer stays
/// where the second mesh or its solve is too large. With the base mesh size (mm) in the box that
/// the answer comes from.
pub(crate) fn passes<P>(
    mut pass: impl FnMut(&[LocalSize]) -> Result<P, FemError>,
    finer: impl FnOnce(&P) -> Option<LocalSize>,
) -> Result<(P, Option<f64>), FemError> {
    let first = pass(&[])?;
    let Some(needed) = finer(&first) else {
        return Ok((first, None));
    };
    match pass(&[needed]) {
        Err(FemError::ElementCapExceeded { .. } | FemError::Timeout { .. }) => Ok((first, None)),
        second => Ok((second?, Some(needed.size))),
    }
}

impl TooCoarse {
    /// The box to refine in for a refined mesh of at most `cap` tetrahedra, told from the refined
    /// meshes there are: the whole model where only that shows how the load goes through it.
    pub(crate) fn within_cap(
        &self,
        refined: &[&TetMesh],
        refinement: f64,
        cap: u64,
    ) -> Option<LocalSize> {
        let mut whole = self.needed;
        for p in refined.iter().flat_map(|m| &m.nodes) {
            for (k, &v) in p.iter().enumerate() {
                whole.min[k] = whole.min[k].min(v);
                whole.max[k] = whole.max[k].max(v);
            }
        }
        let boxes = match self.cause {
            CoarseCause::InfillBehindWall => vec![whole, self.needed],
            CoarseCause::InnerRound { .. } => Vec::new(),
        };
        boxes
            .into_iter()
            .find(|b| tetrahedra(b, refined, refinement) <= cap as f64)
    }
}

/// About how many tetrahedra the refined `meshes` have with the base size `b.size` in `b`.
fn tetrahedra(b: &LocalSize, meshes: &[&TetMesh], refinement: f64) -> f64 {
    let mut inside = 0.0;
    let mut outside = 0usize;
    for mesh in meshes {
        for e in 0..mesh.elements.len() {
            let c = mesh.centroid(e);
            if (0..3).all(|k| b.min[k] <= c[k] && c[k] <= b.max[k]) {
                inside += mesh.corner_volume(e).abs();
            } else {
                outside += 1;
            }
        }
    }
    outside as f64 + TETS_PER_BOX * inside / (refinement * b.size).powi(3)
}
