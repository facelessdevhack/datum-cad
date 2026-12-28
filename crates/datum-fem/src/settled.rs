//! Where two meshes agree on a stress that neither of them can show.

use std::f64::consts::TAU;

use rayon::prelude::*;
use rstar::primitives::GeomWithData;
use rstar::RTree;

use crate::analysis::{zone_verdicts, Reported, Settings, ZoneVerdict};
use crate::error::FemError;
use crate::geom::{dot, norm, point_triangle_dist2, sub, NearestTriangles, Vec3};
use crate::material::{level_fraction, Material, PrintModel};
use crate::mesh::{BoundaryFacet, LocalSize, TetMesh};
use crate::solve::{
    interlayer_stress, plane_stress, traction, von_mises, EdgeZone, SingularEdge, Solution,
};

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
    /// The base mesh size that can show it (of an edge zone: its width), mm.
    pub mesh_size: f64,
}

impl Estimate {
    /// The largest of `(utilization, place)`, ties to the first.
    pub(crate) fn of(found: &[(f64, Vec3)], mesh_size: f64) -> Option<Estimate> {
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
    /// The stress between two edges `gap` (mm) apart, each with a peak that rises without end.
    BetweenEdges { gap: f64 },
}

/// The two meshes agree, but are too coarse for the stress at `location`.
#[derive(Debug, Clone, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct TooCoarse {
    pub cause: CoarseCause,
    /// The safety factor the meshes agree on. The part's is lower.
    pub safety_factor: f64,
    pub location: Vec3,
    /// The base mesh sizes (mm) that can show such stresses, and the boxes they are needed in.
    pub needed: Vec<LocalSize>,
}

/// How far an [`Estimate`] may exceed what is reported.
const SLACK: f64 = 1.1;

/// How many tetrahedra a finer refined mesh of `bodies` may have where the one there is has `now`:
/// twice as many, or as many as take seconds anyway. A single part takes one linear solve, an
/// assembly in contact dozens.
pub(crate) fn affordable(bodies: usize, now: f64, cap: u64) -> f64 {
    let small = if bodies == 1 { 150_000.0 } else { 10_000.0 };
    f64::max(small, 2.0 * now).min(cap as f64)
}

/// Tetrahedra per `size³` of a finer box, with those on the way to the larger ones round it.
const TETS_PER_BOX: f64 = 6.0;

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
    let corners =
        |f: &BoundaryFacet| [f.nodes[0], f.nodes[1], f.nodes[2]].map(|n| mesh.nodes[n as usize]);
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
                    .into_iter()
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

/// What the meshes of one body agree on, `told`, and with it the utilization that the part's (the
/// assembly's) safety factor comes from.
pub(crate) struct Agreed<'a> {
    pub coarse: &'a Solution,
    pub refined: &'a Solution,
    pub told: &'a Reported,
    pub reported: f64,
    pub settings: &'a Settings,
    pub finer: &'a [LocalSize],
}

impl Agreed<'_> {
    /// Whether the meshes show less than they have to.
    pub(crate) fn too_coarse(&self) -> Option<TooCoarse> {
        infill_too_coarse(self.refined, self.reported)
            .or_else(|| round_too_coarse(self.refined, self.settings, self.reported))
            .or_else(|| self.between_edges())
    }

    /// The base mesh size at `p`, mm.
    fn size_at(&self, p: Vec3) -> f64 {
        let boxes = self.finer.iter().filter(|b| b.holds(p));
        boxes
            .map(|b| b.size)
            .fold(self.settings.mesh_size, f64::min)
    }

    /// What stands in for a singular peak is read up to three zone widths away from its edge. With
    /// the next edge nearer than twice that, it can come from beyond that edge, or not exist.
    /// Refused where a zone itself carries more, on both meshes, than what is reported; where the
    /// next edge leaves no place for the two readings, and the stress at the edge can be twice what
    /// the zone carries; and where such a zone governs in a wall that the refined mesh has fewer than two
    /// elements for. The rims of an assembly's joints are left out: they lie side by side in solid
    /// material, and what a contact presses there is told by the joint.
    fn between_edges(&self) -> Option<TooCoarse> {
        let verdicts = zone_verdicts(
            self.coarse,
            self.refined,
            self.settings.convergence.stress_tolerance,
        );
        let surface = Surface::of(&self.refined.field.mesh);
        let limit = SLACK * self.reported;
        let mut found: Vec<(f64, f64, LocalSize, Vec3)> = Vec::new();
        let singular = |v: &&ZoneVerdict<'_>| v.singular && v.edge != SingularEdge::JointRim;
        for v in verdicts.iter().filter(singular) {
            let held = v.levels.iter().filter_map(|z| z.held).reduce(|a, b| {
                if b.utilization < a.utilization {
                    b
                } else {
                    a
                }
            });
            let (Some(zone), Some(held)) = (v.levels.first(), held) else {
                continue;
            };
            let carries = held.utilization > limit;
            let half_read = 2.0 * held.utilization > limit && self.half_read(v, held, &surface);
            if carries || half_read {
                let (gap, needed) = self.room(zone, held, held.location, &surface);
                found.push((held.utilization, gap, needed, held.location));
            }
        }
        if let Some((zone, held, place)) = self.governing_in_a_thin_wall(&verdicts, &surface) {
            let (gap, needed) = self.room(zone, held, place, &surface);
            found.push((self.reported, gap, needed, place));
        }
        let worst = found
            .iter()
            .reduce(|a, b| if b.0 > a.0 { b } else { a })
            .copied()?;
        Some(TooCoarse {
            cause: CoarseCause::BetweenEdges { gap: worst.1 },
            safety_factor: 1.0 / self.reported,
            location: worst.3,
            needed: found.into_iter().map(|f| f.2).collect(),
        })
    }

    /// Whether the two readings of `v` have no place between its edge and the next one, in a wall
    /// that is no thicker than these are apart. (A shorter piece is no web: its stress is that of
    /// the bodies on both sides.)
    fn half_read(&self, v: &ZoneVerdict<'_>, held: Estimate, surface: &Surface) -> bool {
        let (place, size) = (held.location, self.size_at(held.location));
        let Some(zone) = v.levels.first() else {
            return false;
        };
        let Some((_, next)) = self.next_edge(zone, place) else {
            return false;
        };
        let gap = next + distance(place, &zone.trace).unwrap_or(0.0);
        // `room` leaves six sizes.
        let widths = if v.levels.iter().all(|z| z.read_twice) {
            3.0
        } else {
            5.0
        };
        let reach = self.settings.convergence.refinement * size;
        gap < widths * size && surface.wall_at(place, reach, gap).is_some()
    }

    /// How far the edges round `place` are apart, mm, and the mesh that leaves room between them for
    /// both readings and has three elements in the wall there: where `zone` and the one of the next
    /// edge carry their load, of that no further than it is away.
    fn room(
        &self,
        zone: &EdgeZone,
        held: Estimate,
        place: Vec3,
        surface: &Surface,
    ) -> (f64, LocalSize) {
        let own = distance(place, &zone.trace).unwrap_or(0.0);
        let next = self.next_edge(zone, place);
        let gap = own + next.map_or(own, |(_, d)| d);
        let reach = self.settings.convergence.refinement * self.size_at(place);
        let wall = surface.wall_at(place, reach, 3.0 * self.settings.mesh_size);
        let size = wall.map_or(f64::INFINITY, |t| t / 3.0).min(gap / 6.0);
        let mut min: Vec3 = std::array::from_fn(|k| held.min[k].min(place[k]));
        let mut max: Vec3 = std::array::from_fn(|k| held.max[k].max(place[k]));
        if let Some(there) = next.and_then(|(z, _)| z.held) {
            let (near, far) = (min.map(|v| v - gap), max.map(|v| v + gap));
            for k in 0..3 {
                min[k] = min[k].min(there.min[k].max(near[k]));
                max[k] = max[k].max(there.max[k].min(far[k]));
            }
        }
        let needed = LocalSize {
            min: min.map(|v| v - 3.0 * size),
            max: max.map(|v| v + 3.0 * size),
            size,
        };
        (gap, needed)
    }

    fn governing_in_a_thin_wall<'a>(
        &self,
        verdicts: &[ZoneVerdict<'a>],
        surface: &Surface,
    ) -> Option<(&'a EdgeZone, Estimate, Vec3)> {
        if self.told.governing_edge?.edge == SingularEdge::JointRim {
            return None;
        }
        let place = self.told.safety_factor.location;
        let governs = 1.0 / self.told.safety_factor.value >= self.reported;
        let zone = verdicts.iter().flat_map(|v| &v.levels).find(|z| {
            let peaks = [Some(z.max_von_mises), z.hot_spot_von_mises];
            let layers = [Some(z.max_interlayer), z.hot_spot_interlayer];
            peaks.iter().flatten().any(|e| e.location == place)
                || layers.iter().flatten().any(|e| e.location == place)
        })?;
        let size = self.size_at(place);
        let near = self.next_edge(zone, place)?.1 < 3.0 * size;
        let thin = 2.0 * self.settings.convergence.refinement * size;
        (governs && near && surface.wall_at(place, 0.5 * thin, thin).is_some())
            .then_some((*zone, zone.held?, place))
    }

    /// The other clamped or sharp edge that is nearest to `place`, of those that do not meet there:
    /// its zone, and how far that is, mm.
    fn next_edge(&self, zone: &EdgeZone, place: Vec3) -> Option<(&EdgeZone, f64)> {
        let zones = self
            .refined
            .edge_zones
            .iter()
            .chain(&self.coarse.edge_zones);
        let own = |z: &&EdgeZone| {
            z.edge == zone.edge
                && zone
                    .trace
                    .first()
                    .and_then(|&p| distance(p, &z.trace))
                    .is_some_and(|d| d < zone.width())
        };
        zones
            .filter(|z| z.edge != SingularEdge::JointRim && !own(z))
            .filter_map(|z| Some((z, distance(place, &z.trace)?)))
            .filter(|(_, d)| *d > 0.1 * zone.width())
            .reduce(|a, b| if b.1 < a.1 { b } else { a })
    }
}

fn distance(p: Vec3, trace: &[Vec3]) -> Option<f64> {
    trace.iter().map(|q| norm(sub(p, *q))).reduce(f64::min)
}

/// The surface of a mesh.
struct Surface {
    facets: Vec<(Vec3, Vec3, [Vec3; 3])>,
    index: NearestTriangles,
}

impl Surface {
    fn of(mesh: &TetMesh) -> Surface {
        let facets: Vec<_> = mesh
            .boundary_facets()
            .iter()
            .map(|f| {
                let corners = [f.nodes[0], f.nodes[1], f.nodes[2]];
                (
                    f.centroid,
                    f.normal,
                    corners.map(|n| mesh.nodes[n as usize]),
                )
            })
            .collect();
        let index = NearestTriangles::new(facets.iter().enumerate().map(|(i, f)| (i, f.2)));
        Surface { facets, index }
    }

    /// How thick the wall is whose surface lies within `reach` of `p`, mm: from the middle of a
    /// facet straight in to one that faces it. `None`: at least `limit`.
    fn wall_at(&self, p: Vec3, reach: f64, limit: f64) -> Option<f64> {
        let mut thinnest: Option<f64> = None;
        for i in self.index.within(p, reach) {
            let (from, n, _) = self.facets[i];
            let middle = [0, 1, 2].map(|k| from[k] - 0.5 * limit * n[k]);
            for j in self.index.within(middle, 0.5 * limit) {
                let (centre, normal, [a, b, c]) = self.facets[j];
                let facing = -dot(n, normal);
                if facing < 0.9 {
                    continue;
                }
                let t = dot(sub(centre, from), normal) / facing;
                let hit = [0, 1, 2].map(|k| from[k] - t * n[k]);
                let on = point_triangle_dist2(hit, a, b, c) < 1e-12 * limit * limit;
                if t > 0.0 && t < thinnest.unwrap_or(limit) && on {
                    thinnest = Some(t);
                }
            }
        }
        thinnest
    }
}

/// Whether the infill behind a wall carries more than what is `reported`.
fn infill_too_coarse(refined: &Solution, reported: f64) -> Option<TooCoarse> {
    let e = refined
        .infill_behind_wall
        .filter(|e| e.utilization > SLACK * reported)?;
    let size = e.mesh_size;
    Some(TooCoarse {
        cause: CoarseCause::InfillBehindWall,
        safety_factor: 1.0 / reported,
        location: e.location,
        needed: vec![LocalSize {
            min: e.min.map(|v| v - size),
            max: e.max.map(|v| v + size),
            size,
        }],
    })
}

/// The stress at a hole or rounding with as few edges as gmsh makes is told too low by up to this
/// factor.
const ROUND_PEAK: f64 = 2.0;

/// By how much, at most, where the refined elements are `coarser` times as large as the round needs:
/// no stress rises faster towards an edge than with one over the square root of the distance.
fn missed_at_a_round(coarser: f64) -> f64 {
    coarser.sqrt().clamp(1.0, ROUND_PEAK)
}

/// Whether a round that no size of `settings` reaches ([`Settings::pinned_rounds`]) lies in stressed
/// material: its peak, told by the nodes no further from its edges than its radius, can be above what
/// is `reported`.
fn round_too_coarse(refined: &Solution, settings: &Settings, reported: f64) -> Option<TooCoarse> {
    let near = 0.5 * settings.mesh_size;
    let elements = f64::from(settings.curvature.elements_per_turn.max(1));
    let floor = settings.curvature.min_size_fraction;
    let needs = |radius: f64| TAU * radius / elements / floor;
    let points: Vec<GeomWithData<Vec3, f64>> = settings
        .pinned_rounds()
        .flat_map(|r| r.points.iter().map(|&p| GeomWithData::new(p, r.radius)))
        .collect();
    if points.is_empty() {
        return None;
    }
    let tree = RTree::bulk_load(points);
    let (nodes, factors) = (&refined.field.mesh.nodes, &refined.field.safety_factor);
    let limit = SLACK * reported;
    let mut worst: Option<(f64, Vec3, f64)> = None;
    for (&p, factor) in nodes.iter().zip(factors) {
        if ROUND_PEAK / factor <= limit {
            continue;
        }
        let radius = tree
            .locate_within_distance(p, near * near)
            .filter(|q| norm(sub(*q.geom(), p)) <= q.data)
            .map(|q| q.data)
            .reduce(f64::min);
        if let Some(radius) = radius {
            let coarser = refined.mesh_size / needs(radius);
            let utilization = missed_at_a_round(coarser) / factor;
            if utilization > limit && worst.is_none_or(|w| utilization > w.0) {
                worst = Some((utilization, p, radius));
            }
        }
    }
    let (_, location, radius) = worst?;
    Some(TooCoarse {
        cause: CoarseCause::InnerRound { radius },
        safety_factor: 1.0 / reported,
        location,
        needed: vec![LocalSize {
            min: location,
            max: location,
            size: needs(radius),
        }],
    })
}

/// `pass` without finer boxes, and once more with those `finer` asks for. The first answer stays
/// where the second mesh or its solve is too large. With the smallest base mesh size (mm) of the
/// boxes that the answer comes from.
pub(crate) fn passes<P>(
    mut pass: impl FnMut(&[LocalSize]) -> Result<P, FemError>,
    finer: impl FnOnce(&P) -> Option<Vec<LocalSize>>,
) -> Result<(P, Option<f64>), FemError> {
    let first = pass(&[])?;
    let Some(needed) = finer(&first) else {
        return Ok((first, None));
    };
    match pass(&needed) {
        Err(FemError::ElementCapExceeded { .. } | FemError::Timeout { .. }) => Ok((first, None)),
        second => Ok((second?, smallest(&needed))),
    }
}

fn smallest(boxes: &[LocalSize]) -> Option<f64> {
    boxes.iter().map(|b| b.size).reduce(f64::min)
}

impl TooCoarse {
    /// The base mesh size (mm) that can show every such stress.
    pub fn mesh_size(&self) -> f64 {
        smallest(&self.needed).unwrap_or(f64::NAN)
    }

    /// The boxes to refine in for a refined mesh of a size that can be paid for, and of at most
    /// `cap` tetrahedra, told from the refined meshes there are: the whole model where only that shows how the load goes through it.
    pub(crate) fn within_cap(
        &self,
        refined: &[&TetMesh],
        refinement: f64,
        cap: u64,
    ) -> Option<Vec<LocalSize>> {
        let now: usize = refined.iter().map(|m| m.elements.len()).sum();
        let most = affordable(refined.len(), now as f64, cap);
        let whole = |b: &LocalSize| {
            let mut whole = *b;
            for p in refined.iter().flat_map(|m| &m.nodes) {
                for (k, &v) in p.iter().enumerate() {
                    whole.min[k] = whole.min[k].min(v);
                    whole.max[k] = whole.max[k].max(v);
                }
            }
            whole
        };
        let tries = match self.cause {
            CoarseCause::InfillBehindWall => {
                vec![self.needed.iter().map(whole).collect(), self.needed.clone()]
            }
            CoarseCause::BetweenEdges { .. } => vec![self.needed.clone()],
            CoarseCause::InnerRound { .. } => Vec::new(),
        };
        tries
            .into_iter()
            .find(|boxes| tetrahedra(boxes, refined, refinement) <= most)
    }
}

/// About how many tetrahedra the refined `meshes` have with the base sizes of `boxes` in them.
fn tetrahedra(boxes: &[LocalSize], meshes: &[&TetMesh], refinement: f64) -> f64 {
    let mut total = 0.0;
    for mesh in meshes {
        for e in 0..mesh.elements.len() {
            let c = mesh.centroid(e);
            let sizes = boxes.iter().filter(|b| b.holds(c)).map(|b| b.size);
            total += sizes.reduce(f64::min).map_or(1.0, |size| {
                TETS_PER_BOX * mesh.corner_volume(e).abs() / (refinement * size).powi(3)
            });
        }
    }
    total
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_wall_is_as_thick_as_its_two_faces_are_apart() {
        // The six tetrahedra of a box of 10 × 10 × 2 mm round one diagonal.
        let corner = |i: u32| [(i & 1) * 10, (i >> 1 & 1) * 10, (i >> 2 & 1) * 2].map(f64::from);
        let paths = [[1, 3], [1, 5], [2, 3], [2, 6], [4, 5], [4, 6]];
        let mut mesh = TetMesh {
            nodes: (0..8).map(corner).collect(),
            elements: Vec::new(),
        };
        for [a, b] in paths {
            let mut e = [0u32; 10];
            e[..4].copy_from_slice(&[0, a, b, 7]);
            mesh.elements.push(e);
        }
        let surface = Surface::of(&mesh);
        let middle = [5.0, 5.0, 2.0];
        let wall = surface.wall_at(middle, 1.0, 5.0).unwrap();
        assert!((wall - 2.0).abs() < 1e-9, "{wall} mm");
        assert_eq!(surface.wall_at(middle, 1.0, 1.9), None);
        assert_eq!(surface.wall_at([0.0, 5.0, 1.0], 0.5, 5.0), None);
    }
}
