//! Where two meshes agree on a stress that neither of them can show.

use rayon::prelude::*;
use rstar::primitives::GeomWithData;
use rstar::RTree;

use crate::analysis::{zone_verdicts, Reported, Settings, ZoneVerdict};
use crate::error::FemError;
use crate::geom::{
    cross, dot, norm, point_triangle_dist2, sub, Chains, Nearest, NearestTriangles, Vec3,
};
use crate::material::{level_fraction, Material, PrintModel, SHELL_SAMPLES};
use crate::mesh::{InnerRound, LocalSize, TetMesh};
use crate::solve::{
    interlayer_stress, plane_stress, traction, von_mises, Between, EdgeZone, Limits, SingularEdge,
    Solution,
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

/// What gives a case that is [`TooCoarse`] its safety factor.
#[derive(Debug, Clone, Copy, PartialEq, serde::Serialize, serde::Deserialize)]
pub enum Remedy {
    /// A smaller base mesh size, mm. The refined mesh then has about so many tetrahedra.
    MeshSize { size: f64, tetrahedra: u64 },
    /// [`Limits::spend_cap`] with a cap of so many tetrahedra.
    Tetrahedra(u64),
    /// A longer [`Limits::timeout`].
    Time,
}

/// The two meshes agree, but are too coarse for the stress at `location`.
#[derive(Debug, Clone, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct TooCoarse {
    pub cause: CoarseCause,
    /// The safety factor the meshes agree on. The part's is lower.
    pub safety_factor: f64,
    /// Whether it is no lower than the stress they show asks for: not where that shrank with the
    /// finer mesh, or was read in a web that has no room for it.
    pub settled: bool,
    /// Stress / strength at `location`: what it is at least, at a round what it can be.
    pub utilization: f64,
    pub location: Vec3,
    /// The base mesh sizes (mm) that can show such stresses, and the boxes they are needed in.
    pub needed: Vec<LocalSize>,
    pub remedy: Remedy,
}

/// How far an [`Estimate`] may exceed what is reported.
const SLACK: f64 = 1.1;

/// How many tetrahedra a finer refined mesh of `bodies` may have where the one there is has `now`:
/// twice as many, or as many as take seconds anyway. A single part takes one linear solve, an
/// assembly in contact dozens.
pub(crate) fn affordable(bodies: usize, now: f64, limits: &Limits) -> f64 {
    let cap = limits.element_cap as f64;
    let small = if bodies == 1 { 150_000.0 } else { 10_000.0 };
    if limits.spend_cap {
        cap
    } else {
        f64::max(small, 2.0 * now).min(cap)
    }
}

/// Tetrahedra per `size³` of a finer box, with those on the way to the larger ones round it.
const TETS_PER_BOX: f64 = 6.0;

/// At least, and at most, so many tetrahedra lie round a hole or rounding for each element along it.
pub(crate) const ROUND_TETS_PER_ROW: [f64; 2] = [10.0, 300.0];

/// Tetrahedra per triangle of the surface.
pub(crate) const TETS_PER_TRIANGLE: f64 = 10.0;

/// The shear beside a stiff wall is told too high by up to this factor's inverse.
const SHEAR_SHARE: f64 = 0.5;

/// An element holding wall and infill has the mean stiffness of both. Where the load goes through
/// the one into the other, the infill's stress is not that mean's: it is the stress on the wall's
/// plane over the infill's own stiffness. Told for infill that is held sideways, which is the
/// least it can be. Elements at two walls (which carry the load past the infill) are left out, and
/// those with every corner in an edge zone, and those that are small enough for the wall and lie
/// beside an element of infill only: that one shows the stress.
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
    let surface = Surface::of_mesh(mesh);
    let walls = walls_before_infill(mesh, levels, &surface, print.shell_depth());
    let around = mean_around_nodes(mesh, ip_stress);
    let depth = print.shell_depth();
    let mut beside_infill = vec![false; mesh.nodes.len()];
    for (ids, _) in mesh.elements.iter().zip(levels).filter(|(_, &l)| l == 0) {
        ids.iter().for_each(|&n| beside_infill[n as usize] = true);
    }
    // A body without edge zones has no entry at all.
    let zoned = |n: u32| in_zone.get(n as usize).copied().unwrap_or(false);
    let sideways = material.poisson_ratio / (1.0 - material.poisson_ratio);
    let found: Vec<(f64, Vec3, f64)> = (0..mesh.elements.len())
        .into_par_iter()
        .filter_map(|e| {
            let wall = walls[e]?;
            let ids = &mesh.elements[e][..4];
            if ids.iter().all(|&n| zoned(n)) {
                return None;
            }
            let c = mesh.centroid(e);
            let n = surface.facets[wall.id].1;
            // The edge of a regular tetrahedron of this volume.
            let edge = (6.0 * 2f64.sqrt() * mesh.corner_volume(e).abs()).cbrt();
            let shown = ids.iter().any(|&n| beside_infill[n as usize]);
            let shown = shown && edge <= print.resolving_mesh_size();
            if shown || surface.has_two_walls(c, depth + mesh.reach(e), n) {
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
            let faces = |i: usize| dot(surface.facets[i].1, n) < -0.9;
            let opposite = surface.index.nearest_of(c, 4.0 * depth, faces);
            let infill = opposite.map(|o| o.distance + wall.distance - 2.0 * depth);
            Some((
                pressed.max(SHEAR_SHARE * utilization(shear)),
                c,
                infill.unwrap_or(f64::INFINITY),
            ))
        })
        .collect();
    let &(_, _, infill) = found.iter().reduce(|a, b| if b.0 > a.0 { b } else { a })?;
    let size = depth.min(infill).max(0.1 * depth);
    let found: Vec<(f64, Vec3)> = found.into_iter().map(|(u, c, _)| (u, c)).collect();
    Estimate::of(&found, size)
}

/// Of each element that holds wall and infill, the wall: where its middle lies in the infill, or no
/// element beside it has its middle there. What the others say of the load is said nearer to the
/// infill.
fn walls_before_infill(
    mesh: &TetMesh,
    levels: &[u8],
    surface: &Surface,
    depth: f64,
) -> Vec<Option<Nearest>> {
    let nearest = |e: usize| {
        surface
            .index
            .nearest(mesh.centroid(e), depth + mesh.reach(e))
    };
    let mixed = |e: usize| (1..SHELL_SAMPLES).contains(&usize::from(levels[e]));
    let mut walls: Vec<Option<Nearest>> = (0..mesh.elements.len())
        .into_par_iter()
        .map(|e| mixed(e).then(|| nearest(e)).flatten())
        .collect();
    let in_infill = |w: &Option<Nearest>| w.is_some_and(|w| w.distance > depth);
    let mut told = vec![false; mesh.nodes.len()];
    for (e, w) in walls.iter().enumerate() {
        if levels[e] == 0 || in_infill(w) {
            let ids = &mesh.elements[e][..4];
            ids.iter().for_each(|&n| told[n as usize] = true);
        }
    }
    for (e, w) in walls.iter_mut().enumerate() {
        if !in_infill(w) && mesh.elements[e][..4].iter().any(|&n| told[n as usize]) {
            *w = None;
        }
    }
    walls
}

/// The work that the load does on a body, and how much more it would do on it: infill behind a wall
/// that is pressed or pulled takes up more on its own than in elements that have the mean stiffness of
/// both. Twice that, N mm.
pub(crate) fn work_and_more(told: &Solution, material: &Material, print: &PrintModel) -> [f64; 2] {
    let field = &told.field;
    let mesh = &field.mesh;
    let share = |e: usize| level_fraction(field.shell_level[e]);
    let nu = material.poisson_ratio;
    let (shear, bulk) = (0.5 / (1.0 + nu), nu / ((1.0 + nu) * (1.0 - 2.0 * nu)));
    // The stress of each element, and the stress times the strain.
    let each: Vec<([f64; 6], f64)> = (0..mesh.elements.len())
        .into_par_iter()
        .map(|e| {
            let ids = &mesh.elements[e][..4];
            let [p0, p1, p2, p3] = [0, 1, 2, 3].map(|i| mesh.nodes[ids[i] as usize]);
            let [u0, u1, u2, u3] = [0, 1, 2, 3].map(|i| field.displacement[ids[i] as usize]);
            let (a, b, c) = (sub(p1, p0), sub(p2, p0), sub(p3, p0));
            // How the displacement changes along each axis.
            let ways = [cross(b, c), cross(c, a), cross(a, b)];
            let moved = [sub(u1, u0), sub(u2, u0), sub(u3, u0)];
            let slope = |i: usize, j: usize| -> f64 {
                let along = (0..3).map(|k| moved[k][i] * ways[k][j]).sum::<f64>();
                along / dot(a, ways[0])
            };
            let strain = |i: usize, j: usize| 0.5 * (slope(i, j) + slope(j, i));
            let grows = bulk * (slope(0, 0) + slope(1, 1) + slope(2, 2));
            let modulus = material.youngs_modulus * print.stiffness_ratio(share(e));
            let pairs = [(0, 0), (1, 1), (2, 2), (0, 1), (0, 2), (1, 2)];
            let stress = pairs.map(|(i, j)| {
                let own = if i == j { grows } else { 0.0 };
                modulus * (2.0 * shear * strain(i, j) + own)
            });
            let work = pairs.iter().zip(&stress).map(|(&(i, j), s)| {
                let both = if i == j { 1.0 } else { 2.0 };
                both * s * strain(i, j)
            });
            (stress, work.sum())
        })
        .collect();
    let stress: Vec<[[f64; 6]; 4]> = each.iter().map(|(s, _)| [*s; 4]).collect();
    let around = mean_around_nodes(mesh, &stress);
    let surface = Surface::of_mesh(mesh);
    let (ratio, depth) = (print.infill_ratio(), print.shell_depth());
    // Stress over strain of what is held sideways.
    let held = material.youngs_modulus * (2.0 * shear + bulk);
    let walls = walls_before_infill(mesh, &field.shell_level, &surface, depth);
    let works: Vec<[f64; 2]> = (0..mesh.elements.len())
        .into_par_iter()
        .map(|e| {
            let volume = mesh.corner_volume(e).abs();
            let work = volume * each[e].1;
            let phi = share(e);
            let c = mesh.centroid(e);
            let wall = walls[e].map(|w| surface.facets[w.id].1);
            let wall = wall.filter(|&n| !surface.has_two_walls(c, depth + mesh.reach(e), n));
            let Some(n) = wall else {
                return [work, 0.0];
            };
            let across = |&id: &u32| dot(traction(&around[id as usize], n), n);
            let pressed = mesh.elements[e][..4].iter().map(across).sum::<f64>() / 4.0;
            let softer = (1.0 - phi) * (1.0 / ratio - 1.0 / print.stiffness_ratio(phi));
            [work, volume * pressed.powi(2) / held * softer]
        })
        .collect();
    works
        .into_iter()
        .fold([0.0; 2], |a, b| [a[0] + b[0], a[1] + b[1]])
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
    /// See [`InnerRound::body`].
    pub body: usize,
    pub coarse: &'a Solution,
    pub refined: &'a Solution,
    pub told: &'a Reported,
    pub reported: f64,
    /// See [`TooCoarse::settled`].
    pub settled: bool,
    pub settings: &'a Settings,
    pub finer: &'a [LocalSize],
}

impl Agreed<'_> {
    /// Where the meshes show less than they have to, for each cause once.
    pub(crate) fn too_coarse(&self) -> Vec<TooCoarse> {
        let infill = self.infill_too_coarse();
        let found = [infill, self.round_too_coarse(), self.between_edges()];
        found.into_iter().flatten().collect()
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
    /// the zone carries; and where such a zone governs in a wall that the refined mesh has fewer than
    /// two elements for. Two stretches of one edge that face each other are two edges, too. The rims
    /// of an assembly's joints are left out: they lie side by side in solid material, and what a
    /// contact presses there is told by the joint.
    fn between_edges(&self) -> Option<TooCoarse> {
        let verdicts = zone_verdicts(
            self.coarse,
            self.refined,
            self.settings.convergence.stress_tolerance,
        );
        let surface = Surface::of(self.refined);
        let limit = SLACK * self.reported;
        let mut found: Vec<(f64, f64, LocalSize, Vec3)> = Vec::new();
        let singular = |v: &&ZoneVerdict<'_>| v.singular && v.edge != SingularEdge::JointRim;
        for v in verdicts.iter().filter(singular) {
            // Of both meshes the one that shows less.
            let between = v.levels.iter().filter_map(|z| z.between);
            let between = between
                .min_by(|a, b| a.held.utilization.total_cmp(&b.held.utilization))
                .filter(|b| b.held.utilization > limit);
            if let Some(b) = between {
                let needed = self.room_between(b, &surface);
                found.push((b.held.utilization, b.gap, needed, b.held.location));
            }
            let Some(zone) = v.levels.first() else {
                continue;
            };
            // Of both meshes the one that shows less, here too.
            let on_both = |of: fn(&EdgeZone) -> Option<Estimate>| {
                let levels: Option<Vec<Estimate>> = v.levels.iter().map(|z| of(z)).collect();
                let weaker = |a: &Estimate, b: &Estimate| a.utilization.total_cmp(&b.utilization);
                levels?.into_iter().min_by(weaker)
            };
            let Some(held) = on_both(|z| z.held) else {
                continue;
            };
            let hidden = on_both(|z| z.hidden).filter(|e| e.utilization > limit);
            let half_read = || 2.0 * held.utilization > limit && self.half_read(v, held, &surface);
            if let Some(e) = hidden.or_else(|| half_read().then_some(held)) {
                // Finer along the whole stretch, or the coarse mesh beside the box is read there.
                let (gap, needed) = self.room(zone, held, e.location, &surface);
                found.push((e.utilization, gap, needed, e.location));
            }
        }
        let governs = self.governing_in_a_thin_wall(&verdicts, &surface);
        let settled = self.settled && governs.is_none();
        if let Some((zone, held, place)) = governs {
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
            settled,
            utilization: worst.0,
            location: worst.3,
            needed: found.into_iter().map(|f| f.2).collect(),
            remedy: Remedy::Time,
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
        let Some((_, next)) = self.next_edge(zone, place, surface) else {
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
        let next = self.next_edge(zone, place, surface);
        let gap = own + next.map_or(own, |(_, d)| d);
        let size = self.size_between(gap, place, surface);
        let mut min: Vec3 = std::array::from_fn(|k| held.min[k].min(place[k]));
        let mut max: Vec3 = std::array::from_fn(|k| held.max[k].max(place[k]));
        if let Some(there) = next.and_then(|(there, _)| there) {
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

    /// Room for six zones between edges that are `gap` apart, and three elements in the wall there.
    fn size_between(&self, gap: f64, place: Vec3, surface: &Surface) -> f64 {
        let reach = self.settings.convergence.refinement * self.size_at(place);
        let wall = surface.wall_at(place, reach, 3.0 * self.settings.mesh_size);
        wall.map_or(f64::INFINITY, |t| t / 3.0).min(gap / 6.0)
    }

    /// The mesh for a stress half-way between two edges, with both in it: under a clamp, where there
    /// is nothing else to read, two zones on each side of it.
    fn room_between(&self, b: Between, surface: &Surface) -> LocalSize {
        let place = b.held.location;
        let size = match surface.opposite_edge(place, b.gap) {
            Some(_) => self.size_between(b.gap, place, surface),
            None => b.gap / 4.0,
        };
        let border = 0.5 * b.gap + 3.0 * size;
        LocalSize {
            min: b.held.min.map(|v| v - border),
            max: b.held.max.map(|v| v + border),
            size,
        }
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
        let near = self.next_edge(zone, place, surface)?.1 < 3.0 * size;
        let thin = 2.0 * self.settings.convergence.refinement * size;
        (governs && near && surface.wall_at(place, 0.5 * thin, thin).is_some())
            .then_some((*zone, zone.held?, place))
    }

    /// The other clamped or sharp edge that is nearest to `place`, of those that do not meet there, or
    /// the stretch of the same one on the other side of it: what is held there, and how far that is,
    /// mm.
    fn next_edge(
        &self,
        zone: &EdgeZone,
        place: Vec3,
        surface: &Surface,
    ) -> Option<(Option<Estimate>, f64)> {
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
        let others: Vec<&EdgeZone> = zones
            .filter(|z| z.edge != SingularEdge::JointRim && !own(z))
            .collect();
        // Five sizes: the most that `half_read` asks for.
        let opposite = surface.opposite_edge(place, 5.0 * self.size_at(place));
        let opposite = opposite.filter(|&b| {
            let to_others = others.iter().filter_map(|z| distance(b, &z.trace));
            let to_own = distance(b, &zone.trace).unwrap_or(f64::INFINITY);
            to_own < to_others.fold(f64::INFINITY, f64::min)
        });
        others
            .iter()
            .filter_map(|z| Some((z.held, distance(place, &z.trace)?)))
            .filter(|(_, d)| *d > 0.1 * zone.width())
            .chain(opposite.map(|b| (zone.held, norm(sub(b, place)))))
            .reduce(|a, b| if b.1 < a.1 { b } else { a })
    }

    /// Whether the infill behind a wall carries more than what is reported.
    fn infill_too_coarse(&self) -> Option<TooCoarse> {
        let infill = self.refined.infill_behind_wall;
        let e = infill.filter(|e| e.utilization > SLACK * self.reported)?;
        let size = e.mesh_size;
        Some(TooCoarse {
            cause: CoarseCause::InfillBehindWall,
            safety_factor: 1.0 / self.reported,
            settled: self.settled,
            utilization: e.utilization,
            location: e.location,
            needed: vec![LocalSize {
                min: e.min.map(|v| v - size),
                max: e.max.map(|v| v + size),
                size,
            }],
            remedy: Remedy::Time,
        })
    }

    /// Whether a round that no size of the meshes reaches ([`Settings::pinned_rounds`]) lies in
    /// stressed material: its peak, told by the nodes no further from its edges than its radius, can
    /// be above what is reported.
    fn round_too_coarse(&self) -> Option<TooCoarse> {
        let settings = self.settings;
        let near = 0.5 * settings.mesh_size;
        // Of the refined mesh.
        let floor = settings.floor(settings.convergence.refinement, self.finer);
        let pinned: Vec<&InnerRound> = settings
            .pinned_rounds(self.finer)
            .filter(|r| r.body == self.body)
            .collect();
        if pinned.is_empty() {
            return None;
        }
        let points = pinned
            .iter()
            .flat_map(|r| r.points.iter().map(|&p| GeomWithData::new(p, r.radius)));
        let tree: RTree<GeomWithData<Vec3, f64>> = RTree::bulk_load(points.collect());
        let field = &self.refined.field;
        let limit = SLACK * self.reported;
        let mut worst: Option<(f64, Vec3, f64)> = None;
        for (&p, factor) in field.mesh.nodes.iter().zip(&field.safety_factor) {
            if ROUND_PEAK / factor <= limit {
                continue;
            }
            let radius = tree
                .locate_within_distance(p, near * near)
                .filter(|q| norm(sub(*q.geom(), p)) <= q.data)
                .map(|q| q.data)
                .reduce(f64::min);
            if let Some(radius) = radius {
                let coarser = floor / settings.size_of_round(radius);
                let utilization = missed_at_a_round(coarser) / factor;
                if utilization > limit && worst.is_none_or(|w| utilization > w.0) {
                    worst = Some((utilization, p, radius));
                }
            }
        }
        let (utilization, location, radius) = worst?;
        Some(TooCoarse {
            cause: CoarseCause::InnerRound { radius },
            safety_factor: 1.0 / self.reported,
            settled: self.settled,
            utilization,
            location,
            needed: vec![LocalSize {
                min: location,
                max: location,
                size: settings.size_of_round(radius) / settings.curvature.min_size_fraction,
            }],
            remedy: Remedy::Time,
        })
    }
}

fn distance(p: Vec3, trace: &[Vec3]) -> Option<f64> {
    trace.iter().map(|q| norm(sub(p, *q))).reduce(f64::min)
}

/// The surface of a mesh, with its clamped and sharp edges.
struct Surface {
    facets: Vec<(Vec3, Vec3, [Vec3; 3])>,
    index: NearestTriangles,
    /// Whether a facet has no node that moves.
    clamped: Vec<bool>,
    edges: Chains,
}

impl Surface {
    fn of(solution: &Solution) -> Surface {
        let field = &solution.field;
        let still = |n: &u32| field.displacement.get(*n as usize) == Some(&[0.0; 3]);
        let facets = field.mesh.boundary_facets();
        let clamped = facets.iter().map(|f| f.nodes.iter().all(still)).collect();
        Surface {
            clamped,
            edges: Chains::new(&field.edges),
            ..Surface::of_mesh(&field.mesh)
        }
    }

    fn of_mesh(mesh: &TetMesh) -> Surface {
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
        Surface {
            clamped: Vec::new(),
            edges: Chains::new(&[]),
            facets,
            index,
        }
    }

    /// Whether walls that do not run along the one with the normal `n` lie within `reach` of `p`: the
    /// load goes past the infill there.
    fn has_two_walls(&self, p: Vec3, reach: f64, n: Vec3) -> bool {
        let mut near = self.index.within(p, reach).into_iter();
        near.any(|i| dot(self.facets[i].1, n).abs() < 0.9)
    }

    /// The nearest point of the edge on the other side of `p`, seen from the nearest one, where both are
    /// within `reach` and no clamp lies between them.
    fn opposite_edge(&self, p: Vec3, reach: f64) -> Option<Vec3> {
        let [a, b] = self.edges.on_both_sides(p, reach, f64::INFINITY)?;
        let gap = norm(sub(b, a));
        let middle = [0, 1, 2].map(|k| 0.5 * (a[k] + b[k]));
        let between = self.index.nearest(middle, 0.5 * gap);
        let clamp = between.is_some_and(|t| self.clamped.get(t.id) == Some(&true));
        let beside = norm(sub(a, p)) < 0.02 * gap;
        (!clamp && !beside).then_some(b)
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

/// The stress at a hole or rounding with as few edges as gmsh makes is told too low by up to this
/// factor.
const ROUND_PEAK: f64 = 2.0;

/// By how much, at most, where the refined elements are `coarser` times as large as the round needs:
/// no stress rises faster towards an edge than with one over the square root of the distance.
fn missed_at_a_round(coarser: f64) -> f64 {
    coarser.sqrt().clamp(1.0, ROUND_PEAK)
}

pub(crate) struct Passed<P> {
    pub answer: P,
    /// The smallest base mesh size of the boxes that the answer comes from, mm.
    pub finer: Option<f64>,
    /// What the finer pass ended with. The answer is the first one's then.
    pub stopped: Option<FemError>,
}

impl<P> Passed<P> {
    /// Whether the answer is one that more time changes.
    pub(crate) fn out_of_time(&self, rounds: &Rounds) -> bool {
        rounds.timed_out || matches!(self.stopped, Some(FemError::Timeout { .. }))
    }
}

/// `pass` without finer boxes, and once more with those `finer` asks for. The first answer stays
/// where the second mesh is too large, or there is no time for it.
pub(crate) fn passes<P>(
    mut pass: impl FnMut(&[LocalSize]) -> Result<P, FemError>,
    finer: impl FnOnce(&P) -> Option<Vec<LocalSize>>,
) -> Result<Passed<P>, FemError> {
    let first = pass(&[])?;
    let alone = |answer, stopped| Passed {
        answer,
        finer: None,
        stopped,
    };
    let Some(needed) = finer(&first) else {
        return Ok(alone(first, None));
    };
    match pass(&needed) {
        Err(e @ (FemError::ElementCapExceeded { .. } | FemError::Timeout { .. })) => {
            Ok(alone(first, Some(e)))
        }
        second => Ok(Passed {
            answer: second?,
            finer: smallest(&needed),
            stopped: None,
        }),
    }
}

/// What came of [`Settings::with_small_rounds`].
#[derive(Default)]
pub(crate) struct Rounds {
    /// Those settings, where the refined mesh with them can be paid for.
    pub resolved: Option<Settings>,
    /// About how many tetrahedra it has otherwise.
    pub tetrahedra: Option<u64>,
    pub timed_out: bool,
    /// The base mesh of a single part without them, where it was made and is the one to solve.
    pub plain: Option<(TetMesh, std::time::Duration)>,
}

fn smallest(boxes: &[LocalSize]) -> Option<f64> {
    boxes.iter().map(|b| b.size).reduce(f64::min)
}

/// `n` with two digits, rounded up.
pub(crate) fn about(n: f64) -> u64 {
    let digit = 10f64.powf((n.max(1.0).log10().floor() - 1.0).max(0.0));
    ((n / digit).ceil() * digit) as u64
}

/// Two solved levels and what they say.
pub(crate) struct Levels<S, C> {
    pub coarse: S,
    pub refined: S,
    pub convergence: C,
    /// Where they show less than they have to, with the body that is in.
    pub places: Vec<(usize, TooCoarse)>,
    /// See [`crate::Analysis::deflects_more`].
    pub deflects_more: bool,
}

/// [`Levels::places`] with the refined meshes of all bodies.
pub(crate) struct Found<'a> {
    pub places: &'a [(usize, TooCoarse)],
    pub refined: Vec<&'a TetMesh>,
    pub settings: &'a Settings,
}

impl Found<'_> {
    fn boxes(&self, infill: bool) -> impl Iterator<Item = (usize, LocalSize)> + '_ {
        let of = move |t: &TooCoarse| match t.cause {
            CoarseCause::InfillBehindWall => infill,
            CoarseCause::BetweenEdges { .. } => !infill,
            CoarseCause::InnerRound { .. } => false,
        };
        let places = self.places.iter().filter(move |(_, t)| of(t));
        places.flat_map(|(body, t)| t.needed.iter().map(|&b| (*body, b)))
    }

    /// `b` round the whole body: only that shows how a load goes through walls and infill.
    fn whole(&self, body: usize, mut b: LocalSize) -> LocalSize {
        for p in self.refined.get(body).into_iter().flat_map(|m| &m.nodes) {
            for (k, &v) in p.iter().enumerate() {
                b.min[k] = b.min[k].min(v);
                b.max[k] = b.max[k].max(v);
            }
        }
        b
    }

    /// The boxes to refine in for a refined mesh that can be paid for, told from those there are.
    /// `None` also where a round is found: no box makes it finer.
    pub(crate) fn finer(&self) -> Option<Vec<LocalSize>> {
        let round = |(_, t): &(usize, TooCoarse)| matches!(t.cause, CoarseCause::InnerRound { .. });
        if self.places.iter().any(round) {
            return None;
        }
        let now: usize = self.refined.iter().map(|m| m.elements.len()).sum();
        let most = affordable(self.refined.len(), now as f64, &self.settings.limits);
        let whole = || self.boxes(true).map(|(body, b)| self.whole(body, b));
        let infill = || self.boxes(true).map(|(_, b)| b);
        let edges = || self.boxes(false).map(|(_, b)| b);
        let tries: [Vec<LocalSize>; 4] = [
            whole().chain(edges()).collect(),
            infill().chain(edges()).collect(),
            whole().collect(),
            infill().collect(),
        ];
        tries
            .into_iter()
            .find(|boxes| !boxes.is_empty() && self.tetrahedra(boxes) <= most)
    }

    fn tetrahedra(&self, boxes: &[LocalSize]) -> f64 {
        tetrahedra(boxes, &self.refined, self.settings.convergence.refinement)
    }

    /// The place that the answer names, whatever the order of the bodies: infill first, as it makes
    /// the deflection too low as well, then rounds, then edges, each the one with the most stress.
    pub(crate) fn worst<P>(
        &self,
        rounds: &Rounds,
        passed: &Passed<P>,
    ) -> Option<(usize, TooCoarse)> {
        let rank = |t: &TooCoarse| match t.cause {
            CoarseCause::InfillBehindWall => 0,
            CoarseCause::InnerRound { .. } => 1,
            CoarseCause::BetweenEdges { .. } => 2,
        };
        let before = |a: &TooCoarse, b: &TooCoarse| {
            rank(a)
                .cmp(&rank(b))
                .then(b.utilization.total_cmp(&a.utilization))
        };
        let (body, worst) = self.places.iter().min_by(|a, b| before(&a.1, &b.1))?;
        let remedy = self.remedy(*body, worst, rounds, passed);
        Some((
            *body,
            TooCoarse {
                remedy,
                settled: self.places.iter().all(|(_, t)| t.settled),
                ..worst.clone()
            },
        ))
    }

    fn remedy<P>(&self, body: usize, t: &TooCoarse, rounds: &Rounds, passed: &Passed<P>) -> Remedy {
        // More than estimated: the mesh has to stay below this.
        let enough = |n: f64| Remedy::Tetrahedra(about(1.5 * n));
        let round = matches!(t.cause, CoarseCause::InnerRound { .. });
        match (&passed.stopped, rounds.tetrahedra) {
            _ if round && rounds.timed_out => Remedy::Time,
            (_, Some(n)) if round => Remedy::Tetrahedra(about(n as f64)),
            (Some(FemError::Timeout { .. }), _) if !round => Remedy::Time,
            (Some(FemError::ElementCapExceeded { count, .. }), _) if !round => {
                enough(*count as f64)
            }
            (None, _) if !round && passed.finer.is_none() => {
                let infill = t.cause == CoarseCause::InfillBehindWall;
                let whole = |b: &LocalSize| self.whole(body, *b);
                let boxes: Vec<LocalSize> = match infill {
                    true => t.needed.iter().map(whole).collect(),
                    false => t.needed.clone(),
                };
                enough(self.tetrahedra(&boxes))
            }
            _ => {
                let size = t.mesh_size();
                let refined = size * self.settings.convergence.refinement;
                let volume = self.refined.iter().map(|m| m.volume()).sum();
                Remedy::mesh_size(size, refined, volume)
            }
        }
    }
}

impl Remedy {
    /// `refined`: the size of the refined mesh, mm. `volume`: of the model, mm³.
    pub fn mesh_size(size: f64, refined: f64, volume: f64) -> Remedy {
        let digit = 10f64.powi(size.max(f64::MIN_POSITIVE).log10().floor() as i32 - 2);
        Remedy::MeshSize {
            // Three digits, rounded down.
            size: ((size / digit).floor() / (1.0 / digit).round()).min(size),
            tetrahedra: about(TETS_PER_BOX * volume / refined.powi(3)),
        }
    }
}

impl TooCoarse {
    /// The base mesh size (mm) that can show every such stress.
    fn mesh_size(&self) -> f64 {
        smallest(&self.needed).unwrap_or(f64::NAN)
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
    fn an_answer_that_more_time_changes_is_told_from_one_that_the_cap_decides() {
        let there = LocalSize {
            min: [0.0; 3],
            max: [1.0; 3],
            size: 0.5,
        };
        // The first pass answers 1, the finer one ends with `error`.
        let ends_with = |error: FemError| {
            let pass = |finer: &[LocalSize]| match finer {
                [] => Ok(1),
                _ => Err(error.clone()),
            };
            passes(pass, |_| Some(vec![there])).unwrap()
        };
        let timeout = ends_with(FemError::Timeout {
            stage: crate::error::Stage::Solve,
            limit: std::time::Duration::from_secs(1),
        });
        let cap = ends_with(FemError::ElementCapExceeded {
            count: 2,
            cap: 1,
            estimated: false,
        });
        assert_eq!((timeout.answer, cap.answer), (1, 1));
        assert!(timeout.out_of_time(&Rounds::default()));
        assert!(!cap.out_of_time(&Rounds::default()));
        let no_time_to_count = Rounds {
            timed_out: true,
            ..Rounds::default()
        };
        assert!(cap.out_of_time(&no_time_to_count));
    }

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
        let surface = Surface::of_mesh(&mesh);
        let middle = [5.0, 5.0, 2.0];
        let wall = surface.wall_at(middle, 1.0, 5.0).unwrap();
        assert!((wall - 2.0).abs() < 1e-9, "{wall} mm");
        assert_eq!(surface.wall_at(middle, 1.0, 1.9), None);
        assert_eq!(surface.wall_at([0.0, 5.0, 1.0], 0.5, 5.0), None);
    }
}
