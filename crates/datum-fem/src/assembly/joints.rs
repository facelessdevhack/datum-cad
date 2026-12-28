//! The joints of an assembly: where the exact surfaces of two bodies face each other within
//! the contact distance, and whether a mesh has them.

use std::collections::BTreeMap;

use super::{
    bbox_of, closed_gap, equilibrium, root, AssemblyProblem, Body, Fastener, FastenerKind, Model,
    OPPOSED_COS,
};
use crate::error::FemError;
use crate::geom::{add, closest_on_triangle, cross, dot, norm, scale, sub, NearestTriangles, Vec3};
use crate::mesh::LocalSize;

/// A joint narrower than one element is meshed with this many across its width.
pub const JOINT_ELEMENTS_ACROSS: f64 = 3.0;

/// A longer joint keeps the mesh size of its surroundings, which bounds the elements it costs.
pub const JOINT_ELEMENTS_ALONG: f64 = 30.0;

/// A joint's area on a mesh is off its exact area by at most half the joint's outline times
/// the element size, and never by more than this share.
pub const JOINT_AREA_TOLERANCE: f64 = 0.5;

/// Places of one joint nearer than this are one place, mm.
const SAME_PLACE: f64 = 0.01;

/// A play of exactly the closed gap is one, whatever its last digits are, mm.
pub(super) const ROUNDING: f64 = 1e-6;

/// Faces with at most this share of the closed gap between them touch in the design, however
/// far the triangles of a curved face are off it.
const SURELY_CLOSED: f64 = 0.8;

/// A place touches in the design when at least this share of its area does: a round face that
/// is just the closed gap away does so along a line.
const TOUCHING_SHARE: f64 = 0.01;

pub(super) type Triangle = [Vec3; 3];

/// The part of a facet of `b` that lies over a facet of `a` within the contact distance.
pub(super) struct Overlap {
    pub(super) a: usize,
    pub(super) b: usize,
    pub(super) polygon: Vec<Vec3>,
    pub(super) area: f64,
}

/// An interface on one mesh.
#[derive(Default)]
pub(super) struct OnMesh {
    /// The centre and the area of each overlap of two facets, mm and mm².
    overlaps: Vec<(Vec3, f64)>,
    pub(super) area: f64,
    pub(super) exact_area: f64,
    pub(super) closed_area: f64,
    pub(super) gap_missed: bool,
}

impl OnMesh {
    pub(super) fn new(overlaps: Vec<Overlap>) -> OnMesh {
        OnMesh {
            overlaps: overlaps
                .iter()
                .map(|o| (centre(&o.polygon), o.area))
                .collect(),
            ..OnMesh::default()
        }
    }
}

/// One connected place where two bodies face each other in the geometry.
pub(crate) struct Place {
    a: usize,
    b: usize,
    area: f64,
    closed: f64,
    surely_closed: bool,
    min: Vec3,
    max: Vec3,
    polygons: Vec<Vec<Vec3>>,
}

impl Place {
    /// The two larger extents of its box, mm.
    fn extents(&self) -> [f64; 2] {
        let mut e = [0, 1, 2].map(|k| self.max[k] - self.min[k]);
        e.sort_by(|x, y| y.total_cmp(x));
        [e[0], e[1]]
    }

    /// The element size that puts [`JOINT_ELEMENTS_ACROSS`] elements across it, mm.
    fn size(&self) -> f64 {
        self.extents()[1] / JOINT_ELEMENTS_ACROSS
    }

    fn centre(&self) -> Vec3 {
        scale(add(self.min, self.max), 0.5)
    }

    fn touches(&self) -> bool {
        self.closed >= TOUCHING_SHARE * self.area
    }

    /// Whether `found` mm² of it are all of it on a mesh with elements of `h` mm here.
    fn fits(&self, found: f64, h: f64) -> bool {
        let [long, wide] = self.extents();
        let tolerance = (h * (long + wide)).min(JOINT_AREA_TOLERANCE * self.area);
        (found - self.area).abs() <= tolerance
    }

    /// The place meshed with elements of `size` mm; `None` when that is too many of them.
    fn refined(&self, size: f64) -> Option<LocalSize> {
        (self.extents()[0] < JOINT_ELEMENTS_ALONG * size).then(|| around(self.min, self.max, size))
    }

    fn under_resolved(&self, problem: &AssemblyProblem<'_>, found: f64, h: f64) -> FemError {
        let [a, b] = [self.a, self.b].map(|i| problem.bodies[i].name);
        FemError::JointUnderResolved {
            joint: format!("the joint between `{a}` and `{b}`"),
            exact_area: Some(self.area),
            found_area: found,
            location: self.centre(),
            mesh_size: h,
            needed: finer(self.size(), h),
            refine: Vec::new(),
        }
    }
}

/// Elements of `size` mm in a box and round it.
fn around(min: Vec3, max: Vec3, size: f64) -> LocalSize {
    LocalSize {
        min: min.map(|x| x - size),
        max: max.map(|x| x + size),
        size,
    }
}

/// `size` where it is finer than `h`, else half of `h`, mm.
fn finer(size: f64, h: f64) -> f64 {
    if size < h {
        size
    } else {
        0.5 * h
    }
}

fn centre(polygon: &[Vec3]) -> Vec3 {
    let sum = polygon.iter().fold([0.0; 3], |s, &p| add(s, p));
    scale(sum, 1.0 / polygon.len().max(1) as f64)
}

fn normal(t: &Triangle) -> Option<Vec3> {
    let n = cross(sub(t[1], t[0]), sub(t[2], t[0]));
    let length = norm(n);
    (length > 0.0 && length.is_finite()).then(|| scale(n, 1.0 / length))
}

/// The part of the convex polygon where `side`, linear in space, is not negative.
fn clip(polygon: &[Vec3], side: impl Fn(Vec3) -> f64) -> Vec<Vec3> {
    let mut out = Vec::with_capacity(polygon.len() + 1);
    for (k, &p) in polygon.iter().enumerate() {
        let q = polygon[(k + 1) % polygon.len()];
        let (sp, sq) = (side(p), side(q));
        if sp >= 0.0 {
            out.push(p);
        }
        if (sp >= 0.0) != (sq >= 0.0) {
            out.push(add(p, scale(sub(q, p), sp / (sp - sq))));
        }
    }
    out
}

fn area(polygon: &[Vec3]) -> f64 {
    let Some((&first, rest)) = polygon.split_first() else {
        return 0.0;
    };
    let twice = rest.windows(2).fold([0.0; 3], |s, w| {
        add(s, cross(sub(w[0], first), sub(w[1], first)))
    });
    0.5 * norm(twice)
}

/// Every part of a triangle of `b` that faces one of `a` within `distance` (normals opposed
/// as [`OPPOSED_COS`] says, and nothing else of `a` nearer).
pub(super) fn overlaps(a: &[Triangle], b: &[Triangle], distance: f64) -> Vec<Overlap> {
    let index = NearestTriangles::new(a.iter().copied().enumerate());
    let mut out = Vec::new();
    for (ib, tb) in b.iter().enumerate() {
        let (Some(nb), Some((lo, hi))) = (normal(tb), bbox_of(tb.iter().copied())) else {
            continue;
        };
        let smallest = 1e-9 * area(tb);
        for ia in index.near(lo, hi, distance) {
            let ta = &a[ia];
            let Some(na) = normal(ta).filter(|na| dot(*na, nb) <= -OPPOSED_COS) else {
                continue;
            };
            let gap = |p: Vec3| dot(sub(p, ta[0]), na);
            let mut polygon = clip(tb, |p| distance - gap(p));
            polygon = clip(&polygon, |p| distance + gap(p));
            for k in 0..3 {
                let (from, to) = (ta[k], ta[(k + 1) % 3]);
                let inward = cross(nb, sub(to, from));
                let inward = if dot(inward, sub(ta[(k + 2) % 3], from)) < 0.0 {
                    scale(inward, -1.0)
                } else {
                    inward
                };
                polygon = clip(&polygon, |p| dot(sub(p, from), inward));
            }
            let size = area(&polygon);
            if size <= smallest {
                continue;
            }
            let faces = index
                .nearest(centre(&polygon), distance * (1.0 + 1e-9))
                .and_then(|n| normal(&a[n.id]))
                .is_some_and(|n| dot(n, nb) <= -OPPOSED_COS);
            if faces {
                out.push(Overlap {
                    a: ia,
                    b: ib,
                    area: size,
                    polygon,
                });
            }
        }
    }
    out
}

/// Where the thread zone of `f` lies on `body`: from, to along its axis, and its radius, mm.
pub(super) fn thread_zone(f: &Fastener, body: usize) -> Option<(f64, f64, f64)> {
    match f.kind {
        FastenerKind::PrintedScrew { screw, receiver } => {
            let t = f.tie_tolerance;
            (body == screw || body == receiver).then_some((-t, f.engaged + t, f.radius + t))
        }
        FastenerKind::Bolt { base, .. } => {
            (body == base).then_some((-0.1, f.engaged + 0.1, f.radius))
        }
    }
}

/// `polygon`, where two facets with these bodies and normals face each other, without what lies
/// in a thread zone.
fn outside_threads(
    problem: &AssemblyProblem<'_>,
    facets: [(usize, Vec3); 2],
    polygon: Vec<Vec3>,
) -> Vec<Vec<Vec3>> {
    let mut parts = vec![polygon];
    for f in &problem.fasteners {
        let along = |p: Vec3| dot(sub(p, f.origin), f.axis);
        for (body, n) in facets {
            let Some((from, to, radius)) = thread_zone(f, body) else {
                continue;
            };
            let in_reach = |p: &[Vec3]| {
                let c = centre(p);
                let off = sub(sub(c, f.origin), scale(f.axis, along(c)));
                let wall = matches!(f.kind, FastenerKind::PrintedScrew { .. })
                    || dot(n, off) <= -0.5 * norm(off);
                wall && norm(off) <= radius
            };
            let outside = |p: Vec<Vec3>| {
                if !in_reach(&p) {
                    return vec![p];
                }
                vec![clip(&p, |x| from - along(x)), clip(&p, |x| along(x) - to)]
            };
            parts = parts.into_iter().flat_map(outside).collect();
            parts.retain(|p| area(p) > 0.0);
        }
    }
    parts
}

/// The triangles within `d` of a box.
pub(super) fn near<K>(
    triangles: impl Iterator<Item = (K, Triangle)>,
    (lo, hi): (Vec3, Vec3),
    d: f64,
) -> (Vec<K>, Vec<Triangle>) {
    let meets = |(_, t): &(K, Triangle)| {
        (0..3).all(|k| t.iter().any(|p| p[k] >= lo[k] - d) && t.iter().any(|p| p[k] <= hi[k] + d))
    };
    triangles.filter(meets).unzip()
}

/// Every place where two of the bodies face each other, by body pair.
pub(super) fn places(problem: &AssemblyProblem<'_>) -> Vec<Place> {
    let d = problem.contact_distance;
    let boxes: Vec<_> = problem
        .bodies
        .iter()
        .map(|b| bbox_of(b.surface.iter().flatten().copied()))
        .collect();
    let mut out = Vec::new();
    for a in 0..boxes.len() {
        for b in a + 1..boxes.len() {
            let (Some(ba), Some(bb)) = (boxes[a], boxes[b]) else {
                continue;
            };
            let of = |body: usize| problem.bodies[body].surface.iter().map(|&t| ((), t));
            let (_, sa) = near(of(a), bb, d);
            let (_, sb) = near(of(b), ba, d);
            let closed = closed_gap(d);
            let mut polygons = Vec::new();
            for o in overlaps(&sa, &sb, d) {
                let (Some(na), Some(nb), from) = (normal(&sa[o.a]), normal(&sb[o.b]), sa[o.a][0])
                else {
                    continue;
                };
                for p in outside_threads(problem, [(a, na), (b, nb)], o.polygon) {
                    let within = |play: f64| area(&clip(&p, |x| play - dot(sub(x, from), na)));
                    let touching = within(closed + ROUNDING);
                    let surely = within(SURELY_CLOSED * closed) > 0.0;
                    polygons.push((p, touching, surely));
                }
            }
            out.extend(connected(a, b, polygons));
        }
    }
    out
}

fn connected(a: usize, b: usize, polygons: Vec<(Vec<Vec3>, f64, bool)>) -> Vec<Place> {
    let index = polygon_index(
        polygons
            .iter()
            .enumerate()
            .map(|(i, p)| (i, p.0.as_slice())),
    );
    let mut parent: Vec<usize> = (0..polygons.len()).collect();
    for (i, (polygon, ..)) in polygons.iter().enumerate() {
        for &p in polygon {
            for j in index.within(p, SAME_PLACE) {
                let (x, y) = (root(&mut parent, i), root(&mut parent, j));
                parent[x.max(y)] = x.min(y);
            }
        }
    }
    let mut places: BTreeMap<usize, Place> = BTreeMap::new();
    for (i, (polygon, closed, surely)) in polygons.into_iter().enumerate() {
        let Some((min, max)) = bbox_of(polygon.iter().copied()) else {
            continue;
        };
        let place = places.entry(root(&mut parent, i)).or_insert(Place {
            a,
            b,
            area: 0.0,
            closed: 0.0,
            surely_closed: false,
            min,
            max,
            polygons: Vec::new(),
        });
        place.area += area(&polygon);
        place.closed += closed;
        place.surely_closed |= surely;
        for k in 0..3 {
            place.min[k] = place.min[k].min(min[k]);
            place.max[k] = place.max[k].max(max[k]);
        }
        place.polygons.push(polygon);
    }
    places.into_values().collect()
}

fn polygon_index<'a>(polygons: impl Iterator<Item = (usize, &'a [Vec3])>) -> NearestTriangles {
    NearestTriangles::new(polygons.flat_map(|(id, p)| {
        (1..p.len().saturating_sub(1)).map(move |k| (id, [p[0], p[k], p[k + 1]]))
    }))
}

/// The element sizes at the joints narrower than one element of `h`, and not longer than
/// [`JOINT_ELEMENTS_ALONG`] of the elements they need.
pub(super) fn local_sizes(
    problem: &AssemblyProblem<'_>,
    places: &[Place],
    h: f64,
) -> Vec<LocalSize> {
    let narrow = places.iter().filter(|p| p.extents()[1] < h);
    let mut out: Vec<LocalSize> = narrow.filter_map(|p| p.refined(p.size())).collect();
    for f in &problem.fasteners {
        if let FastenerKind::Bolt {
            head_radius,
            head_offset,
            ..
        } = f.kind
        {
            if 2.0 * head_radius < h {
                let centre = add(f.origin, scale(f.axis, -head_offset));
                let reach = f.axis.map(|c| head_radius * (1.0 - c * c).max(0.0).sqrt());
                let size = 2.0 * head_radius / JOINT_ELEMENTS_ACROSS;
                out.push(around(sub(centre, reach), add(centre, reach), size));
            }
        }
    }
    out
}

/// A face of a fastener that a mesh lacks.
pub(super) struct Lacking<'a> {
    pub(super) fastener: &'a Fastener,
    pub(super) body: usize,
    /// From, to along the axis, mm.
    pub(super) along: [f64; 2],
    /// From, to off the axis, mm.
    pub(super) radius: [f64; 2],
    /// Its name for a message.
    pub(super) face: &'a str,
}

impl Lacking<'_> {
    /// The mesh is too coarse for the face, or the geometry has none.
    pub(super) fn error(
        &self,
        problem: &AssemblyProblem<'_>,
        h: f64,
        faces: impl Fn(Vec3, Vec3) -> bool,
        detail: String,
    ) -> FemError {
        let f = self.fastener;
        let along = |p: Vec3| dot(sub(p, f.origin), f.axis);
        let off = |p: Vec3| sub(sub(p, f.origin), scale(f.axis, along(p)));
        let [from, to] = self.along;
        let [inner, outer] = self.radius;
        let there = problem.bodies[self.body].surface.iter().find_map(|t| {
            let p = clip(&clip(t, |p| along(p) - from), |p| to - along(p));
            let (n, c) = (normal(t)?, centre(&p));
            let flat: Vec<Vec3> = p.iter().map(|&p| off(p)).collect();
            let nearest = (1..flat.len().saturating_sub(1))
                .map(|k| norm(closest_on_triangle([0.0; 3], flat[0], flat[k], flat[k + 1]).0))
                .fold(f64::INFINITY, f64::min);
            let farthest = flat.iter().map(|&p| norm(p)).fold(0.0, f64::max);
            (nearest <= outer && farthest >= inner && faces(n, off(c))).then_some(c)
        });
        match there {
            Some(location) => {
                let needed = finer(2.0 * outer / JOINT_ELEMENTS_ACROSS, h);
                let ends = [from, to].map(|s| add(f.origin, scale(f.axis, s)));
                let low = [0, 1, 2].map(|k| ends[0][k].min(ends[1][k]) - outer);
                let high = [0, 1, 2].map(|k| ends[0][k].max(ends[1][k]) + outer);
                FemError::JointUnderResolved {
                    joint: format!("{} of fastener `{}`", self.face, f.name),
                    exact_area: None,
                    found_area: 0.0,
                    location,
                    mesh_size: h,
                    needed,
                    refine: vec![around(low, high, needed)],
                }
            }
            None => FemError::Fastener {
                name: f.name.clone(),
                detail,
            },
        }
    }
}

/// The exact surfaces of the bodies.
struct Surfaces<'a> {
    problem: &'a AssemblyProblem<'a>,
    index: Vec<NearestTriangles>,
}

impl<'a> Surfaces<'a> {
    fn new(problem: &'a AssemblyProblem<'a>) -> Surfaces<'a> {
        let index = |b: &Body<'_>| NearestTriangles::new(b.surface.iter().copied().enumerate());
        Surfaces {
            problem,
            index: problem.bodies.iter().map(index).collect(),
        }
    }

    /// The play between `body` and the point of `other` nearest to `p`, a point within `reach`
    /// of it, mm: negative where they overlap, infinite beyond twice the contact distance.
    fn play(&self, body: usize, other: usize, p: Vec3, reach: f64) -> f64 {
        let to_body = |q: Vec3| {
            let hit = self.index[body].nearest(q, 2.0 * self.problem.contact_distance)?;
            let n = normal(&self.problem.bodies[body].surface[hit.id])?;
            // At an edge the nearest triangle may be the one round the corner: at right angles.
            let inside = dot(sub(q, hit.point), n) < -0.1 * hit.distance;
            Some(if inside { -hit.distance } else { hit.distance })
        };
        let on_other = self.index[other].nearest(p, reach);
        on_other
            .and_then(|q| to_body(q.point))
            .unwrap_or(f64::INFINITY)
    }
}

/// The area that the tied nodes of `slave` stand for, by the place `at` that they lie at, mm².
fn tied_areas(
    model: &Model,
    [slave, master]: [&[usize]; 2],
    tolerance: f64,
    places: usize,
    at: impl Fn(Vec3) -> Option<usize>,
) -> Result<Vec<f64>, FemError> {
    let mut stands_for: BTreeMap<u32, f64> = BTreeMap::new();
    for &k in slave {
        let f = &model.facets[k];
        for (corner, n) in f.nodes.into_iter().enumerate() {
            let share = if corner < 3 { 1.0 / 12.0 } else { 0.25 };
            *stands_for.entry(n).or_default() += share * f.area;
        }
    }
    let mut found = vec![0.0; places];
    for n in equilibrium::tied(model, slave, master, tolerance)?.into_keys() {
        if let Some(k) = at(model.mesh.nodes[n as usize]) {
            found[k] += stands_for.get(&n).copied().unwrap_or(0.0);
        }
    }
    Ok(found)
}

/// Compare the interfaces of a mesh with the geometry's: their areas, and the play at every
/// point. Refuses a mesh that lacks one.
pub(super) fn measure(
    problem: &AssemblyProblem<'_>,
    model: &mut Model,
    places: &[Place],
    h: f64,
    local: &[LocalSize],
) -> Result<(), FemError> {
    let d = problem.contact_distance;
    let closed = closed_gap(d) + ROUNDING;
    let surfaces = Surfaces::new(problem);
    let element = |p: &Place| {
        let centre = p.centre();
        let here = |l: &&LocalSize| (0..3).all(|k| (l.min[k]..=l.max[k]).contains(&centre[k]));
        local.iter().filter(here).map(|l| l.size).fold(h, f64::min)
    };
    let mut found = vec![0.0; places.len()];
    let mut interfaces = std::mem::take(&mut model.interfaces);
    for i in &mut interfaces {
        let (a, b) = (i.a, i.b);
        let own = || {
            let same = |(_, p): &(usize, &Place)| (p.a, p.b) == (a, b);
            places.iter().enumerate().filter(same)
        };
        let index =
            polygon_index(own().flat_map(|(k, p)| p.polygons.iter().map(move |q| (k, &q[..]))));
        let place = |p: Vec3| index.nearest(p, h + d).map(|n| n.id);
        let areas = if i.tied {
            let side = |slave: &[usize], master: &[usize], [to, on]: [usize; 2]| {
                let at =
                    |p: Vec3| place(p).filter(|_| surfaces.play(to, on, p, h + d) <= d + ROUNDING);
                tied_areas(model, [slave, master], 2.0 * d, places.len(), at)
            };
            let has_all = |areas: &[f64]| own().all(|(k, p)| p.fits(areas[k], element(p)));
            let areas = side(&i.slave, &i.master, [a, b])?;
            let turned = if has_all(&areas) {
                None
            } else {
                Some(side(&i.master, &i.slave, [b, a])?).filter(|t| has_all(t))
            };
            if turned.is_some() {
                std::mem::swap(&mut i.master, &mut i.slave);
            }
            turned.unwrap_or(areas)
        } else {
            let mut areas = vec![0.0; places.len()];
            for &(centre, area) in &i.joint.overlaps {
                if let Some(k) = place(centre) {
                    areas[k] += area;
                }
            }
            areas
        };
        i.joint.area = areas.iter().sum();
        i.joint.exact_area = own().map(|(_, p)| p.area).sum();
        i.joint.closed_area = own().map(|(_, p)| p.closed).sum();
        for (sum, area) in found.iter_mut().zip(areas) {
            *sum += area;
        }
        let mut seen = vec![false; places.len()];
        for p in &mut i.pairs {
            p.g0 = surfaces.play(a, b, p.location, h + d);
            match place(p.location).filter(|&k| places[k].touches()) {
                Some(k) => seen[k] |= p.g0 <= closed,
                None => p.g0 = f64::INFINITY,
            }
        }
        i.joint.gap_missed =
            !i.tied && own().any(|(k, p)| p.surely_closed && p.touches() && !seen[k]);
    }
    interfaces.retain(|i| i.joint.exact_area > 0.0);
    model.interfaces = interfaces;
    for (f, p) in problem.fasteners.iter().zip(&model.fasteners) {
        if matches!(f.kind, FastenerKind::PrintedScrew { .. })
            && equilibrium::tied(model, &p.zone_a, &p.zone_b, f.tie_tolerance)?.len() < 3
        {
            return Err(FemError::JointUnderResolved {
                joint: format!("the thread of fastener `{}`", f.name),
                exact_area: None,
                found_area: 0.0,
                location: f.origin,
                mesh_size: h,
                needed: finer(2.0 * f.radius / JOINT_ELEMENTS_ACROSS, h),
                refine: Vec::new(),
            });
        }
    }
    let all = places.iter().zip(found);
    let missing = all.map(|(p, found)| (p, found, element(p)));
    let missing: Vec<_> = missing.filter(|&(p, found, h)| !p.fits(found, h)).collect();
    let Some(&(first, found, h)) = missing.first() else {
        return Ok(());
    };
    let mut error = first.under_resolved(problem, found, h);
    if let FemError::JointUnderResolved { refine, .. } = &mut error {
        let finer_there = |&(p, _, h): &(&Place, f64, f64)| p.refined(finer(p.size(), h));
        refine.extend(missing.iter().filter_map(finer_there));
    }
    Err(error)
}

/// Refuse a pair that a connector of the design joins and whose faces are out of reach.
pub(super) fn check_joined(
    problem: &AssemblyProblem<'_>,
    places: &[Place],
) -> Result<(), FemError> {
    for (a, b, by) in &problem.joined {
        let pair = (*a.min(b), *a.max(b));
        let fastened = problem.fasteners.iter().any(|f| {
            let (x, y) = f.kind.bodies();
            (x.min(y), x.max(y)) == pair
        });
        if !fastened && !places.iter().any(|p| (p.a, p.b) == pair) {
            return Err(FemError::JointOutOfReach {
                bodies: [pair.0, pair.1].map(|i| problem.bodies[i].name.to_string()),
                by: by.clone(),
                contact_distance: problem.contact_distance,
            });
        }
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::super::tests::{block, bodies, Parts};
    use super::super::{find_interfaces, InterfaceModel};
    use super::*;
    use crate::mesh::TetMesh;

    const CONTACT: InterfaceModel = InterfaceModel::Contact { friction: 0.3 };

    fn surface(blocks: &[(Vec3, Vec3)]) -> Vec<Triangle> {
        let triangles = |&(lo, size): &(Vec3, Vec3)| {
            let mesh = block(lo, size, [1, 1, 1]);
            let facets = mesh.boundary_facets();
            let of = facets
                .iter()
                .map(|f| super::super::facet_tri(&mesh.nodes, f));
            of.collect::<Vec<_>>()
        };
        blocks.iter().flat_map(triangles).collect()
    }

    fn plate() -> (Vec3, Vec3) {
        ([0.0; 3], [40.0, 40.0, 5.0])
    }

    fn with_surfaces<'a>(
        parts: &'a Parts,
        interface: InterfaceModel,
        surfaces: &'a [Vec<Triangle>],
    ) -> AssemblyProblem<'a> {
        let mut problem = parts.problem(surfaces.len(), interface);
        for (body, surface) in problem.bodies.iter_mut().zip(surfaces) {
            body.surface = surface;
        }
        problem
    }

    #[test]
    fn every_place_where_two_parts_touch_is_told_from_the_others() {
        let parts = Parts::new(crate::LoadCase::new("feet"));
        let feet = [
            ([3.0, 3.0, 5.0], [2.0, 2.0, 4.0]),
            ([20.0, 20.0, 5.05], [10.0, 5.0, 4.0]),
            ([20.0, 3.0, 5.2], [4.0, 4.0, 4.0]),
            ([3.0, 30.0, 5.4], [4.0, 4.0, 4.0]),
        ];
        let surfaces = [surface(&[plate()]), surface(&feet)];
        let problem = with_surfaces(&parts, CONTACT, &surfaces);
        let mut found: Vec<_> = places(&problem)
            .iter()
            .map(|p| (p.area.round(), p.closed.round(), p.touches()))
            .collect();
        found.sort_by(|x, y| x.0.total_cmp(&y.0));
        // The feet stand 0, 0.05, 0.2 and 0.4 mm above the plate; the contact distance is 0.3 mm.
        assert_eq!(
            found,
            [(4.0, 4.0, true), (16.0, 0.0, false), (50.0, 50.0, true)]
        );
    }

    #[test]
    fn a_foot_smaller_than_an_element_is_meshed_with_three_across() {
        let parts = Parts::new(crate::LoadCase::new("foot"));
        for (foot, h, expected) in [
            ([2.0, 2.0, 4.0], 5.0, Some(2.0 / 3.0)),
            ([2.0, 8.0, 4.0], 5.0, Some(2.0 / 3.0)),
            ([2.0, 2.0, 4.0], 2.0, None),
            ([10.0, 10.0, 4.0], 5.0, None),
            // 60 elements long at a third of its width.
            ([2.0, 40.0, 4.0], 5.0, None),
        ] {
            let surfaces = [surface(&[plate()]), surface(&[([0.0, 0.0, 5.0], foot)])];
            let problem = with_surfaces(&parts, CONTACT, &surfaces);
            let sizes = local_sizes(&problem, &places(&problem), h);
            let size = sizes.first().map(|l| l.size);
            let same = match (size, expected) {
                (Some(x), Some(y)) => (x - y).abs() < 1e-9,
                (x, y) => x == y,
            };
            assert!(
                same,
                "a foot of {foot:?} mm at {h} mm: {size:?} instead of {expected:?}"
            );
        }
    }

    fn post(x: f64) -> TetMesh {
        block([x, 17.0, 5.0], [2.0, 2.0, 10.0], [2, 2, 5])
    }

    #[test]
    fn a_tie_holds_all_of_a_post_that_stands_between_the_nodes_of_a_plate() {
        let parts = Parts::new(crate::LoadCase::new("glued"));
        let coarse = || block(plate().0, plate().1, [4, 4, 1]);
        let post_surface = || surface(&[([12.0, 17.0, 5.0], [2.0, 2.0, 10.0])]);
        for post_first in [false, true] {
            let (mut meshes, mut surfaces) = (
                vec![coarse(), post(12.0)],
                [surface(&[plate()]), post_surface()],
            );
            if post_first {
                meshes.reverse();
                surfaces.reverse();
            }
            let problem = with_surfaces(&parts, InterfaceModel::Tied, &surfaces);
            let mut model = bodies(meshes);
            let no_thread = vec![false; model.facets.len()];
            find_interfaces(&problem, &mut model, &no_thread);
            measure(&problem, &mut model, &places(&problem), 10.0, &[]).unwrap();
            let i = &model.interfaces[0];
            let held = equilibrium::tied(&model, &i.slave, &i.master, 0.6).unwrap();
            // Two by two elements: five by five nodes.
            assert_eq!(held.len(), 25, "post first: {post_first}");
            assert!((i.joint.area - 4.0).abs() < 1e-9, "{}", i.joint.area);
        }
    }

    #[test]
    fn a_mesh_without_a_joint_of_the_geometry_is_refused_with_the_size_it_needs() {
        let parts = Parts::new(crate::LoadCase::new("missed"));
        let surfaces = [
            surface(&[plate()]),
            surface(&[([12.0, 17.0, 5.0], [2.0, 2.0, 10.0])]),
        ];
        let problem = with_surfaces(&parts, CONTACT, &surfaces);
        let mut lifted = post(12.0);
        for p in &mut lifted.nodes {
            p[2] += 1.0;
        }
        let mut model = bodies(vec![block(plate().0, plate().1, [4, 4, 1]), lifted]);
        let no_thread = vec![false; model.facets.len()];
        find_interfaces(&problem, &mut model, &no_thread);
        match measure(&problem, &mut model, &places(&problem), 10.0, &[]) {
            Err(FemError::JointUnderResolved {
                exact_area: Some(exact),
                found_area,
                needed,
                refine,
                ..
            }) => {
                assert!((exact - 4.0).abs() < 1e-9 && found_area == 0.0);
                assert!((needed - 2.0 / 3.0).abs() < 1e-9, "{needed}");
                assert_eq!(refine.len(), 1);
                assert!(
                    refine[0].min[0] < 12.0 && refine[0].max[0] > 14.0,
                    "{refine:?}"
                );
            }
            other => panic!("the post stands on nothing: {other:?}"),
        }
    }

    #[test]
    fn faces_touch_by_their_play_in_the_geometry_not_on_the_mesh() {
        let parts = Parts::new(crate::LoadCase::new("play"));
        for (play, touching) in [(0.2, false), (0.05, true)] {
            let low = ([0.0; 3], [10.0, 10.0, 5.0]);
            let up = ([0.0, 0.0, 5.0 + play], [10.0, 10.0, 5.0]);
            let surfaces = [surface(&[low]), surface(&[up])];
            let problem = with_surfaces(&parts, CONTACT, &surfaces);
            // On the mesh the upper block is 0.02 mm away, whatever its play.
            let near = ([0.0, 0.0, 5.02], up.1);
            let mesh = |b: (Vec3, Vec3)| block(b.0, b.1, [2, 2, 1]);
            let mut model = bodies(vec![mesh(low), mesh(near)]);
            let no_thread = vec![false; model.facets.len()];
            find_interfaces(&problem, &mut model, &no_thread);
            measure(&problem, &mut model, &places(&problem), 5.0, &[]).unwrap();
            let i = &model.interfaces[0];
            assert!(!i.pairs.is_empty() && !i.joint.gap_missed);
            for p in &i.pairs {
                assert_eq!(p.g0 <= 0.1, touching, "{play} mm of play: {}", p.g0);
            }
        }
    }

    #[test]
    fn a_connector_between_parts_that_are_apart_is_no_joint() {
        let parts = Parts::new(crate::LoadCase::new("apart"));
        for (play, reached) in [(0.0, true), (0.29, true), (0.31, false)] {
            let up = ([0.0, 0.0, 5.0 + play], [10.0, 10.0, 5.0]);
            let surfaces = [surface(&[plate()]), surface(&[up])];
            let mut problem = with_surfaces(&parts, CONTACT, &surfaces);
            problem.joined.push((1, 0, "rest".into()));
            let checked = check_joined(&problem, &places(&problem));
            assert_eq!(checked.is_ok(), reached, "{play} mm apart: {checked:?}");
        }
    }
}
