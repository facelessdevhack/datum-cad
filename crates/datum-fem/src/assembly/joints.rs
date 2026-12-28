//! The joints of an assembly: where the exact surfaces of two bodies face each other within
//! the contact distance, and whether a mesh has them.

use std::collections::{BTreeMap, BTreeSet};

use super::{
    bbox_of, closed_gap, equilibrium, root, tri6_weights, AssemblyProblem, Fastener, FastenerKind,
    Interface, Model, NodePair, OPPOSED_COS,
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

/// Parts of a joint nearer than this are one place, mm.
const SEAM: f64 = 0.01;

/// Seen along the normals between them, the facets of two round faces leave seams of up to this
/// share of the contact distance.
const ROUND_SEAM: f64 = 0.25;

/// A play of exactly the closed gap is one, whatever its last digits are, mm.
pub(super) const ROUNDING: f64 = 1e-6;

pub(super) type Triangle = [Vec3; 3];

/// The part of a facet of `b` that lies over a facet of `a` within the contact distance.
#[derive(Clone)]
pub(super) struct Overlap {
    pub(super) a: usize,
    pub(super) b: usize,
    pub(super) polygon: Vec<Vec3>,
    pub(super) area: f64,
}

/// A place on one mesh.
#[derive(Default)]
pub(super) struct OnMesh {
    pub(super) area: f64,
    pub(super) exact_area: f64,
    pub(super) closed_area: f64,
    pub(super) gap_missed: bool,
}

/// Triangles and where they are.
struct Faces {
    triangles: Vec<Triangle>,
    index: NearestTriangles,
}

impl Faces {
    fn new(triangles: Vec<Triangle>) -> Faces {
        let index = NearestTriangles::new(triangles.iter().copied().enumerate());
        Faces { triangles, index }
    }

    /// Whether one other than `skip` lies between two points.
    fn between(&self, from: Vec3, to: Vec3, skip: usize) -> bool {
        let Some((lo, hi)) = bbox_of([from, to].into_iter()) else {
            return false;
        };
        let way = sub(to, from);
        if norm(way) <= 2.0 * ROUNDING {
            return false;
        }
        let pierced = |t: &Triangle| {
            let n = normal(t)?;
            let along = dot(sub(t[0], from), n) / dot(way, n);
            let length = norm(way);
            let inside = along * length > ROUNDING && (1.0 - along) * length > ROUNDING;
            let p = add(from, scale(way, along));
            let on = inside.then(|| closest_on_triangle(p, t[0], t[1], t[2]).0)?;
            Some(norm(sub(p, on)) <= ROUNDING)
        };
        let near = self.index.near(lo, hi, 0.0);
        let mut others = near.into_iter().filter(|&k| k != skip);
        others.any(|k| pierced(&self.triangles[k]) == Some(true))
    }
}

/// A point of a place that touches in the design.
struct Touching {
    /// On each of the two bodies.
    on: [Vec3; 2],
    /// From the first body to the second.
    direction: Vec3,
    play: f64,
}

/// One connected place where two bodies face each other in the geometry.
pub(crate) struct Place {
    a: usize,
    b: usize,
    area: f64,
    closed: f64,
    /// Length and width of the rectangle with its second moments of area, mm.
    extents: [f64; 2],
    min: Vec3,
    max: Vec3,
    /// Halfway between the two faces.
    polygons: Vec<Vec<Vec3>>,
    /// Of each polygon, from `a` to `b`.
    directions: Vec<Vec3>,
    touching: Vec<Touching>,
    /// The faces of `a` and of `b` that make it.
    faces: [Faces; 2],
}

impl Place {
    /// The element size that puts [`JOINT_ELEMENTS_ACROSS`] elements across it, mm.
    fn size(&self) -> f64 {
        self.extents[1] / JOINT_ELEMENTS_ACROSS
    }

    fn centre(&self) -> Vec3 {
        scale(add(self.min, self.max), 0.5)
    }

    /// Whether `found` mm² of it are all of it on a mesh with elements of `h` mm here.
    fn fits(&self, found: f64, h: f64) -> bool {
        let [long, wide] = self.extents;
        let tolerance = (h * (long + wide)).min(JOINT_AREA_TOLERANCE * self.area);
        (found - self.area).abs() <= tolerance
    }

    /// The place meshed with elements of `size` mm; nothing when that is too many of them.
    fn refined(&self, size: f64) -> Vec<LocalSize> {
        let [long, wide] = self.extents;
        if long >= JOINT_ELEMENTS_ALONG * size {
            return Vec::new();
        }
        let mut box_of = [0, 1, 2].map(|k| (self.max[k] - self.min[k], k));
        box_of.sort_by(|x, y| y.0.total_cmp(&x.0));
        let [(longest, k), (second, _), _] = box_of;
        // Turned out of the axes, a slender place fills little of its box: one box for each slice.
        let slices = if second > 1.5 * wide {
            (longest / wide).ceil().clamp(1.0, JOINT_ELEMENTS_ALONG) as usize
        } else {
            1
        };
        let at = |i: usize| self.min[k] + longest * i as f64 / slices as f64;
        let slice = |i: usize| {
            let cut = |p: &Vec<Vec3>| clip(&clip(p, |x| x[k] - at(i)), |x| at(i + 1) - x[k]);
            let (min, max) = bbox_of(self.polygons.iter().flat_map(cut))?;
            Some(around(min, max, size))
        };
        (0..slices).filter_map(slice).collect()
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

    /// The play at the point of the first (0) or second (1) body nearest to `p`, a point within
    /// `reach` of it, mm: negative where they overlap, infinite beyond twice the distance `d`.
    fn play(&self, side: usize, p: Vec3, reach: f64, d: f64) -> f64 {
        let other = &self.faces[1 - side];
        let play = |q: Vec3| {
            let hit = other.index.nearest(q, 2.0 * d)?;
            let n = normal(&other.triangles[hit.id])?;
            // At an edge the nearest triangle may be the one round the corner: at right angles.
            let inside = dot(sub(q, hit.point), n) < -0.1 * hit.distance;
            Some(if inside { -hit.distance } else { hit.distance })
        };
        let on = self.faces[side].index.nearest(p, reach);
        on.and_then(|q| play(q.point)).unwrap_or(f64::INFINITY)
    }

    /// The body whose nodes a tie binds to the other's faces, 0 or 1: the one with the smaller
    /// faces, whichever of the two the design names first.
    fn tied_side(&self) -> usize {
        let corners = self.faces.iter().flat_map(|f| f.triangles.iter().flatten());
        let middle = bbox_of(corners.copied()).map_or([0.0; 3], |(lo, hi)| scale(add(lo, hi), 0.5));
        let rank = |side: &Faces| {
            let mut of = [0.0; 5];
            for t in &side.triangles {
                let Some(n) = normal(t) else { continue };
                let size = area(t);
                of[0] -= size;
                of[1] += size * dot(sub(centre(t), middle), n);
                (0..3).for_each(|k| of[2 + k] += size * n[k]);
            }
            of
        };
        let (a, b) = (rank(&self.faces[0]), rank(&self.faces[1]));
        let differ = |(x, y): &(f64, f64)| (x - y).abs() > ROUNDING * a[0].abs();
        let first = a.into_iter().zip(b).find(differ);
        usize::from(first.is_none_or(|(x, y)| y > x))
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

/// The direction in which a face with normal `na` and one with normal `nb` look at each other,
/// from the first to the second; `None` for faces that do not ([`OPPOSED_COS`]).
pub(super) fn facing(na: Vec3, nb: Vec3) -> Option<Vec3> {
    let between = sub(na, nb);
    (dot(na, nb) <= -OPPOSED_COS).then(|| scale(between, 1.0 / norm(between)))
}

/// How far two faces `distance` apart that look at each other are apart along [`facing`], mm.
pub(super) fn reach(distance: f64) -> f64 {
    distance / (0.5 * (1.0 + OPPOSED_COS)).sqrt()
}

/// Every part of a triangle of `b` that looks at one of `a` within `distance`, with nothing of
/// the two bodies between them. The two bodies can change places.
pub(super) fn overlaps(a: &[Triangle], b: &[Triangle], distance: f64) -> Vec<Overlap> {
    let (fa, fb) = (Faces::new(a.to_vec()), Faces::new(b.to_vec()));
    let mut out = Vec::new();
    for (ib, tb) in b.iter().enumerate() {
        let (Some(nb), Some((lo, hi))) = (normal(tb), bbox_of(tb.iter().copied())) else {
            continue;
        };
        let smallest = 1e-9 * area(tb);
        for ia in fa.index.near(lo, hi, reach(distance)) {
            let ta = &a[ia];
            let Some((na, towards)) = normal(ta).and_then(|na| Some((na, facing(na, nb)?))) else {
                continue;
            };
            let gap = |p: Vec3| dot(sub(p, ta[0]), na);
            let mut polygon = clip(tb, |p| distance - gap(p));
            polygon = clip(&polygon, |p| distance + gap(p));
            for k in 0..3 {
                let (from, to) = (ta[k], ta[(k + 1) % 3]);
                let inward = cross(towards, sub(to, from));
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
            let on_b = centre(&polygon);
            let on_a = opposite(on_b, gap(on_b), na, towards);
            if !fa.between(on_b, on_a, ia) && !fb.between(on_b, on_a, ib) {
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

/// The point that `p`, `gap` mm off a face with normal `n`, looks at along `towards`.
fn opposite(p: Vec3, gap: f64, n: Vec3, towards: Vec3) -> Vec3 {
    sub(p, scale(towards, gap / dot(n, towards)))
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

/// A part of a place: where one triangle of `b` lies over one of `a`.
struct Part {
    /// Halfway between the two.
    polygon: Vec<Vec3>,
    area: f64,
    triangles: [usize; 2],
    direction: Vec3,
    closed: f64,
    touching: Vec<Touching>,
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
            let (_, sa) = near(of(a), bb, reach(d));
            let (_, sb) = near(of(b), ba, reach(d));
            let mut parts = Vec::new();
            for o in overlaps(&sa, &sb, d) {
                let (ta, tb) = (&sa[o.a], &sb[o.b]);
                let (Some(na), Some(nb)) = (normal(ta), normal(tb)) else {
                    continue;
                };
                let Some(direction) = facing(na, nb) else {
                    continue;
                };
                for polygon in outside_threads(problem, [(a, na), (b, nb)], o.polygon) {
                    let play = |x: Vec3| dot(sub(x, ta[0]), na);
                    let closed = clip(&polygon, |x| closed_gap(d) + ROUNDING - play(x));
                    let touching = closed.iter().map(|&x| Touching {
                        on: [opposite(x, play(x), na, direction), x],
                        direction,
                        play: play(x).min(closed_gap(d)),
                    });
                    let halfway = polygon
                        .iter()
                        .map(|&x| opposite(x, 0.5 * play(x), na, direction));
                    parts.push(Part {
                        triangles: [o.a, o.b],
                        direction,
                        area: area(&polygon),
                        closed: area(&closed),
                        touching: touching.collect(),
                        polygon: halfway.collect(),
                    });
                }
            }
            out.extend(connected([a, b], [&sa, &sb], d, parts));
        }
    }
    out
}

/// Whether two parts with these directions can belong to one side of a body, not to its two.
fn alike(one: Vec3, other: Vec3) -> bool {
    dot(one, other) >= 0.5
}

fn connected(
    [a, b]: [usize; 2],
    surfaces: [&[Triangle]; 2],
    d: f64,
    parts: Vec<Part>,
) -> Vec<Place> {
    let polygons = parts.iter().map(|p| p.polygon.as_slice());
    let index = polygon_index(polygons.enumerate());
    let mut parent: Vec<usize> = (0..parts.len()).collect();
    for (i, part) in parts.iter().enumerate() {
        for &p in &part.polygon {
            let round = |&j: &usize| alike(part.direction, parts[j].direction);
            let round = index.within(p, ROUND_SEAM * d).into_iter().filter(round);
            for j in index.within(p, SEAM).into_iter().chain(round) {
                let (x, y) = (root(&mut parent, i), root(&mut parent, j));
                parent[x.max(y)] = x.min(y);
            }
        }
    }
    let mut groups: BTreeMap<usize, Vec<Part>> = BTreeMap::new();
    for (i, part) in parts.into_iter().enumerate() {
        groups.entry(root(&mut parent, i)).or_default().push(part);
    }
    let place = |parts: Vec<Part>| {
        let polygons: Vec<Vec<Vec3>> = parts.iter().map(|p| p.polygon.clone()).collect();
        let directions = parts.iter().map(|p| p.direction).collect();
        let (min, max) = bbox_of(polygons.iter().flatten().copied())?;
        let faces = [0, 1].map(|side| {
            let used: BTreeSet<usize> = parts.iter().map(|p| p.triangles[side]).collect();
            Faces::new(used.into_iter().map(|k| surfaces[side][k]).collect())
        });
        let area = parts.iter().map(|p| p.area).sum();
        let closed = parts.iter().map(|p| p.closed).sum();
        let mut touching: Vec<Touching> = parts.into_iter().flat_map(|p| p.touching).collect();
        let key = |t: &Touching| t.on[1];
        touching.sort_by(|x, y| {
            let by = |k: usize| key(x)[k].total_cmp(&key(y)[k]);
            by(0).then(by(1)).then(by(2))
        });
        touching.dedup_by(|x, y| norm(sub(key(x), key(y))) <= ROUNDING);
        Some(Place {
            a,
            b,
            area,
            closed,
            extents: extents(&polygons, scale(add(min, max), 0.5))?,
            min,
            max,
            polygons,
            directions,
            touching,
            faces,
        })
    };
    groups.into_values().filter_map(place).collect()
}

/// Length and width of the flat rectangle that has the second moments of area of the polygons.
fn extents(polygons: &[Vec<Vec3>], origin: Vec3) -> Option<[f64; 2]> {
    let (mut size, mut first, mut second) = (0.0, [0.0; 3], [[0.0; 3]; 3]);
    for p in polygons {
        for k in 1..p.len().saturating_sub(1) {
            let t = [p[0], p[k], p[k + 1]].map(|x| sub(x, origin));
            let (part, sum) = (area(&t), add(add(t[0], t[1]), t[2]));
            size += part;
            first = add(first, scale(sum, part / 3.0));
            for i in 0..3 {
                for j in 0..3 {
                    let corners: f64 = t.iter().map(|x| x[i] * x[j]).sum();
                    second[i][j] += part / 12.0 * (corners + sum[i] * sum[j]);
                }
            }
        }
    }
    for i in 0..3 {
        for j in 0..3 {
            second[i][j] = (second[i][j] - first[i] * first[j] / size) / size;
        }
    }
    let (mut of, _) = fieldcraft_fem::dense::symmetric_eigen(&second)?;
    of.sort_by(|x, y| y.total_cmp(x));
    Some([of[0], of[1]].map(|x| (12.0 * x.max(0.0)).sqrt()))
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
    let narrow = places.iter().filter(|p| p.extents[1] < h);
    let mut out: Vec<LocalSize> = narrow.flat_map(|p| p.refined(p.size())).collect();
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

/// The slave nodes over the master facets, each with the point of the facet that it lies over.
pub(super) fn node_pairs(
    model: &Model,
    [slave, master]: [&[usize]; 2],
    distance: f64,
) -> Vec<NodePair> {
    let nodes = &model.mesh.nodes;
    let over = facet_index(model, master);
    let slave_nodes: BTreeSet<u32> = slave.iter().flat_map(|&k| model.facets[k].nodes).collect();
    let pair = |n: u32| {
        let p = nodes[n as usize];
        let hit = over.nearest(p, 2.0 * distance)?;
        let mf = &model.facets[hit.id];
        let g0 = dot(sub(p, hit.point), mf.normal);
        let lateral = norm(sub(sub(p, hit.point), scale(mf.normal, g0)));
        (lateral <= 1e-3 + 0.05 * distance).then(|| NodePair {
            slave: ([n; 6], [1.0, 0.0, 0.0, 0.0, 0.0, 0.0]),
            master: (mf.nodes, tri6_weights(hit.bary)),
            normal: mf.normal,
            g0,
            location: p,
        })
    };
    slave_nodes.into_iter().filter_map(pair).collect()
}

fn facet_index(model: &Model, facets: &[usize]) -> NearestTriangles {
    let triangle = |&k: &usize| (k, super::facet_tri(&model.mesh.nodes, &model.facets[k]));
    NearestTriangles::new(facets.iter().map(triangle))
}

/// The points of an interface that measure its slip, and its gap where the place touches: the
/// nodes of either side over the other, and the corners of what touches in the geometry.
fn gap_points(model: &Model, i: &Interface, place: &Place, d: f64, h: f64) -> Vec<NodePair> {
    let mut out = Vec::new();
    for (side, facets) in [(1, [&i.slave, &i.master]), (0, [&i.master, &i.slave])] {
        for mut p in node_pairs(model, facets.map(Vec::as_slice), d) {
            p.g0 = if place.touching.is_empty() {
                f64::INFINITY
            } else {
                place.play(side, p.location, h + d, d)
            };
            out.push(p);
        }
    }
    let on = [&i.master, &i.slave].map(|facets| facet_index(model, facets));
    let hold = |side: usize, p: Vec3| {
        let hit = on[side].nearest(p, h + d)?;
        Some((model.facets[hit.id].nodes, tri6_weights(hit.bary)))
    };
    let corner = |t: &Touching| {
        Some(NodePair {
            slave: hold(1, t.on[1])?,
            master: hold(0, t.on[0])?,
            normal: t.direction,
            g0: t.play,
            location: t.on[1],
        })
    };
    out.extend(place.touching.iter().filter_map(corner));
    out
}

/// The nodes of the body `side` bound where they lie within the contact distance of the other
/// body in the geometry, with the area that they stand for.
fn tie(
    model: &Model,
    mut i: Interface,
    place: &Place,
    side: usize,
    d: f64,
    h: f64,
) -> Result<Interface, FemError> {
    if side == 0 {
        std::mem::swap(&mut i.master, &mut i.slave);
    }
    i.held = equilibrium::tied(model, &i.slave, &i.master, 2.0 * d)?;
    let play = |n: u32| place.play(side, model.mesh.nodes[n as usize], h + d, d);
    i.held.retain(|&n, _| play(n) <= d + ROUNDING);
    for &k in &i.slave {
        let f = &model.facets[k];
        for (corner, n) in f.nodes.iter().enumerate() {
            let share = if corner < 3 { 1.0 / 12.0 } else { 0.25 };
            if i.held.contains_key(n) {
                i.joint.area += share * f.area;
            }
        }
    }
    Ok(i)
}

/// Compare the interfaces of a mesh with the geometry's places: their areas, and the play at
/// every point. Each place gets its own interface; refuses a mesh that lacks one.
pub(super) fn measure(
    problem: &AssemblyProblem<'_>,
    model: &mut Model,
    places: &[Place],
    h: f64,
    local: &[LocalSize],
) -> Result<(), FemError> {
    let d = problem.contact_distance;
    let size_at = |p: Vec3| {
        let here = |l: &&LocalSize| (0..3).all(|k| (l.min[k]..=l.max[k]).contains(&p[k]));
        local.iter().filter(here).map(|l| l.size).fold(h, f64::min)
    };
    let element = |p: &Place| {
        let sizes = p.polygons.iter().map(|q| size_at(centre(q)));
        sizes.fold(0.0, f64::max)
    };
    let mut found = vec![0.0; places.len()];
    let mut interfaces = Vec::with_capacity(places.len());
    for whole in std::mem::take(&mut model.interfaces) {
        let same = |&(_, p): &(usize, &Place)| (p.a, p.b) == (whole.a, whole.b);
        let own = places.iter().enumerate().filter(same);
        let polygons: Vec<(usize, &[Vec3], Vec3)> = own
            .flat_map(|(k, p)| {
                let of = p.polygons.iter().zip(&p.directions);
                of.map(move |(polygon, &towards)| (k, polygon.as_slice(), towards))
            })
            .collect();
        let index = polygon_index(polygons.iter().map(|p| p.1).enumerate());
        let mut parts: BTreeMap<usize, Vec<Overlap>> = BTreeMap::new();
        for o in whole.overlaps {
            let [na, nb] = [o.a, o.b].map(|k| model.facets[k].normal);
            let Some(towards) = facing(na, nb) else {
                continue;
            };
            let side = |k: usize| alike(polygons[k].2, towards);
            if let Some(at) = index.nearest_of(centre(&o.polygon), h + d, side) {
                parts.entry(polygons[at.id].0).or_default().push(o);
            }
        }
        for (k, overlaps) in parts {
            let place = &places[k];
            let joint = |overlaps| Interface {
                place: k,
                joint: OnMesh {
                    exact_area: place.area,
                    closed_area: place.closed,
                    ..OnMesh::default()
                },
                ..Interface::new(whole.a, whole.b, whole.tied, overlaps)
            };
            let mut i = joint(overlaps);
            if i.tied {
                let has_all = |i: &Interface| place.fits(i.joint.area, element(place));
                let side = place.tied_side();
                i = tie(model, i, place, side, d, h)?;
                if !has_all(&i) {
                    let turned = tie(model, joint(i.overlaps.clone()), place, 1 - side, d, h)?;
                    if has_all(&turned) {
                        i = turned;
                    }
                }
            } else {
                i.joint.area = i.overlaps.iter().map(|o| o.area).sum();
                i.pairs = gap_points(model, &i, place, d, h);
                let closed = |p: &NodePair| p.g0 <= closed_gap(d) + ROUNDING;
                i.joint.gap_missed = !place.touching.is_empty() && !i.pairs.iter().any(closed);
            }
            found[k] = i.joint.area;
            interfaces.push(i);
        }
    }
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
        refine.extend(missing.iter().flat_map(finer_there));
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
            .map(|p| (p.area.round(), p.closed.round(), !p.touching.is_empty()))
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
            find_interfaces(&problem, &mut model, &no_thread).unwrap();
            measure(&problem, &mut model, &places(&problem), 10.0, &[]).unwrap();
            let i = &model.interfaces[0];
            let held = &i.held;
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
        find_interfaces(&problem, &mut model, &no_thread).unwrap();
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
            find_interfaces(&problem, &mut model, &no_thread).unwrap();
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

    /// Blocks (corner, size, cells) as one body, its nodes moved by `to`.
    fn body(blocks: &[(Vec3, Vec3, [usize; 3])], to: impl Fn(Vec3) -> Vec3) -> TetMesh {
        let mut out = TetMesh::default();
        for &(lo, size, cells) in blocks {
            let mesh = block(lo, size, cells);
            let from = out.nodes.len() as u32;
            out.nodes.extend(mesh.nodes.iter().map(|&p| to(p)));
            let elements = mesh.elements.iter().map(|el| el.map(|n| n + from));
            out.elements.extend(elements);
        }
        out
    }

    fn skin(mesh: &TetMesh) -> Vec<Triangle> {
        let facets = mesh.boundary_facets();
        let of = facets
            .iter()
            .map(|f| super::super::facet_tri(&mesh.nodes, f));
        of.collect()
    }

    fn found(problem: &AssemblyProblem<'_>, meshes: Vec<TetMesh>) -> super::super::Model {
        let mut model = bodies(meshes);
        let no_thread = vec![false; model.facets.len()];
        find_interfaces(problem, &mut model, &no_thread).unwrap();
        model
    }

    /// The solution of one mesh level whose nodes the load moves by `moved` (body, place).
    fn solved(
        problem: &AssemblyProblem<'_>,
        meshes: Vec<TetMesh>,
        h: f64,
        moved: &dyn Fn(usize, Vec3) -> Vec3,
    ) -> super::super::AssemblySolution {
        let n = meshes.len();
        let mut model = found(problem, meshes);
        measure(problem, &mut model, &places(problem), h, &[]).unwrap();
        let of = |b: usize| model.bodies[b].mesh.nodes.iter().map(move |&p| moved(b, p));
        let result = super::super::StepResults {
            displacement: (0..n).flat_map(of).collect(),
            ip_stress: Vec::new(),
            contact: Vec::new(),
            bolt_force: Vec::new(),
        };
        let results = [result];
        let report = |i| super::super::interface_report(problem, &model, i, &results, 1);
        let interfaces = model.interfaces.iter().map(report).collect();
        let sol = crate::analysis::tests::sol;
        super::super::tests::level(vec![sol(10.0, 1.0, 1.0, 0.0); n], interfaces)
    }

    type Moved<'a> = &'a dyn Fn(usize, Vec3) -> Vec3;

    /// The joint gap and the joints without one, or the change that keeps it from being a value.
    type Judged = Result<(Option<f64>, Vec<(usize, usize)>), f64>;

    fn gap_of(
        problem: &AssemblyProblem<'_>,
        levels: [(Vec<TetMesh>, f64, Moved<'_>); 2],
    ) -> Judged {
        let [coarse, refined] = levels.map(|(m, h, moved)| solved(problem, m, h, moved));
        match super::super::tests::judge(&coarse, &refined) {
            super::super::AssemblyConvergence::Converged(r) => Ok((
                r.joint_gap.map(|g| (g.value * 1e6).round() / 1e6),
                r.gaps_missed,
            )),
            super::super::AssemblyConvergence::NonConverged { detail, .. } => {
                Err((detail.relative_change * 1e6).round() / 1e6)
            }
            other => panic!("{other:?}"),
        }
    }

    const FLOOR: (Vec3, Vec3) = ([0.0, 0.0, -2.0], [40.0, 10.0, 2.0]);
    const STEADY: (Vec3, Vec3) = ([30.0, 0.0, 0.0], [5.0, 5.0, 2.0]);

    fn up(z: f64) -> Vec3 {
        [0.0, 0.0, z]
    }

    #[test]
    fn a_wedge_that_touches_with_its_edge_only_has_a_gap() {
        let parts = Parts::new(crate::LoadCase::new("wedge"));
        // The play grows from 0.098 to 0.398 mm: 0.7 % of the face is within 0.1 mm.
        let wedge = |p: Vec3| [p[0], p[1], p[2] + 0.098 + 0.03 * p[0]];
        let meshes = |n: usize| {
            vec![
                body(&[(FLOOR.0, FLOOR.1, [4 * n, n, 1])], |p| p),
                body(&[(STEADY.0, STEADY.1, [n, n, 1])], |p| p),
                body(&[([0.0; 3], [10.0, 10.0, 2.0], [2 * n, 2 * n, 1])], wedge),
            ]
        };
        let surfaces: Vec<_> = meshes(1).iter().map(skin).collect();
        let mut problem = with_surfaces(&parts, CONTACT, &surfaces);
        problem.contact_distance = 0.45;
        let moved = |b: usize, p: Vec3| match b {
            1 => up(0.02),
            2 => up(0.08 - 0.008 * p[0]),
            _ => up(0.0),
        };
        let got = gap_of(
            &problem,
            [(meshes(2), 5.0, &moved), (meshes(3), 3.0, &moved)],
        );
        assert_eq!(got, Ok((Some(0.08), vec![])));
    }

    #[test]
    fn a_pad_between_the_nodes_of_the_other_face_has_a_gap() {
        let parts = Parts::new(crate::LoadCase::new("pad"));
        let pad = ([4.8, 1.0, 0.09], [0.4, 8.0, 2.0]);
        let meshes = |n: usize, alone: bool| {
            let mut out = vec![
                body(&[(pad.0, pad.1, [1, 2 * n, 1])], |p| p),
                body(&[(FLOOR.0, FLOOR.1, [n, 2, 1])], |p| p),
            ];
            if !alone {
                out.push(body(&[(STEADY.0, STEADY.1, [2, 2, 1])], |p| p));
            }
            out
        };
        for alone in [false, true] {
            let surfaces: Vec<_> = meshes(1, alone).iter().map(skin).collect();
            let mut problem = with_surfaces(&parts, CONTACT, &surfaces);
            problem.contact_distance = 0.45;
            // The rows of nodes along x: 40 / 6 mm and 40 / 14 mm apart.
            let moved = |b: usize, _: Vec3| up([0.08, 0.0, 0.02][b]);
            let got = gap_of(
                &problem,
                [
                    (meshes(3, alone), 13.0, &moved),
                    (meshes(7, alone), 6.0, &moved),
                ],
            );
            assert_eq!(got, Ok((Some(0.08), vec![])), "alone: {alone}");
        }
    }

    #[test]
    fn each_foot_of_a_beam_is_compared_with_itself() {
        let parts = Parts::new(crate::LoadCase::new("feet"));
        let meshes = |n: usize| {
            let foot = |x: f64| ([x, 2.0, 0.0], [4.0, 4.0, 2.0], [n, n, 1]);
            vec![
                body(&[(FLOOR.0, FLOOR.1, [8 * n, 2 * n, 1])], |p| p),
                body(&[foot(2.0), foot(30.0)], |p| p),
            ]
        };
        let surfaces: Vec<_> = meshes(1).iter().map(skin).collect();
        let mut problem = with_surfaces(&parts, CONTACT, &surfaces);
        problem.contact_distance = 0.45;
        let lifted = |left: f64, right: f64| {
            move |b: usize, p: Vec3| match (b, p[0] < 15.0) {
                (0, _) => up(0.0),
                (_, true) => up(left),
                (_, false) => up(right),
            }
        };
        let (coarse, refined) = (lifted(0.02, 0.08), lifted(0.08, 0.02));
        let got = gap_of(
            &problem,
            [(meshes(2), 2.0, &coarse), (meshes(3), 1.3, &refined)],
        );
        assert_eq!(got, Err(0.75));
    }

    #[test]
    fn of_two_equal_gaps_the_one_that_grows_decides_in_either_order() {
        let parts = Parts::new(crate::LoadCase::new("tie"));
        let foot = |x: f64, n: usize| body(&[([x, 2.0, 0.0], [4.0, 4.0, 2.0], [n, n, 1])], |p| p);
        for growing in [1, 2] {
            let meshes = |n: usize| {
                vec![
                    body(&[(FLOOR.0, FLOOR.1, [8 * n, 2 * n, 1])], |p| p),
                    foot(2.0, n),
                    foot(30.0, n),
                ]
            };
            let surfaces: Vec<_> = meshes(1).iter().map(skin).collect();
            let mut problem = with_surfaces(&parts, CONTACT, &surfaces);
            problem.contact_distance = 0.45;
            let lifted = |least: f64| {
                move |b: usize, _: Vec3| match b {
                    0 => up(0.0),
                    b if b == growing => up(least),
                    _ => up(0.08),
                }
            };
            let (coarse, refined) = (lifted(0.04), lifted(0.08));
            let got = gap_of(
                &problem,
                [(meshes(2), 2.0, &coarse), (meshes(3), 1.3, &refined)],
            );
            assert_eq!(got, Err(0.5), "body {growing} grows");
        }
    }

    #[test]
    fn a_sheet_between_two_jaws_touches_them_with_its_two_faces_only() {
        let parts = Parts::new(crate::LoadCase::new("jaws"));
        let clip = |n: usize| {
            let jaw = |z: f64| ([0.0, 0.0, z], [10.0, 10.0, 0.12], [n, n, 1]);
            body(&[jaw(-0.12), jaw(0.14)], |p| p)
        };
        let sheet = |n: usize| body(&[([0.0, 0.0, 0.02], [10.0, 10.0, 0.1], [n, n, 1])], |p| p);
        for clip_first in [true, false] {
            let meshes = |n: usize| {
                let mut out = vec![clip(n), sheet(n)];
                if !clip_first {
                    out.reverse();
                }
                out
            };
            let surfaces: Vec<_> = meshes(1).iter().map(skin).collect();
            let mut problem = with_surfaces(&parts, CONTACT, &surfaces);
            problem.contact_distance = 0.45;
            let all = places(&problem);
            let area: f64 = all.iter().map(|p| p.area).sum();
            let model = found(&problem, meshes(2));
            let mesh: f64 = model.interfaces[0].overlaps.iter().map(|o| o.area).sum();
            // Two faces of 10 x 10 mm; the outer face of a jaw is 0.24 mm behind the sheet's.
            assert_eq!(all.len(), 2, "clip first: {clip_first}");
            assert!((area - 200.0).abs() < 1e-6, "{area} mm²");
            assert!((mesh - 200.0).abs() < 1e-6, "{mesh} mm² on the mesh");
            // The chords of a round sheet are off it by more than half its thickness.
            let lowered = |mut mesh: TetMesh| {
                mesh.nodes.iter_mut().for_each(|p| p[2] -= 0.07);
                mesh
            };
            let mut model = found(&problem, meshes(2).into_iter().map(lowered).collect());
            measure(&problem, &mut model, &all, 5.0, &[]).unwrap();
            for i in &model.interfaces {
                assert!((i.joint.area - 100.0).abs() < 1e-6, "{} mm²", i.joint.area);
            }
        }
    }

    #[test]
    fn a_tilted_joint_is_the_same_whichever_part_comes_first() {
        let parts = Parts::new(crate::LoadCase::new("angled"));
        let flat = |n: usize| body(&[([-10.0, 0.0, -2.0], [10.0, 10.0, 2.0], [n, n, 1])], |p| p);
        // A 26.6° slope over the end of a flat support, 0.25 mm above it at its own end.
        for start in [-0.1, -0.6] {
            let slope = |n: usize| {
                body(&[([start, 0.0, 0.0], [10.0, 10.0, 2.0], [n, n, 1])], |p| {
                    [p[0], p[1], p[2] + 0.25 + 0.5 * (p[0] - start)]
                })
            };
            let mut seen = Vec::new();
            for slope_first in [false, true] {
                let meshes = |n: usize| {
                    let mut out = vec![flat(n), slope(n)];
                    if slope_first {
                        out.reverse();
                    }
                    out
                };
                let surfaces: Vec<_> = meshes(1).iter().map(skin).collect();
                let mut problem = with_surfaces(&parts, CONTACT, &surfaces);
                problem.contact_distance = 0.45;
                problem.joined.push((0, 1, "rest".into()));
                let all = places(&problem);
                check_joined(&problem, &all).unwrap();
                let model = found(&problem, meshes(4));
                let mesh = model.interfaces[0].overlaps.iter().map(|o| o.area);
                seen.push([all.iter().map(|p| p.area).sum::<f64>(), mesh.sum()]);
            }
            assert!(seen[0][0] > 0.0, "{seen:?}");
            for k in 0..2 {
                let (one, other) = (seen[0][k], seen[1][k]);
                assert!(
                    (one - other).abs() < 1e-9 * one,
                    "from {start} mm: {seen:?}"
                );
            }
        }
    }

    #[test]
    fn a_pin_in_its_hole_is_one_joint_with_its_whole_area() {
        let parts = Parts::new(crate::LoadCase::new("pin"));
        // Walls of n sides, seen from outside the material, 8 mm high.
        let wall = |r: f64, n: usize, outward: bool| {
            let at = |k: usize, z: f64| {
                let (sin, cos) = (std::f64::consts::TAU * k as f64 / n as f64).sin_cos();
                [r * cos, r * sin, z]
            };
            let side = |k: usize| {
                let (a, b, c, d) = (at(k, 0.0), at(k + 1, 0.0), at(k + 1, 8.0), at(k, 8.0));
                let sides = [[a, b, c], [a, c, d]];
                sides.map(|[x, y, z]| if outward { [x, y, z] } else { [x, z, y] })
            };
            (0..n).flat_map(side).collect::<Vec<_>>()
        };
        for (play, touches) in [(0.05, true), (0.3, false)] {
            let mut areas = Vec::new();
            for pin_first in [true, false] {
                let mut surfaces = [wall(1.0, 24, true), wall(1.0 + play, 31, false)];
                if !pin_first {
                    surfaces.reverse();
                }
                let mut problem = with_surfaces(&parts, CONTACT, &surfaces);
                problem.contact_distance = 0.45;
                let all = places(&problem);
                assert_eq!(all.len(), 1, "{play} mm of play");
                assert_eq!(!all[0].touching.is_empty(), touches);
                areas.push(all[0].area);
            }
            // Between the pin's area and that of the hole.
            let [pin, hole] = [1.0, 1.0 + play].map(|r| std::f64::consts::TAU * r * 8.0);
            assert!((0.97 * pin..hole).contains(&areas[0]), "{areas:?}");
            assert!((areas[0] - areas[1]).abs() < 1e-9 * hole, "{areas:?}");
        }
    }

    #[test]
    fn a_tie_binds_the_nodes_of_the_same_part_whichever_comes_first() {
        let parts = Parts::new(crate::LoadCase::new("glued"));
        let low = || body(&[(FLOOR.0, FLOOR.1, [8, 2, 1])], |p| p);
        for (up, size) in [
            ([4.0, 2.0, 0.0], [6.0, 6.0, 2.0]),
            ([0.0; 3], [40.0, 10.0, 2.0]),
            ([0.0, 0.0, 0.05], [40.0, 10.0, 2.0]),
        ] {
            let mut held = Vec::new();
            for up_first in [false, true] {
                let mut meshes = vec![low(), body(&[(up, size, [3, 3, 1])], |p| p)];
                if up_first {
                    meshes.reverse();
                }
                let surfaces: Vec<_> = meshes.iter().map(skin).collect();
                let problem = with_surfaces(&parts, InterfaceModel::Tied, &surfaces);
                let mut model = found(&problem, meshes);
                measure(&problem, &mut model, &places(&problem), 5.0, &[]).unwrap();
                let nodes = model.interfaces[0].held.keys();
                let of_up = |&n: &u32| (n as usize >= model.bodies[1].node_off) != up_first;
                held.push((nodes.len(), nodes.clone().all(of_up)));
            }
            assert_eq!(
                held[0], held[1],
                "a face of {size:?} mm on one of 40 x 10 mm"
            );
        }
    }

    #[test]
    fn a_tie_ends_where_the_joint_of_the_geometry_ends() {
        let parts = Parts::new(crate::LoadCase::new("slope"));
        let flat = |n: usize| body(&[(FLOOR.0, FLOOR.1, [4 * n, n, 1])], |p| p);
        // The play grows from 0 to 0.4 mm over the first facets, 2 mm wide.
        let slope = |n: usize| {
            body(&[([0.0; 3], [10.0, 10.0, 2.0], [n, n, 1])], |p| {
                [p[0], p[1], p[2] + 0.2 * p[0]]
            })
        };
        let surfaces = [skin(&flat(1)), skin(&slope(1))];
        let problem = with_surfaces(&parts, InterfaceModel::Tied, &surfaces);
        let mut model = found(&problem, vec![flat(5), slope(5)]);
        measure(&problem, &mut model, &places(&problem), 2.0, &[]).unwrap();
        let i = &model.interfaces[0];
        let far = i.held.keys().map(|&n| model.mesh.nodes[n as usize][0]);
        let far = far.fold(0.0, f64::max);
        // The contact distance is 0.3 mm: at x = 1.5 mm.
        assert_eq!(far, 1.0, "the nodes are 1 mm apart");
    }

    #[test]
    fn a_turned_foot_is_meshed_as_finely_and_nothing_else() {
        let parts = Parts::new(crate::LoadCase::new("turned"));
        for degrees in [0.0_f64, 30.0, 45.0, 80.0] {
            let (sin, cos) = degrees.to_radians().sin_cos();
            let turn = |p: Vec3| {
                [
                    20.0 + cos * p[0] - sin * p[1],
                    20.0 + sin * p[0] + cos * p[1],
                    p[2],
                ]
            };
            let foot = body(&[([-4.5, -0.5, 5.0], [9.0, 1.0, 4.0], [1, 1, 1])], turn);
            let surfaces = [surface(&[plate()]), skin(&foot)];
            let problem = with_surfaces(&parts, CONTACT, &surfaces);
            let sizes = local_sizes(&problem, &places(&problem), 2.0);
            assert!(!sizes.is_empty(), "turned by {degrees} degrees");
            assert!(sizes.iter().all(|l| (l.size - 1.0 / 3.0).abs() < 1e-6));
            let finer = |x: f64, y: f64| {
                let at = turn([x, y, 5.0]);
                let holds = |l: &LocalSize| (0..3).all(|k| (l.min[k]..=l.max[k]).contains(&at[k]));
                sizes.iter().any(holds)
            };
            for x in [-4.4, -2.0, 0.0, 3.0, 4.4] {
                assert!(
                    finer(x, -0.4) && finer(x, 0.4),
                    "{degrees} degrees, {x} mm along"
                );
                assert!(
                    !finer(x, -2.9) && !finer(x, 2.9),
                    "{degrees} degrees, {x} mm along"
                );
            }
        }
    }
}
