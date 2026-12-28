use std::collections::BTreeMap;

use rstar::{RTree, RTreeObject, AABB};

/// A point or vector in 3D, mm.
pub type Vec3 = [f64; 3];

pub(crate) fn sub(a: Vec3, b: Vec3) -> Vec3 {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}
pub(crate) fn add(a: Vec3, b: Vec3) -> Vec3 {
    [a[0] + b[0], a[1] + b[1], a[2] + b[2]]
}
pub(crate) fn scale(a: Vec3, s: f64) -> Vec3 {
    [a[0] * s, a[1] * s, a[2] * s]
}
pub(crate) fn dot(a: Vec3, b: Vec3) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}
pub(crate) fn cross(a: Vec3, b: Vec3) -> Vec3 {
    [
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    ]
}
pub(crate) fn norm(a: Vec3) -> f64 {
    dot(a, a).sqrt()
}

/// Squared distance from `p` to triangle `(a, b, c)` (Ericson, *Real-Time
/// Collision Detection*, §5.1.5 closest point on triangle).
pub(crate) fn point_triangle_dist2(p: Vec3, a: Vec3, b: Vec3, c: Vec3) -> f64 {
    let ab = sub(b, a);
    let ac = sub(c, a);
    let ap = sub(p, a);
    let d1 = dot(ab, ap);
    let d2 = dot(ac, ap);
    let closest = if d1 <= 0.0 && d2 <= 0.0 {
        a
    } else {
        let bp = sub(p, b);
        let d3 = dot(ab, bp);
        let d4 = dot(ac, bp);
        if d3 >= 0.0 && d4 <= d3 {
            b
        } else {
            let vc = d1 * d4 - d3 * d2;
            if vc <= 0.0 && d1 >= 0.0 && d3 <= 0.0 {
                let v = d1 / (d1 - d3);
                add(a, scale(ab, v))
            } else {
                let cp = sub(p, c);
                let d5 = dot(ab, cp);
                let d6 = dot(ac, cp);
                if d6 >= 0.0 && d5 <= d6 {
                    c
                } else {
                    let vb = d5 * d2 - d1 * d6;
                    if vb <= 0.0 && d2 >= 0.0 && d6 <= 0.0 {
                        let w = d2 / (d2 - d6);
                        add(a, scale(ac, w))
                    } else {
                        let va = d3 * d6 - d5 * d4;
                        if va <= 0.0 && (d4 - d3) >= 0.0 && (d5 - d6) >= 0.0 {
                            let w = (d4 - d3) / ((d4 - d3) + (d5 - d6));
                            add(b, scale(sub(c, b), w))
                        } else {
                            let denom = 1.0 / (va + vb + vc);
                            let v = vb * denom;
                            let w = vc * denom;
                            add(a, add(scale(ab, v), scale(ac, w)))
                        }
                    }
                }
            }
        }
    };
    let d = sub(p, closest);
    dot(d, d)
}

struct Tri {
    a: Vec3,
    b: Vec3,
    c: Vec3,
}

impl RTreeObject for Tri {
    type Envelope = AABB<[f64; 3]>;
    fn envelope(&self) -> Self::Envelope {
        let mut lo = self.a;
        let mut hi = self.a;
        for p in [self.b, self.c] {
            for k in 0..3 {
                lo[k] = lo[k].min(p[k]);
                hi[k] = hi[k].max(p[k]);
            }
        }
        AABB::from_corners(lo, hi)
    }
}

pub(crate) struct TriangleIndex {
    tree: RTree<Tri>,
}

impl TriangleIndex {
    pub(crate) fn new(tris: impl IntoIterator<Item = [Vec3; 3]>) -> TriangleIndex {
        let tris: Vec<Tri> = tris.into_iter().map(|[a, b, c]| Tri { a, b, c }).collect();
        TriangleIndex {
            tree: RTree::bulk_load(tris),
        }
    }

    /// `true` when some triangle is within `d` (inclusive) of `p`.
    pub(crate) fn within(&self, p: Vec3, d: f64) -> bool {
        let env = AABB::from_corners(
            [p[0] - d, p[1] - d, p[2] - d],
            [p[0] + d, p[1] + d, p[2] + d],
        );
        let d2 = d * d;
        self.tree
            .locate_in_envelope_intersecting(env)
            .any(|t| point_triangle_dist2(p, t.a, t.b, t.c) <= d2)
    }
}

pub(crate) fn point_segment_dist2(p: Vec3, a: Vec3, b: Vec3) -> f64 {
    let d = sub(p, closest_on_segment(p, a, b));
    dot(d, d)
}

pub(crate) fn closest_on_segment(p: Vec3, a: Vec3, b: Vec3) -> Vec3 {
    let ab = sub(b, a);
    let len2 = dot(ab, ab);
    let t = if len2 > 0.0 {
        (dot(sub(p, a), ab) / len2).clamp(0.0, 1.0)
    } else {
        0.0
    };
    add(a, scale(ab, t))
}

struct Seg {
    a: Vec3,
    b: Vec3,
    /// The segment's position in the input of [`SegmentIndex::new`].
    id: usize,
}

impl RTreeObject for Seg {
    type Envelope = AABB<[f64; 3]>;
    fn envelope(&self) -> Self::Envelope {
        let lo = [
            self.a[0].min(self.b[0]),
            self.a[1].min(self.b[1]),
            self.a[2].min(self.b[2]),
        ];
        let hi = [
            self.a[0].max(self.b[0]),
            self.a[1].max(self.b[1]),
            self.a[2].max(self.b[2]),
        ];
        AABB::from_corners(lo, hi)
    }
}

pub(crate) struct SegmentIndex {
    tree: RTree<Seg>,
}

impl SegmentIndex {
    pub(crate) fn new(segs: impl IntoIterator<Item = [Vec3; 2]>) -> SegmentIndex {
        let segs: Vec<Seg> = segs
            .into_iter()
            .enumerate()
            .map(|(id, [a, b])| Seg { a, b, id })
            .collect();
        SegmentIndex {
            tree: RTree::bulk_load(segs),
        }
    }

    /// The distance from `p` to the nearest segment, the nearest point on it and the segment's
    /// position in the input, when it is at most `d` (inclusive; ties: the first in input order).
    pub(crate) fn nearest_within_id(&self, p: Vec3, d: f64) -> Option<(f64, Vec3, usize)> {
        self.nearest_where(p, d, |_, _| true)
    }

    /// [`SegmentIndex::nearest_within_id`] of the segments that are `wanted`, by their nearest point
    /// and position in the input.
    fn nearest_where(
        &self,
        p: Vec3,
        d: f64,
        wanted: impl Fn(Vec3, usize) -> bool,
    ) -> Option<(f64, Vec3, usize)> {
        let env = AABB::from_corners(
            [p[0] - d, p[1] - d, p[2] - d],
            [p[0] + d, p[1] + d, p[2] + d],
        );
        let d2 = d * d;
        self.tree
            .locate_in_envelope_intersecting(env)
            .map(|s| {
                let q = closest_on_segment(p, s.a, s.b);
                let v = sub(p, q);
                (dot(v, v), q, s.id)
            })
            .filter(|&(q2, q, id)| q2 <= d2 && wanted(q, id))
            .reduce(|a, b| {
                if b.0 < a.0 || (b.0 == a.0 && b.2 < a.2) {
                    b
                } else {
                    a
                }
            })
            .map(|(q2, q, id)| (q2.sqrt(), q, id))
    }

    /// The input positions of every segment within `d` (inclusive) of `p`, unordered.
    pub(crate) fn ids_within(&self, p: Vec3, d: f64) -> impl Iterator<Item = usize> + '_ {
        let env = AABB::from_corners(
            [p[0] - d, p[1] - d, p[2] - d],
            [p[0] + d, p[1] + d, p[2] + d],
        );
        let d2 = d * d;
        self.tree
            .locate_in_envelope_intersecting(env)
            .filter(move |s| point_segment_dist2(p, s.a, s.b) <= d2)
            .map(|s| s.id)
    }
}

/// Segments that form chains: two belong together where they share an end.
pub(crate) struct Chains {
    index: SegmentIndex,
    next: Vec<Vec<usize>>,
}

/// Two segments that are so few steps along a chain apart are one stretch of it: round a corner, or
/// round a tooth of an edge that runs across the elements of a mesh.
const ONE_STRETCH: usize = 6;

impl Chains {
    pub(crate) fn new(segs: &[[Vec3; 2]]) -> Chains {
        let mut at: BTreeMap<[u64; 3], Vec<usize>> = BTreeMap::new();
        for (i, seg) in segs.iter().enumerate() {
            for end in seg {
                at.entry(end.map(f64::to_bits)).or_default().push(i);
            }
        }
        let next = segs.iter().map(|seg| {
            let with = seg.iter().filter_map(|end| at.get(&end.map(f64::to_bits)));
            with.flatten().copied().collect()
        });
        Chains {
            next: next.collect(),
            index: SegmentIndex::new(segs.iter().copied()),
        }
    }

    /// The nearest point of a segment to `p` within `d`, and the nearest one on the other side of `p`
    /// that is at most `far` times as far away: seen from `p` more than 120° apart, on two stretches,
    /// and with no other segment half-way between them.
    pub(crate) fn on_both_sides(&self, p: Vec3, d: f64, far: f64) -> Option<[Vec3; 2]> {
        let (r, a, first) = self.index.nearest_within_id(p, d)?;
        let mut stretch = vec![first];
        for _ in 0..ONE_STRETCH {
            let more = stretch.iter().filter_map(|&s| self.next.get(s)).flatten();
            stretch = sorted(stretch.iter().chain(more).copied());
        }
        let to = sub(a, p);
        let opposite = |b: Vec3, id: usize| {
            let v = sub(b, p);
            let gap = norm(sub(b, a));
            let middle = scale(add(a, b), 0.5);
            dot(to, v) < -0.5 * r * norm(v)
                && !stretch.contains(&id)
                && self.index.nearest_within_id(middle, 0.4 * gap).is_none()
        };
        let (_, b, _) = self.index.nearest_where(p, d.min(far * r), opposite)?;
        Some([a, b])
    }
}

/// The closest point of triangle `(a, b, c)` to `p` and its barycentric coordinates
/// `(1 − v − w, v, w)` (Ericson §5.1.5, the same regions as [`point_triangle_dist2`]).
pub(crate) fn closest_on_triangle(p: Vec3, a: Vec3, b: Vec3, c: Vec3) -> (Vec3, [f64; 3]) {
    let ab = sub(b, a);
    let ac = sub(c, a);
    let ap = sub(p, a);
    let (d1, d2) = (dot(ab, ap), dot(ac, ap));
    if d1 <= 0.0 && d2 <= 0.0 {
        return (a, [1.0, 0.0, 0.0]);
    }
    let bp = sub(p, b);
    let (d3, d4) = (dot(ab, bp), dot(ac, bp));
    if d3 >= 0.0 && d4 <= d3 {
        return (b, [0.0, 1.0, 0.0]);
    }
    let vc = d1 * d4 - d3 * d2;
    if vc <= 0.0 && d1 >= 0.0 && d3 <= 0.0 {
        let v = d1 / (d1 - d3);
        return (add(a, scale(ab, v)), [1.0 - v, v, 0.0]);
    }
    let cp = sub(p, c);
    let (d5, d6) = (dot(ab, cp), dot(ac, cp));
    if d6 >= 0.0 && d5 <= d6 {
        return (c, [0.0, 0.0, 1.0]);
    }
    let vb = d5 * d2 - d1 * d6;
    if vb <= 0.0 && d2 >= 0.0 && d6 <= 0.0 {
        let w = d2 / (d2 - d6);
        return (add(a, scale(ac, w)), [1.0 - w, 0.0, w]);
    }
    let va = d3 * d6 - d5 * d4;
    if va <= 0.0 && (d4 - d3) >= 0.0 && (d5 - d6) >= 0.0 {
        let w = (d4 - d3) / ((d4 - d3) + (d5 - d6));
        return (add(b, scale(sub(c, b), w)), [0.0, 1.0 - w, w]);
    }
    let denom = 1.0 / (va + vb + vc);
    let (v, w) = (vb * denom, vc * denom);
    (add(a, add(scale(ab, v), scale(ac, w))), [1.0 - v - w, v, w])
}

struct IdTri {
    id: usize,
    tri: Tri,
}

impl RTreeObject for IdTri {
    type Envelope = AABB<[f64; 3]>;
    fn envelope(&self) -> Self::Envelope {
        self.tri.envelope()
    }
}

fn sorted(ids: impl Iterator<Item = usize>) -> Vec<usize> {
    let mut ids: Vec<usize> = ids.collect();
    ids.sort_unstable();
    ids.dedup();
    ids
}

pub(crate) struct NearestTriangles {
    tree: RTree<IdTri>,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub(crate) struct Nearest {
    pub id: usize,
    /// The distance, mm.
    pub distance: f64,
    pub point: Vec3,
    pub bary: [f64; 3],
}

impl NearestTriangles {
    pub(crate) fn new(tris: impl IntoIterator<Item = (usize, [Vec3; 3])>) -> NearestTriangles {
        let tris: Vec<IdTri> = tris
            .into_iter()
            .map(|(id, [a, b, c])| IdTri {
                id,
                tri: Tri { a, b, c },
            })
            .collect();
        NearestTriangles {
            tree: RTree::bulk_load(tris),
        }
    }

    /// The numbers of the triangles whose box is within `d` of the box `lo..hi`, ascending.
    pub(crate) fn near(&self, lo: Vec3, hi: Vec3, d: f64) -> Vec<usize> {
        let env = AABB::from_corners(lo.map(|x| x - d), hi.map(|x| x + d));
        let hits = self.tree.locate_in_envelope_intersecting(env);
        sorted(hits.map(|t| t.id))
    }

    /// The numbers of the triangles within `d` of `p`, ascending.
    pub(crate) fn within(&self, p: Vec3, d: f64) -> Vec<usize> {
        let env = AABB::from_corners(p.map(|x| x - d), p.map(|x| x + d));
        let hits = self.tree.locate_in_envelope_intersecting(env);
        let near = |t: &&IdTri| point_triangle_dist2(p, t.tri.a, t.tri.b, t.tri.c) <= d * d;
        sorted(hits.filter(near).map(|t| t.id))
    }

    /// The triangle nearest to `p` within `d` (inclusive); ties go to the lower number.
    pub(crate) fn nearest(&self, p: Vec3, d: f64) -> Option<Nearest> {
        self.nearest_of(p, d, |_| true)
    }

    /// [`NearestTriangles::nearest`] of the triangles whose number is `wanted`.
    pub(crate) fn nearest_of(
        &self,
        p: Vec3,
        d: f64,
        wanted: impl Fn(usize) -> bool,
    ) -> Option<Nearest> {
        let env = AABB::from_corners(
            [p[0] - d, p[1] - d, p[2] - d],
            [p[0] + d, p[1] + d, p[2] + d],
        );
        let mut best: Option<Nearest> = None;
        let near = self.tree.locate_in_envelope_intersecting(env);
        for t in near.filter(|t| wanted(t.id)) {
            let (q, bary) = closest_on_triangle(p, t.tri.a, t.tri.b, t.tri.c);
            let dist = norm(sub(p, q));
            if dist > d {
                continue;
            }
            let better = match &best {
                None => true,
                Some(b) => dist < b.distance || (dist == b.distance && t.id < b.id),
            };
            if better {
                best = Some(Nearest {
                    id: t.id,
                    distance: dist,
                    point: q,
                    bary,
                });
            }
        }
        best
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn closest_point_and_barycentrics() {
        let (a, b, c) = ([0.0, 0.0, 0.0], [2.0, 0.0, 0.0], [0.0, 2.0, 0.0]);
        let (q, w) = closest_on_triangle([0.5, 0.5, 3.0], a, b, c);
        assert_eq!(q, [0.5, 0.5, 0.0]);
        assert!((w[0] - 0.5).abs() < 1e-12 && (w[1] - 0.25).abs() < 1e-12);
        let (q, w) = closest_on_triangle([3.0, -1.0, 0.0], a, b, c);
        assert_eq!((q, w), (b, [0.0, 1.0, 0.0]));
        let idx = NearestTriangles::new([(7, [a, b, c]), (3, [a, b, c])]);
        let n = idx.nearest([0.5, 0.5, 1.0], 2.0).unwrap();
        assert_eq!(n.id, 3);
        assert!((n.distance - 1.0).abs() < 1e-12);
        assert!(idx.nearest([0.5, 0.5, 5.0], 2.0).is_none());
    }

    #[test]
    fn point_triangle_regions() {
        let (a, b, c) = ([0.0, 0.0, 0.0], [1.0, 0.0, 0.0], [0.0, 1.0, 0.0]);
        // Above the face interior.
        assert!((point_triangle_dist2([0.25, 0.25, 2.0], a, b, c) - 4.0).abs() < 1e-12);
        // Beyond vertex b.
        assert!((point_triangle_dist2([2.0, 0.0, 0.0], a, b, c) - 1.0).abs() < 1e-12);
        // Beyond edge bc.
        let d2 = point_triangle_dist2([1.0, 1.0, 0.0], a, b, c);
        assert!((d2 - 0.5).abs() < 1e-12, "{d2}");
        // Beyond edge ab.
        assert!((point_triangle_dist2([0.5, -3.0, 0.0], a, b, c) - 9.0).abs() < 1e-12);
    }

    #[test]
    fn segment_distance_and_index() {
        let (a, b) = ([0.0, 0.0, 0.0], [2.0, 0.0, 0.0]);
        assert!((point_segment_dist2([1.0, 1.0, 0.0], a, b) - 1.0).abs() < 1e-12);
        assert!((point_segment_dist2([3.0, 0.0, 0.0], a, b) - 1.0).abs() < 1e-12);
        assert!((point_segment_dist2([-1.0, 0.0, 1.0], a, b) - 2.0).abs() < 1e-12);
        let idx = SegmentIndex::new([[a, b]]);
        assert!(idx.nearest_within_id([1.0, 0.5, 0.0], 0.5).is_some());
        assert!(idx.nearest_within_id([1.0, 0.51, 0.0], 0.5).is_none());
        assert_eq!(idx.ids_within([1.0, 0.5, 0.0], 0.5).count(), 1);
        assert_eq!(idx.ids_within([1.0, 0.51, 0.0], 0.5).count(), 0);
        // Ids are input positions; the nearest wins, a tie goes to the first.
        let far = [[0.0, 3.0, 0.0], [2.0, 3.0, 0.0]];
        let idx = SegmentIndex::new([far, [a, b], far]);
        let (r, q, id) = idx.nearest_within_id([1.0, 1.0, 0.0], 5.0).unwrap();
        assert_eq!((r, q, id), (1.0, [1.0, 0.0, 0.0], 1));
        assert_eq!(idx.nearest_within_id([1.0, 3.5, 0.0], 1.0).unwrap().2, 0);
        let mut near: Vec<usize> = idx.ids_within([1.0, 2.0, 0.0], 1.0).collect();
        near.sort_unstable();
        assert_eq!(near, vec![0, 2]);
    }

    #[test]
    fn index_within() {
        let idx = TriangleIndex::new([[[0.0, 0.0, 0.0], [1.0, 0.0, 0.0], [0.0, 1.0, 0.0]]]);
        assert!(idx.within([0.2, 0.2, 0.5], 0.5));
        assert!(!idx.within([0.2, 0.2, 0.51], 0.5));
    }

    #[test]
    fn the_two_sides_of_a_closed_rim_are_two_edges() {
        // Round 10 mm × 2 mm in steps of 1 mm.
        let along = |x: i32| [f64::from(x), 0.0, 0.0];
        let back = |x: i32| [f64::from(x), 2.0, 0.0];
        let mut points: Vec<Vec3> = (0..=10).map(along).collect();
        points.push([10.0, 1.0, 0.0]);
        points.extend((0..=10).rev().map(back));
        points.push([0.0, 1.0, 0.0]);
        let n = points.len();
        let segs: Vec<[Vec3; 2]> = (0..n).map(|i| [points[i], points[(i + 1) % n]]).collect();
        let rim = Chains::new(&segs);
        let sides = rim.on_both_sides([5.5, 0.7, 0.0], 5.0, 2.5);
        assert_eq!(sides, Some([[5.5, 0.0, 0.0], [5.5, 2.0, 0.0]]));
        assert_eq!(
            rim.on_both_sides([5.5, 0.5, 0.0], 5.0, 2.5),
            None,
            "too near"
        );
        assert_eq!(
            rim.on_both_sides([5.5, -1.0, 0.0], 5.0, 2.5),
            None,
            "outside"
        );
        assert_eq!(rim.on_both_sides([5.5, 0.0, 0.0], 5.0, 2.5), None, "on it");
    }

    #[test]
    fn the_teeth_of_a_rim_that_cuts_through_elements_are_one_edge() {
        let tip = |i: i32| [f64::from(i), if i % 2 == 0 { 0.0 } else { 0.8 }, 0.0];
        let segs: Vec<[Vec3; 2]> = (0..20).map(|i| [tip(i), tip(i + 1)]).collect();
        let rim = Chains::new(&segs);
        for k in 0..200 {
            let p = [
                5.0 + 0.05 * f64::from(k % 20),
                0.08 * f64::from(k / 20),
                0.0,
            ];
            assert_eq!(rim.on_both_sides(p, 5.0, 2.5), None, "{p:?}");
        }
    }
}
