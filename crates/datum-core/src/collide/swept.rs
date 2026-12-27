//! What two meshes share while one of them goes straight on, for EVERY pose of a stretch of its way.
//!
//! Along a line in the direction of travel a body is a row of spans, and what two of them share grows
//! or shrinks evenly until an end of a span of one passes an end of a span of the other. So the
//! common volume bends only where a face of the moving body passes a face of the still one, and by the
//! area the two have in common, seen along the way. A face that lies along the way, and so two bodies
//! that slide on each other, bend nothing.
//!
//! What this is for: a sweep knows the common volume at some poses. Between two of them it lies on the
//! straight line through both, but for what the bends in between add ([`Between::most`]): nothing for
//! a part that slides out of its pocket, the wall for one that has gone through it.

use super::{clip_polygon, cross, dot, moved_tri, scale, sub, Aabb, MeshInstance, Node, V};

/// The distance (mm) between two poses the common volume is worked out at.
///
/// So this is what stays unseen: between two poses the volume is higher than at them by at most half a
/// step times the area the bodies have in common along the way. That hides a wall thinner than about
/// 0.01 mm, and a peak just above what is allowed: with 1 mm³ allowed one of up to 1.04 mm³ in a wall of
/// 0.25 mm, of up to 1.25 mm³ in one of 0.05 mm.
const STEP_MM: f64 = 0.02;

/// The most poses of one stretch. One that needs more (over 20 mm, so only where a way of more than 80 m
/// is looked at in the most samples there are) is not read: a wider step would hide a wall.
const MAX_POSES: usize = 1024;

/// A face whose normal is nearer than this to square to the way lies along it.
const ALONG: f64 = 1e-7;

/// How the common volume of two bodies bends on a stretch of the way of one of them.
pub(crate) struct Between {
    lo: f64,
    step: f64,
    /// The second difference (mm³) of the common volume at each pose; none at the two ends.
    bends: Vec<f64>,
}

impl Between {
    /// `a` carried `lo..hi` mm along the unit `axis` past the still `b`. `None` when more boxes and
    /// triangles have to be looked at than are left of `work`, which they are taken from, or when the
    /// stretch needs more than [`MAX_POSES`].
    pub(crate) fn read(
        a: &MeshInstance,
        b: &MeshInstance,
        axis: V,
        (lo, hi): (f64, f64),
        work: &mut usize,
    ) -> Option<Between> {
        let steps = ((hi - lo) / STEP_MM).ceil().max(2.0);
        if steps > MAX_POSES as f64 {
            return None;
        }
        let steps = steps as usize;
        let mut out = Between {
            lo,
            step: (hi - lo) / steps as f64,
            bends: vec![0.0; steps + 1],
        };
        let (ma, mb) = (&*a.mesh, &*b.mesh);
        // All in the frame of `a`, seen along the way: two coordinates across it, then the one along.
        let back = a.pose.inverse();
        let (rel, way) = (back.compose(&b.pose), back.apply_dir(axis));
        let least = (0..3).min_by(|&i, &j| way[i].abs().total_cmp(&way[j].abs()))?;
        let u = cross(way, std::array::from_fn(|k| f64::from(k == least)));
        let u = scale(u, 1.0 / dot(u, u).sqrt());
        let v = cross(way, u);
        let seen = |t: [V; 3]| t.map(|p| [dot(p, u), dot(p, v), dot(p, way)]);
        // (`true`: it looks ahead.)
        let face = |t: [V; 3]| {
            let n = cross(sub(t[1], t[0]), sub(t[2], t[0]));
            let along = dot(n, way);
            (along.abs() > ALONG * dot(n, n).sqrt()).then(|| (along > 0.0, seen(t)))
        };
        let swept = |bb: &Aabb| {
            let at = |t: f64| Aabb {
                min: std::array::from_fn(|k| bb.min[k] + t * way[k]),
                max: std::array::from_fn(|k| bb.max[k] + t * way[k]),
            };
            at(lo).union(&at(hi))
        };
        let own = |n: &Node| n.start as usize..(n.start + n.count) as usize;
        let mut stack: Vec<(u32, u32)> = vec![(0, 0)];
        let mut theirs = Vec::new();
        while let Some((ia, ib)) = stack.pop() {
            *work = work.checked_sub(1)?;
            let (na, nb) = (ma.bvh.nodes[ia as usize], mb.bvh.nodes[ib as usize]);
            let still = nb.bb.moved(&rel);
            if swept(&na.bb).dist2(&still) > 0.0 {
                continue;
            }
            match (na.count > 0, nb.count > 0) {
                (true, true) => {
                    theirs.clear();
                    let of_b = mb.bvh.idx[own(&nb)].iter();
                    theirs.extend(of_b.filter_map(|&t| face(moved_tri(&rel, mb.tri(t)))));
                    if theirs.is_empty() {
                        continue;
                    }
                    for (ahead, t) in ma.bvh.idx[own(&na)].iter().filter_map(|&t| face(ma.tri(t))) {
                        *work = work.checked_sub(theirs.len())?;
                        for (other, s) in &theirs {
                            out.pass(&t, s, if ahead == *other { -1.0 } else { 1.0 });
                        }
                    }
                }
                (a_leaf, b_leaf) => {
                    if !a_leaf && (b_leaf || na.bb.surface() >= still.surface()) {
                        stack.extend([(na.start, ib), (na.start + 1, ib)]);
                    } else {
                        stack.extend([(ia, nb.start), (ia, nb.start + 1)]);
                    }
                }
            }
        }
        Some(out)
    }

    /// The triangle `a` passes the still `b`, both as [`Self::read`] sees them: from there on the
    /// common volume grows (`sign` 1) or shrinks (-1) by the area they have in common.
    fn pass(&mut self, a: &[V; 3], b: &[V; 3], sign: f64) {
        let ends = |t: &[V; 3], k: usize| {
            let (x, y, z) = (t[0][k], t[1][k], t[2][k]);
            (x.min(y).min(z), x.max(y).max(z))
        };
        let apart = |k: usize| {
            let ((a0, a1), (b0, b1)) = (ends(a, k), ends(b, k));
            a0 >= b1 || b0 >= a1
        };
        let ((a0, a1), (b0, b1)) = (ends(a, 2), ends(b, 2));
        if b0 - a1 >= self.at(self.last()) || b1 - a0 <= self.lo || apart(0) || apart(1) {
            return;
        }
        let turn =
            |p: &V, q: &V, r: &V| (q[0] - p[0]) * (r[1] - p[1]) - (q[1] - p[1]) * (r[0] - p[0]);
        let side = turn(&b[0], &b[1], &b[2]);
        // The part of `a` that `b` covers.
        let mut common = a.to_vec();
        for k in 0..3 {
            let (p, q) = (&b[k], &b[(k + 1) % 3]);
            common = clip_polygon(&common, |r| turn(p, q, &r) * side.signum());
            if common.len() < 3 {
                return;
            }
        }
        // How far each of its corners has to go to meet `b`.
        let far = |r: &V| {
            let (s, t) = (turn(&b[2], &b[0], r) / side, turn(&b[0], &b[1], r) / side);
            b[0][2] + s * (b[1][2] - b[0][2]) + t * (b[2][2] - b[0][2]) - r[2]
        };
        let far: Vec<f64> = common.iter().map(far).collect();
        for k in 1..common.len() - 1 {
            let area = 0.5 * turn(&common[0], &common[k], &common[k + 1]).abs();
            self.bend(sign * area, [far[0], far[k], far[k + 1]]);
        }
    }

    /// A triangle of `area` (mm²) whose corners meet the still body after `d` mm each.
    fn bend(&mut self, area: f64, mut d: [f64; 3]) {
        d.sort_by(f64::total_cmp);
        let [d1, d2, d3] = d;
        if area == 0.0 || !(d1.is_finite() && d3.is_finite()) {
            return;
        }
        // What has gone past at `t` (mm³): the integral of `max(t - d, 0)` over the triangle.
        let past = |t: f64| {
            if t <= d1 {
                0.0
            } else if t < d2 {
                area * (t - d1).powi(3) / (3.0 * (d2 - d1) * (d3 - d1))
            } else {
                let still_to_go = match t < d3 {
                    true => (d3 - t).powi(3) / (3.0 * (d3 - d1) * (d3 - d2)),
                    false => 0.0,
                };
                area * (t - (d1 + d2 + d3) / 3.0 + still_to_go)
            }
        };
        let from = ((d1 - self.lo) / self.step).floor().max(1.0);
        let to = ((d3 - self.lo) / self.step).ceil();
        let to = to.min((self.last() - 1) as f64);
        if from > to {
            return;
        }
        for k in from as usize..=to as usize {
            let [before, here, after] = [k - 1, k, k + 1].map(|k| past(self.at(k)));
            self.bends[k] += before - 2.0 * here + after;
        }
    }

    /// The number of the last pose (the first one is 0).
    pub(crate) fn last(&self) -> usize {
        self.bends.len() - 1
    }

    /// How far on the way (mm) pose `k` is.
    pub(crate) fn at(&self, k: usize) -> f64 {
        self.lo + self.step * k as f64
    }

    /// Between which poses, `i` and `j`, the common volume lies highest above the straight line
    /// through what it is at these two: the pose, and by how much (mm³).
    pub(crate) fn most(&self, i: usize, j: usize) -> (usize, f64) {
        self.off_the_line(i, j, 1.0)
    }

    /// [`Self::most`], but the lowest below it.
    pub(crate) fn least(&self, i: usize, j: usize) -> (usize, f64) {
        self.off_the_line(i, j, -1.0)
    }

    fn off_the_line(&self, i: usize, j: usize, side: f64) -> (usize, f64) {
        // The curve from 0 with slope 0 that bends as the volume does, less the straight line to its end.
        let (mut up, mut slope) = (0.0, 0.0);
        let mut heights = Vec::with_capacity(j - i);
        for bend in &self.bends[i + 1..=j] {
            up += slope;
            heights.push(up);
            slope += bend;
        }
        let each = up / (j - i) as f64;
        let mut best = (i, 0.0);
        for (k, up) in (1..).zip(heights) {
            let off = side * (up - each * k as f64);
            if off > best.1 {
                best = (i + k, off);
            }
        }
        best
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::assembly::Transform;
    use crate::collide::CollisionMesh;
    use std::sync::Arc;

    fn block(min: V, max: V) -> MeshInstance {
        let at = |c: u32| std::array::from_fn(|k| if c >> k & 1 == 0 { min[k] } else { max[k] });
        let corners: Vec<V> = (0..8).map(at).collect();
        let tris = [
            [0, 2, 3],
            [0, 3, 1],
            [4, 5, 7],
            [4, 7, 6],
            [0, 1, 5],
            [0, 5, 4],
            [2, 6, 7],
            [2, 7, 3],
            [0, 4, 6],
            [0, 6, 2],
            [1, 3, 7],
            [1, 7, 5],
        ];
        MeshInstance {
            mesh: Arc::new(CollisionMesh::new(&corners, &tris, 0.0).expect("a closed mesh")),
            pose: Transform::IDENTITY,
        }
    }

    fn most(a: &MeshInstance, b: &MeshInstance, axis: V, on: (f64, f64)) -> (f64, f64) {
        let mut work = 1_000_000;
        let found = Between::read(a, b, axis, on, &mut work).expect("enough work");
        let (k, more) = found.most(0, found.last());
        (found.at(k), more)
    }

    // Value: protects=a wall a part goes through between two looks is seen, with what the two share there;
    // fails_when=the bends of the common volume are added up with a wrong sign, area or place.
    #[test]
    fn a_sheet_through_a_wall_shares_its_own_thickness_with_it() {
        let sheet = block([0.0; 3], [10.0, 10.0, 0.5]);
        let wall = block([-5.0, -5.0, 1.0], [15.0, 5.0, 1.8]);
        // It meets the wall after 0.5 mm, is in it from 1.0 to 1.3, and past it after 1.8 mm.
        let up = [0.0, 0.0, 1.0];
        let (at, shared) = most(&sheet, &wall, up, (0.0, 2.0));
        assert!((1.0 - 1e-9..=1.3 + 1e-9).contains(&at), "{at}");
        assert!((shared - 10.0 * 5.0 * 0.5).abs() < 1e-9, "{shared}");
        // The same turned, along a way that is no axis.
        let turn = Transform::rotation(0.3, -0.5, 0.8, 0.7).expect("an axis");
        let (_, turned) = most(
            &sheet.moved(&turn),
            &wall.moved(&turn),
            turn.apply_dir(up),
            (0.0, 2.0),
        );
        assert!((turned - shared).abs() < 1e-9, "{turned}");
    }

    // Value: protects=a wall is not lost between poses that lie far apart; fails_when=a long stretch is
    // read in the most poses there are, however far apart.
    #[test]
    fn a_stretch_too_long_for_its_poses_is_not_read() {
        let sheet = block([0.0; 3], [10.0, 10.0, 0.04]);
        let wall = block([-5.0, -5.0, 50.0488], [15.0, 15.0, 50.0888]);
        let read = |hi: f64| Between::read(&sheet, &wall, [0.0, 0.0, 1.0], (0.0, hi), &mut 1_000);
        assert!(read(100.0).is_none());
        assert!(read(20.0).is_some());
    }

    // Value: protects=a part that slides on its seat, or leaves it, is not taken for one that meets
    // something; fails_when=faces along the way, or a contact at its start, add to the common volume.
    #[test]
    fn a_block_that_slides_out_of_its_pocket_shares_nothing_on_the_way() {
        let part = block([0.0; 3], [10.0, 10.0, 4.0]);
        let floor = block([-5.0, -5.0, -3.0], [25.0, 15.0, 0.0]);
        let side = block([-5.0, 10.0, 0.0], [25.0, 13.0, 4.0]);
        for (still, axis) in [
            (&floor, [1.0, 0.0, 0.0]),
            (&side, [1.0, 0.0, 0.0]),
            (&floor, [0.0, 0.0, 1.0]),
        ] {
            assert!(most(&part, still, axis, (0.0, 2.0)).1 < 1e-9);
        }
    }

    // Value: protects=the work on one way has a bound; fails_when=what is not looked at is told clear.
    #[test]
    fn it_ends_when_the_work_is_spent() {
        let part = block([0.0; 3], [10.0, 10.0, 4.0]);
        let read = |mut work| Between::read(&part, &part, [0.0, 0.0, 1.0], (0.0, 2.0), &mut work);
        assert!(read(3).is_none() && read(10_000).is_some());
    }
}
