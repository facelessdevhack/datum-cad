//! How near two bodies come to each other that each turn about a line of its own, for EVERY pose of a stretch.
//!
//! Two gears in mesh nearly touch, and every point of theirs goes far. Their flanks hardly come nearer to each other all the
//! same: they roll. So the way of the points is no measure of how the gap changes, only the part of it across the gap is.
//!
//! Both bodies are seen from the one that carries the two lines. A direction `n` that stays put there keeps a triangle of
//! the one from a triangle of the other as long as `n·x − n·y > 0` for all their points `x` and `y`. For one pair of points
//! that is a function of the time whose second derivative is at most some `m`: the largest that it takes, or zero where
//! that is greater. So over a stretch of `h` either way it is nowhere less than the smaller of its two ends less
//! `m·h²/2`. Its ends and its second derivative are LINEAR in `x` and in
//! `y`: over a triangle or a box they are least and greatest at a corner. That holds for all points at once, so what is
//! worked out from the corners is a lower bound of the gap, at any time of the stretch, whichever `n` is taken; a bad one
//! only proves less. The real surface lies within [`CollisionMesh::reach`] of the triangles and goes along with them.

use super::{
    cross, dot, norm2, scale, sub, tri_tri_way, unit, Aabb, CollisionMesh, MeshInstance, Node, V,
};
use crate::assembly::Transform;

/// The most pairs of boxes and triangles looked at for one stretch.
const MAX_PAIRS: usize = 2_000_000;

/// How a body turns: about the line through `at` along `by`, `|by|` rad for every rad of the drive (right-handed).
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) struct Turning {
    pub at: V,
    pub by: V,
}

impl Turning {
    /// The motion of the body while the drive goes on by `s` rad.
    pub(crate) fn after(&self, s: f64) -> Transform {
        let [x, y, z] = self.by;
        // (None: a line without a length, a body that stands still.)
        let turn = Transform::rotation(x, y, z, norm2(self.by).sqrt() * s);
        let turn = turn.unwrap_or(Transform::IDENTITY);
        Transform {
            trans: sub(self.at, turn.apply_dir(self.at)),
            ..turn
        }
    }
}

/// A linear function `p -> to·p + from` of a point.
#[derive(Clone, Copy)]
struct Linear {
    to: V,
    from: f64,
}

/// A convex set of points of which only the corners count.
trait Hull {
    /// The least and the greatest value of `f` on it.
    fn range(&self, f: &Linear) -> (f64, f64);
}

impl Hull for Aabb {
    fn range(&self, f: &Linear) -> (f64, f64) {
        let (mut mid, mut far) = (f.from, 0.0);
        for k in 0..3 {
            mid += f.to[k] * 0.5 * (self.min[k] + self.max[k]);
            far += f.to[k].abs() * 0.5 * (self.max[k] - self.min[k]);
        }
        (mid - far, mid + far)
    }
}

impl Hull for [V; 3] {
    fn range(&self, f: &Linear) -> (f64, f64) {
        let at = self.map(|p| dot(f.to, p) + f.from);
        let least = at[0].min(at[1]).min(at[2]);
        (least, at[0].max(at[1]).max(at[2]))
    }
}

/// How far a body stands out along one direction, read at the points of its mesh's own frame: at the two ends of the
/// stretch, and the second derivative in the middle of it.
type Seen = [Linear; 3];

/// One of the two bodies.
struct Side<'a> {
    mesh: &'a CollisionMesh,
    pose: Transform,
    turning: Turning,
    /// Translation from the middle to the upper endpoint (mm).
    advance: V,
    /// Its motion from the middle to either end.
    ends: [Transform; 2],
    /// The third derivative of any of its points is no greater.
    jerk: f64,
}

impl<'a> Side<'a> {
    fn of(body: &'a MeshInstance, turning: Turning, half: f64) -> Side<'a> {
        let rate = norm2(turning.by).sqrt();
        let from_line = |p: V| match unit(turning.by) {
            Some(line) => norm2(cross(sub(body.pose.apply(p), turning.at), line)).sqrt(),
            None => 0.0,
        };
        let far = body.mesh.bb.corners().map(from_line);
        Side {
            mesh: &body.mesh,
            pose: body.pose,
            turning,
            advance: [0.0; 3],
            ends: [-half, half].map(|s| turning.after(s)),
            jerk: rate.powi(3) * far.into_iter().fold(0.0, f64::max),
        }
    }

    /// `n`: a unit vector of the world.
    fn seen(&self, n: V) -> Seen {
        let Turning { at, by } = self.turning;
        // `c·(x − at) + from` at a point `x` of the world, read in the mesh's frame.
        let read = |c: V, from: f64| Linear {
            to: transposed(&self.pose, c),
            from: from + dot(c, sub(self.pose.trans, at)),
        };
        let [before, after] = self.ends;
        [
            read(transposed(&before, n), dot(n, at) - dot(n, self.advance)),
            read(transposed(&after, n), dot(n, at) + dot(n, self.advance)),
            read(sub(scale(by, dot(n, by)), scale(n, norm2(by))), 0.0),
        ]
    }
}

/// `v` turned back by the rotation of `t`.
fn transposed(t: &Transform, v: V) -> V {
    std::array::from_fn(|k| t.rot[0][k] * v[0] + t.rot[1][k] * v[1] + t.rot[2][k] * v[2])
}

/// The triangles of a leaf of the mesh's tree.
fn triangles<'a>(m: &'a CollisionMesh, leaf: &Node) -> &'a [u32] {
    &m.bvh.idx[leaf.start as usize..(leaf.start + leaf.count) as usize]
}

/// Two bodies on a stretch of `half` rad of the drive either way.
struct Stretch<'a> {
    a: Side<'a>,
    b: Side<'a>,
    half: f64,
}

impl Stretch<'_> {
    /// A lower bound of the gap between `x` of the one and `y` of the other along the direction of `sa` and `sb`, or along
    /// the opposite one: the better of both.
    fn along(&self, (sa, sb): (&Seen, &Seen), x: &impl Hull, y: &impl Hull) -> f64 {
        // The two ways round: `x` ahead of `y`, and behind it.
        let (mut ahead, mut behind) = (f64::INFINITY, f64::INFINITY);
        for end in 0..2 {
            let ((xl, xm), (yl, ym)) = (x.range(&sa[end]), y.range(&sb[end]));
            ahead = ahead.min(xl - ym);
            behind = behind.min(yl - xm);
        }
        let ((xl, xm), (yl, ym)) = (x.range(&sa[2]), y.range(&sb[2]));
        let jerk = self.half * (self.a.jerk + self.b.jerk);
        let bent = |most: f64| 0.5 * self.half * self.half * (most + jerk).max(0.0);
        (ahead - bent(xm - yl)).max(behind - bent(ym - xl))
    }
}

/// A lower bound (mm) of the gap between the REAL bodies `a` and `b` all the while they turn as `turning` says, up to
/// `half` rad of the drive before and after the poses that they have here; `enough` where it is more than that. `None`: it
/// is not shown to be above `floor`. (`a` and `b` do not touch; whether the one is inside the other this does not tell.)
pub(crate) fn least_gap(
    (a, b): (&MeshInstance, &MeshInstance),
    turning: [Turning; 2],
    half: f64,
    (floor, enough): (f64, f64),
) -> Option<f64> {
    advancing_gap((a, b), turning, [0.0; 3], half, (floor, enough))
}

/// As [`least_gap`] with an additional constant translation rate of
/// the first body in world coordinates. It adds no acceleration.
pub(crate) fn advancing_gap(
    (a, b): (&MeshInstance, &MeshInstance),
    turning: [Turning; 2],
    travel: V,
    half: f64,
    (floor, enough): (f64, f64),
) -> Option<f64> {
    if !travel.iter().all(|v| v.is_finite()) {
        return None;
    }
    let known = |t: &Turning| t.at.iter().chain(&t.by).all(|v| v.is_finite());
    if !(a.pose.is_finite() && b.pose.is_finite() && half.is_finite() && turning.iter().all(known))
    {
        return None;
    }
    let s = Stretch {
        a: Side {
            advance: scale(travel, half),
            ..Side::of(a, turning[0], half)
        },
        b: Side::of(b, turning[1], half),
        half,
    };
    let (ma, mb) = (s.a.mesh, s.b.mesh);
    // The sides of the boxes of both, which keep most of them apart.
    let axes =
        [&s.a.pose, &s.b.pose].map(|t| [0, 1, 2].map(|k| [t.rot[0][k], t.rot[1][k], t.rot[2][k]]));
    let axes = axes.as_flattened().iter();
    let axes: Vec<(Seen, Seen)> = axes.map(|&n| (s.a.seen(n), s.b.seen(n))).collect();
    let band = ma.farthest_reach() + mb.farthest_reach();
    let apart = |x: &Aabb, y: &Aabb, enough: f64| {
        let mut best = f64::NEG_INFINITY;
        for (sa, sb) in &axes {
            best = best.max(s.along((sa, sb), x, y) - band);
            if best >= enough {
                break;
            }
        }
        best
    };
    let mut least = enough;
    let mut looked = 0;
    let mut stack: Vec<(u32, u32)> = vec![(0, 0)];
    while let Some((ia, ib)) = stack.pop() {
        let (na, nb) = (&ma.bvh.nodes[ia as usize], &mb.bvh.nodes[ib as usize]);
        looked += 1;
        if apart(&na.bb, &nb.bb, least) >= least {
            continue;
        }
        if na.count == 0 || nb.count == 0 {
            let split_a = na.count == 0 && (nb.count > 0 || na.bb.surface() >= nb.bb.surface());
            let two = match split_a {
                true => [(na.start, ib), (na.start + 1, ib)],
                false => [(ia, nb.start), (ia, nb.start + 1)],
            };
            stack.extend(two);
            continue;
        }
        for &tb in triangles(mb, nb) {
            let y = mb.tri(tb);
            let nb = s.b.pose.apply_dir(mb.normals[tb as usize]);
            let face_b = (s.a.seen(nb), s.b.seen(nb));
            for &ta in triangles(ma, na) {
                looked += 1;
                let x = ma.tri(ta);
                let reach = ma.reach(ta) + mb.reach(tb);
                let mut gap = s.along((&face_b.0, &face_b.1), &x, &y) - reach;
                if gap < least {
                    let n = s.a.pose.apply_dir(ma.normals[ta as usize]);
                    gap = gap.max(s.along((&s.a.seen(n), &s.b.seen(n)), &x, &y) - reach);
                }
                if gap < least {
                    // The way from the one to the other.
                    let (x_at, y_at) = (x.map(|p| s.a.pose.apply(p)), y.map(|p| s.b.pose.apply(p)));
                    let n = tri_tri_way(&x_at, &y_at).and_then(unit)?;
                    gap = gap.max(s.along((&s.a.seen(n), &s.b.seen(n)), &x, &y) - reach);
                }
                least = least.min(gap);
                // (Not a number: not shown.)
                if gap.is_nan() || least <= floor {
                    return None;
                }
            }
        }
        if looked > MAX_PAIRS {
            return None;
        }
    }
    (least > floor).then_some(least)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::collide::swept::tests::block;
    use crate::collide::{add, mesh_distance};

    const STILL: Turning = Turning {
        at: [0.0; 3],
        by: [0.0; 3],
    };

    #[test]
    fn screw_bound_includes_the_advance_between_poses() {
        let moving = block([-1.0; 3], [1.0; 3]);
        let stop = block([-0.5, -0.5, 2.0], [0.5, 0.5, 3.0]);
        let spin = Turning {
            at: [0.0; 3],
            by: [0.0, 0.0, 0.1],
        };
        let gap = |rise| {
            advancing_gap(
                (&moving, &stop),
                [spin, STILL],
                [0.0, 0.0, rise],
                0.5,
                (0.0, 2.0),
            )
        };
        // A 1 mm advance over half the leg reaches the underside of the stop.
        assert_eq!(gap(2.0), None);
        assert!(gap(1.0).is_some_and(|g| g > 0.49 && g <= 0.500001));
        assert_eq!(gap(-3.0), None);
    }

    /// The gap of two meshes a stretch `s` further, by the distance query.
    fn gap_at(a: &MeshInstance, b: &MeshInstance, turning: &[Turning; 2], s: f64) -> f64 {
        let [a, b] = [(a, &turning[0]), (b, &turning[1])].map(|(m, t)| m.moved(&t.after(s)));
        let rel = a.pose.inverse().compose(&b.pose);
        mesh_distance(&a.mesh, &b.mesh, &rel, 1e3, 0.0)
    }

    // Value: protects=a finger that goes past a post between two poses, near it or into it, is seen; fails_when=the bound
    // is read off the two ends, or the way of a point is taken for a straight line; why_new=new; seam=least_gap
    #[test]
    fn a_corner_that_sweeps_past_a_post_between_two_poses_is_no_farther_than_it_is() {
        // The end of the finger is hypot(20, 1) from the line it turns about; along x it stands 1.5 mm aside of its middle.
        let finger = block([0.0, -1.0, 0.0], [20.0, 1.0, 2.0]);
        let turning = [
            Turning {
                at: [0.0; 3],
                by: [0.0, 0.0, 1.0],
            },
            STILL,
        ];
        let far = 20f64.hypot(1.0);
        for gap in [0.5, 0.05, 0.005] {
            let post = block([far + gap, -0.1, 0.0], [far + gap + 1.0, 0.1, 2.0]);
            let half = 0.07;
            // (At both ends and in the middle it is farther: the corner passes the post in between.)
            let seen = [-half, 0.0, half].map(|s| gap_at(&finger, &post, &turning, s));
            assert!(seen.iter().all(|g| *g > gap + 0.01), "{seen:?}");
            let told = least_gap((&finger, &post), turning, half, (0.0, 10.0));
            assert!(told.is_none_or(|t| t <= gap + 1e-9), "{gap}: {told:?}");
            // Cut into short stretches it is told how near it comes.
            let cut = |n: usize| {
                let short = half / n as f64;
                let of = (0..n).map(|k| {
                    let at = turning[0].after((2 * k + 1) as f64 * short - half);
                    least_gap((&finger.moved(&at), &post), turning, short, (0.0, 10.0))
                });
                of.map(|g| g.unwrap_or(0.0)).fold(f64::INFINITY, f64::min)
            };
            let told = cut(256);
            assert!(told <= gap + 1e-9 && told > gap - 0.002, "{gap}: {told}");
        }
        let into = block([far - 0.001, -0.1, 0.0], [far + 1.0, 0.1, 2.0]);
        assert_eq!(
            least_gap((&finger, &into), turning, 0.07, (0.0, 10.0)),
            None
        );
    }

    // Value: protects=two bodies that meet between the middle of a stretch and its end, apart at all three, are not told
    // clear; fails_when=the bend is taken for the same all along the stretch; why_new=chance hardly ever finds one;
    // seam=least_gap
    #[test]
    fn two_that_meet_off_the_middle_are_not_told_clear() {
        // The corner of a cube goes up on a circle of 10 mm, the blunt edge of a roof 0.02 mm above it on one of 95.9 mm, a
        // little slower. By hand, straight up: `0.02 + 95.9 sin(s / 10) - 10 sin(s)`, so 0.021, 0.020 and 0.019 mm at the
        // ends and in the middle, and 0.059 mm too little at 0.29 rad, where the roof rises by only 0.021 mm as far aside as
        // the corner is. In the middle nothing bends yet.
        let turn =
            Transform::rotation(0.0, 0.0, 1.0, std::f64::consts::FRAC_PI_4).expect("an axis");
        let cube = block([-1.0; 3], [1.0; 3]).moved(&Transform {
            trans: [10.0, -(2f64.sqrt()), 0.0],
            ..turn
        });
        let section = [[0.0, 0.0], [6.0, 0.3], [6.0, 1.0], [-6.0, 1.0], [-6.0, 0.3]];
        let at = |z: f64| section.map(|[x, y]| [10.0 + x, 0.02 + y, z]);
        let mut faces: Vec<[u32; 3]> = Vec::new();
        for k in 0..5 {
            let next = (k + 1) % 5;
            faces.extend([[k, next, next + 5], [k, next + 5, k + 5]]);
        }
        for k in 1..4 {
            faces.extend([[0, k + 1, k], [5, k + 5, k + 6]]);
        }
        let mesh = CollisionMesh::new(&[at(-1.0), at(1.0)].concat(), &faces, 0.0);
        let roof = MeshInstance {
            mesh: std::sync::Arc::new(mesh.expect("a closed mesh")),
            pose: Transform::IDENTITY,
        };
        let turning = [([0.0; 3], 1.0), ([-85.9, 0.0, 0.0], 0.1)].map(|(at, by)| Turning {
            at,
            by: [0.0, 0.0, by],
        });
        let seen = [-0.5, 0.0, 0.5, 0.29].map(|s| gap_at(&cube, &roof, &turning, s));
        assert!(
            seen[..3].iter().all(|gap| *gap > 0.015) && seen[3] == 0.0,
            "{seen:?}"
        );
        assert_eq!(least_gap((&cube, &roof), turning, 0.5, (0.0, 1.0)), None);
        assert!(least_gap((&cube, &roof), turning, 0.02, (0.0, 1.0)).is_some());
    }

    // Value: protects=the allowance for the bend is whole, where the nearest pose is in the middle of the stretch;
    // fails_when=the allowance or the second derivative in the middle is taken half; why_new=the chance cases had room to
    // spare; seam=least_gap
    #[test]
    fn a_corner_that_is_nearest_in_the_middle_is_not_told_farther() {
        // The edge of a cube on a circle of `r` mm passes a wall `d` mm outside it: `d + r (1 - cos s)`, `d` in the middle.
        let told = |r: f64, d: f64, half: f64| {
            let turn =
                Transform::rotation(0.0, 0.0, 1.0, std::f64::consts::FRAC_PI_4).expect("an axis");
            let cube = block([-1.0; 3], [1.0; 3]).moved(&Transform {
                trans: [r - 2f64.sqrt(), 0.0, 0.0],
                ..turn
            });
            let wall = block([r + d, -30.0, -2.0], [r + d + 1.0, 30.0, 2.0]);
            let turning = [
                Turning {
                    at: [0.0; 3],
                    by: [0.0, 0.0, 1.0],
                },
                STILL,
            ];
            least_gap((&cube, &wall), turning, half, (0.0, 10.0))
        };
        // Half of the allowance would tell 0.032 mm here.
        let told_here = told(10.0, 0.01, 0.1).expect("apart");
        assert!(told_here <= 0.01 + 1e-9, "{told_here}");
        let mut seed = 0x9E37_79B9_7F4A_7C15;
        for case in 0..300 {
            let r = random(&mut seed, 5.0, 50.0);
            let half = random(&mut seed, 0.02, 0.1);
            let d = r * half * half * half + random(&mut seed, 0.001, 0.02);
            let told = told(r, d, half).expect("apart");
            assert!(
                told <= d + 1e-9,
                "{case}: {told} is told, {d} is seen: {r} {half}"
            );
        }
    }

    // Value: protects=what the real surface may stand out over its triangles is taken off; fails_when=a mesh is taken for
    // the body; why_new=new; seam=least_gap
    #[test]
    fn a_round_body_is_taken_as_far_as_it_may_stand_out() {
        let [a, b] = [
            block([0.0; 3], [1.0; 3]),
            block([1.5, 0.0, 0.0], [2.0, 1.0, 1.0]),
        ];
        let rounded = |m: &MeshInstance, deviation: f64| {
            let faces = m.faces().to_vec();
            let at: Vec<V> = m.corners(&Transform::IDENTITY).collect();
            let mesh = CollisionMesh::new(&at, &faces, deviation).expect("a closed mesh");
            MeshInstance {
                mesh: std::sync::Arc::new(mesh),
                pose: Transform::IDENTITY,
            }
        };
        let gap = |of_a: f64, of_b: f64| {
            let (a, b) = (rounded(&a, of_a), rounded(&b, of_b));
            least_gap((&a, &b), [STILL; 2], 0.1, (0.0, 10.0))
        };
        assert!((gap(0.0, 0.0).expect("apart") - 0.5).abs() < 1e-12);
        assert!((gap(0.1, 0.3).expect("apart") - 0.1).abs() < 1e-12);
        assert_eq!(gap(0.2, 0.3), None);
    }

    /// The next of a row of numbers that look like chance, in `lo..hi` (xorshift64).
    fn random(seed: &mut u64, lo: f64, hi: f64) -> f64 {
        for (left, by) in [(true, 13), (false, 7), (true, 17)] {
            *seed ^= if left { *seed << by } else { *seed >> by };
        }
        lo + (hi - lo) * ((*seed >> 11) as f64 / (1u64 << 53) as f64)
    }

    // Value: protects=the bound of the gap is one, for two bodies that turn about any two lines, over any stretch;
    // fails_when=a sign, a line, the bend between the ends or how that changes is wrong or left out; why_new=new;
    // seam=least_gap against the distance query at close poses
    #[test]
    fn no_pose_of_a_stretch_is_nearer_than_its_bound() {
        let mut seed = 0x5bd1_e995_9d1d_u64;
        let (mut shown, mut close, mut bent) = (0, 0, 0);
        for case in 0..1500 {
            let r = &mut seed;
            let mut some = |lo: f64, hi: f64| -> V { std::array::from_fn(|_| random(r, lo, hi)) };
            let bodies = [some(0.3, 3.0), some(0.3, 3.0)]
                .map(|size| block(scale(size, -0.5), scale(size, 0.5)));
            let turned = [some(-1.0, 1.0), some(-1.0, 1.0)];
            let mut lines = [0, 1].map(|_| Turning {
                at: some(-6.0, 6.0),
                by: some(-1.5, 1.5),
            });
            let (way, by) = (some(-1.0, 1.0), some(0.0, 1.0));
            // Each second machine is flat: both lines along z, as those of most gears; now and then one of them is still.
            if case % 2 == 0 {
                lines = lines.map(|l| Turning {
                    by: [0.0, 0.0, l.by[2]],
                    ..l
                });
            }
            if case % 7 == 0 {
                lines[1].by = [0.0; 3];
            }
            let half = 0.02 + 0.5 * by[0] * by[0];
            let at = |k: usize, to: V| {
                let [x, y, z] = turned[k];
                let turn = Transform::rotation(x, y, z, 3.0 * by[1 + k]).expect("an axis");
                bodies[k].moved(&Transform { trans: to, ..turn })
            };
            // As near to each other as chance has it: pushed apart until they are `gap` from each other.
            let Some(way) = unit(way) else { continue };
            let gap = 0.6 * by[0];
            let a = at(0, [0.0; 3]);
            let apart = |far: f64| {
                let b = at(1, scale(way, far));
                (
                    mesh_distance(
                        &a.mesh,
                        &b.mesh,
                        &a.pose.inverse().compose(&b.pose),
                        1e3,
                        0.0,
                    ),
                    b,
                )
            };
            let (mut near, mut far) = (0.0, 12.0);
            for _ in 0..30 {
                let mid = 0.5 * (near + far);
                *(if apart(mid).0 > gap {
                    &mut far
                } else {
                    &mut near
                }) = mid;
            }
            let b = apart(far).1;
            let told = least_gap((&a, &b), lines, half, (0.0, 1.0));
            let steps = 40;
            let seen = (0..=steps).map(|k| half * (2.0 * k as f64 / steps as f64 - 1.0));
            let seen: Vec<f64> = seen.map(|s| gap_at(&a, &b, &lines, s)).collect();
            let least = seen.iter().copied().fold(f64::INFINITY, f64::min);
            if let Some(told) = told {
                shown += 1;
                assert!(
                    told <= least + 1e-9,
                    "{case}: {told} is told, {least} is seen: {lines:?} {half}"
                );
                close += usize::from(told > 0.7 * least.min(1.0));
                bent += usize::from(least < seen[0].min(seen[steps]) - 1e-3);
            } else {
                // (Two that nearly touch in the middle and stay there: nothing is wrong with not showing it.)
                assert!(least < 0.6, "{case}: {least} is seen, nothing told");
            }
        }
        // It says something, much of it is near the truth, and often the nearest pose is at neither end.
        println!("{shown} shown, {close} close, {bent} bent");
        assert!(
            shown > 250 && close > 100 && bent > 30,
            "{shown} {close} {bent}"
        );
    }

    // Value: protects=the motion the bound is worked out for is the one the poses show; fails_when=a turn goes the wrong
    // way round or about the wrong place; why_new=new; seam=Turning::after
    #[test]
    fn a_turn_goes_right_handed_about_its_line() {
        let t = Turning {
            at: [3.0, 1.0, 7.0],
            by: [0.0, 0.0, 0.5],
        };
        let quarter = t.after(std::f64::consts::PI);
        let went = quarter.apply([5.0, 1.0, 2.0]);
        assert!(norm2(sub(went, [3.0, 3.0, 2.0])) < 1e-20, "{went:?}");
        let up = add(t.at, [0.0, 0.0, 9.0]);
        assert!(norm2(sub(quarter.apply(up), up)) < 1e-20);
    }
}
