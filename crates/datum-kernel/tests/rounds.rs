//! Rounds against the ball that rolls along the edge.

use std::f64::consts::PI;
use std::pin::Pin;

use datum_kernel::{new_ctx, Digests, OcctCtx};

const DIGESTS: Digests = Digests {
    mesh_key: |_, _| false,
    face_key: |_| [0; 32],
};

/// A body between a rectangle on the ground and another one above it.
struct Tower {
    low: [f64; 2],
    top: [f64; 2],
    height: f64,
}

impl Tower {
    /// How much each side leans in: mm per mm of height.
    fn lean(&self) -> [f64; 2] {
        [0, 1].map(|i| (self.low[i] - self.top[i]) / 2.0 / self.height)
    }

    /// What is left when every face moves in by `r`.
    fn shrunk(&self, r: f64) -> Tower {
        let half = |i: usize, z: f64| {
            let s = self.lean()[i];
            self.low[i] / 2.0 - s * z - r * s.hypot(1.0)
        };
        Tower {
            low: [0, 1].map(|i| 2.0 * half(i, r)),
            top: [0, 1].map(|i| 2.0 * half(i, self.height - r)),
            height: self.height - 2.0 * r,
        }
    }

    /// The volume when a ball of radius `r` has rolled round all edges: the shrunk body and all that is no
    /// further than `r` from it, V + S r + M r² + 4/3 π r³.
    fn rounded(&self, r: f64) -> f64 {
        let inner = self.shrunk(r);
        let ([a, b], [c, d], h) = (inner.low, inner.top, inner.height);
        let [s, t] = self.lean();
        let volume = h / 6.0 * (a * b + (a + c) * (b + d) + c * d);
        let area = a * b + c * d + (b + d) * h * s.hypot(1.0) + (a + c) * h * t.hypot(1.0);
        // Half the sum of length times the angle between the two normals, over the edges.
        let lean = |s: f64| s / s.hypot(1.0);
        let below = |s: f64| (-lean(s)).acos();
        let above = |s: f64| lean(s).acos();
        let rising = 4.0 * h * (1.0 + s * s + t * t).sqrt() * (lean(s) * lean(t)).acos();
        let bend =
            (2.0 * (b * below(s) + a * below(t) + d * above(s) + c * above(t)) + rising) / 2.0;
        volume + area * r + bend * r * r + 4.0 / 3.0 * PI * r.powi(3)
    }
}

/// The corners of a rounded body with straight edges are parts of the ball. A corner that is only a free
/// surface between its three rounds took up to 3 mm³ too much.
#[test]
fn the_corners_of_a_rounded_tower_are_parts_of_a_ball() {
    for (low, top, height, r) in [
        ([16.0, 12.0], [10.0, 8.0], 10.0, 1.0),
        ([10.9, 24.8], [25.1, 11.6], 14.4, 2.332),
        ([9.4, 11.6], [18.1, 23.5], 20.8, 1.986),
        ([23.4, 9.7], [15.0, 16.1], 5.8, 2.344),
        ([14.6, 5.6], [22.7, 14.5], 20.6, 1.785),
    ] {
        let tower = Tower { low, top, height };
        let mut c = new_ctx(DIGESTS);
        let mut section = |[x, y]: [f64; 2], z: f64| {
            let (x, y) = (x / 2.0, y / 2.0);
            let face = c.pin_mut().profile(&[-x, -y, x, -y, x, y, -x, y]).unwrap();
            c.pin_mut().translate(face, 0.0, 0.0, z).unwrap()
        };
        let sections = [section(low, 0.0), section(top, height)];
        let solid = c.pin_mut().loft(&sections, false).unwrap();
        let round = c.pin_mut().fillet(solid, r).unwrap();
        let (volume, exact) = (c.volume(round).unwrap(), tower.rounded(r));
        assert!(
            (volume - exact).abs() < 1e-3,
            "{low:?} {top:?} {height} r {r}: {volume} is not {exact}"
        );
    }
}

/// The edge between the wall of a cylinder and a slot that leans. Rounds within 1e-5 mm of the ball give a
/// face there whose outline crosses itself; within 1e-4 mm the round builds.
#[test]
fn an_edge_that_only_a_wider_tolerance_rounds_is_rounded() {
    let mut c = new_ctx(DIGESTS);
    let post = c.pin_mut().cylinder(24.63, 25.05).unwrap();
    let slot = c.pin_mut().box3(12.37, 11.11, 60.0).unwrap();
    let slot = (c.pin_mut().translate(slot, -12.37 / 2.0, -11.11 / 2.0, 0.0)).unwrap();
    let slot = (c.pin_mut().rotate(slot, 1.0, 0.3, 0.0, 0.3851352560316231)).unwrap();
    let slot = c.pin_mut().translate(slot, -0.48, 3.61, -20.0).unwrap();
    let solid = c.pin_mut().cut(post, slot).unwrap();
    let edge = [9.302783, -8.007356, 10.609796, 21.476727];
    let one = c.pin_mut().fillet_edges(solid, &edge, 0.43).unwrap();
    // A box round that edge.
    let region = c.pin_mut().box3(3.0, 3.0, 22.5).unwrap();
    let region = c.pin_mut().translate(region, 8.0, -9.4, -1.0).unwrap();
    let other = c.pin_mut().round_in(solid, region, 0.43, false).unwrap();
    // What the ball does not reach, summed over 64 million points drawn at random: 6.0516 ± 0.0018 mm³.
    for round in [one, other] {
        let gone = c.volume(solid).unwrap() - c.volume(round).unwrap();
        assert!((gone - 6.0516).abs() < 0.006, "{gone} mm³");
    }
}

/// Half a cone (#283). The ball touches the slanting face beside the plane across the edge, so a round with circles in
/// that plane is not the ball's, and the corners became free surfaces 0.8 mm off.
#[test]
fn the_rounds_and_corners_of_half_a_cone_are_those_of_the_ball() {
    const R: f64 = 6.0;
    let mut c = new_ctx(DIGESTS);
    let cone = c.pin_mut().cone(30.0, 15.0, 20.0).unwrap();
    let half = c.pin_mut().box3(100.0, 100.0, 100.0).unwrap();
    let half = c.pin_mut().translate(half, 0.0, -50.0, -50.0).unwrap();
    let solid = c.pin_mut().cut(cone, half).unwrap();
    let round = c.pin_mut().fillet(solid, R).unwrap();
    // V + S r + M r² + 4/3 π r³ of the body whose faces are moved in by 6 mm, by Simpson's rule.
    let volume = c.volume(round).unwrap();
    assert!((volume - 12860.202035).abs() < 1e-3, "{volume} mm³");
    let (mut points, mut triangles) = (Vec::new(), Vec::new());
    (c.pin_mut()
        .triangulate(round, 0.01, &mut points, &mut triangles))
    .unwrap();
    // Where the ball stands in a corner: 6 mm from the cut, from the slanting face and from the ground or the top.
    for (z, up) in [(R, -1.0), (20.0 - R, 1.0)] {
        let q = 30.0 - 0.75 * z - 1.25 * R;
        let middle = [-R, (q * q - R * R).sqrt(), z];
        let slant = [middle[0] / q * 0.8, middle[1] / q * 0.8, 0.6];
        // The directions of the corner have positive parts along the three normals (1 0 0), (0 0 up) and `slant`.
        let mut seen = 0;
        for p in points.as_chunks::<3>().0 {
            let v = [0, 1, 2].map(|i| p[i] - middle[i]);
            let along = v[1] / slant[1];
            let parts = [
                v[0] - along * slant[0],
                (v[2] - along * slant[2]) * up,
                along,
            ];
            let far = v.iter().map(|x| x * x).sum::<f64>().sqrt();
            if parts.iter().all(|x| *x > 0.01) && far < 1.5 * R {
                seen += 1;
                assert!((far - R).abs() < 1e-5, "{p:?} is {far} mm from {middle:?}");
            }
        }
        assert!(seen > 50, "only {seen} points in the corner at {z}");
    }
}

/// The rim of half a ball with a slanting cut that the round only just does not reach on the flat side: it comes back to
/// where it began. The ball's round overlaps itself there, and the check of the kernel does not see it: the edges have a
/// tolerance of half a millimetre. OpenCASCADE's circles make a body with triangles, 0.0023 mm beside the ball.
#[test]
fn a_round_that_comes_back_has_triangles() {
    const R: f64 = 5.89;
    let mut c = new_ctx(DIGESTS);
    let beyond = beyond(c.pin_mut(), 1.594, 0.0, 36.35);
    let (body, ring) = half_a_ball(c.pin_mut(), 85.37, beyond);
    let round = c.pin_mut().round_in(body, ring, R, false).unwrap();
    let (mut points, mut triangles) = (Vec::new(), Vec::new());
    (c.pin_mut()
        .triangulate(round, 0.01, &mut points, &mut triangles))
    .unwrap();
    assert!(triangles.len() > 1000, "{} corners", triangles.len());
    for &p in points.as_chunks::<3>().0 {
        let off = half_ball_rounded(42.685, R, p).max(above(1.594, 0.0, 36.35, p));
        assert!(off.abs() < 0.005, "{p:?} is {off} mm outside");
    }
}

/// The same with a larger round. OpenCASCADE's circles lie 0.022 mm beside the ball there, and that was no error (#282).
#[test]
fn a_round_that_comes_back_beside_the_ball_is_refused() {
    const R: f64 = 11.3689;
    let mut c = new_ctx(DIGESTS);
    let beyond = beyond(c.pin_mut(), 1.602, 0.0, 29.459);
    let (body, ring) = half_a_ball(c.pin_mut(), 85.37, beyond);
    let p = place_beside_the_ball(c.pin_mut().round_in(body, ring, R, false));
    let off = half_ball_rounded(42.685, R, p).max(above(1.602, 0.0, 29.459, p));
    assert!(off.abs() > 0.01, "{p:?} is {off} mm outside");
}

/// All beyond the plane with the normal `(sin t cos w, sin t sin w, cos t)` at the distance `d`.
fn beyond(mut c: Pin<&mut OcctCtx>, t: f64, w: f64, d: f64) -> usize {
    let block = c.as_mut().box3(400.0, 400.0, 400.0).unwrap();
    let block = c.as_mut().translate(block, -200.0, -200.0, d).unwrap();
    let block = c.as_mut().rotate(block, 0.0, 1.0, 0.0, t).unwrap();
    c.rotate(block, 0.0, 0.0, 1.0, w).unwrap()
}

/// How far `p` lies beyond that plane.
fn above(t: f64, w: f64, d: f64, p: [f64; 3]) -> f64 {
    t.sin() * (w.cos() * p[0] + w.sin() * p[1]) + t.cos() * p[2] - d
}

/// How far `p` lies outside of the lower half of a ball of radius `size` when a ball of radius `r` has rolled along its
/// whole rim (nothing: on its surface). The round is a torus.
fn half_ball_rounded(size: f64, r: f64, p: [f64; 3]) -> f64 {
    let middle = ((size - r).powi(2) - r * r).sqrt();
    let out = p[0].hypot(p[1]);
    if p[2] * middle < -r * out {
        out.hypot(p[2]) - size
    } else if out < middle {
        p[2]
    } else {
        (out - middle).hypot(p[2] + r) - r
    }
}

/// The place at which a round was refused, because its surface lies beside the ball.
fn place_beside_the_ball<T>(round: Result<T, datum_kernel::Exception>) -> [f64; 3] {
    let Err(e) = round else {
        panic!("this body was wrong whenever it was built: compare it with the ball")
    };
    let e = e.what();
    assert!(e.contains(" mm beside the rolling ball at ("), "{e}");
    place_named(e)
}

/// The place that the message of a refused round names.
fn place_named(message: &str) -> [f64; 3] {
    let (_, place) = message.split_once(" at (").expect(message);
    let (place, _) = place.split_once(')').expect(message);
    let place: Vec<f64> = place.split(", ").map(|x| x.parse().unwrap()).collect();
    place.try_into().unwrap()
}

/// What a round of radius `r` leaves of a convex body: all within `r` of the body whose faces are moved in by `r`. Each
/// part of `inner` gives the nearest point of one such face's side; Dykstra's projections give the nearest point of all.
fn assert_points_of_the_ball(
    c: &mut datum_kernel::UniquePtr<datum_kernel::OcctCtx>,
    round: usize,
    r: f64,
    inner: &[&dyn Fn([f64; 3]) -> [f64; 3]],
) {
    let (mut points, mut triangles) = (Vec::new(), Vec::new());
    (c.pin_mut()
        .triangulate(round, 0.01, &mut points, &mut triangles))
    .unwrap();
    assert!(points.len() > 3000, "{} points", points.len() / 3);
    for p in points.as_chunks::<3>().0 {
        let mut q = *p;
        let mut kept = vec![[0.0; 3]; inner.len()];
        for _ in 0..500 {
            for (into, kept) in inner.iter().zip(&mut kept) {
                let from = [0, 1, 2].map(|i| q[i] + kept[i]);
                q = into(from);
                *kept = [0, 1, 2].map(|i| from[i] - q[i]);
            }
        }
        let far = (0..3).map(|i| (p[i] - q[i]).powi(2)).sum::<f64>().sqrt();
        assert!((far - r).abs() < 1e-5, "{p:?} is {far} mm from {q:?}");
    }
}

/// The nearest point with `n·x <= d`, for `n` of length 1.
fn below(n: [f64; 3], d: f64) -> impl Fn([f64; 3]) -> [f64; 3] {
    move |p| {
        let over = f64::max(n[0] * p[0] + n[1] * p[1] + n[2] * p[2] - d, 0.0);
        [0, 1, 2].map(|i| p[i] - over * n[i])
    }
}

/// The nearest point within `r` of the line through the origin along `a`, of length 1.
fn within_of(a: [f64; 3], r: f64) -> impl Fn([f64; 3]) -> [f64; 3] {
    move |p| {
        let along = a[0] * p[0] + a[1] * p[1] + a[2] * p[2];
        let out = [0, 1, 2].map(|i| p[i] - along * a[i]);
        let far = out.iter().map(|x| x * x).sum::<f64>().sqrt();
        let back = if far > r { r / far } else { 1.0 };
        [0, 1, 2].map(|i| along * a[i] + out[i] * back)
    }
}

/// `body` without all beyond the plane with the normal `(sin t, 0, cos t)` at the distance `d`.
fn cut_beyond(
    c: &mut datum_kernel::UniquePtr<datum_kernel::OcctCtx>,
    body: usize,
    t: f64,
    d: f64,
) -> usize {
    let block = c.pin_mut().box3(400.0, 400.0, 400.0).unwrap();
    let block = c.pin_mut().translate(block, -200.0, -200.0, d).unwrap();
    let block = c.pin_mut().rotate(block, 0.0, 1.0, 0.0, t).unwrap();
    c.pin_mut().cut(body, block).unwrap()
}

/// A slanting cut meets the wall of a cylinder in an ellipse (#283). The ball touches the two faces beside the plane
/// across that edge.
#[test]
fn the_round_of_a_cylinder_cut_aslant_is_that_of_the_ball() {
    const R: f64 = 5.0;
    let mut c = new_ctx(DIGESTS);
    let body = c.pin_mut().cylinder(40.0, 40.0).unwrap();
    let body = cut_beyond(&mut c, body, 0.8, 20.0);
    let round = c.pin_mut().fillet(body, R).unwrap();
    let inner: [&dyn Fn([f64; 3]) -> [f64; 3]; 4] = [
        &within_of([0.0, 0.0, 1.0], 20.0 - R),
        &below([0.0, 0.0, -1.0], -R),
        &below([0.0, 0.0, 1.0], 40.0 - R),
        &below([0.8f64.sin(), 0.0, 0.8f64.cos()], 20.0 - R),
    ];
    assert_points_of_the_ball(&mut c, round, R, &inner);
}

/// Half a ball with a slanting cut (#283).
#[test]
fn the_round_of_a_cut_ball_is_that_of_the_ball() {
    const R: f64 = 5.0;
    let mut c = new_ctx(DIGESTS);
    let body = c.pin_mut().sphere(60.0).unwrap();
    let body = cut_beyond(&mut c, body, std::f64::consts::PI, 0.0);
    let body = cut_beyond(&mut c, body, 1.2, 12.0);
    let round = c.pin_mut().fillet(body, R).unwrap();
    let ball = |p: [f64; 3]| {
        let far = p.iter().map(|x| x * x).sum::<f64>().sqrt();
        p.map(|x| x * f64::min((30.0 - R) / far, 1.0))
    };
    let inner: [&dyn Fn([f64; 3]) -> [f64; 3]; 3] = [
        &ball,
        &below([0.0, 0.0, -1.0], -R),
        &below([1.2f64.sin(), 0.0, 1.2f64.cos()], 12.0 - R),
    ];
    assert_points_of_the_ball(&mut c, round, R, &inner);
}

/// Three rounds of 14 mm meet at each corner of what two crossing cylinders and a slanting plane share (#317). The edge
/// between two of the corners is shorter than the ball's way past them. The rounds ended before the ball that touches all
/// three faces, and the corners became free surfaces, up to 0.31 mm beside it.
#[test]
fn a_corner_behind_the_end_of_a_short_edge_is_part_of_the_ball() {
    const R: f64 = 14.0;
    let mut c = new_ctx(DIGESTS);
    let [one, two] = [66.0, 64.0].map(|d| {
        let k = c.pin_mut().cylinder(d, 200.0).unwrap();
        c.pin_mut().translate(k, 0.0, 0.0, -100.0).unwrap()
    });
    let (lean, tilt, turn) = (77f64.to_radians(), 95f64.to_radians(), 47f64.to_radians());
    let two = c.pin_mut().rotate(two, 0.0, 1.0, 0.0, lean).unwrap();
    let body = c.pin_mut().intersect(one, two).unwrap();
    let beyond = c.pin_mut().box3(400.0, 400.0, 400.0).unwrap();
    let beyond = (c.pin_mut().translate(beyond, -200.0, -200.0, 17.0)).unwrap();
    let beyond = c.pin_mut().rotate(beyond, 0.0, 1.0, 0.0, tilt).unwrap();
    let beyond = c.pin_mut().rotate(beyond, 0.0, 0.0, 1.0, turn).unwrap();
    let body = c.pin_mut().cut(body, beyond).unwrap();
    let round = c.pin_mut().fillet(body, R).unwrap();
    let normal = [tilt.sin() * turn.cos(), tilt.sin() * turn.sin(), tilt.cos()];
    let inner: [&dyn Fn([f64; 3]) -> [f64; 3]; 3] = [
        &within_of([0.0, 0.0, 1.0], 33.0 - R),
        &within_of([lean.sin(), 0.0, lean.cos()], 32.0 - R),
        &below(normal, 17.0 - R),
    ];
    assert_points_of_the_ball(&mut c, round, R, &inner);
}

/// A ball of the diameter `size` without all beyond some planes: the distance of each from the middle, and the angles in
/// degrees by which its normal is turned from Z about Y, and then about Z. The second part gives these normals.
fn ball_with_flats(
    c: &mut datum_kernel::UniquePtr<datum_kernel::OcctCtx>,
    size: f64,
    flats: &[[f64; 3]],
) -> (usize, Vec<[f64; 3]>) {
    let mut body = c.pin_mut().sphere(size).unwrap();
    let mut normals = vec![];
    for &[d, tilt, turn] in flats {
        let (tilt, turn) = (tilt.to_radians(), turn.to_radians());
        let block = c.pin_mut().box3(400.0, 400.0, 400.0).unwrap();
        let block = c.pin_mut().translate(block, -200.0, -200.0, d).unwrap();
        let block = c.pin_mut().rotate(block, 0.0, 1.0, 0.0, tilt).unwrap();
        let block = c.pin_mut().rotate(block, 0.0, 0.0, 1.0, turn).unwrap();
        body = c.pin_mut().cut(body, block).unwrap();
        normals.push([tilt.sin() * turn.cos(), tilt.sin() * turn.sin(), tilt.cos()]);
    }
    (body, normals)
}

/// The lines of these rounds cross at a corner within 0.00002 mm. A corner was part of the ball only where they cross within
/// 0.00001 mm: a free surface was drawn there, 1.8 mm inside the ball (#317).
#[test]
fn a_corner_whose_rounds_meet_by_a_hair_is_part_of_the_ball() {
    const R: f64 = 7.5;
    const SIZE: f64 = 33.6;
    let flats = [[6.0, 0.0, 0.0], [1.3, 93.2, 94.1], [6.9, 100.5, 208.5]];
    let mut c = new_ctx(DIGESTS);
    let (body, normals) = ball_with_flats(&mut c, SIZE, &flats);
    let round = c.pin_mut().fillet(body, R).unwrap();
    let ball = |p: [f64; 3]| {
        let far = p.iter().map(|x| x * x).sum::<f64>().sqrt();
        p.map(|x| x * f64::min((SIZE / 2.0 - R) / far, 1.0))
    };
    let sides: Vec<_> = (0..flats.len())
        .map(|i| below(normals[i], flats[i][0] - R))
        .collect();
    let mut inner: Vec<&dyn Fn([f64; 3]) -> [f64; 3]> = vec![&ball];
    inner.extend(
        sides
            .iter()
            .map(|side| side as &dyn Fn([f64; 3]) -> [f64; 3]),
    );
    assert_points_of_the_ball(&mut c, round, R, &inner);
}

/// The free surface that closed a corner here lay up to 0.77 mm beside the ball, and nothing said so (#317).
#[test]
fn a_free_surface_beside_the_ball_at_a_corner_of_three_rounds_is_refused() {
    let mut c = new_ctx(DIGESTS);
    let flats = [[6.9, 0.0, 0.0], [8.8, 83.5, 316.5], [3.8, 71.1, 292.9]];
    let (body, _) = ball_with_flats(&mut c, 60.0, &flats);
    let place = place_beside_the_ball(c.pin_mut().fillet(body, 14.0));
    // At the corner below, where the ball and two of the flat sides meet.
    assert!(place[2] < -15.0, "{place:?}");
}

/// Two boxes on one ground, fused to an L, have three faces in the plane of the ground and three on top. In the hollow
/// corner the rounds of the ground lie on two of them, so their lines never cross there: a free surface was drawn, 0.26 mm
/// beside the ball (#317). It is a ring where these faces are one.
#[test]
fn the_rounds_of_two_boxes_on_one_ground_meet_in_a_ring() {
    const R: f64 = 4.0;
    let mut c = new_ctx(DIGESTS);
    let plate = c.pin_mut().box3(60.0, 30.0, 20.0).unwrap();
    let arm = c.pin_mut().box3(25.0, 60.0, 20.0).unwrap();
    let body = c.pin_mut().fuse(plate, arm).unwrap();
    assert_eq!(c.face_total(body).unwrap(), 14);
    // The rounded outline has the area `area` and the length `length`. Where the ball has moved in by d, the area is
    // `area - length d + π d²`; this summed over the height.
    let bow = 1.0 - PI / 4.0;
    let area = 60.0 * 30.0 + 25.0 * 30.0 - 4.0 * bow * R * R;
    let length = 240.0 - 12.0 * bow * R;
    let end = area * R - length * bow * R * R + PI * (5.0 / 3.0 - PI / 2.0) * R.powi(3);
    let exact = area * (20.0 - 2.0 * R) + 2.0 * end;

    let whole = c.pin_mut().fillet(body, R).unwrap();
    // A box around all edges selects all.
    let around = c.pin_mut().box3(80.0, 80.0, 40.0).unwrap();
    let around = (c.pin_mut().translate(around, -10.0, -10.0, -10.0)).unwrap();
    let in_region = c.pin_mut().round_in(body, around, R, false).unwrap();
    for round in [whole, in_region] {
        let volume = c.volume(round).unwrap();
        assert!((volume - exact).abs() < 1e-3, "{volume} is not {exact}");
        // Eight flat faces are left, and each is one of the body.
        let (mut operands, mut faces) = (vec![], vec![]);
        c.face_history(round, &mut operands, &mut faces).unwrap();
        let old = (faces.as_chunks::<2>().0.iter()).filter(|from| from[1] != u32::MAX);
        assert_eq!((operands, old.count()), (vec![body], 8));
    }
}

/// A prism with an inner corner at the fourth point of its outline, below a slanting plane or a dome.
struct InnerCorner {
    /// Against the clock hands' way from above.
    outline: [[f64; 2]; 6],
    /// The normal of the top: turned from Z about Y, and then about Z, in degrees. The plane goes through z = 30.
    top: [f64; 2],
    /// The radius of a ball in the place of the plane, which it touches at z = 30 from below.
    dome: Option<f64>,
    r: f64,
}

impl InnerCorner {
    fn normal(&self) -> [f64; 3] {
        let [tilt, turn] = self.top.map(f64::to_radians);
        [tilt.sin() * turn.cos(), tilt.sin() * turn.sin(), tilt.cos()]
    }

    /// The middle of a dome of the radius `size`.
    fn middle(&self, size: f64) -> [f64; 3] {
        let n = self.normal();
        [-size * n[0], -size * n[1], 30.0 - size * n[2]]
    }

    /// How far `p` lies above the top.
    fn above(&self, p: [f64; 3]) -> f64 {
        let n = self.normal();
        match self.dome {
            Some(size) => {
                let m = self.middle(size);
                (0..3).map(|i| (p[i] - m[i]).powi(2)).sum::<f64>().sqrt() - size
            }
            None => p[0] * n[0] + p[1] * n[1] + (p[2] - 30.0) * n[2],
        }
    }

    /// The height at which a ball of radius `r` with its middle above (x, y) touches the top from below.
    fn high(&self, [x, y]: [f64; 2]) -> f64 {
        let n = self.normal();
        match self.dome {
            Some(size) => {
                let m = self.middle(size);
                let long = (size - self.r).powi(2) - (x - m[0]).powi(2) - (y - m[1]).powi(2);
                m[2] + long.sqrt()
            }
            None => 30.0 - (self.r + x * n[0] + y * n[1]) / n[2],
        }
    }

    /// The body with a round of radius `r` in the hollow edge and one on the edge on top towards the third point. The
    /// other edge on top stays sharp. As a `pocket` the prism is taken out of a block.
    fn rounded(
        &self,
        mut c: Pin<&mut OcctCtx>,
        pocket: bool,
    ) -> Result<usize, datum_kernel::Exception> {
        let outline = self.outline.as_flattened();
        let face = c.as_mut().profile(outline)?;
        let body = c.as_mut().extrude(face, 60.0)?;
        let mut body = if let Some(size) = self.dome {
            let ball = c.as_mut().sphere(2.0 * size).unwrap();
            let [x, y, z] = self.middle(size);
            let ball = c.as_mut().translate(ball, x, y, z).unwrap();
            c.as_mut().intersect(body, ball).unwrap()
        } else {
            let above = c.as_mut().box3(200.0, 200.0, 100.0).unwrap();
            let above = c.as_mut().translate(above, -100.0, -100.0, 0.0).unwrap();
            let [tilt, turn] = self.top.map(f64::to_radians);
            let above = c.as_mut().rotate(above, 0.0, 1.0, 0.0, tilt).unwrap();
            let above = c.as_mut().rotate(above, 0.0, 0.0, 1.0, turn).unwrap();
            let above = c.as_mut().translate(above, 0.0, 0.0, 30.0).unwrap();
            c.as_mut().cut(body, above).unwrap()
        };
        if pocket {
            let block = c.as_mut().box3(200.0, 200.0, 100.0).unwrap();
            let block = c.as_mut().translate(block, -100.0, -100.0, 0.0).unwrap();
            body = c.as_mut().cut(block, body).unwrap();
        }
        let ([x, y], end) = (self.outline[3], self.outline[2]);
        let (long, turn) = (
            (end[0] - x).hypot(end[1] - y),
            (end[1] - y).atan2(end[0] - x),
        );
        let upright = c.as_mut().box3(2.0, 2.0, 62.0).unwrap();
        let upright = c
            .as_mut()
            .translate(upright, x - 1.0, y - 1.0, -1.0)
            .unwrap();
        let along = c.as_mut().box3(long + 2.0, 2.0, 60.0).unwrap();
        let along = c.as_mut().translate(along, -1.0, -1.0, 5.0).unwrap();
        let along = c.as_mut().rotate(along, 0.0, 0.0, 1.0, turn).unwrap();
        let along = c.as_mut().translate(along, x, y, 0.0).unwrap();
        let region = c.as_mut().fuse(upright, along).unwrap();
        c.round_in(body, region, self.r, false)
    }

    /// How far a point near the corner lies out of the prism whose hollow edge alone is rounded, and how deep in a ball
    /// of radius `r` that stands in this prism.
    fn beyond(&self, p: [f64; 3]) -> [f64; 2] {
        let (r, v) = (self.r, self.outline);
        let way = |to: [f64; 2]| {
            let d = [to[0] - v[3][0], to[1] - v[3][1]];
            d.map(|x| x / d[0].hypot(d[1]))
        };
        // Along both walls, and out of them.
        let (a, b) = (way(v[2]), way(v[4]));
        let (out_a, out_b) = ([-a[1], a[0]], [b[1], -b[0]]);
        let dot = |a: [f64; 2], b: [f64; 2]| a[0] * b[0] + a[1] * b[1];
        // The axis of the round in the hollow, and where it touches the walls.
        let touch = r / ((1.0 + dot(a, b)) / (1.0 - dot(a, b))).sqrt().recip();
        let axis = [0, 1].map(|i| v[3][i] + touch * a[i] + r * out_a[i]);
        let q = [p[0] - v[3][0], p[1] - v[3][1]];
        let from_axis = [p[0] - axis[0], p[1] - axis[1]];
        let (far, on_a, on_b) = (from_axis[0].hypot(from_axis[1]), dot(q, a), dot(q, b));
        let past = |on: f64, out: f64| on > touch && out > -2.0 * r;
        let out = if past(on_a, dot(q, out_a)) && dot(q, out_a) < r {
            dot(q, out_a)
        } else if past(on_b, dot(q, out_b)) && dot(q, out_b) < r {
            dot(q, out_b)
        } else {
            r - far
        };
        // The middle of such a ball goes along a wall, round the axis, and along the other wall, up to where the ball
        // touches the top.
        let along = |t: f64, way: [f64; 2], out: [f64; 2]| {
            [0, 1].map(|i| axis[i] + t * way[i] - 2.0 * r * out[i])
        };
        let from = f64::atan2(-out_a[1], -out_a[0]);
        let turn = (f64::atan2(-out_b[1], -out_b[0]) - from).rem_euclid(2.0 * PI) - 2.0 * PI;
        let round = |t: f64| {
            let at = from + turn * t;
            [axis[0] + 2.0 * r * at.cos(), axis[1] + 2.0 * r * at.sin()]
        };
        let steps = (0..=1000).map(|k| f64::from(k) / 1000.0);
        let middles = steps.flat_map(|t| {
            [
                along(15.0 * t, a, out_a),
                round(t),
                along(15.0 * t, b, out_b),
            ]
        });
        let near = middles.map(|[x, y]| {
            let up = p[2].min(self.high([x, y])) - p[2];
            ((x - p[0]).powi(2) + (y - p[1]).powi(2) + up * up).sqrt()
        });
        [out.max(self.above(p)), r - near.fold(f64::MAX, f64::min)]
    }

    /// How far the surface of `round` lies beyond both at the most, near the corner.
    fn worst(&self, mut c: Pin<&mut OcctCtx>, round: usize) -> [f64; 2] {
        let (mut points, mut triangles) = (Vec::new(), Vec::new());
        (c.as_mut())
            .triangulate(round, 0.01, &mut points, &mut triangles)
            .unwrap();
        let [x, y] = self.outline[3];
        let near = |p: &&[f64; 3]| (p[0] - x).hypot(p[1] - y) < 2.5 * self.r && p[2] > 15.0;
        let mut worst = [0.0; 2];
        let mut seen = 0;
        for p in points.as_chunks::<3>().0.iter().filter(near) {
            let here = self.beyond(*p);
            worst = [0, 1].map(|i| f64::max(worst[i], here[i]));
            seen += 1;
        }
        assert!(seen > 200, "{seen} points");
        worst
    }
}

/// At these corners the round on top of one wall runs out, for the edge on top of the other wall stays sharp. Its surface
/// stood up to 0.34 mm out of the round in the hollow edge below the plane, and cut up to 1.1 mm deeper than the ball below
/// the dome, and nothing said so (#367).
#[test]
fn a_round_that_runs_out_at_an_inner_corner_lies_between_the_hollow_and_the_ball() {
    let plane = InnerCorner {
        outline: [
            [-19.0, -28.0],
            [34.0, -27.0],
            [26.0, 11.0],
            [6.0, -4.0],
            [7.0, 36.0],
            [-28.0, 30.0],
        ],
        top: [25.0, 95.0],
        dome: None,
        r: 5.0,
    };
    let dome = InnerCorner {
        outline: [
            [-20.0, -22.0],
            [27.0, -30.0],
            [30.0, 10.0],
            [-0.5, -1.5],
            [2.0, 36.0],
            [-22.0, 32.0],
        ],
        top: [7.5, 60.0],
        dome: Some(120.0),
        r: 4.0,
    };
    for (corner, pocket) in [
        (&plane, false),
        (&plane, true),
        (&dome, false),
        (&dome, true),
    ] {
        let mut c = new_ctx(DIGESTS);
        let round = corner.rounded(c.pin_mut(), pocket).unwrap();
        let [out, deep] = corner.worst(c.pin_mut(), round);
        assert!(out < 1.0e-4 && deep < 1.0e-4, "{out}, {deep}");
    }
}

/// With upright walls at right angles and a level top the surface at such a corner was right within 0.01 mm, and stays.
#[test]
fn a_round_that_runs_out_at_a_square_corner_is_made() {
    let corner = InnerCorner {
        outline: [
            [-28.0, -28.0],
            [32.0, -28.0],
            [32.0, 0.0],
            [0.0, 0.0],
            [0.0, 32.0],
            [-28.0, 32.0],
        ],
        top: [0.0, 0.0],
        dome: None,
        r: 4.0,
    };
    for pocket in [false, true] {
        let mut c = new_ctx(DIGESTS);
        let round = corner.rounded(c.pin_mut(), pocket).unwrap();
        let [out, deep] = corner.worst(c.pin_mut(), round);
        assert!(out < 1.0e-2 && deep < 1.0e-2, "{out}, {deep}");
    }
}

/// A round boss on a plate, 80 mm wide, with a corner cut out of both from the top to the bottom. One wall of the cut goes
/// from the edge of the plate along the line through the middle of the boss, and ends `behind` mm away from this middle at
/// the other one.
struct CutBoss {
    radius: f64,
    behind: f64,
    r: f64,
}

impl CutBoss {
    /// From where round the boss its foot is left, as an angle from the first wall.
    fn from(&self) -> f64 {
        (self.behind / self.radius).acos()
    }

    /// Where along the first wall the ball in the plate comes to the round at the foot: straight below the axis of that one.
    fn meet(&self) -> f64 {
        ((self.radius + self.r).powi(2) - self.r.powi(2)).sqrt()
    }

    /// The boss with a round at its foot and one on the edge of the plate on top of the first wall, and by how much this
    /// makes it larger. The cut is turned by so many quarters; the seam of the boss stays at +X.
    fn rounded(&self, mut c: Pin<&mut OcctCtx>, quarters: u8, wall_first: bool) -> (usize, f64) {
        let turn = f64::from(quarters) * PI / 2.0;
        let plate = c.as_mut().box3(80.0, 80.0, 10.0).unwrap();
        let plate = c.as_mut().translate(plate, -40.0, -40.0, -10.0).unwrap();
        let boss = c.as_mut().cylinder(2.0 * self.radius, 30.0).unwrap();
        let whole = c.as_mut().fuse(plate, boss).unwrap();
        let corner = c.as_mut().box3(100.0, 100.0, 100.0).unwrap();
        let corner = (c.as_mut().translate(corner, self.behind, 0.0, -50.0)).unwrap();
        let corner = c.as_mut().rotate(corner, 0.0, 0.0, 1.0, turn).unwrap();
        let body = c.as_mut().cut(whole, corner).unwrap();
        let before = c.volume(body).unwrap();

        // Each edge by the middle of its mass and its length. The seam parts the foot, but where the cut begins at it.
        let (from, to) = (turn + self.from(), turn + 2.0 * PI);
        let arcs = match quarters {
            0 => vec![[from, to]],
            _ => vec![[from, 2.0 * PI], [2.0 * PI, to]],
        };
        let foot = arcs
            .iter()
            .filter(|[a, b]| b - a > 1.0e-9)
            .flat_map(|[a, b]| {
                let (mid, half) = ((a + b) / 2.0, (b - a) / 2.0);
                let far = self.radius * half.sin() / half;
                [
                    far * mid.cos(),
                    far * mid.sin(),
                    0.0,
                    2.0 * half * self.radius,
                ]
            });
        let mid = (self.radius + 40.0) / 2.0;
        let wall = [mid * turn.cos(), mid * turn.sin(), 0.0, 40.0 - self.radius];
        let edges: Vec<f64> = match wall_first {
            true => wall.into_iter().chain(foot).collect(),
            false => foot.chain(wall).collect(),
        };
        let round = c.as_mut().fillet_edges(body, &edges, self.r).unwrap();
        let more = c.volume(round).unwrap() - before;
        (round, more)
    }

    /// How much the round at the foot fills, between the wall that the boss ends at behind the corner and the first one.
    fn foot(&self) -> f64 {
        const N: usize = 2000;
        let at = |i: usize| (i as f64 + 0.5) / N as f64 * PI / 2.0;
        let ring = (0..N).map(|i| {
            let (sin, cos) = at(i).sin_cos();
            let far = self.radius + self.r * (1.0 - cos);
            let high = self.r * (1.0 - sin);
            high * far * (2.0 * PI - (self.behind / far).acos()) * self.r * sin
        });
        ring.sum::<f64>() * PI / 2.0 / N as f64
    }

    /// How far the surface of `round` near the corner lies out of the body whose foot alone is rounded, and how deep in a
    /// ball that rolls in this body along the first wall, below the plate, the round at the foot and the boss.
    fn worst(&self, mut c: Pin<&mut OcctCtx>, round: usize, quarters: u8) -> [f64; 2] {
        let (mut points, mut triangles) = (Vec::new(), Vec::new());
        (c.as_mut())
            .triangulate(round, 0.01, &mut points, &mut triangles)
            .unwrap();
        let (sin, cos) = (f64::from(quarters) * PI / 2.0).sin_cos();
        let (radius, r) = (self.radius, self.r);
        // The middle of the ball, by the angle round the axis of the foot's round, and then up along the boss.
        let middles: Vec<[f64; 3]> = (0..=2000)
            .map(|k| {
                let turn = f64::from(k) / 1000.0;
                let (sin, cos) = (turn.min(1.0) * PI / 2.0).sin_cos();
                let far = radius + r - 2.0 * r * sin;
                let up = r - 2.0 * r * cos + (turn - 1.0).max(0.0) * 3.0 * r;
                [(far * far - r * r).max(0.0).sqrt(), -r, up]
            })
            .collect();
        let mut worst = [0.0; 2];
        let mut seen = 0;
        for &[x, y, z] in points.as_chunks::<3>().0 {
            let [x, y] = [x * cos + y * sin, y * cos - x * sin];
            let near = (x - radius).hypot(y).hypot(z) < 2.5 * r;
            if !near || (y > 1.0e-6 && x < self.behind + 1.0e-6) {
                continue;
            }
            seen += 1;
            let far = x.hypot(y);
            let hollow = (far - radius - r)
                .max(z - r)
                .max(r - (far - radius - r).hypot(z - r));
            let out = y.max(z.min(far - radius).min(hollow));
            let to = |m: &[f64; 3]| (x - m[0]).hypot(y - m[1]).hypot(z - m[2]);
            let deep = r - middles.iter().map(to).fold(f64::MAX, f64::min);
            worst = [f64::max(worst[0], out), f64::max(worst[1], deep)];
        }
        assert!(seen > 100, "{seen} points");
        worst
    }

    /// With the cut in each quarter, and with each of the two edges first.
    fn assert_right(&self) {
        for (quarters, wall_first) in (0..4).flat_map(|k| [(k, false), (k, true)]) {
            let mut c = new_ctx(DIGESTS);
            let (round, more) = self.rounded(c.pin_mut(), quarters, wall_first);
            // The ball takes this away along the wall, and at the corner less than one that keeps its size for a quarter of a
            // turn: (1 - π/4) r² on a way of 1.22 r π/2.
            let along = (1.0 - PI / 4.0) * self.r.powi(2) * (40.0 - self.meet());
            let corner = self.foot() - along - more;
            assert!(corner > 0.0 && corner < 0.42 * self.r.powi(3), "{corner}");
            let [out, deep] = self.worst(c.pin_mut(), round, quarters);
            assert!(out < 1.0e-2 && deep < 1.0e-2, "{out}, {deep}");
        }
    }
}

/// The round at the foot begins at the corner where the round along the first wall runs out, and comes back on the other side of
/// this wall. It was measured against the wall there, too, and refused.
#[test]
fn a_round_that_goes_on_round_a_boss_is_made() {
    for radius in [20.0, 4.0] {
        CutBoss {
            radius,
            behind: 0.0,
            r: 2.0,
        }
        .assert_right();
    }
}

/// The same where the first wall ends 0.2 mm or 1 mm behind the corner, so that the other end of the foot is near to it.
#[test]
fn a_round_at_a_wall_that_ends_behind_the_corner_is_made() {
    for (radius, behind) in [(20.0, 19.8), (4.0, 3.0)] {
        CutBoss {
            radius,
            behind,
            r: 2.0,
        }
        .assert_right();
    }
}

/// The hollow edge between two walls under a dome, with the middle of the dome above the corner or straight above a wall. The
/// round could not end at the pole of the ball, nor in the wall through it: both were refused, the first one after two
/// minutes (#368).
#[test]
fn a_hollow_edge_below_the_pole_of_a_dome_is_rounded() {
    const DOME: f64 = 70.0;
    for (corner, r) in [
        ([30.0, 30.0], 4.0),
        ([30.0, 30.0], 2.0),
        ([40.0, 30.0], 4.0),
    ] {
        let mut c = new_ctx(DIGESTS);
        let block = c.pin_mut().box3(60.0, 60.0, 50.0).unwrap();
        let notch = c.pin_mut().box3(60.0, 60.0, 60.0).unwrap();
        let notch = (c.pin_mut().translate(notch, corner[0], corner[1], -5.0)).unwrap();
        let body = c.pin_mut().cut(block, notch).unwrap();
        let ball = c.pin_mut().sphere(2.0 * DOME).unwrap();
        let ball = c.pin_mut().translate(ball, 30.0, 30.0, -40.0).unwrap();
        let body = c.pin_mut().intersect(body, ball).unwrap();
        let before = c.volume(body).unwrap();
        let region = c.pin_mut().box3(2.0, 2.0, 60.0).unwrap();
        let region = (c.pin_mut())
            .translate(region, corner[0] - 1.0, corner[1] - 1.0, -5.0)
            .unwrap();
        let round = c.pin_mut().round_in(body, region, r, false).unwrap();
        let more = c.volume(round).unwrap() - before;
        // What lies between the walls and the round, up to the dome: the heights over a grid that is fine at the round.
        const N: usize = 1000;
        let mut exact = 0.0;
        for i in 0..N {
            let turn = (i as f64 + 0.5) / N as f64 * PI / 2.0;
            let (x, wide) = (r * (1.0 - turn.cos()), r * turn.sin() * PI / 2.0 / N as f64);
            let long = r * (1.0 - turn.sin());
            for j in 0..N {
                let y = (j as f64 + 0.5) / N as f64 * long;
                let far = (corner[0] + x - 30.0).powi(2) + (corner[1] + y - 30.0).powi(2);
                exact += ((DOME * DOME - far).sqrt() - 40.0) * wide * long / N as f64;
            }
        }
        assert!((more - exact).abs() < 1.0e-3, "{more} is not {exact}");
        // The faces of the body keep their names, that on the ball too.
        let (mut operands, mut faces) = (vec![], vec![]);
        c.face_history(round, &mut operands, &mut faces).unwrap();
        let old = (faces.as_chunks::<2>().0.iter()).filter(|from| from[1] != u32::MAX);
        assert_eq!(old.count(), c.face_total(body).unwrap());
    }
}

/// What two crossing cylinders share, with a flat side (#283).
#[test]
fn the_round_of_crossed_cylinders_is_that_of_the_ball() {
    const R: f64 = 4.0;
    let mut c = new_ctx(DIGESTS);
    let [one, two] = [40.0, 56.0].map(|d| {
        let k = c.pin_mut().cylinder(d, 200.0).unwrap();
        c.pin_mut().translate(k, 0.0, 0.0, -100.0).unwrap()
    });
    let two = c.pin_mut().rotate(two, 0.0, 1.0, 0.0, 1.2).unwrap();
    let body = c.pin_mut().intersect(one, two).unwrap();
    let body = cut_beyond(&mut c, body, std::f64::consts::FRAC_PI_2, 8.0);
    let round = c.pin_mut().fillet(body, R).unwrap();
    let inner: [&dyn Fn([f64; 3]) -> [f64; 3]; 3] = [
        &within_of([0.0, 0.0, 1.0], 20.0 - R),
        &within_of([1.2f64.sin(), 0.0, 1.2f64.cos()], 28.0 - R),
        &below([1.0, 0.0, 0.0], 8.0 - R),
    ];
    assert_points_of_the_ball(&mut c, round, R, &inner);
}

/// The lower half of a ball of diameter `size` without `hole`, and a thin ring around its rim.
fn half_a_ball(mut c: Pin<&mut OcctCtx>, size: f64, hole: usize) -> (usize, usize) {
    let body = c.as_mut().sphere(size).unwrap();
    let above = c.as_mut().box3(300.0, 300.0, 75.0).unwrap();
    let above = c.as_mut().translate(above, -150.0, -150.0, 0.0).unwrap();
    let body = c.as_mut().cut(body, above).unwrap();
    let body = c.as_mut().cut(body, hole).unwrap();
    let ring = thin_ring(c, size);
    (body, ring)
}

/// A thin ring around the rim of diameter `size` at z = 0.
fn thin_ring(mut c: Pin<&mut OcctCtx>, size: f64) -> usize {
    let ring = c.as_mut().cylinder(size + 0.02, 0.02).unwrap();
    let inside = c.as_mut().cylinder(size - 0.02, 0.02).unwrap();
    let ring = c.as_mut().cut(ring, inside).unwrap();
    c.translate(ring, 0.0, 0.0, -0.01).unwrap()
}

/// Half a ball, cut by an upright cylinder on which the round of its rim ends (#282). The surface of the round has to go on
/// past the end of the rim as the ball rolls: made longer by its tangents it lay 0.85 mm off, and the body was 46 mm³ too
/// large.
#[test]
fn a_round_that_ends_on_a_cylinder_is_that_of_the_ball_up_to_it() {
    let mut c = new_ctx(DIGESTS);
    let hole = c.pin_mut().cylinder(120.0, 300.0).unwrap();
    let hole = c.pin_mut().translate(hole, 25.0, 0.0, -150.0).unwrap();
    let (body, ring) = half_a_ball(c.pin_mut(), 150.0, hole);
    let before = c.volume(body).unwrap();
    let round = c.pin_mut().round_in(body, ring, 25.0, false).unwrap();
    // What lies between the flat side, the ball and the torus, as far as the cylinder leaves it, by an integral of its own.
    let taken = before - c.volume(round).unwrap();
    assert!((taken - 76212.663568).abs() < 0.02, "{taken}");
}

/// The second body of #282: a lying cylinder takes the face of the ball away before the round has ended. It is refused. It
/// was a wrong body without an error: three free surfaces, up to z = 0.044 mm, above the cut at z = 0.
#[test]
fn a_round_whose_face_is_cut_away_before_its_end_is_refused() {
    let mut c = new_ctx(DIGESTS);
    let hole = c.pin_mut().cylinder(30.0, 200.0).unwrap();
    let hole = c.pin_mut().rotate(hole, 1.0, 0.0, 0.0, -PI / 2.0).unwrap();
    let hole = c.pin_mut().translate(hole, 51.0, -100.0, -10.0).unwrap();
    let (body, ring) = half_a_ball(c.pin_mut(), 100.0, hole);
    let Err(e) = c.pin_mut().round_in(body, ring, 15.0, false) else {
        panic!("this body was wrong whenever it was built: compare it with the ball")
    };
    assert!(
        e.what().contains("mm beside the rolling ball at"),
        "{}",
        e.what()
    );
}

/// Numbers that are the same in each run, between 0 and 1.
struct Numbers(u64);

impl Numbers {
    fn between(&mut self, from: f64, to: f64) -> f64 {
        self.0 = self
            .0
            .wrapping_mul(6364136223846793005)
            .wrapping_add(1442695040888963407);
        from + (to - from) * (self.0 >> 11) as f64 / (1u64 << 53) as f64
    }
}

/// Half a ball, cut by two planes that cross at the end of its rim. The round ends on both, and the kernel closes it with a free
/// surface there. That lay 0.4 mm beside the ball that rolls on, without an error (#282).
#[test]
fn a_free_surface_beside_the_ball_at_the_end_of_a_round_is_refused() {
    let mut c = new_ctx(DIGESTS);
    // Each plane goes through (31.828, 0, 0).
    let [one, other] = [(1.308, 1.572f64), (0.991, 1.474)]
        .map(|(t, w)| beyond(c.pin_mut(), t, w, 31.828 * t.sin() * w.cos()));
    let both = c.pin_mut().fuse(one, other).unwrap();
    let (body, ring) = half_a_ball(c.pin_mut(), 63.656, both);
    let Err(e) = c.pin_mut().round_in(body, ring, 9.4121, false) else {
        panic!("this body was wrong whenever it was built: compare it with the ball")
    };
    assert!(
        e.what().contains("beside the rolling ball at (2"),
        "{}",
        e.what()
    );
}

/// A cylinder with an upright hole across its rim. The hole takes the wall away before the round has ended on it, and the
/// ball rolls on over the upright edge between the two. The sections of the kernel are circles across the rim there, not
/// those of the ball: 0.08 mm beside it, without an error (#282).
#[test]
fn a_round_that_runs_on_over_an_edge_is_refused_beside_the_ball() {
    const R: f64 = 9.3778;
    const WALL: f64 = 34.039;
    const HOLE: f64 = 18.165;
    const X: f64 = 42.894;
    let mut c = new_ctx(DIGESTS);
    let body = c.pin_mut().cylinder(2.0 * WALL, 60.0).unwrap();
    let body = c.pin_mut().translate(body, 0.0, 0.0, -60.0).unwrap();
    let hole = c.pin_mut().cylinder(2.0 * HOLE, 400.0).unwrap();
    let hole = c.pin_mut().translate(hole, X, 0.0, -200.0).unwrap();
    let body = c.pin_mut().cut(body, hole).unwrap();
    let ring = thin_ring(c.pin_mut(), 2.0 * WALL);
    let p = place_beside_the_ball(c.pin_mut().round_in(body, ring, R, false));
    // Below the flat side z = 0 the middle of the ball goes along a circle around the axis, then along one around the edge.
    let x = (WALL * WALL - HOLE * HOLE + X * X) / (2.0 * X);
    let y = (WALL * WALL - x * x).sqrt();
    let on_wall = (p[0].hypot(p[1]) - (WALL - R)).hypot(p[2] + R) - R;
    let on_edge = ((p[0] - x).hypot(p[1].abs() - y) - R).hypot(p[2] + R) - R;
    assert!(on_wall.abs() > 0.01 && on_edge.abs() > 0.01, "{p:?}");
}

/// Half a ball, cut by two planes that cross beside the end of its rim. The surface of the round is made longer by its
/// tangents there, and left the ball by 0.4 mm without an error (#282).
#[test]
fn a_round_that_leaves_the_ball_near_its_end_is_refused() {
    const R: f64 = 12.414;
    const BALL: f64 = 36.955;
    let cuts = roof(BALL, [1.127, 2.138], [2.105, 1.081], -8.081);
    let mut c = new_ctx(DIGESTS);
    let [one, other] = cuts.map(|(t, w, d)| beyond(c.pin_mut(), t, w, d));
    let both = c.pin_mut().fuse(one, other).unwrap();
    let (body, ring) = half_a_ball(c.pin_mut(), 2.0 * BALL, both);
    let p = place_beside_the_ball(c.pin_mut().round_in(body, ring, R, false));
    let off = (cuts.iter()).fold(half_ball_rounded(BALL, R, p), |off, &(t, w, d)| {
        off.max(above(t, w, d, p))
    });
    assert!(off.abs() > 0.01, "{p:?} is {off} mm outside");
}

/// Two such planes that cross at the end of the rim. The round ends on one of them, and went on over the other one, out of
/// the body: 0.17 mm without an error (#282).
#[test]
fn a_round_that_would_stick_out_over_the_next_face_is_refused() {
    const BALL: f64 = 45.709;
    let cuts = roof(BALL, [1.825, 2.235], [2.119, 1.097], 0.0);
    let mut c = new_ctx(DIGESTS);
    let [one, other] = cuts.map(|(t, w, d)| beyond(c.pin_mut(), t, w, d));
    let both = c.pin_mut().fuse(one, other).unwrap();
    let (body, ring) = half_a_ball(c.pin_mut(), 2.0 * BALL, both);
    let Err(e) = c.pin_mut().round_in(body, ring, 13.658, false) else {
        panic!("this body was wrong whenever it was built: compare it with the planes")
    };
    assert!(e.what().contains(" runs into a wall "), "{}", e.what());
    let p = place_named(e.what());
    let out = cuts.map(|(t, w, d)| above(t, w, d, p));
    assert!(out[0].max(out[1]) > 0.01, "{p:?} is {out:?} mm outside");
}

/// A block below z = 0 whose upper right edge goes along y from the front y = 0, and a region around that edge. With a
/// `notch` the region has an inward edge below it too, with room for a round of 50 mm on each.
fn a_block(mut c: Pin<&mut OcctCtx>, notch: bool) -> (usize, usize) {
    let mut block = |x: f64, y: f64, size: [f64; 3]| {
        let block = c.as_mut().box3(size[0], size[1], size[2]).unwrap();
        c.as_mut().translate(block, x, y, x).unwrap()
    };
    let thin = [0.02, 400.0, 0.02];
    let (body, region) = (block(-200.0, 0.0, [200.0; 3]), block(-0.01, -100.0, thin));
    if !notch {
        return (body, region);
    }
    let (step, inward) = (
        block(-300.0, -100.0, [200.0, 400.0, 200.0]),
        block(-100.01, -100.0, thin),
    );
    let body = c.as_mut().cut(body, step).unwrap();
    (body, c.fuse(region, inward).unwrap())
}

/// The round of 50 mm on the outward edge of [`a_block`], when a slanting plane has cut its front end away. The kernel ends
/// the round on the front, and the middle of that end goes `over` mm beyond the plane.
fn assert_sticks_out(notch: bool, over: f64) {
    let mut c = new_ctx(DIGESTS);
    let (body, region) = a_block(c.pin_mut(), notch);
    // The normal is (1, -1, 1), and the middle of the round lies at x = z = -(1 - 1 / sqrt 2) 50.
    let (t, w) = ((1.0 / 3f64.sqrt()).acos(), -PI / 4.0);
    let d = (2f64.sqrt() - 2.0) * 50.0 / 3f64.sqrt() - over;
    let corner = beyond(c.pin_mut(), t, w, d);
    let body = c.pin_mut().cut(body, corner).unwrap();
    let Err(e) = c.pin_mut().round_in(body, region, 50.0, false) else {
        panic!("this body was wrong whenever it was built: compare it with the plane")
    };
    assert!(e.what().contains(" runs into a wall "), "{}", e.what());
    let out = above(t, w, d, place_named(e.what()));
    assert!(out > 0.01 && out < over + 0.001, "{out} mm: {}", e.what());
}

/// Only 4.4 of the 90 degrees of the end stick out, less than the distance of 16 places along it.
#[test]
fn a_round_that_sticks_out_in_a_narrow_place_is_refused() {
    assert_sticks_out(false, 0.03);
}

/// An inward edge in the same region does not hide that.
#[test]
fn an_inward_round_does_not_hide_an_outward_one_that_sticks_out() {
    assert_sticks_out(true, 1.0);
}

/// The round of an inward edge ends beside the old front, and that is no fault. It adds what the outward one takes away.
#[test]
fn an_inward_round_may_end_beside_the_old_face() {
    let mut c = new_ctx(DIGESTS);
    let (body, region) = a_block(c.pin_mut(), true);
    let round = c.pin_mut().round_in(body, region, 50.0, false).unwrap();
    let volume = c.volume(round).unwrap();
    assert!((volume - 6.0e6).abs() < 1.0, "{volume}");
}

/// Rounds of all edges and of edges by their keys name the place too, not only that the radius may be too large (#282).
#[test]
fn a_refused_round_without_a_region_names_the_place() {
    let mut c = new_ctx(DIGESTS);
    // The lying hole reaches from x = 12 past the wall, and takes the flat side z = 0 away there. That ends on the rim
    // where 12² + y² = 20².
    let hole = c.pin_mut().cylinder(8.8, 200.0).unwrap();
    let hole = c.pin_mut().translate(hole, 0.0, 0.0, -100.0).unwrap();
    let hole = c.pin_mut().rotate(hole, 1.0, 0.0, 0.0, PI / 2.0).unwrap();
    let hole = c.pin_mut().translate(hole, 16.4, 0.0, 0.0).unwrap();
    let body = c.pin_mut().cylinder(40.0, 30.0).unwrap();
    let body = c.pin_mut().cut(body, hole).unwrap();
    let Err(e) = c.pin_mut().fillet(body, 11.3) else {
        panic!("this body was refused: compare it with the ball")
    };
    let [x, y, z] = place_named(e.what());
    let off = (x - 12.0).hypot(y.abs() - 16.0).hypot(z);
    assert!(off < 1e-3, "{}", e.what());

    // The rim of a_round_that_comes_back_beside_the_ball_is_refused, by its middle and its length.
    let beyond = beyond(c.pin_mut(), 1.602, 0.0, 29.459);
    let (body, _) = half_a_ball(c.pin_mut(), 85.37, beyond);
    let half = PI - (29.459 / 1.602f64.sin() / 42.685).acos();
    let rim = [-42.685 * half.sin() / half, 0.0, 0.0, 2.0 * 42.685 * half];
    let p = place_beside_the_ball(c.pin_mut().fillet_edges(body, &rim, 11.3689));
    let off = half_ball_rounded(42.685, 11.3689, p).max(above(1.602, 0.0, 29.459, p));
    assert!(off.abs() > 0.01, "{p:?} is {off} mm outside");
}

/// Two planes, each as `[t, w]` of [`beyond`]: the first one goes through the point (`x`, 0, 0), the other one passes it at
/// the distance `beside`.
fn roof(x: f64, one: [f64; 2], other: [f64; 2], beside: f64) -> [(f64, f64, f64); 2] {
    [(one, 0.0), (other, beside)].map(|([t, w], past)| (t, w, x * t.sin() * w.cos() + past))
}

/// A block of 60 x 40 x 30 mm. The edge above the side x = 0 is rounded, and beside it lies a hole that is seen neither on
/// the top nor on that side: drilled from below, across, or a hollow ball. The builder does not see it, and gave back a
/// body whose round goes through the wall of the hole. How deep it stands in the round is known: the round is a quarter
/// of a cylinder.
#[test]
fn a_round_that_runs_into_a_hole_beside_the_edge_is_refused() {
    let mut numbers = Numbers(282);
    let (mut refused, mut built) = (0, 0);
    while refused + built < 300 {
        let kind = (refused + built) % 3;
        let r = numbers.between(4.0, 16.0);
        let deep = 10f64.powf(numbers.between(-2.0, 0.3));
        let deep = if numbers.between(0.0, 1.0) < 0.5 {
            -deep
        } else {
            deep
        };
        let (sin, cos) = numbers.between(0.55 * PI, 0.95 * PI).sin_cos();
        let d = numbers.between(1.0, 4.0);
        // The point of the hole that is the farthest from the axis of the round, and the middle of the hole.
        let from_axis = |far: f64| [r + far * cos, 30.0 - r + far * sin];
        let tip = from_axis(r + deep);
        let middle = from_axis(r + deep - d);
        let (left, top) = if kind == 0 {
            (tip[0], tip[1])
        } else {
            (middle[0] - d, middle[1] + d)
        };
        if left < 0.3 || top > 29.7 || r + deep < d {
            continue;
        }
        let mut c = new_ctx(DIGESTS);
        let mut c = c.pin_mut();
        let block = c.as_mut().box3(60.0, 40.0, 30.0).unwrap();
        let (hole, hole_volume) = match kind {
            0 => {
                let hole = c.as_mut().cylinder(2.0 * d, tip[1] + 5.0).unwrap();
                let hole = c.as_mut().translate(hole, tip[0] + d, 20.0, -5.0).unwrap();
                (hole, PI * d * d * tip[1])
            }
            1 => {
                let hole = c.as_mut().cylinder(2.0 * d, 60.0).unwrap();
                let hole = c.as_mut().rotate(hole, 1.0, 0.0, 0.0, -PI / 2.0).unwrap();
                let hole = c
                    .as_mut()
                    .translate(hole, middle[0], -10.0, middle[1])
                    .unwrap();
                (hole, PI * d * d * 40.0)
            }
            _ => {
                let hole = c.as_mut().sphere(2.0 * d).unwrap();
                let hole = c
                    .as_mut()
                    .translate(hole, middle[0], 20.0, middle[1])
                    .unwrap();
                (hole, 4.0 / 3.0 * PI * d.powi(3))
            }
        };
        let body = c.as_mut().cut(block, hole).unwrap();
        let edge = c.as_mut().box3(0.02, 42.0, 0.02).unwrap();
        let edge = c.as_mut().translate(edge, -0.01, -1.0, 29.99).unwrap();
        let case = format!("kind {kind}, {deep:.4} mm deep, radius {r:.3}, hole {d:.3} at {tip:?}");
        match c.as_mut().round_in(body, edge, r, false) {
            Err(e) => {
                assert!(deep > 0.0, "{case}: {}", e.what());
                // (Across, the hole goes through the faces at the ends of the edge, and most often the builder ends there.)
                let told = e.what().contains("runs into a wall beside the edge");
                assert!(told || kind == 1, "{case}: {}", e.what());
                refused += 1;
            }
            Ok(round) => {
                let right = 60.0 * 40.0 * 30.0 - hole_volume - (1.0 - PI / 4.0) * r * r * 40.0;
                let volume = c.volume(round).unwrap();
                assert!(
                    deep < 0.0,
                    "{case}: not refused, {} from {right}",
                    volume - right
                );
                assert!(
                    (volume - right).abs() < 1e-3,
                    "{case}: {volume} for {right}"
                );
                built += 1;
            }
        }
    }
    assert!(
        refused > 100 && built > 100,
        "{refused} refused, {built} built"
    );
}
