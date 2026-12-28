// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//
// SPDX-License-Identifier: LGPL-2.1-only WITH OCCT-exception-1.0

//! The distance of a point from the balls at a corner where three rounds meet.

use std::f64::consts::{PI, TAU};
use std::sync::Arc;

use occt_brepbuilder::MakeFace;
use occt_geom::geom2d::GeomCurve2d;
use occt_geom::{BSplineSurface, CylindricalSurface, Plane, PropsSurface, SphericalSurface, Surface};
use occt_gp::{Ax3, Dir};

use super::*;
use crate::chfi3d::run_out::run_out;

const BIG: f64 = 30.0;
const R: f64 = 10.0;

/// A plane through the origin.
fn plane(normal: Dir, x: Dir) -> HSurface {
    plane_at(Pnt::default(), normal, x)
}

fn plane_at(origin: Pnt, normal: Dir, x: Dir) -> HSurface {
    Arc::new(Surface::Plane(Plane::new(Ax3::new(origin, normal, x).unwrap())))
}

/// A quarter of a ball of 30 mm, x < 0 and z < 0. Balls of 10 mm touch its three faces at (-10, ±a, -10), with a² = 200.
fn corner(y: f64) -> Corner {
    // Places on the flat faces are (y, z) and (x, y); on the ball they are the angles about Z and above the plane z = 0.
    let (side, top) = (plane(Dir::DX, Dir::DY), plane(Dir::DZ, Dir::DX));
    let ball: HSurface =
        Arc::new(Surface::Sphere(SphericalSurface::new(Ax3::new(Pnt::default(), Dir::DZ, Dir::DX).unwrap(), BIG).unwrap()));
    // For each round the ball in the middle of its edge, and the one at the corner that `y` names.
    let a = y.signum() * 200f64.sqrt();
    let level = |z: f64| (z / (BIG - R)).asin();
    let edge = (400f64 - 100.0).sqrt();
    let on_top = [Pnt2d::new(-edge, 0.0), Pnt2d::new(-10.0, a)];
    let on_side = [Pnt2d::new(0.0, -edge), Pnt2d::new(a, -10.0)];
    let turn = a.atan2(-10.0).rem_euclid(TAU);
    let above = [Pnt2d::new(PI, level(-10.0)), Pnt2d::new(turn, level(-10.0))];
    let beside = [Pnt2d::new(y.signum().atan2(-0.6).rem_euclid(TAU), level(-14.0)), above[1]];
    let straight = ([Pnt2d::new(0.0, -10.0), Pnt2d::new(a, -10.0)], [Pnt2d::new(-10.0, 0.0), Pnt2d::new(-10.0, a)]);
    let end = |one: (i32, &HSurface, [Pnt2d; 2]), two: (i32, &HSurface, [Pnt2d; 2])| End {
        faces: [one, two].map(|(number, s, at)| (number, s.clone(), at.to_vec())),
        round: (top.clone(), vec![]),
        odd: false,
    };
    let ends = [
        end((1, &side, straight.0), (2, &top, straight.1)),
        end((2, &top, on_top), (3, &ball, above)),
        end((1, &side, on_side), (3, &ball, beside)),
    ];
    Corner::new(&ends, R, vec![]).unwrap().unwrap()
}

/// Two flat faces and a ball have such a ball at each end of their common edge: the one at this corner counts, and a point on
/// it is no further from it because the big ball has a far side, too.
#[test]
fn the_ball_stands_at_this_corner_and_not_at_the_other() {
    for y in [-1.0, 1.0] {
        let corner = corner(y);
        let middle = XYZ::new(-10.0, y * 200f64.sqrt(), -10.0);
        assert_eq!(corner.still.len(), 1);
        assert!((corner.still[0].0 - middle).modulus() < 1.0e-9, "{:?}", corner.still);
        // Between the three places where it touches.
        let out = XYZ::new(1.0, y, 1.0) * (1.0 / 3f64.sqrt());
        for off in [-0.4, 0.0, 0.7] {
            let told = corner.off(&(middle + out * (R + off)), &mut [None, None, None]);
            assert!(told.is_some_and(|told| (told - off).abs() < 1.0e-9), "{told:?}, not {off}");
        }
    }
}

/// Between two faces the ball rolls, but no further than to the third one.
#[test]
fn a_ball_that_is_too_near_to_the_third_face_does_not_count() {
    let corner = corner(1.0);
    let none = || [None, None, None];
    // On the round between the two flat faces: before the corner, and as far behind it.
    let round = |y: f64| XYZ::new(-10.0 + 50f64.sqrt(), y, -10.0 + 50f64.sqrt());
    let end = 200f64.sqrt();
    assert!(corner.off(&round(end - 3.0), &mut none()).is_some_and(|off| off.abs() < 1.0e-9));
    let behind = round(end + 3.0);
    let from_ball = (behind - XYZ::new(-10.0, end, -10.0)).modulus() - R;
    let told = corner.off(&behind, &mut none());
    assert!(told.is_some_and(|told| (told - from_ball).abs() < 1.0e-9 && told > 0.4), "{told:?}, not {from_ball}");
}

/// The rounds of an L at the inner corner of its top: material below z = 0, but not where x > 0 and y > 0. The round between
/// the walls bends the other way than the two on top. The ball under the top touches a wall until that round begins, 10 mm
/// from the corner, and then rolls over that round: its middle goes along a circle of 20 mm about (10, 10).
fn inner_corner() -> Corner {
    Corner::new(&inner_ends(-R), R, vec![]).unwrap().unwrap()
}

/// The ends of the round on the top of one wall, of that in the hollow, which goes up to `high` on the other wall, and of the
/// third one.
fn inner_ends(high: f64) -> [End; 3] {
    let (top, wall_x, wall_y) = (plane(Dir::DZ, Dir::DX), plane(Dir::DX, Dir::DY), plane(Dir::DY, Dir::DZ));
    let axis = Ax3::new(Pnt::new(R, R, 0.0), Dir::DZ, Dir::DX).unwrap();
    let hollow: HSurface = Arc::new(Surface::Cylinder(CylindricalSurface::new(axis, R).unwrap()));
    let at = |x, y| Pnt2d::new(x, y);
    // Places on the walls are (y, z) and (z, x). For each round the ball in its middle first, and then the one at its end.
    let on_x = |y: f64| (2, wall_x.clone(), vec![at(y, -R), at(R, -R)]);
    let on_y = |x: f64| (3, wall_y.clone(), vec![at(-R, x), at(-R, R)]);
    let on_top = |x: f64, y: f64| (1, top.clone(), vec![at(x, y), at(x.min(R), y.min(R))]);
    let between = [(2, wall_x.clone(), vec![at(R, -30.0), at(R, -R)]), (3, wall_y.clone(), vec![at(-30.0, R), at(high, R)])];
    [
        End { faces: [on_top(-R, 30.0), on_x(30.0)], round: (top.clone(), vec![]), odd: false },
        End { faces: between, round: (hollow, vec![at(1.25 * PI, -30.0), at(1.25 * PI, -R)]), odd: true },
        End { faces: [on_top(30.0, -R), on_y(30.0)], round: (top.clone(), vec![]), odd: false },
    ]
}

/// How far `p` lies outside of the ring at the inner corner of the L.
fn off_ring(p: &XYZ) -> f64 {
    let from_axis = (p.x() - R).hypot(p.y() - R);
    (2.0 * R - from_axis).hypot(p.z() + R) - R
}

fn off_at(corner: &Corner, p: &XYZ) -> Option<f64> {
    corner.off(p, &mut corner.pairs.iter().map(|_| None).collect::<Vec<_>>())
}

/// Where the round between the walls is, no wall is left for the ball under the top to touch. A surface that goes straight on
/// from the round before the corner was held for right there: each of its places lies on a ball between the top and the
/// wall, as if this one went on to the corner.
#[test]
fn a_ball_that_would_touch_a_wall_behind_the_round_does_not_count() {
    let corner = inner_corner();
    for y in [1.0, 5.0, 8.0] {
        for turn in [0.3, 0.8, 1.2f64] {
            let p = XYZ::new(R * (turn.sin() - 1.0), y, R * (turn.cos() - 1.0));
            let (told, off) = (off_at(&corner, &p), off_ring(&p));
            assert!(off < -0.01 && told.is_some_and(|told| (told - off).abs() < 1.0e-6), "{told:?}, not {off} at {p:?}");
        }
    }
    // Outside of all balls, between the round between the walls and the top.
    let p = XYZ::new(4.0, 1.0, -2.0);
    let told = off_at(&corner, &p);
    assert!(told.is_some_and(|told| (told - off_ring(&p)).abs() < 1.0e-6 && told > 2.17), "{told:?}");
}

/// The places of the right surface at that corner are right: on the ring, on the rounds before it, on the round between the
/// walls below it, and on the top beside it.
#[test]
fn the_ring_round_an_inner_corner_is_right() {
    let corner = inner_corner();
    let mut right = vec![XYZ::new(-15.0, 3.0, 0.0), XYZ::new(R - R * 0.6, R - R * 0.8, -14.0)];
    for turn in [0.1, 0.8, 1.5f64] {
        for way in [0.05, 0.7, 1.5f64] {
            let out = 2.0 * R - R * turn.sin();
            right.push(XYZ::new(R - out * way.cos(), R - out * way.sin(), R * (turn.cos() - 1.0)));
        }
        right.push(XYZ::new(R * (turn.sin() - 1.0), 17.0, R * (turn.cos() - 1.0)));
        right.push(XYZ::new(17.0, R * (turn.sin() - 1.0), R * (turn.cos() - 1.0)));
    }
    for p in right {
        let told = off_at(&corner, &p);
        assert!(told.is_some_and(|told| told.abs() < 1.0e-6), "{told:?} at {p:?}");
    }
}

/// The same corner, but the edge on top of the wall y = 0 stays sharp. The round on top of the other wall runs out there, and
/// each place between the top, the round in the hollow and the ring is right. Places beyond them are as far off as they lie
/// beyond. This was not measured at all (#367).
#[test]
fn a_round_that_runs_out_lies_between_the_ring_and_the_body_before_it() {
    let [ridge, hollow, _] = inner_ends(0.0);
    let [_, hollow_again, _] = inner_ends(0.0);
    let [ridge_again, ..] = inner_ends(0.0);
    for ends in [[ridge, hollow], [hollow_again, ridge_again]] {
        let corner = Corner::new(&ends, R, vec![]).unwrap().unwrap();
        let told = |p: XYZ| off_at(&corner, &p).unwrap();
        for way in [0.05, 0.7, 1.5f64] {
            // From the axis of the hollow.
            let place = |far: f64, z: f64| XYZ::new(R - far * way.cos(), R - far * way.sin(), z);
            for z in [-8.0, -3.0, -0.5f64] {
                // On the round in the hollow, and as far as the ring.
                let ring = 2.0 * R - (R * R - (z + R).powi(2)).sqrt();
                for part in [0.0, 0.3, 1.0] {
                    let off = told(place(R + part * (ring - R), z));
                    assert!(off.abs() < 1.0e-6, "{off} at {z}, {part}");
                }
                assert!((told(place(R - 0.2, z)) - 0.2).abs() < 1.0e-6);
                let inside = place(ring + 0.1, z);
                assert!(off_ring(&inside) < -0.01 && (told(inside) - off_ring(&inside)).abs() < 1.0e-6);
            }
            assert!(told(place(R + 3.0, 0.0)).abs() < 1.0e-6);
            assert!((told(place(R + 3.0, 0.1)) - 0.1).abs() < 1.0e-6);
        }
        // Beside the sharp edge, on the wall and out of it.
        assert!(told(XYZ::new(15.0, 0.0, -0.5)).abs() < 1.0e-6);
        assert!((told(XYZ::new(15.0, 0.1, -0.5)) - 0.1).abs() < 1.0e-6);
    }
}

/// The ball that gets smaller on its way round the hollow makes a surface that keeps both limits. At its borders it has the
/// direction of the round before it, of the top and of the round in the hollow.
#[test]
fn a_ball_that_gets_smaller_keeps_both_limits() {
    let [ridge, hollow, _] = inner_ends(0.0);
    let corner = Corner::new(&[ridge, hollow], R, vec![]).unwrap().unwrap();
    // Where the ball touches the top and the round in the hollow, and where this one ends: angles and heights.
    let first = [Pnt2d::new(-R, R), Pnt2d::new(PI, -R)];
    let made = run_out(corner.runs_out().unwrap(), R, first, Pnt2d::new(1.5 * PI, 0.0)).unwrap().unwrap();
    let near = |a: XYZ, b: XYZ| assert!((a - b).modulus() < 1.0e-5, "{a:?} is not {b:?}");
    let parts = || (0..=30).map(|i| f64::from(i) / 30.0);
    for v in parts() {
        let turn = PI + v * PI / 2.0;
        let ball = R * (1.0 - v).powi(2) * (1.0 + 2.0 * v);
        let middle = XYZ::new(R + (R + ball) * turn.cos(), R + (R + ball) * turn.sin(), -ball);
        for u in parts() {
            let at = made.surface.d1(u, v).unwrap();
            assert!(((at.p.xyz() - middle).modulus() - ball).abs() < 1.0e-6);
            assert!(off_at(&corner, &at.p.xyz()).is_some_and(|off| off.abs() < 1.0e-6));
            // At the end of the round on the ridge the surface has the direction of the ball.
            if v == 0.0 {
                let aslant = at.d1v.xyz().dot(at.p.xyz() - middle) / (at.d1v.magnitude() * R);
                assert!(aslant.abs() < 1.0e-6, "{aslant}");
            }
        }
        let [top, round] = [0.0, 1.0].map(|u| made.surface.d1(u, v).unwrap());
        let out = XYZ::new(turn.cos(), turn.sin(), 0.0);
        near(top.p.xyz(), XYZ::new(middle.x(), middle.y(), 0.0));
        near(round.p.xyz(), XYZ::new(R + R * out.x(), R + R * out.y(), -ball));
        assert!(top.d1u.xyz().z().abs() < 1.0e-6 && round.d1u.xyz().dot(out).abs() < 1.0e-6);
        let (on_top, on_round) = (made.on_top.value(v).unwrap(), made.on_round.value(v).unwrap());
        near(XYZ::new(on_top.x(), on_top.y(), 0.0), top.p.xyz());
        near(XYZ::new(on_round.x(), on_round.y(), 0.0), XYZ::new(turn, -ball, 0.0));
    }
}

/// The round on the ridge is a cylinder about x = z = -10. It may not begin before y = 10, where its ball touches the round in
/// the hollow. Far from the corner a face of it on the other side of its ball is wrong, too.
#[test]
fn a_round_is_measured_at_the_corner_and_far_from_it() {
    let [mut ridge, hollow, _] = inner_ends(0.0);
    ridge.faces[0].2.push(Pnt2d::new(-R, 60.0));
    ridge.faces[1].2.push(Pnt2d::new(60.0, -R));
    let corner = Corner::new(&[ridge, hollow], R, vec![]).unwrap().unwrap();
    // Angles from the top to the wall x = 0, and y.
    let axis = Ax3::new(Pnt::new(-R, 0.0, -R), Dir::DY, Dir::DZ).unwrap();
    let round: HSurface = Arc::new(Surface::Cylinder(CylindricalSurface::new(axis, R).unwrap()));
    let worst = |from: f64, to: f64, low: f64, high: f64| {
        let face = MakeFace::surface_bounds(&round, from, to, low, high, 1.0e-7).unwrap();
        corner.worst(face.face_result().unwrap(), Some(0)).unwrap().0
    };
    assert!(worst(0.0, PI / 2.0, R, 60.0).abs() < 1.0e-6);
    let begins = |turn: f64| -off_ring(&XYZ::new(R * (turn.sin() - 1.0), R - 3.0, R * (turn.cos() - 1.0)));
    let deepest = (0..=1000).map(|i| begins(f64::from(i) / 1000.0 * PI / 2.0)).fold(0.0, f64::max);
    let told = worst(0.0, PI / 2.0, R - 3.0, 60.0);
    assert!(deepest > 0.1 && (told - deepest).abs() < 1.0e-3, "{told} is not {deepest}");
    // The place that lies deepest below both faces.
    let told = worst(PI / 2.0, 2.0 * PI, 40.0, 60.0);
    assert!((told - R * (1.0 + 0.5f64.sqrt())).abs() < 1.0e-3, "{told}");
}

/// If the round in the hollow ends below the top, it is not known in which order the rounds were made.
#[test]
fn a_hollow_that_does_not_reach_the_top_tells_no_limits() {
    let [ridge, hollow, _] = inner_ends(-1.0);
    assert!(Corner::new(&[ridge, hollow], R, vec![]).unwrap().is_none());
}

/// The surface of one piece that lies `high` outside of an eighth of the ball about the origin in its middle, and on it at
/// its borders, with the same sides there.
fn bulged(high: f64) -> Face {
    // Polynomials by their powers. The ball is (a(u) a(v), b(u) a(v), b(v)) with a = (1-t²)/(1+t²) and b = 2t/(1+t²).
    let (a, b, one) = ([1.0, 0.0, -1.0], [0.0, 2.0, 0.0], [1.0, 0.0, 1.0]);
    // (4t (1-t))²
    let bow = [0.0, 0.0, 16.0, -32.0, 16.0];
    let over = |k: usize, n: usize| (0..k).fold(1.0, |c, i| c * (n - i) as f64 / (i + 1) as f64);
    // The poles of the product of two of them, of degree 6.
    let poles = |p: &[f64], q: &[f64]| -> [f64; 7] {
        let mut c = [0.0; 7];
        p.iter().enumerate().for_each(|(i, x)| q.iter().enumerate().for_each(|(j, y)| c[i + j] += x * y));
        std::array::from_fn(|i| (0..=i).map(|j| over(j, i) / over(j, 6) * c[j]).sum())
    };
    let [plain, high_ones] = [&[1.0][..], &bow[..]].map(|part| [a, b, one].map(|p| poles(&p, part)));
    let (mut at, mut weights) = (vec![], vec![]);
    for (i, j) in (0..7).flat_map(|i| (0..7).map(move |j| (i, j))) {
        let w = plain[2][i] * plain[2][j];
        let x = |p: usize, q: usize| (R * plain[p][i] * plain[q][j] + high * high_ones[p][i] * high_ones[q][j]) / w;
        at.push(Pnt::new(x(0, 0), x(1, 0), x(2, 1)));
        weights.push(w);
    }
    let ends = ([0.0, 1.0], [7, 7]);
    let surface = BSplineSurface::new_rational(&at, &weights, 7, &ends.0, &ends.0, &ends.1, &ends.1, 6, 6, false, false).unwrap();
    MakeFace::surface(&Arc::new(Surface::BSpline(surface)), 1.0e-7).unwrap().face_result().unwrap().clone()
}

/// A bulge is told as high as it is, also where its top lies between the places that are asked.
#[test]
fn a_bulge_is_measured_at_its_top() {
    // The corner of a box, where the ball about the origin touches x = 10, y = 10 and z = 10.
    let side = |normal: Dir, x| plane_at(Pnt::new(R * normal.x(), R * normal.y(), R * normal.z()), normal, x);
    let sides = [side(Dir::DX, Dir::DY), side(Dir::DY, Dir::DZ), side(Dir::DZ, Dir::DX)];
    let ends = [0, 1, 2].map(|k| {
        // The round between the sides k and k+1 goes along the third direction. Places on a side have the next two.
        let (one, next) = (k, (k + 1) % 3);
        let place = |i: usize, t: f64| if i == one { Pnt2d::new(0.0, t) } else { Pnt2d::new(t, 0.0) };
        let on = |i: usize| (i as i32 + 1, sides[i].clone(), vec![place(i, -20.0), place(i, 0.0)]);
        End { faces: [on(one), on(next)], round: (sides[k].clone(), vec![]), odd: false }
    });
    let corner = Corner::new(&ends, R, vec![]).unwrap().unwrap();
    for high in [0.0, 0.0101, -0.0101] {
        let (told, at) = corner.worst(&bulged(high), None).unwrap();
        assert!((told - f64::abs(high)).abs() < 1.0e-6, "{told}, not {high}, at {at:?}");
    }
}
