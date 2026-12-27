// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//
// SPDX-License-Identifier: LGPL-2.1-only WITH OCCT-exception-1.0

//! The distance of a point from the balls at a corner where three rounds meet.

use std::sync::Arc;

use occt_geom::{Plane, SphericalSurface, Surface};
use occt_gp::{Ax3, Dir};

use super::*;

const BIG: f64 = 30.0;
const R: f64 = 10.0;

/// A quarter of a ball of 30 mm, x < 0 and z < 0. Balls of 10 mm touch its three faces at (-10, ±a, -10), with a² = 200.
fn corner(y: f64) -> Corner {
    let plane = |normal, x| -> HSurface {
        Arc::new(Surface::Plane(Plane::new(Ax3::new(Pnt::default(), normal, x).unwrap())))
    };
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
    let turn = a.atan2(-10.0).rem_euclid(2.0 * std::f64::consts::PI);
    let above = [Pnt2d::new(std::f64::consts::PI, level(-10.0)), Pnt2d::new(turn, level(-10.0))];
    let beside = [Pnt2d::new(y.signum().atan2(-0.6).rem_euclid(6.283185307179586), level(-14.0)), above[1]];
    let straight = ([Pnt2d::new(0.0, -10.0), Pnt2d::new(a, -10.0)], [Pnt2d::new(-10.0, 0.0), Pnt2d::new(-10.0, a)]);
    let end = |one: (i32, &HSurface, [Pnt2d; 2]), two: (i32, &HSurface, [Pnt2d; 2])| End {
        faces: [one, two].map(|(number, s, at)| (number, s.clone(), at.to_vec())),
        round: (top.clone(), vec![]),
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
