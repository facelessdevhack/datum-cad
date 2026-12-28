// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//
// SPDX-License-Identifier: LGPL-2.1-only WITH OCCT-exception-1.0

//! The distance of a point from the balls at the end of a round.

use std::sync::Arc;

use occt_brepbuilder::{MakeEdge, MakeFace, MakePolygon};
use occt_geom::{Line, Plane, SphericalSurface, Surface};
use occt_gp::{Ax3, Dir, Vec3};

use super::*;

/// The upright face x = 0 ends on an edge that falls away, and a ball of 15 mm below z = 0 rolls on along that edge. It lies
/// nearer to the face than its radius then, and touches the edge below the height at which it touched the face.
#[test]
fn a_ball_on_an_edge_is_asked_below_the_one_on_both_faces() {
    let origin = Pnt::new(0.0, 0.0, 0.0);
    let plane = |normal, x| -> HSurface {
        Arc::new(Surface::Plane(Plane::new(Ax3::new(origin, normal, x).unwrap())))
    };
    // Places on them are (y, z) and (x, y).
    let (upright, flat) = (plane(Dir::DX, Dir::DY), plane(Dir::DZ, Dir::DX));
    let (at, to) = ([Pnt2d::new(0.0, -15.0)], [Pnt2d::new(-15.0, 0.0)]);
    let on = supports([(&upright, &at), (&flat, &to)], 15.0).unwrap().unwrap();
    let falling = Line::from_pnt_dir(Pnt::new(0.0, 0.0, -20.0), Dir::from_vec(Vec3::new(0.0, 1.0, -2.0)).unwrap());
    let edge = MakeEdge::curve_params(&Arc::new(falling.into()), -5.0, 5.0).unwrap().edge().unwrap().clone();
    let rail = Rail::new(&edge, &[0.0]).unwrap();

    // The ball about (-10, 10, -15) touches the edge at (0, 0, -20), and this lies between that and z = 0.
    let p = XYZ::new(-1.0, 1.0, -18.0);
    let off = 171f64.sqrt() - 15.0;
    assert!(from_faces(on.each_ref(), &p, ENOUGH, &mut None).is_none());
    let told = beside(&on, &[rail], &p, ENOUGH, &mut None);
    assert!(told.is_some_and(|told| (told - off).abs() < 1.0e-6), "{told:?}, not {off}");
}

/// Beyond the pole of a sphere the parameters turn round, and with them the normal: a ball that did not fit under a dome was
/// held for one that does, and a right ring at its top for one that is 0.09 mm off.
#[test]
fn the_foot_on_a_sphere_is_found_at_its_pole_too() {
    for direct in [true, false] {
        let mut at = Ax3::new(Pnt::new(1.0, 2.0, 3.0), Dir::DZ, Dir::DX).unwrap();
        if !direct {
            at.y_reverse();
        }
        let sphere: HSurface = Arc::new(Surface::Sphere(SphericalSurface::new(at, 80.0).unwrap()));
        // The normal of a sphere whose axes are left-handed goes inward.
        let side = if direct { -3.0 } else { 3.0 };
        let dome = Support::new(&sphere, &[Pnt2d::new(0.3, 1.53)], side).unwrap();
        for (x, y) in [(0.0, 0.0), (1.0e-9, 0.0), (0.02, -0.01), (-0.4, 0.3)] {
            let c = XYZ::new(1.0 + x, 2.0 + y, 3.0 + 78.5);
            let deep = 80.0 - f64::hypot(x, y).hypot(78.5);
            let told = dome.depth(&c).map(|(_, deep)| deep);
            assert!(told.is_some_and(|told| (told - deep).abs() < 1.0e-9), "{told:?}, not {deep}, at {x}, {y}");
        }
    }
}

/// What a polynomial can reach between the places, against its largest value at them: in each piece about three times as
/// much at the most, whatever its degree is. (The sum of the sizes of Lagrange's polynomials of these places tells that.)
#[test]
fn a_polynomial_shows_at_the_places() {
    for degree in 1..=25 {
        for inside in [&[][..], &[0.3][..], &[0.1, 0.2, 0.7][..]] {
            let places = between(0.0, 1.0, inside, degree);
            let ends: Vec<f64> = [0.0].iter().chain(inside).chain(&[1.0]).copied().collect();
            for piece in ends.windows(2) {
                let here: Vec<f64> = places.iter().copied().filter(|t| (piece[0]..piece[1]).contains(t)).collect();
                assert!(here.len() > degree as usize);
                let size = |t: f64, at: f64| -> f64 {
                    here.iter().filter(|&&x| x != at).map(|x| ((t - x) / (at - x)).abs()).product()
                };
                let sizes = |t: f64| here.iter().map(|&at| size(t, at)).sum::<f64>();
                let all = (0..=400).map(|k| piece[0] + (piece[1] - piece[0]) * f64::from(k) / 400.0);
                let most = all.map(sizes).fold(0.0, f64::max);
                assert!(most < 3.1, "{most} times as much for degree {degree} in {piece:?}");
            }
        }
    }
}

/// A bulge in a narrow tip, between all the places of the box around the face and with nothing to see on the border. (The free
/// surface at a corner was 0.04 mm off there, and nothing said so.)
#[test]
fn a_bulge_in_a_narrow_tip_is_seen() {
    let corners = [(0.0, 0.0), (9.0, 5.9), (10.0, 7.2)].map(|(x, y)| Pnt::new(x, y, 0.0));
    let outline = MakePolygon::from_points(&corners, true).unwrap();
    let plane: HSurface = Arc::new(Surface::Plane(Plane::new(Ax3::new(corners[0], Dir::DZ, Dir::DX).unwrap())));
    let face = MakeFace::surface_wire(&plane, outline.wire().unwrap(), true).unwrap();
    let face = face.face_result().unwrap();
    let (low, high) = (5.9 / 9.0, 0.72);
    let bulge = |p: &XYZ| {
        let (a, b) = (p.y() - low * p.x(), high * p.x() - p.y());
        Some(if p.x() < 1.2 { 0.16 * a * b / (a + b).powi(2) } else { 0.0 })
    };
    let (told, at) = farthest(face, true, bulge).unwrap();
    assert!((told - 0.04).abs() < 1.0e-4 && at.x() < 1.2, "{told} at {at:?}");
}
