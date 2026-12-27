// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//
// SPDX-License-Identifier: LGPL-2.1-only WITH OCCT-exception-1.0

//! The distance of a point from the balls at the end of a round.

use std::sync::Arc;

use occt_brepbuilder::MakeEdge;
use occt_geom::{Line, Plane, Surface};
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
