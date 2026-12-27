// Written for datum since 2026-12-27, not a part of Open CASCADE Technology: see NOTICE.
//! Two cylinders that touch along a line, from outside and one in the other, with coordinates rounded as a person writes them: by
//! the last digits they cross by 1e-10 to 1e-7, or are apart. A third body crosses the line. All volumes are formulas.
use std::f64::consts::PI;

use occt_bop::{BooleanOperation, Operation};
use occt_gp::{Ax2, Dir, Pnt};
use occt_prim::api::{MakeBox, MakeOneAxis};
use occt_topo::{Explorer, Shape, ShapeEnum};

fn volume(op: Operation, bodies: &[Shape]) -> Result<f64, String> {
    let made = boolean(op, bodies)?;
    assert_eq!(Explorer::find(&made, ShapeEnum::Solid).count(), 1);
    Ok(occt_gprop::volume_properties_eps(&made, 1e-9, false, false).unwrap().0.mass())
}

fn boolean(op: Operation, bodies: &[Shape]) -> Result<Shape, String> {
    let mut o = BooleanOperation::new();
    o.set_operation(op);
    o.set_arguments(vec![bodies[0].clone()]);
    o.set_tools(bodies[1..].to_vec());
    o.set_non_destructive(true);
    o.build();
    if o.has_errors() { Err(format!("{:?}", o.report())) } else { Ok(o.shape().clone()) }
}

/// A place in the plane turned by `angle` (degrees) about `at`, to so many digits.
fn place(at: [f64; 2], angle: f64, [x, y]: [f64; 2], digits: i32) -> [f64; 2] {
    let (s, c) = (angle * PI / 180.0).sin_cos();
    let round = |v: f64| (v * 10f64.powi(digits)).round() / 10f64.powi(digits);
    [round(at[0] + c * x - s * y), round(at[1] + s * x + c * y)]
}

fn cylinder([x, y]: [f64; 2], z: f64, r: f64, h: f64) -> Shape {
    let axes = Ax2::from_pnt_dir(Pnt::new(x, y, z), Dir::DZ);
    MakeOneAxis::cylinder_axes(axes, r, h).solid().unwrap().into_shape()
}

/// A box with its middle at a place, turned about it.
fn block([x, y]: [f64; 2], angle: f64, z: f64, [a, b, h]: [f64; 3]) -> Shape {
    let (s, c) = (angle * PI / 180.0).sin_cos();
    let corner = Pnt::new(x - 0.5 * (c * a - s * b), y - 0.5 * (s * a + c * b), z);
    MakeBox::from_axes(Ax2::new(corner, Dir::DZ, Dir::new(c, s, 0.0).unwrap()).unwrap(), a, b, h).solid().unwrap().into_shape()
}

/// Issue #329: a pocket as long as it is wide with two round ends, so that the ends touch in its middle, and a slot through its
/// floor there.
#[test]
fn a_pocket_with_two_round_ends_and_a_slot_through_its_floor() {
    let mut wrong = Vec::new();
    for turn in 0..24 {
        let angle = 15.0 * f64::from(turn);
        for (at, w, digits) in [([20.0, -17.1], 8.0, 9), ([-3.5, 40.25], 5.0, 9), ([0.3, 0.7], 6.0, 8)] {
            let end = |x: f64| cylinder(place(at, angle, [x, 0.0], digits), -4.0, 0.5 * w, 5.0);
            let pocket = block(at, angle, -4.0, [w, w, 5.0]);
            let slot = block(at, angle, -10.0, [0.3 * w, 0.3 * w, 6.5]);
            let wanted = 5.0 * w * w + 5.0 * PI * w * w / 4.0 + 6.0 * (0.3 * w).powi(2);
            match volume(Operation::Fuse, &[pocket, end(-0.5 * w), end(0.5 * w), slot]) {
                Ok(v) if (v - wanted).abs() < 1e-3 => (),
                other => wrong.push(format!("{w} wide, turned by {angle}: {other:?} for {wanted}")),
            }
        }
    }
    assert!(wrong.is_empty(), "{}: {wrong:#?}", wrong.len());
}

/// A pin in a hole of a block that touches its wall from within, and a hole that reaches to the wall of a pin, with a plate across
/// the line. Written to six digits the narrow cylinder may stick out of the wide one by 0.00000025.
#[test]
fn a_cylinder_that_touches_another_from_within() {
    let mut wrong = Vec::new();
    for turn in 0..24 {
        let angle = 15.0 * f64::from(turn);
        for (r, s, out) in [(6.0, 3.5, 2.5e-7), (5.0, 4.5, 2.5e-7), (4.0, 3.0, 1e-9), (9.0, 2.0, 0.0)] {
            let at = [2.5, -7.0];
            let (wide, narrow) = (cylinder(at, 0.0, r, 9.0), cylinder(place(at, angle, [r - s + out, 0.0], 12), 0.0, s, 6.0));
            // A plate of 1 x 1 x 2 about the line; what of it lies in the wide cylinder ends in the arc of that one.
            let plate = block(place(at, angle, [r, 0.0], 12), angle, 2.0, [1.0, 1.0, 2.0]);
            let in_wide = 2.0 * (0.5 - r + 0.5 * (r * r - 0.25).sqrt() + r * r * (0.5 / r).asin());
            let around = block(at, 0.0, -1.0, [30.0, 30.0, 10.0]);
            let hollow = boolean(Operation::Cut, &[around, wide.clone()]).unwrap();
            for (what, op, bodies, wanted) in [
                ("pin in a hole", Operation::Fuse, vec![hollow, narrow.clone()], 9000.0 - PI * (9.0 * r * r - 6.0 * s * s)),
                ("cut", Operation::Cut, vec![wide.clone(), narrow.clone()], PI * (9.0 * r * r - 6.0 * s * s)),
                ("fuse", Operation::Fuse, vec![wide.clone(), narrow.clone(), plate.clone()], PI * 9.0 * r * r + 2.0 - in_wide),
            ] {
                match volume(op, &bodies) {
                    Ok(v) if (v - wanted).abs() < 1e-3 => (),
                    other => wrong.push(format!("{what} of {r} and {s} + {out}, turned by {angle}: {other:?} for {wanted}")),
                }
            }
        }
    }
    assert!(wrong.is_empty(), "{}: {wrong:#?}", wrong.len());
}

/// What a ball of radius `r` and a cylinder of radius `w` share whose wall goes through its middle: in each plane across the
/// axis two circles, `w` apart.
fn half_ball(r: f64, w: f64) -> f64 {
    let lens = |a: f64| a * a * (0.5 * a / w).acos() + w * w * (1.0 - 0.5 * a * a / (w * w)).acos() - 0.5 * a * (4.0 * w * w - a * a).sqrt();
    let n = 2000;
    let at = |i: i32| (f64::from(i) + 0.5) * 0.5 * PI / f64::from(n);
    2.0 * (0..n).map(|i| lens(r * at(i).cos()) * r * at(i).cos()).sum::<f64>() * 0.5 * PI / f64::from(n)
}

/// A ball with its middle on the line where two cylinders touch: both walls come to its poles on one way. Written to seven
/// digits the second wall misses the poles by up to 0.00000007 mm.
#[test]
fn a_ball_on_the_line_where_two_cylinders_touch() {
    let mut wrong = Vec::new();
    for angle in [30.0, 120.0, 210.0, 330.0] {
        for (r1, r2, r) in [(8.0, 2.0, 1.5), (4.0, 1.0, 2.0), (6.0, 1.5, 2.5), (5.0, 4.0, 4.5), (7.0, 3.0, 1.5), (3.0, 7.0, 2.5)] {
            let at = [5.5, -2.5];
            let one = cylinder(at, 0.0, r1, 12.0);
            let other = cylinder(place(at, angle, [r1 + r2, 0.0], 7), -1.0, r2, 14.0);
            let [x, y] = place(at, angle, [r1, 0.0], 9);
            let ball = MakeOneAxis::sphere_center(Pnt::new(x, y, 6.0), r).solid().unwrap().into_shape();
            let (in_one, in_other, whole) = (half_ball(r, r1), half_ball(r, r2), 4.0 / 3.0 * PI * r * r * r);
            let both = boolean(Operation::Fuse, &[one.clone(), ball.clone()]).unwrap();
            for (what, op, bodies, wanted) in [
                ("cut", Operation::Cut, vec![both.clone(), other.clone()], PI * 12.0 * r1 * r1 + whole - in_one - in_other),
                ("fuse", Operation::Fuse, vec![both, other.clone()], PI * (12.0 * r1 * r1 + 14.0 * r2 * r2) + whole - in_one - in_other),
            ] {
                match volume(op, &bodies) {
                    Ok(v) if (v - wanted).abs() < 3e-3 => (),
                    other => wrong.push(format!("{what} of {r1}, {r2} and {r}, turned by {angle}: {other:?} for {wanted}")),
                }
            }
        }
    }
    assert!(wrong.is_empty(), "{}: {wrong:#?}", wrong.len());
}

/// Two cylinders that lean against each other by 5e-9 rad: they cross by 5e-8 mm at the one end and by 5e-7 at the other. That is
/// no touch, whichever comes first.
#[test]
fn cylinders_that_lean_against_each_other() {
    let one = || cylinder([0.0, 0.0], 0.0, 4.0, 100.0);
    let down = Ax2::from_pnt_dir(Pnt::new(7.0 - 5e-8, 0.0, 100.0), Dir::new(-5e-9, 0.0, -1.0).unwrap());
    let other = || MakeOneAxis::cylinder_axes(down, 3.0, 100.0).solid().unwrap().into_shape();
    for bodies in [[one(), other()], [other(), one()]] {
        let v = volume(Operation::Fuse, &bodies).unwrap();
        assert!((v - 2500.0 * PI).abs() < 1e-3, "{v}");
    }
}
