// Written for datum since 2026-12-27, not a part of Open CASCADE Technology: see NOTICE.
//! Bodies that hold the same ball, built twice, where a circle goes through a pole of the ball. The circle has to have a curve on
//! the other ball, too, and at the pole that curve needs the angle with which the circle comes there.
use std::f64::consts::PI;

use occt_bop::{BooleanOperation, Operation};
use occt_gp::{Ax2, Dir, Pnt};
use occt_prim::api::MakeOneAxis;
use occt_topo::Shape;

fn boolean(op: Operation, a: &Shape, b: &Shape) -> Result<Shape, String> {
    let mut o = BooleanOperation::new();
    o.set_operation(op);
    o.set_arguments(vec![a.clone()]);
    o.set_tools(vec![b.clone()]);
    o.set_non_destructive(true);
    o.build();
    if o.has_errors() { Err(format!("{:?}", o.report())) } else { Ok(o.shape().clone()) }
}

fn volume(s: &Shape) -> f64 {
    occt_gprop::volume_properties_eps(s, 1e-9, false, false).unwrap().0.mass()
}

fn ball(x: f64, y: f64, z: f64, r: f64) -> Shape {
    MakeOneAxis::sphere_center(Pnt::new(x, y, z), r).solid().unwrap().into_shape()
}

fn pin(x: f64, y: f64, z: f64, r: f64, h: f64) -> Shape {
    MakeOneAxis::cylinder_axes(Ax2::from_pnt_dir(Pnt::new(x, y, z), Dir::DZ), r, h).solid().unwrap().into_shape()
}

/// What two balls share, `d` apart.
fn lens(r: f64, s: f64, d: f64) -> f64 {
    PI * (r + s - d).powi(2) * (d * d + 2.0 * d * (r + s) - 3.0 * (r - s).powi(2)) / (12.0 * d)
}

/// Issue #332: a pin on a ball, and the same with one more ball.
#[test]
fn a_body_and_the_same_with_more() {
    let body = || boolean(Operation::Fuse, &pin(4.0, 4.0, 4.0, 4.0, 12.0), &ball(-2.0, -1.0, 0.0, 8.0)).unwrap();
    let more = boolean(Operation::Fuse, &body(), &ball(1.0, -1.0, -4.0, 5.0)).unwrap();
    // The two balls are 5 apart, and the pin does not reach the small one.
    let all = volume(&body()) + 4.0 / 3.0 * PI * 125.0 - lens(8.0, 5.0, 5.0);
    assert!((volume(&more) - all).abs() < 2e-3, "{} for {all}", volume(&more));
    for (op, wanted) in [(Operation::Fuse, all), (Operation::Common, volume(&body()))] {
        let made = boolean(op, &body(), &more).unwrap_or_else(|e| panic!("{op:?}: {e}"));
        assert!((volume(&made) - wanted).abs() < 2e-3, "{op:?}: {} for {wanted}", volume(&made));
    }
}

/// A ball with one more ball, whose circle goes through the pole of the first from any side: along the seam, across it and askew.
#[test]
fn balls_with_a_circle_through_the_pole() {
    let mut wrong = Vec::new();
    for ([x, y, z], [a, b, c]) in [
        ([-2.0, -1.0, 0.0], [3.0, 0.0, 4.0]),
        ([-2.0, -1.0, 0.0], [0.0, 3.0, 4.0]),
        ([1.0, -4.0, -4.0], [0.0, -4.0, 2.0]),
        ([3.0, 2.0, 1.0], [2.0, 1.0, 2.0]),
        ([3.0, 2.0, 1.0], [-1.0, 2.0, 2.0]),
        ([0.0, 0.0, 0.0], [-3.0, -1.0, 5.0]),
    ] {
        for (r, up) in [(8.0, 1.0), (5.0, -1.0), (6.0, 1.0)] {
            let s = f64::sqrt(a * a + b * b + c * c);
            let d = f64::sqrt(a * a + b * b + (r - c) * (r - c));
            let one = || ball(x, y, z, r);
            let other = ball(x + a, y + b, z + up * (r - c), s);
            let (whole, shared) = (4.0 / 3.0 * PI * r * r * r, lens(r, s, d));
            let all = whole + 4.0 / 3.0 * PI * s * s * s - shared;
            let [both, less, common] = [Operation::Fuse, Operation::Cut, Operation::Common].map(|op| boolean(op, &one(), &other).unwrap());
            for (what, op, first, second, wanted) in [
                ("both and the ball", Operation::Fuse, &both, &one(), all),
                ("the ball in both", Operation::Common, &one(), &both, whole),
                ("both without the ball", Operation::Cut, &both, &one(), all - whole),
                ("the rest and the lens", Operation::Fuse, &less, &common, whole),
                ("the ball without the rest", Operation::Cut, &one(), &less, shared),
                ("the ball without the lens", Operation::Cut, &one(), &common, whole - shared),
            ] {
                let made = boolean(op, first, second).map(|s| volume(&s));
                if !matches!(made, Ok(v) if (v - wanted).abs() < 5e-3) {
                    wrong.push(format!("{what}, {r} at {x} {y} {z} and {s} beside it by {a} {b}: {made:?} for {wanted}"));
                }
            }
        }
    }
    assert!(wrong.is_empty(), "{}: {wrong:#?}", wrong.len());
}

/// Two balls more, whose circles come to the pole on one way, along the seam. And a face wider than a turn by its last digits,
/// where a curve on the ball was put a turn off: the cut took nothing away, without an error.
#[test]
fn circles_that_come_to_the_pole_along_the_seam() {
    let one = || ball(-1.0, 4.0, 3.0, 8.0);
    let (a, b) = (ball(-1.0, 7.0, 7.0, 5.0), ball(-1.0, 0.0, 9.0, f64::sqrt(20.0)));
    let [with_a, with_b] = [a, b].map(|s| boolean(Operation::Fuse, &one(), &s).unwrap());
    let common = volume(&boolean(Operation::Common, &with_a, &with_b).unwrap());
    // By lines through the formulas.
    assert!((common - 2144.662).abs() < 0.03, "{common}");

    let one = || ball(-1.0, -2.0, 2.0, 5.0);
    let with_pin = boolean(Operation::Fuse, &one(), &pin(-1.0, 2.0, -3.0, 4.0, 5.0)).unwrap();
    let less = boolean(Operation::Cut, &one(), &ball(2.0, -2.0, 3.0, 5.0)).unwrap();
    let cut = volume(&boolean(Operation::Cut, &with_pin, &less).unwrap());
    assert!((cut - 435.755).abs() < 0.01, "{cut}");
}

/// A hole whose wall goes through both poles of a ball, but for the last of nine digits, and the ball put together again.
#[test]
fn a_hole_through_the_poles() {
    let mut wrong = Vec::new();
    for turn in 0..12 {
        let (s, c) = (30.0 * f64::from(turn) + 7.0).to_radians().sin_cos();
        for (r, w) in [(8.0, 4.0), (5.0, 3.0), (3.0, 7.0)] {
            let round = |v: f64| (v * 1e9).round() / 1e9;
            let one = || ball(4.0, 4.0, 4.0, r);
            let through = pin(round(4.0 + c * w), round(4.0 + s * w), -8.0, w, 24.0);
            // In each plane across the axis two circles, `w` apart.
            let lens = |a: f64| a * a * (0.5 * a / w).acos() + w * w * (1.0 - 0.5 * a * a / (w * w)).acos() - 0.5 * a * (4.0 * w * w - a * a).sqrt();
            let at = |i: i32| (f64::from(i) + 0.5) * PI / 4000.0;
            let shared = (0..2000).map(|i| lens(r * at(i).cos()) * r * at(i).cos()).sum::<f64>() * PI / 2000.0;
            let whole = 4.0 / 3.0 * PI * r * r * r;
            let (less, common) = (boolean(Operation::Cut, &one(), &through), boolean(Operation::Common, &one(), &through));
            let again = less.as_ref().map_err(String::clone).and_then(|a| boolean(Operation::Fuse, a, common.as_ref().map_err(String::clone)?));
            for (what, made, wanted) in [("cut", less, whole - shared), ("common", common, shared), ("again", again, whole)] {
                let made = made.map(|s| volume(&s));
                if !matches!(made, Ok(v) if (v - wanted).abs() < 5e-3) {
                    wrong.push(format!("{what} of {r} and {w}, turn {turn}: {made:?} for {wanted}"));
                }
            }
        }
    }
    assert!(wrong.is_empty(), "{}: {wrong:#?}", wrong.len());
}
