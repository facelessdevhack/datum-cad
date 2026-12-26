// Written for datum since 2026-12-26, not a part of Open CASCADE Technology: see NOTICE.
//! A banked rail and a dovetail tail, whose upper faces cross at 0.1 to 0.3 degrees (issue #227). The rail is 6 x 80 x 10 mm,
//! beside x = 0 and rolled about the y axis by 12 or 25 degrees times a sine; both are as datum's sweep and its dovetail
//! make them. What lies in the rail and in the tail is known by formula.
use std::f64::consts::PI;

use occt_bop::{BooleanOperation, Operation};
use occt_classify::brep_class3d::SolidClassifier;
use occt_gp::Pnt;
use occt_topo::top_abs::State;
use occt_topo::{Explorer, Shape, ShapeEnum};

fn read(text: &str) -> Shape {
    occt_topo::brep_tools::read(text).unwrap().shape
}

fn volume(s: &Shape) -> f64 {
    occt_gprop::volume_properties_eps(s, 1e-9, false, false).unwrap().0.mass()
}

/// How far a point lies inside the sides of the rail.
fn in_rail(degrees: f64, p: &Pnt) -> [f64; 3] {
    let t = (p.y() + 30.0) / 1130.0;
    let roll = degrees * PI / 180.0 * (7.0 * 2.0 * PI * t * t * t * (10.0 - 15.0 * t + 6.0 * t * t)).sin();
    let (x, z) = (p.x() * roll.cos() - p.z() * roll.sin(), p.x() * roll.sin() + p.z() * roll.cos());
    [3.0 - (x + 3.0).abs(), 40.0 - (p.y() - 10.0).abs(), 5.0 - (z - 5.0).abs()]
}

/// Half the width of the tail at x: a neck, a fillet of 1 mm, and a flank.
#[allow(clippy::approx_constant)] // (6.28 is the half width of the neck, not a turn)
fn half_width(x: f64) -> f64 {
    let end = 1.0 + FLANK.sin();
    if x < 0.0 {
        6.28
    } else if x < end {
        6.28 - (1.0 - (x - 1.0).powi(2)).sqrt()
    } else {
        6.28 - FLANK.cos() + (x - end) * FLANK.tan()
    }
}
const FLANK: f64 = 14.0 * PI / 180.0;

/// How far a point above z = 3 lies inside the sides of the tail (below that it has slopes).
fn in_tail(p: &Pnt) -> [f64; 3] {
    [5.0 - (p.x() - 4.0).abs(), half_width(p.x()) - p.y().abs(), 5.0 - (p.z() - 5.0).abs()]
}

fn boolean(a: &Shape, b: &Shape, op: Operation) -> Result<Shape, String> {
    let mut o = BooleanOperation::new();
    o.set_operation(op);
    o.set_arguments(vec![a.clone()]);
    o.set_tools(vec![b.clone()]);
    o.set_run_parallel(false);
    o.set_non_destructive(true);
    o.build();
    if o.has_errors() { Err(format!("{:?}", o.report())) } else { Ok(o.shape().clone()) }
}

struct Rng(u64);
impl Rng {
    fn within(&mut self, a: f64, b: f64) -> f64 {
        self.0 = self.0.wrapping_add(0x9E3779B97F4A7C15);
        let z = (self.0 ^ (self.0 >> 30)).wrapping_mul(0xBF58476D1CE4E5B9);
        let z = (z ^ (z >> 27)).wrapping_mul(0x94D049BB133111EB);
        a + (b - a) * ((z ^ (z >> 31)) >> 11) as f64 / 9007199254740992.0
    }
}

/// The three booleans of a rail and the tail: by the sum of the volumes, and by points.
fn check(degrees: f64, a: &Shape) {
    let b = read(include_str!("nearly_flush/tail.brep"));
    let made = [Operation::Common, Operation::Fuse, Operation::Cut].map(|op| boolean(a, &b, op).unwrap());
    let [rail, tail, common, fuse, cut] = [a, &b, &made[0], &made[1], &made[2]].map(volume);
    assert!((common + fuse - rail - tail).abs() < 1e-3, "common {common} fuse {fuse}");
    assert!((common + cut - rail).abs() < 1e-3, "common {common} cut {cut}");

    let mut sides = made.map(|s| {
        assert!(occt_check::Analyzer::new(&s, true).unwrap().is_valid_shape().unwrap());
        let solids: Vec<Shape> = Explorer::find(&s, ShapeEnum::Solid).collect();
        assert_eq!(solids.len(), 1);
        SolidClassifier::new(&solids[0]).unwrap()
    });
    let (mut rng, mut asked, mut wrong) = (Rng(227), [0; 3], Vec::new());
    for n in 0..2000 {
        // (Half of the points lie about the long edge of the rail, near the upper faces.)
        let (x, z) = if n % 2 == 0 { ([-0.05, 0.1], [9.98, 10.01]) } else { ([-1.5, 0.5], [3.0, 10.5]) };
        let p = Pnt::new(rng.within(x[0], x[1]), rng.within(-7.0, 7.0), rng.within(z[0], z[1]));
        let (rail, tail) = (in_rail(degrees, &p), in_tail(&p));
        // (The rail is a spline through stations 10 mm apart, and only nearly the formula.)
        if rail.iter().chain(&tail).any(|d| d.abs() < 1e-3) {
            continue;
        }
        let (rail, tail) = (rail.iter().all(|d| *d > 0.0), tail.iter().all(|d| *d > 0.0));
        for (k, wanted) in [rail && tail, rail || tail, rail && !tail].into_iter().enumerate() {
            asked[k] += usize::from(wanted);
            sides[k].perform(&p, 1e-7).unwrap();
            if (sides[k].state() == State::In) != wanted {
                wrong.push(format!("result {k} at {:.4} {:.4} {:.4}, inside: {wanted}", p.x(), p.y(), p.z()));
            }
        }
    }
    assert!(asked.iter().all(|n| *n > 50), "{asked:?}");
    assert!(wrong.is_empty(), "{}: {:#?}", wrong.len(), &wrong[..wrong.len().min(8)]);
}

/// The section line of the upper faces begins on the edge of the tail 0.13 mm beside a vertex that lies on the rail within
/// the tolerance; and the piece of the rail in the tail comes nearer to one of its faces than the edge between them lies on it.
#[test]
fn a_line_that_ends_beside_a_vertex() {
    check(25.0, &read(include_str!("nearly_flush/rail_25.brep")));
}

/// The film that the cut leaves over the tail ends at the edge of the rail, which lies in the upper face of the tail within
/// the tolerance: there its two sides lie in the wrong order by up to 0.00003.
#[test]
fn a_film_whose_sides_change_places() {
    check(12.0, &read(include_str!("nearly_flush/rail_12.brep")));
}
