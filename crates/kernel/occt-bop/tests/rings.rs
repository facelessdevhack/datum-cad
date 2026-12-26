// Written for datum since 2026-12-26, not a part of Open CASCADE Technology: see NOTICE.
//! Rings that cross each other or a disc and touch it in a point or along a circle. What the two share is summed up here
//! from slices, whose bounds are known.
use std::f64::consts::PI;
use std::sync::Arc;

use occt_bop::{BooleanOperation, Operation};
use occt_bopds::boptools::AlgoTools2D;
use occt_geom::curve::Curve;
use occt_geom::geom2d::GeomCurve2d;
use occt_geom::{Circle, GeomCurve, GeomSurface};
use occt_gp::{Ax2, Dir, Pnt, Trsf, Vec3};
use occt_prim::api::MakeOneAxis;
use occt_topo::{Explorer, Face, Location, Shape, ShapeEnum};

fn volume(s: &Shape) -> f64 {
    occt_gprop::volume_properties_eps(s, 1e-9, false, false).unwrap().0.mass()
}

fn at(s: Shape, x: f64, y: f64, z: f64) -> Shape {
    s.moved(&Location::new(&Trsf::translation(&Vec3::new(x, y, z))))
}

fn upright() -> Ax2 {
    Ax2::new(Pnt::new(0.0, 0.0, 0.0), Dir::DZ, Dir::DX).unwrap()
}

/// A ring of radius 10 with a round section, with its middle at `y` and `z`.
fn ring(section: f64, y: f64, z: f64) -> (Shape, impl Fn(f64, f64) -> Vec<[f64; 2]>) {
    let shape = at(MakeOneAxis::torus_axes(upright(), 10.0, section).solid().unwrap().into_shape(), 0.0, y, z);
    let slice = move |yy: f64, zz: f64| {
        let half = (section * section - (zz - z) * (zz - z)).max(0.0).sqrt();
        let x = |r: f64| (r * r - (yy - y) * (yy - y)).max(0.0).sqrt();
        let (inner, outer) = (x(10.0 - half), x(10.0 + half));
        if half == 0.0 { vec![] } else { vec![[-outer, -inner], [inner, outer]] }
    };
    (shape, slice)
}

/// A disc on the plane z = 0.
fn disc(radius: f64, height: f64) -> (Shape, impl Fn(f64, f64) -> Vec<[f64; 2]>) {
    let shape = MakeOneAxis::cylinder_axes(upright(), radius, height).solid().unwrap().into_shape();
    let slice = move |y: f64, z: f64| {
        let x = (radius * radius - y * y).max(0.0).sqrt();
        if z < 0.0 || z > height { vec![] } else { vec![[-x, x]] }
    };
    (shape, slice)
}

/// What two bodies share, from the lengths that their slices share.
fn shared(a: impl Fn(f64, f64) -> Vec<[f64; 2]>, b: impl Fn(f64, f64) -> Vec<[f64; 2]>, z: [f64; 2]) -> f64 {
    let (n, m) = (400, 4000);
    let (dz, dy) = ((z[1] - z[0]) / n as f64, 60.0 / m as f64);
    let mut sum = 0.0;
    for i in 0..n {
        for j in 0..m {
            let (z, y) = (z[0] + (i as f64 + 0.5) * dz, -30.0 + (j as f64 + 0.5) * dy);
            let b = b(y, z);
            for p in a(y, z) {
                sum += b.iter().map(|q| (p[1].min(q[1]) - p[0].max(q[0])).max(0.0)).sum::<f64>();
            }
        }
    }
    sum * dz * dy
}

fn has_right_volumes(what: &str, a: &Shape, b: &Shape, common: f64) {
    let made = [Operation::Common, Operation::Fuse, Operation::Cut].map(|op| {
        let mut o = BooleanOperation::new();
        o.set_operation(op);
        o.set_arguments(vec![a.clone()]);
        o.set_tools(vec![b.clone()]);
        o.set_non_destructive(true);
        o.build();
        assert!(!o.has_errors(), "{what}, {op:?}: {:?}", o.report());
        volume(o.shape())
    });
    let (va, vb) = (volume(a), volume(b));
    assert!((made[0] - common).abs() < 1e-3 * common, "{what}: they share {}, right is {common}", made[0]);
    assert!((made[1] - (va + vb - made[0])).abs() < 1e-4 * va, "{what}: joined {made:?} of {va} and {vb}");
    assert!((made[2] - (va - made[0])).abs() < 1e-4 * va, "{what}: cut {made:?} of {va}");
}

#[test]
fn a_ring_whose_outermost_circle_touches_another_ring() {
    for section in [1.0, 1.5, 2.0, 3.0] {
        // (At this height the thick ring reaches from 7 to 13, and the thin one from there to the other side.)
        let ((a, in_a), (b, in_b)) = (ring(5.0, 0.0, 4.0), ring(section, 3.0 + section, 0.0));
        let common = shared(in_a, in_b, [-section, section]);
        has_right_volumes(&format!("section {section}"), &a, &b, common);
    }
}

#[test]
fn a_ring_that_lies_on_the_bottom_of_the_disc_it_is_cut_from() {
    for (y, height) in [(0.0, 6.0), (1.0, 6.0), (5.0, 6.0), (-5.0, 4.5), (3.0, 3.0)] {
        let ((a, in_a), (b, in_b)) = (disc(15.0, height), ring(2.0, y, 2.0));
        has_right_volumes(&format!("ring at {y} in a disc of {height}"), &a, &b, shared(in_a, in_b, [0.0, 4.0]));
    }
}

/// A short arc of a circle that lies on a ring but does not run around it, on its inside and on its outside.
#[test]
fn a_short_arc_beside_the_axis_of_a_ring_is_drawn_where_it_lies() {
    let face = Explorer::find(&ring(5.0, 0.0, 4.0).0, ShapeEnum::Face).current().clone();
    let face = Face::try_from(face).unwrap();
    let surface = occt_topo::brep::tool::surface_transformed(&face).unwrap().unwrap();
    // (Where z is 0, the ring reaches from 7 to 13 from its axis. The first two circles touch it at 7, the last one at 13.)
    for (radius, y) in [(12.0, 5.0), (3.0, -10.0), (4.0, -17.0)] {
        let axes = Ax2::new(Pnt::new(0.0, y, 0.0), Dir::DZ, Dir::DX).unwrap();
        let circle = Arc::new(Curve::Circle(Circle::new(axes, radius).unwrap()));
        let middle = if radius == 4.0 { 0.5 * PI } else { 1.5 * PI };
        let drawn = AlgoTools2D::make_pcurve_on_face(&face, &circle, middle - 5e-5, middle + 5e-5, &mut 0.0, None)
            .unwrap();
        for t in [-5e-5, -2e-5, 0.0, 3e-5, 5e-5].map(|t| middle + t) {
            let (uv, p) = (drawn.value(t).unwrap(), circle.value(t).unwrap());
            let off = surface.value(uv.x(), uv.y()).unwrap().distance(&p);
            assert!(off < 1e-6, "a circle of {radius} at {y}: the line is {off:e} beside it");
        }
    }
}
