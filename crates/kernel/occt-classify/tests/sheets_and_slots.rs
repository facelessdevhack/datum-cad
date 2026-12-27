// Written for datum since 2026-12-27, not a part of Open CASCADE Technology: see NOTICE.
//! Points in bodies of boxes with a sheet in them, and with a slot narrower than the tolerances of its walls.
use std::sync::Arc;

use occt_classify::brep_class3d::SolidClassifier;
use occt_geom::{Curve, Line, Plane, Surface};
use occt_gp::{Ax3, Dir, Pnt, Vec3};
use occt_topo::top_abs::{Orientation, State};
use occt_topo::{Builder, Explorer, Face, Shape, ShapeEnum, Vertex};

/// The rectangle of a box at its end `end` of the axis: its normal points out of the box, or into it (`turned`).
fn wall(low: [f64; 3], high: [f64; 3], axis: usize, end: bool, turned: bool, tol: f64) -> Face {
    let b = Builder;
    let (i, j) = ((axis + 1) % 3, (axis + 2) % 3);
    let corner = |at_i: bool, at_j: bool| {
        let mut p = [0.0; 3];
        p[axis] = if end { high[axis] } else { low[axis] };
        p[i] = if at_i { high[i] } else { low[i] };
        p[j] = if at_j { high[j] } else { low[j] };
        Pnt::new(p[0], p[1], p[2])
    };
    let mut corners = [corner(false, false), corner(true, false), corner(true, true), corner(false, true)];
    if end == turned {
        corners.reverse();
    }
    let dir = |a: &Pnt, b: &Pnt| Dir::from_vec(Vec3::from_points(a, b)).unwrap();
    let along = dir(&corners[0], &corners[1]);
    let normal = along.crossed(&dir(&corners[1], &corners[2])).unwrap();
    let plane = Plane::new(Ax3::new(corners[0], normal, along).unwrap());
    let face = b.make_face(Some(Arc::new(Surface::Plane(plane))), tol);
    let wire = b.make_wire();
    let vertices = corners.map(|p| b.make_vertex(&p, tol));
    for k in 0..4 {
        let (p, q) = (corners[k], corners[(k + 1) % 4]);
        let e = b.make_edge(Some(Arc::new(Curve::Line(Line::from_pnt_dir(p, dir(&p, &q))))), tol);
        b.range(&e, 0.0, p.distance(&q), false).unwrap();
        b.add(&e, &vertices[k].oriented(Orientation::Forward)).unwrap();
        b.add(&e, &vertices[(k + 1) % 4].oriented(Orientation::Reversed)).unwrap();
        b.add(&wire, &e).unwrap();
    }
    b.add(&face, &wire).unwrap();
    face
}

/// The walls of a box, the one at the far end of x first: at that one the classifier aims its first line.
fn walls(low: [f64; 3], high: [f64; 3], turned: bool, tol: f64) -> Vec<Shape> {
    [(0, true), (0, false), (1, true), (1, false), (2, true), (2, false)]
        .map(|(axis, end)| wall(low, high, axis, end, turned, tol).into_shape())
        .to_vec()
}

fn sheet(x: f64, turned: bool, orientation: Orientation) -> Vec<Shape> {
    let f = wall([x, 1.0, 1.0], [x, 19.0, 19.0], 0, true, turned, 1e-7);
    vec![f.oriented(orientation).into_shape()]
}

fn solid(shells: &[Vec<Shape>]) -> Shape {
    let b = Builder;
    let solid = b.make_solid();
    for faces in shells {
        let shell = b.make_shell();
        for f in faces {
            b.add(&shell, f).unwrap();
        }
        b.add(&solid, &shell).unwrap();
    }
    solid.into_shape()
}

/// The state at each x, on lines that go through all walls of the body.
fn check(what: &str, body: &Shape, wanted: &[(f64, State)]) {
    let mut c = SolidClassifier::new(body).unwrap();
    for &(x, state) in wanted {
        c.perform(&Pnt::new(x, 9.3, 11.1), 1e-7).unwrap();
        assert_eq!(c.state(), state, "{what}: x = {x}");
        // (None where a point lies in an edge or in the first face.)
        if let Some(f) = c.face().filter(|_| state != State::On) {
            let is_sheet = matches!(f.orientation(), Orientation::Internal | Orientation::External);
            assert!(!is_sheet, "{what}: x = {x}, a sheet decided");
        }
    }
    c.perform_infinite_point().unwrap();
    assert_eq!(c.state(), State::Out, "{what}: the point at infinity");
}

const LOW: [f64; 3] = [0.0; 3];
const HIGH: [f64; 3] = [20.0; 3];

#[test]
fn a_sheet_does_not_say_where_a_point_is() {
    use State::{In, On, Out};
    for turned in [true, false] {
        for orientation in [Orientation::Internal, Orientation::External] {
            let body = solid(&[walls(LOW, HIGH, false, 1e-7), sheet(10.0, turned, orientation)]);
            check("sheet inside", &body, &[(-3.0, Out), (2.0, In), (9.9, In), (10.0, On), (10.1, In), (15.0, In), (23.0, Out)]);
            // (The first line is aimed at the first face: that is the sheet here.)
            let body = solid(&[sheet(10.0, turned, orientation), walls(LOW, HIGH, false, 1e-7)]);
            check("sheet first", &body, &[(-3.0, Out), (2.0, In), (9.9, In), (10.0, On), (10.1, In), (15.0, In), (23.0, Out)]);
            let body = solid(&[walls(LOW, HIGH, false, 1e-7), sheet(30.0, turned, orientation)]);
            check("sheet beside", &body, &[(-3.0, Out), (2.0, In), (15.0, In), (23.0, Out), (30.0, On), (32.0, Out)]);
            // A body without a wall has no inside.
            check("sheet alone", &solid(&[sheet(10.0, turned, orientation)]), &[(2.0, Out), (10.0, On), (15.0, Out)]);
        }
    }
}

/// The line goes through the slot, whose sides are nearer to each other than their tolerances, and then through the sheet.
#[test]
fn a_sheet_behind_a_narrow_slot_does_not_say_where_a_point_is() {
    use State::{In, On, Out};
    for turned in [true, false] {
        for (gap, tol) in [(1e-5, 1e-4), (1.0, 1e-7)] {
            let slot = walls([5.0, 2.0, 2.0], [5.0 + gap, 18.0, 18.0], true, tol);
            let body = solid(&[walls(LOW, HIGH, false, 1e-7), slot, sheet(10.0, turned, Orientation::Internal)]);
            check("slot", &body, &[(-3.0, Out), (2.0, In), (7.0, In), (10.0, On), (15.0, In), (23.0, Out)]);
            if gap == 1.0 {
                check("slot", &body, &[(5.5, Out)]);
            }
        }
    }
}

/// Two walls in one place that both go out are no slot: two boxes lie in one another, and a third stands behind them.
#[test]
fn two_ways_out_in_one_place_are_no_slot() {
    use State::{In, Out};
    let far = |x: f64| [x, 20.0, 20.0];
    let body = solid(&[
        walls([15.0, 0.0, 0.0], HIGH, false, 1e-7),
        walls(LOW, far(10.0), false, 1e-4),
        walls([1.0, 0.0, 0.0], far(10.00001), false, 1e-4),
    ]);
    check("two boxes", &body, &[(5.0, In), (12.0, Out), (17.0, In), (23.0, Out)]);
}

/// The face that is told is the wall that decided, also where that is not the first one that a line met.
#[test]
fn the_face_belongs_to_the_state() {
    let plate = |turned| walls([5.0, 2.0, 2.0], [5.00001, 18.0, 18.0], turned, 1e-4);
    let decided = |body: &Shape, x: f64| {
        let mut c = SolidClassifier::new(body).unwrap();
        c.perform(&Pnt::new(x, 9.3, 11.1), 1e-7).unwrap();
        let corners = Explorer::find(c.face().expect("a face"), ShapeEnum::Vertex);
        let corner = Vertex::from_shape_unchecked(corners.current().clone());
        (c.state(), occt_topo::brep::tool::pnt(&corner).x())
    };
    // The slot lies on the way to the wall at 20.
    assert_eq!(decided(&solid(&[walls(LOW, HIGH, false, 1e-7), plate(true)]), 2.0), (State::In, 20.0));
    // Behind the plate is nothing: every line is in doubt, and the first one, on which OCCT decides, meets this side first.
    for (x, near) in [(-3.0, 5.0), (8.0, 5.00001)] {
        assert_eq!(decided(&solid(&[plate(false)]), x), (State::Out, near), "x = {x}");
    }
}
