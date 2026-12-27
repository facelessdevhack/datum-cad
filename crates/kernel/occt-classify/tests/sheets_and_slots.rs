// Written for datum since 2026-12-27, not a part of Open CASCADE Technology: see NOTICE.
//! Points in bodies of boxes with a sheet in them, and with a slot narrower than the tolerances of its walls.
use std::sync::Arc;

use occt_classify::brep_class3d::SolidClassifier;
use occt_geom::{Curve, Line, Plane, Surface};
use occt_gp::{Ax1, Ax3, Dir, Pnt, Trsf, Vec3};
use occt_topo::top_abs::{Orientation, State};
use occt_topo::{Builder, Explorer, Face, Location, Shape, ShapeEnum, Vertex};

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

/// A sheet has a point on it by the distance between them, also where the line to a wall goes through it at a slant.
#[test]
fn a_sheet_has_the_points_within_the_tolerance() {
    // The sheet is turned by 60 degrees about an upright line through its middle.
    let middle = Pnt::new(10.0, 10.0, 10.0);
    let turn = Trsf::rotation(&Ax1::new(middle, Dir::DZ), std::f64::consts::FRAC_PI_3);
    let slanting = sheet(10.0, false, Orientation::Internal)[0].moved(&Location::new(&turn));
    let normal = [0.5, 0.75_f64.sqrt()];
    let mut faces = walls(LOW, HIGH, false, 1e-7);
    for _ in 0..faces.len() {
        faces.rotate_left(1);
        let mut c = SolidClassifier::new(&solid(&[faces.clone(), vec![slanting.clone()]])).unwrap();
        for (beside, wanted) in [(0.8, State::On), (-0.8, State::On), (1.2, State::In), (-1.2, State::In)] {
            let [x, y] = normal.map(|n| 10.0 + beside * 1e-3 * n);
            c.perform(&Pnt::new(x, y, 11.1), 1e-3).unwrap();
            assert_eq!(c.state(), wanted, "{beside} tolerances beside the sheet");
        }
    }
    // Beyond the rim by 0.0001, where the nearest place of the plane is no longer in the sheet. The first line, along x, meets
    // the sheet 0.0008 away.
    let mut c = SolidClassifier::new(&solid(&[walls(LOW, HIGH, false, 1e-7), vec![slanting]])).unwrap();
    let [x, y] = [-normal[1], normal[0]].map(|along| 10.0 + 9.0001 * along);
    c.perform(&Pnt::new(x - 4e-4 * normal[0], y - 4e-4 * normal[1], 11.1), 1e-3).unwrap();
    assert_eq!(c.state(), State::On, "beyond the rim of the sheet");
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

struct Rng(u64);
impl Rng {
    fn within(&mut self, a: f64, b: f64) -> f64 {
        self.0 = self.0.wrapping_add(0x9E3779B97F4A7C15);
        let z = (self.0 ^ (self.0 >> 30)).wrapping_mul(0xBF58476D1CE4E5B9);
        let z = (z ^ (z >> 27)).wrapping_mul(0x94D049BB133111EB);
        a + (b - a) * ((z ^ (z >> 31)) >> 11) as f64 / 9007199254740992.0
    }
    fn one_in(&mut self, n: f64) -> bool {
        self.within(0.0, n) < 1.0
    }
}

/// Turned boxes, half of them with a slot, and up to three sheets that lie in them, beside them or through a wall. Whether a
/// point is in the body is known by its coordinates, and no sheet changes it.
#[test]
fn points_in_turned_boxes_with_sheets() {
    let mut rng = Rng(227);
    let (mut inside, mut outside) = (0, 0);
    for body in 0..600 {
        let mut shells = vec![walls(LOW, HIGH, false, 1e-7)];
        let slot = rng.one_in(2.0).then(|| {
            let (width, tol) = if rng.one_in(2.0) { (1e-5, 1e-4) } else { (rng.within(0.5, 4.0), 1e-7) };
            let low = [rng.within(3.0, 12.0), rng.within(1.0, 5.0), rng.within(1.0, 5.0)];
            let high = [low[0] + width, rng.within(12.0, 19.0), rng.within(12.0, 19.0)];
            shells.push(walls(low, high, true, tol));
            (low, high)
        });
        let mut sheets = Vec::new();
        for _ in 0..body % 4 {
            let axis = rng.within(0.0, 3.0) as usize;
            let low = [(); 3].map(|()| rng.within(-6.0, 12.0));
            let mut high = low.map(|x| x + rng.within(2.0, 14.0));
            high[axis] = low[axis];
            sheets.push((axis, low[axis]));
            let orientation = if rng.one_in(4.0) { Orientation::External } else { Orientation::Internal };
            let sheet = wall(low, high, axis, true, rng.one_in(2.0), 1e-7).oriented(orientation).into_shape();
            // (In the shell of the walls, or in a shell of its own before or behind it.)
            if rng.one_in(3.0) {
                shells[0].push(sheet);
            } else if rng.one_in(2.0) {
                shells.push(vec![sheet]);
            } else {
                shells.insert(0, vec![sheet]);
            }
        }
        let axis = Dir::new(rng.within(0.1, 1.0), rng.within(-1.0, 1.0), rng.within(-1.0, 1.0)).unwrap();
        let turn = Trsf::rotation(&Ax1::new(Pnt::new(0.0, 0.0, 0.0), axis), rng.within(0.0, 6.0));
        let mut c = SolidClassifier::new(&solid(&shells).moved(&Location::new(&turn))).unwrap();
        for _ in 0..12 {
            let p = [(); 3].map(|()| rng.within(-4.0, 24.0));
            let near = |x: f64, y: f64| (x - y).abs() < 1e-3;
            let at_box = |(low, high): &([f64; 3], [f64; 3])| (0..3).any(|i| near(p[i], low[i]) || near(p[i], high[i]));
            if at_box(&(LOW, HIGH)) || slot.iter().any(at_box) || sheets.iter().any(|&(axis, at)| near(p[axis], at)) {
                continue;
            }
            let is_in = |(low, high): &([f64; 3], [f64; 3])| (0..3).all(|i| p[i] > low[i] && p[i] < high[i]);
            let wanted = if is_in(&(LOW, HIGH)) && !slot.iter().any(is_in) { State::In } else { State::Out };
            c.perform(&Pnt::new(p[0], p[1], p[2]).transformed(&turn), 1e-7).unwrap();
            assert_eq!(c.state(), wanted, "body {body}, point {p:?}");
            *if wanted == State::In { &mut inside } else { &mut outside } += 1;
        }
        c.perform_infinite_point().unwrap();
        assert_eq!(c.state(), State::Out, "body {body}, the point at infinity");
    }
    assert!(inside > 2000 && outside > 2000, "{inside} points inside, {outside} outside");
}
