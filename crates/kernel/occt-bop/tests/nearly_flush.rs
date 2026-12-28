// Written for datum since 2026-12-26, not a part of Open CASCADE Technology: see NOTICE.
//! A banked rail and a dovetail tail, whose upper faces cross at 0.1 to 0.3 degrees (issue #227). The rail is 6 x 80 x 10 mm,
//! beside x = 0 and rolled about the y axis by 12 or 25 degrees times a sine; both are as datum's sweep and its dovetail
//! make them. What lies in the rail and in the tail is known by formula.
use std::f64::consts::PI;
use std::sync::Arc;

use occt_bop::{BooleanOperation, Operation};
use occt_bopds::bopalgo::PaveFiller;
use occt_brepbuilder::{MakeEdge, MakeFace, MakeWire};
use occt_classify::brep_class3d::SolidClassifier;
use occt_geom::{BezierCurve, Curve, HCurve, HSurface, Plane, Surface};
use occt_gp::{Ax2, Ax3, Dir, Pnt, Vec3};
use occt_prim::api::MakeBox;
use occt_prim::prism::MakePrism;
use occt_topo::top_abs::State;
use occt_topo::brep::tool;
use occt_topo::{Builder, Edge, Explorer, Face, Shape, ShapeEnum, Vertex};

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
    boolean_that(true, a, b, op)
}

/// `keeps`: the bodies stay as they are. Else they get the tolerances that the kernel needs.
fn boolean_that(keeps: bool, a: &Shape, b: &Shape, op: Operation) -> Result<Shape, String> {
    let mut o = BooleanOperation::new();
    o.set_operation(op);
    o.set_arguments(vec![a.clone()]);
    o.set_tools(vec![b.clone()]);
    o.set_run_parallel(false);
    o.set_non_destructive(keeps);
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

/// A prism 3 high whose upper face leans by `lean` about the x axis: four corners and, between the first two, an arch that
/// bows 2 away and comes back. The first corner lies `beside` before the axis, the second one on it. That corner and the side
/// that begins there are only as exact as `tol`.
fn leaning(lean: f64, beside: f64, tol: f64) -> Shape {
    let at = |x: f64, y: f64| Pnt::new(x, y * lean.cos(), y * lean.sin());
    let corners = [at(0.0, -beside), at(10.0, 0.0), at(13.0, 10.0), at(-3.0, 10.0)];
    let mut wire = MakeWire::new();
    let arch: HCurve = Arc::new(Curve::Bezier(BezierCurve::new(vec![corners[0], at(5.0, -4.0), corners[1]]).unwrap()));
    wire.add_edge(MakeEdge::curve(&arch).unwrap().edge().unwrap()).unwrap();
    for k in 1..4 {
        wire.add_edge(MakeEdge::from_points(&corners[k], &corners[(k + 1) % 4]).unwrap().edge().unwrap()).unwrap();
    }
    let normal = Dir::new(0.0, -lean.sin(), lean.cos()).unwrap();
    let plane: HSurface = Arc::new(Surface::Plane(Plane::new(Ax3::new(corners[1], normal, Dir::DX).unwrap())));
    let face = MakeFace::surface_wire(&plane, wire.wire().unwrap(), true).unwrap().face_result().unwrap().as_shape().clone();
    let prism = MakePrism::new(&face, &Vec3::new(0.0, 0.0, -3.0), false, true).unwrap().shape;
    let near = |s: &Shape, p: &Pnt| Explorer::find(s, ShapeEnum::Vertex).any(|v| tool::pnt(&Vertex::from_shape_unchecked(v)).distance(p) < 1e-9);
    for e in Explorer::find(&prism, ShapeEnum::Edge).filter(|e| near(e, &corners[0]) && near(e, &corners[3])) {
        Builder.update_edge_tol(&Edge::from_shape_unchecked(e), tol).unwrap();
    }
    for v in Explorer::find(&prism, ShapeEnum::Vertex).filter(|v| near(v, &corners[0]) || near(v, &corners[3])) {
        Builder.update_vertex_tol(&Vertex::from_shape_unchecked(v), tol).unwrap();
    }
    prism
}

/// The upper face of a block, and that of a prism in it that leans by 0.03 or 0.06 degrees. The section line begins on a side
/// of the prism, up to 0.2 beside a corner that lies on the block within its tolerance. The arch that joins this corner to the
/// other end of the line runs far from it: only the crossing with the side gives the line its beginning.
#[test]
fn an_arch_that_leaves_the_line_does_not_stand_for_it() {
    let block = MakeBox::from_corners(&Pnt::new(-9.0, -9.0, -9.0), &Pnt::new(19.0, 19.0, 0.0)).solid().unwrap().into_shape();
    // (Leaning more, the line begins so near to the corner that the kernel takes the corner for its beginning. That is right
    // within the tolerance, but such a body is not closed well enough to measure its volume.)
    for lean in [5e-4_f64, -5e-4, 1e-3, -1e-3] {
        let beside = 1e-4 / lean.abs();
        // (As exact as they have to be to lie on the block.)
        let prism = leaning(lean, beside, 1.1 * beside * lean.abs());
        // The prism is 130 wide on the far side of the axis and 40/3 on that of the arch, with moments of 700 and 32/3.
        let above = lean.abs().tan() * if lean > 0.0 { 700.0 } else { 32.0 / 3.0 } * lean.cos().powi(2);
        let all = 3.0 * lean.cos() * (130.0 + 40.0 / 3.0 + beside * 29.0 / 6.0);
        for (op, wanted) in [(Operation::Common, all - above), (Operation::Cut, 28.0 * 28.0 * 9.0 - all + above)] {
            let made = boolean(&block, &prism, op).unwrap_or_else(|e| panic!("{op:?} {lean}: {e}"));
            let off = volume(&made) - wanted;
            assert!(off.abs() < 1e-3, "{op:?} {lean}: {off} off");
        }
    }
}

/// The volume between z = 0 and the flat upper faces near it, below z = 0 negative. A body whose edges have large tolerances
/// is not closed well enough to measure a film by its volume.
fn over_zero(s: &Shape) -> f64 {
    let faces = Explorer::find(s, ShapeEnum::Face).map(|f| {
        let (surface, _) = tool::surface(&Face::from_shape_unchecked(f.clone()));
        let up = match surface.as_deref() {
            Some(Surface::Plane(p)) => p.position().direction().z().abs(),
            _ => 0.0,
        };
        let g = occt_gprop::surface_properties(&f, false).unwrap();
        let z = g.centre_of_mass().z();
        if up > 0.9 && z > -1.0 { g.mass() * up * z } else { 0.0 }
    });
    faces.sum()
}

/// What the leaning prism has over the block is a film: over the arch, where it leans down, not thicker than 0.001 or 0.002.
/// Its upper face and the piece of the block's face under it have one line of bounds, because the arch and the section line
/// under it were made one edge within the tolerance of the corner. The fuse was the block alone, without a word. It is
/// right, or it is refused.
#[test]
fn a_flat_film_is_not_lost() {
    flat_films(true);
}

/// The kernel may write its tolerances into the bodies: then these are not what they were when it looks for grown edges.
#[test]
fn a_flat_film_is_not_lost_where_the_bodies_may_be_changed() {
    flat_films(false);
}

fn flat_films(keeps: bool) {
    let block = || MakeBox::from_corners(&Pnt::new(-9.0, -9.0, -9.0), &Pnt::new(19.0, 19.0, 0.0)).solid().unwrap().into_shape();
    for lean in [5e-4_f64, -5e-4, 1e-3, -1e-3] {
        for tol in [1.1e-6, 1e-5, 5e-5, 1.1e-4, 3e-4, 1e-3] {
            let beside = tol / 1.1 / lean.abs();
            let prism = leaning(lean, beside, tol);
            let is_in = |s: &Shape, p: &Pnt| {
                Explorer::find(s, ShapeEnum::Solid).any(|s| {
                    let mut solid = SolidClassifier::new(&s).unwrap();
                    solid.perform(p, 1e-9).unwrap();
                    solid.state() == State::In
                })
            };
            let made = [Operation::Common, Operation::Cut, Operation::Fuse]
                .map(|op| boolean_that(keeps, &block(), &leaning(lean, beside, tol), op));
            // Points over the arch and on the other side of the axis, half way between the two upper faces, and in the prism.
            let mut asked = 0;
            for (x, y) in [3.0, 4.0, 5.0, 6.0, 7.0].into_iter().flat_map(|x| [-1.5, -1.2, 1.0, 5.0, 9.0].map(|y| (x, y))) {
                let top = lean * y;
                if top.abs() < 1.1 * tol {
                    continue;
                }
                asked += 1;
                let film = [false, top < 0.0, true];
                for (z, wanted) in [(top / 2.0, film), (-1.5, [true, false, true]), (-4.0, [false, true, true])] {
                    for (k, s) in made.iter().enumerate() {
                        let Ok(s) = s else { continue };
                        assert_eq!(is_in(s, &Pnt::new(x, y, z)), wanted[k], "result {k}, leaning {lean}, tolerance {tol}, at {x} {y} {z}");
                    }
                }
            }
            assert!(asked >= 10);
            // By the volume over z = 0, and by the sum rule.
            if let [Ok(common), _, Ok(fuse)] = &made {
                let above = lean.abs().tan() * if lean > 0.0 { 700.0 } else { 32.0 / 3.0 } * lean.cos().powi(2);
                let film = over_zero(fuse);
                // (Bodies that were changed end within the larger tolerances.)
                let allowed = 1e-4 + if keeps { 6.0 } else { 8.0 } * tol;
                assert!((film - above).abs() < allowed, "leaning {lean}, tolerance {tol}: a film of {film} for {above}");
                let off = over_zero(common) + film - over_zero(&prism);
                assert!(off.abs() < 1e-4 + tol, "leaning {lean}, tolerance {tol}: common and fuse are {off} off");
            }
            // (Leaning by 0.0005 over the arch, the film is hardly thicker than the largest tolerance.)
            assert!(tol > 9e-4 || made.iter().all(Result::is_ok), "leaning {lean}, tolerance {tol}: {:?}", made[2]);
        }
    }
}

/// A bar 12 long, `w` wide and 3 high in the top of a block. Its upper face is bowed across by `bow`, leans along by `slope` and
/// begins at `lift`; its edges and corners are as exact as `tol`, and nowhere farther from the block's face than twice that. The
/// upper face was taken for the block's, but the bar kept the film that its end sticks out by: the piece of the bar and that of
/// the block were not one. The common was empty and the cut took nothing away, without a word (issue #295). They may be refused.
#[test]
fn a_bar_in_the_top_of_a_block_is_not_lost() {
    let block = MakeBox::from_corners(&Pnt::new(-9.0, -9.0, -9.0), &Pnt::new(19.0, 19.0, 0.0)).solid().unwrap().into_shape();
    let all = 28.0 * 28.0 * 9.0;
    let mut made = 0;
    for [w, slope, bow, lift, tol] in [
        [6.9583, -5.5759e-05, -9.8532e-05, 5.1727e-04, 3.562e-04],
        [4.7025, 6.3141e-05, -1.2593e-04, -1.3450e-04, 3.206e-04],
        [4.5121, 0.0, -8.7097e-04, 4.2134e-04, 3.647e-04],
        [8.4077, -1.1398e-05, 1.3405e-05, -1.7336e-07, 2.506e-07],
        [5.0, 1e-3, 0.0, -5e-3, 1e-4],
    ] {
        let p = |y: f64, z: f64| Pnt::new(0.0, y, z);
        let top: HCurve = Arc::new(Curve::Bezier(BezierCurve::new(vec![p(0.0, lift), p(w / 2.0, lift + 2.0 * bow), p(w, lift)]).unwrap()));
        let mut wire = MakeWire::new();
        wire.add_edge(MakeEdge::curve(&top).unwrap().edge().unwrap()).unwrap();
        for (a, b) in [(p(w, lift), p(w, -3.0)), (p(w, -3.0), p(0.0, -3.0)), (p(0.0, -3.0), p(0.0, lift))] {
            wire.add_edge(MakeEdge::from_points(&a, &b).unwrap().edge().unwrap()).unwrap();
        }
        let plane: HSurface = Arc::new(Surface::Plane(Plane::new(Ax3::new(p(0.0, 0.0), Dir::DX, Dir::DY).unwrap())));
        let face = MakeFace::surface_wire(&plane, wire.wire().unwrap(), true).unwrap().face_result().unwrap().as_shape().clone();
        let bar = MakePrism::new(&face, &Vec3::new(12.0, 0.0, 12.0 * slope), false, true).unwrap().shape;
        exact_to(&bar, tol);
        // (What sticks out is thinner than 0.01.)
        for (op, wanted) in [(Operation::Common, 36.0 * w), (Operation::Cut, all - 36.0 * w)] {
            if let Ok(s) = boolean(&block, &bar, op) {
                assert!((volume(&s) - wanted).abs() < 0.12 * w, "{op:?} of a bar {w} wide: {} for {wanted}", volume(&s));
                made += 1;
            }
        }
    }
    assert!(made >= 4, "{made} are made");
}

fn exact_to(s: &Shape, tol: f64) {
    for e in Explorer::find(s, ShapeEnum::Edge) {
        Builder.update_edge_tol(&Edge::from_shape_unchecked(e), tol).unwrap();
    }
    for v in Explorer::find(s, ShapeEnum::Vertex) {
        Builder.update_vertex_tol(&Vertex::from_shape_unchecked(v), tol).unwrap();
    }
}

/// A box of 6 x 60 x 10 as exact as 0.0001 that is rolled by up to 0.001 rad, and the tail: what they share, and each of the
/// others with it, make up the whole. (Rolled by 0.0003 to 0.0007 rad the fuse and the cut were 0.8 too large, issue #295.)
#[test]
fn a_box_with_wide_tolerances_beside_the_tail() {
    let tail = read(include_str!("nearly_flush/tail.brep"));
    for roll in [3e-4, 4e-4, 5e-4, 6e-4, 7e-4, 1e-3].into_iter().flat_map(|r| [r, -r]) {
        let axes = Ax2::new(Pnt::new(-6.0 * f64::cos(roll), -30.0, 6.0 * f64::sin(roll)), Dir::new(roll.sin(), 0.0, roll.cos()).unwrap(), Dir::new(roll.cos(), 0.0, -roll.sin()).unwrap());
        let rolled = MakeBox::from_axes(axes.unwrap(), 6.0, 60.0, 10.0).solid().unwrap().into_shape();
        exact_to(&rolled, 1e-4);
        for f in Explorer::find(&rolled, ShapeEnum::Face) {
            Builder.update_face_tol(&Face::from_shape_unchecked(f), 1e-4).unwrap();
        }
        let [common, fuse, cut] = [Operation::Common, Operation::Fuse, Operation::Cut].map(|op| volume(&boolean(&rolled, &tail, op).unwrap()));
        assert!((common + fuse - 3600.0 - volume(&tail)).abs() < 2e-3, "rolled by {roll}: common {common}, fuse {fuse}");
        assert!((common + cut - 3600.0).abs() < 2e-3, "rolled by {roll}: common {common}, cut {cut}");
    }
}

/// Whoever asks for OCCT's own result gets no vertex where the section line of the upper faces begins.
#[test]
fn the_beginning_of_the_line_is_not_looked_for_as_in_occt() {
    let bodies = vec![read(include_str!("nearly_flush/rail_25.brep")), read(include_str!("nearly_flush/tail.brep"))];
    let made = |mut filler: PaveFiller| -> Vec<Pnt> {
        filler.set_arguments(bodies.clone());
        filler.perform();
        let ds = filler.ds();
        let new = (ds.nb_source_shapes()..ds.nb_shapes()).map(|i| ds.shape(i as i32));
        let vertices = new.filter(|s| s.shape_type() == ShapeEnum::Vertex);
        vertices.map(|s| tool::pnt(&Vertex::from_shape_unchecked(s.clone()))).collect()
    };
    // (On the round edge of the tail, 0.13 beside its end.)
    let x = 0.0088;
    let beginning = Pnt::new(x, -half_width(x), 10.0);
    let begins = |filler: PaveFiller| made(filler).iter().any(|p| p.distance(&beginning) < 1e-3);
    assert!(begins(PaveFiller::new()));
    assert!(!begins(PaveFiller::as_occt()));
}
