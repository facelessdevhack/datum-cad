// Written for datum since 2026-12-29, not a part of Open CASCADE Technology: see NOTICE.
//! Bodies with spline walls whose end knots are not repeated, as some STEP files have them, or whose parameters run very
//! fast or slowly: they are cut as if their knots were ordinary ones.
use std::sync::Arc;

use occt_bop::{BooleanOperation, Operation};
use occt_brepbuilder::{MakeEdge, MakeFace, MakeWire};
use occt_brepbuilder2::modifier::api::Copy;
use occt_brepbuilder2::modifier::nurbs_convert::NurbsConvert;
use occt_check::Analyzer;
use occt_geom::geom2d::{BSplineCurve2d, Curve2d, GeomCurve2d};
use occt_geom::{BSplineCurve, BSplineSurface, Curve, GeomCurve, HSurface, Plane, Surface};
use occt_gp::{Ax2, Ax3, Dir, Pnt, Pnt2d, Vec3};
use occt_gprop::volume_properties_eps;
use occt_prim::api::MakeBox;
use occt_prim::prism::MakePrism;
use occt_topo::brep::tool;
use occt_topo::{Builder, Edge, Explorer, Face, Shape, ShapeEnum};

const HIGH: f64 = 10.0;

/// A cubic without a repeated knot: it goes from the fourth to the seventh.
fn open_curve() -> BSplineCurve {
    let poles = [[-3.0, 8.0], [2.0, 5.0], [6.0, 9.0], [11.0, 6.0], [15.0, 9.0], [18.0, 4.0]].map(|[x, y]| Pnt::new(x, y, 0.0));
    BSplineCurve::new(poles.to_vec(), vec![0.0, 1.0, 2.5, 3.0, 4.0, 5.5, 7.0, 7.5, 9.0, 10.0], vec![1; 10], 3, false).unwrap()
}

/// What stands on the plane z = 0 between y = 0 and [`open_curve`]. Its edges and all its spline faces have ordinary knots.
fn body() -> Shape {
    let mut side = open_curve();
    side.segment(side.first_parameter(), side.last_parameter(), 1e-9).unwrap();
    let (a, b) = (side.start_point(), side.end_point());
    let corners = [b, Pnt::new(b.x(), 0.0, 0.0), Pnt::new(a.x(), 0.0, 0.0), a];
    let mut outline = MakeWire::new();
    outline.add_edge(MakeEdge::curve(&Arc::new(Curve::BSpline(side))).unwrap().edge().unwrap()).unwrap();
    for ends in corners.windows(2) {
        outline.add_edge(MakeEdge::from_points(&ends[0], &ends[1]).unwrap().edge().unwrap()).unwrap();
    }
    let ground: HSurface = Arc::new(Surface::Plane(Plane::new(Ax3::from_pnt_dir(Pnt::new(0.0, 0.0, 0.0), Dir::DZ))));
    let face = MakeFace::surface_wire(&ground, outline.wire().unwrap(), true).unwrap().face_result().unwrap().as_shape().clone();
    let body = MakePrism::new(&face, &Vec3::new(0.0, 0.0, HIGH), false, true).unwrap().shape;
    NurbsConvert::new(&body).unwrap().shape().clone()
}

/// The same body, on whose faces no end knot is repeated in the directions `open`, and whose parameters run from 0 to `fast`
/// where they ran to 1.
fn with_other_knots(body: &Shape, open: [bool; 2], fast: [f64; 2]) -> Shape {
    let body = Copy::new(body, true).unwrap().shape().unwrap().clone();
    for f in Explorer::find(&body, ShapeEnum::Face) {
        let face = Face::from_shape_unchecked(f.clone());
        let (Some(old), place) = tool::surface(&face) else { panic!("no surface") };
        let Surface::BSpline(old) = &*old else { panic!("no spline") };
        let mut poles = old.poles().to_vec();
        let mut knots = [old.u_knots().to_vec(), old.v_knots().to_vec()];
        let mut mults = [old.u_multiplicities().to_vec(), old.v_multiplicities().to_vec()];
        let degrees = [old.u_degree(), old.v_degree()];
        for i in (0..2).filter(|&i| open[i]) {
            if degrees[i] == 1 {
                let (a, b) = (knots[i][0], knots[i][1]);
                (knots[i], mults[i]) = (vec![a - 1.5, a, b, b + 0.7], vec![1; 4]);
            } else {
                assert_eq!((i, degrees[1]), (0, 1), "the wall goes along u");
                let (low, high) = (poles[0], poles[1]);
                let c = open_curve();
                (knots[i], mults[i]) = (c.knots().to_vec(), c.multiplicities().to_vec());
                poles = c.poles().iter().flat_map(|p| [low, high].map(|q| Pnt::new(p.x(), p.y(), q.z()))).collect();
            }
        }
        for (all, by) in knots.iter_mut().zip(fast) {
            all.iter_mut().for_each(|t| *t *= by);
        }
        let new = BSplineSurface::new(&poles, old.nb_v_poles() as usize, &knots[0], &knots[1], &mults[0], &mults[1], degrees[0], degrees[1], false, false);
        // An edge knows its curve on a face by the surface.
        let edges = Explorer::find(&f, ShapeEnum::Edge).map(Edge::from_shape_unchecked);
        let edges: Vec<_> = edges.map(|e| (tool::curve_on_surface(&e, &face).0.unwrap(), tool::range(&e), e)).collect();
        Builder.update_face(&face, Some(Arc::new(Surface::BSpline(new.unwrap()))), &place, 1e-7).unwrap();
        for (on_face, (from, to), e) in edges {
            let to_new = |p: &Pnt2d| Pnt2d::new(p.x() * fast[0], p.y() * fast[1]);
            let on_face = match &*on_face {
                Curve2d::BSpline(c) => BSplineCurve2d::new(c.poles().iter().map(to_new).collect(), c.knots().to_vec(), c.multiplicities().to_vec(), c.degree(), false),
                c => BSplineCurve2d::new([from, to].map(|t| to_new(&c.d0(t).unwrap())).to_vec(), vec![from, to], vec![2, 2], 1, false),
            };
            Builder.update_edge_pcurve_face(&e, Some(Arc::new(Curve2d::BSpline(on_face.unwrap()))), &face, 1e-7).unwrap();
        }
    }
    body
}

fn is_valid(s: &Shape) -> bool {
    Analyzer::new(s, true).unwrap().is_valid_shape().unwrap()
}

/// A level plane leaves its share of the height, and any plane through the middle of the body that meets neither its top nor
/// its bottom leaves half of it.
#[test]
fn walls_are_cut_whatever_their_knots_are() {
    let plain = body();
    let whole = volume_properties_eps(&plain, 1e-10, false, false).unwrap().0;
    let (middle, whole) = (whole.centre_of_mass(), whole.mass());
    let level = Pnt::new(middle.x(), middle.y(), 0.4 * HIGH);
    let planes = [(level, [0.0, 0.0, 1.0], 0.6), (middle, [0.0, 0.0, 1.0], 0.5), (middle, [0.2, 0.1, 1.0], 0.5), (middle, [-0.1, 0.3, 1.0], 0.5)];
    for open in [[false, false], [true, false], [false, true], [true, true]] {
        for fast in [[1.0, 1.0], [1e-6, 1e-6], [1e6, 1e6], [1e7, 1e-4]] {
            let body = with_other_knots(&plain, open, fast);
            assert!(is_valid(&body), "{open:?} {fast:?}");
            for (at, [x, y, z], above) in planes {
                // All that lies above the plane.
                let up = Dir::new(x, y, z).unwrap();
                let axes = Ax2::new(at, up, Dir::DX).unwrap();
                let corner = at.translated(&(Vec3::from_dir(axes.x_direction()) * -60.0 + Vec3::from_dir(axes.y_direction()) * -60.0));
                let block = MakeBox::from_axes(Ax2::new(corner, up, Dir::DX).unwrap(), 120.0, 120.0, 60.0).solid().unwrap().into_shape();
                for (kind, wanted) in [(Operation::Common, above * whole), (Operation::Cut, (1.0 - above) * whole)] {
                    let what = format!("{kind:?}, end knots open {open:?}, parameters to {fast:?}, plane {x} {y}");
                    let mut op = BooleanOperation::with_multi(vec![body.clone()], vec![block.clone()], kind);
                    op.set_non_destructive(true);
                    op.build();
                    assert!(!op.has_errors(), "{what}: {:?}", op.report());
                    assert!(is_valid(op.shape()), "{what}");
                    let is = volume_properties_eps(op.shape(), 1e-10, false, false).unwrap().0.mass();
                    assert!((is - wanted).abs() < 1e-6 * whole, "{what}: {is}, not {wanted}");
                }
            }
        }
    }
}
