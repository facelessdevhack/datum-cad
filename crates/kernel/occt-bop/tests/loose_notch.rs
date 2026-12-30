// Written for datum since 2026-12-27, not a part of Open CASCADE Technology: see NOTICE.
//! A slab with a very flat notch, whose sides are as far from their common edge as its tolerance says: they cross each other
//! before they reach it.
use std::sync::Arc;

use occt_bop::{BooleanOperation, Operation};
use occt_brepbuilder::{MakeFace, MakePolygon};
use occt_check::Analyzer;
use occt_geom::{HSurface, Plane, Surface};
use occt_brepbuilder2::modifier::nurbs_convert::NurbsConvert;
use occt_gp::{Ax3, Dir, Pnt, Trsf, Vec3};
use occt_prim::api::MakeBox;
use occt_prim::prism::MakePrism;
use occt_topo::brep::tool;
use occt_topo::{Builder, Edge, Explorer, Face, Location, Shape, ShapeEnum, Vertex};

const DEEP: f64 = 0.05;

/// Over z = 0, 40 long in x and from y = -5 to 5. At y = 0 a notch goes into its lower face: what lies beyond is 0.002 lower
/// and reaches back under the rest by `DEEP`, at the angle `lean`. The upper side of the notch, z = 0, is `off` lower than
/// its edges, which are as loose as `tol`.
fn slab(off: f64, lean: f64, tol: f64) -> Shape {
    let low = -DEEP * lean;
    let mut outline = MakePolygon::new();
    for (y, z) in [(-5.0, 0.0), (0.0, 0.0), (-DEEP, low), (5.0, low), (5.0, 5.0), (-5.0, 5.0)] {
        outline.add_point(&Pnt::new(-20.0, y, z)).unwrap();
    }
    outline.close().unwrap();
    let end: HSurface = Arc::new(Surface::Plane(Plane::new(Ax3::new(Pnt::new(-20.0, 0.0, 0.0), Dir::DX, Dir::DY).unwrap())));
    let face = MakeFace::surface_wire(&end, outline.wire().unwrap(), true).unwrap().face_result().unwrap().as_shape().clone();
    let slab = MakePrism::new(&face, &Vec3::new(40.0, 0.0, 0.0), false, true).unwrap().shape;
    let slab = NurbsConvert::new(&slab).unwrap().shape().clone();
    for f in Explorer::find(&slab, ShapeEnum::Face) {
        let corners = || Explorer::find(&f, ShapeEnum::Vertex).map(Vertex::from_shape_unchecked);
        if corners().any(|v| tool::pnt(&v).z().abs() > 1e-9) {
            continue;
        }
        let as_it_is = tool::surface(&Face::from_shape_unchecked(f.clone())).0.unwrap();
        let lower: HSurface = Arc::new(as_it_is.transformed(&Trsf::translation(&Vec3::new(0.0, 0.0, -off))).unwrap());
        let face = Face::from_shape_unchecked(f.clone());
        // An edge knows its curve on a face by the surface.
        let edges = Explorer::find(&f, ShapeEnum::Edge).map(Edge::from_shape_unchecked);
        let edges: Vec<_> = edges.map(|e| (tool::curve_on_surface(&e, &face).0, e)).collect();
        Builder.update_face(&face, Some(lower), &Location::default(), 1e-7).unwrap();
        for (on_face, e) in edges {
            Builder.update_edge_pcurve_face(&e, on_face, &face, tol).unwrap();
        }
        corners().for_each(|v| Builder.update_vertex_tol(&v, tol).unwrap());
    }
    slab
}

fn is_valid(s: &Shape) -> bool {
    Analyzer::new(s, true).unwrap().is_valid_shape().unwrap()
}

/// Where a side of a block runs across the notch, the lines on the notch's two sides cross before they reach its edge, and
/// what is left of them is one edge. Both cross the block's side there, out of the slab and into it again: this edge divides
/// nothing.
#[test]
fn two_faces_of_a_body_that_cross_a_face_in_one_edge_need_not_divide_it() {
    for (lean, off) in [(0.04, 0.0), (0.04, 1.46e-5), (0.02, 5e-5), (0.01, 1.46e-5), (0.003, 5e-5)] {
        let slab = slab(off, lean, 1.05 * off + 1e-7);
        assert!(is_valid(&slab), "{lean} {off}");
        for side in [7.0, -3.3] {
            let block = MakeBox::from_corners(&Pnt::new(-30.0, -10.0, -4.0), &Pnt::new(side, 10.0, 1.0)).solid().unwrap().into_shape();
            let low = DEEP * lean;
            let within = (side + 20.0) * (10.0 + 5.0 * low + 0.5 * DEEP * low);
            for (kind, wanted) in [(Operation::Cut, 100.0 * (side + 30.0) - within), (Operation::Common, within)] {
                let mut op = BooleanOperation::with_multi(vec![block.clone()], vec![slab.clone()], kind);
                op.set_non_destructive(true);
                op.build();
                assert!(!op.has_errors(), "{kind:?} {lean} {off} at {side}: {:?}", op.report());
                assert!(is_valid(op.shape()), "{kind:?} {lean} {off} at {side}");
                // The upper side of the notch is lower by `off`, over 5 mm.
                let is = occt_gprop::volume_properties_eps(op.shape(), 1e-9, false, false).unwrap().0.mass();
                assert!((is - wanted).abs() < 6.0 * off * (side + 20.0) + 1e-6, "{kind:?} {lean} {off} at {side}: {is}, not {wanted}");
            }
        }
    }
}
