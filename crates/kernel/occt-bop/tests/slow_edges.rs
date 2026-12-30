// Written for datum since 2026-12-28, not a part of Open CASCADE Technology: see NOTICE.
//! A face that is divided along a line, one edge of which leaves its corner slowly, and first a hair backwards.
use std::sync::Arc;

use occt_bop::bopalgo::builder_face::BuilderFace;
use occt_geom::geom2d::{BSplineCurve2d, Curve2d, HCurve2d, Line2d};
use occt_geom::{BSplineCurve, Curve, HCurve, HSurface, Line, Plane, Surface};
use occt_gp::{Ax3, Dir, Dir2d, Pnt, Pnt2d};
use occt_topo::{Builder, Edge, Location, Orientation, Shape, Vertex};

type At = [f64; 2];

/// On the plane from `a` to `b`, along a curve with these poles between: straight without any.
fn edge(on: &HSurface, [a, b]: [(&Vertex, At); 2], pole: Option<At>) -> Edge {
    let long = (b.1[0] - a.1[0]).hypot(b.1[1] - a.1[1]);
    let way = [(b.1[0] - a.1[0]) / long, (b.1[1] - a.1[1]) / long];
    let (c, flat, last): (HCurve, HCurve2d, f64) = match pole {
        None => {
            let line = Line::from_pnt_dir(Pnt::new(a.1[0], a.1[1], 0.0), Dir::new(way[0], way[1], 0.0).unwrap());
            let flat = Line2d::from_pnt_dir(Pnt2d::new(a.1[0], a.1[1]), Dir2d::new(way[0], way[1]).unwrap());
            (Arc::new(Curve::Line(line)), Arc::new(Curve2d::Line(flat)), long)
        }
        Some(pole) => {
            let poles = [a.1, pole, b.1];
            let (knots, mults) = (vec![0.0, 1.0], vec![3, 3]);
            let line = BSplineCurve::new(poles.map(|p| Pnt::new(p[0], p[1], 0.0)).to_vec(), knots.clone(), mults.clone(), 2, false);
            let flat = BSplineCurve2d::new(poles.map(|p| Pnt2d::new(p[0], p[1])).to_vec(), knots, mults, 2, false);
            (Arc::new(Curve::BSpline(line.unwrap())), Arc::new(Curve2d::BSpline(flat.unwrap())), 1.0)
        }
    };
    let e = Builder.make_edge(Some(c), 1e-7);
    Builder.add(&e, &a.0.oriented(Orientation::Forward)).unwrap();
    Builder.add(&e, &b.0.oriented(Orientation::Reversed)).unwrap();
    Builder.range(&e, 0.0, last, false).unwrap();
    Builder.update_edge_pcurve(&e, Some(flat), Some(on), &Location::default(), 1e-7).unwrap();
    e
}

/// Of a square that a line across it divides. The second of its three edges begins at a corner that is 5e-6 wide, and has
/// its first pole `back` from there. The outline is given from its edge number `first` on.
fn pieces(back: f64, first: usize) -> usize {
    let on: HSurface = Arc::new(Surface::Plane(Plane::new(Ax3::from_pnt_dir(Pnt::new(0.0, 0.0, 0.0), Dir::DZ))));
    let corner = |at: At, wide: f64| (Builder.make_vertex(&Pnt::new(at[0], at[1], 0.0), wide), at);
    let round = [[0.0, 0.0], [10.0, 0.0], [10.0, 5.0], [10.0, 10.0], [0.0, 10.0], [0.0, 5.0]].map(|p| corner(p, 1e-7));
    let across = [round[5].clone(), corner([5.0, 5.0], 5e-6), corner([5.01, 5.0], 1e-7), round[2].clone()];
    let of = |c: &[(Vertex, At)], i: usize, j: usize, pole| edge(&on, [(&c[i].0, c[i].1), (&c[j].0, c[j].1)], pole);
    let face = Builder.make_face(Some(on.clone()), 1e-7);
    let wire = Builder.make_wire();
    let mut all: Vec<Shape> = (first..first + 6).map(|i| of(&round, i % 6, (i + 1) % 6, None).into()).collect();
    for e in &all {
        Builder.add(&wire, e).unwrap();
    }
    Builder.add(&face, &wire).unwrap();
    for i in 0..3 {
        let pole = (i == 1).then_some([5.0 - back, 5.0]);
        let e = of(&across, i, i + 1, pole);
        all.extend([Orientation::Forward, Orientation::Reversed].map(|way| e.oriented(way).into()));
    }
    let mut split = BuilderFace::new();
    split.set_face(&face);
    split.set_shapes(all);
    split.perform().unwrap();
    split.areas().len()
}

/// Going back 1e-8 mm in a corner 5e-6 mm wide is no direction: with it the way back over the edge before is as good as the
/// way on, and the square can stay whole.
#[test]
fn an_edge_that_leaves_its_corner_slowly_goes_where_it_comes_out() {
    for first in 0..6 {
        for back in [-1e-3, 0.0, 2.1e-5] {
            assert_eq!(pieces(back, first), 2, "{back} {first}");
        }
    }
}
