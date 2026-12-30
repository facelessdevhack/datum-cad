//! The tolerances of the result: what the kernel needs to take it for a valid solid. A tolerance says how far an edge or a
//! corner really is from its faces. It is measured, and never raised for a check to pass.

use std::sync::Arc;

use occt_brepadaptor::{Curve2dAdaptor, CurveAdaptor, CurveOnSurface, SurfaceAdaptor};
use occt_check::validate_edge::{EdgeOnFace, ValidateEdge};
use occt_check::Analyzer;
use occt_geom::geom2d::{Curve2d, GeomCurve2d, HCurve2d, TrimmedCurve2d};
use occt_geom::{
    Geom2dAdaptorCurve, GeomAdaptorCurve, GeomAdaptorSurface, GeomCurve, GeomSurface, HSurface,
};
use occt_int2d::InterCurveCurve;
use occt_topo::brep::tool;
use occt_topo::{top_exp, topods, Builder, Edge, Explorer, Face, Shape, ShapeEnum, Vertex};

use super::{wrong, Step};

/// mm: the largest tolerance of an edge or a corner.
pub(super) fn loosest(s: &Shape) -> f64 {
    tool::max_tolerance(s, ShapeEnum::Vertex).max(tool::max_tolerance(s, ShapeEnum::Edge))
}

/// Whether the kernel takes `s` for a valid solid, after every edge of a face that it does not take got the tolerance it
/// needs on that face, as the kernel measures it, and every corner the one its borders need.
pub(super) fn settle(s: &Shape) -> Step<bool> {
    let before = Analyzer::new(s, true)?;
    if before.is_valid_shape()? {
        return Ok(true);
    }
    // What needs more than this is wrong, not loose.
    let most = 1e-3;
    let mut any = false;
    for f in Explorer::find(s, ShapeEnum::Face) {
        occt_parallel::tick();
        if before.is_valid(&f)? {
            continue;
        }
        let face = topods::face(&f)?;
        any |= widen_edges(&face, most)?;
        any |= widen_crossed_corners(&face, most)?;
        any |= widen_corners(&face, most)?;
    }
    Ok(any && Analyzer::new(s, true)?.is_valid_shape()?)
}

/// The edges of a face that have a length.
fn edges_of(face: &Face) -> Step<Vec<Edge>> {
    let mut r = Vec::new();
    for e in Explorer::find(face, ShapeEnum::Edge) {
        let e = topods::edge(&e)?;
        if !tool::degenerated(&e) {
            r.push(e);
        }
    }
    Ok(r)
}

pub(super) fn surface_of(face: &Face) -> Step<HSurface> {
    match tool::surface_transformed(face)? {
        Some(s) => Ok(s),
        None => wrong!("a face of the result has no surface"),
    }
}

fn room_for(d: f64) -> f64 {
    d * 1.02 + 1e-9
}

/// How far (mm) an edge is from where it lies on `face`: the more of the two ways the kernel measures it. The one that
/// judges a solid finds narrow peaks the other passes over.
fn apart(e: &Edge, face: &Face) -> Step<f64> {
    let mut check = EdgeOnFace::new(e, face)?;
    check.perform();
    let most = if check.is_done() {
        check.max_distance()
    } else {
        0.0
    };
    let (line, a, b) = tool::curve_transformed(e)?;
    let (flat, a2, b2, _) = tool::curve_on_surface(e, face);
    let (Some(line), Some(flat)) = (line, flat) else {
        return Ok(most);
    };
    if b.is_nan() || a.is_nan() || b <= a {
        return Ok(most);
    }
    let on = CurveOnSurface::new(
        Curve2dAdaptor::Geom(Geom2dAdaptorCurve::with_bounds(&flat, a2, b2)?),
        SurfaceAdaptor::Geom(GeomAdaptorSurface::new(&surface_of(face)?)?),
    )?;
    let line = CurveAdaptor::Geom(GeomAdaptorCurve::with_bounds(&line, a, b)?);
    let mut judge = ValidateEdge::new(&line, &on, true);
    judge.process()?;
    Ok(if judge.is_done() {
        f64::max(most, judge.get_max_distance())
    } else {
        most
    })
}

/// Gives every edge of a face the tolerance it needs there. Whether one was widened.
fn widen_edges(face: &Face, most: f64) -> Step<bool> {
    let mut any = false;
    for e in edges_of(face)? {
        let d = apart(&e, face)?;
        let need = room_for(d);
        if need <= tool::tolerance_edge(&e) || d >= most {
            continue;
        }
        Builder.update_edge_tol(&e, need)?;
        any = true;
        for v in Explorer::find(&e, ShapeEnum::Vertex) {
            let v = topods::vertex(&v)?;
            if tool::tolerance_vertex(&v) < need {
                Builder.update_vertex_tol(&v, need)?;
            }
        }
    }
    Ok(any)
}

fn ends_of(e: &Edge) -> [Option<Vertex>; 2] {
    [
        top_exp::first_vertex(e, false),
        top_exp::last_vertex(e, false),
    ]
    .map(|v| Some(v).filter(|v| !v.is_null()))
}

/// Two borders of a face that leave a corner side by side can cross once more right beside it, closer than they are exact
/// themselves. The corner then reaches that far (`most` at most). Whether one was widened.
fn widen_crossed_corners(face: &Face, most: f64) -> Step<bool> {
    let mut borders: Vec<(Edge, HCurve2d)> = Vec::new();
    for e in edges_of(face)? {
        let (c, a, b, _) = tool::curve_on_surface(&e, face);
        if let Some(c) = c.filter(|_| b > a) {
            let c = Curve2d::from(TrimmedCurve2d::with_defaults(c, a, b)?);
            borders.push((e, Arc::new(c)));
        }
    }
    let on = surface_of(face)?;
    let mut any = false;
    for (i, (e, c)) in borders.iter().enumerate() {
        for (f, d) in &borders[i + 1..] {
            occt_parallel::tick();
            let others = ends_of(f);
            let is_shared = |v: &Vertex| others.iter().flatten().any(|o| o.is_same(v));
            let shared: Vec<Vertex> = ends_of(e).into_iter().flatten().filter(is_shared).collect();
            if shared.is_empty() {
                continue;
            }
            let cross = InterCurveCurve::new(c, d, 1e-10)?;
            for k in 1..=cross.nb_points() {
                let q = cross.point(k)?;
                let p = on.d0(q.x(), q.y())?;
                let far = |v: &Vertex| p.distance(&tool::pnt(v));
                let nearest = shared.iter().min_by(|a, b| far(a).total_cmp(&far(b)));
                let Some(v) = nearest else {
                    continue;
                };
                // The edges themselves are where their curves in space are, beside the face.
                let loose = f64::max(tool::tolerance_edge(e), tool::tolerance_edge(f));
                let need = far(v) + loose;
                if need <= tool::tolerance_vertex(v) || far(v) >= most {
                    continue;
                }
                Builder.update_vertex_tol(v, need * 1.05 + 1e-9)?;
                any = true;
            }
        }
    }
    Ok(any)
}

/// A corner reaches to where its edges end, in space and on the face. Whether one was widened.
fn widen_corners(face: &Face, most: f64) -> Step<bool> {
    let on = surface_of(face)?;
    let mut any = false;
    for e in edges_of(face)? {
        let (line, a, b) = tool::curve_transformed(&e)?;
        let (flat, a2, b2, _) = tool::curve_on_surface(&e, face);
        let (Some(line), Some(flat)) = (line, flat) else {
            continue;
        };
        for (v, (t, t2)) in ends_of(&e).into_iter().zip([(a, a2), (b, b2)]) {
            let Some(v) = v else {
                continue;
            };
            let p = tool::pnt(&v);
            let q = flat.d0(t2)?;
            let d = f64::max(p.distance(&line.d0(t)?), p.distance(&on.d0(q.x(), q.y())?));
            let need = room_for(d);
            if need <= tool::tolerance_vertex(&v) || d >= most {
                continue;
            }
            Builder.update_vertex_tol(&v, need)?;
            any = true;
        }
    }
    Ok(any)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::swept::faces::tests::swept_cylinder;

    fn tolerances(s: &Shape) -> Vec<f64> {
        Explorer::find(s, ShapeEnum::Edge)
            .map(|e| tool::tolerance_edge(&topods::edge(&e).unwrap()))
            .collect()
    }

    #[test]
    fn a_loose_edge_says_how_loose_it_is() {
        let exact = swept_cylinder(0.0);
        assert!(settle(&exact).unwrap());
        assert!(loosest(&exact) < 2e-7);

        let loose = swept_cylinder(5e-5);
        assert!(!Analyzer::new(&loose, true)
            .unwrap()
            .is_valid_shape()
            .unwrap());
        assert!(settle(&loose).unwrap());
        let off = tolerances(&loose).into_iter().fold(0.0, f64::max);
        assert!(off > 4.9e-5 && off < 6e-5, "{off}");
        assert!(loosest(&loose) < 1.2e-4, "{}", loosest(&loose));
    }

    #[test]
    fn a_wrong_edge_is_not_made_loose() {
        let wrong = swept_cylinder(5e-3);
        let before = tolerances(&wrong);
        assert!(!settle(&wrong).unwrap());
        assert_eq!(tolerances(&wrong), before);
    }
}
