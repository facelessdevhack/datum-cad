//! Faces on balls whose poles and seam lie elsewhere.
//!
//! A ball as a surface has two poles and a seam between them. A dome that is drawn above the middle of a plate has its pole on
//! top, and with it a seam runs over the face, and an edge without length lies at the pole. The builder of rounds cannot end a
//! round there: a wall that runs through the pole, or a corner below it, gives a damaged body. The same face on a ball that is
//! turned has neither inside.

use std::sync::Arc;

use occt_brepadaptor::BRepAdaptorCurve;
use occt_brepbuilder2::brep_lib::same_parameter::same_parameter_edge;
use occt_brepbuilder2::reshape::ReShape;
use occt_geom::{HSurface, SphericalSurface, Surface};
use occt_gp::{precision, Ax3, Dir, Vec3, XYZ};
use occt_parallel::work;
use occt_shapeanalysis::shape_build::edge::ShapeBuildEdge;
use occt_shapefix::ShapeFixEdge;
use occt_topo::brep::tool as bt;
use occt_topo::top_exp::vertices;
use occt_topo::{Builder, Edge, Explorer, Face, Orientation, Shape, ShapeEnum, Wire};

use crate::brep::is_valid;
use crate::error::Answer;
use crate::history::faces_of;
use crate::volumes::area_of;

/// A body, and which of its faces became which.
pub(crate) struct Turned {
    pub(crate) shape: Shape,
    pub(crate) faces: Vec<(Shape, Shape)>,
}

/// So many places are asked along each edge of a face.
const PLACES: i32 = 8;

/// The border of a face stays within this angle (its cosine) of the middle of the face: the poles and the seam are 90
/// degrees and more away.
const NEAR: f64 = 0.1;

/// How much of the area of a face may change (a part of it).
const SAME: f64 = 1.0e-6;

/// `solid`, a copy that nobody else has, with those of its faces on balls turned that have a pole or a seam and meet an end of
/// one of `edges`. The other faces and all edges stay. Nothing where there is no such face, or one cannot be turned.
pub(crate) fn with_turned_balls(solid: &Shape, edges: &[Edge]) -> Answer<Option<Turned>> {
    let ends: Vec<_> = (edges.iter())
        .flat_map(|e| <[_; 2]>::from(vertices(e, false)))
        .collect();
    let (mut reshape, mut faces) = (ReShape::new(), vec![]);
    for face in faces_of(solid).iter() {
        work::tick();
        let face = Face::from_shape_unchecked(face.clone());
        let is_there = Explorer::find(&face, ShapeEnum::Vertex)
            .any(|v| ends.iter().any(|end| end.is_same(&v)));
        let Some(Plain { surface, border }) = (if is_there { turned(&face)? } else { None }) else {
            continue;
        };
        let new = Builder.make_face(Some(surface), bt::tolerance_face(&face));
        for wire in border {
            for edge in &wire {
                work::tick();
                ShapeFixEdge::new().fix_add_pcurve_face(
                    edge,
                    &new,
                    false,
                    precision::confusion(),
                )?;
                same_parameter_edge(edge, precision::confusion())?;
            }
            let made: Wire = Builder.make_wire();
            for edge in &wire {
                Builder.add(&made, edge)?;
            }
            made.set_closed(true);
            Builder.add(&new, &made)?;
        }
        let new: Shape = new.oriented(face.orientation()).into();
        let (was, is) = (area_of(&face)?, area_of(&new)?);
        if (is - was).abs() > SAME * was {
            return Ok(None);
        }
        // (The curves on the old ball are of no use any more.)
        for edge in Explorer::find(&new, ShapeEnum::Edge) {
            ShapeBuildEdge.remove_pcurve_face(&Edge::from_shape_unchecked(edge), &face);
        }
        reshape.replace(&face, &new);
        faces.push((face.into_shape(), new));
    }
    if faces.is_empty() {
        return Ok(None);
    }
    let shape = reshape.apply(solid, ShapeEnum::Shape)?;
    Ok(is_valid(&shape)?.then_some(Turned { shape, faces }))
}

/// A ball whose poles and seam lie far from a face on it, and the outlines of the face without edges for them.
struct Plain {
    surface: HSurface,
    border: Vec<Vec<Edge>>,
}

/// The ball of `face`, turned. Nothing where the face lies on no ball, has neither pole nor seam, or is too large.
fn turned(face: &Face) -> Answer<Option<Plain>> {
    let Some(surface) = bt::surface_transformed(face)? else {
        return Ok(None);
    };
    let Surface::Sphere(ball) = &*surface else {
        return Ok(None);
    };
    let all: Vec<Edge> = Explorer::find(&face.oriented(Orientation::Forward), ShapeEnum::Edge)
        .map(Edge::from_shape_unchecked)
        .collect();
    let times = |e: &Edge| all.iter().filter(|other| other.is_same(e)).count();
    let mut left: Vec<Edge> = (all.iter())
        .filter(|e| !bt::degenerated(e) && times(e) == 1)
        .cloned()
        .collect();
    let is_plain = |e: &Edge| {
        matches!(
            e.orientation(),
            Orientation::Forward | Orientation::Reversed
        )
    };
    if left.len() == all.len() || !left.iter().all(is_plain) {
        return Ok(None);
    }

    let middle = ball.position().location().xyz();
    let mut out = vec![];
    for edge in &left {
        work::tick();
        let curve = BRepAdaptorCurve::new(edge)?;
        let (first, last) = (curve.first_parameter(), curve.last_parameter());
        for i in 0..PLACES {
            let p = curve.d0(first + (last - first) * f64::from(i) / f64::from(PLACES))?;
            out.push((p.xyz() - middle) * (1.0 / ball.radius()));
        }
    }
    let sum = out.iter().fold(XYZ::default(), |sum, way| sum + *way);
    if sum.modulus() < NEAR {
        return Ok(None);
    }
    let to_face = sum * (1.0 / sum.modulus());
    if out.iter().any(|way| way.dot(to_face) < NEAR) {
        return Ok(None);
    }

    // The outlines: each edge begins where the one before ends.
    let ends = |e: &Edge| vertices(e, true);
    let mut border = vec![];
    while let Some(edge) = left.pop() {
        let (begin, mut at) = ends(&edge);
        let mut wire = vec![edge];
        while !at.is_same(&begin) {
            work::tick();
            let mut next = (0..left.len()).filter(|&k| ends(&left[k]).0.is_same(&at));
            let (Some(k), None) = (next.next(), next.next()) else {
                return Ok(None);
            };
            let edge = left.remove(k);
            at = ends(&edge).1;
            wire.push(edge);
        }
        border.push(wire);
    }

    // The seam lies opposite the face, and the poles across.
    let away = Dir::from_vec(Vec3::from_xyz(to_face * -1.0))?;
    let across = Ax3::from_pnt_dir(*ball.position().location(), away);
    let mut axes = Ax3::new(*ball.position().location(), *across.x_direction(), away)?;
    if !ball.position().direct() {
        axes.y_reverse();
    }
    let ball = SphericalSurface::new(axes, ball.radius())?;
    let surface = Arc::new(Surface::Sphere(ball));
    Ok(Some(Plain { surface, border }))
}
