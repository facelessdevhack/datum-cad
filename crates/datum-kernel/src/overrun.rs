//! A round that runs over something it does not know of.
//!
//! The builder of a round makes a surface from one line of contact to the other, and cuts it only with the faces at its
//! ends. What else stands between the two lines, such as the wall of a hole beside the edge, it does not see: the body it
//! gives back is closed, and each face of it is valid, but the round goes through that wall. A hollow that reaches into the
//! round may be gone altogether.
//!
//! And the builder ends a round on one face at each end. Where that face ends before the round does, the round goes on over
//! the next one and out of the body: [`sticks_out`].

use std::cell::OnceCell;

use occt_blend::chfids::TypeOfConcavity;
use occt_brepextrema::nearest::crossing_soon;
use occt_classify::brep_class3d::SolidClassifier;
use occt_classify::fclass2d::FClass2d;
use occt_classify::pieces::Body;
use occt_fillet::LocalOperation;
use occt_geom::geom2d::GeomCurve2d;
use occt_geom::GeomSurface;
use occt_gp::{precision, Trsf};
use occt_parallel::work;
use occt_topo::brep::tool as bt;
use occt_topo::top_exp::map_shapes;
use occt_topo::{Edge, Explorer, Face, IndexedMapOfShape, Shape, ShapeEnum, State};

use crate::bounds::wide_box;
use crate::error::{fail, Answer};

fn mapped(s: &Shape, kind: ShapeEnum) -> IndexedMapOfShape {
    let mut map = IndexedMapOfShape::new();
    map_shapes(s, kind, &mut map);
    map
}

/// So many pairs of pieces of two faces are looked at. Faces that go through each other show it after a few of them; two
/// that only meet in a corner have no end of pairs that are as near.
const LOOKS: usize = 300;

/// The pieces of `face`, made when they are asked for.
fn body_of<'a>(face: &Shape, known: &'a OnceCell<Body>) -> Answer<&'a Body> {
    if known.get().is_none() {
        let _ = known.set(Body::new(face)?);
    }
    match known.get() {
        Some(body) => Ok(body),
        None => fail!("the pieces of a face are gone"),
    }
}

/// So many places are asked along each border between a round and an old face.
const PLACES: i32 = 16;

/// So far (mm) from the solid before such a place may lie.
const BESIDE: f64 = 1.0e-2;

/// A place outside `solid` where one of the new faces with the edges `borders` ends on what is left of an old one.
///
/// Only rounds on outward edges are asked: they take away and add nothing.
fn sticks_out(
    solid: &Shape,
    borders: &IndexedMapOfShape,
    blend: &dyn LocalOperation,
) -> Answer<Option<[f64; 3]>> {
    let rounds = blend.base();
    for i in 1..=rounds.nb_elements() {
        if rounds.value(i)?.get().type_of_concavity() != TypeOfConcavity::Convex {
            return Ok(None);
        }
    }
    let mut side = None;
    for old in Explorer::find(solid, ShapeEnum::Face) {
        let mut before = None;
        for image in blend.modified(&old) {
            let image = Face::from_shape_unchecked(image);
            for edge in Explorer::find(&image, ShapeEnum::Edge) {
                work::tick();
                let edge = Edge::from_shape_unchecked(edge);
                if !borders.contains(&edge) {
                    continue;
                }
                let (Some(line), first, last, _) = bt::curve_on_surface(&edge, &image) else {
                    continue;
                };
                let Some(surface) = bt::surface_transformed(&image)? else {
                    continue;
                };
                let before = match &before {
                    Some(before) => before,
                    None => before.insert(FClass2d::new(
                        &Face::from_shape_unchecked(old.clone()),
                        precision::confusion(),
                    )?),
                };
                // (Not the ends: they lie on the border of the old face.)
                for k in 0..PLACES {
                    let part = (f64::from(k) + 0.5) / f64::from(PLACES);
                    let q = line.d0(first + (last - first) * part)?;
                    if before.perform(&q, true)? != State::Out {
                        continue;
                    }
                    // (Or the round has laid free a part of the surface that was inside, as that of a wall at its end.)
                    let p = surface.d0(q.x(), q.y())?;
                    let side = match &mut side {
                        Some(side) => side,
                        none => none.insert(SolidClassifier::new(solid)?),
                    };
                    side.perform(&p, BESIDE)?;
                    if side.state() == State::Out {
                        return Ok(Some([p.x(), p.y(), p.z()]));
                    }
                }
            }
        }
    }
    Ok(None)
}

/// A place where a face that `blend` has made goes through another face of `result` that it has no corner with, or out of
/// `solid`, or the middle of a hollow of `solid` that is not in `result`.
pub(crate) fn runs_into(
    solid: &Shape,
    result: &Shape,
    blend: &dyn LocalOperation,
) -> Answer<Option<[f64; 3]>> {
    let mut kept = mapped(solid, ShapeEnum::Face);
    for face in Explorer::find(solid, ShapeEnum::Face) {
        for image in blend.modified(&face) {
            kept.add(&image);
        }
    }
    let faces = mapped(result, ShapeEnum::Face);
    // (A round takes faces away, but only some of a shell: those at its edges.)
    for shell in Explorer::find(solid, ShapeEnum::Shell) {
        let is_left = |face: Shape| {
            faces.contains(&face)
                || blend
                    .modified(&face)
                    .iter()
                    .any(|image| faces.contains(image))
        };
        if !Explorer::find(&shell, ShapeEnum::Face).any(is_left) {
            let (a, b, c, d, e, f) = wide_box(&shell)?.get()?;
            return Ok(Some([a + d, b + e, c + f].map(|sum| 0.5 * sum)));
        }
    }
    let (mut made, mut old) = (Vec::new(), Vec::new());
    for face in faces.iter() {
        work::tick();
        let part = (face, wide_box(face)?, OnceCell::new());
        if kept.contains(face) {
            &mut old
        } else {
            &mut made
        }
        .push(part);
    }
    let mut borders = IndexedMapOfShape::new();
    for (round, ..) in &made {
        map_shapes(round, ShapeEnum::Edge, &mut borders);
    }
    if let Some(place) = sticks_out(solid, &borders, blend)? {
        return Ok(Some(place));
    }
    for (round, around, body) in &made {
        // (Corners and edges: a face that has one with the round was seen by the builder, and in most bodies there is no other.)
        let corners = mapped(round, ShapeEnum::Vertex);
        for (other, near, wall) in &old {
            work::tick();
            let is_seen = || Explorer::find(other, ShapeEnum::Vertex).any(|v| corners.contains(&v));
            if around.is_out(near) || is_seen() {
                continue;
            }
            let (a, b) = (body_of(round, body)?, body_of(other, wall)?);
            if let Some(place) = crossing_soon(a, b, &Trsf::default(), LOOKS)? {
                let p = place.points[0];
                return Ok(Some([p.x(), p.y(), p.z()]));
            }
        }
    }
    Ok(None)
}
