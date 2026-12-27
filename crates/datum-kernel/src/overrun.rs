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
use occt_geom::geom2d::{GeomCurve2d, HCurve2d};
use occt_geom::{GeomSurface, HSurface};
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

/// So many places are asked at least along each border between a round and an old face.
const PLACES: i32 = 16;

/// So many are asked at most.
const MOST: i32 = 128;

/// So far (mm) from the solid before such a place may lie.
const BESIDE: f64 = 1.0e-2;

/// What `raw_state` of the classifier is for a place that it knows to be outside.
const OUTSIDE: i32 = 4;

/// The edges of the faces that the rounds on outward edges have made. Not those of a corner where another round ends too:
/// that one adds something, and all it adds lies outside the solid before.
fn outward_borders(blend: &mut dyn LocalOperation) -> Answer<IndexedMapOfShape> {
    let (mut outward, mut others) = (IndexedMapOfShape::new(), IndexedMapOfShape::new());
    for i in 1..=blend.nb_contours() {
        let kind = blend.base().value(i)?.get().type_of_concavity();
        let borders = match kind {
            TypeOfConcavity::Convex => &mut outward,
            _ => &mut others,
        };
        for j in 1..=blend.nb_edges(i)? {
            let edge = blend.edge(i, j)?.into_shape();
            for from in Explorer::find(&edge, ShapeEnum::Vertex).chain([edge.clone()]) {
                for face in blend.generated(&from)? {
                    map_shapes(&face, ShapeEnum::Edge, borders);
                }
            }
        }
    }
    let mut asked = IndexedMapOfShape::new();
    for edge in outward.iter().filter(|edge| !others.contains(edge)) {
        asked.add(edge);
    }
    Ok(asked)
}

/// The parameters of the places that are asked along a border: so many that between two of them an arc rises by no more than
/// [`BESIDE`] over its chord. (Up to [`MOST`]: along a longer border a narrow place may be missed.)
fn places_along(
    line: &HCurve2d,
    surface: &HSurface,
    (first, last): (f64, f64),
) -> Answer<impl Iterator<Item = f64>> {
    // (Not the ends: they lie on the border of the old face.)
    let places = move |many: i32| {
        (0..many).map(move |k| first + (last - first) * (f64::from(k) + 0.5) / f64::from(many))
    };
    let mut points = Vec::new();
    for t in places(PLACES) {
        let q = line.d0(t)?;
        points.push(surface.d0(q.x(), q.y())?.xyz());
    }
    // Over the chord of one step an arc rises by an eighth of this, and by the square of the number less with more steps.
    let bend = (points.windows(3))
        .map(|p| (p[0] - p[1] * 2.0 + p[2]).modulus())
        .fold(0.0, f64::max);
    let many = f64::from(PLACES) * (bend / (8.0 * BESIDE)).sqrt();
    Ok(places((many.ceil() as i32).clamp(PLACES, MOST)))
}

/// A place outside `solid` where a round on an outward edge ends on what is left of an old face.
///
/// Only those are asked: they take away and add nothing.
fn sticks_out(solid: &Shape, blend: &mut dyn LocalOperation) -> Answer<Option<[f64; 3]>> {
    let borders = outward_borders(blend)?;
    if borders.is_empty() {
        return Ok(None);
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
                for t in places_along(&line, &surface, (first, last))? {
                    let q = line.d0(t)?;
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
                    // (Where the classifier could not tell, `state` is `Out` too. That is no proof.)
                    if side.raw_state() == OUTSIDE {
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
    blend: &mut dyn LocalOperation,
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
    if let Some(place) = sticks_out(solid, blend)? {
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
