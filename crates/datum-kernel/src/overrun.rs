//! A round that runs over something it does not know of.
//!
//! The builder of a round makes a surface from one line of contact to the other, and cuts it only with the faces at its
//! ends. What else stands between the two lines, such as the wall of a hole beside the edge, it does not see: the body it
//! gives back is closed, and each face of it is valid, but the round goes through that wall. A hollow that reaches into the
//! round may be gone altogether.

use std::cell::OnceCell;

use occt_brepextrema::nearest::crossing_soon;
use occt_classify::pieces::Body;
use occt_fillet::LocalOperation;
use occt_gp::Trsf;
use occt_parallel::work;
use occt_topo::top_exp::map_shapes;
use occt_topo::{Explorer, IndexedMapOfShape, Shape, ShapeEnum};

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

/// A place where a face that `blend` has made goes through another face of `result` that it has no edge with, or the middle
/// of a hollow of `solid` that is not in `result`.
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
    for (round, around, body) in &made {
        // (A face that has an edge with the round was seen by the builder. One that has only a corner with it may be the second
        // of two walls at the end of the edge, and the round was cut with the first alone.)
        let edges = mapped(round, ShapeEnum::Edge);
        for (other, near, wall) in &old {
            work::tick();
            let is_seen = || Explorer::find(other, ShapeEnum::Edge).any(|e| edges.contains(&e));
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
