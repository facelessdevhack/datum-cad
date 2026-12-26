//! A round that runs over something it does not know of.
//!
//! The builder of a round makes a surface from one line of contact to the other, and cuts it only with the faces at its
//! ends. What else stands between the two lines, such as the wall of a hole beside the edge, it does not see: the body it
//! gives back is closed, and each face of it is valid, but the round goes through that wall. A hollow that reaches into the
//! round may be gone altogether.

use occt_brepextrema::nearest::crossing_soon;
use occt_classify::pieces::Body;
use occt_fillet::LocalOperation;
use occt_gp::Trsf;
use occt_parallel::work;
use occt_topo::top_exp::map_shapes;
use occt_topo::{Explorer, IndexedMapOfShape, Shape, ShapeEnum};

use crate::bounds::wide_box;
use crate::error::Answer;

fn mapped(s: &Shape, kind: ShapeEnum) -> IndexedMapOfShape {
    let mut map = IndexedMapOfShape::new();
    map_shapes(s, kind, &mut map);
    map
}

/// So many pairs of pieces of two faces are looked at. Faces that go through each other show it after a few of them; two
/// that only meet in a corner have no end of pairs that are as near.
const LOOKS: usize = 300;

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
    let boxes = faces.iter().map(wide_box).collect::<Answer<Vec<_>>>()?;
    let mut bodies: Vec<Option<Body>> = faces.iter().map(|_| None).collect();
    let is_made: Vec<bool> = faces.iter().map(|face| !kept.contains(face)).collect();
    for (i, face) in faces.iter().enumerate().filter(|&(i, _)| is_made[i]) {
        work::tick();
        let edges = mapped(face, ShapeEnum::Edge);
        for (k, other) in faces.iter().enumerate() {
            work::tick();
            // (Two that were made are asked once.)
            if k == i || is_made[k] && k < i || boxes[i].is_out(&boxes[k]) {
                continue;
            }
            if Explorer::find(other, ShapeEnum::Edge).any(|edge| edges.contains(&edge)) {
                continue;
            }
            for (at, face) in [(i, face), (k, other)] {
                if bodies[at].is_none() {
                    bodies[at] = Some(Body::new(face)?);
                }
            }
            let (Some(a), Some(b)) = (&bodies[i], &bodies[k]) else {
                continue;
            };
            if let Some(place) = crossing_soon(a, b, &Trsf::default(), LOOKS)? {
                let p = place.points[0];
                return Ok(Some([p.x(), p.y(), p.z()]));
            }
        }
    }
    Ok(None)
}
