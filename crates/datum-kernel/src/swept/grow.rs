//! With a clearance the part is grown first: a sweep of a larger part, nothing else.
//!
//! Every face moves out on its own (`grower.rs`), outer edges get roundings, and along the inner ones the moved faces are
//! cut. The kernel's own offset is not used: it can come out valid and still lack a piece, or run through itself.
//!
//! In a crease tighter than the clearance, and in a groove narrower than twice that, the moved faces run through each other
//! as well. There they are cut, too. Or they stay as they are ([`Way::Left`], and a part with more than [`MANY`] faces and
//! no sharp inner edge): the sweep takes only what is seen from outside. But what is seen changes over from one face to the
//! other where they cross, and no edge runs there. So those lines are looked for, and the sweep has them as further curves
//! of its map.

use std::sync::Arc;

use occt_bnd::BndBox;
use occt_brepbuilder2::modifier::nurbs_convert::NurbsConvert;
use occt_gp::{Trsf, Vec3};
use occt_topo::{Explorer, Face, IndexedMapOfShape, Shape, ShapeEnum};

use super::grower::{Grower, MANY};
use super::Crossing;
use crate::bounds::wide_box;
use crate::error::{allow_for, Answer};

/// How far round a face of a tight crease its walls can cross, as a multiple of what two flat walls at their angle need.
pub(super) const ROOM: f64 = 1.2;
/// Of a cosine: walls nearly face to face would else cross infinitely far away.
const FLATTEST: f64 = 0.1;

/// The solid whose sweep is asked for.
pub(super) struct Source {
    pub shape: Shape,
    /// Its faces may fold over themselves and run through each other.
    pub grown: bool,
    /// Where they do.
    pub crossings: Vec<Crossing>,
}

impl Crossing {
    pub fn turned(&self, by: &Trsf) -> Answer<Crossing> {
        Ok(Crossing {
            c: Arc::new(self.c.transformed(by)?),
            point: self.point.map(|p| p.transformed(by)),
            ..self.clone()
        })
    }
}

impl Source {
    pub fn turned(&self, by: &Trsf) -> Answer<Source> {
        Ok(Source {
            shape: crate::transforms::transformed(&self.shape, by)?,
            grown: self.grown,
            crossings: self
                .crossings
                .iter()
                .map(|x| x.turned(by))
                .collect::<Answer<_>>()?,
        })
    }
}

pub(super) fn face_count(s: &Shape) -> usize {
    Explorer::find(s, ShapeEnum::Face).count()
}

/// The ways to grow a part, in the order they are tried.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(super) enum Way {
    /// No clearance.
    Itself,
    /// With exact roundings, and cut where its faces cross.
    Exact,
    /// With splines for the roundings. Seen along a flat side a round border runs into it without an angle. Splines, a hair
    /// off, can come through where a true torus does not.
    Splines,
    /// With splines for all of the part, if it has a crease tighter than the clearance. The kernel cuts splines against each
    /// other where it does not get through with a tight cylinder.
    All,
    /// With faces that cross left as they are, unless they do at a sharp inner edge. They do no harm where that is not seen,
    /// and elsewhere the sweep mostly gets along with the lines in which they cross. Of a part with more than [`MANY`] faces
    /// and no such edge `Exact` leaves them already, with the lines. This way it goes without these.
    Left,
}

pub(super) fn ways(solid: &Shape, clearance: f64) -> &'static [Way] {
    if clearance <= 0.0 {
        &[Way::Itself]
    } else if face_count(solid) > MANY {
        &[Way::Exact, Way::Left]
    } else {
        &[Way::Exact, Way::Splines, Way::All, Way::Left]
    }
}

/// The part to sweep, grown by `clearance` (mm). None where there is nothing to do this way. It shares nothing with `solid`.
pub(super) fn grown(solid: &Shape, clearance: f64, way: Way) -> Answer<Option<Source>> {
    let solid = crate::context::private_copy(solid)?;
    if way == Way::Itself {
        return Ok(Some(Source {
            shape: solid,
            grown: false,
            crossings: Vec::new(),
        }));
    }
    allow_for(face_count(&solid));
    let grower = Grower::new(&solid, clearance, way == Way::Splines)?;
    match way {
        Way::All if !grower.is_tight() => Ok(None),
        Way::All => {
            let splines = NurbsConvert::new(&solid)?.shape().clone();
            Grower::new(&splines, clearance, false)?.grown(false)
        }
        _ => grower.grown(way == Way::Left),
    }
}

/// Where to look for the crossings of the walls of creases: round each of their faces, as far as two flat walls at that
/// angle need, `room` times. What lies together is one crease.
pub(super) fn room_round(creases: &[(Face, Vec<Vec3>)], by: f64, room: f64) -> Answer<Vec<BndBox>> {
    let mut edges = IndexedMapOfShape::new();
    // Per edge the first face that has it, and per face the first one of its crease.
    let mut first: Vec<usize> = Vec::new();
    let mut crease: Vec<usize> = (0..creases.len()).collect();
    for (i, (face, _)) in creases.iter().enumerate() {
        for edge in Explorer::find(face, ShapeEnum::Edge) {
            occt_parallel::tick();
            let e = edges.add(&edge) - 1;
            if e == first.len() {
                first.push(i);
            }
            let (from, to) = (crease[i], crease[first[e]]);
            if from != to {
                crease
                    .iter_mut()
                    .filter(|c| **c == from)
                    .for_each(|c| *c = to);
            }
        }
    }
    let mut out = Vec::new();
    for (i, (face, _)) in creases.iter().enumerate() {
        let all: Vec<&Vec3> = (creases.iter().zip(&crease))
            .filter(|(_, c)| **c == crease[i])
            .flat_map(|((_, normals), _)| normals)
            .collect();
        // The largest angle between two of them has the smallest cosine.
        let mut least = 1.0f64;
        for (k, a) in all.iter().enumerate() {
            occt_parallel::work::ticks(k / 16 + 1);
            least = all[..k].iter().fold(least, |least, b| least.min(a.dot(b)));
        }
        let half = ((1.0 + least.max(-1.0)) / 2.0).sqrt();
        let mut b = wide_box(face)?;
        b.enlarge(room * by / half.max(FLATTEST));
        out.push(b);
    }
    Ok(out)
}
