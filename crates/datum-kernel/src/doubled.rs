//! Walls without thickness: two faces of one solid that lie on each other, back to back.
//!
//! A mesh may close a hole with the floor of the hole on the outside of the body. Such a wall bounds nothing, and a boolean
//! crosses the faces of one operand with those of the others only, never with each other: who comes through the wall would
//! meet one face or two, as the edges happen to lie. So the part that both faces have is taken out of them first.

use occt_bop::bopalgo::{Builder as Cutter, BuilderSolid};
use occt_bop::shape_ext::ShapeKey;
use occt_bop::tools::is_split_to_reverse;
use occt_brepadaptor::BRepAdaptorSurface;
use occt_geom::SurfaceType;
use occt_gp::XYZ;
use occt_inttools::Context;
use occt_parallel::work;
use occt_topo::brep::tool::pnt;
use occt_topo::{Explorer, Face, IndexedMapOfShape, Orientation, Shape, ShapeEnum, Vertex};

use crate::context::private_copy;
use crate::error::Answer;
use crate::volumes::volume_of;

/// How far apart two walls are one: what the kernel takes for one place.
const ONE_PLACE: f64 = 1e-7;

pub(crate) const INSEPARABLE_WALLS: &str =
    "two of its walls lie on each other, and the body without them cannot be made";

/// A plane face: the direction out of the body, how far out it is from the origin, and the box around it.
struct Wall {
    out: XYZ,
    at: f64,
    lo: [f64; 3],
    hi: [f64; 3],
}

impl Wall {
    fn of(face: &Face) -> Answer<Option<Wall>> {
        let surface = BRepAdaptorSurface::new(face, false)?;
        if surface.get_type() != SurfaceType::Plane {
            return Ok(None);
        }
        let place = *surface.plane()?.position();
        let is_turned = (face.as_shape().orientation() == Orientation::Reversed) == place.direct();
        let out = place.direction().xyz() * if is_turned { -1.0 } else { 1.0 };
        let (mut lo, mut hi) = ([f64::MAX; 3], [f64::MIN; 3]);
        for v in Explorer::find(face.as_shape(), ShapeEnum::Vertex) {
            work::tick();
            let p = pnt(&Vertex::from_shape_unchecked(v)).xyz();
            for (k, x) in [p.x(), p.y(), p.z()].into_iter().enumerate() {
                (lo[k], hi[k]) = (lo[k].min(x), hi[k].max(x));
            }
        }
        let at = out.dot(place.location().xyz());
        Ok(Some(Wall { out, at, lo, hi }))
    }

    /// Whether the two may lie on each other, back to back. (That their boxes meet does not say that they do.)
    fn may_lie_on(&self, other: &Wall) -> bool {
        let meet = |k: usize| {
            self.lo[k] <= other.hi[k] + ONE_PLACE && other.lo[k] <= self.hi[k] + ONE_PLACE
        };
        self.out.dot(other.out) < 0.0
            && self.out.crossed(other.out).modulus() < ONE_PLACE
            && (self.at + other.at).abs() < ONE_PLACE
            && (0..3).all(meet)
    }
}

fn has_doubled(faces: &[Shape]) -> Answer<bool> {
    let mut walls = Vec::with_capacity(faces.len());
    for face in faces {
        work::tick();
        walls.extend(Wall::of(&Face::from_shape_unchecked(face.clone()))?);
    }
    // (Two that lie on each other are as far from the origin, one with the other sign.)
    walls.sort_by(|a, b| a.at.abs().total_cmp(&b.at.abs()));
    for (k, wall) in walls.iter().enumerate() {
        let near = |w: &&Wall| w.at.abs() - wall.at.abs() < ONE_PLACE;
        for other in walls[k + 1..].iter().take_while(near) {
            work::tick();
            if wall.may_lie_on(other) {
                return Ok(true);
            }
        }
    }
    Ok(false)
}

/// `solid` without its walls without thickness; several solids where only such a wall holds them together. Or why there is
/// none.
pub(crate) fn without_doubled_walls(solid: Shape) -> Answer<Result<Vec<Shape>, &'static str>> {
    let faces: Vec<Shape> = Explorer::find(&solid, ShapeEnum::Face).collect();
    if !has_doubled(&faces)? {
        return Ok(Ok(vec![solid]));
    }
    // (Of a copy: a boolean writes the lines that an edge lacks on a plane into the edge.)
    let solid = private_copy(&solid)?;
    let faces: Vec<Shape> = Explorer::find(&solid, ShapeEnum::Face).collect();
    let mut cutter = Cutter::new();
    cutter.set_arguments(faces.clone());
    cutter.perform();
    if cutter.has_errors() {
        return Ok(Err(INSEPARABLE_WALLS));
    }
    // The pieces of all faces, each turned as its face, and how often each one is there from either side.
    let mut context = Context::new();
    let mut pieces: Vec<(Shape, usize)> = Vec::new();
    let mut known = IndexedMapOfShape::new();
    let mut sides: Vec<[usize; 2]> = Vec::new();
    for face in &faces {
        let whole = [face.clone()];
        let cut = cutter.images().get(&ShapeKey(face.clone()));
        for piece in cut.map_or(&whole[..], Vec::as_slice) {
            work::tick();
            let one = cutter.shapes_sd().get(&ShapeKey(piece.clone()));
            let mut piece = one.unwrap_or(piece).oriented(Orientation::Forward);
            if is_split_to_reverse(&piece, face, &mut context).0 {
                piece.reverse();
            }
            let side = usize::from(piece.orientation() == Orientation::Reversed);
            let one = known.add(&piece) - 1;
            sides.resize(known.extent(), [0; 2]);
            sides[one][side] += 1;
            pieces.push((piece, one));
        }
    }
    let before = pieces.len();
    pieces.retain(|(_, one)| sides[*one].contains(&0));
    if pieces.len() == before {
        return Ok(Ok(vec![solid]));
    }
    let mut maker = BuilderSolid::new();
    maker.set_shapes(pieces.into_iter().map(|(piece, _)| piece).collect());
    maker.perform();
    let mut volume = 0.0;
    for one in maker.areas() {
        volume += volume_of(one)?;
    }
    let was = volume_of(&solid)?;
    // Such a wall holds nothing.
    if maker.has_errors() || (volume - was).abs() > 1e-9 * was {
        return Ok(Err(INSEPARABLE_WALLS));
    }
    Ok(Ok(maker.areas().to_vec()))
}
