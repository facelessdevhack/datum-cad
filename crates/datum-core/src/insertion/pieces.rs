//! Pieces of a body that has no collision mesh.
//!
//! A bought plate with hundreds of holes has none as soon as the mesher cannot follow one of its
//! faces closely enough. The kernel then measures the whole of it at every sample, and cutting it
//! down to what one sweep can meet takes long as well. A piece cut out once serves every sweep in the
//! same place, and mostly has a mesh.
//!
//! Only a body that is all solid is measured by what is cut out of it. Beside a loose sheet or a free
//! shell a cut leaves out what the kernel cannot measure on the whole, and a verdict must not come
//! from that.

use std::collections::BTreeMap;
use std::sync::{Arc, Mutex};

use super::Handle;
use crate::geom::{BBox, GeometryBackend};

/// How far (mm) a piece reaches past what the first sweep there needs, for the next ones.
const MORE_MM: f64 = 30.0;

/// A body in the space of a box: `None` where nothing of it is there.
type Piece = (BBox, Option<Handle>);

/// The pieces cut so far, by the body they are of (`None`: it is not all solid), and the solids of the bodies that
/// were asked for those.
#[derive(Clone, Default)]
pub(super) struct Pieces(
    Arc<Mutex<BTreeMap<Handle, Option<Vec<Piece>>>>>,
    Arc<Mutex<BTreeMap<Handle, Solids>>>,
);

/// Solids, each with its box.
type Solids = Vec<(Handle, BBox)>;

impl Pieces {
    /// The solids of a `body` without a mesh, which mostly have one, and whose boxes say what is nowhere near.
    /// None: it is one solid, or not all of it is, or it has a mesh as a whole.
    pub(super) fn solids(&self, backend: &mut impl GeometryBackend, body: Handle) -> Solids {
        if let Some(known) = self.1.lock().ok().and_then(|all| all.get(&body).cloned()) {
            return known;
        }
        let whole = backend.collision_mesh(body).is_some() || !backend.all_solid(body);
        let solids = match whole {
            true => Vec::new(),
            false => backend.solids_of(body).unwrap_or_default(),
        };
        let boxed = solids
            .iter()
            .map(|&h| Some((h, crate::assembly_collision::member_box(backend, h)?)));
        let boxed: Option<Solids> = boxed.collect();
        let solids = boxed.filter(|all| all.len() > 1).unwrap_or_default();
        if let Ok(mut all) = self.1.lock() {
            all.insert(body, solids.clone());
        }
        solids
    }

    /// The pieces of `body` that were cut out so far.
    pub(super) fn known(&self, backend: &mut impl GeometryBackend, body: Handle) -> Vec<Handle> {
        let all = self.0.lock();
        let of = all.ok().and_then(|all| all.get(&body).cloned().flatten());
        let of = of.unwrap_or_default().into_iter();
        // (One made between two marks of the arena may be gone.)
        let of = of.filter_map(|(_, piece)| piece);
        of.filter(|&h| backend.measure_bbox(h).is_ok()).collect()
    }

    /// What of `body` (within `bounds`) is in the box `space`, and maybe some more of it: a body
    /// that stays all inside `space` has the same volume in common with it as with the whole.
    /// `None`: that is not much less than the whole, or it could not be cut.
    pub(super) fn within(
        &self,
        backend: &mut impl GeometryBackend,
        body: Handle,
        bounds: &BBox,
        space: &BBox,
    ) -> Option<Option<Handle>> {
        let needed = common(space, bounds, 0.0);
        let mut all = self.0.lock().ok()?;
        let known = all.entry(body);
        let pieces = known.or_insert_with(|| backend.all_solid(body).then(Vec::new));
        let pieces = pieces.as_mut()?;
        // (One made between two marks of the arena may be gone.)
        pieces.retain(|(_, piece)| piece.is_none_or(|h| backend.measure_bbox(h).is_ok()));
        let holds =
            |b: &BBox| (0..3).all(|k| b.min[k] <= needed.min[k] && needed.max[k] <= b.max[k]);
        if let Some((_, piece)) = pieces.iter().find(|(b, _)| holds(b)) {
            return Some(*piece);
        }
        let region = common(space, bounds, MORE_MM);
        if volume(bounds) <= 4.0 * volume(&region) {
            return None;
        }
        let [dx, dy, dz] = std::array::from_fn(|k| region.max[k] - region.min[k]);
        let tool = backend.box3(dx, dy, dz).ok()?;
        let [x, y, z] = region.min;
        let tool = backend.translate(tool, x, y, z).ok()?;
        let cut = backend.intersect(body, tool).ok()?;
        let piece = match backend.measure_bbox(cut) {
            Ok(b) if (0..3).all(|k| b.min[k].is_finite() && b.max[k] >= b.min[k]) => Some(cut),
            _ if backend.volume(cut).is_ok_and(|v| v == 0.0) => None,
            _ => return None,
        };
        pieces.push((region, piece));
        Some(piece)
    }
}

/// What the boxes have in common, `a` grown by `more` first.
pub(super) fn common(a: &BBox, b: &BBox, more: f64) -> BBox {
    BBox {
        min: std::array::from_fn(|k| (a.min[k] - more).max(b.min[k])),
        max: std::array::from_fn(|k| (a.max[k] + more).min(b.max[k])),
    }
}

pub(super) fn volume(b: &BBox) -> f64 {
    (0..3).map(|k| (b.max[k] - b.min[k]).max(0.0)).product()
}

#[cfg(test)]
mod tests {
    use super::*;

    // Value: protects=a body that has no collision mesh is measured by what of it is where a sweep
    // goes: the piece holds all of it there, serves the next sweep beside, and is none where a
    // sweep goes all over the body; fails_when=material in the way is left out of a piece (a part goes
    // through it); why_new=such a body was measured whole or cut for every sweep;
    // seam=GeometryBackend, on boxes; no_claim=the kernel's booleans
    #[test]
    fn a_piece_holds_what_is_in_the_way() {
        let mut backend = crate::spring_mount::Boxes::default();
        let body = backend.box3(400.0, 400.0, 10.0).expect("a box");
        let bounds = backend.measure_bbox(body).expect("its box");
        let space = |x: f64, z: f64| BBox {
            min: [x, 100.0, z],
            max: [x + 5.0, 105.0, z + 40.0],
        };
        let pieces = Pieces::default();
        let mut at = |s: &BBox| pieces.within(&mut backend, body, &bounds, s);
        let first = at(&space(50.0, -5.0)).expect("a piece").expect("material");
        assert_eq!(at(&space(55.0, -5.0)), Some(Some(first)), "used again");
        assert_ne!(at(&space(200.0, -5.0)), Some(Some(first)), "somewhere else");
        assert_eq!(at(&bounds), None, "all of it");
        let piece = backend.measure_bbox(first).expect("its box");
        assert_eq!(
            (piece.min, piece.max),
            ([20.0, 70.0, 0.0], [85.0, 135.0, 10.0])
        );
    }
}
