//! What of a design is bought, not made: what a `reference(…)` marks, and an import.
//!
//! That is no property of a shape but of an OCCURRENCE of it. The same box may stand in a group that is marked and,
//! moved, in a part that the design makes. So the answer lies on the way from what is emitted down to the body: a
//! mark on that way buys all that is below it, wherever the group is moved. Everybody who looks into a part follows
//! that [`Way`] (mostly through [`occurrences`]); [`Design::is_reference`] and [`Design::is_environment`] are asked
//! of the members of an assembly only, never of a shape that was found inside of one.

use std::collections::BTreeSet;

use crate::ir::{Design, Shape, ShapeId, ShapeKind};

/// What was passed on the way from what is emitted to a shape.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
pub(crate) struct Way {
    pub bought: bool,
    /// Whether an import counts as bought here. (What a mirror or a pattern makes of one is another part.)
    pub imports: bool,
    /// Only `union`s so far: what comes next is a member of the assembly, or a group of members.
    pub outside: bool,
}

impl Way {
    /// The way to a member of an assembly, or to the assembly itself.
    pub fn to_a_member(imports: bool) -> Self {
        Way {
            bought: false,
            imports,
            outside: true,
        }
    }

    /// The way on to what `shape` is made from.
    pub fn through(self, design: &Design, shape: &Shape) -> Self {
        let by_group = self.outside && design.bought_by_group.contains(&shape.id);
        let import = self.imports && matches!(shape.kind, ShapeKind::ImportedSolid { .. });
        Way {
            bought: self.bought || by_group || import || design.references.contains(&shape.id),
            imports: self.imports && !makes_another(&shape.kind),
            outside: self.outside && matches!(shape.kind, ShapeKind::Union),
        }
    }

    /// Whether all of `shape`, found on this way, is bought.
    pub fn buys(self, design: &Design, shape: ShapeId) -> bool {
        occurrences(design, &[shape], self).all(|found| found.bought)
    }
}

/// Whether a step of this `kind` makes another part of a part, and does not only move it.
pub(crate) fn makes_another(kind: &ShapeKind) -> bool {
    matches!(
        kind,
        ShapeKind::Mirror { .. }
            | ShapeKind::LinearPattern { .. }
            | ShapeKind::CircularPattern { .. }
    )
}

/// A body where it stands, or a group that is bought as a whole there.
pub(crate) struct Occurrence {
    pub shape: ShapeId,
    pub bought: bool,
}

/// All that the shapes `of`, found on this `way`, are put together from, in the order of the source. (A shape
/// that is there twice on the same kind of way is told once.)
pub(crate) fn occurrences<'d>(
    design: &'d Design,
    of: &[ShapeId],
    way: Way,
) -> impl Iterator<Item = Occurrence> + 'd {
    let mut open: Vec<(ShapeId, Way)> = of.iter().rev().map(|&shape| (shape, way)).collect();
    let mut seen = BTreeSet::new();
    std::iter::from_fn(move || {
        while let Some((id, way)) = open.pop() {
            if !seen.insert((id, way)) {
                continue;
            }
            let Some(shape) = design.shapes.get(id.0) else {
                let bought = false;
                return Some(Occurrence { shape: id, bought });
            };
            let way = way.through(design, shape);
            if way.bought || shape.grouped().is_empty() {
                let bought = way.bought;
                return Some(Occurrence { shape: id, bought });
            }
            open.extend(shape.grouped().iter().rev().map(|&input| (input, way)));
        }
        None
    })
}
