//! Where a shape stands that a deliverable has at several places, or that is made from another one somewhere else, and
//! the shape put there to be measured ([`moved_with`]).

use std::collections::{BTreeMap, BTreeSet};

use super::fit::{frames_in, line};
use super::{copies, moves, moves_of, Step};
use crate::assembly::Transform;
use crate::ir::{Design, Shape, ShapeId, ShapeKind};
use crate::units::Quantity;

/// So many copies are put into one measurement.
pub(super) const PLACES: usize = 2048;

/// What puts a shape that is measured by itself somewhere else than where it was built.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
pub(in crate::discharge) enum With {
    /// The moves in this member of a deliverable, which has it in one body with something else.
    Member(ShapeId),
    /// The further copies of this `group` that the deliverable `root` holds: all of them together, as one of the copies
    /// sees the others. The shape is in this `member` of the group, or is it.
    Copies {
        root: ShapeId,
        group: ShapeId,
        member: ShapeId,
    },
    /// This pocket, which the shape is made from: it is moved back to where that was built.
    Pocket(ShapeId),
}

/// Two places with the same key are one: to 1e-9 in the turn and 1e-6 mm.
fn key(at: &Transform) -> [i64; 12] {
    let turn = at.rot.iter().flatten().map(|v| v * 1e9);
    let mut values = turn.chain(at.trans.iter().map(|v| v * 1e6));
    std::array::from_fn(|_| values.next().map_or(0, |v| v.round() as i64))
}

/// Everywhere that this `shape` puts what its inputs have at the places `inside`, each place once.
fn put_by(shape: &Shape, inside: &[&Transform]) -> Option<Vec<Transform>> {
    let copies = crate::tree_walk::copies(shape);
    let count = copies.unwrap_or(1);
    if inside.len().saturating_mul(count) > PLACES + 1 {
        return None;
    }
    let mut seen = BTreeSet::new();
    let mut there = Vec::new();
    for k in 0..count {
        let step = match copies {
            Some(_) => crate::tree_walk::step(shape, k)?,
            None => Transform::IDENTITY,
        };
        let all = inside.iter().map(|at| step.compose(at));
        there.extend(all.filter(|at| seen.insert(key(at))));
    }
    Some(there)
}

/// Everywhere that `root`, which only groups, copies and moves it, has the shape `id`, each place once. `None`: nowhere,
/// at more than [`PLACES`] places beside the first, or where nothing tells.
fn places(design: &Design, root: ShapeId, id: ShapeId) -> Option<Vec<Transform>> {
    let mut known = BTreeMap::from([(id, Some(vec![Transform::IDENTITY]))]);
    // (The inputs of a shape come before it.)
    for shape in design.shapes.get(id.0 + 1..=root.0).unwrap_or_default() {
        let inside = shape.grouped().iter().filter_map(|x| known.get(x));
        let inside: Vec<&Option<Vec<Transform>>> = inside.collect();
        if inside.is_empty() {
            continue;
        }
        let inside: Option<Vec<&Vec<Transform>>> = inside.into_iter().map(Option::as_ref).collect();
        let inside = inside.map(|x| x.into_iter().flatten().collect::<Vec<_>>());
        let here = inside.and_then(|inside| put_by(shape, &inside));
        known.insert(shape.id, here);
    }
    known.remove(&root)?
}

/// Where the deliverable `root` has the further copies of this `group`, which it only copies and puts somewhere: as one
/// of the copies sees the others, each place once. `None` if there are too many of them.
pub(super) fn other_copies(
    design: &Design,
    root: ShapeId,
    group: ShapeId,
) -> Option<Vec<Transform>> {
    let all = places(design, root, group)?;
    let mut others = Vec::new();
    let mut seen = BTreeSet::from([key(&Transform::IDENTITY)]);
    for one in &all {
        let back = one.inverse();
        let seen_from_it = all.iter().map(|other| back.compose(other));
        others.extend(seen_from_it.filter(|at| seen.insert(key(at))));
        if others.len() > PLACES {
            return None;
        }
    }
    Some(others)
}

/// What undoes the moves on the way from the shape `made` down to the `pocket` that it was made from, the first one
/// first. `None` if there are copies on the way.
pub(super) fn way_home(design: &Design, made: ShapeId, pocket: ShapeId) -> Option<Vec<ShapeKind>> {
    let minus = |x: Quantity| Quantity::new(-x.value, x.dim);
    let line = line(design, made, pocket)?;
    let kinds = line
        .iter()
        .filter_map(|id| Some(&design.shapes.get(id.0)?.kind));
    let steps = kinds.filter(|kind| moves(kind) || copies(kind));
    let undone = steps.map(|kind| match *kind {
        ShapeKind::Translate { dx, dy, dz } => Some(ShapeKind::Translate {
            dx: minus(dx),
            dy: minus(dy),
            dz: minus(dz),
        }),
        ShapeKind::Rotate { ax, ay, az, angle } => Some(ShapeKind::Rotate {
            ax,
            ay,
            az,
            angle: minus(angle),
        }),
        ShapeKind::Mirror { .. } => Some(kind.clone()),
        _ => None,
    });
    undone.collect()
}

/// Add the shape `id` once more to the `design`, at this place.
fn put(design: &mut Design, id: ShapeId, at: &Transform) -> Option<ShapeId> {
    let span = design.shapes.get(id.0)?.span;
    let zero = Quantity::ratio(0.0);
    let mut at = *at;
    let mut copy = id;
    // (No turn: a reflection. It is one along x, and a turn after that.)
    if at.axis_angle().is_none() {
        at = at.compose(&Transform::mirror(1.0, 0.0, 0.0)?);
        let kind = ShapeKind::Mirror {
            nx: Quantity::ratio(1.0),
            ny: zero,
            nz: zero,
        };
        copy = design.add_shape(kind, span, vec![copy]);
    }
    let ([x, y, z], angle) = crate::path_frame::axis_angle(&at.rot);
    if angle > 1e-12 {
        let kind = ShapeKind::Rotate {
            ax: Quantity::ratio(x),
            ay: Quantity::ratio(y),
            az: Quantity::ratio(z),
            angle: Quantity::rad(angle),
        };
        copy = design.add_shape(kind, span, vec![copy]);
    }
    let [dx, dy, dz] = at.trans.map(Quantity::mm);
    Some(design.add_shape(ShapeKind::Translate { dx, dy, dz }, span, vec![copy]))
}

/// The `design` with the shape `id` once more, where it is measured `with` something else, and that copy.
pub(in crate::discharge) fn moved_with(
    design: &Design,
    with: With,
    id: ShapeId,
) -> Option<(Design, ShapeId)> {
    let span = design.shapes.get(id.0)?.span;
    let moved_in = |body: ShapeId| {
        let moves = moves_of(&frames_in(design, body).get(&id)?.place)?;
        let kinds = moves.iter().rev().map(|step| {
            let (Step::Move(by) | Step::Connector(by)) = step;
            Some(design.shapes.get(by.0)?.kind.clone())
        });
        kinds.collect::<Option<Vec<ShapeKind>>>()
    };
    let (steps, others) = match with {
        With::Member(body) => (moved_in(body)?, None),
        With::Copies {
            root,
            group,
            member,
        } => (moved_in(member)?, Some(other_copies(design, root, group)?)),
        With::Pocket(pocket) => (way_home(design, id, pocket)?, None),
    };
    let mut moved = design.clone();
    // (The copy is not the assembly.)
    moved.scope_root = crate::history::assembly_root(design);
    let mut copy = id;
    for step in steps {
        copy = moved.add_shape(step, span, vec![copy]);
    }
    if let Some(others) = others {
        let others = others.iter().map(|at| put(&mut moved, copy, at));
        let others = others.collect::<Option<Vec<ShapeId>>>()?;
        let all = moved.add_shape(ShapeKind::Union, span, others);
        // (Below a `move` no connector places the members of a union.)
        copy = put(&mut moved, all, &Transform::IDENTITY)?;
    }
    Some((moved, copy))
}
