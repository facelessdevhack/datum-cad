//! A pocket and the part that it is made for (`pocket_to_fit`, `insertion_bevel`): both are measured as the
//! deliverable makes them and where it puts them. Only a part that it does not have is seated in the pocket
//! ([`super::seat_parts`]).

use std::borrow::Cow;
use std::collections::{BTreeMap, BTreeSet};

use super::places::{other_copies, way_home, With};
use super::{
    copies, deliverable_frames, has_loose_members, is_connected, leaf_members, made_from, moves,
    ways_in, At, Frame, Frames, Held, Kept, NotHeld, Piece, Root, Stand, Sure, Told,
};
use crate::ir::{CompareOp, Design, Metric, ObligationPredicate, Shape, ShapeId, ShapeKind};

/// Whether the shape is what became of its first input and of nothing else: that is cut, rounded or hollowed out,
/// put somewhere else or copied.
fn alters(kind: &ShapeKind) -> bool {
    moves(kind)
        || copies(kind)
        || matches!(
            kind,
            ShapeKind::Cut
                | ShapeKind::CutOpt
                | ShapeKind::Intersect
                | ShapeKind::BoreHole { .. }
                | ShapeKind::Shell { .. }
                | ShapeKind::Fillet { .. }
                | ShapeKind::FilletIn { .. }
                | ShapeKind::FilletEdges { .. }
                | ShapeKind::Chamfer { .. }
                | ShapeKind::ChamferIn { .. }
                | ShapeKind::ChamferEdges { .. }
                | ShapeKind::PocketToFit { .. }
                | ShapeKind::InsertionBevel { .. }
                | ShapeKind::InsertionChannel { .. }
        )
}

/// From the `member` of a deliverable down to the shape `id`, where it is what became of that and of nothing else
/// ([`alters`]).
pub(super) fn line(design: &Design, member: ShapeId, id: ShapeId) -> Option<Vec<ShapeId>> {
    let mut line = vec![member];
    let mut at = member;
    while at != id {
        let shape = design.shapes.get(at.0)?;
        // (The inputs of a shape come before it, so this ends.)
        let input = shape.inputs.first().filter(|input| **input < at);
        at = *input.filter(|_| alters(&shape.kind))?;
        line.push(at);
    }
    Some(line)
}

/// How many of the shape `id` there are in the `member`, which is what became of it.
fn count_in(design: &Design, member: ShapeId, id: ShapeId) -> usize {
    let line = line(design, member, id).unwrap_or_default();
    let shapes = line.iter().filter_map(|at| design.shapes.get(at.0));
    let counts = shapes.map(|shape| match &shape.kind {
        ShapeKind::LinearPattern { count, .. } | ShapeKind::CircularPattern { count, .. } => {
            count.value.max(1.0) as usize
        }
        _ => 1,
    });
    counts.fold(1, usize::saturating_mul)
}

/// Whether the `member` has material of the shape `id`, or of what is made from it.
pub(super) fn is_material_of(design: &Design, member: ShapeId, id: ShapeId) -> bool {
    let mut open = vec![member];
    let mut seen = BTreeSet::new();
    while let Some(at) = open.pop() {
        if at == id {
            return true;
        }
        if let Some(shape) = design.shapes.get(at.0).filter(|_| seen.insert(at)) {
            let cut = matches!(shape.kind, ShapeKind::Cut | ShapeKind::CutOpt);
            let inputs = made_from(shape).iter();
            open.extend(inputs.take(if cut { 1 } else { usize::MAX }));
        }
    }
    false
}

/// The members of a `group` that have material of one of these shapes.
fn members_with(design: &Design, group: ShapeId, of: &[ShapeId]) -> BTreeSet<ShapeId> {
    let has = |member: &ShapeId| of.iter().any(|&id| is_material_of(design, *member, id));
    let members = leaf_members(design, group).into_iter();
    members.filter(has).collect()
}

/// The innermost group of the deliverable `root` that has all there is of these shapes: itself, or what it only puts
/// somewhere else, or copies, as a whole. Inside of that they stand to each other as in the deliverable.
fn group_with(design: &Design, root: ShapeId, of: &[ShapeId]) -> ShapeId {
    let inside = |member: ShapeId| {
        let mut at = member;
        while let Some(&[input]) = design.shapes.get(at.0).map(Shape::grouped) {
            at = input;
        }
        at
    };
    let mut group = root;
    loop {
        let members = members_with(design, group, of).into_iter();
        let insides: BTreeSet<ShapeId> = members.map(inside).collect();
        // (The inputs of a shape come before it, so this ends.)
        match insides.first() {
            Some(&one) if insides.len() == 1 && one < group => group = one,
            _ => return group,
        }
    }
}

/// How the `member` by itself holds what it is made from, where nothing is placed by a connector.
pub(super) fn frames_in(design: &Design, member: ShapeId) -> Frames {
    let root = Root {
        shape: member,
        connected: BTreeSet::new(),
        screws: Vec::new(),
    };
    deliverable_frames(design, std::iter::once(&root), &[])
}

/// Whether a further copy of the part can violate the claim: one that is too near, or has too much in common. (That a
/// part is near enough is said of its own pocket.)
fn is_of_all_copies(pred: &ObligationPredicate) -> bool {
    match pred.metric {
        Metric::Clearance => !matches!(pred.op, CompareOp::Le | CompareOp::Lt),
        _ => !matches!(pred.op, CompareOp::Ge | CompareOp::Gt),
    }
}

impl Held {
    /// What is measured of a pocket and its part in a deliverable that has the pocket (`None`: it does not).
    pub(super) fn fit_in(
        &self,
        design: &Design,
        root: Option<ShapeId>,
        frames: &Frames,
        fit @ (pocket, part): (ShapeId, ShapeId),
        pred: &ObligationPredicate,
    ) -> Option<Result<Told, NotHeld>> {
        self.frame(frames, pocket)?;
        let root = self.root(root).next()?;
        let there = self.frame(frames, part);
        if there.is_none_or(|x| x.seat.is_some() || !x.is_material()) {
            return Some(Ok(self.seated(design, root.shape, fit)));
        }
        let group = Root {
            shape: group_with(design, root.shape, &[pocket, part]),
            connected: root.connected.clone(),
            screws: Vec::new(),
        };
        let frames = &deliverable_frames(design, std::iter::once(&group), &[]);
        let told = || {
            let mut stand = Vec::new();
            let (mut sure, mut pairs) = (Sure::Exactly, 1);
            for of in [pocket, part] {
                let members = members_with(design, group.shape, &[of]);
                for &member in &members {
                    let several = members.len() > 1;
                    let mut there =
                        self.in_member(design, (&group, frames), (member, several), of)?;
                    if of == pocket && there.kept != Kept::Whole {
                        there.kept = Kept::Whole;
                        sure = Sure::AsItWas(of);
                    }
                    stand.push(there);
                }
                let count: usize = members.iter().map(|&x| count_in(design, x, of)).sum();
                pairs = count.saturating_mul(pairs);
                if count > 1 {
                    sure = Sure::ForAll(of, pairs);
                }
            }
            if is_of_all_copies(pred) {
                let others = self.further_copies(design, (root.shape, &group), fit, &mut stand)?;
                if others > 0 && pred.op != CompareOp::Eq {
                    sure = Sure::ForAll(part, pairs.saturating_mul(1 + others));
                }
            }
            let told = self.together(design, Some(root.shape), &stand)?;
            Ok(Told {
                sure: match told.sure {
                    Sure::Exactly => sure,
                    less => less,
                },
                ..told
            })
        };
        Some(told())
    }

    /// Add to how a pocket and its part `stand` in the `group` that has all there is of them what the further copies of
    /// the group in the deliverable `root` have of the part: at so many places. (Any two copies stand to each other as
    /// one of these does to the group.)
    fn further_copies(
        &self,
        design: &Design,
        (root, group): (ShapeId, &Root),
        (pocket, part): (ShapeId, ShapeId),
        stand: &mut Vec<Stand<'_>>,
    ) -> Result<usize, NotHeld> {
        let others = other_copies(design, root, group.shape).ok_or(NotHeld::Copies(pocket))?;
        if others.is_empty() {
            return Ok(0);
        }
        // They are all lowered by themselves, so nothing may be put somewhere else by a connector.
        for there in stand.iter_mut().filter(|_| !self.built) {
            let shape = there.piece.shape;
            let is_set = group.connected.contains(&shape) || is_connected(&there.place);
            if is_set || has_loose_members(design, shape) {
                return Err(NotHeld::Piece(there.piece.of));
            }
            if there.piece.at == At::Placed {
                there.piece.at = At::Built;
            }
        }
        let further = stand.iter().filter(|there| there.piece.of == part);
        let further: Vec<Stand<'_>> = further
            .map(|there| {
                let member = match there.piece.at {
                    At::With(With::Member(member)) => member,
                    _ => there.piece.shape,
                };
                let with = With::Copies {
                    root,
                    group: group.shape,
                    member,
                };
                Stand {
                    piece: Piece {
                        at: At::With(with),
                        ..there.piece
                    },
                    place: there.place.clone(),
                    ..*there
                }
            })
            .collect();
        stand.extend(further);
        Ok(others.len())
    }

    /// How the shape `of` a fit stands in this `member` (one of `several` that have material of it) of a `group` with
    /// these `frames`: as what became of it, or, in one body with something else, by itself where the moves in the body
    /// put it.
    fn in_member<'f>(
        &'f self,
        design: &Design,
        (group, frames): (&Root, &'f Frames),
        (member, several): (ShapeId, bool),
        of: ShapeId,
    ) -> Result<Stand<'f>, NotHeld> {
        if line(design, member, of).is_some() {
            return self.stand(design, frames, member, of);
        }
        let body = Root {
            shape: member,
            connected: group.connected.clone(),
            screws: Vec::new(),
        };
        // (All there are of it in the body, and not the one that its name means.)
        let ways = ways_in(design, &body, &[]).remove(&of).unwrap_or_default();
        let frame = Frame::all(ways.iter().filter(|way| way.is_material()));
        let frame = frame.ok_or(NotHeld::NotAsItIs(of))?;
        let is_part = !design.shapes.get(of.0).is_some_and(|shape| {
            matches!(
                shape.kind,
                ShapeKind::PocketToFit { .. } | ShapeKind::InsertionBevel { .. }
            )
        });
        if is_part && frame.kept == Kept::Changed {
            return Err(NotHeld::NotAsItIs(of));
        }
        if frame.place.is_none() {
            return Err(NotHeld::Apart);
        }
        let is_set = group.connected.contains(&member) || is_connected(&frame.place);
        match frames.get(&of) {
            // (Nothing says here where connectors put the members one by one.)
            Some(_) if is_set && several => Err(NotHeld::Apart),
            Some(frame) if is_set => Ok(self.held(design, frame, of, of)),
            _ => Ok(Stand {
                piece: Piece {
                    of,
                    shape: of,
                    at: At::With(With::Member(member)),
                },
                kept: frame.kept,
                place: Cow::Owned(Some(Vec::new())),
                member: false,
                loose: !self.built,
            }),
        }
    }

    /// The part in the pocket that it is made for, as what the deliverable `root` makes of that before it puts it
    /// somewhere else.
    pub(super) fn seated(
        &self,
        design: &Design,
        root: ShapeId,
        (fit, part): (ShapeId, ShapeId),
    ) -> Told {
        let is_move = |id: ShapeId| {
            let kind = design.shapes.get(id.0).map(|shape| &shape.kind);
            kind.is_some_and(|kind| moves(kind) || copies(kind))
        };
        let seated = At::Seated(fit);
        // What it is, where that is measured, and whether that is all.
        let as_built = |member: ShapeId| match line(design, member, fit) {
            Some(line) => {
                let made = line.iter().copied().find(|id| !is_move(*id));
                let made = made.unwrap_or(fit);
                let at_home = line.iter().rev().take_while(|id| !is_move(**id));
                let own = at_home.last().copied().unwrap_or(fit);
                let at = if own == fit { seated } else { At::Built };
                match way_home(design, made, fit) {
                    Some(_) if own != made => (made, At::With(With::Pocket(fit)), true),
                    _ => (own, at, own == made),
                }
            }
            None => {
                let frame = frames_in(design, member).get(&fit).map(|x| x.kept);
                (fit, seated, frame == Some(Kept::Whole))
            }
        };
        let group = group_with(design, root, &[fit]);
        let members = members_with(design, group, &[fit]).into_iter();
        let mut pockets: BTreeSet<(ShapeId, At, bool)> = members.map(as_built).collect();
        if pockets.is_empty() {
            pockets.insert((fit, seated, true));
        }
        let sure = match pockets.first() {
            Some(_) if pockets.len() > 1 => Sure::ForAll(fit, pockets.len()),
            Some((.., false)) => Sure::AsItWas(fit),
            _ => Sure::Exactly,
        };
        let pockets = pockets.into_iter().map(|(shape, at, _)| (shape, at));
        let pockets: BTreeSet<(ShapeId, At)> = pockets.collect();
        let pockets = pockets.into_iter();
        let pockets = pockets.map(|(shape, at)| Piece { of: fit, shape, at });
        let part = Piece {
            of: part,
            shape: part,
            at: seated,
        };
        Told {
            root: None,
            sure,
            apart: false,
            infill: BTreeMap::new(),
            references: BTreeSet::new(),
            pieces: pockets.chain([part]).collect(),
        }
    }
}
