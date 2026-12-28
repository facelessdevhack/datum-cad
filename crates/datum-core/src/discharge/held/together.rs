//! Where the deliverables have all members of one body: every group in them that has all of these counts, with the
//! places that they have there, and not only a group that lists them side by side.

use std::collections::{BTreeMap, BTreeSet};

use super::{
    leaves_of, made_from, made_from_another, sure, ways_in, Frame, Frames, Held, Kept, NotHeld,
    Root, Stand, Sure, Told,
};
use crate::assembly::unions_of;
use crate::discharge::bodies;
use crate::ir::{Design, ObligationPredicate, ShapeId};

/// All members of a body in one place of a deliverable.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(in crate::discharge) struct Together {
    /// The deliverable.
    pub root: ShapeId,
    pub stand: Beside,
    /// What a measurement of them there is sure of.
    sure: Sure,
}

/// How the members of a body stand to each other.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(in crate::discharge) enum Beside {
    /// As they were built.
    Built,
    /// Where the lowering of the deliverable puts its members.
    Placed,
    /// In the seats that they have in this group.
    Seated(ShapeId),
    /// Nothing says how: they are in different groups inside one another, or are moved differently.
    Unknown,
}

/// The one of the places of a body that is measured alone ([`Told::only`]): this one of those in this deliverable.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(in crate::discharge) struct Only {
    root: ShapeId,
    index: usize,
}

impl Only {
    /// Of the places of a body the one that is meant. (A body that has fewer of them there has its last one.)
    pub fn of(self, places: &[Together]) -> Option<Together> {
        let there = places.iter().filter(|place| place.root == self.root);
        there.take(self.index + 1).last().copied()
    }
}

/// The deliverables that can be built, one by one, and their frames.
pub(in crate::discharge) type Each<'e, 'f> = &'e [(Option<ShapeId>, &'f Frames)];

/// The shapes with these `frames` that have all of the `members`, but no input that has. What is made of one of the
/// `leaves` has nothing of another one, and only what `counts` is looked at.
fn closest(
    design: &Design,
    frames: &Frames,
    (members, leaves): (&[ShapeId], &BTreeSet<ShapeId>),
    counts: impl Fn(&Frame) -> bool,
) -> Vec<ShapeId> {
    let there: Vec<(ShapeId, &[ShapeId])> = (frames.iter())
        .filter(|(_, frame)| counts(frame))
        .filter_map(|(&id, _)| Some((id, made_from(design.shapes.get(id.0)?))))
        .collect();
    let mut has: BTreeMap<ShapeId, usize> = BTreeMap::new();
    for member in members {
        let mut with = BTreeSet::from([*member]);
        // (The inputs of a shape come before it.)
        for (id, inputs) in &there {
            if !leaves.contains(id) && inputs.iter().any(|input| with.contains(input)) {
                with.insert(*id);
            }
        }
        for id in with {
            *has.entry(id).or_default() += 1;
        }
    }
    let all = |id: &ShapeId| has.get(id) == Some(&members.len());
    let closest = there.iter().filter(|(id, _)| all(id));
    let closest = closest.filter(|(_, inputs)| !inputs.iter().any(all));
    closest.map(|(id, _)| *id).collect()
}

impl Held {
    /// Every place where `each` of the deliverables has all of the `members`, two or more, of one body of the operand.
    /// (One that has some of them, or one of them only rounded or hollowed out, says nothing here.)
    pub fn places_of(
        &self,
        design: &Design,
        each: Each<'_, '_>,
        pred: &ObligationPredicate,
        members: &[ShapeId],
    ) -> Vec<Together> {
        let mut places = Vec::new();
        for (root, frames) in each {
            let Some(root) = self.root(*root).next() else {
                continue;
            };
            let frames = &*self.beside(design, std::iter::once(root), frames, pred);
            if let Ok(stand) = self.all_stand(design, (root, frames), pred, members) {
                self.places_in(design, (root, frames), pred, (members, &stand), &mut places);
            }
        }
        places
    }

    /// How each of these `pieces` of the operand stands in a deliverable that has all of them.
    fn all_stand<'f>(
        &'f self,
        design: &Design,
        (root, frames): (&Root, &'f Frames),
        pred: &ObligationPredicate,
        pieces: &[ShapeId],
    ) -> Result<Vec<Stand<'f>>, NotHeld> {
        let there = (Some(root.shape), frames);
        let pieces = pieces.iter();
        pieces
            .map(|&piece| self.emitted(design, there, pred, (piece, pred.a)))
            .collect()
    }

    /// [`Self::places_of`] in one deliverable, where the members `stand` like this.
    fn places_in(
        &self,
        design: &Design,
        (root, frames): (&Root, &Frames),
        pred: &ObligationPredicate,
        (members, stand): (&[ShapeId], &[Stand<'_>]),
        places: &mut Vec<Together>,
    ) {
        // (The volume of a hole is that of its tool. A tool says nothing of what is made.)
        let is_hole = !members.iter().any(|&member| self.is_material(member));
        let counts = |frame: &Frame| match frame.kept {
            Kept::Whole | Kept::Part => true,
            Kept::Tool => is_hole,
            Kept::Changed | Kept::ChangedTool => false,
        };
        let leaves = leaves_of(design, pred);
        let but = made_from_another(design, &leaves);
        let unions = unions_of(design, root.shape);
        let mut found = false;
        for id in closest(design, frames, (members, &leaves), counts) {
            // (The members of the assembly are placed one by one, whatever unions they are in.)
            let placed = unions.contains(&id);
            let group = match placed {
                true => root.shape,
                false => id,
            };
            let ways = match placed {
                true => ways_in(design, root, &but),
                false => ways_in(design, &Root::alone(group), &but),
            };
            let of = |member: &ShapeId| {
                let ways = ways.get(member).into_iter().flatten();
                ways.filter(|way| counts(way) && way.seat.is_none())
            };
            if members.iter().any(|member| of(member).next().is_none()) {
                continue;
            }
            found = true;
            let sure = |kept: Kept| match kept == Kept::Part || frames[&id].kept == Kept::Part {
                true => Sure::ForLess(pred.a),
                false => Sure::Exactly,
            };
            // (The same deliverable may be emitted twice.)
            let mut add = |stand, kept| {
                let place = Together {
                    root: root.shape,
                    stand,
                    sure: sure(kept),
                };
                if !places.contains(&place) {
                    places.push(place);
                }
            };
            let shape = design.shapes.get(group.0);
            let parts = shape.map_or_else(Vec::new, |x| crate::seating::parts_of_group(design, x));
            let is_seated = |x: &ShapeId| {
                let mut seats = parts.iter().filter_map(|part| design.seated.get(part));
                seats.any(|part| part == x)
            };
            let listed = |x: &ShapeId| parts.contains(x) || is_seated(x);
            let listed = members.iter().all(listed);
            let seated = !placed && members.iter().any(is_seated);
            if listed {
                add(
                    match placed {
                        true => Beside::Placed,
                        false => Beside::Seated(group),
                    },
                    Kept::Whole,
                );
            }
            // (Where the same steps are above all of them, they stand to each other as they were built.)
            let together = of(&members[0]).find_map(|first| {
                let place = first.place.as_ref()?;
                let there = |x| of(x).find(|way| way.place.as_ref() == Some(place));
                let there: Option<Vec<&Frame>> = members.iter().map(there).collect();
                there
            });
            match together {
                Some(there) if !listed || seated => {
                    let part = there.iter().find(|way| way.kept == Kept::Part);
                    add(Beside::Built, part.map_or(Kept::Whole, |way| way.kept));
                }
                None if !listed => add(Beside::Unknown, Kept::Whole),
                _ => {}
            }
        }
        if !found {
            // (Such as slices of the parts, which are in no deliverable themselves.)
            let first = &stand[0].place;
            let is_built = first.is_some() && stand.iter().all(|s| s.place == *first);
            places.push(Together {
                root: root.shape,
                stand: match is_built {
                    true => Beside::Built,
                    false => Beside::Unknown,
                },
                sure: sure(stand),
            });
        }
    }

    /// What is `told` of a volume, for every place in `each` of the deliverables that has all of the operand by itself.
    pub fn one_by_one(
        &self,
        design: &Design,
        each: Each<'_, '_>,
        pred: &ObligationPredicate,
        told: &Told,
    ) -> Vec<Told> {
        let bodies = bodies(design, &[pred.a]);
        let mut all = Vec::new();
        for (root, frames) in each {
            let Some(root) = self.root(*root).next() else {
                continue;
            };
            let frames = &*self.beside(design, std::iter::once(root), frames, pred);
            let pieces = bodies.concat();
            let Ok(stand) = self.all_stand(design, (root, frames), pred, &pieces) else {
                continue;
            };
            let one = [(Some(root.shape), frames)];
            let several = bodies.iter().filter(|body| body.len() > 1);
            let places = several.map(|body| self.places_of(design, &one, pred, body));
            let places: Vec<Vec<Together>> = places.collect();
            let count = places.iter().map(Vec::len).max().unwrap_or(0);
            all.extend((0..count).map(|index| {
                let only = Only {
                    root: root.shape,
                    index,
                };
                let there = places.iter().filter_map(|body| only.of(body));
                let less = there.map(|place| place.sure);
                let less = less.chain([sure(&stand)]).find(|x| *x != Sure::Exactly);
                Told {
                    only: Some(only),
                    sure: less.unwrap_or(Sure::Exactly),
                    apart: false,
                    ..told.clone()
                }
            }));
        }
        all
    }
}
