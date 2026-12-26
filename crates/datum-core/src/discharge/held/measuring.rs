//! Measuring shapes: what a design cuts out of its parts to ask something of that region alone, and never emits
//! (`let sole = intersect(leg, slice);`). When one is told is a list, which [`Held::measuring`] goes through: the
//! deliverable has all the parts that it takes its material from (its sources) as it has them itself, so all of it is
//! there. Everything else is open. No rule says what comes of sources that are held in different ways.

use std::borrow::Cow;
use std::collections::{BTreeMap, BTreeSet};

use super::{
    any_below, copies, is_material_of, leaf_members, moves, name_of, parts_of, At, Frame, Frames,
    Held, Kept, NotHeld, Piece, Root, Stand,
};
use crate::discharge::groups_as_made;
use crate::ir::{ConnectorKind, Design, Metric, ObligationPredicate, Shape, ShapeId, ShapeKind};
use crate::joint::Canon;

/// An operand that no deliverable has material of itself, and what it takes its own from.
pub(super) struct CutOut {
    sources: Vec<Source>,
    /// It is `move(intersect(…), …)`: a copy of a piece, somewhere else.
    moved: bool,
    /// A printed thread cuts something from it, which a check view has wider than it is.
    threaded: bool,
}

/// A part that a measuring shape takes material from.
struct Source {
    part: ShapeId,
    /// The shapes that are this part in some deliverable: itself, or where none has that, what a second call of the
    /// function that makes it has built in the same way.
    calls: Vec<ShapeId>,
}

/// What keeps a source from being told.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(in crate::discharge) enum Amiss {
    Missing,
    Seated,
    NotWhole,
    Elsewhere,
    Copied,
    Reference,
    Joined,
    Threaded,
}

fn kind(design: &Design, id: ShapeId) -> Option<&ShapeKind> {
    design.shapes.get(id.0).map(|shape| &shape.kind)
}

fn is_cut(kind: &ShapeKind) -> bool {
    matches!(
        kind,
        ShapeKind::Cut | ShapeKind::CutOpt | ShapeKind::Intersect
    )
}

/// Whether the connector is a printed screw or a joint, and so the clearance of its two parts its own matter.
pub(super) fn is_joint(kind: ConnectorKind) -> bool {
    !matches!(
        kind,
        ConnectorKind::Coaxial
            | ConnectorKind::FaceMate
            | ConnectorKind::Bolted { .. }
            | ConnectorKind::BoltedWithWasher { .. }
            | ConnectorKind::GearMesh
            | ConnectorKind::Bayonet { .. }
            | ConnectorKind::Glued
            | ConnectorKind::Nested
            | ConnectorKind::PanelMount
            | ConnectorKind::Attach
    )
}

/// What the operands of all obligations are cut out of that the deliverables with these frames (`all`) have no
/// material of.
pub(super) fn cut_out(design: &Design, all: &Frames) -> BTreeMap<ShapeId, CutOut> {
    let predicates = design.obligations.iter();
    let predicates = predicates.filter_map(|o| o.predicate.as_ref());
    let mut leaves: BTreeSet<ShapeId> = predicates
        .flat_map(|pred| parts_of(design, &[pred.a, pred.b]))
        .collect();
    let is_there = |id: &ShapeId| all.get(id).is_some_and(Frame::is_material);
    leaves.retain(|id| !is_there(id));
    if leaves.is_empty() {
        return BTreeMap::new();
    }
    let canon = Canon::new(design);
    let mut alike: BTreeMap<usize, Vec<ShapeId>> = BTreeMap::new();
    for &id in all.keys().filter(|id| is_there(id)) {
        if let Some(same) = canon.id(id) {
            alike.entry(same).or_default().push(id);
        }
    }
    let calls = |id: ShapeId| match is_there(&id) {
        true => vec![id],
        false => {
            let calls = canon.id(id).and_then(|same| alike.get(&same));
            calls.cloned().unwrap_or_default()
        }
    };
    let cut_out = |id: ShapeId| {
        let is_piece = |x| calls(x).is_empty() && kind(design, x).is_some_and(is_cut);
        let shape = design.shapes.get(id.0);
        let moved = shape.filter(|x| moves(&x.kind) && calls(id).is_empty());
        let moved = moved.and_then(|x| x.inputs.first().copied().filter(|&x| is_piece(x)));
        let piece = moved.unwrap_or(id);
        let sources = match is_piece(piece) {
            true => sources(design, piece, calls),
            false => BTreeSet::from([piece]),
        };
        CutOut {
            moved: moved.is_some(),
            threaded: is_threaded(design, piece, &sources),
            sources: (sources.into_iter())
                .map(|part| Source {
                    part,
                    calls: calls(part),
                })
                .collect(),
        }
    };
    leaves.into_iter().map(|id| (id, cut_out(id))).collect()
}

/// The parts that a `piece` takes its material from: the first operand of a `cut`, those of an `intersect` that are
/// emitted, all members of a `union` or `fuse`, down to what some deliverable has (it has `calls` then), or to a body
/// that is made in another way.
fn sources(
    design: &Design,
    piece: ShapeId,
    calls: impl Fn(ShapeId) -> Vec<ShapeId>,
) -> BTreeSet<ShapeId> {
    let is_there = |x: &ShapeId| !calls(*x).is_empty();
    let inputs = |x: ShapeId| match design.shapes.get(x.0) {
        Some(shape) if matches!(shape.kind, ShapeKind::Union) => &shape.inputs[..],
        Some(shape) if !is_there(&x) => match shape.kind {
            ShapeKind::Cut | ShapeKind::CutOpt => shape.inputs.get(..1).unwrap_or_default(),
            ShapeKind::Intersect | ShapeKind::Fuse => &shape.inputs[..],
            _ => &[],
        },
        _ => &[],
    };
    let mut below = BTreeSet::new();
    let mut open = vec![piece];
    while let Some(x) = open.pop() {
        if below.insert(x) {
            open.extend(inputs(x));
        }
    }
    let mut sources: BTreeMap<ShapeId, BTreeSet<ShapeId>> = BTreeMap::new();
    // (The inputs of a shape come before it. One that does not is no part that anybody has.)
    for x in below {
        let itself = BTreeSet::from([x]);
        let of: Option<Vec<_>> = inputs(x).iter().map(|x| sources.get(x)).collect();
        let mut of = of.unwrap_or_default();
        if matches!(kind(design, x), Some(ShapeKind::Intersect))
            && of.iter().any(|parts| parts.iter().any(is_there))
        {
            of.retain(|parts| parts.iter().any(is_there));
        }
        let mut parts: BTreeSet<ShapeId> = of.into_iter().flatten().copied().collect();
        // (Some pieces of another part, such as the foot of a longer leg, may be built in the same way.)
        let is_another = matches!(kind(design, x), Some(ShapeKind::Fuse))
            && !parts.iter().all(is_there)
            && !parts.iter().any(|x| calls(*x) == [*x]);
        if parts.is_empty() || is_another {
            parts = itself;
        }
        sources.insert(x, parts);
    }
    sources.remove(&piece).unwrap_or_default()
}

/// Whether a printed thread that is in none of the `sources` cuts something from the `piece` on a check view.
fn is_threaded(design: &Design, piece: ShapeId, sources: &BTreeSet<ShapeId>) -> bool {
    let mut open = vec![piece];
    let mut seen = sources.clone();
    while let Some(id) = open.pop().filter(|_| design.check_view) {
        if design.threads.iter().any(|thread| thread.shape == id) {
            return true;
        }
        if let Some(shape) = design.shapes.get(id.0).filter(|_| seen.insert(id)) {
            open.extend(&shape.inputs);
        }
    }
    false
}

/// Whether connectors put something inside the shape somewhere else, where these members are `connected`.
fn is_joined_by(design: &Design, id: ShapeId, connected: &BTreeSet<ShapeId>) -> bool {
    let joins = |shape: &Shape| {
        matches!(shape.kind, ShapeKind::Union | ShapeKind::Fuse)
            && shape.inputs.iter().any(|x| connected.contains(x))
    };
    !connected.is_empty() && any_below(design, id, |x| design.shapes.get(x.0).is_some_and(joins))
}

impl Source {
    /// How a deliverable with these `frames` has material of it.
    fn ways<'f>(&'f self, frames: &'f Frames) -> impl Iterator<Item = (ShapeId, &'f Frame)> + 'f {
        let ways = self.calls.iter();
        let ways = ways.filter_map(|&call| Some((call, frames.get(&call)?)));
        ways.filter(|(_, frame)| frame.is_material())
    }
}

impl CutOut {
    fn is_in(&self, frames: &Frames) -> bool {
        let mut sources = self.sources.iter();
        sources.any(|source| source.ways(frames).next().is_some())
    }
}

/// Whether the shape stands in a deliverable with these `frames` where it was built, and is there in no pattern.
fn is_built(design: &Design, frames: &Frames, id: ShapeId, frame: &Frame) -> bool {
    let is_pattern = |at: &ShapeId| *at != id && kind(design, *at).is_some_and(copies);
    let mut patterns = frames.iter().filter(|(at, _)| is_pattern(at));
    frame.place.as_ref().is_some_and(Vec::is_empty)
        && !patterns.any(|(&at, x)| x.is_material() && any_below(design, at, |x| x == id))
}

/// Whether a printed screw or a joint of the deliverable holds the part `id` to one of the `others`.
fn is_joined_to(design: &Design, root: &Root, id: ShapeId, others: &[ShapeId]) -> bool {
    let is_other = |part| others.iter().any(|&x| is_material_of(design, part, x));
    let joins = |a, b| is_material_of(design, a, id) && is_other(b);
    let mut joints = root.joints.iter();
    joints.any(|&[a, b]| joins(a, b) || joins(b, a))
}

/// Whether the part `id` of the deliverables `roots` is made. `Some(false)`: it is `reference(…)` geometry. `None`: it
/// is a group of both.
fn is_made(design: &Design, roots: &[ShapeId], id: ShapeId) -> Option<bool> {
    if design.references.is_empty() && design.imported_assets.is_empty() {
        return Some(true);
    }
    let mut parts = parts_of(design, roots);
    parts.retain(|&part| is_material_of(design, part, id));
    let in_reference = !parts.is_empty() && parts.iter().all(|&x| design.is_environment(x));
    match groups_as_made(design, &[id]) {
        Some(_) => None,
        None => Some(!in_reference && !design.is_environment(id)),
    }
}

impl Held {
    /// How the measuring shape `piece` of the operand `of` stands in the deliverable `root` with these `frames`
    /// (`None`: in all of them together), where it is told, or what keeps it from that. `None`: the deliverable has
    /// nothing that it is cut out of, or has it itself, as a tool.
    ///
    /// This is the list of what is told. Every source has to pass all of it, and there is no other way.
    pub(super) fn measuring(
        &self,
        design: &Design,
        (root, frames): (Option<ShapeId>, &Frames),
        pred: &ObligationPredicate,
        (piece, of): (ShapeId, ShapeId),
    ) -> Option<Result<Stand<'static>, NotHeld>> {
        let cut = self.cut_out.get(&piece)?;
        if !self.has_source_of(frames, piece) {
            return None;
        }
        let is_volume = matches!(pred.metric, Metric::Volume | Metric::Mass | Metric::Weight);
        let roots = || {
            self.roots
                .iter()
                .filter(|x| root.is_none_or(|root| x.shape == root))
        };
        let told = || {
            let mut held: Vec<(ShapeId, &Frame)> = Vec::new();
            for source in &cut.sources {
                let not = |why| Err((source.part, why));
                // 1. The deliverable has it whole, and not only the pocket that it is made for.
                let mut own: Vec<_> = source.ways(frames).collect();
                if own.is_empty() {
                    return not(Amiss::Missing);
                }
                own.retain(|(_, frame)| frame.seat.is_none() && frame.also.is_none());
                if own.is_empty() {
                    return not(Amiss::Seated);
                }
                own.retain(|(_, frame)| frame.kept == Kept::Whole);
                let built = own.iter().find(|(id, x)| is_built(design, frames, *id, x));
                let Some(&(call, frame)) = built.or(own.first()) else {
                    return not(Amiss::NotWhole);
                };
                // 2. It stands where it was built. The volume of a piece of one part is the same anywhere, and that of
                //    several where these stand to each other as they were built.
                let is_there = match (is_volume, held.first()) {
                    (false, _) => built.is_some(),
                    (true, None) => cut.sources.len() == 1 || frame.place.is_some(),
                    (true, Some((_, first))) => frame.place == first.place,
                };
                // (A `union` inside of it is one of the deliverable.)
                if !is_there || roots().any(|x| is_joined_by(design, call, &x.connected)) {
                    return not(Amiss::Elsewhere);
                }
                held.push((call, frame));
            }
            let (Some(first), Some((_, frame))) = (cut.sources.first(), held.first()) else {
                return Err((piece, Amiss::Missing));
            };
            // (What is measured is put together by its own connectors.)
            if is_joined_by(design, piece, &self.moved) {
                return Err((first.part, Amiss::Elsewhere));
            }
            if cut.moved && !is_volume {
                return Err((first.part, Amiss::Copied));
            }
            // 3. No reference geometry beside parts that are made.
            let shapes: Vec<ShapeId> = roots().map(|root| root.shape).collect();
            let is_made = held.iter().map(|&(id, _)| is_made(design, &shapes, id));
            let is_made: Vec<Option<bool>> = is_made.collect();
            if is_made.contains(&None) || is_made.iter().any(|x| *x != is_made[0]) {
                let at = is_made.iter().position(|x| *x != Some(true)).unwrap_or(0);
                return Err((cut.sources[at].part, Amiss::Reference));
            }
            // 4. No printed screw or joint between one of them and what it is measured against. (What a printed thread
            //    cuts away is more on a check view.)
            let others = self.others(design, pred, piece);
            let is_held = |id| roots().any(|root| is_joined_to(design, root, id, &others));
            if let Some(at) = held.iter().position(|&(id, _)| !is_volume && is_held(id)) {
                return Err((cut.sources[at].part, Amiss::Joined));
            }
            if cut.threaded {
                return Err((first.part, Amiss::Threaded));
            }
            Ok(frame.place.clone().filter(|_| !cut.moved))
        };
        Some(match told() {
            Err((part, why)) => Err(NotHeld::Source { of, part, why }),
            Ok(place) => Ok(Stand {
                piece: Piece {
                    of,
                    shape: piece,
                    at: At::Built,
                },
                kept: Kept::Whole,
                place: Cow::Owned(place),
                member: false,
                loose: false,
            }),
        })
    }

    /// What the `piece` of an operand is measured against, each as the shapes that it is in the deliverables.
    fn others(&self, design: &Design, pred: &ObligationPredicate, piece: ShapeId) -> Vec<ShapeId> {
        let [a, b] = [pred.a, pred.b].map(|id| leaf_members(design, id));
        let mut others = Vec::new();
        if pred.a != pred.b || pred.metric == Metric::InterferenceWithin {
            others.extend(a.iter().filter(|_| b.contains(&piece)));
            others.extend(b.iter().filter(|_| a.contains(&piece)));
        }
        others.retain(|&other| pred.a != pred.b || other != piece);
        let calls = |other| match self.cut_out.get(&other) {
            Some(cut) => {
                let calls = cut.sources.iter().flat_map(|source| &source.calls);
                calls.copied().collect()
            }
            None => vec![other],
        };
        others.into_iter().flat_map(calls).collect()
    }

    /// [`Self::measuring`] of a volume in the deliverables `each` that have all of the sources, or in `all` of them
    /// together where none has. One of them that tells it is enough, unless another one sets several sources apart.
    pub(super) fn measuring_in_any(
        &self,
        design: &Design,
        each: &[(Option<ShapeId>, &Frames)],
        all: &Frames,
        pred: &ObligationPredicate,
        (piece, of): (ShapeId, ShapeId),
    ) -> Option<Result<Stand<'static>, NotHeld>> {
        let cut = self.cut_out.get(&piece)?;
        if all.contains_key(&piece) {
            return None;
        }
        let has = |frames, source: &Source| source.ways(frames).next().is_some();
        let having = each.iter();
        let having = having.filter(|(_, frames)| cut.sources.iter().all(|x| has(frames, x)));
        let told = having.filter_map(|&it| self.measuring(design, it, pred, (piece, of)));
        let mut told: Vec<Result<Stand<'static>, NotHeld>> = told.collect();
        let apart = |x: &Result<_, NotHeld>| {
            let elsewhere = Amiss::Elsewhere;
            matches!(x, Err(NotHeld::Source { why, .. }) if *why == elsewhere)
        };
        let best = told.iter().position(apart);
        let best = best.or_else(|| told.iter().position(Result::is_ok));
        match told.is_empty() {
            true => self.measuring(design, (None, all), pred, (piece, of)),
            false => Some(told.swap_remove(best.unwrap_or(0))),
        }
    }

    /// Whether a deliverable with these `frames` has something that the measuring shape `id` is cut out of.
    pub(super) fn has_source_of(&self, frames: &Frames, id: ShapeId) -> bool {
        let cut = self.cut_out.get(&id);
        !frames.contains_key(&id) && cut.is_some_and(|cut| cut.is_in(frames))
    }

    /// Whether the shape is a measuring shape that is cut out of several parts.
    pub fn is_of_several(&self, id: ShapeId) -> bool {
        let cut = self.cut_out.get(&id);
        cut.is_some_and(|cut| cut.sources.len() > 1)
    }

    /// The shapes of the deliverables that the measuring shape `id` is cut out of.
    pub fn cut_out_of(&self, id: ShapeId) -> Vec<ShapeId> {
        let cut = self.cut_out.get(&id).into_iter();
        let sources = cut.flat_map(|cut| &cut.sources);
        sources.flat_map(|x| x.calls.iter().copied()).collect()
    }

    /// Whether no deliverable has the shape, a part of which only the volume is asked for, or anything that it is cut
    /// out of or that is made from that. (One may have the pocket that it is made for.)
    pub(super) fn is_nobodys(&self, design: &Design, id: ShapeId) -> bool {
        let is_nobodys = |part: ShapeId| {
            let made_from_it = |root: &Root| any_below(design, root.shape, |shape| shape == part);
            let is_guest = self.is_seated(part) && !self.roots.iter().any(made_from_it);
            is_guest || self.is_unrelated(design, part)
        };
        match self.cut_out.get(&id) {
            Some(cut) => cut.sources.iter().all(|source| {
                let mut ways = source.ways(&self.all);
                ways.all(|(_, frame)| frame.seat.is_some()) && is_nobodys(source.part)
            }),
            None => is_nobodys(id),
        }
    }

    /// Why the `part` that the operand `of` is cut out of keeps it from being told, in words.
    pub(super) fn explain_source(
        &self,
        design: &Design,
        (operand, of): (&str, ShapeId),
        part: ShapeId,
        why: Amiss,
    ) -> String {
        let calls = self.cut_out.values().flat_map(|cut| &cut.sources);
        let mut calls = calls.filter(|source| source.part == part);
        let calls = calls.next().map_or(&[][..], |source| &source.calls);
        let is_alike = !calls.is_empty() && calls != [part];
        let made = match (leaf_members(design, of).contains(&part), is_alike) {
            (true, _) => "is built in the same way as",
            (false, true) => "is cut out of a body that is built in the same way as",
            (false, false) => "is cut out of",
        };
        let part = self.words_for(design, part, calls);
        let why = match why {
            Amiss::Missing => "which is not in the emitted deliverable with the rest",
            Amiss::Seated => "which the emitted deliverable only has seated in its pocket",
            Amiss::NotWhole => {
                "which is not in the emitted deliverable as it is there: something is cut from it later, or it is \
                 rounded or hollowed out"
            }
            Amiss::Elsewhere => {
                "which the emitted deliverable has somewhere else than where it was built (a `move`, a pattern or a \
                 connector puts it there)"
            }
            Amiss::Copied => "and moved after that, where nobody emits it",
            Amiss::Reference => "with reference geometry, which is not made, beside parts that are",
            Amiss::Joined => "which a printed screw or a joint holds to the other operand",
            Amiss::Threaded => "by a printed thread, which is wider in the check of every angle",
        };
        let instead = match is_alike {
            true => "name what is emitted instead, or put a body of its own into the deliverable, as `reference(…)` if \
                     it is not made",
            false => "name the part itself, or cut the region out of what is emitted",
        };
        format!(
            "{operand} {made} {part}, {why}: not measured; left indeterminate, never reported of material that is not \
             there ({instead})"
        )
    }

    /// A source in words, which is these `calls` in the deliverables: its name, or that of what is made from it.
    fn words_for(&self, design: &Design, part: ShapeId, calls: &[ShapeId]) -> String {
        let mut names = calls.iter().chain([&part]);
        if let Some(name) = names.find_map(|&id| name_of(design, id)) {
            return format!("`{name}`");
        }
        let roots: Vec<ShapeId> = self.roots.iter().map(|root| root.shape).collect();
        let mut parts = parts_of(design, &roots);
        parts.retain(|&x| calls.iter().any(|&id| is_material_of(design, x, id)));
        match parts.iter().find_map(|&x| name_of(design, x)) {
            Some(name) => format!("a body of `{name}`"),
            None => "a body without a name".to_string(),
        }
    }
}
