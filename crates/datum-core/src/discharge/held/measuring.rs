//! Measuring shapes: what a design cuts out of its parts to ask something of that region alone, and never emits
//! (`let sole = intersect(leg, slice);`). When one is told is a list, which [`Held::measuring`] goes through: the
//! deliverable has all the parts that it takes its material from (its sources) as it has them itself, so all of it is
//! there. Everything else is open. No rule says what comes of sources that are held in different ways. Of an
//! `intersect` one operand is the source and the others are regions, which only say where it is cut out.

use std::borrow::Cow;
use std::collections::{BTreeMap, BTreeSet};

use super::{
    any_below, copies, deliverable_frames, is_material_of, leaf_members, moves, name_of, parts_of,
    At, Frame, Frames, Held, Kept, NotHeld, Piece, Root, Stand,
};
use crate::discharge::groups_as_made;
use crate::ir::{Design, Metric, ObligationPredicate, Shape, ShapeId, ShapeKind};
use crate::joint::Canon;

/// An operand that no deliverable has material of itself, and what it takes its own from.
pub(super) struct CutOut {
    /// It, or what it is a copy of, and what that takes its material from, down to the sources.
    piece: ShapeId,
    from: BTreeMap<ShapeId, From>,
    /// It is made by a `cut` or an `intersect`. (Else it is a body from a second call, or one that nobody has.)
    is_cut: bool,
    /// It is `move(intersect(…), …)`, below one or several of `move`, `rotate` and `mirror`: a copy of a piece,
    /// somewhere else.
    moved: bool,
    /// It is a slice of `reference(…)` geometry, or may be one.
    reference: bool,
    /// Some deliverable has all of the sources whole.
    whole: bool,
}

/// What a shape takes its material from.
enum From {
    /// It is a source, and these are the shapes that are this part in some deliverable: itself, or where none has that,
    /// what a second call of the function that makes it has built in the same way.
    Calls(Vec<ShapeId>),
    /// From all of these: the first operand of a `cut`, the members of a `union` or `fuse`.
    All(Vec<ShapeId>),
    /// From each of these operands of an `intersect`, so that one that is held as it was built is enough. (`every`:
    /// nothing says which of them is the part and which the region, so all have to be.)
    One { of: Vec<ShapeId>, every: bool },
}

/// How much says that an operand of an `intersect` is the part and not the region: the first of these that there is.
#[derive(Clone, Copy, PartialEq, Eq, PartialOrd, Ord)]
enum Rank {
    /// It is emitted, and made.
    Itself,
    /// A second call has built what is emitted, and made.
    Alike,
    Reference,
    /// A plain body, such as a box, that is built like one that is emitted.
    Plain,
    Nobody,
}

/// The sources that a deliverable has: each as the shape that it is there, and how that is held. Else the one that is
/// not told, and why.
type Taken<'f> = Result<BTreeMap<ShapeId, (ShapeId, &'f Frame)>, (ShapeId, Amiss)>;

/// What keeps a source from being told.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(in crate::discharge) enum Amiss {
    Missing,
    Seated,
    NotWhole,
    /// Rounded, hollowed out, …
    Changed,
    Elsewhere,
    Copied,
    Reference,
    Joined,
    Threaded,
    /// What only says where it is cut out is an emitted part that stands elsewhere.
    Region,
    /// What the solids of a group share is asked for, and a `cut` makes one body of them.
    Welded,
}

impl Amiss {
    /// Whether the deliverable has not all of the source, and so says nothing where another one has. (One that has it
    /// rounded has something else in its place, as with a part itself.)
    fn is_lacking(self) -> bool {
        matches!(self, Amiss::Missing | Amiss::NotWhole | Amiss::Seated)
    }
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

/// What the operands of all obligations are cut out of that the deliverables (`all` of them) have no material of.
/// `is_made` says of an emitted shape what [`Held::is_made`] does.
pub(super) fn cut_out(
    design: &Design,
    all: &Frames,
    is_made: impl Fn(ShapeId) -> Option<bool>,
) -> BTreeMap<ShapeId, CutOut> {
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
        // (The inputs of a shape come before it, so this ends.)
        let copy_of = |id: ShapeId| {
            let shape = design.shapes.get(id.0);
            let shape = shape.filter(|x| moves(&x.kind) && calls(id).is_empty())?;
            shape.inputs.first().copied().filter(|&x| x < id)
        };
        let below = std::iter::successors(copy_of(id), |&x| copy_of(x));
        let moved = below.last().filter(|&x| is_piece(x));
        let piece = moved.unwrap_or(id);
        let is_cut = is_piece(piece);
        let (from, reference) = match is_cut || !calls(piece).is_empty() {
            true => taken_from(design, piece, calls, &is_made),
            false => (BTreeMap::from([(piece, From::Calls(Vec::new()))]), false),
        };
        CutOut {
            piece,
            from,
            is_cut,
            moved: moved.is_some(),
            reference,
            whole: false,
        }
    };
    leaves.into_iter().map(|id| (id, cut_out(id))).collect()
}

/// What a `piece` takes its material from: the first operand of a `cut`, one of an `intersect`, all members of a
/// `union` or `fuse`, down to what some deliverable has (it has `calls` then), or to a body that is made in another way.
/// And whether that is or may be `reference(…)` geometry.
fn taken_from(
    design: &Design,
    piece: ShapeId,
    calls: impl Fn(ShapeId) -> Vec<ShapeId>,
    is_made: impl Fn(ShapeId) -> Option<bool>,
) -> (BTreeMap<ShapeId, From>, bool) {
    let inputs = |x: ShapeId| match design.shapes.get(x.0) {
        Some(shape) if matches!(shape.kind, ShapeKind::Union) => &shape.inputs[..],
        Some(shape) if calls(x).is_empty() => match shape.kind {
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
    let mut from: BTreeMap<ShapeId, From> = BTreeMap::new();
    let mut known: BTreeMap<ShapeId, (Rank, bool)> = BTreeMap::new();
    // (The inputs of a shape come before it. One that does not is no part that anybody has.)
    for x in below {
        let of = inputs(x);
        let told = |x: &ShapeId| known.get(x).copied().unwrap_or((Rank::Nobody, false));
        let rank = of.iter().map(|x| told(x).0).min().unwrap_or(Rank::Nobody);
        // (Of an `intersect` with a part that is made it is a region.)
        let counts = |(is, _): (Rank, bool)| rank == Rank::Nobody || is != Rank::Nobody;
        let mut reference = of.iter().any(|x| told(x).1 && counts(told(x)));
        // (Some pieces of another part, such as the foot of a longer leg, may be built in the same way.)
        let is_another = matches!(kind(design, x), Some(ShapeKind::Fuse))
            && of.iter().any(|x| told(x).0 == Rank::Nobody)
            && !of.iter().any(|x| calls(*x) == [*x]);
        let (it, rank) = if of.is_empty() || is_another {
            let calls = calls(x);
            let of_reference = calls.iter().filter(|x| is_made(**x) == Some(false)).count();
            reference = of_reference > 0 || design.is_environment(x);
            let is_plain = |x| {
                let is_made_of = |x: &Shape| !x.inputs.is_empty() && !moves(&x.kind);
                !any_below(design, x, |x| {
                    design.shapes.get(x.0).is_some_and(is_made_of)
                })
            };
            let rank = match &calls[..] {
                [] => Rank::Nobody,
                [one] if *one == x && !reference => Rank::Itself,
                _ if calls != [x] && is_plain(x) => Rank::Plain,
                _ if of_reference == calls.len() => Rank::Reference,
                _ => Rank::Alike,
            };
            (From::Calls(calls), rank)
        } else if matches!(kind(design, x), Some(ShapeKind::Intersect)) {
            reference &= rank != Rank::Itself;
            let is_part = |x: &&ShapeId| told(x).0 == rank;
            let of = of.iter().filter(is_part).copied().collect();
            let every = matches!(rank, Rank::Alike | Rank::Plain);
            (From::One { of, every }, rank)
        } else {
            (From::All(of.to_vec()), rank)
        };
        from.insert(x, it);
        known.insert(x, (rank, reference));
    }
    // (Without the regions.)
    let mut own = BTreeSet::new();
    let mut open = vec![piece];
    while let Some(x) = open.pop() {
        if own.insert(x) {
            match from.get(&x) {
                Some(From::All(of) | From::One { of, .. }) => open.extend(of),
                Some(From::Calls(_)) | None => {}
            }
        }
    }
    from.retain(|x, _| own.contains(x));
    (from, known.get(&piece).is_some_and(|known| known.1))
}

/// Whether a printed thread that is in none of the `sources` cuts something from the `piece` on a check view.
fn is_threaded(design: &Design, piece: ShapeId, sources: impl Iterator<Item = ShapeId>) -> bool {
    let mut open = vec![piece];
    let mut seen: BTreeSet<ShapeId> = sources.collect();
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

/// How a deliverable with these `frames` has material of a source that is these `calls`.
fn ways<'f>(
    calls: &'f [ShapeId],
    frames: &'f Frames,
) -> impl Iterator<Item = (ShapeId, &'f Frame)> {
    let ways = calls
        .iter()
        .filter_map(|&call| Some((call, frames.get(&call)?)));
    ways.filter(|(_, frame)| frame.is_material())
}

/// How a deliverable with these `frames` has the source `part` that is these `calls`, where it has it whole, and not only
/// the pocket that it is made for. It has to stand where it was built, unless it may stand `anywhere`. (`blank`: that
/// something is cut from it later is no matter, but then it has to stand there.)
fn source<'f>(
    design: &Design,
    frames: &'f Frames,
    (part, calls): (ShapeId, &'f [ShapeId]),
    anywhere: bool,
    blank: bool,
) -> Taken<'f> {
    let not = |why| Err((part, why));
    let mut own: Vec<_> = ways(calls, frames).collect();
    if own.is_empty() {
        return not(Amiss::Missing);
    }
    own.retain(|(_, frame)| frame.seat.is_none() && frame.also.is_none());
    if own.is_empty() {
        return not(Amiss::Seated);
    }
    let is_changed = own.iter().any(|(_, frame)| frame.kept == Kept::Changed);
    let (own, cut): (Vec<_>, Vec<_>) = (own.into_iter()).partition(|(_, x)| x.kept == Kept::Whole);
    let is_built = |(id, x): &&(ShapeId, &Frame)| is_built(design, frames, *id, x);
    match (own.iter().find(is_built), own.first()) {
        (Some(&it), _) => Ok(BTreeMap::from([(part, it)])),
        (None, Some(&it)) if anywhere => Ok(BTreeMap::from([(part, it)])),
        (None, Some(_)) => not(Amiss::Elsewhere),
        (None, None) if is_changed => not(Amiss::Changed),
        (None, None) => match cut.iter().find(is_built).filter(|_| blank) {
            Some(&it) => Ok(BTreeMap::from([(part, it)])),
            None => not(Amiss::NotWhole),
        },
    }
}

/// All of these together. Of several that are not told it is the one that leaves it open whatever another deliverable
/// has, and one that is not there goes before a part of one. (Where they may stand `anywhere` other deliverables may have
/// what is not there.)
fn every<'f>(of: impl Iterator<Item = Taken<'f>>, anywhere: bool) -> Taken<'f> {
    let (mut all, mut amiss) = (BTreeMap::new(), None);
    let order = |why: Amiss| match why {
        Amiss::Changed if anywhere => 2,
        Amiss::Missing => 1,
        why if why.is_lacking() => 2,
        _ => 0,
    };
    for taken in of {
        match taken {
            Ok(taken) => all.extend(taken),
            Err(it) if amiss.is_none_or(|(_, why)| order(it.1) < order(why)) => amiss = Some(it),
            Err(_) => {}
        }
    }
    amiss.map_or(Ok(all), Err)
}

/// Whether a source stands where it was built.
fn is_home((_, frame): &(ShapeId, &Frame)) -> bool {
    frame.place.as_ref().is_some_and(Vec::is_empty)
}

/// The bodies that a region has its material from where they were built, so that it stands where they do. None where it is
/// a body of its own, or the copy of one that is put somewhere else for this. (Every kind is named here, so that nobody
/// adds one without a word on it.)
fn bodies_of(shape: &Shape) -> &[ShapeId] {
    match shape.kind {
        ShapeKind::Union | ShapeKind::Fuse | ShapeKind::Intersect | ShapeKind::Opaque => {
            &shape.inputs
        }
        // (The others are tools, axes, and what a pocket is made for. The first copy of a linear pattern is where its
        // input was built.)
        ShapeKind::Cut
        | ShapeKind::CutOpt
        | ShapeKind::BoreHole { .. }
        | ShapeKind::Fillet { .. }
        | ShapeKind::FilletIn { .. }
        | ShapeKind::FilletEdges { .. }
        | ShapeKind::Chamfer { .. }
        | ShapeKind::ChamferIn { .. }
        | ShapeKind::ChamferEdges { .. }
        | ShapeKind::Shell { .. }
        | ShapeKind::PocketToFit { .. }
        | ShapeKind::InsertionBevel { .. }
        | ShapeKind::InsertionChannel { .. }
        | ShapeKind::LinearPattern { .. } => shape.inputs.get(..1).unwrap_or_default(),
        ShapeKind::Translate { .. }
        | ShapeKind::Rotate { .. }
        | ShapeKind::Mirror { .. }
        | ShapeKind::CircularPattern { .. } => &[],
        // The space that a part moves through is no part of it.
        ShapeKind::SweptVolume { .. } => &[],
        // (What these are made from is no body, but an axis or a surface.)
        ShapeKind::Axis
        | ShapeKind::SurfacePatch { .. }
        | ShapeKind::TrimSurface { .. }
        | ShapeKind::Stitch
        | ShapeKind::Thicken { .. }
        | ShapeKind::Box { .. }
        | ShapeKind::Cylinder { .. }
        | ShapeKind::Cone { .. }
        | ShapeKind::Sphere { .. }
        | ShapeKind::Revolve { .. }
        | ShapeKind::RevolveProfile { .. }
        | ShapeKind::Extrude { .. }
        | ShapeKind::Sweep { .. }
        | ShapeKind::SweepSections { .. }
        | ShapeKind::Loft { .. }
        | ShapeKind::PlacedLoft { .. }
        | ShapeKind::Gear { .. }
        | ShapeKind::RingGear { .. }
        | ShapeKind::Worm { .. }
        | ShapeKind::BevelGear { .. }
        | ShapeKind::ImportedSolid { .. }
        | ShapeKind::ImportedAssembly { .. } => &[],
    }
}

/// The one of these `regions`, or of the bodies that they are made of, that is an emitted part itself (and not only built
/// in the same way), and that a deliverable with these `frames` puts somewhere else than what is `taken` there. (A blank
/// of that goes with it.)
fn region_elsewhere(
    design: &Design,
    frames: &Frames,
    mut regions: Vec<ShapeId>,
    taken: &BTreeMap<ShapeId, (ShapeId, &Frame)>,
) -> Option<ShapeId> {
    let (_, first) = taken.values().next()?;
    let is_elsewhere = |id: ShapeId| {
        let frame = frames.get(&id).filter(|frame| frame.is_material());
        frame.is_some_and(|frame| frame.place.is_none() || frame.place != first.place)
            && !(taken.values()).any(|&(call, _)| any_below(design, call, |x| x == id))
    };
    let mut seen = BTreeSet::new();
    while let Some(id) = regions.pop() {
        if !seen.insert(id) {
            continue;
        }
        if is_elsewhere(id) {
            return Some(id);
        }
        if let Some(shape) = design.shapes.get(id.0) {
            regions.extend(bodies_of(shape));
        }
    }
    None
}

impl CutOut {
    /// The shapes that its sources are in some deliverable.
    fn sources(&self) -> impl Iterator<Item = (ShapeId, &[ShapeId])> {
        self.from.iter().filter_map(|(&part, from)| match from {
            From::Calls(calls) => Some((part, &calls[..])),
            From::All(_) | From::One { .. } => None,
        })
    }

    fn is_in(&self, frames: &Frames) -> bool {
        let mut sources = self.sources();
        sources.any(|(_, calls)| ways(calls, frames).next().is_some())
    }

    /// The sources in a deliverable with these `frames`, where it has them all whole, and where they were built, unless
    /// they may stand `anywhere`. A body from a second call may be one that something is cut from later.
    fn taken<'f>(&'f self, design: &Design, frames: &'f Frames, anywhere: bool) -> Taken<'f> {
        let mut taken: BTreeMap<ShapeId, Taken<'f>> = BTreeMap::new();
        for (&id, from) in &self.from {
            let told = |x: &ShapeId| {
                let told = taken.get(x).cloned();
                told.unwrap_or(Err((*x, Amiss::Missing)))
            };
            let it = match from {
                From::Calls(calls) => source(design, frames, (id, calls), anywhere, !self.is_cut),
                From::All(of) => every(of.iter().map(told), anywhere),
                From::One { of, every: all } => {
                    let each: Vec<Taken<'f>> = of.iter().map(told).collect();
                    let known =
                        |(at, taken): (usize, &Taken<'f>)| Some((of[at], taken.clone().ok()?));
                    let mut parts: Vec<_> = each.iter().enumerate().filter_map(known).collect();
                    let built = parts.iter().position(|(_, x)| x.values().all(is_home));
                    if parts.is_empty() || *all && parts.len() < of.len() {
                        every(each.into_iter(), anywhere)
                    } else {
                        let (part, one) = parts.swap_remove(built.unwrap_or(0));
                        let shape = design.shapes.get(id.0);
                        let mut regions = shape.map_or(Vec::new(), |x| x.inputs.clone());
                        regions.retain(|x| *x != part);
                        match region_elsewhere(design, frames, regions, &one) {
                            Some(region) => Err((region, Amiss::Region)),
                            None => Ok(one),
                        }
                    }
                }
            };
            taken.insert(id, it);
        }
        let missing = Err((self.piece, Amiss::Missing));
        taken.remove(&self.piece).unwrap_or(missing)
    }
}

/// Whether the `piece` may be several solids, which one `cut` or `intersect` made one body.
fn is_group(design: &Design, piece: ShapeId) -> bool {
    let mut open = vec![piece];
    let mut seen = BTreeSet::new();
    while let Some(id) = open.pop() {
        let Some(shape) = design.shapes.get(id.0).filter(|_| seen.insert(id)) else {
            continue;
        };
        match shape.kind {
            ShapeKind::Union => return true,
            ref kind if copies(kind) => return true,
            ShapeKind::Fuse => {}
            ShapeKind::Intersect => open.extend(&shape.inputs),
            _ => open.extend(shape.inputs.first()),
        }
    }
    false
}

/// Whether the shape stands in a deliverable with these `frames` where it was built, and is there in no pattern.
fn is_built(design: &Design, frames: &Frames, id: ShapeId, frame: &Frame) -> bool {
    let is_pattern = |at: &ShapeId| *at != id && kind(design, *at).is_some_and(copies);
    let mut patterns = frames.iter().filter(|(at, _)| is_pattern(at));
    frame.place.as_ref().is_some_and(Vec::is_empty)
        && !patterns.any(|(&at, x)| x.is_material() && any_below(design, at, |x| x == id))
}

/// Whether a printed screw of the deliverable holds the part `id` to one of the `others`, or is it itself.
fn is_joined_to(design: &Design, root: &Root, id: ShapeId, others: &[ShapeId]) -> bool {
    let is_other = |part| others.iter().any(|&x| is_material_of(design, part, x));
    let joins = |a, b| is_material_of(design, a, id) && is_other(b);
    let mut screws = root.screws.iter();
    screws.any(|&[a, b]| joins(a, b) || joins(b, a))
}

impl Held {
    /// Whether the emitted part `id` is made. `Some(false)`: it is `reference(…)` geometry. `None`: it is a group of
    /// both.
    pub(super) fn is_made(&self, design: &Design, id: ShapeId) -> Option<bool> {
        if design.references.is_empty() && design.imported_assets.is_empty() {
            return Some(true);
        }
        if groups_as_made(design, &[id]).is_some() {
            return None;
        }
        let roots: Vec<ShapeId> = self.roots.iter().map(|root| root.shape).collect();
        let mut parts = parts_of(design, &roots);
        parts.retain(|&part| is_material_of(design, part, id));
        let in_reference =
            !parts.is_empty() && parts.iter().all(|part| self.references.contains(part));
        Some(!in_reference && !design.is_environment(id))
    }

    /// Find what the operands of all obligations are cut out of, and what of that some deliverable has whole.
    pub(super) fn find_sources(&mut self, design: &Design) {
        let mut cut_out = cut_out(design, &self.all, |id| self.is_made(design, id));
        if !cut_out.is_empty() {
            for root in &self.roots {
                let frames = deliverable_frames(design, std::iter::once(root), &[]);
                for cut in cut_out.values_mut().filter(|cut| cut.is_in(&frames)) {
                    cut.whole |= cut.taken(design, &frames, true).is_ok();
                }
            }
        }
        self.cut_out = cut_out;
    }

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
        let has_source = self.has_source_of(frames, piece);
        // (What a part shares with itself is always nothing where a `cut` has made one body of its solids.)
        if cut.is_cut && pred.metric == Metric::InterferenceWithin {
            let is_open = match has_source {
                true => pred.a == piece || is_group(design, piece),
                false => !self.all.contains_key(&piece) && is_group(design, piece),
            };
            if is_open {
                return Some(Err(NotHeld::Source {
                    of,
                    part: piece,
                    why: Amiss::Welded,
                }));
            }
        }
        if !has_source {
            return None;
        }
        let is_volume = matches!(pred.metric, Metric::Volume | Metric::Mass | Metric::Weight);
        let roots = || {
            self.roots
                .iter()
                .filter(|x| root.is_none_or(|root| x.shape == root))
        };
        let told = || {
            // 1. The deliverable has every source whole. 2. It stands where it was built. The volume of a piece of one
            //    part is the same anywhere, and that of several where these stand to each other as they were built.
            let held = cut.taken(design, frames, is_volume)?;
            let missing = (piece, Amiss::Missing);
            let (&first, &(_, frame)) = held.first_key_value().ok_or(missing)?;
            let is_apart = held.values().any(|(_, x)| x.place != frame.place);
            if held.len() > 1 && (is_apart || frame.place.is_none()) {
                let away = held.iter().find(|(_, it)| !is_home(it));
                return Err((away.map_or(first, |(&part, _)| part), Amiss::Elsewhere));
            }
            // (A `union` inside of it is one of the deliverable.)
            let joined = |id| roots().any(|root| is_joined_by(design, id, &root.connected));
            if let Some((&part, _)) = held.iter().find(|(_, &(call, _))| joined(call)) {
                return Err((part, Amiss::Elsewhere));
            }
            // (What is measured is put together by its own connectors.)
            if is_joined_by(design, piece, &self.moved) {
                return Err((first, Amiss::Elsewhere));
            }
            if cut.moved && !is_volume {
                return Err((first, Amiss::Copied));
            }
            // 3. No reference geometry beside parts that are made.
            let is_made = |call| self.is_made(design, call);
            let is_made = held.iter().map(|(&part, &(call, _))| (part, is_made(call)));
            let is_made: Vec<(ShapeId, Option<bool>)> = is_made.collect();
            if is_made.iter().any(|x| x.1.is_none() || x.1 != is_made[0].1) {
                let at = is_made.iter().find(|x| x.1 != Some(true));
                return Err((at.map_or(first, |x| x.0), Amiss::Reference));
            }
            // 4. No printed thread between one of them and what it is measured against: that overlaps its hole. (What a
            //    printed thread cuts away is more on a check view.)
            let others = self.others(design, frames, pred, piece);
            let is_held = |id| roots().any(|root| is_joined_to(design, root, id, &others));
            let mut calls = held.iter().map(|(&part, &(call, _))| (part, call));
            if let Some((part, _)) = calls.find(|&(_, call)| !is_volume && is_held(call)) {
                return Err((part, Amiss::Joined));
            }
            if is_threaded(design, piece, held.keys().copied()) {
                return Err((first, Amiss::Threaded));
            }
            Ok((frame.kept, frame.place.clone().filter(|_| !cut.moved)))
        };
        Some(match told() {
            Err((part, why)) => Err(NotHeld::Source { of, part, why }),
            Ok((kept, place)) => Ok(Stand {
                piece: Piece {
                    of,
                    shape: piece,
                    at: At::Built,
                },
                kept,
                place: Cow::Owned(place),
                member: false,
                loose: false,
            }),
        })
    }

    /// What the `piece` of an operand is measured against, each as the shapes that it is in a deliverable with these
    /// `frames`.
    fn others(
        &self,
        design: &Design,
        frames: &Frames,
        pred: &ObligationPredicate,
        piece: ShapeId,
    ) -> Vec<ShapeId> {
        let [a, b] = [pred.a, pred.b].map(|id| leaf_members(design, id));
        let mut others = Vec::new();
        if pred.a != pred.b || pred.metric == Metric::InterferenceWithin {
            others.extend(a.iter().filter(|_| b.contains(&piece)));
            others.extend(b.iter().filter(|_| a.contains(&piece)));
        }
        others.retain(|&other| pred.a != pred.b || other != piece);
        let calls = |other| match self.cut_out.contains_key(&other) {
            true => self.cut_out_of(design, frames, other),
            false => vec![other],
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
        if all.contains_key(&piece) || !self.cut_out.contains_key(&piece) {
            return None;
        }
        let why = |x: &Result<Stand<'static>, NotHeld>| match x {
            Err(NotHeld::Source { why, .. }) => Some(*why),
            _ => None,
        };
        let told = each.iter();
        let told = told.filter_map(|&it| self.measuring(design, it, pred, (piece, of)));
        let mut told: Vec<_> = told.filter(|x| why(x) != Some(Amiss::Missing)).collect();
        let apart = |x: &_| matches!(why(x), Some(Amiss::Elsewhere | Amiss::Region));
        let whole = |x: &Result<Stand<'_>, _>| x.as_ref().is_ok_and(|x| x.kept == Kept::Whole);
        let best = told.iter().position(apart);
        let best = best.or_else(|| told.iter().position(whole));
        let best = best.or_else(|| told.iter().position(Result::is_ok));
        match told.is_empty() {
            true => self.measuring(design, (None, all), pred, (piece, of)),
            false => Some(told.swap_remove(best.unwrap_or(0))),
        }
    }

    /// Whether a deliverable with these `frames` lacks a part that the measuring shape `id` is cut out of, or has only
    /// something of it, where another one has them all: it says nothing of the piece, as one that lacks a member of a
    /// `union`.
    pub(super) fn is_lacking(&self, design: &Design, frames: &Frames, id: ShapeId) -> bool {
        let cut = self.cut_out.get(&id).filter(|cut| cut.is_cut && cut.whole);
        let taken = cut.map(|cut| cut.taken(design, frames, false));
        matches!(taken, Some(Err((_, why))) if why.is_lacking())
    }

    /// Whether the shape is a slice of `reference(…)` geometry, or built like that, or may be. (The tool of a `cut` is
    /// that tool.)
    pub(super) fn is_of_reference(&self, id: ShapeId) -> bool {
        let cut = self.cut_out.get(&id);
        !self.all.contains_key(&id) && cut.is_some_and(|cut| cut.reference)
    }

    /// Whether a deliverable with these `frames` has something that the measuring shape `id` is cut out of.
    pub(super) fn has_source_of(&self, frames: &Frames, id: ShapeId) -> bool {
        let cut = self.cut_out.get(&id);
        !frames.contains_key(&id) && cut.is_some_and(|cut| cut.is_in(frames))
    }

    /// The shapes of a deliverable with these `frames` that the measuring shape `id` is cut out of.
    pub fn cut_out_of(&self, design: &Design, frames: &Frames, id: ShapeId) -> Vec<ShapeId> {
        let cut = self.cut_out.get(&id);
        let taken = cut.and_then(|cut| cut.taken(design, frames, true).ok());
        let taken = taken.iter().flat_map(BTreeMap::values);
        taken.map(|&(call, _)| call).collect()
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
            Some(cut) => cut.sources().all(|(part, calls)| {
                let mut ways = ways(calls, &self.all);
                ways.all(|(_, frame)| frame.seat.is_some()) && is_nobodys(part)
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
        let mut calls = self.cut_out.values().flat_map(CutOut::sources);
        let calls = calls.find(|source| source.0 == part);
        // (A region is an emitted part itself.)
        let is_region = why == Amiss::Region;
        let itself = [part];
        let calls = calls.map_or(&itself[..usize::from(is_region)], |(_, calls)| calls);
        let is_alike = !calls.is_empty() && calls != itself;
        let made = match (leaf_members(design, of).contains(&part), is_alike) {
            _ if is_region => "is what a part has in common with",
            (true, _) => "is built in the same way as",
            (false, true) => "is cut out of a body that is built in the same way as",
            (false, false) => "is cut out of",
        };
        let name = self.words_for(design, part, calls);
        let why = match why {
            Amiss::Missing => "which is not in the emitted deliverable with the rest",
            Amiss::Seated => "which the emitted deliverable only has seated in its pocket",
            Amiss::NotWhole | Amiss::Changed => {
                "which is not in the emitted deliverable as it is there: something is cut from it later, or it is \
                 rounded or hollowed out"
            }
            Amiss::Elsewhere | Amiss::Region => {
                "which the emitted deliverable has somewhere else than where it was built (a `move`, a pattern or a \
                 connector puts it there)"
            }
            Amiss::Copied => "and moved after that, where nobody emits it",
            Amiss::Reference => "with reference geometry, which is not made, beside parts that are",
            Amiss::Joined => "which a printed thread joins to the other operand",
            Amiss::Threaded => "by a printed thread, which is wider in the check of every angle",
            Amiss::Welded => {
                let what = if part == of { "" } else { "a member of " };
                return format!(
                    "{what}{operand} is cut out of parts, and a `cut` or an `intersect` makes one body of them, which \
                     shares nothing with itself: not measured; left indeterminate (ask it of the group itself that it is \
                     cut out of)"
                );
            }
        };
        let instead = match is_alike {
            _ if is_region => {
                "cut the region out with a body of its own, or with that part where the deliverable has it"
            }
            true => "name what is emitted instead, or put a body of its own into the deliverable, as `reference(…)` if \
                     it is not made",
            false => "name the part itself, or cut the region out of what is emitted",
        };
        format!(
            "{operand} {made} {name}, {why}: not measured; left indeterminate, never reported of material that is not \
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
