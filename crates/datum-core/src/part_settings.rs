//! What a part keeps of its settings when it is changed (LANGUAGE.md §7.4).
//!
//! `move`, `rotate`, `cut`, `fillet`, … change ONE part. What comes out is that part in another state, and it is
//! made as that part is, but for what is assigned to it itself. `fuse`, `union`, `intersect`, `mirror` and the
//! patterns make a new part, which has no settings yet.
//!
//! [`Manufacturing::parts`] has only what the source assigns. This is read on top of it, by the evaluator and by the
//! Python builder alike, so the order of the statements does not matter: like a name, a setting belongs to the part.

use crate::assembly::Transform;
use crate::ir::{Design, PartSpec, Shape, ShapeId, ShapeKind};
use crate::seating::{step, Step};

/// The part that `shape` is another state of; `None` for a new part.
fn changed_part(design: &Design, shape: &Shape) -> Option<ShapeId> {
    let part = match &shape.kind {
        // (With its parts in their seats a group is still that group.)
        ShapeKind::Union => design.seated.get(&shape.id),
        ShapeKind::Fuse | ShapeKind::Intersect | ShapeKind::Stitch | ShapeKind::Opaque => None,
        _ => match step(design, shape, 0) {
            Step::Made | Step::Moved => shape.inputs.first(),
            Step::Copied | Step::Tool => None,
        },
    };
    part.copied().filter(|part| part.0 < shape.id.0)
}

impl PartSpec {
    /// These assignments on top of `outer` ones, which are weaker. Of the settings of a process those that
    /// are not assigned here stay, as long as it is the same process.
    pub(crate) fn over(&self, outer: &PartSpec) -> PartSpec {
        let mut spec = outer.clone();
        if self.process.is_some() {
            if self.process != outer.process {
                spec.settings.clear();
            }
            spec.process.clone_from(&self.process);
            let settings = self
                .settings
                .iter()
                .map(|(name, value)| (name.clone(), *value));
            spec.settings.extend(settings);
        }
        if self.material.is_some() {
            spec.material.clone_from(&self.material);
            spec.material_span = self.material_span;
        }
        spec.print_up = self.print_up.or(outer.print_up);
        spec
    }

    /// The same for coordinates that are turned `by` this: the part is printed the same way up.
    pub(crate) fn turned(&self, by: &Transform) -> PartSpec {
        let turned = |up| crate::process::normalize_up(by.apply_dir(up).map(without_noise));
        PartSpec {
            print_up: self.print_up.and_then(turned),
            ..self.clone()
        }
    }
}

/// A quarter turn leaves about 1e-16 where there is a zero.
fn without_noise(v: f64) -> f64 {
    if v.abs() < 1e-12 {
        0.0
    } else {
        v
    }
}

/// How `shape` is made, by its `own` assignments over what it keeps of the part `before`. `None` where that is just
/// as `before`.
fn changed_settings(
    shape: &Shape,
    before: Option<&PartSpec>,
    own: Option<&PartSpec>,
) -> Option<PartSpec> {
    let turned = before.filter(|before| {
        before.print_up.is_some() && matches!(shape.kind, ShapeKind::Rotate { .. })
    });
    let turned = turned.zip(crate::tree_walk::step(shape, 0));
    let turned = turned.map(|(before, turn)| before.turned(&turn));
    let Some(own) = own else {
        return turned;
    };
    Some(match turned.as_ref().or(before) {
        Some(kept) => own.over(kept),
        None => own.clone(),
    })
}

/// How every part of a design is made, by its own assignments and those of its earlier states: one pass over the
/// design.
#[derive(Default)]
pub(crate) struct PartSettings {
    /// By shape, an index into the next.
    of: Vec<Option<usize>>,
    settings: Vec<PartSpec>,
}

impl PartSettings {
    pub(crate) fn new(design: &Design) -> Self {
        let assigned = &design.manufacturing.parts;
        let mut all = PartSettings::default();
        if assigned.is_empty() {
            return all;
        }
        for shape in &design.shapes {
            let before = changed_part(design, shape).and_then(|part| all.index(part));
            let kept = before.and_then(|i| all.settings.get(i));
            let new = changed_settings(shape, kept, assigned.get(&shape.id));
            all.of.push(match new {
                Some(_) => Some(all.settings.len()),
                None => before,
            });
            all.settings.extend(new);
        }
        all
    }

    /// Where the settings of `part` are: parts with the same index are made alike.
    pub(crate) fn index(&self, part: ShapeId) -> Option<usize> {
        self.of.get(part.0).copied().flatten()
    }

    pub(crate) fn get(&self, part: ShapeId) -> Option<&PartSpec> {
        self.settings.get(self.index(part)?)
    }
}

impl Design {
    /// `part`, then what it is another state of, the latest first. As many steps as that takes.
    pub(crate) fn states_of(&self, part: ShapeId) -> impl Iterator<Item = &Shape> {
        let first = self.shapes.get(part.0);
        std::iter::successors(first, |shape| self.shapes.get(changed_part(self, shape)?.0))
    }

    /// What `part` keeps of the settings of its earlier states, without its own assignments. Takes
    /// [`Self::states_of`]; for many parts there is [`PartSettings`].
    pub(crate) fn settings_kept_by(&self, part: ShapeId) -> Option<PartSpec> {
        let assigned = &self.manufacturing.parts;
        if assigned.is_empty() {
            return None;
        }
        let states: Vec<&Shape> = self.states_of(part).collect();
        let mut settings: Option<PartSpec> = None;
        for shape in states.into_iter().rev() {
            let own = assigned.get(&shape.id).filter(|_| shape.id != part);
            if let Some(new) = changed_settings(shape, settings.as_ref(), own) {
                settings = Some(new);
            }
        }
        settings
    }

    /// What is assigned to `part` itself, over what it keeps of its earlier states (what an assembly round it
    /// assigns is in [`Design::part_manufacturing`] only).
    pub fn settings_of(&self, part: ShapeId) -> Option<PartSpec> {
        let kept = self.settings_kept_by(part);
        match (self.manufacturing.parts.get(&part), &kept) {
            (Some(own), Some(kept)) => Some(own.over(kept)),
            (Some(own), None) => Some(own.clone()),
            (None, _) => kept,
        }
    }
}
