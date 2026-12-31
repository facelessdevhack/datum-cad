//! What a part keeps of its settings when it is changed (LANGUAGE.md §7.4).
//!
//! `move`, `rotate`, `cut`, `fillet`, … change ONE part. What comes out is that part in another state, and it is
//! made as that part is, but for what is assigned to it itself. `fuse`, `union`, `intersect`, `mirror` and the
//! patterns make a new part, which has no settings yet.
//!
//! [`Manufacturing::parts`] has only what the source assigns. This is read on top of it, by the evaluator and by the
//! Python builder alike, so the order of the statements does not matter: like a name, a setting belongs to the part.

use std::collections::BTreeSet;

use crate::assembly::Transform;
use crate::diag::Diagnostic;
use crate::ir::{Design, ManufacturingResolver, PartSpec, Shape, ShapeId, ShapeKind};
use crate::process::BuiltinProcess;
use crate::seating::{step, Step};
use crate::span::Span;
use crate::taken_apart::Listed;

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

/// The parts that cannot be made as they are set: with settings of `fdm` that do not go together (`E0702`), or by `fdm`
/// of what is no filament (`E0708`), once per assignment. Parts are the members of the assemblies, those of the groups
/// that `listed` took apart, and what has settings of its own; an assembly is judged by its members.
///
/// The resolvers are the one of `design` and, with `listed`, the one of its parts.
pub(crate) fn unmakeable(
    design: &Design,
    listed: Option<&Listed>,
    (of_design, of_parts): (&ManufacturingResolver, Option<&ManufacturingResolver>),
) -> Vec<Diagnostic> {
    let m = &design.manufacturing;
    let mut out = Vec::new();
    let mut has_parent = vec![false; design.shapes.len()];
    for a in &m.assemblies {
        if let Some(s) = design.shapes.get(a.0) {
            for input in &s.inputs {
                if let Some(f) = has_parent.get_mut(input.0) {
                    *f = true;
                }
            }
        }
    }
    let mut reported: BTreeSet<Span> = BTreeSet::new();
    for (shape, member) in design.shapes.iter().zip(has_parent) {
        let id = shape.id;
        let is_part = listed.is_some_and(|listed| listed.parts.contains(&id));
        let is_taken_apart = listed.is_some_and(|listed| listed.replaced.contains(&id));
        let is_asked = member || is_part || m.parts.contains_key(&id);
        if !is_asked || is_taken_apart || m.assemblies.contains(&id) {
            continue;
        }
        let resolver = of_parts.filter(|_| is_part).unwrap_or(of_design);
        let pm = resolver.part(id);
        // A part whose settings only clash once the declared block, its assemblies'
        // and its own `fdm { … }` fields layer (each literal alone was consistent).
        if let Some(msg) = pm.fdm.as_ref().and_then(|f| f.consistency_error()) {
            if reported.insert(shape.span) {
                out.push(
                    Diagnostic::error(
                        format!(
                            "this part's resolved FDM settings (the declared block, \
                             its assemblies' and its own) are unprintable: {msg}"
                        ),
                        shape.span,
                    )
                    .with_code("E0702"),
                );
            }
        }
        let (Some(BuiltinProcess::Fdm), Some(mat)) = (pm.process, pm.material) else {
            continue;
        };
        if mat.fdm_filament() {
            continue;
        }
        let Some((ident, Some(span))) = resolver.material_source(id) else {
            continue;
        };
        if reported.insert(span) {
            out.push(
                Diagnostic::error(
                    format!(
                        "material `{ident}` cannot be printed by `fdm` (an FDM part needs a \
                         filament: pla, petg or abs); give the part an FDM material or \
                         a process that can make it (`cnc_mill`, `turning`, `casting`)"
                    ),
                    span,
                )
                .with_code("E0708"),
            );
        }
    }
    out
}
