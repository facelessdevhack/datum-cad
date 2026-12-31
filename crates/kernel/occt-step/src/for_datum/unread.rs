// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! What of the bodies in a file could not be read.
//!
//! OCCT goes on without it: a face, an outline or a whole body is not there, or a number is 0, with a message in the process
//! that nobody asks for. datum builds machines on what it reads, so it asks here. Only what belongs to a body counts:
//! whatever is wrong with notes, dates and colours is not told.

use std::collections::BTreeSet;

use crate::entities::step_basic::{
    ConversionBasedUnitAndLengthUnit, ConversionBasedUnitAndPlaneAngleUnit, ProductDefinition, SiUnit, SiUnitAndLengthUnit,
    SiUnitAndPlaneAngleUnit,
};
use crate::entities::step_repr::{
    MechanicalDesignAndDraughtingRelationship, NextAssemblyUsageOccurrence, ProductDefinitionShape,
    RepresentationRelationship, RepresentationRelationshipWithTransformation, ShapeRepresentationRelationship,
};
use crate::entities::step_shape as ss;
use crate::entities::step_visual::{TessellatedFace, TessellatedSolid, TessellatedStructuredItem};
use crate::entities::{Any, ClassId, EntityClass, Ref, Text, ToAny};
use crate::step_construct::UnitContext;
use crate::step_control::{ShapeSource, WorkSession};
use crate::step_data::StepFactors;

/// Something in a file that belongs to a body and could not be read.
#[derive(Clone, Debug)]
pub struct Unread {
    /// The entity by its number in the file, and what is wrong with it.
    pub what: String,
    /// The names of the products to which it belongs. Empty: nobody knows.
    pub products: BTreeSet<String>,
}

/// What stands wrong in an entity without a consequence for its shape: a name that is no text, a word about the kind of a
/// spline.
const HARMLESS: [&str; 6] = ["quoted String", "numeration", "allowed value", "Logical", "was rounded", "SELF-REFERENCE"];

/// What says which shape a product has, and what it is a part of. What else these use are names, dates and people.
const LINKS: [ClassId; 6] = [
    ss::ShapeDefinitionRepresentation::CLASS,
    ss::ContextDependentShapeRepresentation::CLASS,
    ShapeRepresentationRelationship::CLASS,
    ProductDefinitionShape::CLASS,
    ProductDefinition::CLASS,
    NextAssemblyUsageOccurrence::CLASS,
];

const BODIES: [ClassId; 4] =
    [ss::SolidModel::CLASS, ss::ShellBasedSurfaceModel::CLASS, ss::FaceBasedSurfaceModel::CLASS, TessellatedSolid::CLASS];

/// So many are told one by one.
const MOST: usize = 100;

/// Edges without a length, which are left out on purpose.
const WITHOUT_LENGTH: [&str; 2] = ["NULL EDGE, SKIPPED", "This edge has null arc length"];

/// All that could not be read, of a file whose roots have been translated, in the order of the file.
pub(super) fn all_unread(ws: &WorkSession) -> Vec<Unread> {
    let (model, tp, graph) = (&ws.model, &ws.tp, &ws.tp.graph);
    let mut out = Vec::new();
    // Where the text does not follow the rules, the reader goes on with what comes next, and nobody knows what was lost.
    // (The other messages are about the header, and about references of which it is asked below whether they count.)
    for fail in &model.global_check.fails {
        if fail.starts_with("Undefined Parsing") || fail.starts_with("Ident defined") {
            out.push(Unread { what: fail.trim().into(), products: BTreeSet::new() });
        }
    }
    let (mut todo, mut used): (Vec<Ref<Any>>, Vec<Ref<Any>>) = (Vec::new(), Vec::new());
    for r in model.entities() {
        if LINKS.iter().any(|&class| model.is_kind(r, class)) {
            used.push(r);
        }
        // Start at the shapes of products and their placements. An unrelated representation can have a unit of its own.
        if let Some(sdr) = model.get::<ss::ShapeDefinitionRepresentation>(r) {
            todo.extend(model.cast::<ss::ShapeRepresentation>(sdr.used_representation).map(Ref::any));
        } else if let Some(cdsr) = model.cast::<ss::ContextDependentShapeRepresentation>(r) {
            todo.extend(model[cdsr].representation_relation.map(Ref::any));
            let without_product = ShapeSource::of(model, graph, cdsr)
                .filter(|source| source.product.is_none_or(|pd| tp.shape_result(pd).is_none()));
            todo.extend(without_product.and_then(|source| source.relationship).map(Ref::any));
        }
        let Some(rep) = model.get::<ss::ShapeRepresentation>(r) else { continue };
        for item in rep.items.iter().copied().flatten() {
            // Of the bodies that OCCT cannot translate, as a cone given by its measures, nobody hears either.
            let is_body = BODIES.iter().any(|&class| model.is_kind(item, class));
            if is_body && !tp.is_bound(item) && out.len() < MOST && !products_above(ws, r).is_empty() {
                out.push(unread(ws, item.into(), "a body that is not read"));
            }
        }
    }
    let mut seen = vec![false; model.nb_places()];
    while let Some(r) = todo.pop() {
        occt_parallel::tick();
        if !std::mem::replace(&mut seen[r.index()], true) {
            used.push(r);
            match model.get::<RepresentationRelationship>(r) {
                // A drawing gives no shape. (A transformation is in the units of both sides, whatever they are.)
                Some(link) if !model.is_kind(r, RepresentationRelationshipWithTransformation::CLASS) => {
                    let shapes = [link.rep1, link.rep2].map(|end| model.cast::<ss::ShapeRepresentation>(end));
                    todo.extend(shapes.into_iter().flatten().map(Ref::any));
                }
                _ => todo.extend(graph.shareds(model, r)),
            }
            // Another representation of the same product can stand on either side of the relationship.
            if model.is_kind(r, ss::ShapeRepresentation::CLASS) {
                for &user in graph.sharings(r) {
                    let class = model.class_of(user);
                    if class == ShapeRepresentationRelationship::CLASS
                        || class == MechanicalDesignAndDraughtingRelationship::CLASS
                    {
                        todo.push(user);
                    }
                }
            }
        }
    }
    used.sort_by_key(|&r| model.number(r));
    used.dedup();
    for r in used {
        // To whom each belongs is a walk through the file.
        if out.len() >= MOST {
            out.push(Unread { what: format!("more than {MOST} entities"), products: BTreeSet::new() });
            break;
        }
        let read = model.report_entity(model.number(r)).map_or(&[][..], |report| &report.check.fails);
        // The prefix and name of an SI unit are enumerations that set the scale.
        let si = model.is_kind(r, SiUnit::CLASS);
        if let Some(fail) = read.iter().find(|fail| si || !HARMLESS.iter().any(|h| fail.contains(h))) {
            out.push(unread(ws, r, fail));
            continue;
        }
        if let Some(units) = UnitContext::units(model, model.cast(r)) {
            let mut lengths = units.iter().filter(|&&u| {
                model.is_kind(u, SiUnitAndLengthUnit::CLASS) || model.is_kind(u, ConversionBasedUnitAndLengthUnit::CLASS)
            });
            if lengths.nth(1).is_some() {
                out.push(unread(ws, r, "more than one unit of length in a context"));
                continue;
            }
        }
        // No shape has a solid angle.
        let checked = [
            ConversionBasedUnitAndLengthUnit::CLASS, ConversionBasedUnitAndPlaneAngleUnit::CLASS,
            SiUnitAndLengthUnit::CLASS, SiUnitAndPlaneAngleUnit::CLASS,
        ];
        if checked.iter().any(|&class| model.is_kind(r, class)) {
            let status = UnitContext::default().compute_factors_of_unit(model, model.cast(r), &StepFactors::default());
            if !matches!(status, Ok(0)) {
                let why = if si { "the SI name does not match the unit" } else { "the conversion factor of a unit cannot be read" };
                out.push(unread(ws, r, why));
                continue;
            }
        }
        let made = tp.find(r);
        let fails = made.map_or(&[][..], |m| &m.check.fails);
        if let Some(fail) = fails.iter().find(|fail| !WITHOUT_LENGTH.contains(&fail.as_str())) {
            if !tp.is_bound(r) {
                out.push(unread(ws, r, fail));
                continue;
            }
        }
        // A shell that was made without one of its faces.
        let faces: Vec<Ref<Any>> = if let Some(shell) = model.get::<ss::ConnectedFaceSet>(r) {
            shell.cfs_faces.iter().copied().flatten().map(Into::into).collect()
        } else {
            Vec::new()
        };
        for face in faces.into_iter().filter(|&face| tp.is_bound(r) && !tp.is_bound(face)) {
            out.push(unread(ws, face, "a face that is not read"));
        }
        let is_tessellated = model.is_kind(r, TessellatedFace::CLASS) || model.is_kind(r, TessellatedStructuredItem::CLASS);
        let missing = |text: &String| text.contains("not mapped to TopoDS");
        if is_tessellated && !tp.is_bound(r) && made.is_some_and(|m| m.check.warnings.iter().any(missing)) {
            out.push(unread(ws, r, "a face that is not read"));
        }
    }
    out
}

fn unread(ws: &WorkSession, r: Ref<Any>, why: &str) -> Unread {
    let model = &ws.model;
    let class = model.class_of(r).name();
    let kind = class.split_once('_').map_or(class, |c| c.1);
    let what = format!("#{} ({kind}): {}", model.ident_label(r), why.trim());
    Unread { what, products: products_above(ws, r) }
}

/// The names of the products to whose shapes an entity belongs.
fn products_above(ws: &WorkSession, r: Ref<Any>) -> BTreeSet<String> {
    let (model, graph) = (&ws.model, &ws.tp.graph);
    let mut names = BTreeSet::new();
    let mut seen = vec![false; model.nb_places()];
    let mut todo = vec![r];
    while let Some(r) = todo.pop() {
        occt_parallel::tick();
        if std::mem::replace(&mut seen[r.index()], true) {
            continue;
        }
        if let Some(sdr) = model.get::<ss::ShapeDefinitionRepresentation>(r) {
            let shape = sdr.definition.to_any().and_then(|d| model.get::<ProductDefinitionShape>(d));
            let pd = shape.and_then(|s| model.get::<ProductDefinition>(s.definition));
            let product = pd.and_then(|pd| model[pd.formation?].of_product);
            // (Called as the reader calls it.)
            let filled = |t: &Text| t.as_deref().filter(|t| !t.trim().is_empty()).map(String::from);
            names.extend(product.map(|p| filled(&model[p].name).or(filled(&model[p].id)).unwrap_or_default()));
        } else if let Some(two) = model.get::<RepresentationRelationship>(r) {
            // Two representations of one product. (Those of an assembly and its part have a place, too.)
            if !model.is_kind(r, RepresentationRelationshipWithTransformation::CLASS) {
                todo.extend([two.rep1, two.rep2].into_iter().flatten().map(Ref::any));
            }
        } else {
            todo.extend(graph.sharings(r));
        }
    }
    names
}
