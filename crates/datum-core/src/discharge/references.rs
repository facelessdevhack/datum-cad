//! What of a design is not made: `reference(…)` geometry, and imports in a design with printed screws or
//! mechanism joints. The one answer for a `volume`, `mass` or `weight` obligation, for the mass that `optimize`
//! looks for and for what is printed.

use std::collections::{BTreeMap, BTreeSet};

use crate::bought::{makes_another, occurrences, Way};
use crate::diag::{Diagnostic, Label};
use crate::ir::{Design, Shape, ShapeId, ShapeKind};
use crate::seating::Step;

/// The leaf members of the emitted `roots` that are `reference(…)` geometry (in a design with printed
/// screws or mechanism joints imports too) in all of them: they are not made.
pub(crate) fn not_made(design: &Design, roots: impl Iterator<Item = ShapeId>) -> BTreeSet<ShapeId> {
    if design.references.is_empty() && design.imported_assets.is_empty() {
        return Default::default();
    }
    crate::part_plan::reference_only(design, roots, |shape| design.is_environment(shape))
}

/// The design in which every group that the `parts` move, mirror or copy as a whole (`move(union(part,
/// field), …)`) is without its geometry that is not made, and the names of that. (Such a group is one member,
/// so `not_made` cannot name what is in it.) A body that something is made with stays what it was, also where it
/// is such a group: a hole for a field is made. `None` where there is none.
pub fn groups_as_made(design: &Design, parts: &[ShapeId]) -> Option<(Design, BTreeSet<String>)> {
    groups_without(design, parts, crate::mounting::applies(design))
}

/// [`groups_as_made`] for what is printed: what is bought ([`Design::is_reference`]) is in no print file, an
/// import in any design.
pub fn groups_as_printed(design: &Design, parts: &[ShapeId]) -> Option<Design> {
    groups_without(design, parts, true).map(|(made, _)| made)
}

fn groups_without(
    design: &Design,
    parts: &[ShapeId],
    imports: bool,
) -> Option<(Design, BTreeSet<String>)> {
    if design.references.is_empty() && design.imported_assets.is_empty() {
        return None;
    }
    // What the `union`s inside of the parts hold that is made: there, and under a mirror, where an import is, too.
    let mut held: [BTreeMap<ShapeId, Vec<ShapeId>>; 2] = Default::default();
    let mut names = BTreeSet::new();
    let to = Way::to_a_member(imports);
    let mut open: Vec<(ShapeId, Way)> = parts.iter().map(|&part| (part, to)).collect();
    let mut seen = BTreeSet::new();
    while let Some((id, to)) = open.pop() {
        let Some(shape) = design.shapes.get(id.0) else {
            continue;
        };
        if !seen.insert((id, to)) || to.buys(design, id) {
            continue;
        }
        let way = to.through(design, shape);
        if matches!(shape.kind, ShapeKind::Union) && !way.outside {
            let told = design.union_member_names(id).unwrap_or_default();
            let mut made = Vec::new();
            for (i, &input) in shape.inputs.iter().enumerate() {
                if way.buys(design, input) {
                    let name = told.get(i).cloned().flatten();
                    names.insert(name.unwrap_or_else(|| "reference".to_string()));
                } else {
                    made.push(input);
                }
            }
            held[usize::from(way.imports != imports)].insert(id, made);
        }
        open.extend(shape.grouped().iter().map(|&input| (input, way)));
    }
    let [mut without, mirrored] = held;
    // The `union`s that stand on both ways and are not the same there.
    let differ =
        |(id, made): &(&ShapeId, &Vec<ShapeId>)| without.get(id).is_some_and(|x| x != *made);
    let differ: BTreeSet<ShapeId> = mirrored.iter().filter(differ).map(|(&id, _)| id).collect();
    for (&id, made) in &mirrored {
        without.entry(id).or_insert_with(|| made.clone());
    }
    without.retain(|id, made| made.len() < design.shapes[id.0].inputs.len());
    if without.is_empty() {
        return None;
    }
    let mut made = design.clone();
    let as_built = |id: ShapeId| design.shapes[id.0].inputs.clone();
    let is_body = |shape: &Shape| shape.grouped().is_empty();
    let changes = |id| without.contains_key(&id);
    copy_operands(design, &mut made, changes, is_body, as_built);
    let as_mirrored = |id| mirrored.get(&id).cloned().unwrap_or_else(|| as_built(id));
    let is_mirror = |shape: &Shape| makes_another(&shape.kind);
    let changes = |id| differ.contains(&id);
    copy_operands(design, &mut made, changes, is_mirror, as_mirrored);
    for (id, inputs) in without {
        if let Some(group) = made.shapes.get_mut(id.0) {
            group.inputs = inputs;
        }
    }
    Some((made, names))
}

/// Give every shape of `made` that `gets_one` and is made from a group which holds one that `changes` a copy of
/// that group, with these `inputs`.
fn copy_operands(
    design: &Design,
    made: &mut Design,
    changes: impl Fn(ShapeId) -> bool,
    gets_one: impl Fn(&Shape) -> bool,
    inputs: impl Fn(ShapeId) -> Vec<ShapeId>,
) {
    // (The inputs of a shape come before it.)
    let mut holds: BTreeSet<ShapeId> = BTreeSet::new();
    for shape in &design.shapes {
        if changes(shape.id) || shape.grouped().iter().any(|input| holds.contains(input)) {
            holds.insert(shape.id);
        }
    }
    let mut needed: BTreeSet<ShapeId> = BTreeSet::new();
    for shape in design.shapes.iter().rev() {
        if gets_one(shape) || needed.contains(&shape.id) {
            needed.extend(shape.inputs.iter().filter(|input| holds.contains(input)));
        }
    }
    if needed.is_empty() {
        return;
    }
    // (A copy that nobody uses is not the assembly.)
    made.scope_root = crate::history::assembly_root(design);
    let mut copies: BTreeMap<ShapeId, ShapeId> = BTreeMap::new();
    let copied = |shape: &mut Shape, copies: &BTreeMap<ShapeId, ShapeId>| {
        for input in &mut shape.inputs {
            if let Some(copy) = copies.get(input) {
                *input = *copy;
            }
        }
    };
    for &id in &needed {
        let Some(mut copy) = design.shapes.get(id.0).cloned() else {
            continue;
        };
        copy.inputs = inputs(id);
        copied(&mut copy, &copies);
        let span = copy.span;
        let copy = made.add_shape(copy.kind, span, copy.inputs);
        copies.insert(id, copy);
    }
    for shape in made.shapes.iter_mut().take(design.shapes.len()) {
        if gets_one(shape) {
            copied(shape, &copies);
        }
    }
}

/// That `part` has a printed and a bought body welded into one (a `fuse` of both, as one of the bodies that it is
/// made of): it is printed as a whole, and that is said (`W0492`).
pub fn fused_with_bought(design: &Design, part: ShapeId) -> Option<Diagnostic> {
    if design.references.is_empty() && design.imported_assets.is_empty() {
        return None;
    }
    let mut open = vec![(part, Way::to_a_member(true))];
    let mut seen = BTreeSet::new();
    while let Some((id, to)) = open.pop() {
        let shape = design.shapes.get(id.0);
        let Some(shape) = shape.filter(|_| seen.insert((id, to))) else {
            continue;
        };
        let way = to.through(design, shape);
        if way.bought {
            continue;
        }
        if matches!(shape.kind, ShapeKind::Fuse) {
            let of = occurrences(design, &shape.inputs, way);
            let (bought, made): (Vec<_>, Vec<_>) = of.partition(|body| body.bought);
            if let Some(bought) = bought.first().filter(|_| !made.is_empty()) {
                let why = "a `fuse` makes one body of a printed part and a bought one (`reference(…)`, \
                           an import): it is printed as a whole, the bought one too. Join them with a \
                           connector (`glue`, `screw`, …) in place of `fuse` to leave it out";
                let warning = Diagnostic::warning(why, shape.span).with_code("W0492");
                let of = design.shapes.get(bought.shape.0);
                let label = of.map(|of| Label::new(of.span, "this one is bought"));
                return Some(label.into_iter().fold(warning, Diagnostic::with_label));
            }
        }
        // (What it is made of, not what it is cut with.)
        let made = crate::seating::operands(design, shape);
        open.extend(
            made.filter(|(step, _)| *step != Step::Tool)
                .map(|(_, input)| (input, way)),
        );
    }
    None
}

/// The names of those of the `references` that the part `root` holds, copies of one part under one
/// name, and whether it holds nothing else.
pub(crate) fn references_in(
    design: &Design,
    root: ShapeId,
    references: &BTreeSet<ShapeId>,
) -> (BTreeSet<String>, bool) {
    let groups = groups_as_made(design, &[root]);
    let mut names = groups.map(|(_, names)| names).unwrap_or_default();
    if references.is_empty() {
        return (names, false);
    }
    let graph = crate::assembly::build_graph_for(design, root);
    let is_reference = |shape: ShapeId| references.contains(&shape);
    let told = crate::assembly::member_display_names(design, &graph);
    let inside = graph.parts.iter().zip(told);
    let inside = inside.filter(|(part, _)| is_reference(part.shape));
    names.extend(inside.map(|(_, name)| crate::part_plan::base_name(&name)));
    (
        names,
        graph.parts.iter().all(|part| is_reference(part.shape)),
    )
}

#[cfg(test)]
mod tests {
    use super::*;

    // Value: protects=the design without its reference geometry has the assembly of the design, so connectors put
    // everything in the same place; fails_when=a copy of a group that a connector moves is the last shape that nothing
    // uses, and counts as the assembly; why_new=the command line tests see it only where a `fuse` has a member of the
    // assembly in it; seam=copy_operands; no_claim=-
    #[test]
    fn the_design_as_made_has_the_same_assembly() {
        let source = "struct Seat { d: Length }
            fn main() {
                process fdm;
                let base = box(10mm, 10mm, 10mm);
                let field = reference(move(box(10mm, 10mm, 10mm), 0mm, 20mm, 0mm));
                let part = move(union(box(10mm, 10mm, 10mm), field), 0mm, 0mm, 40mm);
                let jig = cut(box(20mm, 40mm, 60mm), part);
                glue(provide(base.top, Seat { d: 1mm }, move(cylinder(1mm, 1mm, datum_z()), 5mm, 5mm, 10mm)),
                    provide(part.foot, Seat { d: 1mm }, move(cylinder(1mm, 1mm, datum_z()), 5mm, 5mm, 40mm)));
                emit assembly(base, part, jig);
            }";
        let result = crate::pipeline::compile(source);
        assert!(result.accepted(), "{:?}", result.diagnostics);
        let design = result.design.unwrap();
        let root = crate::history::assembly_root(&design);
        let (made, names) = groups_as_made(&design, &[root.unwrap()]).unwrap();
        assert_eq!(crate::history::assembly_root(&made), root);
        assert_eq!(names.into_iter().collect::<Vec<_>>(), ["field"]);
        // The hole is cut with all of the group, as it was built.
        let jig = made
            .shapes
            .iter()
            .find(|s| matches!(s.kind, ShapeKind::Cut));
        let tool = &made.shapes[jig.unwrap().inputs[1].0];
        assert_eq!(made.shapes[tool.inputs[0].0].inputs.len(), 2);
    }
}
