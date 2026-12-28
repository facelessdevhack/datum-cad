//! Connectors with a side in no emitted part, which every connector graph leaves out.
//!
//! A file may emit some parts of a machine only, while its functions write all connectors: these are
//! left out without a word. What a connector of an author's second call of a builder function stands
//! on is told apart by the construction: it is a copy of something that IS emitted.

use std::collections::{BTreeMap, BTreeSet};

use crate::assembly::{member_display_names, member_in_words, AssemblyGraph};
use crate::diag::{Diagnostic, Label};
use crate::ir::{
    Connector, ConnectorKind, Design, PathId, Profile, ProfileId, Shape, ShapeId, ShapeKind,
};
use crate::seating::{construction_of, operands};

/// The connectors that the deliverables do not have, by index into [`Design::connectors`].
#[derive(Debug, Default)]
pub struct Unjoined {
    /// `E0368` and `W0368`, in connector order.
    pub(crate) diagnostics: Vec<Diagnostic>,
    /// Those of `W0368`: they join nothing, so nothing is bought for them.
    pub joins_nothing: BTreeSet<usize>,
    /// Those on parts that are not emitted here, of which nothing is said: they are not checked.
    pub not_checked: BTreeSet<usize>,
}

/// What a side of a connector stands on.
#[derive(Clone, PartialEq)]
enum Side {
    /// A shape in the construction of a deliverable.
    Emitted,
    /// Not emitted, but all that is built from it is built a second time like something emitted.
    Copy,
    /// No deliverable has it, nothing is built from it and no name is bound to it.
    Dead,
    /// A part that is not emitted here, or a feature of one.
    Elsewhere,
}

/// The connectors of `design` that the deliverables `roots` do not have, and what to say of them.
/// Without a deliverable there is nothing to compare with.
pub fn unjoined(design: &Design, roots: &[ShapeId]) -> Unjoined {
    let mut found = Unjoined::default();
    if roots.is_empty() || design.connectors.is_empty() {
        return found;
    }
    let emitted = construction_of(design, roots);
    let is_emitted = |s: ShapeId| emitted.get(s.0) == Some(&true);
    let sides_of = |c: &Connector| {
        let shape = |i: usize| design.interfaces.get(i).map(|i| i.face.shape);
        Some([shape(c.a)?, shape(c.b)?])
    };
    let mut connectors = design.connectors.iter();
    if connectors.all(|c| sides_of(c).is_none_or(|s| s.into_iter().all(is_emitted))) {
        return found;
    }
    let view = View::new(design, roots, emitted.clone());
    // The connections that the machine has, so that a second copy of the whole of one is no loss.
    let made: BTreeSet<String> = design
        .connectors
        .iter()
        .filter(|c| sides_of(c).is_some_and(|s| s.into_iter().all(is_emitted)))
        .map(|c| view.connection(c))
        .collect();
    for (ci, conn) in design.connectors.iter().enumerate() {
        let Some(shapes) = sides_of(conn) else {
            continue;
        };
        let sides = shapes.map(|s| view.side(s));
        if sides.iter().all(|s| *s == Side::Emitted) {
            continue;
        }
        let ifaces = [conn.a, conn.b];
        // One side in an emitted assembly, the other in nothing emitted: the part it was to hold
        // stays where it was built.
        let held = [0, 1].into_iter().find(|&i| {
            sides[i] == Side::Emitted
                && sides[1 - i] != Side::Emitted
                && view.in_assembly.get(shapes[i].0) == Some(&true)
        });
        if let Some(i) = held {
            let d = view.one_side(conn, ifaces[1 - i], shapes[1 - i], &sides[1 - i]);
            found.diagnostics.push(d);
        } else if sides.contains(&Side::Copy)
            && sides
                .iter()
                .all(|s| matches!(s, Side::Emitted | Side::Copy))
            && !view.identical_parts(shapes, &sides)
            && !made.contains(&view.connection(conn))
        {
            found.diagnostics.push(view.copies(conn, shapes, &sides));
        } else if let Some(i) = sides.iter().position(|s| *s == Side::Dead) {
            found.joins_nothing.insert(ci);
            found
                .diagnostics
                .push(view.nothing(conn, ifaces[i], shapes[i]));
        } else {
            found.not_checked.insert(ci);
        }
    }
    found
}

struct View<'d> {
    design: &'d Design,
    emitted: Vec<bool>,
    /// In a member of a deliverable with several members.
    in_assembly: Vec<bool>,
    /// Shapes built the same way (same operations, same numbers) have the same number.
    class: Vec<usize>,
    /// The shapes built from each shape.
    users: Vec<Vec<usize>>,
    /// The classes of what the deliverables are built from.
    emitted_classes: BTreeSet<usize>,
    /// Each member of a deliverable: its class, its construction and its name in words.
    members: Vec<(usize, Vec<bool>, String)>,
}

impl<'d> View<'d> {
    fn new(design: &'d Design, roots: &[ShapeId], emitted: Vec<bool>) -> Self {
        let class = classes(design);
        let n = design.shapes.len();
        let mut users = vec![Vec::new(); n];
        for shape in &design.shapes {
            for (_, input) in operands(design, shape) {
                if let Some(of) = users.get_mut(input.0) {
                    of.push(shape.id.0);
                }
            }
        }
        let emitted_classes = (0..n).filter(|&s| emitted[s]).map(|s| class[s]).collect();
        let graphs: Vec<AssemblyGraph> = crate::joint::deliverable_graphs(design, roots);
        let shapes_of = |g: &AssemblyGraph| g.parts.iter().map(|p| p.shape).collect::<Vec<_>>();
        let several: Vec<ShapeId> = graphs
            .iter()
            .filter(|g| g.parts.len() > 1)
            .flat_map(shapes_of)
            .collect();
        let in_assembly = construction_of(design, &several);
        let mut members = Vec::new();
        let mut seen = BTreeSet::new();
        for graph in &graphs {
            let names = member_display_names(design, graph);
            for (i, shape) in shapes_of(graph).into_iter().enumerate() {
                if seen.insert(shape) {
                    let of = construction_of(design, &[shape]);
                    let class = class.get(shape.0).copied().unwrap_or(usize::MAX);
                    members.push((class, of, member_in_words(&names, i)));
                }
            }
        }
        View {
            design,
            emitted,
            in_assembly,
            class,
            users,
            emitted_classes,
            members,
        }
    }

    /// The shapes built from `shape` that nothing is built from (itself, where nothing is).
    fn tops(&self, shape: ShapeId) -> Vec<usize> {
        let mut seen = BTreeSet::new();
        let mut open = vec![shape.0];
        let mut tops = Vec::new();
        while let Some(s) = open.pop() {
            if !seen.insert(s) {
                continue;
            }
            match self.users.get(s) {
                Some(users) if !users.is_empty() => open.extend(users),
                _ => tops.push(s),
            }
        }
        tops
    }

    fn side(&self, shape: ShapeId) -> Side {
        if self.emitted.get(shape.0) == Some(&true) {
            return Side::Emitted;
        }
        let tops = self.tops(shape);
        let copy = |s: &usize| {
            let class = self.class.get(*s);
            class.is_some_and(|c| self.emitted_classes.contains(c))
        };
        if tops.iter().all(copy) {
            Side::Copy
        } else if tops == [shape.0] && !self.design.named_shapes.contains(&shape) {
            Side::Dead
        } else {
            Side::Elsewhere
        }
    }

    /// The classes of the whole parts that a side is on: none for a copy of a feature.
    fn whole_parts(&self, shape: ShapeId, side: &Side) -> Option<BTreeSet<usize>> {
        if *side == Side::Emitted {
            let holds = self
                .members
                .iter()
                .filter(|m| m.1.get(shape.0) == Some(&true));
            return Some(holds.map(|m| m.0).collect());
        }
        let tops = self.tops(shape).into_iter();
        tops.map(|t| {
            let class = *self.class.get(t)?;
            self.members.iter().any(|m| m.0 == class).then_some(class)
        })
        .collect()
    }

    /// Whether the two sides are on two parts that are built alike (two equal legs, one of them
    /// emitted): a connector between those is not one that was meant for a single part.
    fn identical_parts(&self, shapes: [ShapeId; 2], sides: &[Side; 2]) -> bool {
        let [a, b] = [0, 1].map(|i| self.whole_parts(shapes[i], &sides[i]));
        a.zip(b).is_some_and(|(a, b)| !a.is_disjoint(&b))
    }

    /// Everything that says which connection `conn` is, by construction.
    fn connection(&self, conn: &Connector) -> String {
        let side = |i: usize| {
            let Some(i) = self.design.interfaces.get(i) else {
                return String::new();
            };
            let class = |s: ShapeId| self.class.get(s.0).copied();
            // `screw` makes a name of its own for every call.
            let name = match conn.kind {
                ConnectorKind::Screw { .. } => "",
                _ => &i.face.name,
            };
            format!(
                "{:?} {name} {:?} {:?}",
                class(i.face.shape),
                i.signature,
                i.locator.map(class)
            )
        };
        let mut sides = [side(conn.a), side(conn.b)];
        sides.sort();
        let bought: Vec<usize> = conn.bought().collect();
        format!("{} {bought:?} {sides:?}", conn.kind.name())
    }

    /// The emitted part that has a shape built like `shape` (else like what is built from it).
    fn twin(&self, shape: ShapeId) -> Option<&str> {
        let of = std::iter::once(shape.0).chain(self.tops(shape));
        let of: Vec<usize> = of.filter_map(|s| self.class.get(s).copied()).collect();
        of.into_iter().find_map(|class| {
            let has = |m: &&(usize, Vec<bool>, String)| {
                m.1.iter()
                    .enumerate()
                    .any(|(s, &in_it)| in_it && self.class.get(s) == Some(&class))
            };
            self.members.iter().find(has).map(|m| m.2.as_str())
        })
    }

    fn what(&self, conn: &Connector, iface: usize) -> String {
        match conn.kind {
            ConnectorKind::Screw { .. } if iface == conn.b => {
                "its placed `printed_thread`".to_owned()
            }
            ConnectorKind::Screw { .. } => "its placed `printed_thread_hole` cutter".to_owned(),
            _ => match self.design.interfaces.get(iface) {
                Some(i) => format!("its interface `{}`", i.face.name),
                None => "one of its interfaces".to_owned(),
            },
        }
    }

    fn labelled(&self, mut d: Diagnostic, iface: usize, shape: ShapeId, built: &str) -> Diagnostic {
        if let Some(shape) = self.design.shapes.get(shape.0) {
            if d.labels.iter().all(|l| l.span != shape.span) {
                d = d.with_label(Label::new(shape.span, built));
            }
        }
        if let Some(i) = self.design.interfaces.get(iface) {
            if i.span != d.span {
                d = d.with_label(Label::new(i.span, "its interface is provided here"));
            }
        }
        d
    }

    /// `E0368`: one side is in an emitted assembly, the other (`shape`) in no deliverable.
    fn one_side(&self, conn: &Connector, iface: usize, shape: ShapeId, side: &Side) -> Diagnostic {
        let what = self.what(conn, iface);
        let consumed = self.users.get(shape.0).is_some_and(|u| !u.is_empty());
        let twin = (*side == Side::Copy).then(|| self.twin(shape)).flatten();
        let (why, fix) = match twin {
            Some(part) if !consumed => (
                format!(
                    "is fused into / cut from nothing: it is built a second time, like a shape \
                     that {part} has (each call of a builder function makes a NEW shape: a \
                     separate copy, not the feature in the part)"
                ),
                "bind it once with `let` and use that name both where it is cut / fused into the \
                 part and in the connector; if it is another part of the same shape, emit it with \
                 the assembly",
            ),
            _ if consumed => (
                "is on a part that is in no emitted assembly".to_owned(),
                "emit that part with the assembly, or pass the shape you fused / cut into an \
                 emitted part",
            ),
            // Built into nothing: a second call of a builder function with other numbers and a
            // whole part left out of the `emit` look alike here, so both are named.
            _ => (
                "is fused into / cut from nothing — either a second call of a builder function \
                 (each call makes a NEW shape: a separate copy, not the feature in the part) or \
                 a whole part left out of the `emit`"
                    .to_owned(),
                "if it is a feature of a part, pass the shape you fused / cut into the part \
                 (bind it once with `let` and use that binding in both places); if it is a whole \
                 part, emit it with the assembly",
            ),
        };
        let d = Diagnostic::error(
            format!(
                "this {} joins a shape that is material of no emitted part: {what} {why}, so the \
                 connector would hold nothing in place — {fix}",
                conn.kind.name()
            ),
            conn.span,
        )
        .with_code("E0368");
        self.labelled(d, iface, shape, "built here; in no emitted part")
    }

    /// `E0368`: no side is in an emitted assembly, and the connector stands on second copies.
    fn copies(&self, conn: &Connector, shapes: [ShapeId; 2], sides: &[Side; 2]) -> Diagnostic {
        let copied = |i: &usize| sides[*i] == Side::Copy;
        let mut parts: Vec<&str> = [0, 1]
            .iter()
            .filter(|i| copied(i))
            .filter_map(|&i| self.twin(shapes[i]))
            .collect();
        parts.dedup();
        // Where the equal shape is the assembly itself, no one part has it.
        if parts.is_empty() {
            parts.push("the emitted assembly");
        }
        let joins = match [0, 1].iter().filter(|i| copied(i)).count() {
            2 => "two shapes that are in no emitted part",
            _ => "a shape that is in no emitted part",
        };
        let mut d = Diagnostic::error(
            format!(
                "this {} joins {joins}: built a second time, like what {} {} — each call of a \
                 builder function makes a NEW shape, so the connector holds nothing and nothing \
                 of it is checked. Bind each shape once with `let`, and use that name both where \
                 it is cut / fused into the part and in the connector",
                conn.kind.name(),
                parts.join(" and "),
                if parts.len() == 1 { "has" } else { "have" },
            ),
            conn.span,
        )
        .with_code("E0368");
        for (i, iface) in [conn.a, conn.b].into_iter().enumerate() {
            if copied(&i) {
                d = self.labelled(d, iface, shapes[i], "built here a second time");
            }
        }
        d
    }

    /// `W0368`: a side stands on a shape that no part has, and no emitted shape is built like it.
    fn nothing(&self, conn: &Connector, iface: usize, shape: ShapeId) -> Diagnostic {
        let d = Diagnostic::warning(
            format!(
                "this {} joins nothing that is emitted: {} is on a shape that is fused into / cut \
                 from nothing and has no name, so the connector is left out: it is not checked \
                 and `datum bom` lists nothing for it. Each call of a builder function makes a \
                 NEW shape: for a feature of a part, bind it once with `let` and use that name in \
                 both places",
                conn.kind.name(),
                self.what(conn, iface),
            ),
            conn.span,
        )
        .with_code("W0368");
        self.labelled(d, iface, shape, "built here; in no part")
    }
}

/// A number for every shape: the same one for shapes that are built the same way.
fn classes(design: &Design) -> Vec<usize> {
    // The profiles and paths that are built alike get one number, too: a second call of a builder
    // makes new ones. Each names only earlier ones.
    let mut seen = BTreeMap::new();
    let mut profiles: Vec<ProfileId> = Vec::new();
    for profile in &design.profiles {
        let mut profile: Profile = profile.clone();
        if let Profile::Offset { base, .. } | Profile::Fillet { base, .. } = &mut profile {
            *base = profiles.get(base.0).copied().unwrap_or(*base);
        }
        let next = ProfileId(profiles.len());
        profiles.push(*seen.entry(format!("{profile:?}")).or_insert(next));
    }
    let mut seen = BTreeMap::new();
    let mut paths: Vec<PathId> = Vec::new();
    for path in &design.paths {
        let mut path = path.clone();
        if let crate::ir::Path::Sub { base, .. } = &mut path {
            *base = paths.get(base.0).copied().unwrap_or(*base);
        }
        let next = PathId(paths.len());
        paths.push(*seen.entry(format!("{path:?}")).or_insert(next));
    }
    let profile = |p: &mut ProfileId| *p = profiles.get(p.0).copied().unwrap_or(*p);
    let mut seen = BTreeMap::new();
    let mut classes: Vec<usize> = Vec::new();
    for shape in &design.shapes {
        let Shape {
            mut kind, inputs, ..
        } = shape.clone();
        let class_of = |s: ShapeId| classes.get(s.0).copied().unwrap_or(s.0);
        for named in crate::seating::sub_shapes(&mut kind) {
            *named = ShapeId(class_of(*named));
        }
        let mut asset = None;
        match &mut kind {
            ShapeKind::RevolveProfile { profile: p, .. }
            | ShapeKind::Extrude { profile: p, .. } => profile(p),
            ShapeKind::Sweep { profile: p, path } => {
                profile(p);
                *path = paths.get(path.0).copied().unwrap_or(*path);
            }
            ShapeKind::SweepSections {
                profiles: several,
                path,
            } => {
                several.iter_mut().for_each(profile);
                *path = paths.get(path.0).copied().unwrap_or(*path);
            }
            ShapeKind::Loft {
                profiles: several, ..
            } => several.iter_mut().for_each(profile),
            ShapeKind::PlacedLoft { sections } => {
                sections.iter_mut().for_each(|s| profile(&mut s.profile));
            }
            ShapeKind::ImportedSolid { asset: a } | ShapeKind::ImportedAssembly { asset: a } => {
                asset = Some((
                    design.imported_assets.get(a.0),
                    design.asset_products.get(a),
                ));
                a.0 = 0;
            }
            _ => {}
        }
        let inputs: Vec<usize> = inputs.iter().map(|&i| class_of(i)).collect();
        let next = classes.len();
        let key = format!("{kind:?} {asset:?} {inputs:?}");
        classes.push(*seen.entry(key).or_insert(next));
    }
    classes
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::pipeline::compile;

    /// Two plates with a hole each, glued; `rest` follows in `main`.
    fn plates(rest: &str) -> String {
        format!(
            r#"
struct Hole {{ d: Length }}
fn hole(d: Length, z: Length, h: Length) -> Solid {{
    return move(cylinder(d, h, datum_z()), -10mm, 0mm, z);
}}
fn mark(x: Length) -> Solid {{ return move(cylinder(2mm, 1mm, datum_z()), x, 0mm, 5mm); }}
fn base_of(pilot: Solid) -> Solid {{
    return cut(move(box(40mm, 20mm, 5mm), -20mm, -10mm, 0mm), pilot);
}}
fn lid_of(through: Solid) -> Solid {{
    return cut(move(box(40mm, 20mm, 5mm), -20mm, -10mm, 5mm), through);
}}
fn pilot_hole() -> Solid {{ return hole(2.5mm, 2mm, 3mm); }}
fn through_hole() -> Solid {{ return hole(3.4mm, 5mm, 5mm); }}
fn base_part() -> Solid {{ return base_of(pilot_hole()); }}
fn lid_part() -> Solid {{ return lid_of(through_hole()); }}
fn main() {{
    process fdm;
    let pilot = pilot_hole();
    let through = through_hole();
    let base = base_of(pilot);
    let lid = lid_of(through);
    glue(provide(base.top, Hole {{ d: 2mm }}, mark(10mm)),
         provide(lid.under, Hole {{ d: 2mm }}, mark(10mm)));
    {rest}
}}
"#
        )
    }

    fn bolt(a: &str, b: &str) -> String {
        format!(
            "bolt(provide({a}, Hole {{ d: 2.5mm }}, mark(-10mm)),
                  provide({b}, Hole {{ d: 3.4mm }}, mark(-10mm)), cap_screw(M3, 30));"
        )
    }

    /// Every diagnostic with code `E0368` or `W0368`, and how many connectors are not checked and
    /// join nothing.
    fn told(source: &str) -> (Vec<(String, String)>, usize, usize) {
        let r = compile(source);
        let others: Vec<_> = r
            .diagnostics
            .iter()
            .filter(|d| !matches!(d.code.as_deref(), Some("E0368" | "W0368")))
            .filter(|d| d.severity == crate::diag::Severity::Error)
            .collect();
        // A source that does not compile would say nothing of any connector.
        assert!(others.is_empty(), "{others:?}");
        let found = r
            .diagnostics
            .iter()
            .filter(|d| matches!(d.code.as_deref(), Some("E0368" | "W0368")))
            .map(|d| (d.code.clone().unwrap_or_default(), d.message.clone()))
            .collect();
        let roots: Vec<_> = r.emits.iter().filter_map(|e| e.shape).collect();
        let design = r.design.expect("an IR");
        let unjoined = unjoined(&design, &roots);
        (
            found,
            unjoined.not_checked.len(),
            unjoined.joins_nothing.len(),
        )
    }

    fn codes(source: &str) -> Vec<String> {
        told(source).0.into_iter().map(|(code, _)| code).collect()
    }

    #[test]
    fn a_bolt_between_second_copies_of_two_holes_is_e0368_that_names_both_parts() {
        let call = bolt("pilot_hole().wall", "through_hole().wall");
        let (found, ..) = told(&plates(&format!("{call} emit assembly(base, lid);")));
        assert_eq!(found.len(), 1, "{found:?}");
        assert_eq!(found[0].0, "E0368");
        let m = &found[0].1;
        assert!(m.contains("`base` (part #0) and `lid` (part #1)"), "{m}");
        assert!(m.contains("makes a NEW shape"), "{m}");
        assert!(m.contains("`let`"), "{m}");
    }

    #[test]
    fn the_bolt_between_the_bound_holes_is_made() {
        let call = bolt("pilot.wall", "through.wall");
        let source = plates(&format!("{call} emit assembly(base, lid);"));
        assert_eq!(told(&source), (vec![], 0, 0));
    }

    #[test]
    fn a_second_copy_that_has_a_name_is_e0368_too() {
        let call = bolt("p.wall", "t.wall");
        let source = plates(&format!(
            "let p = pilot_hole(); let t = through_hole(); {call} emit assembly(base, lid);"
        ));
        assert_eq!(codes(&source), ["E0368"]);
    }

    #[test]
    fn the_connector_on_the_parts_built_again_is_e0368() {
        let source = plates(
            "glue(provide(base_part().top, Hole { d: 2mm }, mark(3mm)),
                  provide(lid_part().under, Hole { d: 2mm }, mark(3mm)));
             emit assembly(base, lid);",
        );
        assert_eq!(codes(&source), ["E0368"]);
    }

    #[test]
    fn a_hole_with_other_numbers_that_is_cut_into_nothing_is_w0368() {
        let call = bolt("hole(2.6mm, 2mm, 3mm).wall", "hole(3.6mm, 5mm, 5mm).wall");
        let source = plates(&format!("{call} emit assembly(base, lid);"));
        let (found, not_checked, nothing) = told(&source);
        assert_eq!(found.len(), 1, "{found:?}");
        assert_eq!(found[0].0, "W0368");
        assert_eq!((not_checked, nothing), (0, 1));
        let r = compile(&source);
        assert!(r.accepted());
        let bom = crate::bom::Bom::of_emits(&r.design.expect("an IR"), &r.emits);
        assert!(bom.is_empty(), "{}", bom.render());
    }

    #[test]
    fn a_file_that_emits_one_part_of_the_machine_is_told_nothing() {
        let call = bolt("pilot.wall", "through.wall");
        for emit in ["emit lid;", "emit base;", "emit lid_part();"] {
            let (found, _, nothing) = told(&plates(&format!("{call} {emit}")));
            assert_eq!((found, nothing), (vec![], 0), "{emit}");
        }
        // Both parts built again for the print file, the machine's own are not emitted.
        let (found, not_checked, _) = told(&plates(&format!("{call} emit mark(0mm);")));
        assert_eq!((found, not_checked), (vec![], 2));
    }

    #[test]
    fn a_connector_of_one_of_two_deliverables_is_fine_for_both() {
        let call = bolt("pilot.wall", "through.wall");
        let source = plates(&format!(
            "{call} emit assembly(base, lid); emit base_part();"
        ));
        assert_eq!(told(&source), (vec![], 0, 0));
    }

    #[test]
    fn a_connector_between_two_equal_parts_of_which_one_is_emitted_is_left_out() {
        let source = plates(
            "let l1 = box(8mm, 8mm, 30mm);
             let l2 = box(8mm, 8mm, 30mm);
             glue(provide(l1.side, Hole { d: 2mm }, mark(3mm)),
                  provide(l2.side, Hole { d: 2mm }, mark(3mm)));
             emit assembly(base, lid);
             emit l1;",
        );
        let (found, not_checked, _) = told(&source);
        assert_eq!((found, not_checked), (vec![], 1));
    }

    #[test]
    fn a_hole_of_a_part_that_is_not_emitted_is_no_second_copy() {
        // `other` has a pilot hole built like the one in `base`, and is a part of its own.
        let call = bolt("h.wall", "t.wall");
        let source = plates(&format!(
            "let h = pilot_hole(); let t = hole(3.4mm, 9mm, 5mm);
             let other = cut(cut(box(30mm, 30mm, 9mm), h), t);
             {call} emit assembly(base, lid);"
        ));
        assert_eq!(told(&source), (vec![], 1, 0));
    }

    #[test]
    fn holes_of_a_pattern_that_is_built_twice_are_e0368() {
        let source = plates(
            "let row = linear_pattern(pilot_hole(), 2, 8mm, datum_z());
             let second = cut(box(30mm, 30mm, 5mm), row);
             glue(provide(linear_pattern(pilot_hole(), 2, 8mm, datum_z()).wall,
                          Hole { d: 2mm }, mark(3mm)),
                  provide(linear_pattern(through_hole(), 2, 8mm, datum_z()).wall,
                          Hole { d: 2mm }, mark(4mm)));
             let wide = cut(box(30mm, 30mm, 6mm),
                 linear_pattern(through_hole(), 2, 8mm, datum_z()));
             emit assembly(base, lid);
             emit second;
             emit wide;",
        );
        assert_eq!(codes(&source), ["E0368"]);
    }

    #[test]
    fn a_pivot_on_second_copies_is_e0368() {
        let source = plates(
            "pivot(provide(pilot_hole().axis, Hole { d: 2.5mm }, mark(3mm)),
                   provide(through_hole().axis, Hole { d: 3.4mm }, mark(3mm)));
             emit assembly(base, lid);",
        );
        assert_eq!(codes(&source), ["E0368"]);
    }

    /// The `screw` of the issue: the hole and the thread are both built a second time.
    #[test]
    fn a_screw_between_second_copies_is_e0368() {
        let source = r#"
fn th() -> Solid { return printed_thread(6mm, 1mm, 5mm); }
fn hole_at() -> Solid {
    return move(rotate(printed_thread_hole(6mm, 1mm, 8mm), 1, 0, 0, 180deg), 10mm, 10mm, 12mm);
}
fn bolt_with(t: Solid) -> Solid {
    let shoulder = move(cylinder(7mm, 4.2mm, datum_z()), 0mm, 0mm, -4.2mm);
    let head = move(extrude(regular_profile(6, 10mm), 4mm, datum_z()), 0mm, 0mm, -8.2mm);
    return fuse(head, shoulder, t);
}
fn main() {
    process fdm;
    let block = cut(box(20mm, 20mm, 12mm), hole_at());
    let bolt = bolt_with(th());
    screw(hole_at(), th());
    emit assembly(block, bolt);
}
"#;
        let (found, ..) = told(source);
        assert_eq!(found.len(), 1, "{found:?}");
        assert_eq!(found[0].0, "E0368");
        assert!(found[0].1.contains("`block`"), "{}", found[0].1);
    }
}
