//! Connectors that no deliverable has: a side is in no emitted part, or the two sides are in two
//! separate emits.
//!
//! A file may emit some parts of a machine only, while its functions write all connectors: these are
//! left out without a word. What a connector of an author's second call of a builder function stands
//! on is told apart by the construction: it is a copy of something that IS emitted.

use std::collections::{BTreeMap, BTreeSet};

use crate::assembly::{member_display_names, member_in_words};
use crate::diag::{Diagnostic, Label};
use crate::history::strip_rigid_transforms;
use crate::ir::{
    Connector, ConnectorKind, Design, MechKind, PathId, Profile, ProfileId, RideAssembly, Shape,
    ShapeId, ShapeKind,
};
use crate::seating::{construction_of, operands};
use crate::span::Span;

/// The connectors that the deliverables do not have, by index into [`Design::connectors`].
#[derive(Debug, Default)]
pub struct Unjoined {
    /// `E0368` and `W0368`, one for each code and call, in connector order.
    pub(crate) diagnostics: Vec<Diagnostic>,
    /// Those of `W0368`: they join nothing, so nothing is bought for them.
    pub joins_nothing: BTreeSet<usize>,
    /// Those that no one deliverable holds, of which nothing is said: they are not checked.
    pub not_checked: BTreeSet<usize>,
    /// Those of `not_checked` whose two sides are emitted, each in an `emit` of its own.
    pub apart: BTreeSet<usize>,
    /// Those written a second time on shapes that are not emitted: the emitted ones have them,
    /// so nothing more is bought.
    pub repeats: BTreeSet<usize>,
}

/// What a side of a connector stands on.
#[derive(Clone, Copy, PartialEq)]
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
    let sides_of = |c: &Connector| {
        let shape = |i: usize| design.interfaces.get(i).map(|i| i.face.shape);
        Some([shape(c.a)?, shape(c.b)?])
    };
    // Whether one deliverable has both sides of each connector.
    let mut together = vec![false; design.connectors.len()];
    let mut emitted = vec![false; design.shapes.len()];
    for &root in roots {
        let of = construction_of(design, &[root]);
        let has = |s: ShapeId| of.get(s.0) == Some(&true);
        for (held, c) in together.iter_mut().zip(&design.connectors) {
            *held |= sides_of(c).is_some_and(|s| s.into_iter().all(has));
        }
        emitted.iter_mut().zip(&of).for_each(|(e, &o)| *e |= o);
    }
    let checked = |(c, &held): (&Connector, &bool)| held || sides_of(c).is_none();
    if design.connectors.iter().zip(&together).all(checked) {
        return found;
    }
    let view = View::new(design, roots, emitted);
    // The connections that are written on emitted parts, and those of them that are checked.
    let mut made = BTreeSet::new();
    let mut held_alike = BTreeSet::new();
    for (conn, &held) in design.connectors.iter().zip(&together) {
        let all_emitted = sides_of(conn)
            .is_some_and(|s| s.into_iter().all(|s| view.emitted.get(s.0) == Some(&true)));
        if all_emitted {
            let written = view.written(conn);
            if held {
                held_alike.insert(written.clone());
            }
            made.insert(written);
        }
    }
    // One diagnostic for each code and call, with the number of connectors that it is true of.
    let mut told: Vec<(&str, Span, usize, Diagnostic)> = Vec::new();
    let mut tell = |code, span, of: &dyn Fn() -> Diagnostic| match told
        .iter_mut()
        .find(|t| t.0 == code && t.1 == span)
    {
        Some(t) => t.2 += 1,
        None => told.push((code, span, 1, of())),
    };
    for (ci, conn) in design.connectors.iter().enumerate() {
        let Some(shapes) = sides_of(conn) else {
            continue;
        };
        let sides = shapes.map(|s| view.side(s));
        if sides.iter().all(|s| *s == Side::Emitted) {
            if together.get(ci) == Some(&false) && !held_alike.contains(&view.written(conn)) {
                found.not_checked.insert(ci);
                found.apart.insert(ci);
            }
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
            tell("E0368", conn.span, &|| {
                view.one_side(conn, ifaces[1 - i], shapes[1 - i], sides[1 - i])
            });
        } else if made.contains(&view.written(conn)) {
            found.repeats.insert(ci);
        } else if sides.contains(&Side::Copy)
            && sides
                .iter()
                .all(|s| matches!(s, Side::Emitted | Side::Copy))
            && !view.identical_parts(shapes, sides)
        {
            tell("E0368", conn.span, &|| view.copies(conn, shapes, sides));
        } else if let Some(i) = sides.iter().position(|s| *s == Side::Dead) {
            found.joins_nothing.insert(ci);
            tell("W0368", conn.span, &|| {
                view.nothing(conn, ifaces[i], shapes[i])
            });
        } else {
            found.not_checked.insert(ci);
        }
    }
    found.diagnostics = told
        .into_iter()
        .map(|(_, _, n, mut d)| {
            if n > 1 {
                d.message = format!(
                    "{}. This call writes {n} connectors of which this is true",
                    d.message
                );
            }
            d
        })
        .collect();
    found
}

/// The word that stands in the source for a connector of this kind.
fn word(kind: ConnectorKind) -> &'static str {
    match kind {
        ConnectorKind::Coaxial | ConnectorKind::FaceMate | ConnectorKind::GearMesh => "connect",
        ConnectorKind::Bolted { .. } | ConnectorKind::BoltedWithWasher { .. } => "bolt",
        ConnectorKind::Bayonet { .. } => "bayonet",
        ConnectorKind::Glued => "glue",
        ConnectorKind::Nested => "nest",
        ConnectorKind::PanelMount => "panel_mount",
        ConnectorKind::Ball { .. }
        | ConnectorKind::Hinge { .. }
        | ConnectorKind::Peg { .. }
        | ConnectorKind::Lock { .. }
        | ConnectorKind::Dovetail { .. } => "joint",
        ConnectorKind::Ride { .. } => "ride",
        ConnectorKind::Screw { .. } => "screw",
        ConnectorKind::Pivot { .. } => "pivot",
        ConnectorKind::Flexure { .. } => "flexure_joint",
        ConnectorKind::Slide { .. } => "slide",
        ConnectorKind::Rail { .. } => "rail",
        ConnectorKind::PathRail { .. } => "rail_along",
        ConnectorKind::Rest { .. } => "rest",
        ConnectorKind::Motions { .. } => kind.name(),
        ConnectorKind::Attach => "attach",
    }
}

/// `text` (a `Debug` output) with minus zero written as zero, outside of its strings.
fn plain(text: String) -> String {
    if !text.contains("-0.0") {
        return text;
    }
    let mut out = String::with_capacity(text.len());
    let (mut quoted, mut escaped) = (false, false);
    let mut rest = text.as_str();
    while let Some(c) = rest.chars().next() {
        let after = rest.strip_prefix("-0.0").filter(|after| {
            !quoted && !after.starts_with(|c: char| c.is_ascii_digit() || c == 'e')
        });
        if let Some(after) = after {
            out.push_str("0.0");
            rest = after;
            continue;
        }
        if c == '"' && !escaped {
            quoted = !quoted;
        }
        escaped = c == '\\' && !escaped;
        out.push(c);
        rest = &rest[c.len_utf8()..];
    }
    out
}

struct View<'d> {
    design: &'d Design,
    emitted: Vec<bool>,
    /// In a member of a deliverable with several members.
    in_assembly: Vec<bool>,
    /// Shapes built the same way (same operations, same numbers) have the same number.
    class: Vec<usize>,
    /// The same for paths.
    paths: Vec<PathId>,
    /// The shapes built from each shape.
    users: Vec<Vec<usize>>,
    /// Whether all that is built from a shape is built like something emitted.
    only_copies: Vec<bool>,
    /// Each member of a deliverable: its class without its outer moves, and its name in words.
    members: Vec<(usize, String)>,
    /// The index into `members` of a member's shape.
    member_of: BTreeMap<usize, usize>,
}

impl<'d> View<'d> {
    fn new(design: &'d Design, roots: &[ShapeId], emitted: Vec<bool>) -> Self {
        let (class, paths) = classes(design);
        let n = design.shapes.len();
        let mut users = vec![Vec::new(); n];
        for shape in &design.shapes {
            for (_, input) in operands(design, shape) {
                if let Some(of) = users.get_mut(input.0) {
                    of.push(shape.id.0);
                }
            }
        }
        let emitted_classes: BTreeSet<usize> =
            (0..n).filter(|&s| emitted[s]).map(|s| class[s]).collect();
        // A shape is built from shapes with smaller ids only.
        let mut only_copies = vec![false; n];
        for s in (0..n).rev() {
            only_copies[s] = match users[s].as_slice() {
                [] => emitted_classes.contains(&class[s]),
                of => of.iter().all(|&u| only_copies[u]),
            };
        }
        let mut several = Vec::new();
        let mut members = Vec::new();
        let mut member_of = BTreeMap::new();
        for graph in &crate::joint::deliverable_graphs(design, roots) {
            let names = member_display_names(design, graph);
            for (i, part) in graph.parts.iter().enumerate() {
                let shape = part.shape;
                if graph.parts.len() > 1 {
                    several.push(shape);
                }
                member_of.entry(shape.0).or_insert_with(|| {
                    let whole = strip_rigid_transforms(design, shape);
                    let class = class.get(whole.0).copied().unwrap_or(usize::MAX);
                    members.push((class, member_in_words(&names, i)));
                    members.len() - 1
                });
            }
        }
        View {
            design,
            emitted,
            in_assembly: construction_of(design, &several),
            class,
            paths,
            users,
            only_copies,
            members,
            member_of,
        }
    }

    /// `from` and all that is built from them.
    fn above(&self, from: impl IntoIterator<Item = usize>) -> BTreeSet<usize> {
        let mut seen = BTreeSet::new();
        let mut open: Vec<usize> = from.into_iter().collect();
        while let Some(s) = open.pop() {
            if seen.insert(s) {
                open.extend(self.users.get(s).into_iter().flatten());
            }
        }
        seen
    }

    /// The members that have one of `shapes` in their construction, the first one first.
    fn holders(&self, shapes: impl IntoIterator<Item = usize>) -> BTreeSet<usize> {
        let above = self.above(shapes).into_iter();
        above
            .filter_map(|s| self.member_of.get(&s).copied())
            .collect()
    }

    /// The shapes built from `shape` that nothing is built from (itself, where nothing is).
    fn tops(&self, shape: ShapeId) -> Vec<usize> {
        let mut tops = self.above([shape.0]);
        tops.retain(|&s| self.users.get(s).is_none_or(Vec::is_empty));
        tops.into_iter().collect()
    }

    fn side(&self, shape: ShapeId) -> Side {
        if self.emitted.get(shape.0) == Some(&true) {
            Side::Emitted
        } else if self.only_copies.get(shape.0) == Some(&true) {
            Side::Copy
        } else if self.users.get(shape.0).is_none_or(Vec::is_empty)
            && !self.design.named_shapes.contains(&shape)
        {
            Side::Dead
        } else {
            Side::Elsewhere
        }
    }

    /// The classes of the whole parts that a side is on, moved or turned as they may be: none for
    /// a copy of a feature.
    fn whole_parts(&self, shape: ShapeId, side: Side) -> Option<BTreeSet<usize>> {
        let class_of = |m: usize| self.members.get(m).map(|m| m.0);
        if side == Side::Emitted {
            let holds = self.holders([shape.0]).into_iter();
            return Some(holds.filter_map(class_of).collect());
        }
        let tops = self.tops(shape).into_iter();
        tops.map(|t| {
            let whole = strip_rigid_transforms(self.design, ShapeId(t));
            let class = *self.class.get(whole.0)?;
            self.members.iter().any(|m| m.0 == class).then_some(class)
        })
        .collect()
    }

    /// Whether the two sides are on two parts that are built alike (two equal legs, one of them
    /// emitted): a connector between those is not one that was meant for a single part.
    fn identical_parts(&self, shapes: [ShapeId; 2], sides: [Side; 2]) -> bool {
        let [a, b] = [0, 1].map(|i| self.whole_parts(shapes[i], sides[i]));
        a.zip(b).is_some_and(|(a, b)| !a.is_disjoint(&b))
    }

    fn class_of(&self, shape: ShapeId) -> Option<usize> {
        self.class.get(shape.0).copied()
    }

    /// A bought part by its designation and sizes, whichever call wrote it.
    fn hardware(&self, index: usize) -> String {
        let part = self.design.standard_parts.get(index);
        format!(
            "{:?}",
            part.map(|p| (&p.designation, p.kind.name(), &p.dimensions))
        )
    }

    /// Everything that the author wrote of `conn`, by value: two connectors with the same are one
    /// connection written twice.
    fn written(&self, conn: &Connector) -> String {
        let generated = |side: usize| match conn.kind {
            // Names with a running number, which datum makes for every call.
            ConnectorKind::Screw { .. }
            | ConnectorKind::Ball { .. }
            | ConnectorKind::Hinge { .. }
            | ConnectorKind::Peg { .. }
            | ConnectorKind::Lock { .. }
            | ConnectorKind::Dovetail { .. }
            | ConnectorKind::Ride { .. } => true,
            ConnectorKind::PathRail { .. } => side == 0,
            _ => false,
        };
        let side = |(side, i): (usize, usize)| {
            let Some(iface) = self.design.interfaces.get(i) else {
                return String::new();
            };
            let name = if generated(side) {
                ""
            } else {
                &iface.face.name
            };
            format!(
                "{:?} {name:?} {:?} {:?} {:?} {:?} {:?}",
                self.class_of(iface.face.shape),
                iface.signature,
                self.design.interface_values.get(&i),
                self.design.interface_texts.get(&i),
                iface.locator.and_then(|s| self.class_of(s)),
                iface.frame,
            )
        };
        let mut sides = [(0, conn.a), (1, conn.b)].map(side);
        // These say the same with their two sides swapped.
        if matches!(
            conn.kind,
            ConnectorKind::Glued
                | ConnectorKind::Coaxial
                | ConnectorKind::FaceMate
                | ConnectorKind::GearMesh
        ) {
            sides.sort();
        }
        let hardware = |i: Option<usize>| i.map(|i| self.hardware(i));
        let panel_nut = conn.panel_nut.map(|n| {
            let nut = match n.nut {
                crate::ir::NutRef::Standard(i) => self.hardware(i),
                crate::ir::NutRef::Solid(s) => format!("{:?}", self.class_of(s)),
            };
            (nut, n.panel_t)
        });
        plain(format!(
            "{} {sides:?} {:?} {:?} {:?} {panel_nut:?} {:?} {:?}",
            self.of_kind(conn.kind),
            hardware(conn.fastener()),
            hardware(conn.washer()),
            hardware(conn.nut),
            conn.cd_override,
            conn.intended_free,
        ))
    }

    /// What the kind of a connector says, with no number that only counts.
    fn of_kind(&self, kind: ConnectorKind) -> String {
        let design = self.design;
        let class = |s: ShapeId| self.class_of(s);
        let path = |p: PathId| self.paths.get(p.0).copied();
        match kind {
            // Its hardware is written by the caller.
            ConnectorKind::Bolted { .. } => "bolt".to_owned(),
            ConnectorKind::BoltedWithWasher { .. } => "bolt with washer".to_owned(),
            ConnectorKind::Coaxial
            | ConnectorKind::FaceMate
            | ConnectorKind::GearMesh
            | ConnectorKind::Bayonet { .. }
            | ConnectorKind::Glued
            | ConnectorKind::Nested
            | ConnectorKind::PanelMount
            | ConnectorKind::Attach => format!("{kind:?}"),
            ConnectorKind::Ball { joint }
            | ConnectorKind::Hinge { joint }
            | ConnectorKind::Peg { joint }
            | ConnectorKind::Lock { joint } => {
                let of = design.joints.get(joint).map(|j| {
                    let lock = j.ext.lock.map(|l| (l.dims, class(l.shape)));
                    let tongue = j.ext.tongue.map(|t| (t.dims, t.views.map(class)));
                    format!(
                        "{:?}",
                        (
                            (j.kind, j.style, j.range, j.hold, j.hold_set, j.max_insert),
                            (j.sized_for, &j.sizing, &j.dims),
                            (class(j.mover), class(j.receiver), lock, tongue, j.ext.peg),
                        )
                    )
                });
                format!("{} {of:?}", kind.name())
            }
            ConnectorKind::Pivot { joint }
            | ConnectorKind::Flexure { joint }
            | ConnectorKind::Slide { joint }
            | ConnectorKind::Rail { joint }
            | ConnectorKind::PathRail { joint }
            | ConnectorKind::Motions { joint, .. }
            | ConnectorKind::Rest { joint } => {
                let of = design.mech_joints.get(joint).map(|j| {
                    let more = match j.kind {
                        MechKind::Motions(ms) => Some(format!("{ms:?} {:?}", j.additional)),
                        MechKind::PathRail { rail } => design.path_rails.get(rail).map(|r| {
                            format!("{:?}", (path(r.path), class(r.track), r.home, r.home_frame))
                        }),
                        MechKind::Flexure { site } => design
                            .spring_sites
                            .get(site.0)
                            .and_then(|s| design.springs.get(s.spring.0))
                            .map(|s| format!("{:?}", s.kind)),
                        _ => None,
                    };
                    format!("{:?}", (j.range, j.at, j.fit, more))
                });
                format!("{} {of:?}", kind.name())
            }
            ConnectorKind::Screw { screw } => {
                let of = design.screws.get(screw).map(|s| (s.engaged, s.turning));
                format!("screw {of:?}")
            }
            ConnectorKind::Dovetail { dovetail } => {
                let of = design.dovetails.get(dovetail).map(|d| {
                    let flags = (d.hold, d.hold_set, d.fit_set, d.supported);
                    format!("{:?}", (&d.dims, flags, class(d.tail), class(d.socket)))
                });
                format!("dovetail {of:?}")
            }
            ConnectorKind::Ride { ride, link } => {
                let of = design.rides.get(ride).map(|r| {
                    let links: Vec<_> = r.links.iter().map(|&l| class(l)).collect();
                    let tensioner = r.tensioner.as_ref().map(|t| {
                        let idler = t.idler.and_then(class);
                        (&t.points, t.direction, t.travel, idler)
                    });
                    let wheels: Vec<_> = r
                        .wheels
                        .iter()
                        .map(|w| (class(w.part), w.center, w.axis, w.pitch_radius))
                        .collect();
                    let assembly = match r.assembly {
                        RideAssembly::LayIn => (0, None, None),
                        RideAssembly::DropIn { direction, .. } => (1, None, Some(direction)),
                        RideAssembly::Thread {
                            entry, direction, ..
                        } => (2, Some(entry), direction),
                    };
                    format!(
                        "{:?}",
                        (
                            (class(r.track), path(r.path), links),
                            (r.phase, tensioner, wheels, assembly),
                        )
                    )
                });
                format!("ride {link} {of:?}")
            }
        }
    }

    /// The emitted part that has a shape built like `shape` (else like what is built from it).
    fn twin(&self, shape: ShapeId) -> Option<&str> {
        let of = std::iter::once(shape.0).chain(self.tops(shape));
        let of: Vec<usize> = of.filter_map(|s| self.class.get(s).copied()).collect();
        of.into_iter().find_map(|class| {
            let alike = (0..self.class.len()).filter(|&s| self.class[s] == class);
            let first = self.holders(alike).into_iter().next()?;
            self.members.get(first).map(|m| m.1.as_str())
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
    fn one_side(&self, conn: &Connector, iface: usize, shape: ShapeId, side: Side) -> Diagnostic {
        let what = self.what(conn, iface);
        let consumed = self.users.get(shape.0).is_some_and(|u| !u.is_empty());
        let twin = (side == Side::Copy).then(|| self.twin(shape)).flatten();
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
                "this `{}` joins a shape that is material of no emitted part: {what} {why}, so \
                 the connector would hold nothing in place — {fix}",
                word(conn.kind)
            ),
            conn.span,
        )
        .with_code("E0368");
        self.labelled(d, iface, shape, "built here; in no emitted part")
    }

    /// `E0368`: no side is in an emitted assembly, and the connector stands on second copies.
    fn copies(&self, conn: &Connector, shapes: [ShapeId; 2], sides: [Side; 2]) -> Diagnostic {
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
                "this `{}` joins {joins}: built a second time, like what {} {} — each call of a \
                 builder function makes a NEW shape, so the connector holds nothing and nothing \
                 of it is checked. Bind each shape once with `let`, and use that name both where \
                 it is cut / fused into the part and in the connector",
                word(conn.kind),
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
                "this `{}` joins nothing that is emitted: {} is on a shape that is fused into / cut \
                 from nothing and has no name, so the connector is left out: it is not checked \
                 and `datum bom` lists nothing for it. Each call of a builder function makes a \
                 NEW shape: for a feature of a part, bind it once with `let` and use that name in \
                 both places",
                word(conn.kind),
                self.what(conn, iface),
            ),
            conn.span,
        )
        .with_code("W0368");
        self.labelled(d, iface, shape, "built here; in no part")
    }
}

/// A number for every shape and every path: the same one for those that are built the same way.
fn classes(design: &Design) -> (Vec<usize>, Vec<PathId>) {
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
        profiles.push(*seen.entry(plain(format!("{profile:?}"))).or_insert(next));
    }
    let mut seen = BTreeMap::new();
    let mut paths: Vec<PathId> = Vec::new();
    for path in &design.paths {
        let mut path = path.clone();
        if let crate::ir::Path::Sub { base, .. } = &mut path {
            *base = paths.get(base.0).copied().unwrap_or(*base);
        }
        let next = PathId(paths.len());
        paths.push(*seen.entry(plain(format!("{path:?}"))).or_insert(next));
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
        let value = plain(format!("{kind:?} {asset:?} {inputs:?}"));
        classes.push(*seen.entry(value).or_insert(next));
    }
    (classes, paths)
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

    /// The plates, glue and bolt in a function, so that `main` builds the machine twice.
    #[test]
    fn a_machine_that_is_built_a_second_time_is_told_nothing_and_buys_one_screw() {
        let call = bolt("pilot.wall", "through.wall");
        let all = plates("");
        let (helpers, _) = all.split_once("fn main()").expect("the main of the plates");
        let source = format!(
            "{helpers}
             fn machine() -> Part {{
                 let pilot = pilot_hole();
                 let through = through_hole();
                 let base = base_of(pilot);
                 let lid = lid_of(through);
                 glue(provide(base.top, Hole {{ d: 2mm }}, mark(10mm)),
                      provide(lid.under, Hole {{ d: 2mm }}, mark(10mm)));
                 {call}
                 return assembly(base, lid);
             }}
             fn main() {{ process fdm; let spare = machine(); emit machine(); }}"
        );
        assert_eq!(told(&source), (vec![], 0, 0));
        let r = compile(&source);
        let bom = crate::bom::Bom::of_emits(&r.design.expect("an IR"), &r.emits);
        assert_eq!(bom.total_qty(), 1, "{}", bom.render());
    }

    #[test]
    fn a_rail_along_that_is_built_a_second_time_is_told_nothing() {
        let source = r#"
struct Seat { d: Length }
fn main() { process fdm; let spare = machine(); emit machine(); }
fn machine() -> Part {
    let path = point_path([(0mm, 0mm, 0mm), (100mm, 0mm, 0mm)], (0, 0, 1));
    let track = sweep(polygon_profile([(-12mm, -3mm), (12mm, -3mm), (12mm, 0mm), (-12mm, 0mm)]), path);
    let carriage = on_path(move(box(10mm, 3mm, 10mm), -5mm, 0.5mm, -5mm), path, 40mm);
    let frame = on_path(cylinder(0.1mm, 0.1mm, datum_z()), path, 40mm);
    rail_along(track, provide(carriage.rail, Seat { d: 1mm }, frame), path, 20mm, 80mm);
    return assembly(track, carriage);
}
"#;
        assert_eq!(told(source), (vec![], 0, 0));
    }

    #[test]
    fn an_equal_leg_that_is_emitted_moved_or_turned_is_still_the_same_leg() {
        for emit in [
            "move(l1, 50mm, 0mm, 0mm)",
            "rotate(l1, 1, 0, 0, 90deg)",
            "move(rotate(l1, 1, 0, 0, 90deg), 50mm, 0mm, 0mm)",
        ] {
            let source = plates(&format!(
                "let l1 = box(8mm, 8mm, 30mm);
                 let l2 = box(8mm, 8mm, 30mm);
                 glue(provide(l1.side, Hole {{ d: 2mm }}, mark(3mm)),
                      provide(l2.side, Hole {{ d: 2mm }}, mark(3mm)));
                 emit assembly(base, lid);
                 emit {emit};"
            ));
            let (found, not_checked, _) = told(&source);
            assert_eq!((found, not_checked), (vec![], 1), "{emit}");
        }
    }

    /// What the second writing changes is not in the machine, so it is told.
    #[test]
    fn a_second_writing_with_another_range_or_screw_is_e0368() {
        let pivot = |a: &str, b: &str, range: &str| {
            format!(
                "pivot(provide({a}, Hole {{ d: 2.5mm }}, mark(-10mm)),
                       provide({b}, Hole {{ d: 3.4mm }}, mark(-10mm)), {range});"
            )
        };
        let screwed =
            |a: &str, b: &str, screw: &str| bolt(a, b).replace("cap_screw(M3, 30)", screw);
        let first = pivot("pilot.axis", "through.axis", "-10deg, 10deg");
        let again = |range| pivot("pilot_hole().axis", "through_hole().axis", range);
        let cases = [
            (first.clone(), again("-90deg, 90deg"), vec!["E0368"]),
            (first.clone(), again("-10deg, 10deg, 5deg"), vec!["E0368"]),
            (first, again("-10deg, 10deg"), vec![]),
            (
                bolt("pilot.wall", "through.wall"),
                screwed(
                    "pilot_hole().wall",
                    "through_hole().wall",
                    "cap_screw(M3, 25)",
                ),
                vec!["E0368"],
            ),
            (
                bolt("pilot.wall", "through.wall"),
                bolt("pilot_hole().wall", "through_hole().wall"),
                vec![],
            ),
        ];
        for (first, second, want) in cases {
            let source = plates(&format!("{first} {second} emit assembly(base, lid);"));
            assert_eq!(codes(&source), want, "{second}");
        }
    }

    #[test]
    fn minus_zero_is_zero_in_a_second_copy() {
        let hole = |d: &str, z: &str, h: &str| {
            format!("move(cylinder({d}, {h}, datum_z()), -10mm, -0mm, {z}).wall")
        };
        let call = bolt(&hole("2.5mm", "2mm", "3mm"), &hole("3.4mm", "5mm", "5mm"));
        let source = plates(&format!("{call} emit assembly(base, lid);"));
        assert_eq!(codes(&source), ["E0368"]);
    }

    #[test]
    fn minus_zero_in_a_string_of_a_value_stays() {
        assert_eq!(
            plain(r#"a(-0.0, -0.05, "-0.0 \" -0.0", -0.0)"#.to_owned()),
            r#"a(0.0, -0.05, "-0.0 \" -0.0", 0.0)"#
        );
    }

    #[test]
    fn parts_that_are_emitted_apart_are_not_checked_and_nothing_is_said() {
        let call = bolt("pilot.wall", "through.wall");
        let source = plates(&format!("{call} emit base; emit lid;"));
        assert_eq!(told(&source), (vec![], 2, 0));
    }

    #[test]
    fn two_connectors_of_one_call_that_join_nothing_are_told_as_two() {
        let source = plates("dead(2.6mm, 3.6mm); dead(2.7mm, 3.7mm); emit assembly(base, lid);")
            .replace(
                "fn main() {",
                &format!(
                    "fn dead(a: Length, b: Length) {{ {} }} fn main() {{",
                    bolt("hole(a, 2mm, 3mm).wall", "hole(b, 5mm, 5mm).wall")
                ),
            );
        let (found, _, nothing) = told(&source);
        assert_eq!(found.len(), 1, "{found:?}");
        assert!(
            found[0].1.contains("This call writes 2 connectors"),
            "{}",
            found[0].1
        );
        assert_eq!(nothing, 2);
    }

    #[test]
    fn the_message_has_the_word_of_the_source() {
        let glue = "glue(provide(base_part().top, Hole { d: 2mm }, mark(3mm)),
                         provide(lid_part().under, Hole { d: 2mm }, mark(3mm)));";
        let bolt = bolt("pilot_hole().wall", "through_hole().wall");
        for (call, word) in [(glue, "this `glue` joins"), (&bolt, "this `bolt` joins")] {
            let (found, ..) = told(&plates(&format!("{call} emit assembly(base, lid);")));
            assert!(found[0].1.contains(word), "{}", found[0].1);
        }
    }
}
