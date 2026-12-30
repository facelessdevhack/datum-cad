//! What is fitted into an assembly besides its parts: each screw, washer, nut and thread insert, listed once.
//!
//! [`list`] needs no kernel: what there is, what it is called, which members it holds together, and which of them it goes
//! with and why. [`Fitted::pose`] is where it stands (mm, in the coordinates of the assembly). `Bolt` is what a tight bolt
//! is made of.

use std::collections::{BTreeMap, BTreeSet};

use crate::assembly::{
    connector_is_located, member_display_names, world_interface_frame, AssemblyEdge, AssemblyGraph,
    SolveResult, Transform,
};
use crate::geom::{
    lower_shape_to, lower_standard_part, placement_of, GeometryBackend, Handle, Placements,
};
use crate::ir::{
    Connector, ConnectorKind, Design, NutRef, PanelNut, ShapeId, StandardPart, StandardPartKind,
};
use crate::span::Span;
use crate::stacked_bolt::{Holder, Shank};

pub(crate) mod room;

/// What a piece is. (Numbers are into [`Design::standard_parts`].)
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Piece {
    Screw(usize),
    /// Under the head of a screw.
    Washer(usize),
    /// The nut of a `panel_mount`.
    PanelNut(PanelNut),
    /// The nut or the thread insert that a bolt is put into.
    Holder(usize),
}

impl Piece {
    /// The standard part that is bought for it.
    pub fn bought(self) -> Option<usize> {
        match self {
            Piece::Screw(i) | Piece::Washer(i) | Piece::Holder(i) => Some(i),
            Piece::PanelNut(nut) => match nut.nut {
                NutRef::Standard(i) => Some(i),
                NutRef::Solid(_) => None,
            },
        }
    }

    /// It is on the line of a bolt, on or under the face that this bears on.
    pub(crate) fn is_on_a_line(self) -> bool {
        matches!(self, Piece::Screw(_) | Piece::Washer(_))
    }

    pub fn is_panel_nut(self) -> bool {
        matches!(self, Piece::PanelNut(_))
    }

    /// The solid that is made for it.
    pub fn made(self) -> Option<ShapeId> {
        match self {
            Piece::PanelNut(PanelNut {
                nut: NutRef::Solid(shape),
                ..
            }) => Some(shape),
            _ => None,
        }
    }
}

/// What this connector is put together with.
pub fn of(connector: &Connector) -> impl Iterator<Item = Piece> {
    let screw = connector.fastener();
    let holder = connector.nut.filter(|_| screw.is_some());
    let is_mount = connector.kind == ConnectorKind::PanelMount;
    let pieces = [
        screw.map(Piece::Screw),
        connector.washer().map(Piece::Washer),
        holder.map(Piece::Holder),
        (connector.panel_nut.filter(|_| is_mount)).map(Piece::PanelNut),
    ];
    pieces.into_iter().flatten()
}

/// The member that a piece goes with when that moves, and why that one.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum GoesWith {
    /// The one that a bolt is screwed into: that has its locator.
    Thread(usize),
    /// The same where the bolt has no locator: where in that member it is is not known.
    Somewhere(usize),
    /// The panel that a nut is behind.
    Panel(usize),
}

impl GoesWith {
    pub fn member(self) -> usize {
        match self {
            GoesWith::Thread(m) | GoesWith::Somewhere(m) | GoesWith::Panel(m) => m,
        }
    }

    /// The member, where it is known where in that the piece is.
    pub fn fixed(self) -> Option<usize> {
        match self {
            GoesWith::Thread(m) | GoesWith::Panel(m) => Some(m),
            GoesWith::Somewhere(_) => None,
        }
    }
}

/// Which of the `members` that a piece holds together carries it, for the chain of a ride: what its link is loaded
/// with rather than the link. (Of a link's own bodies the checks of a chain leave out its neighbours.)
pub(crate) fn carrier(members: &[usize], links: &[usize]) -> Option<usize> {
    let load = members.iter().find(|m| !links.contains(m));
    load.or(members.first()).copied()
}

/// One piece of an assembly.
#[derive(Clone, Debug, PartialEq)]
pub struct Fitted {
    pub piece: Piece,
    /// Into [`Design::connectors`].
    pub connector: usize,
    /// The edge of that connector, into [`AssemblyGraph::edges`].
    pub edge: usize,
    /// What it is: `ISO 4762 M3x10`, or `<part> nut`.
    pub base: String,
    /// That, with `-2`, `-3` … behind it where it is taken: no other piece has this name.
    pub name: String,
    /// The members it holds together: the one a bolt is screwed into and the one under its head, or the panel and the
    /// part in it.
    pub joins: [usize; 2],
    pub goes_with: GoesWith,
    /// Of its connector.
    pub span: Span,
}

/// Names of which each is given once.
#[derive(Default)]
pub(crate) struct Names {
    taken: BTreeSet<String>,
    /// How often a name was asked for.
    asked: BTreeMap<String, usize>,
}

impl Names {
    pub fn new<'a>(taken: impl IntoIterator<Item = &'a str>) -> Names {
        Names {
            taken: taken.into_iter().map(str::to_string).collect(),
            ..Names::default()
        }
    }

    pub fn take(&mut self, name: &str) {
        self.taken.insert(name.to_string());
    }

    /// `base`, or the first of `base-2`, `base-3` … that is free.
    pub fn give(&mut self, base: &str) -> String {
        let asked = self.asked.entry(base.to_string()).or_default();
        loop {
            *asked += 1;
            let name = match *asked {
                1 => base.to_string(),
                k => format!("{base}-{k}"),
            };
            if self.taken.insert(name.clone()) {
                return name;
            }
        }
    }
}

/// The pieces of [`list`] without their names, in the order of the edges, each with its edge (into
/// [`AssemblyGraph::edges`]).
pub(crate) fn pieces<'a>(
    design: &'a Design,
    graph: &'a AssemblyGraph,
) -> impl Iterator<Item = (usize, &'a AssemblyEdge, &'a Connector, Piece)> {
    let edges = graph.edges.iter().enumerate();
    edges.flat_map(move |(edge, e)| {
        let conn = design.connectors.get(e.connector).into_iter();
        conn.flat_map(move |c| of(c).map(move |p| (edge, e, c, p)))
    })
}

/// Everything that is fitted into the assembly: the screws, each with its washer, then the nuts of the panel mounts, then
/// what the bolts are put into; each in the order of the connectors. None of them has one of the names in `taken`.
pub fn list(design: &Design, graph: &AssemblyGraph, taken: &[String]) -> Vec<Fitted> {
    let mut all: Vec<_> = pieces(design, graph).collect();
    all.sort_by_key(|(.., piece)| match piece {
        Piece::Screw(_) | Piece::Washer(_) => 0,
        Piece::PanelNut(_) => 1,
        Piece::Holder(_) => 2,
    });
    let mut names = Names::new(taken.iter().map(String::as_str));
    let mut members: Option<Vec<String>> = None;
    let named = all.into_iter().filter_map(|(edge, e, conn, piece)| {
        let base = base_name(design, piece, || {
            let members = members.get_or_insert_with(|| member_display_names(design, graph));
            members.get(e.b).map(String::as_str)
        })?;
        Some(Fitted {
            piece,
            connector: e.connector,
            edge,
            name: names.give(&base),
            base,
            joins: [e.a, e.b],
            goes_with: match piece {
                Piece::PanelNut(_) => GoesWith::Panel(e.a),
                _ if connector_is_located(design, conn) => GoesWith::Thread(e.a),
                _ => GoesWith::Somewhere(e.a),
            },
            span: conn.span,
        })
    });
    named.collect()
}

/// What a piece is called before it is numbered. `part`: the display name of the member that its connector puts in.
fn base_name<'n>(
    design: &Design,
    piece: Piece,
    part: impl FnOnce() -> Option<&'n str>,
) -> Option<String> {
    let standard = |i: usize| {
        let part = design.standard_parts.get(i)?;
        Some(format!(
            "{} {}",
            part.kind.norm_reference(),
            part.designation
        ))
    };
    match piece {
        Piece::Screw(i) | Piece::Washer(i) | Piece::Holder(i) => standard(i),
        Piece::PanelNut(nut) => Some(
            match nut.nut {
                NutRef::Standard(i) => standard(i),
                NutRef::Solid(_) => part().map(|part| format!("{part} nut")),
            }
            .unwrap_or_else(|| "panel nut".to_string()),
        ),
    }
}

/// What the nut of each panel mount is, by connector: its [`Fitted::base`]. `members`: [`member_display_names`].
pub(crate) fn panel_nuts(
    design: &Design,
    graph: &AssemblyGraph,
    members: &[String],
) -> BTreeMap<usize, String> {
    let mut nuts = BTreeMap::new();
    for (_, e, _, piece) in pieces(design, graph) {
        let part = || members.get(e.b).map(String::as_str);
        if let Some(base) = base_name(design, piece, part).filter(|_| piece.is_panel_nut()) {
            nuts.entry(e.connector).or_insert(base);
        }
    }
    nuts
}

/// The pieces that have a body: all but the nuts and inserts of the bolts.
pub fn bodies(design: &Design, graph: &AssemblyGraph, taken: &[String]) -> Vec<Fitted> {
    let mut all = list(design, graph, taken);
    all.retain(|f| !matches!(f.piece, Piece::Holder(_)));
    all
}

/// The solids of the members, in their order.
pub fn solids(graph: &AssemblyGraph, placements: &Placements) -> Vec<Option<Handle>> {
    let parts = graph.parts.iter();
    parts.map(|p| placement_of(placements, p.shape)).collect()
}

/// A piece in its place.
#[derive(Clone)]
pub(crate) struct Placed {
    pub fitted: Fitted,
    /// From its own coordinates to those of the assembly.
    pub pose: Option<Transform>,
    /// Its solid there, or why there is none.
    pub solid: Result<Handle, String>,
    /// That is only what it is within, somewhere: what meets it may miss the piece.
    pub is_room: bool,
}

impl Placed {
    /// [`GoesWith::fixed`].
    pub fn owner(&self) -> Option<usize> {
        self.fitted.goes_with.fixed()
    }
}

/// All [`bodies`] in their places on the `members` ([`in_place`]).
pub(crate) fn placed(
    design: &Design,
    at: (&AssemblyGraph, &SolveResult),
    members: &[Option<Handle>],
    backend: &mut impl GeometryBackend,
) -> Vec<Placed> {
    in_place(bodies(design, at.0, &[]), design, at, members, backend)
}

/// These in their places on the `members`. One that has none keeps no other from having one.
pub(crate) fn in_place(
    all: Vec<Fitted>,
    design: &Design,
    at: (&AssemblyGraph, &SolveResult),
    members: &[Option<Handle>],
    backend: &mut impl GeometryBackend,
) -> Vec<Placed> {
    let mut seats: BTreeMap<usize, Result<f64, String>> = BTreeMap::new();
    let mut out = Vec::with_capacity(all.len());
    for f in all {
        // (The screw and the washer of a bolt are on one face, which takes long to find.)
        let seat = f
            .goes_with
            .fixed()
            .filter(|_| f.piece.is_on_a_line())
            .map(|_| {
                let found = seats.entry(f.edge);
                let found = found.or_insert_with(|| f.seat(design, at, members, backend));
                found.clone()
            });
        out.push(f.placed_on(seat, design, at, members, backend));
    }
    out
}

impl Fitted {
    fn standard<'d>(&self, design: &'d Design, i: usize) -> Result<&'d StandardPart, String> {
        let part = design.standard_parts.get(i);
        part.ok_or_else(|| format!("the standard part of `{}` is missing", self.base))
    }

    /// From its own coordinates to those of the assembly that `at` solves. `members`: the solids of the members in their
    /// places. `Err`: why it has none.
    pub fn pose(
        &self,
        design: &Design,
        at: (&AssemblyGraph, &SolveResult),
        members: &[Option<Handle>],
        backend: &mut impl GeometryBackend,
    ) -> Result<Transform, String> {
        self.pose_on(None, design, at, members, backend)
    }

    /// [`Self::pose`]; `seat`: [`Self::seat`], where that is known.
    fn pose_on(
        &self,
        seat: Option<Result<f64, String>>,
        design: &Design,
        at: (&AssemblyGraph, &SolveResult),
        members: &[Option<Handle>],
        backend: &mut impl GeometryBackend,
    ) -> Result<Transform, String> {
        match self.piece {
            Piece::Screw(i) | Piece::Washer(i) => {
                let part = self.standard(design, i)?;
                self.on_its_bolt(seat, design, at, part, members, backend)
            }
            Piece::PanelNut(nut) => Ok(self.behind_its_panel(design, at, nut, backend)?.1),
            Piece::Holder(_) => Err("where it bears is not measured".into()),
        }
    }

    /// Its solid in its own coordinates, and its [`Self::pose`].
    pub fn built(
        &self,
        design: &Design,
        at: (&AssemblyGraph, &SolveResult),
        members: &[Option<Handle>],
        backend: &mut impl GeometryBackend,
    ) -> Result<(Handle, Transform), String> {
        self.built_on(None, design, at, members, backend)
    }

    fn built_on(
        &self,
        seat: Option<Result<f64, String>>,
        design: &Design,
        at: (&AssemblyGraph, &SolveResult),
        members: &[Option<Handle>],
        backend: &mut impl GeometryBackend,
    ) -> Result<(Handle, Transform), String> {
        if let Piece::PanelNut(nut) = self.piece {
            return self.behind_its_panel(design, at, nut, backend);
        }
        let pose = self.pose_on(seat, design, at, members, backend)?;
        let part = self.piece.bought().ok_or("it is not bought")?;
        let part = self.standard(design, part)?;
        let local = lower_standard_part(part, backend).map_err(|e| e.message)?;
        Ok((local, pose))
    }

    /// Itself in its place, to measure against.
    pub(crate) fn placed(
        self,
        design: &Design,
        at: (&AssemblyGraph, &SolveResult),
        members: &[Option<Handle>],
        backend: &mut impl GeometryBackend,
    ) -> Placed {
        self.placed_on(None, design, at, members, backend)
    }

    fn placed_on(
        self,
        seat: Option<Result<f64, String>>,
        design: &Design,
        at: (&AssemblyGraph, &SolveResult),
        members: &[Option<Handle>],
        backend: &mut impl GeometryBackend,
    ) -> Placed {
        let built = self.built_on(seat, design, at, members, backend);
        Placed {
            fitted: self,
            pose: built.as_ref().ok().map(|(_, pose)| *pose),
            solid: built.and_then(|(local, pose)| {
                crate::mechanism::place(backend, local, &pose).map_err(|e| e.message)
            }),
            is_room: false,
        }
    }

    /// The pose of the screw or washer `part`: its shank is along `+Z` from 0 to its length, with the head above; a
    /// washer lies on 0. A bolt with a locator is on the `Z` axis of the mate frame of the member that it is screwed into,
    /// with the head toward `+Z`, and its head or washer bears on the other member where that ends within the ring of
    /// the two ([`crate::bearing::bearing_face`]). One without stands along `+Z` in the hole that both parts have for it,
    /// or on the stack's axis where that is not known ([`crate::stacked_bolt::stands`]).
    fn on_its_bolt(
        &self,
        seat: Option<Result<f64, String>>,
        design: &Design,
        (graph, solved): (&AssemblyGraph, &SolveResult),
        part: &StandardPart,
        members: &[Option<Handle>],
        backend: &mut impl GeometryBackend,
    ) -> Result<Transform, String> {
        let conn = design.connectors.get(self.connector);
        let conn = conn.ok_or("its connector is missing")?;
        let solids = self.joins.map(|m| members.get(m).copied().flatten());
        let under_the_head = match part.kind {
            StandardPartKind::CapScrew => {
                let length = part.dimensions.get("length").map_or(0.0, |q| q.value);
                length - conn.washer_thickness(design)
            }
            _ => 0.0,
        };
        if self.goes_with.fixed().is_none() {
            let stack = ((graph, solved), conn, (self.joins, solids));
            let on = crate::stacked_bolt::stands(design, stack, backend)
                .ok_or("how high the clamped parts are could not be measured")?;
            let [x, y] = on.at;
            return Ok(Transform::translation(x, y, on.seat - under_the_head));
        }
        let w = world_interface_frame(design, graph, solved, conn.a, self.joins[0])
            .ok_or("its mate frame could not be derived")?;
        let seat = match seat {
            Some(known) => known?,
            None => self.seat(design, (graph, solved), members, backend)?,
        };
        Ok(along(&w, seat - under_the_head))
    }

    /// Where on its line (mm, from the mate frame toward its head) a bolt with a locator bears on the part under its head.
    fn seat(
        &self,
        design: &Design,
        (graph, solved): (&AssemblyGraph, &SolveResult),
        members: &[Option<Handle>],
        backend: &mut impl GeometryBackend,
    ) -> Result<f64, String> {
        let conn = design.connectors.get(self.connector);
        let conn = conn.ok_or("its connector is missing")?;
        let w = world_interface_frame(design, graph, solved, conn.a, self.joins[0])
            .ok_or("its mate frame could not be derived")?;
        let [into, Some(clamped)] = self.joins.map(|m| members.get(m).copied().flatten()) else {
            return Err("the clamped part did not build".into());
        };
        crate::bearing::bearing_face(design, conn, &w, (into, clamped), backend)
    }

    /// The `nut` of a panel mount built in its own coordinates, and its pose: on the axis of the hole, whose mate frame has
    /// `+Z` out of the panel toward the part, with its top on the other side of the panel.
    fn behind_its_panel(
        &self,
        design: &Design,
        (graph, solved): (&AssemblyGraph, &SolveResult),
        nut: PanelNut,
        backend: &mut impl GeometryBackend,
    ) -> Result<(Handle, Transform), String> {
        let conn = design.connectors.get(self.connector);
        let conn = conn.ok_or("its connector is missing")?;
        let w = world_interface_frame(design, graph, solved, conn.a, self.joins[0])
            .ok_or("the panel hole's mate frame could not be derived")?;
        let local = match nut.nut {
            NutRef::Standard(i) => {
                let part = design.standard_parts.get(i);
                let part = part.ok_or("the nut standard part is missing")?;
                lower_standard_part(part, backend).map_err(|e| e.message)?
            }
            NutRef::Solid(id) => {
                let built = lower_shape_to(design, backend, id);
                let built = built.map_err(|diags| {
                    let first = diags.first().map(|d| d.message.clone());
                    first.unwrap_or_else(|| "the nut solid did not build".to_string())
                });
                built?.0
            }
        };
        let top = backend.measure_bbox(local).map_err(|e| e.message)?.max[2];
        let off = -nut.panel_t - top;
        if !off.is_finite() {
            return Err("the nut's extent is not finite".to_string());
        }
        Ok((local, along(&w, off)))
    }
}

/// The frame `w`, so far (mm) along its `Z` axis.
fn along(w: &Transform, off: f64) -> Transform {
    let axis = w.z_axis();
    Transform {
        rot: w.rot,
        trans: [0, 1, 2].map(|k| w.trans[k] + axis[k] * off),
    }
}

/// What a bolt is made of: radius and height (mm) of its shank, of its washer (or no height), of its head, and of its nut
/// across the flats. `None`: it has no nut, or an insert.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) struct Bolt {
    pub shank: [f64; 2],
    pub washer: [f64; 2],
    pub head: [f64; 2],
    pub nut: Option<[f64; 2]>,
}

impl Bolt {
    pub fn of(design: &Design, conn: &Connector) -> Option<Bolt> {
        let bolt = Shank::of(design, conn)?;
        let part = design.standard_parts.get(conn.fastener()?)?;
        let head_height = part.dimensions.get("head_height")?.value;
        Some(Bolt {
            shank: [0.5 * bolt.nominal, bolt.length],
            washer: [0.5 * bolt.bears, conn.washer_thickness(design)],
            head: [0.5 * bolt.head, head_height],
            nut: match bolt.holder {
                Some(Holder::Nut { high, wide }) => Some([0.5 * wide, high]),
                _ => None,
            },
        })
    }

    /// Its bodies when it is tight, as cylinders round its line: the radius, and from where to where along that, from
    /// the face that its washer or head bears on toward the head. Shank, washer, head, and the nut where that bears on
    /// a `face`. (One that it has not, or whose place is not known, has no height.)
    pub fn bodies(&self, face: Option<f64>) -> [[f64; 3]; 4] {
        let under_head = self.washer[1];
        let nut = match (self.nut, face) {
            (Some([r, high]), Some(face)) => [r, face - high, face],
            _ => [0.0; 3],
        };
        [
            [self.shank[0], under_head - self.shank[1], under_head],
            [self.washer[0], 0.0, under_head],
            [self.head[0], under_head, under_head + self.head[1]],
            nut,
        ]
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A base with a lid and two parts in panel holes, and a foot with a hat that have no locators: five connectors, all of
    /// M3.
    fn listed(taken: &[&str]) -> Vec<Fitted> {
        let source = "struct Hole { d: Length }
struct Panel { d: Length, t: Length }
fn at(x: Length) -> Solid { return move(cylinder(1mm, 1mm, datum_z()), x, 0mm, 0mm); }
fn main() {
    process fdm;
    let base = move(box(60mm, 20mm, 4mm), 0mm, -10mm, -4mm);
    let lid = move(box(30mm, 20mm, 5mm), 0mm, -10mm, 0mm);
    let plug = move(cylinder(6mm, 3mm, datum_z()), 40mm, 0mm, 0mm);
    let own = move(cylinder(6mm, 3mm, datum_z()), 50mm, 0mm, 0mm);
    let ring = cylinder(6mm, 2mm, datum_z());
    let foot = move(box(20mm, 20mm, 4mm), 80mm, 0mm, 0mm);
    let hat = move(box(20mm, 20mm, 4mm), 80mm, 0mm, 4mm);
    bolt(provide(base.a, Hole { d: 3mm }, at(5mm)), provide(lid.a, Hole { d: 3mm }, at(5mm)),
        cap_screw(M3, 16), hex_nut(M3), plain_washer(M3));
    panel_mount(provide(base.p, Panel { d: 3mm, t: 4mm }, at(40mm)), provide(plug.f, Panel { d: 3mm, t: 4mm }, at(40mm)),
        hex_nut(M3));
    bolt(provide(foot.b, Hole { d: 3mm }), provide(hat.b, Hole { d: 3mm }), cap_screw(M3, 16), plain_washer(M3));
    bolt(provide(lid.c, Hole { d: 3mm }, at(25mm)), provide(base.c, Hole { d: 3mm }, at(25mm)),
        cap_screw(M3, 16), thread_insert(M3, 5.7mm));
    panel_mount(provide(base.q, Panel { d: 3mm, t: 4mm }, at(50mm)), provide(own.f, Panel { d: 3mm, t: 4mm }, at(50mm)), ring);
    emit assembly(base, lid, plug, own, foot, hat);
}
";
        let result = crate::pipeline::compile(source);
        assert!(result.accepted(), "{:?}", result.diagnostics);
        let design = result.design.expect("a design");
        let root = crate::history::assembly_root(&design).expect("an assembly");
        let graph = crate::assembly::build_graph_for(&design, root);
        let taken: Vec<String> = taken.iter().map(|t| t.to_string()).collect();
        list(&design, &graph, &taken)
    }

    // Value: protects=each piece of hardware is there once, with its own name, the two members that it joins, and the one
    // that it goes with; fails_when=one is missing or twice, the nut of a bolt takes the name that a panel nut had, or a bolt
    // without a locator is said to have a place; why_new=eight places gathered this for themselves; seam=none; no_claim=where
    // a piece stands
    #[test]
    fn every_piece_is_listed_once_with_its_name_and_the_member_it_goes_with() {
        let (base, lid, plug, own, foot, hat) = (0, 1, 2, 3, 4, 5);
        let expected = [
            ("ISO 4762 M3x16", 0, [base, lid], GoesWith::Thread(base)),
            ("ISO 7089 M3", 0, [base, lid], GoesWith::Thread(base)),
            (
                "ISO 4762 M3x16-2",
                2,
                [foot, hat],
                GoesWith::Somewhere(foot),
            ),
            ("ISO 7089 M3-2", 2, [foot, hat], GoesWith::Somewhere(foot)),
            ("ISO 4762 M3x16-3", 3, [lid, base], GoesWith::Thread(lid)),
            ("ISO 4032 M3", 1, [base, plug], GoesWith::Panel(base)),
            ("own nut", 4, [base, own], GoesWith::Panel(base)),
            ("ISO 4032 M3-2", 0, [base, lid], GoesWith::Thread(base)),
            (
                "thread insert M3x5.7",
                3,
                [lid, base],
                GoesWith::Thread(lid),
            ),
        ];
        let listed = listed(&[]);
        let told = listed
            .iter()
            .map(|f| (f.name.as_str(), f.connector, f.joins, f.goes_with));
        assert_eq!(told.collect::<Vec<_>>(), expected);
        let made = listed.iter().filter(|f| f.piece.made().is_some());
        assert_eq!(
            made.map(|f| f.name.as_str()).collect::<Vec<_>>(),
            ["own nut"]
        );
    }

    // Value: protects=no two bodies of an exported machine have one name; fails_when=a name of a part, or one with a number
    // that a part has, is given to a screw too; why_new=the numbers are counted, not looked for each time; seam=none;
    // no_claim=how parts are named
    #[test]
    fn a_name_that_a_part_has_is_not_given_again() {
        let screws = |taken: &[&str]| {
            let screws = listed(taken).into_iter();
            let screws = screws.filter(|f| matches!(f.piece, Piece::Screw(_)));
            screws.map(|f| f.name).collect::<Vec<_>>()
        };
        assert_eq!(
            screws(&["ISO 4762 M3x16", "ISO 4762 M3x16-3"]),
            ["ISO 4762 M3x16-2", "ISO 4762 M3x16-4", "ISO 4762 M3x16-5"]
        );
    }

    // Value: protects=the bodies that a tight bolt is judged by have the sizes of the norms: ISO 4762 M3 (head 5.5 x 3),
    // ISO 7089 M3 (7 x 0.5), ISO 4032 M3 (5.5 across flats, 2.4 high); fails_when=the washer does not raise the head and the
    // shank, or the nut is on the wrong side of the face it bears on; why_new=one description for every bolt; seam=none;
    // no_claim=the corners of the nut
    #[test]
    fn a_tight_bolt_is_made_of_the_sizes_of_its_norms() {
        let source = "struct Hole { d: Length }
fn main() {
    process fdm;
    let base = box(20mm, 20mm, 8mm);
    let lid = move(box(20mm, 20mm, 4mm), 0mm, 0mm, 8mm);
    bolt(provide(base.a, Hole { d: 3mm }), provide(lid.a, Hole { d: 3mm }), cap_screw(M3, 16), plain_washer(M3), hex_nut(M3));
    emit assembly(base, lid);
}
";
        let design = crate::pipeline::compile(source).design.expect("a design");
        let bolt = Bolt::of(&design, &design.connectors[0]).expect("a bolt");
        // From the top of the lid; the nut bears on the bottom of the base, 12 mm lower.
        let near = |a: [f64; 3], b: [f64; 3]| (0..3).all(|k| (a[k] - b[k]).abs() < 1e-9);
        let [shank, washer, head, nut] = bolt.bodies(Some(-12.0));
        assert!(near(shank, [1.5, -15.5, 0.5]), "{shank:?}");
        assert!(near(washer, [3.5, 0.0, 0.5]), "{washer:?}");
        assert!(near(head, [2.75, 0.5, 3.5]), "{head:?}");
        assert!(near(nut, [2.75, -14.4, -12.0]), "{nut:?}");
        let [.., nut] = bolt.bodies(None);
        assert_eq!(nut[1], nut[2], "a nut without a face has no body");
    }

    // Value: protects=what is bolted to a link of a ride's chain is checked against the neighbours of that link, bolt
    // included; fails_when=the bolt counts as the link's own body; why_new=the rule stood in the order alone; seam=none;
    // no_claim=what the check of the chain says
    #[test]
    fn a_piece_between_a_link_and_its_load_goes_with_the_load() {
        assert_eq!(carrier(&[4, 7], &[3, 4, 5]), Some(7));
        assert_eq!(carrier(&[7, 4], &[3, 4, 5]), Some(7));
        assert_eq!(carrier(&[4, 5], &[3, 4, 5]), Some(4));
        assert_eq!(carrier(&[1, 2], &[]), Some(1));
    }
}
