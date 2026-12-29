//! The bolts WITHOUT a locator, all of them together: at which places each may be.
//!
//! One bolt may be wherever both its parts have a hole for it ([`reach::Whereabouts`]). Of several each needs a place
//! of its own, beside the others and beside the bolts that have a locator ([`seats`]).

pub(crate) mod seats;

use super::reach::{self, lower_of, nut_face, Reach, Stacked, Whereabouts};
use super::{HardwareKind, InsertionOrder, OrderOutcome, StuckHardware};
use crate::assembly::{AssemblyEdge, AssemblyGraph, SolveResult};
use crate::assembly_collision::member_box;
use crate::discharge::Status;
use crate::geom::{BBox, GeometryBackend, Handle};
use crate::ir::{Connector, Design};
use crate::mounting::fmt;
use crate::stacked_bolt::{level, Holder, Level, Shank, Spot};
use seats::{seats, Group, Rod, Seats};
use std::collections::BTreeMap;

/// So many places are told by where they are.
const TOLD: usize = 6;

/// So far (in widths of the bolt) the nearest known place along a slot may be from any point of it.
const BETWEEN: f64 = 0.1;

/// A bolt without a locator.
#[derive(Clone)]
pub(crate) struct Loose {
    pub connector: usize,
    pub kind: HardwareKind,
    pub name: String,
    pub members: [usize; 2],
    /// The same number for all that are alike, between the same two parts.
    pub like: usize,
    pub reach: Reach,
    /// Where it may be, with every other bolt in a place of its own. (Of one that is [`Self::clear`] where nothing is known:
    /// some point over its two parts.)
    pub spots: Vec<Spot>,
    /// It in each of these.
    pub rods: Vec<Rod>,
    /// Why it may be somewhere else, too, where that matters: another part comes near.
    pub open: Option<String>,
    /// Whether these are shown to be all there are, whether that matters or not.
    pub complete: bool,
    /// Whether no other part is over or under any point it may be at.
    pub clear: bool,
    /// Why it is left out of a search.
    left_out: Option<String>,
}

/// What is wrong with some of the bolts together, whatever order they go in.
#[derive(Clone)]
pub(crate) struct Wrong {
    /// That they cannot go in, or that nobody knows.
    pub status: Status,
    /// Of [`Settled::bolts`].
    pub bolts: Vec<usize>,
    pub why: String,
}

#[derive(Clone, Default)]
pub(crate) struct Settled {
    /// In connector order.
    pub bolts: Vec<Loose>,
    pub wrong: Option<Wrong>,
}

/// These points in words.
pub(crate) fn told(places: &[[f64; 2]]) -> String {
    let point = |at: &[f64; 2]| format!("({}, {})", fmt(at[0]), fmt(at[1]));
    let mut all: Vec<String> = places.iter().take(TOLD).map(point).collect();
    if places.len() > TOLD {
        all.push(format!("{} more", places.len() - TOLD));
    }
    format!("{} mm (x, y)", listed(&all))
}

/// `a, b and c`.
fn listed(all: &[String]) -> String {
    match all {
        [] => String::new(),
        [one] => one.clone(),
        [others @ .., last] => format!("{} and {last}", others.join(", ")),
    }
}

/// The names of several bolts in words.
pub(super) fn called(names: &[String]) -> String {
    let named = |name: &String| format!("`{name}`");
    let mut all: Vec<String> = names.iter().take(TOLD).map(named).collect();
    if names.len() > TOLD {
        all.push(format!("{} more", names.len() - TOLD));
    }
    listed(&all)
}

/// Why these bolts cannot all go in: there are only these places for them.
pub(crate) fn too_few(names: &[String], places: &[[f64; 2]], beside: bool) -> String {
    let all = if names.len() == 2 { "both" } else { "all" };
    let why = match (places.len(), beside) {
        (_, true) => {
            "they do not fit beside each other at the places there are for them,".to_string()
        }
        (1, _) => "there is only one place for them,".to_string(),
        (n, _) => format!("there are only {n} places for them,"),
    };
    format!(
        "{} cannot {all} be put in: {why} at {}",
        called(names),
        told(places)
    )
}

impl Wrong {
    /// [`Self::order`], where the places are all there are and none of them was only tried.
    pub(super) fn measured(
        &self,
        design: &Design,
        graph: &AssemblyGraph,
        bolts: &[Loose],
    ) -> InsertionOrder {
        let order = self.order(bolts);
        let connectors = order.stuck_hardware.iter().map(|s| s.connector);
        let proof = super::proof::of_the_bolts(design, graph, connectors);
        match proof.filter(|_| self.status == Status::Fail) {
            Some(proof) => InsertionOrder {
                detail: proof.added_to(&order.detail),
                ..order
            },
            None => order,
        }
    }

    /// The verdict on the assembly.
    pub(crate) fn order(&self, bolts: &[Loose]) -> InsertionOrder {
        let stuck = self.bolts.iter().filter_map(|&i| bolts.get(i));
        let stuck = stuck.map(|b| StuckHardware {
            connector: b.connector,
            kind: b.kind,
            blocker: None,
            why: self.why.clone(),
        });
        let (outcome, detail) = match self.status {
            Status::Fail => (
                OrderOutcome::Blocked,
                format!("no insertion order: {}", self.why),
            ),
            _ => (
                OrderOutcome::Indeterminate,
                format!(
                    "insertion order is indeterminate: {}; not silently reported as assemblable",
                    self.why
                ),
            ),
        };
        InsertionOrder {
            outcome,
            order: vec![0],
            detail,
            stuck_hardware: stuck.collect(),
            ..Default::default()
        }
    }
}

/// The bolts that have a locator, and those that have none, each once.
struct Bolts<'a> {
    located: Vec<(&'a AssemblyEdge, &'a Connector, String)>,
    loose: Vec<(&'a AssemblyEdge, &'a Connector, String)>,
}

impl Bolts<'_> {
    fn of<'a>(design: &'a Design, graph: &'a AssemblyGraph) -> Bolts<'a> {
        let mut out = Bolts {
            located: Vec::new(),
            loose: Vec::new(),
        };
        if !(design.connectors.iter())
            .any(|c| c.fastener().is_some() && !crate::assembly::connector_is_located(design, c))
        {
            return out;
        }
        for f in crate::assembly_export::hardware(design, graph, vec![]).fasteners {
            let e = &graph.edges[f.edge];
            let conn = &design.connectors[e.connector];
            if conn.fastener() != Some(f.part) {
                continue;
            }
            if crate::assembly::connector_is_located(design, conn) {
                out.located.push((e, conn, f.name));
            } else if !out.loose.iter().any(|(o, ..)| o.connector == e.connector) {
                out.loose.push((e, conn, f.name));
            }
        }
        out
    }
}

/// What a bolt is made of: the radius and the length of its shank, its washer and its head, and of its nut (across the
/// flats) if it has one.
#[derive(Clone, Copy)]
struct Sizes {
    shank: [f64; 2],
    washer: [f64; 2],
    head: [f64; 2],
    nut: Option<[f64; 2]>,
}

impl Sizes {
    fn of(design: &Design, conn: &Connector) -> Option<Sizes> {
        let bolt = Shank::of(design, conn)?;
        let part = design.standard_parts.get(conn.fastener()?)?;
        let head_height = part.dimensions.get("head_height")?.value;
        Some(Sizes {
            shank: [0.5 * bolt.nominal, bolt.length],
            washer: [0.5 * bolt.bears, conn.washer_thickness(design)],
            head: [0.5 * bolt.head, head_height],
            nut: match bolt.holder {
                Some(Holder::Nut { high, wide }) => Some([0.5 * wide, high]),
                _ => None,
            },
        })
    }

    /// The bolt with its head, or the washer under that, at this height, and its nut against the `face` over it (seen
    /// from the head: under it). `up`: the head is over its shank.
    fn rod(&self, spot: Spot, up: bool, face: Option<f64>) -> Rod {
        let side = if up { 1.0 } else { -1.0 };
        let piece = |r: f64, from: f64, to: f64| {
            let ends = [spot.seat + side * from, spot.seat + side * to];
            [r, ends[0].min(ends[1]), ends[0].max(ends[1])]
        };
        let under_head = self.washer[1];
        let nut = match (self.nut, face) {
            (Some([r, high]), Some(face)) => {
                let from = side * (face - spot.seat);
                piece(r, from - high, from)
            }
            _ => [0.0, spot.seat, spot.seat],
        };
        Rod {
            at: spot.at,
            play: 0.0,
            pieces: [
                piece(self.shank[0], under_head - self.shank[1], under_head),
                piece(self.washer[0], 0.0, under_head),
                piece(self.head[0], under_head, under_head + self.head[1]),
                nut,
            ],
        }
    }

    /// Where the nut of a bolt at `at` bears on the part `into`, which it is screwed into.
    fn face(
        &self,
        into: Option<Handle>,
        at: [f64; 2],
        up: bool,
        backend: &mut impl GeometryBackend,
    ) -> Option<f64> {
        let [r, _] = self.nut?;
        let mark = backend.arena_mark();
        let face = nut_face(backend, into?, at, [2.0 * self.shank[0], 2.0 * r], up);
        let _ = backend.arena_truncate(mark);
        face.ok().flatten()
    }
}

/// The bolt of the located `conn` in its place, where that is along `Z`.
fn upright(
    design: &Design,
    (graph, solved): (&AssemblyGraph, &SolveResult),
    (e, conn): (&AssemblyEdge, &Connector),
    solids: &[Option<Handle>],
    backend: &mut impl GeometryBackend,
) -> Option<Rod> {
    let w = crate::assembly::world_interface_frame(design, graph, solved, conn.a, e.a)?;
    let up = w.z_axis()[2];
    if up.abs() < 1.0 - 1e-9 {
        return None;
    }
    let [into, clamped] = [e.a, e.b].map(|m| solids.get(m).copied().flatten());
    let seat = crate::bearing::bearing_face(design, conn, &w, (into, clamped?), backend).ok()?;
    let spot = Spot {
        at: [w.trans[0], w.trans[1]],
        seat: w.trans[2] + up * seat,
    };
    let sizes = Sizes::of(design, conn)?;
    let face = sizes.face(into, spot.at, up > 0.0, backend);
    Some(sizes.rod(spot, up > 0.0, face))
}

/// Whether a part with this box is nowhere over or under what two parts have in common, nor as near to that as the tool of
/// their bolt reaches.
fn is_aside(own: [Option<BBox>; 2], other: Option<BBox>, tool: f64) -> bool {
    let ([Some(a), Some(b)], Some(other)) = (own, other) else {
        return false;
    };
    (0..2).any(|k| {
        let (low, high) = (a.min[k].max(b.min[k]) - tool, a.max[k].min(b.max[k]) + tool);
        other.max[k] < low || other.min[k] > high
    })
}

/// The middle of what two boxes have in common, seen along `Z`.
fn middle(both: [Option<BBox>; 2]) -> [f64; 2] {
    let [Some(a), Some(b)] = both else {
        return [0.0; 2];
    };
    [0, 1].map(|k| 0.5 * (a.min[k].max(b.min[k]) + a.max[k].min(b.max[k])))
}

/// Where the bolts without a locator may be between the placed `solids` of the members, all together.
pub(crate) fn settle(
    design: &Design,
    graph: &AssemblyGraph,
    solved: &SolveResult,
    solids: &[Option<Handle>],
    backend: &mut impl GeometryBackend,
) -> Settled {
    let bolts = Bolts::of(design, graph);
    if bolts.loose.is_empty() {
        return Settled::default();
    }
    let boxes: Vec<Option<BBox>> = (solids.iter())
        .map(|h| h.and_then(|h| member_box(backend, h)))
        .collect();
    let box_of = |m: usize| boxes.get(m).copied().flatten();
    let mut anywhere: Vec<Option<Spot>> = Vec::new();
    let mut stacked = Stacked::default();
    let mut out: Vec<Loose> = Vec::new();
    let mut parts_of: Vec<[Option<Level>; 2]> = Vec::new();
    for (e, conn, name) in &bolts.loose {
        let members = [e.a, e.b];
        let parts = members.map(|m| {
            let solid = solids.get(m).copied().flatten();
            level(design, graph, solved, m, solid, backend)
        });
        let like = stacked.reach(design, conn, parts, backend);
        let screw = conn.fastener().and_then(|i| design.standard_parts.get(i));
        let tool = screw.and_then(crate::accessibility::tool_clearance_dims);
        let others = (0..graph.parts.len()).filter(|m| !members.contains(m));
        let clear = tool.is_some_and(|(wide, _)| {
            let mut others = others.map(|m| is_aside(members.map(box_of), box_of(m), 0.5 * wide));
            others.all(|aside| aside)
        });
        let Some(screw) = conn.fastener() else {
            continue;
        };
        let of_both = (
            (graph, solved),
            (members, members.map(|m| solids.get(m).copied().flatten())),
        );
        let seat = crate::stacked_bolt::top(design, of_both, backend);
        anywhere.push(seat.map(|seat| Spot {
            at: middle(members.map(box_of)),
            seat,
        }));
        parts_of.push(parts);
        out.push(Loose {
            connector: e.connector,
            kind: HardwareKind::Bolt {
                screw,
                washer: conn.washer(),
                nut: conn.nut,
            },
            name: name.clone(),
            members,
            like,
            reach: Reach::Unknown(String::new()),
            spots: Vec::new(),
            rods: Vec::new(),
            open: None,
            complete: false,
            clear,
            left_out: None,
        });
    }
    let mut fixed: Vec<(Rod, String)> = Vec::new();
    for (e, conn, name) in &bolts.located {
        let rod = upright(design, (graph, solved), (e, conn), solids, backend);
        // (Whether two of these are in each other's way is not asked here.)
        let rod = rod.filter(|rod| !fixed.iter().any(|(o, _)| o.meets(rod)));
        fixed.extend(rod.map(|rod| (rod, name.clone())));
    }
    // Where another part comes near one of them, or there seem to be too few places, it is asked whether these are all.
    let mut everywhere = out.iter().any(|b| !b.clear);
    let conns: Vec<&Connector> = bolts.loose.iter().map(|(_, conn, _)| *conn).collect();
    loop {
        // (By kind: the same for all that are alike.)
        let mut faces: BTreeMap<usize, Vec<Option<f64>>> = BTreeMap::new();
        for ((bolt, conn), parts) in out.iter_mut().zip(&conns).zip(&parts_of) {
            if everywhere {
                stacked.look_everywhere(bolt.like, (design, conn), *parts, backend);
            }
            let Some((reach, places)) = stacked.of(bolt.like) else {
                continue;
            };
            let sizes = Sizes::of(design, conn);
            let faces = faces.entry(bolt.like).or_insert_with(|| {
                let nut = sizes.and_then(|z| z.nut);
                let into = nut.and_then(|_| lower_of(*parts, backend));
                let each = places.spots.iter();
                each.map(|s| sizes.and_then(|z| z.face(into, s.at, true, backend)))
                    .collect()
            });
            bolt.takes(reach, places, sizes, faces);
        }
        let (groups, of_group) = groups(&out, &fixed);
        let found = seats(&groups);
        if everywhere || matches!(found, Seats::Each(_)) {
            let had: Vec<usize> = out.iter().map(|b| b.spots.len()).collect();
            let mut found = settled(out, found, (&groups, &of_group), &fixed);
            // (What is so of its reach is asked of the places that are left.)
            let each = found.bolts.iter_mut().zip(had).zip(&conns).zip(&parts_of);
            for (((bolt, had), conn), parts) in each {
                if bolt.spots.len() < had {
                    let spots = &bolt.spots;
                    if let Some(left) =
                        reach::of_places(design, conn, *parts, (&bolt.reach, spots), backend)
                    {
                        bolt.reach = left;
                    }
                }
            }
            for (bolt, spot) in found.bolts.iter_mut().zip(anywhere) {
                if bolt.clear && bolt.spots.is_empty() {
                    bolt.spots.extend(spot);
                }
            }
            return found;
        }
        everywhere = true;
    }
}

impl Loose {
    /// The places at which it is judged. (Of one that no other part comes near one speaks for all.)
    pub(super) fn at_once(&self) -> &[Spot] {
        match self.clear {
            true => self.spots.get(..1).unwrap_or_default(),
            false => &self.spots,
        }
    }

    /// Nothing is asked of it, and nothing shown.
    fn leave_out(&mut self) {
        self.left_out = Some(self.at_one_of_several(&[], &[]));
    }

    /// Whether it may be in several places where another part comes near.
    pub(super) fn is_in_several(&self) -> bool {
        self.at_once().len() > 1 && self.open.is_none()
    }

    /// Why nothing is known about its way in, where nobody knows where it is.
    pub(super) fn unknown(&self) -> Option<String> {
        if self.left_out.is_some() {
            return self.left_out.clone();
        }
        let open = self.open.as_ref()?;
        Some(format!(
            "`{}` is not shown to go in: where its hole is is not known, and another part comes near it ({open}): \
             give both its interfaces a locator",
            self.name
        ))
    }

    /// That nothing is shown of it as it may be in several places: where it goes in and where not, as far as that is known.
    fn at_one_of_several(&self, goes_in: &[[f64; 2]], does_not: &[[f64; 2]]) -> String {
        let why = match (goes_in, does_not) {
            ([_, ..], [_, ..]) => format!(
                "at one of its holes something is in its way, at {}, and nothing is at {}",
                told(does_not),
                told(goes_in)
            ),
            _ => "no one order was found for all of its places".to_string(),
        };
        format!(
            "`{}` is not shown to go in: {why}. Which one it is in is not known: give both its interfaces a locator",
            self.name
        )
    }

    /// `faces`: where the nut bears at each of the places, in their order.
    fn takes(
        &mut self,
        reach: &Reach,
        places: &Whereabouts,
        sizes: Option<Sizes>,
        faces: &[Option<f64>],
    ) {
        self.reach = reach.clone();
        let by = |a: &Spot, b: &Spot| {
            let [x, y] = [0, 1].map(|k| a.at[k].total_cmp(&b.at[k]));
            x.then(y)
        };
        let mut all: Vec<(Spot, Option<f64>)> = (places.spots.iter().copied())
            .zip(faces.iter().copied().chain(std::iter::repeat(None)))
            .collect();
        all.sort_by(|a, b| by(&a.0, &b.0));
        self.spots = all.iter().map(|a| a.0).collect();
        self.rods.clear();
        for ((spot, face), sizes) in all.iter().zip(sizes.into_iter().cycle()) {
            let nominal = 2.0 * sizes.shank[0];
            let is_beside = |other: &Spot| {
                let apart = (other.at[0] - spot.at[0]).hypot(other.at[1] - spot.at[1]);
                apart > 0.0 && apart < 0.5 * nominal
            };
            let play = match places.threaded {
                false => 0.5,
                true if self.spots.iter().any(is_beside) => BETWEEN,
                true => 0.0,
            };
            self.rods.push(Rod {
                play: play * nominal,
                ..sizes.rod(*spot, true, *face)
            });
        }
        self.complete = matches!(places.all, Some(Ok(())));
        self.open = match &places.all {
            Some(Ok(())) => None,
            Some(Err(why)) => Some(why.clone()),
            None => Some("nobody has looked for others".into()),
        };
    }
}

/// The bolts that have a known place, those that are alike in one group, then each of the `fixed` ones in one of its own;
/// and which bolts are in each.
fn groups(bolts: &[Loose], fixed: &[(Rod, String)]) -> (Vec<Group>, Vec<Vec<usize>>) {
    let mut of_group: Vec<Vec<usize>> = Vec::new();
    for (i, bolt) in bolts.iter().enumerate().filter(|(_, b)| !b.rods.is_empty()) {
        match of_group.iter_mut().find(|g| bolts[g[0]].like == bolt.like) {
            Some(group) => group.push(i),
            None => of_group.push(vec![i]),
        }
    }
    let loose = of_group.iter().map(|g| Group {
        count: g.len(),
        rods: bolts[g[0]].rods.clone(),
    });
    let alone = fixed.iter().map(|(rod, _)| Group {
        count: 1,
        rods: vec![rod.clone()],
    });
    (loose.chain(alone).collect(), of_group)
}

/// Takes from every bolt the places that are taken for certain: by a bolt with a locator, or by one that has no other
/// place. One that would lose all of its places keeps them: that there are too few is told of them.
fn remove_taken(bolts: &mut [Loose], fixed: &[(Rod, String)]) {
    let only = bolts
        .iter()
        .filter(|b| b.open.is_none() && b.rods.len() == 1);
    let only: Vec<(usize, Rod)> = only.map(|b| (b.connector, b.rods[0].clone())).collect();
    for bolt in bolts {
        let taken = |rod: &Rod| {
            let others = only.iter().filter(|(c, _)| *c != bolt.connector);
            let mut certain = fixed.iter().map(|f| &f.0).chain(others.map(|o| &o.1));
            certain.any(|o| rod.meets_for_sure(o))
        };
        let keep: Vec<bool> = bolt.rods.iter().map(|rod| !taken(rod)).collect();
        if keep.len() != bolt.spots.len() || !keep.contains(&true) {
            continue;
        }
        let mut each = keep.iter();
        bolt.spots.retain(|_| each.next() == Some(&true));
        let mut each = keep.iter();
        bolt.rods.retain(|_| each.next() == Some(&true));
    }
}

/// What the `seats` of the `groups` say of the bolts.
fn settled(
    mut bolts: Vec<Loose>,
    seats: Seats,
    (groups, of_group): (&[Group], &[Vec<usize>]),
    fixed: &[(Rod, String)],
) -> Settled {
    let names =
        |of: &[usize]| -> Vec<String> { of.iter().map(|&i| bolts[i].name.clone()).collect() };
    let unknown = |of: Vec<usize>, what: String| Wrong {
        status: Status::Indeterminate,
        why: format!(
            "{} are not shown to go in: {what}. Give their interfaces a locator",
            called(&names(&of))
        ),
        bolts: of,
    };
    let wrong = match seats {
        Seats::Each(may_be) => {
            // (What was not found may be the place of one that takes a known one here.)
            let known = bolts.iter().all(|b| b.open.is_none());
            for (group, may_be) in of_group.iter().zip(may_be).filter(|_| known) {
                for &i in group {
                    let bolt = &mut bolts[i];
                    let mut keep = may_be.iter();
                    bolt.spots.retain(|_| keep.next().is_none_or(|k| *k));
                    let mut keep = may_be.iter();
                    bolt.rods.retain(|_| keep.next().is_none_or(|k| *k));
                }
            }
            None
        }
        Seats::TooFew {
            groups: few,
            places,
            beside,
        } => {
            let of = few.iter().filter_map(|&g| of_group.get(g));
            let of: Vec<usize> = of.flatten().copied().collect();
            let places: Vec<[f64; 2]> = places.iter().map(|&(g, k)| groups[g].rods[k].at).collect();
            Some(match of.iter().find_map(|&i| bolts[i].open.clone()) {
                None => Wrong {
                    status: Status::Fail,
                    why: {
                        let others = few.iter().filter_map(|g| g.checked_sub(of_group.len()));
                        let others = others.map(|k| fixed[k].1.clone());
                        let names: Vec<String> = names(&of).into_iter().chain(others).collect();
                        too_few(&names, &places, beside)
                    },
                    bolts: of,
                },
                Some(open) => {
                    let what = format!(
                        "the only places for them that are known are at {}, and there may be others ({open})",
                        told(&places)
                    );
                    unknown(of, what)
                }
            })
        }
        Seats::Unknown(unknown_of) => {
            let of = unknown_of.iter().filter_map(|&g| of_group.get(g));
            let of: Vec<usize> = of.flatten().copied().collect();
            let what = "whether they all fit beside each other is too close to call, or there are too many ways to try";
            Some(unknown(of, what.into()))
        }
    };
    remove_taken(&mut bolts, fixed);
    for bolt in &mut bolts {
        bolt.open = bolt.open.take().filter(|_| !bolt.clear);
    }
    Settled { bolts, wrong }
}

/// So many searches along the mates are made at most to tell where bolts go in, one for each place of each kind of bolt.
const MAX_SEARCHES: usize = 12;

/// The order of a search along the mates (`solve`) with `bolts` of which some may be in several places. First each of
/// those is at all of them at once: an order that is found then holds wherever they are. Else there is none when there is
/// none without them, or none with one of them wherever that is.
pub(super) fn wherever(
    bolts: &[Loose],
    mut solve: impl FnMut(&[Loose]) -> InsertionOrder,
) -> InsertionOrder {
    let several = Loose::is_in_several;
    let over = |a: &Loose, b: &Loose| {
        let mut both = a
            .rods
            .iter()
            .flat_map(|r| b.rods.iter().map(move |s| (r, s)));
        both.any(|(a, b)| !a.meets(b) && b.is_over(a))
    };
    // (Which of two goes in first is not asked there, where one of them may be in several places.)
    let is_over_one = bolts.iter().enumerate().any(|(i, a)| {
        let mut others = bolts.iter().enumerate().filter(|(k, _)| *k != i);
        others.any(|(_, b)| (several(a) || several(b)) && over(a, b))
    });
    if !is_over_one {
        let found = solve(bolts);
        if found.is_ordered() {
            return found;
        }
    }
    let without = |but: Option<(usize, usize)>| -> Vec<Loose> {
        let each = bolts.iter().enumerate().map(|(i, b)| {
            let mut b = b.clone();
            match but {
                Some((own, place)) if own == i => {
                    b.spots = vec![b.spots[place]];
                    b.rods = b.rods.get(place).cloned().into_iter().collect();
                }
                _ if several(&b) => b.leave_out(),
                _ => {}
            }
            b
        });
        each.collect()
    };
    let left_out = solve(&without(None));
    if left_out.has_no_order() {
        return left_out;
    }
    let first = |i: usize| !bolts[..i].iter().any(|o| o.like == bolts[i].like);
    let each: Vec<usize> = (0..bolts.len())
        .filter(|&i| several(&bolts[i]) && first(i))
        .collect();
    let searches: usize = each.iter().map(|&i| bolts[i].spots.len()).sum();
    let mut known: Vec<(usize, [Vec<[f64; 2]>; 2])> = Vec::new();
    let mut why: Vec<(usize, String)> = Vec::new();
    let mut usable = bolts.to_vec();
    for &i in each.iter().filter(|_| searches <= MAX_SEARCHES) {
        let (mut goes_in, mut does_not) = (Vec::new(), Vec::new());
        let mut last = None;
        for (place, spot) in bolts[i].spots.iter().enumerate() {
            let found = solve(&without(Some((i, place))));
            if found.has_no_order() {
                does_not.push(spot.at);
                last = Some(found);
            } else {
                goes_in.push(spot.at);
            }
        }
        if let Some(found) = last {
            if goes_in.is_empty() {
                return found;
            }
            why.push((
                bolts[i].like,
                format!("at {}: {}", told(&does_not), found.detail),
            ));
        }
        for bolt in usable.iter_mut().filter(|o| o.like == bolts[i].like) {
            bolt.rods.retain(|rod| goes_in.contains(&rod.at));
        }
        known.push((bolts[i].like, [goes_in, does_not]));
    }
    // (Bolts of several kinds may need the same places.)
    usable
        .iter_mut()
        .filter(|b| !b.complete)
        .for_each(|b| b.rods.clear());
    let (groups, of_group) = groups(&usable, &[]);
    if let Seats::TooFew {
        groups: few,
        places,
        beside,
    } = seats(&groups)
    {
        let of: Vec<usize> = few
            .iter()
            .flat_map(|&g| of_group[g].iter().copied())
            .collect();
        let names: Vec<String> = of.iter().map(|&k| bolts[k].name.clone()).collect();
        let places: Vec<[f64; 2]> = places.iter().map(|&(g, k)| groups[g].rods[k].at).collect();
        let own = |like: &usize| of.iter().any(|&k| bolts[k].like == *like);
        let others = why
            .iter()
            .filter(|(like, _)| own(like))
            .map(|(_, why)| why.clone());
        let why: Vec<String> = [too_few(&names, &places, beside)]
            .into_iter()
            .chain(others)
            .collect();
        let wrong = Wrong {
            status: Status::Fail,
            bolts: of,
            why: why.join("; "),
        };
        return wrong.order(bolts);
    }
    let mut order = left_out;
    for stuck in &mut order.stuck_hardware {
        let own = bolts.iter().find(|b| b.connector == stuck.connector);
        let of = own.and_then(|b| Some((b, known.iter().find(|(like, _)| *like == b.like)?)));
        if let Some((b, (_, [goes_in, does_not]))) = of {
            let why = b.at_one_of_several(goes_in, does_not);
            order.detail = order.detail.replace(&stuck.why, &why);
            stuck.why = why;
        }
    }
    order
}
