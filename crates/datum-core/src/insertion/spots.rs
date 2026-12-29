//! The bolts WITHOUT a locator, all of them together: at which places each may be.
//!
//! One bolt may be wherever both its parts have a hole for it ([`reach::Whereabouts`]). Of several each needs a place
//! of its own, beside the others and beside the bolts that have a locator ([`seats`]).

pub(crate) mod seats;

use super::reach::{self, lower_of, nut_face, Reach, Stacked, Whereabouts};
use super::{HardwareKind, InsertionOrder, OrderOutcome, StuckHardware};
use crate::assembly::{AssemblyGraph, SolveResult};
use crate::assembly_collision::member_box;
use crate::discharge::Status;
use crate::fitted::{self, Bolt, Fitted, Piece};
use crate::geom::{BBox, GeometryBackend, Handle};
use crate::ir::{Connector, Design};
use crate::mounting::fmt;
use crate::stacked_bolt::{level, Level, Spot};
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

/// The `bolt` with its head, or the washer under that, at this height, and its nut against the `face` over it (seen from
/// the head: under it). `up`: the head is over its shank.
fn rod(bolt: &Bolt, spot: Spot, up: bool, face: Option<f64>) -> Rod {
    let side = if up { 1.0 } else { -1.0 };
    let pieces = bolt.bodies(face.map(|face| side * (face - spot.seat)));
    Rod {
        at: spot.at,
        play: 0.0,
        pieces: pieces.map(|[r, from, to]| {
            let ends = [spot.seat + side * from, spot.seat + side * to];
            [r, ends[0].min(ends[1]), ends[0].max(ends[1])]
        }),
    }
}

/// Where the nut of a `bolt` at `at` bears on the part `into`, which it is screwed into.
fn face(
    bolt: &Bolt,
    into: Option<Handle>,
    at: [f64; 2],
    up: bool,
    backend: &mut impl GeometryBackend,
) -> Option<f64> {
    let [r, _] = bolt.nut?;
    let mark = backend.arena_mark();
    let face = nut_face(backend, into?, at, [2.0 * bolt.shank[0], 2.0 * r], up);
    let _ = backend.arena_truncate(mark);
    face.ok().flatten()
}

/// The bolt of a `screw` that has a locator in its place, where that is along `Z`.
fn upright(
    design: &Design,
    (graph, solved): (&AssemblyGraph, &SolveResult),
    screw: &Fitted,
    solids: &[Option<Handle>],
    backend: &mut impl GeometryBackend,
) -> Option<Rod> {
    let conn = design.connectors.get(screw.connector)?;
    let w = crate::assembly::world_interface_frame(design, graph, solved, conn.a, screw.joins[0])?;
    let up = w.z_axis()[2];
    if up.abs() < 1.0 - 1e-9 {
        return None;
    }
    let [into, clamped] = screw.joins.map(|m| solids.get(m).copied().flatten());
    let seat = crate::bearing::bearing_face(design, conn, &w, (into, clamped?), backend).ok()?;
    let spot = Spot {
        at: [w.trans[0], w.trans[1]],
        seat: w.trans[2] + up * seat,
    };
    let bolt = Bolt::of(design, conn)?;
    let face = face(&bolt, into, spot.at, up > 0.0, backend);
    Some(rod(&bolt, spot, up > 0.0, face))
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

/// The last machine that a thread has looked at everywhere, and the kind of backend that it did it with. What was found is told in
/// numbers and names, the same whichever backend of that kind measures it again.
struct Memo {
    backend: &'static str,
    machine: (Design, AssemblyGraph, SolveResult),
    /// Whether whoever asks about it asks that: another part comes near one of the bolts.
    is_asked_by_all: bool,
    settled: Settled,
}

thread_local! {
    static MEMO: std::cell::RefCell<Option<Memo>> = const { std::cell::RefCell::new(None) };
}

/// Where the bolts without a locator may be between the placed `solids` of the members, all together. `everywhere`: it is
/// asked whether these are all, also where no other part comes near. (The motion check and the access to the screws ask the same
/// of one machine, and it takes seconds.)
pub(crate) fn settle<B: GeometryBackend>(
    design: &Design,
    graph: &AssemblyGraph,
    solved: &SolveResult,
    solids: &[Option<Handle>],
    everywhere: bool,
    backend: &mut B,
) -> Settled {
    let kind = std::any::type_name::<B>();
    // (A printed leaf may be there as it is or as it works: the design does not say which.)
    let is_told_by_design = design.printed_leaves.is_empty();
    let known = MEMO.with(|memo| {
        let memo = memo.borrow();
        let known = memo
            .as_ref()
            .filter(|m| m.backend == kind && is_told_by_design)?;
        let (own, its_graph, its_places) = &known.machine;
        let is_asked = everywhere || known.is_asked_by_all;
        let is_same = is_asked && its_graph == graph && its_places == solved && own == design;
        is_same.then(|| known.settled.clone())
    });
    if let Some(known) = known {
        return known;
    }
    let (settled, is_asked_by_all) = look(design, (graph, solved), solids, everywhere, backend);
    if (everywhere || is_asked_by_all) && is_told_by_design {
        let machine = (design.clone(), graph.clone(), solved.clone());
        MEMO.with(|memo| {
            *memo.borrow_mut() = Some(Memo {
                backend: kind,
                machine,
                is_asked_by_all,
                settled: settled.clone(),
            });
        });
    }
    settled
}

/// [`settle`], and whether another part comes near one of the bolts.
fn look(
    design: &Design,
    (graph, solved): (&AssemblyGraph, &SolveResult),
    solids: &[Option<Handle>],
    everywhere: bool,
    backend: &mut impl GeometryBackend,
) -> (Settled, bool) {
    let screws = fitted::list(design, graph, &[]).into_iter();
    let screws = screws.filter(|f| matches!(f.piece, Piece::Screw(_)));
    let (located, loose): (Vec<_>, Vec<_>) = screws.partition(|f| f.goes_with.fixed().is_some());
    if loose.is_empty() {
        return (Settled::default(), false);
    }
    let boxes: Vec<Option<BBox>> = (solids.iter())
        .map(|h| h.and_then(|h| member_box(backend, h)))
        .collect();
    let box_of = |m: usize| boxes.get(m).copied().flatten();
    let mut anywhere: Vec<Option<Spot>> = Vec::new();
    let mut stacked = Stacked::default();
    let mut out: Vec<Loose> = Vec::new();
    let mut parts_of: Vec<[Option<Level>; 2]> = Vec::new();
    let conns: Vec<&Connector> = (loose.iter())
        .map(|f| &design.connectors[f.connector])
        .collect();
    for (bolt, &conn) in loose.into_iter().zip(&conns) {
        let members = bolt.joins;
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
            connector: bolt.connector,
            kind: HardwareKind::of(conn),
            name: bolt.name,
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
    for bolt in located {
        let rod = upright(design, (graph, solved), &bolt, solids, backend);
        // (Whether two of these are in each other's way is not asked here.)
        let rod = rod.filter(|rod| !fixed.iter().any(|(o, _)| o.meets(rod)));
        fixed.extend(rod.map(|rod| (rod, bolt.name)));
    }
    // Where another part comes near one of them, or there seem to be too few places, it is asked whether these are all.
    let is_near = out.iter().any(|b| !b.clear);
    let mut everywhere = everywhere || is_near;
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
            let sizes = Bolt::of(design, conn);
            let faces = faces.entry(bolt.like).or_insert_with(|| {
                let nut = sizes.and_then(|z| z.nut);
                let into = nut.and_then(|_| lower_of(*parts, backend));
                let each = places.spots.iter();
                each.map(|s| sizes.and_then(|z| face(&z, into, s.at, true, backend)))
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
            return (found, is_near);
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
        sizes: Option<Bolt>,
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
                ..rod(&sizes, *spot, true, *face)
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
