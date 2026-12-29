//! Whether a bolt gets as far as the part it is screwed into, from where its head comes to rest.
//!
//! A bolt that ends before that part begins holds nothing, whatever the order: it is no
//! hardware that could go in. Where the part begins is measured on the part, not read off the
//! mate frame, whose origin a design may put anywhere on the bolt's line (at the bottom of the
//! hole, say). The thread is the part's material within the bolt's own width, round its line at one
//! height ([`along`]): what stands there on one side alone, a lip over a recess, is none, nor a
//! stretch where it is cut away. A hole wider than that may hold a nut or an insert nobody modelled:
//! there the bolt only has to get into the hole, past its mouth and not still inside the part under
//! its head, and in one wider than its head nobody knows. A part that is on one side of the line alone
//! has no hole there at all: the bolt stands beside it.
//!
//! A bolt whose reach is not known is still hardware like any other: what is known to be wrong with
//! its hole or its tool is said, and only a found order stays undecided for it.

use super::grip::{Hold, HoldBy};
use super::{InsertionOrder, NoWay, OrderOutcome, StuckHardware};
use crate::assembly::{AssemblyGraph, Transform};
use crate::bearing::{along, highest, lies, Footprint, Lies, Stretch, CHORD_MM};
use crate::geom::display::FaceSurface;
use crate::geom::{BBox, GeometryBackend, GeometryResult, Handle};
use crate::ir::{Connector, Design, StandardPartKind};
use crate::stacked_bolt::{
    hole_from, place_at, places, proof, upper_and_lower, Eligible, Goal, Holder, Level, Order,
    Place, Points, Proof, Shank, Shows, Shut, Spot, Step, Unseen,
};

/// Less than this (mm) of a bolt in its part is none.
const LEAST_MM: f64 = 1e-4;

/// How thick and how long (mm) the piece of a bolt's line at its tip is whose surroundings are
/// measured.
const TIP_MM: f64 = 0.01;

/// How far a bolt gets into the part it is screwed into.
#[derive(Clone, Debug, PartialEq)]
pub(crate) enum Reach {
    /// So much of it (mm) is in the thread, and so far it turns on its way there: from where its tip
    /// meets the thread (farther than it is in that, where the thread is interrupted).
    Engaged {
        deep: f64,
        turning: f64,
        /// `None`: not known, its hole could not be measured.
        by: Option<Hold>,
    },
    /// By less than one turn of its thread: how long it is, how much of it is in what holds it (less than nothing:
    /// it ends before that), how much that has to be (mm), the length that holds ([`Hold::longer`]), and the member it is
    /// screwed into.
    Shallow {
        length: f64,
        deep: f64,
        turn: f64,
        longer: Option<f64>,
        by: HoldBy,
        to: usize,
    },
    /// Not at all: how long it is under its head, how far it is from there to that part
    /// (`None`: it ends inside the part under its head), and which of its two members that is.
    Short {
        length: f64,
        needed: Option<f64>,
        to: usize,
    },
    /// Not to where its head is down: how long it is, and how far (mm) it is from under its head to the floor of its
    /// hole, in the member `to`, or (`ledge`) to what reaches into that from one side. `more`: so much of that (mm³) is in
    /// its core, more than may be. (Only of a bolt without a place of its own: another one is moved into its hole.)
    Floor {
        length: f64,
        room: f64,
        ledge: bool,
        more: f64,
        to: usize,
    },
    /// Not at all, as the part under its head has no hole for it on the way.
    NoHole,
    /// Not at all, as it stands beside the part it is screwed into.
    Beside,
    /// Not at all, as that part lies behind its head: its thread points away from it.
    Behind,
    /// Not at all, as there is no place for it in the two parts, of which `to` is the one it is screwed into: its
    /// core gets into both nowhere, or (`falls`: how wide the head is, or the washer under it) only where the
    /// other one does not hold its head.
    NoPlace { falls: Option<f64>, to: usize },
    /// Not known: why.
    Unknown(String),
}

/// That the bolt `name` finds no hole in the part `who`, in words.
pub(super) fn no_hole(name: &str, who: &str) -> String {
    format!(
        "`{name}` cannot be put in: {who} has no hole for its shank there, or not one long and \
         wide enough"
    )
}

/// What is wrong with a bolt, and the member in its way.
pub(super) type Wrong = (Option<usize>, String);

impl Reach {
    /// What is wrong with the bolt `name` that holds `members`, when it does not get to the one it
    /// is screwed into.
    pub(super) fn refused(
        &self,
        name: &str,
        members: [usize; 2],
        names: &[String],
    ) -> Option<Wrong> {
        let called = |m: usize| crate::assembly::member_in_words(names, m);
        let (length, needed, to) = match self {
            Reach::Short { length, needed, to } => (length, needed, to),
            Reach::NoHole => return Some((Some(members[1]), no_hole(name, &called(members[1])))),
            Reach::Beside => {
                let into = called(members[0]);
                return Some((
                    None,
                    format!("`{name}` passes beside {into}, and meets no thread"),
                ));
            }
            Reach::Behind => {
                let [into, clamped] = members.map(called);
                return Some((
                    None,
                    format!(
                        "`{name}` points away from {into}, which it is screwed into: its head sits \
                         on {clamped}, and {into} lies behind that. The part with the thread comes \
                         first in `bolt`, and the `+Z` of the markers points to the head"
                    ),
                ));
            }
            Reach::Shallow {
                length,
                deep,
                turn,
                longer,
                by,
                to,
            } => {
                let into = called(members[*to]);
                let what = match by {
                    HoldBy::Nut => format!("the nut under {into}"),
                    HoldBy::Insert => format!("the insert in {into}"),
                    HoldBy::Thread | HoldBy::Nothing => format!("the thread in {into}"),
                };
                let deep = match *deep > LEAST_MM {
                    true => format!("only {} mm of it are in", crate::mounting::fmt(*deep)),
                    false => "nothing of it is in".to_string(),
                };
                let longer = match longer {
                    Some(longer) => super::grip::take(*longer),
                    None => format!("no longer one helps, the hole in {into} is the reason"),
                };
                let [length, turn] = [*length, *turn].map(crate::mounting::fmt);
                return Some((
                    None,
                    format!(
                        "`{name}` holds nothing: {deep} {what}, less than one turn ({turn} mm). It is \
                         {length} mm long: {longer}"
                    ),
                ));
            }
            Reach::Floor {
                length,
                room,
                ledge,
                to,
                ..
            } => {
                let into = called(members[*to]);
                let (what, that, make) = match ledge {
                    true => ("a ledge in", "that", "Cut that away"),
                    false => ("the floor of", "the floor", "Make the hole deeper"),
                };
                let [length, room] = [*length, *room].map(crate::mounting::fmt);
                return Some((
                    Some(members[*to]),
                    format!(
                        "`{name}` meets {what} its hole in {into} before its head is down: it is \
                         {length} mm long, and from under its head to {that} it is {room} mm. {make}, \
                         or take a shorter bolt"
                    ),
                ));
            }
            Reach::NoPlace { falls, to } => {
                let [into, clamped] = [members[*to], members[1 - to]].map(called);
                let why = match falls {
                    None => format!(
                        "`{name}` cannot be put in: nowhere does its shank get through {clamped} and \
                         into {into}. Their holes are not in line, or too narrow for it"
                    ),
                    Some(wide) => format!(
                        "`{name}` holds nothing: wherever its shank gets through {clamped} and into \
                         {into}, its head falls through {clamped} (it bears with a width of {} mm)",
                        crate::mounting::fmt(*wide)
                    ),
                };
                return Some((None, why));
            }
            Reach::Engaged { .. } | Reach::Unknown(_) => return None,
        };
        let [into, clamped] = [members[*to], members[1 - to]].map(called);
        let length = crate::mounting::fmt(*length);
        let why = match needed {
            Some(needed) => format!(
                "`{name}` does not reach its thread: it is {length} mm long, and its head comes to \
                 rest on {clamped} {} mm from where {into} begins",
                crate::mounting::fmt(*needed)
            ),
            None => format!(
                "`{name}` does not reach its thread: it is {length} mm long and ends inside \
                 {clamped}, before it gets to {into}"
            ),
        };
        Some((None, why))
    }

    /// Of a bolt that is screwed into the member `to` of its two.
    fn into(self, to: usize) -> Reach {
        match self {
            Reach::Short { length, needed, .. } => Reach::Short { length, needed, to },
            Reach::NoPlace { falls, .. } => Reach::NoPlace { falls, to },
            Reach::Floor {
                length,
                room,
                ledge,
                more,
                ..
            } => Reach::Floor {
                length,
                room,
                ledge,
                more,
                to,
            },
            Reach::Shallow {
                length,
                deep,
                turn,
                longer,
                by,
                ..
            } => Reach::Shallow {
                length,
                deep,
                turn,
                longer,
                by,
                to,
            },
            reach => reach,
        }
    }

    /// [`super::HardwareStep::engaged`] with [`super::HardwareStep::turning`], and [`super::HardwareStep::hold`].
    pub(super) fn engaged(&self) -> ([f64; 2], Option<Hold>) {
        match self {
            Reach::Engaged { deep, turning, by } => ([*deep, *turning], *by),
            _ => ([0.0; 2], None),
        }
    }

    /// The length that is recommended ([`Hold::longer`]), where one is asked for.
    fn longer(&mut self) -> Option<&mut Option<f64>> {
        match self {
            Reach::Engaged { by: Some(hold), .. } => Some(&mut hold.longer),
            Reach::Shallow { longer, .. } => Some(longer),
            _ => None,
        }
    }

    /// Whether it is long enough (`None`: nobody knows).
    fn kind(&self) -> Option<bool> {
        match self {
            Reach::Engaged { .. } => Some(true),
            Reach::Unknown(_) => None,
            _ => Some(false),
        }
    }

    /// Why the bolt `name` is not shown to be long enough, when that is not known.
    pub(super) fn unknown(&self, name: &str) -> Option<String> {
        match self {
            Reach::Unknown(why) => {
                Some(format!("`{name}` is not shown to reach its thread: {why}"))
            }
            _ => None,
        }
    }
}

/// No order, for the bolts `stuck` that are too short for any.
pub(super) fn no_order(
    design: &Design,
    graph: &AssemblyGraph,
    stuck: Vec<StuckHardware>,
) -> InsertionOrder {
    stuck_bolts(stuck).measured(design, graph)
}

/// That these bolts were not got in.
pub(super) fn stuck_bolts(stuck: Vec<StuckHardware>) -> InsertionOrder {
    let mut why: Vec<String> = stuck.iter().map(|s| s.why.clone()).collect();
    why.dedup();
    InsertionOrder {
        outcome: OrderOutcome::Indeterminate,
        order: vec![0],
        detail: format!("no insertion order: {}", why.join("; ")),
        no_way: Some(NoWay {
            notes: why,
            ..NoWay::default()
        }),
        stuck_hardware: stuck,
        ..Default::default()
    }
}

impl InsertionOrder {
    /// This order, whose stuck bolts were measured not to fit the parts that they hold, as far as that is a proof.
    pub(super) fn measured(self, design: &Design, graph: &AssemblyGraph) -> InsertionOrder {
        let connectors = || self.stuck_hardware.iter().map(|s| s.connector);
        let hopeless_hardware = super::proof::never_fit(design, graph, connectors());
        let proof = super::proof::of_the_bolts(design, graph, connectors());
        let order = InsertionOrder {
            hopeless_hardware,
            ..self
        };
        match proof {
            Some(proof) => order.proven(proof),
            None => order,
        }
    }
}

/// The [`Reach`] of the bolt of `conn`, which has a place of its own: it stands on the line of the mate
/// frame `w` with its tip at `tip` ([`crate::fitted::Fitted::pose`]), screwed into the placed
/// solid `into`, its head on `clamped`.
pub(super) fn located(
    design: &Design,
    conn: &Connector,
    w: &Transform,
    tip: [f64; 3],
    (into, clamped): (Handle, Handle),
    backend: &mut impl GeometryBackend,
) -> Reach {
    let Some(shank) = Shank::of(design, conn) else {
        return Reach::Unknown("it is no screw".into());
    };
    let axis = w.z_axis();
    let tip: f64 = (0..3).map(|k| (tip[k] - w.trans[k]) * axis[k]).sum();
    let mark = backend.arena_mark();
    let found = measured(shank, w, tip, [into, clamped], backend);
    let _ = backend.arena_truncate(mark);
    found.unwrap_or_else(|e| {
        Reach::Unknown(format!(
            "where the part it is screwed into begins could not be measured: {}",
            e.message
        ))
    })
}

/// Whether the line's own hole is too narrow for the core everywhere: then the bolt cuts its way into that.
fn is_narrow(stretches: &[Stretch]) -> bool {
    !stretches.iter().any(|s| s.round && s.free)
}

/// A bolt with its tip at `tip` in a part that has these stretches along its line: how much of it (mm) is in what
/// is round it there, from where its tip meets the first of that, and how much of that there is. `None`: it is in none.
fn engaged(stretches: &[Stretch], tip: f64) -> Option<[f64; 3]> {
    // (The floor of a hole is none of it, but a hole too narrow for the core is one.)
    let narrow = is_narrow(stretches);
    let round = || stretches.iter().filter(|s| s.round && (s.free || narrow));
    let over = || round().filter(|s| s.high > tip);
    let deep: f64 = over().map(|s| s.high - s.low.max(tip)).sum();
    let turning = over().next()?.high - tip;
    let all = round().map(|s| s.high - s.low).sum();
    (deep > LEAST_MM).then_some([deep, turning, all])
}

/// What holds a bolt on its line, however long it is.
#[derive(Clone, Copy)]
enum Held {
    /// The thread of the part itself.
    Thread,
    /// The nut under that, which meets it so high.
    Nut { face: f64, high: f64 },
    /// The insert in its hole, which begins so high.
    Insert { mouth: f64, long: f64 },
}

/// What a bolt meets on its line, under its head.
#[derive(Clone, Copy)]
struct Line<'a> {
    /// The part it is screwed into, within the width of the thread.
    thread: &'a [Stretch],
    under_head: f64,
    held: Held,
}

impl Line<'_> {
    /// How much of the `bolt` is in what holds it, from where its tip meets that, by what, and how much of that there is.
    /// `None`: there is none.
    fn holds(&self, bolt: Shank) -> Option<([f64; 2], HoldBy, f64)> {
        let tip = self.under_head - bolt.length;
        let (from, by, all) = match self.held {
            Held::Thread => {
                let [deep, turning, all] = engaged(self.thread, tip)?;
                return Some(([deep, turning], HoldBy::Thread, all));
            }
            Held::Nut { face, high } => (face, HoldBy::Nut, high),
            Held::Insert { mouth, long } => (mouth, HoldBy::Insert, long),
        };
        let deep = (from - tip).min(all);
        Some(([deep, deep], by, all))
    }

    /// The [`Reach`] of the `bolt`, as far as what holds it says. It needs one turn of that.
    fn reach(&self, bolt: Shank) -> Option<Reach> {
        let ([deep, turning], by, all) = self.holds(bolt)?;
        let hold = Hold {
            by,
            all,
            longer: None,
        };
        let little = hold.is_little(deep, bolt.nominal);
        let longer = little.then(|| self.longer(bolt)).flatten();
        Some(match bolt.is_a_turn(deep) {
            true => Reach::Engaged {
                deep,
                turning,
                by: Some(Hold { longer, ..hold }),
            },
            false => Reach::Shallow {
                length: bolt.length,
                deep,
                turn: bolt.turn(),
                longer,
                by,
                to: 0,
            },
        })
    }

    /// The shortest longer bolt that can be bought and is held here with nothing to tell of it, else the shortest that is
    /// held at all where the `bolt` is not: tried one after the other.
    fn longer(&self, bolt: Shank) -> Option<f64> {
        let lengths = crate::norms::cap_screw(bolt.nominal)?.standard_lengths;
        // (By one turn at least, and whether by as much as it should be.)
        let held = |bolt: Shank| -> Option<bool> {
            let ([deep, _], by, all) = self.holds(bolt)?;
            let hold = Hold {
                by,
                all,
                longer: None,
            };
            let holds = bolt.is_a_turn(deep) && !self.is_blocked(bolt);
            holds.then(|| !hold.is_little(deep, bolt.nominal))
        };
        let longer = lengths.iter().filter(|l| **l > bolt.length);
        let longer = longer.filter_map(|l| Some((*l, held(Shank { length: *l, ..bolt })?)));
        let longer: Vec<(f64, bool)> = longer.collect();
        let enough = longer.iter().find(|(_, enough)| *enough);
        let is_held = held(bolt).is_some();
        let found = enough.or_else(|| longer.first().filter(|_| !is_held));
        found.map(|(length, _)| *length)
    }

    /// Whether something of that part is in the way of the core before the head is down. (It cuts its way into a hole that
    /// is too narrow for it, but only where that is its thread: one for an insert is wider, and has a floor.)
    fn is_blocked(&self, bolt: Shank) -> bool {
        let tip = self.under_head - bolt.length + bolt.digs();
        let cuts = matches!(self.held, Held::Thread) && is_narrow(self.thread);
        !cuts && self.thread.iter().any(|s| !s.free && s.high > tip)
    }
}

/// Where a nut with a ring of these widths bears on the part `into`, for a bolt along `Z` at `at` with its head `up`
/// over that: the face on the other side of it. `None`: there is none.
pub(super) fn nut_face(
    backend: &mut impl GeometryBackend,
    into: Handle,
    at: [f64; 2],
    [inner, outer]: [f64; 2],
    up: bool,
) -> GeometryResult<Option<f64>> {
    // (The nut comes from below, as far as the lowest that the part has over its face.)
    let side = if up { -1.0 } else { 1.0 };
    let turned = Transform {
        rot: [[1.0, 0.0, 0.0], [0.0, side, 0.0], [0.0, 0.0, side]],
        trans: [-at[0], -side * at[1], 0.0],
    };
    let turned = crate::mechanism::place(backend, into, &turned)?;
    let ring = Footprint { inner, outer };
    let face = highest(backend, turned, ring, f64::INFINITY)?;
    Ok(face.map(|z| side * z))
}

/// The solid of the lower one of the two parts.
pub(super) fn lower_of(
    parts: [Option<Level>; 2],
    backend: &mut impl GeometryBackend,
) -> Option<Handle> {
    let [Some(a), Some(b)] = parts else {
        return None;
    };
    let parts = [a, b];
    let order = upper_and_lower(backend, parts).ok()?;
    Some(parts[order[1]].solid)
}

/// The [`Reach`] of the bolt of `conn` at these places alone, where it is not shown to hold at all of those it was asked
/// about before (`known`). `None`: that stands.
pub(super) fn of_places(
    design: &Design,
    conn: &Connector,
    parts: [Option<Level>; 2],
    (known, spots): (&Reach, &[Spot]),
    backend: &mut impl GeometryBackend,
) -> Option<Reach> {
    let (Some(bolt), [Some(a), Some(b)]) = (Shank::of(design, conn), parts) else {
        return None;
    };
    if known.kind() == Some(true) {
        return None;
    }
    let parts = [a, b];
    let order = upper_and_lower(backend, parts).ok()?;
    let mark = backend.arena_mark();
    let mut measured = || {
        let mut found = InHoles::default();
        for spot in spots {
            let mut place = None;
            for over in [order, [order[1], order[0]]] {
                let line = (spot.at, over, 0);
                place = place_at(design, conn, bolt, (parts, order), line, backend).ok()?;
                if place.is_some() {
                    break;
                }
            }
            let place = place?;
            let reach = at_a_place(bolt, &place, backend).ok()?;
            found.all.push((place, reach));
        }
        found.reach(bolt)
    };
    let reach = measured();
    let _ = backend.arena_truncate(mark);
    reach
}

/// The [`Reach`] of a bolt by the nut or insert that its design states, whatever its hole is by itself: on the
/// [`Line`] with this `thread` and head, in the part `into` as that line has it.
fn by_its_holder(
    bolt: Shank,
    holder: Holder,
    (thread, under_head): (&[Stretch], f64),
    into: Handle,
    backend: &mut impl GeometryBackend,
) -> GeometryResult<Reach> {
    if lies(backend, into, [f64::NEG_INFINITY, under_head])? != Some(Lies::Round) {
        return Ok(Reach::Beside);
    }
    let held = match holder {
        Holder::Nut { high, wide } => {
            let ring = [bolt.nominal, wide];
            let Some(face) = nut_face(backend, into, [0.0; 2], ring, true)? else {
                return Ok(Reach::Unknown(
                    "its nut finds no face under the part it is screwed into, the hole there is wider \
                     than the nut"
                        .into(),
                ));
            };
            Held::Nut { face, high }
        }
        Holder::Insert { long } => {
            let within = Footprint {
                inner: bolt.core(),
                outer: bolt.head,
            };
            let hole = along(backend, into, within, [f64::NEG_INFINITY, under_head])?;
            let Some(mouth) = hole.iter().find(|s| s.round) else {
                return Ok(Reach::Unknown(
                    "where the hole with its insert begins could not be measured".into(),
                ));
            };
            Held::Insert {
                mouth: mouth.high,
                long,
            }
        }
    };
    let line = Line {
        thread,
        under_head,
        held,
    };
    let none = || Reach::Unknown("what holds it could not be measured".into());
    Ok(line.reach(bolt).unwrap_or_else(none))
}

fn measured(
    bolt: Shank,
    w: &Transform,
    tip: f64,
    [into, clamped]: [Handle; 2],
    backend: &mut impl GeometryBackend,
) -> GeometryResult<Reach> {
    let into = crate::mechanism::place(backend, into, &w.inverse())?;
    let under_head = tip + bolt.length;
    if backend.measure_bbox(into)?.min[2] > under_head - LEAST_MM {
        return Ok(Reach::Behind);
    }
    let up_to_the_head = [f64::NEG_INFINITY, under_head];
    let width = |outer: f64| Footprint {
        inner: bolt.core(),
        outer,
    };
    // (What stands in the way of its core is no thread, but is judged with its way in.)
    let thread = along(backend, into, width(bolt.thread()), up_to_the_head)?;
    if let Some(holder) = bolt.holder {
        let reach = by_its_holder(bolt, holder, (&thread, under_head), into, backend)?;
        if reach.kind() == Some(false) {
            // (Not for its length alone, when there is no hole for it under its head.)
            let clamped = crate::mechanism::place(backend, clamped, &w.inverse())?;
            let core = Footprint {
                inner: 0.0,
                outer: bolt.core(),
            };
            if highest(backend, clamped, core, under_head)?.is_some_and(|z| z > tip) {
                return Ok(Reach::NoHole);
            }
        }
        return Ok(reach);
    }
    let line = Line {
        thread: &thread,
        under_head,
        held: Held::Thread,
    };
    if let Some(reach) = line.reach(bolt) {
        return Ok(reach);
    }
    // Farther in: a hole of the bolt's width, or only the floor of this one?
    let farther = hole_from(&thread, bolt, tip);
    let disc = |outer: f64| Footprint { inner: 0.0, outer };
    let facing = thread.iter().any(|s| s.facing && s.high > tip);
    if farther.is_none() && !facing {
        let beside = highest(backend, into, disc(bolt.thread()), under_head)?;
        if beside.is_some_and(|z| z - tip > LEAST_MM) {
            // (All of the part may be on that side.)
            if lies(backend, into, up_to_the_head)? == Some(Lies::Aside) {
                return Ok(Reach::Beside);
            }
            return Ok(Reach::Unknown(
                "the part it is screwed into has material for a thread on one side of it alone"
                    .into(),
            ));
        }
    }
    let clamped = crate::mechanism::place(backend, clamped, &w.inverse())?;
    let short = |backend: &mut _, begins: Option<f64>| -> GeometryResult<Reach> {
        // (Not for its length alone, when there is no hole for it under its head.)
        let solid = highest(backend, clamped, disc(bolt.core()), under_head)?;
        if solid.is_some_and(|z| z > tip) {
            return Ok(Reach::NoHole);
        }
        // (A frame on the face the part begins at is not off it by the kernel's noise.)
        let level = |z: f64| if z.abs() < 1e-6 { 0.0 } else { z };
        Ok(Reach::Short {
            length: bolt.length,
            needed: begins.map(|z| under_head - level(z)),
            to: 0,
        })
    };
    // Within the width of its head: what may hold a nut or an insert, and where the part begins under
    // the head for one that ends before.
    let wide = along(backend, into, width(bolt.head), up_to_the_head)?;
    let begins = wide.iter().find(|s| s.round && s.high <= tip + LEAST_MM);
    let begins = begins.map(|s| s.high);
    if lies(backend, into, [tip, under_head])? != Some(Lies::Round) {
        // It ends before the part, or never meets it.
        if lies(backend, into, [f64::NEG_INFINITY, tip])? != Some(Lies::Round) {
            return Ok(Reach::Beside);
        }
        return short(backend, begins);
    }
    // In a hole, or still inside a part that reaches into it? The nearer wall is the one.
    let beside = highest(backend, clamped, disc(bolt.head), tip + TIP_MM)?;
    if beside.is_some_and(|z| z > tip) {
        let end = backend.cylinder(TIP_MM, TIP_MM)?;
        let end = backend.translate(end, 0.0, 0.0, tip)?;
        if backend.separation(end, clamped)? < backend.separation(end, into)? {
            return short(backend, farther);
        }
    }
    Ok(match (engaged(&wide, tip), farther) {
        (Some(_), Some(z)) => Reach::Unknown(format!(
            "it ends in a hole wider than its thread, {} mm before the one of its width",
            crate::mounting::fmt(tip - z)
        )),
        (Some([deep, turning, all]), None) => Reach::Engaged {
            deep,
            turning,
            by: Some(Hold {
                by: HoldBy::Nothing,
                all,
                longer: None,
            }),
        },
        // (In a recess over its thread.)
        (None, Some(_)) => return short(backend, begins.or(farther)),
        (None, None) => Reach::Unknown(
            "the part it is screwed into has no material within the width of its head on every side, \
             and no nut or insert is modelled there"
                .into(),
        ),
    })
}

/// The [`Reach`] of bolts without a place of their own, by the solids they hold and what they are of:
/// for many bolts between two plates it is measured once.
#[derive(Default)]
pub(super) struct Stacked(Vec<(Alike, Measured)>);

/// The [`Reach`] of a bolt without a place of its own, and where it may be.
pub(super) type Measured = (Reach, Whereabouts);

/// The places a bolt without one of its own may be in, as far as they are known.
#[derive(Clone, Default)]
pub(super) struct Whereabouts {
    pub spots: Vec<Spot>,
    /// More of them, of which it is not known how high its head sits there.
    unmeasured: Vec<[f64; 2]>,
    /// Whether it needs a hole with a thread: then one that is merely open is none for it.
    pub threaded: bool,
    /// Whether these are all there are, or why there may be others. `None`: nobody has asked.
    pub all: Option<Result<(), String>>,
}

/// Of a bolt with more places than this none is looked at by itself.
const MAX_SPOTS: usize = 400;

impl Whereabouts {
    /// Measures those that are not, and shows that there are no others, or finds them.
    fn complete(
        &mut self,
        design: &Design,
        conn: &Connector,
        parts: [Option<Level>; 2],
        backend: &mut impl GeometryBackend,
    ) {
        if self.all.is_some() {
            return;
        }
        let mark = backend.arena_mark();
        let all = self.look(design, conn, parts, backend);
        let _ = backend.arena_truncate(mark);
        let mut all =
            all.unwrap_or_else(|e| Err(format!("they could not be measured: {}", e.message)));
        if self.spots.is_empty() {
            // (Of a block or a cylinder with nothing but bores the design says it.)
            let its_bore = Shank::of(design, conn).and_then(|bolt| in_their_bores(bolt, parts));
            self.spots.extend(its_bore);
            all = match its_bore {
                Some(_) => Ok(()),
                None => all.and(Err("none is known".to_string())),
            };
        }
        self.all = Some(all);
    }

    fn look(
        &mut self,
        design: &Design,
        conn: &Connector,
        parts: [Option<Level>; 2],
        backend: &mut impl GeometryBackend,
    ) -> GeometryResult<Result<(), String>> {
        let (Some(bolt), [Some(a), Some(b)]) = (Shank::of(design, conn), parts) else {
            return Ok(Err("the parts could not be measured".into()));
        };
        if self.spots.len() + self.unmeasured.len() > MAX_SPOTS {
            return Ok(Err(format!("there are more than {MAX_SPOTS} of them")));
        }
        let parts = [a, b];
        let order = upper_and_lower(backend, parts)?;
        let measured = |at, over, backend: &mut _| {
            let line = (at, over, 0);
            place_at(design, conn, bolt, (parts, order), line, backend)
        };
        for at in std::mem::take(&mut self.unmeasured) {
            // (Which part is the upper one there is not known here.)
            for over in [order, [order[1], order[0]]] {
                if let Some(place) = measured(at, over, backend)? {
                    self.takes(&place);
                    break;
                }
            }
        }
        loop {
            let goal = Goal {
                threaded: self.threaded,
                shows: Shows::Listed,
            };
            let mut proof = proof((parts, order), bolt, goal, backend)?;
            let known = self.spots.iter();
            known.for_each(|spot| proof.takes_note(spot.at, goal.threaded, true));
            loop {
                let (at, over) = match proof.next() {
                    Step::Proven => return Ok(Ok(())),
                    Step::Open(why) => return Ok(Err(why.to_string())),
                    Step::Measure(at, over) => (at, over),
                };
                let place = measured(at, over, backend)?;
                let Some(place) = place.filter(|place| proof.asks_for(place.threaded)) else {
                    continue;
                };
                self.takes(&place);
                if self.threaded != goal.threaded {
                    break;
                }
                proof.takes_note(place.at, place.threaded, true);
            }
        }
    }

    /// One more place, if it is one: the first with a thread is the only one there is.
    fn takes(&mut self, place: &Place) {
        if place.threaded && !self.threaded {
            self.threaded = true;
            self.spots.clear();
        }
        if place.threaded == self.threaded {
            self.spots.push(Spot {
                at: place.at,
                seat: place.seat,
            });
        }
    }
}

/// The one place of a bolt between two parts of which the design itself says that they have nothing but bores, all on the
/// stack's axis.
fn in_their_bores(bolt: Shank, parts: [Option<Level>; 2]) -> Option<Spot> {
    let [a, b] = parts;
    let (a, b) = (a?, b?);
    let (upper, lower) = if a.bottom >= b.bottom { (a, b) } else { (b, a) };
    let holds = (bolt.core()..bolt.bears).contains(&upper.bore?);
    (holds && lower.bore? > 0.0 && upper.bottom >= lower.top - LEAST_MM).then_some(Spot {
        at: [0.0; 2],
        seat: upper.top,
    })
}

/// Bolts that are alike: the two parts' solids, the screw, its washer, and its nut or insert.
type Alike = ([Option<Handle>; 2], [Option<(StandardPartKind, String)>; 3]);

impl Stacked {
    /// [`stacked`]: at this number in the list, the same one for all bolts that are alike.
    pub(super) fn reach(
        &mut self,
        design: &Design,
        conn: &Connector,
        parts: [Option<Level>; 2],
        backend: &mut impl GeometryBackend,
    ) -> usize {
        let solids = parts.map(|p| p.map(|p| p.solid));
        let bought = [conn.fastener(), conn.washer(), conn.nut].map(|i| {
            let part = design.standard_parts.get(i?)?;
            Some((part.kind, part.designation.clone()))
        });
        let alike = (solids, bought);
        if let Some(known) = self.0.iter().position(|(a, _)| *a == alike) {
            return known;
        }
        let mut places = Whereabouts::default();
        let mut reach = stacked(design, conn, parts, &mut places, backend);
        let is_held = reach.kind() == Some(true);
        if let Some(longer) = reach.longer() {
            let shown = |from: f64| shown_longer(design, conn, parts, (from, is_held), backend);
            *longer = longer.and_then(shown);
        }
        self.0.push((alike, (reach, places)));
        self.0.len() - 1
    }

    /// What is known of the bolts of this number ([`Self::reach`]).
    pub(super) fn of(&self, like: usize) -> Option<&Measured> {
        self.0.get(like).map(|(_, measured)| measured)
    }

    /// Finds every place there is for the bolts of this number, that of `conn` among them ([`Whereabouts::all`]).
    pub(super) fn look_everywhere(
        &mut self,
        like: usize,
        (design, conn): (&Design, &Connector),
        parts: [Option<Level>; 2],
        backend: &mut impl GeometryBackend,
    ) {
        if let Some((_, (_, places))) = self.0.get_mut(like) {
            places.complete(design, conn, parts, backend);
        }
    }
}

/// The [`Reach`] of the bolt of `conn`, which has no place of its own, its head on the upper one of
/// its two `parts`. Where both have a hole for it, it is measured there. Where they have none, nobody
/// knows how thick the upper part is at its hole, and it is only known to be long enough, or too short,
/// when it is so wherever that is. Where not all of their holes were looked at, one of the others may be
/// its own: then both have to say the same. `known_places`: those that are known.
fn stacked(
    design: &Design,
    conn: &Connector,
    parts: [Option<Level>; 2],
    known_places: &mut Whereabouts,
    backend: &mut impl GeometryBackend,
) -> Reach {
    let Some(bolt) = Shank::of(design, conn) else {
        return Reach::Unknown("it is no screw".into());
    };
    let [Some(a), Some(b)] = parts else {
        return Reach::Unknown("the parts it holds could not be measured".into());
    };
    let parts = [a, b];
    let order = match upper_and_lower(backend, parts) {
        Ok(order) => order,
        Err(e) => {
            return Reach::Unknown(format!(
                "which of the two parts lies over the other could not be measured: {}",
                e.message
            ))
        }
    };
    let (upper, lower) = (parts[order[0]], parts[order[1]]);
    let mark = backend.arena_mark();
    let found = in_their_holes(design, conn, bolt, (parts, order), backend);
    let mut failed = None;
    let mut found = found.unwrap_or_else(|e| {
        failed = Some(format!("their holes could not be measured ({})", e.message));
        // (Of a block or a cylinder the design says all, and where no bore of theirs lets the head through
        // nothing depends on where the bolt is.)
        let narrow = |p: Level| p.bore.is_some_and(|d| d < bolt.bears);
        InHoles {
            unseen: (!narrow(upper) || !narrow(lower)).then_some("none could be measured"),
            ..Default::default()
        }
    });
    let known = found.known(bolt, (upper, lower, order[1]), failed.as_deref(), backend);
    // (Of parts whose holes could not be measured the design itself says all, where that is no guess.)
    let known = match failed {
        None => proven(
            design,
            conn,
            bolt,
            (parts, order),
            (&mut found, known),
            backend,
        ),
        Some(_) => known,
    };
    // (With what the proof came upon.)
    *known_places = found.places();
    let _ = backend.arena_truncate(mark);
    known
}

/// The first standard length from `from` on, longer than that of the bolt of `conn`, that is held with nothing to tell of
/// it wherever the bolt may be; else the first that is held at all where that one is not (`is_held`). Each is tried as if
/// the design had it, up to one that is not shown to hold: what is in its way is in that of a longer one, too.
fn shown_longer(
    design: &Design,
    conn: &Connector,
    parts: [Option<Level>; 2],
    (from, is_held): (f64, bool),
    backend: &mut impl GeometryBackend,
) -> Option<f64> {
    let nominal = Shank::of(design, conn)?.nominal;
    let lengths = crate::norms::cap_screw(nominal)?.standard_lengths;
    let mut design = design.clone();
    let mut held = None;
    for length in lengths.iter().filter(|length| **length >= from) {
        let screw = design.standard_parts.get_mut(conn.fastener()?)?;
        screw.dimensions.get_mut("length")?.value = *length;
        let reach = stacked(&design, conn, parts, &mut Whereabouts::default(), backend);
        let Reach::Engaged {
            deep,
            by: Some(hold),
            ..
        } = reach
        else {
            break;
        };
        if !hold.is_little(deep, nominal) {
            return Some(*length);
        }
        held = held.or(Some(*length));
    }
    held.filter(|_| !is_held)
}

/// `known` of a bolt at the holes that were `found`, once it is shown that no place was missed where it is otherwise
/// ([`Proof`]): neither is it ordered, nor told to be too short, for the holes alone that the search came upon. What the
/// proof finds is judged with the others. Where the search found none, it is shown that there is none.
fn proven(
    design: &Design,
    conn: &Connector,
    bolt: Shank,
    (parts, order): ([Level; 2], Order),
    (found, mut known): (&mut InHoles, Reach),
    backend: &mut impl GeometryBackend,
) -> Reach {
    let lost = |e: crate::geom::GeometryError| {
        not_known(&format!(
            "whether it has another place could not be measured ({})",
            e.message
        ))
    };
    let levels = (parts[order[0]], parts[order[1]]);
    // (A reason why there may be one that is not looked for here stays.)
    let no_place =
        |found: &InHoles| found.all.is_empty() && (found.unseen.is_none() || found.limited);
    let mut of: Option<(Goal, Proof)> = None;
    loop {
        let threaded = found.threaded();
        let none = no_place(found) && known.kind() != Some(false);
        if of.as_ref().is_none_or(|(goal, _)| {
            goal.threaded != threaded || none != (goal.shows == Shows::NoPlace)
        }) {
            // (A place that does not hold may be one with one that does.)
            let differ = found.differ();
            if known.kind().is_none() && !differ && !none {
                return known;
            }
            let short = known.kind() == Some(false) && !differ;
            // (It may be so short that this needs no other proof.)
            if short && wherever_it_is(bolt, levels, backend).kind() == Some(false) {
                return known;
            }
            let shows = match (none, short) {
                (true, _) => Shows::NoPlace,
                (false, true) => Shows::Not,
                (false, false) => Shows::Holds,
            };
            let goal = Goal { threaded, shows };
            let mut new = match proof((parts, order), bolt, goal, backend) {
                Ok(new) => new,
                Err(e) => return lost(e),
            };
            for (place, reach) in &found.all {
                takes_note(&mut new, bolt, place, reach);
            }
            if differ {
                found.all.retain(|(place, reach)| {
                    reach.kind() == Some(true) || !new.is_one_with_a_place(place.at)
                });
            }
            of = Some((goal, new));
        }
        known = found.known(bolt, (levels.0, levels.1, order[1]), None, backend);
        let says = |goal: &Goal| match goal.shows {
            Shows::Holds => known.kind() == Some(true),
            Shows::Not => known.kind() == Some(false),
            Shows::NoPlace | Shows::NoWay | Shows::Listed => true,
        };
        let Some((goal, proof)) = of.as_mut().filter(|(goal, _)| says(goal)) else {
            return known;
        };
        match proof.next() {
            Step::Proven if goal.shows == Shows::NoPlace => {
                let falls = match no_way((parts, order), bolt, *goal, backend) {
                    Ok(true) => None,
                    Ok(false) => Some(bolt.bears),
                    Err(e) => return lost(e),
                };
                return Reach::NoPlace {
                    falls,
                    to: order[1],
                };
            }
            Step::Proven => return known,
            Step::Open(why) => {
                let is = match goal.shows {
                    Shows::Holds => "long enough",
                    Shows::Not => "too short",
                    Shows::NoPlace | Shows::NoWay | Shows::Listed => {
                        return not_known(&format!(
                            "no place was found where it gets through both parts and its head holds, but \
                             there may be one: {why}"
                        ))
                    }
                };
                return not_known(&format!(
                    "it is {is} at every place that was found, but there may be another one: {why}"
                ));
            }
            Step::Measure(at, over) => {
                let line = (at, over, found.eligible.next_kind());
                let place = place_at(design, conn, bolt, (parts, order), line, backend);
                let place = place.and_then(|place| {
                    let Some(place) = place else { return Ok(None) };
                    let reach = at_a_place(bolt, &place, backend)?;
                    Ok(Some((place, reach)))
                });
                match place {
                    Err(e) => return lost(e),
                    Ok(Some((place, reach))) if proof.asks_for(place.threaded) => {
                        takes_note(proof, bolt, &place, &reach);
                        found.eligible.add(place.at);
                        found.all.push((place, reach));
                    }
                    // (Nothing there that counts: then the squares round it have to say so.)
                    Ok(_) => {}
                }
            }
        }
    }
}

/// Lets the `proof` know what was measured at a place.
fn takes_note(proof: &mut Proof, bolt: Shank, place: &Place, reach: &Reach) {
    proof.takes_note(place.at, place.threaded, reach.kind() == Some(true));
    if let Reach::Floor { room, more, .. } = reach {
        proof.is_shut(Shut {
            at: place.at,
            more: *more,
            tip: place.seat + bolt.washer - bolt.length,
            high: bolt.length - room,
        });
    }
}

/// Whether the core of a bolt that has no place in both parts gets into them nowhere, whatever is under its head.
fn no_way(
    parts: ([Level; 2], Order),
    bolt: Shank,
    goal: Goal,
    backend: &mut impl GeometryBackend,
) -> GeometryResult<bool> {
    let goal = Goal {
        shows: Shows::NoWay,
        ..goal
    };
    let step = proof(parts, bolt, goal, backend)?.next();
    Ok(matches!(step, Step::Proven))
}

/// That the place of a bolt decides, and is not known.
fn not_known(why: &str) -> Reach {
    Reach::Unknown(format!(
        "{why}, and where its hole is is not known: give both its interfaces a locator"
    ))
}

/// The places a bolt can be at in the holes of both parts, and how far it reaches at each.
#[derive(Default)]
struct InHoles {
    all: Vec<(Place, Reach)>,
    eligible: Eligible,
    /// [`crate::stacked_bolt::Places::unseen`] and [`crate::stacked_bolt::Places::limited`].
    unseen: Option<Unseen>,
    limited: bool,
    /// [`crate::stacked_bolt::Places::differ`].
    differ: bool,
}

/// The [`Reach`] of a bolt at a place.
fn at_a_place(
    bolt: Shank,
    place: &Place,
    backend: &mut impl GeometryBackend,
) -> GeometryResult<Reach> {
    let w = Transform::translation(place.at[0], place.at[1], 0.0);
    let under_head = place.seat + bolt.washer;
    let tip = under_head - bolt.length;
    let [upper, lower] = place.parts;
    let line = Line {
        thread: &place.thread,
        under_head,
        held: Held::Thread,
    };
    let reach = match bolt.holder {
        Some(holder) => {
            let into = crate::mechanism::place(backend, lower, &w.inverse())?;
            by_its_holder(bolt, holder, (&place.thread, under_head), into, backend)?
        }
        None => match line.reach(bolt) {
            Some(reach) => reach,
            None => measured(bolt, &w, tip, [lower, upper], backend)?,
        },
    };
    let in_the_way = match reach.kind() {
        Some(true) => in_its_way(bolt, line, (&w, lower), backend)?,
        _ => None,
    };
    Ok(in_the_way.unwrap_or(reach).into(place.order[1]))
}

/// What is no higher than a floor by more than this (mm) is that.
const SAME_MM: f64 = 1e-3;

/// The [`Reach::Floor`] of a bolt on this line, at `w`, whose core meets the part `into` before its head is down: has more
/// in common with it than it may have.
fn in_its_way(
    bolt: Shank,
    line: Line,
    (w, into): (&Transform, Handle),
    backend: &mut impl GeometryBackend,
) -> GeometryResult<Option<Reach>> {
    let tip = line.under_head - bolt.length;
    let is_mesh = !backend.mesh_triangles(into)?.is_empty();
    let floor = (line.thread.iter()).find(|s| s.floor() && s.high > tip + bolt.digs());
    let here = crate::mechanism::place(backend, into, &w.inverse())?;
    let top = |backend: &mut _, wide: f64| {
        let disc = Footprint {
            inner: 0.0,
            outer: wide,
        };
        highest(backend, here, disc, line.under_head)
    };
    let (top, more) = if is_mesh {
        // (A mesh has no volume. What is well within the core is in its way, and what closes the hole.)
        let within = top(backend, bolt.core() - 4.0 * CHORD_MM)?;
        let within = within.filter(|z| *z > tip + bolt.digs());
        match within
            .into_iter()
            .chain(floor.map(|s| s.high))
            .reduce(f64::max)
        {
            Some(top) => (top, 0.0),
            None => return Ok(None),
        }
    } else {
        let core = backend.cylinder(bolt.core(), bolt.length)?;
        let core = backend.translate(core, w.trans[0], w.trans[1], tip)?;
        let common = backend.common_volume(core, into)?;
        if common <= super::MOTION_CLEARANCE_ALLOWANCE {
            return Ok(None);
        }
        let top = top(backend, bolt.core())?.unwrap_or(line.under_head);
        (top, common - super::MOTION_CLEARANCE_ALLOWANCE)
    };
    Ok(Some(Reach::Floor {
        length: bolt.length,
        room: line.under_head - top,
        ledge: floor.is_none_or(|s| top - s.high > SAME_MM),
        more,
        to: 0,
    }))
}

/// The [`InHoles`] of a bolt between both `parts`, which as a whole have this [`Order`].
fn in_their_holes(
    design: &Design,
    conn: &Connector,
    bolt: Shank,
    parts: ([Level; 2], Order),
    backend: &mut impl GeometryBackend,
) -> GeometryResult<InHoles> {
    let places = places(design, conn, bolt, parts, backend)?;
    let mut all: Vec<(Place, Reach)> = Vec::new();
    for place in places.all {
        let reach = at_a_place(bolt, &place, backend)?;
        all.push((place, reach));
    }
    Ok(InHoles {
        all,
        eligible: places.eligible,
        unseen: places.unseen,
        limited: places.limited,
        differ: places.differ,
    })
}

impl InHoles {
    /// Whether some are holes of the thread's width: then no other hole is one the bolt is in.
    fn threaded(&self) -> bool {
        self.all.iter().any(|(place, _)| place.threaded)
    }

    /// Those that count.
    fn counting(&self) -> Vec<&(Place, Reach)> {
        let threaded = self.threaded();
        let counts = self.all.iter().filter(|(p, _)| p.threaded || !threaded);
        counts.collect()
    }

    /// Where the bolt may be, as far as that is known.
    fn places(&self) -> Whereabouts {
        let counting: Vec<&Place> = self.counting().into_iter().map(|(p, _)| p).collect();
        let spot = |place: &&Place| Spot {
            at: place.at,
            seat: place.seat,
        };
        let mut spots: Vec<Spot> = counting.iter().map(spot).collect();
        let mut unmeasured = Vec::new();
        for (at, alike) in self.eligible.besides(&counting) {
            match alike.filter(|_| !self.differ) {
                Some(place) => spots.push(Spot { at, ..spot(&place) }),
                None => unmeasured.push(at),
            }
        }
        Whereabouts {
            spots,
            unmeasured,
            threaded: self.threaded(),
            all: None,
        }
    }

    /// Whether the bolt holds at one and not at another.
    fn differ(&self) -> bool {
        let all = self.counting();
        let mut hold = all.iter().map(|(_, reach)| reach.kind() == Some(true));
        let first = hold.next();
        hold.any(|holds| Some(holds) != first)
    }

    /// What they say of the bolt, all of them together. `None`: there are none.
    fn reach(&self, bolt: Shank) -> Option<Reach> {
        let mut found = self.counting();
        // (The bolt has play: right beside a place where it holds it is still in that hole. Of a kind it may hold at
        // one end and not at the other: then nobody knows where between them it does.)
        let holds = |reach: &Reach| reach.kind() == Some(true);
        let nowhere = found.iter().filter(|(_, r)| !holds(r));
        let nowhere: Vec<usize> = nowhere.map(|(place, _)| place.kind).collect();
        let all_of = |place: &Place| self.eligible.like(place).iter().copied();
        let mut held = Points::new(0.5 * bolt.nominal);
        let mut known: Vec<usize> = Vec::new();
        for (place, _) in found.iter().filter(|(_, r)| holds(r)) {
            held.put(place.at);
            if !nowhere.contains(&place.kind) && !known.contains(&place.kind) {
                known.push(place.kind);
                all_of(place).for_each(|at| held.put(at));
            }
        }
        found.retain(|(place, r)| holds(r) || !all_of(place).all(|at| held.has(at)));
        let all: Vec<&Reach> = found.into_iter().map(|(_, r)| r).collect();
        let first = all.first()?;
        let undecided = all.iter().find(|r| matches!(r, Reach::Unknown(_)));
        let differ = all.iter().any(|r| r.kind() != first.kind());
        let too_short = all.iter().any(|r| matches!(r, Reach::Short { .. }));
        match undecided {
            Some(_) if differ => Some(not_known(
                "it is not shown to be long enough at every hole both parts have for it",
            )),
            Some(why) => Some((*why).clone()),
            None if differ && too_short => Some(not_known(
                "it is long enough at one of the holes both parts have, and not at another",
            )),
            None if differ => Some(not_known(
                "it holds at one of the holes both parts have, and not at another",
            )),
            // (Of several alike: the one it goes into the least, or that it misses by the least.)
            None => {
                let by = |r: &Reach| match r {
                    Reach::Engaged { deep, .. } | Reach::Shallow { deep, .. } => *deep,
                    Reach::Short { needed, .. } => needed.unwrap_or(f64::INFINITY),
                    _ => 0.0,
                };
                let least = all.into_iter().min_by(|a, b| by(a).total_cmp(&by(b)));
                least.cloned()
            }
        }
    }

    /// What is known of the bolt between these parts (the member that the lower one is), as far as these places
    /// say. `failed`: why they could not be measured.
    fn known(
        &self,
        bolt: Shank,
        (upper, lower, to): (Level, Level, usize),
        failed: Option<&str>,
        backend: &mut impl GeometryBackend,
    ) -> Reach {
        // (One that was not looked at may be the one it is in.)
        let why = || {
            match failed {
            Some(why) => why.to_string(),
            None => format!(
                "not every hole of the two parts was looked at ({}), and it may not be long enough at \
                 another one",
                self.unseen.unwrap_or_default()
            ),
        }
        };
        let reach = self.reach(bolt);
        let holds = reach.as_ref().and_then(Reach::kind) == Some(true);
        // (What a limit of the search left out is left to the proof.)
        let complete = self.unseen.is_none() || (self.limited && holds);
        match reach {
            Some(reach) if complete || reach.kind().is_none() => reach,
            reach => {
                let anywhere = wherever_it_is(bolt, (upper, lower), backend);
                let anywhere = anywhere.into(to);
                match (reach, anywhere.kind()) {
                    (None, _) if complete => anywhere,
                    (reach, Some(false)) => reach
                        .filter(|r| r.kind() == Some(false))
                        .unwrap_or(anywhere),
                    // (Any hole is one it may be in until one for its thread is found, also one that is wider
                    // than its head.)
                    (Some(reach), Some(true)) if self.threaded() && holds => reach,
                    _ => not_known(&why()),
                }
            }
        }
    }
}

/// The [`Reach`] of a bolt that may be anywhere on the two parts: it has to get out of the upper one,
/// and to the other, as low as that may begin.
fn wherever_it_is(
    bolt: Shank,
    (upper, lower): (Level, Level),
    backend: &mut impl GeometryBackend,
) -> Reach {
    let (length, washer) = (bolt.length, bolt.washer);
    let to = |begins: f64| upper.top - upper.bottom.min(begins) + washer;
    let farthest = match bolt.holder {
        // (Its nut is no lower than all of the other one.)
        Some(Holder::Nut { .. }) => Some(upper.top - upper.bottom.min(lower.bottom) + washer),
        _ => lowest_beginning(backend, bolt, (upper, lower)).map(to),
    };
    if let Some(whole) = farthest.filter(|whole| bolt.is_a_turn(length - whole)) {
        return Reach::Engaged {
            deep: length - whole,
            turning: length - whole,
            by: None,
        };
    }
    let faces = faces_up(backend, upper.solid).unwrap_or_default();
    let Some(lowest) = faces.iter().map(|b| b.min[2]).reduce(f64::min) else {
        return Reach::Unknown("the part under its head could not be measured".into());
    };
    // (Its head sits no lower than the lowest face that carries one, and the other part begins no
    // higher than its top.)
    if lowest.min(upper.top) + washer - lower.top - length >= -LEAST_MM {
        return Reach::Short {
            length,
            needed: Some(to(lower.top)),
            to: 0,
        };
    }
    let whole = farthest.unwrap_or_else(|| to(lower.top));
    let [length, whole] = [length, whole].map(crate::mounting::fmt);
    not_known(&format!(
        "it is {length} mm long, its head may sit up to {whole} mm from where the other part begins"
    ))
}

/// So many faces of a part are held against each other at most.
const MAX_FACES: usize = 4000;

/// How low (mm) the lower part may begin where a bolt is that goes through the upper one: at the bottom
/// of the deepest recess it has there. (What is no wider than the thread is the floor of a hole.)
fn lowest_beginning(
    backend: &mut impl GeometryBackend,
    bolt: Shank,
    (upper, lower): (Level, Level),
) -> Option<f64> {
    let Some(faces) = faces_up(backend, lower.solid) else {
        return lower.bore.map(|_| lower.top);
    };
    let there = backend.measure_bbox(upper.solid).ok()?;
    if faces.len() > MAX_FACES {
        return None;
    }
    // Those that touch are one floor.
    let mut floors: Vec<BBox> = Vec::new();
    for mut face in faces {
        for k in 0..2 {
            face.min[k] = face.min[k].max(there.min[k]);
            face.max[k] = face.max[k].min(there.max[k]);
        }
        if (0..2).any(|k| face.min[k] > face.max[k]) {
            continue;
        }
        let touches = |b: &BBox| {
            (0..3).all(|k| b.min[k] - 1e-6 <= face.max[k] && face.min[k] - 1e-6 <= b.max[k])
        };
        let (mut own, others): (Vec<BBox>, Vec<BBox>) = floors.iter().partition(|b| touches(b));
        own.push(face);
        floors = others;
        floors.push(super::box_union(&own, &Vec::from_iter(0..own.len())));
    }
    let wide = |b: &BBox| (0..2).all(|k| b.max[k] - b.min[k] > bolt.thread());
    floors.retain(wide);
    floors.sort_by(|a, b| a.min[2].total_cmp(&b.min[2]));
    let lowest = floors.iter().find(|floor| !covered(backend, lower, floor));
    Some(lowest.map_or(lower.top, |b| b.min[2].min(lower.top)))
}

/// Whether there is nothing but material of the part over this floor of it (a bore across it): no bolt
/// gets there from above.
fn covered(backend: &mut impl GeometryBackend, part: Level, floor: &BBox) -> bool {
    let size: [f64; 3] = [
        floor.max[0] - floor.min[0],
        floor.max[1] - floor.min[1],
        part.top - floor.max[2],
    ];
    let mut filled = || -> GeometryResult<f64> {
        let over = backend.box3(size[0], size[1], size[2])?;
        let over = backend.translate(over, floor.min[0], floor.min[1], floor.max[2])?;
        let filled = backend.intersect(part.solid, over)?;
        backend.volume(filled)
    };
    let all = size[0] * size[1] * size[2];
    // (Of a mesh there is no volume.)
    size[2] > LEAST_MM && filled().is_ok_and(|v| (all - v).abs() < 1e-6 * all)
}

/// The boxes of the faces of a part that look up: a head may sit there, or the part begin.
fn faces_up(backend: &mut impl GeometryBackend, solid: Handle) -> Option<Vec<BBox>> {
    let shown = backend.display_meshes(&[solid], &|_| 0.1).pop()?.ok()?;
    let looks_up = |surface: &FaceSurface| match surface {
        FaceSurface::Plane { normal, .. } => shown.at.apply_dir(*normal)[2] > 1e-9,
        FaceSurface::Cylinder { axis, .. } => shown.at.apply_dir(*axis)[2].abs() < 1.0 - 1e-9,
        // (One on the bolt's line looks to the side it narrows to, as a hole to the other.)
        FaceSurface::Cone {
            axis,
            semi_angle,
            internal,
            ..
        } => {
            let up = shown.at.apply_dir(*axis)[2];
            up.abs() < 1.0 - 1e-9 || (up * semi_angle < 0.0) != *internal
        }
        _ => true,
    };
    let faces = shown.mesh.faces.iter().zip(&shown.boxes);
    let looking_up = faces.filter(|(face, _)| looks_up(&face.surface));
    Some(looking_up.map(|(_, b)| *b).collect())
}
