//! The angles that gears give the pivots of their trains, as far as the finished teeth hold the gears.
//!
//! A gear turns with its mate only where their teeth reach over each other along the axis, and it may be off by the play
//! between them. Both hang on how far every part between the two gets on its pin, and that on the angles that it can
//! turn to there. So the angles are taken as the teeth leave them, with some play, the rooms on the pins are asked for
//! at these angles, and then the teeth are, wherever those rooms let the gears be. What comes out no larger holds: the
//! first gear that left its room or its mate would have done so with all others still in theirs. Teeth that do not hold
//! give no angle, and more play is asked again. The same holds for a pinion and its rack.

use super::plan_view::Arc;
use super::slide_off::{guided_beside, on_its_pin, AxialShared, OnItsPin, Scene};
use super::turns;
use crate::assembly::{AssemblyGraph, ClaimKind, RetentionClaim};
use crate::collide::{cross, dot};
use crate::gear_drive::flanks::Flanks;
use crate::gear_drive::meshing::flanks_of;
use crate::gear_drive::racks::{as_drawn, finished, Finished};
use crate::geom::GeometryBackend;
use crate::ir::Design;
use crate::mechanism::gears::{turns_drawn, turns_held, ways, ways_held, Way};
use crate::path_rail::seat::{tied, RackTies};
use crate::path_rail::teeth::{way_of, Ask, Held, AS_DRAWN};
use std::collections::BTreeMap;

/// How often it is asked with more play, and how much more than was found.
const ROUNDS: usize = 4;
const MORE: f64 = 1.05;

/// The least and the greatest coordinate (rad) that the trains of a machine give its pivots.
#[derive(Default)]
pub(super) struct Trains {
    /// Of those that are shown to be held at these angles, and on their pins there.
    pub held: BTreeMap<usize, [f64; 2]>,
    /// As the gears are drawn.
    drawn: BTreeMap<usize, [f64; 2]>,
    /// How far (rad) a pinion may stand off its rack that is shown to be held by it, by rack drive. Those that
    /// are held at any angle, or are out of the rack somewhere on their pin, are in neither.
    pub racks: BTreeMap<usize, f64>,
    /// The angles that its rack would give a pinion that is not shown to be held by it.
    racks_unshown: BTreeMap<usize, Vec<Arc>>,
    pub rooms: Rooms,
}

/// How far the parts of a machine with gears get on the pins of its trains, by pivot, each with the member that moves.
#[derive(Default)]
pub(crate) struct Rooms(BTreeMap<usize, (usize, OnItsPin)>);

impl Rooms {
    /// Play on the pins (mm) across the axes and along the first gear's `+Z`, beyond the guide stroke.
    /// `None`: it is not shown that they stay on their pins.
    pub(crate) fn between(&self, way: &Way) -> Option<(f64, [f64; 2])> {
        let axis = way.frames[0].z_axis();
        let (mut aside, mut slid) = (0.0, [0.0; 2]);
        for (j, far) in &way.pivots {
            let (moves, room) = self.0.get(j)?;
            // The way of the side of the second gear along the first one's axis.
            let up = dot(room.d, axis) * if moves == far { 1.0 } else { -1.0 };
            let ends = room.along.map(|s| s * up);
            slid = [
                slid[0] + ends[0].min(ends[1]),
                slid[1] + ends[0].max(ends[1]),
            ];
            aside += room.aside;
        }
        Some((aside, slid))
    }

    /// The same of two gears on crossed shafts: from where to where each slides along its own `+Z`, and how far besides the
    /// shafts get from where they are drawn, any way.
    pub(crate) fn across(&self, way: &Way) -> Option<(f64, [[f64; 2]; 2])> {
        let axes = [0, 1].map(|k| way.frames[k].z_axis());
        let square = cross(axes[0], axes[1]);
        let sine = dot(square, square);
        let (mut aside, mut slid) = (0.0, [[0.0; 2]; 2]);
        for (j, far) in &way.pivots {
            let (moves, room) = self.0.get(j)?;
            let sign = if moves == far { 1.0 } else { -1.0 };
            // The way of the second gear's side as one along either axis, and what is left between the shafts. (Moved along
            // the first axis it is as if the first gear slid back.)
            let along = [
                -sign * dot(cross(room.d, axes[1]), square) / sine,
                sign * dot(cross(axes[0], room.d), square) / sine,
            ];
            for (slid, up) in slid.iter_mut().zip(along) {
                let ends = room.along.map(|s| s * up);
                *slid = [
                    slid[0] + ends[0].min(ends[1]),
                    slid[1] + ends[0].max(ends[1]),
                ];
            }
            let apart = dot(room.d, square).abs() / sine.sqrt();
            aside += room.aside + apart * room.along[0].abs().max(room.along[1].abs());
        }
        (sine > 1e-12).then_some((aside, slid))
    }
}

impl Trains {
    /// The angles that the gears as drawn give connector `ci`, where they are not shown to hold it.
    pub(super) fn unshown(&self, scene: &Scene, ci: usize) -> Option<Vec<Arc>> {
        let joint = scene.design.connectors.get(ci)?.kind.mech_joint()?;
        let given = self.drawn.contains_key(&joint) && !self.held.contains_key(&joint);
        let geared = given.then(|| turns::of(scene, ci, &self.drawn, &BTreeMap::new()));
        geared.or_else(|| self.racks_unshown.get(&ci).cloned())
    }
}

/// One of the `claims` on each pin, in a machine with gears or racks.
pub(super) fn claims<'c>(
    graph: &AssemblyGraph,
    claims: impl Iterator<Item = (usize, &'c RetentionClaim)>,
) -> Vec<(usize, RetentionClaim)> {
    if graph.gears.is_empty() && tied(graph).next().is_none() {
        return Vec::new();
    }
    let mut each: BTreeMap<usize, (usize, RetentionClaim)> = BTreeMap::new();
    for (member, claim) in claims.filter(|c| c.1.kind == ClaimKind::Axial) {
        each.entry(claim.connector).or_insert((member, *claim));
    }
    each.into_values().collect()
}

/// What the gears give the pivots of the machine. (Those that are held at any angle are asked for no other one.)
pub(super) fn trains(
    scene: &Scene,
    backend: &mut impl GeometryBackend,
    shared: &mut AxialShared,
    claims: &[(usize, RetentionClaim)],
) -> Trains {
    let (design, graph) = (scene.design, scene.graph);
    if graph.gears.is_empty() {
        return on_racks(scene, backend, shared, claims);
    }
    let all = ways(design, graph);
    let joint = |c: &RetentionClaim| design.connectors.get(c.connector)?.kind.mech_joint();
    let pivots = |j: usize| all.iter().any(|way| way.pivots.iter().any(|p| p.0 == j));
    let pins: Vec<(usize, &(usize, RetentionClaim))> = (claims.iter())
        .filter_map(|c| Some((joint(&c.1)?, c)))
        .filter(|c| pivots(c.0))
        .collect();
    // On its pin at every angle: then the teeth need not say anything of it.
    let mut rooms = Rooms::default();
    for (j, (member, claim)) in &pins {
        let any = turns::declared(scene, claim.connector);
        let room = on_its_pin(scene, backend, shared, (*member, claim), any);
        rooms.0.extend(room.map(|r| (*j, (*member, r))));
    }
    let drawn = turns_drawn(design, graph);
    let open: Vec<_> = pins
        .iter()
        .filter(|p| !rooms.0.contains_key(&p.0))
        .collect();
    let unknown = |drawn, rooms| Trains {
        drawn,
        rooms,
        ..Trains::default()
    };
    if open.is_empty() {
        return unknown(drawn, rooms);
    }
    let mut flanks: BTreeMap<usize, Option<[Flanks; 2]>> = BTreeMap::new();
    let mut off: BTreeMap<usize, f64> = BTreeMap::new();
    for way in &all {
        let gears = design.gear_drives.get(way.drive);
        off.extend(gears.map(|d| (way.drive, d.off_drawn(&way.frames))));
    }
    for _ in 0..ROUNDS {
        let turns = turns_held(design, graph, &off);
        for (j, (member, claim)) in &open {
            let given = turns::of(scene, claim.connector, &turns, &BTreeMap::new());
            let room = on_its_pin(scene, backend, shared, (*member, claim), given);
            rooms.0.remove(j);
            rooms.0.extend(room.map(|r| (*j, (*member, r))));
        }
        let mut next: BTreeMap<usize, f64> = BTreeMap::new();
        for way in ways_held(design, graph, &off) {
            let read = flanks.entry(way.drive).or_insert_with(|| {
                flanks_of(
                    design,
                    &way,
                    (scene.handles, &scene.solved.placements),
                    backend,
                )
            });
            let found = (read.as_ref()).and_then(|read| off_in(design, &way, &rooms, read));
            next.extend(found.map(|found| (way.drive, found)));
        }
        let holds = |(drive, now): (&usize, &f64)| next.get(drive).is_some_and(|new| new <= now);
        if off.iter().all(holds) {
            return Trains {
                held: turns,
                drawn,
                rooms,
                ..Trains::default()
            };
        }
        // (Never less than before: then it comes to an end.)
        off = (off.iter())
            .filter_map(|(drive, now)| Some((*drive, (next.get(drive)? * MORE).max(*now))))
            .collect();
    }
    for (j, (member, claim)) in open {
        rooms.0.remove(j);
        let any = turns::declared(scene, claim.connector);
        on_its_pin(scene, backend, shared, (*member, claim), any);
    }
    unknown(drawn, rooms)
}

/// How far the gears of `way` may be off its equation wherever `rooms` let the parts between them be
/// ([`crate::gear_drive::GearDrive::off_held`]).
fn off_in(design: &Design, way: &Way, rooms: &Rooms, flanks: &[Flanks; 2]) -> Option<f64> {
    let drive = design.gear_drives.get(way.drive)?;
    if drive.crosses(&way.frames) {
        let slides = rooms.across(way)?;
        return drive.off_held_across(&way.frames, [&flanks[0], &flanks[1]], way.turn, slides);
    }
    let (aside, play) = rooms.between(way)?;
    let slid = way.with_float(play);
    drive.off_held(
        &way.frames,
        [&flanks[0], &flanks[1]],
        way.turn_slid(drive.gears[0].turn_per_mm(), slid)?,
        (aside, slid),
        play,
    )
}

/// The same of the racks of a machine without gears: each one gives its pinion the angles of the carriage's way only as far as
/// the teeth hold each other wherever the pinion gets on its pin.
fn on_racks(
    scene: &Scene,
    backend: &mut impl GeometryBackend,
    shared: &mut AxialShared,
    claims: &[(usize, RetentionClaim)],
) -> Trains {
    let mut out = Trains::default();
    let (design, graph) = (scene.design, scene.graph);
    let drawn = as_drawn(design, graph);
    let mut meshes = BTreeMap::new();
    for seat in &graph.racks {
        let Some(ties) = seat.tied() else {
            continue;
        };
        let ci = ties.connector;
        let any = turns::declared(scene, ci);
        let guided = guided_beside(scene, backend, shared, ci);
        let ruled = Scene {
            guided: &guided,
            names: Vec::new(),
            ..*scene
        };
        let with = |off: f64| {
            let racks = BTreeMap::from([(seat.drive, off)]);
            turns::of(&ruled, ci, &BTreeMap::new(), &racks)
        };
        if with(0.0) == any {
            continue;
        }
        let claim = claims.iter().find(|c| c.1.connector == ci);
        let of = (design, graph, &drawn);
        let placed = (scene.handles, &scene.solved.placements[..]);
        let teeth = finished(of, seat, placed, &mut meshes, backend).ok();
        let (Some((member, claim)), Some(teeth), Some(pinion)) = (claim, teeth, &seat.on[1]) else {
            out.racks_unshown.insert(ci, with(0.0));
            continue;
        };
        let mut off = teeth.off((0.0, 0.0));
        let mut holds = InRack::Unshown;
        for _ in 0..ROUNDS {
            let room = on_its_pin(scene, backend, shared, (*member, claim), with(off));
            let own = scene.solved.placements.get(pinion.0).copied().flatten();
            let (Some(room), Some(own), Ok(on)) = (room, own, &pinion.1) else {
                break;
            };
            // The way of the pinion along its own axis.
            let moves = scene.cluster[*member] == scene.cluster[pinion.0];
            let up = dot(room.d, own.compose(on).z_axis()) * if moves { 1.0 } else { -1.0 };
            let ends = room.along.map(|s| s * up);
            let slid = [ends[0].min(ends[1]), ends[0].max(ends[1])];
            holds = in_rack(design, ties, &teeth, (room.aside, slid));
            let InRack::Off(by) = holds else {
                break;
            };
            let now = teeth.off((room.aside, by));
            if now <= off {
                out.racks.insert(seat.drive, off);
                break;
            }
            // (Never less than before: then it comes to an end.)
            (off, holds) = (now * MORE, InRack::Unshown);
        }
        if out.racks.contains_key(&seat.drive) {
            continue;
        }
        // On its pin at every angle: then the teeth need not say anything of it.
        let anywhere = on_its_pin(scene, backend, shared, (*member, claim), any);
        if anywhere.is_none() && holds == InRack::Unshown {
            out.racks_unshown.insert(ci, with(off));
        }
    }
    out
}

/// How far (modules) a pinion may lag in its rack and still be held by it: far less than a tooth is thick (1.57).
const LAG_IN_RACK: f64 = 0.3;

/// The way `slid` (mm) of a part along its axis in pieces of at most a quarter of its `width`: what touches in all of a piece is
/// what touches at both of its ends.
fn pieces([from, to]: [f64; 2], width: f64) -> impl Iterator<Item = [f64; 2]> {
    const MOST: f64 = 64.0;
    let count = ((to - from) / (0.25 * width)).ceil().clamp(1.0, MOST);
    let at = move |k: usize| from + (to - from) * (k as f64 / count);
    (0..count as usize).map(move |k| [at(k), at(k + 1)])
}

/// What a rack does to the turn of its pinion.
#[derive(Clone, Copy, Debug, PartialEq)]
enum InRack {
    /// It holds it, up to so many mm (along the pitch line) more than the play.
    Off(f64),
    Unshown,
    /// Nothing: the pinion gets out of it.
    Out,
}

/// With the axis of the pinion up to `aside` mm from where it is drawn, and the pinion from `slid[0]` to `slid[1]` mm along
/// its own `+Z`.
fn in_rack(
    design: &Design,
    ties: &RackTies,
    teeth: &Finished,
    (aside, slid): (f64, [f64; 2]),
) -> InRack {
    let Some(range) = design.mech_joints.get(ties.rail).and_then(|m| m.range) else {
        return InRack::Unshown;
    };
    let (mesh, drive) = (&teeth.mesh, teeth.mesh.drive);
    let way = way_of(ties, range);
    let ask = Ask {
        aside: aside.max(AS_DRAWN.aside),
        part: 0.5,
        beyond: 0.5 * drive.pitch(),
        lag: LAG_IN_RACK,
    };
    let ends = [(way[0], -aside), (way[1], aside)].map(|(s, by)| mesh.rolled_on(s, by));
    let [Some(from), Some(to)] = ends else {
        return InRack::Unshown;
    };
    // Where no flanks touch, a tooth still stands in the way of the next one as soon as it lags by the length of that stretch,
    // as long as it is thicker than that.
    let thick = 0.45 * drive.pitch() - drive.rack_backlash.max(mesh.gear.backlash);
    let mut off: Option<f64> = Some(0.0);
    for slid in pieces(slid, drive.gear_width) {
        let by = match mesh.held([from, to], (&teeth.pinion, slid), &teeth.rack, ask) {
            Held::Whole { lag, uneven, .. } => lag + uneven,
            Held::Loose(loose) if loose.longest <= thick => loose.longest + loose.uneven,
            Held::Unknown(_) => return InRack::Unshown,
            Held::Loose(_) => {
                off = None;
                break;
            }
        };
        off = off.map(|off| off.max(by));
    }
    if let Some(off) = off {
        return InRack::Off(off);
    }
    let gone = |at: f64| {
        let there = mesh.held(way, (&teeth.pinion, [at; 2]), &teeth.rack, AS_DRAWN);
        matches!(there, Held::Loose(loose) if loose.ratio == 0.0)
    };
    // (A little less than the farthest: that is where it touches its stop.)
    match slid
        .map(|s| s - s.signum() * s.abs().min(0.01))
        .into_iter()
        .any(gone)
    {
        true => InRack::Out,
        false => InRack::Unshown,
    }
}

#[test]
fn a_commanded_stroke_is_not_end_float() {
    use crate::mechanism::gears::tests::wheels;
    let src = wheels(
        &[("a", 16, 0.0, 0.0, ""), ("b", 24, 7.5, 20.1, "")],
        "gear_drive(a, b);",
    );
    let design = crate::pipeline::compile(&src).design.expect("gear pair");
    let graph = crate::assembly::build_graph(&design);
    let mut way = ways(&design, &graph).remove(0);
    way.height = [0.0, 3.0];
    let room = |along| {
        let mut rooms = Rooms::default();
        for &(j, member) in &way.pivots {
            rooms.0.insert(
                j,
                (
                    member,
                    OnItsPin {
                        d: [0.0, 0.0, 1.0],
                        along,
                        aside: 0.0,
                    },
                ),
            );
        }
        rooms.between(&way).expect("both pins").1
    };
    // Two pins without play add zero, two with 0.1 mm each side add ±0.2.
    assert_eq!(room([0.0; 2]), [0.0; 2]);
    assert_eq!(room([-0.1, 0.1]), [-0.2, 0.2]);
    assert_eq!(way.with_float(room([-0.1, 0.1])), [-0.2, 3.2]);
}
