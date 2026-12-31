//! The angles that gears give the pivots of their trains, as far as the finished teeth hold the gears.
//!
//! A gear turns with its mate only where their teeth reach over each other along the axis, and it may be off by the play
//! between them. Both hang on how far every part between the two gets on its pin, and that on the angles that it can
//! turn to there. So the angles are taken as the teeth leave them, with some play, the rooms on the pins are asked for
//! at these angles, and then the teeth are, wherever those rooms let the gears be. What comes out no larger holds: the
//! first gear that left its room or its mate would have done so with all others still in theirs. Teeth that do not hold
//! give no angle, and more play is asked again.

use super::plan_view::Arc;
use super::slide_off::{on_its_pin, AxialShared, OnItsPin, Scene};
use super::turns;
use crate::assembly::{AssemblyGraph, ClaimKind, RetentionClaim};
use crate::collide::dot;
use crate::gear_drive::flanks::Flanks;
use crate::gear_drive::meshing::flanks_of;
use crate::geom::GeometryBackend;
use crate::mechanism::gears::{turns_drawn, turns_held, ways, ways_held, Way};
use std::collections::BTreeMap;

/// How often it is asked with more play, and how much more than was found.
const ROUNDS: usize = 4;
const MORE: f64 = 1.05;

/// The least and the greatest coordinate (rad) that the trains of a machine give its pivots.
pub(super) struct Trains {
    /// Of those that are shown to be held at these angles, and on their pins there.
    pub held: BTreeMap<usize, [f64; 2]>,
    /// As the gears are drawn.
    drawn: BTreeMap<usize, [f64; 2]>,
}

impl Trains {
    /// The angles that the gears as drawn give connector `ci`, where they are not shown to hold it.
    pub(super) fn unshown(&self, scene: &Scene, ci: usize) -> Option<Vec<Arc>> {
        let joint = scene.design.connectors.get(ci)?.kind.mech_joint()?;
        let given = self.drawn.contains_key(&joint) && !self.held.contains_key(&joint);
        given.then(|| turns::of(scene, ci, &self.drawn))
    }
}

/// One of the `claims` on each pin, in a machine with gears.
pub(super) fn claims<'c>(
    graph: &AssemblyGraph,
    claims: impl Iterator<Item = (usize, &'c RetentionClaim)>,
) -> Vec<(usize, RetentionClaim)> {
    if graph.gears.is_empty() {
        return Vec::new();
    }
    let mut each: BTreeMap<usize, (usize, RetentionClaim)> = BTreeMap::new();
    for (member, claim) in claims.filter(|c| c.1.kind == ClaimKind::Axial) {
        each.entry(claim.connector)
            .or_insert((member, claim.clone()));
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
    let all = ways(design, graph);
    let joint = |c: &RetentionClaim| design.connectors.get(c.connector)?.kind.mech_joint();
    let pivots = |j: usize| all.iter().any(|way| way.pivots.iter().any(|p| p.0 == j));
    let pins: Vec<(usize, &(usize, RetentionClaim))> = (claims.iter())
        .filter_map(|c| Some((joint(&c.1)?, c)))
        .filter(|c| pivots(c.0))
        .collect();
    // On its pin at every angle: then the teeth need not say anything of it.
    let mut rooms: BTreeMap<usize, OnItsPin> = BTreeMap::new();
    for (j, (member, claim)) in &pins {
        let any = turns::declared(scene, claim.connector);
        rooms.extend(on_its_pin(scene, backend, shared, (*member, claim), any).map(|r| (*j, r)));
    }
    let drawn = turns_drawn(design, graph);
    let open: Vec<_> = pins.iter().filter(|p| !rooms.contains_key(&p.0)).collect();
    let unknown = |drawn| Trains {
        held: BTreeMap::new(),
        drawn,
    };
    if open.is_empty() {
        return unknown(drawn);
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
            let given = turns::of(scene, claim.connector, &turns);
            let room = on_its_pin(scene, backend, shared, (*member, claim), given);
            rooms.remove(j);
            rooms.extend(room.map(|r| (*j, r)));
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
            let found = (read.as_ref()).and_then(|read| off_in(scene, &way, claims, &rooms, read));
            next.extend(found.map(|found| (way.drive, found)));
        }
        let holds = |(drive, now): (&usize, &f64)| next.get(drive).is_some_and(|new| new <= now);
        if off.iter().all(holds) {
            return Trains { held: turns, drawn };
        }
        // (Never less than before: then it comes to an end.)
        off = (off.iter())
            .filter_map(|(drive, now)| Some((*drive, (next.get(drive)? * MORE).max(*now))))
            .collect();
    }
    for (_, (member, claim)) in open {
        let any = turns::declared(scene, claim.connector);
        on_its_pin(scene, backend, shared, (*member, claim), any);
    }
    unknown(drawn)
}

/// How far the gears of `way` may be off its equation wherever `rooms` let the parts between them be
/// ([`crate::gear_drive::GearDrive::off_held`]).
fn off_in(
    scene: &Scene,
    way: &Way,
    claims: &[(usize, RetentionClaim)],
    rooms: &BTreeMap<usize, OnItsPin>,
    flanks: &[Flanks; 2],
) -> Option<f64> {
    let axis = way.frames[0].z_axis();
    let (mut aside, mut slid) = (0.0, [0.0; 2]);
    for (j, far) in &way.pivots {
        let room = rooms.get(j)?;
        let of = |c: &&(usize, RetentionClaim)| {
            let kind = scene.design.connectors.get(c.1.connector).map(|c| c.kind);
            kind.and_then(|k| k.mech_joint()) == Some(*j)
        };
        let moves = claims.iter().find(of)?.0;
        // The way of the side of the second gear along the first one's axis.
        let up = dot(room.d, axis) * if moves == *far { 1.0 } else { -1.0 };
        let ends = room.along.map(|s| s * up);
        slid = [
            slid[0] + ends[0].min(ends[1]),
            slid[1] + ends[0].max(ends[1]),
        ];
        aside += room.aside;
    }
    let drive = scene.design.gear_drives.get(way.drive)?;
    drive.off_held(
        &way.frames,
        [&flanks[0], &flanks[1]],
        way.turn?,
        (aside, slid),
    )
}
