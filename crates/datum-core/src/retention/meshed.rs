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
use crate::ir::Design;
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
    pub rooms: Rooms,
}

/// How far the parts of a machine with gears get on the pins of its trains, by pivot, each with the member that moves.
#[derive(Default)]
pub(crate) struct Rooms(BTreeMap<usize, (usize, OnItsPin)>);

impl Rooms {
    /// How far (mm) the axes of the two gears of `way` get from where they are drawn, and from where to where the second one
    /// slides along the first one's `+Z` seen from that one. `None`: it is not shown that they stay on their pins.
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
        let axes = crate::gear_drive::ShaftAxes::of(&way.frames);
        if axes.sine() <= 1e-6 {
            return None;
        }
        let (mut aside, mut slid) = (0.0, [[0.0; 2]; 2]);
        for (j, far) in &way.pivots {
            let (moves, room) = self.0.get(j)?;
            let sign = if moves == far { 1.0 } else { -1.0 };
            // The way of the second gear's side as one along either axis, and what is left between the shafts. (Moved along
            // the first axis it is as if the first gear slid back.)
            let (along, separation) = axes.resolve(room.d);
            for (slid, up) in slid.iter_mut().zip(along.map(|d| d * sign)) {
                let ends = room.along.map(|s| s * up);
                *slid = [
                    slid[0] + ends[0].min(ends[1]),
                    slid[1] + ends[0].max(ends[1]),
                ];
            }
            aside += room.aside + separation.abs() * room.along[0].abs().max(room.along[1].abs());
        }
        Some((aside, slid))
    }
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
    let all = ways(design, graph);
    for way in &all {
        if design
            .gear_drives
            .get(way.drive)
            .is_some_and(|d| d.bevel_pair().is_some())
        {
            shared.bevel_pivots.extend(way.pivots.iter().map(|p| p.0));
        }
    }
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
        held: BTreeMap::new(),
        drawn,
        rooms,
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
            let given = turns::of(scene, claim.connector, &turns);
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
    if let Some(pair) = drive.bevel_pair() {
        return pair.off_held(
            &way.frames,
            [&flanks[0], &flanks[1]],
            way.turn,
            rooms.across(way)?,
        );
    }
    if drive.crosses(&way.frames) {
        let slides = rooms.across(way)?;
        return drive.off_held_across(&way.frames, [&flanks[0], &flanks[1]], way.turn, slides);
    }
    let (aside, slid) = rooms.between(way)?;
    drive.off_held(
        &way.frames,
        [&flanks[0], &flanks[1]],
        way.turn_slid(drive.gears[0].turn_per_mm(), slid)?,
        (aside, slid),
    )
}

#[cfg(test)]
mod tests {
    use super::*;

    // Value: protects=an unused tooth cannot release a follower; fails_when=retention asks for a full turn;
    // why_new=bevel sectors; seam=the train and the rooms left by the stops
    #[test]
    fn bevel_retention_uses_the_range() {
        let source = include_str!("../../../../examples/bevel_differential.datum");
        let d = crate::pipeline::compile(source)
            .design
            .expect("differential");
        let graph = crate::assembly::build_graph(&d);
        let way = ways(&d, &graph).remove(0);
        let mut rooms = Rooms::default();
        for &(j, m) in &way.pivots {
            rooms.0.insert(
                j,
                (
                    m,
                    OnItsPin {
                        d: [0.0, 0.0, 1.0],
                        along: [0.0; 2],
                        aside: 0.0,
                    },
                ),
            );
        }
        let mut flanks = d.gear_drives[way.drive].gears.each_ref().map(Flanks::drawn);
        // East is at +X. The half shaft only moves by 20° either way against it.
        flanks[0].kinds.push(Vec::new());
        flanks[0].of[9] = [1, 1];
        assert!(off_in(&d, &way, &rooms, &flanks).is_some());
        flanks[0].of[0] = [1, 1];
        assert_eq!(off_in(&d, &way, &rooms, &flanks), None);
    }
}
