//! A helical gear out of its mates: it slides along its axis and turns as its teeth lead it, until they are apart, and goes on
//! from there without that.
//!
//! What moves is a part, or the parts fastened together, with what goes along. The way is taken from the gears of a `gear_drive`
//! and is only a proposal: every pair of bodies is judged on all of it ([`rigid_path::Search::in_the_way`]). So a gear between
//! two mates that ask for different turns (one half of a herringbone gear and the other) has none.

use super::advanced::{remaining, solids, Removal, RigidAssembly};
use super::rigid_path::{self, Screw};
use super::thread::Thread;
use super::{GeometryBackend, Judge, LocatedGeom, Maneuver};
use crate::assembly::{AssemblyGraph, SolveResult};
use crate::collide::{cross, dot, sub};
use crate::gear_drive::ON_GEAR_MM;
use crate::geom::GeometryResult;
use crate::ir::Design;
use crate::mechanism::gears::{ways, Way};

/// The pairs of helical gears of a machine.
pub(super) fn helical(design: &Design, graph: &AssemblyGraph) -> Vec<Way> {
    let leaning = |w: &Way| {
        let drive = design.gear_drives.get(w.drive);
        drive.is_some_and(|d| d.gears.iter().any(|g| g.helix_angle != 0.0))
    };
    ways(design, graph).into_iter().filter(leaning).collect()
}

/// The ways out along the teeth that the parts `unit` have in the state `present`: the shortest first.
pub(super) fn screws(
    design: &Design,
    solved: &SolveResult,
    helical: &[Way],
    (unit, present): (&[usize], &[bool]),
) -> Vec<Screw> {
    let mut out: Vec<Screw> = Vec::new();
    for way in helical {
        let own = match way.members.map(|m| unit.contains(&m)) {
            [true, false] => 0,
            [false, true] => 1,
            _ => continue,
        };
        let mate = 1 - own;
        if !present[way.members[mate]] {
            continue;
        }
        let Some(drive) = design.gear_drives.get(way.drive) else {
            continue;
        };
        let frame = |side: usize| {
            let at = solved
                .placements
                .get(way.members[side])
                .copied()
                .flatten()?;
            Some(at.compose(&way.on[side]))
        };
        let (Some(gear), Some(other)) = (frame(own), frame(mate)) else {
            continue;
        };
        for sense in [1.0, -1.0] {
            let along = gear.z_axis().map(|x| x * sense);
            let frames = match own {
                0 => [gear, other],
                _ => [other, gear],
            };
            let across = (drive.crosses(&frames)).then(|| drive.mate_within(&frames, own));
            // How far the faces of a gear reach along the way.
            let faces = |side: usize, at: &crate::assembly::Transform| {
                let ends =
                    [0.0, drive.gears[side].width].map(|z| dot(at.apply([0.0, 0.0, z]), along));
                [ends[0].min(ends[1]), ends[0].max(ends[1])]
            };
            let length = match across.flatten() {
                Some([_, high]) if sense > 0.0 => high,
                Some([low, _]) => drive.gears[own].width - low,
                None => faces(mate, &other)[1] - faces(own, &gear)[0],
            };
            if length <= 0.0 {
                continue;
            }
            let turn = drive.gears[own].turn_per_mm() * length;
            let screw = Screw {
                point: gear.trans,
                along,
                length,
                turn,
                thread: (drive.gears[own].worm).map(|worm| Thread { worm, at: gear }),
            };
            // (A gear with two mates that lead it alike has one way, past both.)
            let same = |s: &&mut Screw| {
                let aside = cross(sub(gear.trans, s.point), along);
                dot(s.along, along) > 1.0 - 1e-12
                    && dot(aside, aside).sqrt() <= ON_GEAR_MM
                    && (s.turn / s.length - turn / length).abs() <= 1e-9
            };
            match out.iter_mut().find(same) {
                Some(s) if s.length >= length => {}
                Some(s) => *s = screw,
                None => out.push(screw),
            }
        }
    }
    out.sort_by(|a, b| a.length.total_cmp(&b.length));
    out
}

/// A part or a group with a helical gear out of the state `present`, `maneuvers` after the solved pose.
/// `Err`: the backend failed.
pub(super) fn out(
    geom: &LocatedGeom<'_>,
    solved: &SolveResult,
    judge: &mut Judge,
    backend: &mut impl GeometryBackend,
    helical: &[Way],
    (present, maneuvers): (&[bool], &[Maneuver]),
) -> GeometryResult<Option<Removal>> {
    let there = |m: &usize| present[*m];
    let geared: Vec<usize> = (helical.iter().filter(|w| w.members.iter().all(there)))
        .flat_map(|w| w.members)
        .collect();
    if geared.is_empty() {
        return Ok(None);
    }
    let is_moved = |m: usize| maneuvers.iter().any(|mv| mv.members.contains(&m));
    let moved: Vec<bool> = (0..geom.graph.parts.len()).map(is_moved).collect();
    let search = RigidAssembly {
        geom,
        solved,
        base: 0,
        present,
        moved: &moved,
        only: Some(&geared),
    };
    let mark = backend.arena_mark();
    let mut found = None;
    'groups: for (group, first, present) in search.groups(judge, backend) {
        let unit = geom.with_hardware(&group, &present);
        for screw in screws(geom.design, solved, helical, (&unit, &present)) {
            let Some(moving) = solids(geom, unit.iter().copied()) else {
                continue;
            };
            let axes: Vec<[f64; 3]> = std::iter::once(screw.along)
                .chain(super::group_axes(geom, &group))
                .collect();
            let budget = rigid_path::Budget::full();
            let unmeasured = Default::default();
            let Some(fixed) = solids(geom, remaining(&present, &unit)) else {
                continue;
            };
            let way = rigid_path::Search {
                moving: &moving,
                fixed: &fixed,
                shares: &|m, o| geom.shares_of(m, o),
                envelopes: &[],
                joints: &[],
                pivot: screw.point,
                preferred: &axes,
                budget: &budget,
                turned: None,
                unmeasured: &unmeasured,
            };
            let in_the_way = way.in_the_way(backend, &screw);
            if super::insertion_debug() {
                let who = in_the_way.and_then(|h| geom.whose(h));
                eprintln!(
                    "[insertion-debug] {} along the teeth, {:.2} mm toward {:?}: in the way {:?}",
                    super::member_list(&group),
                    screw.length,
                    screw.along,
                    who
                );
            }
            let path = in_the_way.is_none().then(|| way.on_from(backend, &screw));
            let Some(path) = path.flatten() else {
                continue;
            };
            found = search.put_together(backend, (&group, &unit), &first, path);
            if found.is_some() {
                break 'groups;
            }
        }
    }
    backend.arena_truncate(mark)?;
    Ok(found)
}
