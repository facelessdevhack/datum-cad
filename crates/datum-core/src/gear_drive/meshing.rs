//! Whether the gears of a `gear_drive`, or the rack and the pinion of a `rack_drive`, have their teeth on the finished
//! parts, wherever they are needed.

use super::flanks::Flanks;
use super::parallel::{Gap, Hold};
use super::{section, Gear, GearDrive};
use crate::assembly::{AssemblyGraph, Transform};
use crate::diag::Diagnostic;
use crate::discharge::Status;
use crate::geom::{GeometryBackend, Handle, TriMesh};
use crate::ir::Design;
use crate::mechanism::gears::{ways, Way};
use crate::path_rail::seat::RackTies;
use crate::path_rail::teeth::{also_racks, members, way_of, Held, Laid, Mesh, Short};
use crate::path_rail::{DriveGeometry, RackDrive};
use std::collections::BTreeMap;

/// How far (mm) the triangles of a finished part may lie from it. Its teeth have plane faces, which they meet.
const DEFLECTION_MM: f64 = 5e-3;

/// The call that puts teeth into each other.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Meshed {
    /// Index into [`Design::gear_drives`].
    Gears(usize),
    /// Index into [`Design::rack_drives`].
    Rack(usize),
}

/// What the finished parts say of one `gear_drive` or `rack_drive`.
#[derive(Clone, Debug, PartialEq)]
pub struct Teeth {
    pub drive: Meshed,
    /// The parts that have the two gears, or the rack and the pinion.
    pub members: [usize; 2],
    pub status: Status,
    /// How many pairs of teeth touch on average, where they hold each other all the way.
    pub contact_ratio: Option<f64>,
    pub detail: String,
}

impl Teeth {
    /// `E0526` where the teeth are missing.
    pub fn error(&self, design: &Design) -> Option<Diagnostic> {
        let (call, span) = match self.drive {
            Meshed::Gears(k) => ("gear_drive", design.gear_drives.get(k)?.span),
            Meshed::Rack(k) => ("rack_drive", design.rack_drives.get(k)?.span),
        };
        let error = Diagnostic::error(format!("`{call}`: {}", self.detail), span);
        (self.status == Status::Fail).then(|| error.with_code("E0526"))
    }
}

/// The [`Teeth`] of every `gear_drive` and `rack_drive` of `graph` that fits. `handles`: its members where `placements` has them.
pub(crate) fn check(
    design: &Design,
    graph: &AssemblyGraph,
    (handles, placements): (&[Option<Handle>], &[Option<Transform>]),
    backend: &mut impl GeometryBackend,
) -> Vec<Teeth> {
    let mut meshes: BTreeMap<usize, Result<TriMesh, String>> = BTreeMap::new();
    let mut out = Vec::new();
    for way in ways(design, graph) {
        let Some(drive) = design.gear_drives.get(way.drive) else {
            continue;
        };
        for m in way.members {
            meshes
                .entry(m)
                .or_insert_with(|| surface(handles.get(m).copied().flatten(), backend));
        }
        out.push(teeth_of(drive, &way, &meshes, placements));
    }
    if graph.racks.is_empty() {
        return out;
    }
    let drawn = crate::mechanism::drawn(design);
    let drawn = crate::assembly::walk_with(design, graph, &drawn).0;
    for seat in &graph.racks {
        let (Some(drive), Some(ties), Some(on)) = (
            design.rack_drives.get(seat.drive),
            seat.tied(),
            members(seat),
        ) else {
            continue;
        };
        let others = also_racks(design, graph, drive, on[0].0);
        for m in on.iter().map(|o| o.0).chain(others.iter().copied()) {
            meshes
                .entry(m)
                .or_insert_with(|| surface(handles.get(m).copied().flatten(), backend));
        }
        let placed = |k: usize| Some(drawn.placement(on[k].0)?.compose(&on[k].1));
        let pose = crate::mechanism::drive_pose(design, graph, &drawn, seat, ties).ok();
        let sits = pose.and_then(|pose| crate::path_rail::drive_geometry(drive, &pose));
        let (status, contact_ratio, detail) = match (sits, placed(0), placed(1)) {
            (Some(sits), Some(rack), Some(gear)) => {
                let seen =
                    on.map(|(m, on)| (meshes.get(&m), placements.get(m).copied().flatten(), on));
                let others = others.iter().filter_map(|m| meshes.get(m)).collect();
                rack_teeth(design, (drive, ties, sits), [rack, gear], (seen, others))
            }
            _ => (
                Status::Indeterminate,
                None,
                "the rack or the pinion has no place in the assembly".into(),
            ),
        };
        out.push(Teeth {
            drive: Meshed::Rack(seat.drive),
            members: on.map(|(m, _)| m),
            status,
            contact_ratio,
            detail,
        });
    }
    out
}

/// The surface of a finished part, where it stands, and the frame of its teeth on it.
type Seen<'m> = (
    Option<&'m Result<TriMesh, String>>,
    Option<Transform>,
    Transform,
);

/// What the finished rack and pinion say of their teeth. `drawn`: where the rack's path and the gear stand as drawn;
/// `others`: further parts of the rack.
fn rack_teeth(
    design: &Design,
    (drive, ties, sits): (&RackDrive, &RackTies, DriveGeometry),
    drawn: [Transform; 2],
    (seen, others): ([Seen; 2], Vec<&Result<TriMesh, String>>),
) -> (Status, Option<f64>, String) {
    let unknown = |why: String| (Status::Indeterminate, None, why);
    let mut read = Vec::new();
    for (k, (mesh, at, on)) in seen.into_iter().enumerate() {
        match (mesh, at) {
            (Some(Ok(mesh)), Some(at)) => read.push((mesh, at.compose(&on))),
            (Some(Err(why)), _) => {
                return unknown(format!(
                    "the finished part of the {} could not be read ({why}), so nobody knows whether its teeth are there",
                    ["rack", "pinion"][k]
                ))
            }
            _ => return unknown("the rack or the pinion has no place in the assembly".into()),
        }
    }
    let rail = design.mech_joints.get(ties.rail);
    let form = rail.map_or("rail", |m| m.kind.form());
    let Some(range) = rail.and_then(|m| m.range) else {
        return unknown(format!(
            "nobody knows how far the pinion goes along the rack: give the `{form}` the range that it has"
        ));
    };
    let (Some(laid), Some(home)) = (Laid::of(drive), drive.frames.frame(ties.home)) else {
        return unknown("the teeth of the rack cannot be laid out again".into());
    };
    let gear = Gear {
        shape: drive.gear,
        operand: drive.gear,
        form: drive.pinion(),
    };
    let mut racks = vec![read[0].0];
    racks.extend(others.iter().filter_map(|m| m.as_ref().ok()));
    let rack = laid.finished(&racks, &read[0].1);
    let pinion = Flanks::of(&gear, read[1].0, &read[1].1);
    let mesh = Mesh {
        drive,
        laid: &laid,
        gear,
        local: drawn[0].compose(&home).inverse().compose(&drawn[1]),
        home: ties.home,
        sits,
    };
    // (In the coordinate of the rail, as its range is written.)
    let shown = |s: f64| {
        let at = crate::mechanism::shown_value(design, ties.rail, ties.way * (s - ties.home));
        (at * 1e3).round() / 1e3 + 0.0
    };
    let of = if ties.on_path { "s = " } else { "" };
    match mesh.held(way_of(ties, range), &pinion, &rack) {
        Held::Whole { ratio } => {
            let play = sits.backlash.max(0.0);
            let turn = (play / drive.pitch_radius()).to_degrees();
            let ends = [range.0, range.1]
                .map(|u| crate::mechanism::shown_value(design, ties.rail, u) + 0.0);
            let said = format!(
                "the finished teeth hold each other over the whole way ({of}{:.2}mm to {:.2}mm of the `{form}`): contact \
                 ratio {ratio:.2}, {} teeth on the pinion, play {play:.3}mm (the pinion turns {turn:.2}° in it)",
                ends[0], ends[1], drive.teeth
            );
            (Status::Pass, Some(ratio), said)
        }
        Held::Unknown(why) => unknown(why.into()),
        Held::Loose(loose) => {
            if let Some(why) = others.iter().find_map(|m| m.as_ref().err()) {
                return unknown(format!(
                    "a part of the rack could not be read ({why}), so nobody knows whether its teeth are there"
                ));
            }
            let mut ends = [shown(loose.from), shown(loose.to)];
            ends.sort_by(f64::total_cmp);
            let which = loose.short.iter().take(2).map(|short| match short {
                Short::Rack { station, height } => format!(
                    "the rack's tooth at s = {station:.2}mm of its path would be touched {:.3}mm {} its pitch line, where \
                     its flank is not there as it is drawn",
                    height.abs(),
                    if *height < 0.0 { "below" } else { "above" }
                ),
                Short::Pinion { angle, radius } => format!(
                    "the pinion's tooth at {:.2}° (from the `+X` that it was drawn on) would be touched at a radius of \
                     {radius:.3}mm, where its flank is not there as it is drawn",
                    angle.to_degrees()
                ),
            });
            let which = which.collect::<Vec<_>>().join("; ");
            let which = match which.is_empty() {
                true => "as they are drawn the next pair of teeth meets only after the last one has let go: move the \
                         pinion nearer to the rack, or lay the rack's teeth farther than the way goes"
                    .to_string(),
                false => which,
            };
            let said = format!(
                "the teeth on the finished parts let go of each other with the `{form}` between {of}{:.3}mm and \
                 {:.3}mm: {which}. The flanks that touch at one time have to share at least {:.3}mm of width; on the whole way \
                 {:.2} pairs of teeth touch on average (contact ratio)",
                ends[0], ends[1], loose.least, loose.ratio
            );
            (Status::Fail, None, said)
        }
    }
}

/// The surface of a finished part with a gear, if it is one piece.
fn surface(handle: Option<Handle>, backend: &mut impl GeometryBackend) -> Result<TriMesh, String> {
    let handle = handle.ok_or("it is not built")?;
    match backend.connected_pieces(handle).map_err(|e| e.message)? {
        1 => {}
        n => return Err(format!("it is in {n} pieces, which need not turn together")),
    }
    let mesh = backend.triangulate(handle, DEFLECTION_MM);
    mesh.map_err(|e| e.message)
}

/// The flanks of both gears of `way` on the finished parts. `None`: one cannot be read.
pub(crate) fn flanks_of(
    design: &Design,
    way: &Way,
    (handles, placements): (&[Option<Handle>], &[Option<Transform>]),
    backend: &mut impl GeometryBackend,
) -> Option<[Flanks; 2]> {
    let drive = design.gear_drives.get(way.drive)?;
    let mut of = |side: usize| {
        let m = way.members[side];
        let mesh = surface(handles.get(m).copied().flatten(), backend).ok()?;
        let own = placements.get(m).copied().flatten()?.compose(&way.on[side]);
        Some(Flanks::of(&drive.gears[side], &mesh, &own))
    };
    Some([of(0)?, of(1)?])
}

fn teeth_of(
    drive: &GearDrive,
    way: &Way,
    meshes: &BTreeMap<usize, Result<TriMesh, String>>,
    placements: &[Option<Transform>],
) -> Teeth {
    let said = |status, contact_ratio, detail| Teeth {
        drive: Meshed::Gears(way.drive),
        members: way.members,
        status,
        contact_ratio,
        detail,
    };
    let unknown = |why: String| said(Status::Indeterminate, None, why);
    let mut flanks = Vec::new();
    let mut outlines = Vec::new();
    let rooms = drive.rooms(&way.frames);
    for side in [0, 1] {
        let m = way.members[side];
        let at = placements.get(m).copied().flatten();
        match (meshes.get(&m), at) {
            (Some(Ok(mesh)), Some(at)) => {
                let own = at.compose(&way.on[side]);
                let gear = &drive.gears[side];
                flanks.push(Flanks::of(gear, mesh, &own));
                outlines.push(section::outline(gear, mesh, &own, &rooms[side]));
            }
            (Some(Err(why)), _) => {
                return unknown(format!(
                    "the finished part of the {} gear could not be read ({why}), so nobody knows whether its \
                     teeth are there",
                    ["first", "second"][side]
                ));
            }
            _ => return unknown("a gear has no place in the assembly".into()),
        }
    }
    let (flanks, outlines) = ([&flanks[0], &flanks[1]], [&outlines[0], &outlines[1]]);
    match drive.hold(&way.frames, flanks, outlines, way.turn) {
        Hold::Whole { ratio, early } => {
            let how = match way.turn {
                Some([lo, hi]) => format!(
                    "over the whole way ({:.2}° to {:.2}° of the first gear)",
                    shown(lo),
                    shown(hi)
                ),
                None => "at every angle".into(),
            };
            let [a, b] = [0, 1].map(|k| drive.gears[k].teeth);
            let sits = drive.geometry(&way.frames);
            let [least, most] = drive.play_built(sits.distance);
            let built = match most - least > 0.0005 {
                true => format!(
                    " to {most:.3}mm, as the flats between the turned copies of a helical outline touch or not"
                ),
                false => String::new(),
            };
            // (What the play is of the whole turn of a gear whose teeth touch at that distance.)
            let turn = |own: usize| {
                (sits.play / drive.working_radius(own, sits.distance)).to_degrees()
            };
            let uneven = match early > 0.0 {
                true => format!(
                    ". Tips touch up to {early:.3}mm before the flanks do: the drive is that much uneven"
                ),
                false => String::new(),
            };
            let said_of = format!(
                "the finished teeth hold each other {how}: contact ratio {ratio:.2}, {a} teeth on {b}, play \
                 {:.3}mm{built} (the first gear turns {:.2}° in it, the second {:.2}°){uneven}",
                sits.play,
                turn(0),
                turn(1)
            );
            said(Status::Pass, Some(ratio), said_of)
        }
        Hold::TooMany => unknown(
            "more than a million pairs of teeth meet on the way: give the pivots of the train a range".into(),
        ),
        Hold::Blocked(why) => said(Status::Fail, None, why),
        Hold::Gap(gap) => said(Status::Fail, None, why_not(way, &gap)),
    }
}

/// An angle in degrees as it is written (no `-0.00`).
fn shown(angle: f64) -> f64 {
    (angle.to_degrees() * 100.0).round() / 100.0 + 0.0
}

/// What the message says of teeth that let go of each other.
fn why_not(way: &Way, gap: &Gap) -> String {
    let name = |side: usize| ["first", "second"][side];
    let mut teeth: Vec<String> = Vec::new();
    for short in &gap.short {
        let angle = short.angle.to_degrees();
        let there = match short.there {
            None => "its flank is not there as it is drawn".to_string(),
            Some([lo, hi]) => format!("its drawn flank is there from {lo:.3}mm to {hi:.3}mm"),
        };
        teeth.push(format!(
            "the tooth of the {} gear at {angle:.2}° (from the `+X` that it was drawn on) would be touched \
             at a radius of {:.3}mm, and {there}",
            name(short.side),
            short.at
        ));
        if teeth.len() == 2 {
            break;
        }
    }
    let which = match teeth.is_empty() {
        true => String::new(),
        false => format!(": {}", teeth.join("; ")),
    };
    let ranged = match way.turn {
        Some(_) => "",
        None => {
            " No pivot of the train has a range, so every tooth is needed: give the driving one the range that it has"
        }
    };
    format!(
        "the teeth on the finished parts let go of each other: with the first gear turned by {:.2}° from where it \
         is drawn too little of the teeth touches over {:.2} of a tooth pitch{which}. The flanks that touch at one \
         time have to share at least {:.3}mm of width.{ranged}",
        shown(gap.turn),
        gap.pitches,
        gap.least
    )
}
