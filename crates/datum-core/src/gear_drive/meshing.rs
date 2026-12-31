//! Whether the gears of a `gear_drive` have their teeth on the finished parts, wherever they are needed.

use super::flanks::Flanks;
use super::parallel::{Gap, Hold};
use super::{section, GearDrive};
use crate::assembly::{AssemblyGraph, Transform};
use crate::diag::Diagnostic;
use crate::discharge::Status;
use crate::geom::{GeometryBackend, Handle, TriMesh};
use crate::ir::Design;
use crate::mechanism::gears::{ways, Way};
use std::collections::BTreeMap;

/// How far (mm) the triangles of a finished part may lie from it. Its teeth have plane faces, which they meet.
const DEFLECTION_MM: f64 = 5e-3;

/// What the finished parts say of one `gear_drive`.
#[derive(Clone, Debug, PartialEq)]
pub struct Teeth {
    /// Index into [`Design::gear_drives`].
    pub drive: usize,
    /// The parts that have the two gears.
    pub members: [usize; 2],
    pub status: Status,
    /// How many pairs of teeth touch on average, where they hold each other all the way.
    pub contact_ratio: Option<f64>,
    pub detail: String,
}

impl Teeth {
    /// `E0526` where the teeth are missing.
    pub fn error(&self, design: &Design) -> Option<Diagnostic> {
        let span = design.gear_drives.get(self.drive)?.span;
        let error = Diagnostic::error(format!("`gear_drive`: {}", self.detail), span);
        (self.status == Status::Fail).then(|| error.with_code("E0526"))
    }
}

/// The [`Teeth`] of every `gear_drive` of `graph` that fits. `handles`: its members where `placements` has them.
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
    out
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
        drive: way.drive,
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
