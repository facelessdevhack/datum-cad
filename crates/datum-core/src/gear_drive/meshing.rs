//! Whether the gears of a `gear_drive`, or the rack and the pinion of a `rack_drive`, have their teeth on the finished
//! parts, wherever they are needed.

use super::flanks::Flanks;
use super::lag::MOST_LAG;
use super::parallel::{Gap, Hold, RUN_OUT_MM};
use super::{racks, section, GearDrive};
use crate::assembly::{AssemblyGraph, SolveResult, Transform};
use crate::diag::Diagnostic;
use crate::discharge::Status;
use crate::gear::roll::Outline;
use crate::geom::{GeometryBackend, Handle, TriMesh};
use crate::ir::Design;
use crate::mechanism::gears::{ways, ways_slid, Way};
use crate::mechanism::UntracedTurn;
use std::collections::BTreeMap;

/// How far (mm) the triangles of a finished part may lie from it. Its teeth have plane faces, which they meet.
const DEFLECTION_MM: f64 = 5e-3;
/// How far (mm) gears slide past each other at most from one look at their teeth to the next, and how often it is looked.
const SLIDE_MM: f64 = 0.1;
const LOOKS: f64 = 100.0;

/// The surfaces of finished parts, by member; why one could not be read.
pub(crate) type Surfaces = BTreeMap<usize, Result<TriMesh, String>>;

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

/// The [`Teeth`] of every `gear_drive` and `rack_drive` of `graph` that fits. `handles`: its members where `solved` has
/// them, `untraced`: those that are not there at every angle.
pub(crate) fn check(
    of: (&Design, &AssemblyGraph, &SolveResult),
    (handles, untraced): (&[Option<Handle>], &[UntracedTurn]),
    backend: &mut impl GeometryBackend,
) -> Vec<Teeth> {
    let mut meshes = Surfaces::new();
    let (design, graph, solved) = of;
    let placed = (handles, &solved.placements[..]);
    let racks = racks::check(design, graph, placed, &mut meshes, backend);
    let off = racks.iter().filter_map(|(teeth, off)| match teeth.drive {
        Meshed::Rack(drive) if *off > 0.0 => Some((drive, *off)),
        _ => None,
    });
    let mut out = of_gears(
        of,
        (handles, untraced),
        &off.collect(),
        &mut meshes,
        backend,
    );
    out.extend(racks.into_iter().map(|r| r.0));
    out
}

/// The [`Teeth`] of the `gear_drive`s. `racks`: how far (rad) pinions may be off their racks besides their play.
fn of_gears(
    (design, graph, solved): (&Design, &AssemblyGraph, &SolveResult),
    (handles, untraced): (&[Option<Handle>], &[UntracedTurn]),
    racks: &BTreeMap<usize, f64>,
    meshes: &mut Surfaces,
    backend: &mut impl GeometryBackend,
) -> Vec<Teeth> {
    let placements = &solved.placements[..];
    let mut all = ways(design, graph);
    let mut parts = BTreeMap::new();
    for way in &all {
        let Some(drive) = design.gear_drives.get(way.drive) else {
            continue;
        };
        for m in way.members {
            meshes
                .entry(m)
                .or_insert_with(|| surface(handles.get(m).copied().flatten(), backend));
        }
        parts.insert(way.drive, (drive, read(drive, way, meshes, placements)));
    }
    // By how much more than its play each pair may be off its equation. A gear that lags, by as much as any may, turns the
    // pairs behind it farther, and one of those may lag there.
    let mut lags: BTreeMap<usize, f64> = parts.keys().map(|&drive| (drive, 0.0)).collect();
    if !racks.is_empty() {
        all = ways_slid(design, graph, &lags, racks);
    }
    let mut out: Vec<Teeth>;
    loop {
        let of = |way: &Way| {
            let (drive, read) = parts.get(&way.drive)?;
            Some(match read {
                Ok((flanks, outlines)) => teeth_of(drive, way, (flanks, outlines)),
                Err(why) => (said(way, Status::Indeterminate, None, why.clone()), 0.0),
            })
        };
        let teeth = all.iter().filter_map(of).collect::<Vec<_>>();
        let mut more = false;
        for (way, (_, lag)) in all.iter().zip(&teeth) {
            let Some((drive, _)) = parts.get(&way.drive) else {
                continue;
            };
            if let Some(known) = lags
                .get_mut(&way.drive)
                .filter(|k| **k == 0.0 && *lag > 0.0)
            {
                let most = MOST_LAG * drive.gears[0].module;
                *known = drive.as_turn(most, drive.geometry(&way.frames).distance);
                more = true;
            }
        }
        out = teeth.into_iter().map(|t| t.0).collect();
        if !more || all.len() < 2 {
            break;
        }
        all = ways_slid(design, graph, &lags, racks);
    }
    // Those that need more teeth when a gear before them turns farther.
    let mut open: Vec<(usize, &Way, &[Flanks; 2])> = Vec::new();
    for (k, way) in all.iter().enumerate() {
        let Some((drive, Ok((flanks, _)))) = parts.get(&way.drive) else {
            continue;
        };
        if out[k].status == Status::Pass && way.turn.is_some() {
            let any = (RUN_OUT_MM, [0.0; 2]);
            let slack = drive.slack(&way.frames, [&flanks[0], &flanks[1]], None, any);
            if slack.is_none_or(|slack| slack.gap.is_some()) {
                open.push((k, way, flanks));
            }
        }
    }
    let leans =
        |drive: usize| (design.gear_drives.get(drive)).map_or(0.0, |d| d.gears[0].turn_per_mm());
    if open.is_empty() || graph.gears.iter().all(|seat| leans(seat.drive) == 0.0) {
        return out;
    }
    let of = (design, graph, solved);
    let ways = all.iter();
    let rooms = crate::retention::rooms_in_trains(of, (handles, untraced), backend);
    // How far each pair slides, and by how much it turns out of its equation then.
    let slid = ways.filter_map(|way| {
        let slid = match leans(way.drive) == 0.0 {
            true => [0.0; 2],
            false => rooms.between(way)?.1,
        };
        Some((way.drive, slid))
    });
    let slid: BTreeMap<usize, [f64; 2]> = slid.collect();
    let more = slid.iter().map(|(&drive, slid)| {
        let teeth = design.gear_drives[drive].gears[0].teeth;
        let most = slid[0].abs().max(slid[1].abs());
        let lag = lags.get(&drive).copied().unwrap_or(0.0);
        (drive, most * leans(drive).abs() * f64::from(teeth) + lag)
    });
    let farther = ways_slid(design, graph, &more.collect(), racks);
    for (k, way, flanks) in open {
        let now = farther.iter().find(|w| w.drive == way.drive);
        let slid = slid.get(&way.drive).copied();
        let (Some(now), Some(slid), Some(drive)) = (now, slid, design.gear_drives.get(way.drive))
        else {
            out[k].status = Status::Indeterminate;
            out[k].detail = format!("{SLIDES}, and it is not shown how far these get. {STOPS}");
            continue;
        };
        slides(
            drive,
            (way.turn, now, leans(way.drive), slid),
            flanks,
            &mut out[k],
        );
    }
    out
}

const SLIDES: &str =
    "not every tooth is there, a helical gear of the train turns as it slides on its pin";
const STOPS: &str = "Give the parts with helical gears stops on both sides, close to each other, or the gears more teeth";

/// Whether the finished teeth are there, too, where the gears of a train get by sliding on their pins: the second gear of this
/// pair from `slid[0]` to `slid[1]` mm along the first one, which turns it by `leans` on each mm. `as_drawn`: the way of the
/// first one without that.
fn slides(
    drive: &GearDrive,
    (as_drawn, way, leans, slid): (Option<[f64; 2]>, &Way, f64, [f64; 2]),
    flanks: &[Flanks; 2],
    teeth: &mut Teeth,
) {
    let looks = ((slid[1] - slid[0]) / SLIDE_MM).ceil().clamp(1.0, LOOKS);
    let at = |k: f64| slid[0] + (slid[1] - slid[0]) * k / looks;
    let mut turns: Option<[f64; 2]> = None;
    for k in 0..looks as usize {
        let there = [at(k as f64), at(k as f64 + 1.0)];
        let turn = way.turn_slid(leans, there);
        let flanks = [&flanks[0], &flanks[1]];
        let slack = drive.slack(&way.frames, flanks, turn, (RUN_OUT_MM, there));
        let why = match (slack.map(|slack| slack.gap), turn) {
            (Some(None), Some([lo, hi])) => {
                turns = Some(turns.map_or([lo, hi], |[a, b]| [a.min(lo), b.max(hi)]));
                continue;
            }
            (Some(Some(gap)), Some([lo, hi])) => format!(
                "{SLIDES}, and it is not shown that the first gear finds its teeth from {:.2}° to {:.2}°: {}. {STOPS}",
                shown(lo),
                shown(hi),
                why_not(drive, way, &gap)
            ),
            _ => format!("{SLIDES}, and it is not shown how far this one turns then. {STOPS}"),
        };
        teeth.status = Status::Indeterminate;
        teeth.detail = why;
        return;
    }
    let as_drawn = as_drawn.map(|t| t.map(shown));
    if let Some(turns) = turns.map(|t| t.map(shown)).filter(|t| Some(*t) != as_drawn) {
        teeth.detail += &format!(
            ". Where helical gears slide on their pins the first gear turns from {:.2}° to {:.2}°: the teeth for that are \
             there",
            turns[0], turns[1]
        );
    }
}

/// The surface of a finished part with a gear, if it is one piece.
pub(super) fn surface(
    handle: Option<Handle>,
    backend: &mut impl GeometryBackend,
) -> Result<TriMesh, String> {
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

fn said(way: &Way, status: Status, contact_ratio: Option<f64>, detail: String) -> Teeth {
    Teeth {
        drive: Meshed::Gears(way.drive),
        members: way.members,
        status,
        contact_ratio,
        detail,
    }
}

/// The flanks and the outlines of both gears of `way` on the finished parts, or why they cannot be read.
fn read(
    drive: &GearDrive,
    way: &Way,
    meshes: &Surfaces,
    placements: &[Option<Transform>],
) -> Result<([Flanks; 2], [Outline; 2]), String> {
    let rooms = drive.rooms(&way.frames);
    let of = |side: usize| {
        let m = way.members[side];
        let mesh = match meshes.get(&m) {
            Some(Ok(mesh)) => Ok(mesh),
            Some(Err(why)) => Err(format!(
                "the finished part of the {} gear could not be read ({why}), so nobody knows whether its teeth are there",
                ["first", "second"][side]
            )),
            None => Err("a gear is not built".to_string()),
        }?;
        let at = placements.get(m).copied().flatten();
        let own = at
            .ok_or("a gear has no place in the assembly")?
            .compose(&way.on[side]);
        let gear = &drive.gears[side];
        let outline = section::outline(gear, mesh, &own, &rooms[side]);
        Ok::<_, String>((Flanks::of(gear, mesh, &own), outline))
    };
    let [first, second] = [of(0)?, of(1)?];
    Ok(([first.0, second.0], [first.1, second.1]))
}

/// What is said where tips touch so far (mm) before the flanks do.
pub(super) fn early_tips(early: f64) -> String {
    match early > 0.0 {
        true => format!(
            ". Tips touch up to {early:.3}mm before the flanks do: the drive is that much uneven"
        ),
        false => String::new(),
    }
}

/// What a drive says of itself where the edge of a tooth has to push on between two pairs of teeth. `driven`: what lags then,
/// by up to `lag` mm; `nearer`: what brings the teeth deeper into each other.
pub(super) fn lagging(lag: f64, driven: &str, nearer: &str) -> String {
    match lag > 0.0 {
        // (Never written smaller than it is.)
        true => format!(
            " (between two pairs of teeth the edge of a tip pushes on, and {driven} lags up to {:.3}mm there; for an even \
             drive leave higher tips or {nearer})",
            (lag * 1000.0).ceil() / 1000.0
        ),
        false => String::new(),
    }
}

/// What is said of the teeth of a pair, and how far (mm along the pitch circles) its driven gear lags.
fn teeth_of(
    drive: &GearDrive,
    way: &Way,
    (flanks, outlines): (&[Flanks; 2], &[Outline; 2]),
) -> (Teeth, f64) {
    let said = |status, contact_ratio, detail| (said(way, status, contact_ratio, detail), 0.0);
    let (flanks, outlines) = ([&flanks[0], &flanks[1]], [&outlines[0], &outlines[1]]);
    match drive.hold(&way.frames, flanks, outlines, way.turn) {
        Hold::Whole { ratio, early, lag } => {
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
            let nearer = match drive.gears.iter().any(|g| g.ring) {
                true => "the axes farther apart",
                false => "the axes closer",
            };
            let uneven = early_tips(early);
            let said_of = format!(
                "the finished teeth hold each other {how}: contact ratio {ratio:.2}{}, {a} teeth on {b}, play \
                 {:.3}mm{built} (the first gear turns {:.2}° in it, the second {:.2}°){uneven}",
                lagging(lag, "the driven gear", nearer),
                sits.play,
                turn(0),
                turn(1)
            );
            (said(Status::Pass, Some(ratio), said_of).0, lag)
        }
        Hold::TooMany => said(
            Status::Indeterminate,
            None,
            "more than a million pairs of teeth meet on the way: give the pivots of the train a range".into(),
        ),
        Hold::Blocked(why) => said(Status::Fail, None, why),
        Hold::Gap(gap) => said(Status::Fail, None, why_not(drive, way, &gap)),
    }
}

/// An angle in degrees as it is written (no `-0.00`).
fn shown(angle: f64) -> f64 {
    (angle.to_degrees() * 100.0).round() / 100.0 + 0.0
}

/// What the message says of teeth that let go of each other.
fn why_not(drive: &GearDrive, way: &Way, gap: &Gap) -> String {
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
         time have to share at least {:.3}mm of width, or the edge of a tooth has to push on up to the next pair, with the \
         driven gear at most {:.3}mm ({MOST_LAG} modules) behind.{ranged}",
        shown(gap.turn),
        gap.pitches,
        gap.least,
        MOST_LAG * drive.gears[0].module
    )
}
