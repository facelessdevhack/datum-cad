//! Whether the gears of a `gear_drive` have their teeth on the finished parts, wherever they are needed.

use super::flanks::Flanks;
use super::held::{Gap, Hold};
use super::parallel::RUN_OUT_MM;
use super::tips::Body;
use super::{section, GearDrive};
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

/// The [`Teeth`] of every `gear_drive` of `graph` that fits. `handles`: its members where `solved` has them, `untraced`:
/// those that are not there at every angle.
pub(crate) fn check(
    (design, graph, solved): (&Design, &AssemblyGraph, &SolveResult),
    (handles, untraced): (&[Option<Handle>], &[UntracedTurn]),
    backend: &mut impl GeometryBackend,
) -> Vec<Teeth> {
    let placements = &solved.placements[..];
    let mut meshes: BTreeMap<usize, Result<TriMesh, String>> = BTreeMap::new();
    let mut out = Vec::new();
    // Those that need more teeth when a gear before them turns farther, or slides.
    let mut open: Vec<(usize, Way, [Flanks; 2])> = Vec::new();
    for way in ways(design, graph) {
        let Some(drive) = design.gear_drives.get(way.drive) else {
            continue;
        };
        for m in way.members {
            meshes
                .entry(m)
                .or_insert_with(|| surface(handles.get(m).copied().flatten(), backend));
        }
        let (teeth, flanks) = match read(drive, &way, &meshes, placements) {
            Ok((flanks, Across::Cones(pair))) => {
                (teeth_on_cones(pair, &way, &flanks), Some(flanks))
            }
            Ok((flanks, Across::Outlines(outlines))) => {
                (teeth_of(drive, &way, (&flanks, &outlines)), Some(flanks))
            }
            Ok((flanks, Across::Bodies(bodies))) => {
                (teeth_across(drive, &way, (&flanks, &bodies)), Some(flanks))
            }
            Err(why) => (said(&way, Status::Indeterminate, None, why), None),
        };
        let passed = teeth.status == Status::Pass;
        for flanks in flanks.into_iter().filter(|_| passed) {
            // (On crossed shafts it hangs on where the gears slide to whether any teeth touch.)
            let all_there = drive.bevel_pair().is_none()
                && !drive.crosses(&way.frames)
                && (way.turn.is_none()
                    || drive.longest_gap(
                        &way.frames,
                        [&flanks[0], &flanks[1]],
                        None,
                        (RUN_OUT_MM, [0.0; 2]),
                    ) == Some(None));
            if !all_there {
                open.push((out.len(), way.clone(), flanks));
            }
        }
        out.push(teeth);
    }
    let leans =
        |drive: usize| (design.gear_drives.get(drive)).map_or(0.0, |d| d.gears[0].turn_per_mm());
    let slides_turn = |drive: usize| {
        leans(drive) != 0.0
            || (design.gear_drives.get(drive))
                .is_some_and(|d| d.may_cross() || d.bevel_pair().is_some())
    };
    if open.is_empty() || !graph.gears.iter().any(|seat| slides_turn(seat.drive)) {
        return out;
    }
    let of = (design, graph, solved);
    let rooms = crate::retention::rooms_in_trains(of, (handles, untraced), backend);
    // How far each pair slides, and by how much it turns out of its equation then.
    let slid = ways(design, graph).into_iter().filter_map(|way| {
        let drive = design.gear_drives.get(way.drive)?;
        let cones = drive.bevel_pair();
        if cones.is_some() || drive.crosses(&way.frames) {
            let each = rooms.across(&way)?.1;
            let more = if let Some(pair) = cones {
                pair.turned_by_slides(outward(each))
            } else {
                drive.turned_by_slides(&way.frames, (RUN_OUT_MM, each))?
            };
            return Some((way.drive, (Slid::Each(each), more)));
        }
        let slid = match leans(way.drive) == 0.0 {
            true => [0.0; 2],
            false => rooms.between(&way)?.1,
        };
        let most = slid[0].abs().max(slid[1].abs());
        let more = most * leans(way.drive).abs() * f64::from(drive.gears[0].teeth);
        Some((way.drive, (Slid::Along(slid), more)))
    });
    let slid: BTreeMap<usize, (Slid, f64)> = slid.collect();
    let more = slid.iter().map(|(&drive, (_, more))| (drive, *more));
    let farther = ways_slid(design, graph, &more.collect());
    for (k, way, flanks) in open {
        let now = farther.iter().find(|w| w.drive == way.drive);
        let slid = slid.get(&way.drive).map(|of| of.0);
        let (Some(now), Some(slid), Some(drive)) = (now, slid, design.gear_drives.get(way.drive))
        else {
            out[k].status = Status::Indeterminate;
            let drive = design.gear_drives.get(way.drive);
            if drive.is_some_and(|d| d.bevel_pair().is_some()) {
                out[k].detail = "the end float of the bevel gears could not be measured. Give both shafts stops on both sides".into();
                continue;
            }
            let across = drive.is_some_and(|d| d.crosses(&way.frames));
            let (slides, stops) = match across {
                true => (SLIDES_ACROSS, STOPS_ACROSS),
                false => (SLIDES, STOPS),
            };
            let and = if across { ":" } else { ", and" };
            out[k].detail = format!("{slides}{and} it is not shown how far these get. {stops}");
            continue;
        };
        let as_drawn = way.turn;
        match slid {
            Slid::Along(slid) => {
                let along = (as_drawn, now, leans(way.drive), slid);
                slides(drive, along, &flanks, &mut out[k]);
            }
            Slid::Each(each) => match drive.bevel_pair() {
                Some(pair) => {
                    let travel = outward(each);
                    let of = [&flanks[0], &flanks[1]];
                    if let Some([a, b]) = pair.limit(&way.frames, of, now.turn, travel) {
                        out[k].status = Status::Indeterminate;
                        out[k].detail = format!(
                            "the bevel gears have {:.3}mm and {:.3}mm of outward end float. Contact is not shown up to \
                             both stops. Limit the end float to at most {a:.2}mm and {b:.2}mm respectively",
                            travel[0],travel[1]
                        );
                    } else {
                        tell_farther("the bevel gears", as_drawn, now.turn, &mut out[k]);
                    }
                }
                None => slide_across(drive, (as_drawn, now, each), &flanks, &mut out[k]),
            },
        }
    }
    out
}

/// How far the gears of a pair slide on their pins (mm).
#[derive(Clone, Copy)]
enum Slid {
    /// On parallel axes: the second one along the first one.
    Along([f64; 2]),
    /// On nonparallel shafts, each along its own axis.
    Each([[f64; 2]; 2]),
}

fn outward(each: [[f64; 2]; 2]) -> [f64; 2] {
    each.map(|[_, hi]| hi.max(0.0))
}

const SLIDES: &str =
    "not every tooth is there, a helical gear of the train turns as it slides on its pin";
const STOPS: &str = "Give the parts with helical gears stops on both sides, close to each other, or the gears more teeth";

const SLIDES_ACROSS: &str =
    "gears on crossed shafts turn each other as they slide on their pins, and touch at another place of their teeth";
const STOPS_ACROSS: &str =
    "Give the parts with these gears stops on both sides, close to each other, or make the gears longer";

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
        let gap = drive.longest_gap(&way.frames, flanks, turn, (RUN_OUT_MM, there));
        let why = match (gap, turn) {
            (Some(None), Some([lo, hi])) => {
                turns = Some(turns.map_or([lo, hi], |[a, b]| [a.min(lo), b.max(hi)]));
                continue;
            }
            (Some(Some(gap)), Some([lo, hi])) => format!(
                "{SLIDES}, and it is not shown that the first gear finds its teeth from {:.2}° to {:.2}°: {}. {STOPS}",
                shown(lo),
                shown(hi),
                why_not(way, &gap)
            ),
            _ => format!("{SLIDES}, and it is not shown how far this one turns then. {STOPS}"),
        };
        teeth.status = Status::Indeterminate;
        teeth.detail = why;
        return;
    }
    tell_farther("helical gears", as_drawn, turns, teeth);
}

/// As [`slides`], for gears on crossed shafts.
fn slide_across(
    drive: &GearDrive,
    (as_drawn, way, slid): (Option<[f64; 2]>, &Way, [[f64; 2]; 2]),
    flanks: &[Flanks; 2],
    teeth: &mut Teeth,
) {
    let of = [&flanks[0], &flanks[1]];
    let gap = drive.gap_across(&way.frames, of, way.turn, (RUN_OUT_MM, slid));
    let far = slid.map(|s| s.map(|x| (x * 100.0).round() / 100.0 + 0.0));
    let slides = format!(
        "{SLIDES_ACROSS} (the first one from {}mm to {}mm along its axis, the second one from {}mm to {}mm)",
        far[0][0], far[0][1], far[1][0], far[1][1]
    );
    let why = match gap {
        Some(None) => return tell_farther("the gears", as_drawn, way.turn, teeth),
        Some(Some(found)) => format!(
            "{slides}: it is not shown that they hold each other wherever they get. With the first one {:.2}mm along its axis from \
             where it is drawn and the second one {:.2}mm, {}. {STOPS_ACROSS}",
            found.at[0] + 0.0,
            found.at[1] + 0.0,
            why_not(way, &found.gap)
        ),
        None => format!("{slides}, and it is not shown that they hold each other wherever they get. {STOPS_ACROSS}"),
    };
    teeth.status = Status::Indeterminate;
    teeth.detail = why;
}

/// Says over which `turns` the teeth are there where `what` slides, if they are more than those `as_drawn`.
fn tell_farther(
    what: &str,
    as_drawn: Option<[f64; 2]>,
    turns: Option<[f64; 2]>,
    teeth: &mut Teeth,
) {
    let as_drawn = as_drawn.map(|t| t.map(shown));
    if let Some(turns) = turns.map(|t| t.map(shown)).filter(|t| Some(*t) != as_drawn) {
        teeth.detail += &format!(
            ". Where {what} slide on their pins the first gear turns from {:.2}° to {:.2}°: the teeth for that are \
             there",
            turns[0], turns[1]
        );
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

fn said(way: &Way, status: Status, contact_ratio: Option<f64>, detail: String) -> Teeth {
    Teeth {
        drive: way.drive,
        members: way.members,
        status,
        contact_ratio,
        detail,
    }
}

/// What two finished gears are beside their flanks.
enum Across<'a> {
    Cones(super::bevel::Pair<'a>),
    /// On parallel axes.
    Outlines([Outline; 2]),
    /// On crossed shafts.
    Bodies([Body; 2]),
}

/// The flanks of both gears of `way` on the finished parts and what they are beside these, or why they cannot be read.
fn read<'a>(
    drive: &'a GearDrive,
    way: &Way,
    meshes: &BTreeMap<usize, Result<TriMesh, String>>,
    placements: &[Option<Transform>],
) -> Result<([Flanks; 2], Across<'a>), String> {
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
        if drive.gears[side].bevel.is_some() && mesh.tris.is_empty() {
            return Err("the finished bevel gear has no surface mesh to read".into());
        }
        let at = placements.get(m).copied().flatten();
        let own = at
            .ok_or("a gear has no place in the assembly")?
            .compose(&way.on[side]);
        Ok::<_, String>((&drive.gears[side], mesh, own))
    };
    let of = [of(0)?, of(1)?];
    let flanks = of
        .each_ref()
        .map(|(gear, mesh, own)| Flanks::of(gear, mesh, own));
    if let Some(pair) = drive.bevel_pair() {
        return Ok((flanks, Across::Cones(pair)));
    }
    if drive.crosses(&way.frames) {
        let body = |side: usize| {
            let (gear, mesh, own) = &of[side];
            Body::of(gear, mesh, own, drive.body_heights(&way.frames, side))
        };
        return Ok((flanks, Across::Bodies([body(0), body(1)])));
    }
    let rooms = drive.rooms(&way.frames);
    let outline = |side: usize| {
        let (gear, mesh, own) = &of[side];
        section::outline(gear, mesh, own, &rooms[side])
    };
    Ok((flanks, Across::Outlines([outline(0), outline(1)])))
}

fn teeth_on_cones(pair: super::bevel::Pair<'_>, way: &Way, flanks: &[Flanks; 2]) -> Teeth {
    let ratio = match pair.hold(&way.frames, [&flanks[0], &flanks[1]], way.turn) {
        Ok(Hold::Whole { ratio, .. }) => ratio,
        Ok(other) => return holds_not(way, other),
        Err(why) => return said(way, Status::Indeterminate, None, why),
    };
    let [small, large] = pair.play_at_ends(&way.frames);
    let [first, second] = pair.takes_up_play(&way.frames).map(|h| format!("{h:.2}mm"));
    let amount = if first == second {
        format!("On either shaft {first}")
    } else {
        format!("On the first shaft {first}, on the second {second}")
    };
    let detail = format!(
        "the finished bevel teeth hold each other {}: contact ratio {ratio:.2}, play {large:.3}mm at the large end and \
         {small:.3}mm at the small end. {amount} of end float toward the mate takes up the play",
        over(way)
    );
    said(way, Status::Pass, Some(ratio), detail)
}

fn teeth_of(
    drive: &GearDrive,
    way: &Way,
    (flanks, outlines): (&[Flanks; 2], &[Outline; 2]),
) -> Teeth {
    let said = |status, contact_ratio, detail| said(way, status, contact_ratio, detail);
    let (flanks, outlines) = ([&flanks[0], &flanks[1]], [&outlines[0], &outlines[1]]);
    match drive.hold(&way.frames, flanks, outlines, way.turn) {
        Hold::Whole { ratio, early } => {
            let how = over(way);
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
            let turn =
                |own: usize| (sits.play / drive.working_radius(own, sits.distance)).to_degrees();
            let said_of = format!(
                "the finished teeth hold each other {how}: contact ratio {ratio:.2}, {a} teeth on {b}, play \
                 {:.3}mm{built} (the first gear turns {:.2}° in it, the second {:.2}°){}",
                sits.play,
                turn(0),
                turn(1),
                uneven(early)
            );
            said(Status::Pass, Some(ratio), said_of)
        }
        hold => holds_not(way, hold),
    }
}

/// What is told of tips that push before the flanks do.
fn uneven(early: f64) -> String {
    match early > 0.0 {
        true => format!(
            ". Tips touch up to {early:.3}mm before the flanks do: the drive is that much uneven"
        ),
        false => String::new(),
    }
}

/// Over which way the teeth hold each other.
fn over(way: &Way) -> String {
    match way.turn {
        Some([lo, hi]) => format!(
            "over the whole way ({:.2}° to {:.2}° of the first gear)",
            shown(lo),
            shown(hi)
        ),
        None => "at every angle".into(),
    }
}

fn holds_not(way: &Way, hold: Hold) -> Teeth {
    let (status, why) = match hold {
        Hold::Gap(gap) => (Status::Fail, why_not(way, &gap)),
        Hold::Blocked(why) => (Status::Fail, why),
        Hold::TooMany | Hold::Whole { .. } => (
            Status::Indeterminate,
            "more than a million pairs of teeth meet on the way: give the pivots of the train a range".into(),
        ),
    };
    said(way, status, None, why)
}

/// [`teeth_of`] for gears on crossed shafts.
fn teeth_across(
    drive: &GearDrive,
    way: &Way,
    (flanks, bodies): (&[Flanks; 2], &[Body; 2]),
) -> Teeth {
    let of = ([&flanks[0], &flanks[1]], [&bodies[0], &bodies[1]]);
    let (ratio, early) = match drive.hold_across(&way.frames, of, way.turn) {
        Hold::Whole { ratio, early } => (ratio, early),
        hold => return holds_not(way, hold),
    };
    let [a, b] = drive.gears.map(|g| match (g.worm.is_some(), g.teeth) {
        (true, 1) => "1 start".to_string(),
        (true, n) => format!("{n} starts"),
        (false, n) => format!("{n} teeth"),
    });
    let play = drive.crossing(&way.frames).map_or(0.0, |sits| sits.play);
    let module = drive.normal_form().0;
    let turn = |k: usize| (2.0 * play / (f64::from(drive.gears[k].teeth) * module)).to_degrees();
    let detail = format!(
        "the finished teeth hold each other {}, in one point at a time: contact ratio {ratio:.2}, {a} on {b}, play {play:.3}mm \
         across the teeth (the first gear turns {:.2}° in it, the second {:.2}°){}",
        over(way),
        turn(0),
        turn(1),
        uneven(early)
    );
    said(way, Status::Pass, Some(ratio), detail)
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
        let high = short.at.z.map(|z| format!(" and at a height of {z:.3}mm"));
        teeth.push(format!(
            "the tooth of the {} gear at {angle:.2}° (from the `+X` that it was drawn on) would be touched \
             at a radius of {:.3}mm{}, and {there}",
            name(short.side),
            short.at.r,
            high.unwrap_or_default()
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
    let (what, share) = match gap.least {
        Some(least) => (
            "too little of the teeth touches",
            format!(
                " The flanks that touch at one time have to share at least {least:.3}mm of width."
            ),
        ),
        None => ("no flanks touch", String::new()),
    };
    format!(
        "the teeth on the finished parts let go of each other: with the first gear turned by {:.2}° from where it \
         is drawn {what} over {:.2} of a tooth pitch{which}.{share}{ranged}",
        shown(gap.turn),
        gap.pitches
    )
}
