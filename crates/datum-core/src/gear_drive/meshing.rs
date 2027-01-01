//! Whether the gears of a `gear_drive`, or the rack and the pinion of a `rack_drive`, have their teeth on the finished
//! parts, wherever they are needed.

use super::flanks::Flanks;
use super::held::{Gap, Hold};
use super::lag::MOST_LAG;
use super::parallel::RUN_OUT_MM;
use super::tips::Body;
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

/// How far (mm) the triangles of a finished part may lie from it. Use finer edges at an internal flank, where chords cut into the opening.
pub(crate) const DEFLECTION_MM: f64 = 5e-3;

pub(super) fn deflection(gear: &super::Gear) -> f64 {
    if gear.ring && gear.helix_angle == 0.0 {
        0.0015
    } else {
        DEFLECTION_MM
    }
}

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
        for (m, gear) in way.members.into_iter().zip(&drive.gears) {
            meshes
                .entry(m)
                .or_insert_with(|| surface(handles.get(m).copied().flatten(), backend, Some(gear)));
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
                Ok((flanks, Across::Cones(pair))) => (teeth_on_cones(*pair, way, flanks), 0.0),
                Ok((flanks, Across::Outlines(outlines))) => {
                    let (mut teeth, lag) = teeth_of(drive, way, (flanks, outlines));
                    if way.height != [0.0; 2] && teeth.status == Status::Pass {
                        let lean = drive.gears[0].turn_per_mm();
                        slides(drive, (way.turn, way, lean, way.height), flanks, &mut teeth);
                    }
                    (teeth, lag)
                }
                Ok((flanks, Across::Bodies(bodies))) => {
                    (teeth_across(drive, way, (flanks, bodies)), 0.0)
                }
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
    // Those that need more teeth when a gear before them turns farther, or slides.
    let mut open: Vec<(usize, &Way, &[Flanks; 2])> = Vec::new();
    for (k, way) in all.iter().enumerate() {
        let Some((drive, Ok((flanks, _)))) = parts.get(&way.drive) else {
            continue;
        };
        // (On crossed shafts it hangs on where the gears slide to whether any teeth touch.)
        let across = drive.crosses(&way.frames);
        // (Bevel gears hold only as far as their stops let them: that is always asked.)
        let cones = drive.bevel_pair().is_some();
        if out[k].status == Status::Pass && cones {
            open.push((k, way, flanks));
        } else if out[k].status == Status::Pass && (across || way.turn.is_some()) {
            let any = (RUN_OUT_MM, [0.0; 2]);
            let slack = drive.slack(&way.frames, [&flanks[0], &flanks[1]], None, any);
            if slack.is_none_or(|slack| slack.gap.is_some()) {
                open.push((k, way, flanks));
            }
        }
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
    let ways = all.iter();
    let rooms = crate::retention::rooms_in_trains(of, (handles, untraced), backend);
    // How far each pair slides, and by how much it turns out of its equation then.
    let slid = ways.filter_map(|way| {
        let drive = design.gear_drives.get(way.drive)?;
        let lag = lags.get(&way.drive).copied().unwrap_or(0.0);
        let cones = drive.bevel_pair();
        if cones.is_some() || drive.crosses(&way.frames) {
            let each = rooms.across(way)?.1;
            let more = if let Some(pair) = cones {
                pair.turned_by_slides(outward(each))
            } else {
                drive.turned_by_slides(&way.frames, (RUN_OUT_MM, each))?
            };
            return Some((way.drive, (Slid::Each(each), more)));
        }
        let play = match leans(way.drive) == 0.0 {
            true => [0.0; 2],
            false => rooms.between(way)?,
        };
        let most = play[0].abs().max(play[1].abs());
        let more = most * leans(way.drive).abs() * f64::from(drive.gears[0].teeth) + lag;
        Some((way.drive, (Slid::Along(way.with_float(play)), more)))
    });
    let slid: BTreeMap<usize, (Slid, f64)> = slid.collect();
    let more = slid.iter().map(|(&drive, (_, more))| (drive, *more));
    let farther = ways_slid(design, graph, &more.collect(), racks);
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
                slides(drive, along, flanks, &mut out[k]);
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
                None => slide_across(drive, (as_drawn, now, each), flanks, &mut out[k]),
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
        let slack = drive.slack(&way.frames, flanks, turn, (RUN_OUT_MM, there));
        let why = match (slack.map(|slack| slack.gap), turn) {
            (Some(None), None) => continue,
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
        teeth.detail = if way.height != [0.0; 2] {
            format!("the finished teeth are not shown to hold over the axial travel from {:.4}mm to {:.4}mm", there[0], there[1])
        } else {
            why
        };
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
            why_not(drive, way, &found.gap)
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
pub(super) fn surface(
    handle: Option<Handle>,
    backend: &mut impl GeometryBackend,
    gear: Option<&super::Gear>,
) -> Result<TriMesh, String> {
    let handle = handle.ok_or("it is not built")?;
    match backend.connected_pieces(handle).map_err(|e| e.message)? {
        1 => {}
        n => return Err(format!("it is in {n} pieces, which need not turn together")),
    }
    let mesh = match gear {
        Some(g) if g.worm.is_none() && g.helix_angle == 0.0 => {
            backend.gear_mesh(handle, deflection(g))
        }
        _ => backend.triangulate(handle, DEFLECTION_MM),
    };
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
        let mesh = surface(
            handles.get(m).copied().flatten(),
            backend,
            Some(&drive.gears[side]),
        )
        .ok()?;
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
    meshes: &Surfaces,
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
        Ok(other) => return holds_not(pair.drive, way, other),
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
            let how = over(way);
            let [a, b] = [0, 1].map(|k| drive.gears[k].teeth);
            let sits = drive.geometry(&way.frames);
            // (What the play is of the whole turn of a gear whose teeth touch at that distance.)
            let turn =
                |own: usize| (sits.play / drive.working_radius(own, sits.distance)).to_degrees();
            let nearer = match drive.gears.iter().any(|g| g.ring) {
                true => "the axes farther apart",
                false => "the axes closer",
            };
            let said_of = format!(
                "the finished teeth hold each other {how}: contact ratio {ratio:.2}{}, {a} teeth on {b}, play \
                 {:.3}mm (the first gear turns {:.2}° in it, the second {:.2}°){}",
                lagging(lag, "the driven gear", nearer),
                sits.play,
                turn(0),
                turn(1),
                early_tips(early)
            );
            (said(Status::Pass, Some(ratio), said_of).0, lag)
        }
        hold => (holds_not(drive, way, hold), 0.0),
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

fn holds_not(drive: &GearDrive, way: &Way, hold: Hold) -> Teeth {
    let (status, why) = match hold {
        Hold::Gap(gap) => (Status::Fail, why_not(drive, way, &gap)),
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
        Hold::Whole { ratio, early, .. } => (ratio, early),
        hold => return holds_not(drive, way, hold),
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
        early_tips(early)
    );
    said(way, Status::Pass, Some(ratio), detail)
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
                " The flanks that touch at one time have to share at least {least:.3}mm of width, or the edge of a tooth has \
                 to push on up to the next pair, with the driven gear at most {:.3}mm ({MOST_LAG} modules) behind.",
                MOST_LAG * drive.gears[0].module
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
