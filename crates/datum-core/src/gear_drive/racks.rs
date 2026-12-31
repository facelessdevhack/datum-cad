//! Whether the finished pinion and the finished rack of a `rack_drive` have their teeth wherever the carriage goes, and what is
//! said of it. The question itself: [`crate::path_rail::teeth`].

use super::flanks::Flanks;
use super::lag::MOST_LAG;
use super::meshing::{Meshed, Surfaces, Teeth};
use super::Gear;
use crate::assembly::{AssemblyGraph, SolveResult, Transform};
use crate::discharge::Status;
use crate::geom::{GeometryBackend, Handle};
use crate::ir::Design;
use crate::path_rail::seat::{RackSeat, RackTies};
use crate::path_rail::teeth::{
    also_racks, members, way_of, Held, Laid, Mesh, RackFlanks, Short, AS_DRAWN,
};
use crate::path_rail::RackDrive;

/// The [`Teeth`] of every `rack_drive` of `graph` that is coupled, each with how far (rad) its pinion may stand off an even
/// turn besides its play. `handles`: its members where `placements` has them.
pub(super) fn check(
    design: &Design,
    graph: &AssemblyGraph,
    (handles, placements): (&[Option<Handle>], &[Option<Transform>]),
    meshes: &mut Surfaces,
    backend: &mut impl GeometryBackend,
) -> Vec<(Teeth, f64)> {
    let mut out = Vec::new();
    if graph.racks.is_empty() {
        return out;
    }
    let drawn = as_drawn(design, graph);
    for seat in &graph.racks {
        let (Some(drive), Some(ties), Some(on)) = (
            design.rack_drives.get(seat.drive),
            seat.tied(),
            members(seat),
        ) else {
            continue;
        };
        let of = (design, graph, &drawn);
        let (status, contact_ratio, detail, off) =
            match finished(of, seat, (handles, placements), meshes, backend) {
                Ok(teeth) => rack_teeth(design, (drive, ties), &teeth),
                Err(why) => (Status::Indeterminate, None, why, 0.0),
            };
        let teeth = Teeth {
            drive: Meshed::Rack(seat.drive),
            members: on.map(|(m, _)| m),
            status,
            contact_ratio,
            detail,
        };
        out.push((teeth, off / drive.pitch_radius()));
    }
    out
}

/// The machine as its racks and pinions are drawn.
pub(crate) fn as_drawn(design: &Design, graph: &AssemblyGraph) -> SolveResult {
    let drawn = crate::mechanism::drawn(design);
    crate::assembly::walk_with(design, graph, &drawn).0
}

/// A rack and its pinion: how their teeth are drawn, and what of them is there on the finished parts.
pub(crate) struct Finished<'a> {
    pub(crate) mesh: Mesh<'a>,
    pub(crate) rack: RackFlanks,
    pub(crate) pinion: Flanks,
    /// Why a further part of the rack cannot be read.
    unread: Option<String>,
}

impl Finished<'_> {
    /// How far (rad) the pinion may stand off an even turn with the way of the carriage, with its axis up to `aside` mm from
    /// where it is drawn and `more` mm (along the pitch line) besides the play.
    pub(crate) fn off(&self, (aside, more): (f64, f64)) -> f64 {
        let (drive, sits) = (self.mesh.drive, &self.mesh.sits);
        // (Along the rack it turns the pinion by as much, away from it a flank gets `tan` of the pressure angle of that.)
        let aside = aside / drive.pressure_angle.cos();
        (0.5 * sits.backlash.max(0.0) + sits.phase.abs() + aside + more) / drive.pitch_radius()
    }
}

/// The teeth of the coupled `seat`, with the members' `handles` where `placements` has them; or why they cannot be read.
/// `drawn`: [`as_drawn`].
pub(crate) fn finished<'a>(
    (design, graph, drawn): (&'a Design, &AssemblyGraph, &SolveResult),
    seat: &RackSeat,
    (handles, placements): (&[Option<Handle>], &[Option<Transform>]),
    meshes: &mut Surfaces,
    backend: &mut impl GeometryBackend,
) -> Result<Finished<'a>, String> {
    const NO_PLACE: &str = "the rack or the pinion has no place in the assembly";
    let drive = design.rack_drives.get(seat.drive).ok_or(NO_PLACE)?;
    let (ties, on) = seat.tied().zip(members(seat)).ok_or(NO_PLACE)?;
    let others = also_racks(design, graph, drive, on[0].0);
    for m in on.iter().map(|o| o.0).chain(others.iter().copied()) {
        meshes
            .entry(m)
            .or_insert_with(|| super::meshing::surface(handles.get(m).copied().flatten(), backend));
    }
    let placed = |k: usize| {
        let at = drawn.placement(on[k].0).ok_or(NO_PLACE)?;
        Ok::<_, String>(at.compose(&on[k].1))
    };
    let pose = crate::mechanism::drive_pose(design, graph, drawn, seat, ties).ok();
    let sits = pose.and_then(|pose| crate::path_rail::drive_geometry(drive, &pose));
    let (sits, path, own) = (sits.ok_or(NO_PLACE)?, placed(0)?, placed(1)?);
    let read = |k: usize| {
        let at = placements.get(on[k].0).copied().flatten();
        match (meshes.get(&on[k].0), at) {
            (Some(Ok(mesh)), Some(at)) => Ok((mesh, at.compose(&on[k].1))),
            (Some(Err(why)), _) => Err(format!(
                "the finished part of the {} could not be read ({why}), so nobody knows whether its teeth are there",
                ["rack", "pinion"][k]
            )),
            _ => Err(NO_PLACE.into()),
        }
    };
    let ((track, track_at), (cog, cog_at)) = (read(0)?, read(1)?);
    let (Some(laid), Some(home)) = (Laid::of(drive), drive.frames.frame(ties.home)) else {
        return Err("the teeth of the rack cannot be laid out again".into());
    };
    let gear = Gear {
        shape: drive.gear,
        operand: drive.gear,
        form: drive.pinion(),
    };
    let others = others.iter().filter_map(|m| meshes.get(m));
    let mut racks = vec![track];
    racks.extend(others.clone().filter_map(|m| m.as_ref().ok()));
    Ok(Finished {
        rack: laid.finished(&racks, &track_at),
        pinion: Flanks::of(&gear, cog, &cog_at),
        unread: others.filter_map(|m| m.as_ref().err()).next().cloned(),
        mesh: Mesh {
            drive,
            laid,
            gear,
            local: path.compose(&home).inverse().compose(&own),
            home: ties.home,
            sits,
        },
    })
}

/// What the finished rack and pinion say of their teeth, and how far (mm) the pinion is off an even turn.
fn rack_teeth(
    design: &Design,
    (drive, ties): (&RackDrive, &RackTies),
    Finished {
        mesh,
        rack,
        pinion,
        unread,
    }: &Finished,
) -> (Status, Option<f64>, String, f64) {
    let unknown = |why: String| (Status::Indeterminate, None, why, 0.0);
    let rail = design.mech_joints.get(ties.rail);
    let form = rail.map_or("rail", |m| m.kind.form());
    let Some(range) = rail.and_then(|m| m.range) else {
        return unknown(format!(
            "nobody knows how far the pinion goes along the rack: give the `{form}` the range that it has"
        ));
    };
    // (In the coordinate of the rail, as its range is written.)
    let shown = |s: f64| {
        let at = crate::mechanism::shown_value(design, ties.rail, ties.way * (s - ties.home));
        (at * 1e3).round() / 1e3 + 0.0
    };
    let of = if ties.on_path { "s = " } else { "" };
    match mesh.held(way_of(ties, range), (pinion, [0.0; 2]), rack, AS_DRAWN) {
        Held::Whole { ratio, lag, uneven } => {
            let play = mesh.sits.backlash.max(0.0);
            let turn = (play / drive.pitch_radius()).to_degrees();
            let ends = [range.0, range.1]
                .map(|u| crate::mechanism::shown_value(design, ties.rail, u) + 0.0);
            // (A thousandth of a millimetre is less than flats and rounding do.)
            let bent = match uneven >= 0.001 {
                true => format!(
                    ". On the bends the flat teeth of the rack turn the pinion unevenly by themselves, by up to about {uneven:.3}mm"
                ),
                false => String::new(),
            };
            let said = format!(
                "the finished teeth hold each other over the whole way ({of}{:.2}mm to {:.2}mm of the `{form}`): contact \
                 ratio {ratio:.2}{}, {} teeth on the pinion, play {play:.3}mm (the pinion turns {turn:.2}° in it){bent}",
                ends[0],
                ends[1],
                super::meshing::lagging(lag, "the pinion", "less distance to the rack"),
                drive.teeth
            );
            let bent = if bent.is_empty() { 0.0 } else { uneven };
            (Status::Pass, Some(ratio), said, lag + bent)
        }
        Held::Unknown(why) => unknown(why.into()),
        Held::Loose(loose) => {
            if let Some(why) = unread {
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
                 {:.3}mm: {which}. The flanks that touch at one time have to share at least {:.3}mm of width, or the edge of a \
                 tooth has to push on up to the next pair, with the driven part at most {:.3}mm ({MOST_LAG} modules) behind; on \
                 the whole way {:.2} pairs of teeth touch on average (contact ratio)",
                ends[0],
                ends[1],
                loose.least,
                MOST_LAG * drive.module,
                loose.ratio
            );
            (Status::Fail, None, said, 0.0)
        }
    }
}
