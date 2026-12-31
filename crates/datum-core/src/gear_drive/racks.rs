//! Whether the finished pinion and the finished rack of a `rack_drive` have their teeth wherever the carriage goes, and what is
//! said of it. The question itself: [`crate::path_rail::teeth`].

use super::flanks::Flanks;
use super::lag::MOST_LAG;
use super::meshing::{Meshed, Surfaces, Teeth};
use super::Gear;
use crate::assembly::{AssemblyGraph, Transform};
use crate::discharge::Status;
use crate::geom::{GeometryBackend, Handle, TriMesh};
use crate::ir::Design;
use crate::path_rail::seat::RackTies;
use crate::path_rail::teeth::{also_racks, members, way_of, Held, Laid, Mesh, Short};
use crate::path_rail::{DriveGeometry, RackDrive};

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
            meshes.entry(m).or_insert_with(|| {
                super::meshing::surface(handles.get(m).copied().flatten(), backend)
            });
        }
        let placed = |k: usize| Some(drawn.placement(on[k].0)?.compose(&on[k].1));
        let pose = crate::mechanism::drive_pose(design, graph, &drawn, seat, ties).ok();
        let sits = pose.and_then(|pose| crate::path_rail::drive_geometry(drive, &pose));
        let (status, contact_ratio, detail, off) = match (sits, placed(0), placed(1)) {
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
                0.0,
            ),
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

/// The surface of a finished part, where it stands, and the frame of its teeth on it.
type Seen<'m> = (
    Option<&'m Result<TriMesh, String>>,
    Option<Transform>,
    Transform,
);

/// What the finished rack and pinion say of their teeth, and how far (mm) the pinion is off an even turn. `drawn`: where the rack's path and the gear stand as drawn;
/// `others`: further parts of the rack.
fn rack_teeth(
    design: &Design,
    (drive, ties, sits): (&RackDrive, &RackTies, DriveGeometry),
    drawn: [Transform; 2],
    (seen, others): ([Seen; 2], Vec<&Result<TriMesh, String>>),
) -> (Status, Option<f64>, String, f64) {
    let unknown = |why: String| (Status::Indeterminate, None, why, 0.0);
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
        Held::Whole { ratio, lag, uneven } => {
            let play = sits.backlash.max(0.0);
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
