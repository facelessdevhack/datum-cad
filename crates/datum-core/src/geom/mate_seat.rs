//! Where a bought part goes that a pocket or a channel is made for: by its mate face, wherever the
//! part stands in its file and whichever way it points there.

use super::brep::{BrepCurve, BrepDesc, BrepSurface};
use super::{BBox, GeometryBackend, Handle, MateMeasurement};
use crate::assembly::Transform;

/// Lengths (mm) that differ by less are equal: a file is rounded to about this.
const NEAR: f64 = 1e-4;
/// Below this (mm, rad) a part stands where it should: that is the rounding of the measurement.
const ROUNDING: f64 = 1e-9;

/// The motion that stands `part` on the `+Z` axis, the lower end of its mate face at z = 0. A part whose
/// mate face is upright stays the way up that its file has it. One that lies is stood up with the end
/// down that has less of the part beyond it: a head stays out of the pocket. An error says what the mate face
/// does not tell.
pub(super) fn standing<B: GeometryBackend>(
    backend: &mut B,
    part: Handle,
    mate: &MateMeasurement,
) -> Result<Transform, String> {
    if mate.depth <= 0.0 {
        return Err("its mate face is flat, so it has no axis to seat the part on".into());
    }
    let length = mate.axis_dir.iter().map(|v| v * v).sum::<f64>().sqrt();
    let given = mate.axis_dir.iter().chain(&mate.axis_loc);
    if !given.copied().all(f64::is_finite) || (length - 1.0).abs() > NEAR {
        return Err("the axis of its mate face could not be measured".into());
    }
    let [low, high] = ends(backend, part, mate)
        .ok_or("where its mate face begins and ends could not be measured")?;
    let end = |along: f64| -> [f64; 3] {
        std::array::from_fn(|i| mate.axis_loc[i] + along * mate.axis_dir[i])
    };
    // Stood up along `up`, with the point `foot` of the axis at the origin.
    let stood = |up: [f64; 3], foot: [f64; 3]| {
        let (x, y, z, angle) = crate::insertion::align_z_to(up);
        let turn = Transform::rotation(x, y, z, -angle).unwrap_or(Transform::IDENTITY);
        let back = Transform::translation(-foot[0], -foot[1], -foot[2]);
        turn.compose(&back)
    };
    let upright = mate.axis_dir[0].hypot(mate.axis_dir[1]) <= ROUNDING;
    let mut at = if upright {
        let (a, b) = (end(low), end(high));
        stood([0.0, 0.0, 1.0], if a[2] <= b[2] { a } else { b })
    } else {
        let down = mate.axis_dir.map(|v| -v);
        let ways = [stood(mate.axis_dir, end(low)), stood(down, end(high))];
        let below = |at: &Transform| beyond(backend, part, at, high - low);
        let [first, second] = ways.each_ref().map(below);
        ways[usize::from(second > first + NEAR)]
    };
    for v in &mut at.trans {
        if v.abs() <= ROUNDING {
            *v = 0.0;
        }
    }
    Ok(at)
}

/// How much farther the part goes on above its mate face, which is `height` high, than below it. Nothing
/// where that cannot be measured: then either way up is as good.
fn beyond<B: GeometryBackend>(backend: &mut B, part: Handle, at: &Transform, height: f64) -> f64 {
    let mark = backend.arena_mark();
    let turned = crate::mechanism::place(backend, part, at);
    let extent = turned.and_then(|h| backend.measure_bbox_tight(h));
    let _ = backend.arena_truncate(mark);
    extent.map_or(0.0, |BBox { min, max }| (max[2] - height) + min[2])
}

/// Where the mate face begins and ends along its axis, from [`MateMeasurement::axis_loc`].
fn ends<B: GeometryBackend>(
    backend: &mut B,
    part: Handle,
    mate: &MateMeasurement,
) -> Option<[f64; 2]> {
    let faces = backend.describe_brep(part).ok();
    if let Some(found) = faces.and_then(|faces| ends_in(&faces, mate)) {
        return Some(found);
    }
    // (A face elsewhere on the part that has no exact description is no reason not to know this one, if
    // that goes all the way round.)
    let mark = backend.arena_mark();
    let (x, y, z, angle) = crate::insertion::align_z_to(mate.axis_dir);
    let [dx, dy, dz] = mate.axis_loc.map(|v| -v);
    let turn = Transform::rotation(x, y, z, -angle)?;
    let on_axis = turn.compose(&Transform::translation(dx, dy, dz));
    let turned = crate::mechanism::place(backend, part, &on_axis).ok();
    let radius = mate.diameter / 2.0;
    let spans = turned.map_or_else(Vec::new, |h| {
        let walls = [false, true].map(|bore| backend.cylindrical_spans(h, radius, bore));
        walls.into_iter().flatten().flatten().collect()
    });
    let _ = backend.arena_truncate(mark);
    let fits = |s: &&super::CylindricalSpan| {
        let [low, high] = s.axial;
        (s.radius - radius).abs() <= NEAR
            && s.origin[0].hypot(s.origin[1]) <= NEAR
            && (high - low - mate.depth).abs() <= NEAR
    };
    let ends = spans.iter().filter(fits).map(|s| s.axial);
    ends.min_by(|a, b| a[0].total_cmp(&b[0]))
}

/// [`ends`] in the exact faces of the part: that of the walls round the axis which are as wide and as long as
/// the mate face, and of several the lowest one, as the mate face was chosen. A wall is as long as its corners
/// are apart, or ends in a slope whose highest point is no corner. Then its other end tells, if it is flat (a
/// circle).
fn ends_in(part: &BrepDesc, mate: &MateMeasurement) -> Option<[f64; 2]> {
    let from_loc = |p: &[f64; 3]| -> [f64; 3] { std::array::from_fn(|i| p[i] - mate.axis_loc[i]) };
    let along = |p: &[f64; 3]| -> f64 {
        let d = from_loc(p);
        (0..3).map(|i| d[i] * mate.axis_dir[i]).sum()
    };
    let off_axis = |p: &[f64; 3]| {
        let (d, t) = (from_loc(p), along(p));
        let off = (0..3).map(|i| (d[i] - t * mate.axis_dir[i]).powi(2));
        off.sum::<f64>().sqrt()
    };
    let is_round_it = |surface: &BrepSurface| match surface {
        BrepSurface::Cylinder { frame, radius } => {
            let further = std::array::from_fn(|i| frame.origin[i] + mate.depth * frame.z[i]);
            (2.0 * radius - mate.diameter).abs() <= NEAR
                && off_axis(&frame.origin) <= NEAR
                && off_axis(&further) <= NEAR
        }
        _ => false,
    };
    let walls = part.faces.iter().filter(|face| is_round_it(&face.surface));
    let reach = walls.filter_map(|face| {
        let coedges = face.loops.iter().flat_map(|l| &l.coedges);
        let edges = coedges.filter_map(|c| part.edges.get(c.edge));
        let corners = edges.flat_map(|e| [e.start, e.end]);
        let corners = corners.filter_map(|v| part.vertices.get(v));
        let (low, high) = corners.fold((f64::INFINITY, f64::NEG_INFINITY), |(low, high), v| {
            let t = along(&v.point);
            (low.min(t), high.max(t))
        });
        let is_flat = |at: f64| {
            let edges = face.loops.iter().flat_map(|l| &l.coedges);
            let mut edges = edges.filter_map(|c| part.edges.get(c.edge));
            edges.any(|e| {
                let is_level = |v: usize| {
                    let v = part.vertices.get(v);
                    v.is_some_and(|v| (along(&v.point) - at).abs() <= NEAR)
                };
                let is_round = match &e.curve {
                    Some(BrepCurve::Circle { radius, .. }) => {
                        (2.0 * radius - mate.diameter).abs() <= NEAR
                    }
                    _ => false,
                };
                is_round && is_level(e.start) && is_level(e.end)
            })
        };
        match high - low - mate.depth {
            off if off.abs() <= NEAR => Some([low, high]),
            off if off < 0.0 && is_flat(low) => Some([low, low + mate.depth]),
            off if off < 0.0 && is_flat(high) => Some([high - mate.depth, high]),
            _ => None,
        }
    });
    let middle = |[low, high]: &[f64; 2], axis: usize| {
        mate.axis_loc[axis] + (low + high) / 2.0 * mate.axis_dir[axis]
    };
    reach.min_by(|a, b| {
        let by = |axis| middle(a, axis).total_cmp(&middle(b, axis));
        by(2).then(by(1)).then(by(0))
    })
}
