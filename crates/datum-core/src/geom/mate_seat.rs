//! Where a bought part goes that a pocket or a channel is made for: by its mate face, wherever the
//! part stands in its file and whichever way it points there.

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
    let given = given.chain([&mate.start, &mate.depth]);
    if !given.copied().all(f64::is_finite) || (length - 1.0).abs() > NEAR {
        return Err("the axis of its mate face could not be measured".into());
    }
    let [low, high] = [mate.start, mate.start + mate.depth];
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
