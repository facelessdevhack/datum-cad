//! What a finished part has where the other gear of a pair is: its outline across the axis, over the width that both share.
//!
//! All material counts, whatever face it has: the outline is that of all sections one above the other, those of helical
//! teeth turned back to the one at `z = 0`.

use super::{Gear, ON_GEAR_MM};
use crate::assembly::Transform;
use crate::gear::roll::{on_line, Outline, Side};
use crate::geom::TriMesh;
use std::f64::consts::TAU;

/// Where a mate can be, in the frame of the gear (mm).
#[derive(Clone, Copy, Debug)]
pub(crate) struct Room {
    pub(crate) heights: [f64; 2],
    pub(crate) radii: [f64; 2],
}

/// A corner of a triangle: on the outline that its section is a turned and smaller copy of, its height, and where it is.
pub(crate) type Corner = [f64; 5];

/// The outline of the finished part's `mesh`, in which the gear's own frame is `at`.
pub(crate) fn outline(gear: &Gear, mesh: &TriMesh, at: &Transform, room: &Room) -> Outline {
    let own = at.inverse();
    let corner = |p: &[f64; 3]| -> Corner {
        let [x, y, z] = own.apply(*p);
        let section = gear.section(z);
        let (sin, cos) = section.turn.sin_cos();
        let [u, v] = [cos * x + sin * y, cos * y - sin * x].map(|v| v / section.scale);
        [u, v, z, x, y]
    };
    let corners: Vec<Corner> = mesh.positions.iter().map(corner).collect();
    // (What only touches the room from above or below is not in it.)
    let heights = [room.heights[0] + ON_GEAR_MM, room.heights[1] - ON_GEAR_MM];
    let teeth = gear.teeth.max(1) as usize;
    let pitch = TAU / teeth as f64;
    let mut sides: Vec<Vec<Side>> = vec![Vec::new(); teeth];
    // How far material reaches on each tooth: the points of twisted teeth are not where their outline is.
    let mut tips = vec![room.radii[usize::from(gear.ring)]; teeth];
    for tri in &mesh.tris {
        let shape = between(tri.map(|k| corners[k as usize]), heights);
        for edge in edges(&shape, room.radii, gear.ring) {
            let numbers = edge.angles.map(|x| (x / pitch).round() as i64);
            for k in numbers[0]..=numbers[1] {
                let tooth = k.rem_euclid(teeth as i64) as usize;
                let Some(side) = edge.side_of(k as f64 * pitch, pitch) else {
                    continue;
                };
                sides[tooth].push(side);
                tips[tooth] = match gear.ring {
                    true => tips[tooth].min(edge.tip),
                    false => tips[tooth].max(edge.tip),
                };
            }
        }
    }
    Outline::around(sides, &tips, room.radii, gear.ring)
}

/// An edge of a section across the axis.
pub(crate) struct Edge {
    ends: [[f64; 2]; 2],
    /// Where it begins and ends (rad), the way the gear turns.
    angles: [f64; 2],
    /// How far material reaches there, in a ring how far in.
    pub(crate) tip: f64,
}

/// The edges of a section that reach into the `radii`.
pub(crate) fn edges(
    shape: &[Corner],
    radii: [f64; 2],
    ring: bool,
) -> impl Iterator<Item = Edge> + '_ {
    let edge = move |(k, p): (usize, &Corner)| {
        let q = &shape[(k + 1) % shape.len()];
        let there = |x: usize| ([p[x], p[x + 1]], [q[x], q[x + 1]]);
        let ((a, b), (from, to)) = (there(0), there(3));
        let near = nearest(from, to);
        let far = from[0].hypot(from[1]).max(to[0].hypot(to[1]));
        if far < radii[0] || near > radii[1] {
            return None;
        }
        let turn = (a[0] * b[1] - a[1] * b[0]).atan2(a[0] * b[0] + a[1] * b[1]);
        if turn.abs() < 1e-12 {
            return None;
        }
        let (a, b) = if turn > 0.0 { (a, b) } else { (b, a) };
        let from = a[1].atan2(a[0]);
        Some(Edge {
            ends: [a, b],
            angles: [from, from + turn.abs()],
            tip: if ring { near } else { far },
        })
    };
    shape.iter().enumerate().filter_map(edge)
}

impl Edge {
    /// What of it belongs to the tooth whose middle is at the angle `back`.
    pub(crate) fn side_of(&self, back: f64, pitch: f64) -> Option<Side> {
        let ([a, b], [from, to]) = (self.ends, self.angles);
        let span = [from.max(back - 0.5 * pitch), to.min(back + 0.5 * pitch)];
        (span[1] - span[0] >= 1e-12).then(|| on_line(a, b, span, back))
    }
}

/// The least distance of the line from `p` to `q` from the axis.
fn nearest(p: [f64; 2], q: [f64; 2]) -> f64 {
    let d = [q[0] - p[0], q[1] - p[1]];
    let long = (d[0] * d[0] + d[1] * d[1]).max(f64::MIN_POSITIVE);
    let t = (-(p[0] * d[0] + p[1] * d[1]) / long).clamp(0.0, 1.0);
    (p[0] + t * d[0]).hypot(p[1] + t * d[1])
}

/// What of a triangle lies between two heights.
pub(crate) fn between(tri: [Corner; 3], [lo, hi]: [f64; 2]) -> Vec<Corner> {
    let mut shape = tri.to_vec();
    for (bound, keep) in [(lo, 1.0), (hi, -1.0)] {
        let depth = |p: &Corner| keep * (p[2] - bound);
        let mut kept = Vec::with_capacity(shape.len() + 1);
        for (k, p) in shape.iter().enumerate() {
            let q = &shape[(k + 1) % shape.len()];
            let (at_p, at_q) = (depth(p), depth(q));
            if at_p >= 0.0 {
                kept.push(*p);
            }
            if (at_p > 0.0 && at_q < 0.0) || (at_p < 0.0 && at_q > 0.0) {
                let t = at_p / (at_p - at_q);
                kept.push(std::array::from_fn(|i| p[i] + t * (q[i] - p[i])));
            }
        }
        shape = kept;
    }
    shape
}
