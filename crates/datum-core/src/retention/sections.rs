//! How far a carriage captured in a groove stays captured, read over MANY of its sections.
//!
//! A plane certificate ([`super::groove`]) is a closed chain of sideways moves, each of which
//! pushes carriage material into guide material. Round every guide point `W` the chain uses two
//! spokes of the carriage. With the carriage moved by `t` along the axis, those moves still
//! collide when SOME section `u` of the carriage has both spokes whole and `W` is guide material
//! at `u + t`: it need not be the section the chain was found in, nor the same one for every `W`.
//! So the chain, one fixed curve round the carriage's place, is closed at every `t` at which each
//! of its guide points has such a section, and a carriage that starts inside a curve that stays
//! closed never gets out of it. That holds over an opening in the guide (two lips with a gap
//! between them) as long as the carriage reaches across it.
//!
//! Exact on both sides: the spokes of a section are read by rays in that section, the guide points
//! by rays along the axis. Sections in between are not used, so the range is under-read.

use super::body::Body;
use super::groove::Capture;
use super::{intersect_spans, merge_spans, spans_of, GROOVE_MARGIN_MM};
use crate::geom::GeometryBackend;

/// Sections spread evenly over the carriage.
const EVEN: usize = 24;
/// How far (mm) inside the ends of the carriage's stretches a section is read, and how many
/// stretches at most.
const END_MM: f64 = 0.01;
const STRETCHES: usize = 8;

/// The frame a groove is read in: the world point at axial position `u` and `(a, b)` across, the
/// directions of a fan, a fan's rays from such a point, and where the axial rays start.
pub(super) struct Frame<'a> {
    pub at: &'a dyn Fn(f64, [f64; 2]) -> [f64; 3],
    pub fan: &'a dyn Fn(f64, [f64; 2]) -> Vec<[f64; 6]>,
    pub dirs: &'a [[f64; 2]],
    pub z: [f64; 3],
    pub u0: f64,
}

/// A capture and the centre it was found from.
pub(super) struct Found {
    pub p: [f64; 2],
    pub cert: Capture,
}

/// How far the carriage may move `(against, along)` the axis from its place while the chain of
/// `found` stays closed. `ends`: the carriage's extent along the axis.
///
/// The chain goes round by all of its guide points: where one of two lips ends, so does it, though
/// the other lip may hold the carriage alone.
pub(super) fn reach(
    backend: &mut impl GeometryBackend,
    (guide, carriage): (&Body, &Body),
    found: &Found,
    ends: (f64, f64),
    frame: &Frame,
) -> Option<(f64, f64)> {
    let Found { p, cert } = found;
    let axial = |points: &[[f64; 2]]| -> Vec<[f64; 6]> {
        points
            .iter()
            .map(|q| {
                let s = (frame.at)(frame.u0, [p[0] + q[0], p[1] + q[1]]);
                [s[0], s[1], s[2], frame.z[0], frame.z[1], frame.z[2]]
            })
            .collect()
    };
    // The stretches of material along the axis through each point.
    let mut spent = 0;
    let mut stretches = |body: &Body, points: &[[f64; 2]], backend: &mut _| {
        let hits = body.hits(backend, &axial(points), &mut spent)?;
        let read = |t: Option<Vec<f64>>| -> Vec<(f64, f64)> {
            let t = t.filter(|t| t.len() % 2 == 0).unwrap_or_default();
            let spans = spans_of(&t).into_iter();
            merge_spans(spans.map(|(a, b)| (frame.u0 + a, frame.u0 + b)).collect())
        };
        Some(hits.into_iter().map(read).collect::<Vec<_>>())
    };
    let walls = stretches(guide, &cert.guide, backend)?;
    let whole = stretches(carriage, &cert.carriage, backend)?
        .into_iter()
        .reduce(|a, b| intersect_spans(&a, &b))?;
    let mut sections: Vec<f64> = (0..EVEN)
        .map(|k| ends.0 + (ends.1 - ends.0) * (k as f64 + 0.5) / EVEN as f64)
        .collect();
    for &(a, b) in whole.iter().take(STRETCHES) {
        let inset = END_MM.min(0.25 * (b - a));
        sections.extend([a + inset, b - inset]);
    }
    sections.retain(|u| u.is_finite());
    sections.sort_by(f64::total_cmp);
    sections.dedup();
    let rays: Vec<[f64; 6]> = sections.iter().flat_map(|&u| (frame.fan)(u, *p)).collect();
    let hits = carriage.hits(backend, &rays, &mut spent)?;
    let n = frame.dirs.len();
    // Whether section `s` of the carriage is material from the centre out past `l` along `d`. (The
    // spokes were cut back by the whole margin: half of it is left for round-off between sections.)
    let whole_spoke = |s: usize, (d, l): ([f64; 2], f64)| {
        let ray = frame.dirs.iter().position(|e| *e == d);
        let hit = ray.and_then(|k| hits.get(s * n + k)?.as_ref());
        hit.is_some_and(|t| t.len() % 2 == 1 && t[0] >= l + 0.5 * GROOVE_MARGIN_MM)
    };
    // The moves at which every guide point of the chain has such a section.
    let mut held: Option<Vec<(f64, f64)>> = None;
    for (wall, uses) in walls.iter().zip(&cert.uses) {
        let mut moves = Vec::new();
        for (s, u) in sections.iter().enumerate() {
            if uses.iter().all(|&spoke| whole_spoke(s, spoke)) {
                moves.extend(wall.iter().map(|&(a, b)| (a - u, b - u)));
            }
        }
        let moves = merge_spans(moves);
        held = Some(match held {
            None => moves,
            Some(h) => intersect_spans(&h, &moves),
        });
    }
    let (from, to) = held?.into_iter().find(|&(a, b)| a < 0.0 && 0.0 < b)?;
    Some((-from, to))
}
