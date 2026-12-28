//! What is between two rays that met material: whether the pin or the hub's wall is closed all round
//! there, and else how wide the wall's openings are. Asked of the exact geometry, over a whole stretch
//! of levels at once.
//!
//! Frames: `frame` is the pin's in the world, its `+Z` the axis; levels are along it from its origin.
//! Lengths in mm. `None` everywhere: not shown.

use super::body::Body;
use super::bore::placed;
use super::boxes_overlap;
use crate::assembly::Transform;
use crate::geom::{GeometryBackend, Handle};
use std::f64::consts::TAU;

/// How thick a ring of material is looked at.
const THIN_MM: f64 = 0.02;
/// The part of a ring's volume that may be missing: numbers, no opening.
const NOTHING: f64 = 1e-6;
/// How much of a stretch at either end may be left out, as a part of the ring's radius, where
/// the ring is not closed up to its very ends (an end that is not flat dips between two rays).
const ENDS: f64 = 0.01;
/// The rings asked for at most, for one pin and hub.
const MAX_ASKED: usize = 96;

/// A place round the axis: where its own axis is, and from which radius to which it reaches.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(super) struct Round {
    pub at: [f64; 2],
    pub from: f64,
    pub to: f64,
}

impl Round {
    /// A thin ring about the axis, inside the radius `r` or outside it.
    pub(super) fn inside(r: f64) -> Round {
        let from = r - THIN_MM.min(0.5 * r);
        Round {
            at: [0.0; 2],
            from,
            to: r,
        }
    }

    pub(super) fn outside(r: f64) -> Round {
        Round {
            at: [0.0; 2],
            from: r,
            to: r + THIN_MM,
        }
    }
}

/// The questions about one pin and hub. `end`: how far (mm) past the end of a stretch nothing is asked.
pub(super) struct Between<'a, B: GeometryBackend> {
    pub backend: &'a mut B,
    pub frame: Transform,
    pub end: f64,
    pub asked: usize,
}

impl<B: GeometryBackend> Between<'_, B> {
    /// The levels within `(lo, hi)` over which `round` is all material of `body`.
    pub(super) fn filled(
        &mut self,
        body: &Body,
        round: Round,
        (lo, hi): (f64, f64),
    ) -> Option<(f64, f64)> {
        let less = ENDS * round.to;
        [0.0, less].into_iter().find_map(|less| {
            let levels = (lo + less, hi - less);
            let (all, there) = self.part_of(body, round, levels)?;
            let (all, there) = (self.volume(all)?, self.volume(there?)?);
            (there >= all * (1.0 - NOTHING)).then_some(levels)
        })
    }

    /// The farthest a disc of `radius` round the axis can move sideways in the wall of `hub` from
    /// the radius `ring` on, where the disc is known only by points on its edge up to `gap` apart.
    ///
    /// No round post thicker than `gap` gets between two such points. Such posts stand in the wall
    /// at every angle but at its openings, where the last ones are half their thickness beside
    /// them: so the disc is held as in a ring of points with openings that much wider.
    pub(super) fn play_past_openings(
        &mut self,
        hub: &Body,
        ring: f64,
        levels: (f64, f64),
        (radius, gap): (f64, f64),
    ) -> Option<f64> {
        let post = 0.5 * gap + self.end;
        let round = Round {
            at: [0.0; 2],
            from: ring,
            to: ring + 2.0 * post,
        };
        let (all, there) = self.part_of(hub, round, levels)?;
        let there = there?;
        let rest = self.backend.cut(all, there).ok()?;
        let whole = self.volume(all)?;
        let sum = self.volume(there)? + self.volume(rest)?;
        if (sum - whole).abs() > NOTHING * whole {
            return None;
        }
        let mut openings = Vec::new();
        for piece in self.backend.solids_of(rest).ok()? {
            openings.push(self.opening(piece)?);
        }
        openings.sort_by(|a, b| a.0.total_cmp(&b.0));
        let middle = ring + post;
        let half = openings.iter().map(|o| o.1).fold(0.0, f64::max) + post;
        // (Between two openings there must be such a post, else they are one.)
        let beside = |o: &(f64, f64)| ((o.1 + post) / middle).asin();
        let next = openings.iter().cycle().skip(1);
        let mut pairs = openings.iter().zip(next).enumerate();
        let apart = pairs.all(|(k, (a, b))| {
            let round = if k + 1 == openings.len() { TAU } else { 0.0 };
            b.0 + round - a.0 >= beside(a) + beside(b)
        });
        apart
            .then(|| super::bore::play(middle, half, radius))
            .flatten()
    }

    /// The angle `piece` lies at, and half the width of the straight slot out from the axis that
    /// it lies in.
    fn opening(&mut self, piece: Handle) -> Option<(f64, f64)> {
        let c = self
            .frame
            .inverse()
            .apply(self.backend.centroid(piece).ok()?);
        let angle = c[1].atan2(c[0]);
        let (s, c) = angle.sin_cos();
        let turn = Transform {
            rot: [[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]],
            trans: [0.0; 3],
        };
        let home = self.frame.compose(&turn).inverse();
        let piece = placed(self.backend, piece, &home)?;
        let b = self.backend.measure_bbox_tight(piece).ok()?;
        (b.min[0] > 0.0).then(|| (angle, b.max[1].max(-b.min[1])))
    }

    /// `round` over the `levels`, and what of it is in `body` (`None`: nothing).
    fn part_of(
        &mut self,
        body: &Body,
        round: Round,
        (lo, hi): (f64, f64),
    ) -> Option<(Handle, Option<Handle>)> {
        let (lo, hi) = (lo + self.end, hi - self.end);
        self.asked += 1;
        if self.asked > MAX_ASKED || hi - lo <= self.end || round.to <= round.from {
            return None;
        }
        let mut all = self.backend.cylinder(2.0 * round.to, hi - lo).ok()?;
        if round.from > 0.0 {
            let hole = self.backend.cylinder(2.0 * round.from, hi - lo + 2.0);
            let hole = self.backend.translate(hole.ok()?, 0.0, 0.0, -1.0).ok()?;
            all = self.backend.cut(all, hole).ok()?;
        }
        let there = Transform::translation(round.at[0], round.at[1], lo);
        let all = placed(self.backend, all, &self.frame.compose(&there))?;
        let near = self.backend.measure_bbox(all).ok()?;
        let mut found = Vec::new();
        for &(part, ref b) in body.parts() {
            if boxes_overlap(b, &near) {
                found.push(self.backend.intersect(part, all).ok()?);
            }
        }
        let found = match found[..] {
            [] => None,
            [one] => Some(one),
            _ => Some(self.backend.fuse_many(&found).ok()?),
        };
        Some((all, found))
    }

    fn volume(&mut self, h: Handle) -> Option<f64> {
        self.backend.volume(h).ok()
    }
}
