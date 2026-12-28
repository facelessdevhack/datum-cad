//! Whether a stop is in the way at EVERY angle and at EVERY place a part can be in.
//!
//! A part that slides off its pin / guide can turn on it, and the play lets it move to the side.
//! It cannot get past a place `s` of its slide where it runs into the other body however it is
//! turned and wherever in its play it is: that is a wall. One such place before the guide ends
//! holds the part. A place where only most angles are shut is none: the part turns to a free one
//! and slides by. The pin is a part of the other body, so a move to the side that the pin does not
//! allow needs no stop.
//!
//! **The rule.** Seen along the axis, at one level, the part and the stop are two flat regions.
//! They meet if one point lies in both. Turned about the axis, a point of the part runs along a
//! circle; the circle's arcs in the part and in the stop ([`Outline::arcs`]) say at once at which
//! angles some point of it lies in both. So one circle settles a whole range of angles, and what is
//! round about the axis, on either side, all of them. Moved to the side by up to `e`, a point that
//! has `e` of material round it (half in the part, half in the stop) still lies in both, so one place
//! settles all those within `e` of it. What is not settled is halved, each place with the angles
//! that are still open there ([`shut`]).
//!
//! Only what is shown counts: the outlines are under-read, and a question that takes too long
//! ([`MAX_WORK`]) stays open.

use super::plan_view::{Arc, Outline, Point, Solid};
use std::f64::consts::TAU;

/// Bodies that lie in each other by less than this (mm) are a tight fit, no stop.
const LEAST_MM: f64 = 0.02;
/// The smallest stretch (mm) of the play that is looked at by itself.
const FINE_MM: f64 = 4e-3;
/// How often one place is looked at again for the angles that are still open.
const TRIES: usize = 64;
/// How many of the points that settled something are tried first at the next place, and how much of
/// what is needed one of them must have round it to be good enough for the next smaller stretch.
const KNOWN: usize = 12;
const NEARLY: f64 = 0.35;
/// The most levels looked at for one place of the slide, and the least height (mm) of one.
const LEVELS: usize = 14;
const LEVEL_MM: f64 = 4e-3;
/// The most places of a slide, how far (mm) apart they are at least where nothing changes between.
const PLACES: usize = 48;
const APART_MM: f64 = 1.0;
/// The most pieces of outline looked at for one slide.
pub(super) const MAX_WORK: usize = 50_000_000;

/// The two bodies in the frame of the axis: the part that slides, along `+z` (`up` = 1) or against
/// it (-1), and what may stop it.
pub(super) struct Pair {
    pub moving: Vec<Solid>,
    pub still: Vec<Solid>,
    pub up: f64,
}

/// What a place of the slide is.
#[derive(Clone, Debug, PartialEq)]
pub(super) enum Place {
    /// A wall; the parts that make it where the part is not moved to the side.
    Shut(Vec<usize>),
    /// Turned by the first (rad) and moved aside by so much (mm) nothing is seen in its way.
    Free(f64, Point),
    /// Neither is shown.
    Open,
}

/// A level at which both bodies have material.
pub(super) struct Layer {
    moving: Vec<Outline>,
    still: Vec<(usize, Outline)>,
}

/// A point that lies in both bodies, for so much (mm) all round.
#[derive(Clone, Copy)]
struct Common {
    layer: usize,
    /// Of the moving and of the still outlines.
    of: (usize, usize),
    at: Point,
    depth: f64,
}

fn turned([x, y]: Point, by: f64) -> Point {
    let (s, c) = by.sin_cos();
    [x * c - y * s, x * s + y * c]
}

/// `open` without the angles `(from, to)`, a full turn on or back.
fn without(open: &[Arc], (from, to): Arc) -> Vec<Arc> {
    if to - from >= TAU {
        return Vec::new();
    }
    let mut left = open.to_vec();
    let reach = open.iter().map(|a| (a.0.min(from), a.1.max(to)));
    let (lo, hi) = reach.fold((from, to), |r, a| (r.0.min(a.0), r.1.max(a.1)));
    let first = ((lo - to) / TAU).floor() as i64;
    let last = ((hi - from) / TAU).ceil() as i64;
    for k in first..=last {
        let (a, b) = (from + TAU * k as f64, to + TAU * k as f64);
        left = left
            .into_iter()
            .flat_map(|(x, y)| {
                if b < x || a > y {
                    return vec![(x, y)];
                }
                let mut rest = Vec::new();
                if a > x {
                    rest.push((x, a));
                }
                if b < y {
                    rest.push((b, y));
                }
                rest
            })
            .collect();
    }
    left
}

impl Pair {
    /// The places of the slide `from..=to` (mm) worth looking at, those from `met` on first: between
    /// two of them where faces of the two pass each other nothing changes for bodies of straight walls.
    pub(super) fn places(&self, (from, to): (f64, f64), met: f64) -> Vec<f64> {
        let levels = |side: &[Solid]| -> Vec<f64> {
            let all = side.iter().flat_map(|s| s.levels.iter().copied());
            all.chain(side.iter().flat_map(|s| [s.span.0, s.span.1]))
                .filter(|u| u.is_finite())
                .collect()
        };
        let (own, other) = (levels(&self.moving), levels(&self.still));
        let mut at: Vec<f64> = own
            .iter()
            .flat_map(|c| other.iter().map(move |e| (e - c) * self.up))
            .filter(|s| (from..=to).contains(s))
            .collect();
        at.extend([from, to]);
        at.sort_by(f64::total_cmp);
        let mut out = within(&at, PLACES);
        let order = |s: &f64| {
            if *s < met {
                (true, met - s)
            } else {
                (false, s - met)
            }
        };
        out.sort_by(|a, b| {
            let (a, b) = (order(a), order(b));
            a.0.cmp(&b.0).then(a.1.total_cmp(&b.1))
        });
        out
    }

    /// How far (mm) from the axis the two can meet when the part moves aside by up to `play`: what
    /// lies farther out in either is not looked at.
    fn keep(&self, play: f64) -> f64 {
        let reach = |side: &[Solid]| side.iter().map(|s| s.reach).fold(0.0, f64::max);
        reach(&self.moving).min(reach(&self.still)) + 4.0 * play + 1.0
    }

    /// The levels at which both have material once the part has slid `s`.
    fn layers(&self, s: f64, keep: f64) -> Vec<Layer> {
        let by = s * self.up;
        let span = |side: &[Solid], by: f64| {
            let ends = side.iter().map(|s| (s.span.0 + by, s.span.1 + by));
            ends.fold((f64::INFINITY, f64::NEG_INFINITY), |r, e| {
                (r.0.min(e.0), r.1.max(e.1))
            })
        };
        let (own, other) = (span(&self.moving, by), span(&self.still, 0.0));
        let (lo, hi) = (own.0.max(other.0), own.1.min(other.1));
        let mut at = vec![lo, hi];
        for (side, by) in [(&self.moving, by), (&self.still, 0.0)] {
            let levels = side.iter().flat_map(|s| {
                let ends = [s.span.0, s.span.1];
                s.levels.iter().copied().chain(ends)
            });
            at.extend(levels.map(|u| u + by).filter(|u| lo < *u && *u < hi));
        }
        at.sort_by(f64::total_cmp);
        let mut layers = Vec::new();
        for u in within(&at, LEVELS) {
            let moving: Vec<Outline> = self
                .moving
                .iter()
                .filter_map(|s| s.at(u - by, keep))
                .collect();
            if moving.is_empty() {
                continue;
            }
            let still = self.still.iter();
            let still: Vec<(usize, Outline)> = still
                .filter_map(|s| Some((s.member, s.at(u, keep)?)))
                .collect();
            if !still.is_empty() {
                layers.push(Layer { moving, still });
            }
        }
        layers
    }

    /// Whether the slide is shut at `s` for a part turned by any of `turns` and moved to the side by
    /// up to `play`. `work` counts what has been looked at.
    pub(super) fn at(&self, s: f64, turns: &[Arc], play: f64, work: &mut usize) -> Place {
        let stops: Vec<usize> = self.still.iter().map(|s| s.member).collect();
        self.shut_by(&stops, s, (turns, play), work)
    }

    /// Whether the part `stop` alone is in the way at `s` at each of `turns` of a part that is not
    /// moved to the side.
    pub(super) fn alone(&self, stop: usize, s: f64, turns: &[Arc], work: &mut usize) -> bool {
        matches!(self.shut_by(&[stop], s, (turns, 0.0), work), Place::Shut(by) if !by.is_empty())
    }

    fn shut_by(
        &self,
        stops: &[usize],
        s: f64,
        (turns, play): (&[Arc], f64),
        work: &mut usize,
    ) -> Place {
        let layers = self.layers(s, self.keep(play));
        let mut look = Look {
            layers: &layers,
            stops,
            known: Vec::new(),
            work,
        };
        look.shut(turns, play)
    }

    /// The levels of both that pass each other somewhere on the slide `from..=to` (mm): what a part
    /// that slides all that way must be clear of.
    pub(super) fn passing(&self, from: f64, to: f64) -> Vec<Layer> {
        let levels = |side: &[Solid]| -> Vec<f64> {
            let mut at: Vec<f64> = (side.iter())
                .flat_map(|s| s.levels.iter().copied().chain([s.span.0, s.span.1]))
                .filter(|u| u.is_finite())
                .collect();
            at.sort_by(f64::total_cmp);
            within(&at, LEVELS)
        };
        let keep = self.keep(0.0);
        let mut out = Vec::new();
        for c in levels(&self.moving) {
            let moving =
                || -> Vec<Outline> { self.moving.iter().filter_map(|s| s.at(c, keep)).collect() };
            for e in levels(&self.still) {
                if !(from..=to).contains(&((e - c) * self.up)) {
                    continue;
                }
                let still = self.still.iter();
                let still: Vec<(usize, Outline)> = still
                    .filter_map(|s| Some((s.member, s.at(e, keep)?)))
                    .collect();
                if !still.is_empty() {
                    out.push(Layer {
                        moving: moving(),
                        still,
                    });
                }
            }
        }
        out
    }
}

/// Whether a part turned by `turn` that is not moved aside is seen to lie in a stop in any of the
/// `layers`.
pub(super) fn meets(layers: &[Layer], turn: f64, work: &mut usize) -> bool {
    layers.iter().any(|layer| {
        layer.moving.iter().any(|part| {
            layer.still.iter().any(|(_, stop)| {
                let into = |marks: &[Point], by: f64, other: &Outline, work: &mut usize| {
                    marks.iter().any(|p| {
                        let p = turned(*p, by);
                        let near = p[0].hypot(p[1]) <= other.reach;
                        *work += if near { other.few() } else { 0 };
                        near && other.depth(p) > LEAST_MM
                    })
                };
                into(&part.marks, turn, stop, work) || into(&stop.marks, -turn, part, work)
            })
        })
    })
}

/// Middles of the stretches between the sorted `ends`, of the longest ones first, no more than
/// `most`; a long one has several.
fn within(ends: &[f64], most: usize) -> Vec<f64> {
    let mut gaps: Vec<(f64, f64)> = ends.windows(2).map(|w| (w[0], w[1])).collect();
    gaps.retain(|g| g.1 - g.0 > LEVEL_MM);
    gaps.sort_by(|p, q| {
        (q.1 - q.0)
            .total_cmp(&(p.1 - p.0))
            .then(p.0.total_cmp(&q.0))
    });
    gaps.truncate(most);
    let spare = (most / gaps.len().max(1)).clamp(1, 5);
    let parts = |&(a, b): &(f64, f64)| {
        let n = (((b - a) / APART_MM).ceil() as usize).clamp(1, spare);
        (0..n).map(move |k| a + (b - a) * (k as f64 + 0.5) / n as f64)
    };
    gaps.iter().flat_map(parts).collect()
}

/// One place of the slide.
struct Look<'a> {
    layers: &'a [Layer],
    /// The parts of the still body, in the order they are asked.
    stops: &'a [usize],
    /// Points that settled something, the last one first.
    known: Vec<Common>,
    work: &'a mut usize,
}

/// A square of places: its middle, half its side, and the angles still open there.
struct Square {
    middle: Point,
    half: f64,
    open: Vec<Arc>,
}

impl Look<'_> {
    fn shut(&mut self, turns: &[Arc], play: f64) -> Place {
        let mut by: Vec<usize> = Vec::new();
        let mut left = vec![Square {
            middle: [0.0; 2],
            half: play,
            open: turns.to_vec(),
        }];
        while let Some(Square { middle, half, open }) = left.pop() {
            let far = middle[0].hypot(middle[1]);
            let round = half * std::f64::consts::SQRT_2;
            // (Its nearest place to the middle.)
            let off = middle.map(|v| (v.abs() - half).max(0.0));
            if off[0].hypot(off[1]) > play {
                continue;
            }
            let mut found = Vec::new();
            let (open, free) = self.settle(middle, round, open, &mut found);
            // (A free angle seen beside the play is none of the part's.)
            if let Some(turn) = free.filter(|_| far <= play) {
                return Place::Free(turn, middle);
            }
            if off == [0.0; 2] {
                by.extend(&found);
            }
            if open.is_empty() {
                continue;
            }
            if half < FINE_MM || *self.work > MAX_WORK {
                return Place::Open;
            }
            let h = 0.5 * half;
            for (x, y) in [(1.0, 1.0), (-1.0, 1.0), (-1.0, -1.0), (1.0, -1.0)] {
                left.push(Square {
                    middle: [middle[0] + x * h, middle[1] + y * h],
                    half: h,
                    open: open.clone(),
                });
            }
        }
        by.sort_unstable();
        by.dedup();
        Place::Shut(by)
    }

    /// What of `open` is left at the places within `round` of `aside`; the parts that shut the rest
    /// go to `by`. With the first angle at which nothing at all is seen in the way at `aside`.
    fn settle(
        &mut self,
        aside: Point,
        round: f64,
        mut open: Vec<Arc>,
        by: &mut Vec<usize>,
    ) -> (Vec<Arc>, Option<f64>) {
        for known in self.known.clone() {
            if open.is_empty() {
                return (open, None);
            }
            self.shuts(&known, aside, round, &mut open, by);
        }
        let need = round.max(LEAST_MM);
        for _ in 0..TRIES {
            let widest = open
                .iter()
                .copied()
                .max_by(|a, b| (a.1 - a.0).total_cmp(&(b.1 - b.0)));
            let Some((from, to)) = widest else { break };
            let turn = 0.5 * (from + to);
            let Some(common) = self.common(turn, aside, need) else {
                return (open, Some(turn));
            };
            // (What is too little here may do for a smaller stretch.)
            self.known.insert(0, common);
            self.known.truncate(KNOWN);
            if common.depth < 0.6 * need || !self.shuts(&common, aside, round, &mut open, by) {
                break;
            }
        }
        (open, None)
    }

    /// Takes from `open` the angles at which the circle through `common` lies in both bodies
    /// for all places within `round` of `aside`. Whether it took any.
    fn shuts(
        &mut self,
        common: &Common,
        aside: Point,
        round: f64,
        open: &mut Vec<Arc>,
        by: &mut Vec<usize>,
    ) -> bool {
        let layer = &self.layers[common.layer];
        let part = &layer.moving[common.of.0];
        let (member, stop) = &layer.still[common.of.1];
        *self.work += part.size() + stop.size();
        let r = (common.at[0] - aside[0]).hypot(common.at[1] - aside[1]);
        let margin = 0.5 * round.max(LEAST_MM);
        let before = open.clone();
        let there = stop.arcs(aside, r, margin);
        if there.is_empty() {
            return false;
        }
        for (a0, a1) in part.arcs([0.0; 2], r, margin) {
            for &(b0, b1) in &there {
                // (All of a circle meets any point of it.)
                let all = a1 - a0 >= TAU || b1 - b0 >= TAU;
                let turns = if all { (0.0, TAU) } else { (b0 - a1, b1 - a0) };
                *open = without(open, turns);
            }
        }
        let took = *open != before;
        if took {
            by.push(*member);
        }
        took
    }

    /// The point deepest in both bodies, the part turned by `turn` and moved by `aside`, or the
    /// first one found with `enough` round it.
    fn common(&mut self, turn: f64, aside: Point, enough: f64) -> Option<Common> {
        let mut best: Option<Common> = None;
        let back = |p: Point| turned([p[0] - aside[0], p[1] - aside[1]], -turn);
        // What settled something before is often not far; what is too little here, but not by much,
        // does for a smaller stretch, and that is found faster than something better.
        let pair = |known: &Common| {
            let layer = &self.layers[known.layer];
            (&layer.moving[known.of.0], &layer.still[known.of.1].1)
        };
        let good = if enough > LEAST_MM {
            NEARLY * enough
        } else {
            enough
        };
        let mut near: Vec<(f64, Common)> = Vec::new();
        for known in &self.known {
            let (part, stop) = pair(known);
            *self.work += part.few() + stop.few();
            near.push((part.depth(back(known.at)).min(stop.depth(known.at)), *known));
        }
        near.sort_by(|p, q| q.0.total_cmp(&p.0));
        for (_, known) in near.iter().take(2) {
            let (part, stop) = pair(known);
            let both = |p: Point| part.depth(back(p)).min(stop.depth(p));
            let (depth, at, looks) = climb(&both, known.at, enough, enough);
            *self.work += looks * (part.few() + stop.few());
            if depth > best.map_or(0.0, |b| b.depth) {
                best = Some(Common {
                    at,
                    depth,
                    ..*known
                });
            }
            if depth >= good {
                return best;
            }
        }
        // Stop by stop: the first one is the one the part runs into first, and the one to name.
        for &member in self.stops {
            for (layer, both) in self.layers.iter().enumerate() {
                let of = both.still.iter().position(|(m, _)| *m == member);
                let Some((k, stop)) = of.map(|k| (k, &both.still[k].1)) else {
                    continue;
                };
                for (i, part) in both.moving.iter().enumerate() {
                    let (work, better) = scan((part, stop), (turn, aside), enough);
                    *self.work += work;
                    let known = best.map_or(0.0, |b| b.depth);
                    if let Some((depth, at)) = better.filter(|b| b.0 > known) {
                        let of = (i, k);
                        best = Some(Common {
                            layer,
                            of,
                            at,
                            depth,
                        });
                        if depth >= enough {
                            return best;
                        }
                    }
                }
            }
        }
        best
    }
}

/// The point deepest in both outlines, the part turned and moved aside, or the first one found with
/// `enough` round it; and how much was looked at for it. They meet only where the outline of one
/// lies in the other.
fn scan(
    (part, stop): (&Outline, &Outline),
    (turn, aside): (f64, Point),
    enough: f64,
) -> (usize, Option<(f64, Point)>) {
    let there = |p: Point| {
        let q = turned(p, turn);
        [q[0] + aside[0], q[1] + aside[1]]
    };
    let back = |p: Point| turned([p[0] - aside[0], p[1] - aside[1]], -turn);
    let both = |p: Point| part.depth(back(p)).min(stop.depth(p));
    let mut work = 0;
    let mut best: Option<(f64, Point)> = None;
    let mut try_from = |start: Point, deep: f64, work: &mut usize| {
        let (depth, at, looks) = climb(&both, start, deep, enough);
        *work += looks * (part.few() + stop.few());
        if depth > best.map_or(0.0, |b| b.0) {
            best = Some((depth, at));
        }
        depth >= enough
    };
    let mut starts: Vec<(f64, Point)> = Vec::new();
    let mut done = false;
    for p in part.marks.iter().map(|p| there(*p)) {
        if !done && p[0].hypot(p[1]) <= stop.reach {
            work += stop.few();
            let deep = stop.depth(p);
            starts.push((deep, p));
            // (One this deep has mostly enough of both beside it.)
            done = deep > 1.5 * enough && try_from(p, deep, &mut work);
        }
    }
    for p in &stop.marks {
        let own = back(*p);
        if !done && own[0].hypot(own[1]) <= part.reach {
            work += part.few();
            let deep = part.depth(own);
            starts.push((deep, *p));
            done = deep > 1.5 * enough && try_from(*p, deep, &mut work);
        }
    }
    if !done {
        starts.retain(|s| s.0 > 0.0);
        starts.sort_by(|p, q| q.0.total_cmp(&p.0));
        for (deep, start) in spread(&starts) {
            if try_from(start, deep, &mut work) {
                break;
            }
        }
    }
    (work, best)
}

/// A few of the `starts` (the deepest first), each as far from the others as it is deep.
fn spread(starts: &[(f64, Point)]) -> Vec<(f64, Point)> {
    let mut out: Vec<(f64, Point)> = Vec::new();
    for &(deep, p) in starts {
        let apart = |q: &(f64, Point)| (q.1[0] - p[0]).hypot(q.1[1] - p[1]) > deep;
        if out.iter().all(apart) {
            out.push((deep, p));
        }
        if out.len() == 4 {
            break;
        }
    }
    out
}

/// From `start` uphill to where `depth` is largest, or `enough`; and how often it looked.
fn climb(
    depth: &dyn Fn(Point) -> f64,
    start: Point,
    first: f64,
    enough: f64,
) -> (f64, Point, usize) {
    let (mut best, mut at) = (depth(start), start);
    let (mut step, mut looks) = (0.5 * first, 1);
    while best < enough && step > 0.02 * first.min(enough) && looks < 100 {
        let mut moved = false;
        for k in 0..8 {
            let (s, c) = (std::f64::consts::FRAC_PI_4 * f64::from(k)).sin_cos();
            let p = [at[0] + step * c, at[1] + step * s];
            let d = depth(p);
            looks += 1;
            if d > best {
                (best, at, moved) = (d, p, true);
            }
        }
        if !moved {
            step *= 0.5;
        }
    }
    (best, at, looks)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::assembly::Transform;
    use crate::collide::{CollisionMesh, MeshInstance};
    use std::sync::Arc as Shared;

    /// The upright prism between the rings of points `outer` and `inner` (as many, anticlockwise).
    fn tube(outer: &[Point], inner: &[Point], (from, to): (f64, f64)) -> Solid {
        let n = outer.len() as u32;
        let mut at = Vec::new();
        for (ring, z) in [(outer, from), (outer, to), (inner, from), (inner, to)] {
            at.extend(ring.iter().map(|p| [p[0], p[1], z]));
        }
        let mut faces = Vec::new();
        for k in 0..n {
            let next = (k + 1) % n;
            let mut side = |a: u32, b: u32, c: u32, d: u32| {
                faces.push([a, b, c]);
                faces.push([a, c, d]);
            };
            side(k, next, n + next, n + k);
            side(2 * n + next, 2 * n + k, 3 * n + k, 3 * n + next);
            side(n + k, n + next, 3 * n + next, 3 * n + k);
            side(next, k, 2 * n + k, 2 * n + next);
        }
        let mesh = CollisionMesh::new(&at, &faces, 1e-3).expect("closed");
        let mesh = MeshInstance {
            mesh: Shared::new(mesh),
            pose: Transform::IDENTITY,
        };
        Solid::read(1, &mesh, &Transform::IDENTITY)
    }

    fn ring(r: f64) -> Vec<Point> {
        (0..96)
            .map(|k| turned([r, 0.0], TAU * f64::from(k) / 96.0))
            .collect()
    }

    /// A bar `wide` across from `from` to `to` mm along the direction `angle`.
    fn bar((from, to): (f64, f64), wide: f64, angle: f64, span: (f64, f64)) -> Solid {
        let (h, m) = (0.5 * wide, 0.5 * (from + to));
        let corners = [(from, -h), (to, -h), (to, h), (from, h)];
        // (A hair of a hole: the prism is a tube.)
        let hole = [(-1e-3, -1e-3), (1e-3, -1e-3), (1e-3, 1e-3), (-1e-3, 1e-3)];
        let corners = corners.map(|(x, y)| turned([x, y], angle));
        tube(
            &corners,
            &hole.map(|(x, y)| turned([m + x, y], angle)),
            span,
        )
    }

    fn random(seed: &mut u64, lo: f64, hi: f64) -> f64 {
        *seed = seed
            .wrapping_mul(6364136223846793005)
            .wrapping_add(1442695040888963407);
        lo + (hi - lo) * ((*seed >> 33) as f64 / f64::from(1u32 << 31))
    }

    // Value: protects=a way past a stop is found wherever it lies and however narrow: a tab from any
    // side that reaches over a round flange by less than the play of its pin does not hold it, one that
    // reaches farther does, at every angle; fails_when=the play counts only from some size on (a
    // false pass), only a few places in it are tried, or a stop farther in than the play is refused;
    // why_new=the play of an ordinary fit was not looked at; seam=none; no_claim=a tab that reaches
    // over it by 0 to 0.1 mm more than the play
    #[test]
    fn a_tab_holds_a_flange_exactly_when_it_reaches_farther_than_the_play() {
        let mut seed = 1u64;
        for _ in 0..150 {
            let play = random(&mut seed, 0.05, 1.5);
            let over = random(&mut seed, 0.0, 2.0 * play + 0.3);
            let room = play + random(&mut seed, 0.0, 1.0);
            let (wide, angle) = (random(&mut seed, 2.0, 9.0), random(&mut seed, 0.0, TAU));
            let bore = 4.0;
            let pair = Pair {
                moving: vec![tube(&ring(10.0), &ring(bore), (0.0, 5.0))],
                still: vec![
                    bar((10.0 - over, 20.0), wide, angle, (7.0, 9.0)),
                    tube(&ring(bore - play), &ring(1.0), (-1.0, 9.0)),
                ],
                up: 1.0,
            };
            let what = format!("over {over} play {play} room {room} wide {wide} at {angle}");
            let mut work = 0;
            let places = pair.places((1.0, 6.0), 2.0);
            let shut =
                |s: &f64| matches!(pair.at(*s, &[(0.0, TAU)], room, &mut work), Place::Shut(_));
            let held = places.iter().any(shut);
            // (The flange has 96 sides: it is up to 0.006 mm less wide, and so is the pin.)
            assert!(!held || over > play - 0.02, "falsely held: {what}");
            assert!(held || over < play + 0.1, "not held: {what}");
        }
    }

    // Value: protects=a part whose turn is asked for is held only if every one of those angles is
    // shut: the angles an arm meets a tab at are read as plan geometry says, to a tenth of a degree;
    // fails_when=angles are only tried (a gap between two of them is missed), or added up wrongly
    // over a full turn; why_new=nothing turned a part before; seam=none; no_claim=none
    #[test]
    fn an_arm_is_held_exactly_over_the_angles_the_tab_covers() {
        let mut seed = 7u64;
        for _ in 0..60 {
            let (at, long) = (random(&mut seed, 0.0, TAU), random(&mut seed, 12.0, 18.0));
            let (inner, wide, arm) = (
                random(&mut seed, 6.0, 10.0),
                random(&mut seed, 2.0, 5.0),
                random(&mut seed, 2.0, 5.0),
            );
            // The tab's inner corner leaves the arm's side last.
            let reach = (0.5 * wide).atan2(inner) + (0.5 * arm / inner.hypot(0.5 * wide)).asin();
            let pair = Pair {
                moving: vec![bar((1.0, long), arm, at, (0.0, 5.0))],
                still: vec![bar((inner, 20.0), wide, at, (7.0, 9.0))],
                up: 1.0,
            };
            let (mut work, hair) = (0, 0.1_f64.to_radians());
            let mut held =
                |turns: (f64, f64)| pair.at(3.0, &[turns], 0.0, &mut work) == Place::Shut(vec![1]);
            let near = 0.03 / inner;
            let what =
                format!("at {at} long {long} inner {inner} wide {wide} arm {arm} reach {reach}");
            assert!(held((-reach + near + hair, reach - near - hair)), "{what}");
            assert!(!held((0.0, reach + hair)), "{what}");
            assert!(!held((-reach - hair, 0.0)), "{what}");
            assert!(!held((0.0, TAU)), "{what}");
        }
    }
}
