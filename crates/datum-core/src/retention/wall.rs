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
/// How many of the points that settled something are tried first at the next place.
const KNOWN: usize = 12;
/// The most levels looked at for one place of the slide, and the least height (mm) of one.
const LEVELS: usize = 14;
const LEVEL_MM: f64 = 4e-3;
/// The most places of a slide, how far (mm) apart they are at least where nothing changes between.
const PLACES: usize = 48;
const APART_MM: f64 = 1.0;
/// The most pieces of outline looked at for one slide.
pub(super) const MAX_WORK: usize = 200_000_000;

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
    /// The places of the slide `from..=to` (mm) worth looking at: between two of them where faces
    /// of the two pass each other nothing changes for bodies of straight walls.
    pub(super) fn places(&self, from: f64, to: f64) -> Vec<f64> {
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
        out.sort_by(f64::total_cmp);
        out
    }

    /// The levels at which both have material once the part has slid `s`.
    fn layers(&self, s: f64) -> Vec<Layer> {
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
            let moving: Vec<Outline> = self.moving.iter().filter_map(|s| s.at(u - by)).collect();
            if moving.is_empty() {
                continue;
            }
            let still = self.still.iter();
            let still: Vec<(usize, Outline)> =
                still.filter_map(|s| Some((s.member, s.at(u)?))).collect();
            if !still.is_empty() {
                layers.push(Layer { moving, still });
            }
        }
        layers
    }

    /// Whether the slide is shut at `s` for a part turned by any of `turns` and moved to the side by
    /// up to `play`. `work` counts what has been looked at.
    pub(super) fn at(&self, s: f64, turns: &[Arc], play: f64, work: &mut usize) -> Place {
        let layers = self.layers(s);
        let mut look = Look {
            layers: &layers,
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
        let mut out = Vec::new();
        for c in levels(&self.moving) {
            let moving =
                || -> Vec<Outline> { self.moving.iter().filter_map(|s| s.at(c)).collect() };
            for e in levels(&self.still) {
                if !(from..=to).contains(&((e - c) * self.up)) {
                    continue;
                }
                let still = self.still.iter();
                let still: Vec<(usize, Outline)> =
                    still.filter_map(|s| Some((s.member, s.at(e)?))).collect();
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
                        *work += if near { other.size() } else { 0 };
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
            if common.depth < 0.6 * need || !self.shuts(&common, aside, round, &mut open, by) {
                break;
            }
            self.known.insert(0, common);
            self.known.truncate(KNOWN);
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
        // What settled something before is often not far.
        for known in &self.known {
            let layer = &self.layers[known.layer];
            let (part, stop) = (&layer.moving[known.of.0], &layer.still[known.of.1].1);
            let both = |p: Point| part.depth(back(p)).min(stop.depth(p));
            let (depth, at, looks) = climb(&both, known.at, enough, enough);
            *self.work += looks * (part.size() + stop.size());
            if depth > best.map_or(0.0, |b| b.depth) {
                best = Some(Common {
                    at,
                    depth,
                    ..*known
                });
            }
            if depth >= enough {
                return best;
            }
        }
        for (layer, both) in self.layers.iter().enumerate() {
            for (i, part) in both.moving.iter().enumerate() {
                for (k, (_, stop)) in both.still.iter().enumerate() {
                    let there = |p: Point| {
                        let q = turned(p, turn);
                        [q[0] + aside[0], q[1] + aside[1]]
                    };
                    let mut starts: Vec<(f64, Point)> = Vec::new();
                    for p in part.marks.iter().map(|p| there(*p)) {
                        if p[0].hypot(p[1]) <= stop.reach {
                            *self.work += stop.size();
                            starts.push((stop.depth(p), p));
                        }
                    }
                    for p in &stop.marks {
                        let own = back(*p);
                        if own[0].hypot(own[1]) <= part.reach {
                            *self.work += part.size();
                            starts.push((part.depth(own), *p));
                        }
                    }
                    starts.retain(|s| s.0 > 0.0);
                    starts.sort_by(|p, q| q.0.total_cmp(&p.0));
                    let both = |p: Point| part.depth(back(p)).min(stop.depth(p));
                    for (deep, start) in spread(&starts) {
                        let (depth, at, looks) = climb(&both, start, deep, enough);
                        *self.work += looks * (part.size() + stop.size());
                        if depth > best.map_or(0.0, |b| b.depth) {
                            best = Some(Common {
                                layer,
                                of: (i, k),
                                at,
                                depth,
                            });
                        }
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
    while best < enough && step > 0.02 * first.min(enough) && looks < 160 {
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
