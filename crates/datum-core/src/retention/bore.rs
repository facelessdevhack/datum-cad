//! How far a hub stays on its pin, or a carriage on a guide in its bore, read on the finished
//! bodies with exact rays parallel to the axis.
//!
//! **What holds it sideways.** Rings of rays in the pin show how thick it is at a level: rays in
//! material all round a place are a disc the pin fills there ([`discs`]). Rings of rays in the hub's
//! wall show how far it is open at a level: the widest gap between two rays next to each other
//! that are in material. The hub cannot leave the pin sideways where a disc is wider than the gap.
//!
//! **Pieces round the axis.** Where rays show only pieces of a pin (a tube with a slit, prongs, ribs),
//! these are as thick as the disc they stand round if they cannot hook into the hub: the hub's wall is
//! closed all round between the rays too, or the pin is, or the wall beside its openings is thicker than
//! the pieces are apart ([`super::between`]). Else they do not hold.
//!
//! **How loosely.** The same two numbers bound how far the pin can move sideways in the hub
//! ([`Rod::room`]): never less than it really can. A stop must be in the way in all of it.
//!
//! **A lower bound.** Between the rings and past the last ray nothing is known, so past
//! [`Rod::reach`] the hub is not proven to be held, and not proven to be off either. That is
//! [`Rod::off`]'s question.
//!
//! Only sideways moves are judged, not a hub that tilts on its pin.

use super::between::{Between, Round};
use super::body::Body;
use super::{boxes_overlap, intersect_spans, merge_spans, project};
use crate::assembly::{AssemblyGraph, SolveResult, Transform};
use crate::geom::{BBox, GeometryBackend, Handle};
use crate::ir::Design;
use std::f64::consts::{PI, TAU};

/// The rings in the pin, as parts of its radius, and the rays of each.
const PIN_RINGS: [f64; 7] = [0.9, 0.75, 0.6, 0.45, 0.3, 0.2, 0.1];
const PIN_RAYS: usize = 16;
/// Discs beside the axis, for a pin that is slit or hollow: how far out, their radius (parts of the
/// pin's), and the rays round them, as `(ring, rays on)`. (The radius is what lies inside the polygon
/// of those rays: half of a slit pin, a cell of a tube's wall between two rays each way.)
type Beside = (f64, f64, &'static [(usize, isize)]);
const BESIDE: [Beside; 2] = [
    (
        0.6,
        0.22,
        &[
            (4, 0),
            (3, -1),
            (3, 0),
            (3, 1),
            (2, -1),
            (2, 0),
            (2, 1),
            (1, -1),
            (1, 0),
            (1, 1),
            (0, 0),
        ],
    ),
    (0.81, 0.07, &[(0, 0), (0, 1), (1, 0), (1, 1)]),
];
/// The first ring in the hub's wall (mm outside the bore), how much wider each next one is, how
/// many there are, and the rays of each.
const WALL_MM: f64 = 0.3;
const WALL_GROWTH: f64 = 1.15;
const WALL_RINGS: i32 = 6;
const WALL_RAYS: usize = 64;
/// The widest slit of a round bore, in rays ([`Rod::reach_in_bore`]).
const SLIT_STEPS: usize = 4;
/// How far (mm) a pin must reach into a bore to be in it at all, and how much wider than an
/// opening it must be not to pass (the accepted geometry tolerance).
const OVERLAP_MM: f64 = 1e-3;
/// Up to this much wider than its pin (mm, in radius) a bore is a fit ([`Rod::is_a_fit`]).
const CLOSE_MM: f64 = 0.5;
/// The ways out of a hub [`Rod::off`] looks at, how far (mm) past the last ray that meets the pin
/// it looks for the pin's end, and the common volume (mm³) that is none.
const WAYS_OUT: usize = 8;
const PAST_MM: [f64; 4] = [0.0, 0.05, 0.5, 1.5];
const NOTHING_MM3: f64 = 1e-6;
/// The places it tries at most.
const TRIES: usize = 48;

type Spans = Vec<(f64, f64)>;

/// What a ring of rays shows from `from` to `to`: half its widest opening (mm).
#[derive(Clone, Copy, Debug, PartialEq)]
struct Ring {
    from: f64,
    to: f64,
    half: f64,
}

/// A disc the pin fills: how far from the axis, its radius, and at which levels.
#[derive(Clone, Debug, PartialEq)]
struct Disc {
    off: f64,
    radius: f64,
    levels: Spans,
    /// `None`: rays all over it are in material.
    pieces: Option<Pieces>,
}

/// A disc of which rays show only points on its edge.
#[derive(Clone, Copy, Debug, PartialEq)]
struct Pieces {
    /// Where the pin is closed all round, if it is.
    round: Round,
    /// How far (mm) apart two neighbours of those points are at most, where they are on a ring about the axis.
    gap: Option<f64>,
    /// Whether a ray between them is not in material.
    open: bool,
}

/// A move of the hub `from..to` along the pin over which it is held, and the play it has.
type Held = (f64, f64, f64);

/// A pin (or a guide) and the hub (or carriage) on it, as the rays show them. Levels are measured
/// along the pin frame's `+Z` from its origin, at the solved pose.
#[derive(Clone, Debug, PartialEq)]
pub(super) struct Rod {
    /// The pin's frame in the world, the pin's radius and the bore's.
    frame: Transform,
    radii: (f64, f64),
    pin: Vec<Disc>,
    /// Per ring in the wall: its radius, and what it shows.
    wall: Vec<(f64, Vec<Ring>)>,
    /// Every stretch of pin material any ray meets.
    met: Spans,
    /// Over which moves the pin's [`Pieces`] are shown to hold.
    shown: Vec<Held>,
}

/// How far a pin (a disc of radius `disc`) can move sideways inside points on a circle of radius
/// `ring` whose widest opening is `2 * half`: until it is stuck in that opening. `None` where it
/// passes through.
pub(super) fn play(ring: f64, half: f64, disc: f64) -> Option<f64> {
    (half + OVERLAP_MM < disc && half < ring)
        .then(|| (ring * ring - half * half).sqrt() - (disc * disc - half * half).sqrt())
}

/// Half the opening between two rays of a ring of `n` with the radius `ring` that are `steps` rays apart.
fn half_opening(ring: f64, steps: usize, n: usize) -> f64 {
    ring * (PI * steps as f64 / n as f64).sin()
}

impl Disc {
    /// The play of the disc inside `r` of the wall's ring of radius `ring`. `None`: it is not held.
    fn play(&self, ring: f64, r: &Ring) -> Option<f64> {
        Some(self.off + play(ring, r.half, self.radius)?)
    }

    /// The moves over which the disc is held in the wall's ring of radius `ring` that is `open` so far.
    fn held_in(&self, ring: f64, open: &[Ring]) -> Vec<Held> {
        let walls = open.iter();
        let walls = walls.filter_map(|r| Some((r.from, r.to, self.play(ring, r)?)));
        holds_of(&self.levels, walls.collect())
    }
}

/// The disc a full ring of rays in the pin shows: what lies inside the polygon of its rays.
fn disc(ring: f64) -> f64 {
    ring * (PI / PIN_RAYS as f64).cos()
}

/// The discs a pin of radius `r` fills, and at which levels, from its rays' stretches in material
/// (ring by ring, and the one on the axis).
fn discs(r: f64, rays: &[Spans]) -> Vec<Disc> {
    let all = |of: &mut dyn Iterator<Item = usize>| {
        let each = of.map(|k| rays[k].clone());
        each.reduce(|a, b| intersect_spans(&a, &b))
            .unwrap_or_default()
    };
    let ring = |n: usize| all(&mut (n * PIN_RAYS..rays.len().min((n + 1) * PIN_RAYS)));
    let mut out = Vec::new();
    for (n, f) in PIN_RINGS.iter().enumerate() {
        let (levels, radius) = (ring(n), disc(f * r));
        // (Where the next ring in it is material too, it is no tube.)
        let filled = intersect_spans(&levels, &ring(n + 1));
        let mut add = |levels: Spans, pieces| {
            if !levels.is_empty() {
                out.push(Disc {
                    off: 0.0,
                    radius,
                    levels,
                    pieces,
                });
            }
        };
        if filled != levels {
            let pieces = Pieces {
                round: Round::outside(f * r),
                gap: Some(2.0 * half_opening(f * r, 1, PIN_RAYS)),
                open: false,
            };
            add(levels, Some(pieces));
        }
        add(filled, None);
    }
    for (from_axis, radius, round) in BESIDE {
        for k in 0..PIN_RAYS as isize {
            let ray = |&(ring, on): &(usize, isize)| {
                ring * PIN_RAYS + (k + on).rem_euclid(PIN_RAYS as isize) as usize
            };
            let levels = all(&mut round.iter().map(ray));
            // (A disc round the axis as large says more.)
            let known = out.iter().any(|d| {
                d.off == 0.0
                    && d.pieces.is_none()
                    && d.radius >= radius * r
                    && intersect_spans(&d.levels, &levels) == levels
            });
            if !levels.is_empty() && !known {
                // (In the middle of its rays.)
                let on = round.iter().map(|r| r.1).sum::<isize>() as f64 / round.len() as f64;
                let (s, c) = (TAU * (k as f64 + on) / PIN_RAYS as f64).sin_cos();
                let place = Round {
                    at: [from_axis * r * c, from_axis * r * s],
                    from: 0.0,
                    to: radius * r,
                };
                out.push(Disc {
                    off: from_axis * r,
                    radius: radius * r,
                    levels,
                    pieces: Some(Pieces {
                        round: place,
                        gap: None,
                        open: false,
                    }),
                });
            }
        }
    }
    // The rings that are open somewhere: what is left of each lies round a smaller disc.
    for (n, f) in PIN_RINGS.iter().enumerate() {
        let shown = openings(f * r, &rays[n * PIN_RAYS..(n + 1) * PIN_RAYS]);
        let whole = half_opening(f * r, 1, PIN_RAYS);
        let mut halves: Vec<f64> = shown
            .iter()
            .map(|s| s.half)
            .filter(|h| *h > whole)
            .collect();
        halves.sort_by(f64::total_cmp);
        halves.dedup();
        for half in halves {
            let there = shown.iter().filter(|s| s.half <= half);
            let radius = ((f * r).powi(2) - half * half).sqrt();
            out.push(Disc {
                off: 0.0,
                radius,
                levels: merge_spans(there.map(|s| (s.from, s.to)).collect()),
                pieces: Some(Pieces {
                    round: Round::inside(radius),
                    gap: Some(2.0 * half),
                    open: true,
                }),
            });
        }
    }
    out
}

/// How far `(against, along)` the hub is held without a break, from every move over which it is.
fn reach_of_holds(holds: impl Iterator<Item = Held>) -> Option<(f64, f64)> {
    let held = merge_spans(holds.map(|h| (h.0, h.1)).collect());
    let &(a, b) = held.iter().find(|&&(a, b)| a < 0.0 && b > 0.0)?;
    Some((OVERLAP_MM - a, b + OVERLAP_MM))
}

/// Where a ring of radius `ring` is material, and how far it is open there, from each ray's stretches
/// in material. Where a half circle or more of it is open there is none.
fn openings(ring: f64, rays: &[Spans]) -> Vec<Ring> {
    let mut ends: Vec<f64> = rays.iter().flatten().flat_map(|s| [s.0, s.1]).collect();
    ends.sort_by(f64::total_cmp);
    ends.dedup_by(|b, a| *b - *a <= 1e-6);
    let mut out: Vec<Ring> = Vec::new();
    for w in ends.windows(2) {
        let mid = 0.5 * (w[0] + w[1]);
        let inside = |s: &Spans| s.iter().any(|&(a, b)| a < mid && mid < b);
        let solid: Vec<usize> = (0..rays.len()).filter(|&k| inside(&rays[k])).collect();
        let next = solid.iter().cycle().skip(1);
        let steps: Vec<usize> = solid
            .iter()
            .zip(next)
            .map(|(&a, &b)| (b + rays.len() - a - 1) % rays.len() + 1)
            .collect();
        let Some(widest) = steps.iter().copied().max().filter(|&n| 2 * n < rays.len()) else {
            continue;
        };
        let half = half_opening(ring, widest, rays.len());
        match out.last_mut() {
            Some(last) if last.to == w[0] && last.half == half => {
                last.to = w[1];
            }
            _ => out.push(Ring {
                from: w[0],
                to: w[1],
                half,
            }),
        }
    }
    out
}

/// The moves over which a disc of the pin at the levels `pin` is held in one ring of the hub's wall:
/// `walls` its stretches with the play there. They lie beside each other by more than [`OVERLAP_MM`].
fn holds_of(pin: &Spans, walls: Vec<Held>) -> Vec<Held> {
    // (Stretches next to each other that differ in their openings are one wall.)
    let whole = merge_spans(walls.iter().map(|s| (s.0, s.1)).collect());
    let most = walls.iter().map(|s| s.2).fold(0.0, f64::max);
    let all = walls
        .into_iter()
        .chain(whole.into_iter().map(|(p, q)| (p, q, most)));
    all.flat_map(|(p, q, play)| {
        pin.iter()
            .map(move |&(a, b)| (a - q + OVERLAP_MM, b - p - OVERLAP_MM, play))
    })
    .collect()
}

impl Rod {
    /// The pin / guide `pin` of the joint `connector` and the hub / carriage `hub` on it, one part
    /// each or all that is fixed to them. The radii are the interfaces' (their signatures' `d`,
    /// else their locator cylinders).
    pub(super) fn of_joint(
        design: &Design,
        graph: &AssemblyGraph,
        solved: &SolveResult,
        backend: &mut impl GeometryBackend,
        all: &[Option<BBox>],
        connector: usize,
        bodies: (&Body, &Body),
    ) -> Option<Rod> {
        let conn = design.connectors.get(connector)?;
        let e = graph.edges.iter().find(|e| e.connector == connector)?;
        let frame = crate::assembly::world_interface_frame(design, graph, solved, conn.a, e.a)?;
        let radius = |i| Some(crate::mechanism::interface_diameter(design, i)? / 2.0);
        let radii = (radius(conn.a)?, radius(conn.b)?);
        Rod::read(backend, bodies, frame, radii, all)
    }

    /// The pin `pin` and the hub `hub` on it, with the pin's `frame` in the world and the
    /// `radii` of pin and bore; `all`: the boxes of the whole assembly. `None` without exact rays.
    ///
    /// A ray that cannot be read counts as no material, so both are under-read.
    fn read(
        backend: &mut impl GeometryBackend,
        (pin, hub): (&Body, &Body),
        frame: Transform,
        radii: (f64, f64),
        all: &[Option<BBox>],
    ) -> Option<Rod> {
        let z = frame.z_axis();
        let origin = dot(frame.trans, z);
        let (lo, hi) = extent(all.iter().flatten(), z)?;
        // Every ray starts outside every part.
        let u0 = lo - origin - 1.0;
        let (r_pin, r_bore) = radii;
        let sound = u0.is_finite() && (hi - lo).is_finite() && r_pin > 0.0 && r_bore > 0.0;
        if !sound {
            return None;
        }
        let ring = |radius: f64, n: usize| {
            (0..n).map(move |k| {
                let (s, c) = (TAU * k as f64 / n as f64).sin_cos();
                let p = frame.apply([radius * c, radius * s, u0]);
                [p[0], p[1], p[2], z[0], z[1], z[2]]
            })
        };
        let mut spent = 0;
        let mut read = |body: &Body, rays: Vec<[f64; 6]>| -> Option<Vec<Spans>> {
            let spans = |t: Option<Vec<f64>>| {
                let t = t.filter(|t| t.len().is_multiple_of(2)).unwrap_or_default();
                merge_spans(
                    super::spans_of(&t)
                        .iter()
                        .map(|s| (u0 + s.0, u0 + s.1))
                        .collect(),
                )
            };
            let hits = body.hits(backend, &rays, &mut spent)?;
            Some(hits.into_iter().map(spans).collect())
        };
        let r = r_pin.min(r_bore);
        let in_pin = PIN_RINGS.iter().flat_map(|f| ring(f * r, PIN_RAYS));
        let in_pin = read(pin, in_pin.chain(ring(0.0, 1)).collect())?;
        let walls: Vec<f64> = (0..WALL_RINGS)
            .map(|k| (r_bore + WALL_MM) * WALL_GROWTH.powi(k))
            .collect();
        let in_wall = walls.iter().flat_map(|&w| ring(w, WALL_RAYS));
        let in_wall = read(hub, in_wall.collect())?;
        Some(Rod {
            frame,
            radii,
            pin: discs(r, &in_pin),
            wall: walls
                .iter()
                .zip(in_wall.chunks(WALL_RAYS))
                .map(|(&w, rays)| (w, openings(w, rays)))
                .collect(),
            met: merge_spans(in_pin.iter().flatten().copied().collect()),
            shown: Vec::new(),
        })
    }

    /// The play the rays show of a round pin in a whole bore [`CLOSE_MM`] wider.
    fn fit(&self) -> f64 {
        let r = self.radii.0.min(self.radii.1);
        let wall = r + CLOSE_MM + WALL_MM;
        let half = half_opening(wall, 1, WALL_RAYS);
        play(wall, half, disc(PIN_RINGS[0] * r)).unwrap_or(0.0)
    }

    /// The moves of the hub, relative to the pin, over which the discs `of` the pin are held in the
    /// rings of the wall, taken as they are.
    fn holds_by<'a>(&'a self, of: impl Fn(&Disc) -> bool + 'a) -> impl Iterator<Item = Held> + 'a {
        let discs = self.pin.iter().filter(move |d| of(d));
        discs.flat_map(move |disc| {
            let wall = self.wall.iter();
            wall.flat_map(move |(ring, open)| disc.held_in(*ring, open))
        })
    }

    /// Every move of the hub over which it is held, with the play it has there.
    fn holds(&self) -> impl Iterator<Item = Held> + '_ {
        let filled = self.holds_by(|d| d.pieces.is_none());
        filled.chain(self.shown.iter().copied())
    }

    /// Asks the geometry of `(pin, hub)` over which moves the pin's [`Pieces`] hold. Until then they
    /// do not.
    pub(super) fn show_pieces(&mut self, backend: &mut impl GeometryBackend, on: (&Body, &Body)) {
        let t0 = std::time::Instant::now();
        let mark = backend.arena_mark();
        let mut ask = Between {
            backend,
            frame: self.frame,
            end: OVERLAP_MM,
            asked: 0,
        };
        let shown = self.pieces_shown(&mut ask, on);
        if ask.asked > 0 && crate::ride_assembly::profiling() {
            eprintln!(
                "[assembly-profile]     between the rays of a pin and its hub: {} questions: {:.3} s",
                ask.asked,
                t0.elapsed().as_secs_f64()
            );
        }
        let _ = backend.arena_truncate(mark);
        self.shown = shown;
    }

    fn pieces_shown(
        &self,
        ask: &mut Between<impl GeometryBackend>,
        (pin, hub): (&Body, &Body),
    ) -> Vec<Held> {
        // (Only what bears on how far the hub is held from where it stands is asked for.)
        let Some((against, along)) = reach_of_holds(self.holds_by(|_| true)) else {
            return Vec::new();
        };
        let filled: Vec<Held> = self.holds().collect();
        let mut shown: Vec<Held> = Vec::new();
        // Per ring of the wall: the levels at which it is closed all round, once that was asked.
        let mut closed: Vec<Option<Spans>> = vec![None; self.wall.len()];
        for disc in &self.pin {
            let Some(pieces) = disc.pieces else {
                continue;
            };
            // The disc at the levels at which the pin itself is closed round it.
            let mut whole: Option<Disc> = None;
            for ((ring, open), closed) in self.wall.iter().zip(&mut closed) {
                let at_best = disc.held_in(*ring, open);
                let known = |h: &Held| {
                    let mut all = filled.iter().chain(&shown);
                    let less = OVERLAP_MM;
                    let (from, to) = (h.0.max(-against) + less, h.1.min(along) - less);
                    from >= to || all.any(|g| g.0 <= from && to <= g.1 && g.2 <= h.2)
                };
                if at_best.iter().all(known) {
                    continue;
                }
                let one = half_opening(*ring, 1, WALL_RAYS);
                let closed = closed.get_or_insert_with(|| {
                    let unopened = open.iter().filter(|r| r.half <= one);
                    let round = Round::outside(*ring);
                    unopened
                        .filter_map(|r| ask.filled(hub, round, (r.from, r.to)))
                        .collect()
                });
                let half = one;
                let rings = closed.iter().map(|&(from, to)| Ring { from, to, half });
                shown.extend(disc.held_in(*ring, &rings.collect::<Vec<_>>()));
                if closed.len() == open.len() {
                    continue;
                }
                let whole = whole.get_or_insert_with(|| {
                    let levels = disc.levels.iter();
                    let levels = levels.filter_map(|&s| ask.filled(pin, pieces.round, s));
                    Disc {
                        levels: levels.collect(),
                        ..disc.clone()
                    }
                });
                shown.extend(whole.held_in(*ring, open));
                let Some(gap) = pieces.gap.filter(|_| whole.levels != disc.levels) else {
                    continue;
                };
                for r in open.iter().filter(|r| disc.play(*ring, r).is_some()) {
                    let levels = (r.from, r.to);
                    let play = ask.play_past_openings(hub, *ring, levels, (disc.radius, gap));
                    let play = play.map(|play| (r.from, r.to, play));
                    shown.extend(holds_of(&disc.levels, play.into_iter().collect()));
                }
            }
        }
        shown
    }

    /// How far (mm) the hub may move `(against, along)` the pin frame's `+Z` and is held sideways
    /// all the way: a lower bound. It goes on from one pair of stretches to the next only where both
    /// hold: a pin that leaves its bore at the very place where it meets the lid is held by neither.
    /// `None`: it is not held where it stands.
    pub(super) fn reach(&self) -> Option<(f64, f64)> {
        reach_of_holds(self.holds())
    }

    /// [`Self::reach`] with a round bore alone: the wall next to it, whole but for a slit. A
    /// counterbore does not hold here, nor a square hole, nor a pin that is open somewhere.
    pub(super) fn reach_in_bore(&self) -> Option<(f64, f64)> {
        let mut bore = self.clone();
        bore.wall.truncate(1);
        for (ring, open) in &mut bore.wall {
            let slit = half_opening(*ring, SLIT_STEPS, WALL_RAYS);
            open.retain(|w| w.half <= slit);
        }
        reach_of_holds(bore.holds_by(|d| d.pieces.is_none_or(|p| !p.open)))
    }

    /// How far (mm) at most the pin can move sideways in the hub once that has moved by `t` along
    /// `+Z`. `None`: not held there.
    pub(super) fn room(&self, t: f64) -> Option<f64> {
        // (The ends of a hold are a hair inside those of the stretches.)
        let there = |h: &Held| h.0 - 2.0 * OVERLAP_MM < t && t < h.1 + 2.0 * OVERLAP_MM;
        let least = self.holds().filter(there).map(|h| h.2);
        least.reduce(f64::min)
    }

    /// The most [`Self::room`] between the moves `from` and `to`.
    pub(super) fn most_room(&self, (from, to): (f64, f64)) -> f64 {
        let holds: Vec<Held> = (self.holds())
            .filter(|h| h.0 <= to && from <= h.1)
            .collect();
        // (It changes only where a hold begins or ends.)
        let mut at: Vec<f64> = holds.iter().flat_map(|h| [h.0, h.1]).collect();
        at.extend([from, to]);
        at.retain(|t| (from..=to).contains(t));
        at.sort_by(f64::total_cmp);
        at.dedup();
        let least = |w: &[f64]| {
            let there = holds.iter().filter(|h| h.0 <= w[0] && w[1] <= h.1);
            there.map(|h| h.2).reduce(f64::min)
        };
        at.windows(2).filter_map(least).fold(0.0, f64::max)
    }

    /// Whether the pin has no more play in the hub, where it stands, than a fit leaves it.
    pub(super) fn is_a_fit(&self) -> bool {
        self.room(0.0).is_some_and(|room| room <= self.fit())
    }

    /// The pin's frame in the world.
    pub(super) fn frame(&self) -> &Transform {
        &self.frame
    }

    /// How far (mm, `from` or more) the hub moves along `+Z` (`up`) or against it until it is OFF
    /// the pin by the shape of both: the hub is open to one side, as wide as its bore, at every level
    /// at which the guide still has material inside it. `None`: not shown for any move.
    pub(super) fn off(
        &self,
        backend: &mut impl GeometryBackend,
        (guide, hub): (&Body, &Body),
        up: bool,
        from: f64,
    ) -> Option<f64> {
        let mark = backend.arena_mark();
        let found = self.off_measured(backend, (guide, hub), up, from);
        let _ = backend.arena_truncate(mark);
        found
    }

    fn off_measured(
        &self,
        backend: &mut impl GeometryBackend,
        (guide, hub): (&Body, &Body),
        up: bool,
        from: f64,
    ) -> Option<f64> {
        let z = self.frame.z_axis();
        let origin = dot(self.frame.trans, z);
        let (lo, hi) = extent(hub.boxes(), z)?;
        let (lo, hi) = (lo - origin - 1.0, hi - origin + 1.0);
        let far = hub.boxes().map(|b| reach_of(b, self.frame.trans));
        let far = far.fold(0.0, f64::max) + 1.0;
        let home = self.frame.inverse();
        let r_bore = self.radii.0.max(self.radii.1);
        // As far from the axis as the hub is seen to close round it: a counterbore too.
        let closed = self.wall.iter().filter(|w| !w.1.is_empty());
        let widest = closed.map(|w| w.0).fold(r_bore, f64::max);
        // The levels at which the hub is in each way out, the same ones once.
        let mut ways: Vec<Spans> = Vec::new();
        for k in 0..WAYS_OUT {
            // The way out: a box as wide as the bore from the axis to beyond the hub.
            let (s, c) = (TAU * k as f64 / WAYS_OUT as f64).sin_cos();
            let turn = Transform {
                rot: [[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]],
                trans: [0.0; 3],
            };
            let corner = Transform::translation(0.0, -r_bore, lo);
            let out = backend.box3(far, 2.0 * r_bore, hi - lo).ok()?;
            let out = placed(backend, out, &self.frame.compose(&turn).compose(&corner))?;
            let way = backend.measure_bbox(out).ok()?;
            let mut levels = Vec::new();
            for &(part, ref b) in hub.parts() {
                if !boxes_overlap(b, &way) {
                    continue;
                }
                let inside = backend.intersect(part, out).ok()?;
                if backend.volume(inside).ok()?.abs() <= NOTHING_MM3 {
                    continue;
                }
                let inside = placed(backend, inside, &home)?;
                for solid in backend.solids_of(inside).ok()? {
                    let b = backend.measure_bbox_tight(solid).ok()?;
                    levels.push((b.min[2], b.max[2]));
                }
            }
            let levels = merge_spans(levels);
            let same = |w: &Spans| {
                let near = |(a, b): (&(f64, f64), &(f64, f64))| {
                    (a.0 - b.0).abs() < OVERLAP_MM && (a.1 - b.1).abs() < OVERLAP_MM
                };
                w.len() == levels.len() && w.iter().zip(&levels).all(near)
            };
            if !levels.is_empty() && !ways.iter().any(same) {
                ways.push(levels);
            }
        }
        // It is off at the first place where the end of the pin has passed an end of the hub and
        // nothing of the guide is left at any of those levels.
        let mut tries: Vec<(f64, usize)> = Vec::new();
        for (way, levels) in ways.iter().enumerate() {
            for &(p, q) in levels {
                for &(a, b) in &self.met {
                    let t = if up { b - p } else { q - a };
                    tries.extend(PAST_MM.map(|more| (t + more, way)));
                }
            }
        }
        tries.retain(|t| t.0.is_finite() && t.0 >= from - OVERLAP_MM);
        tries.sort_by(|a, b| a.0.total_cmp(&b.0).then(a.1.cmp(&b.1)));
        tries.dedup();
        tries.truncate(TRIES);
        for (t, way) in tries {
            let moved = if up { t } else { -t };
            let mut empty = true;
            for &(p, q) in &ways[way] {
                if !empty {
                    break;
                }
                let bore = backend.cylinder(2.0 * widest, q - p).ok()?;
                let base = Transform::translation(0.0, 0.0, p + moved);
                let bore = placed(backend, bore, &self.frame.compose(&base))?;
                let around = backend.measure_bbox(bore).ok()?;
                for &(part, ref b) in guide.parts() {
                    if empty && boxes_overlap(b, &around) {
                        empty = backend.common_volume(part, bore).ok()? <= NOTHING_MM3;
                    }
                }
            }
            if empty {
                return Some(t.max(from));
            }
        }
        None
    }
}

fn dot(a: [f64; 3], b: [f64; 3]) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}

/// From where to where the `boxes` reach along the unit `z`.
fn extent<'a>(boxes: impl Iterator<Item = &'a BBox>, z: [f64; 3]) -> Option<(f64, f64)> {
    boxes
        .map(|b| project(b, z))
        .reduce(|(lo, hi), (a, b)| (lo.min(a), hi.max(b)))
}

/// The distance from `p` to the farthest corner of the box.
fn reach_of(b: &BBox, p: [f64; 3]) -> f64 {
    let far = |i: usize| (b.min[i] - p[i]).abs().max((b.max[i] - p[i]).abs());
    far(0).hypot(far(1)).hypot(far(2))
}

/// `h` moved by the rigid `to`.
pub(super) fn placed(
    backend: &mut impl GeometryBackend,
    h: Handle,
    to: &Transform,
) -> Option<Handle> {
    let (axis, angle) = to.axis_angle()?;
    backend.locate(h, axis, angle, to.trans).ok()
}
