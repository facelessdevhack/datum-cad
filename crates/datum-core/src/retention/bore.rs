//! How far a hub stays on its pin, or a carriage on a guide in its bore, read on the finished
//! bodies with exact rays parallel to the axis.
//!
//! **What holds it sideways.** Rings of rays in the pin show how thick it is at a level: rays in
//! material all round a place are a disc the pin fills there ([`discs`]). Rings of rays in the hub's
//! wall show how far it is open at a level: the widest gap between two rays next to each other
//! that are in material. The hub cannot leave the pin sideways where a disc is wider than the gap.
//! A pin with a slit is as thick as it is as a whole: what is wider than the hub's opening does not
//! leave through it, unless the wall beside that opening is so narrow that it fits into the slit.
//!
//! That a finished hub stays on its pin is not decided here but by [`super::cage`]: rays see only what they
//! meet. While a machine is mounted this lower bound is what counts ([`Rod::reach_in_bore`]), and where a hub is
//! OFF its pin is [`Rod::off`]'s question.
//!
//! Only sideways moves are judged there, not a hub that tilts on its pin. How far what is beside a short bore gets to the
//! side by that is [`Rod::aside_at`]'s question.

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
/// The rings of [`Rod::closer`]: parts of the pin's radius, mm outside the bore, and the rays of each.
const CLOSE_PIN: [f64; 3] = [0.998, 0.99, 0.97];
const CLOSE_WALL_MM: [f64; 3] = [0.005, 0.03, 0.1];
const CLOSE_RAYS: usize = 64;
/// How near (mm) to each other two levels are the same.
const SAME_MM: f64 = 1e-6;
/// The widest slit of a round bore, in rays ([`Rod::reach_in_bore`]).
const SLIT_STEPS: usize = 4;
/// How far (mm) a pin must reach into a bore to be in it at all, and how much wider than an
/// opening it must be not to pass (the accepted geometry tolerance).
const OVERLAP_MM: f64 = 1e-3;
/// The ways out of a hub [`Rod::off`] looks at, how far (mm) past the last ray that meets the pin
/// it looks for the pin's end, and the common volume (mm³) that is none.
const WAYS_OUT: usize = 8;
const PAST_MM: [f64; 4] = [0.0, 0.05, 0.5, 1.5];
const NOTHING_MM3: f64 = 1e-6;
/// The places it tries at most.
const TRIES: usize = 48;

type Spans = Vec<(f64, f64)>;

/// What a ring of rays shows from `from` to `to`: half its widest opening (mm), and how wide the
/// narrowest piece of material between two openings is.
#[derive(Clone, Copy, Debug, PartialEq)]
struct Ring {
    from: f64,
    to: f64,
    half: f64,
    post: f64,
}

/// A disc the pin fills: how far from the axis, its radius, and at which levels. `slit`: how wide
/// the widest slit in it may be (0: none a ray meets).
#[derive(Clone, Debug, PartialEq)]
struct Disc {
    off: f64,
    radius: f64,
    slit: f64,
    levels: Spans,
}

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
}

/// A disc of the pin in a ring of the wall: at which levels (mm along the pin frame's `+Z`) either is as drawn, and how far
/// (mm) the one gets to the side in the other where both are.
#[derive(Clone, Copy, Debug, PartialEq)]
struct Hold {
    pin: (f64, f64),
    hub: (f64, f64),
    play: f64,
}

impl Hold {
    /// The moves of the hub over which both lie beside each other by more than [`OVERLAP_MM`].
    fn moves(&self) -> [f64; 2] {
        let ((a, b), (p, q)) = (self.pin, self.hub);
        [a - q + OVERLAP_MM, b - p - OVERLAP_MM]
    }

    /// The levels at which both are with the hub moved by `s`.
    fn levels(&self, s: f64) -> [f64; 2] {
        [
            self.pin.0.max(self.hub.0 + s),
            self.pin.1.min(self.hub.1 + s),
        ]
    }

    /// Whether it says all that `other` says.
    fn covers(&self, other: &Hold) -> bool {
        let wider = |a: (f64, f64), b: (f64, f64)| a.0 <= b.0 + SAME_MM && b.1 <= a.1 + SAME_MM;
        self.play <= other.play && wider(self.pin, other.pin) && wider(self.hub, other.hub)
    }
}

/// How far a straight line is from the axis at the level `z` at most that is no farther from it than `low.1` at the level
/// `low.0` and than `high.1` at `high.0`.
fn lean(low: (f64, f64), high: (f64, f64), z: f64) -> f64 {
    let length = high.0 - low.0;
    if length <= 0.0 {
        return f64::INFINITY;
    }
    (low.1 * (high.0 - z).abs() + high.1 * (z - low.0).abs()) / length
}

/// How far a pin (a disc of radius `disc`) can move sideways inside points on a circle of radius
/// `ring` whose widest opening is `2 * half`: until it is stuck in that opening. `None` where it
/// passes through.
fn play(ring: f64, half: f64, disc: f64) -> Option<f64> {
    (half + OVERLAP_MM < disc && half < ring)
        .then(|| (ring * ring - half * half).sqrt() - (disc * disc - half * half).sqrt())
}

/// Half the opening between two rays of a ring of `n` with the radius `ring` that are `steps` rays apart.
fn half_opening(ring: f64, steps: usize, n: usize) -> f64 {
    ring * (PI * steps as f64 / n as f64).sin()
}

/// The disc a full ring of `n` rays in the pin shows: what lies inside the polygon of its rays.
fn disc(ring: f64, n: usize) -> f64 {
    ring * (PI / n as f64).cos()
}

/// The levels at which each of some rays is in material, from its stretches.
fn common(rays: impl Iterator<Item = Spans>) -> Spans {
    rays.reduce(|a, b| intersect_spans(&a, &b))
        .unwrap_or_default()
}

/// Rays along the `+Z` of `frame`, all from `start` (mm from its origin), which is outside every part.
struct Rays<'a> {
    frame: &'a Transform,
    start: f64,
    spent: usize,
}

impl<'a> Rays<'a> {
    /// `all`: the boxes of the whole assembly.
    fn along(frame: &'a Transform, all: &[Option<BBox>]) -> Option<Self> {
        let z = frame.z_axis();
        let (lo, hi) = extent(all.iter().flatten(), z)?;
        let start = lo - dot(frame.trans, z) - 1.0;
        (start.is_finite() && (hi - lo).is_finite()).then_some(Rays {
            frame,
            start,
            spent: 0,
        })
    }

    /// `n` rays round the axis.
    fn ring(&self, radius: f64, n: usize) -> impl Iterator<Item = [f64; 6]> + 'a {
        let (frame, start, z) = (self.frame, self.start, self.frame.z_axis());
        (0..n).map(move |k| {
            let (s, c) = (TAU * k as f64 / n as f64).sin_cos();
            let p = frame.apply([radius * c, radius * s, start]);
            [p[0], p[1], p[2], z[0], z[1], z[2]]
        })
    }

    /// The stretches of each of `rays` in the material of `body`. One that cannot be read has none.
    fn read(
        &mut self,
        backend: &mut impl GeometryBackend,
        body: &Body,
        rays: Vec<[f64; 6]>,
    ) -> Option<Vec<Spans>> {
        let start = self.start;
        let spans = |t: Option<Vec<f64>>| {
            let t = t.filter(|t| t.len().is_multiple_of(2)).unwrap_or_default();
            merge_spans(
                super::spans_of(&t)
                    .iter()
                    .map(|s| (start + s.0, start + s.1))
                    .collect(),
            )
        };
        let hits = body.hits(backend, &rays, &mut self.spent)?;
        Some(hits.into_iter().map(spans).collect())
    }
}

/// The discs a pin of radius `r` fills, and at which levels, from its rays' stretches in material
/// (ring by ring).
fn discs(r: f64, rays: &[Spans]) -> Vec<Disc> {
    let all = |of: &mut dyn Iterator<Item = usize>| common(of.map(|k| rays[k].clone()));
    let ring = |(n, f): (usize, &f64)| Disc {
        off: 0.0,
        radius: disc(f * r, PIN_RAYS),
        slit: 0.0,
        levels: all(&mut (n * PIN_RAYS..(n + 1) * PIN_RAYS)),
    };
    let mut out: Vec<Disc> = PIN_RINGS.iter().enumerate().map(ring).collect();
    out.retain(|d| !d.levels.is_empty());
    for (from_axis, radius, round) in BESIDE {
        for k in 0..PIN_RAYS as isize {
            let ray = |&(ring, on): &(usize, isize)| {
                ring * PIN_RAYS + (k + on).rem_euclid(PIN_RAYS as isize) as usize
            };
            let levels = all(&mut round.iter().map(ray));
            // (A disc round the axis as large says more.)
            let known = out.iter().any(|d| {
                d.off == 0.0
                    && d.radius >= radius * r
                    && intersect_spans(&d.levels, &levels) == levels
            });
            if !levels.is_empty() && !known {
                out.push(Disc {
                    off: from_axis * r,
                    radius: radius * r,
                    slit: 0.0,
                    levels,
                });
            }
        }
    }
    // The rings that a slit opens: what is left of each lies round a smaller disc.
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
            out.push(Disc {
                off: 0.0,
                radius: ((f * r).powi(2) - half * half).sqrt(),
                slit: 2.0 * half,
                levels: merge_spans(there.map(|s| (s.from, s.to)).collect()),
            });
        }
    }
    out
}

/// How far `(against, along)` the hub is held without a break, from every move over which it is.
fn reach_of_holds(holds: impl Iterator<Item = (f64, f64, f64)>) -> Option<(f64, f64)> {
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
        let post = narrowest(ring, &steps, rays.len());
        match out.last_mut() {
            Some(last) if last.to == w[0] && last.half == half && last.post == post => {
                last.to = w[1];
            }
            _ => out.push(Ring {
                from: w[0],
                to: w[1],
                half,
                post,
            }),
        }
    }
    out
}

/// How wide (mm) the narrowest piece between two openings of a ring is, from the `steps` from each
/// ray in material to the next one; infinite where nothing opens it.
fn narrowest(ring: f64, steps: &[usize], n: usize) -> f64 {
    let Some(first) = steps.iter().position(|&s| s > 1) else {
        return f64::INFINITY;
    };
    let (mut least, mut run) = (f64::INFINITY, 0);
    // (Once round, from the ray behind an opening on.)
    for &s in steps.iter().cycle().skip(first + 1).take(steps.len()) {
        if s == 1 {
            run += 1;
        } else {
            least = least.min(2.0 * half_opening(ring, run.min(n / 2), n));
            run = 0;
        }
    }
    least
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
    pub(super) fn read(
        backend: &mut impl GeometryBackend,
        (pin, hub): (&Body, &Body),
        frame: Transform,
        radii: (f64, f64),
        all: &[Option<BBox>],
    ) -> Option<Rod> {
        let (r_pin, r_bore) = radii;
        if !(r_pin > 0.0 && r_bore > 0.0) {
            return None;
        }
        let mut rays = Rays::along(&frame, all)?;
        let r = r_pin.min(r_bore);
        let in_pin = PIN_RINGS.iter().flat_map(|f| rays.ring(f * r, PIN_RAYS));
        let in_pin = in_pin.chain(rays.ring(0.0, 1)).collect();
        let in_pin = rays.read(backend, pin, in_pin)?;
        let walls: Vec<f64> = (0..WALL_RINGS)
            .map(|k| (r_bore + WALL_MM) * WALL_GROWTH.powi(k))
            .collect();
        let in_wall = walls.iter().flat_map(|&w| rays.ring(w, WALL_RAYS));
        let in_wall = in_wall.collect();
        let in_wall = rays.read(backend, hub, in_wall)?;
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
        })
    }

    /// The same pin and hub, read close to the wall of either: how far the one gets to the side in the other
    /// ([`Self::aside_at`]), told to some hundredths of a millimetre where both are round and whole there.
    pub(super) fn closer(
        &self,
        backend: &mut impl GeometryBackend,
        (pin, hub): (&Body, &Body),
        all: &[Option<BBox>],
    ) -> Option<Rod> {
        let r = self.radii.0.min(self.radii.1);
        let mut rays = Rays::along(&self.frame, all)?;
        let rings = CLOSE_PIN.map(|f| f * r);
        let walls = CLOSE_WALL_MM.map(|w| self.radii.1 + w);
        let in_pin = rings.iter().flat_map(|&f| rays.ring(f, CLOSE_RAYS));
        let in_pin = in_pin.collect();
        let in_pin = rays.read(backend, pin, in_pin)?;
        let in_wall = walls.iter().flat_map(|&w| rays.ring(w, CLOSE_RAYS));
        let in_wall = in_wall.collect();
        let in_wall = rays.read(backend, hub, in_wall)?;
        let full = |(&f, rays): (&f64, &[Spans])| Disc {
            off: 0.0,
            radius: disc(f, CLOSE_RAYS),
            slit: 0.0,
            levels: common(rays.iter().cloned()),
        };
        Some(Rod {
            pin: rings
                .iter()
                .zip(in_pin.chunks(CLOSE_RAYS))
                .map(full)
                .collect(),
            wall: walls
                .iter()
                .zip(in_wall.chunks(CLOSE_RAYS))
                .map(|(&w, rays)| (w, openings(w, rays)))
                .collect(),
            ..self.clone()
        })
    }

    /// The moves of the hub, relative to the pin, over which one disc of the pin is held in one ring
    /// of the wall, with the play it has there.
    fn holds(&self) -> impl Iterator<Item = (f64, f64, f64)> + '_ {
        self.pairs().map(|hold| {
            let [from, to] = hold.moves();
            (from, to, hold.play)
        })
    }

    /// Each disc of the pin in each ring of the wall that holds it.
    fn pairs(&self) -> impl Iterator<Item = Hold> + '_ {
        let walls = move |disc: &Disc| {
            let (off, radius, slit) = (disc.off, disc.radius, disc.slit);
            self.wall.iter().flat_map(move |(ring, open)| {
                // (Wall that is no wider than the slit may go into it.)
                let held = |r: &Ring| {
                    let play = play(*ring, r.half, radius).filter(|_| slit < r.post)?;
                    Some((r.from, r.to, off + play))
                };
                let each: Vec<(f64, f64, f64)> = open.iter().filter_map(held).collect();
                // (Stretches next to each other that differ in their openings are one wall.)
                let whole = merge_spans(each.iter().map(|s| (s.0, s.1)).collect());
                let most = each.iter().map(|s| s.2).fold(0.0, f64::max);
                each.into_iter()
                    .chain(whole.into_iter().map(move |(p, q)| (p, q, most)))
            })
        };
        self.pin.iter().flat_map(move |disc| {
            walls(disc).flat_map(move |(p, q, play)| {
                disc.levels.iter().map(move |&pin| Hold {
                    pin,
                    hub: (p, q),
                    play,
                })
            })
        })
    }

    /// How far (mm) at most the pin can move sideways in the hub where it stands. `None`: it is not held there.
    pub(super) fn play_here(&self) -> Option<f64> {
        let there = self.holds().filter(|h| h.0 < 0.0 && 0.0 < h.1);
        there.map(|h| h.2).reduce(f64::min)
    }

    /// How far (mm) at most the axis of the hub is from that of the pin at the levels `at`, wherever the hub stands from `from`
    /// to `to` (mm along the pin frame's `+Z`). `with_hub`: the levels go with it. `rods`: the same pin and hub, read once or
    /// more. `None`: somewhere there it is not held.
    ///
    /// Both axes are straight: from each other as far as the play where the pin is held first and where it is held last, and
    /// beside that length as much more as they lean.
    pub(super) fn aside_at(
        rods: &[Rod],
        [from, to]: [f64; 2],
        (at, with_hub): ([f64; 2], bool),
    ) -> Option<f64> {
        let mut all: Vec<Hold> = rods.iter().flat_map(Rod::pairs).collect();
        all.sort_by(|a, b| a.play.total_cmp(&b.play));
        let mut holds: Vec<Hold> = Vec::new();
        for hold in all {
            if !holds.iter().any(|known| known.covers(&hold)) {
                holds.push(hold);
            }
        }
        // Where another end of a stretch, of the pin or of the hub, comes to be the end of what both are at.
        let mut ends = vec![from, to];
        ends.extend(holds.iter().flat_map(|h| {
            let [first, last] = h.moves();
            [first, last, h.pin.0 - h.hub.0, h.pin.1 - h.hub.1]
        }));
        ends.retain(|x| (from..=to).contains(x));
        ends.sort_by(f64::total_cmp);
        ends.dedup_by(|b, a| *b - *a <= SAME_MM);
        if let [only] = ends[..] {
            ends.push(only);
        }
        let mut most: f64 = 0.0;
        for &[a, b] in ends.array_windows() {
            let there = holds.iter().filter(|h| {
                let [first, last] = h.moves();
                first <= a + SAME_MM && b <= last + SAME_MM
            });
            let middle = 0.5 * (a + b);
            let mut ends_of: Option<[&Hold; 2]> = None;
            let mut least: Option<f64> = None;
            // (With each one that has more play the pin is held over a longer stretch.)
            for hold in there {
                let [mut low, mut high] = ends_of.unwrap_or([hold; 2]);
                if hold.levels(middle)[0] < low.levels(middle)[0] {
                    low = hold;
                }
                if hold.levels(middle)[1] > high.levels(middle)[1] {
                    high = hold;
                }
                ends_of = Some([low, high]);
                let leans = |s: f64| {
                    let ends = ((low.levels(s)[0], low.play), (high.levels(s)[1], high.play));
                    at.map(|z| lean(ends.0, ends.1, if with_hub { z + s } else { z }))
                };
                let by = [a, b].into_iter().flat_map(leans).fold(0.0, f64::max);
                least = Some(least.map_or(by, |least| least.min(by)));
            }
            most = most.max(least?);
        }
        Some(most)
    }

    /// How far (mm) the hub may move `(against, along)` the pin frame's `+Z` and is held sideways all the way: a
    /// lower bound. It goes on from one pair of stretches to the next only where both hold. `None`: it is not
    /// held where it stands. Only a round bore holds: the wall next to it, whole but for a slit. A counterbore does not hold here, nor a square hole, nor a pin only as thick as it is as a whole.
    pub(super) fn reach_in_bore(&self) -> Option<(f64, f64)> {
        let mut bore = self.clone();
        bore.wall.truncate(1);
        bore.pin.retain(|d| d.slit == 0.0);
        for (ring, open) in &mut bore.wall {
            let slit = half_opening(*ring, SLIT_STEPS, WALL_RAYS);
            open.retain(|w| w.half <= slit);
        }
        reach_of_holds(bore.holds())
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

#[cfg(test)]
mod tests {
    use super::*;

    // Value: protects=a hub that is held over a short length is told to lean there, as far as its play lets it; fails_when=the play
    // in the bearing is that of the teeth beside it, or a second bearing does not count, or the hub is asked only where it is drawn;
    // why_new=a pinion that leans out of its rack was told retained; seam=Rod::aside_at
    #[test]
    fn what_stands_beside_a_short_bearing_gets_farther_to_the_side_than_its_play() {
        // A pin of 3 mm from -10 mm to `end`, and lands (from, to, bore) in the hub.
        let rod = |end: f64, lands: &[(f64, f64, f64)]| {
            let ring = |&(from, to, bore): &(f64, f64, f64)| {
                let (half, post) = (0.0, f64::INFINITY);
                let ring = Ring {
                    from,
                    to,
                    half,
                    post,
                };
                (0.5 * bore, vec![ring])
            };
            Rod {
                frame: Transform::translation(0.0, 0.0, 0.0),
                radii: (1.5, 1.6),
                pin: vec![Disc {
                    off: 0.0,
                    radius: 1.5,
                    slit: 0.0,
                    levels: vec![(-10.0, end)],
                }],
                wall: lands.iter().map(ring).collect(),
                met: vec![(-10.0, end)],
            }
        };
        let is = |found: Option<f64>, mm: f64| {
            assert!(
                found.is_some_and(|f| (f - mm).abs() < 1e-6),
                "{found:?}, by hand {mm}"
            );
        };
        let short = [rod(20.0, &[(0.0, 2.0, 3.2)])];
        let still = [0.0, 0.0];
        is(Rod::aside_at(&short, still, ([0.5, 2.0], true)), 0.1);
        // 0.1 mm to the one side at 0 and to the other one at 2 mm: 0.1 (12 + 14) / 2 at 14 mm.
        is(Rod::aside_at(&short, still, ([12.0, 14.0], true)), 1.3);
        is(Rod::aside_at(&short, still, ([-3.0, 1.0], true)), 0.4);
        // A second land, 0.2 mm wider than the pin all round, up to 12 mm: (0.1 * 2 + 0.2 * 14) / 12 at 14 mm.
        let two = [rod(20.0, &[(0.0, 2.0, 3.2), (10.0, 12.0, 3.4)])];
        is(Rod::aside_at(&two, still, ([12.0, 14.0], true)), 0.25);
        let read_apart = [short[0].clone(), rod(20.0, &[(10.0, 12.0, 3.4)])];
        is(
            Rod::aside_at(&read_apart, still, ([12.0, 14.0], true)),
            0.25,
        );
        // The pin ends 1 mm up. Half a millimetre higher the hub is held from 0.5 to 1 mm: 0.1 (2.5 + 3) / 0.5 at 3.5 mm.
        let end = [rod(1.0, &[(0.0, 2.0, 3.2)])];
        is(Rod::aside_at(&end, still, ([3.0, 3.0], true)), 0.5);
        is(Rod::aside_at(&end, [0.0, 0.5], ([3.0, 3.0], true)), 1.1);
        is(Rod::aside_at(&end, [0.0, 0.5], ([3.0, 3.0], false)), 0.9);
        assert_eq!(Rod::aside_at(&end, [0.0, 1.5], ([3.0, 3.0], true)), None);
        assert_eq!(Rod::aside_at(&[], still, ([0.0, 1.0], true)), None);
    }
}
