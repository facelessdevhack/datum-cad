//! How far the solid has to move so that no gap along the way stays open.
//!
//! A line along z goes into the solid and out of it in turn. What lies between out and in again is a gap, and the travel
//! closes those that are no wider than it is. From place to place a gap gets wider and narrower, so it is held against the
//! travel where it is widest. That is
//!
//! - over a curve of the map: where one of its two faces ends, or where something comes between them;
//! - or where both of its faces have the same slope.
//!
//! So each stretch of a curve is walked along, on both sides of it, and from places inside of the regions and all over the
//! faces the way goes uphill. (The folds and edges round a gap are in no map, but there it is closed.)
//!
//! Parts of the solid that lie beside each other, one higher than the other, have to meet as well: there the lower one must
//! get as far as the upper one begins.
//!
//! What is found counts if the gap is open all over a [`SPOT`] there, as the layers over places of it say. Where a hole
//! leans by 0.001 against the move the lines right beside it go in and out of the solid again, over a strip some millionths
//! of a mm wide.

use std::collections::BTreeSet;

use occt_gp::{Pnt2d, Vec3};
use occt_parallel::{tick, ticks};

use super::borders::Piece;
use super::check::middles_where;
use super::map::{cells_of, each_block};
use super::{distance, each, Hit, Surf, Sweep, Vec2};

/// mm. A gap that the travel leaves open by no more, or over no more than that, is filled: the volume is no more exact.
pub(super) const LEFT_OPEN: f64 = 2e-3;

/// mm: the radius of what a gap is open over at least.
const SPOT: f64 = LEFT_OPEN / 2.0;

/// mm. Two parts of the solid beside each other that miss each other by no more touch.
pub(super) const TOUCHING: f64 = 1e-6;

/// mm. A gap is found again if it is no more than this narrower.
const HAIR: f64 = LEFT_OPEN / 4.0;

/// mm. So far beside a curve the regions there are looked at.
const ASIDE: f64 = 2e-6;

/// Along a curve from where a gap is widest it is looked at one spot away, two, four, and so on, so often: there can be next
/// to no room between two curves that meet in a corner.
const FARTHER: i32 = 13;

/// mm. Two gaps that are found at the same place, and as wide as each other, are one. One that is no more than this wider than
/// another is not looked at again.
const SAME: f64 = 1e-6;

/// mm. A gap that gets wider by no more than this stays as it is.
const LEVEL: f64 = 1e-9;

/// Steps on the way uphill, and on the way to the widest place between two places of a curve.
const STEPS: usize = 60;
const CLOSER: usize = 40;

/// What is seen from above, and over it what is seen from below.
type Gap = [Hit; 2];

/// The gaps between layers, from below. Where a solid reaches into itself one is left if all of it is.
pub(super) fn gaps(h: &[Hit]) -> impl Iterator<Item = Gap> + '_ {
    let mut within = 0;
    h.windows(2).filter_map(move |w| {
        within -= w[0].sgn;
        (within <= 0 && w[1].sgn < 0).then_some([w[0], w[1]])
    })
}

fn width([low, high]: &Gap) -> f64 {
    high.z - low.z
}

/// How much higher (mm) one part of the solid begins than the other ends, 0 if one of them is not there.
fn between(low: &[Hit], high: &[Hit]) -> f64 {
    let ends = low.last().zip(high.first());
    ends.map_or(0.0, |(low, high)| high.z - low.z)
}

/// How far (mm) these layers have to move until none leaves a gap to the next.
pub(super) fn widest_gap(h: &[Hit]) -> f64 {
    gaps(h).map(|gap| width(&gap)).fold(0.0, f64::max)
}

/// A gap that the travel may not close, over a place: how wide it is there (mm), and whether that is its widest place.
#[derive(Clone, Copy)]
struct Found {
    wide: f64,
    at: Vec2,
    is_top: bool,
}

/// A gap followed along a curve, and on which side of that (0 left, 1 right) its lower and its upper face are looked at. If
/// these are two it is between two parts of the solid beside each other.
#[derive(Clone, Copy)]
struct Track {
    side: [usize; 2],
    gap: Gap,
}

impl Track {
    fn is_beside(&self) -> bool {
        self.side[0] != self.side[1]
    }
}

/// The widest place of a gap on a curve: how wide it is there (mm), the parameter, and the gap close beside it.
struct Top {
    wide: f64,
    t: f64,
    track: Track,
}

/// A stretch of a curve: its places from end to end.
struct Way {
    k: usize,
    at: Vec<f64>,
}

/// How a face rises along x and y, and how it bends: along x, along both, along y.
struct Slope {
    rise: Vec2,
    bend: [f64; 3],
}

impl Slope {
    fn of(s: &Surf, h: &Hit) -> Slope {
        let d = s.d2(h.u, h.v);
        let det = d.d1u.x() * d.d1v.y() - d.d1u.y() * d.d1v.x();
        // How the parameters change along x and along y.
        let du = [d.d1v.y() / det, -d.d1v.x() / det];
        let dv = [-d.d1u.y() / det, d.d1u.x() / det];
        let rise = [0, 1].map(|i| d.d1u.z() * du[i] + d.d1v.z() * dv[i]);
        let off = |x: &Vec3| x.z() - rise[0] * x.x() - rise[1] * x.y();
        let [uu, uv, vv] = [&d.d2u, &d.d2uv, &d.d2v].map(off);
        let bend = [(0, 0), (0, 1), (1, 1)].map(|(i, j)| {
            uu * du[i] * du[j] + uv * (du[i] * dv[j] + dv[i] * du[j]) + vv * dv[i] * dv[j]
        });
        Slope { rise, bend }
    }

    /// The step towards the place where a gap between two faces is widest, no longer than `most` (mm). None where they have
    /// the same slope.
    fn uphill(low: &Slope, high: &Slope, most: f64) -> Option<Vec2> {
        let [x, y] = [0, 1].map(|i| high.rise[i] - low.rise[i]);
        let [xx, xy, yy] = [0, 1, 2].map(|i| high.bend[i] - low.bend[i]);
        let steep = x.hypot(y);
        if steep.is_nan() || steep < 1e-12 {
            return None;
        }
        let with = |less: f64| {
            let (a, c) = (less - xx, less - yy);
            let det = a * c - xy * xy;
            [(c * x + xy * y) / det, (xy * x + a * y) / det]
        };
        // Bent upwards it has no top. Less bend by this much makes one of it, no farther away than `most`.
        let up = (xx + yy) / 2.0 + ((xx - yy) / 2.0).hypot(xy);
        let to_top = with(0.0);
        let step = if up < 0.0 && to_top[0].hypot(to_top[1]) <= most {
            to_top
        } else {
            with(up.max(0.0) + steep / most)
        };
        (step[0].is_finite() && step[1].is_finite()).then_some(step)
    }
}

/// Places all over a spot. Not one of the ways round is along x or y, where seams are.
fn round([x, y]: Vec2) -> Vec<[Vec2; 2]> {
    let around = (0..8).map(|i| {
        let (sin, cos) = (std::f64::consts::FRAC_PI_4 * (f64::from(i) + 0.3)).sin_cos();
        [x + SPOT * cos, y + SPOT * sin]
    });
    let places = std::iter::once([x, y]).chain(around);
    places.map(|p| [p, p]).collect()
}

impl Sweep {
    /// The travel (mm) that closes every gap of the solid, or 0 if this one does. `stretches`: of all curves of the map, each
    /// between the same two regions.
    pub(super) fn travel_needed(&self, stretches: &[&[Piece]]) -> f64 {
        if self.hi[2] - self.lo[2] <= self.travel {
            return 0.0;
        }
        let spans = self.spans();
        let is_deep = |p: Vec2| spans[self.triangle_grid.cell(p[0], p[1])] > self.travel;

        let regions: Vec<usize> = (1..self.layers_in.len())
            .filter(|&f| self.map.clearance[f] >= self.options.thin)
            .filter(|&f| is_deep(self.map.inside[f]))
            .collect();
        let inside = each(regions.len(), |i| {
            let (p, mut layers) = (
                self.map.inside[regions[i]],
                self.layers_in[regions[i]].clone(),
            );
            layers.retain(|h| h.face < self.own_faces);
            self.widest_from(p, self.known(p, layers))
        });
        let middles = middles_where(&self.faces[..self.own_faces], is_deep);
        let middles = each(middles.len(), |i| {
            self.widest_from(middles[i], self.told(middles[i]))
        });
        let mut found = [inside.concat(), middles.concat()].concat();
        found.sort_by(|a, b| b.wide.total_cmp(&a.wide));
        let mut needed = 0.0;
        // Many ways lead to the same place.
        let mut looked: BTreeSet<[i64; 3]> = BTreeSet::new();
        for gap in found {
            tick();
            if gap.wide <= needed {
                break;
            }
            let [x, y] = gap.at;
            if looked.insert([x, y, gap.wide].map(|a| (a / SAME).round() as i64)) {
                needed = self.confirmed(&gap).max(needed);
            }
        }
        let along = each(stretches.len(), |i| {
            self.widest_along(stretches[i], &spans, needed)
        });
        along.into_iter().fold(needed, f64::max)
    }

    fn stays_open(&self, wide: f64, is_beside: bool) -> bool {
        wide - self.travel > if is_beside { TOUCHING } else { LEFT_OPEN }
    }

    /// Per cell of the grid of triangles how much higher (mm) what is seen from below can be than what is seen from above.
    fn spans(&self) -> Vec<f64> {
        let g = &self.triangle_grid;
        let blocks = each_block(g, |cells| {
            let span = |c: usize| {
                ticks(1 + g.of(c).len());
                let (mut above, mut below) = (f64::INFINITY, f64::NEG_INFINITY);
                for &i in g.of(c) {
                    let (f, t) = self.tr[i as usize];
                    if f as usize >= self.own_faces {
                        continue;
                    }
                    let s = &self.faces[f as usize];
                    let nodes = s.t0[t as usize];
                    let past = f64::from(self.bulge[i as usize]);
                    let z = nodes.map(|k| s.p[k].z());
                    if nodes.iter().any(|&k| s.sn[k] < 0) {
                        below = z.into_iter().fold(below, |most, z| most.max(z + past));
                    }
                    if nodes.iter().any(|&k| s.sn[k] >= 0) {
                        above = z.into_iter().fold(above, |least, z| least.min(z - past));
                    }
                }
                below - above
            };
            cells.map(span).collect::<Vec<f64>>()
        });
        blocks.into_iter().flatten().collect()
    }

    /// The layers of the part over `p`. None where they are not known.
    fn told(&self, p: Vec2) -> Option<Vec<Hit>> {
        self.known(p, self.own_layers(p))
    }

    /// Nothing is known beside a loose edge, nor where layers are missing.
    fn known(&self, p: Vec2, layers: Vec<Hit>) -> Option<Vec<Hit>> {
        (self.sane(&layers) && self.untold_round(p) == 0.0).then_some(layers)
    }

    /// How wide (mm) the widest gap over `p` is that stays open, 0 if none does. The quick search that found the layers `h`
    /// there can miss a thin sheet and take two gaps for one, so the thorough one is asked as well.
    pub(super) fn open_over(&self, p: Vec2, h: &[Hit]) -> f64 {
        let mut wide = widest_gap(h);
        if self.stays_open(wide, false) {
            let mut all = self.hits_all(p, None);
            all.retain(|h| h.face < self.own_faces);
            if self.sane(&all) && all.len() > h.len() {
                wide = widest_gap(&all);
            }
        }
        if self.stays_open(wide, false) {
            wide
        } else {
            0.0
        }
    }

    /// How wide (mm) a gap is that was found, 0 if it does not stay open all over a spot there. If it is less wide than it
    /// should be there is something else than what was followed.
    fn confirmed(&self, gap: &Found) -> f64 {
        match self.seen_at(&round(gap.at)) {
            Some(seen) if gap.is_top && seen >= gap.wide - HAIR => gap.wide,
            Some(seen) => seen,
            None => 0.0,
        }
    }

    /// How wide (mm) the widest gap is that stays open all over a spot. Over a pole or a seam a face can be missed: so one
    /// place does not say how wide it is, and most of them have to be known. The two places of each are the same, or on two
    /// sides of a curve: over the first one the lower part of the solid ends, over the second one the upper one begins.
    fn seen_at(&self, places: &[[Vec2; 2]]) -> Option<f64> {
        let mut seen = Vec::with_capacity(places.len());
        for &[a, b] in places {
            let Some(low) = self.told(a) else { continue };
            let wide = if a == b {
                widest_gap(&low)
            } else {
                let Some(high) = self.told(b) else { continue };
                between(&low, &high)
            };
            if !self.stays_open(wide, a != b) {
                return None;
            }
            seen.push(wide);
        }
        for &[a, b] in places.iter().step_by(4).filter(|at| at[0] == at[1]) {
            let low = self.told(a);
            if low.is_some_and(|low| self.open_over(b, &low) == 0.0) {
                return None;
            }
        }
        seen.sort_by(f64::total_cmp);
        let is_known = 2 * seen.len() > places.len();
        seen.iter().nth_back(1).copied().filter(|_| is_known)
    }

    /// Whether there is a gap as `wide` as this over a place, or from what is over the first one to what is over the second.
    fn has_gap(&self, [a, b]: [Vec2; 2], wide: f64) -> bool {
        let is_that = |w: f64| (w - wide).abs() < HAIR;
        self.told(a).is_some_and(|low| {
            if a == b {
                return gaps(&low).any(|gap| is_that(width(&gap)));
            }
            self.told(b)
                .is_some_and(|high| is_that(between(&low, &high)))
        })
    }

    /// The widest gap over `p`, where these are the layers, and how wide each of them is uphill from there.
    fn widest_from(&self, p: Vec2, layers: Option<Vec<Hit>>) -> Vec<Found> {
        let layers = layers.unwrap_or_default();
        let tops = gaps(&layers).map(|gap| self.widest_uphill(p, gap));
        let here = Found {
            wide: widest_gap(&layers),
            at: p,
            is_top: false,
        };
        let all = std::iter::once(here).chain(tops);
        all.filter(|gap| self.stays_open(gap.wide, false)).collect()
    }

    /// The widest place of a gap uphill from `p`, as far as its two faces reach. On the way something can come between the two.
    fn widest_uphill(&self, mut p: Vec2, mut gap: Gap) -> Found {
        let mut most = self.triangle_grid.h;
        for _ in 0..STEPS {
            tick();
            let [low, high] = [0, 1].map(|i| Slope::of(&self.faces[gap[i].face], &gap[i]));
            let Some(step) = Slope::uphill(&low, &high, most) else {
                break;
            };
            let long = step[0].hypot(step[1]);
            if long < 1e-9 {
                break;
            }
            let to = [p[0] + step[0], p[1] + step[1]];
            let next = self
                .both_over(&gap, [to; 2])
                .filter(|next| next.iter().all(|h| self.inside(h.face, h.u, h.v)));
            match next {
                Some(next) if width(&next) > width(&gap) => {
                    let is_level = width(&next) - width(&gap) < LEVEL;
                    (p, gap) = (to, next);
                    if is_level {
                        break;
                    }
                    most *= 2.0;
                }
                _ => most = long / 4.0,
            }
        }
        Found {
            wide: width(&gap),
            at: p,
            is_top: true,
        }
    }

    /// The two faces of a gap over other places, which are not far.
    fn both_over(&self, [low, high]: &Gap, at: [Vec2; 2]) -> Option<Gap> {
        Some([self.over(low, at[0])?, self.over(high, at[1])?])
    }

    /// How wide (mm) the widest gap is that stays open on one side of a stretch of a curve, or between what is on its two
    /// sides. 0 if it is no wider than `known`.
    fn widest_along(&self, stretch: &[Piece], spans: &[f64], known: f64) -> f64 {
        let is_deep = |piece: &Piece| {
            let s = &self.map.segments[piece.e];
            let (a, b) = (self.map.points[s.a], self.map.points[s.b]);
            let mut deep = false;
            cells_of(&self.triangle_grid, a, b, 0.0, &mut |c| {
                deep |= spans[c] > self.travel;
            });
            deep
        };
        let is_covered =
            |piece: &Piece| self.covered[piece.with.left] || self.covered[piece.with.right];
        if !stretch.first().is_some_and(is_covered) {
            return 0.0;
        }
        let deep: Vec<bool> = stretch.iter().map(is_deep).collect();
        let (mut from, mut wide) = (0, 0.0);
        for same in deep.chunk_by(|a, b| a == b) {
            let to = from + same.len();
            if same[0] {
                let known = known.max(wide);
                wide = self.widest_along_deep(&stretch[from..to], known).max(wide);
            }
            from = to;
        }
        wide
    }

    fn widest_along_deep(&self, stretch: &[Piece], known: f64) -> f64 {
        let lead = |piece: &Piece| {
            let tags = &self.map.segments[piece.e].tags;
            let tag = tags.iter().rfind(|t| t.k == piece.with.lead)?;
            Some([tag.t0.min(tag.t1), tag.t0.max(tag.t1)])
        };
        let Some(ends) = stretch.iter().map(lead).collect::<Option<Vec<_>>>() else {
            return 0.0;
        };
        let way = Way {
            k: stretch[0].with.lead,
            at: std::iter::once(ends[0][0])
                .chain(ends.iter().map(|e| e[1]))
                .collect(),
        };
        let (tracks, start) = self.tracks(stretch, &ends);
        let is_wider =
            |top: &Top| top.wide > known + SAME && self.stays_open(top.wide, top.track.is_beside());
        let mut tops: Vec<Top> = Vec::new();
        for track in tracks {
            tops.extend(self.tops(&way, track, start).into_iter().filter(is_wider));
        }
        tops.sort_by(|a, b| b.wide.total_cmp(&a.wide));
        let mut wide = 0.0;
        for top in tops {
            if top.wide <= wide {
                break;
            }
            wide = self.confirmed_along(&way, &top).max(wide);
            if !top.track.is_beside() {
                // It can get wider yet away from the curve.
                let beside = self.beside_curve(way.k, top.t, top.track.side[0], ASIDE);
                let gap = self.widest_uphill(beside, top.track.gap);
                if gap.wide > wide + SAME {
                    wide = self.confirmed(&gap).max(wide);
                }
            }
        }
        wide
    }

    /// The gaps beside a stretch and across it, looked at in the middle of one of its pieces, and which one that is: there as
    /// much is told as anywhere.
    fn tracks(&self, stretch: &[Piece], ends: &[[f64; 2]]) -> (Vec<Track>, usize) {
        let n = stretch.len();
        let roomiest = self.roomiest(stretch).map_or(0, |piece| piece.e);
        let roomiest = stretch.iter().position(|piece| piece.e == roomiest);
        let mut most: (usize, Vec<Track>, usize) = (0, Vec::new(), 0);
        for i in [roomiest.unwrap_or(0), n / 4, 3 * n / 4] {
            let with = &stretch[i].with;
            let t = (ends[i][0] + ends[i][1]) / 2.0;
            let layers = [(0, with.left), (1, with.right)].map(|(side, f)| {
                if self.covered[f] && self.map.clearance[f] >= self.options.thin {
                    self.told(self.beside_curve(with.lead, t, side, ASIDE))
                } else {
                    Some(Vec::new())
                }
            });
            let count = layers.iter().flatten().count();
            if count > most.0 {
                let of = |side: usize| layers[side].as_deref().unwrap_or_default();
                let beside = [0, 1].into_iter().flat_map(|side| {
                    gaps(of(side)).map(move |gap| Track {
                        side: [side; 2],
                        gap,
                    })
                });
                let across = [[0, 1], [1, 0]].into_iter().filter_map(|side| {
                    let gap = [*of(side[0]).last()?, *of(side[1]).first()?];
                    Some(Track { side, gap })
                });
                most = (count, beside.chain(across).collect(), i);
            }
            if count == 2 {
                break;
            }
        }
        (most.1, most.2)
    }

    /// A place `far` (mm) beside curve `k` at `t`, or beside where a loose edge does not tell.
    fn beside_curve(&self, k: usize, t: f64, side: usize, far: f64) -> Vec2 {
        let [x, y] = self.curve_xy(k, t);
        let d = self.curve_direction(k, t);
        let long = d[0].hypot(d[1]).max(1e-300) * if side == 0 { 1.0 } else { -1.0 };
        let off = 1.01 * self.untold_round([x, y]) + far;
        [x - d[1] / long * off, y + d[0] / long * off]
    }

    /// Where a gap is wider than right before and behind on its way. It was looked at in the middle between place `start` and
    /// the next one.
    fn tops(&self, way: &Way, track: Track, start: usize) -> Vec<Top> {
        let (k, at) = (way.k, &way.at);
        let over = |gap: &Gap, t: f64| {
            let places = track.side.map(|side| self.beside_curve(k, t, side, ASIDE));
            self.both_over(gap, places)
        };
        let mut gap_at: Vec<Option<Gap>> = vec![None; at.len()];
        let mut last = track.gap;
        for i in start + 1..at.len() {
            gap_at[i] = over(&last, at[i]);
            last = gap_at[i].unwrap_or(last);
        }
        last = track.gap;
        for i in (0..=start).rev() {
            gap_at[i] = over(&last, at[i]);
            last = gap_at[i].unwrap_or(last);
        }
        let wide = |i: usize| gap_at[i].map_or(f64::NEG_INFINITY, |gap| width(&gap));
        let end = at.len() - 1;
        let mut tops = Vec::new();
        for i in 0..=end {
            let Some(gap) = gap_at[i] else { continue };
            // Where it is the same all along the last digits tell nothing.
            let is_top = (i == 0 || wide(i) > wide(i - 1) + LEVEL)
                && (i == end || wide(i) >= wide(i + 1) - LEVEL);
            if !is_top {
                continue;
            }
            // Between the places next to it, closer and closer.
            let (mut a, mut b) = (at[i.saturating_sub(1)], at[(i + 1).min(end)]);
            let (mut top, mut t) = (gap, at[i]);
            for _ in 0..CLOSER {
                let (x, y) = (a + (b - a) / 3.0, b - (b - a) / 3.0);
                let [p, q] = [x, y].map(|t| over(&top, t));
                let [wp, wq] = [&p, &q].map(|g| g.as_ref().map_or(f64::NEG_INFINITY, width));
                for (g, w, at) in [(p, wp, x), (q, wq, y)] {
                    if let Some(g) = g.filter(|_| w > width(&top)) {
                        (top, t) = (g, at);
                    }
                }
                if wp < wq {
                    a = x;
                } else {
                    b = y;
                }
            }
            let on = self.on_curve(&top, self.curve_xy(k, t));
            tops.push(Top {
                wide: on.unwrap_or(0.0).max(width(&top)),
                t,
                track: Track { gap: top, ..track },
            });
        }
        tops
    }

    /// How wide (mm) a gap on a curve is, 0 if it does not stay open all over a spot that touches the curve.
    fn confirmed_along(&self, way: &Way, top: &Top) -> f64 {
        let (k, side) = (way.k, top.track.side);
        let places = |t: f64, far: f64| side.map(|side| self.beside_curve(k, t, side, far));
        let d = self.curve_direction(k, top.t);
        let step = SPOT / d[0].hypot(d[1]).max(1e-300);
        let away = (0..FARTHER).flat_map(|i| [-1.0, 1.0].map(|way| way * step * 2f64.powi(i)));
        let along = std::iter::once(0.0).chain(away).map(|x| top.t + x);
        let is_on = |t: &f64| *t >= way.at[0] && *t <= way.at[way.at.len() - 1];
        let along: Vec<f64> = along.filter(is_on).collect();
        let seen = along.iter().find_map(|&t| {
            if !top.track.is_beside() {
                return self.seen_at(&round(places(t, ASIDE + SPOT)[0]));
            }
            let at = [t - step, t, t + step].into_iter();
            let spot: Vec<_> = at
                .flat_map(|t| [ASIDE, SPOT].map(|far| places(t, far)))
                .collect();
            self.seen_at(&spot)
        });
        // Whether it is there that was followed, close beside the curve or a little before its end.
        let is_there = || {
            along.iter().take(4).any(|&t| {
                let at = places(t, ASIDE);
                let gap = self.both_over(&top.track.gap, at);
                gap.is_some_and(|gap| self.has_gap(at, width(&gap)))
            })
        };
        seen.map_or(0.0, |seen| if is_there() { top.wide } else { seen })
    }

    /// How wide a gap is right over place `p` of a curve, if its faces reach there. It was looked at close beside that.
    fn on_curve(&self, gap: &Gap, p: Vec2) -> Option<f64> {
        let z = |h: &Hit| {
            let s = &self.faces[h.face];
            let beside = s.at(Pnt2d::new(h.u, h.v));
            let far = distance([beside.x(), beside.y()], p);
            self.follow(s, h, p, far).map(|(_, q)| q.z())
        };
        Some(z(&gap[1])? - z(&gap[0])?)
    }
}

#[cfg(test)]
pub(super) mod tests {
    use std::f64::consts::{FRAC_PI_2, PI};

    use occt_gp::{Ax3, Dir, Pnt, Trsf};
    use occt_topo::Shape;

    use super::super::locate::tests::layer;
    use super::super::Stop;
    use super::*;
    use crate::context::{private_copy, OcctCtx};
    use crate::transforms::transformed;

    #[test]
    fn gaps_along_the_move() {
        let of =
            |z: &[(f64, i32)]| -> Vec<Hit> { z.iter().map(|&(z, sgn)| layer(0, z, sgn)).collect() };
        let three = [
            (0.0, -1),
            (1.0, 1),
            (3.0, -1),
            (4.0, 1),
            (4.5, -1),
            (5.0, 1),
        ];
        assert_eq!(widest_gap(&of(&three)), 2.0);
        let within = [
            (0.0, -1),
            (1.0, -1),
            (2.0, 1),
            (3.0, -1),
            (4.0, 1),
            (5.0, 1),
        ];
        assert_eq!(widest_gap(&of(&within)), 0.0);
    }

    /// 20 mm each way from the origin, without what `hole` makes, which is moved by `at` first.
    pub(in crate::swept) fn cube_without(
        at: [f64; 3],
        hole: impl Fn(&mut OcctCtx) -> usize,
    ) -> Shape {
        made(|c| {
            let cube = c.box3(20.0, 20.0, 20.0).unwrap();
            let hole = hole(c);
            let hole = c.translate(hole, at[0], at[1], at[2]).unwrap();
            c.cut(cube, hole).unwrap()
        })
    }

    pub(in crate::swept) fn made(make: impl Fn(&mut OcctCtx) -> usize) -> Shape {
        let mut ctx = crate::context::empty_ctx();
        let mut c = ctx.pin_mut();
        let part = make(&mut c);
        private_copy(c.shape(part).unwrap()).unwrap()
    }

    /// Of 12 mm, along y and much longer than the cube.
    fn rod(c: &mut OcctCtx) -> usize {
        let rod = c.cylinder(12.0, 80.0).unwrap();
        let rod = c.translate(rod, 0.0, 0.0, -40.0).unwrap();
        c.rotate(rod, 1.0, 0.0, 0.0, FRAC_PI_2).unwrap()
    }

    /// Along y, 24 mm wide below and 6 mm high.
    fn roof(c: &mut OcctCtx) -> usize {
        let side = c.profile(&[-12.0, 0.0, 12.0, 0.0, 0.0, 6.0]).unwrap();
        let roof = c.extrude(side, 80.0).unwrap();
        let roof = c.translate(roof, 0.0, 0.0, -40.0).unwrap();
        c.rotate(roof, 1.0, 0.0, 0.0, FRAC_PI_2).unwrap()
    }

    fn slabs(c: &mut OcctCtx, slabs: &[([f64; 3], [f64; 3])]) -> usize {
        let slab = |&(size, at): &([f64; 3], [f64; 3])| {
            let slab = c.box3(size[0], size[1], size[2]).unwrap();
            c.translate(slab, at[0], at[1], at[2]).unwrap()
        };
        let all: Vec<usize> = slabs.iter().map(slab).collect();
        c.compound(&all).unwrap()
    }

    /// Parts with a gap along z, and how wide it is where it is widest.
    fn parts() -> Vec<(&'static str, Shape, f64)> {
        let ball = |c: &mut OcctCtx| c.sphere(12.0).unwrap();
        // Of a ball or a round groove of radius 6 whose middle is `off` outside of the cube.
        let chord = |off: f64| 2.0 * (36.0 - off * off).sqrt();
        vec![
            (
                "inside of a face",
                cube_without([7.3, 11.7, 10.0], ball),
                12.0,
            ),
            (
                "under a groove's top",
                cube_without([7.7, 10.0, 10.0], rod),
                12.0,
            ),
            (
                "over the outline",
                cube_without([-2.0, 10.0, 10.0], rod),
                chord(2.0),
            ),
            (
                "at a place of the outline",
                cube_without([-2.0, 11.3, 10.0], ball),
                chord(2.0),
            ),
            (
                "at a corner",
                cube_without([-2.0, -1.0, 10.0], ball),
                chord(5f64.sqrt()),
            ),
            (
                "at a tip",
                cube_without([9.0, 10.2, 5.0], |c| c.cone(6.0, 0.0, 9.0).unwrap()),
                9.0,
            ),
            (
                "where two edges cross",
                cube_without([9.1, 11.3, 10.0], |c| {
                    let above = roof(c);
                    let below = roof(c);
                    let below = c.rotate(below, 1.0, 0.0, 0.0, PI).unwrap();
                    let below = c.rotate(below, 0.0, 0.0, 1.0, FRAC_PI_2).unwrap();
                    c.fuse(above, below).unwrap()
                }),
                12.0,
            ),
            (
                "beside what is between",
                made(|c| {
                    let slab = [20.0, 20.0, 3.0];
                    let half = [12.0, 20.0, 1.0];
                    let at = |z: f64| [0.0, 0.0, z];
                    slabs(c, &[(slab, at(0.0)), (half, at(7.0)), (slab, at(12.0))])
                }),
                9.0,
            ),
            (
                "from one part to the one beside it",
                made(|c| slabs(c, &[([10.0; 3], [0.0; 3]), ([10.0; 3], [10.0, 0.0, 20.0])])),
                10.0,
            ),
            (
                "there, and wider at one end",
                made(|c| {
                    let side = c
                        .profile(&[0.0, 0.0, 10.0, 0.0, 10.0, 4.0, 0.0, 10.0])
                        .unwrap();
                    let wedge = c.extrude(side, 10.0).unwrap();
                    let wedge = c.rotate(wedge, 1.0, 0.0, 0.0, FRAC_PI_2).unwrap();
                    let wedge = c.translate(wedge, 0.0, 10.0, 0.0).unwrap();
                    let beside = slabs(c, &[([10.0; 3], [0.0, 10.0, 17.0])]);
                    c.compound(&[wedge, beside]).unwrap()
                }),
                13.0,
            ),
        ]
    }

    fn needed(part: &Shape, travel: f64) -> f64 {
        let mut sweep = Sweep::default();
        match sweep.run(part, travel) {
            Ok(_) => 0.0,
            Err(Stop::Gap(wide)) => wide,
            Err(other) => panic!("{other:?}"),
        }
    }

    #[test]
    fn a_gap_is_told_where_it_is_widest() {
        for (place, part, wide) in parts() {
            for travel in [0.1, wide / 2.0, wide - 0.01] {
                let told = needed(&part, travel);
                assert!((told - wide).abs() < 1e-4, "{place}: {told}, not {wide}");
            }
            for travel in [wide, wide + 0.01] {
                assert_eq!(needed(&part, travel), 0.0, "{place}");
            }
        }
    }

    #[test]
    fn a_gap_stays_as_wide_when_the_part_is_turned() {
        let along = Dir::new(1.0, 2.0, 3.0).unwrap();
        let mut turn = Trsf::default();
        turn.set_transformation_to(&Ax3::from_pnt_dir(Pnt::new(0.0, 0.0, 0.0), along));
        let back = turn.inverted().unwrap();
        for (place, part, wide) in parts() {
            // Turned to and fro, it has the numbers of a turned one.
            let part = transformed(&transformed(&part, &turn).unwrap(), &back).unwrap();
            let told = needed(&part, 0.7 * wide);
            assert!((told - wide).abs() < 1e-4, "{place}: {told}, not {wide}");
        }
    }

    #[test]
    fn a_gap_that_stays_open_by_less_than_the_volume_is_exact_is_filled() {
        let part = cube_without([7.3, 11.7, 10.0], |c| c.sphere(12.0).unwrap());
        assert_eq!(needed(&part, 12.0 - 0.9 * LEFT_OPEN), 0.0);
        assert!(needed(&part, 12.0 - 1.1 * LEFT_OPEN) > 11.999);
    }

    /// Where the two rims of the hole cross a line runs into its wall below and out of it above, with all of the cube's height
    /// between. So it does in a strip beside that place, of `(20 lean)^2 / 48` mm at its widest.
    #[test]
    fn a_gap_over_next_to_nothing_is_filled() {
        let leaning = |lean: f64| {
            cube_without([10.0, 10.0, 0.0], |c| {
                let hole = c.cylinder(12.0, 80.0).unwrap();
                let hole = c.translate(hole, 0.0, 0.0, -40.0).unwrap();
                c.rotate(hole, 0.3, 1.0, 0.0, lean).unwrap()
            })
        };
        for lean in [1e-4, 2e-3, 1e-2] {
            assert_eq!(needed(&leaning(lean), 5.0), 0.0, "{lean}");
        }
        for lean in [0.03, 0.1] {
            let told = needed(&leaning(lean), 5.0);
            assert!((told - 20.0).abs() < 1e-3, "{lean}: {told}");
            assert_eq!(needed(&leaning(lean), 20.0), 0.0, "{lean}");
        }
    }

    #[test]
    fn the_way_uphill_ends_where_a_gap_is_widest() {
        // Bent by 1 along x and by 3 along y, and highest 2 mm to the right and 1 mm down.
        let level = Slope {
            rise: [0.0; 2],
            bend: [0.0; 3],
        };
        let high = Slope {
            rise: [2.0, -3.0],
            bend: [-1.0, 0.0, -3.0],
        };
        let [x, y] = Slope::uphill(&level, &high, 10.0).unwrap();
        assert!((x - 2.0).abs() < 1e-12 && (y + 1.0).abs() < 1e-12);
        // Not that far, and on a saddle not back to its middle.
        let [x, y] = Slope::uphill(&level, &high, 0.5).unwrap();
        assert!(x.hypot(y) <= 0.5 && x > 0.0 && y < 0.0);
        let saddle = Slope {
            rise: [2.0, -3.0],
            bend: [1.0, 0.0, -3.0],
        };
        let [x, y] = Slope::uphill(&level, &saddle, 0.5).unwrap();
        assert!(x.hypot(y) <= 0.5 && x > 0.0 && y < 0.0);
        assert!(Slope::uphill(&level, &level, 1.0).is_none());
    }
}
