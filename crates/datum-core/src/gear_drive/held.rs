//! Whether the teeth of two finished gears cover the whole way: along their line of contact one pair of teeth follows the
//! other, and together the stretches on which they touch must leave no gap. How the flanks pass along that line is told by a
//! [`Passing`]: [`super::parallel`] has one, and [`super::crossed`].

use super::flanks::{Flank, Flanks, Strip};
use super::{GearDrive, ON_GEAR_MM};
use crate::mechanism::gears::gcd;
use std::collections::BTreeMap;
use std::f64::consts::TAU;

/// The most stretches of flank, on all pairs of teeth of two gears, that are looked at.
const MOST_TOUCHES: usize = 1_000_000;

/// How the teeth of two finished gears hold each other over the whole way.
#[derive(Clone, Debug, PartialEq)]
pub(crate) enum Hold {
    /// All the way. A pair of teeth touches over so many pitches, the mean of all pairs on the way: the contact ratio.
    /// Tips touch up to `early` mm (along the pitch circles) before the flanks would, and where no flanks touch the driven
    /// gear lags by up to `lag` mm.
    Whole { ratio: f64, early: f64, lag: f64 },
    /// Not all the way: the gap that is nearest to where the gears are drawn.
    Gap(Gap),
    /// They cannot turn: what the message says.
    Blocked(String),
    /// More pairs of teeth than are looked at.
    TooMany,
}

/// What is asked of the teeth of two finished gears.
#[derive(Clone, Copy)]
pub(super) struct Ask {
    /// The way of the first gear (rad; `None`: any angle).
    pub(super) turn: Option<[f64; 2]>,
    /// How much width (mm) the teeth that touch at one time have to share.
    pub(super) least: f64,
    pub(super) wanted: Wanted,
    /// How far (mm along the line of contact) the driven gear may be behind.
    pub(super) lag: f64,
}

/// Which of the gaps on a way is asked for.
#[derive(Clone, Copy)]
pub(super) enum Wanted {
    /// The nearest to where the gears are drawn.
    Nearest,
    /// The longest one, with what of it lies up to [`BEYOND`] past the ends of the way.
    Longest,
}

/// How far (tooth pitches) a gap is followed past the end of the way that it reaches into. A longer one lets a tooth past the
/// next one of the mate ([`GearDrive::off_held`]).
const BEYOND: f64 = 0.5;

/// A stretch of the way on which too little of the teeth touches, with the driven gear behind by as much as is asked.
#[derive(Clone, Debug, PartialEq)]
pub(crate) struct Gap {
    /// Where it begins, as the turn (rad) of the first gear about its own `+Z` from where it is drawn.
    pub(crate) turn: f64,
    /// How long it is, in tooth pitches.
    pub(crate) pitches: f64,
    /// The width (mm) that the touching teeth have to share; `None`: they touch in points.
    pub(crate) least: Option<f64>,
    /// The teeth that would touch there as they are drawn and do not have the flank for it.
    pub(crate) short: Vec<Short>,
}

/// A tooth that is not there where it is needed.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) struct Short {
    pub(crate) side: usize,
    /// Counted from the one on the gear's own `+X`, the way it turns; in a ring gear the spaces are counted.
    pub(crate) tooth: usize,
    /// Where the middle of that tooth is drawn (rad, on the lower face; of a ring gear the tooth beside the space).
    pub(crate) angle: f64,
    /// Where the other gear would touch it.
    pub(crate) at: Spot,
    /// The radii at which enough of the flank is there; `None`: at none.
    pub(crate) there: Option<[f64; 2]>,
}

/// How two flanks touch while they run on along the line of contact: over no width at `at[0]`, over `width` (mm) from
/// `at[1]` to `at[2]`, over none again at `at[3]`. (Straight teeth do so over all of it at once.)
#[derive(Clone, Copy, Debug, PartialEq)]
pub(super) struct Touch {
    pub(super) at: [f64; 4],
    pub(super) width: f64,
}

impl Touch {
    /// Where the flanks are both there from `s[0]` to `s[1]` on the line at the heights `h`, and the contact moves by
    /// `rise` on the line for each mm going up.
    pub(super) fn of(s: [f64; 2], h: [f64; 2], rise: f64) -> Touch {
        let up = [rise * h[0], rise * h[1]];
        let [least, most] = [up[0].min(up[1]), up[0].max(up[1])];
        let inner = [s[0] - least, s[1] - most];
        let steep = (s[1] - s[0]) / rise.abs();
        Touch {
            at: [
                s[0] - most,
                inner[0].min(inner[1]),
                inner[0].max(inner[1]),
                s[1] - least,
            ],
            width: (h[1] - h[0]).min(steep),
        }
    }

    fn moved(self, by: f64) -> Touch {
        Touch {
            at: self.at.map(|x| x + by),
            ..self
        }
    }

    fn width_at(&self, x: f64) -> f64 {
        let [a, b, c, d] = self.at;
        if x <= a || x >= d {
            0.0
        } else if x < b {
            self.width * (x - a) / (b - a)
        } else if x > c {
            self.width * (d - x) / (d - c)
        } else {
            self.width
        }
    }
}

/// The stretches of `from..to` on which `touches` have less than `least` (mm) of width in all.
fn too_little(mut touches: Vec<Touch>, [from, to]: [f64; 2], least: f64) -> Vec<[f64; 2]> {
    let mut stops: Vec<f64> = touches.iter().flat_map(|t| t.at).collect();
    stops.retain(|x| *x > from && *x < to);
    stops.extend([from, to]);
    stops.sort_by(f64::total_cmp);
    stops.dedup();
    touches.sort_by(|a, b| b.at[0].total_cmp(&a.at[0]));
    let mut now: Vec<Touch> = Vec::new();
    let mut gaps: Vec<[f64; 2]> = Vec::new();
    for [lo, hi] in stops.array_windows() {
        while touches.last().is_some_and(|t| t.at[0] <= *lo) {
            now.extend(touches.pop());
        }
        now.retain(|t| t.at[3] > *lo);
        // (The width goes straight from one stop to the next one, and may jump there.)
        let width = |part: f64| {
            now.iter()
                .map(|t| t.width_at(lo + part * (hi - lo)))
                .sum::<f64>()
                - least
        };
        let (near, far) = (width(0.25), width(0.75));
        let ends = [1.5 * near - 0.5 * far, 1.5 * far - 0.5 * near];
        let crossing = lo + (hi - lo) * ends[0] / (ends[0] - ends[1]);
        let gap = match (ends[0] < 0.0, ends[1] < 0.0) {
            (false, false) => continue,
            (true, true) => [*lo, *hi],
            (true, false) => [*lo, crossing],
            (false, true) => [crossing, *hi],
        };
        match gaps.last_mut() {
            Some(last) if gap[0] <= last[1] => last[1] = gap[1],
            _ => gaps.push(gap),
        }
    }
    gaps.retain(|g| g[1] - g[0] > 1e-9);
    gaps
}

/// The length of the stretches on which any of `touches` has some width.
fn length_of(touches: &[Touch]) -> f64 {
    let mut ends: Vec<[f64; 2]> = touches.iter().map(|t| [t.at[0], t.at[3]]).collect();
    ends.sort_by(|a, b| a[0].total_cmp(&b[0]));
    let (mut sum, mut reached) = (0.0, f64::NEG_INFINITY);
    for [lo, hi] in ends {
        sum += (hi - lo.max(reached)).max(0.0);
        reached = reached.max(hi);
    }
    sum
}

/// Where a flank is touched.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) struct Spot {
    /// How far (mm) from the axis of the gear.
    pub(crate) r: f64,
    /// How high (mm) in its own frame, where teeth touch in a point.
    pub(crate) z: Option<f64>,
}

/// How the flanks of one side of two gears pass each other along their line of contact, as the gears are drawn. A place on
/// the line is told in mm along it.
pub(super) trait Passing {
    /// From one pair of teeth to the next.
    fn pitch(&self) -> f64;
    /// Where the first gear's flank of the pair 0 passes; the pair `k` is `k` pitches farther.
    fn first(&self) -> f64;
    /// How far the flanks of the first gear run on for a turn of it (per rad, about its own `+Z`).
    fn rate(&self) -> f64;
    /// How far the second gear's flank of a pair is ahead of the first one's.
    fn apart(&self) -> f64;
    /// The two teeth of a pair, as [`Flanks::of`] counts them, though not only from 0 on.
    fn pair(&self, step: i64) -> [i64; 2];
    /// Which flank of a tooth it is, on either gear.
    fn sides(&self) -> [usize; 2];
    /// Two flanks as [`Self::touches`] takes them.
    type Met;
    fn met(&self, of: [&Flank; 2]) -> Self::Met;
    /// Where two flanks touch, wherever on the line, with the second gear up to `lag` mm (along the line) behind; for teeth
    /// that touch over some width counted from where the pair passes height 0 of the first gear. `beside`: the pair that
    /// comes before and the one behind it: the edge of a tooth pushes on only up to the next pair.
    fn touches(&self, met: &Self::Met, lag: f64, beside: Option<[&Self::Met; 2]>) -> Vec<Touch>;
    /// Where the two gears are touched by drawn flanks (`whole`) that have run on to `at`.
    fn spots(&self, whole: &[Touch], at: f64) -> Option<[Spot; 2]>;
    /// Whether gear `side` has enough of its flank over the radii of `strip` for a touch at `spot`.
    fn enough(&self, side: usize, strip: &Strip, spot: &Spot, least: f64) -> bool;
    /// What the message says of the width that is needed.
    fn told(&self, least: f64) -> Option<f64>;
}

impl GearDrive {
    /// The contact ratio ([`Hold::Whole`]) and the gap that is `wanted`: where the teeth share less than `least` mm of
    /// width with the driven gear up to `lag` mm (along the line of contact) behind. `None`: too much to look at.
    pub(super) fn held<P: Passing>(
        &self,
        line: &P,
        flanks: [&Flanks; 2],
        Ask {
            turn,
            least,
            wanted,
            lag,
        }: Ask,
    ) -> Option<(f64, Option<Gap>)> {
        let teeth = self.gears.map(|g| i64::from(g.teeth.max(1)));
        let common = gcd(teeth[0].into(), teeth[1].into());
        let (pitch, first, apart) = (line.pitch(), line.first(), line.apart());
        let around = i128::from(teeth[0]) / common * i128::from(teeth[1]);
        // How far the flanks of the first gear run on along the line. Either gear may be the one that stands as the ranges
        // say: the first one is then ahead by as much as its flank is away from the other one's.
        let behind: f64 = self.gears.iter().map(|g| g.stands_back()).sum();
        let ahead = apart.max(0.0) + behind + lag + ON_GEAR_MM;
        let half = 0.5 * around as f64 * pitch;
        let beyond = match wanted {
            Wanted::Longest => BEYOND * pitch,
            Wanted::Nearest => 0.0,
        };
        let way = match turn {
            Some(turn) => {
                let ends = turn.map(|t| line.rate() * t);
                let lo = ends[0].min(ends[1]) + apart.min(0.0) - ON_GEAR_MM;
                let hi = ends[0].max(ends[1]) + ahead;
                if hi - lo < 2.0 * half {
                    (lo, hi)
                } else {
                    (-half, half)
                }
            }
            None => (-half, half),
        };
        let (from, to) = (way.0 - beyond, way.1 + beyond);
        // The pair that passes the line `step` pitches after the first one touches it at `first + step · pitch` where the
        // flanks have run on by 0.
        let drawn = self.gears.map(|gear| Flanks::drawn(&gear));
        let whole = line.met([&drawn[0].kinds[0], &drawn[1].kinds[0]]);
        let whole = line.touches(&whole, 0.0, None);
        let zone = [
            whole.iter().map(|t| t.at[0]).fold(f64::INFINITY, f64::min),
            whole
                .iter()
                .map(|t| t.at[3])
                .fold(f64::NEG_INFINITY, f64::max),
        ];
        // (An edge pushes on by less than a pitch.)
        let more = if lag > 0.0 { pitch } else { 0.0 };
        let steps = [
            (zone[0] - more - first - to) / pitch,
            (zone[1] + more - first - from) / pitch,
        ];
        if !(steps[1] - steps[0]).is_finite() || steps[1] - steps[0] > MOST_TOUCHES as f64 {
            return None;
        }
        let steps = steps[0].floor() as i64..=steps[1].ceil() as i64;
        let sides = line.sides();
        let pair = |step: i64| {
            let numbers = line.pair(step);
            [0, 1].map(|k| numbers[k].rem_euclid(teeth[k]) as usize)
        };
        let kinds_of = |step: i64| {
            let [n, m] = pair(step);
            Some([
                flanks[0].of.get(n)?[sides[0]],
                flanks[1].of.get(m)?[sides[1]],
            ])
        };
        let mut met: BTreeMap<[usize; 2], P::Met> = BTreeMap::new();
        for step in steps.start() - 1..=steps.end() + 1 {
            let kinds = kinds_of(step)?;
            met.entry(kinds).or_insert_with(|| {
                line.met([&flanks[0].kinds[kinds[0]], &flanks[1].kinds[kinds[1]]])
            });
        }
        let mut known: BTreeMap<[[usize; 2]; 3], (Vec<Touch>, f64)> = BTreeMap::new();
        let mut all: Vec<Touch> = Vec::new();
        let (mut pairs, mut length) = (0u32, 0.0);
        for step in steps.clone() {
            // (A pair takes over from the one that is a step farther on the line, and hands on to the one a step back.)
            let kinds = [kinds_of(step + 1)?, kinds_of(step)?, kinds_of(step - 1)?];
            let (there, long) = known.entry(kinds).or_insert_with(|| {
                let [before, own, behind] = kinds.map(|k| &met[&k]);
                let there = line.touches(own, lag, Some([before, behind]));
                let long = length_of(&there);
                (there, long)
            });
            let start = first + step as f64 * pitch;
            let new = there.iter().map(|t| t.moved(-start));
            all.extend(new.filter(|t| t.at[3] > from && t.at[0] < to));
            // (A pair that would touch and does not counts as one that touches nowhere, and on a way all round each once.)
            let is_new = turn.is_some() || i128::from(pairs) < around;
            if is_new && zone[1] - start > from && zone[0] - start < to {
                pairs += 1;
                length += *long;
            }
            if all.len() > MOST_TOUCHES {
                return None;
            }
        }
        let ratio = length / f64::from(pairs.max(1)) / pitch;
        let near = |g: &[f64; 2]| match wanted {
            Wanted::Longest => g[0] - g[1],
            Wanted::Nearest if g[0] > 0.0 => g[0],
            Wanted::Nearest => (-g[1]).max(0.0),
        };
        let gaps = too_little(all, [from, to], least);
        let gaps = gaps.into_iter().filter(|g| g[1] > way.0 && g[0] < way.1);
        let nearest = gaps.min_by(|a, b| near(a).total_cmp(&near(b)));
        let gap = nearest.map(|g| {
            let middle = 0.5 * (g[0] + g[1]);
            let begins = if g[0] > 0.0 { g[0] } else { g[1].min(0.0) };
            let mut short = Vec::new();
            for step in steps {
                let at = middle + first + step as f64 * pitch;
                let Some(spots) = line.spots(&whole, at) else {
                    continue;
                };
                let teeth = pair(step);
                for side in [0, 1] {
                    let spot = spots[side];
                    let flank = &flanks[side].kinds[flanks[side].of[teeth[side]][sides[side]]];
                    let enough = flank.iter().filter(|s| line.enough(side, s, &spot, least));
                    let there: Vec<[f64; 2]> = enough.map(|s| s.r).collect();
                    if !there.iter().any(|r| r[0] <= spot.r && spot.r <= r[1]) {
                        let gear = &self.gears[side];
                        // (Beside the space, on the side of the flank.)
                        let beside = match (gear.ring, sides[side]) {
                            (false, _) => 0.0,
                            (true, 0) => 0.5,
                            (true, _) => -0.5,
                        };
                        short.push(Short {
                            side,
                            tooth: teeth[side],
                            angle: ((teeth[side] as f64 + beside) * TAU / f64::from(gear.teeth))
                                .rem_euclid(TAU),
                            at: spot,
                            there: there.first().zip(there.last()).map(|(a, b)| [a[0], b[1]]),
                        });
                    }
                }
            }
            Gap {
                turn: begins / line.rate(),
                pitches: (g[1] - g[0]) / pitch,
                least: line.told(least),
                short,
            }
        });
        Some((ratio, gap))
    }
}
