//! Gears on parallel axes: spur gears.

use super::flanks::{Flank, Flanks};
use super::{Gear, GearDrive, Misfit, Pitch, ON_GEAR_MM};
use crate::assembly::Transform;
use crate::collide::{add, cross, dot, scale, sub};
use crate::mechanism::gears::gcd;
use std::collections::BTreeMap;
use std::f64::consts::{PI, TAU};

/// How much farther than drawn (mm) the axes of two gears may get in a turn: each pivot up to [`ON_GEAR_MM`]
/// beside the axis of its gear, drawn on the near side of it.
const RUN_OUT_MM: f64 = 4.0 * ON_GEAR_MM;

/// How the two gears of a [`GearDrive`] sit to each other in one pose.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct MeshGeometry {
    /// The angle between the two axes, as lines.
    pub tilt: f64,
    /// The distance of the axes.
    pub distance: f64,
    /// The part of the axis that both faces cover (negative: how far they are apart).
    pub overlap: f64,
    /// Between the flanks, along the working pitch circle; negative: they overlap by that.
    pub play: f64,
    /// The least gap between the tips of one gear and the roots of the other.
    pub root_gap: f64,
    /// How many pairs of teeth touch on average.
    pub contact_ratio: f64,
    /// How far a tooth stands off the middle of the other gear's gap, along the working pitch
    /// circle, and the turn of the second gear about its own `+Z` that brings it there.
    pub phase: f64,
    pub repair: f64,
}

fn inv(a: f64) -> f64 {
    a.tan() - a
}

/// `x` in `(−p/2, p/2]`.
fn wrap(x: f64, p: f64) -> f64 {
    x - p * (x / p).round()
}

/// The pitch point of two gears on parallel axes. `None`: both axes are one line.
pub(super) fn pitch(drive: &GearDrive, [a, b]: &[Transform; 2]) -> Option<Pitch> {
    let axis = a.z_axis();
    let between = sub(b.trans, a.trans);
    let across = sub(between, scale(axis, dot(between, axis)));
    let distance = dot(across, across).sqrt();
    if distance < ON_GEAR_MM {
        return None;
    }
    // (The pitch circles divide the distance as the teeth do.)
    let [own, other] = drive.gears.map(|g| f64::from(g.teeth));
    Some(Pitch {
        point: add(a.trans, scale(across, own / (own + other))),
        normal: cross(axis, across),
    })
}

impl GearDrive {
    /// The module and the pressure angle, which both gears have.
    fn form(&self) -> (f64, f64) {
        (self.gears[0].module, self.gears[0].pressure_angle)
    }

    /// The distance of the axes at which the pitch circles touch: no play.
    pub fn nominal_distance(&self) -> f64 {
        self.gears[0].pitch_radius() + self.gears[1].pitch_radius()
    }

    /// How much of their faces the gears have to share.
    pub fn least_overlap(&self) -> f64 {
        let [a, b] = self.gears.map(|g| g.width);
        self.form().0.min(a).min(b)
    }

    /// The pressure angle at which the gears work with their axes `distance` apart.
    fn working_angle(&self, distance: f64) -> f64 {
        let cos = self.nominal_distance() / distance * self.form().1.cos();
        cos.min(1.0).acos()
    }

    /// [`MeshGeometry::play`] with the axes `distance` apart.
    pub fn play(&self, distance: f64) -> f64 {
        // (What the teeth are thinner is given along the pitch circles.)
        let thinner: f64 = self.gears.iter().map(|g| g.backlash).sum();
        2.0 * distance * (inv(self.working_angle(distance)) - inv(self.form().1))
            + thinner * distance / self.nominal_distance()
    }

    /// [`MeshGeometry::contact_ratio`] with the axes `distance` apart: the part of the line of contact that
    /// lies on the drawn flanks of both gears, in base pitches.
    pub fn contact_ratio(&self, distance: f64) -> f64 {
        let whole = distance * self.working_angle(distance).sin();
        // Along that line from where it leaves the base circle: where the flank begins and where it ends.
        let [a, b] = self.gears.map(|gear| {
            let radii = gear.radii();
            let profile = gear.profile();
            let tip = profile.iter().map(|p| p.0.hypot(p.1)).fold(0.0, f64::max);
            [radii.base.max(radii.dedendum), tip]
                .map(|r| (r * r - radii.base * radii.base).max(0.0).sqrt())
        });
        let active = a[1].min(whole - b[0]) - a[0].max(whole - b[1]);
        let (module, angle) = self.form();
        active.max(0.0) / (PI * module * angle.cos())
    }

    /// The gears with their own frames at `frames`, in one common frame.
    pub fn geometry(&self, frames: &[Transform; 2]) -> MeshGeometry {
        let [a, b] = frames;
        let [za, zb] = [a.z_axis(), b.z_axis()];
        let between = sub(b.trans, a.trans);
        let along = dot(between, za);
        let across = sub(between, scale(za, along));
        let distance = dot(across, across).sqrt();
        let c = cross(za, zb);
        let tilt = dot(c, c).sqrt().atan2(dot(za, zb).abs());

        let sense = dot(za, zb).signum();
        let end = along + sense * self.gears[1].width;
        let overlap = along.max(end).min(self.gears[0].width) - along.min(end).max(0.0);

        let [ra, rb] = self.gears.map(|gear| gear.radii());
        let root_gap = distance - (ra.addendum + rb.dedendum).max(rb.addendum + ra.dedendum);

        // The teeth of a gear where it faces the other one, counted about its own axis: 0 where a
        // tooth stands there, half a turn where a gap does.
        let facing = |frame: &Transform, d: [f64; 3], teeth: u32| {
            let d = frame.inverse().apply_dir(d);
            f64::from(teeth) * d[1].atan2(d[0])
        };
        let seen_from_a = facing(a, across, self.gears[0].teeth);
        let seen_from_b = facing(b, scale(across, -1.0), self.gears[1].teeth);
        // Both about the axis of A: a tooth of the one meets a gap of the other.
        let off = wrap(seen_from_a + sense * seen_from_b - PI, TAU);
        let [z0, z1] = self.gears.map(|g| f64::from(g.teeth));
        MeshGeometry {
            tilt,
            distance,
            overlap,
            play: self.play(distance),
            root_gap,
            contact_ratio: self.contact_ratio(distance),
            phase: off * distance / (z0 + z1),
            repair: sense * off / z1,
        }
    }
}

/// The first thing that keeps two gears from meshing.
pub(super) fn misfit(drive: &GearDrive, g: &MeshGeometry) -> Option<Misfit> {
    let (m, nominal) = (drive.form().0, drive.nominal_distance());
    let tilted = g.tilt * drive.gears[0].reach().max(drive.gears[1].reach());
    if tilted > ON_GEAR_MM {
        return Some((
            "E0526",
            format!(
                "the axes of the two gears are {:.4}° apart, {tilted:.4}mm at the teeth: spur gears mesh on \
                 parallel axes (within {ON_GEAR_MM}mm)",
                g.tilt.to_degrees()
            ),
        ));
    }
    let distance = format!(
        "the axes are {:.4}mm apart, {:.4}mm {} than the two pitch radii ({:.4}mm + {:.4}mm = {nominal:.4}mm)",
        g.distance,
        (g.distance - nominal).abs(),
        if g.distance < nominal { "less" } else { "more" },
        drive.gears[0].pitch_radius(),
        drive.gears[1].pitch_radius(),
    );
    if g.play < -2.0 * ON_GEAR_MM || g.root_gap < -ON_GEAR_MM {
        return Some((
            "E0526",
            format!(
                "{distance}: the teeth are pressed into each other. Move the axes apart to {nominal:.4}mm and a \
                 little more for the play"
            ),
        ));
    }
    if g.distance - nominal > 0.5 * m + 1e-9 {
        return Some((
            "E0526",
            format!(
                "{distance}: the gears do not mesh. At most {:.4}mm (half a module) more is left as play: move \
                 them to {nominal:.4}mm and a little more",
                0.5 * m
            ),
        ));
    }
    let ratio = drive.contact_ratio(g.distance + RUN_OUT_MM);
    if ratio < 1.0 {
        return Some((
            "E0526",
            format!(
                "{distance}: the next pair of teeth meets only after the last one has let go (contact ratio \
                 {ratio:.3} with the axes {RUN_OUT_MM}mm farther apart, which a pivot beside the axis of its gear \
                 can do in a turn; at least 1 is needed), so the gears do not turn each other evenly. Move the \
                 axes closer, or take more teeth"
            ),
        ));
    }
    let least = drive.least_overlap();
    if g.overlap < least - ON_GEAR_MM {
        return Some((
            "E0526",
            match g.overlap > 0.0 {
                true => format!(
                    "the faces of the gears overlap by {:.4}mm along the axis, less than the {least:.4}mm that \
                     they need (a module, or the narrower face): move one gear along its axis",
                    g.overlap
                ),
                false => format!(
                    "the faces of the gears are {:.4}mm apart along the axis, so no tooth meets another: move one \
                     gear along its axis",
                    -g.overlap
                ),
            },
        ));
    }
    let play = 0.5 * g.play.max(0.0);
    if g.phase.abs() > play + ON_GEAR_MM {
        let teeth: f64 = drive.gears.iter().map(|g| f64::from(g.teeth)).sum();
        let pitch = TAU * g.distance / teeth;
        return Some((
            "E0527",
            format!(
                "a tooth stands {:.4}mm ({:.3} of a tooth pitch) off the middle of the other gear's gap, more \
                 than the {play:.4}mm that the play leaves{}. Turn the second gear by {:.4}° about its own axis \
                 (`rotate(gear, 0, 0, 1, …)` before it is moved)",
                g.phase.abs(),
                g.phase.abs() / pitch,
                if g.phase.abs() > 0.35 * pitch { ": a tooth on a tooth" } else { "" },
                g.repair.to_degrees()
            ),
        ));
    }
    None
}

/// The most pairs of teeth of two gears that are looked at.
const MOST_PAIRS: u64 = 1_000_000;

/// How the teeth of two finished gears hold each other over the whole way.
#[derive(Clone, Debug, PartialEq)]
pub(crate) enum Hold {
    /// All the way. A pair of teeth holds over so many pitches, the mean of all pairs on the way: the contact ratio.
    Whole { ratio: f64 },
    /// Not all the way: the gap that is nearest to where the gears are drawn.
    Gap(Gap),
    /// More pairs of teeth than are looked at.
    TooMany,
}

/// A stretch of the way on which no two teeth touch.
#[derive(Clone, Debug, PartialEq)]
pub(crate) struct Gap {
    /// Where it begins, as the turn (rad) of the first gear about its own `+Z` from where it is drawn.
    pub(crate) turn: f64,
    /// How long it is, in tooth pitches.
    pub(crate) pitches: f64,
    /// The teeth that would touch there as they are drawn and do not have the flank for it.
    pub(crate) short: Vec<Short>,
}

/// A tooth that is not there where it is needed.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) struct Short {
    pub(crate) side: usize,
    /// Counted from the one on the gear's own `+X`, the way it turns.
    pub(crate) tooth: usize,
    /// The radius at which the other gear would touch it (mm).
    pub(crate) at: f64,
    /// The radii at which enough of the flank is there; `None`: at none.
    pub(crate) there: Option<[f64; 2]>,
}

impl Gear {
    /// The angle (rad) from the middle of a tooth to where its flank leaves the base circle.
    fn base_angle(&self) -> f64 {
        // (Read off the tip of the drawn flank, so also where the teeth are thinner.)
        let base = self.radii().base;
        self.flank().first().map_or(0.0, |[x, y]| {
            y.atan2(*x) + inv((base / x.hypot(*y)).min(1.0).acos())
        })
    }
}

/// Along the line of contact (mm): from where it leaves the base circle of the first gear to that of the second.
struct Line {
    /// The distance of the axes it belongs to.
    distance: f64,
    length: f64,
    base: [f64; 2],
    /// The way between two teeth.
    pitch: f64,
    /// Where tooth 0 of the first gear touches it in the drawn pose, and which tooth of the second one it meets.
    first: f64,
    meets: i64,
    /// `+1`: the flanks that look the way the first gear turns; `-1`: the others.
    way: f64,
}

/// What two gears on parallel axes are to each other: angles about the axis of the first one, from the line
/// between the axes, and heights along that axis.
struct Facing {
    /// Of the tooth on `+X` of each gear.
    angle: [f64; 2],
    /// Whether the second gear's own `+Z` points the other way.
    over: bool,
    /// The height of the second gear's frame.
    along: f64,
}

impl Facing {
    /// The height along the first gear's axis of a height `z` of the second gear.
    fn height(&self, z: [f64; 2]) -> [f64; 2] {
        match self.over {
            true => [self.along - z[1], self.along - z[0]],
            false => [self.along + z[0], self.along + z[1]],
        }
    }
}

impl GearDrive {
    fn facing([a, b]: &[Transform; 2]) -> Facing {
        let axis = a.z_axis();
        let between = sub(b.trans, a.trans);
        let along = dot(between, axis);
        let across = sub(between, scale(axis, along));
        let seen = |gear: &Transform| {
            let d = gear.inverse().apply_dir(across);
            d[1].atan2(d[0])
        };
        let over = dot(axis, b.z_axis()) < 0.0;
        Facing {
            angle: [-seen(a), if over { seen(b) } else { -seen(b) }],
            over,
            along,
        }
    }

    fn line(&self, facing: &Facing, distance: f64, way: f64) -> Line {
        let base = self.gears.map(|g| g.radii().base);
        let from = self.gears.map(|g| g.base_angle());
        let working = ((base[0] + base[1]) / distance).min(1.0).acos();
        let length = distance * working.sin();
        let pitch = TAU * base[0] / f64::from(self.gears[0].teeth);
        let first = base[0] * (way * facing.angle[0] + from[0] + working);
        // The same of the second gear, from its own end of the line.
        let other = base[1] * (way * facing.angle[1] + from[1] + working - PI);
        let turned = if facing.over { -way } else { way };
        let meets = turned * ((length - first - other) / pitch).round();
        Line {
            distance,
            length,
            base,
            pitch,
            first,
            meets: meets as i64,
            way,
        }
    }

    /// Whether the teeth of the finished gears hold each other while the first gear turns from `turn[0]` to
    /// `turn[1]` (rad, about its own `+Z`, from where it is drawn; `None`: any angle), with the axes as far apart
    /// as they are drawn and as a pivot beside its axis takes them. The gears have to fit ([`GearDrive::misfit`]).
    ///
    /// Teeth touch along the line of contact, one pair after the other. A pair holds where both flanks are there
    /// at the same place of it over enough of their width. The stretches of all pairs together have to cover the
    /// way, whichever of the two gears pushes the other and whichever way they turn.
    pub(crate) fn hold(
        &self,
        frames: &[Transform; 2],
        flanks: [&Flanks; 2],
        turn: Option<[f64; 2]>,
    ) -> Hold {
        let facing = Self::facing(frames);
        let distance = self.geometry(frames).distance;
        let mut ratio = f64::INFINITY;
        let mut gap: Option<Gap> = None;
        for off in [0.0, -RUN_OUT_MM, RUN_OUT_MM] {
            for way in [1.0, -1.0] {
                let line = self.line(&facing, distance + off, way);
                let Some((mean, found)) = self.held(&facing, &line, flanks, turn) else {
                    return Hold::TooMany;
                };
                if off == 0.0 {
                    ratio = ratio.min(mean);
                }
                let nearer = |g: &Gap| gap.as_ref().is_none_or(|h| g.turn.abs() < h.turn.abs());
                gap = found.filter(nearer).or(gap);
            }
        }
        match gap {
            Some(gap) => Hold::Gap(gap),
            None => Hold::Whole { ratio },
        }
    }

    /// The contact ratio ([`Hold::Whole`]) and the nearest gap. `None`: too many pairs to look at.
    fn held(
        &self,
        facing: &Facing,
        line: &Line,
        flanks: [&Flanks; 2],
        turn: Option<[f64; 2]>,
    ) -> Option<(f64, Option<Gap>)> {
        let teeth = self.gears.map(|g| i64::from(g.teeth.max(1)));
        let common = gcd(teeth[0].into(), teeth[1].into());
        let around = i128::from(teeth[0]) / common * i128::from(teeth[1]);
        // How far the flanks run along the line. A gear may be anywhere in the play.
        let loose = 0.5 * self.play(line.distance).max(0.0) + ON_GEAR_MM;
        let half = 0.5 * around as f64 * line.pitch;
        let (from, to) = match turn {
            Some(turn) => {
                let ends = turn.map(|t| line.way * line.base[0] * t);
                let (lo, hi) = (ends[0].min(ends[1]) - loose, ends[0].max(ends[1]) + loose);
                if hi - lo < 2.0 * half {
                    (lo, hi)
                } else {
                    (-half, half)
                }
            }
            None => (-half, half),
        };
        // Tooth `n` touches the line at `first + way · n · pitch` where the flanks have run on by 0.
        let steps = [
            (-line.first - to) / line.pitch,
            (line.length - line.first - from) / line.pitch,
        ];
        if !(steps[1] - steps[0]).is_finite() || steps[1] - steps[0] > MOST_PAIRS as f64 {
            return None;
        }
        let own = usize::from(line.way < 0.0);
        let other = if facing.over { 1 - own } else { own };
        let pair = |step: i64| {
            let n = if line.way < 0.0 { -step } else { step };
            let m = line.meets + if facing.over { n } else { -n };
            [
                n.rem_euclid(teeth[0]) as usize,
                m.rem_euclid(teeth[1]) as usize,
            ]
        };
        let mut known: BTreeMap<[usize; 2], Vec<[f64; 2]>> = BTreeMap::new();
        let mut all: Vec<[f64; 2]> = Vec::new();
        let (mut pairs, mut length) = (0u32, 0.0);
        for step in (steps[0].floor() as i64..=steps[1].ceil() as i64).rev() {
            let [n, m] = pair(step);
            let kinds = [flanks[0].of.get(n)?[own], flanks[1].of.get(m)?[other]];
            let there = known.entry(kinds).or_insert_with(|| {
                let of = [&flanks[0].kinds[kinds[0]], &flanks[1].kinds[kinds[1]]];
                self.stretches(facing, line, of)
            });
            let start = line.first + step as f64 * line.pitch;
            let at = there.len();
            all.extend(there.iter().map(|s| s.map(|x| x - start)));
            let new = &all[all.len() - at..];
            if new.iter().any(|s| s[1] > from && s[0] < to) {
                pairs += 1;
                length += new.iter().map(|s| s[1] - s[0]).sum::<f64>();
            }
        }
        let ratio = length / f64::from(pairs.max(1)) / line.pitch;
        all.sort_by(|a, b| a[0].total_cmp(&b[0]));
        let mut gaps: Vec<[f64; 2]> = Vec::new();
        let mut reached = from;
        for [lo, hi] in all.iter().copied().chain([[to, to]]) {
            if lo.min(to) > reached + 1e-9 {
                gaps.push([reached, lo.min(to)]);
            }
            reached = reached.max(hi);
        }
        let near = |g: &[f64; 2]| if g[0] > 0.0 { g[0] } else { (-g[1]).max(0.0) };
        let nearest = gaps.into_iter().min_by(|a, b| near(a).total_cmp(&near(b)));
        let gap = nearest.map(|g| {
            let middle = 0.5 * (g[0] + g[1]);
            let begins = if g[0] > 0.0 { g[0] } else { g[1].min(0.0) };
            let drawn = self.gears.map(|gear| Flanks::drawn(&gear));
            let whole = self.stretches(facing, line, [&drawn[0].kinds[0], &drawn[1].kinds[0]]);
            let mut short = Vec::new();
            for step in steps[0].floor() as i64..=steps[1].ceil() as i64 {
                let at = middle + line.first + step as f64 * line.pitch;
                if !whole.iter().any(|s| s[0] <= at && at <= s[1]) {
                    continue;
                }
                let teeth = pair(step);
                for side in [0, 1] {
                    let along = [at, line.length - at][side];
                    let at = line.base[side].hypot(along);
                    let kind = flanks[side].of[teeth[side]][[own, other][side]];
                    let enough = |z: &[[f64; 2]]| {
                        z.iter().map(|z| z[1] - z[0]).sum::<f64>()
                            >= self.least_overlap() - ON_GEAR_MM
                    };
                    let there: Vec<[f64; 2]> = (flanks[side].kinds[kind].iter())
                        .filter(|s| enough(&s.z))
                        .map(|s| s.r)
                        .collect();
                    if !there.iter().any(|r| r[0] <= at && at <= r[1]) {
                        short.push(Short {
                            side,
                            tooth: teeth[side],
                            at,
                            there: there.first().zip(there.last()).map(|(a, b)| [a[0], b[1]]),
                        });
                    }
                }
            }
            Gap {
                turn: line.way * begins / line.base[0],
                pitches: (g[1] - g[0]) / line.pitch,
                short,
            }
        });
        Some((ratio, gap))
    }

    /// The stretches of the line on which two flanks hold each other.
    fn stretches(&self, facing: &Facing, line: &Line, of: [&Flank; 2]) -> Vec<[f64; 2]> {
        let along = |side: usize, r: f64| {
            let base = line.base[side];
            (r * r - base * base).max(0.0).sqrt()
        };
        let own = of[0].iter().map(|s| (s.r.map(|r| along(0, r)), &s.z));
        let own: Vec<_> = own.collect();
        let other = of[1].iter().rev().map(|s| {
            let [near, far] = s.r.map(|r| line.length - along(1, r));
            let mut z: Vec<[f64; 2]> = s.z.iter().map(|z| facing.height(*z)).collect();
            z.sort_by(|a, b| a[0].total_cmp(&b[0]));
            ([far, near], z)
        });
        let least = self.least_overlap() - ON_GEAR_MM;
        let mut out: Vec<[f64; 2]> = Vec::new();
        for (s, z) in other {
            for (t, w) in &own {
                let both = [s[0].max(t[0]).max(0.0), s[1].min(t[1]).min(line.length)];
                let shared = z.iter().flat_map(|a| w.iter().map(move |b| (a, b)));
                let width: f64 = shared
                    .map(|(a, b)| (a[1].min(b[1]) - a[0].max(b[0])).max(0.0))
                    .sum();
                if both[1] > both[0] && width >= least {
                    out.push(both);
                }
            }
        }
        out.sort_by(|a, b| a[0].total_cmp(&b[0]));
        out.dedup_by(|b, a| {
            let joined = b[0] <= a[1] + 1e-9;
            if joined {
                a[1] = a[1].max(b[1]);
            }
            joined
        });
        out
    }
}
