//! Gears on shafts that cross: helical gears of any two helix angles, and a worm with its wheel.
//!
//! A worm is a helical gear whose teeth are its starts ([`crate::gear::worm::Worm::across`]), so there is one formula for
//! all. Involute flanks that share a normal `n` touch on one straight line along `n`, the one that is tangent to both base
//! cylinders: at one point of it at a time, whatever the angle and the distance of the shafts are. Along that line the
//! flanks of a gear stand one normal base pitch apart and run on by the same length for each part of a turn. There are two
//! such lines, one for each side of the teeth.
//!
//! "Across the teeth" is the plane square to the teeth where the pitch cylinders touch: there both gears have to have the
//! same module `m · cos β` and pressure angle `atan(tan α · cos β)`. Play and phase are lengths in that plane.

use super::flanks::{Flank, Flanks, Strip};
use super::held::{Ask, Gap, Hold, Passing, Spot, Touch, Wanted};
use super::parallel::{wrap, FLATS, RUN_OUT_MM};
use super::tips::{Body, Stands, Tips};
use super::{Gear, GearDrive, Misfit, Pitch, ON_GEAR_MM};
use crate::assembly::Transform;
use crate::collide::{add, cross, dot, scale, sub};
use std::f64::consts::{PI, TAU};

/// How much of its module (as a part) and of its pressure angle (rad) two gears may differ across their teeth: numbers with
/// six digits are enough. One pair of teeth takes over from the last one that much too early or too late.
const ALIKE: f64 = 1e-5;

/// Teeth touch in a point here, and round it there has to be some flank: this far (as a part of the module across the
/// teeth) it stays away from the ends of a face.
pub(super) const ROUND_IT: f64 = 0.1;

/// How the two gears of a [`GearDrive`] on crossed shafts sit to each other in one pose.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) struct Crossing {
    /// By how much (rad) the teeth of the second gear are turned against those of the first one where the two touch, about
    /// the line from the first shaft to the second one.
    pub(crate) tilt: f64,
    /// The distance of the shafts.
    pub(crate) distance: f64,
    /// How far the teeth of one gear can move between those of the other, across the teeth. Negative: they are pressed
    /// into each other.
    pub(crate) play: f64,
    /// How far a tooth stands off the middle of the gap, across the teeth.
    pub(crate) phase: f64,
    /// The turn of the second gear about its own `+Z` that takes it to the middle.
    pub(crate) repair: f64,
    /// How many pairs of teeth touch on average, as far as the faces reach.
    pub(crate) contact_ratio: f64,
}

/// The line on which the flanks of one side touch, in the direction in which the first gear pushes the second one.
#[derive(Clone, Copy, Debug)]
pub(super) struct Line {
    /// The normal base pitch: from one pair of flanks to the next.
    pub(super) pitch: f64,
    /// Where it leaves the base cylinder of the first gear (0) and reaches that of the second one.
    length: f64,
    base: [f64; 2],
    /// How much farther from the axis, and higher in the gear's own frame, a point gets for each mm away from the base cylinder.
    lean: [f64; 2],
    rise: [f64; 2],
    /// The height at which it touches the base cylinder, in the gear's own frame.
    foot: [f64; 2],
    /// Where on the line the flank of tooth 0 is, and how far a turn of the gear (rad, about its own `+Z`) moves it.
    pub(super) flank: [f64; 2],
    pub(super) rate: [f64; 2],
    /// Which flank of a tooth touches on it, on either gear ([`super::flanks::Flanks::of`]).
    sides: [usize; 2],
}

impl Line {
    /// The distance from the axis, and the height in its own frame, at which gear `side` is touched at `s`.
    pub(super) fn at(&self, side: usize, s: f64) -> [f64; 2] {
        let away = [s, self.length - s][side];
        [
            self.base[side].hypot(away * self.lean[side]),
            self.foot[side] + away * self.rise[side],
        ]
    }

    /// Where the line is over the radii `r` of gear `side`.
    pub(super) fn over(&self, side: usize, r: [f64; 2]) -> [f64; 2] {
        let away = r
            .map(|r| (r * r - self.base[side] * self.base[side]).max(0.0).sqrt() / self.lean[side]);
        match side {
            0 => away,
            _ => [self.length - away[1], self.length - away[0]],
        }
    }

    /// Where it is over the heights `z` of gear `side`, in its own frame.
    pub(super) fn between(&self, side: usize, z: [f64; 2]) -> [f64; 2] {
        if self.rise[side].abs() < 1e-12 {
            return match (z[0]..=z[1]).contains(&self.foot[side]) {
                true => [f64::NEG_INFINITY, f64::INFINITY],
                false => [0.0; 2],
            };
        }
        let away = z.map(|z| (z - self.foot[side]) / self.rise[side]);
        let s = away.map(|a| [a, self.length - a][side]);
        [s[0].min(s[1]), s[0].max(s[1])]
    }
}

fn shared(parts: impl IntoIterator<Item = [f64; 2]>) -> [f64; 2] {
    parts
        .into_iter()
        .reduce(|a, b| [a[0].max(b[0]), a[1].min(b[1])])
        .unwrap_or_default()
}

/// Two shafts that cross.
pub(super) struct Shafts {
    axes: [[f64; 3]; 2],
    /// Square to both, from the first one to the second one.
    pub(super) apart: [f64; 3],
    pub(super) distance: f64,
    /// The angle from the first axis to the second one about `apart`.
    angle: f64,
}

impl Shafts {
    /// How high (mm) in the frame of gear `k` its shaft is nearest to the other one.
    pub(super) fn nearest(&self, frames: &[Transform; 2], k: usize) -> f64 {
        let [own, other] = [self.axes[k], self.axes[1 - k]];
        let between = sub(frames[1 - k].trans, frames[k].trans);
        let along = dot(own, other);
        (dot(between, own) - along * dot(between, other)) / (1.0 - along * along)
    }
}

/// `None`: they are parallel, or they meet.
pub(super) fn shafts(frames: &[Transform; 2]) -> Option<Shafts> {
    let axes = [0, 1].map(|k| frames[k].z_axis());
    let square = cross(axes[0], axes[1]);
    let sine = dot(square, square).sqrt();
    if sine < 1e-9 {
        return None;
    }
    let between = dot(sub(frames[1].trans, frames[0].trans), square) / sine;
    let way = if between < 0.0 { -1.0 } else { 1.0 };
    (between.abs() >= ON_GEAR_MM).then(|| Shafts {
        axes,
        apart: scale(square, way / sine),
        distance: between.abs(),
        angle: (way * sine).atan2(dot(axes[0], axes[1])),
    })
}

/// The module (mm) and the pressure angle (rad) of a gear across its teeth.
fn across(gear: &Gear) -> (f64, f64) {
    let slant = gear.helix_angle.cos();
    (
        gear.module * slant,
        (gear.pressure_angle.tan() * slant).atan(),
    )
}

/// The module and the pressure angle with which a gear at the helix angle `helix` has `module` and `angle` across its teeth.
fn in_its_plane((module, angle): (f64, f64), helix: f64) -> String {
    // (As many digits as `ALIKE` asks for.)
    let short = |x: f64| (x * 1e6).round() / 1e6;
    let slant = helix.cos();
    format!(
        "module {}mm at {}°",
        short(module / slant),
        short((angle.tan() / slant).atan().to_degrees())
    )
}

const NAMES: [&str; 2] = ["first", "second"];

/// Why two gears with these numbers mesh on no crossed shafts, however they stand.
pub(super) fn unlike(drive: &GearDrive) -> Option<String> {
    let [a, b] = &drive.gears;
    if a.worm.is_some() && b.worm.is_some() {
        return Some("both gears are worms: a worm turns a `helical_gear`, its wheel".into());
    }
    if let Some(ring) = drive.gears.iter().position(|g| g.ring) {
        let other = NAMES[1 - ring];
        return Some(format!(
            "the {} gear is a ring gear, and the {other} one a worm: a worm turns a `helical_gear` beside it",
            NAMES[ring]
        ));
    }
    let own = [a, b].map(across);
    let [(m, angle), (n, other)] = own;
    if (m - n).abs() <= ALIKE * m.max(n) && (angle - other).abs() <= ALIKE {
        return None;
    }
    let as_typed = a.worm.is_none()
        && b.worm.is_none()
        && a.module == b.module
        && a.pressure_angle == b.pressure_angle;
    let show = |k: usize| {
        let helix = drive.gears[k].helix_angle;
        let common = (a.module, a.pressure_angle);
        format!(
            "the {} gear {} with its helix angle of {:.4}°",
            NAMES[k],
            in_its_plane(common, helix),
            helix.to_degrees()
        )
    };
    let how = if as_typed {
        format!("Give {}, {}", show(0), show(1))
    } else {
        let wrong = usize::from(b.worm.is_none());
        let right = in_its_plane(own[1 - wrong], drive.gears[wrong].helix_angle);
        format!("Give the {} gear {right}", NAMES[wrong])
    };
    let said = own.map(|(m, angle)| format!("{m:.6}mm at {:.4}°", angle.to_degrees()));
    Some(format!(
        "across its teeth the first gear has a module of {}, the second one of {}: on crossed shafts these have to be the \
         same. (A gear's own numbers are those in its plane: across the teeth the module is `module · cos(helix angle)`; a \
         `worm` has them along its axis.) {how}",
        said[0], said[1]
    ))
}

impl GearDrive {
    /// Whether the gears of this pair go by the rules of crossed shafts where they stand.
    pub(crate) fn crosses(&self, frames: &[Transform; 2]) -> bool {
        let [a, b] = &self.gears;
        if a.worm.is_some() || b.worm.is_some() {
            return true;
        }
        let square = cross(frames[0].z_axis(), frames[1].z_axis());
        self.may_cross() && dot(square, square).sqrt() * a.reach().max(b.reach()) > ON_GEAR_MM
    }

    /// Between which heights, in the own frame of gear `own`, its mate can reach into the cylinder round its tips, however long
    /// that is: no farther than told. `None`: the shafts do not cross.
    pub(crate) fn mate_within(&self, frames: &[Transform; 2], own: usize) -> Option<[f64; 2]> {
        let shafts = shafts(frames)?;
        let mate = 1 - own;
        let (sin, cos) = shafts.angle.sin_cos();
        let (sin, cos) = (sin.abs(), cos.abs());
        let tips = self.gears.each_ref().map(|g| g.radii().addendum);
        // How far to either side of the line between the shafts a gear is wide where the other one gets to.
        let half = |k: usize| {
            let from = (shafts.distance - tips[1 - k]).max(0.0);
            (tips[k] * tips[k] - from * from).max(0.0).sqrt()
        };
        let most = (half(own) * cos + half(mate)) / sin;
        let own_middle = shafts.nearest(frames, own);
        let low = -shafts.nearest(frames, mate);
        let along = dot(shafts.axes[own], shafts.axes[mate]);
        let faces = [low, low + self.gears[mate].width].map(|h| h * along);
        let reach = |face: f64| (face + half(mate) * sin).min(most);
        Some([
            own_middle - reach(-faces[0].min(faces[1])),
            own_middle + reach(faces[0].max(faces[1])),
        ])
    }

    /// Whether their teeth can lie along each other on shafts that cross.
    pub(super) fn may_cross(&self) -> bool {
        let [a, b] = &self.gears;
        let worm = a.worm.is_some() || b.worm.is_some();
        worm || (!a.ring && !b.ring && (a.helix_angle + b.helix_angle).abs() > 1e-9)
    }

    /// The module and the pressure angle across the teeth, which both gears have.
    pub(super) fn normal_form(&self) -> (f64, f64) {
        across(&self.gears[0])
    }

    fn pitch_distance(&self) -> f64 {
        self.gears[0].pitch_radius() + self.gears[1].pitch_radius()
    }

    /// [`Crossing::play`] with the shafts `distance` apart.
    pub(super) fn play_across(&self, distance: f64) -> f64 {
        let thinner = |g: &Gear| g.backlash * g.helix_angle.cos();
        self.gears.iter().map(thinner).sum::<f64>()
            + 2.0 * (distance - self.pitch_distance()) * self.normal_form().1.tan()
    }

    /// The angle from the teeth of the first gear to those of the second one, and which way the teeth lie.
    fn lie(&self, shafts: &Shafts) -> (f64, [f64; 3]) {
        let [a, b] = self.gears.map(|g| g.helix_angle);
        let along = |k: usize, helix: f64, out: f64| {
            let axis = shafts.axes[k];
            let ahead = cross(axis, scale(shafts.apart, out));
            add(scale(axis, helix.cos()), scale(ahead, helix.sin()))
        };
        let [first, second] = [along(0, a, 1.0), along(1, b, -1.0)];
        let same = if dot(first, second) < 0.0 { -1.0 } else { 1.0 };
        let middle = add(first, scale(second, same));
        let length = dot(middle, middle).sqrt();
        (wrap(shafts.angle + a + b, PI), scale(middle, 1.0 / length))
    }

    /// The lines on which the flanks of either side touch, with the second shaft `farther` away than it stands. `None`: they
    /// have none, the base cylinders are in the way.
    pub(super) fn lines(&self, frames: &[Transform; 2], farther: f64) -> Option<[Line; 2]> {
        let shafts = shafts(frames)?;
        let (_, teeth) = self.lie(&shafts);
        let (sin, cos) = self.normal_form().1.sin_cos();
        let there = [
            frames[0].trans,
            add(frames[1].trans, scale(shafts.apart, farther)),
        ];
        let line = |way: f64| -> Option<Line> {
            let normal = add(
                scale(cross(teeth, shafts.apart), way * cos),
                scale(shafts.apart, sin),
            );
            let base = self.gears.map(|g| g.radii().base);
            // Where the line touches the base cylinders: square to it and to the axis, towards the other gear.
            let out: [[f64; 3]; 2] = std::array::from_fn(|k| {
                let square = cross(shafts.axes[k], normal);
                let towards = dot(square, shafts.apart) * [1.0, -1.0][k];
                scale(square, towards.signum() / dot(square, square).sqrt())
            });
            let ahead = [0, 1].map(|k| dot(cross(shafts.axes[k], out[k]), normal));
            // foot0 · axis0 + length · normal - foot1 · axis1 = the way between the two points at height 0.
            let from = [0, 1].map(|k| add(there[k], scale(out[k], base[k])));
            let between = sub(from[1], from[0]);
            let [u, v] = shafts.axes;
            let space = dot(u, cross(normal, v));
            let length = dot(between, cross(v, u)) / dot(normal, cross(v, u));
            let foot = [
                dot(between, cross(normal, v)) / space,
                dot(between, cross(normal, u)) / space,
            ];
            if !(space.abs() > 1e-9 && length > 0.0) {
                return None;
            }
            // The normals of the flanks look along the line, that of the first gear on, that of the second one back.
            let looks = [ahead[0] > 0.0, ahead[1] < 0.0];
            let rate = [0, 1].map(|k| base[k] * ahead[k]);
            let along = [0, 1].map(|k| dot(normal, shafts.axes[k]));
            let start = dot(normal, there[0]) + foot[0] * along[0];
            let flank = std::array::from_fn(|k| {
                let gear = &self.gears[k];
                let d = frames[k].inverse().apply_dir(out[k]);
                let half = gear.half_at_base();
                let tooth = if looks[k] { half } else { -half };
                dot(normal, there[k]) - start + rate[k] * (tooth - d[1].atan2(d[0]))
            });
            Some(Line {
                pitch: TAU * rate[0].abs() / f64::from(self.gears[0].teeth.max(1)),
                length,
                base,
                lean: ahead.map(f64::abs),
                rise: [along[0], -along[1]],
                foot,
                flank,
                rate,
                sides: looks.map(|ahead| usize::from(!ahead)),
            })
        };
        Some([line(1.0)?, line(-1.0)?])
    }

    /// How many pairs of teeth touch at a time on average, the shafts `farther` apart: over the radii that the drawn flanks
    /// have at every height, and within the faces of those gears that `faced` names.
    fn ratio_across(&self, frames: &[Transform; 2], farther: f64, faced: [bool; 2]) -> f64 {
        let Some(lines) = self.lines(frames, farther) else {
            return 0.0;
        };
        let ratio = |line: &Line| {
            let [from, to] = self.contact(line, faced);
            (to - from).max(0.0) / line.pitch
        };
        ratio(&lines[0]).min(ratio(&lines[1]))
    }

    /// Where on `line` the drawn flanks touch, within the faces that `faced` names.
    fn contact(&self, line: &Line, faced: [bool; 2]) -> [f64; 2] {
        let round = ROUND_IT * self.normal_form().0;
        let radii = [0, 1].map(|k| line.over(k, self.gears[k].flank_reach()));
        let faces = [0, 1].into_iter().filter(|k| faced[*k]);
        let faces = faces.map(|k| line.between(k, [round, self.gears[k].width - round]));
        shared(radii.into_iter().chain(faces))
    }

    /// The way of the flanks on either line, the shafts `farther` apart. `None`: there is none.
    fn passing(&self, frames: &[Transform; 2], farther: f64) -> Option<[InTouch; 2]> {
        let sits = self.crossing(frames)?;
        let (module, angle) = self.normal_form();
        let half = 0.5 * self.play_across(sits.distance + farther);
        let mut lines = self.lines(frames, farther)?.into_iter();
        // How far the second gear's flank is ahead: half of the play, and by the phase more on the one side than on the other.
        let mut of = |phase: f64| {
            let line = lines.next()?;
            let there = (half + phase) * angle.cos();
            let between = line.flank[1] - line.flank[0];
            let meets = ((between - there) / line.pitch).round();
            Some(InTouch {
                line,
                meets: meets as i64,
                apart: between - meets * line.pitch,
                round: ROUND_IT * module,
            })
        };
        Some([of(sits.phase)?, of(-sits.phase)?])
    }

    /// As [`GearDrive::hold`], for gears on crossed shafts: whether the finished `flanks` hold each other at one point after
    /// the other of their lines of contact, and whether the tips pass what the finished mate is besides (`bodies`, over
    /// [`Self::body_heights`]).
    pub(super) fn hold_across(
        &self,
        frames: &[Transform; 2],
        (flanks, bodies): ([&Flanks; 2], [&Body; 2]),
        turn: Option<[f64; 2]>,
    ) -> Hold {
        let mut early = 0.0;
        for farther in [0.0, -RUN_OUT_MM] {
            match self.tips_across(frames, (flanks, bodies), turn, farther) {
                None => return Hold::Blocked(NO_LINE.into()),
                Some(Tips::TooMany) => return Hold::TooMany,
                Some(Tips::Blocked(stands)) => {
                    let sits = self.crossing(frames);
                    let distance = sits.map_or(0.0, |sits| sits.distance);
                    return Hold::Blocked(self.in_the_way(&stands, distance));
                }
                Some(Tips::Free { early: by }) if farther == 0.0 => early = by,
                Some(Tips::Free { .. }) => {}
            }
        }
        let mut ratio = f64::INFINITY;
        let mut gap: Option<Gap> = None;
        for farther in [0.0, -RUN_OUT_MM, RUN_OUT_MM] {
            let Some(ways) = self.passing(frames, farther) else {
                return Hold::Blocked(NO_LINE.into());
            };
            for way in &ways {
                let Some((mean, found)) = self.held(way, flanks, asked(turn, Wanted::Nearest))
                else {
                    return Hold::TooMany;
                };
                if farther == 0.0 {
                    ratio = ratio.min(mean);
                }
                let nearer = |g: &Gap| gap.as_ref().is_none_or(|h| g.turn.abs() < h.turn.abs());
                gap = found.filter(nearer).or(gap);
            }
        }
        match gap {
            Some(gap) => Hold::Gap(gap),
            None => Hold::Whole {
                ratio,
                early,
                lag: 0.0,
            },
        }
    }

    /// What is told of finished tips that do not pass, with the shafts `distance` apart or [`RUN_OUT_MM`] nearer.
    fn in_the_way(&self, stands: &Stands, distance: f64) -> String {
        let [own, mate] = [stands.side, 1 - stands.side].map(|k| NAMES[k]);
        let Stands {
            tip, near, ground, ..
        } = stands;
        let when = format!(
            "with the shafts {distance:.4}mm apart and a pivot up to {RUN_OUT_MM}mm beside the axis of its gear"
        );
        if *ground - *near > ON_GEAR_MM {
            return format!(
                "the tips of the {own} gear at {tip:.4}mm stand {:.4}mm in the roots of the {mate} one ({ground:.4}mm on the \
                 finished part) {when}: move the shafts apart, or turn the tips off",
                ground - near
            );
        }
        format!(
            "the tips of the {own} gear at {tip:.4}mm do not pass the {mate} one: with the first gear turned by {:.2}° from where \
             it is drawn, {near:.3}mm from the axis of the {mate} gear, beside the place where the flanks push, its material leaves them no room \
             in the play ({when}). Take more teeth, move the shafts apart, or turn the tips off",
            stands.turn.to_degrees()
        )
    }

    /// Whether the finished teeth of gears on crossed shafts let go of each other, each of which slides over its own `slid` (mm,
    /// along its own `+Z`) while the shafts get up to `aside` mm from where they are drawn, any way. Each place that the two
    /// slide to is asked by itself. `None`: that cannot be told.
    pub(crate) fn gap_across(
        &self,
        frames: &[Transform; 2],
        flanks: [&Flanks; 2],
        turn: Option<[f64; 2]>,
        (aside, slid): (f64, [[f64; 2]; 2]),
    ) -> Option<Option<Slipped>> {
        let slid = self.slid_across(frames, (aside, slid))?;
        let mut ways = Vec::new();
        for farther in [0.0, aside, -aside] {
            ways.extend(self.passing(frames, farther)?);
        }
        let gap_in = |place: &[[f64; 2]; 2]| -> Option<Option<Gap>> {
            let lasting = [0, 1].map(|k| flanks[k].lasting(place[k]));
            for way in &ways {
                // (A gear that slides moves its flanks along the line as a turn does.)
                let more = way.line.moved_by(slid) / way.line.rate[0].abs();
                let turn = turn.map(|[lo, hi]| [lo - more, hi + more]);
                let ask = asked(turn, Wanted::Longest);
                let (_, found) = self.held(way, [&lasting[0], &lasting[1]], ask)?;
                if found.is_some() {
                    return Some(found);
                }
            }
            Some(None)
        };
        let mut open = vec![slid];
        for _ in 0..MOST_PLACES {
            let Some(place) = open.pop() else {
                return Some(None);
            };
            let Some(gap) = gap_in(&place)? else {
                continue;
            };
            let long = place.map(|[lo, hi]| hi - lo);
            let k = usize::from(long[1] > long[0]);
            let [lo, hi] = place[k];
            let middle = 0.5 * (lo + hi);
            if long[k] <= PLACE_MM {
                let at = place.map(|[lo, hi]| 0.5 * (lo + hi));
                return Some(Some(Slipped { gap, at }));
            }
            for half in [[lo, middle], [middle, hi]] {
                let mut part = place;
                part[k] = half;
                open.push(part);
            }
        }
        None
    }

    /// How far each gear gets along its own axis where the shafts get `aside`, too: one that moves along the other shaft is
    /// the same as the other gear that slides.
    fn slid_across(
        &self,
        frames: &[Transform; 2],
        (aside, slid): (f64, [[f64; 2]; 2]),
    ) -> Option<[[f64; 2]; 2]> {
        let more = aside / shafts(frames)?.angle.sin().abs();
        Some(slid.map(|[lo, hi]| [lo - more, hi + more]))
    }

    /// How far the slides of the two gears move their flanks against each other, as the turn of the first gear (rad) times
    /// its teeth.
    pub(crate) fn turned_by_slides(
        &self,
        frames: &[Transform; 2],
        slides: (f64, [[f64; 2]; 2]),
    ) -> Option<f64> {
        let slid = self.slid_across(frames, slides)?;
        let by = self
            .lines(frames, 0.0)?
            .map(|line| line.moved_by(slid) / line.pitch);
        Some(by[0].max(by[1]) * TAU)
    }

    /// As [`GearDrive::off_held`] for gears on crossed shafts, the slides as [`Self::gap_across`] has them.
    pub(crate) fn off_held_across(
        &self,
        frames: &[Transform; 2],
        flanks: [&Flanks; 2],
        turn: Option<[f64; 2]>,
        (aside, slid): (f64, [[f64; 2]; 2]),
    ) -> Option<f64> {
        // (Where no flanks touch for a while it is not worked out how far a gear lags.)
        let whole = self.gap_across(frames, flanks, turn, (aside, slid))?;
        whole.is_none().then_some(())?;
        let slides = self.turned_by_slides(frames, (aside, slid))?;
        Some(self.off_across(frames, aside) + slides)
    }

    /// The gears with their own frames at `frames`, in one common frame. `None`: their shafts do not cross.
    pub(crate) fn crossing(&self, frames: &[Transform; 2]) -> Option<Crossing> {
        let shafts = shafts(frames)?;
        let (tilt, _) = self.lie(&shafts);
        let play = self.play_across(shafts.distance);
        let cos = self.normal_form().1.cos();
        let (phase, repair) = match self.lines(frames, 0.0) {
            // From the flank of the first gear to that of the second one it is half of the play, and some teeth.
            Some([line, _]) => {
                let off = line.flank[1] - line.flank[0] - 0.5 * play * cos;
                let off = wrap(off, line.pitch);
                (off / cos, -off / line.rate[1])
            }
            None => (0.0, 0.0),
        };
        Some(Crossing {
            tilt,
            distance: shafts.distance,
            play,
            phase,
            repair,
            contact_ratio: self.ratio_across(frames, 0.0, [true; 2]),
        })
    }

    /// [`GearDrive::off_drawn`] of gears on crossed shafts.
    pub(super) fn off_drawn_across(&self, frames: &[Transform; 2]) -> f64 {
        self.off_across(frames, RUN_OUT_MM)
    }

    /// The same with the shafts up to `aside` mm from where they are drawn.
    fn off_across(&self, frames: &[Transform; 2], aside: f64) -> f64 {
        let Some(sits) = self.crossing(frames) else {
            return f64::INFINITY;
        };
        let (module, angle) = self.normal_form();
        let play = 0.5 * self.play_across(sits.distance + aside).max(0.0) + sits.phase.abs();
        let twisted: f64 = self.gears.iter().map(|g| g.stands_back()).sum();
        let along = play * angle.cos() + twisted + FLATS * module + aside;
        along * TAU / (PI * module * angle.cos())
    }
}

/// Where the finished teeth of two gears on crossed shafts let go of each other.
#[derive(Clone, Debug, PartialEq)]
pub(crate) struct Slipped {
    pub(crate) gap: Gap,
    /// How far (mm) each gear has slid there along its own `+Z`.
    pub(crate) at: [f64; 2],
}

/// How long (mm) a stretch of the slides is that is asked for at once, if a longer one does not hold, and how many are.
const PLACE_MM: f64 = 0.01;
const MOST_PLACES: usize = 4000;

const NO_LINE: &str =
    "the shafts are so close that the teeth have no line on which they touch: move them apart";

/// Two teeth that touch in a point do so or they do not: what a [`Touch`] of them counts, and half of it.
const TOUCH: f64 = 1.0;
const TOUCHES: f64 = 0.5 * TOUCH;

/// (Where the edge of a tooth pushes on it touches beside the line, and how far the driven gear lags there is not worked out:
/// flanks have to touch all along.)
fn asked(turn: Option<[f64; 2]>, wanted: Wanted) -> Ask {
    Ask {
        turn,
        least: TOUCHES,
        wanted,
        lag: 0.0,
    }
}

impl Line {
    /// How far (mm) the flanks move along the line at most while each gear slides over `slid` along its own axis.
    fn moved_by(&self, slid: [[f64; 2]; 2]) -> f64 {
        let far = |k: usize| slid[k][0].abs().max(slid[k][1].abs()) * self.rise[k].abs();
        far(0) + far(1)
    }
}

/// The gears of a pair on crossed shafts along one of their lines of contact.
struct InTouch {
    line: Line,
    /// The number of the second gear's tooth that meets tooth 0 of the first one, each counted the way they pass.
    meets: i64,
    apart: f64,
    /// How far (mm) from the ends of a face a point has to be.
    round: f64,
}

impl InTouch {
    /// The heights at which a flank that is there over `z` can be touched.
    fn within(&self, z: &[f64; 2]) -> [f64; 2] {
        [z[0] + self.round, z[1] - self.round]
    }
}

impl Passing for InTouch {
    type Met = Vec<Touch>;

    fn pitch(&self) -> f64 {
        self.line.pitch
    }

    fn first(&self) -> f64 {
        self.line.flank[0]
    }

    fn rate(&self) -> f64 {
        self.line.rate[0]
    }

    fn apart(&self) -> f64 {
        self.apart
    }

    fn pair(&self, step: i64) -> [i64; 2] {
        let along = |k: usize, step: i64| if self.line.rate[k] < 0.0 { -step } else { step };
        [along(0, step), along(1, step - self.meets)]
    }

    fn sides(&self) -> [usize; 2] {
        self.line.sides
    }

    fn met(&self, of: [&Flank; 2]) -> Vec<Touch> {
        let there = |side: usize| {
            let on = |s: &Strip| {
                let over = self.line.over(side, s.r);
                let heights = s.z.iter().map(|z| self.within(z)).filter(|z| z[0] < z[1]);
                let there = heights.map(|z| shared([over, self.line.between(side, z)]));
                there.filter(|s| s[0] < s[1]).collect::<Vec<_>>()
            };
            of[side].iter().flat_map(on).collect::<Vec<_>>()
        };
        let [own, other] = [there(0), there(1)];
        let both = own
            .iter()
            .flat_map(|a| other.iter().map(|b| shared([*a, *b])));
        let touch = |[lo, hi]: [f64; 2]| Touch {
            at: [lo, lo, hi, hi],
            width: TOUCH,
        };
        both.filter(|s| s[0] < s[1]).map(touch).collect()
    }

    fn touches(&self, met: &Vec<Touch>, _: f64, _: Option<[&Vec<Touch>; 2]>) -> Vec<Touch> {
        met.clone()
    }

    fn spots(&self, whole: &[Touch], at: f64) -> Option<[Spot; 2]> {
        let on = |t: &Touch| t.at[0] <= at && at <= t.at[3];
        whole.iter().any(on).then(|| {
            [0, 1].map(|side| {
                let [r, z] = self.line.at(side, at);
                Spot { r, z: Some(z) }
            })
        })
    }

    fn enough(&self, _: usize, strip: &Strip, spot: &Spot, _: f64) -> bool {
        let there = |z: [f64; 2]| spot.z.is_some_and(|at| z[0] <= at && at <= z[1]);
        strip.z.iter().any(|z| there(self.within(z)))
    }

    fn told(&self, _: f64) -> Option<f64> {
        None
    }
}

/// Where the gears touch: where the way between the shafts is divided as their pitch cylinders divide it.
pub(super) fn pitch(drive: &GearDrive, frames: &[Transform; 2]) -> Option<Pitch> {
    let shafts = shafts(frames)?;
    let part = drive.gears[0].pitch_radius() / drive.pitch_distance();
    let foot = add(
        frames[0].trans,
        scale(shafts.axes[0], shafts.nearest(frames, 0)),
    );
    Some(Pitch {
        point: add(foot, scale(shafts.apart, part * shafts.distance)),
        normal: cross(drive.lie(&shafts).1, shafts.apart),
    })
}

/// The first thing that keeps two gears on crossed shafts from meshing.
pub(super) fn misfit(drive: &GearDrive, frames: &[Transform; 2]) -> Option<Misfit> {
    let wrong = |why: String| Some(("E0526", why));
    if let Some(why) = unlike(drive) {
        return wrong(why);
    }
    let (Some(shafts), Some(sits)) = (shafts(frames), drive.crossing(frames)) else {
        let [u, v] = [0, 1].map(|k| frames[k].z_axis());
        let square = cross(u, v);
        return wrong(match dot(square, square).sqrt() < 1e-9 {
            true => "the shafts of the two gears are parallel, and that of a worm crosses that of its wheel: turn one of them \
                     by 90° about the line between them"
                .into(),
            false => format!(
                "the axes of the two gears meet, and the gears would stand in each other: move them {:.4}mm apart, the sum of \
                 the two pitch radii, and a little more for the play",
                drive.pitch_distance()
            ),
        });
    };
    let reach = drive.gears[0].reach().max(drive.gears[1].reach());
    if sits.tilt.abs() * reach > ON_GEAR_MM {
        return wrong(lies_across(drive, &shafts, sits.tilt));
    }
    let (module, _) = drive.normal_form();
    let nominal = drive.pitch_distance();
    let farther = sits.distance - nominal;
    let distance = format!(
        "the shafts are {:.4}mm apart, {:.4}mm {} than the two pitch radii ({:.4}mm + {:.4}mm = {nominal:.4}mm)",
        sits.distance,
        farther.abs(),
        if farther < 0.0 { "less" } else { "more" },
        drive.gears[0].pitch_radius(),
        drive.gears[1].pitch_radius(),
    );
    if drive.play_across(sits.distance - RUN_OUT_MM) < -2.0 * ON_GEAR_MM {
        let when = match sits.play < -2.0 * ON_GEAR_MM {
            true => String::new(),
            false => format!(
                " when they are {RUN_OUT_MM}mm closer, which a pivot beside the axis of its gear can do in a turn"
            ),
        };
        return wrong(format!(
            "{distance}: the teeth are pressed into each other{when}. Move the shafts apart to {nominal:.4}mm and a little \
             more for the play"
        ));
    }
    if farther > 0.5 * module + 1e-9 {
        return wrong(format!(
            "{distance}: the gears do not mesh. At most {:.4}mm (half a module across the teeth) more is left as play: move \
             them to {nominal:.4}mm and a little more",
            0.5 * module
        ));
    }
    let least = |faced: [bool; 2]| {
        let ratio = |by: f64| drive.ratio_across(frames, by, faced);
        [0.0, -RUN_OUT_MM, RUN_OUT_MM]
            .map(ratio)
            .into_iter()
            .fold(f64::INFINITY, f64::min)
    };
    let ratio = least([false; 2]);
    if ratio < 1.0 {
        return wrong(format!(
            "{distance}: the next pair of teeth meets only after the last one has let go (contact ratio {ratio:.3} with a \
             pivot up to {RUN_OUT_MM}mm beside the axis of its gear; at least 1 is needed), so the gears do not turn each \
             other evenly. Move the shafts closer, or take more teeth"
        ));
    }
    if least([true; 2]) < 1.0 {
        return wrong(beside_the_faces(drive, frames, least([true, false]) < 1.0));
    }
    let play = 0.5 * sits.play.max(0.0);
    (sits.phase.abs() > play + ON_GEAR_MM).then(|| {
        let part = sits.phase.abs() / (PI * module);
        let why = format!(
            "a tooth stands {:.4}mm ({part:.3} of a tooth pitch, across the teeth) off the middle of the other gear's gap, more \
             than the {play:.4}mm that the play leaves{}. Turn the second gear by {:.4}° about its own axis (`rotate(gear, 0, \
             0, 1, …)` before it is moved)",
            sits.phase.abs(),
            if part > 0.35 { ": a tooth on a tooth" } else { "" },
            sits.repair.to_degrees()
        );
        ("E0527", why)
    })
}

/// What is told of teeth that do not lie along each other, by the angle `tilt`.
fn lies_across(drive: &GearDrive, shafts: &Shafts, tilt: f64) -> String {
    let [a, b] = drive.gears.map(|g| g.helix_angle);
    let fits = |a: f64, b: f64| wrap(shafts.angle + a + b, PI).abs() < 1e-6;
    let other_hand = |k: usize| {
        let gear = &drive.gears[k];
        let (what, angle) = match gear.worm {
            Some(worm) => ("lead", worm.lead_angle),
            None => ("helix", gear.helix_angle),
        };
        format!(
            "the {} gear a {what} angle of {:.4}°",
            NAMES[k],
            -angle.to_degrees()
        )
    };
    let hands = match (drive.gears[1].worm.is_some(), fits(a, -b), fits(-a, b)) {
        (false, true, _) | (true, true, false) => Some(other_hand(1)),
        (_, _, true) => Some(other_hand(0)),
        _ if fits(-a, -b) => Some(format!("{}, {}", other_hand(0), other_hand(1))),
        _ => None,
    };
    let hands = hands.map_or(String::new(), |give| {
        format!(" Their hands do not go together: give {give}. Or")
    });
    let cross_at = |angle: f64| {
        let angle = wrap(angle, PI).abs().to_degrees();
        if angle > 90.0 {
            180.0 - angle
        } else {
            angle
        }
    };
    let turn = format!(
        "{} the second gear by {:.4}° about the line from the first shaft to the second one, which puts the shafts at {:.4}°",
        if hands.is_empty() { " Turn" } else { " turn" },
        -tilt.to_degrees(),
        cross_at(shafts.angle - tilt)
    );
    format!(
        "the teeth of the two gears stand {:.4}° to each other where they touch, and teeth that mesh lie along each other (the \
         shafts cross at {:.4}°; the helix angles are {:.4}° and {:.4}°, that of a worm 90° less its lead angle).{hands}{turn}",
        tilt.abs().to_degrees(),
        cross_at(shafts.angle),
        a.to_degrees(),
        b.to_degrees()
    )
}

/// What is told of teeth that would touch beside a face, that of the first gear (`first`) or of the second one.
fn beside_the_faces(drive: &GearDrive, frames: &[Transform; 2], first: bool) -> String {
    let side = usize::from(!first);
    let mut at: Option<[f64; 2]> = None;
    for line in drive.lines(frames, 0.0).iter().flatten() {
        let ends = drive.contact(line, [false; 2]).map(|s| line.at(side, s)[1]);
        let [lo, hi] = [ends[0].min(ends[1]), ends[0].max(ends[1])];
        at = Some(at.map_or([lo, hi], |[a, b]| [a.min(lo), b.max(hi)]));
    }
    let [lo, hi] = at.unwrap_or_default();
    let round = ROUND_IT * drive.normal_form().0;
    format!(
        "the teeth touch beside the face of the {} gear: they meet at heights from {:.3}mm to {:.3}mm along its axis (its own \
         `+Z`, from the end where it is drawn at 0), and its face goes from 0mm to {:.3}mm. Less than one pair of teeth touches \
         at a time so: move it along its axis, or make it longer",
        NAMES[side],
        lo - round,
        hi + round,
        drive.gears[side].width
    )
}

#[cfg(test)]
mod tests;
