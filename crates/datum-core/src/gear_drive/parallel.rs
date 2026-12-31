//! Gears on parallel axes: spur and helical gears beside each other, and one in a ring gear.
//!
//! One formula for all: the teeth and the radii of a ring gear are counted negative ([`Gear::count`]). The distance
//! of the axes is then the sum of the pitch radii, the contact lies where the sum divides it, and a tooth of the one
//! goes with a gap of the other (in a ring: with a space, which is what stands on its `+X`).

use super::flanks::{columns, joined, Flank, Flanks};
use super::lag::{least_lag, stretch, Seen, MOST_LAG};
use super::section::Room;
use super::{GearDrive, Misfit, Pitch, ON_GEAR_MM};
use crate::assembly::Transform;
use crate::collide::{add, cross, dot, scale, sub};
use crate::gear::helix_misfit;
use crate::gear::roll::{Outline, Pushed, Rolling};
use crate::mechanism::gears::gcd;
use std::collections::BTreeMap;
use std::f64::consts::{PI, TAU};

/// How much farther than drawn (mm) the axes of two gears may get in a turn: each pivot up to [`ON_GEAR_MM`]
/// beside the axis of its gear, drawn on the near side of it.
pub(crate) const RUN_OUT_MM: f64 = 4.0 * ON_GEAR_MM;

/// How far the flanks of two gears may stand behind their curves together, each a row of flats (as a part of the module).
const FLATS: f64 = 1e-3;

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
    let [own, other] = drive.gears.map(|g| g.count());
    if distance < ON_GEAR_MM || own + other == 0.0 {
        return None;
    }
    // (The pitch circles divide the distance as the teeth do.)
    Some(Pitch {
        point: add(a.trans, scale(across, own / (own + other))),
        normal: cross(axis, across),
    })
}

/// How the way between two axes goes on along the line of contact: see [`Line`].
fn along(base: f64, r: f64) -> f64 {
    base.signum() * (r * r - base * base).max(0.0).sqrt()
}

impl GearDrive {
    /// The module and the pressure angle, which both gears have.
    fn form(&self) -> (f64, f64) {
        (self.gears[0].module, self.gears[0].pressure_angle)
    }

    /// All teeth of a pair beside each other, minus those that a ring gear has more than the gear in it.
    fn count(&self) -> f64 {
        self.gears[0].count() + self.gears[1].count()
    }

    /// Which way the axes have to go for more play: `1` apart, `-1` (in a ring gear) closer.
    fn apart(&self) -> f64 {
        self.count().signum()
    }

    /// The distance of the axes at which the pitch circles touch: no play.
    pub fn nominal_distance(&self) -> f64 {
        0.5 * self.form().0 * self.count().abs()
    }

    /// The radius at which gear `side` rolls on the other one with their axes `distance` apart.
    pub fn working_radius(&self, side: usize, distance: f64) -> f64 {
        distance * f64::from(self.gears[side].teeth) / self.count().abs()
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

    /// The distance of the axes at which the flanks still have a line on which they touch: that of the base circles.
    fn base_distance(&self) -> f64 {
        self.nominal_distance() * self.form().1.cos()
    }

    /// [`MeshGeometry::play`] with the axes `distance` apart.
    pub fn play(&self, distance: f64) -> f64 {
        // (What the teeth are thinner is given along the pitch circles.)
        let thinner: f64 = self.gears.iter().map(|g| g.backlash).sum();
        2.0 * distance * self.apart() * (inv(self.working_angle(distance)) - inv(self.form().1))
            + thinner * distance / self.nominal_distance()
    }

    /// The least and the most play of the gears as they are built ([`GearDrive::play`] is that of their numbers): flats
    /// between the copies of a helical outline stand back behind its teeth.
    pub fn play_built(&self, distance: f64) -> [f64; 2] {
        let least = self.play(distance);
        let behind: f64 = self.gears.iter().map(|g| g.stands_back()).sum();
        [
            least,
            least + 2.0 * behind / self.working_angle(distance).cos(),
        ]
    }

    /// Along the line of contact (mm, counted from where it leaves the base circle of the first gear): what the flanks
    /// of both gears reach at every height, as they are drawn.
    fn zone(&self, distance: f64) -> [f64; 2] {
        self.zone_of(distance, self.gears.map(|g| g.flank_reach()))
    }

    /// The same of flanks that reach over the radii `reach` (mm).
    fn zone_of(&self, distance: f64, reach: [[f64; 2]; 2]) -> [f64; 2] {
        let [a, b] = self.on_line(self.seen(distance), reach);
        [a[0].max(b[0]), a[1].min(b[1])]
    }

    /// The line of contact with the axes `distance` apart.
    fn seen(&self, distance: f64) -> Seen {
        Seen {
            base: self.gears.map(|g| g.count().signum() * g.radii().base),
            length: self.apart() * distance * self.working_angle(distance).sin(),
        }
    }

    /// What the flanks of either gear that reach over the radii `reach` (mm) cover of the line `seen`.
    fn on_line(&self, seen: Seen, reach: [[f64; 2]; 2]) -> [[f64; 2]; 2] {
        let [own, other] = [0, 1].map(|k| reach[k].map(|r| along(seen.base[k], r)));
        [own, other.map(|s| seen.length - s)].map(|[a, b]| [a.min(b), a.max(b)])
    }

    /// [`MeshGeometry::contact_ratio`] with the axes `distance` apart and the faces `overlap` over each other: the part
    /// of the line of contact that lies on the drawn flanks of both gears, in base pitches, and for helical teeth what
    /// they turn over that part of their width, in pitches.
    pub fn contact_ratio(&self, distance: f64, overlap: f64) -> f64 {
        self.ratio_of(self.zone(distance), overlap)
    }

    /// The same where the flanks touch along `zone`.
    fn ratio_of(&self, [from, to]: [f64; 2], overlap: f64) -> f64 {
        // (Teeth that touch at no height do so at none for being helical.)
        if to <= from {
            return 0.0;
        }
        let (module, angle) = self.form();
        let helix = self.gears[0].helix_angle.tan().abs();
        (to - from) / (PI * module * angle.cos()) + overlap.max(0.0) * helix / (PI * module)
    }

    /// How far (mm along the pitch circles, up to [`MOST_LAG`]) the gears lag as they are drawn where the next pair of teeth
    /// meets only after the last one has let go, their axes `distance` apart and the faces `overlap` over each other. `None`:
    /// farther, or they touch nowhere.
    fn lag_drawn(&self, distance: f64, overlap: f64) -> Option<f64> {
        let (module, angle) = self.form();
        let pitch = PI * module * angle.cos();
        let leans = overlap.max(0.0) * self.gears[0].helix_angle.tan().abs() * angle.cos();
        let seen = self.seen(distance);
        let flanks = self.on_line(seen, self.gears.map(|g| g.flank_reach()));
        let holds = |lag: f64| {
            let there = stretch(seen, flanks, lag, [true; 2], pitch);
            Some(there.is_some_and(|[from, to]| to - from + leans >= pitch))
        };
        let cos = self.working_angle(distance).cos();
        least_lag(MOST_LAG * module * cos, holds).map(|lag| lag / cos)
    }

    /// The gears with their own frames at `frames`, in one common frame.
    pub fn geometry(&self, frames: &[Transform; 2]) -> MeshGeometry {
        let [a, b] = frames;
        let [za, zb] = [a.z_axis(), b.z_axis()];
        let between = sub(b.trans, a.trans);
        let up = dot(between, za);
        let across = sub(between, scale(za, up));
        let distance = dot(across, across).sqrt();
        let c = cross(za, zb);
        let tilt = dot(c, c).sqrt().atan2(dot(za, zb).abs());

        let facing = self.facing(frames);
        let [low, high] = facing.height([0.0, self.gears[1].width]);
        let overlap = high.min(self.gears[0].width) - low.max(0.0);

        // The teeth of a gear where it faces the other one, counted about its own axis: 0 where a tooth (in a ring a
        // space) stands there, half a turn where a gap does. (Helical teeth that go with each other do so at every height.)
        let [z0, z1] = self.gears.map(|g| g.count());
        let [own, other] = facing.angle;
        // Both about the axis of A: a tooth of the one meets a gap of the other.
        let gap = if z0 * z1 < 0.0 { 0.0 } else { PI };
        let off = wrap(-(z0 * own + z1 * other) - gap, TAU);
        let turned = if facing.over { -1.0 } else { 1.0 };
        MeshGeometry {
            tilt,
            distance,
            overlap,
            play: self.play(distance),
            contact_ratio: self.contact_ratio(distance, overlap),
            phase: off * distance / self.count().abs(),
            repair: turned * off / z1,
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
                "the axes of the two gears are {:.4}° apart, {tilted:.4}mm at the teeth: only gears on parallel axes are \
                 worked out (within {ON_GEAR_MM}mm)",
                g.tilt.to_degrees()
            ),
        ));
    }
    let [a, b] = &drive.gears;
    if let Some(why) = helix_misfit(a.helix_angle, b.helix_angle, drive.apart() < 0.0) {
        return Some(("E0526", why));
    }
    let farther = drive.apart() * (g.distance - nominal);
    let [ra, rb] = drive.gears.map(|g| g.pitch_radius());
    let (rule, radii, apart, little) = match drive.apart() < 0.0 {
        false => (
            "the two pitch radii",
            format!("{ra:.4}mm + {rb:.4}mm"),
            "apart",
            "more",
        ),
        true => (
            "the difference of the two pitch radii",
            format!("{:.4}mm - {:.4}mm", ra.max(rb), ra.min(rb)),
            "closer",
            "less",
        ),
    };
    let distance = format!(
        "the axes are {:.4}mm apart, {:.4}mm {} than {rule} ({radii} = {nominal:.4}mm)",
        g.distance,
        (g.distance - nominal).abs(),
        if g.distance < nominal { "less" } else { "more" },
    );
    let near = g.distance - drive.apart() * RUN_OUT_MM;
    if g.play.min(drive.play(near)) < -2.0 * ON_GEAR_MM {
        let when = match g.play < -2.0 * ON_GEAR_MM {
            true => String::new(),
            false => format!(
                " when the axes are {RUN_OUT_MM}mm nearer to each other's teeth, which a pivot beside the axis of its gear \
                 can do in a turn"
            ),
        };
        return Some((
            "E0526",
            format!(
                "{distance}: the teeth are pressed into each other{when}. Move the axes {apart} to {nominal:.4}mm and a \
                 little {little} for the play"
            ),
        ));
    }
    if farther > 0.5 * m + 1e-9 {
        return Some((
            "E0526",
            format!(
                "{distance}: the gears do not mesh. At most {:.4}mm (half a module) {little} is left as play: move \
                 them to {nominal:.4}mm and a little {little}",
                0.5 * m
            ),
        ));
    }
    let base = drive.base_distance();
    if g.distance + drive.apart() * RUN_OUT_MM <= base {
        return Some((
            "E0526",
            format!(
                "{distance}: that is nearer than their base circles allow, {base:.4}mm (and {RUN_OUT_MM}mm for a pivot beside \
                 the axis of its gear), so there is no line on which their flanks could push each other. Move the axes \
                 {} towards {nominal:.4}mm",
                if drive.apart() < 0.0 { "farther apart" } else { "apart" }
            ),
        ));
    }
    let far = g.distance + drive.apart() * RUN_OUT_MM;
    let ratio = drive.contact_ratio(far, g.overlap);
    if ratio < 1.0 && drive.lag_drawn(far, g.overlap).is_none() {
        let (way, back) = match drive.apart() < 0.0 {
            false => ("farther apart", "closer"),
            true => ("closer", "farther apart"),
        };
        return Some((
            "E0526",
            format!(
                "{distance}: the next pair of teeth meets only after the last one has let go (contact ratio \
                 {ratio:.3} with the axes {RUN_OUT_MM}mm {way}, which a pivot beside the axis of its gear \
                 can do in a turn). With at least 1 the gears turn each other evenly, below that the edges of the tips have \
                 to push on, and here the driven gear lags by more than {:.4}mm (0.02 modules) before they do. Move the axes \
                 {back}, or take more teeth",
                MOST_LAG * m
            ),
        ));
    }
    let least = drive.least_overlap();
    if g.overlap < (least - ON_GEAR_MM).max(0.5 * least) {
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
        let pitch = TAU * g.distance / drive.count().abs();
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

/// How deep (mm) the teeth of two gears may go into each other beside the place where they push.
const DEEP_MM: f64 = 2.0 * ON_GEAR_MM;

/// What the teeth of two gears do beside the place where their flanks push each other.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(super) enum Rolls {
    /// They pass. Some may touch before the flanks do: the driven gear is then ahead by up to `early` mm (along the pitch
    /// circles).
    Free { early: f64 },
    /// With the play in equal parts on both sides they go so deep (mm) into each other.
    Full { deep: f64 },
    /// Where one gear pushes the other a tip comes on the end of a tooth, so far (mm) from its edge.
    Stuck { off: f64 },
}

/// How two outlines pass each other, with the axes as they are drawn and [`RUN_OUT_MM`] nearer and farther: `at` has the two
/// for that, the way of the first one, and how far ([`Rolling::pushed`]) one pushes the other to a side. `None`: too many teeth
/// pass.
pub(super) fn rolls<'o>(at: impl Fn(f64) -> (Rolling<'o>, Option<[f64; 2]>, f64)) -> Option<Rolls> {
    let mut early: f64 = 0.0;
    for farther in [0.0, -RUN_OUT_MM, RUN_OUT_MM] {
        let (rolling, way, to_side) = at(farther);
        let deep = rolling.depth(0.0, way, DEEP_MM)?;
        if deep > 0.0 {
            return Some(Rolls::Full { deep });
        }
        for shift in [to_side, -to_side] {
            match rolling.pushed(shift, way, DEEP_MM)? {
                Pushed::Stuck(off) => return Some(Rolls::Stuck { off }),
                Pushed::Ahead(by) if farther == 0.0 => early = early.max(by),
                Pushed::Ahead(_) => {}
            }
        }
    }
    Some(Rolls::Free { early })
}

impl GearDrive {
    /// How the outlines of the finished gears pass each other while the first one turns over `turn`, with the axes as they
    /// are drawn and as a pivot beside its axis takes them. [`DEEP_MM`] of overlap are none. `None`: too many teeth pass.
    fn rolls(
        &self,
        outlines: [&Outline; 2],
        facing: &Facing,
        distance: f64,
        turn: Option<[f64; 2]>,
    ) -> Option<Rolls> {
        let widest = outlines.map(Outline::widest);
        // (What the farthest teeth of both do not do, none does.)
        match self.rolls_as([&widest[0], &widest[1]], facing, distance, None) {
            Some(free) if free == Rolls::Free { early: 0.0 } => Some(free),
            Some(_) => self.rolls_as(outlines, facing, distance, turn),
            None => None,
        }
    }

    fn rolls_as(
        &self,
        gears: [&Outline; 2],
        facing: &Facing,
        distance: f64,
        turn: Option<[f64; 2]>,
    ) -> Option<Rolls> {
        rolls(|farther| {
            let distance = distance + farther;
            let rolling = Rolling {
                gears,
                distance,
                angle: facing.angle,
                over: facing.over,
            };
            let to_side = 0.5 * self.play(distance).max(0.0) * self.count().abs() / distance;
            (rolling, self.way(facing, distance, turn), to_side)
        })
    }

    /// The turns (rad) in which a section of the first gear passes its mate while the gear turns over `turn`, whichever of
    /// the two gears is where it is said to be: by the play more, and as far as its teeth lean over.
    fn way(&self, facing: &Facing, distance: f64, turn: Option<[f64; 2]>) -> Option<[f64; 2]> {
        let more = self.play(distance).max(0.0) / self.working_radius(0, distance);
        let lean = (self.common(facing)).map(|z| z * self.gears[0].turn_per_mm());
        turn.map(|t| {
            [
                t[0] + lean[0].min(lean[1]) - more,
                t[1] + lean[0].max(lean[1]) + more,
            ]
        })
    }

    /// The heights along the first gear's axis that both gears have.
    fn common(&self, facing: &Facing) -> [f64; 2] {
        let [low, high] = facing.height([0.0, self.gears[1].width]);
        [low.max(0.0), high.min(self.gears[0].width)]
    }

    /// Where in its own frame each gear can meet the other one.
    pub(crate) fn rooms(&self, frames: &[Transform; 2]) -> [Room; 2] {
        let facing = self.facing(frames);
        let distance = self.geometry(frames).distance;
        let common = self.common(&facing);
        [0, 1].map(|k| {
            let mate = &self.gears[1 - k];
            // (What stands out farther than a module is not looked for.)
            let reach = match mate.ring {
                true => mate.radii().addendum - mate.module,
                false => mate.radii().addendum + mate.module,
            };
            Room {
                heights: if k == 0 { common } else { facing.own(common) },
                radii: match mate.ring {
                    true => [(reach - distance).max(0.0), f64::INFINITY],
                    false => [(distance - reach).max(0.0), distance + reach],
                },
            }
        })
    }
}

/// The least number of hundredths of a millimetre, up to `most`, of which `enough` says so, if it says so of `most`.
pub(super) fn least_hundredths(most: f64, enough: impl Fn(f64) -> bool) -> Option<f64> {
    let (mut lo, mut hi) = (0, (100.0 * most).floor() as u32);
    if hi < 1 || !enough(0.01 * f64::from(hi)) {
        return None;
    }
    while hi - lo > 1 {
        let mid = (lo + hi) / 2;
        match enough(0.01 * f64::from(mid)) {
            true => hi = mid,
            false => lo = mid,
        }
    }
    Some(0.01 * f64::from(hi))
}

/// Why the teeth do not pass each other as `rolls` says, and what helps: each number is tried as the gears are.
fn digs_in(
    drive: &GearDrive,
    facing: &Facing,
    distance: f64,
    outlines: [&Outline; 2],
    rolls: Rolls,
) -> String {
    let forms = drive.gears.map(|g| g.form);
    // The gear that is not the ring, or the smaller one.
    let small = usize::from(forms[0].ring || (!forms[1].ring && forms[1].teeth < forms[0].teeth));
    let farther = distance - drive.nominal_distance();
    let [low, high] = drive.common(facing);
    // Whether they pass, and the next pair of teeth meets in time, with flanks that reach over `reach`.
    let pass = |drive: &GearDrive, gears: [&Outline; 2], distance: f64, reach: [[f64; 2]; 2]| {
        let far = distance + drive.apart() * RUN_OUT_MM;
        distance > RUN_OUT_MM
            && drive.ratio_of(drive.zone_of(far, reach), high - low) >= 1.0
            && matches!(
                drive.rolls(gears, facing, distance, None),
                Some(Rolls::Free { .. })
            )
    };
    let reach = |drive: &GearDrive| drive.gears.map(|g| g.flank_reach());
    // As drawn, with the tips that are left.
    let drawn = |drive: &GearDrive| {
        [0, 1].map(|k| Outline::drawn(&drive.gears[k].form).with_tips(outlines[k].tips()))
    };
    let thinner = |by: f64| {
        let mut drive = drive.clone();
        drive
            .gears
            .iter_mut()
            .for_each(|g| g.form.backlash += 0.5 * by);
        let drawn = drawn(&drive);
        pass(&drive, [&drawn[0], &drawn[1]], distance, reach(&drive))
    };
    let half = 0.5 * drive.form().0;
    let more_play = least_hundredths(half, thinner).map(|by| {
        let sum: f64 = drive.gears.iter().map(|g| g.backlash).sum();
        format!("`backlash` of {:.3}mm in both gears together", sum + by)
    });
    let moved = |by: f64| distance + drive.apart() * by;
    let away = |by: f64| pass(drive, outlines, moved(by), reach(drive));
    let moved = least_hundredths(half - farther.abs(), away)
        .map(|by| format!("the axes {:.4}mm apart", moved(by)));
    let with_teeth = |teeth: u32| {
        let mut drive = drive.clone();
        drive.gears[small].form.teeth = teeth;
        let goes_in = drive.count() * drive.apart() > 0.0 && drive.unlike().is_none();
        let distance = drive.nominal_distance() + farther;
        let drawn = drive.gears.map(|g| Outline::drawn(&g.form));
        goes_in && pass(&drive, [&drawn[0], &drawn[1]], distance, reach(&drive))
    };
    let teeth = forms[small].teeth;
    let near = (1..=MOST_TEETH_AWAY)
        .flat_map(|k| [teeth.checked_sub(k).filter(|z| *z > 3), Some(teeth + k)]);
    let other = near.flatten().find(|z| with_teeth(*z)).map(|z| {
        let name = ["first", "second"][small];
        format!("{z} teeth on the {name} gear, at the distance that belongs to them")
    });
    // Tips that are turned off so far that they pass. (Of a gear in a ring its own ones first, beside each other those of
    // the wheel.)
    let turned = |side: usize| {
        let ring = forms[side].ring;
        let from = forms[side].radii().addendum;
        // (The radius that is written has two digits: rounded to where more is off.)
        let to = |off: f64| match ring {
            true => ((from + off) * 100.0 - 1e-6).ceil() / 100.0,
            false => ((from - off) * 100.0 + 1e-6).floor() / 100.0,
        };
        let off = least_hundredths(half, |off| {
            let mut cut = [outlines[0].clone(), outlines[1].clone()];
            cut[side] = cut[side].with_tips(to(off));
            let mut reach = reach(drive);
            reach[side][usize::from(!ring)] = to(off);
            pass(drive, [&cut[0], &cut[1]], distance, reach)
        })?;
        Some(format!(
            "the tips of the {} gear turned {} to a radius of {:.2}mm",
            ["first", "second"][side],
            if ring { "out" } else { "down" },
            to(off)
        ))
    };
    let order = match forms[1 - small].ring {
        true => [small, 1 - small],
        false => [1 - small, small],
    };
    let tips = order.into_iter().find_map(turned);
    let play = drive.play(distance);
    let how = match rolls {
        Rolls::Stuck { off } => format!(
            "where one gear pushes the other the tips of their teeth meet end on, {off:.4}mm from their edges, beside the \
             place where the flanks push, and the gears jam. More play does not help, since the flanks that push stand as \
             without any"
        ),
        Rolls::Full { deep } | Rolls::Free { early: deep } => format!(
            "the teeth go {deep:.4}mm into each other beside the place where their flanks push, with the play of {play:.4}mm \
             in equal parts on both sides"
        ),
    };
    let own = forms[1 - small].teeth;
    let rule = match forms[1 - small].ring {
        true => format!(
            "a gear with {teeth} teeth does not roll freely in a ring gear with {own}, which needs about 9 teeth more \
             than the gear in it, and that gear not too few"
        ),
        false => format!("the tips of the gear with {own} teeth go into the roots of the one with {teeth}"),
    };
    let helps: Vec<String> = [more_play, moved, other, tips]
        .into_iter()
        .flatten()
        .collect();
    let helps = match helps.is_empty() {
        true => "Take other tooth counts".to_string(),
        false => format!("Any of these is enough: {}", helps.join("; ")),
    };
    format!("{how}: {rule}. {helps}")
}

/// How many teeth more or fewer are tried for a gear that digs in.
const MOST_TEETH_AWAY: u32 = 12;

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
struct Ask {
    /// The way of the first gear (rad; `None`: any angle).
    turn: Option<[f64; 2]>,
    /// How much width (mm) the teeth that touch at one time have to share.
    least: f64,
    wanted: Wanted,
    /// How far (mm along the line of contact) the driven gear may be behind.
    lag: f64,
}

/// Which of the gaps on a way is asked for.
#[derive(Clone, Copy)]
enum Wanted {
    /// The nearest to where the gears are drawn.
    Nearest,
    /// The longest one, with what of it lies up to [`BEYOND`] past the ends of the way.
    Longest,
}

/// How far (tooth pitches) a gap is followed past the end of the way that it reaches into. A longer one lets a tooth past the
/// next one of the mate ([`GearDrive::off_held`]).
const BEYOND: f64 = 0.5;

/// How far teeth let go of each other on a way.
#[derive(Clone, Debug, PartialEq)]
pub(crate) struct Slack {
    /// How far (mm along the pitch circles) the driven gear lags at most where the edge of a tooth has to push on, on the
    /// stretches that this bridges.
    pub(crate) lag: f64,
    /// The one that is wanted of the stretches that it does not.
    pub(crate) gap: Option<Gap>,
}

/// A stretch of the way on which too little of the teeth touches, even with the driven gear [`MOST_LAG`] behind.
#[derive(Clone, Debug, PartialEq)]
pub(crate) struct Gap {
    /// Where it begins, as the turn (rad) of the first gear about its own `+Z` from where it is drawn.
    pub(crate) turn: f64,
    /// How long it is, in tooth pitches.
    pub(crate) pitches: f64,
    /// The width (mm) that the touching teeth have to share.
    pub(crate) least: f64,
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
    /// The radius at which the other gear would touch it (mm).
    pub(crate) at: f64,
    /// The radii at which enough of the flank is there; `None`: at none.
    pub(crate) there: Option<[f64; 2]>,
}

/// Along the line of contact (mm): from where it leaves the base circle of the first gear to that of the second. The
/// base radii are signed as [`Gear::count`], and a gear with a negative one is counted backwards from its own end.
struct Line {
    /// The distance of the axes it belongs to.
    distance: f64,
    seen: Seen,
    /// The way between two teeth.
    pitch: f64,
    /// Where tooth 0 of the first gear touches it in the drawn pose at height 0, and how much farther on each mm going up.
    first: f64,
    rise: f64,
    /// The sum of the numbers of two teeth that meet, each counted the way they pass along the line.
    meets: i64,
    /// How far these two are apart along the line in the drawn pose.
    apart: f64,
    /// `+1`: the flanks on the side to which a gear turns by the right hand; `-1`: the others.
    way: f64,
}

/// What two gears on parallel axes are to each other, about the axis of the first one.
struct Facing {
    /// Where the tooth on `+X` of each gear stands at height 0 of the first gear, from where the gears touch (rad).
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

    /// The other way round: heights along the first gear's axis in the second gear's own frame.
    fn own(&self, h: [f64; 2]) -> [f64; 2] {
        match self.over {
            true => [self.along - h[1], self.along - h[0]],
            false => [h[0] - self.along, h[1] - self.along],
        }
    }
}

/// How two flanks touch while they run on along the line of contact: over no width at `at[0]`, over `width` (mm) from
/// `at[1]` to `at[2]`, over none again at `at[3]`. (Straight teeth do so over all of it at once.)
#[derive(Clone, Copy, Debug, PartialEq)]
struct Touch {
    at: [f64; 4],
    width: f64,
}

impl Touch {
    /// Where the flanks are both there from `s[0]` to `s[1]` on the line at the heights `h`, and the contact moves by
    /// `rise` on the line for each mm going up.
    fn of(s: [f64; 2], h: [f64; 2], rise: f64) -> Touch {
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

impl GearDrive {
    fn facing(&self, [a, b]: &[Transform; 2]) -> Facing {
        let axis = a.z_axis();
        let between = sub(b.trans, a.trans);
        let along = dot(between, axis);
        let across = sub(between, scale(axis, along));
        let over = dot(axis, b.z_axis()) < 0.0;
        let seen = |side: usize, gear: &Transform, sign: f64| {
            // To where the gears touch: beyond the other axis, or away from it, where that is a ring gear's.
            let there = sign * (self.gears[side].count() * self.apart()).signum();
            let d = gear.inverse().apply_dir(scale(across, there));
            d[1].atan2(d[0])
        };
        let turned = if over { 1.0 } else { -1.0 };
        Facing {
            angle: [
                -seen(0, a, 1.0),
                turned * seen(1, b, -1.0) - self.gears[1].turn_per_mm() * along,
            ],
            over,
            along,
        }
    }

    /// `off`: how far a tooth stands off the middle of the gap in the drawn pose, along the line of contact.
    fn line(&self, facing: &Facing, distance: f64, way: f64, off: f64) -> Line {
        let seen = self.seen(distance);
        let Seen { base, length } = seen;
        let working = self.working_angle(distance);
        let pitch = (TAU * base[0] / f64::from(self.gears[0].teeth)).abs();
        let [first, other] = [0, 1]
            .map(|k| base[k] * (way * facing.angle[k] + self.gears[k].half_at_base() + working));
        // The teeth that meet are those of the gap that a tooth stands in: with much play it is farther to them than to
        // the next ones.
        let there = 0.5 * self.play(distance) * working.cos() + way * off;
        let meets = ((length - first - other - there) / pitch).round();
        Line {
            distance,
            seen,
            pitch,
            first,
            rise: base[0] * way * self.gears[0].turn_per_mm(),
            meets: meets as i64,
            apart: length - first - other - meets * pitch,
            way,
        }
    }

    /// How far (either way) the two gears may stand off the angles that their teeth ask for, as they are drawn: in their
    /// play, with the axes [`RUN_OUT_MM`] beside where they are. (The turn of a gear in rad, times its teeth: the same
    /// for both.)
    pub(crate) fn off_drawn(&self, frames: &[Transform; 2]) -> f64 {
        self.off(&self.geometry(frames), RUN_OUT_MM, 0.0)
    }

    /// The same where the axes get up to `aside` mm from where they are drawn, any way, and one gear slides up to `slid`
    /// mm along the other one, either way: helical teeth turn it.
    fn off(&self, sits: &MeshGeometry, aside: f64, slid: f64) -> f64 {
        let apart = sits.distance + self.apart() * aside;
        let play = 0.5 * self.play(apart).max(0.0) * self.working_angle(apart).cos();
        let phase = sits.phase.abs() * self.working_angle(sits.distance).cos();
        let twisted: f64 = self.gears.iter().map(|g| g.stands_back()).sum();
        let behind = twisted + FLATS * self.form().0;
        // (Moved by `aside`, a flank gets at most that far along the line of contact.)
        let own = &self.gears[0];
        let along =
            play + phase + behind + aside + slid * own.turn_per_mm().abs() * own.radii().base;
        along * f64::from(own.teeth) / own.radii().base
    }

    /// As [`Self::off_drawn`], for the finished gears while the first one turns over `turn`, the axes get up to `aside`
    /// mm from where they are drawn and the second gear stands from `slid[0]` to `slid[1]` mm higher along the first
    /// one's `+Z`. `None`: it is not shown that their teeth hold each other all the while.
    pub(crate) fn off_held(
        &self,
        frames: &[Transform; 2],
        flanks: [&Flanks; 2],
        turn: [f64; 2],
        (aside, slid): (f64, [f64; 2]),
    ) -> Option<f64> {
        let Slack { lag, gap } = self.slack(frames, flanks, Some(turn), (aside, slid))?;
        let gap = gap.map_or(0.0, |gap| gap.pitches);
        // Where no flanks touch, a tooth still stands in the way of the next one as soon as it lags by the length of that
        // stretch, as long as it is thicker than that along the line. (That is told of outer teeth only.)
        let thick = self.gears.iter().map(|g| match g.ring {
            true => 0.0,
            false => (0.45 - g.backlash / (PI * g.module)).max(0.0),
        });
        let slides = slid[0].abs().max(slid[1].abs());
        (gap <= thick.fold(f64::INFINITY, f64::min)).then(|| {
            let sits = self.geometry(frames);
            self.off(&sits, aside, slides) + (gap * TAU).max(self.as_turn(lag, sits.distance))
        })
    }

    /// The turn (rad, times the teeth of the gear that turns by it) of a way of `mm` along the pitch circles.
    pub(crate) fn as_turn(&self, mm: f64, distance: f64) -> f64 {
        mm / self.working_radius(0, distance) * f64::from(self.gears[0].teeth)
    }

    /// Where the finished teeth share less than half of the width that [`Self::hold`] asks, while the first gear turns over
    /// `turn` (`None`: any angle), the axes get up to `aside` mm from where they are drawn and the second gear stands from
    /// `slid[0]` to `slid[1]` mm higher along the first one's `+Z`: the longest stretch. `None`: that cannot be told.
    pub(crate) fn slack(
        &self,
        frames: &[Transform; 2],
        flanks: [&Flanks; 2],
        turn: Option<[f64; 2]>,
        (aside, slid): (f64, [f64; 2]),
    ) -> Option<Slack> {
        let facing = self.facing(frames);
        let sits = self.geometry(frames);
        if sits.distance + self.apart() * aside <= self.base_distance() {
            return None;
        }
        let least = 0.5 * self.least_width(flanks);
        // What of the second gear is there wherever it slides to.
        let own = if facing.over {
            [-slid[1], -slid[0]]
        } else {
            slid
        };
        let lasting = flanks[1].lasting(own);
        let off = sits.phase * self.working_angle(sits.distance).cos();
        let mut all = Slack {
            lag: 0.0,
            gap: None,
        };
        for farther in [0.0, self.apart() * aside] {
            for way in [1.0, -1.0] {
                let line = self.line(&facing, sits.distance + farther, way, off);
                let ask = Ask {
                    turn,
                    least,
                    wanted: Wanted::Longest,
                    lag: 0.0,
                };
                let (_, found) = self.held_lagging(&facing, &line, [flanks[0], &lasting], ask)?;
                all.lag = all.lag.max(found.lag);
                let longer = |g: &Gap| all.gap.as_ref().is_none_or(|h| g.pitches > h.pitches);
                all.gap = found.gap.filter(longer).or(all.gap);
            }
        }
        Some(all)
    }

    /// The contact ratio, and how far the teeth let go of each other.
    fn held_lagging(
        &self,
        facing: &Facing,
        line: &Line,
        flanks: [&Flanks; 2],
        ask: Ask,
    ) -> Option<(f64, Slack)> {
        let (ratio, gap) = self.held(facing, line, flanks, ask)?;
        let Some(gap) = gap else {
            return Some((ratio, Slack { lag: 0.0, gap }));
        };
        let cos = self.working_angle(line.distance).cos();
        let holds = |lag: f64| {
            Some(
                self.held(facing, line, flanks, Ask { lag, ..ask })?
                    .1
                    .is_none(),
            )
        };
        let slack = match least_lag(MOST_LAG * self.form().0 * cos, holds) {
            Some(lag) => Slack {
                lag: lag / cos,
                gap: None,
            },
            None => Slack {
                lag: 0.0,
                gap: Some(gap),
            },
        };
        Some((ratio, slack))
    }

    /// How much width (mm) the teeth that touch at one time have to share: that of `least_overlap`, of the finished gears.
    fn least_width(&self, flanks: [&Flanks; 2]) -> f64 {
        let [a, b] = flanks.map(Flanks::width);
        let least = self.form().0.min(a).min(b);
        // (A tolerance never makes nothing enough.)
        (least - ON_GEAR_MM).max(0.5 * least).max(1e-6)
    }

    /// The least gap between the tips of one gear (mm, `None`: none passes) and the roots of the other. (Of a ring gear they
    /// lie the other way round, and so does the distance.)
    fn root_gap(&self, distance: f64, tips: [Option<f64>; 2]) -> f64 {
        let gap = |k: usize| {
            let [own, other] = [
                self.gears[k].count().signum(),
                self.gears[1 - k].count().signum(),
            ];
            let left = self.apart() * distance - other * self.gears[1 - k].radii().dedendum;
            tips[k].map_or(f64::INFINITY, |tip| left - own * tip)
        };
        gap(0).min(gap(1))
    }

    /// How much (mm) tips touch before the flanks would, or what keeps the gears from turning: material of the one gear comes
    /// where the other one has some.
    fn blocks(
        &self,
        facing: &Facing,
        distance: f64,
        outlines: [&Outline; 2],
        turn: Option<[f64; 2]>,
    ) -> Result<f64, Hold> {
        let rolling = Rolling {
            gears: outlines,
            distance,
            angle: facing.angle,
            over: facing.over,
        };
        let way = self.way(facing, distance, turn);
        let tips = [0, 1].map(|k| rolling.tip_between(k, way));
        for (nearer, when) in [
            (0.0, String::new()),
            (
                RUN_OUT_MM,
                format!(
                    " when the axes are {RUN_OUT_MM}mm nearer to each other's teeth, which a pivot beside the axis of its \
                     gear can do in a turn"
                ),
            ),
        ] {
            let gap = self.root_gap(distance - self.apart() * nearer, tips);
            if gap < -ON_GEAR_MM {
                let name = |k: usize| {
                    let tip = tips[k].map(|tip| format!("the {} gear at {tip:.4}mm", ["first", "second"][k]));
                    tip.into_iter()
                };
                let which: Vec<String> = [0, 1].into_iter().flat_map(name).collect();
                return Err(Hold::Blocked(format!(
                    "the tips of the teeth stand {:.4}mm in the roots of the other gear{when} (tips of {}, the axes \
                     {distance:.4}mm apart): move the axes {}, or turn the tips off",
                    -gap,
                    which.join(", of "),
                    if self.apart() < 0.0 { "closer" } else { "apart" }
                )));
            }
        }
        match self.rolls(outlines, facing, distance, turn) {
            None => Err(Hold::TooMany),
            Some(Rolls::Free { early }) => Ok(early),
            Some(rolls) => {
                let why = digs_in(self, facing, distance, outlines, rolls);
                Err(Hold::Blocked(why))
            }
        }
    }

    /// Whether the teeth of the finished gears hold each other while the first gear turns from `turn[0]` to
    /// `turn[1]` (rad, about its own `+Z`, from where it is drawn; `None`: any angle), with the axes as far apart
    /// as they are drawn and as a pivot beside its axis takes them. The gears have to fit ([`GearDrive::misfit`]).
    ///
    /// Teeth touch along the line of contact, one pair after the other, helical ones at another place of it at every
    /// height. All that touch at one time have to share enough of their width, all along the way, whichever of the two
    /// gears pushes the other and whichever way they turn; or an edge pushes on up to the next pair of teeth, the driven gear
    /// no more than [`MOST_LAG`] behind. Nowhere on it may material of the one gear (`outlines`, over
    /// [`Self::rooms`]) come where the other one has some.
    pub(crate) fn hold(
        &self,
        frames: &[Transform; 2],
        flanks: [&Flanks; 2],
        outlines: [&Outline; 2],
        turn: Option<[f64; 2]>,
    ) -> Hold {
        let facing = self.facing(frames);
        let sits = self.geometry(frames);
        let distance = sits.distance;
        let early = match self.blocks(&facing, distance, outlines, turn) {
            Ok(early) => early,
            Err(hold) => return hold,
        };
        let off = sits.phase * self.working_angle(distance).cos();
        let mut ratio = f64::INFINITY;
        let mut gap: Option<Gap> = None;
        let mut lag: f64 = 0.0;
        for farther in [0.0, -RUN_OUT_MM, RUN_OUT_MM] {
            for way in [1.0, -1.0] {
                let line = self.line(&facing, distance + farther, way, off);
                let ask = Ask {
                    turn,
                    least: self.least_width(flanks),
                    wanted: Wanted::Nearest,
                    lag: 0.0,
                };
                let Some((mean, found)) = self.held_lagging(&facing, &line, flanks, ask) else {
                    return Hold::TooMany;
                };
                if farther == 0.0 {
                    ratio = ratio.min(mean);
                }
                lag = lag.max(found.lag);
                let nearer = |g: &Gap| gap.as_ref().is_none_or(|h| g.turn.abs() < h.turn.abs());
                gap = found.gap.filter(nearer).or(gap);
            }
        }
        match gap {
            Some(gap) => Hold::Gap(gap),
            None => Hold::Whole { ratio, early, lag },
        }
    }

    /// The contact ratio ([`Hold::Whole`]) and the gap that is `wanted`: where the teeth share less than `least` mm of
    /// width with the driven gear up to `lag` mm (along the line of contact) behind. `None`: too much to look at.
    fn held(
        &self,
        facing: &Facing,
        line: &Line,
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
        let around = i128::from(teeth[0]) / common * i128::from(teeth[1]);
        // How far the flanks of the first gear run on along the line. Either gear may be the one that stands as the ranges
        // say: the first one is then ahead by as much as its flank is away from the other one's.
        let behind: f64 = self.gears.iter().map(|g| g.stands_back()).sum();
        let ahead = line.apart.max(0.0) + behind + lag + ON_GEAR_MM;
        let half = 0.5 * around as f64 * line.pitch;
        let beyond = match wanted {
            Wanted::Longest => BEYOND * line.pitch,
            Wanted::Nearest => 0.0,
        };
        let way = match turn {
            Some(turn) => {
                let ends = turn.map(|t| line.way * line.seen.base[0] * t);
                let lo = ends[0].min(ends[1]) + line.apart.min(0.0) - ON_GEAR_MM;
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
        let whole = self.sections(facing, line, [&drawn[0].kinds[0], &drawn[1].kinds[0]]);
        let whole = self.touches(line, &whole, (0.0, [&[]; 2]));
        let zone = [
            whole.iter().map(|t| t.at[0]).fold(f64::INFINITY, f64::min),
            whole
                .iter()
                .map(|t| t.at[3])
                .fold(f64::NEG_INFINITY, f64::max),
        ];
        // (An edge pushes on by less than a pitch.)
        let more = if lag > 0.0 { line.pitch } else { 0.0 };
        let steps = [
            (zone[0] - more - line.first - to) / line.pitch,
            (zone[1] + more - line.first - from) / line.pitch,
        ];
        if !(steps[1] - steps[0]).is_finite() || steps[1] - steps[0] > MOST_TOUCHES as f64 {
            return None;
        }
        let steps = steps[0].floor() as i64..=steps[1].ceil() as i64;
        let side = usize::from(line.way < 0.0);
        let signs = self
            .gears
            .map(|g| if g.ring { -1 } else { 1 } * line.way as i64);
        let pair = |step: i64| {
            let other = signs[1] * (line.meets - step);
            [
                (signs[0] * step).rem_euclid(teeth[0]) as usize,
                (if facing.over { -other } else { other }).rem_euclid(teeth[1]) as usize,
            ]
        };
        let sides = [side, if facing.over { 1 - side } else { side }];
        let kinds_of = |step: i64| {
            let [n, m] = pair(step);
            Some([
                flanks[0].of.get(n)?[sides[0]],
                flanks[1].of.get(m)?[sides[1]],
            ])
        };
        let mut sections: BTreeMap<[usize; 2], Sections> = BTreeMap::new();
        for step in steps.start() - 1..=steps.end() + 1 {
            let kinds = kinds_of(step)?;
            sections.entry(kinds).or_insert_with(|| {
                let of = [&flanks[0].kinds[kinds[0]], &flanks[1].kinds[kinds[1]]];
                let there = self.sections(facing, line, of);
                let touch = |s: &&Section| !s.touching(line, 0.0, [false; 2]).is_empty();
                let heights = there.iter().filter(touch).map(|s| s.heights).collect();
                (there, joined(heights))
            });
        }
        let mut known: BTreeMap<[[usize; 2]; 3], (Vec<Touch>, f64)> = BTreeMap::new();
        let mut all: Vec<Touch> = Vec::new();
        let (mut pairs, mut length) = (0u32, 0.0);
        for step in steps.clone() {
            // (A pair takes over from the one that is a step farther on the line, and hands on to the one a step back.)
            let kinds = [kinds_of(step + 1)?, kinds_of(step)?, kinds_of(step - 1)?];
            let (there, long) = known.entry(kinds).or_insert_with(|| {
                let [before, own, behind] = kinds.map(|k| &sections[&k]);
                let there = self.touches(line, &own.0, (lag, [&before.1, &behind.1]));
                let long = length_of(&there);
                (there, long)
            });
            let start = line.first + step as f64 * line.pitch;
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
        let ratio = length / f64::from(pairs.max(1)) / line.pitch;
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
                let at = middle + line.first + step as f64 * line.pitch;
                let Some(at) = whole
                    .iter()
                    .find_map(|t| self.contact_at(facing, line, t, at))
                else {
                    continue;
                };
                let teeth = pair(step);
                for side in [0, 1] {
                    let along = [at, line.seen.length - at][side];
                    let at = line.seen.base[side].hypot(along);
                    let flank = &flanks[side].kinds[flanks[side].of[teeth[side]][sides[side]]];
                    let enough =
                        |z: &[[f64; 2]]| z.iter().map(|z| z[1] - z[0]).sum::<f64>() >= least;
                    let there: Vec<[f64; 2]> =
                        flank.iter().filter(|s| enough(&s.z)).map(|s| s.r).collect();
                    if !there.iter().any(|r| r[0] <= at && at <= r[1]) {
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
                            at,
                            there: there.first().zip(there.last()).map(|(a, b)| [a[0], b[1]]),
                        });
                    }
                }
            }
            Gap {
                turn: begins / (line.way * line.seen.base[0]),
                pitches: (g[1] - g[0]) / line.pitch,
                least,
                short,
            }
        });
        Some((ratio, gap))
    }

    /// Where on the line (mm) two drawn flanks touch that have run on to `at`: in the middle of the heights at which they do.
    fn contact_at(&self, facing: &Facing, line: &Line, touch: &Touch, at: f64) -> Option<f64> {
        if !(touch.at[0] <= at && at <= touch.at[3]) {
            return None;
        }
        let h = facing.height([0.0, self.gears[1].width]);
        let h = [h[0].max(0.0), h[1].min(self.gears[0].width)];
        let zone = self.zone(line.distance);
        let ends = h.map(|h| (at + line.rise * h).clamp(zone[0], zone[1]));
        Some(0.5 * (ends[0] + ends[1]))
    }

    /// What two flanks cover of the line of contact, by the heights along the first gear's axis at which that is the same.
    fn sections(&self, facing: &Facing, line: &Line, of: [&Flank; 2]) -> Vec<Section> {
        let [own, other] = [0, 1].map(|side| {
            let columns = columns(of[side]).into_iter().map(move |c| {
                let on = c.r.iter().map(|r| self.on_line(line.seen, [*r; 2])[side]);
                let heights = if side == 0 { c.z } else { facing.height(c.z) };
                (heights, joined(on.collect()))
            });
            columns.collect::<Vec<_>>()
        });
        let mut out = Vec::new();
        for (a, on_own) in &own {
            for (b, on_other) in &other {
                let heights = [a[0].max(b[0]), a[1].min(b[1])];
                if heights[1] > heights[0] {
                    let flanks = [on_own.clone(), on_other.clone()];
                    out.push(Section { heights, flanks });
                }
            }
        }
        out
    }

    /// How two flanks touch, where the pair of teeth passes height 0 of the first gear at 0 on the line, with the second gear
    /// up to `lag` mm (along the line) behind. `beside`: the heights at which the flanks of the pair that comes before and of
    /// the one behind it touch: an edge pushes on only up to the next pair of teeth.
    fn touches(
        &self,
        line: &Line,
        sections: &[Section],
        (lag, beside): (f64, [&[[f64; 2]]; 2]),
    ) -> Vec<Touch> {
        let mut out = Vec::new();
        for section in sections {
            let [lo, hi] = section.heights;
            let ends = beside.iter().copied().flatten().flatten().copied();
            let mut stops: Vec<f64> = ends
                .filter(|z| lo < *z && *z < hi)
                .chain([lo, hi])
                .collect();
            stops.sort_by(f64::total_cmp);
            stops.dedup();
            for &[lo, hi] in stops.array_windows() {
                let goes_on = beside.map(|z| z.iter().any(|z| z[0] <= lo && hi <= z[1]));
                let on = section.touching(line, lag, goes_on);
                let of = |s| Touch::of(s, [lo, hi], line.rise);
                out.extend(on.into_iter().map(of));
            }
        }
        out
    }
}

/// Those of a pair of flanks, and the heights at which these touch.
type Sections = (Vec<Section>, Vec<[f64; 2]>);

/// What two flanks cover of the line of contact at some heights.
#[derive(Clone, Debug, PartialEq)]
struct Section {
    /// Along the first gear's axis.
    heights: [f64; 2],
    /// Of either gear, in order and apart from each other.
    flanks: [Vec<[f64; 2]>; 2],
}

impl Section {
    /// Where on the line they touch: see [`stretch`].
    fn touching(&self, line: &Line, lag: f64, goes_on: [bool; 2]) -> Vec<[f64; 2]> {
        let [own, other] = &self.flanks;
        let pairs = own.iter().flat_map(|a| other.iter().map(move |b| [*a, *b]));
        joined(
            pairs
                .filter_map(|of| stretch(line.seen, of, lag, goes_on, line.pitch))
                .collect(),
        )
    }
}
