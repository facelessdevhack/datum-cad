//! Gears on parallel axes: spur gears.

use super::{GearDrive, Misfit, Pitch, ON_GEAR_MM};
use crate::assembly::Transform;
use crate::collide::{add, cross, dot, scale, sub};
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
