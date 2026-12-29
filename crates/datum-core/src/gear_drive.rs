//! `gear_drive(a, b)`: two spur gears that mesh turn each other (LANGUAGE.md §9.5).
//!
//! What the two gears are ([`GearDrive`]) and how they sit to each other in a pose
//! ([`MeshGeometry`]). How a train of them turns: [`crate::mechanism::gears`].
//!
//! Frames: a gear's own frame is that of `spur_gear` (axis on `+Z`, face from `z = 0` to its width,
//! the middle of tooth 0 on `+X`). Lengths in mm, angles in rad.

use crate::assembly::Transform;
use crate::gear::{gear_radii, involute_profile};
use crate::ir::ShapeId;
use crate::span::Span;
use std::f64::consts::{PI, TAU};

/// How far (mm) a gear may sit off its axis or its teeth off the middle of the play. An angle counts
/// by how far it moves the gear's farthest point.
pub const ON_GEAR_MM: f64 = crate::path_rail::ON_RACK_MM;

/// One `gear_drive(a, b)`.
#[derive(Clone, Debug, PartialEq)]
pub struct GearDrive {
    /// The two `spur_gear`s, each before the moves that place it in its part.
    pub gears: [ShapeId; 2],
    /// The solids they were named by: a copy of a gear is told from the others by it.
    pub operands: [ShapeId; 2],
    pub module: f64,
    pub pressure_angle: f64,
    pub teeth: [u32; 2],
    pub widths: [f64; 2],
    pub span: Span,
}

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

fn dot(a: [f64; 3], b: [f64; 3]) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}

fn cross(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    ]
}

impl GearDrive {
    pub fn pitch_radius(&self, side: usize) -> f64 {
        self.module * f64::from(self.teeth[side]) / 2.0
    }

    /// The distance of the axes at which the pitch circles touch: no play.
    pub fn nominal_distance(&self) -> f64 {
        self.pitch_radius(0) + self.pitch_radius(1)
    }

    /// The farthest point of a gear from its frame's origin.
    pub fn reach(&self, side: usize) -> f64 {
        (self.pitch_radius(side) + self.module).hypot(self.widths[side])
    }

    /// How much of their faces the gears have to share.
    pub fn least_overlap(&self) -> f64 {
        self.module.min(self.widths[0]).min(self.widths[1])
    }

    /// The pressure angle at which the gears work with their axes `distance` apart.
    fn working_angle(&self, distance: f64) -> f64 {
        let cos = self.nominal_distance() / distance * self.pressure_angle.cos();
        cos.min(1.0).acos()
    }

    /// [`MeshGeometry::play`] with the axes `distance` apart.
    pub fn play(&self, distance: f64) -> f64 {
        2.0 * distance * (inv(self.working_angle(distance)) - inv(self.pressure_angle))
    }

    /// [`MeshGeometry::contact_ratio`] with the axes `distance` apart: the part of the line of contact that
    /// lies on the drawn flanks of both gears, in base pitches.
    pub fn contact_ratio(&self, distance: f64) -> f64 {
        let whole = distance * self.working_angle(distance).sin();
        // Along that line from where it leaves the base circle: where the flank begins and where it ends.
        let [a, b] = [0, 1].map(|side| {
            let radii = gear_radii(self.module, self.teeth[side], self.pressure_angle);
            let profile = involute_profile(self.module, self.teeth[side], self.pressure_angle);
            let tip = profile.iter().map(|p| p.0.hypot(p.1)).fold(0.0, f64::max);
            [radii.base.max(radii.dedendum), tip]
                .map(|r| (r * r - radii.base * radii.base).max(0.0).sqrt())
        });
        let active = a[1].min(whole - b[0]) - a[0].max(whole - b[1]);
        active.max(0.0) / (PI * self.module * self.pressure_angle.cos())
    }

    /// The gears with their own frames at `frames`, in one common frame.
    pub fn geometry(&self, frames: &[Transform; 2]) -> MeshGeometry {
        let [a, b] = frames;
        let [za, zb] = [a.z_axis(), b.z_axis()];
        let between: [f64; 3] = std::array::from_fn(|k| b.trans[k] - a.trans[k]);
        let along = dot(between, za);
        let across: [f64; 3] = std::array::from_fn(|k| between[k] - along * za[k]);
        let distance = dot(across, across).sqrt();
        let c = cross(za, zb);
        let tilt = dot(c, c).sqrt().atan2(dot(za, zb).abs());

        let sense = dot(za, zb).signum();
        let end = along + sense * self.widths[1];
        let overlap = along.max(end).min(self.widths[0]) - along.min(end).max(0.0);

        let radii = |side: usize| gear_radii(self.module, self.teeth[side], self.pressure_angle);
        let [ra, rb] = [radii(0), radii(1)];
        let root_gap = distance - (ra.addendum + rb.dedendum).max(rb.addendum + ra.dedendum);

        // The teeth of a gear where it faces the other one, counted about its own axis: 0 where a
        // tooth stands there, half a turn where a gap does.
        let facing = |frame: &Transform, d: [f64; 3], teeth: u32| {
            let d = frame.inverse().apply_dir(d);
            f64::from(teeth) * d[1].atan2(d[0])
        };
        let seen_from_a = facing(a, across, self.teeth[0]);
        let seen_from_b = facing(b, across.map(|x| -x), self.teeth[1]);
        // Both about the axis of A: a tooth of the one meets a gap of the other.
        let off = wrap(seen_from_a + sense * seen_from_b - PI, TAU);
        let [z0, z1] = self.teeth.map(f64::from);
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

#[cfg(test)]
mod tests;
