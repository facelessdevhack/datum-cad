//! `gear_drive(a, b)`: two gears that mesh turn each other (LANGUAGE.md §9.5).
//!
//! What the two gears are ([`GearDrive`]), where and how they touch ([`Pitch`]) and what keeps them from
//! meshing ([`Misfit`]). A kind of pair is a file of its own that answers these two questions; so far there are
//! gears on parallel axes ([`parallel`]). How a train of them turns: [`crate::mechanism::gears`].
//!
//! Frames: a gear's own frame is that of `spur_gear` (axis on `+Z`, face from `z = 0` to its width,
//! the middle of tooth 0 on `+X`). Lengths in mm, angles in rad.

use crate::assembly::Transform;
use crate::collide::{cross, dot, sub};
use crate::gear::{gear_radii, involute_profile, GearRadii};
use crate::ir::ShapeId;
use crate::span::Span;

pub(crate) mod flanks;
pub mod meshing;
pub(crate) mod parallel;

pub use crate::mechanism::gears::turns_with;

/// How far (mm) a gear may sit off its axis or its teeth off the middle of the play. An angle counts
/// by how far it moves the gear's farthest point.
pub const ON_GEAR_MM: f64 = crate::path_rail::ON_RACK_MM;

/// One gear of a `gear_drive`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Gear {
    /// The `spur_gear`, before the moves that place it in its part.
    pub shape: ShapeId,
    /// The solid it was named by: a copy of a gear is told from the others by it.
    pub operand: ShapeId,
    pub module: f64,
    pub pressure_angle: f64,
    pub teeth: u32,
    pub width: f64,
    /// How much thinner its teeth are, along the pitch circle.
    pub backlash: f64,
}

impl Gear {
    pub fn pitch_radius(&self) -> f64 {
        self.module * f64::from(self.teeth) / 2.0
    }

    pub fn radii(&self) -> GearRadii {
        gear_radii(self.module, self.teeth, self.pressure_angle)
    }

    /// Its outline as it is drawn.
    pub fn profile(&self) -> Vec<(f64, f64)> {
        involute_profile(self.module, self.teeth, self.pressure_angle, self.backlash)
    }

    /// The farthest point of the gear from its frame's origin.
    pub fn reach(&self) -> f64 {
        (self.pitch_radius() + self.module).hypot(self.width)
    }
}

/// One `gear_drive(a, b)`.
#[derive(Clone, Debug, PartialEq)]
pub struct GearDrive {
    pub gears: [Gear; 2],
    pub span: Span,
}

/// Where two gears touch.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) struct Pitch {
    /// A point on both pitch surfaces.
    pub(crate) point: [f64; 3],
    /// The normal that both flanks share there (of any length, one way or the other).
    pub(crate) normal: [f64; 3],
}

/// The code of what keeps two gears from meshing, and what the message says after "`gear_drive`: ".
pub(crate) type Misfit = (&'static str, String);

impl Pitch {
    /// Which way each gear turns about its own `+Z` to push along the normal. Their teeth pass at one speed:
    /// `teeth · sense · turn` against the part that carries both axes is the same for both.
    pub(crate) fn senses(&self, frames: &[Transform; 2]) -> [i128; 2] {
        frames.each_ref().map(|gear| {
            let push = cross(gear.z_axis(), sub(self.point, gear.trans));
            match dot(push, self.normal) < 0.0 {
                true => -1,
                false => 1,
            }
        })
    }
}

impl GearDrive {
    /// Where the gears touch, their own frames at `frames` in one common frame. `None`: nowhere, whichever way
    /// they turn.
    pub(crate) fn pitch(&self, frames: &[Transform; 2]) -> Option<Pitch> {
        parallel::pitch(self, frames)
    }

    /// The first thing that keeps them from meshing.
    pub(crate) fn misfit(&self, frames: &[Transform; 2]) -> Option<Misfit> {
        parallel::misfit(self, &self.geometry(frames))
    }
}

#[cfg(test)]
mod tests;
