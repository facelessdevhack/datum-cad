//! `gear_drive(a, b)`: two gears that mesh turn each other (LANGUAGE.md §9.5).
//!
//! What the two gears are ([`GearDrive`]), where and how they touch ([`Pitch`]) and what keeps them from
//! meshing ([`Misfit`]). A kind of pair is a file of its own that answers these two questions: gears on parallel axes
//! ([`parallel`]) and on shafts that cross ([`crossed`]). How a train of them turns: [`crate::mechanism::gears`].
//!
//! Frames: a gear's own frame is that of `spur_gear` (axis on `+Z`, face from `z = 0` to its width,
//! the middle of tooth 0 on `+X`). Lengths in mm, angles in rad.

use crate::assembly::Transform;
use crate::collide::{cross, dot, sub};
use crate::gear::worm::Worm;
use crate::gear::{AnyGear, GearRadii, GearTeeth, Section};
use crate::ir::ShapeId;
use crate::span::Span;

pub(crate) mod crossed;
pub(crate) mod flanks;
mod held;
pub(crate) mod lag;
pub mod meshing;
pub(crate) mod parallel;
pub(crate) mod planets;
pub(crate) mod rack_roll;
pub(crate) mod racks;
pub(crate) mod section;
pub(crate) mod tips;

pub use crate::mechanism::gears::turns_with;

/// How far (mm) a gear may sit off its axis or its teeth off the middle of the play. An angle counts
/// by how far it moves the gear's farthest point.
pub const ON_GEAR_MM: f64 = crate::path_rail::ON_RACK_MM;

/// One gear of a `gear_drive`, with the numbers it is drawn from.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Gear {
    /// The gear, before the moves that place it in its part.
    pub shape: ShapeId,
    /// The solid it was named by: a copy of a gear is told from the others by it.
    pub operand: ShapeId,
    /// Its teeth by the numbers in its own plane; of a worm those across its axis.
    pub form: GearTeeth,
    pub worm: Option<Worm>,
}

impl std::ops::Deref for Gear {
    type Target = GearTeeth;
    fn deref(&self) -> &GearTeeth {
        &self.form
    }
}

impl Gear {
    pub fn new(shape: ShapeId, operand: ShapeId, gear: AnyGear) -> Gear {
        let (form, worm) = match gear {
            AnyGear::Round(gear) => (gear, None),
            AnyGear::Worm(worm) => (worm.across(), Some(worm)),
        };
        Gear {
            shape,
            operand,
            form,
            worm,
        }
    }

    pub fn radii(&self) -> GearRadii {
        self.worm.map_or(self.form.radii(), |worm| worm.radii())
    }

    /// The radii over which its flanks are involutes at every height.
    pub fn flank_reach(&self) -> [f64; 2] {
        let of_worm = |radii: GearRadii| [radii.dedendum.max(radii.base), radii.addendum];
        match self.worm {
            Some(worm) => of_worm(worm.radii()),
            None => self.form.flank_reach(),
        }
    }

    /// [`GearTeeth::section`]. (That of a worm turns evenly, and is as large everywhere.)
    pub fn section(&self, z: f64) -> Section {
        match self.worm {
            Some(_) => Section {
                scale: 1.0,
                turn: self.turn_per_mm() * z,
            },
            None => self.form.section(z),
        }
    }

    /// [`GearTeeth::stands_back`]. (A worm is not built of flats.)
    pub fn stands_back(&self) -> f64 {
        self.worm.map_or(self.form.stands_back(), |_| 0.0)
    }

    pub fn pitch_radius(&self) -> f64 {
        self.radii().pitch
    }

    /// The farthest point of its teeth from its frame's origin.
    pub fn reach(&self) -> f64 {
        let radii = self.radii();
        radii.addendum.max(radii.dedendum).hypot(self.width)
    }

    /// Its teeth as every pair counts them alike: those of a ring gear are negative.
    pub(crate) fn count(&self) -> f64 {
        let teeth = f64::from(self.teeth);
        if self.ring {
            -teeth
        } else {
            teeth
        }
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
    /// What the numbers of the two gears say by themselves, however they stand: why no such gears mesh.
    pub(crate) fn unlike(&self) -> Option<String> {
        let [a, b] = &self.gears;
        if a.worm.is_some() || b.worm.is_some() {
            return crossed::unlike(self);
        }
        let differ = |x: f64, y: f64| (x - y).abs() > 1e-9;
        if differ(a.module, b.module) || differ(a.pressure_angle, b.pressure_angle) {
            // (On crossed shafts these are not the numbers that have to be the same.)
            if self.may_cross() {
                return crossed::unlike(self);
            }
            let show = |g: &Gear| {
                let angle = g.pressure_angle.to_degrees();
                format!(
                    "module {}mm, {angle:.3}°",
                    crate::calibration::fmt_mm(g.module)
                )
            };
            return Some(format!(
                "the first gear has {}, the second {}: gears that mesh have the same module and pressure angle",
                show(a),
                show(b)
            ));
        }
        let (ring, inside) = match (a.ring, b.ring) {
            (false, false) => return None,
            (true, true) => {
                return Some(
                    "both gears are ring gears: a ring gear meshes with a gear inside it".into(),
                )
            }
            (true, false) => (a, b),
            (false, true) => (b, a),
        };
        (inside.teeth >= ring.teeth).then(|| {
            format!(
                "a gear with {} teeth does not go into a ring gear with {}: it has to have fewer",
                inside.teeth, ring.teeth
            )
        })
    }

    /// Where the gears touch, their own frames at `frames` in one common frame. `None`: nowhere, whichever way
    /// they turn.
    pub(crate) fn pitch(&self, frames: &[Transform; 2]) -> Option<Pitch> {
        match self.crosses(frames) {
            true => crossed::pitch(self, frames),
            false => parallel::pitch(self, frames),
        }
    }

    /// The first thing that keeps them from meshing.
    pub(crate) fn misfit(&self, frames: &[Transform; 2]) -> Option<Misfit> {
        match self.crosses(frames) {
            true => crossed::misfit(self, frames),
            false => parallel::misfit(self, &self.geometry(frames)),
        }
    }
}

#[cfg(test)]
mod tests;
