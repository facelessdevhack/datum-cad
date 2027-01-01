//! `gear_drive(a, b)`: two gears that mesh turn each other (LANGUAGE.md §9.5).
//!
//! What the two gears are ([`GearDrive`]), where and how they touch ([`Pitch`]) and what keeps them from
//! meshing ([`Misfit`]). A kind of pair is a file of its own that answers these two questions: gears on parallel axes
//! ([`parallel`]), shafts that cross ([`crossed`]) and intersecting axes ([`bevel`]). How a train of them turns: [`crate::mechanism::gears`].
//!
//! Frames: a gear's own frame is that of `spur_gear` (axis on `+Z`, face from `z = 0` to its width,
//! the middle of tooth 0 on `+X`). Lengths in mm, angles in rad.

use crate::assembly::Transform;
use crate::collide::{cross, dot, sub};
use crate::gear::bevel::BevelGear;
use crate::gear::worm::Worm;
use crate::gear::{AnyGear, GearRadii, GearTeeth, Section};
use crate::ir::ShapeId;
use crate::span::Span;

pub(crate) mod bevel;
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

/// The two shaft directions and the normal from their cross product, in the assembly frame.
pub(crate) struct ShaftAxes {
    axes: [[f64; 3]; 2],
    square: [f64; 3],
    sine2: f64,
}

impl ShaftAxes {
    pub(crate) fn of(frames: &[Transform; 2]) -> Self {
        let axes = frames.each_ref().map(Transform::z_axis);
        let square = cross(axes[0], axes[1]);
        Self {
            axes,
            square,
            sine2: dot(square, square),
        }
    }

    pub(crate) fn sine(&self) -> f64 {
        self.sine2.sqrt()
    }

    /// Relative movement of shaft two, resolved on nonparallel axes. The two axial
    /// offsets are positive away from the nearest points. The separation is signed.
    pub(crate) fn resolve(&self, by: [f64; 3]) -> ([f64; 2], f64) {
        let [u, v] = self.axes;
        let axial = [
            -dot(cross(by, v), self.square) / self.sine2,
            dot(cross(u, by), self.square) / self.sine2,
        ];
        (axial, dot(by, self.square) / self.sine())
    }
}

/// Minimum overlap in mm, allowing for placement tolerance even on very narrow gears.
fn required_width(least: f64) -> f64 {
    (least - ON_GEAR_MM).max(0.5 * least)
}

/// One gear of a `gear_drive`, with the numbers it is drawn from.
#[derive(Clone, Copy, PartialEq)]
pub struct Gear {
    /// The gear, before the moves that place it in its part.
    pub shape: ShapeId,
    /// The solid it was named by: a copy of a gear is told from the others by it.
    pub operand: ShapeId,
    /// Its teeth by the numbers in its own plane; of a worm those across its axis.
    pub form: GearTeeth,
    pub worm: Option<Worm>,
    pub bevel: Option<BevelGear>,
}

impl std::fmt::Debug for Gear {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        let mut gear = f.debug_struct("Gear");
        gear.field("shape", &self.shape)
            .field("operand", &self.operand)
            .field("form", &self.form)
            .field("worm", &self.worm);
        if let Some(bevel) = self.bevel {
            gear.field("bevel", &bevel);
        }
        gear.finish()
    }
}

impl std::ops::Deref for Gear {
    type Target = GearTeeth;
    fn deref(&self) -> &GearTeeth {
        &self.form
    }
}

impl Gear {
    pub fn new(shape: ShapeId, operand: ShapeId, gear: AnyGear) -> Gear {
        let (form, worm, bevel) = match gear {
            AnyGear::Round(gear) => (gear, None, None),
            AnyGear::Worm(worm) => (worm.across(), Some(worm), None),
            AnyGear::Bevel(b) => (
                GearTeeth {
                    module: b.module,
                    teeth: b.teeth,
                    pressure_angle: b.pressure_angle,
                    width: b.width,
                    helix_angle: 0.0,
                    backlash: b.backlash,
                    ring: false,
                },
                None,
                Some(b),
            ),
        };
        Gear {
            shape,
            operand,
            form,
            worm,
            bevel,
        }
    }

    pub fn radii(&self) -> GearRadii {
        if let Some(b) = self.bevel {
            return AnyGear::Bevel(b).radii();
        }
        self.worm.map_or(self.form.radii(), |worm| worm.radii())
    }

    /// The radii over which its flanks are involutes at every height.
    pub fn flank_reach(&self) -> [f64; 2] {
        let reach = |radii: GearRadii| [radii.dedendum.max(radii.base), radii.addendum];
        if let Some(b) = self.bevel {
            return reach(b.radii());
        }
        match self.worm {
            Some(worm) => reach(worm.radii()),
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
        if let Some(b) = self.bevel {
            return b.flats() * b.pressure_angle.cos();
        }
        self.worm.map_or(self.form.stands_back(), |_| 0.0)
    }

    pub fn pitch_radius(&self) -> f64 {
        self.radii().pitch
    }

    /// The farthest point of its teeth from its frame's origin.
    pub fn reach(&self) -> f64 {
        if let Some(b) = self.bevel {
            return b.cone_distance().hypot(2.0 * b.module);
        }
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

/// Offset and pitch in mm. The repair turns the second gear about its own +Z (rad).
fn phase_misfit(offset: f64, pitch: f64, play: f64, repair: f64, across: bool) -> Option<Misfit> {
    let play = 0.5 * play.max(0.0);
    let offset = offset.abs();
    (offset > play + ON_GEAR_MM).then(|| {
        let part = offset / pitch;
        let plane = if across { ", across the teeth" } else { "" };
        let on_tooth = if across { part > 0.35 } else { offset > 0.35 * pitch };
        let why = format!(
            "a tooth stands {offset:.4}mm ({part:.3} of a tooth pitch{plane}) off the middle of the other gear's gap, more \
             than the {play:.4}mm that the play leaves{}. Turn the second gear by {:.4}° about its own axis \
             (`rotate(gear, 0, 0, 1, …)` before it is moved)",
            if on_tooth { ": a tooth on a tooth" } else { "" },
            repair.to_degrees()
        );
        ("E0527", why)
    })
}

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
        if a.bevel.is_some() != b.bevel.is_some() {
            let other = if a.bevel.is_none() { a } else { b };
            let name = other
                .worm
                .map_or(AnyGear::Round(other.form), AnyGear::Worm)
                .word();
            return Some(format!(
                "a `bevel_gear` meshes with another `bevel_gear`, not a `{name}`"
            ));
        }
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
        if let Some(pair) = self.bevel_pair() {
            return pair.pitch(frames);
        }
        match self.crosses(frames) {
            true => crossed::pitch(self, frames),
            false => parallel::pitch(self, frames),
        }
    }

    /// The first thing that keeps them from meshing.
    pub(crate) fn misfit(&self, frames: &[Transform; 2]) -> Option<Misfit> {
        if let Some(pair) = self.bevel_pair() {
            return pair.misfit(frames);
        }
        match self.crosses(frames) {
            true => crossed::misfit(self, frames),
            false => parallel::misfit(self, &self.geometry(frames)),
        }
    }
}

#[cfg(test)]
mod tests;
