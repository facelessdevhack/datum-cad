//! Involute gear tooth-profile generation (kernel-agnostic, pure f64).
//!
//! The closed XY section is made of circular lands and tangent cubic
//! curves. The flank and its rolling rack are in [`smooth`]. A helical
//! gear turns that same section uniformly about +Z over its width.
//!
//! ## The involute flank
//!
//! A tooth flank is the involute of the base circle (radius `r_b = r_p·cos α`). The
//! half-angle from a tooth's centreline to its flank at radius `r ≥ r_b` is the
//! standard
//!
//! ```text
//!   ψ(r) = π/(2z) + inv(α) − inv(α_r),   inv(x) = tan x − x,   α_r = acos(r_b/r)
//! ```
//!
//! At the pitch circle (`r = r_p`, `α_r = α`) this is `π/(2z)` — half the angular
//! tooth thickness. It DECREASES with radius, so the tooth narrows toward the tip
//! (a real involute tooth). The root meets the surviving involute at
//! the trace of the rounded cutting corner.
//!
//! Proportions are ISO 53 full-depth: addendum = `module`, dedendum = `1.25·module`.
//!
//! `backlash` (mm, along the pitch circle) makes every tooth that much thinner, half of it on each flank:
//! `ψ(r)` is smaller by `backlash / (2·r_p)`. Two gears at the sum of their pitch radii then have the
//! backlash of both as play. (A ring: its spaces are that much wider, `ψ(r)` of a space is larger by as much.)
//!
//! Whether two gears roll on each other without digging in: [`roll`]. The screw that turns a helical gear: [`worm`].
//! Gears that roll on each other like cones: [`bevel`].

pub mod bevel;
pub mod roll;
pub mod smooth;
pub mod worm;

use crate::ir::ShapeKind;
use crate::text::{Area, Edge, Loop, LoopVertex};
use std::f64::consts::PI;

/// The involute function `inv(a) = tan(a) − a`.
fn inv(a: f64) -> f64 {
    a.tan() - a
}

/// Key radii of a gear (millimetres): pitch, base, addendum (tip), dedendum (root).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct GearRadii {
    pub pitch: f64,
    pub base: f64,
    pub addendum: f64,
    pub dedendum: f64,
}

/// The standard full-depth radii for `teeth` teeth of the given `module` (mm) and
/// `pressure_angle` (radians).
pub fn gear_radii(module: f64, teeth: u32, pressure_angle: f64) -> GearRadii {
    standard_radii(module, f64::from(teeth.max(1)), pressure_angle)
}

/// Also for the (fractional) tooth count of a bevel gear's virtual spur gear.
pub(crate) fn standard_radii(module: f64, teeth: f64, pressure_angle: f64) -> GearRadii {
    let pitch = module * teeth / 2.0;
    GearRadii {
        pitch,
        base: pitch * pressure_angle.cos(),
        addendum: pitch + module,
        dedendum: (pitch - 1.25 * module).max(0.05 * module),
    }
}

/// The least width (mm) of a tooth's tip, of the space between two roots, and of the wall round a ring's roots.
const LEAST_MM: f64 = 1e-3;
/// More teeth than this are not drawn: the work and the memory for a gear go with them.
pub const MOST_TEETH: f64 = 10_000.0;
/// A gear as its call gives it (mm, rad): what `spur_gear`, `helical_gear` and `ring_gear` have in common. It
/// turns about its own `+Z` and stands on `z = 0`; a tooth, in a ring a space between two teeth, is centred on `+X`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct GearTeeth {
    pub module: f64,
    pub teeth: u32,
    pub pressure_angle: f64,
    pub width: f64,
    /// The angle of the teeth to the axis at the pitch circle, positive for teeth that turn by the right hand about
    /// `+Z` going up; 0: straight.
    pub helix_angle: f64,
    /// How much thinner than half of the pitch every tooth is, along the pitch circle.
    pub backlash: f64,
    /// Whether its teeth point inward (`ring_gear`).
    pub ring: bool,
}

impl GearTeeth {
    /// The gear that a shape is, by itself (not one that is in its history).
    pub fn of(kind: &ShapeKind) -> Option<GearTeeth> {
        let (ShapeKind::Gear {
            module,
            teeth,
            pressure_angle,
            width,
            helix_angle,
            backlash,
        }
        | ShapeKind::RingGear {
            module,
            teeth,
            pressure_angle,
            width,
            helix_angle,
            backlash,
            ..
        }) = kind
        else {
            return None;
        };
        Some(GearTeeth {
            module: module.value,
            teeth: teeth.value.round() as u32,
            pressure_angle: pressure_angle.value,
            width: width.value,
            helix_angle: helix_angle.value,
            backlash: backlash.map_or(0.0, |b| b.value),
            ring: matches!(kind, ShapeKind::RingGear { .. }),
        })
    }

    /// Its mirror image: the teeth turn the other way over the width.
    pub fn mirrored(self) -> GearTeeth {
        GearTeeth {
            helix_angle: 0.0 - self.helix_angle,
            ..self
        }
    }

    /// Ring tips end where the straight part of the generating rack
    /// ends on the line of action, or at the base circle if nearer.
    pub fn radii(&self) -> GearRadii {
        let r = gear_radii(self.module, self.teeth, self.pressure_angle);
        if !self.ring {
            return r;
        }
        let sine = self.pressure_angle.sin();
        let depth = smooth::rack_depth(self.module, self.pressure_angle);
        let along = (r.pitch * sine - depth / sine).max(0.0);
        GearRadii {
            addendum: r.base.hypot(along).max(r.pitch - self.module),
            dedendum: r.pitch + 1.25 * self.module,
            ..r
        }
    }

    /// Half the angle of a tooth (in a ring a space) at a radius on its involute.
    pub(crate) fn half_at(&self, radius: f64) -> f64 {
        self.half_on_pitch() - self.narrower_at(radius)
    }

    #[cfg(test)]
    pub(crate) fn outline(&self) -> Vec<(f64, f64)> {
        smooth::samples(*self).expect("a gear section")
    }

    /// The angle (rad) from the middle of a tooth (in a ring: of a space) to where its exact flank leaves the base circle.
    pub fn half_at_base(&self) -> f64 {
        self.half_on_pitch() + inv(self.pressure_angle)
    }

    /// The angle (rad) by which its teeth turn on each mm going up.
    pub fn turn_per_mm(&self) -> f64 {
        self.helix_angle.tan() / self.radii().pitch
    }

    /// How far (rad) it turns over its width: [`helix_twist`].
    pub fn twist(&self) -> f64 {
        helix_twist(self.width, self.helix_angle, self.radii().pitch)
    }

    /// Half of the angle (rad) of a tooth, in a ring of a space, on the pitch circle.
    pub(crate) fn half_on_pitch(&self) -> f64 {
        let thinner = self.backlash / (2.0 * self.radii().pitch);
        self.quarter_pitch() + if self.ring { thinner } else { -thinner }
    }

    /// Half of the angle (rad) of a tooth, and of a space, on the pitch circle without backlash.
    fn quarter_pitch(&self) -> f64 {
        PI / (2.0 * f64::from(self.teeth.max(1)))
    }

    /// How much more (rad) half of a tooth of an outer gear, or half of a space of a ring, has on the pitch circle than at
    /// `radius`.
    fn narrower_at(&self, radius: f64) -> f64 {
        inv((self.radii().base / radius).min(1.0).acos()) - inv(self.pressure_angle)
    }

    /// The most `backlash` (mm) that leaves its teeth a tip, whatever it has.
    fn backlash_to_a_point(&self) -> f64 {
        let r = self.radii();
        let narrower = self.narrower_at(r.addendum);
        let narrower = if self.ring { -narrower } else { narrower };
        // Both flanks can use their fit allowance at the narrow end.
        let tip = LEAST_MM + 0.001 * self.module;
        2.0 * r.pitch * (self.quarter_pitch() - narrower) - tip * r.pitch / r.addendum
    }

    /// Whether every tooth can be `backlash` thinner: by half of it at most, as in a rack, and only as far as it keeps
    /// a tip. The error says what is wrong with it.
    pub fn check_backlash(&self) -> Result<(), String> {
        let GearTeeth {
            module,
            teeth,
            backlash,
            ..
        } = *self;
        let half = PI * module / 4.0;
        let to_a_point = self.backlash_to_a_point();
        let most = half.min(to_a_point);
        if backlash == 0.0 || (backlash > 0.0 && backlash <= most) {
            return Ok(());
        }
        let why = if to_a_point < half {
            "past that they end in a point"
        } else {
            "half of the tooth"
        };
        Err(format!(
            "a gear's backlash (how much thinner each tooth is, along the pitch circle) must be 0 to \
             {:.4}mm for {teeth} teeth of module {module}mm ({why}), found {backlash}mm",
            (most.max(0.0) * 1e4).floor() / 1e4
        ))
    }

    /// Whether the generating rack leaves a usable involute.
    pub fn check_roots(&self) -> Result<(), String> {
        smooth::Flank::new(*self).map(|_| ()).map_err(str::to_owned)
    }

    /// Whether a ring with these teeth and the outer diameter `outer_d` (mm) can be: spaces that are open down to the
    /// roots and a wall round them. The error says what is wrong. (Its teeth keep a tip where its spaces are open, but
    /// for the `backlash`: [`Self::check_backlash`].)
    pub fn check_ring(&self, outer_d: f64) -> Result<(), String> {
        let teeth = self.teeth;
        let angle = self.pressure_angle.to_degrees();
        let r = self.radii();
        let half_at_root = self.half_on_pitch() - self.narrower_at(r.dedendum);
        if 2.0 * r.dedendum * half_at_root < LEAST_MM {
            return Err(format!(
                "the spaces of a ring gear with {teeth} teeth at a pressure angle of {angle:.4}° close before \
                 they reach its roots: give it more teeth or a smaller pressure angle"
            ));
        }
        let least = 2.0 * (r.dedendum + LEAST_MM);
        if outer_d < least {
            return Err(format!(
                "a ring gear with {teeth} teeth of module {}mm needs an outer diameter of more than {:.3}mm, where its \
                 roots are (and a wall beside them), found {outer_d}mm",
                self.module,
                (least * 1e3).ceil() / 1e3
            ));
        }
        Ok(())
    }

    pub(crate) fn opening_with(&self, outline: Area) -> Opening {
        let past = self.past();
        let height = self.width + 2.0 * past;
        let per_mm = self.twist() / self.width;
        Opening {
            outline,
            height,
            twist: per_mm * height,
            foot: -past,
            turn: -per_mm * past,
        }
    }

    /// How far (mm) the cutter of a ring reaches past each of its faces.
    fn past(&self) -> f64 {
        (0.1 * self.width).max(1.0)
    }

    /// A section at height `z` (mm), relative to the lower face.
    pub fn section(&self, z: f64) -> Section {
        Section {
            scale: 1.0,
            turn: self.turn_per_mm() * z,
        }
    }

    /// The interval of radii on which involute remains after generating the roots.
    pub fn flank_reach(&self) -> [f64; 2] {
        smooth::involute_reach(*self).unwrap_or([0.0; 2])
    }
}

/// Whether a gear can have `teeth` teeth, but for the greatest and the least number.
pub fn check_teeth(teeth: f64) -> Result<(), String> {
    // (A number that was worked out is off by its last digits.)
    match (teeth - teeth.round()).abs() <= 1e-6 {
        true => Ok(()),
        false => Err(format!(
            "a gear has a whole number of teeth, not {teeth}: take {} or {}",
            teeth.floor(),
            teeth.ceil()
        )),
    }
}

/// Why two gears on parallel axes do not go with each other by their helix angles (rad), one in the ring gear of the other
/// (`in_a_ring`) or both beside each other. `None`: they do.
pub fn helix_misfit(first: f64, second: f64, in_a_ring: bool) -> Option<String> {
    let (wanted, rule) = match in_a_ring {
        true => (
            first,
            "a gear has the same helix angle as the ring gear it runs in, by the same hand",
        ),
        false => (
            -first + 0.0,
            "gears beside each other have the same helix angle by opposite hands, one of them negative",
        ),
    };
    ((second - wanted).abs() > 1e-9).then(|| {
        format!(
            "the teeth of the first gear stand at {:.4}° to its axis, those of the second one at {:.4}°: on parallel \
             axes {rule}. Give the second one {:.4}°",
            first.to_degrees(),
            second.to_degrees(),
            wanted.to_degrees()
        )
    })
}

/// Rigid section placement about the gear axis.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Section {
    pub scale: f64,
    pub turn: f64,
}

/// A gear of any kind.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum AnyGear {
    /// `spur_gear`, `helical_gear` or `ring_gear`.
    Round(GearTeeth),
    Worm(worm::Worm),
    Bevel(bevel::BevelGear),
}

impl AnyGear {
    /// The gear that a shape is, by itself (not one that is in its history).
    pub fn of(kind: &ShapeKind) -> Option<AnyGear> {
        GearTeeth::of(kind)
            .map(AnyGear::Round)
            .or_else(|| worm::Worm::of(kind).map(AnyGear::Worm))
            .or_else(|| bevel::BevelGear::of(kind).map(AnyGear::Bevel))
    }

    /// The gear, if it is none of the kinds that go by other numbers.
    pub fn round(&self) -> Option<GearTeeth> {
        match self {
            AnyGear::Round(gear) => Some(*gear),
            AnyGear::Worm(_) | AnyGear::Bevel(_) => None,
        }
    }

    pub fn radii(&self) -> GearRadii {
        match self {
            AnyGear::Round(gear) => gear.radii(),
            AnyGear::Worm(worm) => worm.radii(),
            AnyGear::Bevel(gear) => gear.radii(),
        }
    }

    /// Its mirror image: of the other hand.
    pub fn mirrored(self) -> AnyGear {
        match self {
            AnyGear::Round(gear) => AnyGear::Round(gear.mirrored()),
            AnyGear::Worm(worm) => AnyGear::Worm(worm.mirrored()),
            AnyGear::Bevel(_) => self,
        }
    }

    /// Its module, pressure angle (rad) and teeth, those of a worm being its starts, as its call has them.
    pub fn numbers(&self) -> (f64, f64, u32) {
        match self {
            AnyGear::Round(gear) => (gear.module, gear.pressure_angle, gear.teeth),
            AnyGear::Worm(worm) => (worm.module, worm.pressure_angle, worm.starts),
            AnyGear::Bevel(gear) => (gear.module, gear.pressure_angle, gear.teeth),
        }
    }

    /// The word that builds it.
    pub fn word(&self) -> &'static str {
        match self {
            AnyGear::Round(gear) if gear.ring => "ring_gear",
            AnyGear::Round(gear) if gear.helix_angle != 0.0 => "helical_gear",
            AnyGear::Round(_) => "spur_gear",
            AnyGear::Worm(_) => "worm",
            AnyGear::Bevel(_) => "bevel_gear",
        }
    }
}

/// The teeth and the hole of a ring gear as one body: `outline` drawn up by `height` and turned by `twist` on the way,
/// its lower end at `z = foot` turned by `turn` (mm, rad).
#[derive(Clone, Debug, PartialEq)]
pub(crate) struct Opening {
    pub outline: Area,
    pub height: f64,
    pub twist: f64,
    pub foot: f64,
    pub turn: f64,
}

fn polar(rad: f64, a: f64) -> (f64, f64) {
    (rad * a.cos(), rad * a.sin())
}

/// The angle unwound from the base circle at this radius (rad).
fn roll_angle(base: f64, radius: f64) -> f64 {
    ((radius / base).powi(2) - 1.0).max(0.0).sqrt()
}

/// Point on a flank from its signed unwinding angle. Positive below +X.
fn involute_point(base: f64, at_base: f64, t: f64) -> (f64, f64) {
    let (sin, cos) = (at_base + t).sin_cos();
    (base * (cos + t * sin), base * (sin - t * cos))
}

/// The flank below +X, going outwards, mirrored across the tooth centre
/// and repeated around the wheel. A zero-width root land has no arc.
fn tooth_section(
    teeth: u32,
    flank: &[LoopVertex],
    tip: (f64, f64),
    outer: f64,
    inner: Option<f64>,
) -> Area {
    let mirror = |(x, y): (f64, f64)| (x, -y);
    let mut tooth = flank.to_vec();
    tooth.push(LoopVertex {
        at: tip,
        edge: Edge::Arc {
            through: (outer, 0.0),
        },
    });
    let mut before = tip;
    for corner in flank.iter().rev() {
        tooth.push(LoopVertex {
            at: mirror(before),
            edge: corner.edge.reversed().map(mirror),
        });
        before = corner.at;
    }
    let half = PI / f64::from(teeth);
    if let Some(inner) = inner {
        tooth.push(LoopVertex {
            at: mirror(before),
            edge: Edge::Arc {
                through: polar(inner, half),
            },
        });
    }
    let tooth = Loop { vertices: tooth };
    let vertices = (0..teeth).flat_map(|k| {
        let (sin, cos) = (std::f64::consts::TAU * f64::from(k) / f64::from(teeth)).sin_cos();
        tooth
            .mapped(|(x, y)| (cos * x - sin * y, sin * x + cos * y))
            .vertices
    });
    Area {
        outer: Loop {
            vertices: vertices.collect(),
        },
        holes: Vec::new(),
    }
}

/// The total twist (radians) a helical gear's profile rotates over its face
/// `width` (mm) for a `helix_angle` (rad, measured from the axis) at the pitch
/// radius: `width · tan(β) / r_pitch`. Zero helix → zero twist (a spur gear).
pub fn helix_twist(width: f64, helix_angle: f64, pitch_radius: f64) -> f64 {
    if pitch_radius <= 0.0 {
        return 0.0;
    }
    width * helix_angle.tan() / pitch_radius
}

#[cfg(test)]
mod tests {
    use super::*;

    fn gear(module: f64, teeth: u32) -> GearTeeth {
        GearTeeth {
            module,
            teeth,
            pressure_angle: PA,
            width: 4.0,
            helix_angle: 0.0,
            backlash: 0.0,
            ring: false,
        }
    }

    const PA: f64 = 20.0 * PI / 180.0;

    #[test]
    fn radii_follow_the_iso_full_depth_proportions() {
        // module 2mm, 17 teeth, 20°: r_p = 17, r_a = 19, r_f = 17 - 2.5 = 14.5,
        // r_b = 17·cos20° ≈ 15.97.
        let r = gear_radii(2.0, 17, PA);
        assert!((r.pitch - 17.0).abs() < 1e-9);
        assert!((r.addendum - 19.0).abs() < 1e-9);
        assert!((r.dedendum - 14.5).abs() < 1e-9);
        assert!((r.base - 17.0 * PA.cos()).abs() < 1e-9);
    }

    #[test]
    fn profile_is_finite_and_bounded_by_the_root_and_tip_radii() {
        let pts = gear(2.0, 17).outline();
        assert!(pts.len() > 17 * 4, "a toothed profile has many points");
        let r = gear_radii(2.0, 17, PA);
        for (x, y) in &pts {
            assert!(x.is_finite() && y.is_finite(), "no NaN/Inf in the profile");
            let rad = (x * x + y * y).sqrt();
            assert!(
                rad >= r.dedendum - 1e-6 && rad <= r.addendum + 1e-6,
                "every point lies between the root ({}) and tip ({}) radii, got {rad}",
                r.dedendum,
                r.addendum
            );
        }
    }

    #[test]
    fn one_circular_land_per_tip() {
        let g = gear(2.0, 17);
        let section = smooth::section(g).expect("gear");
        let tips = section.outer.edges().filter(
            |(_, e, _)| matches!(e, Edge::Arc{through:(x,y)} if (x.hypot(*y)-19.0).abs()<1e-10),
        );
        assert_eq!(tips.count(), 17);
    }

    // Value: protects=the opening of every ring that is accepted, with the most backlash too, goes once round the axis
    // and never back: its teeth keep a tip as they are drawn; fails_when=the flats of two flanks meet before the tip and
    // the outline crosses itself; why_new=`ring_gear` is new; seam=none
    #[test]
    fn the_opening_of_a_ring_goes_round_once() {
        let mut thinnest = f64::INFINITY;
        let mut rings = 0;
        for (module, teeth) in [0.3, 1.0, 5.0, 20.0]
            .into_iter()
            .flat_map(|m| [7, 9, 12, 20, 33, 34, 60, 200, 900].map(|teeth| (m, teeth)))
        {
            for angle in [8.0_f64, 14.5, 20.0, 25.0, 30.0, 35.0, 45.0] {
                let mut ring = GearTeeth {
                    module,
                    teeth,
                    pressure_angle: angle.to_radians(),
                    width: 5.0,
                    helix_angle: 0.0,
                    backlash: 0.0,
                    ring: true,
                };
                ring.backlash = ring.backlash_to_a_point().min(PI * module / 4.0);
                if ring.check_backlash().and(ring.check_ring(1e9)).is_err() {
                    continue;
                }
                rings += 1;
                let outline = ring.outline();
                let next = outline.iter().cycle().skip(1);
                for (a, b) in outline.iter().zip(next) {
                    let forward = (a.0 * b.1 - a.1 * b.0) / a.0.hypot(a.1);
                    thinnest = thinnest.min(forward / module);
                }
            }
        }
        assert!(rings > 100, "{rings}");
        assert!(thinnest > 0.0, "{thinnest}");
    }

    #[test]
    fn helix_twist_is_zero_for_a_spur_gear_and_grows_with_width() {
        assert_eq!(helix_twist(6.0, 0.0, 17.0), 0.0);
        let t = helix_twist(6.0, 15.0 * PI / 180.0, 17.0);
        // 6 · tan(15°) / 17 ≈ 6 · 0.2679 / 17 ≈ 0.0946 rad.
        assert!((t - 6.0 * (15.0_f64 * PI / 180.0).tan() / 17.0).abs() < 1e-12);
        assert!(t > 0.0);
        // A wider face twists more.
        assert!(helix_twist(12.0, 15.0 * PI / 180.0, 17.0) > t);
    }

    #[test]
    fn a_finer_module_still_produces_a_valid_bounded_profile() {
        // Guard against blow-ups at small/large parameters.
        for (m, z) in [(1.0, 12u32), (3.0, 40), (0.5, 8), (5.0, 100)] {
            let pts = gear(m, z).outline();
            let r = gear_radii(m, z, PA);
            assert!(!pts.is_empty());
            for (x, y) in &pts {
                let rad = (x * x + y * y).sqrt();
                assert!(rad.is_finite() && rad <= r.addendum + 1e-6 && rad >= r.dedendum - 1e-6);
            }
        }
    }

    #[test]
    fn no_teeth_have_no_section() {
        assert!(smooth::section(gear(2.0, 0)).is_err());
    }
}
