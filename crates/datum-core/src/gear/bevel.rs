//! Bevel gears with straight teeth (kernel-agnostic, pure f64): the numbers, the limits and the drawing.
//!
//! Two of them roll on each other like two cones that share their tip. Every point of a tooth stays at the same distance
//! from that tip, so the teeth roll on spheres about it, and what the involute is in a plane, the spherical involute is
//! there: a great circle that rolls off the base cone, `sin(base) = cos(pressure angle) · sin(cone angle)`. The half-angle
//! of a tooth round the axis at the angle `θ` to the axis is
//!
//! ```text
//!   ψ(θ) = π/(2z) + φ(cone angle) − φ(θ),   φ(θ) = acos(cos θ / cos b) / sin b − acos(tan b / tan θ),   b = base
//! ```
//!
//! All sizes are those of the large end. Toward the tip of the cone everything gets smaller in proportion.

use super::{smooth, GearRadii, LEAST_MM, MOST_TEETH};
use crate::geom::brep::BrepDesc;
use crate::ir::ShapeKind;
use crate::text::Area;
use std::f64::consts::PI;

/// The cone angles (rad) of a bevel gear, and the most (rad) of the cone round its tips.
const CONE_ANGLES: [f64; 2] = [1.0 * PI / 180.0, 85.0 * PI / 180.0];
const MOST_TIP_CONE: f64 = 87.0 * PI / 180.0;
/// The most of the cone distance that the teeth take up.
const MOST_WIDTH: f64 = 0.9;

/// A bevel gear as its call gives it (mm, rad). It turns about its own `+Z`, the tip of its cone is the origin and it
/// opens toward `+Z`; a tooth is centred on `+X`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct BevelGear {
    /// Of the teeth at the large end: its pitch circle there is `module · teeth` wide.
    pub module: f64,
    pub teeth: u32,
    pub pressure_angle: f64,
    /// How long the teeth are along the pitch cone, from the large end toward the tip of the cone.
    pub width: f64,
    /// Between the axis and the pitch cone.
    pub cone_angle: f64,
    /// How much thinner than half of the pitch every tooth is, along the pitch circle of the large end.
    pub backlash: f64,
}

/// How a bevel gear is drawn: `teeth` without ends (they reach past both), of which `whole` keeps what lies inside the large
/// end, less `front`, what lies before the small one. `section` is at z = 1 mm.
#[derive(Clone, Debug, PartialEq)]
pub struct Drawing {
    pub section: Area,
    pub heights: [f64; 2],
    pub whole: BrepDesc,
    pub front: BrepDesc,
}

impl BevelGear {
    /// The bevel gear that a shape is, by itself (not one that is in its history).
    pub fn of(kind: &ShapeKind) -> Option<BevelGear> {
        let ShapeKind::BevelGear {
            module,
            teeth,
            pressure_angle,
            width,
            cone_angle,
            backlash,
        } = kind
        else {
            return None;
        };
        Some(BevelGear {
            module: module.value,
            teeth: teeth.value.round() as u32,
            pressure_angle: pressure_angle.value,
            width: width.value,
            cone_angle: cone_angle.value,
            backlash: backlash.map_or(0.0, |b| b.value),
        })
    }

    pub(crate) fn pitch_radius(&self) -> f64 {
        self.module * f64::from(self.teeth.max(1)) / 2.0
    }

    /// From the tip of the cone to the pitch circle of the large end (mm). Two gears that mesh have the same.
    pub fn cone_distance(&self) -> f64 {
        self.pitch_radius() / self.cone_angle.sin()
    }

    /// The angles (rad) to the axis of its pitch cone, its base cone, the cone of its tips and the cone of its roots. At the
    /// large end the tips stand 1 module outside the pitch cone and the roots lie 1.25 modules inside it, across it.
    pub fn cones(&self) -> GearRadii {
        let across = self.module / self.cone_distance();
        GearRadii {
            pitch: self.cone_angle,
            base: (self.pressure_angle.cos() * self.cone_angle.sin()).asin(),
            addendum: self.cone_angle + across.atan(),
            dedendum: self.cone_angle - (1.25 * across).atan(),
        }
    }

    /// Radii on the sphere of the large end (mm).
    pub(crate) fn radii(&self) -> GearRadii {
        let c = self.cones();
        let r = self.cone_distance();
        GearRadii {
            pitch: self.pitch_radius(),
            base: r * c.base.sin(),
            addendum: r * c.addendum.sin(),
            dedendum: r * c.dedendum.sin(),
        }
    }

    /// The roll of a great circle from the base cone to the cone `at` (rad).
    pub(crate) fn roll(&self, at: f64) -> f64 {
        (at.cos() / self.cones().base.cos()).clamp(-1.0, 1.0).acos()
    }

    /// Arc length along the great circle at radius r on the large sphere (mm), and the reverse.
    pub(crate) fn roll_at_radius(&self, r: f64) -> f64 {
        let distance = self.cone_distance();
        distance * self.roll((r / distance).clamp(0.0, 1.0).asin())
    }

    pub(crate) fn radius_at_roll(&self, roll: f64) -> f64 {
        let distance = self.cone_distance();
        let cos = self.cones().base.cos() * (roll / distance).cos();
        distance * (1.0 - cos * cos).max(0.0).sqrt()
    }

    /// Half of the angle (rad) that a tooth takes round the axis, at the angle `at` (rad) to the axis. Inside the base cone it
    /// stays as it is there.
    pub fn half_tooth(&self, at: f64) -> f64 {
        let cones = self.cones();
        let (sin, cos) = cones.base.sin_cos();
        let rolled = |at: f64| {
            let at = at.max(cones.base);
            self.roll(at) / sin - (sin / cos / at.tan()).min(1.0).acos()
        };
        let half = PI / (2.0 * f64::from(self.teeth.max(1)));
        half - self.backlash / (2.0 * self.pitch_radius()) + rolled(cones.pitch) - rolled(at)
    }

    /// The positive flank projected onto z = 1 mm, tip to root.
    pub(crate) fn at(&self, u: f64) -> smooth::Sample {
        let c = self.cones();
        let start = self.roll(c.addendum);
        let roll = start + u * (self.roll(c.base.max(c.dedendum)) - start);
        let theta = (c.base.cos() * roll.cos()).clamp(-1.0, 1.0).acos();
        let a = self.half_tooth(theta);
        let slope = theta.cos() * roll.sin() / c.base.tan();
        smooth::Sample {
            point: super::polar(theta.tan(), a),
            tangent: super::polar(-1.0, a - slope.atan()),
        }
    }

    /// Maximum fit allowance per flank along the pitch circle, large end (mm).
    pub fn fit_error(&self) -> f64 {
        0.0005 * self.module
    }

    /// How it is drawn. Each tooth ends in two planes across the pitch cone in the middle of the tooth, `cone_distance` and
    /// `cone_distance − width` from the tip of the cone; inside the roots the gear is flat across its axis.
    pub fn drawing(&self) -> Result<Drawing, &'static str> {
        let (sin, cos) = self.cone_angle.sin_cos();
        let distance = self.cone_distance();
        // The height of the roots at the large end in the middle of a tooth, and of the tips there.
        let top = distance * cos + 1.25 * self.module * sin;
        let tips = distance * cos - self.module * sin;
        let small = 1.0 - self.width / distance;
        // The planes of all teeth together make a pyramid with its top above the gear; a side of it faces each tooth.
        let each = PI / f64::from(self.teeth);
        let end = |scale: f64, foot: f64| {
            let section = |z: f64| {
                let to_a_side = (scale * distance - z * cos) / sin;
                (0..self.teeth)
                    .map(|k| {
                        let (sin, cos) = (each * f64::from(2 * k + 1)).sin_cos();
                        (to_a_side / each.cos() * cos, to_a_side / each.cos() * sin)
                    })
                    .collect()
            };
            BrepDesc::pointed(section, [foot, scale * top])
        };
        let heights = [0.95 * small * tips, 1.02 * top];
        Ok(Drawing {
            section: smooth::bevel_section(*self, heights[1])?,
            heights,
            whole: end(1.0, 0.9 * small * tips),
            front: end(small, 0.85 * small * tips),
        })
    }

    /// Whether a bevel gear of these numbers can be. The error says what is wrong.
    pub fn check(&self) -> Result<(), String> {
        let BevelGear {
            module,
            teeth,
            backlash,
            ..
        } = *self;
        if teeth < 3 || f64::from(teeth) > MOST_TEETH {
            return Err(format!(
                "a bevel gear has 3 to {MOST_TEETH} teeth, found {teeth}"
            ));
        }
        let [least, most] = CONE_ANGLES.map(f64::to_degrees);
        if !(CONE_ANGLES[0]..=CONE_ANGLES[1]).contains(&self.cone_angle) {
            return Err(format!(
                "a bevel gear's cone angle (from its axis to its pitch cone) must be {least}° to {most}°, found {:.4}°",
                self.cone_angle.to_degrees()
            ));
        }
        let cones = self.cones();
        let distance = self.cone_distance();
        if cones.addendum > MOST_TIP_CONE {
            return Err(format!(
                "the teeth of this bevel gear reach {:.2}° from its axis, more than {:.0}° are not drawn: make its cone \
                 angle smaller or give it more teeth",
                cones.addendum.to_degrees(),
                MOST_TIP_CONE.to_degrees()
            ));
        }
        if self.width > MOST_WIDTH * distance {
            return Err(format!(
                "a bevel gear's teeth get smaller toward the tip of its cone, {distance:.3}mm away: its width can be at \
                 most {:.3}mm, found {}mm",
                (MOST_WIDTH * distance * 1e3).floor() / 1e3,
                self.width
            ));
        }
        let whole = BevelGear {
            backlash: 0.0,
            ..*self
        };
        // Half of what is left between two teeth at their roots, and of a tooth at its tip (mm, at the large end).
        let gap =
            (PI / f64::from(teeth.max(1)) - whole.half_tooth(cones.dedendum)) * self.pitch_radius();
        if 2.0 * gap < LEAST_MM {
            return Err(format!(
                "the spaces of a bevel gear with {teeth} teeth at a pressure angle of {:.4}° close before they reach \
                 its roots: make the pressure angle smaller",
                self.pressure_angle.to_degrees()
            ));
        }
        let to_a_point = 2.0 * whole.half_tooth(cones.addendum) * self.pitch_radius() - LEAST_MM;
        let most = to_a_point.min(PI * module / 4.0);
        if to_a_point <= 0.0 {
            return Err(format!(
                "the teeth of a bevel gear with {teeth} teeth at a pressure angle of {:.4}° end in a point before they \
                 reach their tips: make the pressure angle smaller or give it more teeth",
                self.pressure_angle.to_degrees()
            ));
        }
        if backlash < 0.0 || backlash > most {
            return Err(format!(
                "a bevel gear's backlash (how much thinner each tooth is, along the pitch circle of its large end) must be \
                 0 to {:.4}mm for {teeth} teeth of module {module}mm, found {backlash}mm",
                (most * 1e4).floor() / 1e4
            ));
        }
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn gear(teeth: u32, [pressure, cone]: [f64; 2], width: f64, backlash: f64) -> BevelGear {
        BevelGear {
            module: 1.0,
            teeth,
            pressure_angle: pressure.to_radians(),
            width,
            cone_angle: cone.to_radians(),
            backlash,
        }
    }

    #[test]
    fn the_twelve_fourteen_pair_has_two_fitted_flanks() {
        // The pitch cone angles add up to 90° and their sines are 12:14.
        for (z, mate) in [(12, 14), (14, 12)] {
            let cone = f64::from(z).atan2(f64::from(mate)).to_degrees();
            let g = gear(z, [20.0, cone], 3.0, 0.05);
            g.check().expect("valid right-angle pair");
            g.drawing().unwrap_or_else(|e| panic!("{g:?}: {e}"));
        }
    }

    #[test]
    fn steep_cones_can_need_an_off_centre_split() {
        let shaft = 134_f64.to_radians();
        let angle = shaft.sin().atan2(8.0 / 9.0 + shaft.cos());
        let g = gear(9, [20.0, angle.to_degrees()], 3.0, 0.05);
        g.check().expect("valid gear");
        g.drawing().expect("fitted flank");
    }

    type V = [f64; 3];
    fn cross(a: V, b: V) -> V {
        [
            a[1] * b[2] - a[2] * b[1],
            a[2] * b[0] - a[0] * b[2],
            a[0] * b[1] - a[1] * b[0],
        ]
    }
    fn unit(a: V) -> V {
        let length = a[0].hypot(a[1]).hypot(a[2]);
        a.map(|x| x / length)
    }

    // Value: protects=the flank is the curve that a point of a great circle draws which rolls off the base cone: the great circle
    // across the flank at any place touches the base cone, whose sine is that of the cone angle times the cosine of the
    // pressure angle; fails_when=the involute of a plane is drawn on the sphere, or the pressure angle is taken
    // elsewhere; why_new=`bevel_gear` is new; seam=none
    #[test]
    fn the_flank_is_a_spherical_involute() {
        for (teeth, angles) in [
            (18, [20.0, 45.0]),
            (14, [20.0, 26.5]),
            (28, [25.0, 63.5]),
            (60, [14.5, 80.0]),
        ] {
            let gear = gear(teeth, angles, 2.0, 0.0);
            let base = angles[0].to_radians().cos() * angles[1].to_radians().sin();
            let on_sphere = |at: f64| {
                let round = gear.half_tooth(at);
                [at.sin() * round.cos(), at.sin() * round.sin(), at.cos()]
            };
            let cones = gear.cones();
            let from = cones.base.max(cones.dedendum) + 1e-3;
            for k in 0..=20 {
                let at = from + (cones.addendum - from) * f64::from(k) / 20.0;
                let [p, before, after] = [at, at - 1e-6, at + 1e-6].map(on_sphere);
                let along = unit([0, 1, 2].map(|i| after[i] - before[i]));
                let normal = unit(cross(p, cross(p, along)));
                let touched = normal[2].abs();
                assert!(
                    (touched - base).abs() < 1e-5,
                    "{gear:?} at {at}: {touched}, base {base}"
                );
            }
            // On the pitch circle a tooth is as wide as a space.
            assert!((gear.half_tooth(cones.pitch) - PI / (2.0 * f64::from(teeth))).abs() < 1e-12);
        }
    }

    #[test]
    fn projected_beziers_follow_the_spherical_involute() {
        for (teeth, angles) in [(18, [20.0, 45.0]), (28, [20.0, 63.4]), (12, [25.0, 20.0])] {
            let g = gear(teeth, angles, 2.0, 0.0);
            let d = g.drawing().expect("smooth bevel");
            let mut sides = 0;
            for (p, e, q) in d.section.outer.edges() {
                if !matches!(e, crate::text::Edge::Cubic { .. }) {
                    continue;
                }
                let curve = crate::text::Curve::new(p, e, q);
                sides += 1;
                for k in 0..=200 {
                    let (x, y) = curve.at(f64::from(k) / 200.0);
                    let angle = x.hypot(y).atan();
                    let pitch = 2.0 * PI / f64::from(teeth);
                    let round = y.atan2(x);
                    let half = (round - (round / pitch).round() * pitch).abs();
                    let off = (g.half_tooth(angle) - half).abs() * g.pitch_radius();
                    assert!(off < 0.0005 * g.module, "{g:?}: {off}");
                }
            }
            assert!(sides >= 2 * teeth);
        }
    }
}
