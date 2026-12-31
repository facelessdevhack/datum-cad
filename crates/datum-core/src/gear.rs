//! Involute gear tooth-profile generation (kernel-agnostic, pure f64).
//!
//! Produces the 2D cross-section polygon of a standard full-depth involute gear in
//! the XY plane, centred on the origin, as a closed CCW point loop. The geometry
//! backend extrudes it — straight for a spur gear, with a progressive twist for a
//! helical gear (see [`helix_twist`]). A ring gear is a disc less the outline of its
//! opening ([`GearTeeth::opening`]). There is NO geometry-kernel dependency here,
//! so the involute math is unit-tested on its own.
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
//! (a real involute tooth), and the flanks of one tooth are `±ψ(r)`. Below the base
//! circle the flank is approximated by a radial line down to the root (dedendum)
//! circle — a true trochoidal root fillet is deferred.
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
pub mod worm;

use crate::ir::ShapeKind;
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
    let z = teeth.max(1) as f64;
    let pitch = module * z / 2.0;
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
/// How far (rad) a twisted prism turns from one drawn copy of its outline to the next at most: what
/// [`crate::geom::GeometryBackend::gear_prism`] does.
const LAYER_RAD: f64 = 0.12;
/// How many of these layers a gear may have, whatever its teeth, and how many teeth all layers together. (They cost
/// 25 s and 2 GB. A ring is cut as well, which takes twice that for each tooth.)
const ANY_LAYERS: f64 = 64.0;
const MOST_LAYER_TEETH: f64 = 5120.0;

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

    /// Its radii: `addendum` that of the tips, `dedendum` that of the roots. In a ring the tips are the inner ones, 1
    /// module inside the pitch circle, but not inside the base circle, where no involute is; the roots lie 1.25
    /// modules outside.
    pub fn radii(&self) -> GearRadii {
        let r = gear_radii(self.module, self.teeth, self.pressure_angle);
        if !self.ring {
            return r;
        }
        GearRadii {
            addendum: (r.pitch - self.module).max(r.base),
            dedendum: r.pitch + 1.25 * self.module,
            ..r
        }
    }

    /// Its section as a closed CCW outline (XY, mm): of a ring the opening, whose flats touch the exact curve from
    /// outside. So flats take from the teeth and never add to them, as those of an outer gear, whose corners lie on it.
    pub fn outline(&self) -> Vec<(f64, f64)> {
        if self.ring {
            self.ring_outline(self.teeth)
        } else {
            involute_profile(self.module, self.teeth, self.pressure_angle, self.backlash)
        }
    }

    /// The outline of a ring's opening round the first `drawn` of its teeth.
    fn ring_outline(&self, drawn: u32) -> Vec<(f64, f64)> {
        let r = self.radii();
        let spaces = GearRadii {
            addendum: r.dedendum,
            dedendum: r.addendum,
            ..r
        };
        let half_space = self.quarter_pitch() + self.backlash / (2.0 * r.pitch);
        let teeth = [self.teeth, drawn];
        outline(&spaces, teeth, self.pressure_angle, half_space, true)
    }

    /// How far (rad) it turns over its width: [`helix_twist`].
    pub fn twist(&self) -> f64 {
        helix_twist(self.width, self.helix_angle, self.radii().pitch)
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
        // (A tooth of a ring is what its spaces leave: narrower at its tip where they are wider. The flats of both its
        // flanks take up to a hundredth of the module there.)
        let (narrower, tip) = match self.ring {
            true => (-narrower, LEAST_MM + 0.02 * self.module),
            false => (narrower, LEAST_MM),
        };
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

    /// Whether its teeth can be drawn as far as they turn over its width. The error names the most.
    pub fn check_twist(&self) -> Result<(), String> {
        // (What cuts a ring's teeth reaches past both its faces.)
        let (drawn, in_all) = match self.ring {
            true => (self.width + 2.0 * self.past(), MOST_LAYER_TEETH / 2.0),
            false => (self.width, MOST_LAYER_TEETH),
        };
        let layers = (in_all / f64::from(self.teeth.max(1)))
            .floor()
            .max(ANY_LAYERS);
        let most = LAYER_RAD * layers * self.width / drawn;
        if self.twist().abs() <= most {
            return Ok(());
        }
        Err(format!(
            "the teeth of a gear with {} teeth and this width turn by at most {:.1}° from one face to the other, \
             these turn by {:.1}°: make it narrower, or its helix angle smaller",
            self.teeth,
            (most.to_degrees() * 10.0).floor() / 10.0,
            self.twist().abs().to_degrees()
        ))
    }

    /// Whether a ring with these teeth and the outer diameter `outer_d` (mm) can be: spaces that are open down to the
    /// roots and a wall round them. The error says what is wrong. (Its teeth keep a tip where its spaces are open, but
    /// for the `backlash`: [`Self::check_backlash`].)
    pub fn check_ring(&self, outer_d: f64) -> Result<(), String> {
        let teeth = self.teeth;
        let angle = self.pressure_angle.to_degrees();
        let r = self.radii();
        let half_space = self.quarter_pitch() + self.backlash / (2.0 * r.pitch);
        let half_at_root = half_space - self.narrower_at(r.dedendum);
        if 2.0 * r.dedendum * half_at_root < LEAST_MM {
            return Err(format!(
                "the spaces of a ring gear with {teeth} teeth at a pressure angle of {angle:.4}° close before \
                 they reach its roots: give it more teeth or a smaller pressure angle"
            ));
        }
        // (All its teeth are the same.)
        let opening = self.opening_round(1);
        let widest = opening.outline.iter().map(|p| p.0.hypot(p.1));
        let least = 2.0 * (widest.fold(0.0, f64::max) + LEAST_MM);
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

    /// What a disc of its width loses to be this ring. It reaches past both faces.
    pub fn opening(&self) -> Opening {
        self.opening_round(self.teeth)
    }

    /// How far (mm) the cutter of a ring reaches past each of its faces.
    fn past(&self) -> f64 {
        (0.1 * self.width).max(1.0)
    }

    fn opening_round(&self, drawn: u32) -> Opening {
        let past = self.past();
        let height = self.width + 2.0 * past;
        let per_mm = self.twist() / self.width;
        let twist = per_mm * height;
        let layers = (twist.abs() / LAYER_RAD).ceil().max(2.0);
        // Half way between two copies of the outline the walls stand this much nearer to the axis.
        let nearer = (twist / layers / 2.0).cos();
        Opening {
            outline: self
                .ring_outline(drawn)
                .into_iter()
                .map(|(x, y)| (x / nearer, y / nearer))
                .collect(),
            height,
            twist,
            foot: -past,
            turn: -per_mm * past,
        }
    }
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
pub struct Opening {
    pub outline: Vec<(f64, f64)>,
    pub height: f64,
    pub twist: f64,
    pub foot: f64,
    pub turn: f64,
}

/// Generate the closed CCW cross-section polygon (XY, millimetres) of a standard
/// involute gear: `teeth` teeth, `module` mm, `pressure_angle` rad, each tooth
/// `backlash` mm thinner along the pitch circle. Returns the
/// `(x, y)` vertices in counter-clockwise order; the caller closes the loop. The
/// loop is a simple (non-self-intersecting) polygon for standard proportions.
pub fn involute_profile(
    module: f64,
    teeth: u32,
    pressure_angle: f64,
    backlash: f64,
) -> Vec<(f64, f64)> {
    let teeth = teeth.max(1);
    let r = gear_radii(module, teeth, pressure_angle);
    let half_tooth = PI / (2.0 * teeth as f64) - backlash / (2.0 * r.pitch);
    outline(&r, [teeth; 2], pressure_angle, half_tooth, false)
}

/// The first `drawn` of `teeth` teeth that point outward from `r.dedendum` to `r.addendum` as a CCW outline, closed where
/// all are drawn; `half_pitch` (rad): half of one on the pitch circle. Its corners lie on the exact curves; `outside`: its flats touch them from outside.
fn outline(
    r: &GearRadii,
    teeth: [u32; 2],
    pressure_angle: f64,
    half_pitch: f64,
    outside: bool,
) -> Vec<(f64, f64)> {
    let inv_a = inv(pressure_angle);

    // Half-angle from a tooth centreline to its flank at radius `rad` (>= base).
    let psi = |rad: f64| -> f64 {
        let c = (r.base / rad).clamp(-1.0, 1.0);
        let a_r = c.acos(); // pressure angle at this radius
        half_pitch + inv_a - inv(a_r)
    };
    let polar = |rad: f64, a: f64| (rad * a.cos(), rad * a.sin());

    // How far (rad) the corner at each of these radii goes out: at least as far as the flats beside it lie inside
    // the curve.
    let out = outside.then(|| {
        let flank_radii = flank_places(r);
        let mut out = [0.0_f64; FLANK_FLATS + 1];
        for k in 0..FLANK_FLATS {
            let ends = [flank_radii[k], flank_radii[k + 1]].map(|rad| polar(rad, psi(rad)));
            let by = flat_inside(ends, psi);
            out[k] = out[k].max(by);
            out[k + 1] = by;
        }
        out
    });
    teeth_outline(r, teeth, psi, polar, out)
}

/// The flat pieces of one flank from where its curve begins to the tip.
const FLANK_FLATS: usize = 14;

/// The places of a flank's corners from its foot to the tip. The involute exists only from the base circle on.
fn flank_places(r: &GearRadii) -> Vec<f64> {
    let r_start = r.base.max(r.dedendum);
    (0..=FLANK_FLATS)
        .map(|i| r_start + (r.addendum - r_start) * (i as f64 / FLANK_FLATS as f64))
        .collect()
}

/// How far (rad, round the axis) the flat between two corners of a flank lies inside the exact flank at most. `psi`: half of
/// the angle of the tooth, that far from the axis.
fn flat_inside([p, q]: [(f64, f64); 2], psi: impl Fn(f64) -> f64) -> f64 {
    (1..8)
        .map(|i| {
            let t = i as f64 / 8.0;
            let (x, y) = (p.0 + t * (q.0 - p.0), p.1 + t * (q.1 - p.1));
            psi(x.hypot(y)) - y.atan2(x)
        })
        .fold(0.0, f64::max)
}

/// The first `count` of `teeth` teeth whose flanks go from `r.dedendum` to `r.addendum`: radii (mm), or on a bevel gear angles to
/// its axis (rad). `psi` is half of the angle (rad) of a tooth at such a place, `polar` puts a place and an angle round the
/// axis on the plane of the outline. `out`: how far (rad) each corner of a flank goes out, for flats that touch the
/// curves from outside.
fn teeth_outline(
    r: &GearRadii,
    [teeth, count]: [u32; 2],
    psi: impl Fn(f64) -> f64,
    polar: impl Fn(f64, f64) -> (f64, f64),
    out: Option<[f64; FLANK_FLATS + 1]>,
) -> Vec<(f64, f64)> {
    let teeth = teeth.max(1);
    let z = teeth as f64;
    let r_start = r.base.max(r.dedendum); // the involute exists only at r >= base
    let n_tip = 4; // segments across the tip land arc
    let n_root = 3; // segments across the root gap arc
    let outside = out.is_some();
    let out = out.unwrap_or_default();

    let flank: Vec<(f64, f64)> = flank_places(r)
        .into_iter()
        .zip(out)
        .map(|(rad, out)| (rad, psi(rad) + out))
        .collect();
    // The corners inside an arc cut into `flats` of this angle (rad).
    let arc_radius = |rad: f64, flat: f64| if outside { rad / flat.cos() } else { rad };

    let ang_pitch = 2.0 * PI / z;
    let mut pts: Vec<(f64, f64)> = Vec::new();

    for k in 0..count {
        let theta = k as f64 * ang_pitch; // this tooth's centreline angle
        let psi_root = (psi(r_start) + out[0]).max(0.0);
        let psi_tip = psi(r.addendum) + out[FLANK_FLATS];

        // Leading (−) flank, root -> tip: polar angle theta − ψ(r), increasing.
        if r.dedendum < r_start {
            pts.push(polar(r.dedendum, theta - psi_root)); // radial root point
        }
        for &(rad, p) in &flank {
            if p <= 0.0 {
                break; // pointed tooth: flanks already met
            }
            pts.push(polar(rad, theta - p));
        }
        // Tip land arc: interior points from −ψ_tip to +ψ_tip at the tip radius.
        if psi_tip > 0.0 {
            let rad = arc_radius(r.addendum, 2.0 * psi_tip / n_tip as f64);
            for i in 1..n_tip {
                let a = -psi_tip + 2.0 * psi_tip * (i as f64 / n_tip as f64);
                pts.push(polar(rad, theta + a));
            }
        }
        // Trailing (+) flank, tip -> root: polar angle theta + ψ(r), increasing.
        for &(rad, p) in flank.iter().rev() {
            if p <= 0.0 {
                continue;
            }
            pts.push(polar(rad, theta + p));
        }
        if r.dedendum < r_start {
            pts.push(polar(r.dedendum, theta + psi_root)); // radial root point
        }
        // Root gap arc to the next tooth's leading-flank root.
        let next = (k + 1) as f64 * ang_pitch;
        let from = theta + psi_root;
        let to = next - psi_root;
        let rad = arc_radius(r.dedendum, (to - from) / n_root as f64);
        for i in 1..n_root {
            let a = from + (to - from) * (i as f64 / n_root as f64);
            pts.push(polar(rad, a));
        }
    }
    pts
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
        let pts = involute_profile(2.0, 17, PA, 0.0);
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
    fn the_profile_has_exactly_one_radial_maximum_per_tooth() {
        // Each tooth contributes one tip (a local maximum in radius). Counting the
        // radial maxima of the closed loop must equal the tooth count.
        let teeth = 17u32;
        let pts = involute_profile(2.0, teeth, PA, 0.0);
        let n = pts.len();
        let rad = |i: usize| {
            let (x, y) = pts[i % n];
            (x * x + y * y).sqrt()
        };
        // Count points at (near) the tip radius that are local maxima on the loop.
        let r = gear_radii(2.0, teeth, PA);
        let mut tips = 0usize;
        for i in 0..n {
            let here = rad(i);
            if (here - r.addendum).abs() < 1e-6 {
                // a tip-radius vertex; count the run once by only counting its centre
                let prev = rad(i + n - 1);
                let next = rad(i + 1);
                if here >= prev - 1e-9 && here >= next - 1e-9 && next < here - 1e-9 {
                    tips += 1;
                }
            }
        }
        assert_eq!(tips as u32, teeth, "one tip per tooth, got {tips}");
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
            let pts = involute_profile(m, z, PA, 0.0);
            let r = gear_radii(m, z, PA);
            assert!(!pts.is_empty());
            for (x, y) in &pts {
                let rad = (x * x + y * y).sqrt();
                assert!(rad.is_finite() && rad <= r.addendum + 1e-6 && rad >= r.dedendum - 1e-6);
            }
        }
    }

    #[test]
    fn zero_teeth_silently_clamps_to_one_tooth_profile() {
        // The pure-math layer clamps teeth=0 to 1 (the upper layer rejects it with
        // E0404 before reaching here). Documenting the silent clamp explicitly.
        let pts_zero = involute_profile(2.0, 0, PA, 0.0);
        let pts_one = involute_profile(2.0, 1, PA, 0.0);
        assert_eq!(
            pts_zero.len(),
            pts_one.len(),
            "zero-tooth is clamped to 1-tooth profile by the math layer"
        );
    }
}
