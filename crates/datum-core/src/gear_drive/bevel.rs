//! Straight bevel gears. The pitch cones share a generator from the common apex.
//! Lengths along it and around the pitch circles are in mm, angles in rad.

use super::flanks::{Flank, Flanks};
use super::held::Hold;
use super::parallel::{spur_zone, Facing, RUN_OUT_MM};
use super::{GearDrive, Misfit, Pitch, ON_GEAR_MM};
use crate::assembly::Transform;
use crate::collide::{add, cross, dot, scale, sub};
use crate::gear::bevel::BevelGear;
use std::f64::consts::PI;

#[derive(Clone, Copy)]
pub(crate) struct Pair<'a> {
    gears: [BevelGear; 2],
    drive: &'a GearDrive,
}

impl GearDrive {
    pub(crate) fn bevel_pair(&self) -> Option<Pair<'_>> {
        Some(Pair {
            gears: [self.gears[0].bevel?, self.gears[1].bevel?],
            drive: self,
        })
    }
}

fn length(v: [f64; 3]) -> f64 {
    dot(v, v).sqrt()
}

/// Angle about either gear's own axis from its +X to the other axis.
fn bearings(frames: &[Transform; 2]) -> [f64; 2] {
    [0, 1].map(|i| {
        let [x, y, _] = frames[i].inverse().apply_dir(frames[1 - i].z_axis());
        y.atan2(x)
    })
}

impl Pair<'_> {
    pub(super) fn pitch(self, frames: &[Transform; 2]) -> Option<Pitch> {
        let [u, v] = frames.each_ref().map(Transform::z_axis);
        let square = cross(u, v);
        let sine = length(square);
        if sine < 1e-10 {
            return None;
        }
        let tangent = scale(square, 1.0 / sine);
        let a = self.gears[0];
        let (sin, cos) = a.cone_angle.sin_cos();
        let along = add(scale(u, cos), scale(cross(tangent, u), sin));
        let (sa, ca) = a.pressure_angle.sin_cos();
        Some(Pitch {
            point: add(frames[0].trans, scale(along, a.cone_distance())),
            normal: add(scale(tangent, ca), scale(cross(tangent, along), sa)),
        })
    }

    /// The signed error of the tooth phase, in radians times teeth.
    fn phase(self, frames: &[Transform; 2]) -> f64 {
        self.drive.phase_error(bearings(frames).map(|a| -a))
    }

    /// Cone tips along each axis from the intersection of the shafts, positive outward.
    fn axial(frames: &[Transform; 2]) -> [f64; 2] {
        super::axial_travel(
            frames.each_ref().map(Transform::z_axis),
            sub(frames[1].trans, frames[0].trans),
        )
    }

    fn ends(self, axial: [f64; 2]) -> [f64; 2] {
        [0, 1].map(|i| {
            let g = self.gears[i];
            g.cone_distance() + axial[i] * g.cone_angle.cos()
        })
    }

    fn extent(self, axial: [f64; 2]) -> [f64; 2] {
        let [a, b] = self.gears;
        let [x, y] = self.ends(axial);
        [(x - a.width).max(y - b.width), x.min(y)]
    }

    /// Tangential play at distance s. Moving a shaft out by h opens the pitch surfaces by h sin δ.
    fn play(self, axial: [f64; 2], s: f64) -> f64 {
        let one = |i: usize| {
            let g = self.gears[i];
            let (sin, cos) = g.cone_angle.sin_cos();
            g.backlash * (s - axial[i] * cos) / g.cone_distance()
                + 2.0 * axial[i] * sin * g.pressure_angle.tan()
        };
        one(0) + one(1)
    }

    fn flats(self) -> f64 {
        self.gears[0].flats() + self.gears[1].flats()
    }

    /// The angle either gear can lag by, times its tooth count.
    pub(super) fn off(self, frames: &[Transform; 2]) -> f64 {
        self.lag(frames, RUN_OUT_MM)
    }

    fn lag(self, frames: &[Transform; 2], aside: f64) -> f64 {
        let axial = Self::axial(frames);
        let a = self.gears[0];
        let along = self.extent(axial).map(|s| {
            let run = aside / a.pressure_angle.cos();
            (0.5 * self.play(axial, s) + run) * a.cone_distance() / s
        });
        self.phase(frames).abs() + 2.0 * (along[0].max(along[1]) + self.flats()) / a.module
    }

    /// A bound for retention only at a common apex, within placement tolerance.
    /// Both stops must already be established independently of the teeth.
    pub(crate) fn off_held(
        self,
        frames: &[Transform; 2],
        flanks: [&Flanks; 2],
        (aside, slid): (f64, [[f64; 2]; 2]),
    ) -> Option<f64> {
        let travel = slid.map(|[lo, hi]| lo.abs().max(hi.abs()));
        let distance = aside + travel[0] + travel[1];
        let apart = length(sub(frames[0].trans, frames[1].trans));
        if distance + apart > ON_GEAR_MM || self.misfit(frames).is_some() {
            return None;
        }
        let lag = self.lag(frames, distance + RUN_OUT_MM);
        if lag >= PI || !lag.is_finite() {
            return None;
        }
        match self.hold(frames, flanks, None) {
            Ok(Hold::Whole { .. }) => Some(lag),
            _ => None,
        }
    }

    /// The virtual spur gears at the large end.
    fn ratio(self) -> f64 {
        let radii = self.gears.map(|g| {
            let teeth = f64::from(g.teeth) / g.cone_angle.cos();
            crate::gear::standard_radii(g.module, teeth, g.pressure_angle)
        });
        let whole = (radii[0].pitch + radii[1].pitch) * self.gears[0].pressure_angle.sin();
        let base = radii.map(|r| r.base);
        let reach = radii.map(|r| [r.base.max(r.dedendum), r.addendum]);
        self.drive.ratio_of(spur_zone(whole, base, reach), 0.0)
    }

    /// The lines of action are great circles. Distances along them are arc lengths on the sphere
    /// of the large end. Height on each flank counts from that end towards the apex.
    pub(super) fn hold(
        self,
        frames: &[Transform; 2],
        flanks: [&Flanks; 2],
        turn: Option<[f64; 2]>,
    ) -> Result<Hold, String> {
        let axial = Self::axial(frames);
        let ends = self.ends(axial);
        let facing = Facing {
            angle: bearings(frames).map(|angle| -angle),
            over: false,
            along: ends[0] - ends[1],
        };
        let pitch = self.gears.map(|g| g.cone_distance() * g.roll(g.cone_angle));
        let length = pitch[0] + pitch[1];
        for g in self.gears {
            let tip = g.cone_distance() * g.roll(g.cones().addendum);
            if tip > length {
                return Err(format!(
                    "the tips of the bevel gear with {} teeth run {:.4}mm past the mate's base cone along the line \
                     of contact. It is not shown that they clear the roots. Give the gears more teeth",
                    g.teeth, tip - length
                ));
            }
        }
        let a = self.gears[0];
        let play = self.play(axial, self.extent(axial)[1]);
        let phase = self.phase(frames) * a.module / 2.0;
        let line = |_: f64, way: f64| {
            let flank = [0, 1].map(|i| {
                let g = self.drive.gears[i];
                pitch[i] + g.radii().base * (way * facing.angle[i] + g.half_on_pitch())
            });
            let there = (0.5 * play + way * phase) * a.pressure_angle.cos();
            self.drive
                .contact_line((a.cone_distance(), length), way, flank, there)
        };
        let hold = self
            .drive
            .follow_lines(&facing, flanks, turn, 0.0, &[0.0], line);
        Ok(match hold {
            Hold::Whole { .. } => Hold::Whole {
                ratio: self.ratio(),
                early: 0.0,
            },
            other => other,
        })
    }

    pub(super) fn play_at_ends(self, frames: &[Transform; 2]) -> [f64; 2] {
        let axial = Self::axial(frames);
        self.extent(axial).map(|s| self.play(axial, s))
    }

    pub(super) fn misfit(self, frames: &[Transform; 2]) -> Option<Misfit> {
        let wrong = |why| Some(("E0526", why));
        let [a, b] = self.gears;
        let [u, v] = frames.each_ref().map(Transform::z_axis);
        let square = cross(u, v);
        let sine = length(square);
        let angle = sine.atan2(dot(u, v));
        let sum = a.cone_angle + b.cone_angle;
        let [r, t] = self.gears.map(|g| g.cone_distance());
        if (angle - sum).abs() * r.max(t) > ON_GEAR_MM || sine < 1e-10 {
            return wrong(format!(
                "the bevel gear axes are at {:.3}°. They must meet at {:.3}°, the sum of the cone angles",
                angle.to_degrees(), sum.to_degrees()
            ));
        }
        let diff = sub(frames[0].trans, frames[1].trans);
        let apart = dot(diff, square).abs() / sine;
        if apart > ON_GEAR_MM {
            return wrong(format!(
                "the bevel gear axes do not meet: {apart:.4}mm apart, expected 0mm"
            ));
        }
        let away = length(diff);
        if away > ON_GEAR_MM {
            return wrong(format!("the tips of the pitch cones are {away:.4}mm apart: move them to one point (0mm apart)"));
        }
        if (r - t).abs() > ON_GEAR_MM {
            let first = sine.atan2(f64::from(b.teeth) / f64::from(a.teeth) + angle.cos());
            return wrong(format!(
                "the cone distances are {r:.4}mm and {t:.4}mm at {:.3}° and {:.3}°. For {} and {} teeth at {:.3}° \
                 give the gears equal cone distances with {:.3}° and {:.3}°",
                a.cone_angle.to_degrees(), b.cone_angle.to_degrees(), a.teeth, b.teeth,
                angle.to_degrees(), first.to_degrees(), (angle-first).to_degrees()
            ));
        }
        let axial = Self::axial(frames);
        let extent = self.extent(axial);
        let width = extent[1] - extent[0];
        let least = self.drive.least_overlap();
        if width + 1e-8 < least {
            return wrong(format!("the bevel faces share {width:.5}mm along the cone: they need at least {least:.5}mm"));
        }
        let ratio = self.ratio();
        if ratio < 1.0 {
            return wrong(format!("the virtual spur gears have contact ratio {ratio:.3}: at least 1 is needed, give them more teeth"));
        }
        let flats = self.flats();
        let play = extent.map(|s| self.play(axial, s) * r / s);
        let play = play[0].min(play[1]);
        if !play.is_finite() || play <= flats {
            return wrong(format!("bevel gear play {play:.4}mm must exceed the error of the flats ({flats:.4}mm at the large end): increase backlash"));
        }
        let phase = self.phase(frames);
        let repair = phase / f64::from(b.teeth);
        super::phase_misfit(phase * a.module / 2.0, PI * a.module, play, repair, false)
    }
}

/// A flank in the frame of tooth zero. Project along rays onto the large end plane.
/// With reciprocal cone distance for height, straight edges stay straight in each flat.
pub(super) struct Projection {
    pub(super) flank: Vec<[f64; 2]>,
    pub(super) width: f64,
    distance: f64,
    sin: f64,
    cos: f64,
}

impl Projection {
    pub(super) fn new(gear: BevelGear) -> Self {
        let distance = gear.cone_distance();
        let (sin, cos) = gear.cone_angle.sin_cos();
        let mut projection = Self {
            flank: Vec::new(),
            width: distance * gear.width / (distance - gear.width),
            distance,
            sin,
            cos,
        };
        projection.flank = gear
            .flank()
            .into_iter()
            .rev()
            .filter_map(|(x, y)| projection.project([x, y], 1.0).map(|p| p.0))
            .collect();
        projection
    }

    pub(super) fn across(&self, x: f64, z: f64) -> f64 {
        x * self.cos - z * self.sin
    }

    pub(super) fn project(&self, [x, y]: [f64; 2], z: f64) -> Option<([f64; 2], f64)> {
        let at = x * self.sin + z * self.cos;
        if at <= 0.0 {
            return None;
        }
        let scale = self.distance / at;
        Some((
            [self.across(x, z) * scale, y * scale],
            (self.distance - at) * scale,
        ))
    }

    pub(super) fn on_sphere(&self, mut flank: Flank) -> Flank {
        let d = self.distance;
        let radius = |x: f64| {
            let y = self
                .flank
                .array_windows()
                .find_map(|[[u, p], [v, q]]| {
                    (*u >= x && x >= *v && u > v).then(|| q + (p - q) * (x - v) / (u - v))
                })
                .unwrap_or_default();
            (d * self.sin + x * self.cos).hypot(y) * d / d.hypot(x).hypot(y)
        };
        for s in &mut flank {
            s.r = s.r.map(radius);
            for h in &mut s.z {
                *h = h.map(|z| d * z / (d + z));
            }
        }
        flank
    }
}

#[cfg(test)]
mod tests;
