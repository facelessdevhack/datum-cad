//! Straight bevel gears. The pitch cones share a generator from the common apex.
//! Lengths along it and around the pitch circles are in mm, angles in rad.

use super::flanks::{Flank, Flanks, Strip};
use super::held::Hold;
use super::parallel::{spur_zone, Facing, RUN_OUT_MM};
use super::{GearDrive, Misfit, Pitch, ShaftAxes, ON_GEAR_MM};
use crate::assembly::Transform;
use crate::collide::{add, cross, dot, scale, sub};
use crate::gear::bevel::BevelGear;
use std::f64::consts::PI;

#[derive(Clone, Copy)]
pub(crate) struct Pair<'a> {
    gears: [BevelGear; 2],
    pub(super) drive: &'a GearDrive,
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
        let basis = ShaftAxes::of(frames);
        let u = basis.axes[0];
        let sine = basis.sine();
        if sine < 1e-10 {
            return None;
        }
        let tangent = scale(basis.square, 1.0 / sine);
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
        ShaftAxes::of(frames)
            .resolve(sub(frames[1].trans, frames[0].trans))
            .0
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

    fn fit_error(self) -> f64 {
        self.gears[0].fit_error() + self.gears[1].fit_error()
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
        self.phase(frames).abs() + 2.0 * (along[0].max(along[1]) + self.fit_error()) / a.module
    }

    /// A bound for retention only at a common apex, within placement tolerance.
    /// Both stops must already be established independently of the teeth.
    pub(crate) fn off_held(
        self,
        frames: &[Transform; 2],
        flanks: [&Flanks; 2],
        turn: Option<[f64; 2]>,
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
        match self.hold(frames, flanks, turn) {
            Ok(Hold::Whole { .. }) => Some(lag),
            _ => None,
        }
    }

    fn virtual_radii(self) -> [crate::gear::GearRadii; 2] {
        self.gears.map(|g| {
            let teeth = f64::from(g.teeth) / g.cone_angle.cos();
            crate::gear::standard_radii(g.module, teeth, g.pressure_angle)
        })
    }

    /// The virtual spur gears at the large end.
    fn ratio(self) -> f64 {
        let radii = self.virtual_radii();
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
        self.follow(frames, flanks, turn, self.drive.least_width(flanks))
    }

    fn follow(
        self,
        frames: &[Transform; 2],
        flanks: [&Flanks; 2],
        turn: Option<[f64; 2]>,
        least: f64,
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
        for (g, flank) in self.gears.into_iter().zip(flanks) {
            let radius = flank
                .kinds
                .iter()
                .flatten()
                .map(|s| s.r[1])
                .fold(0.0, f64::max);
            let tip = g.roll_at_radius(radius);
            if tip > length + ON_GEAR_MM {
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
            .follow_lines(&facing, flanks, (turn, least), 0.0, &[0.0], line);
        Ok(match hold {
            Hold::Whole { ratio, lag, .. } if ratio < 1.0 - 1e-9 || lag > 0.0 => {
                Hold::Blocked(format!(
                    "the finished bevel teeth have contact ratio {ratio:.3}: at least 1 is needed, and no teeth let go \
                     of each other on the way (other gears may lag there, bevel gears are not shown to)"
                ))
            }
            other => other,
        })
    }

    /// Travel of either gear toward the mate that closes the gap at the inner
    /// end of their common face. At each gear's inner end play is affine in travel.
    pub(super) fn takes_up_play(self, frames: &[Transform; 2]) -> [f64; 2] {
        let axial = Self::axial(frames);
        let at = |place: [f64; 2]| {
            let ends = self.ends(place);
            [0, 1].map(|i| self.play(place, ends[i] - self.gears[i].width))
        };
        let start = at(axial);
        [0, 1].map(|i| {
            let mut moved = axial;
            moved[i] -= 1.0;
            let next = at(moved);
            let closes = |k: usize| start[k] / (start[k] - next[k]);
            closes(0).max(closes(1))
        })
    }

    /// Outward end float moves the faces along the pitch generator, and separates
    /// the two pitch surfaces perpendicular to it (mm).
    fn opening(self, travel: [f64; 2]) -> ([f64; 2], f64) {
        let along = [0, 1].map(|i| travel[i] * self.gears[i].cone_angle.cos());
        let apart = [0, 1].map(|i| travel[i] * self.gears[i].cone_angle.sin());
        (along, apart[0] + apart[1])
    }

    /// Extra lag, in radians times teeth, from the play opened at the small end.
    pub(super) fn turned_by_slides(self, travel: [f64; 2]) -> f64 {
        let (_, apart) = self.opening(travel);
        let a = self.gears[0];
        let scale = self.gears.map(|g| 1.0 - g.width / g.cone_distance());
        2.0 * apart * a.pressure_angle.tan() / (a.module * scale[0].min(scale[1]))
    }

    /// The parts of the finished flanks available throughout the two outward slides.
    /// On the virtual spur gears increasing centre distance increases the length
    /// between the two base tangencies. Each flank must cover its share of that
    /// extra roll, measured at the smaller end of each band and referred to the heel.
    fn lasting(self, flanks: [&Flanks; 2], travel: [f64; 2]) -> [Flanks; 2] {
        let (along, apart) = self.opening(travel);
        let radii = self.virtual_radii();
        let pitch = radii[0].pitch + radii[1].pitch;
        let base = radii[0].base + radii[1].base;
        let roll = super::parallel::along(base, pitch);
        [0, 1].map(|i| {
            let g = self.gears[i];
            let distance = g.cone_distance();
            let mut left = flanks[i].lasting([-along[i], 0.0]);
            for flank in &mut left.kinds {
                let heights = (0..=16).map(|k| g.width * f64::from(k) / 16.0);
                *flank = super::flanks::by_height(flank, heights, |[_, hi], [root, tip]| {
                    let scale = 1.0 - (hi + along[0].max(along[1])) / distance;
                    if scale <= 0.0 {
                        return [0.0; 2];
                    }
                    let longer = super::parallel::along(base, pitch + apart / scale) - roll;
                    let reaches = g.roll_at_radius(tip) - longer * radii[i].pitch / pitch;
                    [root, g.radius_at_roll(reaches.max(0.0))]
                });
            }
            left
        })
    }

    /// If the stops are too far apart, the two outward travels (mm) that have
    /// been shown to hold when reduced in proportion.
    pub(super) fn limit(
        self,
        frames: &[Transform; 2],
        flanks: [&Flanks; 2],
        turn: Option<[f64; 2]>,
        travel: [f64; 2],
    ) -> Option<[f64; 2]> {
        let least = self.drive.least_width(flanks);
        let holds = |part: f64| {
            let [a, b] = self.lasting(flanks, travel.map(|h| h * part));
            matches!(
                self.follow(frames, [&a, &b], turn, least),
                Ok(Hold::Whole { .. })
            )
        };
        if holds(1.0) {
            return None;
        }
        let (mut lo, mut hi) = (0.0, 1.0);
        for _ in 0..12 {
            let mid = 0.5 * (lo + hi);
            if holds(mid) {
                lo = mid;
            } else {
                hi = mid;
            }
        }
        Some(travel.map(|h| (h * lo * 100.0).floor() / 100.0))
    }

    pub(super) fn play_at_ends(self, frames: &[Transform; 2]) -> [f64; 2] {
        let axial = Self::axial(frames);
        self.extent(axial).map(|s| self.play(axial, s))
    }

    pub(super) fn misfit(self, frames: &[Transform; 2]) -> Option<Misfit> {
        let wrong = |why| Some(("E0526", why));
        let [a, b] = self.gears;
        let basis = ShaftAxes::of(frames);
        let [u, v] = basis.axes;
        let sine = basis.sine();
        let angle = sine.atan2(dot(u, v));
        let sum = a.cone_angle + b.cone_angle;
        let [r, t] = self.gears.map(|g| g.cone_distance());
        if (angle - sum).abs() * r.max(t) > ON_GEAR_MM || sine < 1e-10 {
            return wrong(format!(
                "the bevel gear axes are at {:.3}°. They must meet at {:.3}°, the sum of the cone angles",
                angle.to_degrees(), sum.to_degrees()
            ));
        }
        let diff = sub(frames[1].trans, frames[0].trans);
        let (axial, separation) = basis.resolve(diff);
        let apart = separation.abs();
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
        let extent = self.extent(axial);
        let width = extent[1] - extent[0];
        let least = self.drive.least_overlap();
        if width < super::required_width(least) {
            return wrong(format!("the bevel faces share {width:.5}mm along the cone: they need at least {least:.5}mm"));
        }
        let ratio = self.ratio();
        if ratio < 1.0 {
            return wrong(format!("the virtual spur gears have contact ratio {ratio:.3}: at least 1 is needed, give them more teeth"));
        }
        let fit_error = self.fit_error();
        let play = extent.map(|s| self.play(axial, s) * r / s);
        let play = play[0].min(play[1]);
        if !play.is_finite() || play <= fit_error {
            return wrong(format!("bevel gear play {play:.4}mm must exceed the flank fit tolerance ({fit_error:.4}mm at the large end): increase backlash"));
        }
        let phase = self.phase(frames);
        let repair = phase / f64::from(b.teeth);
        super::phase_misfit(phase * a.module / 2.0, PI * a.module, play, repair, false)
    }
}

/// A flank in the frame of tooth zero. Project along rays onto the large end plane.
/// With reciprocal cone distance for height, straight edges stay straight.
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
        projection.flank = (0..=48)
            .map(|k| gear.at(f64::from(k) / 48.0).point)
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

    pub(super) fn drawn(&self) -> Flank {
        let (Some(tip), Some(root)) = (self.flank.first(), self.flank.last()) else {
            return Vec::new();
        };
        self.on_sphere(vec![Strip {
            r: [root[0], tip[0]],
            z: vec![[0.0, self.width]],
        }])
    }

    /// The common height coordinate is R minus distance from the apex. A projected
    /// point (x,y) of the large end is sqrt(R²+x²+y²) from it. Between two corners
    /// the farthest point is an end and the nearest is the foot on the segment.
    pub(super) fn on_sphere(&self, flank: Flank) -> Flank {
        let d = self.distance;
        let mut out = Flank::new();
        for strip in flank {
            for &[[u, p], [v, q]] in self.flank.array_windows().rev() {
                let lo = v.max(strip.r[0]);
                let hi = u.min(strip.r[1]);
                if hi <= lo {
                    continue;
                }
                let point = |x: f64| {
                    let y = if x == u {
                        p
                    } else {
                        q + (p - q) * (x - v) / (u - v)
                    };
                    [x, y]
                };
                let [a, b] = [lo, hi].map(point);
                let extent = |[x, y]: [f64; 2]| d.hypot(x).hypot(y);
                let foot = |[x, y]: [f64; 2], [xx, yy]: [f64; 2]| {
                    let (dx, dy) = (xx - x, yy - y);
                    let t = (-(x * dx + y * dy) / (dx * dx + dy * dy)).clamp(0.0, 1.0);
                    [x + t * dx, y + t * dy]
                };
                let delta = extent(a).max(extent(b)) - extent(foot(a, b));
                let parts = (delta / (0.25 * ON_GEAR_MM)).ceil().clamp(1.0, 32.0) as usize;
                let at = |i: usize| {
                    point(if i == parts {
                        hi
                    } else {
                        lo + (hi - lo) * i as f64 / parts as f64
                    })
                };
                let radius =
                    |xy: [f64; 2]| (d * self.sin + xy[0] * self.cos).hypot(xy[1]) * d / extent(xy);
                for i in 0..parts {
                    let (a, b) = (at(i), at(i + 1));
                    let near = extent(foot(a, b));
                    let far = extent(a).max(extent(b));
                    let z: Vec<_> = strip
                        .z
                        .iter()
                        .filter_map(|[from, to]| {
                            let lo = d - near * d / (d + from);
                            let hi = d - far * d / (d + to);
                            (lo < hi).then_some([lo, hi])
                        })
                        .collect();
                    if !z.is_empty() {
                        out.push(Strip {
                            r: [radius(a), radius(b)],
                            z,
                        });
                    }
                }
            }
        }
        out
    }
}

#[cfg(test)]
mod tests;
