//! Worms (kernel-agnostic, pure f64): the numbers, the limits and the section across the axis.
//!
//! The wheel of a worm is an ordinary `helical_gear`, not a hollow one. What turns such a gear evenly is a gear with
//! involute teeth again: so a worm is a helical gear with as many teeth as it has starts, whose helix is so steep that
//! its teeth go round it as threads (an involute helicoid, "form ZI"). Its numbers are taken along its axis. On shafts
//! at 90° that is the plane of the wheel, so both have the same module, pressure angle and backlash, and the lead angle
//! of the worm is the helix angle of the wheel.

use super::{inv, GearRadii, GearTeeth, LEAST_MM};
use crate::ir::ShapeKind;
use crate::text::{Area, Edge, Loop, LoopVertex};
use std::f64::consts::{FRAC_PI_2, FRAC_PI_4, PI, TAU};

/// The most starts of a worm.
pub const MOST_STARTS: f64 = 12.0;
/// The most turns of all threads together.
const MOST_TURNS: f64 = 500.0;
/// The lead angles (rad) of a worm.
const LEAD_ANGLES: [f64; 2] = [0.5 * PI / 180.0, FRAC_PI_4];

/// A worm as its call gives it (mm, rad). It turns about its own `+Z` and stands on `z = 0`; at that height the middle
/// of a thread is on `+X`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Worm {
    /// The distance from one thread to the next along the axis, divided by π.
    pub module: f64,
    pub starts: u32,
    /// Of the flanks at the pitch radius, in a plane through the axis.
    pub pressure_angle: f64,
    pub length: f64,
    /// Between a thread at the pitch radius and a plane across the axis: positive for a right-hand thread, negative for a
    /// left-hand one.
    pub lead_angle: f64,
    /// How much thinner than half of the pitch every thread is, along the axis at the pitch radius.
    pub backlash: f64,
}

impl Worm {
    /// The worm that a shape is, by itself (not one that is in its history).
    pub fn of(kind: &ShapeKind) -> Option<Worm> {
        let ShapeKind::Worm {
            module,
            starts,
            pressure_angle,
            length,
            lead_angle,
            backlash,
        } = kind
        else {
            return None;
        };
        Some(Worm {
            module: module.value,
            starts: starts.value.round() as u32,
            pressure_angle: pressure_angle.value,
            length: length.value,
            lead_angle: lead_angle.value,
            backlash: backlash.map_or(0.0, |b| b.value),
        })
    }

    /// Its mirror image: a thread of the other hand.
    pub fn mirrored(self) -> Worm {
        Worm {
            lead_angle: -self.lead_angle,
            ..self
        }
    }

    /// How far (mm) a thread rises in one turn.
    pub fn lead(&self) -> f64 {
        PI * self.module * f64::from(self.starts.max(1))
    }

    /// Its radii: the threads end 1 module outside the pitch radius, their roots lie 1.25 modules inside.
    pub fn radii(&self) -> GearRadii {
        let across = self.across();
        let pitch = self.lead() / (TAU * self.lead_angle.abs().tan());
        GearRadii {
            pitch,
            base: pitch * across.pressure_angle.cos(),
            addendum: pitch + self.module,
            dedendum: pitch - 1.25 * self.module,
        }
    }

    /// The same teeth as a helical gear, its numbers taken across the axis as those of every other gear: `starts` teeth
    /// at a helix angle of 90° less the lead angle. (Its tips and roots are those of [`Self::radii`], not 1 and
    /// 1.25 of this module away.)
    pub fn across(&self) -> GearTeeth {
        let slope = self.lead_angle.abs().tan();
        GearTeeth {
            module: self.module / slope,
            teeth: self.starts,
            pressure_angle: (self.pressure_angle.tan() / slope).atan(),
            width: self.length,
            helix_angle: (FRAC_PI_2 - self.lead_angle.abs()).copysign(self.lead_angle),
            backlash: self.backlash / slope,
            ring: false,
        }
    }

    /// Half of the thickness (mm, along the axis) of a thread at `radius`. Inside the base circle it stays as it is there.
    pub fn half_thread(&self, radius: f64) -> f64 {
        let across = self.across().pressure_angle;
        let here = (self.radii().base / radius).min(1.0).acos();
        self.lead() / TAU * (inv(across) - inv(here))
            + (PI * self.module / 2.0 - self.backlash) / 2.0
    }

    /// Its section across the axis at `z = 0`, all threads and the core (mm). Drawn up and turned by one turn a [`Self::lead`]
    /// it is the worm, a left-hand one the other way round. The flanks are Bézier curves, at most 0.0005 modules (along
    /// the axis) beside the exact involute.
    pub fn section(&self) -> Area {
        self.section_between(self.radii())
    }

    /// [`Self::section`] with the flanks drawn on a little past the tips and the roots, so that they cross the cylinders
    /// that end them there.
    pub fn section_past_its_ends(&self) -> Area {
        let r = self.radii();
        let half_pitch = PI * self.module / 2.0;
        // As far as at least half of a thread's top, and of the ground between two threads, is left.
        let past = |from: f64, step: f64, left: &dyn Fn(f64) -> f64| {
            let mut far = step;
            for _ in 0..40 {
                if left(from + far) >= left(from) / 2.0 {
                    break;
                }
                far /= 2.0;
            }
            from + far
        };
        let step = 0.1 * self.module;
        self.section_between(GearRadii {
            addendum: past(r.addendum, step, &|at| self.half_thread(at)),
            dedendum: past(r.dedendum, -step.min(r.dedendum / 2.0), &|at| {
                half_pitch - self.half_thread(at)
            }),
            ..r
        })
    }

    fn section_between(&self, r: GearRadii) -> Area {
        // Where the involute of the base circle is, by the angle that its thread has rolled off.
        let rolled = |radius: f64| ((radius / r.base).powi(2) - 1.0).max(0.0).sqrt();
        let [from, to] = [r.base.max(r.dedendum), r.addendum].map(rolled);
        // (Where the flank begins on the base circle it bends the most.)
        let pieces = ((to - from) / 0.4).ceil() as u32 + if from < 0.3 { 3 } else { 1 };
        let turn = |length: f64| length * TAU / self.lead();
        // The flank below `+X` in the frame of its thread, whose middle is on `+X`.
        let at_base = -turn(self.half_thread(r.base));
        let place = |t: f64| {
            let (sin, cos) = (at_base + t).sin_cos();
            (r.base * (cos + t * sin), r.base * (sin - t * cos))
        };
        let along = |t: f64| (at_base + t).sin_cos();
        let mut flank = Vec::new();
        if r.dedendum < r.base {
            let (sin, cos) = at_base.sin_cos();
            flank.push(LoopVertex {
                at: (r.dedendum * cos, r.dedendum * sin),
                edge: Edge::Line,
            });
        }
        for k in 0..pieces {
            let [t, next] =
                [k, k + 1].map(|k| from + (to - from) * f64::from(k) / f64::from(pieces));
            // As long as those of a circular arc, to which every piece comes close.
            let handle =
                r.base * (next * next - t * t) / 2.0 * (4.0 / 3.0) * ((next - t) / 4.0).tan()
                    / (next - t);
            let [(x0, y0), (x1, y1)] = [place(t), place(next)];
            let [(sin0, cos0), (sin1, cos1)] = [along(t), along(next)];
            flank.push(LoopVertex {
                at: (x0, y0),
                edge: Edge::Cubic {
                    first: (x0 + handle * cos0, y0 + handle * sin0),
                    second: (x1 - handle * cos1, y1 - handle * sin1),
                },
            });
        }
        let tip = place(to);
        let mirrored = |(x, y): (f64, f64)| (x, -y);
        // One thread: up this flank, over the tip, down the other one, and along the roots to the next thread.
        let mut thread = flank.clone();
        thread.push(LoopVertex {
            at: tip,
            edge: Edge::Arc {
                through: (r.addendum, 0.0),
            },
        });
        let mut before = tip;
        for corner in flank.iter().rev() {
            thread.push(LoopVertex {
                at: mirrored(before),
                edge: match corner.edge {
                    Edge::Cubic { first, second } => Edge::Cubic {
                        first: mirrored(second),
                        second: mirrored(first),
                    },
                    edge => edge,
                },
            });
            before = corner.at;
        }
        let starts = self.starts.max(1);
        let (sin, cos) = (PI / f64::from(starts)).sin_cos();
        thread.push(LoopVertex {
            at: mirrored(before),
            edge: Edge::Arc {
                through: (r.dedendum * cos, r.dedendum * sin),
            },
        });
        let vertices = (0..starts).flat_map(|k| {
            let (sin, cos) = (TAU * f64::from(k) / f64::from(starts)).sin_cos();
            let turned = move |(x, y): (f64, f64)| (cos * x - sin * y, sin * x + cos * y);
            thread.iter().map(move |corner| LoopVertex {
                at: turned(corner.at),
                edge: match corner.edge {
                    Edge::Line => Edge::Line,
                    Edge::Arc { through } => Edge::Arc {
                        through: turned(through),
                    },
                    Edge::Quad { control } => Edge::Quad {
                        control: turned(control),
                    },
                    Edge::Cubic { first, second } => Edge::Cubic {
                        first: turned(first),
                        second: turned(second),
                    },
                },
            })
        });
        Area {
            outer: Loop {
                vertices: vertices.collect(),
            },
            holes: Vec::new(),
        }
    }

    /// Whether a worm of these numbers can be. The error says what is wrong.
    pub fn check(&self) -> Result<(), String> {
        let Worm {
            module,
            starts,
            backlash,
            ..
        } = *self;
        if !(1.0..=MOST_STARTS).contains(&f64::from(starts)) {
            return Err(format!(
                "a worm has 1 to {MOST_STARTS} starts, found {starts} (two `helical_gear`s mesh on crossed shafts too)"
            ));
        }
        let [least, most] = LEAD_ANGLES.map(f64::to_degrees);
        if self.lead_angle.abs() < LEAD_ANGLES[0] {
            return Err(format!(
                "a worm's lead angle must be {least}° to {most}° (negative for a left-hand worm), found {:.4}°",
                self.lead_angle.to_degrees()
            ));
        }
        let r = self.radii();
        if r.dedendum < 0.05 * module {
            return Err(format!(
                "nothing is left of this worm inside its threads: its pitch radius `starts · module / (2 · tan(lead \
                 angle))` is {:.3}mm, its roots lie 1.25 modules inside that. Give it a smaller lead angle or more \
                 starts",
                r.pitch
            ));
        }
        let pitch = PI * module;
        let whole = Worm {
            backlash: 0.0,
            ..*self
        };
        // (Thinner threads leave wider grooves.)
        let thinned = Worm {
            backlash: backlash.max(0.0),
            ..*self
        };
        if pitch - 2.0 * thinned.half_thread(r.dedendum) < LEAST_MM {
            return Err(format!(
                "the grooves of a worm at a pressure angle of {:.4}° close before they reach its roots: make the \
                 pressure angle smaller or the backlash larger",
                self.pressure_angle.to_degrees()
            ));
        }
        let to_a_point = 2.0 * whole.half_thread(r.addendum) - LEAST_MM;
        let most = to_a_point.min(pitch / 4.0);
        if to_a_point <= 0.0 {
            return Err(format!(
                "the threads of a worm at a pressure angle of {:.4}° and a lead angle of {:.4}° end in a point before \
                 they reach their tips: make one of the two smaller",
                self.pressure_angle.to_degrees(),
                self.lead_angle.to_degrees()
            ));
        }
        if backlash < 0.0 || backlash > most {
            return Err(format!(
                "a worm's backlash (how much thinner each thread is, along the axis) must be 0 to {:.4}mm for a module \
                 of {module}mm, found {backlash}mm",
                (most * 1e4).floor() / 1e4
            ));
        }
        let turns = self.length / pitch;
        if turns > MOST_TURNS {
            return Err(format!(
                "the threads of a worm of module {module}mm go round at most {MOST_TURNS} times: it can be {:.1}mm \
                 long, found {}mm",
                (MOST_TURNS * pitch * 10.0).floor() / 10.0,
                self.length
            ));
        }
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn worm(module: f64, starts: u32, [pressure, lead]: [f64; 2], backlash: f64) -> Worm {
        Worm {
            module,
            starts,
            pressure_angle: pressure.to_radians(),
            length: 20.0,
            lead_angle: lead.to_radians(),
            backlash,
        }
    }

    // Value: protects=the section of a worm is that of the involute helicoid with its numbers taken along the axis;
    // fails_when=the flanks are straight along the axis, the numbers are taken across it, the backlash is not, or the
    // curves miss the involute; why_new=`worm` is new; seam=none
    #[test]
    fn the_section_has_the_area_of_the_involute_helicoid() {
        // From the exact curve, integrated outside of datum.
        for (worm, area) in [
            (worm(1.0, 1, [20.0, 5.0], 0.0), 103.011293),
            (worm(1.0, 1, [20.0, -5.0], 0.0), 103.011293),
            (worm(1.0, 2, [20.0, 10.0], 0.1), 98.838999),
            (worm(1.0, 1, [20.0, 0.5], 0.0), 10293.769588),
            (worm(1.5, 3, [14.5, 12.0], 0.0), 350.144086),
            // Their base circle lies outside the roots.
            (worm(1.0, 4, [20.0, 30.0], 0.0), 36.988896),
            (worm(2.0, 8, [20.0, 45.0], 0.3), 178.472404),
        ] {
            assert_eq!(worm.check(), Ok(()), "{worm:?}");
            let got = worm.section().area();
            assert!(
                (got / area - 1.0).abs() < 5e-5,
                "{worm:?}: {got}, right is {area}"
            );
        }
    }

    // Value: protects=the groove of a worm is as wide as its thin threads leave it; fails_when=it is worked out without the backlash;
    // why_new=found by a second reader; seam=check. By hand (the involute functions of the angles 74.812° at the pitch radius and, at
    // the roots, 69.876°): 9.4248 mm - 2 * 4.6107 mm = 0.203 mm are left with 0.33 mm of backlash, and -0.127 mm without any.
    #[test]
    fn a_groove_is_as_wide_as_thin_threads_leave_it() {
        let steep = |backlash: f64| worm(3.0, 3, [33.0, -10.0], backlash).check();
        assert_eq!(steep(0.33), Ok(()));
        assert!(steep(0.0).is_err_and(|why| why.contains("the grooves of a worm")));
        assert!(steep(0.12).is_err_and(|why| why.contains("the grooves of a worm")));
    }

    // Value: protects=the curves of a flank lie on the involute within 0.0005 modules along the axis, for every worm;
    // fails_when=they have too few pieces where the flank bends the most, at the base circle; why_new=`worm` is new; seam=none
    #[test]
    fn the_flanks_lie_on_the_involute() {
        let mut worms = 0;
        for starts in [1, 2, 3, 5, 8, 12] {
            for (pressure, lead) in [12.0, 14.5, 20.0, 25.0, 30.0]
                .into_iter()
                .flat_map(|p| (1..90).map(move |l| (p, f64::from(l) / 2.0)))
            {
                let worm = worm(1.0, starts, [pressure, lead], 0.0);
                if worm.check().is_err() {
                    continue;
                }
                worms += 1;
                // The involute of the textbook in the section across the axis.
                let slope = lead.to_radians().tan();
                let across = (pressure.to_radians().tan() / slope).atan();
                let pitch = f64::from(starts) / (2.0 * slope);
                let base = pitch * across.cos();
                let exact = |radius: f64| {
                    let here = (base / radius).min(1.0).acos();
                    PI / (2.0 * f64::from(starts)) + across.tan() - across - here.tan() + here
                };
                let section = worm.section().outer;
                let curves = section.edges().filter_map(|(from, edge, to)| match edge {
                    Edge::Cubic { first, second } => Some([from, first, second, to]),
                    _ => None,
                });
                for curve in curves {
                    for k in 0..=20 {
                        let t = f64::from(k) / 20.0;
                        let weights = [
                            (1.0 - t).powi(3),
                            3.0 * t * (1.0 - t).powi(2),
                            3.0 * t * t * (1.0 - t),
                            t.powi(3),
                        ];
                        let sum = |c: fn((f64, f64)) -> f64| -> f64 {
                            curve.iter().zip(weights).map(|(&p, w)| c(p) * w).sum()
                        };
                        let (x, y) = (sum(|p| p.0), sum(|p| p.1));
                        // Away from the middle of the nearest thread, as a length along the axis.
                        let each = TAU / f64::from(starts);
                        let round = y.atan2(x);
                        let beside = (round - (round / each).round() * each).abs();
                        let off = (beside - exact(x.hypot(y))).abs() * f64::from(starts) / 2.0;
                        assert!(off < 5e-4, "{worm:?} at {}: {off}", x.hypot(y));
                    }
                }
            }
        }
        assert!(worms > 500, "{worms}");
    }

    // Value: protects=worm and wheel are the pair of the textbook for crossed helical gears: on shafts at 90° the same
    // module and pressure angle across the teeth, helix angles that make 90° together, both hands alike;
    // fails_when=the numbers across the axis of the worm are wrong; why_new=`worm` is new; seam=none
    #[test]
    fn worm_and_wheel_agree_across_their_teeth() {
        for (lead, starts) in [(3.0, 1), (12.0, 2), (30.0, 6), (-12.0, 2)] {
            let worm = worm(1.5, starts, [20.0, lead], 0.2);
            let across = worm.across();
            let wheel = f64::to_radians(lead);
            assert!((across.helix_angle.abs() + wheel.abs() - FRAC_PI_2).abs() < 1e-12);
            assert_eq!(across.helix_angle.signum(), wheel.signum());
            let module = across.module * across.helix_angle.cos();
            assert!((module - 1.5 * wheel.cos()).abs() < 1e-12, "{module}");
            let angle = across.pressure_angle.tan() * across.helix_angle.cos();
            assert!((angle - 20f64.to_radians().tan() * wheel.cos()).abs() < 1e-12);
            // The pitch radius of a gear, and `starts · module / (2 · tan(lead))`.
            let radius = across.module * f64::from(starts) / 2.0;
            assert!((worm.radii().pitch - radius).abs() < 1e-12);
            assert!((radius - 1.5 * f64::from(starts) / (2.0 * wheel.abs().tan())).abs() < 1e-12);
        }
    }
}
