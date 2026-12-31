//! Transverse sections in mm. At z = 0 the centre of one tooth (one
//! space in a ring) is on +X. All angles are in radians.

use super::{polar, roll_angle, GearTeeth, MOST_TEETH};
use crate::text::{Area, Edge, Loop, LoopVertex};
use std::f64::consts::{FRAC_PI_2, FRAC_PI_4, PI};

mod fit;

type Point = (f64, f64);

fn turn((x, y): Point, angle: f64) -> Point {
    let (s, c) = angle.sin_cos();
    (x * c - y * s, x * s + y * c)
}

fn mirror((x, y): Point) -> Point {
    (x, -y)
}

#[derive(Clone, Copy, Debug)]
pub struct Sample {
    pub point: Point,
    /// Unit vector in the direction of increasing parameter.
    pub tangent: Point,
}

fn circle(radius: f64, angle: f64) -> Sample {
    Sample {
        point: polar(radius, angle),
        tangent: polar(1.0, angle + FRAC_PI_2),
    }
}

/// Centre (along the rack, depth below pitch) and radius of the cutting corner.
#[derive(Clone, Copy)]
struct Corner {
    along: f64,
    depth: f64,
    radius: f64,
}

fn dimensions(m: f64, angle: f64, backlash: f64) -> Result<(), &'static str> {
    if m.is_finite()
        && m > 0.0
        && angle > 0.0
        && angle < FRAC_PI_2
        && backlash.is_finite()
        && backlash >= 0.0
    {
        Ok(())
    } else {
        Err("invalid module, pressure angle or backlash")
    }
}

impl Corner {
    fn new(m: f64, a: f64, backlash: f64) -> Result<Self, &'static str> {
        dimensions(m, a, backlash)?;
        let (s, c) = a.sin_cos();
        let land = FRAC_PI_4 - 1.25 * a.tan();
        if land <= 0.0 {
            return Err("the pressure angle leaves no room for a rack corner");
        }
        let radius = if (a - 20f64.to_radians()).abs() < 1e-14 {
            0.38 * m
        } else {
            m * 0.38_f64.min(0.25_f64.min(land * c) / (1.0 - s))
        };
        let depth = 1.25 * m - radius;
        let along = FRAC_PI_4 * m - backlash / 2.0 + depth * a.tan() + radius / c;
        Ok(Self {
            along,
            depth,
            radius,
        })
    }

    fn has_land(self, module: f64) -> bool {
        FRAC_PI_2 * module - self.along > 1e-10 * module
    }

    /// The pitch point, cutter centre and contact are collinear. In the
    /// rack frame the centre is (-depth, -depth cot β) from the pitch point.
    fn contact(self, pitch: f64, beta: f64) -> Sample {
        let travel = self.depth / beta.tan();
        let angle = (self.along + travel) / pitch;
        let (s, c) = beta.sin_cos();
        let p = (
            pitch - self.depth - self.radius * s,
            -travel - self.radius * c,
        );
        Sample {
            point: turn(p, angle),
            tangent: polar(-1.0, angle - beta),
        }
    }
}

/// Positive-Y side, from the outside of the wheel or opening inwards.
fn unwound(g: GearTeeth, t: f64) -> Sample {
    let base = g.radii().base;
    let at_base = g.half_at_base();
    Sample {
        point: super::involute_point(base, at_base, -t),
        tangent: polar(-1.0, at_base - t),
    }
}

/// Positive-Y flank of an external gear. Each piece runs from 0 to 1,
/// from the tip towards the middle of the space. At an undercut the
/// involute and trochoid give their own one-sided tangents.
pub struct Flank {
    gear: GearTeeth,
    corner: Corner,
    tip: f64,
    join: f64,
    beta: f64,
}

impl Flank {
    pub fn new(gear: GearTeeth) -> Result<Self, &'static str> {
        if gear.ring || gear.teeth < 3 || f64::from(gear.teeth) > MOST_TEETH {
            return Err("expected an external gear with a supported tooth count");
        }
        let a = gear.pressure_angle;
        let corner = Corner::new(gear.module, a, gear.backlash)?;
        let r = gear.radii();
        let tip = roll_angle(r.base, r.addendum);
        if unwound(gear, tip).point.1 <= 0.0 {
            return Err("the involute flanks meet before the tip");
        }
        let depth = corner.depth + corner.radius * a.sin();
        let mut join = a.tan() - depth / (r.base * a.sin());
        let mut beta = a;
        if join < 0.0 {
            // The rack line has rolled past the base. Keep the intersection
            // with the outward branch, comparing both at the same radius.
            let (mut lo, mut hi) = (a, FRAC_PI_2);
            for _ in 0..60 {
                let b = (lo + hi) / 2.0;
                let (x, y) = corner.contact(r.pitch, b).point;
                let radius = x.hypot(y);
                let t = roll_angle(r.base, radius);
                if radius > r.base && y.atan2(x) > gear.half_at_base() - t + t.atan() {
                    lo = b;
                } else {
                    hi = b;
                }
            }
            beta = lo;
            let (x, y) = corner.contact(r.pitch, beta).point;
            join = roll_angle(r.base, x.hypot(y));
        }
        if !(join >= 0.0 && join < tip && tip.is_finite()) {
            return Err("no involute remains above the rack cut");
        }
        Ok(Self {
            gear,
            corner,
            tip,
            join,
            beta,
        })
    }

    pub fn undercut(&self) -> bool {
        self.beta > self.gear.pressure_angle
    }

    pub fn involute(&self, u: f64) -> Sample {
        unwound(self.gear, self.tip + u * (self.join - self.tip))
    }

    pub fn trochoid(&self, u: f64) -> Sample {
        self.corner.contact(
            self.gear.radii().pitch,
            self.beta + u * (FRAC_PI_2 - self.beta),
        )
    }

    pub fn root(&self, u: f64) -> Sample {
        let r = self.gear.radii();
        let start = self.corner.along / r.pitch;
        circle(
            r.dedendum,
            start + u * (PI / f64::from(self.gear.teeth) - start),
        )
    }
}

fn fitted(at: impl Fn(f64) -> Sample, module: f64) -> Result<Vec<fit::Cubic>, &'static str> {
    let tolerance = 0.00047 * module;
    let whole = fit::cubic(&at, 0.0, 1.0);
    if whole.error < tolerance {
        return Ok(vec![whole]);
    }
    for split in [0.5, 0.375, 0.25, 0.625, 0.75, 0.1875, 0.3125] {
        let a = fit::cubic(&at, 0.0, split);
        let b = fit::cubic(&at, split, 1.0);
        if a.error.max(b.error) < tolerance {
            return Ok(vec![a, b]);
        }
    }
    Err("two cubics cannot follow this curve within the flank tolerance")
}

/// Add a positive-Y side drawn from outside in as an outward flank below +X.
fn outward(side: &mut Vec<LoopVertex>, curves: &[fit::Cubic]) {
    for curve in curves.iter().rev() {
        let [_, p, q, end] = curve.poles;
        side.push(LoopVertex {
            at: mirror(end),
            edge: Edge::Cubic {
                first: mirror(q),
                second: mirror(p),
            },
        });
    }
}

/// A ring fillet lies in a circle of radius at most 0.1 m tangent
/// internally to the root circle and tangent to the involute.
fn ring_section(g: GearTeeth) -> Result<Area, &'static str> {
    let r = g.radii();
    let inner = roll_angle(r.base, r.addendum);
    let mut radius = 0.1 * g.module;
    for _ in 0..24 {
        let outer = r.dedendum - radius;
        let t = roll_angle(r.base, outer);
        let join = t + radius / r.base;
        let centre_angle = g.half_at_base() - join + t.atan();
        if centre_angle <= 0.0 {
            radius *= 0.5;
            continue;
        }
        let centre = polar(outer, centre_angle);
        let start = polar(r.dedendum, centre_angle);
        let normal = g.half_at_base() - join + FRAC_PI_2;
        let mid = polar(radius, 0.5 * (centre_angle + normal));
        let curves = fitted(|u| unwound(g, join + u * (inner - join)), g.module)?;
        let mut flank = Vec::new();
        outward(&mut flank, &curves);
        flank.push(LoopVertex {
            at: mirror(unwound(g, join).point),
            edge: Edge::Arc {
                through: mirror((centre.0 + mid.0, centre.1 + mid.1)),
            },
        });
        return Ok(super::tooth_section(
            g.teeth,
            &flank,
            mirror(start),
            r.dedendum,
            Some(r.addendum),
        ));
    }
    Err("no room for the ring root fillet")
}

/// Closed CCW section. For an internal gear this is the opening.
pub fn section(g: GearTeeth) -> Result<Area, &'static str> {
    if g.ring {
        dimensions(g.module, g.pressure_angle, g.backlash)?;
        if g.teeth < 3 || f64::from(g.teeth) > MOST_TEETH {
            return Err("unsupported ring tooth count");
        }
        return ring_section(g);
    }
    let f = Flank::new(g)?;
    let inv = fitted(|u| f.involute(u), g.module)?;
    let root = fitted(|u| f.trochoid(u), g.module)?;
    if inv.len() + root.len() > 3 {
        return Err("the flank needs more than three curves");
    }
    let mut flank = Vec::new();
    outward(&mut flank, &root);
    outward(&mut flank, &inv);
    let r = g.radii();
    Ok(super::tooth_section(
        g.teeth,
        &flank,
        mirror(f.involute(0.0).point),
        r.addendum,
        f.corner.has_land(g.module).then_some(r.dedendum),
    ))
}

/// One rack pitch. X follows the pitch line, Y points out of the rack.
/// The backing extends `backing` mm below the root.
pub fn rack_section(m: f64, angle: f64, backlash: f64, backing: f64) -> Result<Area, &'static str> {
    let corner = Corner::new(m, angle, backlash)?;
    let tip = FRAC_PI_4 * m - backlash / 2.0 - m * angle.tan();
    if !(tip > 0.0 && backing > 0.0 && backing.is_finite()) {
        return Err("a rack needs a tip and positive backing thickness");
    }
    let at = |a: f64| {
        let (s, c) = a.sin_cos();
        (
            corner.along - corner.radius * c,
            -corner.depth - corner.radius * s,
        )
    };
    let (x, y) = at(angle);
    let (u, v) = at((angle + FRAC_PI_2) / 2.0);
    let half = FRAC_PI_2 * m;
    let root = -1.25 * m;
    let mut vertices = Vec::new();
    let mut add = |at, edge| vertices.push(LoopVertex { at, edge });
    add((-half, root - backing), Edge::Line);
    add((half, root - backing), Edge::Line);
    let flat = corner.has_land(m);
    if flat {
        add((half, root), Edge::Line);
    }
    add((corner.along, root), Edge::Arc { through: (u, v) });
    add((x, y), Edge::Line);
    add((tip, m), Edge::Line);
    add((-tip, m), Edge::Line);
    add((-x, y), Edge::Arc { through: (-u, v) });
    add((-corner.along, root), Edge::Line);
    if flat {
        add((-half, root), Edge::Line);
    }
    Ok(Area {
        outer: Loop { vertices },
        holes: Vec::new(),
    })
}

/// The ring face, with its opening clockwise.
pub(crate) fn with_rim(profile: Area, diameter: f64) -> Area {
    let r = diameter * 0.5;
    let vertices = [r, -r].map(|x| LoopVertex {
        at: (x, 0.0),
        edge: Edge::Arc { through: (0.0, x) },
    });
    Area {
        outer: Loop {
            vertices: vertices.into(),
        },
        holes: vec![profile.outer.mapped(mirror)],
    }
}
