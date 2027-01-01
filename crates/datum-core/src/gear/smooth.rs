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

/// Half the gap between rack teeth at the pitch line (mm).
pub(crate) fn rack_half_gap(m: f64, backlash: f64) -> f64 {
    FRAC_PI_4 * m + 0.5 * backlash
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
        // Backlash translates a cutting flank without changing its
        // radius. The finished land gains half the backlash per side.
        let land = rack_half_gap(1.0, 0.0) - 1.25 * a.tan();
        let radius = if (a - 20f64.to_radians()).abs() < 1e-14 {
            0.38 * m
        } else {
            m * 0.38_f64.min(0.25_f64.min(land.max(0.0) * c) / (1.0 - s))
        };
        let depth = 1.25 * m - radius;
        let along = FRAC_PI_4 * m - backlash / 2.0 + depth * a.tan() + radius / c;
        Ok(Self {
            along,
            depth,
            radius,
        })
    }

    /// The point of the rack corner on the +X side of a tooth, angle from horizontal.
    fn rack(self, a: f64) -> Point {
        let (s, c) = a.sin_cos();
        (self.along - self.radius * c, -self.depth - self.radius * s)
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
        let mut corner = Corner::new(gear.module, a, gear.backlash)?;
        let r = gear.radii();
        let tip = roll_angle(r.base, r.addendum);
        if unwound(gear, tip).point.1 <= 0.0 {
            return Err("the involute flanks meet before the tip");
        }
        let depth = corner.depth + corner.radius * a.sin();
        let mut join = a.tan() - depth / (r.base * a.sin());
        let mut beta = a;
        if corner.radius == 0.0 {
            // At a sharp root the involute must itself reach the land.
            if r.dedendum < r.base {
                return Err(
                    "the pressure angle leaves no room for a rack corner below the base circle",
                );
            }
            join = roll_angle(r.base, r.dedendum);
            corner.along = gear.half_at(r.dedendum) * r.pitch;
            if !corner.has_land(gear.module) {
                return Err("the teeth overlap at their roots at this pressure angle");
            }
        } else if join < 0.0 {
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
        if self.corner.radius == 0.0 {
            return self.involute(1.0);
        }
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

fn fitted(
    at: impl Fn(f64) -> Sample,
    tolerance: f64,
    side: f64,
) -> Result<Vec<fit::Cubic>, &'static str> {
    let whole = fit::cubic(&at, 0.0, 1.0, side, fit::Step::Direct);
    if whole.error < tolerance {
        return Ok(vec![whole]);
    }
    // Shorten the worse-fitting piece. If the two tangent handles
    // settle in a local minimum, restart with half their length.
    for (step, attempts) in [
        (fit::Step::Direct, 1),
        (fit::Step::Damped(1.0), 8),
        (fit::Step::Damped(0.5), 8),
    ] {
        let (mut lo, mut hi) = (0.0, 1.0);
        for _ in 0..attempts {
            let split = (lo + hi) * 0.5;
            let a = fit::cubic(&at, 0.0, split, side, step);
            let b = fit::cubic(&at, split, 1.0, side, step);
            if a.error.max(b.error) < tolerance {
                return Ok(vec![a, b]);
            }
            if a.error > b.error {
                hi = split;
            } else {
                lo = split;
            }
        }
    }
    Err("could not fit the tooth flank within tolerance with two cubic curves")
}

/// Normal distance from an involute to one rotated by δ is base · δ.
/// Turn the fitted flank, including its fillet, by the allowance for
/// material standing proud. A ring opening takes the opposite turn.
fn relief(curves: &[fit::Cubic], base: f64) -> f64 {
    curves.iter().map(|c| c.relief).fold(0.0, f64::max) * 1.01 / base
}

fn placed(mut flank: Vec<LoopVertex>, tip: Point, turn_by: f64) -> (Vec<LoopVertex>, Point) {
    let move_point = |p| turn(p, turn_by);
    for v in &mut flank {
        v.at = move_point(v.at);
        v.edge = v.edge.map(move_point);
    }
    (flank, move_point(tip))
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

/// Depth of the end of the rack's straight edge below pitch (mm).
pub(crate) fn rack_depth(module: f64, angle: f64) -> f64 {
    Corner::new(module, angle, 0.0).map_or(module, |c| c.depth + c.radius * angle.sin())
}

struct Fillet {
    join: f64,
    start: Point,
    through: Point,
}

fn ring_fillet(g: GearTeeth) -> Result<Fillet, &'static str> {
    let r = g.radii();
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
        return Ok(Fillet {
            join,
            start,
            through: (centre.0 + mid.0, centre.1 + mid.1),
        });
    }
    Err("no room for the ring root fillet")
}

pub(super) fn involute_reach(g: GearTeeth) -> Result<[f64; 2], &'static str> {
    let r = g.radii();
    let join = if g.ring {
        ring_fillet(g)?.join
    } else {
        Flank::new(g)?.join
    };
    let radius = r.base * join.hypot(1.0);
    Ok(if g.ring {
        [r.addendum, radius]
    } else {
        [radius, r.addendum]
    })
}

fn ring_section(g: GearTeeth) -> Result<Area, &'static str> {
    let r = g.radii();
    let inner = roll_angle(r.base, r.addendum);
    let Fillet {
        join,
        start,
        through,
    } = ring_fillet(g)?;
    let curves = fitted(
        |u| unwound(g, join + u * (inner - join)),
        0.0002 * g.module,
        -1.0,
    )?;
    let mut flank = Vec::new();
    outward(&mut flank, &curves);
    flank.push(LoopVertex {
        at: mirror(unwound(g, join).point),
        edge: Edge::Arc {
            through: mirror(through),
        },
    });
    let (flank, tip) = placed(flank, mirror(start), -relief(&curves, r.base));
    Ok(super::tooth_section(
        g.teeth,
        &flank,
        tip,
        r.dedendum,
        Some(r.addendum),
    ))
}

/// Points of the built section for the rolling test. Each tooth starts in
/// the middle of its preceding gap. Only the curves are sent to the kernel.
pub(super) fn samples(g: GearTeeth) -> Result<Vec<Point>, &'static str> {
    let section = section(g)?;
    let land = matches!(
        section.outer.vertices.last().map(|v| v.edge),
        Some(Edge::Arc { .. })
    );
    let mut points = Vec::new();
    for (p, e, q) in section.outer.edges() {
        let steps = match e {
            Edge::Arc { .. } => 12,
            _ => 24,
        };
        let curve = crate::text::Curve::new(p, e, q);
        points.extend((0..steps).map(|k| curve.at(f64::from(k) / f64::from(steps))));
    }
    if land {
        points.rotate_right(6);
    }
    Ok(points)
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
    let r = g.radii();
    let inv = fitted(
        |u| f.involute(u),
        0.00048 * g.module / (1.0 + 1.01 * r.addendum / r.base),
        1.0,
    )?;
    let inset = relief(&inv, r.base);
    let allowance = 0.00048 * g.module - inset * r.addendum;
    let root = if f.corner.radius > 0.0 {
        fitted(|u| f.trochoid(u), allowance, 0.0)?
    } else {
        Vec::new()
    };
    if inv.len() + root.len() > 3 {
        return Err("the flank needs more than three curves");
    }
    let mut flank = Vec::new();
    outward(&mut flank, &root);
    outward(&mut flank, &inv);
    let (flank, tip) = placed(flank, mirror(f.involute(0.0).point), inset);
    Ok(super::tooth_section(
        g.teeth,
        &flank,
        tip,
        r.addendum,
        (f.corner.has_land(g.module) || inset * r.dedendum > 1e-6).then_some(r.dedendum),
    ))
}

/// Section on the plane z = 1 mm. The small and large ends lie
/// on rays from the apex through the same points of this section.
pub(super) fn bevel_section(g: super::bevel::BevelGear, height: f64) -> Result<Area, &'static str> {
    let c = g.cones();
    let curves = fitted(|u| g.at(u), 0.0004 * g.module / height, 0.0)
        .map_err(|_| "could not fit the bevel gear flank within tolerance with two cubic curves")?;
    let mut flank = Vec::new();
    if c.dedendum < c.base {
        flank.push(LoopVertex {
            at: polar(c.dedendum.tan(), -g.half_tooth(c.base)),
            edge: Edge::Line,
        });
    }
    outward(&mut flank, &curves);
    Ok(super::tooth_section(
        g.teeth,
        &flank,
        mirror(g.at(0.0).point),
        c.addendum.tan(),
        Some(c.dedendum.tan()),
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
    let (x, y) = corner.rack(angle);
    let (u, v) = corner.rack((angle + FRAC_PI_2) / 2.0);
    let half = FRAC_PI_2 * m;
    let root = -1.25 * m;
    let mut vertices = Vec::new();
    let mut add = |at, edge| vertices.push(LoopVertex { at, edge });
    add((-half, root - backing), Edge::Line);
    add((half, root - backing), Edge::Line);
    if corner.along > half + 1e-10 * m {
        return Err("the flanks meet before the rack root");
    }
    let flat = corner.has_land(m);
    if flat {
        add((half, root), Edge::Line);
    }
    if corner.radius > 0.0 {
        add((corner.along, root), Edge::Arc { through: (u, v) });
    }
    add((x, y), Edge::Line);
    add((tip, m), Edge::Line);
    add((-tip, m), Edge::Line);
    if corner.radius > 0.0 {
        add((-x, y), Edge::Arc { through: (-u, v) });
    }
    add((-corner.along, root), Edge::Line);
    if flat {
        add((-half, root), Edge::Line);
    }
    Ok(Area {
        outer: Loop { vertices },
        holes: Vec::new(),
    })
}

/// Gap cutter in the tooth frame. At a loop seam one side can
/// be a vertical cut through the land or through the opposite round.
pub(crate) fn rack_gap(
    m: f64,
    angle: f64,
    backlash: f64,
    [left, right, top, before]: [Point; 4],
) -> Result<Vec<crate::geom::OutlinePoint>, &'static str> {
    use crate::geom::OutlinePoint;
    let c = Corner::new(m, angle, backlash)?;
    let half = FRAC_PI_2 * m;
    let land = half - c.along;
    if c.radius == 0.0 {
        if land <= 0.0 {
            return Err("the flanks meet before the rack root");
        }
        return Ok([left, right, top, before]
            .map(|at| OutlinePoint {
                at,
                arc_through: None,
            })
            .into());
    }
    let point = |side: f64, beta: f64| {
        let (x, y) = c.rack(beta);
        (side * (half - x), y)
    };
    let end = |x: f64| ((x - land) / c.radius).clamp(0.0, 1.0).acos();
    let a = end(-right.0);
    let b = end(left.0);
    let left_round = before.0 < left.0;
    let right_round = top.0 > right.0;
    let p = if left_round {
        point(-1.0, a)
    } else {
        (left.0, point(1.0, b).1)
    };
    let q = if right_round {
        point(1.0, b)
    } else {
        (right.0, point(-1.0, a).1)
    };
    let mut outline = Vec::new();
    let mut add = |at, arc_through| outline.push(OutlinePoint { at, arc_through });
    add(before, None);
    if left_round {
        add(point(-1.0, angle), Some(point(-1.0, (a + angle) / 2.0)));
    }
    if q.0 - p.0 > 1e-10 * m {
        add(p, None);
    }
    add(q, right_round.then(|| point(1.0, (b + angle) / 2.0)));
    if right_round {
        add(point(1.0, angle), None);
    }
    add(top, None);
    Ok(outline)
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

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn a_sharp_rack_with_backlash_keeps_its_land() {
        let a = 33_f64.to_radians();
        // Width at the bottom of the gap = pitch/2 + backlash - 2*depth*tan(a).
        let width = FRAC_PI_2 + 0.10 - 2.5 * a.tan();
        assert!((width - 0.0473).abs() < 0.0001);
        let lo = width / 2.0;
        let hi = FRAC_PI_4 + 0.05 + 1.1 * a.tan();
        let ends = [(-lo, -1.25), (lo, -1.25), (hi, 1.1), (-hi, 1.1)];
        let gap = rack_gap(1.0, a, 0.10, ends).expect("gap");
        assert_eq!(gap.len(), 4);
        assert!(gap.iter().all(|p| p.arc_through.is_none()));
        let section = rack_section(1.0, a, 0.10, 1.0).expect("sharp rack");
        assert!(section
            .outer
            .edges()
            .all(|(p, e, q)| p != q && matches!(e, Edge::Line)));
    }

    #[test]
    fn a_failed_fit_names_the_flank_fit() {
        let err = fitted(|t| circle(1.0, t), 0.0, 0.0)
            .err()
            .expect("zero tolerance");
        assert!(err.contains("fit") && err.contains("flank"), "{err}");
    }
}
