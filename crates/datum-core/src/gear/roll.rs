//! Whether two gears on parallel shafts turn each other without digging in, tried with their drawn outlines: a ring
//! gear with too few teeth more than the gear in it, whose tips meet beside the mesh, or a small pinion whose roots lie
//! where the tips of a wheel go.

use super::{GearRadii, GearTeeth};
use std::f64::consts::{PI, TAU};

/// How many places of one tooth pitch are tried.
const PLACES: u32 = 64;

/// The deepest place that [`dig`] found.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Dig {
    /// How deep (mm) a corner of one outline lies in the other one.
    pub depth: f64,
    /// How far (rad) the first gear has turned there from where one of its teeth stands in the middle of a space of the
    /// second one on the line between the axes.
    pub turn: f64,
}

impl Dig {
    /// The depth (mm) up to which two gears roll freely: the largest deviation that datum accepts in a shape.
    pub const FREE_MM: f64 = 1e-3;

    /// Whether the two gears roll freely.
    pub fn is_free(&self) -> bool {
        self.depth <= Dig::FREE_MM
    }
}

/// How deep the teeth of `a` and `b` go into each other when their axes stand `distance` (mm) apart and they roll by
/// one tooth pitch, the play in equal parts on both flanks. Their sections are looked at, not their width. `None`: two
/// ring gears, or no distance.
pub fn dig(a: &GearTeeth, b: &GearTeeth, distance: f64) -> Option<Dig> {
    dig_with_tips([a, b], [a, b].map(|g| g.radii().addendum), distance)
}

/// [`dig`] of gears whose tips were turned to the radii `tips` (mm).
pub fn dig_with_tips([a, b]: [&GearTeeth; 2], tips: [f64; 2], distance: f64) -> Option<Dig> {
    if (a.ring && b.ring)
        || !(distance.is_finite() && distance >= 0.0)
        || a.teeth == 0
        || b.teeth == 0
    {
        return None;
    }
    // The gear (never a ring) at `(distance, 0)`, its mate round the origin.
    let (gear, mate) = if a.ring { (b, a) } else { (a, b) };
    let own = usize::from(a.ring);
    let [gear_side, mate_side] = [Side::new(gear, tips[own]), Side::new(mate, tips[1 - own])];
    let ratio = f64::from(gear.teeth) / f64::from(mate.teeth);
    // In a ring a tooth and a space face away from the ring's axis, and both turn the same way. Outside a tooth of the
    // gear faces its mate, which has a space there and turns the other way.
    let (gear_from, mate_from, sense) = if mate.ring {
        (0.0, 0.0, 1.0)
    } else {
        (PI, PI / f64::from(mate.teeth), -1.0)
    };
    let mut worst = Dig {
        depth: 0.0,
        turn: 0.0,
    };
    for place in 0..PLACES {
        let turn = TAU / f64::from(gear.teeth) * f64::from(place) / f64::from(PLACES);
        let gear_at = Pose {
            x: distance,
            turn: gear_from + turn,
        };
        let mate_at = Pose {
            x: 0.0,
            turn: mate_from + sense * ratio * turn,
        };
        let depth = gear_side
            .deepest_in(gear_at, &mate_side, mate_at)
            .max(mate_side.deepest_in(mate_at, &gear_side, gear_at));
        if depth > worst.depth {
            let turn = if a.ring { ratio * turn } else { turn };
            worst = Dig { depth, turn };
        }
    }
    Some(worst)
}

/// Where a gear stands: its axis at `(x, 0)`, turned by `turn` (rad).
#[derive(Clone, Copy)]
struct Pose {
    x: f64,
    turn: f64,
}

/// One gear with its outline (of a ring the opening).
struct Side {
    outline: Vec<(f64, f64)>,
    radii: GearRadii,
    teeth: f64,
    ring: bool,
}

impl Side {
    fn new(gear: &GearTeeth, tip: f64) -> Side {
        let mut radii = gear.radii();
        let mut outline = gear.outline();
        // (Of teeth as they are drawn nothing is touched, the flats of a ring's tips are not moved either.)
        if (tip - radii.addendum).abs() > 1e-6 {
            radii.addendum = tip;
            for p in &mut outline {
                let r = p.0.hypot(p.1);
                if (r > tip) != gear.ring {
                    *p = (p.0 * tip / r, p.1 * tip / r);
                }
            }
        }
        Side {
            outline,
            radii,
            teeth: f64::from(gear.teeth),
            ring: gear.ring,
        }
    }

    /// Whether a point this far from the axis lies in the metal of every place round it, or of none.
    fn plain(&self, radius: f64) -> Option<bool> {
        // (The flats of the arcs lie this little beside them.)
        let beside = 1e-2 * (self.radii.addendum - self.radii.dedendum).abs();
        let (inner, outer) = match self.ring {
            true => (self.radii.addendum, self.radii.dedendum),
            false => (self.radii.dedendum, self.radii.addendum),
        };
        if radius < inner - beside {
            Some(!self.ring)
        } else if radius > outer + beside {
            Some(self.ring)
        } else {
            None
        }
    }

    /// The corners of the outline between the middles of the spaces beside the tooth (in a ring: the space) that points
    /// closest to `angle` (rad), closed by those middles.
    fn beside(&self, angle: f64) -> impl Iterator<Item = [(f64, f64); 2]> + '_ {
        let teeth = self.teeth as usize;
        let each = self.outline.len() / teeth;
        let nearest = (angle / TAU * self.teeth).round().rem_euclid(self.teeth) as usize;
        let from = (nearest + teeth - 1) * each;
        let corner = move |k: usize| self.outline[(from + k) % self.outline.len()];
        (0..teeth.min(3) * each).map(move |k| [corner(k), corner(k + 1)])
    }

    /// How deep (mm) the point `p` in this gear's own frame lies in its metal; 0 outside.
    fn depth_of(&self, p: (f64, f64)) -> f64 {
        let radius = p.0.hypot(p.1);
        let edges = || self.beside(p.1.atan2(p.0));
        let in_metal = self.plain(radius).unwrap_or_else(|| {
            // Whether the line from the axis to the point crosses the outline an even number of times: the axis lies
            // inside the outline.
            let crossings = edges().filter(|&[a, b]| {
                let (at_a, at_b) = (cross(p, a), cross(p, b));
                if (at_a > 0.0) == (at_b > 0.0) {
                    return false;
                }
                let t = at_a / (at_a - at_b);
                let hit = (a.0 + t * (b.0 - a.0), a.1 + t * (b.1 - a.1));
                let along = (hit.0 * p.0 + hit.1 * p.1) / radius;
                along > 0.0 && along < radius
            });
            (crossings.count() % 2 == 0) != self.ring
        });
        if !in_metal {
            return 0.0;
        }
        edges()
            .map(|[a, b]| to_segment(p, a, b))
            .fold(f64::INFINITY, f64::min)
    }

    /// How deep the deepest corner of this gear's outline, standing `at`, lies in the metal of `other`.
    fn deepest_in(&self, at: Pose, other: &Side, other_at: Pose) -> f64 {
        let (sin, cos) = (at.turn - other_at.turn).sin_cos();
        let (os, oc) = other_at.turn.sin_cos();
        let dx = at.x - other_at.x;
        let shift = (oc * dx, -os * dx);
        self.outline
            .iter()
            .map(|&(x, y)| (cos * x - sin * y + shift.0, sin * x + cos * y + shift.1))
            .filter(|p| other.plain(p.0.hypot(p.1)) != Some(false))
            .map(|p| other.depth_of(p))
            .fold(0.0, f64::max)
    }
}

fn cross(a: (f64, f64), b: (f64, f64)) -> f64 {
    a.0 * b.1 - a.1 * b.0
}

fn to_segment(p: (f64, f64), a: (f64, f64), b: (f64, f64)) -> f64 {
    let (dx, dy) = (b.0 - a.0, b.1 - a.1);
    let (px, py) = (p.0 - a.0, p.1 - a.1);
    let t = ((px * dx + py * dy) / (dx * dx + dy * dy).max(f64::MIN_POSITIVE)).clamp(0.0, 1.0);
    (px - t * dx).hypot(py - t * dy)
}

#[cfg(test)]
mod tests;
