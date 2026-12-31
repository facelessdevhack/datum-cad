//! A gear between two others: a planet between a sun and a ring gear, or the two halves of a herringbone gear.
//!
//! A part that meshes twice, with gears on one axis, has to be turned so that both its gears stand in the gaps of their
//! mates. Each mesh leaves it some angles: one, a little play to both sides, and that again every tooth.

use super::{GearDrive, ON_GEAR_MM};
use crate::assembly::Transform;
use crate::collide::{cross, dot, sub};
use crate::mechanism::gears::gcd;
use std::f64::consts::TAU;

/// A `gear_drive` whose gears mesh but for their phase.
#[derive(Clone, Copy)]
pub(crate) struct Meshing<'a> {
    pub(crate) drive: &'a GearDrive,
    pub(crate) members: [usize; 2],
    /// The frames of the gears in the world.
    pub(crate) frames: [Transform; 2],
}

/// The turns of a part (rad, about an axis `up`) that put one gear of it into its mate.
struct Fits {
    middle: f64,
    /// To either side of it.
    loose: f64,
    teeth: u32,
    /// The teeth of the mate for one of this gear, negative for a ring gear on either side.
    ratio: f64,
    /// Where the gear rolls on its mate (mm).
    radius: f64,
}

impl Meshing<'_> {
    /// For gear `side`, turned about `up`.
    fn fits(&self, side: usize, up: [f64; 3]) -> Fits {
        let sits = self.drive.geometry(&self.frames);
        let radius = self.drive.working_radius(side, sits.distance);
        let [own, mate] = [side, 1 - side].map(|k| self.drive.gears[k].count());
        // (Of the first gear about its own +Z: as much the other way round as the second one, tooth for tooth.)
        let turned = match dot(self.frames[0].z_axis(), self.frames[1].z_axis()) < 0.0 {
            true => -1.0,
            false => 1.0,
        };
        let middle = match side {
            1 => sits.repair,
            _ => sits.repair * turned * mate / own,
        };
        Fits {
            middle: middle * dot(self.frames[side].z_axis(), up).signum(),
            loose: (0.5 * sits.play.max(0.0) + ON_GEAR_MM) / radius,
            teeth: self.drive.gears[side].teeth,
            ratio: mate / own,
            radius,
        }
    }
}

/// Whether two axes are one line, to [`ON_GEAR_MM`] over the reach of a gear of `reach` mm.
fn on_one_axis(a: &Transform, b: &Transform, reach: f64) -> bool {
    let axis = a.z_axis();
    let [tilt, off] = [b.z_axis(), sub(b.trans, a.trans)].map(|d| {
        let c = cross(axis, d);
        dot(c, c).sqrt()
    });
    tilt * reach + off <= 2.0 * ON_GEAR_MM
}

/// `x` to the nearest multiple of `p`.
fn wrap(x: f64, p: f64) -> f64 {
    x - p * (x / p).round()
}

/// What keeps a part from meshing with both its mates: after "`gear_drive`: ". `None`: it does not mesh twice with gears
/// on one axis.
pub(crate) fn between(first: &Meshing, second: &Meshing) -> Option<String> {
    // (On crossed shafts each mesh is told by itself.)
    if [first, second].iter().any(|m| m.drive.crosses(&m.frames)) {
        return None;
    }
    let sides = [1, 0].into_iter().flat_map(|i| [(i, 1), (i, 0)]);
    let (i, j) = sides.into_iter().find(|&(i, j)| {
        let on = |own: usize, other: usize| (&first.frames[own], &second.frames[other]);
        let reach = first.drive.gears[0]
            .reach()
            .max(first.drive.gears[1].reach());
        let one = |(a, b): (&Transform, &Transform)| on_one_axis(a, b, reach);
        first.members[i] == second.members[j] && one(on(i, j)) && one(on(1 - i, 1 - j))
    })?;
    let up = first.frames[i].z_axis();
    let (a, b) = (first.fits(i, up), second.fits(j, up));
    let common = gcd(a.teeth.into(), b.teeth.into()) as f64;
    // Turned by whole teeth of either gear the two angles meet again so often.
    let every = TAU * common / (f64::from(a.teeth) * f64::from(b.teeth));
    let apart = wrap(a.middle - b.middle, every);
    let least = a.radius.min(b.radius);
    if apart.abs() <= a.loose + b.loose {
        let step = |k: u32| TAU * f64::from(k) / f64::from(a.teeth);
        let turns = (0..a.teeth).filter_map(|k| {
            let turn = wrap(a.middle + step(k), TAU);
            let off = wrap(turn - b.middle, TAU / f64::from(b.teeth));
            // (The middle of what both leave.)
            let lo = (-a.loose).max(-off - b.loose);
            let hi = a.loose.min(b.loose - off);
            (lo <= hi).then_some(turn + 0.5 * (lo + hi))
        });
        let turn = turns.min_by(|x, y| x.abs().total_cmp(&y.abs()))?;
        return Some(format!(
            "this part meshes twice, here and in the other `gear_drive`, and one of the two finds a tooth on a tooth. Turn \
             the part by {:.4}° about the axis of its gear here: then both stand in the gaps of their mates",
            turn.to_degrees()
        ));
    }
    let off = format!(
        "this part meshes twice, here and in the other `gear_drive`, and no turn of it fits both: turned to stand in the \
         gaps of the one it is at least {:.4}mm off those of the other one, and the play of both leaves {:.4}mm",
        apart.abs() * least,
        (a.loose + b.loose) * least
    );
    let slope = a.ratio - b.ratio;
    if slope.abs() < 1e-9 {
        return Some(format!(
            "{off}. Turn one of its two gears against the other one: that of the other `gear_drive` by {:.4}° about the \
             axis of the one here",
            (-apart).to_degrees()
        ));
    }
    // Carried round the mates by an angle (about their axis), the part fits the one at `ratio` times as much more.
    let round = first.frames[1 - i].z_axis();
    let slope = slope * dot(round, up).signum();
    let places = [apart, apart - every * apart.signum()].map(|x| (-x / slope).to_degrees());
    Some(format!(
        "{off}. It can stand every {:.4}° round the axis of its mates: carry it on by {:.4}° or by {:.4}° (about the `+Z` of \
         its mate here), or turn one of the mates",
        (every / slope.abs()).to_degrees(),
        places[0],
        places[1]
    ))
}
