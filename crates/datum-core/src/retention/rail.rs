//! What holds the carriage of a `rail`, read on the finished bodies alone: how far its play lets it
//! move and turn across its way ([`super::kept`]), and what is in the way of all of that.

use super::everywhere::{self, Everywhere, Gap, Slide, Source};
use super::plan_view::{self, Extent};
use crate::assembly::Transform;
use crate::geom::GeometryBackend;
use std::f64::consts::PI;

/// How many steps a unit of a direction has: what is less comes from the way a locator is turned.
const STEPS: f64 = 1e12;

/// The slide of a `rail`'s claimant.
pub(super) struct Carriage<'a> {
    /// The connector's part that slides, and the other one.
    pub parts: (usize, usize),
    /// Everything that slides with it, and everything fixed to the other one.
    pub bodies: (&'a [usize], &'a [usize]),
    /// What of that may stop it, the first to be named first.
    pub stops: &'a [usize],
    /// The unit direction it slides in.
    pub d: [f64; 3],
    /// Where it runs into something as it is drawn, and how far it slides at most (mm).
    pub from: f64,
    pub to: f64,
}

/// What holds it.
#[derive(Clone, Debug, PartialEq)]
pub(super) enum Held {
    /// These parts, after so much (mm), wherever its play lets it be.
    By(Vec<usize>, f64),
    /// It may pass them there: how.
    Passes(Gap),
    /// Its guide holds it over so much of its way (mm) only, and what it meets lies past that.
    Ends(f64),
    /// Its guide holds it to the side, but leaves it free to turn, and turned it may pass.
    Turns,
    /// How far its guide lets it move and turn is not shown.
    Unknown,
}

/// What holds the `carriage`; `wide`: its guide is read over all that is fixed to the two parts, else
/// on those two alone. `about`: the frame whose `z` axis it turns about, where a pin in a bore is known;
/// else the middle of its guide.
pub(super) fn held(
    source: &mut Source<impl GeometryBackend>,
    carriage: &Carriage,
    wide: bool,
    about: Option<Transform>,
) -> Held {
    let ((own, other), (part, partner)) = (carriage.bodies, carriage.parts);
    let only = |of: &[usize], m: usize| -> Vec<usize> {
        let of = of.iter().copied();
        of.filter(|&n| wide || n == m).collect()
    };
    let guided = (only(own, part), only(other, partner));
    let guided: (&[usize], &[usize]) = (&guided.0, &guided.1);
    let middle = || across(source, carriage.parts, guided, carriage.d);
    let Some(frame) = about.or_else(middle) else {
        return Held::Unknown;
    };
    let slide = Slide {
        rod: None,
        frame: &frame,
        hub: true,
        moving: carriage.bodies.0,
        stops: carriage.stops,
        d: carriage.d,
    };
    let mut all = Everywhere::new(slide, Vec::new(), carriage.to);
    let Some((turn, over)) = all.keep(source, guided, carriage.from) else {
        return Held::Unknown;
    };
    match all.wall(source, carriage.from) {
        Ok((by, at)) => Held::By(by, at),
        Err(_) if turn >= PI => Held::Turns,
        Err(Gap::Open) if over < carriage.from => Held::Ends(over),
        Err(gap) => Held::Passes(gap),
    }
}

/// The unit direction `d` without what the round-off of its locator adds to it.
pub(super) fn direction(d: [f64; 3]) -> [f64; 3] {
    let d = d.map(|v| (v * STEPS).round() / STEPS + 0.0);
    let long = (d[0] * d[0] + d[1] * d[1] + d[2] * d[2]).sqrt();
    d.map(|v| v / long)
}

/// The frame a carriage is read in: `+Z` along its way `d`, the same for either direction, in the
/// middle of where the parts `guided` of both bodies lie close to each other across it. The locators
/// have no say in it.
fn across(
    source: &mut Source<impl GeometryBackend>,
    parts: (usize, usize),
    guided: (&[usize], &[usize]),
    d: [f64; 3],
) -> Option<Transform> {
    let first = d.into_iter().find(|v| *v != 0.0)?;
    let z = d.map(|v| v * first.signum());
    let least = (0..3).fold(0, |m, i| if z[i].abs() < z[m].abs() { i } else { m });
    let (i, j) = ((least + 1) % 3, (least + 2) % 3);
    let long = z[i].hypot(z[j]);
    let mut x = [0.0; 3];
    (x[i], x[j]) = (-z[j] / long, z[i] / long);
    let y = [
        z[1] * x[2] - z[2] * x[1],
        z[2] * x[0] - z[0] * x[2],
        z[0] * x[1] - z[1] * x[0],
    ];
    let mut frame = Transform {
        rot: std::array::from_fn(|r| [x[r], y[r], z[r]]),
        trans: [0.0; 3],
    };
    let home = frame.inverse();
    let plan = |m: usize| {
        let b = source.scene.bboxes.get(m).copied().flatten()?;
        Some(Extent::of(&b, &home).plan)
    };
    let [a, b] = plan(parts.0)?.middle(&plan(parts.1)?);
    frame.trans = frame.apply([a, b, 0.0]).map(plan_view::steady);
    let [a, b] = everywhere::close(source, &frame, guided)?;
    frame.trans = frame.apply([a, b, 0.0]).map(plan_view::steady);
    Some(frame)
}
