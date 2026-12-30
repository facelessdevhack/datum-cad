//! What holds the carriage of a `rail`, read on the finished bodies alone: how far its play lets it
//! move and turn across its way ([`super::kept`]), and what is in the way of all of that.

use super::body::Body;
use super::everywhere::{self, Everywhere, Gap, Slide, Source};
use super::kept::{Proofs, Sought};
use super::plan_view::{self, Extent};
use super::{merge_spans, project, spans_of};
use crate::assembly::Transform;
use crate::geom::GeometryBackend;
use std::cmp::Ordering;
use std::collections::BTreeSet;
use std::f64::consts::PI;

/// How many steps a unit of a direction has: what is less comes from the way a locator is turned.
const STEPS: f64 = 1e12;
/// How near (mm) to a level the end of a stretch of material is on it.
const NEAR_MM: f64 = 0.02;
/// Where (mm) beside a point it is asked for with a ray.
const BESIDE_MM: [[f64; 2]; 2] = [[0.0, 0.0], [3e-3, 2e-3]];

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

/// A box of [`super::kept`]: where it is read, and how large it is.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(super) struct Room {
    /// As [`held`] reads it.
    pub wide: bool,
    pub about: Option<Transform>,
    /// How far (mm) it moves to the side, and how far (rad) it turns.
    pub size: (f64, f64),
}

/// What holds it.
#[derive(Clone, Debug, PartialEq)]
pub(super) enum Held {
    /// These parts, after so much (mm), wherever its play lets it be: it stays in that [`Room`], for which
    /// it takes all of the last ones.
    By(Vec<usize>, f64, Room, Vec<usize>),
    /// It may pass them there: how.
    Passes(Gap),
    /// Its guide holds it over so much of its way (mm) only, and what it meets lies past that.
    Ends(f64),
    /// Its guide holds it to the side, but leaves it free to turn, and turned it may pass.
    Turns,
    /// The same, but it is not seen to turn far ([`held`] never says that).
    Round,
    /// How far its guide lets it move and turn is not shown.
    Unknown,
}

/// What holds the `carriage`; `wide`: its guide is read over all that is fixed to the two parts, else
/// on those two alone. `about`: the frame whose `z` axis it turns about, where a pin in a bore is known;
/// else the middle of its guide.
pub(super) fn held(
    source: &mut Source<impl GeometryBackend>,
    carriage: &Carriage,
    read: (bool, Option<Transform>),
) -> Held {
    let found = in_room(source, carriage, read, Sought::Any);
    let (Held::Turns | Held::Round) = found else {
        return found;
    };
    // (A box in which it may turn round is quick to show, and says nothing of how far it does.)
    match in_room(source, carriage, read, Sought::Bounded) {
        Held::Ends(_) | Held::Unknown if found == Held::Turns => found,
        bounded => bounded,
    }
}

/// How far (rad) the guide of the `carriage` lets it turn over the first `from` mm of its way, if that
/// bounds it at all; and all parts that shows it.
pub(super) fn turn(
    source: &mut Source<impl GeometryBackend>,
    carriage: &Carriage,
    wide: bool,
) -> Option<(f64, Vec<usize>)> {
    match in_room(source, carriage, (wide, None), Sought::Bounded) {
        Held::By(_, _, room, rests) => Some((room.size.1, rests)),
        _ => None,
    }
}

/// [`held`], with the box that is `sought`; without any `stops` the box alone.
fn in_room(
    source: &mut Source<impl GeometryBackend>,
    carriage: &Carriage,
    (wide, about): (bool, Option<Transform>),
    sought: Sought,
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
    let Some((size, over)) = all.keep(source, guided, (carriage.from, sought)) else {
        return Held::Unknown;
    };
    let turn = size.1;
    let wall = match carriage.stops {
        [] if over >= carriage.from => Ok((Vec::new(), carriage.from)),
        _ => all.wall(source, carriage.from),
    };
    match wall {
        Ok((by, at)) => {
            let bodies = (own, [guided.1, carriage.stops].concat());
            let proofs = all.rests_on(at);
            let up = slide.up();
            match exact(source, &frame, (bodies.0, &bodies.1), up, &proofs) {
                Some(over) if over >= at => {
                    let rests = proofs.iter().flat_map(|p| p.1.iter().map(|p| p.member));
                    let rests: BTreeSet<usize> = rests.collect();
                    let room = Room { wide, about, size };
                    Held::By(by, at, room, rests.into_iter().collect())
                }
                Some(over) if over < carriage.from => Held::Ends(over),
                _ => Held::Unknown,
            }
        }
        Err(_) if all.turns_round(carriage.from) => Held::Turns,
        Err(_) if turn >= PI => Held::Round,
        Err(Gap::Open) if over < carriage.from => Held::Ends(over),
        Err(gap) => Held::Passes(gap),
    }
}

/// Whether one box keeps the carriage from what holds it on its way `on` to what holds it on its way
/// `back`, each with the [`Room`] it was found in. It may go back before it comes on: what its guide
/// leaves it there has a say in where it can come on.
pub(super) fn both_ways(
    source: &mut Source<impl GeometryBackend>,
    (on, own): (&Carriage, Room),
    (back, other): (&Carriage, Room),
) -> bool {
    if own == other {
        return true;
    }
    let mut stays = |carriage: &Carriage, room: Room| {
        let sought = Sought::This(room.size.0, room.size.1);
        let found = in_room(source, carriage, (room.wide, room.about), sought);
        matches!(found, Held::By(..))
    };
    if stays(on, other) || stays(back, own) {
        return true;
    }
    let larger = Room {
        size: (own.size.0.max(other.size.0), own.size.1.max(other.size.1)),
        ..own
    };
    let one_frame = own.wide == other.wide && own.about == other.about;
    one_frame && larger != own && larger != other && stays(on, larger) && stays(back, larger)
}

/// Over how much of its way (mm) the material that `proofs` rest on is there: they are read from
/// meshes, which may miss a short opening in a long face, and held against exact rays along the way.
/// `None` where that cannot be read.
fn exact(
    source: &mut Source<impl GeometryBackend>,
    frame: &Transform,
    (moving, still): (&[usize], &[usize]),
    up: f64,
    proofs: &Proofs,
) -> Option<f64> {
    let (handles, boxes) = (source.scene.handles, source.scene.bboxes);
    let z = frame.z_axis();
    let below = boxes.iter().flatten().map(|b| project(b, z).0);
    let below = below.fold(f64::INFINITY, f64::min) - 1.0;
    let from = below - (0..3).map(|i| frame.trans[i] * z[i]).sum::<f64>();
    let mut over = f64::INFINITY;
    let mut spent = 0;
    for (of, slides) in [(still, false), (moving, true)] {
        let mut members = of.to_vec();
        members.sort_unstable();
        members.dedup();
        let body = Body::of(members, handles, boxes)?;
        // Each point with its levels in the order the way comes to them, and where that begins.
        let mut asked: Vec<([f64; 2], (f64, f64), f64)> = Vec::new();
        for ((start, _), rests) in proofs {
            for proof in rests {
                let (p, (lo, hi)) = if slides { proof.moving } else { proof.still };
                let on = (up > 0.0) != slides;
                asked.push((p, if on { (lo, hi) } else { (hi, lo) }, *start));
            }
        }
        let key = |a: &([f64; 2], (f64, f64), f64)| [a.0[0], a.0[1], a.1 .0, a.1 .1, a.2];
        asked.sort_by(|a, b| {
            let both = key(a).into_iter().zip(key(b));
            both.fold(Ordering::Equal, |so, (x, y)| so.then(x.total_cmp(&y)))
        });
        asked.dedup();
        // Two rays each: one that only touches an edge tells nothing.
        let ray = |a: &([f64; 2], (f64, f64), f64)| {
            BESIDE_MM.map(|by| {
                let p = frame.apply([a.0[0] + by[0], a.0[1] + by[1], from]);
                [p[0], p[1], p[2], z[0], z[1], z[2]]
            })
        };
        let rays: Vec<[f64; 6]> = asked.iter().flat_map(ray).collect();
        let hits = body.hits(source.backend, &rays, &mut spent)?;
        // How far on from the level `a` towards `b` there is material without a break.
        let runs = |hit: &Option<Vec<f64>>, (a, b): (f64, f64)| -> Option<f64> {
            let hit = hit.as_ref().filter(|hit| hit.len() % 2 == 0)?;
            let spans = merge_spans(spans_of(hit)).into_iter();
            let mut spans = spans.map(|s| (from + s.0 - NEAR_MM, from + s.1 + NEAR_MM));
            let (lo, hi) = spans.find(|s| s.0 <= a && a <= s.1)?;
            let all = lo <= b && b <= hi;
            let end = if a <= b { hi } else { lo };
            Some(if all { f64::INFINITY } else { (end - a).abs() })
        };
        for ((_, levels, start), hits) in asked.iter().zip(hits.chunks(BESIDE_MM.len())) {
            let far = hits.iter().filter_map(|hit| runs(hit, *levels));
            let far = far.reduce(f64::max).unwrap_or(-2.0 * NEAR_MM);
            over = over.min(start + far);
        }
    }
    Some(over)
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
