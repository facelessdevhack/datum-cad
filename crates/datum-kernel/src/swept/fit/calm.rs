//! The line of a wall that goes to and fro.
//!
//! A line that is seen along the move can turn back on itself over some millionths of a mm: the places of a fold are not
//! known more exactly than that where the face stands nearly upright, a spline through such places swings, and an edge that
//! itself runs nearly along the move can begin with a hairpin. A wall over such a line crosses itself. Nobody sees that in
//! the volume, but a cut across the wall gives a border that crosses itself, and the body is no solid.

use occt_geom::{BSplineCurve, GeomCurve};
use occt_gp::{Pnt, Vec3};

use super::spline::never_beyond;
use super::Step;

/// Between two knots of the line so many places are looked at.
const PLACES: usize = 8;
/// The kernel needs the knots of a line so far apart, against their size.
const APART: f64 = 4e-7;
/// mm. Places so close to the one before them are left out, in the order they are tried.
const ROOMS: [f64; 6] = [1e-9, 1e-6, 4e-6, 1.6e-5, 6.4e-5, 2.5e-4];
/// What turns back within so many times the doubt about a line goes to and fro. Over a longer way it is a bend.
const SHORT: f64 = 10.0;
/// In doubts about a line, see [`calm`].
const THIN: f64 = 4.0;

/// The parameter on the line, and the place there.
type Place = (f64, Pnt);

fn places_of(line: &BSplineCurve) -> Step<Vec<Place>> {
    let mut r = Vec::new();
    for w in line.knots().windows(2) {
        for i in 0..PLACES {
            let t = w[0] + (w[1] - w[0]) * i as f64 / PLACES as f64;
            r.push((t, line.d0(t)?));
        }
    }
    let last = line.last_parameter();
    r.push((last, line.d0(last)?));
    Ok(r)
}

/// Whether the way along these places turns back within `short` (mm).
fn goes_to_and_fro(places: &[Place], short: f64) -> bool {
    let ways: Vec<Vec3> = (places.windows(2))
        .map(|w| Vec3::from_points(&w[0].1, &w[1].1))
        .collect();
    (0..ways.len()).any(|i| {
        let mut long = 0.0;
        (ways[i + 1..].iter()).any(|next| {
            occt_parallel::tick();
            let is_back = long < short && ways[i].dot(next) < 0.0;
            long += next.magnitude();
            is_back
        })
    })
}

/// The places that are left if from each the way goes on where it leaves the ring of radius `room` round it for the last
/// time, looking ahead no farther than `short`. The ends stay.
fn thinned(all: &[Place], room: f64, short: f64) -> Vec<Place> {
    let last = all.len() - 1;
    let mut kept = vec![0];
    let mut at = 0;
    while at < last {
        let (t, p) = all[at];
        let mut next = at + 1;
        let mut long = 0.0;
        for i in at + 1..=last {
            occt_parallel::tick();
            long += all[i].1.distance(&all[i - 1].1);
            if long > short + room {
                break;
            }
            let is_near = all[i].1.distance(&p) <= room || all[i].0 - t <= APART * t.abs().max(1.0);
            if is_near {
                next = i + 1;
            }
        }
        at = next.min(last);
        kept.push(at);
    }
    let (t, p) = all[last];
    while let [.., before, _] = kept[..] {
        let (s, q) = all[before];
        if before == 0 || (q.distance(&p) > room && t - s > APART * t.abs().max(1.0)) {
            break;
        }
        kept.remove(kept.len() - 2);
    }
    kept.into_iter().map(|i| all[i]).collect()
}

fn beside(p: &Pnt, a: &Place, b: &Place) -> f64 {
    let along = Vec3::from_points(&a.1, &b.1);
    let to = Vec3::from_points(&a.1, p);
    let long = along.magnitude();
    if long == 0.0 {
        return to.magnitude();
    }
    let w = (to.dot(&along) / (long * long)).clamp(0.0, 1.0);
    (to - along * w).magnitude()
}

/// Whether the way along these places comes back past place `i` within `short`, no farther from it than `wide`.
fn comes_back(all: &[Place], i: usize, short: f64, wide: f64) -> bool {
    let way = |j: usize| Vec3::from_points(&all[j].1, &all[j + 1].1);
    // Where it turns the way there and the way on are two.
    let own = [i.saturating_sub(1), i.min(all.len() - 2)].map(way);
    let passes = |j: usize| {
        own.iter().any(|own| own.dot(&way(j)) < 0.0)
            && beside(&all[i].1, &all[j], &all[j + 1]) <= wide
    };
    let within = |stretches: &mut dyn Iterator<Item = usize>| {
        let mut gone = 0.0;
        for j in stretches {
            occt_parallel::tick();
            if passes(j) {
                return true;
            }
            gone += way(j).magnitude();
            if gone > short {
                break;
            }
        }
        false
    };
    within(&mut (i..all.len() - 1)) || within(&mut (0..i).rev())
}

/// `line` without what it goes to and fro, if it does. Its ends stay. None as well where a place of it would move by more
/// than `doubt` (mm): it is known better than that where the line is. Where the line goes out and comes back over the same
/// places there is nothing between the two ways, and it may be [`THIN`] times as much.
pub(super) fn calm(line: &BSplineCurve, doubt: f64) -> Step<Option<BSplineCurve>> {
    let all = places_of(line)?;
    let short = SHORT * doubt;
    if !goes_to_and_fro(&all, short) {
        return Ok(None);
    }
    for room in ROOMS {
        let kept = thinned(&all, room, short);
        if goes_to_and_fro(&kept, short) {
            continue;
        }
        let rows: Vec<Vec<f64>> = kept.iter().map(|(_, p)| vec![p.x(), p.y()]).collect();
        let through = never_beyond(kept.iter().map(|k| k.0).collect(), &rows);
        let poles = (through.poles.as_chunks().0.iter())
            .map(|&[x, y]| Pnt::new(x, y, 0.0))
            .collect();
        let calm = BSplineCurve::new(poles, through.knots, through.mults, 3, false)?;
        let (now, wide) = (places_of(&calm)?, doubt / 10.0);
        if goes_to_and_fro(&now, short) {
            continue;
        }
        for (i, (t, p)) in all.iter().enumerate() {
            let far = calm.d0(*t)?.distance(p);
            if far <= doubt {
                continue;
            }
            // It is still on the line and only its parameter is another one, or the line does not go there and back any
            // more.
            let is_on = || {
                now.windows(2).any(|w| {
                    occt_parallel::tick();
                    beside(p, &w[0], &w[1]) <= wide
                })
            };
            if far > THIN * doubt || !(is_on() || comes_back(&all, i, short, wide)) {
                return Ok(None);
            }
        }
        return Ok(Some(calm));
    }
    Ok(None)
}

#[cfg(test)]
mod tests {
    use super::super::interpolated;
    use super::*;

    /// A line through places that are up to `off` beside the one that goes straight on, to and fro.
    fn restless(off: f64) -> BSplineCurve {
        let t: Vec<f64> = (0..=20).map(|i| f64::from(i) / 20.0).collect();
        let d = (t.iter().enumerate())
            .flat_map(|(i, t)| {
                let aside = if i % 2 == 0 { off } else { -off };
                [1e-3 * t + aside, 2e-3 * t - aside / 2.0]
            })
            .collect();
        let r = interpolated(&t, 2, d, 3).unwrap();
        let poles = (r.poles.as_chunks().0.iter())
            .map(|&[x, y]| Pnt::new(x, y, 0.0))
            .collect();
        BSplineCurve::new(poles, r.knots, r.mults, 3, false).unwrap()
    }

    #[test]
    fn what_goes_to_and_fro_goes_straight_on() {
        let line = restless(1e-4);
        assert!(goes_to_and_fro(&places_of(&line).unwrap(), 1e-3));
        let calm = calm(&line, 3e-4).unwrap().unwrap();
        assert!(!goes_to_and_fro(&places_of(&calm).unwrap(), 1e-3));
        for t in [0.0, 1.0] {
            assert!(calm.d0(t).unwrap().distance(&line.d0(t).unwrap()) < 1e-12);
        }
        assert_eq!((calm.first_parameter(), calm.last_parameter()), (0.0, 1.0));
    }

    #[test]
    fn a_line_that_goes_on_stays_as_it_is() {
        assert!(calm(&restless(1e-6), 3e-4).unwrap().is_none());
    }

    #[test]
    fn a_line_that_really_turns_back_stays_as_it_is() {
        assert!(calm(&restless(1e-4), 5e-5).unwrap().is_none());
    }

    /// A line that goes 3e-4 mm past its end and comes back, `wide` beside the way out.
    fn hairpin(wide: f64) -> BSplineCurve {
        let poles = [
            [0.0, 0.0],
            [1e-3, 0.0],
            [1.35e-3, 0.0],
            [1.35e-3, wide],
            [1e-3, wide],
        ];
        let poles = poles.map(|[x, y]| Pnt::new(x, y, 0.0)).to_vec();
        BSplineCurve::new(poles, vec![0.0, 1.0, 2.0], vec![4, 1, 4], 3, false).unwrap()
    }

    #[test]
    fn a_way_out_and_back_with_nothing_between_is_dropped() {
        let doubt = 1e-4;
        let most = |line: &BSplineCurve| {
            let all = places_of(line).unwrap();
            all.iter().map(|(_, p)| p.x()).fold(0.0, f64::max)
        };
        let line = hairpin(1e-6);
        assert!(most(&line) > 1.15e-3 && most(&line) < 1.35e-3);
        let calm = calm(&line, doubt).unwrap().unwrap();
        assert!(most(&calm) < 1e-3 + 1e-9);
        // With something between it is a part of the outline.
        assert!(super::calm(&hairpin(1e-4), doubt).unwrap().is_none());
    }
}
