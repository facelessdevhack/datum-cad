//! Whether a body can turn all the way round an axis, at every place of a slide along it.
//!
//! Turned all the way round, each piece of its surface passes a ring: from its nearest point to the axis
//! out to its farthest one, at its own heights. A piece of the other body that lies in no such ring is
//! never met, however far the body is turned. So where the rings of the two bodies have nothing in common
//! over the whole slide, the turn is free there. Rings that come close count as common: this shows a
//! free turn, or nothing.

use super::plan_view::{from_axis, Facet, Point, Solid};
use super::wall::PLACE_WORK;

/// Rings that both reach into a square of this side (mm) are common.
const FINE_MM: f64 = 5e-3;

/// From where to where (mm) along the axis, and from it outwards.
type Cell = [(f64, f64); 2];

/// Whether no `(moving, still)` pair of parts is in the other's way at any angle when the moving one has
/// slid by `from` up to `to` (mm, along `+z`).
pub(super) fn free<'a>(
    beside: impl Iterator<Item = (&'a Solid, &'a Solid)>,
    (from, to): (f64, f64),
) -> bool {
    let mut work = 0;
    beside.into_iter().all(|(part, stop)| {
        let (own, other) = (&part.extent, &stop.extent);
        let along = (own.span.0 + from, own.span.1 + to);
        let common = [(along, other.span), (own.radii, other.radii)]
            .map(|(a, b)| (a.0.max(b.0) - 1.0, a.1.min(b.1) + 1.0));
        if common.iter().any(|(a, b)| a > b) {
            return true;
        }
        let (own, other) = (part.facets(own.span), stop.facets(other.span));
        apart(
            (&own.collect::<Vec<_>>(), (from, to)),
            &other.collect::<Vec<_>>(),
            common,
            &mut work,
        )
    })
}

/// Whether the rings of `own`, slid by `from` up to `to`, and of `other` have nothing in common in `cell`.
fn apart(
    (own, (from, to)): (&[Facet], (f64, f64)),
    other: &[Facet],
    cell: Cell,
    work: &mut usize,
) -> bool {
    let all = |of: &[Facet]| (0..of.len()).collect::<Vec<_>>();
    let mut left = vec![(cell, all(own), all(other))];
    while let Some(([along, out], mut a, mut b)) = left.pop() {
        *work += a.len() + b.len();
        if *work > PLACE_WORK {
            return false;
        }
        a.retain(|&k| passes(&own[k], [(along.0 - to, along.1 - from), out]));
        b.retain(|&k| !a.is_empty() && passes(&other[k], [along, out]));
        if a.is_empty() || b.is_empty() {
            continue;
        }
        let (tall, wide) = (along.1 - along.0, out.1 - out.0);
        if tall.max(wide) < FINE_MM {
            return false;
        }
        let half = |(lo, hi): (f64, f64)| [(lo, 0.5 * (lo + hi)), (0.5 * (lo + hi), hi)];
        let halves = if tall > wide {
            half(along).map(|along| [along, out])
        } else {
            half(out).map(|out| [along, out])
        };
        left.extend(halves.map(|cell| (cell, a.clone(), b.clone())));
    }
    true
}

/// Whether the ring of `facet`, with all that the real surface may lie beside it, comes into the cell.
fn passes(facet: &Facet, [along, out]: Cell) -> bool {
    let cut = between(facet.at, (along.0 - facet.tall, along.1 + facet.tall));
    if cut.is_empty() {
        return false;
    }
    let far = cut.iter().map(|p| p[0].hypot(p[1])).fold(0.0, f64::max);
    let near = (0..cut.len()).map(|k| from_axis(cut[0], cut[k], cut[(k + 1) % cut.len()]));
    far + facet.off >= out.0 && near.fold(f64::INFINITY, f64::min) - facet.off <= out.1
}

/// The corners, across the axis, of what of the triangle `at` lies at the heights `lo..=hi`.
fn between(at: [[f64; 3]; 3], (lo, hi): (f64, f64)) -> Vec<Point> {
    let mut left = at.to_vec();
    for (sign, end) in [(1.0, lo), (-1.0, hi)] {
        let over = |p: &[f64; 3]| sign * (p[2] - end);
        let mut kept = Vec::with_capacity(left.len() + 1);
        for (k, p) in left.iter().enumerate() {
            let q = &left[(k + 1) % left.len()];
            let (a, b) = (over(p), over(q));
            if a >= 0.0 {
                kept.push(*p);
            }
            if (a >= 0.0) != (b >= 0.0) {
                let t = a / (a - b);
                kept.push(std::array::from_fn(|i| p[i] + t * (q[i] - p[i])));
            }
        }
        left = kept;
    }
    left.iter().map(|p| [p[0], p[1]]).collect()
}

#[cfg(test)]
mod tests {
    use super::super::wall::tests::{funnel, random};
    use super::*;
    use std::f64::consts::PI;

    /// `n` corners as far as `r` from the axis, the first one at the angle `at`.
    fn corners(n: usize, r: f64, at: f64) -> Vec<Point> {
        let angle = |k: usize| at + 2.0 * PI * k as f64 / n as f64;
        (0..n)
            .map(|k| [r * angle(k).cos(), r * angle(k).sin()])
            .collect()
    }

    // Value: protects=a turn is said to be free exactly where the corners of a bar with a waist stay
    // inside the walls of the sleeve's hole all along the slide: the bar is thickest under an end of the
    // sleeve, at the start or at the end of its way; fails_when=a height, a turn or a place of the way is
    // left out (a guide that stops the turn is taken for a round one: a false pass), or a round guide with
    // 0.05 mm of play is not seen as one; why_new=whether a guide leaves the turn free was asked at two
    // angles; seam=none; no_claim=less than 0.05 mm between corner and wall
    #[test]
    fn a_turn_is_free_exactly_where_every_corner_passes_inside_the_hole() {
        let mut seed = 3u64;
        let mut seen = [0; 2];
        for _ in 0..400 {
            let r = &mut seed;
            let sides = 3 + (random(r, 0.0, 6.0) as usize);
            let (thick, thin) = (random(r, 4.0, 12.0), random(r, 2.0, 12.0));
            let waist = random(r, 10.0, 40.0);
            let long = random(r, 1.0, 12.0);
            let low = random(r, -waist, waist - long);
            let way = random(r, 0.0, waist - long - low);
            // (How far out its corners are at the height `z`.)
            let out = |z: f64| thin + (thick - thin) * z.abs() / waist;
            let high = low + long + way;
            let most = [low, 0.0_f64.clamp(low, high), high].map(out);
            let most = most.into_iter().fold(0.0, f64::max);
            let play = random(r, -1.5, 1.5);
            if play.abs() < 0.05 {
                continue;
            }
            let hole_sides = 4 + (random(r, 0.0, 30.0) as usize);
            let hole = (most + play) / (PI / hole_sides as f64).cos();
            let turn = random(r, 0.0, 2.0);
            let hole = corners(hole_sides, hole, turn);
            let wall = corners(hole_sides, 40.0, turn);
            let sleeve = funnel((&wall, &wall), &hole, (low, low + long));
            let ring = |r: f64| corners(sides, r, 0.3);
            let half = |(a, b): (f64, f64), span| funnel((&ring(a), &ring(b)), &ring(1e-3), span);
            let bar = [
                half((thick, thin), (-waist, 0.0)),
                half((thin, thick), (0.0, waist)),
            ];
            let free = free(bar.iter().map(|half| (&sleeve, half)), (0.0, way));
            assert_eq!(
                free,
                play > 0.0,
                "{play}: {sides} {thick} {thin} {waist} {low} {long} {way}"
            );
            seen[usize::from(free)] += 1;
        }
        assert!(seen[0] > 100 && seen[1] > 100, "{seen:?}");
    }
}
