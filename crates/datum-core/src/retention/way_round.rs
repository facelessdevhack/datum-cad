//! The angles at which a part is seen in the way of one that turns or slides about an axis (rad, of
//! the moving body from where it is drawn). They are read from outlines at some levels: an angle that
//! is not among them is only a proposal, and has to be certified.

use super::plan_view::{Arc, Point};
use super::wall::{without, Meet, Pair, LEAST_MM, MAX_WORK};
use std::f64::consts::TAU;

/// Angles that a part of the machine blocks.
pub(super) type Blocked = (Arc, usize);

/// The angles at which some part is in the way at one of the `meets`; `None`: that takes too long.
pub(super) fn blocked(pair: &Pair, meets: &[Meet]) -> Option<Vec<Blocked>> {
    let mut work = 0;
    let mut out: Vec<Blocked> = Vec::new();
    for meet in meets {
        let Some((part, stop)) = pair.outlines(meet) else {
            continue;
        };
        let member = pair.member(meet.still);
        let margin = 0.5 * LEAST_MM;
        let mut add = |arc: Arc| match out.last_mut() {
            Some(last) if last.1 == member && last.0 .0 <= arc.0 && arc.1 <= last.0 .1 => {}
            _ => out.push((arc, member)),
        };
        let polar = |p: &Point| (p[0].hypot(p[1]), p[1].atan2(p[0]));
        let points = |of: &super::plan_view::Outline| -> Vec<Point> {
            let cores = of.cores().iter().map(|c| c.1);
            cores.chain(of.marks.iter().copied()).collect()
        };
        for p in points(&stop) {
            let (r, at) = polar(&p);
            work += 1;
            if r <= part.reach {
                work += part.size();
                for (a, b) in part.arcs([0.0; 2], r, margin) {
                    add((at - b, at - a));
                }
            }
        }
        for p in points(&part) {
            let (r, at) = polar(&p);
            work += 1;
            if r <= stop.reach {
                work += stop.size();
                for (a, b) in stop.arcs([0.0; 2], r, margin) {
                    add((a - at, b - at));
                }
            }
        }
        if work > MAX_WORK {
            return None;
        }
    }
    Some(out)
}

/// What of `turns` none of `blocked` takes, sorted.
pub(super) fn free(turns: &[Arc], blocked: &[Blocked]) -> Vec<Arc> {
    let mut left = turns.to_vec();
    for (arc, _) in blocked {
        left = without(&left, *arc);
    }
    left.retain(|a| a.1 > a.0);
    left.sort_by(|a, b| a.0.total_cmp(&b.0));
    left
}

/// How far the moving body can turn from where it is drawn, one way and the other, up to a full turn,
/// and the part at each end.
pub(super) fn reach(blocked: &[Blocked]) -> (Arc, [Option<usize>; 2]) {
    let (mut arc, mut ends) = ((-TAU, TAU), [None; 2]);
    for &((from, to), member) in blocked {
        if to - from >= TAU {
            return ((0.0, 0.0), [Some(member); 2]);
        }
        // The first turn of the block that ends past 0.
        let on = TAU * (-to / TAU).ceil();
        let (from, to) = (from + on, to + on);
        if from <= 0.0 {
            return ((0.0, 0.0), [Some(member); 2]);
        }
        if from < arc.1 {
            (arc.1, ends[1]) = (from, Some(member));
        }
        if to - TAU > arc.0 {
            (arc.0, ends[0]) = (to - TAU, Some(member));
        }
    }
    (arc, ends)
}

#[cfg(test)]
mod tests {
    use super::*;

    // Value: protects=how far a part can turn is counted from where it is drawn, whichever turn its
    // blocks are written in; fails_when=a block written a turn on or back is missed, or the wrong side
    // of it ends the way (an angle behind a post would be named); why_new=the way round was only
    // sampled; seam=none; no_claim=none
    #[test]
    fn the_way_round_ends_at_the_first_block_on_either_side() {
        for on in [-TAU, 0.0, TAU] {
            let blocks = [((1.0 + on, 1.5 + on), 3), ((4.0 + on, 5.0 + on), 7)];
            let ((from, to), ends) = reach(&blocks);
            assert!((from - (5.0 - TAU)).abs() < 1e-12 && (to - 1.0).abs() < 1e-12);
            assert_eq!(ends, [Some(7), Some(3)]);
        }
        assert_eq!(reach(&[((-0.1, 0.2), 1)]).0, (0.0, 0.0));
        assert_eq!(reach(&[]).0, (-TAU, TAU));
    }
}
