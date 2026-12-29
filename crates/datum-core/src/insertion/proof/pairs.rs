//! Which bodies come near each other at all, one pair after the other.

use super::apart::Work;
use crate::geom::BBox;

/// The pairs of `boxes` that overlap, one of each `stuck` (that one first), as long as there is work left: along the
/// longest side of all of them, a box is only held against those that have not ended where it begins.
pub(super) fn near<'a>(
    boxes: &'a [Option<BBox>],
    stuck: &[usize],
    work: &'a Work,
) -> impl Iterator<Item = [usize; 2]> + 'a {
    let mut is_stuck = vec![false; boxes.len()];
    stuck.iter().for_each(|&m| is_stuck[m] = true);
    let known = |m: usize| boxes[m].as_ref();
    let span = |k: usize| {
        let all = boxes.iter().flatten();
        let ends = all.fold([f64::MAX, f64::MIN], |e, b| {
            [e[0].min(b.min[k]), e[1].max(b.max[k])]
        });
        ends[1] - ends[0]
    };
    let along = (0..3)
        .max_by(|&a, &b| span(a).total_cmp(&span(b)))
        .unwrap_or(0);
    let begins = move |m: usize| known(m).map_or(f64::MAX, |b| b.min[along]);
    let mut order: Vec<usize> = (0..boxes.len()).filter(|&m| known(m).is_some()).collect();
    order.sort_by(|&a, &b| begins(a).total_cmp(&begins(b)).then(a.cmp(&b)));
    let mut open: Vec<usize> = Vec::new();
    let pairs = order
        .into_iter()
        .take_while(|_| work.is_left())
        .flat_map(move |m| {
            let own = known(m);
            let meets = |o: &usize| {
                let both = own.zip(known(*o));
                both.is_some_and(|(a, b)| {
                    (0..3).all(|k| a.min[k] < b.max[k] && b.min[k] < a.max[k])
                })
            };
            work.spend(open.len());
            open.retain(|&o| known(o).is_some_and(|b| b.max[along] > begins(m)));
            let near = open.iter().copied().filter(|&o| is_stuck[m] || is_stuck[o]);
            let first = |o: usize| is_stuck[o] && (!is_stuck[m] || o < m);
            let near = near
                .filter(meets)
                .map(|o| if first(o) { [o, m] } else { [m, o] });
            let near: Vec<[usize; 2]> = near.collect();
            open.push(m);
            near
        });
    pairs.take_while(|_| work.is_left())
}

#[cfg(test)]
mod tests {
    use super::*;

    fn cube(at: [f64; 3], size: f64) -> Option<BBox> {
        Some(BBox {
            min: at,
            max: at.map(|x| x + size),
        })
    }

    /// Every pair, held against each other one by one.
    fn all(boxes: &[Option<BBox>], stuck: &[usize]) -> Vec<[usize; 2]> {
        let meet = |a: &BBox, b: &BBox| (0..3).all(|k| a.min[k] < b.max[k] && b.min[k] < a.max[k]);
        let mut out = Vec::new();
        for a in 0..boxes.len() {
            for b in a + 1..boxes.len() {
                let both = boxes[a].as_ref().zip(boxes[b].as_ref());
                let asked = stuck.contains(&a) || stuck.contains(&b);
                if asked && both.is_some_and(|(x, y)| meet(x, y)) {
                    out.push([a, b]);
                }
            }
        }
        out
    }

    // Value: protects=5000 sliders in pockets of their own in one bed are 5000 questions, and what it takes to find
    // them is counted as work from the first box on; fails_when=every two of the sliders are held against each other
    // (12.5 million pairs); why_new=they were all put in a list first; seam=none; no_claim=how long a question takes.
    #[test]
    fn sliders_apart_from_each_other_are_no_pairs() {
        let n = 5_000;
        let slider = |i: usize| cube([20.0 * (i / 50) as f64, 20.0 * (i % 50) as f64, 5.0], 10.0);
        let bed = Some(BBox {
            min: [-10.0, -10.0, 0.0],
            max: [2_010.0, 1_010.0, 20.0],
        });
        let boxes: Vec<_> = [bed].into_iter().chain((0..n).map(slider)).collect();
        let stuck: Vec<usize> = (1..=n).collect();
        let work = Work::default();
        let mut found: Vec<_> = near(&boxes, &stuck, &work).collect();
        assert!(found.iter().all(|p| p[1] == 0), "a stuck one is first");
        found.sort_unstable();
        let expected: Vec<_> = stuck.iter().map(|&m| [m, 0]).collect();
        assert_eq!(found, expected);
        assert!(
            work.spent() > n && work.spent() < 120 * n,
            "{}",
            work.spent()
        );
    }

    // Value: protects=no pair is lost, whichever side the boxes are swept along; fails_when=a box is let go of too
    // early, or one without a size is held against the others; why_new=the sweep is new; seam=none; no_claim=the
    // order the pairs come in.
    #[test]
    fn a_sweep_finds_the_pairs_that_overlap() {
        let mut seed = 7_u64;
        let mut draw = |to: f64| {
            seed = seed
                .wrapping_mul(6_364_136_223_846_793_005)
                .wrapping_add(1_442_695_040_888_963_407);
            (seed >> 40) as f64 / (1_u64 << 24) as f64 * to
        };
        for long in 0..3 {
            let mut boxes: Vec<_> = (0..120)
                .map(|_| {
                    let at = [0, 1, 2].map(|k| draw(if k == long { 60.0 } else { 20.0 }));
                    cube(at, 1.0 + draw(8.0))
                })
                .collect();
            boxes[17] = None;
            let stuck: Vec<usize> = (0..120).filter(|m| m % 3 != 0).collect();
            let work = Work::default();
            let mut found: Vec<_> = near(&boxes, &stuck, &work).collect();
            found.iter_mut().for_each(|p| p.sort_unstable());
            found.sort_unstable();
            let expected = all(&boxes, &stuck);
            assert!(expected.len() > 100, "{}", expected.len());
            assert_eq!(found, expected);
        }
    }
}
