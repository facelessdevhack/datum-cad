//! Which corners of closed outlines belong together, by the way along them. This is not from OCCT.
//!
//! A place is told as a part of the way round its outline: 0 at the first corner, less than 1.

/// A row of outlines, cut at the same number of places.
pub(crate) struct Cuts {
    /// For each cut its place on every outline. The cuts come in the order of the way round.
    pub(crate) places: Vec<Vec<f64>>,
    /// Corners nearer than this are taken for one.
    near: f64,
}

/// Corners of two copies are the same if they are nearer to each other than this part of what is taken for one corner: a
/// thousandth of a side, so that rounded numbers are no other outline.
const SAME: f64 = 0.01;

/// How far two places are from each other, on the shorter side.
fn apart(a: f64, b: f64) -> f64 {
    let way = (a - b).rem_euclid(1.0);
    way.min(1.0 - way)
}

/// Where a place lies on the other outline: between two pairs in the same proportion as here.
fn across(pairs: &[(f64, f64)], from: impl Fn(&(f64, f64)) -> f64, to: impl Fn(&(f64, f64)) -> f64, place: f64) -> f64 {
    let k = pairs.partition_point(|pair| from(pair) <= place).clamp(1, pairs.len() - 1);
    let (a, b) = (&pairs[k - 1], &pairs[k]);
    to(a) + (place - from(a)) / (from(b) - from(a)) * (to(b) - to(a))
}

impl Cuts {
    /// One outline with its corners, which are the cuts.
    pub(crate) fn new(corners: &[f64], near: f64) -> Self {
        Self { places: corners.iter().map(|c| vec![*c]).collect(), near }
    }

    /// One more outline, which lies best against the last one when it is turned by `turn`. Each of its corners is a cut that is
    /// there and lies near, or a new one. No corner moves, and the cuts come in the same order on every outline.
    pub(crate) fn add(&mut self, corners: &[f64], turn: f64) {
        let (near, n) = (self.near, self.places.len());
        let last: Vec<f64> = self.places.iter().map(|cut| cut[cut.len() - 1]).collect();

        // The first pair. If there is a turn that lays more than half the corners of the one outline (and three at least) exactly on
        // corners of the other, they are copies with corners added on their sides, and that turn is taken: the one that brings the
        // most together and is the least off.
        let few = n.min(corners.len());
        let mut turns: Vec<(f64, usize, f64)> = Vec::new();
        for (k, p) in last.iter().enumerate() {
            occt_parallel::ticks(corners.len());
            let off = corners.iter().map(|q| ((q - p - turn + 0.5).rem_euclid(1.0) - 0.5, k, *q));
            turns.extend(off.filter(|(off, ..)| off.abs() < 2.0 * few as f64 * near));
        }
        turns.sort_by(|a, b| a.0.total_cmp(&b.0).then(a.1.cmp(&b.1)));
        let (mut best, mut end) = ((0.0, None), 0);
        for (i, (off, ..)) in turns.iter().enumerate() {
            while end < turns.len() && turns[end].0 - off < SAME * near {
                end += 1;
            }
            let (same, cost) = (end - i, off.abs() - 2.0 * (end - i) as f64 * near);
            if same > 2 && 2 * same > few && cost < best.0 {
                // (Of these pairs, which differ by rounding, that of the first cut: there the loft begins.)
                best = (cost, turns[i..end].iter().min_by_key(|pair| pair.1).map(|pair| (pair.1, pair.2)));
            }
        }
        // Else the pair that brings the most others together, and turns the least.
        if best.1.is_none() {
            let mut sorted = last.clone();
            sorted.sort_by(f64::total_cmp);
            // The squared ways from corners to the nearest of others, which are told for four rounds one after the other.
            let rounds = |of: &[f64]| -> Vec<f64> { (0..4).flat_map(|k| of.iter().map(move |p| p + k as f64 - 1.0)).collect() };
            let (theirs, ours) = (rounds(corners), rounds(&sorted));
            let alone = |a: &[f64], b: &[f64], turn: f64| -> f64 {
                let (turn, mut k) = (turn.rem_euclid(1.0), 0);
                let mut way = |x: &f64| {
                    while b[k] <= x + turn {
                        k += 1;
                    }
                    (b[k] - x - turn).min(x + turn - b[k - 1]).min(near).powi(2)
                };
                a.iter().map(&mut way).sum()
            };
            best.0 = (n + corners.len()) as f64 * near * near;
            for (k, p) in last.iter().enumerate() {
                for q in corners {
                    occt_parallel::tick();
                    let more = apart(q - p, turn);
                    if more * more < best.0 {
                        occt_parallel::ticks(n + corners.len());
                        let cost = more * more + alone(&sorted, &theirs, q - p) + alone(corners, &ours, p - q);
                        if cost < best.0 {
                            best = (cost, Some((k, *q)));
                        }
                    }
                }
            }
        }
        let (first, origin) = best.1.unwrap_or((0, last[0] + turn));
        self.places.rotate_left(first);

        // From here on the way begins at that pair.
        let here: Vec<f64> = self.places.iter().map(|cut| (cut[cut.len() - 1] - last[first]).rem_euclid(1.0)).collect();
        let mut there: Vec<(f64, f64)> = corners.iter().map(|q| ((q - origin).rem_euclid(1.0), *q)).collect();
        there.sort_by(|a, b| a.0.total_cmp(&b.0));
        let mut pairs = vec![(0.0, 0.0), (1.0, 1.0)];
        let mut open = vec![(pairs[0], pairs[1])];
        while let Some((from, to)) = open.pop() {
            // The nearest two between these pairs, after both sides between them are made equally long.
            let long = (to.0 - from.0, to.1 - from.1);
            let mut next = (near, None);
            let (first, end) = (there.partition_point(|(q, _)| *q <= from.1), there.partition_point(|(q, _)| *q < to.1));
            let between = &there[first..end];
            for p in here[here.partition_point(|p| *p <= from.0)..].iter().take_while(|p| **p < to.0) {
                occt_parallel::tick();
                let place = (p - from.0) / long.0;
                let k = between.partition_point(|(q, _)| (q - from.1) / long.1 <= place);
                for (q, _) in &between[k.saturating_sub(1)..(k + 1).min(between.len())] {
                    let away = (place - (q - from.1) / long.1).abs() * long.0.max(long.1);
                    if away < next.0 {
                        next = (away, Some((*p, *q)));
                    }
                }
            }
            if let Some(pair) = next.1 {
                pairs.push(pair);
                open.extend([(from, pair), (pair, to)]);
            }
        }
        pairs.sort_by(|a, b| a.0.total_cmp(&b.0));

        // The place of each cut on the new outline, and of each corner without a cut on all the others.
        let mut all: Vec<(f64, Vec<f64>)> = Vec::new();
        for (q, corner) in &there {
            if pairs.iter().any(|pair| pair.1 == *q) {
                continue;
            }
            let place = across(&pairs, |pair| pair.1, |pair| pair.0, *q);
            let k = here.partition_point(|p| *p <= place) - 1;
            let end = here.get(k + 1).copied().unwrap_or(1.0);
            let part = (place - here[k]) / (end - here[k]);
            let between = |(a, b): (&f64, &f64)| {
                let way = if n == 1 { 1.0 } else { (b - a).rem_euclid(1.0) };
                (a + part * way).rem_euclid(1.0)
            };
            let mut cut: Vec<f64> = self.places[k].iter().zip(&self.places[(k + 1) % n]).map(between).collect();
            cut.push(*corner);
            all.push((place, cut));
        }
        for (p, mut cut) in here.iter().zip(std::mem::take(&mut self.places)) {
            let place = across(&pairs, |pair| pair.0, |pair| pair.1, *p);
            let corner = there.iter().find(|(q, _)| *q == place);
            cut.push(corner.map_or((place + origin).rem_euclid(1.0), |(_, corner)| *corner));
            all.push((*p, cut));
        }
        all.sort_by(|a, b| a.0.total_cmp(&b.0));
        self.places = all.into_iter().map(|(_, cut)| cut).collect();
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Numbers from 0 to 1.
    struct Numbers(u64);
    impl Numbers {
        fn next(&mut self) -> f64 {
            self.0 = self.0.wrapping_mul(0x5851_f42d_4c95_7f2d).wrapping_add(0x1405_7b7e_f767_814f);
            (self.0 >> 40) as f64 / (1u64 << 24) as f64
        }
        /// So many corners, the first at 0, and none nearer than 0.2 / `n` to another.
        fn corners(&mut self, n: usize) -> Vec<f64> {
            let sides: Vec<f64> = (0..n).map(|_| 0.25 + self.next()).collect();
            let whole: f64 = sides.iter().sum();
            sides.iter().scan(0.0, |at, side| Some(std::mem::replace(at, *at + side / whole))).collect()
        }
    }

    /// The same outline from another beginning, with a corner more, and told a little wrong how far it is turned: by less than
    /// the added corner lies beside another one.
    #[test]
    fn corners_of_the_same_outline_go_together() {
        let mut r = Numbers(1);
        for case in 0..2000 {
            let n = 1 + case % 12;
            let corners = r.corners(n);
            let mut cuts = Cuts::new(&corners, 0.1 / (n + 1) as f64);
            let mut turned = 0.0;
            for _ in 0..2 {
                let more = r.next();
                let mut there = corners.clone();
                there.push(more);
                let begin = there[(r.next() * there.len() as f64) as usize];
                let mut there: Vec<f64> = there.iter().map(|c| (c - begin).rem_euclid(1.0)).collect();
                there.sort_by(f64::total_cmp);
                if n == 1 || corners.iter().any(|c| apart(*c, more) < 0.02 / (n + 1) as f64) {
                    continue;
                }
                cuts.add(&there, turned - begin + (r.next() - 0.5) * 0.04 / (n + 1) as f64);
                turned = begin;
                let k = cuts.places[0].len() - 1;
                for cut in cuts.places.iter().filter(|cut| corners.contains(&cut[0])) {
                    assert!(apart(cut[k] + begin, cut[0]) < 1e-9, "{case}: {:?}", cuts.places);
                }
            }
        }
    }

    /// Outlines that have nothing to do with each other: all corners are cuts, and all cuts come in one order on every outline.
    #[test]
    fn cuts_keep_the_corners_and_the_order() {
        let mut r = Numbers(2);
        for case in 0..2000 {
            let all: Vec<Vec<f64>> = (0..2 + case % 4)
                .map(|_| {
                    let n = 1 + (r.next() * 12.0) as usize;
                    r.corners(n)
                })
                .collect();
            let most = all.iter().map(Vec::len).max().unwrap();
            let mut cuts = Cuts::new(&all[0], 0.1 / most as f64);
            all[1..].iter().for_each(|corners| cuts.add(corners, r.next()));
            assert!(cuts.places.len() >= most && cuts.places.len() <= all.iter().map(Vec::len).sum(), "{case}");
            for (k, corners) in all.iter().enumerate() {
                let places: Vec<f64> = cuts.places.iter().map(|cut| cut[k]).collect();
                assert!(corners.iter().all(|c| places.contains(c)), "{case}: {corners:?} {places:?}");
                let n = places.len();
                let back = (0..n).filter(|i| places[*i] >= places[(i + 1) % n]).count();
                assert_eq!(back, 1, "{case}: {places:?}");
            }
        }
    }
}
