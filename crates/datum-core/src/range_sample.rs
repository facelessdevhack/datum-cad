//! The values taken of a range: a joint's travel, or a motion from one value to another.

/// Value `i` of `n` even steps from `from` to `to` (in either order, in their unit; `n >= 1`).
/// Value `0` is `from`, value `n` is `to`, and none is outside the two: a joint's range is
/// checked with no tolerance, so a driver value made any other way may be refused at an end.
pub(crate) fn sample(from: f64, to: f64, i: usize, n: usize) -> f64 {
    if i == 0 {
        from
    } else if i >= n {
        to
    } else {
        within(from + (to - from) * i as f64 / n as f64, from, to)
    }
}

/// `v`, or the end of the range `from .. to` (in either order) that it is past: for a value that
/// belongs to the range and may miss it by rounding only.
pub(crate) fn within(v: f64, from: f64, to: f64) -> f64 {
    v.max(from.min(to)).min(from.max(to))
}

#[cfg(test)]
mod tests {
    use super::sample;

    struct Dice(u64);

    impl Dice {
        fn below(&mut self, n: u64) -> u64 {
            self.0 ^= self.0 << 13;
            self.0 ^= self.0 >> 7;
            self.0 ^= self.0 << 17;
            self.0 % n
        }

        /// A bound as an author writes it: whole, one or two decimals, in mm or deg (as rad).
        fn bound(&mut self) -> f64 {
            let scale = [1.0, 10.0, 100.0][self.below(3) as usize];
            let v = (self.below(72_001) as f64 - 36_000.0) / 100.0;
            let v = (v * scale).round() / scale;
            match self.below(2) {
                0 => v,
                _ => v * std::f64::consts::PI / 180.0,
            }
        }
    }

    // Value: protects=every value taken of a range lies in it and its ends are the bounds themselves; fails_when=rounding puts a sample, or a halfway point between two, outside the range
    #[test]
    fn samples_stay_in_their_range_and_end_on_its_bounds() {
        let mut dice = Dice(0x9e37_79b9_7f4a_7c15);
        for _ in 0..100_000 {
            let (a, b) = (dice.bound(), dice.bound());
            let (lo, hi) = (a.min(b), a.max(b));
            // The counts of a sweep's start, of its cap and of a few steps.
            let n = [1, 4, 16, 399, 1 + dice.below(64) as usize][dice.below(5) as usize];
            for (from, to) in [(lo, hi), (hi, lo)] {
                assert_eq!(sample(from, to, 0, n).to_bits(), from.to_bits());
                assert_eq!(sample(from, to, n, n).to_bits(), to.to_bits());
                let mut last = from;
                for i in 1..=n {
                    let q = sample(from, to, i, n);
                    assert!((lo..=hi).contains(&q), "{from} .. {to}: {i}/{n} is {q}");
                    let even = from + (to - from) * (i as f64 / n as f64);
                    assert!((q - even).abs() <= 1e-9, "{from} .. {to}: {i}/{n} is {q}");
                    let mid = 0.5 * (last + q);
                    assert!((lo..=hi).contains(&mid), "{from} .. {to}: halfway {mid}");
                    last = q;
                }
            }
        }
    }
}
