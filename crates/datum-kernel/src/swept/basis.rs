//! How a spline follows a moved curve or face of a solid that is grown with few poles.
//!
//! A moved face goes along the normals of the face it comes from, so it is as smooth as those, by one derivative less than
//! that face. Where two spans of a cubic meet, what is moved has a jump in its second derivative. A spline without one there
//! comes near it only with ever shorter spans. So the knots of the part become knots here, with the same jumps ([`Joint`]).
//! Between them everything is smooth, and splines of degree five need few spans, and short ones only where the face bends
//! tightly.

use occt_bspl::bsplclib;

use crate::error::{fail, Answer};

/// The degree of the splines through moved points.
pub(super) const DEGREE: usize = 5;
/// Two knots closer than this part of the whole way are one.
const SAME: f64 = 1e-9;
/// No span is shorter than this part of the whole way, and there are no more than so many poles each way, or so many for
/// every joint.
const SHORTEST: f64 = 1.0 / 4096.0;
const MOST: usize = 400;
const MOST_AT_JOINT: usize = 12;
/// A span is no more than so many times as long as the next one: a spline would swing there.
const LONGER: f64 = 4.0;
/// Spans that are off by less than this part of the most wait.
const FIRST: f64 = 64.0;
/// A span is looked at in these places. Near the ends of a single one a spline is off the most.
const LOOKS: [f64; 4] = [0.07, 0.35, 0.65, 0.93];

/// A place at which what a spline follows is not smooth.
#[derive(Clone, Copy, Debug)]
pub(super) struct Joint {
    pub at: f64,
    /// So many derivatives go on without a jump. 0: a kink.
    pub smooth: usize,
}

/// The joints of what is moved along the normals of a spline with these knots, in order.
pub(super) fn joints(knots: &[f64], mults: &[i32], degree: i32) -> Vec<Joint> {
    let inner = 1..knots.len().saturating_sub(1);
    let joint = |i: usize| Joint {
        at: knots[i],
        smooth: (degree - mults[i] - 1).max(0) as usize,
    };
    inner.map(joint).filter(|j| j.smooth < DEGREE).collect()
}

fn nearest(joints: &[Joint], at: f64) -> f64 {
    let far = |j: &&Joint| (j.at - at).abs();
    let nearest = joints.iter().min_by(|a, b| far(a).total_cmp(&far(b)));
    nearest.map_or(at, |j| j.at)
}

/// The knots of a spline, and the places it goes through: as many as it has poles.
#[derive(Clone, Debug)]
pub(super) struct Basis {
    pub knots: Vec<f64>,
    pub mults: Vec<i32>,
    pub places: Vec<f64>,
}

impl Basis {
    /// One span from `from` to `to`, or one between any two kinks.
    pub fn new(from: f64, to: f64, joints: &[Joint]) -> Basis {
        let mut out = Basis {
            knots: vec![from, to],
            mults: vec![DEGREE as i32 + 1; 2],
            places: Vec::new(),
        };
        for joint in joints.iter().filter(|j| j.smooth == 0) {
            out.add(joint.at, DEGREE);
        }
        out.choose_places();
        out
    }

    pub fn spans(&self) -> usize {
        self.knots.len() - 1
    }

    /// Adds a knot, or lets the one that is there have as many jumps.
    fn add(&mut self, at: f64, mult: usize) {
        let near = SAME * (self.knots[self.spans()] - self.knots[0]);
        let k = self.knots.partition_point(|x| *x < at - near);
        match self.knots.get(k) {
            Some(x) if (x - at).abs() <= near => self.mults[k] = self.mults[k].max(mult as i32),
            Some(_) if k > 0 => {
                self.knots.insert(k, at);
                self.mults.insert(k, mult as i32);
            }
            // Beyond the ends there are none.
            _ => {}
        }
    }

    fn flat(&self) -> Vec<f64> {
        let each = self.knots.iter().zip(&self.mults);
        each.flat_map(|(k, m)| std::iter::repeat_n(*k, *m as usize))
            .collect()
    }

    /// Every pole counts most somewhere: that is its place.
    fn choose_places(&mut self) {
        let flat = self.flat();
        let (first, last) = (self.knots[0], self.knots[self.spans()]);
        self.places = (flat[1..flat.len() - 1].windows(DEGREE))
            .map(|w| (w.iter().sum::<f64>() / DEGREE as f64).clamp(first, last))
            .collect();
        let end = self.places.len() - 1;
        (self.places[0], self.places[end]) = (first, last);
    }

    /// The poles of the spline through the rows of `d`, `dim` numbers each, one per place.
    pub fn through(&self, dim: usize, mut d: Vec<f64>) -> Answer<Vec<f64>> {
        let none = vec![0; self.places.len()];
        let made = bsplclib::interpolate(
            DEGREE as i32,
            &self.flat(),
            &self.places,
            &none,
            dim,
            &mut d,
        );
        if made.is_err() {
            fail!("a grown curve could not be fitted");
        }
        Ok(d)
    }

    /// The places in a span at which a spline shows what it is off.
    pub fn looks(&self, span: usize) -> [f64; 4] {
        let (a, b) = (self.knots[span], self.knots[span + 1]);
        LOOKS.map(|w| a + (b - a) * w)
    }

    /// Shorter spans where the spline is off by more than `close`; `off` says by how much, per span. What is off by much
    /// gets several at once. False if nothing can be done.
    ///
    /// A joint becomes a knot like any other first. Where faces follow something smooth its jump is smaller than what
    /// counts. Only where the span beside one is still off, with nothing in between, it gets its jump.
    pub fn divide(&mut self, joints: &[Joint], off: &[f64], close: f64) -> bool {
        let whole = self.knots[self.spans()] - self.knots[0];
        if self.places.len() > MOST.max(MOST_AT_JOINT * joints.len()) {
            return false;
        }
        let near = 2.0 * SAME * whole;
        let mut more: Vec<(f64, usize)> = Vec::new();
        // First where it is farthest off: the rest may be no more than how it swings beside that.
        let least = off.iter().fold(0.0, |most: f64, off| most.max(*off)) / FIRST;
        for (span, off) in off.iter().enumerate() {
            let (a, b) = (self.knots[span], self.knots[span + 1]);
            if *off <= close.max(least) {
                continue;
            }
            let of = |from: f64, to: f64| {
                let first = joints.partition_point(|j| j.at < from);
                let count = joints[first..].iter().take_while(|j| j.at <= to).count();
                &joints[first..first + count]
            };
            let inside = of(a + near, b - near);
            // Of half the length it is off by a sixty-fourth.
            let halvings = ((off / close).log2() / (DEGREE + 1) as f64)
                .ceil()
                .clamp(1.0, 2.0);
            let parts = 1 << halvings as i32;
            let even = (1..parts).map(|k| a + (b - a) * f64::from(k) / f64::from(parts));
            if (1..parts as usize).contains(&inside.len()) {
                more.extend(inside.iter().map(|j| (j.at, 1)));
                continue;
            }
            if !inside.is_empty() {
                more.extend(even.map(|at| (nearest(inside, at), 1)));
                continue;
            }
            let ends = [(span, a), (span + 1, b)]
                .into_iter()
                .filter_map(|(k, at)| {
                    let joint = of(at - near, at + near).first()?;
                    let mult = DEGREE - joint.smooth;
                    (self.mults[k] < mult as i32).then_some((at, mult))
                });
            let count = more.len();
            more.extend(ends);
            if more.len() == count && b - a >= 2.0 * SHORTEST * whole {
                more.extend(even.map(|at| (at, 1)));
            }
        }
        let before = self.mults.iter().sum::<i32>();
        more.into_iter().for_each(|(at, mult)| self.add(at, mult));
        if self.mults.iter().sum::<i32>() == before {
            return false;
        }
        self.even_out();
        self.choose_places();
        true
    }

    /// Divides every span into `count` even ones.
    pub fn split(&mut self, count: usize) {
        for k in self.knots.clone().windows(2) {
            let part = |j: usize| k[0] + (k[1] - k[0]) * j as f64 / count as f64;
            (1..count).for_each(|j| self.add(part(j), 1));
        }
        self.choose_places();
    }

    /// Halves every span with one of the numbers `at`, and the two beside it.
    pub fn finer(&mut self, at: &[f64]) {
        let last = self.spans() - 1;
        let mut is_cut = vec![false; last + 1];
        for x in at {
            let k = self.knots.partition_point(|k| k <= x).clamp(1, last + 1) - 1;
            is_cut[k.saturating_sub(1)..=(k + 1).min(last)].fill(true);
        }
        let middles: Vec<f64> = (self.knots.windows(2).zip(is_cut))
            .filter(|(_, is_cut)| *is_cut)
            .map(|(k, _)| (k[0] + k[1]) / 2.0)
            .collect();
        middles.into_iter().for_each(|at| self.add(at, 1));
        self.even_out();
        self.choose_places();
    }

    fn even_out(&mut self) {
        loop {
            occt_parallel::tick();
            let long: Vec<f64> = self.knots.windows(2).map(|k| k[1] - k[0]).collect();
            let is_too_long = |k: &usize| {
                let beside = [k.checked_sub(1), Some(k + 1)].into_iter().flatten();
                let mut beside = beside.filter_map(|j| long.get(j));
                beside.any(|x| long[*k] > LONGER * x)
            };
            let Some(k) = (0..long.len()).find(is_too_long) else {
                return;
            };
            self.add((self.knots[k] + self.knots[k + 1]) / 2.0, 1);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// How far the spline is off `f`, and how many poles it took.
    fn followed(joints: &[Joint], f: &dyn Fn(f64) -> f64) -> (f64, usize) {
        let mut basis = Basis::new(0.0, 1.0, joints);
        loop {
            let poles = basis.through(1, basis.places.iter().map(|t| f(*t)).collect());
            let poles = poles.unwrap();
            let at = |t: f64| {
                let (flat, mut values) = (basis.flat(), [0.0; 6]);
                let first = bsplclib::eval_bspline_basis(0, 6, &flat, t, false, &mut values, 6);
                let first = first.unwrap() as usize - 1;
                (0..6).map(|k| values[k] * poles[first + k]).sum::<f64>()
            };
            let of_span = |span| {
                let looks: [f64; 4] = basis.looks(span);
                looks
                    .iter()
                    .fold(0.0, |off: f64, t| off.max((at(*t) - f(*t)).abs()))
            };
            let off: Vec<f64> = (0..basis.spans()).map(of_span).collect();
            if !basis.clone().divide(joints, &off, 1e-9) {
                let most = off.iter().fold(0.0, |most: f64, off| most.max(*off));
                return (most, basis.places.len());
            }
            basis.divide(joints, &off, 1e-9);
        }
    }

    #[test]
    fn a_jump_in_a_derivative_takes_a_knot_there() {
        // A cubic of four spans goes on with two derivatives, and what is moved along its normals with one.
        let of_cubic = joints(&[0.0, 0.3, 1.0], &[4, 1, 4], 3);
        assert_eq!(
            (of_cubic.len(), of_cubic[0].at, of_cubic[0].smooth),
            (1, 0.3, 1)
        );
        let f = |t: f64| t + if t > 0.3 { (t - 0.3).powi(2) } else { 0.0 };
        let (off, poles) = followed(&of_cubic, &f);
        assert!(off < 1e-9 && poles == 10, "{off:e} with {poles}");
        let (off, poles) = followed(&[], &f);
        assert!(off < 1e-6 && poles < 100, "{off:e} with {poles}");
        let (off, poles) = followed(&[], &|t| (3.0 * t).sin());
        assert!(off < 1e-9 && poles < 40, "{off:e} with {poles}");
    }

    #[test]
    fn many_joints_that_say_nothing_stay_like_other_knots() {
        let joints: Vec<Joint> = (1..1000)
            .map(|k| Joint {
                at: f64::from(k) / 1000.0,
                smooth: 1,
            })
            .collect();
        let (off, poles) = followed(&joints, &|t| (3.0 * t).sin());
        assert!(off < 1e-9 && poles < 40, "{off:e} with {poles}");
        // Two joints as good as at one place, and a span between them.
        let close = [0.5, 0.5 + 1.5e-9].map(|at| Joint { at, smooth: 0 });
        let (off, _) = followed(&close, &|t| (t - 0.5).abs());
        assert!(off < 1e-8, "{off:e}");
    }

    #[test]
    fn spans_are_not_much_longer_than_the_next_ones() {
        let mut basis = Basis::new(0.0, 8.0, &[]);
        basis.split(8);
        assert_eq!((basis.spans(), basis.places.len()), (8, 13));
        for _ in 0..6 {
            basis.finer(&[0.01]);
        }
        let long: Vec<f64> = basis.knots.windows(2).map(|k| k[1] - k[0]).collect();
        let is_even = |l: &[f64]| l[0] <= LONGER * l[1] && l[1] <= LONGER * l[0];
        assert!(long.windows(2).all(is_even) && long.len() < 40, "{long:?}");
        let kink = Joint { at: 3.0, smooth: 0 };
        let basis = Basis::new(0.0, 8.0, &[kink]);
        assert_eq!(
            (&basis.knots[..], &basis.mults[..]),
            (&[0.0, 3.0, 8.0][..], &[6, 5, 6][..])
        );
        assert!(basis.places.contains(&3.0) && basis.places.len() == 11);
    }
}
