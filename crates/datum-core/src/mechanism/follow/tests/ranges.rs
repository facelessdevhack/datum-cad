//! Ranges of the joints no driver moves: they say which way a linkage goes where it can go two,
//! and which positions no way leads to.

use super::ways::{mixed, written_with};
use super::*;

const HALF: f64 = std::f64::consts::PI;

/// A parallelogram: ground and rod, crank and rocker of one length each.
#[derive(Clone, Copy, Debug)]
struct Parallel(FourBar);

impl Parallel {
    /// The angles of the rocker, of the rod on the crank and of the rod on the rocker, counted
    /// from the drawn pose, with the crank at `to`: up to the flat pose at `flat` parallel, and
    /// `folded` past it.
    fn joints(&self, flat: f64, to: f64, folded: bool) -> [f64; 3] {
        let l = &self.0;
        let at = |angle: f64, folded: bool| {
            let pin = l.pose(angle).0;
            let rod = match folded {
                true => 2.0 * (-pin[1]).atan2(l.ground - pin[0]),
                false => 0.0,
            };
            let far = [pin[0] + l.rod * rod.cos(), pin[1] + l.rod * rod.sin()];
            let rocker = far[1].atan2(far[0] - l.ground);
            [rocker, rod - angle, rod - rocker]
        };
        let from = at(l.drawn, false);
        let mut turned = from;
        let steps = 2000;
        for (a, b, folded) in [(l.drawn, flat, false), (flat, to, folded)] {
            for k in 1..=steps {
                let now = at(a + (b - a) * f64::from(k) / f64::from(steps), folded);
                for (t, now) in turned.iter_mut().zip(now) {
                    *t += wrap_angle(now - *t);
                }
            }
        }
        [0, 1, 2].map(|k| turned[k] - from[k])
    }
}

/// How far `x` is inside the range (rad; below 0: outside), a turn being itself again.
fn inside(x: f64, (lo, hi): (f64, f64)) -> f64 {
    let turns = [-1.0, 0.0, 1.0].map(|n| x + n * 2.0 * HALF);
    let deep = turns.map(|x| (x - lo).min(hi - x));
    deep.into_iter().fold(f64::NEG_INFINITY, f64::max)
}

#[test]
fn ranges_decide_between_two_ways_and_forbid_both() {
    // Value: protects=a parallelogram past its flat pose goes the way that the ranges of its passive
    // joints leave there, is undecided where they leave both and a pose is in them, and fails with
    // the joint where every pose is out of them, for joints in any order and either way round;
    // fails_when=the range of a joint is read with the wrong sign, on the wrong turn, or for the
    // joints of the tree alone; why_new=the random linkages had ranges on the crank only;
    // seam=Leg::beyond
    let mut random = Random(0x5eed_0013);
    let made = rounds(40);
    let (mut led, mut open, mut forbidden, mut before) = (0, 0, 0, 0);
    let mut tried = 0;
    while tried < made {
        let ground = random.between(20.0, 100.0);
        let ratio = match random.sign() > 0.0 {
            true => random.between(0.2, 0.8),
            false => random.between(1.25, 3.0),
        };
        let drawn = random.between(0.4, 2.7) * random.sign();
        let crank = ground * ratio;
        let line = (-crank * drawn.sin()).atan2(ground - crank * drawn.cos());
        let l = Parallel(FourBar {
            ground,
            crank,
            rod: ground,
            rocker: crank,
            drawn,
            side: -line.signum(),
        });
        // The flat pose with the cranks along the ground, or the one with them away from it.
        let flat = [0.0, drawn.signum() * HALF][usize::from(random.sign() > 0.0)];
        let on = (flat - drawn).signum();
        let to = flat + on * random.between(0.1, 2.9);
        let at_flat = l.joints(flat, flat, false);
        // One to three of the passive joints have a range; an end of it may be the flat pose.
        let ranges = [0, 1, 2].map(|k| {
            let v = at_flat[k];
            let more = random.between(0.3, 3.0);
            let more = if random.sign() > 0.0 { 0.0 } else { more };
            let other = random.between(0.05, 2.0);
            let (lo, hi) = (v.min(0.0), v.max(0.0));
            let range = match v > 0.0 {
                true => (lo - other, hi + more),
                false => (lo - more, hi + other),
            };
            (random.between(0.0, 3.0) > 1.5 && range.1 - range.0 < 6.2).then_some(range)
        });
        let depth = |turned: [f64; 3]| {
            let of = |k: usize| ranges[k].map_or(9.0, |r| inside(turned[k], r));
            (0..3).map(of).fold(f64::INFINITY, f64::min)
        };
        let past = flat + on * 1e-3;
        let near = [false, true].map(|folded| depth(l.joints(flat, past, folded)) > -1e-9);
        let ends = [false, true].map(|folded| l.joints(flat, to, folded));
        let there = ends.map(depth);
        if ranges.iter().all(Option::is_none) || there.iter().any(|d| d.abs() < 1e-3) {
            continue;
        }
        tried += 1;
        let (order, turned) = mixed(&mut random);
        let mut lines = [""; 4].map(str::to_string);
        for (k, range) in ranges.iter().enumerate() {
            if let &Some((lo, hi)) = range {
                let (lo, hi) = if turned[k + 1] { (-hi, -lo) } else { (lo, hi) };
                lines[k + 1] = format!(", {:.12}deg, {:.12}deg", lo.to_degrees(), hi.to_degrees());
            }
        }
        let d = design_of(&written_with(&l.0, order, turned, lines));
        let g = build_graph(&d);
        let place = |k: usize| order.iter().position(|&o| o == k).expect("a joint");
        let sign = |k: usize| if turned[k] { -1.0 } else { 1.0 };
        let what = || format!("{l:?} {flat} {to} {ranges:?} {order:?} {turned:?}");
        // Off the pose with the rod turned by `rod`.
        let far = |placed: &[Transform], angle: f64, rod: f64| {
            off(&placed[2], rod, l.0.pose(drawn).0, l.0.pose(angle).0)
        };
        let short = flat - on * 0.05;
        let (found, placed) = solved(&d, &g, (place(0), 0, sign(0) * (short - drawn)));
        assert!(
            found.reached() && far(&placed, short, 0.0) < 1e-4,
            "{}",
            what()
        );
        before += 1;

        let (found, placed) = solved(&d, &g, (place(0), 0, sign(0) * (to - drawn)));
        let why = found.stop.as_ref().map(|s| s.why);
        match near {
            [true, false] | [false, true] => {
                let folded = near[1];
                let rod = if folded {
                    ends[1][1] + (to - drawn)
                } else {
                    0.0
                };
                let off = far(&placed, to, rod);
                assert!(found.reached() && off < 1e-4, "{off} {why:?} {}", what());
                led += 1;
            }
            _ if there.iter().any(|d| *d > 0.0) => {
                assert_eq!(why, Some(Halt::TwoWays), "{}", what());
                open += 1;
            }
            _ => {
                assert_eq!(why, Some(Halt::OutOfRange), "{}", what());
                let beyond = &found.stop.as_ref().expect("a stop").beyond;
                assert!(!beyond.is_empty(), "{}", what());
                // What it says is what one of the two ways reaches, all of it.
                let of_way = |end: &[f64; 3]| {
                    let mut said = beyond.iter();
                    said.all(|&(j, x)| {
                        let k = order[j];
                        k > 0
                            && wrap_angle(sign(k) * x - end[k - 1]).abs() < 1e-5
                            && ranges[k - 1].is_some_and(|r| inside(end[k - 1], r) < 0.0)
                    })
                };
                assert!(ends.iter().any(of_way), "{beyond:?} {ends:?} {}", what());
                forbidden += 1;
            }
        }
    }
    eprintln!("ranges: {before} before, {led} led, {open} two ways, {forbidden} forbidden");
    assert!(
        led.min(open).min(forbidden) * 12 >= made,
        "{led} {open} {forbidden}"
    );
}
