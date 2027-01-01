//! Cubic Bézier fits with fixed end positions and tangent directions.

use super::{Point, Sample};

fn dot(p: Point, q: Point) -> f64 {
    p.0 * q.0 + p.1 * q.1
}

fn delta(p: Point, q: Point) -> Point {
    (p.0 - q.0, p.1 - q.1)
}

pub(super) struct Cubic {
    pub poles: [Point; 4],
    pub error: f64,
    pub relief: f64,
}

/// Coordinates in units of the chord, with its ends at (0,0) and (1,0).
fn ordinate(p: Point, q: Point, x: f64) -> (f64, f64, f64, f64) {
    let (mut lo, mut hi) = (0.0, 1.0);
    for _ in 0..36 {
        let t = (lo + hi) * 0.5;
        let u = 1.0 - t;
        let here = t * (3.0 * u * u * p.0 + t * (3.0 * u * q.0 + t));
        if here < x {
            lo = t;
        } else {
            hi = t;
        }
    }
    let t = (lo + hi) * 0.5;
    let u = 1.0 - t;
    let dx = u * u * p.0 + 2.0 * u * t * (q.0 - p.0) + t * t * (1.0 - q.0);
    let dy = u * u * p.1 + 2.0 * u * t * (q.1 - p.1) - t * t * q.1;
    let (a, b) = (3.0 * t * u * u, 3.0 * t * t * u);
    (a * p.1 + b * q.1, dy / dx, a, b)
}

/// A direct fit or a restart with shorter steps. The initial handle
/// lengths are fractions of those given by the endpoint velocities.
#[derive(Clone, Copy)]
pub(super) enum Step {
    Direct,
    Damped(f64),
}

pub(super) fn cubic(
    at: &impl Fn(f64) -> Sample,
    start: f64,
    end: f64,
    side: f64,
    step: Step,
) -> Cubic {
    let left = at(start);
    let right = at(end);
    let d = delta(right.point, left.point);
    let length = d.0.hypot(d.1);
    let chord = (d.0 / length, d.1 / length);
    let frame = |v| (dot(v, chord), dot(v, (-chord.1, chord.0)));
    let (a, b) = (frame(left.tangent), frame(right.tangent));
    let samples = |k: usize, n: f64| {
        let p = at(start + (end - start) * k as f64 / n).point;
        let (x, y) = frame(delta(p, left.point));
        (x / length, y / length)
    };
    let targets: [Point; 31] = std::array::from_fn(|i| samples(i + 1, 32.0));
    let controls = |l: f64, r: f64| ((a.0 * l, a.1 * l), (1.0 - b.0 * r, -b.1 * r));
    let speed = |t: f64, u: f64| {
        let v = delta(at(t).point, at(t + (u - t) * 1e-4).point);
        (v.0.hypot(v.1) / (length * 3e-4)).clamp(0.001, 0.9)
    };
    // The involute bends left in this frame. Its speed tends to zero
    // on the base circle. The corner bends right.
    let (mut l, mut r) = if a.1 < 0.0 {
        (speed(start, end), speed(end, start))
    } else {
        (1.0 / 3.0, 1.0 / 3.0)
    };
    let rounds = match step {
        Step::Direct => 12,
        Step::Damped(initial) => {
            l *= initial;
            r *= initial;
            20
        }
    };
    // Least squares in the direction across the chord. The slope accounts
    // for the change in Bézier parameter at fixed abscissa.
    for _ in 0..rounds {
        let (p, q) = controls(l, r);
        let (mut aa, mut ab, mut bb, mut ay, mut by) = (0.0, 0.0, 0.0, 0.0, 0.0);
        let mut error = 0.0;
        for (x, y) in targets {
            let (got, slope, first, second) = ordinate(p, q, x);
            error += (got - y).powi(2);
            let u = first * (a.1 - slope * a.0);
            let v = -second * (b.1 - slope * b.0);
            aa += u * u;
            ab += u * v;
            bb += v * v;
            ay += u * (y - got);
            by += v * (y - got);
        }
        let det = aa * bb - ab * ab;
        if det <= 1e-22 {
            break;
        }
        let dl = (ay * bb - by * ab) / det;
        let dr = (by * aa - ay * ab) / det;
        // A full step can jump across a narrow minimum when a
        // generator is nearly tangent to the section plane.
        let adjust = |fraction: f64| {
            [
                (l + fraction * dl).clamp(0.001, 0.9),
                (r + fraction * dr).clamp(0.001, 0.9),
            ]
        };
        let [left, right] = match step {
            Step::Direct => adjust(1.0),
            Step::Damped(_) => {
                let better = (0..10).find_map(|k| {
                    let next = adjust(0.5_f64.powi(k));
                    let (p, q) = controls(next[0], next[1]);
                    let loss: f64 = targets
                        .iter()
                        .map(|&(x, y)| (ordinate(p, q, x).0 - y).powi(2))
                        .sum();
                    (loss < error).then_some(next)
                });
                let Some(next) = better else {
                    break;
                };
                next
            }
        };
        (l, r) = (left, right);
        if dl.abs() + dr.abs() < 1e-9 {
            break;
        }
    }
    let (p, q) = controls(l, r);
    let mut relief = 0.0_f64;
    let error = (1..128)
        .map(|k| {
            let (x, y) = samples(k, 128.0);
            let off = (ordinate(p, q, x).0 - y) * length;
            relief = relief.max(-side * off);
            off.abs()
        })
        .try_fold(0.0_f64, |worst, e| e.is_finite().then_some(worst.max(e)))
        .unwrap_or(f64::INFINITY);
    let control = |s: Sample, t: f64| {
        (
            s.point.0 + t * length * s.tangent.0,
            s.point.1 + t * length * s.tangent.1,
        )
    };
    Cubic {
        poles: [
            left.point,
            control(left, l),
            control(right, -r),
            right.point,
        ],
        error,
        relief,
    }
}
