// Written for datum, not from Open CASCADE Technology: see NOTICE.
//! Not a port: splines of a degree above [`MOST_FOR_POWERS`].
//!
//! OCCT makes divided differences of the poles, and from them the powers of the parameter over a span. Both cancel out
//! more digits with every degree: a surface of degree 25 was 0.003 mm off, a rational one 0.02 mm. Here nothing but means
//! of the poles is taken: the poles that the polynomial of one span has on that span alone (Bernstein's), and those of its
//! derivatives.

use crate::MAX_DEGREE;

/// Up to this degree everything is OCCT's, and there a surface is off by less than 1e-7 of its size. Its approximations go no
/// higher. A face that is extended for a fillet may have 21, a filling the degree that is asked for, and a file any up to 25.
pub const MOST_FOR_POWERS: i32 = 14;

/// What `Bohm` gives: the value and the derivatives 1 to `n` at `u` in place of the first of the local `poles`, each
/// `dim` numbers. (`knots`: those of the span, `degree` on either side of it.)
pub(crate) fn derivatives(u: f64, degree: i32, n: i32, knots: &[f64], dim: usize, poles: &mut [f64]) {
    let degree = degree as usize;
    // Those of the derivative that comes next, from `k` on.
    let mut own = poles[..(degree + 1) * dim].to_vec();
    let mut mixed = own.clone();
    // (Far outside of the span the terms are infinite, of both signs. Their scale is taken out.)
    let (start, end) = (knots[degree - 1], knots[degree]);
    let scale = ((u - start).abs().max((u - end).abs()) / (end - start)).max(1.0);
    for k in 0..=(n.max(0) as usize).min(degree) {
        if k > 0 {
            for j in (k..=degree).rev() {
                let by = (degree + 1 - k) as f64 / (knots[j + degree - k] - knots[j - 1]);
                for c in j * dim..(j + 1) * dim {
                    own[c] = (own[c] - own[c - dim]) * by;
                }
            }
        }
        mixed.copy_from_slice(&own);
        for round in k + 1..=degree {
            mix(u, degree, round, scale, knots, dim, &mut mixed);
        }
        for (pole, x) in poles[k * dim..(k + 1) * dim].iter_mut().zip(&mixed[degree * dim..]) {
            *pole = scaled(*x, scale, degree - k);
        }
    }
}

/// `x` times the `n`-th power of `scale`, which may be infinite.
fn scaled(x: f64, scale: f64, n: usize) -> f64 {
    if scale == 1.0 || x == 0.0 {
        return x;
    }
    x * scale.powi(n as i32)
}

/// One round of de Boor's scheme: every pole from `round` on becomes a mean of itself and the one before it, over `scale`.
/// The mean of two that are the same is that one, and so is the one at either end.
fn mix(u: f64, degree: usize, round: usize, scale: f64, knots: &[f64], dim: usize, poles: &mut [f64]) {
    for j in (round..=degree).rev() {
        let (low, high) = (knots[j - 1], knots[j + degree - round]);
        let part = (u - low) / (high - low);
        let (near_first, other) = (part <= 0.5, (1.0 - part) / scale);
        for c in j * dim..(j + 1) * dim {
            let (first, last) = (poles[c - dim], poles[c]);
            let way = last - first;
            poles[c] = if near_first { first / scale + part / scale * way } else { last / scale - other * way };
        }
    }
}

/// The poles on the span alone, in place of the local `poles`.
pub(crate) fn poles_of_span(degree: i32, knots: &[f64], dim: usize, poles: &mut [f64]) {
    let degree = degree as usize;
    let (start, end) = (knots[degree - 1], knots[degree]);
    let own = poles[..(degree + 1) * dim].to_vec();
    let mut mixed = own.clone();
    for i in 0..=degree {
        mixed.copy_from_slice(&own);
        for round in 1..=degree {
            mix(if round <= i { end } else { start }, degree, round, 1.0, knots, dim, &mut mixed);
        }
        poles[i * dim..(i + 1) * dim].copy_from_slice(&mixed[degree * dim..]);
    }
}

/// The value and the derivatives up to `last` (at most 3) at `t` in 0..1 of the polynomial with these `poles`, each `dim`
/// numbers.
pub(crate) fn evaluate(t: f64, last: i32, degree: i32, dim: usize, poles: &[f64], out: &mut [f64]) {
    let degree = degree as usize;
    let scale = t.abs().max((1.0 - t).abs()).max(1.0);
    let (before_t, after_t) = ((1.0 - t) / scale, t / scale);
    let last = last as usize;
    // How much of each pole is in the value, and of each pole of a derivative in that. Those have one degree less each.
    let mut parts = [[0.0; MAX_DEGREE + 1]; 4];
    for (k, parts) in parts.iter_mut().enumerate().take(last.min(degree) + 1) {
        parts[0] = 1.0;
        for d in 1..=degree - k {
            for j in (0..=d).rev() {
                let before = if j > 0 { parts[j - 1] } else { 0.0 };
                parts[j] = before_t * parts[j] + after_t * before;
            }
        }
    }
    let mut own = [0.0; MAX_DEGREE + 1];
    for c in 0..dim {
        for (own, pole) in own.iter_mut().zip(poles.chunks_exact(dim)).take(degree + 1) {
            *own = pole[c];
        }
        for k in 0..=last {
            if k > degree {
                out[k * dim + c] = 0.0;
                continue;
            }
            // (The differences of the poles, not of their parts: poles that are the same have none.)
            if k > 0 {
                for i in 0..=degree - k {
                    own[i] = (degree + 1 - k) as f64 * (own[i + 1] - own[i]);
                }
            }
            let sum: f64 = own.iter().zip(&parts[k]).take(degree + 1 - k).map(|(x, part)| part * x).sum();
            out[k * dim + c] = scaled(sum, scale, degree - k);
        }
    }
}
