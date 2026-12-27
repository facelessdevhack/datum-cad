// Written for datum, not from Open CASCADE Technology: see NOTICE.
//! Not a port: splines of a degree above [`MOST_FOR_POWERS`].
//!
//! OCCT makes divided differences of the poles, and from them the powers of the parameter over a span. Both cancel out
//! more digits with every degree: a surface of degree 25 was 0.003 mm off, a rational one 0.02 mm. Here nothing but means
//! of the poles is taken: the poles that the polynomial of one span has on that span alone (Bernstein's), and those of its
//! derivatives.

use crate::MAX_DEGREE;

/// Up to this degree everything is OCCT's: 14 is the highest that it makes itself, and there a surface is off by less than
/// 1e-7 of its size.
pub const MOST_FOR_POWERS: i32 = 14;

/// What `Bohm` gives: the value and the derivatives 1 to `n` at `u` in place of the first of the local `poles`, each
/// `dim` numbers. (`knots`: those of the span, `degree` on either side of it.)
pub(crate) fn derivatives(u: f64, degree: i32, n: i32, knots: &[f64], dim: usize, poles: &mut [f64]) {
    let degree = degree as usize;
    // Those of the derivative that comes next, from `k` on.
    let mut own = poles[..(degree + 1) * dim].to_vec();
    let mut mixed = own.clone();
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
            mix(u, degree, round, knots, dim, &mut mixed);
        }
        poles[k * dim..(k + 1) * dim].copy_from_slice(&mixed[degree * dim..]);
    }
}

/// One round of de Boor's scheme: every pole from `round` on becomes a mean of itself and the one before it.
fn mix(u: f64, degree: usize, round: usize, knots: &[f64], dim: usize, poles: &mut [f64]) {
    for j in (round..=degree).rev() {
        let (low, high) = (knots[j - 1], knots[j + degree - round]);
        let part = (u - low) / (high - low);
        for c in j * dim..(j + 1) * dim {
            poles[c] = (1.0 - part) * poles[c - dim] + part * poles[c];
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
            mix(if round <= i { end } else { start }, degree, round, knots, dim, &mut mixed);
        }
        poles[i * dim..(i + 1) * dim].copy_from_slice(&mixed[degree * dim..]);
    }
}

/// The value and the derivatives up to `last` (at most 3) at `t` in 0..1 of the polynomial with these `poles`, each `dim`
/// numbers.
pub(crate) fn evaluate(t: f64, last: i32, degree: i32, dim: usize, poles: &[f64], out: &mut [f64]) {
    let degree = degree as usize;
    for (k, out) in out.chunks_exact_mut(dim).take(last as usize + 1).enumerate() {
        out.fill(0.0);
        if k > degree {
            continue;
        }
        // How much of each pole is in it. Those of a derivative are differences of one degree less.
        let mut parts = [0.0; MAX_DEGREE + 1];
        parts[0] = 1.0;
        for d in 1..=degree - k {
            for j in (0..=d).rev() {
                let before = if j > 0 { parts[j - 1] } else { 0.0 };
                parts[j] = (1.0 - t) * parts[j] + t * before;
            }
        }
        for d in degree - k + 1..=degree {
            for j in (0..=d).rev() {
                let before = if j > 0 { parts[j - 1] } else { 0.0 };
                parts[j] = d as f64 * (before - parts[j]);
            }
        }
        for (part, pole) in parts.iter().zip(poles.chunks_exact(dim)).take(degree + 1) {
            for (out, x) in out.iter_mut().zip(pole) {
                *out += part * x;
            }
        }
    }
}
