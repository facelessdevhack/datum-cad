//! Numbers with a radius, and rigid motions made of them: every result holds the exact result for
//! every value the operands stand for, rounding included.
//!
//! `c ± r` stands for all reals within `r` of `c`. A sum or product rounds its middle by at most
//! `EPS·|c|`, which goes into the radius; [`up`] covers the rounding of the radius itself. Only
//! `+ − × ÷` of IEEE numbers are used, sine and cosine too, so the result is the same everywhere.

use crate::assembly::Transform;
use std::ops::{Add, Mul, Neg, Sub};

/// Twice the largest relative error of one rounding.
const EPS: f64 = f64::EPSILON;

/// `x ≥ 0`, computed with at most a few thousand roundings, made an upper bound of its exact value.
pub(super) fn up(x: f64) -> f64 {
    x * (1.0 + 4096.0 * EPS) + f64::MIN_POSITIVE
}

/// All reals within `r` of `c`.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub(super) struct Num {
    pub(super) c: f64,
    pub(super) r: f64,
}

impl Num {
    pub(super) const ZERO: Num = Num { c: 0.0, r: 0.0 };
    pub(super) const ONE: Num = Num { c: 1.0, r: 0.0 };
    /// A sine or cosine nothing is known about.
    const ANY: Num = Num { c: 0.0, r: 1.0 };

    pub(super) fn within(c: f64, r: f64) -> Num {
        Num { c, r }
    }

    pub(super) fn exact(c: f64) -> Num {
        Num { c, r: 0.0 }
    }

    /// The largest absolute value.
    pub(super) fn size(self) -> f64 {
        up(self.c.abs() + self.r)
    }

    pub(super) fn low(self) -> f64 {
        -(-self).high()
    }

    pub(super) fn high(self) -> f64 {
        let h = self.c + self.r;
        h + (h.abs() * EPS + f64::MIN_POSITIVE)
    }

    /// Sine and cosine. The middle is brought to within 45° of a quarter turn `k` and the series
    /// are summed there to the powers 19 and 18; what they leave is below `0.8²⁰/20! < 1e-20`.
    /// Away from the middle neither changes by more than its slope `|cos|·r` and `|sin|·r²/2`.
    pub(super) fn sin_cos(self) -> (Num, Num) {
        const QUARTER: Num = Num {
            c: std::f64::consts::FRAC_PI_2,
            r: 6.2e-17,
        };
        if !(self.r < 1.0 && self.c.abs() < 1e6) {
            return (Num::ANY, Num::ANY);
        }
        let k = (self.c / QUARTER.c).round();
        let y = Num::exact(self.c) - Num::exact(k) * QUARTER;
        let y2 = y * y;
        let (mut s, mut c) = (Num::ONE, Num::ONE);
        for j in (1..=9).rev() {
            let n = f64::from(2 * j);
            let of = |d: f64| Num::within(1.0 / d, EPS / d);
            s = Num::ONE - y2 * of(n * (n + 1.0)) * s;
            c = Num::ONE - y2 * of(n * (n - 1.0)) * c;
        }
        let rest = |n: Num| Num::within(n.c, up(n.r + 1e-20));
        let (s, c) = (rest(s * y), rest(c));
        let (s, c) = match k.rem_euclid(4.0) as u8 {
            0 => (s, c),
            1 => (c, -s),
            2 => (-s, -c),
            _ => (-c, s),
        };
        let wide = |of: Num, slope: Num| {
            let r = of.r + slope.size() * self.r + of.size() * self.r * self.r;
            Num::within(of.c, up(r))
        };
        (wide(s, c), wide(c, s))
    }
}

impl Neg for Num {
    type Output = Num;
    fn neg(self) -> Num {
        Num::within(-self.c, self.r)
    }
}

impl Add for Num {
    type Output = Num;
    fn add(self, o: Num) -> Num {
        let c = self.c + o.c;
        Num::within(c, up(self.r + o.r + EPS * c.abs()))
    }
}

impl Sub for Num {
    type Output = Num;
    fn sub(self, o: Num) -> Num {
        self + -o
    }
}

impl Mul for Num {
    type Output = Num;
    fn mul(self, o: Num) -> Num {
        dot([(self, o)])
    }
}

/// The sum of the products of `pairs` (at most a few hundred).
pub(super) fn dot(pairs: impl IntoIterator<Item = (Num, Num)>) -> Num {
    let (mut c, mut r, mut all, mut n) = (0.0, 0.0, 0.0, 0.0);
    for (a, b) in pairs {
        let p = a.c * b.c;
        c += p;
        all += p.abs();
        r += a.c.abs() * b.r + a.r * (b.c.abs() + b.r);
        n += 1.0;
    }
    Num::within(c, up(r + n * EPS * all))
}

/// A rigid motion: the three rows of its turn, each with its shift behind it.
#[derive(Clone, Copy, Debug)]
pub(super) struct Rigid(pub(super) [[Num; 4]; 3]);

impl Rigid {
    pub(super) const STILL: Rigid = {
        let (o, i) = (Num::ZERO, Num::ONE);
        Rigid([[i, o, o, o], [o, i, o, o], [o, o, i, o]])
    };

    /// The true rigid motion nearest to `t`, `None` where `t` is none (a mirror, not finite). A
    /// matrix `R` is at most `‖RᵀR − 1‖` (Frobenius) from a true turn.
    pub(super) fn of(t: &Transform) -> Option<Rigid> {
        let m = &t.rot;
        let mut off = 0.0_f64;
        for i in 0..3 {
            for j in 0..3 {
                let d: f64 = (0..3).map(|k| m[k][i] * m[k][j]).sum();
                off += (d - f64::from(u8::from(i == j))).abs();
            }
        }
        let det = m[0][0] * (m[1][1] * m[2][2] - m[1][2] * m[2][1])
            - m[0][1] * (m[1][0] * m[2][2] - m[1][2] * m[2][0])
            + m[0][2] * (m[1][0] * m[2][1] - m[1][1] * m[2][0]);
        if !(off < 1e-9 && det > 0.0 && t.trans.iter().all(|x| x.is_finite())) {
            return None;
        }
        let r = off + 32.0 * EPS;
        let row = |i: usize| {
            let turn = m[i].map(|c| Num::within(c, r));
            [turn[0], turn[1], turn[2], Num::exact(t.trans[i])]
        };
        Some(Rigid([row(0), row(1), row(2)]))
    }

    pub(super) fn then(&self, o: &Rigid) -> Rigid {
        let mut out = Rigid::STILL;
        for (row, a) in out.0.iter_mut().zip(&self.0) {
            for (j, to) in row.iter_mut().enumerate() {
                *to = dot((0..3).map(|k| (a[k], o.0[k][j])));
            }
            row[3] = row[3] + a[3];
        }
        out
    }

    pub(super) fn inverse(&self) -> Rigid {
        let mut out = Rigid::STILL;
        for i in 0..3 {
            for j in 0..3 {
                out.0[i][j] = self.0[j][i];
            }
            out.0[i][3] = -dot((0..3).map(|k| (self.0[k][i], self.0[k][3])));
        }
        out
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    // Value: protects=sine and cosine of a number with a radius hold the values over the whole of it, at every size and across the quarter turns; fails_when=a series term, the reduction or the widening is wrong, and every proof built on it holds a wrong place; why_new=no numbers with a radius existed; seam=none; no_claim=libm is trusted to 1e-15 here
    #[test]
    fn sine_and_cosine_hold_their_values() {
        let mut worst = 0.0_f64;
        for i in -4000..4000 {
            let at = f64::from(i) * 0.01237;
            for r in [0.0, 1e-9, 1e-3, 0.4, 2.0] {
                let (s, c) = Num::within(at, r).sin_cos();
                for k in -4..=4 {
                    let x = at + r * f64::from(k) / 4.0;
                    for (n, v) in [(s, x.sin()), (c, x.cos())] {
                        assert!(
                            n.low() - 1e-15 <= v && v <= n.high() + 1e-15,
                            "{at} ± {r}: {n:?} without {v}"
                        );
                    }
                }
                if r == 0.0 {
                    worst = worst.max(s.r).max(c.r);
                }
            }
        }
        assert!(worst < 1e-13, "{worst}");
    }
}
