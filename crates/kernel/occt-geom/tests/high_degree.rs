// Written for datum, not from Open CASCADE Technology: see NOTICE.
//! Splines of degree 15 to 25 against polynomials with a formula. Over one span that is the one with a single pole. Over
//! several it is (a t + b)^n, whose poles are the products of a t + b at the n knots that belong to each. OCCT is up to
//! 0.02 mm off here.
use std::sync::Arc;

use occt_geom::geom2d::{BSplineCurve2d, HCurve2d};
use occt_geom::{
    BSplineCurve, BSplineSurface, Curve, Geom2dAdaptorCurve, GeomAdaptorCurve, GeomAdaptorSurface, GeomCurve, GeomSurface,
    Surface,
};
use occt_gp::{Pnt, Pnt2d};

/// Knots over 0 to 1: `inner` ones between, each once.
struct Knots {
    degree: i32,
    knots: Vec<f64>,
    mults: Vec<i32>,
}

impl Knots {
    fn new(degree: i32, inner: &[f64]) -> Knots {
        let knots = [&[0.0], inner, &[1.0]].concat();
        let mut mults = vec![1; knots.len()];
        (mults[0], mults[inner.len() + 1]) = (degree + 1, degree + 1);
        Knots { degree, knots, mults }
    }
    /// The knots of each pole.
    fn of_poles(&self) -> Vec<Vec<f64>> {
        let n = self.degree as usize;
        let all: Vec<f64> = self.knots.iter().zip(&self.mults).flat_map(|(k, m)| vec![*k; *m as usize]).collect();
        all[1..all.len() - 1].windows(n).map(<[f64]>::to_vec).collect()
    }
}

fn product(knots: &[f64], a: f64, b: f64) -> f64 {
    knots.iter().map(|t| a * t + b).product()
}

fn mean(knots: &[f64]) -> f64 {
    knots.iter().sum::<f64>() / knots.len() as f64
}

/// (a t + b)^n and its first three derivatives.
fn power(a: f64, b: f64, n: i32, t: f64) -> [f64; 4] {
    let mut factor = 1.0;
    std::array::from_fn(|k| {
        let value = factor * (a * t + b).powi(n - k as i32);
        factor *= f64::from(n - k as i32) * a;
        value
    })
}

/// What the pole in the middle adds to a curve of one span, and the first three derivatives of that.
fn bump(n: i32, t: f64) -> [f64; 4] {
    fn part(i: i32, n: i32, t: f64) -> f64 {
        if i < 0 || i > n {
            return 0.0;
        }
        let ways: f64 = (1..=i).map(|k| f64::from(n - i + k) / f64::from(k)).product();
        ways * t.powi(i) * (1.0 - t).powi(n - i)
    }
    let of = |i: i32, m: i32| part(i, m, t);
    let (i, by) = (n / 2, |k: i32| (0..k).map(|k| f64::from(n - k)).product::<f64>());
    [
        of(i, n),
        by(1) * (of(i - 1, n - 1) - of(i, n - 1)),
        by(2) * (of(i - 2, n - 2) - 2.0 * of(i - 1, n - 2) + of(i, n - 2)),
        by(3) * (of(i - 3, n - 3) - 3.0 * of(i - 2, n - 3) + 3.0 * of(i - 1, n - 3) - of(i, n - 3)),
    ]
}

/// The poles of the function that is looked at, and what it and its derivatives are at `t`.
fn heights(k: &Knots) -> Vec<f64> {
    let of = k.of_poles();
    match k.knots.len() {
        2 => (0..=k.degree).map(|i| f64::from(u8::from(i == k.degree / 2))).collect(),
        _ => of.iter().map(|t| product(t, 2.0, -1.0)).collect(),
    }
}

fn height(k: &Knots, t: f64) -> [f64; 4] {
    match k.knots.len() {
        2 => bump(k.degree, t),
        _ => power(2.0, -1.0, k.degree, t),
    }
}

fn near(got: [f64; 3], want: [f64; 3], room: f64, what: &str) {
    let off = (0..3).map(|i| (got[i] - want[i]).abs()).fold(0.0, f64::max);
    assert!(off <= room, "{what}: {got:?} for {want:?}, {off:.1e} off");
}

const DEGREES: [i32; 6] = [14, 15, 17, 20, 23, 25];

fn places() -> impl Iterator<Item = f64> {
    (0..=60).map(|i| f64::from(i) / 60.0)
}

#[test]
fn curves_follow_their_formula() {
    for degree in DEGREES {
        for inner in [&[][..], &[0.31, 0.32, 0.8]] {
            let k = Knots::new(degree, inner);
            let of = k.of_poles();
            // (60 t, 10 f(t), 0), and that divided by 1 + t^n.
            let above: Vec<[f64; 2]> = of.iter().zip(heights(&k)).map(|(t, y)| [60.0 * mean(t), 10.0 * y]).collect();
            let weights: Vec<f64> = of.iter().map(|t| 1.0 + product(t, 1.0, 0.0)).collect();
            let plain = |p: &[f64; 2]| Pnt::new(p[0], p[1], 0.0);
            let (knots, mults) = (k.knots.clone(), k.mults.clone());
            let curve = BSplineCurve::new(above.iter().map(plain).collect(), knots, mults, degree, false).unwrap();
            let divided = above.iter().zip(&weights).map(|(p, w)| Pnt::new(p[0] / w, p[1] / w, 0.0)).collect();
            let (knots, mults) = (k.knots.clone(), k.mults.clone());
            let rational = BSplineCurve::new_rational(divided, weights, knots, mults, degree, false, false).unwrap();
            let flat = above.iter().map(|p| Pnt2d::new(p[0], p[1])).collect();
            let flat = BSplineCurve2d::new(flat, k.knots.clone(), k.mults.clone(), degree, false).unwrap();
            let [curve, rational] = [curve, rational].map(|c| Arc::new(Curve::from(c)));
            let flat = HCurve2d::new(flat.into());
            let open = |c| GeomAdaptorCurve::with_bounds(c, 0.0, 1.0).unwrap();
            let (of_curve, of_rational) = (open(&curve), open(&rational));
            let of_flat = Geom2dAdaptorCurve::with_bounds(&flat, 0.0, 1.0).unwrap();
            for t in places() {
                let what = format!("degree {degree}, {} knots, at {t}", inner.len());
                let y = height(&k, t).map(|y| 10.0 * y);
                let want = [[60.0 * t, y[0], 0.0], [60.0, y[1], 0.0], [0.0, y[2], 0.0], [0.0, y[3], 0.0]];
                let room = |k: usize| 1e-8 * f64::from(degree).powi(2 * k as i32);
                let got = of_curve.d3(t).unwrap();
                for (k, got) in [got.p.xyz(), got.d1.xyz(), got.d2.xyz(), got.d3.xyz()].iter().enumerate() {
                    near(got.to_array(), want[k], room(k), &format!("{what}, derivative {k}"));
                }
                near(of_curve.value(t).unwrap().xyz().to_array(), want[0], room(0), &what);
                let got = GeomCurve::d1(&*curve, t).unwrap();
                near(got.p.xyz().to_array(), want[0], room(0), &format!("{what}, of the curve itself"));
                near(got.d1.xyz().to_array(), want[1], room(1), &format!("{what}, of the curve itself"));
                let got = of_flat.d1(t).unwrap();
                near([got.p.x(), got.p.y(), 0.0], want[0], room(0), &format!("{what}, flat"));
                near([got.d1.x(), got.d1.y(), 0.0], want[1], room(1), &format!("{what}, flat"));
                let w = power(1.0, 0.0, degree, t);
                let w = [1.0 + w[0], w[1]];
                let p = want[0].map(|x| x / w[0]);
                let d = std::array::from_fn(|i| (want[1][i] - p[i] * w[1]) / w[0]);
                let got = of_rational.d1(t).unwrap();
                near(got.p.xyz().to_array(), p, room(0), &format!("{what}, rational"));
                near(got.d1.xyz().to_array(), d, room(1), &format!("{what}, rational"));
            }
        }
    }
}

#[test]
fn surfaces_follow_their_formula() {
    for (du, dv) in [(14, 14), (15, 15), (20, 20), (25, 25), (25, 1), (1, 25), (3, 20), (22, 14)] {
        for inner in [&[][..], &[0.4, 0.45]] {
            let (u, v) = (Knots::new(du, inner), Knots::new(dv, &inner[..inner.len() / 2]));
            let (of_u, of_v) = (u.of_poles(), v.of_poles());
            let nb_v = of_v.len();
            // (60 u, 20 v, 100 f(u) g(v)), and that divided by 1 + u^n v^m.
            let (mut plain, mut divided, mut weights) = (Vec::new(), Vec::new(), Vec::new());
            for (a, f) in of_u.iter().zip(heights(&u)) {
                for (b, g) in of_v.iter().zip(heights(&v)) {
                    let (x, y, z) = (60.0 * mean(a), 20.0 * mean(b), 100.0 * f * g);
                    let w = 1.0 + product(a, 1.0, 0.0) * product(b, 1.0, 0.0);
                    plain.push(Pnt::new(x, y, z));
                    divided.push(Pnt::new(x / w, y / w, z / w));
                    weights.push(w);
                }
            }
            let (ku, kv, mu, mv) = (&u.knots, &v.knots, &u.mults, &v.mults);
            let surface = BSplineSurface::new(&plain, nb_v, ku, kv, mu, mv, du, dv, false, false).unwrap();
            let rational =
                BSplineSurface::new_rational(&divided, &weights, nb_v, ku, kv, mu, mv, du, dv, false, false).unwrap();
            let [surface, rational] = [surface, rational].map(|s| Arc::new(Surface::from(s)));
            let open = |s| GeomAdaptorSurface::with_bounds(s, 0.0, 1.0, 0.0, 1.0, 0.0, 0.0).unwrap();
            let (of_surface, of_rational) = (open(&surface), open(&rational));
            for s in places().step_by(3) {
                for t in places().step_by(4) {
                    let what = format!("{du} x {dv}, {} knots, at {s}, {t}", inner.len());
                    let (f, g) = (height(&u, s), height(&v, t));
                    let z = |i: usize, j: usize| 100.0 * f[i] * g[j];
                    let want = [[60.0 * s, 20.0 * t, z(0, 0)], [60.0, 0.0, z(1, 0)], [0.0, 20.0, z(0, 1)]];
                    let room = |k: i32| 1e-6 * f64::from(du.max(dv)).powi(2 * k);
                    let got = of_surface.d2(s, t).unwrap();
                    for (got, want, k) in [
                        (got.p.xyz(), want[0], 0),
                        (got.d1u.xyz(), want[1], 1),
                        (got.d1v.xyz(), want[2], 1),
                        (got.d2u.xyz(), [0.0, 0.0, z(2, 0)], 2),
                        (got.d2v.xyz(), [0.0, 0.0, z(0, 2)], 2),
                        (got.d2uv.xyz(), [0.0, 0.0, z(1, 1)], 2),
                    ] {
                        near(got.to_array(), want, room(k), &format!("{what}, derivative {k}"));
                    }
                    near(of_surface.d0(s, t).unwrap().xyz().to_array(), want[0], room(0), &what);
                    let itself = GeomSurface::d1(&*surface, s, t).unwrap();
                    for (k, got) in [itself.p.xyz(), itself.d1u.xyz(), itself.d1v.xyz()].iter().enumerate() {
                        near(got.to_array(), want[k], room(1), &format!("{what}, of the surface itself"));
                    }
                    let (a, b) = (power(1.0, 0.0, du, s), power(1.0, 0.0, dv, t));
                    let w = [1.0 + a[0] * b[0], a[1] * b[0], a[0] * b[1]];
                    let p = want[0].map(|x| x / w[0]);
                    let got = of_rational.d1(s, t).unwrap();
                    near(got.p.xyz().to_array(), p, room(0), &format!("{what}, rational"));
                    for (got, k) in [(got.d1u, 1), (got.d1v, 2)] {
                        let d = std::array::from_fn(|i| (want[k][i] - p[i] * w[k]) / w[0]);
                        near(got.xyz().to_array(), d, room(1), &format!("{what}, rational"));
                    }
                }
            }
        }
    }
}

/// A round of a closed one is the same curve once its knots are written out.
#[test]
fn closed_curves_go_round() {
    for degree in [14, 15, 21, 25] {
        let nb = 30;
        let pole = |i: i32| {
            let (sin, cos) = (f64::from(i) * std::f64::consts::TAU / f64::from(nb)).sin_cos();
            Pnt::new(20.0 * cos, 20.0 * sin, if i % 3 == 0 { 5.0 } else { 0.0 })
        };
        let knots: Vec<f64> = (0..=nb).map(f64::from).collect();
        let mults = vec![1; nb as usize + 1];
        let closed = BSplineCurve::new((0..nb).map(pole).collect(), knots, mults, degree, true).unwrap();
        let mut open = closed.clone();
        open.set_not_periodic();
        let [closed, open] = [closed, open].map(|c| Arc::new(Curve::from(c)));
        let closed = GeomAdaptorCurve::new(&closed).unwrap();
        let open = GeomAdaptorCurve::new(&open).unwrap();
        for i in 0..200 {
            let t = f64::from(i) * f64::from(nb) / 200.0;
            let (a, b) = (closed.d1(t).unwrap(), open.d1(t).unwrap());
            near(a.p.xyz().to_array(), b.p.xyz().to_array(), 1e-8, &format!("degree {degree} at {t}"));
            near(a.d1.xyz().to_array(), b.d1.xyz().to_array(), 1e-6, &format!("degree {degree} at {t}"));
        }
    }
}

/// Whoever asks for the box of a curve without ends asks this far. An infinite place is right there, and no number is not.
#[test]
fn far_outside_a_curve_is_infinite_and_still_a_number() {
    for degree in [15, 19, 25] {
        let poles = (0..=degree).map(|i| Pnt::new(f64::from(i), f64::from(i * i % 7), 0.0)).collect();
        let curve = BSplineCurve::new(poles, vec![0.0, 1.0], vec![degree + 1; 2], degree, false).unwrap();
        let curve = Arc::new(Curve::from(curve));
        let of_curve = GeomAdaptorCurve::with_bounds(&curve, -2e100, 2e100).unwrap();
        for t in [-2e100, -1e10, -3.0, 4.0, 2e100] {
            for d in [of_curve.d1(t).unwrap(), GeomCurve::d1(&*curve, t).unwrap()] {
                let y = [d.p.y(), d.d1.y()];
                assert!(!y.iter().any(|y| y.is_nan()), "degree {degree} at {t}: {y:?}");
                assert_eq!(y[0].is_infinite(), t.abs() > 1e99, "degree {degree} at {t}: {y:?}");
            }
        }
    }
}

/// A patch far from 0 has the place of its parameter, however few digits that has left over the patch.
#[test]
fn a_patch_far_from_zero_keeps_its_places() {
    let (start, step) = (2f64.powi(32), 2f64.powi(-20));
    let poles: Vec<Pnt> = (0..=15).flat_map(|i| [0, 1].map(|j| Pnt::new(f64::from(i), f64::from(j), 0.0))).collect();
    let ends = [start, start + 1025.0 * step];
    let surface = BSplineSurface::new(&poles, 2, &ends, &[0.0, 1.0], &[16, 16], &[2, 2], 15, 1, false, false).unwrap();
    let surface = Arc::new(Surface::from(surface));
    let of_surface = GeomAdaptorSurface::with_bounds(&surface, ends[0], ends[1], 0.0, 1.0, 0.0, 0.0).unwrap();
    for k in [0, 1, 511, 512, 513, 1024, 1025] {
        let u = start + f64::from(k) * step;
        let want = [15.0 * f64::from(k) / 1025.0, 0.5, 0.0];
        near(of_surface.d0(u, 0.5).unwrap().xyz().to_array(), want, 1e-12, &format!("place {k}"));
        near(of_surface.d1(u, 0.5).unwrap().p.xyz().to_array(), want, 1e-12, &format!("place {k}, with derivatives"));
    }
    let (us, vs) = ([0, 1, 511, 512, 513, 1025].map(|k| start + f64::from(k) * step), [0.0, 0.25, 0.5, 1.0]);
    let grid = occt_geom::grid_eval::surface_grid_geom(&surface, &us, &vs).unwrap();
    for (i, k) in [0, 1, 511, 512, 513, 1025].into_iter().enumerate() {
        let want = [15.0 * f64::from(k) / 1025.0, 0.25, 0.0];
        near(grid.value(i + 1, 2).xyz().to_array(), want, 1e-12, &format!("place {k} of a grid"));
    }
}

/// Where all poles have one height the curve has no slope, over the shortest span.
#[test]
fn a_level_curve_has_no_slope() {
    for degree in [15, 25] {
        let poles = (0..=degree).map(|i| Pnt::new(f64::from(i), 100.0, 0.0)).collect();
        let curve = BSplineCurve::new(poles, vec![0.0, 1.0 / 4096.0], vec![degree + 1; 2], degree, false).unwrap();
        let curve = GeomAdaptorCurve::new(&Arc::new(Curve::from(curve))).unwrap();
        for t in places() {
            let got = curve.d3(t / 4096.0).unwrap();
            let slopes = [got.d1.y(), got.d2.y(), got.d3.y()];
            assert!(slopes.iter().all(|y| y.abs() < 1e-9), "degree {degree} at {t}: {slopes:?}");
            near(got.d1.xyz().to_array(), [4096.0 * f64::from(degree), 0.0, 0.0], 1e-8, &format!("degree {degree} at {t}"));
        }
    }
}
