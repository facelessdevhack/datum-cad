//! Bodies whose faces are all splines, of degree 5 to 25, with one span or several and with weights, against what a formula
//! says of them (#162). The pole of a product of n linear functions is known at any knots: the mean, over all orders, of the
//! product of these at the n knots that belong to it.

use std::f64::consts::PI;
use std::sync::Arc;

use occt_brepbuilder::MakeFace;
use occt_geom::{BSplineSurface, HSurface, Surface};
use occt_gp::Pnt;

use super::*;
use crate::booleans::compound_of;

/// The knots of a degree over 0 to 1: `inner` ones between, each so often.
struct Knots {
    degree: i32,
    knots: Vec<f64>,
    mults: Vec<i32>,
}

impl Knots {
    fn new(degree: i32, inner: &[(f64, i32)]) -> Knots {
        let all = [&[(0.0, degree + 1)], inner, &[(1.0, degree + 1)]].concat();
        let (knots, mults) = all.into_iter().unzip();
        Knots {
            degree,
            knots,
            mults,
        }
    }

    /// The knots that belong to each pole.
    fn of_poles(&self) -> Vec<Vec<f64>> {
        let all: Vec<f64> = (self.knots.iter().zip(&self.mults))
            .flat_map(|(k, m)| vec![*k; *m as usize])
            .collect();
        let of = all[1..all.len() - 1].windows(self.degree as usize);
        of.map(<[f64]>::to_vec).collect()
    }
}

fn mean(knots: &[f64]) -> f64 {
    knots.iter().sum::<f64>() / knots.len() as f64
}

/// The face on a surface with these poles, each with its weight.
fn face_of(u: &Knots, v: &Knots, pole: impl Fn(usize, usize) -> ([f64; 3], f64)) -> Shape {
    let (of_u, of_v) = (u.of_poles().len(), v.of_poles().len());
    let all = (0..of_u).flat_map(|i| (0..of_v).map(move |j| (i, j)));
    let (poles, weights): (Vec<Pnt>, Vec<f64>) = all
        .map(|(i, j)| {
            let ([x, y, z], w) = pole(i, j);
            (Pnt::new(x, y, z), w)
        })
        .unzip();
    let surface = BSplineSurface::new_rational(
        &poles, &weights, of_v, &u.knots, &v.knots, &u.mults, &v.mults, u.degree, v.degree, false,
        false,
    )
    .unwrap();
    let surface: HSurface = Arc::new(Surface::from(surface));
    let face = MakeFace::surface_bounds(&surface, 0.0, 1.0, 0.0, 1.0, 1e-7).unwrap();
    face.face_result().unwrap().as_shape().clone()
}

/// A function over 0 to 1.
enum Height {
    /// (2 t - 1)^n.
    Power(i32),
    /// What the pole in the middle adds to a curve of degree n with one span.
    Bump(i32),
}

impl Height {
    fn poles(&self, k: &Knots) -> Vec<f64> {
        match *self {
            Height::Power(_) => (k.of_poles().iter())
                .map(|knots| knots.iter().map(|t| 2.0 * t - 1.0).product())
                .collect(),
            Height::Bump(n) => (0..=n).map(|i| f64::from(u8::from(i == n / 2))).collect(),
        }
    }

    /// The integral of t^p times the k-th power of it.
    fn sum(&self, p: i32, k: i32) -> f64 {
        match *self {
            // t = (1 + (2 t - 1)) / 2, and odd powers of 2 t - 1 cancel out.
            Height::Power(n) => {
                let of = |m: i32| f64::from((m + 1) % 2) / f64::from(m + 1);
                let ways = [[1.0, 0.0, 0.0], [1.0, 1.0, 0.0], [1.0, 2.0, 1.0]][p as usize];
                let all = (0..=p).map(|q| ways[q as usize] * of(n * k + q));
                all.sum::<f64>() / 2f64.powi(p)
            }
            // n over i, to the k, times the integral of t^a (1 - t)^b, which is a! b! / (a + b + 1)!.
            Height::Bump(n) => {
                let i = n / 2;
                let over = |n: i32, i: i32| -> f64 {
                    (1..=i)
                        .map(|m| f64::from(n - i + m) / f64::from(m))
                        .product()
                };
                let (a, b) = (p + k * i, k * (n - i));
                over(n, i).powi(k) / over(a + b, a) / f64::from(a + b + 1)
            }
        }
    }
}

fn within(got: f64, want: f64, room: f64, what: &str) {
    assert!((got - want).abs() <= room, "{what}: {got} for {want}");
}

/// The slab 60 x 20 below z = 10 + `most` f(x / 60) g(y / 20).
#[test]
fn a_body_of_splines_has_the_volume_the_middle_and_the_inertia_of_its_formula() {
    let several = [(0.2, 1), (0.21, 2), (0.7, 1)];
    let corners = [(0.5, 5)];
    for (what, u, v, f, g, most) in [
        (
            "5 x 5",
            Knots::new(5, &several),
            Knots::new(5, &corners),
            Height::Power(5),
            Height::Power(5),
            5.0,
        ),
        (
            "7 x 6",
            Knots::new(7, &several),
            Knots::new(6, &several),
            Height::Power(7),
            Height::Power(6),
            5.0,
        ),
        (
            "9 x 9",
            Knots::new(9, &[]),
            Knots::new(9, &[]),
            Height::Bump(9),
            Height::Bump(9),
            50.0,
        ),
        (
            "14 x 8",
            Knots::new(14, &several),
            Knots::new(8, &[]),
            Height::Power(14),
            Height::Bump(8),
            9.0,
        ),
        (
            "20 x 20",
            Knots::new(20, &[]),
            Knots::new(20, &[]),
            Height::Bump(20),
            Height::Bump(20),
            100.0,
        ),
        (
            "25 x 25",
            Knots::new(25, &[]),
            Knots::new(25, &[]),
            Height::Bump(25),
            Height::Bump(25),
            200.0,
        ),
        (
            "25 x 25",
            Knots::new(25, &several),
            Knots::new(25, &corners),
            Height::Power(25),
            Height::Power(25),
            5.0,
        ),
    ] {
        let (of_u, of_v) = (u.of_poles(), v.of_poles());
        let (up, along) = (f.poles(&u), g.poles(&v));
        let at = |i: usize, j: usize, top: usize| {
            let z = if top == 1 {
                10.0 + most * up[i] * along[j]
            } else {
                0.0
            };
            ([60.0 * mean(&of_u[i]), 20.0 * mean(&of_v[j]), z], 1.0)
        };
        let (line, last_u, last_v) = (Knots::new(1, &[]), of_u.len() - 1, of_v.len() - 1);
        let faces = vec![
            face_of(&u, &v, |i, j| at(i, j, 1)),
            face_of(&u, &v, |i, j| at(i, j, 0)).reversed(),
            face_of(&u, &line, |i, k| at(i, 0, k)),
            face_of(&u, &line, |i, k| at(i, last_v, k)).reversed(),
            face_of(&v, &line, |j, k| at(0, j, k)).reversed(),
            face_of(&v, &line, |j, k| at(last_u, j, k)),
        ];
        let measured = volume_properties(&compound_of(faces).unwrap()).unwrap();

        let fg = |p: i32, q: i32, k: i32| most.powi(k) * f.sum(p, k) * g.sum(q, k);
        let volume = 1200.0 * (10.0 + fg(0, 0, 1));
        let first = [
            60.0 * 1200.0 * (5.0 + fg(1, 0, 1)),
            20.0 * 1200.0 * (5.0 + fg(0, 1, 1)),
            600.0 * (100.0 + 20.0 * fg(0, 0, 1) + fg(0, 0, 2)),
        ];
        let up = |p, q, share: f64| 600.0 * (100.0 * share + 20.0 * fg(p, q, 1) + fg(p, q, 2));
        let (xy, yz, zx) = (
            1200.0 * 1200.0 * (2.5 + fg(1, 1, 1)),
            20.0 * up(0, 1, 0.5),
            60.0 * up(1, 0, 0.5),
        );
        let second = [
            [3600.0 * 1200.0 * (10.0 / 3.0 + fg(2, 0, 1)), xy, zx],
            [xy, 400.0 * 1200.0 * (10.0 / 3.0 + fg(0, 2, 1)), yz],
            [
                zx,
                yz,
                400.0 * (1000.0 + 300.0 * fg(0, 0, 1) + 30.0 * fg(0, 0, 2) + fg(0, 0, 3)),
            ],
        ];
        within(measured.mass.value, volume, 1e-12 * volume, what);
        assert!(measured.mass.error < 1e-10 * volume, "{what}: {measured:?}");
        let centre = measured.centre.to_array();
        for (got, want) in centre.iter().zip(first) {
            within(*got, want / volume, 1e-10, what);
        }
        assert!(measured.centre_error < 1e-9, "{what}: {measured:?}");
        // About its middle, and as an inertia.
        let own: [[f64; 3]; 3] =
            from_fn(|i| from_fn(|j| second[i][j] - first[i] * first[j] / volume));
        let trace = own[0][0] + own[1][1] + own[2][2];
        for i in 0..3 {
            for j in 0..3 {
                let want = if i == j { trace } else { 0.0 } - own[i][j];
                within(measured.inertia[i][j], want, 1e-11 * trace, what);
            }
        }
        assert!(
            measured.inertia_error < 1e-8 * trace,
            "{what}: {measured:?}"
        );
    }
}

/// An eighth of a ball of radius 20, its round side one face with weights and its three flat ones fans around the middle.
/// (1 - t^2, 2 t) / (1 + t^2) is a quarter of a circle.
#[test]
fn an_eighth_of_a_ball_of_splines_with_weights_has_the_measures_of_a_ball() {
    // The poles of 1 - t^2, 2 t and 1 + t^2.
    let arc = |k: &Knots| -> Vec<[f64; 3]> {
        let of = |knots: Vec<f64>| {
            let (n, sum) = (knots.len() as f64, knots.iter().sum::<f64>());
            let squares: f64 = knots.iter().map(|t| t * t).sum();
            let square = (sum * sum - squares) / (n * (n - 1.0));
            [1.0 - square, 2.0 * sum / n, 1.0 + square]
        };
        k.of_poles().into_iter().map(of).collect()
    };
    let line = Knots::new(1, &[]);
    for (degree, inner) in [
        (2, &[][..]),
        (5, &[(0.3, 1), (0.31, 1), (0.8, 5)][..]),
        (11, &[(0.5, 1)][..]),
        (20, &[(0.1, 3), (0.6, 1)][..]),
        (25, &[][..]),
    ] {
        let k = Knots::new(degree, inner);
        let poles = arc(&k);
        let round = |i: usize, j: usize| {
            let ([c, s, w], [flat, up, v]) = (poles[i], poles[j]);
            let place = [c * flat / (w * v), s * flat / (w * v), up / v];
            (place.map(|x| 20.0 * x), w * v)
        };
        // From x to y, from y to z and from z to x, seen from outside.
        let fan = |axis: usize| {
            face_of(&k, &line, |i, out| {
                let [c, s, w] = poles[i];
                let mut place = [0.0; 3];
                place[axis] = 20.0 * out as f64 * c / w;
                place[(axis + 1) % 3] = 20.0 * out as f64 * s / w;
                (place, w)
            })
        };
        let faces = vec![face_of(&k, &k, round), fan(0), fan(1), fan(2)];
        let eighth = compound_of(faces).unwrap();
        let what = format!("degree {degree}");
        let area = area_integral(&eighth).unwrap();
        within(area.value, 500.0 * PI, 1e-9 * area.value, &what);
        assert!(area.error < 1e-9 * area.value, "{what}: {area:?}");
        let body = volume_properties(&eighth).unwrap();
        let volume = 8000.0 * PI / 6.0;
        within(body.mass.value, volume, 1e-11 * volume, &what);
        for got in body.centre.to_array() {
            within(got, 7.5, 1e-9, &what);
        }
        // About the middle of the ball x^2 adds up to a fifth of r^2, and x y to r^5 / 15.
        let turned = 2.0 * (80.0 - 7.5 * 7.5) * volume;
        let across = 7.5 * 7.5 * volume - 3.2e6 / 15.0;
        for (i, row) in body.inertia.iter().enumerate() {
            for (j, got) in row.iter().enumerate() {
                let want = if i == j { turned } else { across };
                within(*got, want, 1e-9 * turned, &what);
            }
        }
    }
}
