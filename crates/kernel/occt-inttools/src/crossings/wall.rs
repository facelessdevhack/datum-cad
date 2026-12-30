// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! Not from OCCT: the line in which a wall crosses a plane, in closed form.
//!
//! A wall is a spline curve C moved along a straight way D: S(t, w) = C(t) + (w - w0) D. A plane through O with the normal N
//! crosses it at w(t) = w0 - N(C(t) - O) / ND. That is linear in C. So the line, and its curves on both surfaces, are splines
//! with the knots of C (moved and stretched), and each of their poles comes from one of its poles. An approximation has to go
//! round every bend of C.

use std::sync::Arc;

use occt_classify::pieces::vec3::{dot, length, sub, times, V};
use occt_geom::geom2d::{BSplineCurve2d, Curve2d};
use occt_geom::{BSplineCurve, BSplineSurface, Curve, GeomAdaptorSurface, GeomCurve, GeomSurface, Plane, Surface};
use occt_gp::precision::{confusion, p_confusion};
use occt_gp::{Pnt, Pnt2d};
use occt_intss::intpatch::intersection::two::Uv;

use crate::curve::Curve3d;
use crate::error::Result;
use super::fit::off;

/// mm. The straight lines of a wall are parallel, and of one length, if no two differ by more than this.
const PARALLEL: f64 = 1e-9;
/// Sine. A plane that the lines of a wall meet at a smaller one is left to the approximation: the crossing runs far along
/// them.
const FLAT: f64 = 1e-4;

struct Wall {
    curve: BSplineCurve,
    /// The way for one unit of the parameter along the straight lines, and that parameter on the curve.
    way: V,
    from: f64,
    /// Which parameter of the surface runs along the curve: 0 or 1.
    along: usize,
}

fn v(p: &Pnt) -> V {
    [p.x(), p.y(), p.z()]
}

impl Wall {
    fn of(s: &Surface) -> Result<Option<Wall>> {
        match s {
            Surface::BSpline(s) => Wall::of_spline(s),
            _ => Ok(None),
        }
    }

    fn of_spline(s: &BSplineSurface) -> Result<Option<Wall>> {
        if s.is_u_rational() || s.is_v_rational() || s.is_u_periodic() || s.is_v_periodic() {
            return Ok(None);
        }
        let along = if s.v_degree() == 1 && s.nb_v_poles() == 2 {
            0
        } else if s.u_degree() == 1 && s.nb_u_poles() == 2 {
            1
        } else {
            return Ok(None);
        };
        // (Not the first and the last knot: where those are not repeated, the surface begins and ends between them.)
        let (u0, u1, v0, v1) = s.bounds();
        let (from, to) = if along == 0 { (v0, v1) } else { (u0, u1) };
        let count = if along == 0 { s.nb_u_poles() } else { s.nb_v_poles() };
        let mut first: Option<V> = None;
        for i in 1..=count {
            occt_parallel::tick();
            let [a, b] = [1, 2].map(|row| if along == 0 { s.pole(i, row) } else { s.pole(row, i) });
            let line = sub(v(&b?), v(&a?));
            if length(sub(line, *first.get_or_insert(line))) > PARALLEL {
                return Ok(None);
            }
        }
        let curve = if along == 0 { s.v_iso_check(from, false)? } else { s.u_iso_check(from, false)? };
        let (Some(line), Curve::BSpline(curve)) = (first, curve) else { return Ok(None) };
        Ok(Some(Wall { curve, way: times(line, 1.0 / (to - from)), from, along }))
    }

    /// How far off the plane one unit of the parameter along the straight lines leads. None if they run along it.
    fn steep(&self, plane: &Plane) -> Option<f64> {
        let steep = dot(normal(plane), self.way);
        (steep.abs() > FLAT * length(self.way)).then_some(steep)
    }
}

fn normal(plane: &Plane) -> V {
    let d = plane.position().direction();
    [d.x(), d.y(), d.z()]
}

/// Between the first and the last point of `at`. None unless one surface is a wall and the other a plane.
pub(super) fn line_on_plane(surfaces: [&Surface; 2], at: &[Uv]) -> Result<Option<Curve3d>> {
    let (k, plane) = match surfaces {
        [_, Surface::Plane(plane)] => (0, plane),
        [Surface::Plane(plane), _] => (1, plane),
        _ => return Ok(None),
    };
    let (Some(mut wall), Some(first), Some(last)) = (Wall::of(surfaces[k])?, at.first(), at.last()) else { return Ok(None) };
    let Some(steep) = wall.steep(plane) else { return Ok(None) };
    let ends = [first, last].map(|x| x[2 * k + wall.along]);
    let (from, to) = (ends[0].min(ends[1]), ends[0].max(ends[1]));
    // Parameters that are nearer than this name one point, however fast the curve runs through them.
    let near = wall.curve.resolution(confusion()).min(p_confusion());
    if to - from <= near {
        return Ok(None);
    }
    let (degree, mults) = (wall.curve.degree(), wall.curve.multiplicities());
    let is_loose = mults[0] <= degree || mults[mults.len() - 1] <= degree;
    // (Also the whole curve, if its end knots are not repeated: `occt_gprop` integrates a spline face with such an edge
    // wrongly.)
    let is_part = from > wall.curve.first_parameter() || to < wall.curve.last_parameter();
    if (is_loose || is_part) && wall.curve.segment(from, to, near).is_err() {
        return Ok(None);
    }
    let place = plane.position();
    let axes = [place.x_direction(), place.y_direction()].map(|d| [d.x(), d.y(), d.z()]);
    let origin = v(place.location());
    let normal = normal(plane);
    let (knots, mults) = (wall.curve.knots(), wall.curve.multiplicities().to_vec());
    let flat: Vec<f64> = knots.iter().zip(&mults).flat_map(|(t, n)| std::iter::repeat_n(*t, *n as usize)).collect();
    let (mut line, mut on_wall, mut on_plane) = (Vec::new(), Vec::new(), Vec::new());
    for (i, pole) in wall.curve.poles().iter().enumerate() {
        occt_parallel::tick();
        let far = -dot(normal, sub(v(pole), origin)) / steep;
        let p = sub(v(pole), times(wall.way, -far));
        line.push(Pnt::new(p[0], p[1], p[2]));
        // The parameter itself is the spline with the means of its knots as poles.
        let t = flat[i + 1..=i + degree as usize].iter().sum::<f64>() / f64::from(degree);
        let w = wall.from + far;
        on_wall.push(if wall.along == 0 { Pnt2d::new(t, w) } else { Pnt2d::new(w, t) });
        let from_origin = sub(p, origin);
        on_plane.push(Pnt2d::new(dot(from_origin, axes[0]), dot(from_origin, axes[1])));
    }
    // The line runs through its own parameters at about 1 mm a unit, as an approximation does, and not as fast as the wall
    // through its own: a boolean compares parameters with fixed tolerances.
    let long: f64 = line.windows(2).map(|p| p[0].distance(&p[1])).sum();
    let (start, rate) = (knots[0], long / (knots[knots.len() - 1] - knots[0]));
    let knots: Vec<f64> = knots.iter().map(|t| (t - start) * rate).collect();
    if !knots.windows(2).all(|k| k[1] > k[0]) {
        return Ok(None);
    }
    let spline = |poles: Vec<Pnt2d>| -> Result<_> {
        let c = BSplineCurve2d::new(poles, knots.clone(), mults.clone(), degree, false)?;
        Ok(Some(Arc::new(Curve2d::BSpline(c))))
    };
    let (on_wall, on_plane) = (spline(on_wall)?, spline(on_plane)?);
    let line = Curve::BSpline(BSplineCurve::new(line, knots.clone(), mults.clone(), degree, false)?);
    let (first, second) = if k == 0 { (on_wall, on_plane) } else { (on_plane, on_wall) };
    Ok(Some(Curve3d::new(Some(Arc::new(line)), first, second, 0.0, 0.0)))
}

/// The crossing of two faces, if one is a wall and the other a plane that its straight lines go through: one line along all
/// of the wall, or none where the plane passes above or below it by more than `tol` (mm). The outer None is for any other two.
pub(crate) fn wall_and_plane(h1: &GeomAdaptorSurface, h2: &GeomAdaptorSurface, tol: f64) -> Result<Option<Option<Curve3d>>> {
    let (Some(s1), Some(s2)) = (h1.surface(), h2.surface()) else { return Ok(None) };
    let (k, plane) = match (&**s1, &**s2) {
        (Surface::BSpline(_), Surface::Plane(plane)) => (0, plane),
        (Surface::Plane(plane), Surface::BSpline(_)) => (1, plane),
        _ => return Ok(None),
    };
    let Some(wall) = Wall::of([&**s1, &**s2][k])? else { return Ok(None) };
    let Some(steep) = wall.steep(plane) else { return Ok(None) };
    let (u0, u1, v0, v1) = [h1, h2][k].bounds();
    let ([from, to], [low, high]) = if wall.along == 0 { ([u0, u1], [v0, v1]) } else { ([v0, v1], [u0, u1]) };
    let end = |t: f64| {
        let mut x = [0.0; 4];
        x[2 * k + wall.along] = t.clamp(wall.curve.first_parameter(), wall.curve.last_parameter());
        x
    };
    let Some(line) = line_on_plane([&**s1, &**s2], &[end(from), end(to)])? else { return Ok(None) };
    // (Whatever is not on both is left to the search.)
    if off(&line, [s1, s2])?.is_none_or(|far| far > 0.5 * confusion()) {
        return Ok(None);
    }
    // Between its poles lies all of a spline.
    let on_wall = if k == 0 { line.first_curve2d() } else { line.second_curve2d() };
    let Some(Curve2d::BSpline(on_wall)) = on_wall.map(|c| &**c) else { return Ok(None) };
    let height = |q: &Pnt2d| if wall.along == 0 { q.y() } else { q.x() };
    // (The plane can lie in a border of the wall, which then is the line: that must not hang on the last digit.)
    let room = tol / steep.abs();
    let is_beyond = |far: &dyn Fn(f64) -> f64| on_wall.poles().iter().all(|q| far(height(q)) > room);
    let passes = is_beyond(&|w| low - w) || is_beyond(&|w| w - high);
    Ok(Some((!passes).then_some(line)))
}

#[cfg(test)]
mod tests {
    use super::*;
    use occt_geom::geom2d::GeomCurve2d;
    use occt_gp::{Ax3, Dir};

    /// Over a curve with a kink, from the height w = -1 to 3 (z = 0 to 20), and the plane that cuts it askew.
    fn wall(knots: [&[f64]; 2], mults: [&[i32]; 2]) -> [Surface; 2] {
        let line = [[0.0, 0.0], [3.0, 1.0], [4.0, 5.0], [4.5, 5.1], [9.0, -2.0], [12.0, 0.0]];
        let across: Vec<Pnt> = line.iter().flat_map(|&[x, y]| [Pnt::new(x, y, 0.0), Pnt::new(x + 4.0, y - 3.0, 20.0)]).collect();
        let wall = BSplineSurface::new(&across, 2, knots[0], knots[1], mults[0], mults[1], 3, 1, false, false).unwrap();
        let plane = Plane::new(Ax3::from_pnt_dir(Pnt::new(1.0, 2.0, 8.0), Dir::new(0.3, 0.2, 1.0).unwrap()));
        [Surface::BSpline(wall), Surface::Plane(plane)]
    }

    /// The wall with its two parameters exchanged.
    fn turned(s: &Surface) -> Surface {
        let Surface::BSpline(s) = s else { panic!("no wall") };
        let mut s = s.clone();
        s.exchange_uv();
        Surface::BSpline(s)
    }

    /// The line lies on both surfaces with all its points, and goes from the parameter `ends[0]` of the wall to `ends[1]`.
    fn check(made: &Curve3d, surfaces: [&Surface; 2], along: usize, ends: [f64; 2]) {
        let (c, flat) = (made.curve().unwrap(), [made.first_curve2d().unwrap(), made.second_curve2d().unwrap()]);
        let long = c.last_parameter();
        for k in 0..=50 {
            let t = long * f64::from(k) / 50.0;
            let p = c.d0(t).unwrap();
            for (s, on) in surfaces.iter().zip(flat) {
                let q = on.d0(t).unwrap();
                assert!(s.d0(q.x(), q.y()).unwrap().distance(&p) < 1e-11, "{along} {k}");
            }
        }
        for (t, end) in [(0.0, ends[0]), (long, ends[1])] {
            let q = flat[0].d0(t).unwrap();
            let is = if along == 0 { q.x() } else { q.y() };
            assert!((is - end).abs() < 1e-12 * (ends[1] - ends[0]), "it ends at {is}, not at {end}");
        }
    }

    /// Both ways round, and only from the first point asked for to the last.
    #[test]
    fn a_wall_and_a_plane_cross_in_a_spline_of_the_same_knots() {
        let [mut wall, plane] = wall([&[0.0, 0.4, 7.0], &[-1.0, 3.0]], [&[4, 2, 4], &[2, 2]]);
        for along in [0, 1] {
            let at = [0.2, 6.5].map(|t| if along == 0 { [t, 0.0, 0.0, 0.0] } else { [0.0, t, 0.0, 0.0] });
            let made = line_on_plane([&wall, &plane], &at).unwrap().expect("a line");
            check(&made, [&wall, &plane], along, [0.2, 6.5]);
            wall = turned(&wall);
        }
        // A plane along the straight lines crosses the wall in some of them, which this does not make.
        let along = Surface::Plane(Plane::new(Ax3::from_pnt_dir(Pnt::new(1.0, 0.0, 0.0), Dir::new(3.0, 4.0, 0.0).unwrap())));
        assert!(line_on_plane([&wall, &along], &[[0.2, 0.0, 0.0, 0.0], [6.5, 0.0, 0.0, 0.0]]).unwrap().is_none());
    }

    /// A spline whose end knots are not repeated begins and ends at knots between them, along the straight lines and along
    /// the curve. The line is an ordinary spline, and its parameter the way along it in mm, whatever the wall has.
    #[test]
    fn a_wall_lies_between_its_end_knots() {
        let bent: [(&[f64], &[i32], [f64; 2]); 3] = [
            (&[0.0, 0.4, 7.0], &[4, 2, 4], [0.0, 7.0]),
            (&[0.0, 1.0, 2.0, 3.0, 4.5, 6.0, 7.0, 8.0, 9.0, 10.0], &[1; 10], [3.0, 7.0]),
            (&[0.0, 1.0, 2.0, 3.0, 4.5, 6.0], &[1, 1, 1, 1, 2, 4], [3.0, 6.0]),
        ];
        let straight: [(&[f64], &[i32]); 3] = [(&[-1.0, 3.0], &[2, 2]), (&[-9.0, -1.0, 3.0, 3.5], &[1; 4]), (&[-1.0, 3.0, 3.5], &[2, 1, 1])];
        for (knots, mults, ends) in bent {
            for (heights, many) in straight {
                for fast in [1e-9, 1e-5, 1.0, 1e6] {
                    let knots: Vec<f64> = knots.iter().map(|t| t * fast).collect();
                    let [wall, plane] = wall([&knots, heights], [mults, many]);
                    for (along, wall) in [wall.clone(), turned(&wall)].into_iter().enumerate() {
                        let adaptors = [&wall, &plane].map(|s| GeomAdaptorSurface::new(&Arc::new(s.clone())).unwrap());
                        let made = wall_and_plane(&adaptors[0], &adaptors[1], 1e-7).unwrap().expect("a wall").expect("a line");
                        check(&made, [&wall, &plane], along, ends.map(|t| t * fast));
                        let Curve::BSpline(c) = &**made.curve().unwrap() else { panic!("no spline") };
                        let (mults, long) = (c.multiplicities(), c.last_parameter());
                        assert_eq!([mults[0], mults[mults.len() - 1]], [4, 4]);
                        assert!((12.0..40.0).contains(&long), "{long}");
                    }
                }
            }
        }
    }

    /// A plane along the border of a wall crosses it there, on whichever side of it the last digits put it, but none that lies
    /// farther from it than the tolerance.
    #[test]
    fn a_plane_in_the_border_of_a_wall_crosses_it() {
        let [wall, _] = wall([&[0.0, 0.4, 7.0], &[-1.0, 3.0]], [&[4, 2, 4], &[2, 2]]);
        let tol = 1e-6;
        for (border, out) in [(0.0, -1.0), (20.0, 1.0)] {
            for (off, crosses) in [(-1.0, true), (-0.9 * tol, true), (0.0, true), (0.9 * tol, true), (1.1 * tol, false), (1.0, false)] {
                let plane = Surface::Plane(Plane::new(Ax3::from_pnt_dir(Pnt::new(1.0, 2.0, border + out * off), Dir::DZ)));
                let [a, b] = [&wall, &plane].map(|s| GeomAdaptorSurface::new(&Arc::new(s.clone())).unwrap());
                let line = wall_and_plane(&a, &b, tol).unwrap().expect("a wall");
                assert_eq!(line.is_some(), crosses, "{border} {off}");
            }
        }
    }
}
