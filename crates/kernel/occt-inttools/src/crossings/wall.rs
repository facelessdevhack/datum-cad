// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! Not from OCCT: the line in which a wall crosses a plane, in closed form.
//!
//! A wall is a spline curve C moved along a straight way D: S(t, w) = C(t) + (w - w0) D. A plane through O with the normal N
//! crosses it at w(t) = w0 - N(C(t) - O) / ND. That is linear in C. So the line, and its curves on both surfaces, are splines
//! with the knots of C, and each of their poles comes from one of its poles. An approximation has to go round every bend of C.

use std::sync::Arc;

use occt_classify::pieces::vec3::{dot, length, sub, times, V};
use occt_geom::geom2d::{BSplineCurve2d, Curve2d};
use occt_geom::{BSplineCurve, BSplineSurface, Curve, GeomAdaptorSurface, GeomCurve, GeomSurface, Surface};
use occt_gp::precision::p_confusion;
use occt_gp::{Pnt, Pnt2d};
use occt_intss::intpatch::intersection::two::Uv;

use crate::curve::Curve3d;
use crate::error::Result;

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
        let ends = if along == 0 { s.v_knots() } else { s.u_knots() };
        let (from, to) = (ends[0], ends[ends.len() - 1]);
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
}

/// Between the first and the last point of `at`. None unless one surface is a wall and the other a plane.
pub(super) fn line_on_plane(surfaces: [&Surface; 2], at: &[Uv]) -> Result<Option<Curve3d>> {
    let (k, plane) = match surfaces {
        [_, Surface::Plane(plane)] => (0, plane),
        [Surface::Plane(plane), _] => (1, plane),
        _ => return Ok(None),
    };
    let (Some(mut wall), Some(first), Some(last)) = (Wall::of(surfaces[k])?, at.first(), at.last()) else { return Ok(None) };
    let ends = [first, last].map(|x| x[2 * k + wall.along]);
    let (from, to) = (ends[0].min(ends[1]), ends[0].max(ends[1]));
    if to - from <= p_confusion() {
        return Ok(None);
    }
    if from > wall.curve.first_parameter() || to < wall.curve.last_parameter() {
        wall.curve.segment(from, to, p_confusion())?;
    }
    let place = plane.position();
    let axes = [place.x_direction(), place.y_direction(), place.direction()].map(|d| [d.x(), d.y(), d.z()]);
    let origin = v(place.location());
    let steep = dot(axes[2], wall.way);
    if steep.abs() < FLAT * length(wall.way) {
        return Ok(None);
    }
    let (knots, mults, degree) = (wall.curve.knots().to_vec(), wall.curve.multiplicities().to_vec(), wall.curve.degree());
    let flat: Vec<f64> = knots.iter().zip(&mults).flat_map(|(t, n)| std::iter::repeat_n(*t, *n as usize)).collect();
    let (mut line, mut on_wall, mut on_plane) = (Vec::new(), Vec::new(), Vec::new());
    for (i, pole) in wall.curve.poles().iter().enumerate() {
        occt_parallel::tick();
        let far = -dot(axes[2], sub(v(pole), origin)) / steep;
        let p = sub(v(pole), times(wall.way, -far));
        line.push(Pnt::new(p[0], p[1], p[2]));
        // The parameter itself is the spline with the means of its knots as poles.
        let t = flat[i + 1..=i + degree as usize].iter().sum::<f64>() / f64::from(degree);
        let w = wall.from + far;
        on_wall.push(if wall.along == 0 { Pnt2d::new(t, w) } else { Pnt2d::new(w, t) });
        let from_origin = sub(p, origin);
        on_plane.push(Pnt2d::new(dot(from_origin, axes[0]), dot(from_origin, axes[1])));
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
/// of the wall, or none where the plane passes above or below it. The outer None is for any other two.
pub(crate) fn wall_and_plane(h1: &GeomAdaptorSurface, h2: &GeomAdaptorSurface) -> Result<Option<Option<Curve3d>>> {
    let (Some(s1), Some(s2)) = (h1.surface(), h2.surface()) else { return Ok(None) };
    let k = match (&**s1, &**s2) {
        (Surface::BSpline(_), Surface::Plane(_)) => 0,
        (Surface::Plane(_), Surface::BSpline(_)) => 1,
        _ => return Ok(None),
    };
    let Some(wall) = Wall::of([&**s1, &**s2][k])? else { return Ok(None) };
    let (u0, u1, v0, v1) = [h1, h2][k].bounds();
    let ([from, to], [low, high]) = if wall.along == 0 { ([u0, u1], [v0, v1]) } else { ([v0, v1], [u0, u1]) };
    let end = |t: f64| {
        let mut x = [0.0; 4];
        x[2 * k + wall.along] = t.clamp(wall.curve.first_parameter(), wall.curve.last_parameter());
        x
    };
    let Some(line) = line_on_plane([&**s1, &**s2], &[end(from), end(to)])? else { return Ok(None) };
    // Between its poles lies all of a spline.
    let on_wall = if k == 0 { line.first_curve2d() } else { line.second_curve2d() };
    let Some(Curve2d::BSpline(on_wall)) = on_wall.map(|c| &**c) else { return Ok(None) };
    let height = |q: &Pnt2d| if wall.along == 0 { q.y() } else { q.x() };
    let passes = on_wall.poles().iter().all(|q| height(q) < low) || on_wall.poles().iter().all(|q| height(q) > high);
    Ok(Some((!passes).then_some(line)))
}

#[cfg(test)]
mod tests {
    use super::*;
    use occt_geom::{GeomSurface, Plane};
    use occt_gp::{Ax3, Dir};

    /// A wall with a kink and uneven knots, both ways round, cut askew: the line lies on both, from the first point asked
    /// for to the last.
    #[test]
    fn a_wall_and_a_plane_cross_in_a_spline_of_the_same_knots() {
        let line = [[0.0, 0.0], [3.0, 1.0], [4.0, 5.0], [4.5, 5.1], [9.0, -2.0], [12.0, 0.0]];
        let (knots, mults) = (vec![0.0, 0.4, 7.0], vec![4, 2, 4]);
        let rows = |by: [f64; 3]| line.map(|[x, y]| Pnt::new(x + by[0], y + by[1], by[2]));
        let (low, high) = (rows([0.0; 3]), rows([4.0, -3.0, 20.0]));
        let across: Vec<Pnt> = low.iter().zip(&high).flat_map(|(a, b)| [*a, *b]).collect();
        let ends = (vec![-1.0, 3.0], vec![2, 2]);
        let mut wall = BSplineSurface::new(&across, 2, &knots, &ends.0, &mults, &ends.1, 3, 1, false, false).unwrap();
        let normal = Dir::new(0.3, 0.2, 1.0).unwrap();
        let plane = Plane::new(Ax3::from_pnt_dir(Pnt::new(1.0, 2.0, 8.0), normal));
        for along in [0, 1] {
            let surfaces = [Surface::BSpline(wall.clone()), Surface::Plane(plane.clone())];
            let at = [0.2, 6.5].map(|t| if along == 0 { [t, 0.0, 0.0, 0.0] } else { [0.0, t, 0.0, 0.0] });
            let made = line_on_plane([&surfaces[0], &surfaces[1]], &at).unwrap().expect("a line");
            let c = made.curve().unwrap();
            assert_eq!((c.first_parameter(), c.last_parameter()), (0.2, 6.5));
            let flat = [made.first_curve2d().unwrap(), made.second_curve2d().unwrap()];
            for k in 0..=50 {
                let t = 0.2 + 6.3 * f64::from(k) / 50.0;
                let p = c.d0(t).unwrap();
                for (s, on) in surfaces.iter().zip(flat) {
                    let q = occt_geom::geom2d::GeomCurve2d::d0(&**on, t).unwrap();
                    assert!(s.d0(q.x(), q.y()).unwrap().distance(&p) < 1e-12);
                }
            }
            wall.exchange_uv();
        }
        // A plane along the straight lines crosses the wall in some of them, which this does not make.
        let along = Plane::new(Ax3::from_pnt_dir(Pnt::new(1.0, 0.0, 0.0), Dir::new(3.0, 4.0, 0.0).unwrap()));
        let surfaces = [Surface::BSpline(wall), Surface::Plane(along)];
        assert!(line_on_plane([&surfaces[0], &surfaces[1]], &[[0.2, 0.0, 0.0, 0.0], [6.5, 0.0, 0.0, 0.0]]).unwrap().is_none());
    }
}
