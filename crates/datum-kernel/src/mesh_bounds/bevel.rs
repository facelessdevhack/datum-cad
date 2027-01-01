//! Error of triangular strips on straight bevel teeth, including oblique end cuts.
//! Use the projection in which the ruled surface is a graph. Comparing points
//! at equal spline parameters would count displacement along a generator.

use super::{outline_for, tolerance, untrimmed, Spans};
use crate::meshed::MeshedFace;
use occt_geom::{GeomSurface, HSurface, Surface};
use occt_gp::XYZ;
use occt_parallel::work;
use occt_topo::poly::Triangulation;

pub(crate) fn ruled(surface: &HSurface) -> bool {
    matches!(&**untrimmed(surface), Surface::BSpline(s)
        if s.v_degree() == 1 && s.nb_v_poles() == 2 && matches!(s.u_degree(), 1 | 3)
            && !s.is_u_rational() && !s.is_v_rational())
}

const POLE_MM: f64 = 1e-7;
const SECTION_MM: f64 = 1e-8;

/// The two cubic sections are related by scaling about the apex. All
/// four pairs of poles must give the same apex.
fn sections(surface: &HSurface) -> Option<(XYZ, f64)> {
    let Surface::BSpline(s) = &**untrimmed(surface) else {
        return None;
    };
    if !ruled(surface) || s.u_degree() != 3 || s.nb_u_poles() != 4 {
        return None;
    }
    let at = |i, j| s.pole(i, j).ok().map(|p| p.xyz());
    let first = at(1, 1)?;
    let last = at(1, 2)?;
    let scale = (at(4, 2)? - last).modulus() / (at(4, 1)? - first).modulus();
    if !scale.is_finite() || (scale - 1.0).abs() < 1e-8 || scale <= 0.0 {
        return None;
    }
    let centre = (last - first * scale) * (1.0 / (1.0 - scale));
    for i in 1..=4 {
        if ((at(i, 1)? - centre) * scale - (at(i, 2)? - centre)).modulus() > POLE_MM {
            return None;
        }
    }
    Some((centre, scale))
}

pub(crate) fn apex(surface: &HSurface) -> Option<[i64; 3]> {
    let (x, y, z) = sections(surface)?.0.coord();
    Some([x, y, z].map(|v| (v * 1e5).round() as i64))
}

/// The projection of a point and the scale of its transverse section.
/// All triangles must cover their side of the projected boundary once.
struct Corner {
    x: f64,
    z: f64,
    scale: f64,
}

struct Strip<'a> {
    face: &'a MeshedFace,
    mesh: &'a Triangulation,
    triangles: &'a [[usize; 3]],
}

impl Strip<'_> {
    fn bound(
        &self,
        lift: impl FnOnce(f64, f64) -> Option<f64>,
        model_error: f64,
        project: impl Fn(f64, f64) -> Option<Corner>,
        sag: impl Fn(f64, f64) -> Option<f64>,
    ) -> Option<f64> {
        let surface = self.face.surface.as_ref()?;
        let rim = outline_for(self.face, self.mesh, true).ok()?? + tolerance(self.face);
        let mut least = f64::INFINITY;
        let mut worst = 0.0_f64;
        let mut miss = 0.0_f64;
        for t in self.triangles {
            work::tick();
            let mut a = f64::INFINITY;
            let mut b = f64::NEG_INFINITY;
            let mut factor = 0.0_f64;
            let mut projected = [[0.0; 2]; 3];
            for (i, &id) in t.iter().enumerate() {
                let uv = self.mesh.uv_nodes[id - 1];
                let (u, v) = (uv.x(), uv.y());
                let point = surface.d0(u, v).ok()?;
                miss = miss.max(point.distance(&self.mesh.nodes[id - 1]));
                let p = project(u, v)?;
                projected[i] = [p.x, p.z];
                factor = factor.max(p.scale);
                least = least.min(p.scale);
                a = a.min(u);
                b = b.max(u);
            }
            let [[p, q], [r, s], [t, w]] = projected;
            if (r - p) * (w - q) <= (t - p) * (s - q) {
                return None;
            }
            worst = worst.max(factor * sag(a, b)?);
        }
        // Between the projected outlines, a point is swept by the segment
        // joining an edge point to its match on the chord. Lift that segment
        // to the graph. The error of the ideal model counts at both ends.
        let ends = miss + 2.0 * model_error + 1e-9;
        let off = worst + ends + lift(least, rim + ends)? * (rim + ends);
        off.is_finite().then_some(off)
    }
}

/// On a cone Y = sqrt(R(Z)^2 - X^2), viewed along the middle radius.
/// Interpolating radii spanning angle d loses at most R (1 - cos(d/2))
/// radially, hence at most that divided by cos(half width) along Y.
pub(crate) fn cone(
    face: &MeshedFace,
    mesh: &Triangulation,
    triangles: &[[usize; 3]],
    lo: f64,
    hi: f64,
) -> Option<f64> {
    let Surface::Cone(s) = &**untrimmed(face.surface.as_ref()?) else {
        return None;
    };
    if hi - lo >= std::f64::consts::PI {
        return None;
    }
    let c = ((hi - lo) * 0.5).cos();
    let (sin, cos) = s.semi_angle().sin_cos();
    let project = |u: f64, v: f64| {
        let r = s.ref_radius() + v * sin;
        (r > 0.0 && (lo..=hi).contains(&u)).then(|| Corner {
            x: r * (u - 0.5 * (lo + hi)).sin(),
            z: v,
            scale: r,
        })
    };
    // Every projected chord has radius at least least * c. Its
    // trim can reach a little farther round, by this angle at most.
    let lift = |least: f64, rim: f64| {
        let half = (hi - lo) * 0.5 + (rim / (least * c)).asin();
        (half < std::f64::consts::FRAC_PI_2).then(|| 1.0 / (cos.abs() * half.cos()))
    };
    Strip {
        face,
        mesh,
        triangles,
    }
    .bound(lift, 0.0, project, |a, b| {
        Some(super::sagitta(1.0, b - a) / c)
    })
}

/// In the frame of the large cubic section the rays are (x, y(x), h)
/// for fixed h. Looking along Y, the graph is Y = (Z/h) y(h X/Z).
pub(crate) fn flank(
    face: &MeshedFace,
    mesh: &Triangulation,
    triangles: &[[usize; 3]],
) -> Option<f64> {
    let surface = face.surface.as_ref()?;
    let (origin, scale) = sections(surface)?;
    let Surface::BSpline(s) = &**untrimmed(surface) else {
        return None;
    };
    let &[u0, u1] = s.u_knots() else {
        return None;
    };
    let &[v0, v1] = s.v_knots() else {
        return None;
    };
    if s.is_u_periodic() || s.is_v_periodic() {
        return None;
    }
    let mut row = Vec::new();
    for i in 1..=4 {
        row.push(s.pole(i, 2).ok()?.xyz() - origin);
    }
    let unit = |v: XYZ| (v.modulus() > 1e-10).then(|| v * (1.0 / v.modulus()));
    let x = unit(row[3] - row[0])?;
    let z = unit(x.crossed(row[2] - row[1]))?;
    let y = z.crossed(x);
    let h = z.dot(row[0]);
    if h.abs() < 1e-6 {
        return None;
    }
    // The slope of a Bezier graph is a weighted mean of its control
    // polygon slopes. Bound both partial derivatives of Y.
    let mut slope = 0.0_f64;
    let mut side = 0.0_f64;
    for &[a, b] in row.array_windows() {
        let d = b - a;
        if x.dot(d) <= 1e-10 {
            return None;
        }
        slope = slope.max((y.dot(d) / x.dot(d)).abs());
    }
    for &p in &row {
        if (z.dot(p) - h).abs() > SECTION_MM {
            return None;
        }
        side = side.max((y.dot(p).abs() + slope * x.dot(p).abs()) / h.abs());
    }
    let lift = (1.0 + slope * slope + side * side).sqrt();
    let spline = Spans {
        poles: row,
        knots: s.u_knot_sequence(),
        degree: 3,
    };
    let project = |u: f64, v: f64| {
        if !(u0..=u1).contains(&u) || !(v0..=v1).contains(&v) {
            return None;
        }
        let k = (v - v0) / (v1 - v0);
        let f = k + (1.0 - k) / scale;
        let end = surface.d0(u, v1).ok()?.xyz() - origin;
        Some(Corner {
            x: x.dot(end) * f,
            z: f * (scale - 1.0).signum(),
            scale: f,
        })
    };
    // X/Z on a triangle is between its extremes at the corners.
    // Subtract a secant of y(x). Both the graph and its linear
    // interpolant lie between the extreme residuals of the poles,
    // scaled by Z/h. The secant itself lifts to a plane.
    let sag = |a, b| {
        let pieces = spline.over(a, b, 4)?;
        let p = *pieces.first()?.first()?;
        let d = *pieces.last()?.last()? - p;
        if x.dot(d) <= 0.0 {
            return None;
        }
        let n = y - x * (y.dot(d) / x.dot(d));
        let mut lo = 0.0_f64;
        let mut hi = 0.0_f64;
        for q in pieces.into_iter().flatten() {
            let residual = n.dot(q - p);
            lo = lo.min(residual);
            hi = hi.max(residual);
        }
        Some(hi - lo)
    };
    // The pole offsets bound the whole non-rational patch.
    let err = (SECTION_MM + POLE_MM) * 1.0_f64.max(1.0 / scale);
    Strip {
        face,
        mesh,
        triangles,
    }
    .bound(|_, _| Some(lift), err, project, sag)
}
