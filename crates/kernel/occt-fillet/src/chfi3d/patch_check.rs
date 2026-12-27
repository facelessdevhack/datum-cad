//! How far a free patch at the end of one round lies from the ball that rolls on. (Not in OCCT.)
//!
//! The patch of `PerformMoreThreeCorner` keeps to its borders, and is a free surface between them. Where one round ends, the
//! right surface is known: the one of the ball that rolls on between the two faces, or between a face and an edge at the
//! corner that is left of the other. A point of the patch is held for right where one of these says so, and also where it
//! cannot be asked.

use occt_brepadaptor::BRepAdaptorCurve;
use occt_extrema2::ext_ps::ProjectPointOnSurf;
use occt_extrema2::gen_ext_ps::ExtAlgo;
use occt_geom::{GeomAdaptorSurface, HSurface};
use occt_gp::{Pnt, Pnt2d, XYZ};
use occt_topo::brep::tool as brep_tool;
use occt_topo::{Edge, Face};

use crate::error::Result;

/// So many places are asked along each side of the box around the patch.
const PLACES: i32 = 16;

/// One of the two faces of the round, made larger, with the place where the round ends on it.
pub(super) struct Support {
    surface: GeomAdaptorSurface,
    end: Pnt2d,
    /// The radius, with the sign of the side of the normal on which the ball is.
    side: f64,
}

impl Support {
    /// Where the ball touches the face, and its centre.
    fn ball(&self, u: f64, v: f64) -> Option<(XYZ, XYZ)> {
        let d = self.surface.d1(u, v).ok()?;
        let n = d.d1u.crossed(&d.d1v).xyz();
        let long = n.modulus();
        (long > 1.0e-12).then(|| (d.p.xyz(), d.p.xyz() + n * (self.side / long)))
    }
}

/// Both faces, if a ball of the radius `r` rolls on them past the places where the round ends. The two places need not belong to
/// one position of the ball: the round may end earlier on one face.
pub(super) fn supports(on: [(&HSurface, Pnt2d); 2], r: f64) -> Result<Option<[Support; 2]>> {
    let mut best: Option<(f64, [Support; 2])> = None;
    for sides in [[r, r], [r, -r], [-r, r], [-r, -r]] {
        let make = |i: usize| -> Result<Support> {
            Ok(Support { surface: GeomAdaptorSurface::new(on[i].0)?, end: on[i].1, side: sides[i] })
        };
        let both = [make(0)?, make(1)?];
        let [Some((_, a)), Some((_, b))] = [0, 1].map(|i: usize| both[i].ball(on[i].1.x(), on[i].1.y())) else {
            return Ok(None);
        };
        let apart = (a - b).modulus();
        if best.as_ref().is_none_or(|b| apart < b.0) {
            best = Some((apart, both));
        }
    }
    let rolls = |on: &[Support; 2]| {
        let mut ends = on.iter().map(|s| Some(s.ball(s.end.x(), s.end.y())?.0));
        ends.all(|p| p.and_then(|p| from_faces(on, &p)).is_some_and(|off| off.abs() < 1.0e-3))
    };
    Ok(best.map(|b| b.1).filter(rolls))
}

/// Where `f` is nothing, near `x`: Newton's way, with differences for the derivatives.
fn root<const N: usize>(f: &dyn Fn(&[f64; N]) -> Option<[f64; N]>, mut x: [f64; N]) -> Option<[f64; N]> {
    let size = |y: &[f64; N]| y.iter().fold(0.0, |m: f64, v| m.max(v.abs()));
    let mut y = f(&x)?;
    for _ in 0..40 {
        if size(&y) < 1.0e-8 {
            return Some(x);
        }
        // The columns are the derivatives, and the last one is what is left.
        let mut m = [[0.0; 5]; N];
        for j in 0..N {
            let (mut to, h) = (x, 1.0e-6 * (1.0 + x[j].abs()));
            to[j] += h;
            let there = f(&to)?;
            (0..N).for_each(|i| m[i][j] = (there[i] - y[i]) / h);
        }
        (0..N).for_each(|i| m[i][4] = -y[i]);
        for j in 0..N {
            let k = (j..N).max_by(|&a, &b| m[a][j].abs().total_cmp(&m[b][j].abs()))?;
            m.swap(j, k);
            let row = m[j];
            if row[j].abs() < 1.0e-14 {
                return None;
            }
            for (_, other) in m.iter_mut().enumerate().filter(|(i, _)| *i != j) {
                let part = other[j] / row[j];
                (0..5).for_each(|k| other[k] -= part * row[k]);
            }
        }
        let mut step = 1.0;
        loop {
            let to: [f64; N] = std::array::from_fn(|j| x[j] + step * m[j][4] / m[j][j]);
            match f(&to) {
                Some(there) if size(&there) < size(&y) => {
                    (x, y) = (to, there);
                    break;
                }
                _ if step < 1.0e-3 => return None,
                _ => step *= 0.5,
            }
        }
    }
    None
}

/// The ball with the centre `c` that touches at `a` and `b`: how far `p` lies outside it (below 0: inside), or nothing where
/// the round does not reach `p`.
fn beyond(p: &XYZ, c: &XYZ, a: &XYZ, b: &XYZ, r: f64) -> Option<f64> {
    let (a, b, d) = (*a - *c, *b - *c, *p - *c);
    // d = x a + y b, by its products with both.
    let (aa, ab, bb, da, db) = (a.dot(a), a.dot(b), b.dot(b), d.dot(a), d.dot(b));
    let (x, y) = (da * bb - db * ab, db * aa - da * ab);
    let least = -1.0e-3 * aa * bb;
    (x >= least && y >= least).then(|| d.modulus() - r)
}

/// How far `p` lies outside the ball that rolls on both faces.
fn from_faces(on: &[Support; 2], p: &XYZ) -> Option<f64> {
    let [s, t] = on;
    let x = root::<4>(
        &|x| {
            let ((a, c), (b, e)) = (s.ball(x[0], x[1])?, t.ball(x[2], x[3])?);
            let way = (a - c).crossed(b - c);
            let gap = c - e;
            Some([gap.x(), gap.y(), gap.z(), (*p - c).dot(way) / way.modulus().max(1.0e-12)])
        },
        [s.end.x(), s.end.y(), t.end.x(), t.end.y()],
    )?;
    let ((a, c), (b, _)) = (s.ball(x[0], x[1])?, t.ball(x[2], x[3])?);
    beyond(p, &c, &a, &b, s.side.abs())
}

/// How far `p` lies outside the ball that rolls on a face and an edge.
fn from_edge(s: &Support, edge: &BRepAdaptorCurve, start: f64, p: &XYZ) -> Option<f64> {
    let r = s.side.abs();
    let x = root::<3>(
        &|x| {
            let ((a, c), e) = (s.ball(x[0], x[1])?, edge.d1(x[2]).ok()?);
            let b = e.p.xyz();
            let (way, along) = ((a - c).crossed(b - c), e.d1.xyz());
            let part = |v: XYZ, w: XYZ| v.dot(w) / w.modulus().max(1.0e-12);
            Some([(b - c).modulus() - r, part(b - c, along), part(*p - c, way)])
        },
        [s.end.x(), s.end.y(), start],
    )?;
    let within = x[2] >= edge.first_parameter() - 1.0e-6 && x[2] <= edge.last_parameter() + 1.0e-6;
    let ((a, c), b) = (s.ball(x[0], x[1])?, edge.d0(x[2]).ok()?.xyz());
    beyond(p, &c, &a, &b, r).filter(|_| within)
}

/// The largest distance of the patch `surface` with the `border` from the ball that rolls on, and where it is. `edges` and `faces` are those at the
/// corner, an edge with its parameter there. Distances up to `enough` are not looked into.
pub(super) fn worst(
    surface: &HSurface,
    border: &[Pnt2d],
    on: &[Support; 2],
    edges: &[(Edge, f64)],
    faces: &[Face],
    enough: f64,
) -> Result<(f64, Pnt)> {
    let patch = GeomAdaptorSurface::new(surface)?;
    let curves = edges.iter().map(|(e, t)| Ok((BRepAdaptorCurve::new(e)?, *t))).collect::<Result<Vec<_>>>()?;
    let faces = faces.iter().map(|f| Ok(brep_tool::surface_transformed(f)?)).collect::<Result<Vec<_>>>()?;
    let span = |of: fn(&Pnt2d) -> f64| {
        border.iter().map(of).fold((f64::MAX, f64::MIN), |m, x| (m.0.min(x), m.1.max(x)))
    };
    let ((u0, u1), (v0, v1)) = (span(Pnt2d::x), span(Pnt2d::y));
    let mut found = (0.0, Pnt::default());
    for k in 0..PLACES * PLACES {
        let part = |i: i32| (f64::from(i) + 0.5) / f64::from(PLACES);
        let (u, v) = (u0 + (u1 - u0) * part(k / PLACES), v0 + (v1 - v0) * part(k % PLACES));
        // Inside, if a ray from it crosses the border an odd number of times.
        let crosses = |i: usize| {
            let (a, b) = (&border[i], &border[(i + 1) % border.len()]);
            (a.y() > v) != (b.y() > v) && u < a.x() + (b.x() - a.x()) * (v - a.y()) / (b.y() - a.y())
        };
        if (0..border.len()).filter(|&i| crosses(i)).count() % 2 == 0 {
            continue;
        }
        let p = patch.d0(u, v)?;
        let at = p.xyz();
        let Some(first) = from_faces(on, &at) else { continue };
        let mut off = first;
        for (curve, start) in &curves {
            if off.abs() <= enough {
                break;
            }
            for s in on {
                off = from_edge(s, curve, *start, &at).filter(|o| o.abs() < off.abs()).unwrap_or(off);
            }
        }
        // Inside the ball it may be a point of a face that is left.
        if off < -enough {
            for face in faces.iter().flatten() {
                let near = ProjectPointOnSurf::new(&p, face, ExtAlgo::Grad)?;
                if near.nb_points() > 0 {
                    off = off.max(-near.lower_distance()?);
                }
            }
        }
        if off.abs() > found.0 {
            found = (off.abs(), p);
        }
    }
    Ok(found)
}
