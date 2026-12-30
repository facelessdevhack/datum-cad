//! Upright lines on a face that stands upright along them.

use occt_geom::geom2d::{GeomCurve2d, HCurve2d};
use occt_geom::GeomSurface;
use occt_gp::{Pnt, Pnt2d};

use crate::swept::fit::{flat_curve, foot, interpolated, stretch};
use crate::swept::{Step, Surf};

/// The curve on a surface of an upright line, over the line's length `h` from `p` to `q`: straight from `a` to `b`, or where
/// that strays, along the surface beside the line. And how far (mm) it strays.
pub(super) fn upright_on(
    s: &Surf,
    (p, q): (Pnt, Pnt),
    (a, b): (Pnt2d, Pnt2d),
    h: f64,
) -> Step<(HCurve2d, f64)> {
    let at = |f: f64| Pnt::from_xyz(p.xyz() + (q.xyz() - p.xyz()) * f);
    let strays = |c: &HCurve2d, n: usize| -> Step<f64> {
        let mut most: f64 = 0.0;
        for j in 0..=n {
            let place = c.d0(h * j as f64 / n as f64)?;
            let there = s.s.d0(place.x(), place.y())?;
            most = most.max(there.distance(&at(j as f64 / n as f64)));
        }
        Ok(most)
    };
    let straight = stretch(a, b, 0.0, h)?;
    let off = strays(&straight, 8)?;
    if off < 2e-5 {
        return Ok((straight, off));
    }
    const PLACES: usize = 17;
    let last = (PLACES - 1) as f64;
    let mut t = Vec::with_capacity(PLACES);
    let mut places = Vec::with_capacity(2 * PLACES);
    let (mut u, mut v) = (a.x(), a.y());
    for j in 0..PLACES {
        let f = j as f64 / last;
        t.push(h * f);
        if j > 0 {
            let next = (u + (b.x() - a.x()) / last, v + (b.y() - a.y()) / last);
            (u, v) = foot(s, at(f), next);
        }
        places.extend(if j == PLACES - 1 {
            [b.x(), b.y()]
        } else {
            [u, v]
        });
    }
    let Some(spline) = interpolated(&t, 2, places, 3) else {
        return Ok((straight, off));
    };
    let beside = flat_curve(&spline, 2, 0)?;
    let nearer = strays(&beside, 64)?;
    Ok(if nearer < off {
        (beside, nearer)
    } else {
        (straight, off)
    })
}

#[cfg(test)]
mod tests {
    use std::sync::{Arc, OnceLock};

    use occt_geom::BezierSurface;
    use occt_topo::Face;

    use super::*;

    /// `heights` are the poles along z.
    fn patch(heights: [f64; 3]) -> Surf {
        let poles: Vec<Pnt> = [0.0, 1.0]
            .into_iter()
            .flat_map(|x| heights.map(|z| Pnt::new(x, 0.0, z)))
            .collect();
        Surf {
            face: Face::default(),
            s: Arc::new(BezierSurface::new(&poles, 3).unwrap().into()),
            sign: 1.0,
            side: true,
            trace: None,
            u_periodic: false,
            v_periodic: false,
            plane: false,
            rect: true,
            u0: 0.0,
            u1: 1.0,
            v0: 0.0,
            v1: 1.0,
            su0: 0.0,
            su1: 1.0,
            sv0: 0.0,
            sv1: 1.0,
            uv: Vec::new(),
            p: Vec::new(),
            g: Vec::new(),
            sn: Vec::new(),
            t: Vec::new(),
            t0: Vec::new(),
            class: OnceLock::new(),
        }
    }

    #[test]
    fn an_upright_line_follows_its_surface() {
        let line = (Pnt::new(0.5, 0.0, 0.0), Pnt::new(0.5, 0.0, 1.0));
        let flat = (Pnt2d::new(0.5, 0.0), Pnt2d::new(0.5, 1.0));
        let (c, off) = upright_on(&patch([0.0, 0.5, 1.0]), line, flat, 1.0).unwrap();
        assert!(off < 1e-12 && c.d0(0.5).unwrap().distance(&Pnt2d::new(0.5, 0.5)) < 1e-12);
        // Where the heights lie unevenly on the surface a straight curve is far off.
        let s = patch([0.0, 0.4, 1.0]);
        let (c, off) = upright_on(&s, line, flat, 1.0).unwrap();
        assert!(off < 2e-5, "{off}");
        assert!(s.at(c.d0(0.3).unwrap()).distance(&Pnt::new(0.5, 0.0, 0.3)) < 2e-5);
    }

    #[test]
    fn the_foot_of_a_point_stays_on_the_surface() {
        let s = patch([0.0, 0.2, 1.0]);
        let (u, v) = foot(&s, Pnt::new(0.25, 1.0, 0.5), (0.5, 0.5));
        assert!((u - 0.25).abs() < 1e-9 && (s.at(Pnt2d::new(u, v)).z() - 0.5).abs() < 1e-9);
        let (u, v) = foot(&s, Pnt::new(-3.0, 0.0, 2.0), (0.5, 0.5));
        assert_eq!((u, v), (0.0, 1.0));
    }
}
