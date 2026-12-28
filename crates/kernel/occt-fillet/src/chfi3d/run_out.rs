//! The surface of a round that runs out at a corner. (Not in OCCT.)
//!
//! Where a round in a hollow and one on a ridge meet and the third edge stays sharp, OCCT draws a free surface from the end of the
//! one on the ridge over the round in the hollow and the top. It keeps to its borders and to the faces along them. Between them it
//! may stand out of the round in the hollow, or lie deeper than the ball (see [`super::corner_check`]).
//!
//! Then the ball rolls on between the top and the round in the hollow, and gets smaller on the way, until nothing is left of it
//! where the sharp edge begins. Its sections are circles, each on both faces and in the direction of both there. Each of these
//! balls lies in the body that has the round in the hollow already and is not larger than the first one, so the surface keeps
//! both limits.

use std::sync::Arc;

use occt_bspl::bsplclib;
use occt_geom::geom2d::{BSplineCurve2d, GeomCurve2d, HCurve2d};
use occt_geom::{BSplineSurface, HSurface, PropsSurface, Surface};
use occt_gp::{Pnt, Pnt2d};

use super::patch_check::{root, Support};
use crate::error::{Error, Result};

/// The surface along the ball is a polynomial of this degree in each of so many pieces: more where its borders do not lie on
/// both faces with the fewer ones. (Near the pole of a ball the parameters of a line turn fast.)
const DEGREE: usize = 5;
const PIECES: [usize; 3] = [8, 32, 128];

/// So near (mm) the borders lie on both faces.
const NEAR: f64 = 1.0e-5;

/// So near to a straight angle (the cosine of half of it) the two faces are one, and there is no round between them.
const FLAT: f64 = 1.0e-3;

pub(super) struct RunOut {
    /// From the top to the round in the hollow, and from the round on the ridge to the point where nothing is left.
    pub(super) surface: HSurface,
    /// Its borders on both, with the same parameter.
    pub(super) on_top: HCurve2d,
    pub(super) on_round: HCurve2d,
}

/// The ball of the radius `r` between `top` and `round`, the round in the hollow. `first`: where it touches both at the end of
/// the round on the ridge; `last`: where the round in the hollow ends on the wall beside the sharp edge. Nothing where no ball
/// is found on the way, or the borders do not come near enough to both.
pub(super) fn run_out(on: [&Support; 2], r: f64, first: [Pnt2d; 2], last: Pnt2d) -> Result<Option<RunOut>> {
    for pieces in PIECES {
        let Some(made) = in_pieces(on, r, first, last, pieces)? else { return Ok(None) };
        if made.is_near(on, pieces)? {
            return Ok(Some(made));
        }
    }
    Ok(None)
}

impl RunOut {
    /// Whether both borders lie on their faces, asked between the places that they were made through.
    fn is_near(&self, [top, round]: [&Support; 2], pieces: usize) -> Result<bool> {
        for i in 0..=4 * pieces {
            let v = i as f64 / (4 * pieces) as f64;
            for (u, border, face) in [(0.0, &self.on_top, top), (1.0, &self.on_round, round)] {
                let (p, q) = (self.surface.d0(u, v)?, border.value(v)?);
                if !face.toward(q.x(), q.y()).is_some_and(|(on, _)| (p.xyz() - on).modulus() < NEAR) {
                    return Ok(false);
                }
            }
        }
        Ok(true)
    }
}

fn in_pieces(
    [top, round]: [&Support; 2],
    r: f64,
    first: [Pnt2d; 2],
    last: Pnt2d,
    pieces: usize,
) -> Result<Option<RunOut>> {
    // The place on the way is told by the angle at which the ball touches the round in the hollow.
    let normal = |q: &Pnt2d| round.toward(q.x(), q.y()).map(|(_, n)| n);
    let (Some(from), Some(to)) = (normal(&first[1]), normal(&last)) else { return Ok(None) };
    let aside = to - from * from.dot(to);
    let turn = aside.modulus().atan2(from.dot(to));
    if aside.modulus() < FLAT {
        return Ok(None);
    }
    let aside = aside * (1.0 / aside.modulus());

    let mut knots = vec![0.0; DEGREE];
    knots.extend((0..=pieces).map(|i| i as f64 / pieces as f64));
    knots.extend([1.0; DEGREE]);
    let places: Vec<f64> = knots[1..].windows(DEGREE).take(DEGREE + pieces).map(|k| k.iter().sum::<f64>() / DEGREE as f64).collect();
    let mut x = [first[0].x(), first[0].y(), first[1].x(), first[1].y()];
    let mut poles = [vec![], vec![], vec![]];
    let mut touches = [vec![], vec![]];
    for &v in &places {
        // Neither the radius nor the way of the ball has a bend at the round on the ridge, nor where nothing is left.
        let radius = r * (1.0 - v).powi(2) * (1.0 + 2.0 * v);
        let across = aside * (turn * v).cos() - from * (turn * v).sin();
        let both = |x: &[f64; 4]| Some((top.toward(x[0], x[1])?, round.toward(x[2], x[3])?));
        let found = root::<4>(
            &|x| {
                let ((t, m), (h, n)) = both(x)?;
                let gap = t + m * radius - h - n * radius;
                Some([gap.x(), gap.y(), gap.z(), n.dot(across) * r])
            },
            x,
        );
        let Some(now) = found else { return Ok(None) };
        let Some(((t, m), (h, n))) = both(&now) else { return Ok(None) };
        x = now;
        // A circle as a rational curve of degree 2: the middle pole lies where the directions at its ends meet.
        let weight = ((1.0 + m.dot(n)) / 2.0).max(0.0).sqrt();
        if weight < FLAT {
            return Ok(None);
        }
        let middle = t + m * radius - (m + n) * (radius / (2.0 * weight * weight));
        for (to, (p, w)) in poles.iter_mut().zip([(t, 1.0), (middle, weight), (h, 1.0)]) {
            to.extend([p.x() * w, p.y() * w, p.z() * w, w]);
        }
        touches[0].extend([x[0], x[1]]);
        touches[1].extend([x[2], x[3]]);
    }

    let through = |size: usize, values: &mut [f64]| {
        bsplclib::interpolate(DEGREE as i32, &knots, &places, &vec![0; places.len()], size, values)
            .map_err(|_| Error::NotDone("the surface of a round that runs out"))
    };
    let (mut at, mut weights) = (vec![], vec![]);
    for line in &mut poles {
        through(4, line)?;
        for &[x, y, z, w] in line.as_chunks::<4>().0 {
            at.push(Pnt::new(x / w, y / w, z / w));
            weights.push(w);
        }
    }
    let ends = knots[DEGREE..=DEGREE + pieces].to_vec();
    let mut times = vec![1; pieces + 1];
    (times[0], times[pieces]) = (DEGREE as i32 + 1, DEGREE as i32 + 1);
    let surface = BSplineSurface::new_rational(
        &at, &weights, places.len(), &[0.0, 1.0], &ends, &[3, 3], &times, 2, DEGREE as i32, false, false,
    )?;
    let [on_top, on_round] = &mut touches;
    let border = |line: &mut Vec<f64>| -> Result<HCurve2d> {
        through(2, line)?;
        let poles = line.as_chunks::<2>().0.iter().map(|&[x, y]| Pnt2d::new(x, y)).collect();
        Ok(Arc::new(BSplineCurve2d::new(poles, ends.clone(), times.clone(), DEGREE as i32, false)?.into()))
    };
    let (on_top, on_round) = (border(on_top)?, border(on_round)?);
    Ok(Some(RunOut { surface: Arc::new(Surface::BSpline(surface)), on_top, on_round }))
}
