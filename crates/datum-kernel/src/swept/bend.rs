//! A face of a solid that is grown, brought to the common border with its neighbour.
//!
//! Where two faces meet at a flat angle, the normals of the one and of the other take the points of their edge to two
//! places. The edge goes to one (`grower.rs`), and each face has to end there. So it slides along itself: at the border as
//! far as it takes, and less and less over about a quarter of the face. What slides along itself stays at its distance.
//!
//! How far it slides is known along its borders only. In between it is a cubic spline over a few cells, the one with the
//! smallest numbers that has these values there, so it fades out next to the border, whatever the outline of the face is.
//! The spline surface through the moved places comes near to the borders, and its poles are moved a little until it runs
//! along them.

use occt_bspl::bsplclib::eval_bspline_basis;
use occt_geom::{BSplineSurface, GeomSurface};
use occt_gp::{Pnt, Pnt2d, Vec3};

use crate::error::{fail, Answer};

/// How many cells the face has each way: as few as do.
const CELLS: [usize; 4] = [8, 16, 32, 64];
/// They do if no more than this part of the longest slide is left.
const LEFT: f64 = 1e-2;
/// The search for the smallest numbers ends after so many rounds, where the slope is no more than this part of the first, or
/// where so many rounds take away less than a fifth of what is left.
const ROUNDS: usize = 300;
const LEVEL: f64 = 1e-12;
const STEADY: usize = 16;
/// How much the size of the numbers counts beside what their sums miss (squares). Borders that are a little loose next to a
/// corner would else make them large.
const SMALL: f64 = 1e-4;

/// A place on the border of a face, and how far (mm) from where its own normal takes it the common border is.
pub(super) struct Pull {
    pub at: Pnt2d,
    /// Along the face.
    pub slide: Vec3,
    /// Along its normal.
    pub rise: f64,
}

impl Pull {
    pub fn new(at: Pnt2d, by: Vec3, normal: Vec3) -> Pull {
        let rise = by.dot(&normal);
        Pull {
            at,
            slide: by - normal * rise,
            rise,
        }
    }
    pub fn size(&self) -> f64 {
        self.slide.magnitude().max(self.rise.abs())
    }
}

pub(super) struct Bend {
    from: [f64; 2],
    cell: [f64; 2],
    cells: usize,
    /// Three numbers for the slide and one for the rise, per spline over four by four cells.
    numbers: Vec<[f64; 4]>,
}

/// How much every unknown counts in one value: only a few do.
type Row = Vec<(usize, f64)>;

impl Bend {
    /// The bounds of the face are u from, u to, v from, v to. `pulls` gives the places of its border, so many along every
    /// edge.
    pub fn new(
        [u0, u1, v0, v1]: [f64; 4],
        pulls: &dyn Fn(usize) -> Answer<Vec<Pull>>,
    ) -> Answer<Bend> {
        let mut out = Bend {
            from: [u0, v0],
            cell: [0.0; 2],
            cells: 0,
            numbers: Vec::new(),
        };
        for cells in CELLS {
            out.cell = [(u1 - u0) / cells as f64, (v1 - v0) / cells as f64];
            out.cells = cells;
            let pulls = pulls(2 * cells)?;
            let most = pulls.iter().fold(0.0, |most: f64, p| most.max(p.size()));
            let rows: Vec<Row> = pulls.iter().map(|p| out.row(p.at.x(), p.at.y())).collect();
            let wanted: Vec<[f64; 4]> = (pulls.iter())
                .map(|p| [p.slide.x(), p.slide.y(), p.slide.z(), p.rise])
                .collect();
            let left;
            let count = (cells + 3) * (cells + 3);
            (out.numbers, left) = smallest(&rows, wanted, count, most * LEFT * 0.1);
            if left.iter().all(|left| largest(left) <= most * LEFT) {
                break;
            }
        }
        Ok(out)
    }

    /// The splines that are not 0 at a place, and how much each counts.
    fn row(&self, u: f64, v: f64) -> Row {
        let of = |k: usize, x: f64| {
            let x = (x - self.from[k]) / self.cell[k];
            let cell = x.floor();
            let t = x - cell;
            let weights = [
                (1.0 - t).powi(3),
                (3.0 * t - 6.0) * t * t + 4.0,
                ((3.0 - 3.0 * t) * t + 3.0) * t + 1.0,
                t * t * t,
            ];
            // The first spline begins three cells before the face.
            weights
                .map(|w| w / 6.0)
                .into_iter()
                .zip(0..)
                .map(move |(w, i)| (cell + f64::from(i), w))
        };
        let last = (self.cells + 2) as f64;
        let is_one = |x: &(f64, f64)| x.0 >= 0.0 && x.0 <= last;
        let along_v: Vec<(f64, f64)> = of(1, v).filter(is_one).collect();
        let mut row = Row::with_capacity(16);
        for (i, w) in of(0, u).filter(is_one) {
            row.extend(along_v.iter().map(|(j, x)| {
                let at = i as usize * (self.cells + 3) + *j as usize;
                (at, w * x)
            }));
        }
        row
    }

    /// How far (mm) the place slides, from where the normal alone takes it.
    pub fn at(&self, u: f64, v: f64, normal: &Vec3) -> Vec3 {
        occt_parallel::tick();
        let [x, y, z, rise] = sum(&self.row(u, v), &self.numbers);
        let slide = Vec3::new(x, y, z);
        slide + *normal * (rise - slide.dot(normal))
    }
}

fn sum<const D: usize>(row: &Row, numbers: &[[f64; D]]) -> [f64; D] {
    let mut out = [0.0; D];
    for (i, w) in row {
        for (out, x) in out.iter_mut().zip(&numbers[*i]) {
            *out += w * x;
        }
    }
    out
}

/// The smallest numbers whose sums over the rows come as near as they can to what is wanted, and what is left of that. It
/// ends where that is no more than `enough` in any number. Conjugate gradients, for every column of its own.
fn smallest<const D: usize>(
    rows: &[Row],
    wanted: Vec<[f64; D]>,
    count: usize,
    enough: f64,
) -> (Vec<[f64; D]>, Vec<[f64; D]>) {
    let mut x = vec![[0.0; D]; count];
    let mut left = wanted;
    let mut way = vec![[0.0; D]; count];
    let mut steep = [0.0; D];
    let mut first = [f64::INFINITY; D];
    let mut before = [f64::INFINITY; D];
    for round in 0..=ROUNDS {
        // Down the slope of what is missed, for the columns that are not there yet.
        let mut slope: Vec<[f64; D]> = x.iter().map(|x| x.map(|x| -SMALL * x)).collect();
        for (row, left) in rows.iter().zip(&left) {
            for (i, w) in row {
                (0..D).for_each(|k| slope[*i][k] += w * left[k]);
            }
        }
        let now = squares(&slope);
        if round == 0 {
            first = now;
        }
        let far = farthest(&left);
        let goes_on: [bool; D] =
            std::array::from_fn(|k| far[k] > enough && now[k] > first[k] * LEVEL * LEVEL);
        if round == ROUNDS || !goes_on.contains(&true) {
            break;
        }
        if round % STEADY == 0 {
            if (0..D).all(|k| !goes_on[k] || far[k] > 0.8 * before[k]) {
                break;
            }
            before = far;
        }
        occt_parallel::ticks(rows.len());
        for (way, slope) in way.iter_mut().zip(&slope) {
            for k in 0..D {
                let keep = if steep[k] > 0.0 {
                    now[k] / steep[k]
                } else {
                    0.0
                };
                way[k] = slope[k] + keep * way[k];
            }
        }
        steep = now;
        let along: Vec<[f64; D]> = rows.iter().map(|row| sum(row, &way)).collect();
        let (a, b) = (squares(&along), squares(&way));
        let step: [f64; D] = std::array::from_fn(|k| {
            let by = a[k] + SMALL * b[k];
            if goes_on[k] && by > 0.0 {
                now[k] / by
            } else {
                0.0
            }
        });
        for (x, way) in x.iter_mut().zip(&way) {
            (0..D).for_each(|k| x[k] += step[k] * way[k]);
        }
        for (left, along) in left.iter_mut().zip(&along) {
            (0..D).for_each(|k| left[k] -= step[k] * along[k]);
        }
    }
    (x, left)
}

fn largest<const D: usize>(x: &[f64; D]) -> f64 {
    x.iter().fold(0.0, |far, x| far.max(x.abs()))
}

/// The sum of the squares of every column, and the largest number.
fn squares<const D: usize>(x: &[[f64; D]]) -> [f64; D] {
    std::array::from_fn(|k| x.iter().map(|x| x[k] * x[k]).sum())
}
fn farthest<const D: usize>(x: &[[f64; D]]) -> [f64; D] {
    std::array::from_fn(|k| x.iter().fold(0.0, |far: f64, x| far.max(x[k].abs())))
}

/// `s` with its poles moved as little as it takes to go through these places, and how far (mm) it is off each.
pub(super) fn pulled(
    s: &BSplineSurface,
    places: &[(Pnt2d, Pnt)],
    enough: f64,
) -> Answer<(BSplineSurface, Vec<f64>)> {
    let m = s.nb_v_poles() as usize;
    let of = |flat: &[f64], degree: i32, x: f64| -> Answer<(usize, Vec<f64>)> {
        let mut values = vec![0.0; degree as usize + 1];
        match eval_bspline_basis(
            0,
            degree + 1,
            flat,
            x,
            false,
            &mut values,
            degree as usize + 1,
        ) {
            Ok(first) => Ok((first as usize - 1, values)),
            Err(_) => fail!("a grown face has a place outside of its surface"),
        }
    };
    let (mut rows, mut wanted) = (Vec::new(), Vec::new());
    for (at, to) in places {
        occt_parallel::tick();
        let (i, a) = of(s.u_knot_sequence(), s.u_degree(), at.x())?;
        let (j, b) = of(s.v_knot_sequence(), s.v_degree(), at.y())?;
        let mut row = Row::with_capacity(a.len() * b.len());
        for (i, a) in a.iter().zip(i..).map(|(a, i)| (i, a)) {
            row.extend(b.iter().zip(j..).map(|(b, j)| (i * m + j, a * b)));
        }
        rows.push(row);
        let off = Vec3::from_points(&s.d0(at.x(), at.y())?, to);
        wanted.push([off.x(), off.y(), off.z()]);
    }
    let (by, left) = smallest(&rows, wanted, s.poles().len(), enough);
    let poles: Vec<Pnt> = (s.poles().iter().zip(&by))
        .map(|(p, [x, y, z])| p.translated(&Vec3::new(*x, *y, *z)))
        .collect();
    let made = BSplineSurface::new(
        &poles,
        m,
        s.u_knots(),
        s.v_knots(),
        s.u_multiplicities(),
        s.v_multiplicities(),
        s.u_degree(),
        s.v_degree(),
        false,
        false,
    );
    Ok((made?, left.iter().map(largest).collect()))
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Pulls along two borders of a flat face: one slides, the other one stays.
    fn slid(count: usize) -> Vec<Pull> {
        let up = Vec3::new(0.0, 0.0, 1.0);
        let place = |i: usize| (i as f64 + 0.5) / count as f64;
        let pull = |u: f64, v: f64, by: Vec3| Pull::new(Pnt2d::new(u, v), by, up);
        let mut out = Vec::new();
        for w in (0..count).map(place) {
            out.push(pull(2.0, 5.0 * w, Vec3::new(0.01, 0.002 * w, 1e-4)));
            out.push(pull(4.0, 5.0 * w, Vec3::new(0.0, 0.0, 0.0)));
        }
        out
    }

    #[test]
    fn a_slide_fades_out_beside_its_border() {
        let up = Vec3::new(0.0, 0.0, 1.0);
        let bend = Bend::new([2.0, 4.0, 0.0, 5.0], &|count| Ok(slid(count))).unwrap();
        for v in [0.7, 2.5, 4.4] {
            let at = bend.at(2.0, v, &up);
            let wanted = Vec3::new(0.01, 0.0004 * v, 1e-4);
            assert!((at - wanted).magnitude() < 1e-4, "{at:?} at {v}");
            assert!(bend.at(2.25, v, &up).x() < 0.6 * at.x());
            assert!(bend.at(3.0, v, &up).magnitude() < 1e-5);
            assert!(bend.at(4.0, v, &up).magnitude() < 1e-5);
        }
        let normal = Vec3::new(0.6, 0.0, 0.8);
        let at = bend.at(2.0, 2.5, &normal);
        assert!((at.dot(&normal) - 1e-4).abs() < 1e-5, "{at:?}");
    }

    #[test]
    fn the_smallest_numbers_of_all_that_do() {
        // One sum of three numbers says nothing about each. A number that counts in none stays 0.
        let rows = vec![vec![(0, 1.0), (1, 1.0)], vec![(3, 2.0)]];
        let (x, left) = smallest(&rows, vec![[4.0], [6.0]], 5, 1e-9);
        for (x, wanted) in x.iter().zip([2.0, 2.0, 0.0, 3.0, 0.0]) {
            assert!((x[0] - wanted).abs() < 1e-3, "{x:?}");
        }
        assert!(left.iter().all(|left| largest(left) < 1e-3));
    }
}
