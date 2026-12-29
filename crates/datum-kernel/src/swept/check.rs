//! Whether a swept volume is the one of its part: held against the part itself, all over both.
//!
//! The kernel calls a solid valid if its faces, edges and corners fit together, which does not say it is the right solid.
//! Over a place in the plane the right one begins where the part begins, ends where the part ends plus the travel, and has
//! nothing in between: no hollow, no undercut. With a clearance no wall may be nearer than that to the part as it was given.

use std::cell::OnceCell;

use occt_brepbuilder::MakeEdge;
use occt_brepextrema::nearest::{nearest, within, Body};
use occt_geom::GeomCurve;
use occt_gp::{Pnt, Trsf};
use occt_topo::Shape;

use super::borders::visible_hit;
use super::mend::Post;
use super::{each, only, Chain, Fitted, Hit, Kind, Life, Options, Step, Surf, Sweep, Vec2};
use crate::error::Answer;

/// About so many places are looked at on each of the two.
const PLACES: usize = 20_000;

/// Round each spot where a sheet was carried on so many places are looked at, along each of two directions.
const IN_SPOT: usize = 24;

/// Parts of the way along a wall at which its play is measured.
const ALONG: [f64; 3] = [0.17, 0.5, 0.83];
/// mm that a wall may be nearer to the part than the clearance, or a quarter of the clearance where that is less: as much as
/// [`differences`] sees at best. A wall is exact to about 0.001 mm in most directions, and less so where a border was made
/// loose.
const SHORT_OF: f64 = 3e-3;
/// The upper border of a wall is cut into so many stretches, and the nearest one so often by a third, to find how high it
/// is.
const STRETCHES: u32 = 32;
const THIRDS: usize = 25;

/// Where the two differ: places of the map, and of how many that were looked at. `part` is the sweep that made `result`.
///
/// Where a sheet was carried on the result may be larger than the part, by no more than it says. Neither there nor elsewhere
/// does this see what is less than about 0.003 mm ([`far`]).
pub(super) fn differences(part: &Sweep, result: &Shape, travel: f64) -> Step<(Vec<Vec2>, usize)> {
    let mut is = Sweep {
        options: Options {
            sketch: true,
            posts: Vec::new(),
            ..part.options.clone()
        },
        ..Sweep::default()
    };
    is.load(result)?;
    is.own_faces = is.faces.len();
    is.make_locator();
    let mut places = middles(&part.faces);
    places.extend(middles(&is.faces));
    for post in &part.options.posts {
        places.extend(places_round(post));
    }
    let off = each(places.len(), |i| {
        // Right on an edge two faces answer, and an outline can be as loose as an edge. What is wrong is wrong all round.
        let [x, y] = places[i];
        let differs = |x: f64, y: f64| differ_at(part, &is, travel, [x, y]);
        differs(x, y)
            && [1e-4, 3e-3].iter().all(|e| {
                differs(x + e, y + 0.3 * e)
                    && differs(x - 0.7 * e, y + 0.8 * e)
                    && differs(x - 0.2 * e, y - e)
            })
    });
    let all = places.len();
    let wrong = places.into_iter().zip(off).filter(|(_, off)| *off);
    Ok((wrong.map(|(p, _)| p).collect(), all))
}

fn places_round(post: &Post) -> Vec<Vec2> {
    let of = |f: fn(f64, f64) -> f64, from: f64| {
        [0, 1].map(|i| post.outline.iter().map(|p| p[i]).fold(from, f))
    };
    let (lo, hi) = (of(f64::min, f64::INFINITY), of(f64::max, f64::NEG_INFINITY));
    let at = |i: usize, k: usize| {
        let w = (k as f64 + 0.5) / IN_SPOT as f64 * 1.4 - 0.2;
        lo[i] + (hi[i] - lo[i]) * w
    };
    (0..IN_SPOT * IN_SPOT)
        .map(|k| [at(0, k % IN_SPOT), at(1, k / IN_SPOT)])
        .collect()
}

/// Whether the result does not begin and end over `p` where the part and its travel say.
fn differ_at(part: &Sweep, result: &Sweep, travel: f64, p: Vec2) -> bool {
    let was = part.own_layers(p);
    let now = result.layers(p);
    let ends = visible_hit(&was, 0).zip(visible_hit(&was, 1));
    let post = (part.options.posts.iter()).find(|post| post.depth(p) > -1e-6);
    let Some(post) = post else {
        let Some((low, high)) = ends else {
            return !now.is_empty();
        };
        let [begin, end] = now[..] else { return true };
        return far(part, &low, begin.z) || far(part, &high, end.z - travel);
    };
    if now.is_empty() && ends.is_none() {
        return false;
    }
    let [begin, end] = now[..] else { return true };
    let (below, above) = (begin.z, end.z - travel);
    if ends.is_some_and(|(low, high)| {
        (below > low.z && far(part, &low, below)) || (above < high.z && far(part, &high, above))
    }) {
        return true;
    }
    let most = post.outside * 1.1 + 5e-4;
    [below, above]
        .into_iter()
        .enumerate()
        .any(|(m, z)| part.outside(m, [p[0], p[1]], z, most) > most)
}

/// Whether `z` is not the height of a place of the part. A step aside of 2e-5 mm, as far as a fitted border may be off, is
/// `2e-5 / slope` in height. The rest is room for edges that are loose.
fn far(part: &Sweep, h: &Hit, z: f64) -> bool {
    let slope = part.faces[h.face].normal_z(h.u, h.v).abs();
    (z - h.z).abs() > 3e-3 + 2e-5 / slope.max(1e-6)
}

/// The part as it was given, with the clearance (mm) that it was grown by.
pub(super) struct Given {
    solid: Shape,
    clearance: f64,
    /// Turns what is seen along the move back to where that part is.
    back: Trsf,
    /// Made when it is asked for: most attempts that fail never get so far.
    body: OnceCell<Body>,
}

/// A place where a wall is too near to the part: in the map, from where the wall is seen, and how near (mm).
pub(super) struct Near {
    pub at: Vec2,
    pub seen: [bool; 2],
    pub gap: f64,
}

impl Given {
    pub fn new(solid: &Shape, clearance: f64, back: Trsf) -> Given {
        Given {
            solid: solid.clone(),
            clearance,
            back,
            body: OnceCell::new(),
        }
    }

    fn body(&self) -> Answer<&Body> {
        if self.body.get().is_none() {
            let _ = self.body.set(Body::new(&self.solid)?);
        }
        match self.body.get() {
            Some(body) => Ok(body),
            None => crate::error::fail!("the part has no body to measure against"),
        }
    }
}

/// Where the walls of the result are nearer to the part as it was given than its clearance, less [`SHORT_OF`]; and at how
/// many places that was measured. `part` is the sweep that made the result.
///
/// [`differences`] leaves out what stands upright, and does not see what is narrow. But a slit can be next to nothing wide
/// and go down to the part: its walls tell. A wall of the outline has the whole part go by.
pub(super) fn walls_too_near(part: &Sweep, given: &Given) -> Step<(Vec<Near>, usize)> {
    let reach = given.clearance - SHORT_OF.min(given.clearance / 4.0);
    let (body, back) = (given.body()?, &given.back);
    let walls: Vec<&Chain> = (part.chains.iter().zip(&part.life))
        .filter(|(c, life)| **life == Life::Alive && c.kind != Kind::Shared)
        .map(|(c, _)| c)
        .collect();
    let measured = each(
        walls.len() * ALONG.len(),
        |i| -> Step<(bool, Option<Near>)> {
            let c = walls[i / ALONG.len()];
            let Some((low, high)) = part.line_of_wall(c, ALONG[i % ALONG.len()])? else {
                return Ok((false, None));
            };
            let line = Body::new(MakeEdge::from_points(&low, &high)?.edge()?.as_shape())?;
            // Where all of the line is just as far from the part as `reach`, `within` cannot tell and fails. How far it is
            // can be told.
            let place = match within(body, &line, back, reach) {
                Ok(place) => place,
                Err(_) => nearest(body, &line, back)?.filter(|p| p.distance <= reach),
            };
            let near = place.map(|place| Near {
                at: [low.x(), low.y()],
                seen: match c.kind {
                    Kind::Outline => [true; 2],
                    _ => only(c.m),
                },
                gap: place.distance,
            });
            Ok((true, near))
        },
    );
    let (mut near, mut all) = (Vec::new(), 0);
    for measured in measured {
        let (is_one, place) = measured?;
        all += usize::from(is_one);
        near.extend(place);
    }
    Ok((near, all))
}

impl Sweep {
    /// The upright line of a wall at a part of its way, where the solid is. None where the wall is so low that nothing along
    /// it can be much nearer than its ends.
    fn line_of_wall(&self, c: &Chain, along: f64) -> Step<Option<(Pnt, Pnt)>> {
        let place = |g: &Fitted, along: f64| -> Step<Option<Pnt>> {
            let Some(line) = &g.c else { return Ok(None) };
            Ok(Some(line.d0(g.t0 + (g.t1 - g.t0) * along)?))
        };
        let Some(p) = place(&c.lo, along)? else {
            return Ok(None);
        };
        let line = |a: f64, b: f64| {
            let at = |z: f64| Pnt::new(p.x(), p.y(), z);
            (at(a.min(b)), at(a.max(b)))
        };
        if c.kind == Kind::Outline {
            return Ok(Some(line(self.lo[2] - 1.0, self.hi[2] + 1.0)));
        }
        // The upper border has parameters of its own.
        let far = |along: f64| -> Step<f64> {
            let q = place(&c.hi, along)?;
            Ok(q.map_or(f64::INFINITY, |q| (q.x() - p.x()).hypot(q.y() - p.y())))
        };
        let mut nearest = (f64::INFINITY, 0.0);
        for i in 0..=STRETCHES {
            let along = f64::from(i) / f64::from(STRETCHES);
            let d = far(along)?;
            if d < nearest.0 {
                nearest = (d, along);
            }
        }
        let step = 1.0 / f64::from(STRETCHES);
        let (mut a, mut b) = ((nearest.1 - step).max(0.0), (nearest.1 + step).min(1.0));
        for _ in 0..THIRDS {
            let (x, y) = (a + (b - a) / 3.0, b - (b - a) / 3.0);
            if far(x)? < far(y)? {
                b = y;
            } else {
                a = x;
            }
        }
        let Some(q) = place(&c.hi, (a + b) / 2.0)? else {
            return Ok(None);
        };
        Ok(((q.z() - p.z()).abs() > SHORT_OF).then(|| line(p.z(), q.z())))
    }
}

/// Middles of triangles, seen along z: some of every face.
fn middles(faces: &[Surf]) -> Vec<Vec2> {
    let count: usize = faces.iter().filter(|f| !f.side).map(|f| f.t0.len()).sum();
    let every = count / PLACES + 1;
    let of_face = |f: &Surf| -> Vec<Vec2> {
        let corners =
            f.t0.iter()
                .step_by(every)
                .map(|t| t.map(|k| [f.p[k].x(), f.p[k].y()]));
        corners.filter_map(middle).collect()
    };
    faces.iter().filter(|f| !f.side).flat_map(of_face).collect()
}

/// None if the triangle is seen edge on, or too near the outline to tell.
fn middle([p, q, r]: [Vec2; 3]) -> Option<Vec2> {
    let area = ((q[0] - p[0]) * (r[1] - p[1]) - (q[1] - p[1]) * (r[0] - p[0])).abs();
    let side = |a: Vec2, b: Vec2| (b[0] - a[0]).hypot(b[1] - a[1]);
    let round = side(p, q) + side(q, r) + side(r, p);
    (area >= 1e-3 * round).then(|| [(p[0] + q[0] + r[0]) / 3.0, (p[1] + q[1] + r[1]) / 3.0])
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A ball, and a small one that looks out of it below. Seen from there the small one stands in front of the large one.
    fn balls(large: f64, small: f64) -> Shape {
        let mut ctx = crate::context::empty_ctx();
        let mut c = ctx.pin_mut();
        let (large, small) = (
            c.sphere(2.0 * large).unwrap(),
            c.sphere(2.0 * small).unwrap(),
        );
        let small = c.translate(small, 0.0, 0.0, -11.0).unwrap();
        let both = c.fuse(large, small).unwrap();
        c.shape(both).unwrap().clone()
    }

    #[test]
    fn a_wall_is_no_nearer_to_the_part_than_the_clearance() {
        let mut grown = Sweep::default();
        grown.run(&balls(10.3, 4.3), 30.0).unwrap();
        let near = |given: &Shape| {
            let given = Given::new(given, 0.3, Trsf::default());
            walls_too_near(&grown, &given).unwrap()
        };
        let (none, all) = near(&balls(10.0, 4.0));
        assert!(none.is_empty() && all > 5, "{} of {all}", none.len());
        assert!(near(&balls(10.002, 4.002)).0.is_empty());
        // The wall beside the small ball is seen from below only. That of the outline is seen from both sides, and the one
        // beside the small ball ends at the large one.
        for (part, radii) in [
            (balls(10.0, 4.2), vec![4.3]),
            (balls(10.2, 4.0), vec![4.3, 10.3]),
        ] {
            let (near, _) = near(&part);
            for x in &near {
                let radius = x.at[0].hypot(x.at[1]);
                assert_eq!(x.seen, [true, radius > 5.0]);
                assert!((0.09..0.2).contains(&x.gap), "{}", x.gap);
            }
            for radius in radii {
                let is_there = |x: &Near| (x.at[0].hypot(x.at[1]) - radius).abs() < 1e-4;
                assert!(near.iter().any(is_there), "{radius}");
            }
        }
    }

    #[test]
    fn a_triangle_seen_edge_on_tells_nothing() {
        assert_eq!(
            middle([[0.0, 0.0], [3.0, 0.0], [0.0, 3.0]]),
            Some([1.0, 1.0])
        );
        assert_eq!(
            middle([[0.0, 0.0], [0.0, 3.0], [3.0, 0.0]]),
            Some([1.0, 1.0])
        );
        assert_eq!(middle([[0.0, 0.0], [1.0, 0.0], [2.0, 1e-4]]), None);
        assert_eq!(middle([[f64::NAN, 0.0], [1.0, 0.0], [0.0, 1.0]]), None);
    }
}
