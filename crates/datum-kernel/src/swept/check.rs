//! Whether a swept volume is the one of its part: held against the part itself, all over both and beside every border.
//!
//! The kernel calls a solid valid if its faces, edges and corners fit together, which does not say it is the right solid.
//! Over a place in the plane the right one begins where the part begins, ends where the part ends plus the travel, and has
//! nothing in between: no hollow, no undercut. So the travel must have closed every gap of the part there. With a clearance no
//! wall may be nearer than that to the part as it was given.

use std::cell::OnceCell;

use occt_brepbuilder::MakeEdge;
use occt_brepextrema::nearest::{nearest, within, Body};
use occt_geom::GeomCurve;
use occt_gp::{Pnt, Trsf};
use occt_topo::Shape;

use super::borders::visible_hit;
use super::gaps::gaps;
use super::map::cross;
use super::mend::Post;
use super::{each, only, Chain, End, Fitted, Hit, Kind, Life, Options, Step, Surf, Sweep, Vec2};
use crate::error::Answer;

/// About so many places are looked at on each of the two.
const PLACES: usize = 20_000;

/// Round each spot where a sheet was carried on so many places are looked at, along each of two directions.
const IN_SPOT: usize = 24;

/// mm. So far to either side of a border of the result the two are compared. What is wrong there counts if it is wrong on the
/// way to the border, too: at these parts of it, and as much along the border. On one line all of them could lie on a seam,
/// where a face answers twice or not at all.
const ASIDE: f64 = 3e-3;
const ON_THE_WAY: [[f64; 2]; 3] = [[1.0, 0.0], [0.65, 0.3], [0.3, -0.3]];
/// Along a wall: so many places at least, one for each turn by so much (radians), and no farther apart than this part of the
/// part's width.
const LEAST: usize = 4;
const TURN: f64 = 0.35;
const APART: f64 = 1e-2;
/// Along an edge between two faces that meet there: one at least, and so many times as far apart. None where the cosine
/// between the two is more than this: they go on into each other, and where between them it runs makes next to no difference.
const SHARED: f64 = 4.0;
const SMOOTH: f64 = 0.95;
/// A border is measured in so many steps.
const STEPS: usize = 32;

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
/// does this see what is less than about 0.003 mm in height ([`far`]). A wall that stands beside its place leaves a strip
/// there that is wrong: that is found by looking beside the borders ([`wrong_beside`]).
pub(super) fn differences(part: &Sweep, result: &Shape, travel: f64) -> Step<(Vec<Vec2>, usize)> {
    let is = located(part, result)?;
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
            && is_told(part, [x, y])
    });
    let borders = sides_of_borders(part)?;
    let beside = each(borders.len(), |i| {
        wrong_beside(part, &is, travel, borders[i])
    });
    let all = places.len() + borders.len();
    let wrong = places.into_iter().zip(off).filter(|(_, off)| *off);
    let wrong = wrong.map(|(p, _)| p).chain(beside.into_iter().flatten());
    Ok((wrong.collect(), all))
}

/// A place on a border of the result, and the way to one side of it, of length 1.
type OnBorder = (Vec2, Vec2);

/// Places all along the borders of the result, each once for either side.
fn sides_of_borders(part: &Sweep) -> Step<Vec<OnBorder>> {
    let borders: Vec<&Chain> = (part.chains.iter().zip(&part.life))
        .filter(|(_, life)| **life == Life::Alive)
        .map(|(c, _)| c)
        .collect();
    let longest = APART * f64::hypot(part.hi[0] - part.lo[0], part.hi[1] - part.lo[1]);
    let places = each(borders.len(), |i| -> Step<Vec<OnBorder>> {
        let c = borders[i];
        if c.kind != Kind::Shared {
            return places_along(&c.lo, longest, LEAST);
        }
        let mut places = places_along(&c.lo, longest * SHARED, 1)?;
        places.retain(|(p, _)| !part.goes_on_over(c, *p));
        Ok(places)
    });
    let mut all = Vec::new();
    for places in places {
        for (p, [x, y]) in places? {
            all.extend([(p, [-y, x]), (p, [y, -x])]);
        }
    }
    Ok(all)
}

/// Places along a border, each with the direction it runs in there. None if it is one place of the map.
fn places_along(border: &Fitted, longest: f64, least: usize) -> Step<Vec<OnBorder>> {
    let Some(line) = &border.c else {
        return Ok(Vec::new());
    };
    let mut chords = Vec::new();
    let mut last: Option<Vec2> = None;
    for i in 0..=STEPS {
        occt_parallel::tick();
        let p = line.d0(border.t0 + (border.t1 - border.t0) * i as f64 / STEPS as f64)?;
        let p = [p.x(), p.y()];
        chords.extend(last.map(|q| [p[0] - q[0], p[1] - q[1]]));
        last = Some(p);
    }
    let long: Vec<f64> = chords.iter().map(|d| d[0].hypot(d[1])).collect();
    let whole: f64 = long.iter().sum();
    if !whole.is_finite() || whole <= 0.0 {
        return Ok(Vec::new());
    }
    let turn: f64 = (chords.windows(2))
        .map(|d| {
            cross(d[0], d[1])
                .atan2(d[0][0] * d[1][0] + d[0][1] * d[1][1])
                .abs()
        })
        .sum();
    let count = (whole / longest).max(turn / TURN).ceil() as usize;
    let count = count.max(least);
    let (mut step, mut before) = (0, 0.0);
    let mut places = Vec::with_capacity(count);
    for i in 0..count {
        occt_parallel::tick();
        let to = whole * (i as f64 + 0.5) / count as f64;
        while step + 1 < STEPS && before + long[step] < to {
            before += long[step];
            step += 1;
        }
        let along = (step as f64 + ((to - before) / long[step]).min(1.0)) / STEPS as f64;
        let at = line.d1(border.t0 + (border.t1 - border.t0) * along)?;
        let d = [at.d1.x(), at.d1.y()];
        let l = d[0].hypot(d[1]);
        if l > 1e-9 * at.d1.magnitude() {
            places.push(([at.p.x(), at.p.y()], [d[0] / l, d[1] / l]));
        }
    }
    Ok(places)
}

/// Whether the part says what is over `p`. Along a loose edge a face can reach over the next one, with no material behind, or
/// not quite to it: so near to it the part is known no better.
fn is_told(part: &Sweep, p: Vec2) -> bool {
    part.untold_round(p) == 0.0
}

/// The place beside a border at which the result is not that of the part, if it is not from there up to the border. Along a
/// loose edge of the part all of that is as much farther out as the edge is loose.
fn wrong_beside(part: &Sweep, result: &Sweep, travel: f64, (p, to): OnBorder) -> Option<Vec2> {
    let untold = part.untold_round(p);
    let along = [-to[1], to[0]];
    let places = ON_THE_WAY.map(|[across, further]| {
        [0, 1].map(|i| p[i] + (untold + ASIDE * across) * to[i] + ASIDE * further * along[i])
    });
    let differs = |p: &Vec2| {
        !is_same_at_once(part, result, travel, *p)
            && differ_at(part, result, travel, *p)
            && is_told(part, *p)
    };
    places.iter().all(differs).then_some(places[0])
}

/// Whether the quick search finds the two the same over `p`. If it does not, they may be the same yet.
fn is_same_at_once(part: &Sweep, result: &Sweep, travel: f64, p: Vec2) -> bool {
    let is_at_post = |post: &Post| post.depth(p) > -1e-6;
    if part.options.posts.iter().any(is_at_post) {
        return false;
    }
    let (was, now) = (part.hits(p, None), result.hits(p, None));
    if !part.sane(&was) || has_open_gap(part, &was, travel) {
        return false;
    }
    match (visible_hit(&was, 0).zip(visible_hit(&was, 1)), &now[..]) {
        (None, []) => true,
        (Some((low, high)), [begin, end]) => {
            !far(part, &low, begin.z) && !far(part, &high, end.z - travel)
        }
        _ => false,
    }
}

/// The result of `part` with what it takes to find its layers.
fn located(part: &Sweep, result: &Shape) -> Step<Sweep> {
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
    Ok(is)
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

/// Whether the travel leaves a gap of the part open there. The result has none.
fn has_open_gap(part: &Sweep, was: &[Hit], travel: f64) -> bool {
    let is_open = |[low, high]: [Hit; 2]| {
        let to = low.z + travel;
        to < high.z && far(part, &high, to) && far(part, &low, high.z - travel)
    };
    gaps(was).any(is_open)
}

/// Whether the result does not begin and end over `p` where the part and its travel say, or is solid where the part does not
/// get.
fn differ_at(part: &Sweep, result: &Sweep, travel: f64, p: Vec2) -> bool {
    let was = part.own_layers(p);
    if has_open_gap(part, &was, travel) && part.open_over(p, &was) > 0.0 {
        return true;
    }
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
    /// Whether the two faces that meet at a border go on into each other at `p`.
    fn goes_on_over(&self, c: &Chain, p: Vec2) -> bool {
        let outward = |end: &End| {
            let h = end.h?;
            let s = &self.faces[h.face];
            let (_, (u, v)) = self.nearest(s, p, (h.u, h.v));
            let d = s.d1(u, v);
            Some(d.d1u.crossed(&d.d1v) * s.sign)
        };
        let [a, b] = &c.e[c.m];
        let (Some(a), Some(b)) = (outward(a), outward(b)) else {
            return false;
        };
        a.dot(&b) > SMOOTH * a.magnitude() * b.magnitude()
    }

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
    middles_where(faces, |_| true)
}

/// Those that are asked for, up to about [`PLACES`].
pub(super) fn middles_where(faces: &[Surf], is_asked: impl Fn(Vec2) -> bool) -> Vec<Vec2> {
    let of_face = |f: &Surf| -> Vec<[Vec2; 3]> {
        occt_parallel::ticks(f.t0.len());
        let corners = (f.t0.iter()).map(|t| t.map(|k| [f.p[k].x(), f.p[k].y()]));
        corners.filter(|t| is_asked(centre(t))).collect()
    };
    let asked: Vec<_> = faces.iter().filter(|f| !f.side).map(of_face).collect();
    let every = asked.iter().map(Vec::len).sum::<usize>() / PLACES + 1;
    let some = asked.into_iter().flat_map(|t| t.into_iter().step_by(every));
    some.filter_map(middle).collect()
}

fn centre([p, q, r]: &[Vec2; 3]) -> Vec2 {
    [0, 1].map(|i| (p[i] + q[i] + r[i]) / 3.0)
}

/// None if the triangle is seen edge on, or too near the outline to tell.
fn middle(corners: [Vec2; 3]) -> Option<Vec2> {
    let [p, q, r] = corners;
    let area = ((q[0] - p[0]) * (r[1] - p[1]) - (q[1] - p[1]) * (r[0] - p[0])).abs();
    let side = |a: Vec2, b: Vec2| (b[0] - a[0]).hypot(b[1] - a[1]);
    let round = side(p, q) + side(q, r) + side(r, p);
    (area >= 1e-3 * round).then(|| centre(&corners))
}

#[cfg(test)]
mod tests {
    use std::f64::consts::FRAC_PI_2;
    use std::sync::Arc;

    use occt_geom::Line;
    use occt_gp::{gp, Ax3, Dir, Vec3};
    use occt_prim::api::MakeOneAxis;
    use occt_topo::brep::tool;
    use occt_topo::{topods, Builder, Explorer, Location, ShapeEnum};

    use super::super::gaps::tests::{cube_without, made};
    use super::super::ladder::tests::rough_cube;
    use super::super::mend::polyhedron;
    use super::*;
    use crate::brep::is_valid;
    use crate::context::private_copy;
    use crate::transforms::transformed;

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
        private_copy(c.shape(both).unwrap()).unwrap()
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

    /// What a step moving up by 20 mm passes through: 10 mm deep and 3 high, behind `x = 6` twice as high. From `y = 3` to 5
    /// its outer wall stands `outer` mm too far out, and the one over the step `inner`.
    fn with_walls_aside(outer: f64, inner: f64) -> Shape {
        let ring = |x: f64, aside: f64| {
            let there = x + aside;
            [
                [x, 0.0],
                [x, 3.0],
                [there, 3.0],
                [there, 5.0],
                [x, 5.0],
                [x, 8.0],
            ]
        };
        let at = |ring: &[Vec2], z: f64| -> Vec<Pnt> {
            ring.iter().map(|p| Pnt::new(p[0], p[1], z)).collect()
        };
        // 0 to 5: the outer ring below, 6 to 11: above. 12 to 17: the inner one below, 18 to 23: above. Then the corners at x = 0.
        let (outer, inner) = (ring(10.0, outer), ring(6.0, inner));
        let mut points = [at(&outer, 0.0), at(&outer, 23.0), at(&inner, 23.0)].concat();
        points.extend(at(&inner, 26.0));
        points.extend(
            [
                [0.0, 0.0, 0.0],
                [0.0, 8.0, 0.0],
                [0.0, 8.0, 26.0],
                [0.0, 0.0, 26.0],
            ]
            .map(|p| Pnt::new(p[0], p[1], p[2])),
        );
        let mut faces = vec![
            vec![24, 25, 5, 4, 3, 2, 1, 0],
            vec![27, 18, 19, 20, 21, 22, 23, 26],
            vec![11, 17, 16, 15, 14, 13, 12, 6, 7, 8, 9, 10],
            vec![24, 0, 6, 12, 18, 27],
            vec![25, 26, 23, 17, 11, 5],
            vec![24, 27, 26, 25],
        ];
        for from in [0, 12] {
            faces.extend((from..from + 5).map(|i| vec![i, i + 1, i + 7, i + 6]));
        }
        polyhedron(&points, &faces).unwrap()
    }

    #[test]
    fn a_wall_beside_its_place_is_told_with_the_place() {
        let swept = |deep: f64| {
            let mut ctx = crate::context::empty_ctx();
            let mut c = ctx.pin_mut();
            let (low, high) = (
                c.box3(deep, 8.0, 3.0).unwrap(),
                c.box3(6.0, 8.0, 6.0).unwrap(),
            );
            let step = c.fuse(low, high).unwrap();
            let step = private_copy(c.shape(step).unwrap()).unwrap();
            let mut sweep = Sweep::default();
            let result = sweep.run(&step, 20.0).unwrap();
            (sweep, result)
        };
        let (mut sweep, result) = swept(10.0);
        assert!(differences(&sweep, &result, 20.0).unwrap().0.is_empty());
        let wrong = |outer: f64, inner: f64| {
            let result = with_walls_aside(outer, inner);
            assert!(is_valid(&result).unwrap());
            differences(&sweep, &result, 20.0).unwrap().0
        };
        for [outer, inner] in [[5e-4, -5e-4], [-5e-4, 5e-4]] {
            assert!(wrong(outer, inner).is_empty());
        }
        for (x, aside) in [(10.0, 0.01), (10.0, -0.01), (6.0, 0.01), (6.0, -0.01)] {
            let wrong = match x {
                6.0 => wrong(2e-4, aside),
                _ => wrong(aside, 2e-4),
            };
            assert!(!wrong.is_empty(), "{x} {aside}");
            for [at, y] in wrong {
                let off = (at - x) / aside;
                assert!((0.0..1.0).contains(&off) && y > 3.0 && y < 5.0, "{at} {y}");
            }
        }
        // The sweep itself takes a wall to be there, all of it.
        let (other, result) = swept(10.01);
        (sweep.chains, sweep.life) = (other.chains, other.life);
        let (wrong, _) = differences(&sweep, &result, 20.0).unwrap();
        assert!(!wrong.is_empty() && wrong.iter().all(|p| p[0] > 10.0 && p[0] < 10.01));
    }

    #[test]
    fn a_gap_that_stays_open_is_seen_though_both_ends_are_right() {
        let part = cube_without([7.3, 11.7, 10.0], |c| c.sphere(12.0).unwrap());
        let mut sweep = Sweep::default();
        sweep.run(&part, 13.0).unwrap();
        let mut wrong = |travel: f64| {
            sweep.travel = travel;
            let solid = made(|c| c.box3(20.0, 20.0, 20.0 + travel).unwrap());
            differences(&sweep, &solid, travel).unwrap().0
        };
        assert!(wrong(12.0).is_empty() && wrong(13.0).is_empty());
        let lens = wrong(7.0);
        // The gap is wider than the travel up to so far from its middle.
        let far = (36.0f64 - 3.5 * 3.5).sqrt();
        assert!(!lens.is_empty());
        for [x, y] in lens {
            assert!((x - 7.3).hypot(y - 11.7) < far, "{x} {y}");
        }
    }

    /// A block with a square hole in it, `wide` mm, along the move, and a tunnel from there to its side at `x = 20`: 2 mm wide,
    /// from height 4 to 6.
    fn holed(wide: f64) -> Shape {
        let mut ctx = crate::context::empty_ctx();
        let mut c = ctx.pin_mut();
        let mut part = c.box3(20.0, 20.0, 10.0).unwrap();
        for (size, at) in [
            (
                [wide, wide, 12.0],
                [10.0 - wide / 2.0, 10.0 - wide / 2.0, -1.0],
            ),
            ([15.0, 2.0, 2.0], [10.0, 9.0, 4.0]),
        ] {
            let away = c.box3(size[0], size[1], size[2]).unwrap();
            let away = c.translate(away, at[0], at[1], at[2]).unwrap();
            part = c.cut(part, away).unwrap();
        }
        private_copy(c.shape(part).unwrap()).unwrap()
    }

    /// Moves the edge of the tunnel's floor `over` mm into the hole. The floor goes along, the wall of the hole does not.
    fn let_floor_reach(part: &Shape, over: f64) {
        let of = |s: &Shape, kind| Vec::from_iter(Explorer::find(s, kind));
        let is_there = |v: &Shape| {
            let p = tool::pnt(&topods::vertex(v).unwrap());
            (p.x() - 13.0).abs() < 1e-9 && (p.z() - 4.0).abs() < 1e-9
        };
        let is_edge = |e: &Shape| of(e, ShapeEnum::Vertex).iter().all(is_there);
        let edge = of(part, ShapeEnum::Edge).into_iter().find(is_edge).unwrap();
        let edge = topods::edge(&edge).unwrap();
        let loose = 1.03 * over;
        // A plane needs no curve of its own for an edge.
        for face in of(part, ShapeEnum::Face) {
            let face = topods::face(&face).unwrap();
            (Builder.update_edge_pcurve_face(&edge, None, &face, loose)).unwrap();
        }
        let (Some(line), from, to) = tool::curve_transformed(&edge).unwrap() else {
            panic!("the edge has no curve");
        };
        let at = |t: f64| {
            let p = line.d0(t).unwrap();
            Pnt::new(p.x() - over, p.y(), p.z())
        };
        let along = Dir::from_vec(Vec3::from_points(&at(from), &at(to))).unwrap();
        let line = Some(Arc::new(Line::from_pnt_dir(at(0.0), along).into()));
        (Builder.update_edge_curve(&edge, line, &Location::default(), loose)).unwrap();
        for v in of(&edge, ShapeEnum::Vertex) {
            (Builder.update_vertex_tol(&topods::vertex(&v).unwrap(), loose)).unwrap();
        }
    }

    #[test]
    fn a_face_that_reaches_over_a_loose_edge_is_no_material() {
        let part = holed(6.0);
        let_floor_reach(&part, 6e-3);
        let mut sweep = Sweep::default();
        let result = sweep.run(&part, 20.0).unwrap();
        let is_floor = |s: &Surf| s.plane && s.p.iter().all(|p| (p.z() - 4.0).abs() < 1e-9);
        let floor = sweep.faces.iter().position(is_floor).unwrap();
        // The kernel takes the end of a face for a little slanted there.
        let reaches = |x: f64| {
            [9.5, 10.5].iter().any(|&y| {
                let at = sweep.solve(&sweep.faces[floor], [x, y], (0.0, 0.0), 0.2);
                at.is_some_and(|(u, v)| sweep.inside(floor, u, v))
            })
        };
        assert!(reaches(12.997) && !reaches(12.991));
        assert!(is_valid(&part).unwrap() && is_valid(&result).unwrap());

        assert_eq!(differences(&sweep, &result, 20.0).unwrap().0, [[0.0; 2]; 0]);
        // Nor does it leave a gap. The tunnel is 2 mm high.
        let mut short = Sweep::default();
        let low = short.run(&part, 2.0).unwrap();
        assert_eq!(differences(&short, &low, 2.0).unwrap().0, [[0.0; 2]; 0]);
        // All along the wall, past both corners of the tunnel.
        let is = located(&sweep, &result).unwrap();
        for i in 0..=2200 {
            let p = [13.0, 8.9 + f64::from(i) * 1e-3];
            for to in [[-1.0, 0.0], [1.0, 0.0]] {
                assert_eq!(wrong_beside(&sweep, &is, 20.0, (p, to)), None, "{p:?}");
            }
        }
        // A wall that stands farther aside than the edge is loose is told all the same.
        let mut other = Sweep::default();
        let wider = other.run(&holed(6.04), 20.0).unwrap();
        assert!(!differences(&sweep, &wider, 20.0).unwrap().0.is_empty());
    }

    #[test]
    fn faces_that_miss_each_other_are_not_held_against_the_result() {
        let along = Dir::new(0.01, 0.02, 1.0).unwrap();
        let mut turn = Trsf::default();
        turn.set_transformation_to(&Ax3::from_pnt_dir(Pnt::new(0.0, 0.0, 0.0), along));
        for seed in 1..=4 {
            let mut sweep = Sweep::default();
            sweep.options.spread = true;
            let cube = transformed(&rough_cube(5e-3, seed), &turn).unwrap();
            let result = sweep.run(&cube, 20.0).unwrap();
            let (wrong, all) = differences(&sweep, &result, 20.0).unwrap();
            assert!(wrong.is_empty(), "{seed}: {wrong:?} of {all}");
        }
    }

    #[test]
    fn a_seam_that_runs_to_a_border_is_no_fault() {
        // Moved square to its axis: the seam round its tube is seen as a line, which ends at the outline at `x = 3`.
        let ring = MakeOneAxis::torus(10.0, 3.0).solid().unwrap();
        let mut turn = Trsf::default();
        turn.set_rotation(&gp::OY, FRAC_PI_2);
        let ring = transformed(&ring.clone().into(), &turn).unwrap();
        let mut sweep = Sweep::default();
        let result = sweep.run(&ring, 40.0).unwrap();
        let is = located(&sweep, &result).unwrap();
        for x in [3.0, -3.0] {
            for to in [[-1.0, 0.0], [1.0, 0.0]] {
                assert_eq!(wrong_beside(&sweep, &is, 40.0, ([x, 0.0], to)), None);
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
