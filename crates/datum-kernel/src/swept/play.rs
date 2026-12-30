//! Whether a swept volume has its clearance: held against the part as it was given.
//!
//! `check.rs` says that a result is the volume of the grown part. Whether that one was grown right it cannot say: where a
//! rounding stands too near, or two faces were not cut against each other, both have the same fault. And it lets 0.003 mm of
//! height pass, which is much beside a small clearance. So nothing of the growing is taken for granted here. Only the part as
//! it was given counts, and how far that is from the result.
//!
//! A place of the result is held against the part where that stands at its end of the move: there the two would touch. A wall
//! has the part go by, so at some places of each an upright line counts as well, along all that passes there. All of that
//! has to be at the clearance from the part, less what the growing may stray and what the sweep fits its curves to
//! ([`least`]). This is the one place that says how much play a result has.
//!
//! What is wrong ends at an edge or a corner nearly always: two faces that were not cut are nearest to the part where they end,
//! and so is a rounding that stands askew. So the places are all along the edges, closer and closer to both ends of each
//! ([`along`]): the piece of a ball at a corner can be a small part of the clearance wide. And there are some on every face.
//! It is the edges of the solid that count, not the borders the sweep has drawn: where corners became one the solid has edges
//! between them that no border says anything of.

use std::sync::OnceLock;

use occt_brepbuilder::{MakeEdge, MakeVertex};
use occt_brepextrema::nearest::{nearest, within, Body};
use occt_geom::{GeomCurve, HCurve};
use occt_gp::{Pnt, Pnt2d, Trsf};
use occt_topo::Shape;

use super::check::{APART, PLACES, SHARED};
use super::grower::may_stray;
use super::{each, only, Chain, Fitted, Kind, Life, Options, SrcEdge, Step, Sweep};
use crate::error::Answer;

/// Part of the clearance: so far from the end of an edge is the place next to it. The next one is twice as far, and so on.
const CLOSEST: f64 = 1.0 / 16.0;
/// An edge is measured in so many steps.
const STEPS: usize = 32;
/// Parts of the way along a wall at which a line is held against the part. (Along a face that stands upright it takes a
/// hundred times as long as a place.)
const PASSED: [f64; 3] = [0.17, 0.5, 0.83];
/// The upper border of a wall is cut into so many stretches, and the nearest one so often by a third, to find how high it
/// is.
const STRETCHES: u32 = 32;
const THIRDS: usize = 25;
/// Of so many places that are too near it is looked how near they are.
const TOLD: usize = 40;

/// mm that every place of a result is from the part at least.
pub(super) fn least(clearance: f64) -> f64 {
    clearance - may_stray(clearance) - Options::default().fit
}

/// The part as it was given, with the clearance (mm) that it was grown by.
pub(super) struct Given {
    solid: Shape,
    clearance: f64,
    /// Turns what is seen along the move back to where that part is.
    back: Trsf,
    /// Made when it is asked for: most attempts that fail never get so far.
    body: OnceLock<Body>,
}

impl Given {
    pub fn new(solid: &Shape, clearance: f64, back: Trsf) -> Given {
        Given {
            solid: solid.clone(),
            clearance,
            back,
            body: OnceLock::new(),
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

/// An upright line, or only a place, that has to keep the clearance. It stands beside the part before that moves.
struct Line {
    low: Pnt,
    high: Pnt,
    seen: [bool; 2],
    on_face: bool,
}

impl Line {
    fn body(&self) -> Step<Body> {
        let (a, b) = (&self.low, &self.high);
        let shape: Shape = if a.distance(b) < 1e-7 {
            MakeVertex::new(a).into()
        } else {
            MakeEdge::from_points(a, b)?.edge()?.clone().into()
        };
        Ok(Body::new(&shape)?)
    }
}

/// A place of the result that is too near to the part.
pub(super) struct Near {
    /// Beside the part before it moves.
    pub at: Pnt,
    /// From where it is seen.
    pub seen: [bool; 2],
    /// mm from the part.
    pub gap: f64,
    /// It is on a face of the grown part, or on an edge between two: that was grown wrong. Else it is on a wall.
    pub on_face: bool,
}

/// The places of the result that are nearer to the part than [`least`], the nearest first, and at how many that was
/// measured. `part` is the sweep that made the result, and `result` that with its mesh.
pub(super) fn too_near(part: &Sweep, result: &Sweep, given: &Given) -> Step<(Vec<Near>, usize)> {
    let (by, back) = (given.clearance, &given.back);
    let reach = least(by);
    let body = given.body()?;
    let borders: Vec<&Chain> = (part.chains.iter().zip(&part.life))
        .filter(|(c, life)| **life == Life::Alive && c.kind != Kind::Shared)
        .map(|(c, _)| c)
        .collect();
    let mut lines = Vec::new();
    for of_edge in each(result.edges.len(), |i| {
        part.beside_edge(result, &result.edges[i], by)
    }) {
        lines.extend(of_edge?);
    }
    lines.extend(inside_faces(result, part.travel));
    for of_wall in each(borders.len(), |i| part.lines_of_wall(borders[i])) {
        lines.extend(of_wall?);
    }
    let all = lines.len();
    let is_near = each(all, |i| -> Step<bool> {
        let line = lines[i].body()?;
        // Where all of the line is just as far from the part as `reach`, `within` cannot tell and fails. How far it is can be
        // told.
        Ok(match within(body, &line, back, reach) {
            Ok(place) => place.is_some(),
            Err(_) => nearest(body, &line, back)?.is_some_and(|p| p.distance <= reach),
        })
    });
    let mut near = Vec::new();
    for (line, is_near) in lines.into_iter().zip(is_near) {
        if is_near? {
            near.push(line);
        }
    }
    let gaps = each(near.len(), |i| -> Step<f64> {
        if i >= TOLD {
            return Ok(reach);
        }
        let place = nearest(body, &near[i].body()?, back)?;
        Ok(place.map_or(reach, |p| p.distance))
    });
    let mut out = Vec::new();
    for (line, gap) in near.into_iter().zip(gaps) {
        out.push(Near {
            at: line.low,
            seen: line.seen,
            gap: gap?,
            on_face: line.on_face,
        });
    }
    out.sort_by(|a, b| a.gap.total_cmp(&b.gap));
    Ok((out, all))
}

/// Some places inside of every face of the result that does not stand upright.
fn inside_faces(result: &Sweep, travel: f64) -> Vec<Line> {
    let faces = || result.faces.iter().enumerate().filter(|(_, f)| !f.side);
    let every = faces().map(|(_, f)| f.t0.len()).sum::<usize>() / PLACES + 1;
    let mut out = Vec::new();
    for (i, f) in faces() {
        for t in f.t0.iter().step_by(every) {
            occt_parallel::tick();
            let sum = |of: fn(&Pnt2d) -> f64| t.iter().map(|k| of(&f.uv[*k])).sum::<f64>();
            let middle = Pnt2d::new(sum(|q| q.x()) / 3.0, sum(|q| q.y()) / 3.0);
            let p = f.at(middle);
            let is_known = (p.x() + p.y() + p.z()).is_finite();
            // A triangle can reach over the outline of its face, where that is round.
            if !is_known || !result.inside(i, middle.x(), middle.y()) {
                continue;
            }
            let m = usize::from(f.normal_z(middle.x(), middle.y()) > 0.0);
            let up = if m == 1 { travel } else { 0.0 };
            let at = Pnt::new(p.x(), p.y(), p.z() - up);
            out.push(Line {
                low: at,
                high: at,
                seen: only(m),
                on_face: true,
            });
        }
    }
    out
}

/// Places all along a curve: its two ends, then ever farther from them from [`CLOSEST`] on, and no farther apart than
/// `longest`.
fn along(line: &HCurve, [from, to]: [f64; 2], clearance: f64, longest: f64) -> Step<Vec<Pnt>> {
    let at = |w: f64| line.d0(from + (to - from) * w);
    let mut ends = Vec::with_capacity(STEPS + 1);
    for i in 0..=STEPS {
        occt_parallel::tick();
        ends.push(at(i as f64 / STEPS as f64)?);
    }
    let long: Vec<f64> = ends.windows(2).map(|p| p[0].distance(&p[1])).collect();
    let whole: f64 = long.iter().sum();
    if !whole.is_finite() || whole <= 0.0 {
        return Ok(Vec::new());
    }
    let mut ways = vec![0.0, whole / 2.0, whole];
    let mut far = clearance * CLOSEST;
    while far < whole / 2.0 {
        ways.extend([far, whole - far]);
        far *= 2.0;
    }
    let count = (whole / longest).ceil().min(1e6) as usize;
    ways.extend((1..count).map(|i| whole * i as f64 / count as f64));
    ways.sort_by(f64::total_cmp);
    // Two of them can be as good as one.
    ways.dedup_by(|b, a| *b - *a < clearance * CLOSEST / 2.0 && *b < whole);
    let (mut step, mut before) = (0, 0.0);
    let mut places = Vec::with_capacity(ways.len());
    for to in ways {
        occt_parallel::tick();
        while step + 1 < STEPS && before + long[step] < to {
            before += long[step];
            step += 1;
        }
        let part = ((to - before) / long[step].max(1e-300)).clamp(0.0, 1.0);
        places.push(at((step as f64 + part) / STEPS as f64)?);
    }
    Ok(places)
}

impl Sweep {
    /// The places along an edge of `result`, where this part stands before the move and where it stands after it.
    fn beside_edge(&self, result: &Sweep, e: &SrcEdge, clearance: f64) -> Step<Vec<Line>> {
        let mut faces = e.ce.iter().map(|c| &result.faces[result.coedges[*c].face]);
        let has_wall = faces.any(|f| f.side);
        let width = f64::hypot(self.hi[0] - self.lo[0], self.hi[1] - self.lo[1]);
        let longest = APART * width * if has_wall { 1.0 } else { SHARED };
        let mut places = along(&e.c, [e.f, e.l], clearance, longest)?;
        // Of an upright edge its ends are where something of the part ends. Beside the rest the part goes by.
        let fit = Options::default().fit;
        if let [first, .., last] = places[..] {
            let aside = |p: &Pnt| f64::hypot(p.x() - first.x(), p.y() - first.y());
            if places.iter().all(|p| aside(p) <= fit) {
                places = vec![first, last];
            }
        }
        // An edge that is off its faces by so much says nothing of them.
        let on_face = !has_wall && e.tol <= may_stray(clearance);
        let mut out = Vec::new();
        for (p, m) in places.iter().flat_map(|p| [(p, 0), (p, 1)]) {
            let at = Pnt::new(p.x(), p.y(), p.z() - self.travel * m as f64);
            // Else all of the part is farther away.
            if at.z() >= self.lo[2] - clearance && at.z() <= self.hi[2] + clearance {
                out.push(Line {
                    low: at,
                    high: at,
                    seen: only(m),
                    on_face,
                });
            }
        }
        Ok(out)
    }

    /// The lines of a wall, at some places of its way.
    fn lines_of_wall(&self, c: &Chain) -> Step<Vec<Line>> {
        let line = |p: &Pnt, low: f64, high: f64| Line {
            low: Pnt::new(p.x(), p.y(), low),
            high: Pnt::new(p.x(), p.y(), high),
            seen: match c.kind {
                Kind::Outline => [true; 2],
                _ => only(c.m),
            },
            on_face: false,
        };
        let mut out = Vec::new();
        let (from, to) = (self.lo[2] - 1.0, self.hi[2] + 1.0);
        for part in PASSED {
            // Of what is seen from one side only the part has something on the other side of the wall.
            out.extend(self.ends_of_wall(c, part)?.map(|[p, q]| {
                let (a, b) = (p.z().min(q.z()), p.z().max(q.z()));
                match (c.kind, c.m) {
                    (Kind::Outline, _) => line(&p, from, to),
                    (_, 0) => line(&p, from, b),
                    _ => line(&p, a, to),
                }
            }));
        }
        Ok(out)
    }

    /// The place at this part of the way along the one border of a wall, and that of the other border over it or under it.
    fn ends_of_wall(&self, c: &Chain, along: f64) -> Step<Option<[Pnt; 2]>> {
        let place = |g: &Fitted, along: f64| -> Step<Option<Pnt>> {
            occt_parallel::tick();
            let Some(line) = &g.c else { return Ok(None) };
            Ok(Some(line.d0(g.t0 + (g.t1 - g.t0) * along)?))
        };
        let Some(p) = place(&c.lo, along)? else {
            return Ok(None);
        };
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
        Ok(place(&c.hi, (a + b) / 2.0)?.map(|q| [p, q]))
    }
}

#[cfg(test)]
mod tests {
    use occt_brepbuilder::make_solid::MakeSolid;
    use occt_brepbuilder2::brep_lib::orient_closed_solid;
    use occt_brepbuilder2::find_surface::make_face_wire;
    use occt_brepbuilder2::make_wire::MakeWire;
    use occt_geom::Curve;
    use occt_gp::{Ax1, Dir};
    use occt_prim::api::MakeBox;
    use occt_sewing::Sewing;
    use occt_topo::brep::tool;
    use occt_topo::{topods, Builder, Explorer, Location, ShapeEnum, Shell};

    use super::super::check::tests::balls;
    use super::super::check::{differences, located};
    use super::super::grow::{grown, Way};
    use super::*;
    use crate::brep::is_valid;
    use crate::transforms::transformed;

    #[test]
    fn a_wall_is_no_nearer_to_the_part_than_the_clearance() {
        let mut grown = Sweep::default();
        let result = grown.run(&balls(10.3, 4.3), 30.0).unwrap();
        let is = located(&grown, &result).unwrap();
        let near = |given: &Shape| {
            let given = Given::new(given, 0.3, Trsf::default());
            too_near(&grown, &is, &given).unwrap()
        };
        let (none, all) = near(&balls(10.0, 4.0));
        assert!(none.is_empty() && all > 100, "{} of {all}", none.len());
        assert!(near(&balls(10.0019, 4.0019)).0.is_empty());
        assert!(!near(&balls(10.0021, 4.0)).0.is_empty());
        // The wall beside the small ball is seen from below only. That of the outline is seen from both sides, and the one
        // beside the small ball ends at the large one.
        for (part, radii) in [
            (balls(10.0, 4.2), vec![4.3]),
            (balls(10.2, 4.0), vec![4.3, 10.3]),
        ] {
            let mut near = near(&part).0;
            // Of the others it is not looked how near they are.
            near.retain(|x| !x.on_face);
            for x in near.iter().filter(|x| x.gap < least(0.3)) {
                let radius = x.at.x().hypot(x.at.y());
                assert!(x.seen[0] || radius > 5.0);
                assert!((0.09..0.2).contains(&x.gap), "{}", x.gap);
            }
            for radius in radii {
                let is_there = |x: &Near| (x.at.x().hypot(x.at.y()) - radius).abs() < 1e-4;
                assert!(near.iter().any(is_there), "{radius}");
            }
        }
    }

    /// A block with its foot in the plane, `wide` mm along y. Its sides are spline faces, and its top is two patches that meet
    /// over `x = middle`: of each the heights of the poles, along x and then along y.
    fn block(ends: [f64; 2], middle: f64, wide: f64, tops: [[[f64; 4]; 4]; 2]) -> Shape {
        let mut ctx = crate::context::empty_ctx();
        let mut ctx = ctx.pin_mut();
        let mut faces: Vec<Shape> = Vec::new();
        let mut add = |poles: Vec<[f64; 3]>| {
            let patch = ctx.surface_patch(4, poles.as_flattened()).unwrap();
            faces.push(ctx.shape(patch).unwrap().clone());
        };
        let side = |line: [[f64; 3]; 4]| [line.map(|[x, y, _]| [x, y, 0.0]), line].concat();
        let all = [0, 1, 2, 3];
        let halves = [[ends[0], middle], [middle, ends[1]]];
        let nets = [0, 1].map(|k| {
            let at = |i: usize, from: f64, to: f64| from + (to - from) * i as f64 / 3.0;
            let [a, b] = halves[k];
            all.map(|i| all.map(|j| [at(i, a, b), at(j, 0.0, wide), tops[k][i][j]]))
        });
        for net in &nets {
            add(net.concat());
            add(side(all.map(|i| net[i][0])));
            add(side(all.map(|i| net[i][3])));
        }
        add(side(nets[0][0]));
        add(side(nets[1][3]));
        let [a, b] = ends;
        let foot = [
            [a, 0.0],
            [middle, 0.0],
            [b, 0.0],
            [b, wide],
            [middle, wide],
            [a, wide],
        ];
        let mut wire = MakeWire::new();
        for (i, [x, y]) in foot.into_iter().enumerate() {
            let [p, q] = foot[(i + 1) % foot.len()];
            let edge = MakeEdge::from_points(&Pnt::new(x, y, 0.0), &Pnt::new(p, q, 0.0));
            wire.add_edge(edge.unwrap().edge().unwrap()).unwrap();
        }
        let foot = make_face_wire(wire.wire().unwrap(), true).unwrap().1;
        faces.push(foot.unwrap().into_shape());
        let mut sewing = Sewing::new(1e-6, true, true, true, false);
        for face in &faces {
            sewing.add(face).unwrap();
        }
        sewing.perform().unwrap();
        let shells = [Shell::from_shape_unchecked(sewing.sewed_shape().clone())];
        let mut solid = MakeSolid::from_shells(&shells).unwrap().solid().clone();
        assert!(orient_closed_solid(&mut solid).unwrap());
        solid.into()
    }

    /// The part moved up by 10 mm with this clearance. It is grown as it lies when it is `turned` (radians): whether the kernel
    /// can mesh a piece of a ball that lies askew depends on that. At how many places the volume differs from that of the
    /// grown part, and how much play it lacks (mm).
    fn lacks(part: &Shape, clearance: f64, turned: f64, way: Way) -> (usize, f64) {
        let mut turn = Trsf::default();
        let axis = Dir::new(0.3, -0.8, 0.52).unwrap();
        turn.set_rotation(&Ax1::new(Pnt::new(0.0, 0.0, 0.0), axis), turned);
        let part = transformed(part, &turn).unwrap();
        let source = grown(&part, clearance, way).unwrap().unwrap();
        let source = source.turned(&turn.inverted().unwrap()).unwrap();
        let mut sweep = Sweep {
            options: Options {
                snap: 1e-9,
                spread: true,
                grown: true,
                folded: !source.crossings.is_empty(),
                crossings: source.crossings,
                ..Options::default()
            },
            ..Sweep::default()
        };
        let result = sweep.run(&source.shape, 10.0).unwrap();
        assert!(is_valid(&result).unwrap());
        let is = located(&sweep, &result).unwrap();
        let (wrong, _) = differences(&sweep, &is, 10.0).unwrap();
        let (near, _) = too_near(&sweep, &is, &Given::new(&part, clearance, turn)).unwrap();
        (wrong.len(), near.first().map_or(0.0, |x| clearance - x.gap))
    }

    #[test]
    fn an_edge_that_turns_from_a_ridge_to_a_valley_lacks_play() {
        // The two bilinear patches turn by 40 degrees at `y = 0`, and by 20 the other way at `y = 5`.
        let [ridge, valley] = [20.0f64, 10.0].map(|a| 3.0 * a.to_radians().tan());
        let height = |away: usize, j: usize| {
            let far = j as f64 / 3.0;
            9.0 + (valley * far - ridge * (1.0 - far)) * away as f64 / 3.0
        };
        let all = [0, 1, 2, 3];
        let tops = [
            all.map(|i| all.map(|j| height(3 - i, j))),
            all.map(|i| all.map(|j| height(i, j))),
        ];
        let part = block([-3.0, 3.0], 0.0, 5.0, tops);
        // Over the valley the two grown patches run through each other, next to the edges of the rounding.
        let (wrong, lacks) = lacks(&part, 0.05, 1.1, Way::Left);
        assert!(
            wrong == 0 && (0.003..0.0031).contains(&lacks),
            "{wrong} {lacks}"
        );
    }

    #[test]
    fn a_tight_valley_beside_a_flat_angle_lacks_play() {
        // Level up to `x = 2`, from there 4.8 degrees up and round with half the clearance.
        let (x, radius, up) = (0.011, 0.005, 4.8416f64.to_radians().tan());
        let level = [[4.0; 4]; 4];
        let mut round = level;
        for j in 0..4 {
            let bent = x * x / (6.0 * radius * [1.0, 1.0, 1.1, 1.0][j]);
            let first = 4.0 + up * x / 3.0;
            round[1][j] = first;
            round[2][j] = 2.0 * first - 4.0 + bent;
            round[3][j] = 3.0 * first - 8.0 + 2.2 * bent;
        }
        let part = block([0.0, 2.0 + x], 2.0, 3.0, [level, round]);
        let (wrong, lacks) = lacks(&part, 0.01, 0.0, Way::Exact);
        assert!(
            wrong == 0 && (3.7e-4..3.9e-4).contains(&lacks),
            "{wrong} {lacks}"
        );
    }

    #[test]
    fn an_edge_that_cuts_a_rounding_short_is_seen_though_its_faces_are_right() {
        let part = MakeBox::new(10.0, 8.0, 6.0).solid().unwrap().into_shape();
        let source = grown(&part, 0.3, Way::Exact).unwrap().unwrap();
        let mut sweep = Sweep::default();
        sweep.options.grown = true;
        let result = sweep.run(&source.shape, 20.0).unwrap();
        let given = Given::new(&part, 0.3, Trsf::default());
        let near = |result: &Shape| {
            let is = located(&sweep, result).unwrap();
            too_near(&sweep, &is, &given).unwrap().0
        };
        assert!(near(&result).is_empty());
        // Straight from one end of a quarter of a circle to the other.
        let of_rounding = |e: &Shape| match tool::curve_transformed(&topods::edge(e).unwrap()) {
            Ok((Some(c), from, to)) => match &*c {
                Curve::Circle(k) if (k.radius() - 0.3).abs() < 1e-9 => {
                    Some([from, to].map(|t| c.d0(t).unwrap()))
                }
                _ => None,
            },
            _ => None,
        };
        let edge = Explorer::find(&result, ShapeEnum::Edge).find(|e| of_rounding(e).is_some());
        let edge = edge.unwrap();
        let [a, b] = of_rounding(&edge).unwrap();
        let line = MakeEdge::from_points(&a, &b).unwrap();
        let (line, ..) = tool::curve_transformed(line.edge().unwrap()).unwrap();
        let edge = topods::edge(&edge).unwrap();
        (Builder.update_edge_curve(&edge, line, &Location::default(), 0.1)).unwrap();
        Builder.range(&edge, 0.0, a.distance(&b), true).unwrap();
        let near = near(&result);
        let half = a.distance(&b) / 2.0;
        let least = (0.09 - half * half).sqrt();
        assert!(!near.is_empty() && near.iter().all(|x| !x.on_face));
        assert!(
            (near[0].gap - least).abs() < 1e-6,
            "{} {least}",
            near[0].gap
        );
    }

    #[test]
    fn the_line_of_a_wall_ends_at_its_borders() {
        // Both borders climb by 1 mm in 2, the upper one 0.05 mm over the lower one.
        let border = |z: f64| {
            let way = Dir::new(2.0, 0.0, 1.0).unwrap();
            let line = occt_geom::Line::from_pnt_dir(Pnt::new(0.0, 0.0, z), way);
            Fitted {
                c: Some(std::sync::Arc::new(line.into())),
                t1: 10.0,
                ..Fitted::default()
            }
        };
        let sweep = Sweep {
            travel: 0.2,
            lo: [0.0, 0.0, -5.0],
            hi: [100.0, 100.0, 20.0],
            ..Sweep::default()
        };
        for m in 0..2 {
            let wall = Chain {
                kind: Kind::Wall,
                m,
                lo: border(3.0),
                hi: border(3.05),
                ..Chain::default()
            };
            let lines = sweep.lines_of_wall(&wall).unwrap();
            assert_eq!(lines.len(), PASSED.len());
            for l in lines {
                // What is seen from below has the part come from below, and the other way round.
                let lower = 3.0 + l.low.x() / 2.0;
                let right = [[-6.0, lower + 0.05], [lower, 21.0]][m];
                let off = (l.low.z() - right[0]).abs() + (l.high.z() - right[1]).abs();
                assert!(off < 1e-6, "{m}: {} to {}", l.low.z(), l.high.z());
            }
        }
    }

    #[test]
    fn the_places_of_an_edge_are_closer_together_at_its_ends() {
        let line = occt_geom::Line::from_pnt_dir(Pnt::new(0.0, 0.0, 0.0), occt_gp::gp::DX);
        let line: HCurve = std::sync::Arc::new(line.into());
        let ways = |long: f64| -> Vec<f64> {
            let places = along(&line, [0.0, long], 0.3, 3.0).unwrap();
            places.iter().map(Pnt::x).collect()
        };
        let long = ways(20.0);
        assert_eq!((long[0], long[long.len() - 1]), (0.0, 20.0));
        for x in [0.3 / 16.0, 0.3 / 8.0, 0.3, 10.0, 19.7, 20.0 - 0.3 / 16.0] {
            assert!(long.iter().any(|y| (x - y).abs() < 1e-9), "{x} {long:?}");
        }
        assert!(long.windows(2).all(|x| x[1] - x[0] < 3.0 + 1e-9));
        assert_eq!(ways(0.01), [0.0, 0.01]);
    }
}
