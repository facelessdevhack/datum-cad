//! Every edge and face of a solid that is grown is held against where it belongs, and fitted closely if it is not there.
//!
//! The first fit of a part with many faces is a rough one, through no more than some even parts of each face
//! ([`Grower::is_large`]), and in any part a face that is bent can be such a patch. Where the face turns within a small part
//! of itself, say round the rim of a tube, a rough fit can be off by a third of the distance. So what is farther off than a
//! common border may be is fitted once more, closely, with the edges round it, however many faces the part has. What is off
//! then, too, cannot be grown.
//!
//! What counts is how far a grown place is from the face it comes from ([`Side::far`]), next to where it comes from. A face
//! that lies in a crease tighter than the distance folds over there, and no spline follows the fold. That part of it is
//! inside of the grown part and is never seen: it does not count.

use occt_brepextrema::nearest::Body;
use occt_classify::fclass2d::FClass2d;
use occt_geom::geom2d::GeomCurve2d;
use occt_geom::{Curve, GeomCurve, GeomSurface, Surface};
use occt_gp::{Pnt, Pnt2d, Vec3};
use occt_topo::State;

use super::each;
use super::grower::{near, Grower, Piece, Side};
use super::outward::{even, Directions};
use super::untangle::foot;
use crate::error::{fail, Answer};

/// mm that an edge of a face that was fitted closely may be off the face on its other side, or so many times as far as the
/// part's own faces are off it. Else that one is fitted closely, too.
const LOOSE: f64 = 1e-5;
const LOOSE_PART: f64 = 2.0;
/// Where in each span of a spline it is held against what it follows: not in the middle, where it goes through that. First
/// only in the second of these. What is off by this part of what it may be somewhere is looked at in all.
const LOOKS: [f64; 4] = [0.1, 0.35, 0.6, 0.85];
const CLOSER: f64 = 0.125;
/// The place next to a grown one is found in a few steps, up to this (mm).
const STEPS: usize = 8;
const FOUND: f64 = 1e-9;

impl Side {
    /// mm between `p` and the face, next to these parameters.
    fn far(&self, u: f64, v: f64, p: &Pnt) -> Answer<f64> {
        let (mut x, mut y) = (u, v);
        for _ in 0..STEPS {
            occt_parallel::tick();
            let d = self.surface.d2(x, y)?;
            let off = Vec3::from_points(p, &d.p);
            let (down_u, down_v) = (off.dot(&d.d1u), off.dot(&d.d1v));
            let (long_u, long_v) = (d.d1u.square_magnitude(), d.d1v.square_magnitude());
            let (uu, vv) = (long_u + off.dot(&d.d2u), long_v + off.dot(&d.d2v));
            let uv = d.d1u.dot(&d.d1v) + off.dot(&d.d2uv);
            let det = uu * vv - uv * uv;
            // Where the face bends as tightly as the distance no place is next to it more than others.
            if det.is_nan() || det <= 1e-9 * long_u * long_v {
                break;
            }
            let (by_u, by_v) = (
                (down_v * uv - down_u * vv) / det,
                (down_u * uv - down_v * uu) / det,
            );
            (x, y) = (x + by_u, y + by_v);
            if x < self.u0 || x > self.u1 || y < self.v0 || y > self.v1 {
                break;
            }
            if by_u.abs() * long_u.sqrt() + by_v.abs() * long_v.sqrt() < FOUND {
                return Ok(self.surface.d0(x, y)?.distance(p));
            }
        }
        Ok(self.surface.d0(u, v)?.distance(p))
    }
}

struct Off {
    /// How far, in mm.
    by: f64,
    is: Pnt,
    belongs: Pnt,
}

fn within(knots: &[f64], parts: &[f64]) -> Vec<f64> {
    let spans = knots.windows(2);
    spans
        .flat_map(|k| parts.iter().map(|w| k[0] + (k[1] - k[0]) * w))
        .collect()
}

impl Grower {
    /// Every edge and face moved out to where it belongs.
    pub fn move_all(&mut self) -> Answer<()> {
        self.close_edges = vec![false; self.edges.len()];
        self.close_faces = vec![false; self.faces.len()];
        self.sides = self.find_sides()?;
        let mut edges: Vec<usize> = (0..self.edges.len()).collect();
        let mut faces: Vec<usize> = (0..self.faces.len()).collect();
        let mut part = None;
        // Every round after the first fits something closely that was not before.
        loop {
            occt_parallel::tick();
            self.move_these(&edges, &faces)?;
            let mut again = self.edges_off(&edges, &mut part)?;
            let off = self.faces_off(&faces, &again, &mut part)?;
            for &i in &off {
                (self.close_faces[i], self.sides[i]) = (true, None);
                again.extend(edges_of(&self.faces[i]));
            }
            again.retain(|i| !self.close_edges[*i]);
            again.sort_unstable();
            again.dedup();
            if off.is_empty() && again.is_empty() {
                return Ok(());
            }
            let mut is_moved = vec![false; self.faces.len()];
            off.iter().for_each(|i| is_moved[*i] = true);
            for &i in &again {
                self.close_edges[i] = true;
                for u in &self.edges[i].uses {
                    is_moved[u.face] |= !self.faces[u.face].is_exact();
                }
            }
            edges = again;
            faces = (0..self.faces.len()).filter(|i| is_moved[*i]).collect();
        }
    }

    /// Moves these edges, then these faces, and says how loose the edges are now.
    fn move_these(&mut self, edges: &[usize], faces: &[usize]) -> Answer<()> {
        let parts = self.parts_of_edges();
        let moved = each(edges.len(), |k| self.moved_edge(edges[k], parts[edges[k]]));
        for (i, moved) in edges.iter().zip(moved) {
            put(&mut self.moved_edges, *i, moved?);
        }
        let moved = each(faces.len(), |k| self.moved_face(faces[k]));
        for (i, moved) in faces.iter().zip(moved) {
            put(&mut self.moved_faces, *i, moved?);
        }
        let mut is_other = vec![false; self.edges.len()];
        let of_faces = faces.iter().flat_map(|i| edges_of(&self.faces[*i]));
        edges
            .iter()
            .copied()
            .chain(of_faces)
            .for_each(|i| is_other[i] = true);
        let others: Vec<usize> = (0..self.edges.len()).filter(|i| is_other[*i]).collect();
        let loose = each(others.len(), |k| self.looseness(others[k]));
        for (i, loose) in others.iter().zip(loose) {
            self.moved_edges[*i].loose = loose?;
        }
        Ok(())
    }

    /// Which of these faces have to be fitted closely: they are off, or they do not lie on an edge that is. `again` are the
    /// edges that will be: what they do to a face is seen after that.
    fn faces_off(
        &self,
        faces: &[usize],
        again: &[usize],
        part: &mut Option<Body>,
    ) -> Answer<Vec<usize>> {
        let mut out = Vec::new();
        let far = each(faces.len(), |k| self.places_off(faces[k]));
        for (&i, far) in faces.iter().zip(far) {
            let far = far?;
            let Some((off, at)) = self.first_seen(&far, part)? else {
                continue;
            };
            if !self.is_close(i) {
                out.push(i);
            } else if edges_of(&self.faces[i]).all(|e| again.binary_search(&e).is_err()) {
                let place = near(&at);
                fail!("a grown face would be {off:.4} mm from where it belongs{place}");
            }
        }
        for (i, e) in self.edges.iter().enumerate() {
            let loose = self.moved_edges[i].loose;
            let may = LOOSE.max(LOOSE_PART * e.off[0].max(e.off[1]));
            if self.close_edges[i] && loose[0].max(loose[1]) > may {
                let beside = e.uses.iter().map(|u| u.face);
                out.extend(beside.filter(|i| !self.faces[*i].is_exact() && !self.is_close(*i)));
            }
        }
        out.sort_unstable();
        out.dedup();
        Ok(out)
    }

    fn edges_off(&self, edges: &[usize], part: &mut Option<Body>) -> Answer<Vec<usize>> {
        let mut out = Vec::new();
        let far = each(edges.len(), |k| self.places_off_edge(edges[k]));
        for (&i, far) in edges.iter().zip(far) {
            let far = far?;
            let Some((off, at)) = self.first_seen(&far, part)? else {
                continue;
            };
            if self.close_edges[i] || !self.is_large() && self.moved_edges[i].parts.is_none() {
                let place = near(&at);
                fail!("a grown edge would be {off:.4} mm from where it belongs{place}");
            }
            out.push(i);
        }
        Ok(out)
    }

    fn is_close(&self, face: usize) -> bool {
        self.close_faces[face] || !self.is_large() && self.sides[face].is_none()
    }

    /// Places of a moved edge and its rounding that are farther off than they may be.
    fn places_off_edge(&self, edge: usize) -> Answer<Vec<Off>> {
        let (e, moved) = (&self.edges[edge], &self.moved_edges[edge]);
        let to = Directions::new(self, e)?;
        let looks = |parts: &[f64]| -> Answer<Vec<Off>> {
            let mut out = Vec::new();
            for side in 0..moved.count() {
                for t in self.places_along(edge, side, parts) {
                    let (is, belongs) = (moved.curve(side).d0(t)?, to.point(side, t)?);
                    let by = is.distance(&belongs);
                    out.push(Off { by, is, belongs });
                    let (Some(round), 0) = (&moved.round, side) else {
                        continue;
                    };
                    let edge = e.curve.d0(t)?;
                    for s in [0.2, 0.5, 0.8] {
                        let (is, belongs) = (round.at(t, s)?, to.arc_point(t, s)?);
                        let by = (is.distance(&edge) - self.by).abs();
                        out.push(Off { by, is, belongs });
                    }
                }
            }
            Ok(out)
        };
        let least = self.may_stray() * CLOSER;
        if looks(&LOOKS[1..2])?.iter().all(|x| x.by <= least) {
            return Ok(Vec::new());
        }
        Ok(self.farthest_first(looks(&LOOKS)?))
    }

    /// Places of a grown face that are farther off than they may be, inside and along its edges.
    fn places_off(&self, face: usize) -> Answer<Vec<Off>> {
        let (f, may) = (&self.faces[face], self.may_stray());
        let Surface::BSpline(s) = &*self.moved_faces[face] else {
            return Ok(Vec::new());
        };
        // How far off which places are, at these parts of every span each way.
        let looks = |parts: &[f64]| -> Answer<Vec<(f64, Pnt2d)>> {
            let mut out = Vec::new();
            for u in within(s.u_knots(), parts) {
                for v in within(s.v_knots(), parts) {
                    let off = (f.far(u, v, &s.d0(u, v)?)? - self.by).abs();
                    let off = if off.is_nan() { f64::INFINITY } else { off };
                    out.push((off, Pnt2d::new(u, v)));
                }
            }
            Ok(out)
        };
        let mut out = Vec::new();
        if looks(&LOOKS[1..2])?.iter().any(|x| x.0 > may * CLOSER) {
            let class = FClass2d::new(&f.was, 1e-9)?;
            for (by, p) in looks(&LOOKS)? {
                if by > may && !matches!(class.perform(&p, false), Ok(State::Out)) {
                    let (is, belongs) = (s.d0(p.x(), p.y())?, self.away(face, p.x(), p.y())?);
                    out.push(Off { by, is, belongs });
                }
            }
        }
        for piece in f.wires.iter().flatten() {
            let Piece::Edge(edge, side) = *piece else {
                continue;
            };
            let (e, loose) = (&self.edges[edge], self.moved_edges[edge].loose);
            if loose[0].max(loose[1]) <= may {
                continue;
            }
            for t in self.places_along(edge, side, &LOOKS) {
                let q = e.uses[side].at.d0(t)?;
                let (is, belongs) = (s.d0(q.x(), q.y())?, self.border_at(edge, side, t)?);
                let by = is.distance(&belongs);
                out.push(Off { by, is, belongs });
            }
        }
        Ok(self.farthest_first(out))
    }

    fn places_along(&self, edge: usize, side: usize, parts: &[f64]) -> Vec<f64> {
        let e = &self.edges[edge];
        match &**self.moved_edges[edge].curve(side) {
            Curve::BSpline(s) => within(s.knots(), parts),
            _ => within(&even(e.from, e.to, 8), parts),
        }
    }

    /// What of this is farther off than it may be, the farthest first.
    fn farthest_first(&self, mut all: Vec<Off>) -> Vec<Off> {
        let may = self.may_stray();
        all.retain(|x| x.by.is_nan() || x.by > may);
        all.sort_by(|a, b| b.by.total_cmp(&a.by));
        all
    }

    /// The first of these places that is seen: not inside of the grown part, neither as it is nor where it belongs. How far
    /// (mm) it is off, and where.
    fn first_seen(&self, places: &[Off], part: &mut Option<Body>) -> Answer<Option<(f64, Pnt)>> {
        if places.is_empty() {
            return Ok(None);
        }
        let part = match part {
            Some(part) => part,
            None => part.insert(Body::new(&self.solid)?),
        };
        for x in places {
            occt_parallel::tick();
            let is_inside = foot(part, &x.is)?.0 <= self.by + self.may_stray();
            if !is_inside || self.is_outside(part, &x.belongs)? {
                return Ok(Some((x.by, x.is)));
            }
        }
        Ok(None)
    }
}

fn put<T>(list: &mut Vec<T>, at: usize, x: T) {
    match list.get_mut(at) {
        Some(place) => *place = x,
        None => list.push(x),
    }
}

fn edges_of(f: &Side) -> impl Iterator<Item = usize> + '_ {
    let pieces = f.wires.iter().flatten();
    pieces.filter_map(|p| match p {
        Piece::Edge(edge, _) => Some(*edge),
        Piece::Tip(_) => None,
    })
}

#[cfg(test)]
mod tests {
    use std::f64::consts::PI;
    use std::sync::Arc;

    use occt_brepbuilder::make_solid::MakeSolid;
    use occt_brepbuilder::MakeFace;
    use occt_brepbuilder2::brep_lib::orient_closed_solid;
    use occt_geom::{BSplineSurface, HSurface};
    use occt_sewing::Sewing;
    use occt_topo::{Explorer, Shape, ShapeEnum, Shell};

    use super::*;
    use crate::brep::is_valid;
    use crate::swept::grower::MANY;

    /// A ring of 4 `n` patches, smooth all over. Outside and inside it turns by 44 degrees all but at once.
    fn ring(n: usize) -> Shape {
        let turned = 2.0 * PI / n as f64;
        // Of a quarter of its section, and of a piece of a circle.
        let section = [(5.0, 0.0), (5.0, 0.01), (3.0, 5.0), (0.0, 5.0)];
        let circle = |k: usize, j: usize| -> [f64; 2] {
            let at = |k: usize| (turned * (k % n) as f64).sin_cos();
            let long = 4.0 / 3.0 * (turned / 4.0).tan();
            let ((s, c), long) = match j {
                0 | 1 => (at(k), long * j as f64),
                _ => (at(k + 1), -long * (3 - j) as f64),
            };
            [c - s * long, s + c * long]
        };
        let mut sewing = Sewing::new(1e-6, true, true, true, false);
        for k in 0..4 * n {
            let (x, y) = ([1.0, -1.0][k % 2], [1.0, -1.0][k / 2 % 2]);
            let mut poles = Vec::new();
            for (a, b) in section {
                for j in 0..4 {
                    let [c, s] = circle(k / 4, j);
                    let far = 20.0 + x * a;
                    let round = |x: f64| (x * 1e9).round() / 1e9;
                    poles.push(Pnt::new(round(far * c), round(far * s), y * b));
                }
            }
            let (knots, mults) = ([0.0, 1.0], [4, 4]);
            let patch = BSplineSurface::new(
                &poles, 4, &knots, &knots, &mults, &mults, 3, 3, false, false,
            );
            let patch: HSurface = Arc::new(Surface::BSpline(patch.unwrap()));
            let face = MakeFace::surface(&patch, 1e-7).unwrap();
            sewing
                .add(&face.face_result().unwrap().clone().into())
                .unwrap();
        }
        sewing.perform().unwrap();
        let shells: Vec<Shell> = Explorer::find(sewing.sewed_shape(), ShapeEnum::Shell)
            .map(Shell::from_shape_unchecked)
            .collect();
        let mut solid = MakeSolid::from_shells(&shells).unwrap().solid().clone();
        assert!(orient_closed_solid(&mut solid).unwrap());
        solid.into()
    }

    #[test]
    fn a_tight_bend_is_followed_however_many_faces_the_part_has() {
        for n in [4, MANY / 4 + 1] {
            let part = ring(n);
            let g = Grower::new(&part, 0.2, false).unwrap();
            assert_eq!((g.faces.len(), g.is_large()), (4 * n, n > 4));
            assert_eq!(g.close_faces.contains(&true), g.is_large());
            let body = Body::new(&part).unwrap();
            let mut most: f64 = 0.0;
            for (f, moved) in g.faces.iter().zip(&g.moved_faces).take(8) {
                for i in 0..41 * 5 {
                    let (u, v) = f.place(f64::from(i % 41) / 40.0, f64::from(i / 41) / 4.0);
                    let far = foot(&body, &moved.d0(u, v).unwrap()).unwrap().0;
                    most = most.max((far - 0.2).abs());
                }
            }
            assert!(most < 2e-6, "{n}: {most:e}");
            let loosest = g.moved_edges.iter().flat_map(|e| e.loose);
            assert!(loosest.fold(0.0, f64::max) < 1e-5);
            assert!(is_valid(&g.grown(false).unwrap().unwrap().shape).unwrap());
        }
    }
}
