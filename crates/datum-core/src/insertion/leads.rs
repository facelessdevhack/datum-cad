//! Where the faces round a part lead it: the ways in that are along no mate and no axis of the world.
//!
//! A pocket is open along its own walls, however it is turned, and the mate of what is in there need not
//! say which way that is. What a link of a chain carries has these ways from the start, for a link stands
//! in its track at any angle. Every other part is asked for them once nothing gets out without
//! ([`LocatedGeom::follow_the_faces`]), straight on; and the search for a path with turns goes and turns
//! along them too.

use super::{fastener_path::dot, retraction_along, Candidate, Judge, LocatedGeom, WORLD};
use crate::geom::display::FaceSurface;
use crate::geom::{BBox, GeometryBackend, Handle};
use std::cmp::Ordering;

/// Of how many directions round a part, those of the largest faces first, the ways are tried.
const MAX_SIDES: usize = 12;

/// At most so many where more of them have faces as large as the last one of these.
const MAX_EQUAL_SIDES: usize = 24;

/// So many ways, along the first ones and back, a path with turns is searched along as well.
const MAJOR_WAYS: usize = 6;

/// How near (mm) to a part a face has to be to lead it.
const NEAR_MM: f64 = 2.0;

/// The faces of some bodies, for the ways they lead a part in or out.
///
/// A flat face leads along
/// its normal, a round one along its axis; and what slides between two flat faces goes along both of
/// them, square to the two normals: a slot that is open at its ends has no face that looks that way.
pub(super) struct Leads {
    /// By body: which way each face leads, whether it is flat, its area and its box.
    faces: Vec<(usize, [f64; 3], bool, f64, BBox)>,
}

/// The ways of [`Leads::ways`].
pub(super) struct Ways {
    /// Along a normal or an axis.
    pub faces: Vec<[f64; 3]>,
    /// Along two faces.
    pub between: Vec<[f64; 3]>,
    /// How many directions were left out: those of the smallest faces.
    pub left_out: usize,
}

impl Leads {
    /// `bodies`: the solids that are there, each with its number.
    pub(super) fn read(backend: &mut impl GeometryBackend, bodies: &[(usize, Handle)]) -> Leads {
        let handles: Vec<Handle> = bodies.iter().map(|b| b.1).collect();
        let shown = backend.display_meshes(&handles, &|_| 0.1);
        let mut faces = Vec::new();
        for (&(body, _), shown) in bodies.iter().zip(shown) {
            let Ok(shown) = shown else { continue };
            for (face, bounds) in shown.mesh.faces.iter().zip(&shown.boxes) {
                let (d, flat) = match &face.surface {
                    FaceSurface::Plane { normal, .. } => (normal, true),
                    FaceSurface::Cylinder { axis, .. } | FaceSurface::Cone { axis, .. } => {
                        (axis, false)
                    }
                    _ => continue,
                };
                faces.push((body, shown.at.apply_dir(*d), flat, face.area, *bounds));
            }
        }
        Leads { faces }
    }

    /// Where the faces near the body `m`, which stands in the box `at`, and its own lead it.
    pub(super) fn ways(&self, m: usize, at: &BBox) -> Ways {
        let near = |b: &BBox| {
            (0..3).all(|k| at.min[k] - NEAR_MM <= b.max[k] && b.min[k] - NEAR_MM <= at.max[k])
        };
        // (By where they look: what is chosen must not depend on the order of the bodies. So equal ones
        // stay in that order, and what is added up is added up in it.)
        let mut faces: Vec<_> = (self.faces.iter())
            .filter(|(body, .., bounds)| *body == m || near(bounds))
            .map(|&(_, d, flat, area, _)| (d, flat, area))
            .collect();
        faces.sort_by(|a, b| {
            let by_direction = (0..3).map(|k| b.0[k].total_cmp(&a.0[k]));
            let first = by_direction.fold(Ordering::Equal, Ordering::then);
            first.then(b.2.total_cmp(&a.2)).then(b.1.cmp(&a.1))
        });
        let mut sides: Vec<([f64; 3], bool, f64)> = Vec::new();
        for (d, flat, area) in faces {
            let same = |s: &&mut ([f64; 3], bool, f64)| dot(s.0, d).abs() > 1.0 - 1e-9;
            match sides.iter_mut().find(same) {
                Some((_, any_flat, sum)) => {
                    *any_flat |= flat;
                    *sum += area;
                }
                None => sides.push((d, flat, area)),
            }
        }
        sides.sort_by(|a, b| b.2.total_cmp(&a.2));
        let last = sides.get(MAX_SIDES - 1).map_or(0.0, |s| s.2);
        let as_large = |s: &&([f64; 3], bool, f64)| s.2 >= last * (1.0 - 1e-6);
        let kept = sides.iter().take_while(as_large).count();
        let kept = kept.min(MAX_EQUAL_SIDES);
        let left_out = sides.len() - kept;
        sides.truncate(kept);
        let walls: Vec<([f64; 3], f64)> =
            (sides.iter().filter(|s| s.1)).map(|s| (s.0, s.2)).collect();
        // (The larger the smaller one of the two faces is, the sooner.)
        let mut between: Vec<([f64; 3], f64)> = Vec::new();
        for (i, &(a, of_a)) in walls.iter().enumerate() {
            for &(b, of_b) in &walls[i + 1..] {
                let c = [
                    a[1] * b[2] - a[2] * b[1],
                    a[2] * b[0] - a[0] * b[2],
                    a[0] * b[1] - a[1] * b[0],
                ];
                let long = dot(c, c).sqrt();
                let c = c.map(|x| x / long);
                let known = |d: [f64; 3]| dot(d, c).abs() > 1.0 - 1e-9;
                let led = sides.iter().any(|s| known(s.0)) || between.iter().any(|d| known(d.0));
                if long > 1e-3 && !led {
                    between.push((c, of_a.min(of_b)));
                }
            }
        }
        between.sort_by(|a, b| b.1.total_cmp(&a.1));
        let both = |d: [f64; 3]| [d, d.map(|x| -x)];
        Ways {
            faces: sides.iter().flat_map(|s| both(s.0)).collect(),
            between: between.iter().flat_map(|d| both(d.0)).collect(),
            left_out,
        }
    }

    /// The ways of `m` along the largest faces round it.
    pub(super) fn major(&self, m: usize, at: &BBox) -> Vec<[f64; 3]> {
        let mut ways = self.ways(m, at).faces;
        ways.truncate(MAJOR_WAYS);
        ways
    }
}

/// Straight on along `w`, for a part whose own box is `own`, unless that is one of its ways already.
pub(super) fn straight_on(cands: &mut Vec<Candidate>, boxes: &[BBox], own: &BBox, w: [f64; 3]) {
    let same = |c: &Candidate| c.pre.is_none() && dot(c.axis, w) > 1.0 - 1e-9;
    if !cands.iter().any(same) {
        cands.push(Candidate {
            axis: w,
            retraction: retraction_along(boxes, own, w),
            pre: None,
        });
    }
}

impl Ways {
    /// Put them after the ways a part has. Which of them lead along minor faces only: a path with
    /// turns is not searched along those.
    pub(super) fn add_to(
        &self,
        cands: &mut Vec<Candidate>,
        boxes: &[BBox],
        own: &BBox,
    ) -> std::ops::Range<usize> {
        let (major, others) = self.faces.split_at(self.faces.len().min(MAJOR_WAYS));
        for &w in major {
            straight_on(cands, boxes, own, w);
        }
        let from = cands.len();
        for &w in others.iter().chain(&self.between) {
            straight_on(cands, boxes, own, w);
        }
        from..cands.len()
    }
}

impl LocatedGeom<'_> {
    /// What two bodies may share (mm³) on the way `(m, k)`: more where a mate says it goes there. A
    /// way the faces show is one only if it is free: a small part shares little with a wall.
    pub(super) fn allowance(&self, (m, k): (usize, usize)) -> f64 {
        match k < self.by_faces[m] {
            true => super::PRESS_FIT_ALLOWANCE,
            false => super::MOTION_CLEARANCE_ALLOWANCE,
        }
    }

    /// Give the parts in `present` the ways the faces round them lead, after all they have. Whether
    /// some are along no axis of the world, so that a path with turns has new ways to go too.
    pub(super) fn follow_the_faces(
        &mut self,
        judge: &mut Judge,
        backend: &mut impl GeometryBackend,
        present: &[bool],
    ) -> bool {
        let there: Vec<usize> = (0..self.graph.parts.len())
            .filter(|&m| present[m])
            .collect();
        let bodies: Vec<(usize, Handle)> = there.iter().map(|&m| (m, self.handles[m])).collect();
        let leads = Leads::read(backend, &bodies);
        let reach = self.aboard.reach(&self.boxes);
        let mut turned = false;
        for m in there.into_iter().filter(|&m| m > 0) {
            if self.both_ways[m] && !self.slid[m] && self.minor[m].is_empty() {
                let ways = leads.ways(m, &self.boxes[m]);
                let had = self.cands[m].len();
                self.by_faces[m] = had;
                self.left_out[m] = ways.left_out;
                self.minor[m] = ways.add_to(&mut self.cands[m], &self.boxes, &reach[m]);
                let new = &self.cands[m][had..self.minor[m].start];
                turned |= new
                    .iter()
                    .any(|c| !WORLD.iter().any(|&w| dot(c.axis, w) > 1.0 - 1e-6));
            }
        }
        judge.grow(self);
        turned
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    // Value: protects=which directions a part is tried along does not hang on the order of the bodies
    // round it, and none is dropped for one just as large; fails_when=equal ones are kept or cut as they
    // come, or the areas of one direction are added up in the order of the bodies.
    #[test]
    fn the_same_faces_lead_the_same_way_in_any_order() {
        let cube = BBox {
            min: [0.0; 3],
            max: [1.0; 3],
        };
        let at = |k: usize| {
            let turn = 0.1 + k as f64 * 0.2;
            [turn.cos() * 0.8, turn.sin() * 0.8, 0.6]
        };
        // Eleven large ones, two as large as each other, each in three pieces, and a small one.
        let mut faces = Vec::new();
        for k in 0..14 {
            for part in [0.1, 0.2, 0.3] {
                let area =
                    part * [100.0 + k as f64, 10.0, 1.0][(k > 10) as usize + (k > 12) as usize];
                faces.push((k, at(k), false, area, cube));
            }
        }
        let ways = |faces: &[_]| {
            let faces = faces.to_vec();
            Leads { faces }.ways(20, &cube)
        };
        let forth = ways(&faces);
        assert_eq!((forth.faces.len(), forth.left_out), (2 * 13, 1));
        for k in [11, 12] {
            assert!(forth.faces.contains(&at(k)), "{k}");
        }
        faces.reverse();
        assert_eq!(ways(&faces).faces, forth.faces);
        faces.sort_by(|a, b| a.3.total_cmp(&b.3));
        assert_eq!(ways(&faces).faces, forth.faces);
        // As many as there are, up to the bound.
        let equal: Vec<_> = (0..30).map(|k| (k, at(k), false, 1.0, cube)).collect();
        let ways = ways(&equal);
        assert_eq!((ways.faces.len(), ways.left_out), (2 * 24, 6));
    }
}
