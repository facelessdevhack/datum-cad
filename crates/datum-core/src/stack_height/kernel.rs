//! How parts lie on each other, measured on their faces.

use std::collections::BTreeMap;

use super::{resting, Extent, Look, Rest, Said, Standing, NEAR};
use crate::assembly_collision::PRESS_FIT_ALLOWANCE;
use crate::geom::display::{FaceSurface, PlacedMesh};
use crate::geom::{lower_shape_to, BBox, GeometryBackend, GeometryError, Handle};
use crate::ir::{Design, ShapeId};

/// Two parts lie on each other where flat faces of them touch over at least this much (mm²).
const BEARS_MM2: f64 = 1.0;

/// How far (mm) the outline of a flat face may be from its triangles, on which that is measured.
const CHORD_MM: f64 = 0.01;

/// Parts that are drawn no farther (mm) from each other touch.
const TOUCH_MM: f64 = 1e-3;

/// Where one part lies on another they share no more than this (mm³).
const SHARED_MM3: f64 = 1e-6;

/// No more pairs of faces and of their triangles than these are held against each other for two parts.
const MOST_PAIRS: usize = 20_000_000;
const TOO_MANY: &str = "the two have too many flat faces to try them all";

/// A corner seen from above, in mm.
type Corner = [f64; 2];

struct Flat {
    /// Least `x`, least `y`, greatest `x`, greatest `y`.
    round: [f64; 4],
    triangles: Vec<[Corner; 3]>,
}

/// The flat faces of a part at one height.
struct Level {
    z: f64,
    faces: Vec<Flat>,
}

struct Body {
    handle: Handle,
    extent: BBox,
    /// The flat faces that look up, the highest first.
    tops: Vec<Level>,
    /// The flat faces that look down, the lowest first.
    feet: Vec<Level>,
}

/// The parts of a design as the kernel builds them.
pub(super) struct Measured<'d, 'b, B> {
    design: &'d Design,
    backend: &'b mut B,
    bodies: BTreeMap<ShapeId, Result<Body, String>>,
}

impl<'d, 'b, B: GeometryBackend> Measured<'d, 'b, B> {
    pub(super) fn new(design: &'d Design, backend: &'b mut B) -> Self {
        Self {
            design,
            backend,
            bodies: BTreeMap::new(),
        }
    }

    fn body(&mut self, part: ShapeId) -> Result<&Body, String> {
        if !self.bodies.contains_key(&part) {
            let built = self.build(part);
            self.bodies.insert(part, built);
        }
        match &self.bodies[&part] {
            Ok(body) => Ok(body),
            Err(why) => Err(why.clone()),
        }
    }

    fn build(&mut self, part: ShapeId) -> Result<Body, String> {
        if !super::open_inside(self.design, part).is_empty() {
            return Err("a group inside one of the two has a part without a place".into());
        }
        let built = lower_shape_to(self.design, self.backend, part);
        let (handle, _) = built.map_err(|e| match e.into_iter().next() {
            Some(d) => format!("it cannot be built: {}", d.message),
            None => "it cannot be built".into(),
        })?;
        let extent = self.backend.measure_bbox_tight(handle).map_err(why)?;
        let meshes = self.backend.display_meshes(&[handle], &|_| CHORD_MM);
        let mesh = meshes.into_iter().next().ok_or("it was not measured")?;
        let mesh = mesh.map_err(why)?;
        let mut tops = levels(&mesh, 1.0);
        tops.reverse();
        Ok(Body {
            handle,
            extent,
            tops,
            feet: levels(&mesh, -1.0),
        })
    }

    /// How far `upper` has to be raised to lie on `lower` with flat faces, the farthest of all such heights;
    /// `None` where that is no more than `least`.
    fn seat(&mut self, lower: ShapeId, upper: ShapeId, least: f64) -> Result<Option<f64>, String> {
        if let (Ok(below), Ok(above)) = (
            Said(self.design).extent(lower),
            Said(self.design).extent(upper),
        ) {
            let offset = below[1] - above[0];
            return Ok((offset > least).then_some(offset));
        }
        for part in [lower, upper] {
            self.body(part)?;
        }
        let (Some(Ok(below)), Some(Ok(above))) = (self.bodies.get(&lower), self.bodies.get(&upper))
        else {
            return Ok(None);
        };
        let (tops, feet) = (&below.tops, &above.feet);
        // By level of the lower part the next one of the upper part.
        let mut next = vec![0; tops.len()];
        let mut pairs = 0;
        loop {
            let offset = |i: usize| Some(tops[i].z - feet.get(next[i])?.z);
            let farther = |a: (usize, f64), b: (usize, f64)| if b.1 > a.1 { b } else { a };
            let open = (0..tops.len()).filter_map(|i| Some((i, offset(i)?)));
            let Some((i, by)) = open.reduce(farther).filter(|(_, by)| *by > least) else {
                return Ok(None);
            };
            let (top, foot) = (&tops[i], &feet[next[i]]);
            next[i] += 1;
            pairs += tops.len();
            let mut area = 0.0;
            for a in &top.faces {
                pairs += foot.faces.len();
                for b in foot.faces.iter().filter(|b| meet(&a.round, &b.round)) {
                    pairs += a.triangles.len() * b.triangles.len();
                    if pairs > MOST_PAIRS {
                        return Err(TOO_MANY.into());
                    }
                    area += common_area(&a.triangles, &b.triangles);
                }
            }
            if pairs > MOST_PAIRS {
                return Err(TOO_MANY.into());
            }
            if area >= BEARS_MM2 {
                return Ok(Some(by));
            }
        }
    }

    /// Where flat faces of `part` meet those of the pile first, on the way down or, `under` it, up.
    fn farthest(
        &mut self,
        pile: &[Standing],
        part: ShapeId,
        under: bool,
    ) -> Result<Option<Rest>, String> {
        let mut faces: Vec<Option<f64>> = Vec::new();
        for &(other, z) in pile {
            // (What is not farther than the farthest so far decides nothing.)
            let so_far = resting(&faces, under).map(|r| r.z);
            let least = so_far.map_or(f64::NEG_INFINITY, |far| match under {
                true => z - far - 2.0 * NEAR,
                false => far - z - 2.0 * NEAR,
            });
            faces.push(match under {
                true => self.seat(part, other, least)?.map(|by| z - by),
                false => self.seat(other, part, least)?.map(|by| z + by),
            });
        }
        Ok(resting(&faces, under))
    }

    /// Which parts of the pile `part` touches as it stands at `z`, none where it shares more with one of them or of the
    /// `others` than a collision check lets pass.
    fn touched(
        &mut self,
        pile: &[Standing],
        others: &[Standing],
        part: ShapeId,
        z: f64,
    ) -> Result<Vec<usize>, String> {
        let mut touched = Vec::new();
        let (handle, own) = self.body(part).map(|b| (b.handle, b.extent))?;
        for (i, &(lower, at)) in pile.iter().chain(others).enumerate() {
            let (other, extent) = self.body(lower).map(|b| (b.handle, b.extent))?;
            if gap(&extent, &own, z - at) > TOUCH_MM {
                continue;
            }
            let mark = self.backend.arena_mark();
            let raised = self.backend.translate(handle, 0.0, 0.0, z - at);
            let lies = raised.and_then(|raised| lie(self.backend, other, raised));
            let _ = self.backend.arena_truncate(mark);
            match lies.map_err(why)? {
                Lie::Within => return Ok(Vec::new()),
                Lie::Touching if i < pile.len() => touched.push(i),
                Lie::Touching | Lie::Apart => {}
            }
        }
        Ok(touched)
    }
}

impl<B: GeometryBackend> Look for Measured<'_, '_, B> {
    fn extent(&mut self, part: ShapeId) -> Result<Extent, String> {
        if let Ok(said) = Said(self.design).extent(part) {
            return Ok(said);
        }
        self.body(part).map(|b| [b.extent.min[2], b.extent.max[2]])
    }

    fn rest(
        &mut self,
        pile: &[Standing],
        others: &[Standing],
        part: ShapeId,
        under: bool,
    ) -> Result<Rest, String> {
        if let Ok(rest) = Said(self.design).rest(pile, others, part, under) {
            return Ok(rest);
        }
        let found = self.farthest(pile, part, under);
        // As it is drawn, to the part it is mated with or to all, it may touch in another way.
        for z in [pile.first().map_or(0.0, |mate| mate.1), 0.0] {
            if matches!(&found, Ok(Some(r)) if (r.z - z).abs() <= NEAR) {
                break;
            }
            // (Where the kernel cannot tell, nothing says that it does.)
            let on = self.touched(pile, others, part, z).unwrap_or_default();
            if !on.is_empty() {
                return Ok(Rest { z, on });
            }
        }
        let rest = found?.ok_or("no flat faces of the two parts come to lie on each other")?;
        for &(other, z) in pile {
            let ([foot, top], [least, most]) = (self.extent(part)?, self.extent(other)?);
            let by = rest.z - z;
            if foot + by >= most - NEAR || top + by <= least + NEAR {
                continue;
            }
            let handles = [self.body(other)?.handle, self.body(part)?.handle];
            let common = shared(self.backend, handles[0], handles[1], by).map_err(why)?;
            if common > SHARED_MM3 {
                return Err(
                    "where their flat faces meet, another face of one part is in the other".into(),
                );
            }
        }
        Ok(rest)
    }
}

fn why(e: GeometryError) -> String {
    e.message
}

/// How far the boxes of two parts are apart (mm) with the second one raised by `by`.
fn gap(a: &BBox, b: &BBox, by: f64) -> f64 {
    let raise = [0.0, 0.0, by];
    let apart =
        (0..3).map(|k| (b.min[k] + raise[k] - a.max[k]).max(a.min[k] - b.max[k] - raise[k]));
    apart.fold(f64::NEG_INFINITY, f64::max)
}

/// How two parts are drawn to each other.
enum Lie {
    Apart,
    Touching,
    /// They share more than a collision check lets pass.
    Within,
}

fn lie(backend: &mut impl GeometryBackend, a: Handle, b: Handle) -> Result<Lie, GeometryError> {
    // (Where the meshes prove it there is no need for the boolean, which takes far longer.)
    let meshes = [a, b].map(|part| backend.collision_mesh(part));
    if let [Some(a), Some(b)] = &meshes {
        if crate::collide::proves_overlap(a, b, PRESS_FIT_ALLOWANCE) {
            return Ok(Lie::Within);
        }
    }
    if backend.separation_exceeds(a, b, TOUCH_MM)? {
        return Ok(Lie::Apart);
    }
    let common = backend.common_volume(a, b)?;
    Ok(match common.is_finite() && common <= PRESS_FIT_ALLOWANCE {
        true => Lie::Touching,
        false => Lie::Within,
    })
}

/// What `a` and `b`, raised by `by`, have in common (mm³).
fn shared(
    backend: &mut impl GeometryBackend,
    a: Handle,
    b: Handle,
    by: f64,
) -> Result<f64, GeometryError> {
    let mark = backend.arena_mark();
    let raised = backend.translate(b, 0.0, 0.0, by);
    let common = raised.and_then(|raised| backend.common_volume(a, raised));
    let _ = backend.arena_truncate(mark);
    match common {
        Ok(volume) if !volume.is_finite() => Err(GeometryError::new(
            "what the two parts have in common has no finite volume",
        )),
        common => common,
    }
}

/// Whether two outlines may have something in common.
fn meet(a: &[f64; 4], b: &[f64; 4]) -> bool {
    (0..2).all(|k| a[k] < b[k + 2] && b[k] < a[k + 2])
}

/// The area (mm²) that two faces have in common, seen from above.
fn common_area(a: &[[Corner; 3]], b: &[[Corner; 3]]) -> f64 {
    let of = |a: &[Corner; 3]| b.iter().map(|b| common_area_of(a, b)).sum::<f64>();
    a.iter().map(of).sum()
}

fn common_area_of(a: &[Corner; 3], b: &[Corner; 3]) -> f64 {
    let least = |t: &[Corner; 3], k: usize| t.iter().map(|c| c[k]).fold(f64::MAX, f64::min);
    let most = |t: &[Corner; 3], k: usize| t.iter().map(|c| c[k]).fold(f64::MIN, f64::max);
    if (0..2).any(|k| most(a, k) <= least(b, k) || most(b, k) <= least(a, k)) {
        return 0.0;
    }
    let way = twice_the_area(b).signum();
    let mut common: Vec<[f64; 3]> = a.iter().map(|c| [c[0], c[1], 0.0]).collect();
    for (p, q) in [(b[0], b[1]), (b[1], b[2]), (b[2], b[0])] {
        common = crate::collide::clip_polygon(&common, |r| {
            way * ((q[0] - p[0]) * (r[1] - p[1]) - (q[1] - p[1]) * (r[0] - p[0]))
        });
    }
    let common: Vec<Corner> = common.iter().map(|c| [c[0], c[1]]).collect();
    0.5 * twice_the_area(&common).abs()
}

/// Twice the area (mm²) of a polygon, negative where it goes round clockwise.
fn twice_the_area(polygon: &[Corner]) -> f64 {
    let ends = polygon.iter().zip(polygon.iter().cycle().skip(1));
    ends.map(|(p, q)| p[0] * q[1] - p[1] * q[0]).sum()
}

/// The flat faces of a part that look up, with `way` 1, or down, with -1, by height, ascending.
fn levels(part: &PlacedMesh, way: f64) -> Vec<Level> {
    let mut triangles: BTreeMap<u32, Vec<[Corner; 3]>> = BTreeMap::new();
    let seen = |corner: u32| {
        let at = part.mesh.positions[corner as usize].map(f64::from);
        let [x, y, _] = part.at.apply(at);
        [x, y]
    };
    let mut flats: Vec<(f64, u32)> = Vec::new();
    for (face, of) in (0..).zip(&part.mesh.faces) {
        if let FaceSurface::Plane { origin, normal } = &of.surface {
            if part.at.apply_dir(*normal)[2] * way > 1.0 - 1e-12 {
                flats.push((part.at.apply(*origin)[2], face));
                triangles.insert(face, Vec::new());
            }
        }
    }
    for (corners, face) in part.mesh.tris.iter().zip(&part.mesh.tri_face) {
        if let Some(of_face) = triangles.get_mut(face) {
            of_face.push(corners.map(seen));
        }
    }
    flats.sort_by(|a, b| a.0.total_cmp(&b.0));
    let mut levels: Vec<Level> = Vec::new();
    for (z, face) in flats {
        let BBox { min, max } = part.boxes[face as usize];
        let flat = Flat {
            round: [min[0], min[1], max[0], max[1]],
            triangles: triangles.remove(&face).unwrap_or_default(),
        };
        match levels.last_mut() {
            Some(level) if z - level.z <= NEAR / 10.0 => level.faces.push(flat),
            _ => levels.push(Level {
                z,
                faces: vec![flat],
            }),
        }
    }
    levels
}
