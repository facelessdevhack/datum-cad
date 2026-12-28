//! How parts lie on each other, measured on their faces.

use std::collections::BTreeMap;

use super::{resting, Extent, Look, Rest, Said, Standing, NEAR};
use crate::assembly_collision::PRESS_FIT_ALLOWANCE;
use crate::geom::brep::{BrepCurve, BrepDesc, BrepFace, BrepSurface};
use crate::geom::{lower_shape_to, BBox, GeometryBackend, GeometryError, Handle};
use crate::ir::{Design, ShapeId};

/// Two parts lie on each other where flat faces of them touch over at least this much (mm²).
const BEARS_MM2: f64 = 1.0;

/// Parts that are drawn no farther (mm) from each other touch.
const TOUCH_MM: f64 = 1e-3;

/// Where one part lies on another they share no more than this (mm³).
const SHARED_MM3: f64 = 1e-6;

/// How far (mm) the triangles of a part may be from its round faces where a contact is measured on them.
const CHORD_MM: f64 = 0.01;

/// How far (mm) a face may be from the plane that a contact is measured in.
const IN_PLANE_MM: f64 = 1e-5;

/// No more pairs of faces than these are held against each other for two parts, and no more contacts
/// measured.
const MOST_PAIRS: usize = 20_000_000;
const MOST_CONTACTS: usize = 2_000;
const TOO_MANY: &str = "the two have too many flat faces to try them all";

/// The flat faces of a part at one height, by the boxes round them: least `x`, least `y`, greatest `x`, greatest `y`.
struct Level {
    z: f64,
    faces: Vec<[f64; 4]>,
}

struct Body {
    handle: Handle,
    /// Its flat triangles where it is measured on these: the kernel measures contacts of solids alone, and an STL
    /// is none.
    triangles: Option<Vec<Triangle>>,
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
        let shape = self.backend.describe_brep(handle).map_err(why)?;
        let mut tops = levels(&shape, true);
        tops.reverse();
        Ok(Body {
            handle,
            triangles: None,
            extent,
            tops,
            feet: levels(&shape, false),
        })
    }

    fn triangulate(&mut self, part: ShapeId) -> Result<(), String> {
        if let Some(Ok(body)) = self.bodies.get_mut(&part) {
            if body.triangles.is_none() {
                let found = triangles(self.backend, body.handle).map_err(why)?;
                body.triangles = Some(found);
            }
        }
        Ok(())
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
        let handles = [self.body(lower)?.handle, self.body(upper)?.handle];
        let is_solid = handles.iter().all(|h| self.backend.all_solid(*h));
        if !is_solid {
            for part in [lower, upper] {
                self.triangulate(part)?;
            }
        }
        let (Some(Ok(below)), Some(Ok(above))) = (self.bodies.get(&lower), self.bodies.get(&upper))
        else {
            return Ok(None);
        };
        let (tops, feet) = (&below.tops, &above.feet);
        // By level of the lower part the next one of the upper part.
        let mut next = vec![0; tops.len()];
        let (mut pairs, mut contacts) = (0, 0);
        loop {
            let offset = |i: usize| Some(tops[i].z - feet.get(next[i])?.z);
            let farther = |a: (usize, f64), b: (usize, f64)| if b.1 > a.1 { b } else { a };
            let open = (0..tops.len()).filter_map(|i| Some((i, offset(i)?)));
            let Some((i, by)) = open.reduce(farther).filter(|(_, by)| *by > least) else {
                return Ok(None);
            };
            let (top, foot) = (&tops[i], &feet[next[i]]);
            next[i] += 1;
            pairs += tops.len() + top.faces.len() * foot.faces.len();
            if pairs > MOST_PAIRS {
                return Err(TOO_MANY.into());
            }
            let faces = top.faces.iter();
            let areas = faces.flat_map(|a| foot.faces.iter().map(|b| shared_area(a, b)));
            let areas: Vec<f64> = areas.filter(|area| *area > 0.0).collect();
            if areas.iter().sum::<f64>() < BEARS_MM2 {
                continue;
            }
            contacts += if is_solid { areas.len() } else { 0 };
            if contacts > MOST_CONTACTS {
                return Err(TOO_MANY.into());
            }
            let area = match (&below.triangles, &above.triangles) {
                (Some(tops), Some(feet)) if !is_solid => {
                    common_area((tops, top.z, 1.0), (feet, foot.z, -1.0))
                }
                _ => contact(self.backend, handles, by, top.z).map_err(why)?,
            };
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

/// Over how much (mm²) the flat faces of the solids `lower` and `upper`, raised by `by`, touch in the plane at `z`.
fn contact(
    backend: &mut impl GeometryBackend,
    [lower, upper]: [Handle; 2],
    by: f64,
    z: f64,
) -> Result<f64, GeometryError> {
    let mark = backend.arena_mark();
    let down = [0.0, 0.0, -1.0];
    let raised = backend.translate(upper, 0.0, 0.0, by);
    let bearing = raised.and_then(|raised| {
        backend.planar_bearing(raised, lower, [0.0, 0.0, z], down, down, IN_PLANE_MM)
    });
    let _ = backend.arena_truncate(mark);
    Ok(bearing?.map_or(0.0, |(area, _, _)| area))
}

type Triangle = [[f64; 3]; 3];

/// The level triangles of `part`: those of its mesh, or of its faces, whose round edges are straight within
/// [`CHORD_MM`].
fn triangles(
    backend: &mut impl GeometryBackend,
    part: Handle,
) -> Result<Vec<Triangle>, GeometryError> {
    let mut all = backend.mesh_triangles(part)?;
    if all.is_empty() {
        let mesh = backend.triangulate(part, CHORD_MM)?;
        let at = |i: u32| mesh.positions[i as usize];
        all = mesh.tris.iter().map(|t| t.map(at)).collect();
    }
    all.retain(|t| t.iter().all(|p| (p[2] - t[0][2]).abs() <= IN_PLANE_MM));
    Ok(all)
}

/// Level triangles, the height of those that count, and 1 for those that look up, -1 for those that look down.
type Side<'a> = (&'a [Triangle], f64, f64);

/// The area (mm²) that the triangles of both sides have in common, seen from above.
fn common_area(a: Side, b: Side) -> f64 {
    let counts = |(all, z, way): Side| -> Vec<Triangle> {
        let lies =
            |t: &&Triangle| (t[0][2] - z).abs() <= IN_PLANE_MM && twice_the_area(*t) * way > 0.0;
        all.iter().filter(lies).copied().collect()
    };
    let (a, b) = (counts(a), counts(b));
    let of = |a: &Triangle| b.iter().map(|b| common_area_of(a, b)).sum::<f64>();
    a.iter().map(of).sum()
}

/// Twice the area (mm²) of a polygon seen from above, negative where it goes round clockwise.
fn twice_the_area(polygon: &[[f64; 3]]) -> f64 {
    let ends = polygon.iter().zip(polygon.iter().cycle().skip(1));
    ends.map(|(p, q)| p[0] * q[1] - p[1] * q[0]).sum()
}

fn common_area_of(a: &Triangle, b: &Triangle) -> f64 {
    let round = twice_the_area(b).signum();
    let mut common = a.to_vec();
    for (p, q) in [(b[0], b[1]), (b[1], b[2]), (b[2], b[0])] {
        common = crate::collide::clip_polygon(&common, |r| {
            round * ((q[0] - p[0]) * (r[1] - p[1]) - (q[1] - p[1]) * (r[0] - p[0]))
        });
    }
    0.5 * twice_the_area(&common).abs()
}

/// The area (mm²) that two boxes have in common.
fn shared_area(a: &[f64; 4], b: &[f64; 4]) -> f64 {
    let along = |k: usize| (a[k + 2].min(b[k + 2]) - a[k].max(b[k])).max(0.0);
    along(0) * along(1)
}

/// The flat faces of `shape` that look `up` or down along `Z`, by height, ascending.
fn levels(shape: &BrepDesc, up: bool) -> Vec<Level> {
    let flat = |face: &BrepFace| {
        let BrepSurface::Plane { frame } = &face.surface else {
            return None;
        };
        let looks_up = (frame.x[0] * frame.y[1] - frame.x[1] * frame.y[0] > 0.0) != face.reversed;
        let is_level = frame.z[2].abs() > 1.0 - 1e-12;
        (is_level && looks_up == up).then(|| (frame.origin[2], outline(shape, face)))
    };
    let mut flats: Vec<(f64, [f64; 4])> = shape.faces.iter().filter_map(flat).collect();
    flats.sort_by(|a, b| a.0.total_cmp(&b.0));
    let mut levels: Vec<Level> = Vec::new();
    for (z, outline) in flats {
        match levels.last_mut() {
            Some(level) if z - level.z <= NEAR / 10.0 => level.faces.push(outline),
            _ => levels.push(Level {
                z,
                faces: vec![outline],
            }),
        }
    }
    levels
}

/// A box round a flat face: least `x`, least `y`, greatest `x`, greatest `y`.
fn outline(shape: &BrepDesc, face: &BrepFace) -> [f64; 4] {
    let mut round = [f64::MAX, f64::MAX, f64::MIN, f64::MIN];
    let mut hold = |at: &[f64; 3], by: f64| {
        for k in 0..2 {
            round[k] = round[k].min(at[k] - by);
            round[k + 2] = round[k + 2].max(at[k] + by);
        }
    };
    let coedges = face.loops.iter().flat_map(|l| &l.coedges);
    for edge in coedges.filter_map(|c| shape.edges.get(c.edge)) {
        for end in [edge.start, edge.end] {
            if let Some(vertex) = shape.vertices.get(end) {
                hold(&vertex.point, vertex.tolerance);
            }
        }
        match &edge.curve {
            Some(BrepCurve::Line { .. }) | None => {}
            Some(BrepCurve::Circle { frame, radius }) => hold(&frame.origin, *radius),
            Some(BrepCurve::Ellipse {
                frame,
                major_radius,
                ..
            }) => hold(&frame.origin, *major_radius),
            Some(BrepCurve::BSpline(curve)) => curve.poles.iter().for_each(|p| hold(p, 0.0)),
            Some(BrepCurve::Hyperbola { .. } | BrepCurve::Parabola { .. }) => {
                hold(&[0.0; 3], f64::INFINITY);
            }
        }
    }
    round
}
