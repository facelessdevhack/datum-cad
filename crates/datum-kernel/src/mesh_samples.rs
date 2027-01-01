//! What the bounds of a collision mesh are held against in tests: the distances between a face and its triangles at many
//! places.

use occt_brepadaptor::BRepAdaptorSurface;
use occt_classify::fclass2d::FClass2d;
use occt_geom::{GeomCurve, GeomSurface, HSurface};
use occt_gp::{Pnt2d, XYZ};
use occt_parallel::work;
use occt_topo::{brep::tool, Edge, Explorer, Location, ShapeEnum, State};

use crate::context::{private_copy, OcctCtx};
use crate::error::{called, fail, Answer, Result};
use crate::mesh_bounds::flat;
use crate::meshed::MeshedFace;
use crate::meshes::hold;

/// Weights of the corners of a triangle: all that are a multiple of 1/n.
fn weights(n: u32) -> impl Iterator<Item = [f64; 3]> {
    let part = move |k: u32| f64::from(k) / f64::from(n);
    (0..=n).flat_map(move |a| (0..=n - a).map(move |b| [1.0 - part(a) - part(b), part(a), part(b)]))
}

impl OcctCtx {
    /// What the bounds of a collision mesh are held against, ten numbers for each face: `[kind, figure, own, bound, dense,
    /// node, interior, surface type, to_mesh, to_surface]`. `kind` is 1 for a plane face, 2 for a curved one with a proven
    /// `bound`, else 0 (and `bound` -1). `figure` is what the mesher says, `own` the largest distance of the surface from the
    /// plane of a triangle. `dense` is the largest one between points of the same parameters, `interior` inside of triangles,
    /// `node` at their corners. The last two are the distances from the surface to the triangles and back; -1 for more than
    /// 3000 triangles.
    pub fn collision_face_bounds(&self, h: usize, deflection: f64) -> Result<Vec<f64>> {
        called("collision_face_bounds", || {
            let own = private_copy(&self.shape(h)?.located(Location::default()))?;
            let (_, strips) = crate::meshes::collision_faces(&own, deflection)?;
            let mut out = Vec::new();
            for face in Explorer::find(&own, ShapeEnum::Face) {
                work::tick();
                let Some(face) = MeshedFace::of(&face)? else {
                    fail!("a face was not meshed");
                };
                out.extend(bounds_and_samples(
                    &face,
                    strips.contains(&face.face.tshape_addr()),
                )?);
            }
            Ok(out)
        })
    }
}

fn bounds_and_samples(face: &MeshedFace, strip: bool) -> Answer<[f64; 10]> {
    let (kind, bound) = match flat(face)? {
        Some(flat) => {
            let tolerance = occt_topo::brep::tool::tolerance_face(&face.face);
            (1.0, flat.normal + flat.inplane + tolerance)
        }
        None if strip => (2.0, face.mesh.read().deflection),
        None => match hold(face, crate::meshes::COLLISION_LIMIT)? {
            Some(proven) => (2.0, proven),
            None => (0.0, -1.0),
        },
    };
    let mesh = face.mesh.read();
    let told = mesh.deflection;
    let Some(surface) = face.surface.as_ref().filter(|_| mesh.has_uv_nodes()) else {
        return Ok([kind, told, 0.0, bound, 0.0, 0.0, 0.0, -1.0, -1.0, -1.0]);
    };
    let at = |(u, v): (f64, f64)| -> Answer<XYZ> { Ok(surface.d0(u, v)?.xyz()) };
    let (mut own, mut dense, mut inside, mut node) = (0.0_f64, 0.0_f64, 0.0_f64, 0.0_f64);
    for (p, uv) in mesh.nodes.iter().zip(&mesh.uv_nodes) {
        work::tick();
        node = node.max((at((uv.x(), uv.y()))? - p.xyz()).modulus());
    }
    let corners: Vec<[XYZ; 3]> = (mesh.triangles.iter())
        .map(|t| t.map(|n| mesh.nodes[n - 1].xyz()))
        .collect();
    let few = mesh.triangles.len() <= 3000;
    let (mut to_mesh, mut to_surface) = if few {
        (0.0_f64, 0.0_f64)
    } else {
        (-1.0, -1.0)
    };
    let distance = |p| {
        corners
            .iter()
            .map(|c| to_triangle(p, c))
            .fold(f64::INFINITY, f64::min)
    };
    // Straight in UV between adjacent trim points can leave an
    // oblique end cut. Sample the trim itself and the face inside it.
    let trim = if strip && few {
        for edge in Explorer::find(&face.face, ShapeEnum::Edge) {
            let edge = Edge::from_shape_unchecked(edge);
            let (curve, a, b) = tool::curve_transformed(&edge)?;
            if let Some(curve) = curve {
                for k in 0..=64 {
                    work::tick();
                    let p = curve.d0(a + (b - a) * f64::from(k) / 64.0)?;
                    to_mesh = to_mesh.max(distance(p.xyz()));
                }
            }
        }
        Some(FClass2d::new(&face.face, 1e-9)?)
    } else {
        None
    };
    for (t, c) in mesh.triangles.iter().zip(&corners) {
        work::tick();
        let uv = t.map(|n| (mesh.uv_nodes[n - 1].x(), mesh.uv_nodes[n - 1].y()));
        let normal = (c[1] - c[0]).crossed(c[2] - c[0]);
        let pair = |w: [f64; 3]| {
            let of = |x: [f64; 3]| w[0] * x[0] + w[1] * x[1] + w[2] * x[2];
            let on = c[0] * w[0] + c[1] * w[1] + c[2] * w[2];
            ((of(uv.map(|p| p.0)), of(uv.map(|p| p.1))), on)
        };
        for w in weights(7) {
            work::tick();
            let (place, on) = pair(w);
            let there = at(place)?;
            let apart = (there - on).modulus();
            dense = dense.max(apart);
            if w.iter().all(|&w| w > 1e-9) {
                inside = inside.max(apart);
            }
            if normal.modulus() > 1e-300 {
                own = own.max(((there - c[0]).dot(normal) / normal.modulus()).abs());
            }
        }
        for w in weights(5).filter(|_| few) {
            work::tick();
            let (place, on) = pair(w);
            let there = at(place)?;
            let state = match &trim {
                Some(c) => c.perform(&Pnt2d::new(place.0, place.1), true)?,
                None => State::In,
            };
            if state != State::Out {
                to_mesh = to_mesh.max(distance(there));
            }
            to_surface = to_surface.max(to_the_surface(surface, on, place)?);
        }
    }
    let of = f64::from(
        BRepAdaptorSurface::new(&face.face, true)?
            .get_type()
            .as_i32(),
    );
    Ok([
        kind, told, own, bound, dense, node, inside, of, to_mesh, to_surface,
    ])
}

/// How far `p` is from a triangle.
pub(crate) fn to_triangle(p: XYZ, c: &[XYZ; 3]) -> f64 {
    let normal = (c[1] - c[0]).crossed(c[2] - c[0]);
    let inside = (0..3).all(|k| (c[(k + 1) % 3] - c[k]).crossed(p - c[k]).dot(normal) >= 0.0);
    if inside && normal.modulus() > 1e-300 {
        return ((p - c[0]).dot(normal) / normal.modulus()).abs();
    }
    let side = |k: usize| {
        let along = c[(k + 1) % 3] - c[k];
        let size = along.square_modulus();
        let t = if size > 0.0 {
            ((p - c[k]).dot(along) / size).clamp(0.0, 1.0)
        } else {
            0.0
        };
        (c[k] + along * t - p).modulus()
    };
    side(0).min(side(1)).min(side(2))
}

/// The least distance of `p` from the surface that is seen on a search which begins at `place`. The true one is no larger.
fn to_the_surface(surface: &HSurface, p: XYZ, place: (f64, f64)) -> Answer<f64> {
    let (u0, u1, v0, v1) = surface.bounds();
    let (mut u, mut v) = place;
    let mut nearest = f64::INFINITY;
    for _ in 0..12 {
        let d = surface.d1(u, v)?;
        let (du, dv) = (d.d1u.xyz(), d.d1v.xyz());
        let rest = p - d.p.xyz();
        nearest = nearest.min(rest.modulus());
        let (uu, uv, vv) = (du.dot(du), du.dot(dv), dv.dot(dv));
        let det = uu * vv - uv * uv;
        if det.abs() <= 1e-300 {
            break;
        }
        u = (u + (vv * du.dot(rest) - uv * dv.dot(rest)) / det).clamp(u0, u1);
        v = (v + (uu * dv.dot(rest) - uv * du.dot(rest)) / det).clamp(v0, v1);
    }
    Ok(nearest)
}
