//! Triangulation of ruled spur and bevel gear walls. The two end curves
//! already have a partition shared with the end caps.

use crate::mesh_bounds::bevel::{apex, flank, ruled};
use crate::mesh_bounds::{off_the_chords, untrimmed};
use crate::meshed::MeshedFace;
use occt_geom::{Curve, GeomCurve, GeomSurface, HCurve, HSurface, Surface};
use occt_mesh::{EdgeData, ModelData};
use occt_parallel::work;
use occt_topo::brep::tool;
use occt_topo::{Explorer, Orientation, ShapeEnum};
use std::collections::BTreeSet;

fn basis(face: &MeshedFace) -> Option<&HCurve> {
    let Surface::LinearExtrusion(s) = &**untrimmed(face.surface.as_ref()?) else {
        return None;
    };
    let mut c = s.basis_curve();
    while let Curve::Trimmed(t) = &**c {
        work::tick();
        c = t.basis_curve();
    }
    matches!(&**c, Curve::Bezier(b) if b.degree()==3 && !b.is_rational()).then_some(c)
}

/// Recover the base circle in the frame of the finished part. If the
/// tangent turns by t from u to v, the two ends of an involute are
/// O + B u + s n(u) and O + B v + (s − Bt) n(v), with n a quarter turn.
fn base_circle(c: &HCurve) -> Option<[i64; 4]> {
    let Curve::Bezier(b) = &**c else {
        return None;
    };
    let &[p, a, d, q] = b.poles() else {
        return None;
    };
    let (p, q) = (p.xyz(), q.xyz());
    let (u, v) = (a.xyz() - p, q - d.xyz());
    let (l, r) = (u.modulus(), v.modulus());
    if l <= 0.0 || r <= 0.0 {
        return None;
    }
    let (u, v) = (u * (1.0 / l), v * (1.0 / r));
    let axis = u.crossed(v);
    let sine = axis.modulus();
    if sine < 1e-4 {
        return None;
    }
    let cosine = u.dot(v);
    let t = sine.atan2(cosine);
    let normal = axis.crossed(u) * (1.0 / sine);
    let (x, y) = ((q - p).dot(u), (q - p).dot(normal));
    let a = cosine - 1.0;
    let det = a * a + sine * (sine - t);
    let base = (a * x + sine * y) / det;
    let along = (a * y - (sine - t) * x) / det + base * t;
    let (x, y, z) = (p - u * base - normal * along).coord();
    if base.abs() < 1e-6 || ![x, y, z, base].iter().all(|v| v.is_finite()) {
        return None;
    }
    Some([x, y, z, base.abs()].map(|v| (v * 1e5).round() as i64))
}

/// The chord and boundary checks apply independently to every face.
fn repeated<const N: usize>(items: impl Iterator<Item = [i64; N]>) -> bool {
    let mut groups = std::collections::BTreeMap::new();
    for item in items {
        let count = groups.entry(item).or_insert(0_u8);
        *count += 1;
        if *count >= 6 {
            return true;
        }
    }
    false
}

fn cone(surface: &HSurface) -> bool {
    matches!(&**untrimmed(surface), Surface::Cone(_))
}

fn bevel<'a>(surfaces: impl Iterator<Item = &'a HSurface> + Clone) -> bool {
    surfaces.clone().filter(|s| cone(s)).take(6).count() >= 6 && repeated(surfaces.filter_map(apex))
}

/// Where a plane cuts a ruled bevel wall, the same chords bound the end
/// face and the strip. Reserve a third of the deflection for an end
/// chord, including edge tolerance. Return the walls to certify.
pub(super) fn bevel_edges(model: &mut ModelData, deflection: f64) -> BTreeSet<usize> {
    let mut changed = BTreeSet::new();
    let surfaces: Vec<_> = model
        .faces
        .iter()
        .map(|f| tool::surface(&f.face).0)
        .collect();
    if !bevel(surfaces.iter().flatten()) {
        return changed;
    }
    for edge in &mut model.edges {
        work::tick();
        let [a, b] = &edge.pcurves[..] else { continue };
        let wall = [(a.face_idx, b.face_idx), (b.face_idx, a.face_idx)]
            .into_iter()
            .find(|&(wall, end)| {
                surfaces[wall].as_ref().is_some_and(ruled)
                    && surfaces[end]
                        .as_ref()
                        .is_some_and(|s| matches!(&**untrimmed(s), Surface::Plane(_)))
            });
        if let Some((wall, _)) = wall {
            if combine_chords(edge, deflection).is_some() {
                changed.insert(model.faces[wall].face.tshape_addr());
            }
        }
    }
    changed
}

fn combine_chords(edge: &mut EdgeData, deflection: f64) -> Option<()> {
    let n = edge.curve.len();
    if !(3..=64).contains(&n)
        || edge.status != 0
        || edge.degenerated
        || !edge.same_range
        || !edge.same_param
        || edge.curve.points.len() != n
        || edge
            .pcurves
            .iter()
            .any(|c| c.len() != n || c.points.len() != n || c.indices.len() != n)
        || Explorer::find(&edge.edge, ShapeEnum::Vertex)
            .any(|v| v.orientation() == Orientation::Internal)
    {
        return None;
    }
    let (curve, first, last) = tool::curve_transformed(&edge.edge).ok()?;
    let curve = curve?;
    let limit = deflection.min(edge.deflection) / 3.0 - tool::tolerance_edge(&edge.edge);
    let params = &edge.curve.parameters;
    if params[0] != first || params[n - 1] != last {
        return None;
    }
    let mut drop = Vec::new();
    let mut start = 0;
    for end in 2..n {
        work::tick();
        let pair = [start, end];
        let places = pair.map(|i| params[i]);
        let corners = pair.map(|i| edge.curve.points[i].xyz());
        let off = off_the_chords(&curve, &places, &corners).ok()??;
        if off <= limit {
            drop.push(end - 1);
        } else {
            start = end - 1;
        }
    }
    if drop.is_empty() {
        return None;
    }
    for i in drop.into_iter().rev() {
        edge.curve.remove_point(i);
        for c in &mut edge.pcurves {
            c.remove_point(i);
        }
    }
    Some(())
}

pub(super) fn strips(faces: &[MeshedFace], collision: bool) -> BTreeSet<usize> {
    let mut proven = BTreeSet::new();
    let straight = repeated(faces.iter().filter_map(basis).filter_map(base_circle));
    let bevel = bevel(faces.iter().filter_map(|f| f.surface.as_ref()));
    if !straight && !bevel {
        return proven;
    }
    for face in faces {
        work::tick();
        let curve = basis(face).filter(|_| straight);
        if (curve.is_some()
            || (bevel && face.surface.as_ref().is_some_and(|s| ruled(s) || cone(s))))
            && strip(face, curve, collision).is_some()
        {
            proven.insert(face.face.tshape_addr());
        }
    }
    proven
}

/// A ruled face with two end chains running in U and two generators.
/// Preserve every edge segment and replace only the interior triangles.
fn strip(face: &MeshedFace, curve: Option<&HCurve>, collision: bool) -> Option<()> {
    let sides = face.lines_of_edges();
    let mut mesh = face.mesh.write();
    if !mesh.has_uv_nodes()
        || sides.len() < 4
        || (mesh.triangles.len() <= sides.len()
            && !(collision && face.surface.as_ref().is_some_and(cone)))
    {
        return None;
    }
    let mut ids: Vec<_> = sides.iter().flat_map(|&(a, b)| [a, b]).collect();
    ids.sort_unstable();
    ids.dedup();
    if ids.len() != sides.len()
        || ids.first().copied()? == 0
        || ids.last().copied()? > mesh.uv_nodes.len().min(mesh.nodes.len())
    {
        return None;
    }
    let uv = |i: usize| mesh.uv_nodes[i - 1];
    let u = |i| uv(i).x();
    let v = |i| uv(i).y();
    ids.sort_by(|&a, &b| v(a).total_cmp(&v(b)));
    let split = ids
        .array_windows()
        .enumerate()
        .max_by(|(_, &[a, b]), (_, &[c, d])| (v(b) - v(a)).total_cmp(&(v(d) - v(c))))?
        .0
        + 1;
    let (low, high) = ids.split_at_mut(split);
    let border = |a: usize, b: usize| sides.binary_search(&(a.min(b), a.max(b))).is_ok();
    for row in [&mut *low, &mut *high] {
        row.sort_by(|&a, &b| u(a).total_cmp(&u(b)));
        if row.len() < 2
            || !row
                .array_windows()
                .all(|&[a, b]| border(a, b) && u(b) > u(a))
        {
            return None;
        }
    }
    for (a, b) in [(low[0], high[0]), (*low.last()?, *high.last()?)] {
        if !border(a, b) || (u(a) - u(b)).abs() > 1e-8 {
            return None;
        }
    }
    let (mut i, mut j) = (0, 0);
    let mut triangles = Vec::with_capacity(sides.len() - 2);
    for _ in 2..sides.len() {
        let (a, b) = (low[i], high[j]);
        let step = match (low.get(i + 1), high.get(j + 1)) {
            (Some(&x), Some(&y)) => (u(x) - u(b)).abs() <= (u(y) - u(a)).abs(),
            (Some(_), None) => true,
            (None, Some(_)) => false,
            _ => return None,
        };
        let third = if step {
            i += 1;
            low[i]
        } else {
            j += 1;
            high[j]
        };
        if (u(third) - u(a)) * (v(b) - v(a)) <= (v(third) - v(a)) * (u(b) - u(a)) {
            return None;
        }
        triangles.push([a, third, b]);
    }
    let bound = if let Surface::Cone(cone) = &**untrimmed(face.surface.as_ref()?) {
        // For constant V at both ends, equally spaced or not, each
        // pair of matched angles bounds a planar trapezoid between
        // two generators. The largest sagitta is at the wider end.
        if low.len() != high.len() {
            return None;
        }
        let surface = face.surface.as_ref()?;
        let mut radius = 0.0_f64;
        let mut miss = 0.0_f64;
        for row in [&*low, &*high] {
            let height = v(row[0]);
            radius = radius.max((cone.ref_radius() + height * cone.semi_angle().sin()).abs());
            for (&i, &j) in row.iter().zip(low.iter()) {
                let p = surface.d0(u(j), height).ok()?;
                miss = miss.max(p.distance(&mesh.nodes[i - 1]));
            }
        }
        let turn = low
            .array_windows()
            .map(|&[a, b]| u(b) - u(a))
            .fold(0.0, f64::max);
        if turn <= std::f64::consts::PI && miss <= 1e-7 {
            let rim = crate::mesh_bounds::outline(face, &mesh).ok()??;
            let sag = crate::mesh_bounds::sagitta(radius, turn);
            sag + miss + rim + crate::mesh_bounds::tolerance(face)
        } else if collision {
            let lo = u(low[0]).min(u(high[0]));
            let hi = u(*low.last()?).max(u(*high.last()?));
            crate::mesh_bounds::bevel::cone(face, &mesh, &triangles, lo, hi)?
        } else {
            return None;
        }
    } else if let Some(curve) = curve {
        let surface = face.surface.as_ref()?;
        let mut miss = 0.0_f64;
        for row in [&*low, &*high] {
            for &i in row {
                if (v(i) - v(row[0])).abs() > 1e-9 {
                    return None;
                }
                let p = surface.d0(u(i), v(row[0])).ok()?;
                miss = miss.max(p.distance(&mesh.nodes[i - 1]));
            }
        }
        // A matched strip interpolates the end chords along a line.
        // For unmatched rows, both the triangle and the arc are within
        // the chord bound for the full U interval of that triangle.
        let mut off = 0.0_f64;
        for t in &triangles {
            let mut params = t.map(u);
            params.sort_by(f64::total_cmp);
            let range = [params[0], params[2]];
            let points = [
                curve.d0(range[0]).ok()?.xyz(),
                curve.d0(range[1]).ok()?.xyz(),
            ];
            let error = off_the_chords(curve, &range, &points).ok()??;
            let aligned = params[0] == params[1] || params[1] == params[2];
            off = off.max(if aligned { error } else { 2.0 * error });
        }
        off + miss
    } else if let Some(off) = collision
        .then(|| flank(face, &mesh, &triangles))
        .flatten()
        .filter(|&off| off <= super::COLLISION_LIMIT)
    {
        off
    } else {
        let original = mesh.clone();
        mesh.triangles = triangles;
        mesh.remove_normals();
        drop(mesh);
        let flat = collision
            .then(|| crate::mesh_bounds::flat(face).ok().flatten())
            .flatten();
        let bound = match flat {
            Some(f) => Some(f.normal + f.inplane + crate::mesh_bounds::tolerance(face)),
            None => super::hold(face, super::COLLISION_LIMIT).ok().flatten(),
        };
        let mut mesh = face.mesh.write();
        match bound {
            Some(off)
                if off <= super::COLLISION_LIMIT
                    && mesh.triangles.len() < original.triangles.len() =>
            {
                mesh.deflection = off;
                return Some(());
            }
            _ => {
                *mesh = original;
                return None;
            }
        }
    };
    if !bound.is_finite() || bound > super::COLLISION_LIMIT {
        return None;
    }
    mesh.triangles = triangles;
    mesh.deflection = bound;
    mesh.remove_normals();
    Some(())
}
