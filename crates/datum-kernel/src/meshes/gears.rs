//! Triangulation of ruled spur and bevel gear walls. The two end curves
//! already have a partition shared with the end caps.

use crate::mesh_bounds::{off_the_chords, untrimmed};
use crate::meshed::MeshedFace;
use occt_geom::{Curve, GeomCurve, GeomSurface, HCurve, Surface};
use occt_parallel::work;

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

/// A straight bevel flank has two cubic sections related by scaling
/// about the apex. All four pairs of poles must give the same apex.
fn apex(face: &MeshedFace) -> Option<[i64; 3]> {
    let Surface::BSpline(s) = &**untrimmed(face.surface.as_ref()?) else {
        return None;
    };
    if !ruled(face) || s.u_degree() != 3 || s.nb_u_poles() != 4 {
        return None;
    }
    let at = |i, j| s.pole(i, j).ok().map(|p| p.xyz());
    let first = at(1, 1)?;
    let last = at(1, 2)?;
    let scale = (at(4, 2)? - last).modulus() / (at(4, 1)? - first).modulus();
    if !scale.is_finite() || (scale - 1.0).abs() < 1e-8 {
        return None;
    }
    let centre = (last - first * scale) * (1.0 / (1.0 - scale));
    for i in 2..=4 {
        if ((at(i, 1)? - centre) * scale - (at(i, 2)? - centre)).modulus() > 1e-7 {
            return None;
        }
    }
    let (x, y, z) = centre.coord();
    Some([x, y, z].map(|v| (v * 1e5).round() as i64))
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

fn ruled(face: &MeshedFace) -> bool {
    matches!(face.surface.as_ref().map(|s|&**untrimmed(s)),Some(Surface::BSpline(s))
        if s.v_degree()==1 && s.nb_v_poles()==2 && matches!(s.u_degree(),1|3)
            && !s.is_u_rational() && !s.is_v_rational())
}

fn cone(face: &MeshedFace) -> bool {
    matches!(
        face.surface.as_ref().map(|s| &**untrimmed(s)),
        Some(Surface::Cone(_))
    )
}

pub(super) fn strips(faces: &[MeshedFace]) {
    let straight = repeated(faces.iter().filter_map(basis).filter_map(base_circle));
    let bevel = faces.iter().filter(|face| cone(face)).take(6).count() >= 6
        && repeated(faces.iter().filter_map(apex));
    if !straight && !bevel {
        return;
    }
    for face in faces {
        work::tick();
        if let Some(curve) = basis(face).filter(|_| straight) {
            strip(face, Some(curve));
        } else if bevel && (ruled(face) || cone(face)) {
            strip(face, None);
        }
    }
}

/// A ruled face with two end chains running in U and two generators.
/// Preserve every edge segment and replace only the interior triangles.
fn strip(face: &MeshedFace, curve: Option<&HCurve>) -> Option<()> {
    let sides = face.lines_of_edges();
    let mut mesh = face.mesh.write();
    if !mesh.has_uv_nodes() || sides.len() < 4 || mesh.triangles.len() <= sides.len() {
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
    if let Surface::Cone(cone) = &**untrimmed(face.surface.as_ref()?) {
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
        if turn > std::f64::consts::PI || miss > 1e-7 {
            return None;
        }
        let rim = crate::mesh_bounds::outline(face, &mesh).ok()??;
        let sag = radius * (1.0 - (0.5 * turn).cos());
        let off = sag + miss + rim + crate::mesh_bounds::tolerance(face);
        if !off.is_finite() || off > super::COLLISION_LIMIT {
            return None;
        }
        mesh.triangles = triangles;
        mesh.deflection = off;
        mesh.remove_normals();
        return Some(());
    }
    if let Some(curve) = curve {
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
        if off + miss > super::COLLISION_LIMIT {
            return None;
        }
        mesh.triangles = triangles;
        mesh.deflection = off + miss;
        mesh.remove_normals();
    } else {
        let original = mesh.clone();
        mesh.triangles = triangles;
        mesh.remove_normals();
        drop(mesh);
        let bound = super::hold(face, super::COLLISION_LIMIT).ok().flatten();
        let mut mesh = face.mesh.write();
        match bound {
            Some(off)
                if off <= super::COLLISION_LIMIT
                    && mesh.triangles.len() < original.triangles.len() =>
            {
                mesh.deflection = off
            }
            _ => *mesh = original,
        }
    }
    Some(())
}
