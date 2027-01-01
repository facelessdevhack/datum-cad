//! The collision mesh's PROVEN deviation bound on curved faces (`curved_face_bound` in the
//! shim): on a sweep's ruled B-spline walls and on a cone it is never below the surface's
//! real distance from its triangles (sampled both ways), it falls with the mesh's size, and
//! the finer retry holds a cone to the acceptance bound; a face it cannot bound (a surface of
//! extrusion) keeps BRepMesh's own figure.

use datum_core::geom::{lower, Handle};
use datum_core::pipeline::compile;
use datum_occt::OcctBackend;

fn build(body: &str) -> (OcctBackend, Handle) {
    let src =
        format!("fn main() {{ process fdm; emit part(); }}\nfn part() -> Solid {{\n{body}\n}}");
    let result = compile(&src);
    assert!(result.accepted(), "{body}\n{:#?}", result.diagnostics);
    let mut b = OcctBackend::new();
    b.set_geom_cache_dir(None);
    let h = lower(result.design.as_ref().expect("design"), &mut b)
        .unwrap_or_else(|e| panic!("{body}\n{e:#?}"));
    (b, h)
}

/// A climbing S like the user's ramp, sampled every 3 mm.
fn ramp_path() -> String {
    let n = 100;
    let pts: Vec<String> = (0..=n)
        .map(|i| {
            let t = i as f64 / n as f64;
            let s = t * t * t * (10.0 - 15.0 * t + 6.0 * t * t);
            format!("({:.9}mm, {:.9}mm, {:.9}mm)", 300.0 * t, 60.0 * s, 45.0 * s)
        })
        .collect();
    format!("point_path([{}], (0, 0, 1))", pts.join(", "))
}

/// Per face: `[kind, figure, own, bound, dense, node, interior, surface type, to_mesh,
/// to_surface]` (`OcctBackend::collision_face_bounds`).
fn report(b: &OcctBackend, h: Handle, deflection: f64) -> Vec<[f64; 10]> {
    b.collision_face_bounds(h, deflection).expect("face bounds")
}

const KIND_NONE: f64 = 0.0;
const KIND_CURVED: f64 = 2.0;
const CONE: f64 = 2.0; // GeomAbs_Cone
const BSPLINE: f64 = 6.0; // GeomAbs_BSplineSurface
const EXTRUSION: f64 = 8.0; // GeomAbs_SurfaceOfExtrusion
const LIMIT: f64 = 0.0125; // datum_core::collide::MAX_MESH_DEVIATION_MM

/// The proven bound of a face is never below its real distance from its triangles, sampled
/// both ways (surface points to the face's triangles, triangle points to the surface), nor
/// below the surface's distance from the triangles' planes; returns the larger sampled
/// distance (-1: not sampled).
fn assert_sound(what: &str, f: &[f64; 10]) -> f64 {
    let [_, _, own, bound, _, _, _, _, to_mesh, to_surface] = *f;
    assert!(
        bound >= own,
        "{what}: bound {bound} below the plane distance {own}"
    );
    assert!(
        bound >= to_mesh,
        "{what}: bound {bound} below surface -> mesh {to_mesh}"
    );
    assert!(
        bound >= to_surface,
        "{what}: bound {bound} below mesh -> surface {to_surface}"
    );
    to_mesh.max(to_surface)
}

#[test]
fn a_ruled_sweep_wall_is_bounded_above_its_real_distance_both_ways() {
    // A channel swept along a climbing S: every wall a ruled B-spline (degree 1 across, high
    // along the path) whose parameter slides along the path between the mesh nodes.
    let path = ramp_path();
    let (b, h) = build(&format!(
        "let p = {path};\nreturn sweep(polygon_profile([(-30mm, -10mm), (30mm, -10mm), (30mm, 30mm), (22mm, 30mm), (22mm, 0mm), (-22mm, 0mm), (-22mm, 30mm), (-30mm, 30mm)]), p);"
    ));
    let mut worst = Vec::new();
    for d in [0.005, 0.00125] {
        let walls: Vec<_> = report(&b, h, d)
            .into_iter()
            .filter(|f| f[7] == BSPLINE)
            .collect();
        assert!(walls.len() >= 8, "{d}: {} walls", walls.len());
        let mut sampled = 0;
        for (i, f) in walls.iter().enumerate() {
            assert_eq!(
                f[0], KIND_CURVED,
                "{d}: wall {i} has no proven bound: {f:?}"
            );
            let real = assert_sound(&format!("{d}: wall {i}"), f);
            if real >= 0.0 {
                sampled += 1;
                // Tight to within an order of magnitude of the real distance.
                assert!(f[3] <= 25.0 * real.max(1e-4), "{d}: wall {i} loose: {f:?}");
            }
        }
        assert!(sampled >= 4, "{d}: {sampled} walls sampled");
        worst.push(walls.iter().map(|f| f[3]).fold(0.0, f64::max));
    }
    // A finer mesh, a smaller bound: it falls with the triangles' size.
    assert!(worst[1] < 0.5 * worst[0], "{worst:?}");
}

#[test]
fn a_cone_is_bounded_in_closed_form_and_held_to_the_limit_by_the_finer_mesh() {
    let (b, h) = build("return cone(10mm, 30mm, 20mm, datum_z());");
    for d in [0.005, 0.00125] {
        let cones: Vec<_> = report(&b, h, d)
            .into_iter()
            .filter(|f| f[7] == CONE)
            .collect();
        assert_eq!(cones.len(), 1, "{d}");
        let f = &cones[0];
        assert_eq!(f[0], KIND_CURVED, "{d}: {f:?}");
        assert_sound(&format!("cone at {d}"), f);
        if d < 0.004 {
            // The finer retry holds the cone's interior to its deflection too
            // (`EnableControlSurfaceDeflectionAllSurfaces`): within the acceptance bound.
            assert!(f[3] <= LIMIT, "{f:?}");
        }
    }
}

#[test]
fn a_cone_on_a_swept_wall_passes_the_first_mesh() {
    // OCCT 7.9.2 leaves the cone at 0.01846 mm without interior control.
    // Retrying the whole wall then takes 23,058 triangles instead of 6,056.
    let (b, h) = build(
        "let p = point_path([(0mm, 0mm, 0mm), (20mm, 0mm, 0mm),
            (30mm, 5mm, 1mm), (40mm, 10mm, 2mm)], (0,0,1));
         let wall = sweep(polygon_profile([(-2mm,-3mm), (2mm,-3mm),
            (2mm,3mm), (-2mm,3mm)]), p);
         return fuse(wall, move(cone(28mm,16mm,6mm,datum_z()),10mm,0mm,-8mm));",
    );
    let faces = report(&b, h, 0.005);
    let cone = faces.iter().find(|f| f[7] == CONE).expect("cone");
    assert!(cone[1].max(cone[2]) <= LIMIT, "{cone:?}");
}

#[test]
fn a_surface_the_bound_cannot_take_keeps_brepmesh_figure() {
    // An elliptic wall is a surface of linear extrusion: no proven bound, so the collision
    // mesh keeps BRepMesh's own figure (and with it the refusal above the limit).
    let (b, h) = build("return extrude(ellipse_profile(40mm, 15mm), 10mm, datum_z());");
    let r = report(&b, h, 0.005);
    let walls: Vec<_> = r.iter().filter(|f| f[7] == EXTRUSION).collect();
    assert_eq!(walls.len(), 1, "{r:?}");
    assert_eq!(walls[0][0], KIND_NONE, "{:?}", walls[0]);
    assert_eq!(walls[0][3], -1.0, "{:?}", walls[0]);
}

#[test]
fn transition_to_a_level_turn_keeps_the_collision_mesh() {
    use datum_core::geom::GeometryBackend;
    // At 0.00125 mm OCCT leaves a handful of long diagonals above the
    // collision limit. The finer mesh must work without changing the limit.
    let (mut b, h) = build(
        "let p = segment_path((0mm, 0mm, 0mm), 0deg, [
            path_line(105mm), path_turn(79mm, -77deg, 10mm), path_line(6mm)]);
        return sweep(polygon_profile([(-5mm,-23mm), (52mm,-23mm),
            (52mm,22mm), (-5mm,22mm)]), p);",
    );
    let m = b.collision_mesh(h).expect("a bounded swept wall");
    assert!(m.mesh.deviation <= LIMIT, "{}", m.mesh.deviation);
}

// Value: protects=the walls of a sweep are bounded at every deflection, so that the body has a collision mesh;
// fails_when=the net of a wall is cut at no knot at all, which the kernel takes for a mistake (without a mesh
// the kernel cuts and measures the body each time: a machine with two such ramps took twice as long);
// why_new=every other sweep here is cut both ways; seam=OcctBackend::collision_face_bounds; no_claim=how
// close the bound is
#[test]
fn a_wall_of_one_patch_is_bounded() {
    let (b, h) = build(
        "let line = point_path(concat([(2mm * i, 0mm, 0mm) for i in 0..20], [(40mm + 75mm * sin(i * 1.5deg), \
         75mm - 75mm * cos(i * 1.5deg), 0.03mm * i * i) for i in 0..50]), (0, 0, 1));\n\
         return sweep(polygon_profile([(-24mm, 0mm), (-23mm, 0mm), (-23mm, 1mm), (-24mm, 1mm)]), line);",
    );
    for deflection in [0.005, 0.00125] {
        assert!(report(&b, h, deflection).iter().all(|f| f[3] >= 0.0));
    }
}

#[test]
fn locally_refined_sweep_is_closed_and_wound_consistently() {
    use datum_core::geom::GeometryBackend;
    use std::collections::BTreeMap;
    // On OCCT 7.9.2 the first meshing leaves >60 bad triangles on a wall,
    // requiring three rounds of local splits to reach 0.01 mm.
    let (mut b, h) = build(
        "let p = point_path([(0mm, 0mm, 0mm), (100mm, 0mm, 0mm),
            (180mm, 35mm, 60mm), (240mm, 115mm, 130mm),
            (300mm, 140mm, 130mm), (400mm, 140mm, 130mm)], (0,0,1));
         return sweep(polygon_profile([(-5mm,-23mm), (52mm,-23mm),
            (52mm,-20mm), (-5mm,-20mm)]), p);",
    );
    let mesh = b.triangulate(h, 0.01).expect("default print deflection");
    // Match the exact node positions across face boundaries. Every edge
    // must have exactly two incident triangles, one in each direction.
    let mut edges = BTreeMap::new();
    for tri in &mesh.tris {
        let v = tri.map(|i| mesh.positions[i as usize].map(f64::to_bits));
        for (a, b) in [(0, 1), (1, 2), (2, 0)] {
            let (x, y) = (v[a], v[b]);
            edges.entry((x.min(y), x.max(y))).or_insert([0, 0])[usize::from(x < y)] += 1;
        }
    }
    assert!(!edges.is_empty());
    assert!(edges.values().all(|e| *e == [1, 1]));
}

/// The STEP file of `h` with the curve of every spline edge pushed aside by `by` (mm, along z) between its ends: as a
/// CAD program writes a body whose edges it knows less well than its faces.
fn with_loose_edges(b: &mut OcctBackend, h: Handle, by: f64) -> std::path::PathBuf {
    use datum_core::geom::GeometryBackend;
    let dir = tempfile::tempdir().expect("a folder").keep();
    let path = dir.join("loose.step");
    b.write_step(h, &path).expect("STEP");
    let text = std::fs::read_to_string(&path).expect("the file");
    let mut moved = std::collections::BTreeSet::new();
    for line in text
        .split(";\n")
        .filter(|l| l.contains("= B_SPLINE_CURVE_WITH_KNOTS"))
    {
        let poles = line.split('(').nth(2).and_then(|p| p.split(')').next());
        let poles: Vec<&str> = poles.expect("poles").split(',').map(str::trim).collect();
        moved.extend(poles[1..poles.len() - 1].iter().map(|p| p.to_string()));
    }
    assert!(!moved.is_empty());
    let out: Vec<String> = (text.split(";\n"))
        .map(|line| {
            let name = line.split(' ').next().unwrap_or("");
            if !moved.contains(name.trim()) {
                return line.to_string();
            }
            let (head, z) = line.rsplit_once(',').expect("a point");
            let z = z.trim().trim_end_matches(')');
            let z: f64 = z.parse().unwrap_or_else(|_| panic!("a number: {line}"));
            format!("{head},{:.12}))", z + by)
        })
        .collect();
    std::fs::write(&path, out.join(";\n")).expect("written");
    path
}

#[test]
fn a_body_with_loose_edges_has_a_collision_mesh() {
    use datum_core::geom::GeometryBackend;
    let (mut b, h) = build(
        "let p = segment_path((0mm, 0mm, 0mm), 0deg, [
            path_line(105mm), path_turn(79mm, -77deg, 10mm), path_line(6mm)]);
        return sweep(polygon_profile([(-5mm,-23mm), (52mm,-23mm),
            (52mm,22mm), (-5mm,22mm)]), p);",
    );
    let exact = b.collision_mesh(h).expect("a mesh");
    let path = with_loose_edges(&mut b, h, 0.007);
    let (loose, _) = b.import_step(&path).expect("imported");
    std::fs::remove_dir_all(path.parent().expect("its folder")).expect("removed");
    let mesh = b
        .collision_mesh(loose)
        .expect("a mesh of the loose body, too");
    assert!(mesh.mesh.deviation <= LIMIT, "{}", mesh.mesh.deviation);
    // (Its edges are 0.007 mm beside the faces at the corners of the triangles.)
    assert!(mesh.mesh.deviation >= 0.007, "{}", mesh.mesh.deviation);
    let (few, many) = (exact.mesh.triangle_count(), mesh.mesh.triangle_count());
    assert!(many < 4 * few, "{few} -> {many}");
    for f in report(&b, loose, 0.005)
        .iter()
        .filter(|f| f[0] == KIND_CURVED)
    {
        assert_sound("loose", f);
        // No more triangles than the distances are looked at for.
        assert!(f[8] >= 0.0, "{f:?}");
    }
}

#[test]
fn the_strip_bound_covers_both_ways_on_each_bevel_wall() {
    // Plane sections of the tip cone are elliptic at 30 degrees
    // and hyperbolic at 45 degrees. Both cut the flanks obliquely.
    for angle in [30, 45] {
        let (b, h) = build(&format!(
            "return bevel_gear(1mm, 18, 20deg, 4mm, {angle}deg, 0.1mm);"
        ));
        let mut tips_and_roots = 0;
        let mut flanks = 0;
        for face in report(&b, h, 0.005) {
            if face[7] == CONE {
                tips_and_roots += 1;
            } else if face[7] == BSPLINE && face[0] != 1.0 {
                flanks += 1;
            } else {
                continue;
            }
            assert_eq!(face[0], KIND_CURVED, "{face:?}");
            assert!(face[3] <= LIMIT, "{angle}° {face:?}");
            assert!(assert_sound("bevel", &face) >= 0.0);
        }
        assert_eq!(tips_and_roots, 2 * 18);
        assert!(flanks >= 2 * 18);
    }
}
