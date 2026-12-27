//! `datum inspect` on an STL holding SEVERAL bodies: each closed surface, and what else hangs
//! together by its corners, is its own body — a cavity shell inside one is part of it, a
//! zero-area facet none — ordered by its lowest corner, measured on its own, and `--body N`
//! selects it. Where nobody knows what a body holds, no number of it is told. Requires the default `occt` feature.

use std::path::{Path, PathBuf};
use std::process::Command;

fn unique_tmp(stem: &str) -> PathBuf {
    let dir = std::env::temp_dir().join(format!(
        "datum_cli_inspect_stl_bodies_{stem}_{}",
        std::process::id()
    ));
    let _ = std::fs::remove_dir_all(&dir);
    std::fs::create_dir_all(&dir).expect("scratch dir");
    dir
}

fn run(args: &[&str]) -> (Option<i32>, String, String) {
    let out = Command::new(env!("CARGO_BIN_EXE_datum"))
        .args(args)
        .env("DATUM_GEOM_CACHE", "off")
        .output()
        .expect("run datum");
    (
        out.status.code(),
        String::from_utf8_lossy(&out.stdout).into_owned(),
        String::from_utf8_lossy(&out.stderr).into_owned(),
    )
}

/// The ASCII STL facets of the box `o .. o + s` (two triangles per side, wound outward).
fn box_facets(o: [f64; 3], s: [f64; 3]) -> String {
    let p = |dx: f64, dy: f64, dz: f64| [o[0] + dx * s[0], o[1] + dy * s[1], o[2] + dz * s[2]];
    let sides = [
        [p(0., 0., 0.), p(0., 1., 0.), p(1., 1., 0.), p(1., 0., 0.)],
        [p(0., 0., 0.), p(1., 0., 0.), p(1., 0., 1.), p(0., 0., 1.)],
        [p(0., 1., 0.), p(0., 1., 1.), p(1., 1., 1.), p(1., 1., 0.)],
        [p(0., 0., 0.), p(0., 0., 1.), p(0., 1., 1.), p(0., 1., 0.)],
        [p(1., 0., 0.), p(1., 1., 0.), p(1., 1., 1.), p(1., 0., 1.)],
        [p(0., 0., 1.), p(1., 0., 1.), p(1., 1., 1.), p(0., 1., 1.)],
    ];
    let mut s = String::new();
    for c in sides {
        for tri in [[c[0], c[1], c[2]], [c[0], c[2], c[3]]] {
            s.push_str("facet normal 0 0 0\n outer loop\n");
            for v in tri {
                s.push_str(&format!("  vertex {} {} {}\n", v[0], v[1], v[2]));
            }
            s.push_str(" endloop\nendfacet\n");
        }
    }
    s
}

fn body_block<'a>(out: &'a str, header: &str) -> &'a str {
    let i = out
        .find(header)
        .unwrap_or_else(|| panic!("no `{header}` in:\n{out}"));
    let rest = &out[i..];
    match rest[1..].find("\nbody ") {
        Some(j) => &rest[..j + 1],
        None => rest,
    }
}

// Value: protects=an STL of two disconnected meshes is two bodies (each its own volume,
// centroid and box; the one with the lowest corner first, whatever the file order) and
// `--body 2` reports only the second; fails_when=the STL path treats the whole triangle
// model as ONE body (combined centroid and bounds, `--body 2` exit 2) or orders the bodies by
// file order; why_new=no test inspected a multi-body STL; seam=none; no_claim=meshes touching
// at a corner only (one body by the corner rule), binary STL (datum-core unit-tests it).
#[test]
fn an_stl_of_two_meshes_is_two_bodies_and_body_2_selects_the_second() {
    let dir = unique_tmp("boxes");
    let stl = dir.join("pair.stl");
    // The FAR box first in the file: the order is still the lowest corner's.
    std::fs::write(
        &stl,
        format!(
            "solid pair\n{}{}endsolid pair\n",
            box_facets([50.0, 0.0, 0.0], [4.0, 4.0, 4.0]),
            box_facets([0.0, 0.0, 0.0], [10.0, 20.0, 30.0]),
        ),
    )
    .expect("write STL");
    let path = stl.to_str().expect("utf-8");
    let (code, out, err) = run(&["inspect", path]);
    assert_eq!(code, Some(0), "stdout:\n{out}\nstderr:\n{err}");
    assert!(out.contains(": 2 bodies (STL)\n"), "{out}");
    let one = body_block(&out, "body 1: pair\n");
    assert!(
        one.contains(
            "  volume 6000.0000 mm³   area 2200.0000 mm²   centroid (5.0000, 10.0000, 15.0000)\n"
        ),
        "{one}"
    );
    assert!(
        one.contains("box x 0.0000..10.0000  y 0.0000..20.0000  z 0.0000..30.0000"),
        "{one}"
    );
    let two = body_block(&out, "body 2: pair #2\n");
    assert!(
        two.contains(
            "  volume 64.0000 mm³   area 96.0000 mm²   centroid (52.0000, 2.0000, 2.0000)\n"
        ),
        "{two}"
    );
    assert!(
        two.contains("box x 50.0000..54.0000  y 0.0000..4.0000  z 0.0000..4.0000"),
        "{two}"
    );

    let (code, out, err) = run(&["inspect", path, "--body", "2", "--ray", "0,2,2:1,0,0"]);
    assert_eq!(code, Some(0), "stdout:\n{out}\nstderr:\n{err}");
    assert!(
        out.contains(": 2 bodies (STL)\n") && out.contains("body 2: pair #2\n"),
        "{out}"
    );
    assert!(
        !out.contains("body 1:") && !out.contains("6000.0000"),
        "{out}"
    );
    assert!(out.contains("centroid (52.0000, 2.0000, 2.0000)"), "{out}");
    // `--body 3` names the two bodies there are.
    let (code, _, err) = run(&["inspect", path, "--body", "3"]);
    assert_eq!(code, Some(2), "{err}");
    assert!(err.contains("has 2 bodies"), "{err}");
}

// Value: protects=the checked-in `artifacts/gear_pair.stl` (two meshed gears) reads as its two
// gears — the small one at the origin first, the large one at x = 48 second — and `--body 2`
// is the large gear alone; fails_when=the STL is measured as one combined body (centroid
// x 37.3970, `--body 2` exit 2); why_new=the review repro, on the real file; seam=none;
// no_claim=the gears' tooth geometry.
#[test]
fn the_gear_pair_stl_is_its_two_gears() {
    let gear_pair = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../artifacts/gear_pair.stl");
    let path = gear_pair.to_str().expect("utf-8");
    let (code, out, err) = run(&["inspect", path]);
    assert_eq!(code, Some(0), "stdout:\n{out}\nstderr:\n{err}");
    assert!(out.contains(": 2 bodies (STL)\n"), "{out}");
    let one = body_block(&out, "body 1: gear_pair\n");
    assert!(one.contains("centroid (0.0000, 0.0000, 3.0000)"), "{one}");
    assert!(one.contains("box x -18.7886..19.0000"), "{one}");
    let two = body_block(&out, "body 2: gear_pair #2\n");
    assert!(two.contains("centroid (48.0000, 0.0000, 3.0000)"), "{two}");
    assert!(two.contains("box x 15.1027..81.0000"), "{two}");

    let (code, out, err) = run(&["inspect", path, "--body", "2"]);
    assert_eq!(code, Some(0), "stdout:\n{out}\nstderr:\n{err}");
    assert!(
        out.contains("body 2: gear_pair #2\n") && !out.contains("body 1:"),
        "{out}"
    );
    assert!(out.contains("centroid (48.0000, 0.0000, 3.0000)"), "{out}");
}

/// The ASCII STL facets of the box `o .. o + s` wound INWARD (a cavity's shell).
fn cavity_facets(o: [f64; 3], s: [f64; 3]) -> String {
    let mut out = String::new();
    let mut corners: Vec<&str> = Vec::new();
    let outward = box_facets(o, s);
    for line in outward.lines() {
        if line.trim_start().starts_with("vertex") {
            corners.push(line);
            if corners.len() == 3 {
                for c in [corners[0], corners[2], corners[1]] {
                    out.push_str(c);
                    out.push('\n');
                }
                corners.clear();
            }
        } else {
            out.push_str(line);
            out.push('\n');
        }
    }
    out
}

// Value: protects=a 10 mm cube with a 4 mm internal cavity (an inward shell, written FIRST)
// is ONE body of 936 mm³ whose void is not material on a ray through it; fails_when=every
// connected mesh component is its own body (2 bodies: the cube at 1000 mm³ and the void at
// 64 mm³ "in material", exit 0); why_new=no test inspected a hollow STL; seam=none;
// no_claim=a cavity wound outward (an overlapping solid, datum-core unit-tests it).
#[test]
fn a_hollow_cube_stl_is_one_body_and_its_void_is_not_material() {
    let dir = unique_tmp("hollow");
    let stl = dir.join("hollow.stl");
    std::fs::write(
        &stl,
        format!(
            "solid hollow\n{}{}endsolid hollow\n",
            cavity_facets([3.0, 3.0, 3.0], [4.0, 4.0, 4.0]),
            box_facets([0.0, 0.0, 0.0], [10.0, 10.0, 10.0]),
        ),
    )
    .expect("write STL");
    let path = stl.to_str().expect("utf-8");
    let (code, out, err) = run(&["inspect", path, "--ray=-5,5,5:1,0,0"]);
    assert_eq!(code, Some(0), "stdout:\n{out}\nstderr:\n{err}");
    assert!(
        !out.contains("2 bodies") && !out.contains("body 2"),
        "{out}"
    );
    assert!(out.contains("  volume 936.0000 mm³"), "{out}");
    assert!(
        out.contains("in material: 5.0000..8.0000 (3.0000), 12.0000..15.0000 (3.0000)\n"),
        "{out}"
    );
}

// Value: protects=a zero-area facet (three distinct corners on one line, far from the mesh)
// makes no body: the box stays one body; fails_when=the split keeps any facet with three
// distinct corners (the collinear facet a second body, staged and read on its own);
// why_new=only coincident corners were dropped before; seam=none; no_claim=slivers taller
// than the kernel's sewing tolerance.
#[test]
fn a_zero_area_facet_is_no_body() {
    let dir = unique_tmp("flat");
    let stl = dir.join("flat.stl");
    std::fs::write(
        &stl,
        format!(
            "solid flat\n{}facet normal 0 0 0\n outer loop\n  vertex 50 0 0\n  vertex 51 1 1\n  \
             vertex 53 3 3\n endloop\nendfacet\nendsolid flat\n",
            box_facets([0.0, 0.0, 0.0], [10.0, 20.0, 30.0]),
        ),
    )
    .expect("write STL");
    let path = stl.to_str().expect("utf-8");
    let (code, out, err) = run(&["inspect", path]);
    assert!(
        !out.contains("2 bodies") && !out.contains("body 2"),
        "{out}\n{err}"
    );
    assert!(
        out.contains("  volume 6000.0000 mm³"),
        "stdout:\n{out}\nstderr:\n{err}"
    );
    assert_eq!(code, Some(0), "stdout:\n{out}\nstderr:\n{err}");
}

type Triangle = [[f64; 3]; 3];

/// The triangles of [`box_facets`] and the like.
fn triangles(facets: &str) -> Vec<Triangle> {
    let vertices = facets
        .lines()
        .filter_map(|l| l.trim().strip_prefix("vertex "));
    let places = vertices.map(|l| {
        let x: Vec<f64> = l.split(' ').map(|x| x.parse().expect("a number")).collect();
        [x[0], x[1], x[2]]
    });
    places.collect::<Vec<_>>().as_chunks().0.to_vec()
}

fn cube(at: f64, size: f64) -> Vec<Triangle> {
    triangles(&box_facets([at; 3], [size; 3]))
}

fn turned_over(mesh: &[Triangle]) -> Vec<Triangle> {
    mesh.iter().map(|&[a, b, c]| [a, c, b]).collect()
}

/// A binary STL of 32-bit numbers.
fn binary(mesh: &[Triangle]) -> Vec<u8> {
    let mut out = vec![b' '; 80];
    out.extend((mesh.len() as u32).to_le_bytes());
    for t in mesh {
        out.extend([0; 12]);
        out.extend(t.iter().flatten().flat_map(|x| (*x as f32).to_le_bytes()));
        out.extend([0; 2]);
    }
    out
}

/// What `datum inspect` tells first of each body of an STL file, and what `datum verify` tells of
/// the volume of a part that is this file.
fn told_by_both(name: &str, mesh: &[Triangle]) -> (Vec<String>, String) {
    let dir = unique_tmp(name);
    std::fs::create_dir(dir.join(".git")).expect("a project");
    let stl = dir.join("part.stl");
    std::fs::write(&stl, binary(mesh)).expect("write STL");
    let (code, out, err) = run(&["inspect", stl.to_str().expect("utf-8")]);
    assert_eq!(code, Some(0), "{name}: {out}\n{err}");
    let lines = out.lines().filter(|l| l.starts_with("  volume"));
    let bodies = lines.map(|l| l.trim().to_string()).collect();
    let main = dir.join("main.datum");
    let source = "import_geometry part \"part.stl\";
        fn main() {
            process fdm { infill: 1.0 };
            obligation(volume(part) >= 1mm * 1mm * 1mm, fdm);
            emit part;
        }";
    std::fs::write(&main, source).expect("write design");
    let (code, out, err) = run(&["verify", main.to_str().expect("utf-8")]);
    let line = out.lines().find(|l| l.contains("volume(part) >="));
    let line = line.unwrap_or_else(|| panic!("{name}: {out}\n{err}"));
    assert_eq!(code == Some(3), line.starts_with("INDETERMINATE"), "{line}");
    let _ = std::fs::remove_dir_all(&dir);
    (bodies, line.to_string())
}

// Value: protects=`datum inspect` tells two closed surfaces that touch apart, or says that the volume,
// the area and the centroid cannot be told: never a number for a file whose volume `datum verify`
// calls undecided; fails_when=a tetrahedron in a cube that has an edge of it counts twice (1045 mm³),
// so does a cube in the corner of another whose walls have its corners (1125 mm³), a cube that is
// there twice, back to back, holds 0 mm³, or one that faces inwards 1000 mm³; why_new=no test held
// the two commands against each other; seam=none; no_claim=surfaces that run through one another
// (facets_bodies.rs)
#[test]
fn inspect_states_no_volume_that_verify_calls_undecided() {
    let block = cube(0.0, 10.0);
    let [a, b] = [[0.0; 3], [10.0, 0.0, 0.0]];
    let [c, d] = [[8.0, 6.0, 3.0], [2.0, 3.0, 6.0]];
    let small = [[a, c, b], [a, b, d], [a, d, c], [b, c, d]];
    // A cube of 10 mm with walls of 2 x 2 squares, and one of 5 mm that has the corner squares.
    let mut squares = Vec::new();
    for k in 0..8 {
        let at = [k & 1, (k >> 1) & 1, k >> 2].map(|i| 5.0 * f64::from(i));
        let cell = triangles(&box_facets(at, [5.0; 3]));
        let is_wall =
            |t: &Triangle| (0..3).any(|i| [0.0, 10.0].iter().any(|x| t.iter().all(|p| p[i] == *x)));
        squares.extend(cell.into_iter().filter(is_wall));
    }
    let untold = "volume, area and centroid cannot be told — ";
    for (name, mesh, bodies, verified) in [
        (
            "an edge",
            [&block[..], &small].concat(),
            &["volume 1000.0000 mm³   area 600", "volume 45.0000 mm³"][..],
            "INDETERMINATE",
        ),
        (
            "a hollow",
            [&block[..], &turned_over(&small)].concat(),
            &["volume 955.0000 mm³"],
            "PASS",
        ),
        (
            "a corner",
            [&block[..], &cube(10.0, 5.0)].concat(),
            &["volume 1000.0000 mm³   area 600", "volume 125.0000 mm³"],
            "PASS",
        ),
        (
            "walls",
            [squares, cube(0.0, 5.0)].concat(),
            &[untold],
            "INDETERMINATE",
        ),
        (
            "back to back",
            [&block[..], &turned_over(&block)].concat(),
            &[untold],
            "INDETERMINATE",
        ),
        (
            "twice",
            [&block[..], &block].concat(),
            &[untold],
            "INDETERMINATE",
        ),
        ("inwards", turned_over(&block), &[untold], "INDETERMINATE"),
        ("alone", block, &["volume 1000.0000 mm³"], "PASS"),
    ] {
        let (inspected, line) = told_by_both(name, &mesh);
        assert!(line.starts_with(verified), "{name}: {line}");
        assert_eq!(inspected.len(), bodies.len(), "{name}: {inspected:?}");
        for (line, start) in inspected.iter().zip(bodies) {
            assert!(line.starts_with(start), "{name}: {inspected:?}");
        }
        if bodies == [untold] {
            assert!(!inspected[0].contains("mm³"), "{name}: {inspected:?}");
        }
    }
}

// Value: protects=the bodies of a file are those of the mesh that the kernel read; fails_when=a
// binary file whose first bytes are all letters or less is taken for a text without a triangle, and
// two cubes are one body; or a triangle no taller than 1e-6 mm, which fills a gap beside an edge, is
// left out of its body, and that is open; why_new=the file was read a second time, by other rules;
// seam=none; no_claim=files that the kernel refuses
#[test]
fn a_file_is_split_as_the_kernel_read_it() {
    let dir = unique_tmp("split");
    let stl = dir.join("two.stl");
    let path = stl.to_str().expect("utf-8");
    let two = [cube(0.0, 10.0), cube(20.0, 5.0)].concat();
    let bytes = binary(&two);
    assert!(bytes[..134].iter().all(|b| *b <= b'~'));
    // The first triangle of a cube has a corner more on its side, 5e-7 mm beside it, and the gap is filled.
    let mut filled = two.clone();
    let [a, b, c] = filled[0];
    let more = [0, 1, 2].map(|k| 0.5 * (a[k] + b[k]) + [5e-7, 0.0, 0.0][k]);
    filled[0] = [a, more, c];
    filled.extend([[more, b, c], [a, b, more]]);
    let mut text = "solid two\n".to_string();
    for t in &filled {
        text += "facet normal 0 0 0\nouter loop\n";
        for [x, y, z] in t {
            text += &format!("vertex {x:?} {y:?} {z:?}\n");
        }
        text += "endloop\nendfacet\n";
    }
    text += "endsolid two\n";
    for bytes in [bytes, text.into_bytes()] {
        std::fs::write(&stl, bytes).expect("write STL");
        let (code, out, err) = run(&["inspect", path]);
        assert_eq!(code, Some(0), "{out}\n{err}");
        assert!(out.contains(": 2 bodies (STL)\n"), "{out}\n{err}");
        for (body, volume) in [("body 1", "1000.0000"), ("body 2", "125.0000")] {
            let line = format!("  volume {volume} mm³");
            assert!(body_block(&out, body).contains(&line), "{out}\n{err}");
        }
    }
    let _ = std::fs::remove_dir_all(&dir);
}

// Value: protects=parts that overlap in one STL are listed one by one, each with its volume;
// fails_when=they touch in a corner as well (`import_connect`) or all along a wall (`loose_bracket`),
// and are measured as one surface that runs through itself; why_new=no test read the STL of an
// example back; seam=none; no_claim=how much they share (`datum assembly` tells)
#[test]
fn the_parts_of_an_example_are_read_back_one_by_one() {
    let dir = unique_tmp("examples");
    let examples = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../examples");
    for (name, count) in [("import_connect", 2), ("loose_bracket", 3)] {
        let stl = dir.join(format!("{name}.stl"));
        let stl = stl.to_str().expect("utf-8");
        let design = examples.join(format!("{name}.datum"));
        run(&["build", design.to_str().expect("utf-8"), "-o", stl]);
        let (code, out, err) = run(&["inspect", stl]);
        assert_eq!(code, Some(0), "{out}\n{err}");
        assert!(!err.contains("could not be split"), "{err}");
        assert!(out.contains(&format!(": {count} bodies (STL)\n")), "{out}");
        let known = |l: &&str| l.starts_with("  volume ") && l.contains(" mm³ ");
        assert_eq!(out.lines().filter(known).count(), count, "{out}");
    }
    let _ = std::fs::remove_dir_all(&dir);
}
