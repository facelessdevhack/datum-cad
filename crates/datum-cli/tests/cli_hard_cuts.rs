//! Cuts that the kernel once gave up, against volumes that no kernel measured. Requires the default `occt` feature.
#![cfg(feature = "occt")]

use std::process::Command;

/// Everything datum says about the design `r`, with the exit code.
fn inspect(imports: &str, r: &str) -> (Option<i32>, String) {
    let dir = tempfile::tempdir().expect("a directory");
    let stl = "solid s\nfacet normal 0 0 1\nouter loop\nvertex 0 0 0\nvertex 9 0 0\nvertex 0 9 0\nendloop\nendfacet\nendsolid s\n";
    std::fs::write(dir.path().join("s.stl"), stl).expect("write the mesh");
    let source = format!(
        "{imports}fn d() -> Part {{ let r = {r}; r.material = aluminium_6061; return r; }}\n\
         fn main() {{ process cnc_mill; emit d(); }}\n"
    );
    std::fs::write(dir.path().join("d.datum"), source).expect("write the design");
    let out = Command::new(env!("CARGO_BIN_EXE_datum"))
        .args(["inspect", "d.datum"])
        .current_dir(dir.path())
        .env("NO_COLOR", "1")
        .env("DATUM_GEOM_CACHE", "off")
        .output()
        .expect("run datum");
    let said = [out.stdout, out.stderr].concat();
    (
        out.status.code(),
        String::from_utf8_lossy(&said).into_owned(),
    )
}

// Value: protects=a revolved hexagon is cut by a loft of two rectangles, whose walls are sheets of straight lines beside planes; fails_when=the search for crossing lines cuts the plane into ever thinner strips and ends with "undecided"; why_new=no other test crosses a plane with a wall of a loft that leaves it; seam=datum inspect; no_claim=other pairs of faces
#[test]
fn a_wall_of_a_loft_crosses_a_plane() {
    let (code, said) = inspect(
        "",
        "cut(move(revolve(regular_profile(6, 21.6mm), 90deg, 15.8mm), 15mm, -10mm, 5mm), \
         move(rotate(loft([rect_profile(20.774mm, 29.841mm), rect_profile(17.9046mm, 10.387mm)], 5.9mm, datum_z()), \
         0, 1, 0, 180deg), 10mm, -5mm, 11mm))",
    );
    let volumes = said
        .lines()
        .filter_map(|l| l.trim().strip_prefix("volume "));
    let volumes: Vec<&str> = volumes.collect();
    // (One body, and all of it measured.)
    assert!(code == Some(0) && volumes.len() == 1, "{code:?}: {said}");
    let volume: f64 = volumes[0].split(' ').next().unwrap().parse().unwrap();
    // The whole ring by its section and the way of its middle; what the loft takes by counted cells of it.
    let (flat, far) = (10.8f64, 10.8 / 30f64.to_radians().cos());
    let quarter = std::f64::consts::FRAC_PI_2;
    let whole = 2.0 * 3f64.sqrt() * flat * flat * 15.8 * quarter;
    const N: usize = 160;
    let at = |k: usize| (k as f64 + 0.5) / N as f64;
    let mut taken = 0.0;
    for i in 0..N {
        let part = at(i);
        let high = (6.0 - 5.9 * part).abs();
        let wide = flat.min((far - high) * 3f64.sqrt());
        let half = |from: f64, to: f64| 0.5 * (from + (to - from) * part);
        let (w, l) = (half(20.774, 17.9046), half(29.841, 10.387));
        for k in 0..N {
            let (sin, cos) = (quarter * at(k)).sin_cos();
            for m in 0..N {
                let r = 15.8 + wide * (2.0 * at(m) - 1.0);
                if (15.0 + r * cos - 10.0).abs() < w && (r * sin - 10.0 + 5.0).abs() < l {
                    taken += r * 2.0 * wide * quarter * 5.9 / (N * N * N) as f64;
                }
            }
        }
    }
    let want = whole - taken;
    assert!(
        taken > 100.0 && (volume - want).abs() < 0.01 * taken,
        "{volume}, not {want}"
    );
}

// Value: protects=the error of a join with a group that holds an open mesh beside a solid counts that group; fails_when=it says that 0 of the 2 bodies are to blame; why_new=the test of an STL joins it alone; seam=datum inspect; no_claim=where in the design the error points
#[test]
#[cfg(not(feature = "opencascade"))] // (OpenCASCADE says it in its own words.)
fn a_group_with_a_mesh_in_it_is_counted() {
    let (code, said) = inspect(
        "import_geometry s \"s.stl\";\n",
        "fuse(union(box(5mm, 5mm, 5mm), move(s, 20mm, 0mm, 0mm)), box(9mm, 2mm, 2mm))",
    );
    assert_eq!(code, Some(1), "{said}");
    assert!(
        said.contains("[E0446]") && said.contains("1 of the 2 bodies"),
        "{said}"
    );
}
