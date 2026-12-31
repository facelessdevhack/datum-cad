//! CLI tests for the PER-PART export, `datum export <PATH> -o <DIR>` (plan W3 / T6):
//! one STEP + one STL per fabricated part, stable collision-free names, byte-determinism,
//! and every failure path as an E-code / exit code (never a panic, never a half-written
//! directory). Requires the default `occt` feature.

use std::collections::BTreeSet;
use std::path::{Path, PathBuf};
use std::process::Command;

fn example(name: &str) -> String {
    format!("{}/../../examples/{name}", env!("CARGO_MANIFEST_DIR"))
}

/// A process-unique scratch path in the system temp dir (pid + counter, so parallel test
/// threads and concurrent `cargo test` runs never share one). Never asserted on.
fn unique_tmp(stem: &str) -> PathBuf {
    use std::sync::atomic::{AtomicU64, Ordering};
    static COUNTER: AtomicU64 = AtomicU64::new(0);
    let n = COUNTER.fetch_add(1, Ordering::Relaxed);
    std::env::temp_dir().join(format!(
        "datum_cli_export_{stem}_{}_{n}",
        std::process::id()
    ))
}

/// Run `datum <args...>`: (exit code, stdout, stderr).
fn run(args: &[&str]) -> (Option<i32>, String, String) {
    let out = Command::new(env!("CARGO_BIN_EXE_datum"))
        .args(args)
        .output()
        .expect("run datum");
    (
        out.status.code(),
        String::from_utf8_lossy(&out.stdout).into_owned(),
        String::from_utf8_lossy(&out.stderr).into_owned(),
    )
}

/// `datum export <src> -o <dir>`.
fn export(src: &str, dir: &Path) -> (Option<i32>, String, String) {
    run(&["export", src, "-o", dir.to_str().expect("utf-8 path")])
}

/// The file names in `dir`, sorted.
fn files_in(dir: &Path) -> Vec<String> {
    let mut v: Vec<String> = std::fs::read_dir(dir)
        .expect("read export dir")
        .filter_map(|e| e.ok())
        .map(|e| e.file_name().to_string_lossy().into_owned())
        .collect();
    v.sort();
    v
}

/// `files` plus each print set's `<set>.3mf` (a deliverable's printed parts for the slicer),
/// sorted like [`files_in`].
fn with_3mf(mut files: Vec<String>, sets: &[&str]) -> Vec<String> {
    files.extend(sets.iter().map(|s| format!("{s}.3mf")));
    files.sort();
    files
}

/// `<stem>.step` + `<stem>.stl` for every stem, sorted like [`files_in`].
fn pairs_of(stems: &[&str]) -> Vec<String> {
    let mut v: Vec<String> = stems
        .iter()
        .flat_map(|s| [format!("{s}.step"), format!("{s}.stl")])
        .collect();
    v.sort();
    v
}

/// Write `src` as `<dir>/main.datum` (a fresh dir) and return the file path.
fn source_file(tag: &str, src: &str) -> PathBuf {
    let dir = unique_tmp(tag);
    std::fs::create_dir_all(&dir).expect("mk source dir");
    let file = dir.join("main.datum");
    std::fs::write(&file, src).expect("write source");
    file
}

#[test]
fn export_writes_one_step_and_one_stl_per_assembly_member() {
    // glued_assembly: five members bound `base, disc, board, cover, pad`.
    let out = unique_tmp("glued");
    let (code, stdout, stderr) = run(&[
        "export",
        "--ascii-stl",
        &example("glued_assembly.datum"),
        "-o",
        out.to_str().unwrap(),
    ]);
    assert_eq!(code, Some(0), "stdout:\n{stdout}\nstderr:\n{stderr}");
    assert_eq!(
        files_in(&out),
        with_3mf(
            pairs_of(&["base", "disc", "board", "cover", "pad"]),
            &["glued_assembly"]
        )
    );
    for stem in ["base", "disc", "board", "cover", "pad"] {
        let step = std::fs::read_to_string(out.join(format!("{stem}.step"))).expect("step");
        assert!(
            step.starts_with("ISO-10303-21"),
            "{stem}.step is a STEP file"
        );
        let stl = std::fs::read(out.join(format!("{stem}.stl"))).expect("stl");
        assert!(stl.starts_with(b"solid"), "{stem}.stl is an STL file");
    }
    assert!(stdout.contains("OK: wrote 5 parts"), "{stdout}");
    assert!(
        stdout.contains("part `cover` (deliverable `glued_assembly`)"),
        "{stdout}"
    );
    let _ = std::fs::remove_dir_all(&out);
}

#[test]
fn export_writes_every_deliverable_of_a_multi_emit_design() {
    // `build -o` refuses two emits (one path, two parts); `export` writes both.
    let out = unique_tmp("per_part");
    let (code, stdout, stderr) = export(&example("per_part_process.datum"), &out);
    assert_eq!(code, Some(0), "stdout:\n{stdout}\nstderr:\n{stderr}");
    // Only the printed cover is a print set: the housing is milled.
    assert_eq!(
        files_in(&out),
        with_3mf(
            pairs_of(&["machined_housing", "printed_cover"]),
            &["printed_cover"]
        )
    );
    let _ = std::fs::remove_dir_all(&out);
}

#[test]
fn export_flattens_a_nested_sub_assembly() {
    let out = unique_tmp("sub");
    let (code, stdout, stderr) = export(&example("sub_assembly.datum"), &out);
    assert_eq!(code, Some(0), "stdout:\n{stdout}\nstderr:\n{stderr}");
    // `br/a`, `br/b` (the bracket's plates) and the lid bound as `cover`.
    assert_eq!(files_in(&out), pairs_of(&["br_a", "br_b", "cover"]));
    let _ = std::fs::remove_dir_all(&out);
}

#[test]
fn export_writes_a_custom_panel_nut_like_the_assembled_step() {
    // panel_mount_nut: the socket's OWN nut is a custom solid — a fabricated part the
    // assembled STEP writes as `socket nut`. The per-part export must write it too.
    let out = unique_tmp("panel_nut");
    let (code, stdout, stderr) = export(&example("panel_mount_nut.datum"), &out);
    assert_eq!(code, Some(0), "stdout:\n{stdout}\nstderr:\n{stderr}");
    assert_eq!(
        files_in(&out),
        with_3mf(
            pairs_of(&["block", "socket", "socket_nut"]),
            &["socket_block"]
        )
    );
    assert!(stdout.contains("part `socket nut`"), "{stdout}");
    let _ = std::fs::remove_dir_all(&out);
}

#[test]
fn export_is_byte_deterministic_and_a_part_step_equals_build() {
    let a = unique_tmp("det_a");
    let b = unique_tmp("det_b");
    assert_eq!(export(&example("glued_assembly.datum"), &a).0, Some(0));
    assert_eq!(export(&example("glued_assembly.datum"), &b).0, Some(0));
    assert_eq!(files_in(&a), files_in(&b));
    for name in files_in(&a) {
        let x = std::fs::read(a.join(&name)).expect("read a");
        let y = std::fs::read(b.join(&name)).expect("read b");
        assert!(x == y, "{name} differs between two identical exports");
    }
    let _ = std::fs::remove_dir_all(&a);
    let _ = std::fs::remove_dir_all(&b);

    // A single-part deliverable's STEP is exactly what `build -o <stem>.step` writes
    // (and its STL what `build -o <stem>.stl` writes).
    let out = unique_tmp("bushing");
    assert_eq!(export(&example("bushing.datum"), &out).0, Some(0));
    assert_eq!(
        files_in(&out),
        with_3mf(pairs_of(&["bushing"]), &["bushing"])
    );
    let built = unique_tmp("bushing_build");
    std::fs::create_dir_all(&built).expect("mk");
    for ext in ["step", "stl"] {
        let path = built.join(format!("bushing.{ext}"));
        let (code, _, stderr) = run(&[
            "build",
            &example("bushing.datum"),
            "-o",
            path.to_str().expect("utf-8"),
        ]);
        assert_eq!(code, Some(0), "{stderr}");
        let x = std::fs::read(&path).expect("built");
        let y = std::fs::read(out.join(format!("bushing.{ext}"))).expect("exported");
        assert!(x == y, "export's bushing.{ext} must equal `build -o`'s");
    }
    let _ = std::fs::remove_dir_all(&out);
    let _ = std::fs::remove_dir_all(&built);
}

#[test]
fn export_resolves_name_collisions_deterministically() {
    // Member names that clash once made file-safe and case-insensitive: two `plate()`
    // calls (same callee name), `Link` vs `link`, and the nested `br/a` vs a top-level
    // `br_a`.
    let src = r#"
fn plate() -> Solid {
    let axis: Axis = datum_z();
    return cylinder(20.0mm, 4.0mm, axis);
}
fn bracket() -> Part {
    let a = plate();
    let b = plate();
    return assembly(a, b);
}
fn rig() -> Part {
    let br = bracket();
    let br_a = plate();
    let Link = plate();
    let link = plate();
    return assembly(br, br_a, Link, link, plate(), plate());
}
fn main() { emit rig(); }
"#;
    let file = source_file("collide_src", src);
    let file = file.to_str().expect("utf-8");
    let out = unique_tmp("collide");
    let (code, stdout, stderr) = export(file, &out);
    assert_eq!(code, Some(0), "stdout:\n{stdout}\nstderr:\n{stderr}");
    let expected = [
        "br_a", "br_b", "br_a-2", "Link", "link-2", "plate", "plate-2",
    ];
    let files = files_in(&out);
    assert_eq!(files, with_3mf(pairs_of(&expected), &["rig"]));
    // Collision-free even on a case-insensitive file system.
    let folded: BTreeSet<String> = files.iter().map(|f| f.to_ascii_lowercase()).collect();
    assert_eq!(folded.len(), files.len());
    // And stable: a second export picks the same names for the same parts.
    let again = unique_tmp("collide_again");
    let (code2, stdout2, _) = export(file, &again);
    assert_eq!(code2, Some(0));
    assert_eq!(files_in(&again), files);
    let mapping = |s: &str| -> Vec<String> {
        s.lines()
            .filter(|l| l.starts_with("part `"))
            .map(|l| l.split(": ").next().unwrap_or("").to_string())
            .collect()
    };
    assert_eq!(mapping(&stdout), mapping(&stdout2));
    let _ = std::fs::remove_dir_all(&out);
    let _ = std::fs::remove_dir_all(&again);
    let _ = std::fs::remove_dir_all(Path::new(file).parent().expect("dir"));
}

#[test]
fn export_refuses_an_output_that_is_an_existing_file() {
    // E0508, exit 2, checked before compiling — the file is left untouched.
    let path = unique_tmp("not_a_dir");
    std::fs::write(&path, b"keep me").expect("write");
    let (code, _, stderr) = export(&example("glued_assembly.datum"), &path);
    assert_eq!(code, Some(2), "{stderr}");
    assert!(stderr.contains("[E0508]"), "{stderr}");
    assert_eq!(std::fs::read(&path).expect("still there"), b"keep me");
    let _ = std::fs::remove_file(&path);

    // A single-file path is refused too (it would become a directory named `x.stl`).
    for name in ["parts.stl", "parts.STEP", "parts.stp"] {
        let path = unique_tmp("file_like").join(name);
        let (code, _, stderr) = export(&example("glued_assembly.datum"), &path);
        assert_eq!(code, Some(2), "{name}: {stderr}");
        assert!(stderr.contains("[E0508]"), "{stderr}");
        assert!(!path.exists(), "{name} must not be created");
    }

    // Exporting INTO the source file itself is the same refusal.
    let src = source_file(
        "self_src",
        "fn main() { let a: Axis = datum_z(); emit cylinder(5.0mm, 5.0mm, a); }",
    );
    let before = std::fs::read(&src).expect("src");
    let (code, _, stderr) = export(src.to_str().expect("utf-8"), &src);
    assert_eq!(code, Some(2), "{stderr}");
    assert!(stderr.contains("[E0508]"), "{stderr}");
    assert_eq!(std::fs::read(&src).expect("src"), before);
    let _ = std::fs::remove_dir_all(src.parent().expect("dir"));
}

#[test]
fn export_of_a_purchased_only_design_is_e0509_and_writes_nothing() {
    let out = unique_tmp("bearing");
    let (code, stdout, stderr) = export(&example("ball_bearing.datum"), &out);
    assert_eq!(code, Some(2), "stdout:\n{stdout}\nstderr:\n{stderr}");
    assert!(stderr.contains("[E0509]"), "{stderr}");
    assert!(
        stdout.contains("purchased"),
        "the skip is never silent: {stdout}"
    );
    assert!(!out.exists(), "nothing written, not even the directory");
}

#[test]
fn export_of_a_rejected_or_missing_program_writes_nothing() {
    let out = unique_tmp("rejected");
    let (code, _, _) = export(&example("bad_module.datum"), &out);
    assert_eq!(code, Some(1), "a rejected program exits 1");
    assert!(!out.exists(), "no directory on rejection");

    let missing = unique_tmp("missing_src");
    let (code, _, stderr) = export(missing.to_str().expect("utf-8"), &out);
    assert_eq!(
        code,
        Some(2),
        "a missing entry path is a usage error: {stderr}"
    );
    assert!(!out.exists());
}

#[test]
fn export_rejects_a_bad_deflection_as_a_usage_error() {
    let out = unique_tmp("deflection");
    for bad in ["0", "-0.1", "inf", "NaN", "x"] {
        let (code, _, stderr) = run(&[
            "export",
            &example("bushing.datum"),
            "-o",
            out.to_str().expect("utf-8"),
            "--deflection",
            bad,
        ]);
        assert_eq!(code, Some(2), "--deflection {bad}: {stderr}");
        assert!(!out.exists(), "--deflection {bad} wrote something");
    }
}

// Value: protects=a part whose mesh does not get within the deflection is refused (E0510) and nothing is
// written, and `build` leaves the earlier file; fails_when=the last mesh is written although it is
// farther from the part; why_new=every shape of the other tests reaches its deflection; seam=none;
// no_claim=which shapes the kernel cannot mesh: 10^13 mm away numbers are 0.002 mm apart
#[test]
fn a_mesh_that_cannot_keep_the_deflection_is_never_written() {
    let src = source_file(
        "coarse",
        "fn main() {
            process fdm;
            let far = 10000000000000mm;
            emit move(rotate(box(10mm, 20mm, 30mm), 1, 2, 3, 40deg), far, far, 0mm);
        }",
    );
    let dir = src.parent().expect("a folder");
    let src = src.to_str().expect("utf-8");
    let refused = "over the deflection 0.0010 mm";
    let out = dir.join("out");
    let written = |to: &Path, how: &str| {
        run(&[
            how,
            src,
            "-o",
            to.to_str().expect("utf-8"),
            "--deflection",
            "0.001",
        ])
    };
    let (code, _, stderr) = written(&out, "export");
    assert_eq!(code, Some(1), "{stderr}");
    assert!(
        stderr.contains("[E0510]") && stderr.contains(refused),
        "{stderr}"
    );
    assert!(!out.exists(), "{:?}", files_in(&out));

    let stl = dir.join("part.stl");
    std::fs::write(&stl, "OLD").expect("an earlier file");
    let (code, _, stderr) = written(&stl, "build");
    assert_eq!(code, Some(1), "{stderr}");
    assert!(stderr.contains(refused), "{stderr}");
    assert_eq!(std::fs::read(&stl).expect("still there"), b"OLD");
    let _ = std::fs::remove_dir_all(dir);
}

#[test]
fn a_failed_write_removes_the_files_this_export_wrote() {
    // `pad.stl` is in the way (a directory), so the export is refused (E0510, exit 1)
    // before anything is moved into place; the user's own directory is left alone.
    let out = unique_tmp("blocked");
    std::fs::create_dir_all(out.join("pad.stl")).expect("mk blocker");
    let (code, stdout, stderr) = export(&example("glued_assembly.datum"), &out);
    assert_eq!(code, Some(1), "stdout:\n{stdout}\nstderr:\n{stderr}");
    assert!(stderr.contains("[E0510]"), "{stderr}");
    assert_eq!(
        files_in(&out),
        ["pad.stl"],
        "only the pre-existing blocker remains"
    );
    assert!(out.join("pad.stl").is_dir());
    let _ = std::fs::remove_dir_all(&out);
}

#[test]
fn a_failed_export_never_loses_the_users_previous_files() {
    // Review repro: `base.step`, `disc.stl` and the deliverable's 3MF from an earlier run,
    // plus a DIRECTORY named `pad.stl` in the way. The export fails (E0510) — and the
    // earlier files are still there, byte for byte; nothing new and no staging directory is
    // left behind.
    // The earlier 3MF is one datum wrote (a foreign one would stop the export before it
    // reaches the blocker) with OTHER contents than this export's, so a replacement shows:
    // another design's 3MF, exported into a side directory.
    let earlier = unique_tmp("keep_old_3mf");
    let (code, _, stderr) = export(&example("fillet_box.datum"), &earlier);
    assert_eq!(code, Some(0), "{stderr}");
    let old_3mf = std::fs::read(earlier.join("rounded_block.3mf")).expect("earlier 3mf");
    let _ = std::fs::remove_dir_all(&earlier);
    let out = unique_tmp("keep_old");
    std::fs::create_dir_all(out.join("pad.stl")).expect("mk blocker");
    std::fs::write(out.join("base.step"), b"OLD-STEP").expect("old step");
    std::fs::write(out.join("disc.stl"), b"OLD-STL").expect("old stl");
    std::fs::write(out.join("glued_assembly.3mf"), &old_3mf).expect("old 3mf");
    let (code, stdout, stderr) = export(&example("glued_assembly.datum"), &out);
    assert_eq!(code, Some(1), "stdout:\n{stdout}\nstderr:\n{stderr}");
    assert!(stderr.contains("[E0510]"), "{stderr}");
    assert!(
        stderr.contains("pad.stl"),
        "the blocker, not the 3MF: {stderr}"
    );
    assert_eq!(
        files_in(&out),
        ["base.step", "disc.stl", "glued_assembly.3mf", "pad.stl"]
    );
    assert_eq!(
        std::fs::read(out.join("glued_assembly.3mf")).expect("kept"),
        old_3mf
    );
    assert_eq!(
        std::fs::read(out.join("base.step")).expect("kept"),
        b"OLD-STEP"
    );
    assert_eq!(
        std::fs::read(out.join("disc.stl")).expect("kept"),
        b"OLD-STL"
    );
    let _ = std::fs::remove_dir_all(&out);
}

#[test]
fn a_successful_export_replaces_its_own_files_and_leaves_others_alone() {
    // Re-exporting overwrites the previous parts (like `build -o`), never touches an
    // unrelated entry — not even a hidden directory named like the staging area — and
    // leaves no staging directory behind.
    let out = unique_tmp("rerun");
    std::fs::create_dir_all(out.join(".datum-export-staging-1")).expect("mk lookalike");
    std::fs::write(out.join(".datum-export-staging-1/keep.txt"), b"mine").expect("w");
    std::fs::write(out.join("notes.txt"), b"mine").expect("w");
    std::fs::write(out.join("base.step"), b"OLD").expect("w");
    let (code, stdout, stderr) = export(&example("glued_assembly.datum"), &out);
    assert_eq!(code, Some(0), "stdout:\n{stdout}\nstderr:\n{stderr}");
    let mut expected = with_3mf(
        pairs_of(&["base", "disc", "board", "cover", "pad"]),
        &["glued_assembly"],
    );
    expected.push(".datum-export-staging-1".into());
    expected.push("notes.txt".into());
    expected.sort();
    assert_eq!(files_in(&out), expected);
    let step = std::fs::read_to_string(out.join("base.step")).expect("new");
    assert!(
        step.starts_with("ISO-10303-21"),
        "the old base.step was replaced"
    );
    assert_eq!(
        std::fs::read(out.join(".datum-export-staging-1/keep.txt")).expect("kept"),
        b"mine"
    );
    let _ = std::fs::remove_dir_all(&out);
}

#[test]
fn a_failing_obligation_flips_the_exit_code_but_keeps_the_export_like_build() {
    // interference_demo's overlapping blanks fail their interference obligation: like
    // `build -o`, the parts are still written (the instructive case) and the exit is 1.
    let out = unique_tmp("interference");
    let (code, stdout, stderr) = export(&example("interference_demo.datum"), &out);
    assert_eq!(code, Some(1), "stdout:\n{stdout}\nstderr:\n{stderr}");
    assert!(stdout.contains("FAIL"), "{stdout}");
    let parts: Vec<String> = files_in(&out)
        .into_iter()
        .filter(|f| !f.ends_with(".3mf"))
        .collect();
    assert_eq!(parts.len(), 4, "two parts written: {parts:?}");
    let _ = std::fs::remove_dir_all(&out);
}

/// The corners of the triangles of an STL (binary or ASCII).
fn stl_points(path: &Path) -> Vec<[f64; 3]> {
    let d = std::fs::read(path).expect("read the STL");
    let mut pts: Vec<[f64; 3]> = Vec::new();
    if d.starts_with(b"solid") {
        for l in String::from_utf8_lossy(&d).lines() {
            let mut it = l.split_whitespace();
            if it.next() == Some("vertex") {
                let v: Vec<f64> = it.map(|x| x.parse().expect("a coordinate")).collect();
                pts.push([v[0], v[1], v[2]]);
            }
        }
    } else {
        let n = u32::from_le_bytes(d[80..84].try_into().unwrap()) as usize;
        for i in 0..n {
            let t = &d[84 + 50 * i..84 + 50 * i + 50];
            for k in 1..4 {
                let f = |j: usize| {
                    let o = 12 * k + 4 * j;
                    f32::from_le_bytes(t[o..o + 4].try_into().unwrap()) as f64
                };
                pts.push([f(0), f(1), f(2)]);
            }
        }
    }
    assert!(!pts.is_empty(), "an empty STL");
    pts
}

/// The bounding box `[(min, max); 3]` of an STL (binary or ASCII).
fn stl_bounds(path: &Path) -> [(f64, f64); 3] {
    let pts = stl_points(path);
    [0, 1, 2].map(|k| {
        let lo = pts.iter().map(|p| p[k]).fold(f64::INFINITY, f64::min);
        let hi = pts.iter().map(|p| p[k]).fold(f64::NEG_INFINITY, f64::max);
        ((lo * 1e3).round() / 1e3, (hi * 1e3).round() / 1e3)
    })
}

/// A 20 × 10 × 4 mm plate with a Ø6 × 10 mm peg on top, `orient` before its emit, plus
/// a plain 30 × 10 × 5 mm bar `side` with `side_orient`.
fn oriented(orient: &str, side_orient: &str) -> String {
    format!(
        "fn main() {{
            process fdm;
            let a = fuse(box(20mm, 10mm, 4mm), move(cylinder(6mm, 10mm, datum_z()), 10mm, 5mm, 4mm));
            {orient}
            let side = box(30mm, 10mm, 5mm);
            {side_orient}
            emit a;
            emit side;
        }}"
    )
}

#[test]
fn every_exported_stl_is_in_print_orientation_and_the_step_stays_modelled() {
    // W7 B7: `part.print_up` turns the STL so the part's up direction is +Z, and it stands on
    // the bed; the STEP is the modeling-frame B-rep.
    let plain_out = unique_tmp("orient_plain");
    let src = source_file("orient_plain", &oriented("", ""));
    let (code, stdout, stderr) = export(src.to_str().unwrap(), &plain_out);
    assert_eq!(code, Some(0), "{stdout}\n{stderr}");
    assert!(!stdout.contains("print orientation"), "{stdout}");
    assert_eq!(
        stl_bounds(&plain_out.join("a.stl")),
        [(0.0, 20.0), (0.0, 10.0), (0.0, 14.0)]
    );

    let out = unique_tmp("orient");
    let src = source_file(
        "orient",
        &oriented("a.print_up = (0, 0, -1);", "side.print_up = (1, 0, 0);"),
    );
    let (code, stdout, stderr) = export(src.to_str().unwrap(), &out);
    assert_eq!(code, Some(0), "{stdout}\n{stderr}");
    assert!(
        stdout.contains("STL in print orientation, part (0, 0, -1) up"),
        "{stdout}"
    );
    // Upside down: half a turn about +X — the peg now points down, the plate on top.
    assert_eq!(
        stl_bounds(&out.join("a.stl")),
        [(0.0, 20.0), (-10.0, 0.0), (0.0, 14.0)]
    );
    // On its side: the part's +X is up (x 0..30 → z 0..30), its +Z turns to -X.
    assert_eq!(
        stl_bounds(&out.join("side.stl")),
        [(-5.0, 0.0), (0.0, 10.0), (0.0, 30.0)]
    );
    // The STEP is the modelled solid, byte for byte.
    for part in ["a", "side"] {
        assert_eq!(
            std::fs::read(out.join(format!("{part}.step"))).unwrap(),
            std::fs::read(plain_out.join(format!("{part}.step"))).unwrap(),
            "{part}.step"
        );
    }
    // `build -o part.stl` of a single part writes it in print orientation too.
    let one = source_file(
        "orient_one",
        "fn main() { process fdm; let a = box(20mm, 10mm, 4mm); a.print_up = (0, 0, -1); emit a; }",
    );
    let stl = one.with_file_name("one.stl");
    let (code, stdout, stderr) =
        run(&["build", one.to_str().unwrap(), "-o", stl.to_str().unwrap()]);
    assert_eq!(code, Some(0), "{stdout}\n{stderr}");
    assert!(
        stdout.contains("in print orientation: part (0, 0, -1) up"),
        "{stdout}"
    );
    assert_eq!(stl_bounds(&stl), [(0.0, 20.0), (-10.0, 0.0), (0.0, 4.0)]);
}

/// The lowest coordinate along Z in an STL, not rounded.
fn lowest(path: &Path) -> f64 {
    let points = stl_points(path);
    points.iter().map(|p| p[2]).fold(f64::INFINITY, f64::min)
}

/// Boxes at heights of their own. `turned` and the two of `stack` are printed the other way up than they are
/// drawn, one by itself, the others because the assembly says so.
const AT_HEIGHTS: &str = "struct Pin { d: Length }
fn pin(z: Length) -> Solid { return move(cylinder(2mm, 1mm, datum_z()), 5mm, 5mm, z); }
fn stack() -> Part {
    let foot = move(box(10mm, 20mm, 4mm), 0mm, 0mm, 7mm);
    let cap = move(box(10mm, 20mm, 3mm), 0mm, 0mm, -9mm);
    glue(provide(foot.top, Pin { d: 2mm }, pin(11mm)), provide(cap.under, Pin { d: 2mm }, pin(-9mm)));
    let both = assembly(foot, cap);
    both.print_up = (0, 0, -1);
    return both;
}
fn main() {
    process fdm;
    let turned = move(box(10mm, 20mm, 30mm), 5mm, 2mm, 5mm);
    turned.print_up = (1, 0, 0);
    let below = move(box(10mm, 20mm, 30mm), 5mm, 2mm, -31.5mm);
    let slanted = move(cylinder(8mm, 13mm, datum_z()), 1mm, 2mm, 3.3mm);
    slanted.print_up = (1, 2, 3);
    let milled = move(box(10mm, 20mm, 30mm), 0mm, 0mm, 5mm);
    milled.process = cnc_mill;
    let made = stack();
    EMIT
}
";

// Value: protects=a printed part's STL stands on the bed: only its height changes, whichever way up it is
// drawn or printed, in `export` and `build` alike, and `--no-bed` keeps the height; fails_when=a writer
// leaves the height, moves X or Y, forgets a `print_up` that the assembly gives, moves what is not printed,
// or changes the STEP or the 3MF; why_new=9 of the gripper's 14 STLs hung in the air or below the bed;
// seam=none; no_claim=which part is 3-D printed (cli_export_3mf.rs).
#[test]
fn a_printed_stl_stands_on_the_bed() {
    let emits = "emit turned; emit below; emit slanted; emit milled; emit made;";
    let src = source_file("bed", &AT_HEIGHTS.replace("EMIT", emits));
    let dir = src.parent().unwrap().to_path_buf();
    let write = |to: &str, more: &[&str]| {
        let out = dir.join(to);
        let args = [
            &["export", src.to_str().unwrap(), "-o", out.to_str().unwrap()],
            more,
        ]
        .concat();
        let (code, stdout, stderr) = run(&args);
        assert_eq!(code, Some(0), "{stdout}\n{stderr}");
        out
    };
    let bed = write("bed", &[]);
    let drawn = write("drawn", &["--no-bed"]);
    // By hand from the boxes above. `(1, 0, 0)` up: X goes to Z and Z to -X. `(0, 0, -1)` up: half a turn
    // about X, so Y and Z change their signs.
    let upside_down = [(0.0, 10.0), (-20.0, 0.0)];
    for (part, [x, y], as_drawn, height) in [
        ("turned", [(-35.0, -5.0), (2.0, 22.0)], (5.0, 15.0), 10.0),
        ("below", [(5.0, 15.0), (2.0, 22.0)], (-31.5, -1.5), 30.0),
        ("foot", upside_down, (-11.0, -7.0), 4.0),
        ("cap", upside_down, (6.0, 9.0), 3.0),
    ] {
        let file = format!("{part}.stl");
        assert_eq!(
            stl_bounds(&bed.join(&file)),
            [x, y, (0.0, height)],
            "{part}"
        );
        assert_eq!(stl_bounds(&drawn.join(&file)), [x, y, as_drawn], "{part}");
        assert_eq!(lowest(&bed.join(&file)), 0.0, "{part}");
    }
    // Nothing of a cylinder on its edge is at a round height, but it touches the bed all the same.
    assert_eq!(lowest(&bed.join("slanted.stl")), 0.0);
    assert!(lowest(&drawn.join("slanted.stl")) > 1.0);
    // What is milled has no bed.
    let milled = [(0.0, 10.0), (0.0, 20.0), (5.0, 35.0)];
    assert_eq!(stl_bounds(&bed.join("milled.stl")), milled);
    // The option is about the STLs alone. A 3MF stands on the bed in any case.
    let others = |f: &String| !f.ends_with(".stl");
    let others: Vec<String> = files_in(&bed).into_iter().filter(others).collect();
    assert_eq!(others.len(), 6 + 4, "{others:?}");
    for file in &others {
        let of = |dir: &Path| std::fs::read(dir.join(file)).unwrap();
        assert!(of(&bed) == of(&drawn), "{file}");
    }
    // As text it stands there too.
    let text = write("text", &["--ascii-stl"]);
    for part in ["turned", "below", "slanted", "foot", "cap"] {
        let file = text.join(format!("{part}.stl"));
        assert!(
            std::fs::read(&file).unwrap().starts_with(b"solid \n"),
            "{part}"
        );
        assert_eq!(lowest(&file), 0.0, "{part}");
        assert_eq!(
            stl_bounds(&file),
            stl_bounds(&bed.join(format!("{part}.stl"))),
            "{part}"
        );
    }

    // `build -o` writes the same file of one part.
    for part in ["turned", "below", "slanted", "milled"] {
        let one = AT_HEIGHTS.replace("EMIT", &format!("emit {part};"));
        let one = source_file(&format!("bed_{part}"), &one);
        let stl = one.with_file_name("one.stl");
        for (more, like) in [(&[][..], &bed), (&["--no-bed"][..], &drawn)] {
            let args = [
                &["build", one.to_str().unwrap(), "-o", stl.to_str().unwrap()],
                more,
            ]
            .concat();
            let (code, stdout, stderr) = run(&args);
            assert_eq!(code, Some(0), "{stdout}\n{stderr}");
            let right = std::fs::read(like.join(format!("{part}.stl"))).unwrap();
            assert!(std::fs::read(&stl).unwrap() == right, "{part} {more:?}");
        }
        let _ = std::fs::remove_dir_all(one.parent().unwrap());
    }
    let _ = std::fs::remove_dir_all(dir);
}

// Value: protects=files whose coordinates say where the parts are: the STL of an assembly, and those of
// `--bodies`, which a reader turns and shifts by the poses that datum tells; fails_when=the bed applies to
// them; why_new=only one part by itself is put on the bed; seam=none; no_claim=the poses (cli_bodies.rs).
#[test]
fn an_stl_of_parts_in_their_places_is_not_moved() {
    let src = source_file("in_place", &AT_HEIGHTS.replace("EMIT", "emit made;"));
    let (path, dir) = (src.to_str().unwrap(), src.parent().unwrap());
    let stl = dir.join("made.stl");
    let (code, stdout, stderr) = run(&["build", path, "-o", stl.to_str().unwrap()]);
    assert_eq!(code, Some(0), "{stdout}\n{stderr}");
    // `foot` is where it is drawn, at 7 to 11, and `cap`, 3 high, lies on it.
    let in_place = [(0.0, 10.0), (0.0, 20.0), (7.0, 14.0)];
    assert_eq!(stl_bounds(&stl), in_place);
    let out = dir.join("bodies");
    let (code, stdout, stderr) = run(&["assembly", path, "--bodies", out.to_str().unwrap()]);
    assert_eq!(code, Some(0), "{stdout}\n{stderr}");
    assert_eq!(files_in(&out), ["foot.stl"]);
    assert_eq!(stl_bounds(&out.join("foot.stl")), in_place);
    let _ = std::fs::remove_dir_all(dir);
}

// Value: protects=W0517 is about the coordinates in the file; fails_when=they are judged before the part is
// moved; why_new=the move makes them small, so a part that needed text needs none; seam=none; no_claim=the
// limits of the rounding.
#[test]
fn the_rounding_is_judged_where_the_part_is_written() {
    let high = "fn main() { process fdm; let high = move(box(8mm, 6mm, 4mm), 0mm, 0mm, 20000.00046mm); emit high; }";
    let source = source_file("judged", high);
    let (src, file) = (source.to_str().unwrap(), source.with_file_name("high.stl"));
    let out = file.to_str().unwrap();
    let (code, stdout, stderr) = run(&["build", src, "-o", out]);
    assert_eq!(code, Some(0), "{stdout}{stderr}");
    assert!(!format!("{stdout}{stderr}").contains("W0517"));
    assert_eq!(std::fs::metadata(&file).unwrap().len(), 84 + 50 * 12);
    assert_eq!(stl_bounds(&file), [(0.0, 8.0), (0.0, 6.0), (0.0, 4.0)]);
    let (code, stdout, stderr) = run(&["build", src, "-o", out, "--no-bed"]);
    assert_eq!(code, Some(0), "{stdout}{stderr}");
    assert!(format!("{stdout}{stderr}").contains("W0517"));
    assert!((lowest(&file) - 20000.00046).abs() < 1e-9);
    let _ = std::fs::remove_dir_all(source.parent().unwrap());
}

#[test]
fn identical_parts_are_built_once_and_written_under_their_own_names() {
    // Export performance: structurally identical parts (here three links built by one
    // function, and one different part) are lowered ONCE; every copy is still written as its
    // own STEP + STL, byte-identical to a separate build (each STEP names its own product).
    let src = source_file(
        "identical_parts",
        "fn link() -> Solid {
            return cut(box(30mm, 10mm, 6mm), move(cylinder(4mm, 8mm, datum_z()), 15mm, 5mm, -1mm));
        }
        fn main() {
            process fdm;
            let a = link();
            let b = link();
            let c = link();
            let d = box(5mm, 5mm, 5mm);
            emit assembly(a, b, c, d);
        }",
    );
    let out = unique_tmp("identical_parts_out");
    let res = Command::new(env!("CARGO_BIN_EXE_datum"))
        .args(["export", src.to_str().unwrap(), "-o", out.to_str().unwrap()])
        .env("DATUM_EXPORT_PROFILE", "1")
        .output()
        .expect("run datum");
    let (stdout, stderr) = (
        String::from_utf8_lossy(&res.stdout),
        String::from_utf8_lossy(&res.stderr),
    );
    assert_eq!(res.status.code(), Some(0), "{stdout}\n{stderr}");
    assert_eq!(
        files_in(&out),
        with_3mf(pairs_of(&["a", "b", "c", "d"]), &["assembly"])
    );
    // Lowered once per construction: `a` (shared by b and c) and `d`.
    let lowered: Vec<&str> = stderr
        .lines()
        .filter(|l| l.starts_with("[export-profile] lower part"))
        .collect();
    assert_eq!(lowered.len(), 2, "{stderr}");
    // The copies' meshes are byte-identical; each STEP is a separate build of the same solid.
    let stl = |p: &str| std::fs::read(out.join(format!("{p}.stl"))).unwrap();
    assert_eq!(stl("a"), stl("b"));
    assert_eq!(stl("a"), stl("c"));
    // A copy's STEP is byte-identical to `datum build -o` of that part alone.
    let alone = source_file(
        "identical_parts_alone",
        "fn link() -> Solid {
            return cut(box(30mm, 10mm, 6mm), move(cylinder(4mm, 8mm, datum_z()), 15mm, 5mm, -1mm));
        }
        fn main() { process fdm; emit link(); }",
    );
    let dir = unique_tmp("identical_parts_alone_out");
    std::fs::create_dir_all(&dir).unwrap();
    let step = dir.join("c.step");
    let (code, stdout, stderr) = run(&[
        "build",
        alone.to_str().unwrap(),
        "-o",
        step.to_str().unwrap(),
    ]);
    assert_eq!(code, Some(0), "{stdout}\n{stderr}");
    assert_eq!(
        std::fs::read(&step).unwrap(),
        std::fs::read(out.join("c.step")).unwrap()
    );
}

// A box has twelve triangles. Read their layout independently of datum's decoder.
#[test]
fn build_and_export_default_to_the_same_binary_stl() {
    let source = source_file(
        "binary",
        "fn main() { process fdm; let plate = box(20mm, 10mm, 4mm); emit plate; }",
    );
    let src = source.to_str().unwrap();
    let dir = source.parent().unwrap();
    let file = dir.join("box.stl");
    let (code, stdout, stderr) = run(&["build", src, "-o", file.to_str().unwrap()]);
    assert_eq!(code, Some(0), "{stderr}");
    assert!(!format!("{stdout}{stderr}").contains("W0517"));
    let bytes = std::fs::read(&file).unwrap();
    assert_eq!(bytes.len(), 84 + 50 * 12);
    assert_eq!(bytes[80..84], 12_u32.to_le_bytes());
    assert_eq!(stl_bounds(&file), [(0., 20.), (0., 10.), (0., 4.)]);
    for record in bytes[84..].as_chunks::<50>().0 {
        let coords: Vec<_> = record[..48]
            .as_chunks::<4>()
            .0
            .iter()
            .copied()
            .map(f32::from_le_bytes)
            .collect();
        assert_eq!(coords[..3].iter().map(|x| x * x).sum::<f32>(), 1.0);
        assert!(coords.iter().all(|x| x.is_finite()));
        assert_eq!(record[48..], [0, 0]);
    }
    let parts = dir.join("parts");
    let (code, stdout, stderr) = export(src, &parts);
    assert_eq!(code, Some(0), "{stderr}");
    assert!(!format!("{stdout}{stderr}").contains("W0517"));
    assert_eq!(std::fs::read(parts.join("plate.stl")).unwrap(), bytes);
    let (code, stdout, stderr) = run(&["inspect", file.to_str().unwrap()]);
    assert_eq!(code, Some(0), "{stdout}{stderr}");
    let _ = std::fs::remove_dir_all(dir);
}

// At this offset f32 drops the fractional translation. The fallback must keep it,
// identify the affected file, and leave the other part binary.
#[test]
fn ascii_fallback_is_per_file_and_explicit_ascii_is_quiet() {
    let part = "let far = move(box(8mm, 6mm, 4mm), 20000.00046mm, 0mm, 0mm); emit far;";
    let source = source_file("precision", &format!("fn main() {{ process fdm; {part} }}"));
    let src = source.to_str().unwrap();
    let dir = source.parent().unwrap();
    let file = dir.join("one.stl");
    let path = file.to_str().unwrap();
    let (code, stdout, stderr) = run(&["build", src, "-o", path, "--brief"]);
    assert_eq!(code, Some(0), "{stdout}{stderr}");
    let report = format!("{stdout}{stderr}");
    assert_eq!(report.matches("W0517").count(), 1, "{report}");
    assert!(
        report.contains("one.stl") && report.contains("ASCII"),
        "{report}"
    );
    let text = std::fs::read_to_string(&file).unwrap();
    assert!(text.starts_with("solid") && text.ends_with("endsolid datum\n"));
    let coordinates = |stl: &str| -> Vec<[f64; 3]> {
        stl.lines()
            .filter_map(|line| line.trim().strip_prefix("vertex "))
            .map(|xyz| {
                let mut values = xyz.split_whitespace();
                std::array::from_fn(|_| values.next().unwrap().parse().unwrap())
            })
            .collect()
    };
    let xs: Vec<_> = coordinates(&text).into_iter().map(|p| p[0]).collect();
    assert_eq!(xs.len(), 36);
    for expected in [20000.00046, 20008.00046] {
        assert!(xs.iter().any(|x| (x - expected).abs() < 1e-9), "{xs:?}");
    }
    let (code, stdout, stderr) = run(&["build", src, "-o", path, "--ascii-stl"]);
    assert_eq!(code, Some(0), "{stderr}");
    assert!(!format!("{stdout}{stderr}").contains("W0517"));
    // The kernel formats the explicit ASCII file, so compare every coordinate.
    let explicit = std::fs::read_to_string(&file).unwrap();
    assert!(explicit.starts_with("solid"));
    assert_eq!(coordinates(&explicit), coordinates(&text));

    std::fs::write(
        &source,
        format!("fn main() {{ process fdm; {part} let plate = box(8mm, 6mm, 4mm); emit plate; }}"),
    )
    .unwrap();
    let parts = dir.join("parts");
    let (code, stdout, stderr) = export(src, &parts);
    assert_eq!(code, Some(0), "{stderr}");
    let report = format!("{stdout}{stderr}");
    let warnings: Vec<_> = report.lines().filter(|l| l.contains("W0517")).collect();
    assert_eq!(warnings.len(), 1, "{report}");
    assert!(warnings[0].contains("far.stl"), "{report}");
    assert_eq!(
        std::fs::read_to_string(parts.join("far.stl")).unwrap(),
        text
    );
    assert_eq!(
        std::fs::metadata(parts.join("plate.stl")).unwrap().len(),
        84 + 50 * 12
    );
    let _ = std::fs::remove_dir_all(dir);
}
