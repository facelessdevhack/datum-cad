//! Where the parts stand in the exported STEP: a connector seats the part it names whatever the
//! order of the members, and `pocket_to_fit` sinks its pocket in the middle of the base wherever
//! the base is. Every expected box is worked out by hand from the source. Requires the default
//! `occt` feature.

use std::path::{Path, PathBuf};
use std::process::Command;

/// A process-unique scratch directory, created empty.
fn scratch(stem: &str) -> PathBuf {
    let d = std::env::temp_dir().join(format!("datum_cli_seating_{stem}_{}", std::process::id()));
    let _ = std::fs::remove_dir_all(&d);
    std::fs::create_dir_all(&d).expect("scratch dir");
    d
}

/// Run `datum <args...>` in `dir`: (exit code, stdout and stderr).
fn run(dir: &Path, args: &[&str]) -> (Option<i32>, String) {
    let out = Command::new(env!("CARGO_BIN_EXE_datum"))
        .args(args)
        .current_dir(dir)
        .env("DATUM_GATE_CACHE", "off")
        .env("NO_COLOR", "1")
        .output()
        .expect("run datum");
    let text = [&out.stdout, &out.stderr].map(|b| String::from_utf8_lossy(b).into_owned());
    (out.status.code(), text.concat())
}

/// Each body of a STEP file as `datum inspect` measures it: its volume and its box, minimum then
/// maximum corner.
fn bodies(dir: &Path, step: &str) -> Vec<(f64, [f64; 6])> {
    let (code, text) = run(dir, &["inspect", step]);
    assert_eq!(code, Some(0), "{text}");
    let number = |s: &str| {
        s.parse::<f64>()
            .unwrap_or_else(|e| panic!("{s}: {e}\n{text}"))
    };
    let mut volumes = Vec::new();
    let mut boxes = Vec::new();
    for line in text.lines().map(str::trim_start) {
        let words: Vec<&str> = line.split_whitespace().collect();
        match words.as_slice() {
            ["volume", v, ..] => volumes.push(number(v)),
            ["box", "x", x, "y", y, "z", z, ..] => {
                let ends = [x, y, z].map(|r| r.split_once("..").expect("a range"));
                let [x, y, z] = ends.map(|(a, b)| (number(a), number(b)));
                boxes.push([x.0, y.0, z.0, x.1, y.1, z.1]);
            }
            _ => {}
        }
    }
    assert_eq!(volumes.len(), boxes.len(), "{text}");
    volumes.into_iter().zip(boxes).collect()
}

fn assert_box(got: [f64; 6], want: [f64; 6], what: &str) {
    let off = got.iter().zip(want).map(|(a, b)| (a - b).abs());
    assert!(
        off.fold(0.0, f64::max) < 1e-3,
        "{what}: {got:?}, not {want:?}"
    );
}

fn build(dir: &Path, name: &str, src: &str) -> Vec<(f64, [f64; 6])> {
    let (file, step) = (format!("{name}.datum"), format!("{name}.step"));
    std::fs::write(dir.join(&file), src).expect("write the design");
    let (code, text) = run(dir, &["build", &file, "-o", &step]);
    assert_eq!(code, Some(0), "{name}: {text}");
    bodies(dir, &step)
}

const BASE_AND_LID: &str = "struct S { d: Length }
fn main() { process fdm;
    let base = box(30mm, 30mm, 10mm);
    let lid = box(30mm, 30mm, 4mm);
    glue(provide(base.t, S { d: 1mm }, move(box(1mm, 1mm, 1mm), 0mm, 0mm, 10mm)), provide(lid.b, S { d: 1mm }, lid));
    let copy = move(lid, 40mm, 0mm, 0mm);
    let jig = cut(move(box(60mm, 60mm, 6mm), -10mm, -10mm, -3mm), lid);
    obligation(interference(base, lid) <= 0.0, fdm);
";

// Value: protects=the exported file has the part itself in the seat, the copy and the jig where they were built; fails_when=the first member with the part in its construction is seated; why_new=no STEP was measured with a copy or a jig listed first; seam=none; no_claim=none
#[test]
fn the_step_has_the_right_part_in_the_seat_in_every_order() {
    let dir = scratch("order");
    let base = [0.0, 0.0, 0.0, 30.0, 30.0, 10.0];
    let lid = [0.0, 0.0, 10.0, 30.0, 30.0, 14.0];
    let copy = [40.0, 0.0, 0.0, 70.0, 30.0, 4.0];
    let jig = [-10.0, -10.0, -3.0, 50.0, 50.0, 3.0];
    for (name, members, want) in [
        ("copy_first", "base, copy, lid", [base, copy, lid]),
        ("copy_last", "base, lid, copy", [base, lid, copy]),
        ("jig_first", "base, jig, lid", [base, jig, lid]),
    ] {
        let src = format!("{BASE_AND_LID}    emit assembly({members});\n}}\n");
        let got = build(&dir, name, &src);
        assert_eq!(got.len(), 3, "{name}: {got:?}");
        for ((_, got), want) in got.iter().zip(want) {
            assert_box(*got, want, name);
        }
        let (code, text) = run(&dir, &["verify", &format!("{name}.datum")]);
        assert_eq!(code, Some(0), "{name}: {text}");
    }
    let _ = std::fs::remove_dir_all(&dir);
}

// Value: protects=no command writes a file of a design whose connector is not followed; fails_when=build, export or the assembly leave the check out; why_new=the codes are new; seam=none; no_claim=none
#[test]
fn nothing_is_written_where_a_connector_is_not_followed() {
    let dir = scratch("refused");
    for (name, emit, code) in [
        ("moved", "move(union(base, lid), 50mm, 0mm, 0mm)", "E0338"),
        (
            "section",
            "cut(union(base, lid), move(box(40mm, 40mm, 100mm), 15mm, -5mm, -5mm))",
            "E0338",
        ),
        (
            "equal",
            "assembly(base, copy, move(lid, 80mm, 0mm, 0mm))",
            "E0336",
        ),
    ] {
        let file = format!("{name}.datum");
        let src = format!("{BASE_AND_LID}    emit {emit};\n}}\n");
        std::fs::write(dir.join(&file), src).expect("write the design");
        for args in [
            vec!["build", &file, "-o", "out.step"],
            vec!["export", &file, "-o", "out"],
            vec!["assembly", &file],
            vec!["verify", &file],
        ] {
            let (exit, text) = run(&dir, &args);
            assert_eq!(exit, Some(1), "{args:?}: {text}");
            assert!(text.contains(code), "{args:?}: {text}");
        }
        assert!(!dir.join("out.step").exists() && !dir.join("out").exists());
    }
    let _ = std::fs::remove_dir_all(&dir);
}

/// The plug of `examples/vendor`: 12 mm wide, 18 mm high, on the Z axis.
fn with_plug(stem: &str) -> PathBuf {
    let dir = scratch(stem);
    let plug = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../examples/vendor/plug.step");
    std::fs::copy(plug, dir.join("plug.step")).expect("copy the plug");
    dir
}

fn pocketed(base: &str, fit: &str) -> String {
    format!(
        "import_geometry plug \"plug.step\";
fn main() {{ process fdm;
    let block = {base};
    let pocket = pocket_to_fit(block, plug.mate_outer, {fit});
    emit pocket;
}}
"
    )
}

/// The volume the pocket took from the block, which `datum inspect` finds round `middle`.
fn pocket_volume(dir: &Path, name: &str, base: &str, middle: [f64; 2]) -> f64 {
    let plain = format!("fn main() {{ process fdm;\n    emit {base};\n}}\n");
    let whole = build(dir, &format!("{name}_whole"), &plain);
    let cut = build(dir, name, &pocketed(base, "g6"));
    assert_eq!(cut.len(), 1, "{name}: {cut:?}");
    assert_box(cut[0].1, whole[0].1, name);
    // What a pin of the pocket's place and just under its size shares with the block: nothing.
    let probe = format!(
        "{}    let pin = move(cylinder(11.9mm, 200mm, datum_z()), {:?}mm, {:?}mm, -80mm);
    obligation(interference(pocket, pin) <= 0.0, fdm);\n}}\n",
        pocketed(base, "g6").trim_end().trim_end_matches('}'),
        middle[0],
        middle[1]
    );
    let file = format!("{name}_probe.datum");
    std::fs::write(dir.join(&file), probe).expect("write the design");
    let (code, text) = run(dir, &["verify", &file]);
    assert_eq!(code, Some(0), "{name}: {text}");
    whole[0].0 - cut[0].0
}

// Value: protects=the pocket is in the middle of the base wherever the base is and whatever shape it has; fails_when=a base that is no plain box at the origin is taken as one at (0, 0) and 1000 mm high; why_new=every pocket test had a box or a shelled box at the origin; seam=none; no_claim=a base with no material in its middle is refused, not searched
#[test]
fn the_pocket_is_in_the_middle_of_any_base() {
    let dir = with_plug("pocket");
    let plain = pocket_volume(&dir, "plain", "box(60mm, 40mm, 25mm)", [30.0, 20.0]);
    // A pocket of about 12 mm through 25 mm.
    assert!((plain - 2828.0).abs() < 20.0, "{plain}");
    for (name, base, middle) in [
        (
            "moved",
            "move(box(60mm, 40mm, 25mm), 5mm, 0mm, 0mm)",
            [35.0, 20.0],
        ),
        (
            "lifted",
            "move(box(60mm, 40mm, 25mm), -200mm, 70mm, 33mm)",
            [-170.0, 90.0],
        ),
        (
            "holed",
            "cut(box(60mm, 40mm, 25mm), move(cylinder(4mm, 40mm, datum_z()), 6mm, 6mm, -5mm))",
            [30.0, 20.0],
        ),
        (
            "turned",
            "rotate(box(60mm, 40mm, 25mm), 0, 0, 1, 90deg)",
            [-20.0, 30.0],
        ),
        (
            "on_edge",
            "rotate(box(60mm, 25mm, 40mm), 1, 0, 0, 90deg)",
            [30.0, -20.0],
        ),
        ("round", "cylinder(50mm, 25mm, datum_z())", [0.0, 0.0]),
        (
            "fused",
            "fuse(box(60mm, 40mm, 25mm), move(box(20mm, 40mm, 25mm), 55mm, 0mm, 0mm))",
            [37.5, 20.0],
        ),
    ] {
        let volume = pocket_volume(&dir, name, base, middle);
        assert!(
            (volume - plain).abs() < 1e-3,
            "{name}: {volume}, not {plain}"
        );
    }
    let _ = std::fs::remove_dir_all(&dir);
}

// Value: protects=the fit gate measures the plug in its pocket, not somewhere else; fails_when=the seat of the plug and the pocket come from different places, or the seat stays behind when a connector moves the pocket; why_new=a moved base passed with 957 mm of play; seam=none; no_claim=none
#[test]
fn the_fit_is_measured_in_the_pocket_wherever_it_is() {
    let dir = with_plug("fit");
    let verdict = |name: &str, src: &str| {
        let file = format!("{name}.datum");
        std::fs::write(dir.join(&file), src).expect("write the design");
        let (code, text) = run(&dir, &["verify", &file]);
        let measured: Vec<String> = text
            .lines()
            .filter_map(|l| l.split_once("measured ").map(|(_, m)| m.to_string()))
            .collect();
        assert!(!measured.is_empty(), "{name}: {text}");
        (code, measured)
    };
    for fit in ["g6", "p6"] {
        let plain = verdict("plain", &pocketed("box(60mm, 40mm, 25mm)", fit));
        // The press fit cannot hold on the plug as it is, the sliding fit does.
        assert_eq!(plain.0, Some(i32::from(fit == "p6")), "{fit}: {plain:?}");
        let seated = "let foot = move(box(90mm, 90mm, 5mm), 300mm, 0mm, 0mm);
    glue(provide(foot.t, S { d: 1mm }, move(box(1mm, 1mm, 1mm), 310mm, 10mm, 5mm)),
         provide(pocket.b, S { d: 1mm }, box(1mm, 1mm, 1mm)));
    emit assembly(foot, pocket);";
        let in_assembly = pocketed("box(60mm, 40mm, 25mm)", fit)
            .replace("fn main", "struct S { d: Length }\nfn main")
            .replace("emit pocket;", seated);
        for (name, src) in [
            ("moved", pocketed("move(box(60mm, 40mm, 25mm), 5mm, 0mm, 0mm)", fit)),
            ("seated", in_assembly),
            // Where the source has put the plug says nothing about its seat.
            (
                "plug_elsewhere",
                pocketed("box(60mm, 40mm, 25mm)", fit)
                    .replace("let pocket", "let far = move(rotate(plug, 1, 0, 0, 90deg), 500mm, 0mm, 0mm);\n    let pocket")
                    .replace("plug.mate_outer", "far.mate_outer"),
            ),
        ] {
            assert_eq!(verdict(name, &src), plain, "{fit} {name}");
        }
    }
    let _ = std::fs::remove_dir_all(&dir);
}

// Value: protects=a pocket that would remove nothing is an error; fails_when=the empty cut is accepted; why_new=a base open in its middle was cut at the origin; seam=none; no_claim=none
#[test]
fn a_base_that_is_open_in_the_middle_is_refused() {
    let dir = with_plug("open");
    let ring = "cut(cylinder(60mm, 20mm, datum_z()), move(cylinder(30mm, 40mm, datum_z()), 0mm, 0mm, -5mm))";
    std::fs::write(dir.join("ring.datum"), pocketed(ring, "g6")).expect("write the design");
    let (code, text) = run(&dir, &["build", "ring.datum", "-o", "ring.step"]);
    assert_eq!(code, Some(1), "{text}");
    assert!(
        text.contains("E0456") && text.contains("removes nothing"),
        "{text}"
    );
    let _ = std::fs::remove_dir_all(&dir);
}
