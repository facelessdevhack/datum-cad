//! Bolted plates whose height the construction does not say (#148): where `datum` puts them.
#![cfg(feature = "occt")]

use std::process::Command;

/// Two plates to stack are `6mm` thick and `40mm` wide, with an `8mm` bore.
const BORED: &str = "let bored = bore_hole(cylinder(40mm, 6mm, datum_z()), 8mm, datum_z());";
const PLAIN: &str = "let body = bore_hole(cylinder(40mm, 6mm, datum_z()), 8mm, datum_z());";
const NOTCH: &str = "move(box(6mm, 6mm, 8mm), 17mm, -3mm, -1mm)";

/// The assembly of the plates `makes` (each the body of a builder), bolted one on the next.
fn design(makes: &[String], more: &str) -> String {
    let mut out = String::from("struct Bore { d: Length, fit: FitClass }\n");
    for (i, make) in makes.iter().enumerate() {
        out.push_str(&format!(
            "fn make_{i}() -> Solid {{ {make}\n\
             provide(body.inner, Bore {{ d: 8.0mm, fit: H12 }});\n\
             provide(body.left, Bore {{ d: 8.0mm, fit: H12 }});\n\
             provide(body.tip, Bore {{ d: 8.0mm, fit: H12 }}, \
             move(cylinder(1mm, 0.1mm, datum_z()), 0mm, 0mm, 6mm));\n\
             return body; }}\n"
        ));
    }
    out.push_str("fn m() -> Part {\n");
    let names: Vec<String> = (0..makes.len()).map(|i| format!("p{i}")).collect();
    for (i, name) in names.iter().enumerate() {
        out.push_str(&format!("let {name} = make_{i}();\n"));
    }
    for pair in names.windows(2) {
        for side in ["inner", "left"] {
            out.push_str(&format!(
                "bolt({0}.{side}, {1}.{side}, cap_screw(M8, 40));\n",
                pair[0], pair[1]
            ));
        }
    }
    out.push_str(more);
    out.push_str(&format!(
        "return assembly({}); }}\nfn main() {{ process cnc_mill; emit m(); }}\n",
        names.join(", ")
    ));
    out
}

struct Run {
    code: Option<i32>,
    said: String,
}

fn datum(name: &str, source: &str, args: &[&str]) -> (Run, std::path::PathBuf) {
    let dir = std::path::Path::new(env!("CARGO_TARGET_TMPDIR")).join(format!("stack_{name}"));
    std::fs::create_dir_all(&dir).unwrap();
    std::fs::write(dir.join("m.datum"), source).unwrap();
    // (Nothing of an earlier run stands for what this one writes.)
    if args.first() != Some(&"inspect") {
        let _ = std::fs::remove_file(dir.join("m.step"));
        let _ = std::fs::remove_dir_all(dir.join("out"));
    }
    let out = Command::new(env!("CARGO_BIN_EXE_datum"))
        .args(args)
        .current_dir(&dir)
        .env("NO_COLOR", "1")
        .env("DATUM_GATE_CACHE", "off")
        .env("DATUM_GEOM_CACHE", "off")
        .output()
        .unwrap();
    let said = [out.stdout, out.stderr].concat();
    let run = Run {
        code: out.status.code(),
        said: String::from_utf8_lossy(&said).into_owned(),
    };
    (run, dir)
}

/// The lowest `z` of the first `n` bodies of the built STEP: the plates.
fn feet(name: &str, source: &str, n: usize) -> Vec<f64> {
    let (built, _) = datum(name, source, &["build", "m.datum", "-o", "m.step"]);
    assert_eq!(built.code, Some(0), "{}", built.said);
    let (seen, _) = datum(name, source, &["inspect", "m.step"]);
    let low = |line: &str| {
        let z = line.trim().strip_prefix("box x ")?.split(" z ").nth(1)?;
        z.split("..").next()?.parse::<f64>().ok()
    };
    seen.said.lines().filter_map(low).take(n).collect()
}

fn stands(name: &str, makes: &[String], at: &[f64]) {
    let source = design(makes, "");
    let got = feet(name, &source, at.len());
    let near = got.len() == at.len() && got.iter().zip(at).all(|(a, b)| (a - b).abs() < 1e-3);
    assert!(near, "{name}: {got:?}, not {at:?}");
    let (run, _) = datum(name, &source, &["assembly", "m.datum"]);
    assert!(!run.said.contains("parts collide"), "{}", run.said);
}

fn cut(tool: &str) -> String {
    format!("{BORED} let body = cut(bored, {tool});")
}

#[test]
fn both_forms_of_a_cut_plate_stand_on_each_other() {
    let outer = cut(NOTCH);
    stands("outer", &[outer.clone(), outer], &[0.0, 6.0]);
    let inner = format!(
        "let c = cut(cylinder(40mm, 6mm, datum_z()), {NOTCH}); \
         let body = bore_hole(c, 8mm, datum_z());"
    );
    stands("inner", &[inner.clone(), inner], &[0.0, 6.0]);
}

#[test]
fn three_labelled_plates_stand_on_each_other() {
    let label = cut("move(extrude(text_profile(\"AB\", 5mm), 2mm, datum_z()), 0mm, 12mm, 5mm)");
    stands(
        "label",
        &[label.clone(), label.clone(), label],
        &[0.0, 6.0, 12.0],
    );
}

#[test]
fn a_filleted_plate_stands_on_a_filleted_plate() {
    let filleted = format!("{BORED} let body = fillet(bored, 1mm);");
    stands("fillet", &[filleted.clone(), filleted], &[0.0, 6.0]);
}

#[test]
fn a_tab_stands_in_a_recess_and_a_full_plate_on_its_rim() {
    let recess = cut("move(cylinder(20mm, 3mm, datum_z()), 0mm, 0mm, 4mm)");
    let tab = "let body = cut(bore_hole(cylinder(16mm, 2mm, datum_z()), 8mm, datum_z()), \
               move(box(2mm, 2mm, 4mm), 7mm, -1mm, -1mm));";
    stands("tab", &[recess.clone(), tab.into()], &[0.0, 4.0]);
    stands("rim", &[recess, PLAIN.into()], &[0.0, 6.0]);
}

#[test]
fn a_boss_beside_the_bore_carries_the_plate_on_it() {
    let boss = format!(
        "{BORED} let body = fuse(bored, move(cylinder(4mm, 2mm, datum_z()), 14mm, 0mm, 6mm));"
    );
    stands("boss", &[boss, PLAIN.into()], &[0.0, 8.0]);
}

#[test]
fn a_plate_drawn_where_it_belongs_stays_there() {
    let lower = cut(NOTCH);
    let upper = "let body = move(bore_hole(cylinder(40mm, 6mm, datum_z()), 8mm, datum_z()), \
                 0mm, 0mm, 6mm);";
    let got = feet("drawn", &design(&[lower, upper.into()], ""), 2);
    assert_eq!(got, [0.0, 6.0]);
}

#[test]
fn a_plate_that_rests_on_no_flat_face_has_no_place() {
    // The top of the lower plate is a slope of 3 degrees.
    let slope = cut("move(rotate(box(80mm, 80mm, 20mm), 0, 1, 0, 3deg), -40mm, -40mm, 5mm)");
    let ask = "obligation(point_distance(p0.tip, p1.tip) <= 7mm, cnc_mill);\n";
    let source = design(&[slope, PLAIN.into()], ask);
    for args in [
        &["assembly", "m.datum"][..],
        &["verify", "m.datum"],
        &["build", "m.datum", "-o", "m.step"],
    ] {
        let (run, dir) = datum("slope", &source, args);
        assert_ne!(run.code, Some(0), "{}", run.said);
        assert!(run.said.contains("`p1`"), "{}", run.said);
        assert!(run.said.contains("locator"), "{}", run.said);
        assert!(!dir.join("m.step").exists());
        if args[0] != "build" {
            assert_eq!(run.code, Some(3), "{}", run.said);
        }
    }
}

#[test]
fn a_parametric_export_cannot_follow_a_measured_height() {
    let notched = cut(NOTCH);
    let source = design(&[notched.clone(), notched], "");
    let args = ["export", "m.datum", "--target", "fusion", "-o", "out"];
    let (run, dir) = datum("param", &source, &args);
    assert_ne!(run.code, Some(0), "{}", run.said);
    assert!(run.said.contains("E0369"), "{}", run.said);
    assert!(!dir.join("out").exists(), "{}", run.said);
}
