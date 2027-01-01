#![cfg(feature = "occt")]

use serde_json::Value;
use std::process::Command;

fn run(src: &str, command: &str, options: &[&str], code: i32) -> String {
    let dir = tempfile::tempdir().expect("design directory");
    run_in(dir.path(), src, command, options, code)
}

fn run_in(dir: &std::path::Path, src: &str, command: &str, options: &[&str], code: i32) -> String {
    let file = dir.join("machine.datum");
    std::fs::write(&file, src).expect("design");
    let out = Command::new(env!("CARGO_BIN_EXE_datum"))
        .arg(command)
        .arg(file)
        .args(options)
        .output()
        .expect("datum");
    let text = String::from_utf8_lossy(&out.stdout).into_owned();
    assert_eq!(
        out.status.code(),
        Some(code),
        "{command}: {text}\n{}",
        String::from_utf8_lossy(&out.stderr)
    );
    text
}

fn check_record(text: &str) -> Value {
    text.lines()
        .filter_map(|line| serde_json::from_str::<Value>(line).ok())
        .find(|v| v["check"] == "obligation")
        .expect("obligation record")
}

#[test]
fn documented_calculation_in_text_and_json() {
    let src = include_str!("../../../docs/AUTHORING.md")
        .split_once("**Calculating with measurements.**")
        .and_then(|(_, s)| s.split_once("```datum\n"))
        .and_then(|(_, s)| s.split_once("```"))
        .expect("calculation example")
        .0;
    assert!(run(src, "check", &[], 0).contains("deferred"));
    let text = run(src, "verify", &["--brief"], 0);
    for value in [
        "volume(a) = 4000mm³",
        "volume(b) = 2000mm³",
        "result 2 >= 1.5",
    ] {
        assert!(text.contains(value), "{text}");
    }
    let record = check_record(&run(src, "verify", &["--json"], 0));
    for (i, name, v) in [(0, "volume(a)", 4000.), (1, "volume(b)", 2000.)] {
        let m = &record["measurements"][i];
        assert_eq!(m["name"], name);
        assert!(m["value"].as_f64().is_some_and(|x| (x - v).abs() < 1e-6));
    }
    assert!(record["result"]
        .as_f64()
        .is_some_and(|x| (x - 2.).abs() < 1e-8));
}

const WALLS: &str = include_str!("fixtures/requirements/walls.datum");
const SLIDES: &str = include_str!("fixtures/requirements/slides.datum");

#[test]
fn proven_touch_at_the_cap() {
    // At 33 mm travel the 12 mm table that starts at 5 mm just touches the cap at 50 mm.
    let src = WALLS.replace("table, walls", "table, cap");
    let record = check_record(&run(&src, "verify", &["--json"], 0));
    assert_eq!(record["basis"], "proven");
    assert_eq!(record["at"], 33.);
    assert_eq!(record["result"], 0.);
}

#[test]
fn tested_on_each_drive() {
    let text = run(SLIDES, "verify", &["--brief"], 0);
    let open = text
        .lines()
        .rev()
        .take(6)
        .find(|line| line.starts_with("TESTED:"))
        .expect("open point");
    assert!(
        open.contains("rail #0") && open.contains("rail #1") && open.contains("together"),
        "{open}"
    );
    let record = check_record(&run(SLIDES, "verify", &["--json"], 0));
    assert_eq!(record["basis"], "tested");
}

#[test]
fn assembly_and_verify_keep_the_open_point() {
    let src = WALLS.replace("33mm, 0mm", "1mm, 0mm").replace(
        "clearance(table, walls) >= 0mm",
        "clearance(table, cap) + 1mm > 0.5mm",
    );
    for command in ["verify", "assembly"] {
        let text = run(&src, command, &["--brief"], 0);
        assert!(
            text.lines()
                .rev()
                .take(6)
                .any(|line| line.starts_with("TESTED:") && line.contains("always(")),
            "{text}"
        );
        let record = check_record(&run(&src, command, &["--json"], 0));
        assert_eq!(record["basis"], "tested");
    }
}

#[test]
fn always_only_wraps_a_measured_comparison() {
    for call in [
        "let x = always(2 > 1);",
        "obligation(always(2 > 1), fdm);",
        "obligation(always(always(volume(b) > 0mm * 1mm * 1mm)), fdm);",
    ] {
        let src = format!("fn main() {{ process fdm; let b = box(2mm,2mm,2mm); {call} emit b; }}");
        run(&src, "check", &[], 1);
    }
    assert!(run(WALLS, "check", &[], 0).contains("deferred"));
    assert!(run(WALLS, "verify", &["--brief"], 1).contains("rail #0 at 0.000mm"));
}

#[test]
fn optimizer_and_fusion_discharge_the_ratio() {
    let src = "fn sized(width: Length = 20mm) -> Solid {
        let a = box(width, 20mm, 10mm);
        let b = box(10mm, 20mm, 10mm);
        obligation(volume(a) / volume(b) >= 1.5, fdm);
        return a;
    }
    fn main() { process fdm; emit sized(); }";
    // Both boxes have the same section, so width / 10 mm must reach 1.5.
    let text = run(
        src,
        "optimize",
        &["--var", "width", "--range", "10..20", "--minimize", "param"],
        0,
    );
    let width: f64 = text
        .split_once("width = ")
        .and_then(|(_, s)| s.split_once("mm"))
        .and_then(|(v, _)| v.parse().ok())
        .expect("width in mm");
    assert!(
        width > 15. && width < 15.01 && text.contains("[FEASIBLE]"),
        "{text}"
    );
    assert!(
        text.contains("15mm") && text.contains("INDETERMINATE"),
        "{text}"
    );
    let out = tempfile::tempdir().expect("export directory");
    let path = out.path().to_str().expect("path");
    let failure = run(
        src,
        "export",
        &["--target", "fusion", "-o", path, "--set", "width=12mm"],
        1,
    );
    assert!(failure.contains("result 1.2 >= 1.5"), "{failure}");
    assert_eq!(std::fs::read_dir(out.path()).expect("output").count(), 0);
    let ok = run(src, "export", &["--target", "fusion", "-o", path], 0);
    assert!(ok.contains("result 2 >= 1.5"), "{ok}");
    assert!(out.path().join("sized.fusion.ts").exists());
}

#[test]
fn single_measurement_text_is_unchanged() {
    let src = "fn main() {
        process fdm;
        let a = box(20mm,20mm,10mm);
        let b = move(box(10mm,20mm,10mm),22mm,0mm,0mm);
        obligation(volume(a) >= 3000 * 1mm * 1mm * 1mm, fdm);
        obligation(clearance(a,b) >= 1mm, fdm);
        emit union(a,b);
    }";
    assert_eq!(run(src,"verify",&["--brief"],0), concat!(
        "OK: union [fdm] compiled; default process fdm\n",
        "PASS: volume(a) >= 3000 * 1mm * 1mm * 1mm [fdm] — measured volume 4000mm³ satisfies required >= 3000mm³\n",
        "PASS: clearance(a, b) >= 1mm [fdm] — measured clearance 2mm satisfies required >= 1mm\n",
        "obligations: 2 passed, 0 failed, 0 indeterminate\n",
        "OK: all obligations discharged against the built geometry\n"
    ));
}

fn records(src: &str, code: i32) -> Vec<Value> {
    let output = run(src, "verify", &["--json"], code);
    output
        .lines()
        .filter_map(|line| serde_json::from_str::<Value>(line).ok())
        .filter(|v| v["check"] == "obligation")
        .collect()
}

#[test]
fn review_self_pair_has_zero_gap() {
    // The car is part of the group, so the gap is zero, within 0.0001 mm of both limits.
    let checks = records(
        include_str!("fixtures/requirements/group-self-solid.datum"),
        3,
    );
    assert_eq!(checks[0]["status"], "indeterminate");
    assert_eq!(checks[1]["status"], "pass");
    assert_eq!(checks[2]["status"], "indeterminate");
    assert_eq!(checks[0]["result"], 0.);
}

#[test]
fn review_same_turn_envelope_for_every_call() {
    // A 15 mm radius reaches a wall 12 mm from the axis. Adding 1 mm to both sides changes nothing.
    let checks = records(include_str!("fixtures/requirements/screw-view.datum"), 1);
    assert_eq!(checks.len(), 4);
    for check in &checks {
        assert_eq!(check["status"], "fail", "{check}");
    }
    assert_eq!(checks[1]["measurements"][0]["value"], 0.);
    assert!(checks[3]["measurements"][0]["value"]
        .as_f64()
        .is_some_and(|v| v > 0.001));
}

#[test]
fn review_sliver_cannot_be_proven_clear() {
    // 0.00001 x 2 x 0.05 = 0.000001 mm³, inside the interference uncertainty band.
    let checks = records(include_str!("fixtures/requirements/sliver-only.datum"), 3);
    assert_eq!(checks[0]["status"], "indeterminate");
    assert_ne!(checks[0]["basis"], "proven");
}

#[test]
fn shared_member_does_not_hide_another_overlap() {
    // At 0.5 mm the distinct pair shares 0.05 x 2 x 0.00001 mm³.
    let src = include_str!("fixtures/requirements/sliver-only.datum")
        .replace(
            "    obligation(always(clearance(car, base)",
            "    let g = union(base,car);\n    obligation(always(clearance(car, g)",
        )
        .replace("emit assembly(base, car);", "emit g;");
    let c = records(&src, 3);
    assert_eq!(c[0]["status"], "indeterminate");
}

#[test]
fn review_midpoint_witness() {
    // At 0.0625 mm, two 0.027 mm slabs overlap by 0.027 - 0.0125 mm on 1 mm².
    let design = include_str!("fixtures/requirements/mid-0.datum");
    let checks = records(design, 1);
    assert_eq!(checks[0]["status"], "fail");
    assert!(checks[0]["result"].as_f64().is_some_and(|v| v > 0.005));
    assert!(checks[0]["at"]
        .as_f64()
        .is_some_and(|v| v > 0.023 && v < 0.077));
    let assembly = check_record(&run(design, "assembly", &["--json"], 1));
    assert_eq!(assembly["status"], "fail");
    assert_eq!(assembly["at"], checks[0]["at"]);
}

#[test]
fn review_sweep_uses_measurement_band() {
    // At 1 mm travel the table reaches 18 mm. The cap starts at 19 mm.
    let src = WALLS
        .replace("33mm, 0mm", "1mm, 0mm")
        .replace("50mm", "19mm")
        .replace("table, walls) >= 0mm", "table, cap) > 0.99995mm");
    let checks = records(&src, 3);
    assert_eq!(checks[0]["status"], "indeterminate");
    assert_ne!(checks[0]["basis"], "proven");
}

#[test]
fn review_constant_zero_is_exact() {
    // The 12 mm overhang occupies 12 x 8 x 4 = 384 mm³ of the wall.
    let src = WALLS
        .replace("33mm, 0mm", "1mm, 0mm")
        .replace(">= 0mm", ">= 0mm + 0mm");
    let checks = records(&src, 1);
    assert!(checks[0]["text"]
        .as_str()
        .is_some_and(|s| s.contains("384mm³ overlap")));
}

#[test]
fn review_one_pose_without_drive() {
    // Two 2 mm cubes, with a 1 mm gap and equal volumes.
    let c = records(
        include_str!("fixtures/requirements/no-drive-glued.datum"),
        1,
    );
    assert_eq!(c[0]["status"], "fail");
    assert_eq!(c[1]["basis"], "proven");
    assert_eq!(c[2]["status"], "fail");
    for check in &c {
        assert_eq!(check["result"], 1.);
    }
}

#[test]
fn fixed_calculations_keep_the_single_pose_rules() {
    // 2³ / 2 = 4 mm³. Single scaled comparisons have their ordinary equality tolerance.
    let src = include_str!("fixtures/requirements/no-drive-glued.datum");
    let (start, _) = src.split_once("    obligation").expect("glued cubes");
    let src = format!(
        "{start}
        obligation(volume(a) / 2 == 4 * 1mm * 1mm * 1mm, fdm);
        obligation(always(volume(a) / 2 == 4 * 1mm * 1mm * 1mm), fdm);
        emit assembly(a,b); }}"
    );
    let c = records(&src, 0);
    assert_eq!(c[0]["status"], c[1]["status"]);
    let src = include_str!("fixtures/requirements/stationary.datum").replace(
        "clearance(base, p) >= 4mm",
        "clearance(base, p) + 1mm >= 5mm",
    );
    let c = records(&src, 1);
    assert_eq!(c[0]["basis"], "proven");
}

#[test]
fn review_fixed_gap_beside_a_rail() {
    // The glued bracket at 10 mm stays 10 - (3 + 2) = 5 mm from the base.
    let c = records(include_str!("fixtures/requirements/stationary.datum"), 1);
    assert_eq!(c[0]["basis"], "proven");
    assert_eq!(c[0]["result"], 5.);
    assert_eq!(c[1]["status"], "fail");
}

#[test]
fn review_short_arm_inside_external_walls() {
    // The shortened arm reaches 18 + 10 = 28 mm inside the 30 mm wall at all heights.
    let src = WALLS
        .replace("24mm, 8mm", "10mm, 8mm")
        .replace("33mm, 0mm", "1mm, 0mm");
    let c = records(&src, 0);
    assert_eq!(c[0]["basis"], "proven");
    assert!(c[0]["result"]
        .as_f64()
        .is_some_and(|v| (v - 2.).abs() < 1e-6));
}

#[test]
fn review_tight_slides_keep_open_point() {
    // 16 - 2 - 8 = 6 mm with one drive parked, but zero with both out.
    let c = records(&SLIDES.replace(">= 1mm", ">= 5.99mm"), 3);
    assert_eq!(c[0]["basis"], "tested");
    let point = c[0]["open_point"].as_str().expect("combinations");
    assert!(point.contains("rail #0") && point.contains("rail #1"));
}

#[test]
fn review_json_has_numeric_result_range() {
    // Remaining material is between zero and the 4000 mm³ blank. The divisor is 2000 mm³.
    let c = records(include_str!("fixtures/requirements/blank-range.datum"), 0);
    let bounds = &c[0]["result_range"];
    assert!(
        bounds[0].as_f64().is_some_and(|v| v <= 0. && v > -0.001),
        "{bounds}"
    );
    assert!(
        bounds[1]
            .as_f64()
            .is_some_and(|v| (2. ..2.001).contains(&v)),
        "{bounds}"
    );
}

#[test]
fn review_assembly_shares_the_sweep() {
    // One ranged rail, one emitted machine.
    let src = WALLS.replace("33mm, 0mm", "1mm, 0mm").replace(
        "clearance(table, walls) >= 0mm",
        "clearance(table, cap) + 1mm > 0.5mm",
    );
    let dir = tempfile::tempdir().expect("design directory");
    let file = dir.path().join("machine.datum");
    std::fs::write(&file, src).expect("design");
    let out = Command::new(env!("CARGO_BIN_EXE_datum"))
        .arg("assembly")
        .arg(file)
        .arg("--brief")
        .env("DATUM_GATE_CACHE", "off")
        .env("DATUM_ASSEMBLY_PROFILE", "1")
        .output()
        .expect("datum");
    let log = String::from_utf8_lossy(&out.stderr);
    assert!(out.status.success(), "{log}");
    assert!(String::from_utf8_lossy(&out.stdout).contains("TESTED:"));
    assert_eq!(log.matches("motion: the build pose:").count(), 1);
}

#[test]
fn copies_washers_and_reference_volumes_keep_their_scope() {
    // The original box ends at x = 2. Its copy ends at 10 and the second box starts there.
    let copies = r#"fn main() {
    process fdm;
    let a = box(2mm, 2mm, 2mm);
    let b = move(box(2mm, 2mm, 2mm), 10mm, 0mm, 0mm);
    let copy = move(a, 8mm, 0mm, 0mm);
    obligation(clearance(a,b) >= 7mm, fdm);
    obligation(clearance(a,b) + 1mm >= 8mm, fdm);
    emit assembly(a,b,copy);
}"#;
    let c = records(copies, 0);
    assert_eq!(c[1]["result"], 9.);
    // The 4 mm plate separates the base and rib. The washer is separate hardware.
    let washer = r#"struct Seat { d: Length }
fn main() {
    process fdm;
    let base = box(30mm, 30mm, 12mm);
    let plate = move(box(30mm, 30mm, 4mm), 0mm, 0mm, 12mm);
    let rib = move(box(5mm, 10mm, 6mm), 18.55mm, 10mm, 16mm);
    let at = move(cylinder(1mm, 1mm, datum_z()), 15mm, 15mm, 12mm);
    let on = move(cylinder(1mm, 1mm, datum_z()), 22mm, 15mm, 16mm);
    bolt(provide(base.thread, Seat { d: 4mm }, at), provide(plate.hole, Seat { d: 4mm }, at), cap_screw(M4, 12), plain_washer(M4));
    glue(provide(plate.top, Seat { d: 1mm }, on), provide(rib.foot, Seat { d: 1mm }, on));
    obligation(clearance(base,rib) >= 3mm,fdm);
    obligation(clearance(base,rib) + 1mm >= 4mm,fdm);
    emit assembly(base, plate, rib);
}"#;
    let c = records(washer, 0);
    assert_eq!(c[1]["result"], 5.);
    // Without and with the reference box, 1000 and 2000 mm³ straddle 1500 mm³.
    let reference = r#"fn main() {
    process fdm;
    let a = box(10mm, 10mm, 10mm);
    let b = reference(move(box(10mm, 10mm, 10mm), 12mm, 0mm, 0mm));
    let g = union(a, b);
    let mm3 = 1mm * 1mm * 1mm;
    obligation(volume(g) <= 1500 * mm3, fdm);
    obligation(volume(g) + 10 * mm3 <= 1510 * mm3, fdm);
    emit g;
}"#;
    let c = records(reference, 3);
    assert!(c.iter().all(|v| v["status"] == "indeterminate"));
}

#[test]
fn calculated_gap_uses_the_same_seat() {
    // A fitted plug has less than 1 mm clearance. Adding 1 mm leaves the result below 2 mm.
    let dir = tempfile::tempdir().expect("pocket");
    let plug = dir.path().join("plug.step");
    run_in(
        dir.path(),
        "fn main() { emit cylinder(20mm, 15mm, datum_z()); }",
        "build",
        &["-o", plug.to_str().expect("path")],
        0,
    );
    let src = r#"import_geometry plug "plug.step";
fn main() {
    process fdm;
    let pocket = pocket_to_fit(box(60mm, 40mm, 25mm), plug.mate_outer, g6);
    obligation(clearance(pocket,plug) <= 1mm,fdm);
    obligation(clearance(pocket,plug) + 1mm <= 2mm,fdm);
    emit pocket;
}"#;
    let text = run_in(dir.path(), src, "verify", &["--brief"], 0);
    assert!(text.contains("4 passed"), "{text}");
}

#[test]
fn an_unresolved_pose_blocks_a_constant_ratio() {
    // At -3° the two 30 mm cranks lie on the line through their pivots.
    // The volume ratio is one, but the linkage has no determined branch through that pose.
    let c = records(include_str!("fixtures/requirements/linkage.datum"), 3);
    assert_eq!(c[0]["status"], "indeterminate");
    assert_ne!(c[0]["basis"], "proven");
}
