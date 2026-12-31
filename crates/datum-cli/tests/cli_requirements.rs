#![cfg(feature = "occt")]

use serde_json::Value;
use std::process::Command;

fn run(src: &str, command: &str, options: &[&str], code: i32) -> String {
    let dir = tempfile::tempdir().expect("design directory");
    let file = dir.path().join("machine.datum");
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
