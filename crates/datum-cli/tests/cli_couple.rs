use std::process::Command;

const GENEVA: &str = concat!(env!("CARGO_MANIFEST_DIR"), "/../../examples/geneva.datum");
const HIT: &str = concat!(
    env!("CARGO_MANIFEST_DIR"),
    "/../datum-core/tests/fixtures/couple_stop.datum"
);

fn run(args: &[&str]) -> (i32, String) {
    let output = Command::new(env!("CARGO_BIN_EXE_datum"))
        .args(args)
        .env("DATUM_GATE_CACHE", "off")
        .output()
        .expect("run datum");
    let text = format!(
        "{}{}",
        String::from_utf8_lossy(&output.stdout),
        String::from_utf8_lossy(&output.stderr)
    );
    assert!(!text.contains("panicked"), "{text}");
    (output.status.code().expect("exit code"), text)
}

#[test]
fn json_poses_include_the_follower() {
    let (code, text) = run(&["assembly", HIT, "--json", "--poses", "36"]);
    assert_eq!(code, 1, "{text}");
    let rows: Vec<serde_json::Value> = text
        .lines()
        .filter_map(|s| serde_json::from_str(s).ok())
        .collect();
    let motion = rows.iter().find(|r| r["kind"] == "motion").expect("motion");
    assert_eq!(
        motion["assumptions"][0],
        "ASSUMED: motion of slideway with turn (nothing in the design is seen to drive it)"
    );
    assert_eq!(motion["status"], "fail");
    assert_eq!(motion["joints"][1]["highest"], 5.0);
    let poses: Vec<_> = rows.iter().filter(|r| r["kind"] == "pose").collect();
    assert_eq!(poses.len(), 36);
    // The second pose is 360° / 35. At 10 mm/degree past 10°, travel is 20/7 mm.
    let p = poses[1];
    let position = p["joints"][1]["value"].as_f64().expect("follower position");
    let shift = p["bodies"][2]["shift_mm"][2].as_f64().expect("carriage z");
    assert!(
        (position - 20.0 / 7.0).abs() < 1e-6 && (shift - position).abs() < 1e-6,
        "{p}"
    );
    assert_eq!(poses[2]["joints"][1]["value"], 0.0);
}

#[test]
fn verify_and_simulate_cannot_clear_the_short_stroke() {
    for args in [
        vec!["verify", HIT, "--brief"],
        vec!["simulate", HIT, "--motion"],
    ] {
        let (code, text) = run(&args);
        assert_eq!(code, 1, "{text}");
        assert!(
            text.contains("ASSUMED: motion of slideway with turn")
                && text.contains("assumes motion of slideway with turn")
                && text.contains("10.3"),
            "{text}"
        );
    }
}

#[test]
fn couple_help_and_example() {
    for (args, words) in [
        (
            vec!["help", "couple"],
            vec![
                "couple(leader, follower",
                "8mm",
                "360deg",
                "ASSUMED",
                "lift",
            ],
        ),
        (
            vec!["check", GENEVA],
            vec!["ASSUMED: motion of step with turn"],
        ),
    ] {
        let (code, text) = run(&args);
        assert_eq!(code, 0, "{text}");
        assert!(words.iter().all(|w| text.contains(w)), "{text}");
    }
}

#[test]
fn formula_changes_invalidate_cached_motion_and_poses() {
    let dir = tempfile::tempdir().expect("project");
    let file = dir.path().join("cam.datum");
    let base = std::fs::read_to_string(HIT).expect("fixture").replace(
        "[(0deg,0mm),(10deg,0mm),(10.5deg,5mm),(11deg,0mm),(360deg,0mm)]",
        "lift",
    );
    // Peak lift is twice the amplitude. The stop begins 3 mm above the sled.
    for (amplitude, status) in [(1.0, "pass"), (2.5, "fail"), (1.0, "pass")] {
        std::fs::write(
            &file,
            format!("fn lift(a: Angle) -> Length {{ return {amplitude}mm * (1-cos(a)); }}\n{base}"),
        )
        .expect("design");
        let cached = |cmd, args: &[&str]| {
            Command::new(env!("CARGO_BIN_EXE_datum"))
                .arg(cmd)
                .arg(&file)
                .args(args)
                .env("DATUM_GATE_CACHE", dir.path().join("cache"))
                .output()
                .expect("run datum")
        };
        let check = cached("verify", &["--brief"]);
        assert_eq!(
            check.status.code(),
            Some(i32::from(status == "fail")),
            "{check:?}"
        );
        let out = cached("assembly", &["--json", "--poses", "5"]);
        let text = format!(
            "{}{}",
            String::from_utf8_lossy(&out.stdout),
            String::from_utf8_lossy(&out.stderr)
        );
        let rows: Vec<serde_json::Value> = text
            .lines()
            .filter_map(|s| serde_json::from_str(s).ok())
            .collect();
        let m = rows
            .iter()
            .find(|r| r["kind"] == "motion")
            .unwrap_or_else(|| panic!("{text}"));
        assert_eq!(m["status"], status, "{text}");
        assert!(m["assumptions"][0]
            .as_str()
            .is_some_and(|s| s.contains("slideway with turn")));
        let p = rows
            .iter()
            .filter(|r| r["kind"] == "pose")
            .nth(1)
            .expect("quarter turn");
        let y = p["joints"][1]["value"].as_f64().expect("lift");
        assert!((y - amplitude).abs() < 1e-8, "{p}");
    }
}

#[test]
fn the_second_coaxial_hinge_has_the_same_sweep() {
    let path = concat!(
        env!("CARGO_MANIFEST_DIR"),
        "/../datum-core/tests/fixtures/couple_cut_leader.datum"
    );
    let (code, text) = run(&["verify", path, "--brief"]);
    assert_eq!(code, 0, "{text}");
    assert!(
        text.contains("ASSUMED: motion of pivot #1")
            && text.contains("assumes motion of travel with cut"),
        "{text}"
    );
}

#[test]
fn range_witness_keeps_the_subdivision_of_a_degree() {
    let temp = tempfile::tempdir().expect("directory");
    let path = temp.path().join("peak.datum");
    let source=std::fs::read_to_string(HIT).expect("fixture").replace(
        "[(0deg,0mm),(10deg,0mm),(10.5deg,5mm),(11deg,0mm),(360deg,0mm)]",
        "concat([(i*0.01deg,0mm) for i in 0..401],[(4.001deg,0mm),(4.002deg,8mm),(4.003deg,0mm),(360deg,0mm)])");
    std::fs::write(&path, source).expect("design");
    let (code, text) = run(&["verify", path.to_str().expect("path"), "--brief"]);
    assert_eq!(code, 1, "{text}");
    assert!(
        text.contains("driver 4.002°") && text.contains("8.000mm"),
        "{text}"
    );
}

#[test]
fn coupled_drives_use_one_open_point_even_after_replay() {
    let dir = tempfile::tempdir().expect("folder");
    let path = dir.path().join("turn.datum");
    let src = include_str!("../../datum-core/tests/fixtures/couple_stop.datum")
        .replace("0mm,0mm,4mm", "0mm,0mm,9mm")
        .replace(
            "emit assembly",
            "obligation(always(clearance(stop,sled)>=0mm),fdm); emit assembly",
        );
    std::fs::write(&path, src).expect("fixture");
    // Height 1 + 5 mm of travel leaves at least 3 mm to the stop.
    for _ in 0..2 {
        let out = Command::new(env!("CARGO_BIN_EXE_datum"))
            .arg("verify")
            .arg(&path)
            .args(["--proven", "--json"])
            .env("DATUM_GATE_CACHE", dir.path().join("cache"))
            .output()
            .expect("datum");
        let text = String::from_utf8_lossy(&out.stdout);
        let rows: Vec<serde_json::Value> = text
            .lines()
            .filter_map(|s| serde_json::from_str(s).ok())
            .collect();
        assert_eq!(out.status.code(), Some(3), "{text}");
        for name in ["motion", "obligation"] {
            let item = rows.iter().find(|r| r["check"] == name).expect("record");
            assert_eq!(item["basis"], "assumed", "{text}");
        }
        let count = rows
            .iter()
            .filter(|r| {
                r["kind"] == "open"
                    && r["what"]
                        .as_str()
                        .is_some_and(|s| s.starts_with("motion of slideway"))
            })
            .count();
        assert_eq!(count, 1, "{text}");
        assert_eq!(rows.last().expect("counts")["assumed"], 2, "{text}");
    }
}

#[test]
fn prescribed_motion_refuses_strict_files() {
    let cam = concat!(
        env!("CARGO_MANIFEST_DIR"),
        "/../../examples/cam_follower.datum"
    );
    let dir = tempfile::tempdir().expect("directory");
    let out = dir.path().join("cam.step");
    let (rc, text) = run(&[
        "assembly",
        cam,
        "--proven",
        "-o",
        out.to_str().expect("path"),
    ]);
    assert_eq!(rc, 3, "{text}");
    assert!(
        text.contains("ASSUMED: motion of lift with turn") && !out.exists(),
        "{text}"
    );
}

#[test]
fn the_cam_lifts_three_mm_and_returns() {
    let cam = concat!(
        env!("CARGO_MANIFEST_DIR"),
        "/../../examples/cam_follower.datum"
    );
    let (rc, text) = run(&["assembly", cam, "--poses", "3", "--json"]);
    assert_eq!(rc, 0, "{text}");
    let rows: Vec<serde_json::Value> = text
        .lines()
        .filter_map(|s| serde_json::from_str(s).ok())
        .collect();
    let poses: Vec<_> = rows.iter().filter(|r| r["kind"] == "pose").collect();
    assert_eq!(poses.len(), 3);
    // Opposite sides of the 1.5 mm eccentric differ by twice its offset.
    for (pose, mm) in poses.iter().zip([0., 3., 0.]) {
        assert_eq!(pose["joints"][1]["value"], mm);
    }
    assert_eq!(rows.last().expect("counts")["assumed"], 1);
    let sweep = rows.iter().find(|r| r["kind"] == "motion").expect("motion");
    assert_eq!(sweep["basis"], "assumed");
}

#[test]
fn common_drives_name_couple() {
    for topic in ["leadscrew", "ball screw", "cam", "Geneva", "belt"] {
        let (rc, text) = run(&["help", topic]);
        assert_eq!(rc, 0);
        assert!(text.contains("`couple`"), "{topic}: {text}");
    }
    let (_, source) = run(&["help", "links::leadscrew"]);
    assert!(
        source.contains("couple(shaft, nut, lead / 360deg)"),
        "{source}"
    );
}

#[test]
fn the_distance_to_a_follower_inherits_the_law() {
    let dir = tempfile::tempdir().expect("folder");
    let file = dir.path().join("distance.datum");
    // A turn of the shaft advances the sled 8 mm.
    let src = r#"
struct Fit { d: Length }
fn main() {
    process fdm;
    let base = box(5mm, 6mm, 1mm);
    let shaft = move(box(6mm, 5mm, 1mm), 0mm, 0mm, 1mm);
    let sled = move(box(7mm, 5mm, 1mm), 0mm, 0mm, 5mm);
    let mark = cylinder(1mm, 1mm, datum_z());
    let bore = cylinder(2mm, 1mm, datum_z());
    let a = provide(base.upper, Fit { d: 1mm }, mark);
    let b = provide(shaft.lower, Fit { d: 2mm }, bore);
    let c = provide(base.post, Fit { d: 1mm }, mark);
    let d = provide(sled.lower, Fit { d: 2mm }, bore);
    let turn = pivot(a,b,0deg,360deg);
    let travel = rail(c,d,0mm,12mm);
    couple(turn,travel,8mm/360deg); obligation(point_distance(a,d,(a,b,360deg)) <= 8.1mm,fdm);
    emit assembly(base,shaft,sled);
}
"#;
    std::fs::write(&file, src).expect("fixture");
    let (rc, text) = run(&["check", file.to_str().expect("path"), "--json"]);
    assert_eq!(rc, 0, "{text}");
    let rows: Vec<serde_json::Value> = text
        .lines()
        .filter_map(|s| serde_json::from_str(s).ok())
        .collect();
    let location = rows
        .iter()
        .find(|r| r["kind"] == "place_requirement")
        .expect("position");
    assert_eq!(location["value"], 8.);
    assert_eq!(location["basis"], "assumed", "{text}");
}
