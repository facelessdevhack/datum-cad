use std::process::Command;

const MAGNET: &str = r#"
struct Fit { d: Length }
fn main() {
    process fdm;
    let base = box(8mm,6mm,2mm);
    let lid = move(box(8mm,6mm,1mm),0mm,0mm,3mm);
    let m = cylinder(1mm,1mm,datum_z());
    let a = provide(base.seat, Fit { d: 1mm },m);
    let b = provide(lid.face, Fit { d: 1mm },m);
    assume(link(a,b), "a magnet holds it");
    emit assembly(base,lid);
}
"#;

fn run(dir: &std::path::Path, code: &str, args: &[&str], want: i32) -> String {
    std::fs::write(dir.join("main.datum"), code).expect("fixture");
    let out = Command::new(env!("CARGO_BIN_EXE_datum"))
        .current_dir(dir)
        .env("DATUM_GATE_CACHE", dir.join("cache"))
        .env(
            "DATUM_ASSEMBLY_PROFILE",
            if args.contains(&"--proven") { "1" } else { "0" },
        )
        .arg(args[0])
        .arg("main.datum")
        .args(&args[1..])
        .output()
        .expect("datum");
    let text = format!(
        "{}{}",
        String::from_utf8_lossy(&out.stdout),
        String::from_utf8_lossy(&out.stderr)
    );
    assert_eq!(out.status.code(), Some(want), "{args:?}: {text}");
    text
}

#[test]
fn assumptions_never_hide_collisions_or_clearance_failures() {
    let dir = tempfile::tempdir().expect("directory");
    let overlap = MAGNET.replace("0mm,3mm", "0mm,1.5mm");
    let bad = run(dir.path(), &overlap, &["assembly"], 1);
    assert!(bad.to_lowercase().contains("colli"), "{bad}");
    let demand = MAGNET.replace(
        "emit assembly",
        "obligation(clearance(base,lid) >= 2mm,fdm); emit assembly",
    );
    let bad = run(dir.path(), &demand, &["verify"], 1);
    assert!(bad.contains("FAIL") && bad.contains("clearance"), "{bad}");
}

#[test]
fn all_commands_report_open_points_even_in_brief() {
    let dir = tempfile::tempdir().expect("directory");
    for cmd in ["check", "assembly", "verify", "build", "export"] {
        let mut args = vec![cmd, "--brief"];
        if cmd == "export" {
            args.extend(["-o", "parts"]);
        }
        if cmd == "build" {
            args.extend(["-o", "part.step"]);
        }
        let text = run(dir.path(), MAGNET, &args, 0);
        assert!(
            text.contains("ASSUMED") && text.contains("a magnet holds it"),
            "{cmd}: {text}"
        );
        args.push("--json");
        let text = run(dir.path(), MAGNET, &args, 0);
        let records = text
            .lines()
            .filter_map(|line| serde_json::from_str::<serde_json::Value>(line).ok())
            .collect::<Vec<_>>();
        assert!(
            records
                .iter()
                .filter(|v| v["kind"] == "check")
                .all(|v| v["basis"].is_string()),
            "{text}"
        );
        let result = records
            .iter()
            .find(|v| v["kind"] == "result")
            .expect("result");
        assert_eq!(result["assumed"], 1, "{text}");
    }
}

#[test]
fn proven_refuses_before_writing_even_on_repeat() {
    let dir = tempfile::tempdir().expect("directory");
    let parts = dir.path().join("parts");
    std::fs::create_dir(&parts).expect("folder");
    let original = parts.join("base.step");
    std::fs::write(&original, b"old file").expect("old file");
    for attempt in 0..2 {
        let output = run(
            dir.path(),
            MAGNET,
            &["export", "--proven", "-o", "parts"],
            3,
        );
        if attempt == 1 && cfg!(unix) {
            assert!(
                output.contains("link and assumption checks reused"),
                "{output}"
            );
        }
        assert_eq!(std::fs::read(&original).expect("old file"), b"old file");
        assert_eq!(std::fs::read_dir(&parts).expect("intact").count(), 1);
    }
    for cmd in ["check", "verify", "assembly", "build"] {
        run(dir.path(), MAGNET, &[cmd, "--proven"], 3);
    }
    std::fs::write(dir.path().join("datum.toml"), "[check]\nproven = true\n").expect("config");
    run(dir.path(), MAGNET, &["export", "-o", "parts"], 3);
    assert_eq!(std::fs::read(&original).expect("old file"), b"old file");
    assert_eq!(std::fs::read_dir(&parts).expect("intact").count(), 1);
}

#[test]
fn proven_checks_ordinary_clearance_before_writing() {
    let dir = tempfile::tempdir().expect("directory");
    let source = MAGNET.replace(
        "assume(link(a,b), \"a magnet holds it\");",
        "glue(a,b); obligation(clearance(base,lid) >= 2mm,fdm);",
    );
    run(dir.path(), &source, &["export", "--proven", "-o", "out"], 1);
    assert!(!dir.path().join("out").exists());
    run(
        dir.path(),
        &source,
        &["export", "--proven", "--no-check-obligations", "-o", "out"],
        1,
    );
    assert!(!dir.path().join("out").exists());
}

#[test]
fn fusion_keeps_the_pose_and_strict_writes_nothing() {
    let dir = tempfile::tempdir().expect("directory");
    let source = MAGNET
        .replace("link(a,b)", "link(a,b,slide_x(0mm,3mm,2mm))")
        .replace("fn main() {", "fn product() -> Part {")
        .replace("    process fdm;", "")
        .replace("emit assembly(base,lid);", "return assembly(base,lid);");
    let src = format!("{source}\nfn main() {{ process fdm; emit product(); }}");
    let normal = run(
        dir.path(),
        &src,
        &["export", "--target", "fusion", "-o", "fusion"],
        0,
    );
    assert!(
        normal.contains("W0910") && normal.contains("slide_x"),
        "{normal}"
    );
    run(
        dir.path(),
        &src,
        &["export", "--target", "fusion", "--strict", "-o", "strict"],
        1,
    );
    assert!(!dir.path().join("strict").exists());
}

#[test]
fn static_consumers_say_what_they_omit() {
    let dir = tempfile::tempdir().expect("directory");
    let drawing = run(dir.path(), MAGNET, &["draw", "-o", "view.svg"], 0);
    assert!(
        drawing.contains("link") && drawing.contains("pose"),
        "{drawing}"
    );
    let robot = run(dir.path(), MAGNET, &["robot-plan", "-o", "plan.json"], 3);
    assert!(
        robot.contains("link") && !dir.path().join("plan.json").exists(),
        "{robot}"
    );
}

#[test]
fn legacy_holds_still_require_their_proofs() {
    let dir = tempfile::tempdir().expect("directory");
    let rest = MAGNET.replace("link(a,b)", "rest(a,b)");
    let gap = run(dir.path(), &rest, &["verify"], 1);
    assert!(gap.contains("E0786"), "{gap}");
    let touching = rest.replace("0mm,3mm", "0mm,2mm");
    let pass = run(dir.path(), &touching, &["verify", "--proven"], 0);
    assert!(
        pass.contains("W0635") && !pass.contains("TESTED") && !pass.contains("ASSUMED"),
        "{pass}"
    );
}

#[test]
fn an_assumed_pivot_can_still_slide_off() {
    let dir = tempfile::tempdir().expect("directory");
    let src = r#"
fn main() {
    process fdm;
    let shaft = cylinder(6mm,10mm,datum_z());
    let bore = cylinder(6.6mm,10mm,datum_z());
    let hub = cut(cylinder(12mm,8mm,datum_z()),bore);
    assume(pivot(shaft,bore,-30deg,30deg), "a retaining ring");
    emit assembly(shaft,hub);
}
"#;
    let bad = run(dir.path(), src, &["verify"], 1);
    assert!(bad.contains("E0366"), "{bad}");
}

#[test]
fn an_unstopped_link_fails_and_names_the_push() {
    let dir = tempfile::tempdir().expect("directory");
    let src = MAGNET.replace("assume(link(a,b), \"a magnet holds it\");", "link(a,b);");
    let text = run(dir.path(), &src, &["verify", "--brief"], 1);
    assert!(
        text.contains("E0638") && text.contains("went 2 mm and met nothing"),
        "{text}"
    );
    let assembly = run(dir.path(), &src, &["assembly", "--brief"], 1);
    assert!(
        !assembly.contains("fully constrained")
            && !assembly.contains("every sub-part is constrained"),
        "{assembly}"
    );
}

const SLOT: &str = r#"
struct Fit { d: Length }
fn main() {
    process fdm;
    let stock = move(box(24mm,12mm,4mm),-12mm,-6mm,0mm);
    let slot = cut(stock,move(box(24mm,6.3mm,6mm),-9mm,-3.15mm,-1mm));
    let pin = cylinder(6mm,4mm,datum_z());
    let mark = cylinder(1mm,1mm,datum_z());
    let a = provide(slot.slot,Fit { d: 6.3mm },mark);
    let b = provide(pin.pin,Fit { d: 6mm },mark);
    assume(link(a,b,slide_x(0mm,4mm,0mm)), "a linear bearing");
    link(a,b,slide_x(),slide_z(),turn_x(),turn_y(),turn_z());
    emit assembly(slot,pin);
}
"#;

#[test]
fn a_bound_on_the_gap_still_needs_the_tested_slot() {
    // At every X, the gap to either wall is (6.3 - 6) / 2 = 0.15 mm.
    let src = SLOT.replace(
        r#"assume(link(a,b,slide_x(0mm,4mm,0mm)), "a linear bearing");"#,
        "let x = rotate(mark,0,1,0,90deg);
         rail(provide(slot.guide, Fit { d: 6mm }, x), provide(pin.hub, Fit { d: 6.3mm }, x),0mm,1mm,0mm);
         obligation(always(clearance(slot,pin)>=0mm),fdm);",
    );
    let dir = tempfile::tempdir().expect("directory");
    let text = run(dir.path(), &src, &["verify", "--json", "--proven"], 3);
    let records: Vec<serde_json::Value> = text
        .lines()
        .filter_map(|line| serde_json::from_str(line).ok())
        .collect();
    let check = records
        .iter()
        .find(|r| r["check"] == "obligation")
        .expect("gap");
    assert_eq!(check["basis"], "tested");
    assert!(check["result"]
        .as_f64()
        .is_some_and(|v| (v - 0.15).abs() < 1e-6));
    // Both the push and the bound depending on it are open.
    assert_eq!(records.last().expect("result")["tested"], 2);
}

#[test]
fn tested_play_reaches_the_gate_and_the_last_lines() {
    let dir = tempfile::tempdir().expect("directory");
    let source = SLOT;
    let text = run(dir.path(), source, &["verify", "--brief"], 0);
    assert!(
        text.contains("ASSUMED:") && text.contains("0.150 mm at 33 positions"),
        "{text}"
    );
    let out = run(
        dir.path(),
        source,
        &["export", "--proven", "-o", "parts"],
        3,
    );
    assert!(
        out.contains("if the assumed supports hold") && !dir.path().join("parts").exists(),
        "{out}"
    );
}
