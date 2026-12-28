//! `point_distance`, `frame_angle` and `backtrack` through the commands: the same verdict from
//! `check`, `verify` and `assembly`, and no file where a part is not where it has to be.
#![cfg(feature = "occt")]

use std::path::Path;
use std::process::Command;

use serde_json::{json, Value};

/// Exit code and everything printed.
fn datum(dir: &Path, args: &[&str]) -> (Option<i32>, String) {
    let out = Command::new(env!("CARGO_BIN_EXE_datum"))
        .args(args)
        .current_dir(dir)
        .env("DATUM_GATE_CACHE", "off")
        .output()
        .unwrap();
    let text = [out.stdout, out.stderr].map(|t| String::from_utf8(t).unwrap());
    (out.status.code(), text.concat())
}

fn records(text: &str, kind: &str) -> Vec<Value> {
    (text.lines())
        .filter_map(|l| serde_json::from_str::<Value>(l).ok())
        .filter(|r| r["kind"] == kind)
        .collect()
}

/// The verdict lines on the words.
fn verdicts(text: &str) -> Vec<&str> {
    let word = |l: &&str| {
        ["point_distance(", "frame_angle(", "backtrack("]
            .iter()
            .any(|w| l.split_once(": ").is_some_and(|(_, l)| l.starts_with(w)))
    };
    text.lines().filter(word).collect()
}

/// The program in the manual's section on the words.
fn manual() -> String {
    let all = include_str!("../../../LANGUAGE.md");
    let (_, section) = all.split_once("\n### 9.8 ").expect("the section");
    let (_, code) = section.split_once("```datum\n").expect("a program");
    code.split_once("```").expect("its end").0.to_string()
}

/// Two plates glued together, with places 5 mm apart.
fn plates(limit: &str) -> String {
    format!(
        "struct Seat {{ d: Length }}
         fn main() {{
             process fdm;
             let base = box(20mm, 20mm, 2mm);
             let lid = move(box(20mm, 20mm, 2mm), 0mm, 0mm, 2mm);
             let o = move(cylinder(1mm, 1mm, datum_z()), 10mm, 10mm, 2mm);
             glue(provide(base.g, Seat {{ d: 1mm }}, o), provide(lid.g, Seat {{ d: 1mm }}, o));
             let a = provide(base.a, Seat {{ d: 1mm }}, o);
             let b = provide(lid.b, Seat {{ d: 1mm }}, move(o, 5mm, 0mm, 0mm));
             obligation(point_distance(a, b) <= {limit}, fdm);
             base.name = \"base\"; lid.name = \"lid\";
             emit assembly(base, lid);
         }}"
    )
}

// Value: protects=the manual's own machine passes, a pin 1 mm beside its place fails with the
// numbers of the drawing, and every command says it alike; fails_when=`assembly` or `verify` leaves a
// requirement out that `check` judged, or a broken one exits 0.
#[test]
fn every_command_says_where_the_part_is() {
    let dir = tempfile::tempdir().unwrap();
    let write = |name: &str, src: &str| std::fs::write(dir.path().join(name), src).unwrap();
    let right = manual();
    let was = "mark(0mm, 40mm)";
    assert!(right.contains(was), "{right}");
    write("right.datum", &right);
    write("wrong.datum", &right.replace(was, "mark(1mm, 40mm)"));
    let check = |file: &str| datum(dir.path(), &["check", file]);
    let (code, text) = check("right.datum");
    assert_eq!(code, Some(0), "{text}");
    let passed = verdicts(&text);
    assert_eq!(passed.len(), 4, "{text}");
    assert!(passed.iter().all(|l| l.starts_with("PASS")), "{text}");
    let (code, text) = check("wrong.datum");
    assert_eq!(code, Some(1), "{text}");
    let failed = verdicts(&text);
    let far =
        "FAIL: point_distance(top, tip, (axle, hub, 90deg)) <= 0.05mm [fdm] — 1.0000mm, `tip` \
               stands (-1.0000, 0.0000, 0.0000)mm from `top` in the frame of `top`, with pivot #0 \
               (`axle` / `hub`) at 90.00°";
    assert!(failed.iter().any(|l| l.starts_with(far)), "{text}");
    for (file, want, exit) in [("right.datum", &passed, 0), ("wrong.datum", &failed, 1)] {
        let (code, text) = datum(dir.path(), &["verify", file]);
        assert_eq!((code, &verdicts(&text)), (Some(exit), want), "{text}");
        // (The arm of the example can slide off its pin, so its assembly is never complete. The one
        // process is not named there.)
        let (code, text) = datum(dir.path(), &["assembly", file]);
        let short: Vec<String> = want.iter().map(|l| l.replace(" [fdm]", "")).collect();
        assert_eq!(code, Some(1), "{text}");
        assert_eq!(verdicts(&text), short, "{text}");
    }
}

// Value: protects=a broken requirement on a place stops every command that writes geometry before
// its first file, and a kept one none; fails_when=a file of a design that is known to be wrong lies
// there.
#[test]
fn nothing_is_written_of_a_part_in_the_wrong_place() {
    for (limit, exit) in [("6mm", 0), ("1mm", 1)] {
        let dir = tempfile::tempdir().unwrap();
        std::fs::write(dir.path().join("d.datum"), plates(limit)).unwrap();
        for args in [
            ["build", "d.datum", "-o", "a.step"],
            ["assembly", "d.datum", "-o", "b.step"],
            ["export", "d.datum", "-o", "parts"],
            ["assembly", "d.datum", "--bodies", "stls"],
        ] {
            let (code, text) = datum(dir.path(), &args);
            assert_eq!(code, Some(exit), "{args:?}: {text}");
            assert_eq!(
                dir.path().join(args[3]).exists(),
                exit == 0,
                "{args:?}: {text}"
            );
            assert_eq!(text.contains("nothing was written"), exit != 0, "{text}");
            assert_eq!(text.matches(": point_distance(a, b)").count(), 1, "{text}");
        }
        let (code, text) = datum(dir.path(), &["assembly", "d.datum"]);
        assert_eq!(code, Some(exit), "{text}");
        let both = "assembly d.datum --json -o both.step --bodies both";
        let (code, text) = datum(dir.path(), &both.split(' ').collect::<Vec<_>>());
        assert_eq!(code, Some(exit), "{text}");
        for file in ["both.step", "both"] {
            assert_eq!(dir.path().join(file).exists(), exit == 0, "{text}");
        }
        for body in records(&text, "body") {
            assert_eq!(body["stl"].is_null(), exit != 0, "{body}");
            let why = body["reason"].as_str().unwrap_or("");
            assert_eq!(
                why.contains("not where it is required"),
                exit != 0,
                "{body}"
            );
        }
        let bare = ["build", "d.datum", "-o", "c.step", "--no-check-obligations"];
        assert_eq!(datum(dir.path(), &bare).0, Some(0));
    }
}

// Value: protects=the numbers of a requirement about a place, as docs/CLI.md lists them, against those of
// the drawing: an arm of 40 mm that turns a quarter, its tip marked 1 mm beside its place; the
// assembly it is told of has the number of the other records; fails_when=a program reads a value in
// another unit, at another position or of another assembly than the verdict, or a requirement over the
// whole travel looks like one at a position.
#[test]
fn a_requirement_about_a_place_has_its_numbers() {
    let asked = "obligation(clearance(base, arm) >= 0mm, fdm);
    obligation(point_distance(top, tip, (axle, hub, 90deg)) < 1mm, fdm);
    emit base; emit assembly(base, arm);";
    let source = manual()
        .replace("mark(0mm, 40mm)", "mark(1mm, 40mm)")
        .replace("emit assembly(base, arm);", asked);
    let dir = tempfile::tempdir().unwrap();
    std::fs::write(dir.path().join("d.datum"), source).unwrap();
    let run = |args: &str| datum(dir.path(), &args.split(' ').collect::<Vec<_>>());
    let of = |text: &str| records(text, "place_requirement");
    let (_, text) = run("assembly d.datum --json --brief");
    let all = of(&text);
    assert_eq!(all.len(), 5, "{text}");
    let near = |v: &Value, to: f64| v.as_f64().is_some_and(|v| (v - to).abs() < 3e-5);
    let stands = |at: f64| json!([{ "drive": "pivot #0", "value": at, "unit": "deg" }]);
    let travel = json!({ "drive": "pivot #0", "from": 0.0, "to": 90.0, "unit": "deg" });
    let nowhere = Value::Null;
    let want = [
        ("pass", 0.0, "<=", 0.05, "mm", stands(0.0), &nowhere),
        ("fail", 1.0, "<=", 0.05, "mm", stands(90.0), &nowhere),
        ("pass", 90.0, "<=", 90.01, "deg", stands(90.0), &travel),
        ("pass", 0.0, "<=", 0.0, "mm", json!([]), &travel),
        ("indeterminate", 1.0, "<", 1.0, "mm", stands(90.0), &nowhere),
    ];
    for (r, (status, value, comparison, limit, unit, at, whole)) in all.iter().zip(&want) {
        assert_eq!(r["status"], *status, "{r}");
        assert_eq!(r["reason"].is_null(), *status == "pass", "{r}");
        assert!(near(&r["value"], *value), "{r}");
        // No position is worse than the bound, and it is close where the verdict needs it.
        let bound = r["bound"].as_f64().expect("a bound");
        assert!(bound >= r["value"].as_f64().unwrap() - 1e-9, "{r}");
        assert!(bound <= value.max(*limit) + 3e-5, "{r}");
        assert_eq!(
            (&r["comparison"], &r["unit"]),
            (&json!(comparison), &json!(unit)),
            "{r}"
        );
        assert!(near(&r["limit"], *limit), "{r}");
        assert_eq!((&r["at"], &r["whole_travel"]), (at, *whole), "{r}");
        assert_eq!(r["assembly_number"], 2, "{r}");
        assert!(r["line"].is_u64() && r["requirement"].is_string(), "{r}");
    }
    assert_eq!(records(&text, "freedom")[0]["assembly_number"], 2, "{text}");
    // Every command hands out the same (`check` leaves out what it cannot decide).
    assert_eq!(of(&run("verify d.datum --json").1), all);
    assert_eq!(of(&run("check d.datum --json").1), all[..4]);
    // The sum does not say of the places that they were measured as built.
    let (_, text) = run("assembly d.datum");
    let sum =
        "obligations: 4 passed, 1 failed, 1 indeterminate; as built where no position is said, \
               with pivot #0 at 0.00°";
    assert!(text.contains(sum), "{text}");
}
