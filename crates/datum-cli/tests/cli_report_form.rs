//! The forms of a report (`datum-gate/src/report.rs`): plain where no person watches a terminal, `--brief`
//! and `--json`; and `datum help <name>`. Requires the default `occt` feature.

use std::collections::BTreeMap;
use std::path::PathBuf;
use std::process::Command;

use serde_json::Value;

#[path = "../src/help/mechanisms.rs"]
mod mechanisms;

struct Run {
    exit: i32,
    stdout: String,
    stderr: String,
}

fn datum(args: &[&str]) -> Run {
    let root = PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../..");
    let out = Command::new(env!("CARGO_BIN_EXE_datum"))
        .args(args)
        .current_dir(root)
        .env("DATUM_GATE_CACHE", "off")
        .env_remove("NO_COLOR")
        .output()
        .expect("run datum");
    Run {
        exit: out.status.code().expect("an exit code"),
        stdout: String::from_utf8(out.stdout).expect("UTF-8"),
        stderr: String::from_utf8(out.stderr).expect("UTF-8"),
    }
}

/// Every line of `--json` on stdout, after the checks that hold for any of them.
fn json(args: &[&str]) -> (Run, Vec<Value>) {
    let run = datum(args);
    let lines: Vec<Value> = (run.stdout.lines())
        .map(|l| serde_json::from_str(l).unwrap_or_else(|e| panic!("{args:?}: {e}: {l}")))
        .collect();
    let (last, before) = lines.split_last().expect("a result");
    assert_eq!(last["kind"], "result", "{args:?}");
    assert_eq!(last["exit"], run.exit, "{args:?}");
    assert!(before.iter().all(|l| l["kind"] != "result"), "{args:?}");
    (run, lines)
}

fn of_kind<'a>(lines: &'a [Value], kind: &str) -> Vec<&'a Value> {
    lines.iter().filter(|l| l["kind"] == kind).collect()
}

/// Two blocks, one glued on the other; with a negative `gap` it stands inside it.
fn blocks(gap: &str) -> tempfile::NamedTempFile {
    let source = format!(
        "struct Seat {{ d: Length }}
fn pair() -> Part {{
    let mark = cylinder(2mm, 1mm, datum_z());
    let a = box(20mm, 20mm, 5mm);
    let b = box(20mm, 20mm, 5mm);
    glue(provide(a.top, Seat {{ d: 1mm }}, move(mark, 10mm, 10mm, 5mm + {gap})),
         provide(b.bottom, Seat {{ d: 1mm }}, move(mark, 10mm, 10mm, 0mm)));
    obligation(clearance(a, b) <= 1mm, fdm);
    return assembly(a, b);
}}
fn main() {{
    process fdm;
    emit pair();
}}
"
    );
    design(&source)
}

fn design(source: &str) -> tempfile::NamedTempFile {
    let file = tempfile::Builder::new()
        .suffix(".datum")
        .tempfile()
        .expect("a file");
    std::fs::write(file.path(), source).expect("write the design");
    file
}

const REJECTED: &str =
    "crates/datum-cli/tests/golden/negative/ctx__e0002_a_context_needs_a_default.datum";

// Value: protects=a captured diagnostic is text without escapes, boxes or carets, with its code,
// place and source line, and `NO_COLOR` changes nothing about it; fails_when=the drawing reaches
// a pipe again; why_new=new output form; seam=none; no_claim=what a terminal shows (the unit
// tests of `report::style_for`)
#[test]
fn a_captured_diagnostic_is_plain_text() {
    let run = datum(&["check", REJECTED]);
    assert_eq!(run.exit, 1);
    let drawn = |c: char| c == '\u{1b}' || ('\u{2500}'..='\u{257f}').contains(&c);
    assert!(!run.stderr.contains(drawn), "{}", run.stderr);
    let lines: Vec<&str> = run.stderr.lines().collect();
    assert!(lines[0].starts_with("[E0002] Error: "), "{}", run.stderr);
    assert!(
        lines[1].starts_with(&format!("  at {REJECTED}:")),
        "{}",
        run.stderr
    );
    assert!(lines[2].contains(" | "), "{}", run.stderr);
}

// Value: protects=a message that comes twice is written once and both places can be found, an error
// with its source line each time, while `--json` and the exit code know nothing of it;
// fails_when=the text repeats itself again, or loses a place or a value; why_new=new output form;
// seam=none; no_claim=the form in every case (unit tests of `datum_core::diag`)
#[test]
fn a_message_that_comes_twice_is_written_once() {
    for (cos, exit, code, said, own, quoted) in [
        ("cos", 0, "W0486", "consecutive vertices", "radius 12.5", 1),
        ("cosinus", 1, "E0100", "unknown function", "", 2),
    ] {
        let corners = |r: &str| format!("({r} * {cos}(i * 45deg), {r} * sin(i * 45deg))");
        let design = design(&format!(
            "fn main() {{
    process fdm;
    let wide = polygon_profile([{} for i in 0..8]);
    let slim = polygon_profile([{} for i in 0..8]);
    emit fuse(extrude(wide, 4mm, datum_z()), extrude(slim, 9mm, datum_z()));
}}
",
            corners("20mm"),
            corners("12.5mm")
        ));
        let path = design.path().to_str().expect("UTF-8");
        let text = datum(&["check", path]);
        let (records, lines) = json(&["check", path, "--json"]);
        assert_eq!((text.exit, records.exit), (exit, exit), "{}", text.stderr);

        let found = of_kind(&lines, "diagnostic");
        assert_eq!(found.len(), 2, "{}", records.stdout);
        for d in found {
            assert_eq!(d["code"], code);
            assert!(d["message"].as_str().is_some_and(|m| m.contains(said)));
            let place = format!("{path}:{}:{}-{}", d["line"], d["column"], d["end_column"]);
            assert_eq!(text.stderr.matches(&place).count(), 1, "{}", text.stderr);
        }
        let times = |what: &str| text.stderr.matches(what).count();
        assert_eq!(times(&format!("[{code}] ")), 2, "{}", text.stderr);
        assert_eq!(times(said), 1, "{}", text.stderr);
        assert_eq!(times(" | "), quoted, "{}", text.stderr);
        assert!(text.stderr.contains(own), "{}", text.stderr);
    }
}

// Value: protects=`--brief` hides only what passed: its lines are lines of the full report, the
// ones it counts are exactly those it does not list, and failures, errors and the exit code stay;
// fails_when=a failed or unmeasured check is counted away, a count is wrong, or an instruction
// is listed; why_new=new option; seam=none
#[test]
fn brief_hides_only_what_passed() {
    for (gap, exit) in [("0mm", 0), ("-1mm", 1)] {
        let design = blocks(gap);
        let path = design.path().to_str().expect("UTF-8");
        let full = datum(&["assembly", path]);
        let brief = datum(&["assembly", path, "--brief"]);
        assert_eq!((full.exit, brief.exit), (exit, exit), "{}", full.stdout);

        let passed = "PASS: parts #0 / #1";
        assert_eq!(full.stdout.contains(passed), exit == 0, "{}", full.stdout);
        assert!(!brief.stdout.contains(passed), "{}", brief.stdout);
        let counted = "passed, not listed: part pairs 1\n";
        assert_eq!(
            brief.stdout.contains(counted),
            exit == 0,
            "{}",
            brief.stdout
        );
        let failed = "FAIL: parts #0 / #1";
        assert_eq!(brief.stdout.contains(failed), exit == 1, "{}", brief.stdout);

        assert!(
            full.stdout.contains("\n1. Place part #0"),
            "{}",
            full.stdout
        );
        assert!(!brief.stdout.contains("\n1. "), "{}", brief.stdout);
        for line in brief.stdout.lines() {
            let own = line.starts_with("passed, not listed: ")
                || line.starts_with("left out by --brief: Assembly instructions");
            assert!(own || full.stdout.lines().any(|l| l == line), "{line}");
        }
        let errors = |run: &Run| -> Vec<String> {
            let shown = run.stderr.lines().filter(|l| l.starts_with("error: "));
            shown.map(str::to_string).collect()
        };
        assert_eq!(errors(&full), errors(&brief));
        assert!(full.stderr.contains("] Advice: "), "{}", full.stderr);
        assert!(!brief.stderr.contains("] Advice: "), "{}", brief.stderr);

        // What the design asks for is answered with the measured value, passed or not.
        let verify = datum(&["verify", path, "--brief"]);
        assert!(
            verify.stdout.contains("PASS: clearance("),
            "{}",
            verify.stdout
        );
    }
}

// Value: protects=`--brief` keeps what a joint holds against the load the design asks for, and
// counts its proofs; fails_when=a table is dropped whole; why_new=found in review; seam=none
#[test]
fn brief_keeps_what_a_joint_holds() {
    let design = design(
        "fn main() {
    process fdm;
    let j = ball_joint(14mm, 20deg, 90deg, snap, pla, 0.25N, 50N);
    let s = move(j.socket, 30mm, 20mm, 8mm + j.receiver_bottom);
    let plate = fuse(box(60mm, 40mm, 8mm), s);
    let ball = j.ball;
    let k = fuse(move(box(30mm, 12mm, 5mm), -15mm, -6mm, j.mover_top), ball);
    joint(s, ball);
    let c = assembly(plate, k);
    c.material = pla;
    emit c;
}
",
    );
    let case = design.path().to_str().expect("UTF-8");
    let full = datum(&["verify", case]);
    let brief = datum(&["verify", case, "--brief"]);
    assert_eq!((full.exit, brief.exit), (0, 0), "{}", full.stdout);
    let hold = (full.stdout.lines())
        .find_map(|l| l.trim_start().strip_prefix("hold "))
        .expect("a joint that holds a load")
        .trim_start();
    assert!(hold.contains("N required"), "{hold}");
    assert!(
        brief.stdout.contains(&format!(": {hold}\n")),
        "{}",
        brief.stdout
    );
    assert!(brief.stdout.contains("joint proofs "), "{}", brief.stdout);
    assert!(!brief.stdout.contains("assembleable"), "{}", brief.stdout);
}

// Value: protects=with `--json` stdout is JSON Lines and nothing else in all five commands, ends
// in the exit code, and says the same as the text; fails_when=a report line is printed past
// `datum-gate/src/report.rs`, a status or place is missing, or an early end has no result; why_new=new
// option; seam=none; no_claim=stderr, where notes about the run itself may stand
#[test]
fn json_is_one_object_a_line_and_ends_in_the_result() {
    let dir = tempfile::tempdir().expect("a directory");
    let out = |name: &str| dir.path().join(name).to_str().expect("UTF-8").to_string();
    let (_, rejected) = json(&["check", REJECTED, "--json"]);
    let found = of_kind(&rejected, "diagnostic");
    assert_eq!(found[0]["code"], "E0002");
    assert_eq!(found[0]["severity"], "error");
    assert_eq!(found[0]["file"], REJECTED);
    for number in ["line", "column", "end_line", "end_column"] {
        assert!(
            found[0][number].as_u64() >= Some(1),
            "{number}: {}",
            found[0]
        );
    }
    assert_eq!(of_kind(&rejected, "error").len(), 1);

    let (missing, _) = json(&["check", "no-such.datum", "--json"]);
    assert_eq!(missing.exit, 2);

    let good = blocks("0mm");
    let good = good.path().to_str().expect("UTF-8");
    let bad = blocks("-1mm");
    let bad = bad.path().to_str().expect("UTF-8");
    let (stl, parts, step) = (out("a.stl"), out("parts"), out("a.step"));
    for args in [
        vec!["check", good],
        vec!["build", good],
        vec!["build", good, "-o", &stl],
        vec!["export", good, "-o", &parts],
        vec!["verify", good],
        vec!["assembly", good, "-o", &step],
        vec!["assembly", good, "--brief"],
    ] {
        let (run, lines) = json(&[&args[..], &["--json"]].concat());
        assert_eq!(run.exit, 0, "{args:?}: {}{}", run.stdout, run.stderr);
        assert!(of_kind(&lines, "error").is_empty(), "{args:?}");
        assert!(
            lines
                .iter()
                .all(|l| l.get("status").is_none_or(|s| s == "pass")),
            "{args:?}: {}",
            run.stdout
        );
    }

    let (run, lines) = json(&["assembly", bad, "--json"]);
    assert_eq!(run.exit, 1);
    let mut by_status: BTreeMap<&str, Vec<&str>> = BTreeMap::new();
    for check in of_kind(&lines, "check") {
        let word = |key: &str| check[key].as_str().expect("a word");
        by_status
            .entry(word("status"))
            .or_default()
            .push(word("check"));
    }
    assert!(by_status["fail"].contains(&"part pairs"), "{by_status:?}");
    let steps = of_kind(&lines, "steps");
    assert_eq!(steps[0]["steps"].as_array().map(Vec::len), Some(2));

    let (_, brief) = json(&["assembly", good, "--json", "--brief"]);
    let omitted = of_kind(&brief, "omitted");
    assert_eq!(omitted[0]["passed"]["part pairs"], 1);

    // The code of a refusal is a field, not a part of the text.
    let (_, lines) = json(&["export", good, "-o", &format!("{stl}/parts"), "--json"]);
    let refused = of_kind(&lines, "error");
    assert_eq!(refused[0]["code"], "E0508", "{}", refused[0]);
    let fusion = out("fusion");
    let (run, lines) = json(&[
        "export", good, "--target", "fusion", "-o", &fusion, "--json",
    ]);
    assert_eq!(run.exit, 0, "{}{}", run.stdout, run.stderr);
    assert!(of_kind(&lines, "line").len() > 1, "{}", run.stdout);
}

#[test]
fn chain_drive_help_explains_sprocket_motion() {
    let help = datum(&["help", "chain", "drive"]);
    assert!(
        help.stdout.contains("`ride`")
            && help.stdout.contains("`wheel`")
            && help.stdout.contains("tooth")
            && help.stdout.contains("pitch"),
        "{}",
        help.stdout
    );
}

#[test]
fn telescope_help_warns_about_free_spin() {
    let help = datum(&["help", "telescope"]);
    assert!(
        help.stdout.contains("`slide`")
            && help.stdout.contains("spin")
            && help.stdout.contains("loose")
            && help.stdout.contains("stops"),
        "{}",
        help.stdout
    );
}

#[test]
fn custom_joint_help_names_the_library_and_the_basis() {
    for topic in ["pin slot", "scissor lift", "Scotch yoke", "magnet"] {
        let help = datum(&["help", topic]);
        for operation in ["links::pin_slot", "`link`", "`assume`"] {
            assert!(help.stdout.contains(operation), "{topic}: {}", help.stdout);
        }
    }
    let source = datum(&["help", "links::pin_slot"]).stdout;
    assert!(source.contains("pin_slot(slot: Face, pin: Face, lo: Length, hi: Length)"));
    assert!(source.contains("across the slot"));
}

#[test]
fn help_with_mechanisms_names_real_operations() {
    let mut references = std::collections::BTreeSet::new();
    for &(terms, advice) in mechanisms::ADVICE {
        assert!((1..=3).contains(&advice.lines().count()));
        let names = advice.split('`').skip(1).step_by(2).collect::<Vec<_>>();
        assert!(!names.is_empty(), "{advice}");
        references.extend(names);
        for term in terms {
            let quoted = datum(&["help", term]);
            assert_eq!(quoted.exit, 0, "{term} {}", quoted.stderr);
            assert!(quoted.stdout.starts_with(advice), "{}", quoted.stdout);
            if *term == "slot" {
                assert!(quoted.stdout[advice.len()..].contains("fillet_in"));
            } else {
                assert_eq!(quoted.stdout.trim_end(), advice);
            }
            if term.contains(' ') {
                let words = term.split_whitespace().collect::<Vec<_>>();
                let split = datum(&[&["help"], words.as_slice()].concat());
                assert_eq!(split.exit, 0);
                assert_eq!(quoted.stdout, split.stdout);
            }
        }
    }
    for name in references {
        let help = datum(&["help", name]);
        assert_eq!(help.exit, 0, "{name} {}", help.stderr);
        if let Some(function) = name.strip_prefix("links::") {
            assert!(
                help.stdout.contains(&format!("pub fn {function}(")),
                "{name}"
            );
            continue;
        }
        assert!(
            datum_core::typeck::is_builtin_name(name)
                || datum_core::typeck::is_yielding_builtin(name),
            "{name}"
        );
    }
    let unknown = datum(&["help", "pviot"]);
    assert_eq!(unknown.exit, 2);
    assert!(unknown.stderr.contains("`pivot`"), "{}", unknown.stderr);
    assert!(unknown.stderr.contains("datum help mechanisms"));
}

// Value: protects=the command finds builtins, codes, sections, commands and guides, and an
// unknown name is a usage error that names the close ones; fails_when=a kind of topic is not
// found any more; why_new=new command; seam=none; no_claim=each entry (unit tests of
// `src/help.rs` go through all builtins and codes)
#[test]
fn help_answers_for_every_kind_of_name() {
    for (topic, says) in [
        (
            &["cylinder"][..],
            "cylinder(diameter: Length, height: Length, axis: Axis)",
        ),
        (
            &["e0422"],
            "cylinder's diameter and height must both be positive",
        ),
        (&["9.6"], "### 9.6 Springs"),
        (&["quickstart"], "# datum quick start"),
        (&["mechanisms"], "# datum mechanisms in short"),
        (&["std/links"], "pub fn hinge_pin("),
        (&["links::hinge_pin"], "Both interfaces need locators."),
        (&["NO-ORDER"], "whatever is tried"),
        (&["indeterminate"], "no way found for"),
        (&["build"], "Usage: datum build"),
        (&["calibrate", "record"], "Usage: datum calibrate record"),
        // A command and a builtin.
        (&["assembly"], "Usage: datum assembly"),
        (&["assembly"], "\n  `assembly("),
        (&[], "robot-plan"),
    ] {
        let run = datum(&[&["help"], topic].concat());
        assert_eq!(run.exit, 0, "{topic:?}: {}", run.stderr);
        assert!(run.stdout.contains(says), "{topic:?}: {}", run.stdout);
    }
    let run = datum(&["help", "cilinder"]);
    assert_eq!(run.exit, 2);
    assert!(run.stdout.is_empty(), "{}", run.stdout);
    assert!(
        run.stderr.contains("close to it: `cylinder`"),
        "{}",
        run.stderr
    );
}

// Value: protects=`datum … | head` ends quietly; fails_when=a closed pipe is a panic; why_new=it was one (#381); seam=none; no_claim=what of the answer arrives.
#[test]
fn a_reader_that_closes_the_pipe_ends_the_program_quietly() {
    let source = design("fn main() { process fdm; emit box(1mm, 1mm, 1mm); }\n");
    let path = source.path().to_str().unwrap();
    for args in [
        &["help", "export"][..],
        &["check", path],
        &["check", path, "--json"],
        &["lookup", path, "--at", "0.5,0,0", "--json"],
    ] {
        let (reader, writer) = std::io::pipe().expect("a pipe");
        drop(reader);
        let out = Command::new(env!("CARGO_BIN_EXE_datum"))
            .args(args)
            .stdout(writer)
            .output()
            .expect("run datum");
        let said = String::from_utf8_lossy(&out.stderr);
        assert_eq!(out.status.code(), Some(141), "{args:?}: {said}");
        assert!(!said.contains("panic"), "{args:?}: {said}");
    }
}
