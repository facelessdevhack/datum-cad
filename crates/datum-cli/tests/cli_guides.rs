//! What the guides show is what the program does: the programs in `docs/QUICKSTART.md` and
//! `docs/MECHANISMS.md`, the lines a guide says datum prints, and the one-line examples that
//! `datum help <name>` gives for a machine. Requires the default `occt` feature.

use std::path::Path;
use std::process::Command;

const QUICKSTART: &str = include_str!("../../../docs/QUICKSTART.md");
const MECHANISMS: &str = include_str!("../../../docs/MECHANISMS.md");

/// The exit code and what is printed, on both streams.
fn datum(args: &[&str]) -> (i32, String) {
    let out = Command::new(env!("CARGO_BIN_EXE_datum"))
        .args(args)
        .env("DATUM_GATE_CACHE", "off")
        .output()
        .expect("run datum");
    let text = [out.stdout, out.stderr].map(|s| String::from_utf8(s).expect("UTF-8"));
    (out.status.code().expect("an exit code"), text.concat())
}

fn design(dir: &Path, source: &str) -> String {
    let path = dir.join("design.datum");
    std::fs::write(&path, source).expect("write the design");
    path.to_str().expect("UTF-8").to_string()
}

/// The one program of a guide.
fn program(guide: &str) -> &str {
    let mut parts = guide.split("```datum\n").skip(1);
    let code = parts.next().expect("a program");
    assert!(parts.next().is_none(), "a second program is not looked at");
    code.split_once("```").expect("its end").0
}

/// The code spans of `text`.
fn spans(text: &str) -> impl Iterator<Item = &str> {
    text.split('`').skip(1).step_by(2)
}

// Value: protects=the spacer a newcomer copies first compiles; fails_when=it does not pass `datum check`; why_new=no test compiled it; seam=none; no_claim=none
#[test]
fn the_quick_start_compiles() {
    let dir = tempfile::tempdir().unwrap();
    let (exit, said) = datum(&["check", &design(dir.path(), program(QUICKSTART))]);
    assert_eq!(exit, 0, "{said}");
}

// Value: protects=the machine of the guide passes everything, without a warning, and datum prints what the guide says it prints; fails_when=a requirement of it fails or is undecided, or a line is worded differently; why_new=no test ran it; seam=none; no_claim=the parts of a line that the guide leaves out
#[test]
fn the_machine_of_the_guide_passes_and_prints_what_the_guide_says() {
    let dir = tempfile::tempdir().unwrap();
    let path = design(dir.path(), program(MECHANISMS));
    let (exit, said) = datum(&["assembly", &path, "--brief"]);
    assert_eq!(exit, 0, "{said}");
    assert!(!said.contains("Warning"), "{said}");
    let (_, table) = MECHANISMS.split_once("| It prints |").expect("the table");
    let rows = table.lines().skip(2).take_while(|l| l.starts_with('|'));
    let quoted: Vec<&str> = rows
        .flat_map(|row| spans(row.split('|').nth(1).unwrap_or("")))
        .collect();
    assert!(quoted.len() >= 6, "{quoted:?}");
    for line in quoted {
        assert!(said.contains(line), "not printed: {line}\n{said}");
    }
    // The requirements it shows are all of them measured, over the travel or where it is built.
    for word in ["point_distance", "frame_angle", "drive_force", "clearance"] {
        assert!(said.contains(&format!("PASS: {word}(")), "{word}: {said}");
    }
    // "the `gap:` line under it"
    let mut below = said
        .lines()
        .skip_while(|l| !l.starts_with("PASS: clearance("));
    let line = below.nth(1).unwrap_or("");
    assert!(
        line.starts_with("  gap: `table` / `wall`"),
        "{line}\n{said}"
    );
}

// Value: protects=the example in the answer of `datum help <name>` is accepted as it stands, given the parts it names; fails_when=one has a wrong argument, order or unit; why_new=the examples are new; seam=none; no_claim=that such a part is held
#[test]
fn the_examples_of_the_answers_compile() {
    let dir = tempfile::tempdir().unwrap();
    let joint = |word: &str, a: &str, b: &str, range: &str| {
        format!(
            "let {a} = provide(base.{a}, Fit {{ d: 8mm }}, m);
             let {b} = provide(sled.{b}, Fit {{ d: 9mm }}, m);
             {word}({a}, {b}, {range});"
        )
    };
    let turn = joint("pivot", "axle", "hub", "0deg, 90deg, 0deg");
    let push = "load(provide(sled.tip, Fit { d: 1mm }, m), (0N, 1N, 0N));";
    let places = "let want = provide(base.want, Fit { d: 1mm }, m);
                  let start = provide(base.start, Fit { d: 1mm }, m);
                  let left = provide(base.left, Fit { d: 1mm }, m);
                  let right = provide(base.right, Fit { d: 1mm }, move(m, 5mm, 0mm, 0mm));
                  let tip = provide(sled.tip, Fit { d: 1mm }, m);";
    let glued = "glue(provide(base.a, Fit { d: 1mm }, m), provide(sled.a, Fit { d: 1mm }, m));";
    for (name, before) in [
        ("pivot", "let arm = sled;".to_string()),
        ("slide", String::new()),
        ("rail", String::new()),
        ("load", glued.to_string()),
        ("reference", glued.to_string()),
        (
            "clearance",
            format!("{glued} let arm = base; let cover = sled;"),
        ),
        (
            "drive_force",
            joint("rail", "guide", "hub", "0mm, 5mm, 0mm") + push,
        ),
        ("drive_torque", format!("{turn}{push}")),
        ("point_distance", format!("{turn}{places}")),
        ("frame_angle", format!("{turn}{places}")),
        ("backtrack", format!("{turn}{places}")),
    ] {
        let (exit, answer) = datum(&["help", name]);
        assert_eq!(exit, 0, "{answer}");
        let example = spans(&answer)
            .find(|s| s.ends_with(';') && s.contains(&format!("{name}(")))
            .unwrap_or_else(|| panic!("no example: {answer}"));
        let source = format!(
            "struct Fit {{ d: Length }}
             fn main() {{
                 process fdm;
                 let m = cylinder(1mm, 1mm, datum_z());
                 let base = cylinder(8mm, 20mm, datum_z());
                 let sled = cylinder(30mm, 5mm, datum_z());
                 {before}
                 {example}
                 emit assembly(base, sled);
             }}"
        );
        let (_, said) = datum(&["check", &design(dir.path(), &source)]);
        // Where the tip of this small machine ends up is not the question.
        let refused: Vec<&str> = (said.lines())
            .filter(|l| l.starts_with("[E") || l.starts_with("error"))
            .collect();
        assert!(refused.is_empty(), "{name}: {example}\n{said}");
    }
}
