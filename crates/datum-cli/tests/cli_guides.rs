//! What the guides show is what the program does: the programs in `docs/QUICKSTART.md` and
//! `docs/MECHANISMS.md`, the lines a guide says datum prints, and the one-line examples that
//! `datum help <name>` gives for a machine. Requires the default `occt` feature.

use std::path::Path;
use std::process::Command;

const QUICKSTART: &str = include_str!("../../../docs/QUICKSTART.md");
const MECHANISMS: &str = include_str!("../../../docs/MECHANISMS.md");

/// The exit code and what is printed, on both streams.
fn datum(args: &[&str]) -> (i32, String) {
    datum_in(Path::new("."), args)
}

/// [`datum`] run in the folder `dir`.
fn datum_in(dir: &Path, args: &[&str]) -> (i32, String) {
    let out = Command::new(env!("CARGO_BIN_EXE_datum"))
        .args(args)
        .current_dir(dir)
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

/// The arguments of the command `datum assembly …` that follows `heading`, and the
/// lines the guide shows as its output.
fn shown(guide: &'static str, heading: &str) -> (Vec<&'static str>, Vec<&'static str>) {
    let (_, section) = guide.split_once(heading).expect("the section");
    let command = spans(section)
        .find(|s| s.starts_with("datum assembly "))
        .expect("a command");
    let (_, rest) = section.split_once("\n```\n").expect("its output");
    let (output, _) = rest.split_once("\n```").expect("the end of it");
    (
        command.split(' ').skip(1).collect(),
        output.lines().collect(),
    )
}

/// The guide's machine in a folder of its own, and beside it `files.datum` as the guide words it.
fn machine() -> tempfile::TempDir {
    let dir = tempfile::tempdir().unwrap();
    let word = |start: &str| {
        spans(MECHANISMS)
            .find(|s| s.starts_with(start))
            .unwrap_or_else(|| panic!("no `{start}`"))
    };
    let (import, emit) = (word("import "), word("emit machine::"));
    let files = format!("{import}\nfn main() {{\n    process fdm;\n    {emit}\n}}\n");
    std::fs::write(dir.path().join("machine.datum"), program(MECHANISMS)).expect("write it");
    std::fs::write(dir.path().join("files.datum"), files).expect("write it");
    dir
}

/// Each line of `lines` stands in `said` as it is, in this order.
fn assert_printed(lines: &[&str], said: &str) {
    let mut printed = said.lines();
    for line in lines {
        assert!(printed.any(|l| l == *line), "not printed: {line}\n{said}");
    }
}

// Value: protects=the machine of the guide passes everything, without a warning, and datum prints what the guide says it prints; fails_when=a requirement of it fails or is undecided, or a line is worded differently; why_new=no test ran it; seam=none; no_claim=the lines that the guide leaves out
#[test]
fn the_machine_of_the_guide_passes_and_prints_what_the_guide_says() {
    let dir = machine();
    let (command, output) = shown(MECHANISMS, "\n## One command\n");
    let (exit, said) = datum_in(dir.path(), &command);
    assert_eq!(exit, 0, "{said}");
    assert!(!said.contains("Warning"), "{said}");
    assert_eq!(output.len(), 2, "{output:?}");
    assert!(said.contains(&output.join("\n")), "{output:?}\n{said}");
    for words in ["1 joint(s) moving", "certified clear"] {
        assert!(MECHANISMS.contains(&format!("`{words}`")), "{words}");
        assert!(said.contains(words), "{words}: {said}");
    }
    for word in ["point_distance", "frame_angle", "clearance"] {
        assert!(said.contains(&format!("PASS: {word}(")), "{word}: {said}");
    }
}

// Value: protects=the command of the guide hands out the poses and the STL files it shows, and its records have the fields it names; fails_when=a line, a record or a field is named differently, or a file is missing; why_new=the guide sends a reader here in place of an exporter of his own; seam=none; no_claim=the triangles of the files
#[test]
fn the_poses_and_files_of_the_guide_are_handed_out() {
    let dir = machine();
    let heading = "\n## Poses and STL files for another program\n";
    let (mut command, output) = shown(MECHANISMS, heading);
    let (exit, said) = datum_in(dir.path(), &command);
    assert_eq!(exit, 0, "{said}");
    assert_printed(&output, &said);
    for file in ["out/base.stl", "out/table.stl"] {
        assert!(dir.path().join(file).is_file(), "{file}");
    }

    command.push("--json");
    let (exit, said) = datum_in(dir.path(), &command);
    assert_eq!(exit, 0, "{said}");
    let records: Vec<serde_json::Value> = (said.lines())
        .map(|l| serde_json::from_str(l).expect("a record a line"))
        .collect();
    let of = |kind: &'static str| records.iter().filter(move |r| r["kind"] == kind);
    assert_eq!(of("pose").count(), 9);
    let (_, fields) = MECHANISMS
        .split_once("each line is a record with a `kind`: ")
        .expect("the fields");
    let named: Vec<&str> = spans(fields.split_once('.').expect("their end").0).collect();
    let has = |record: &serde_json::Value, fields: &[&str]| {
        for field in fields {
            assert!(named.contains(field), "{field} is not named: {named:?}");
            assert!(!record[*field].is_null(), "{field}: {record}");
        }
    };
    for pose in of("pose") {
        has(pose, &["drive_value", "bodies"]);
        for body in pose["bodies"].as_array().expect("a list") {
            has(body, &["body", "shift_mm", "turn_deg", "turn_axis"]);
        }
    }
    for body in of("body") {
        has(body, &["stl", "parts", "ground"]);
    }
    for joint in of("joint") {
        has(joint, &["point_mm", "axis"]);
    }
    // The table is 33 mm up at the end of its rail.
    let last = of("pose").next_back().expect("the ninth");
    assert_eq!(
        last["bodies"][1]["shift_mm"],
        serde_json::json!([0.0, 0.0, 33.0])
    );
}

// Value: protects=the `load` and the two limits of the guide measure a force on the guide's machine; fails_when=one of them has a wrong argument, order or unit, or is undecided; why_new=they stand beside the program; seam=none; no_claim=none
#[test]
fn the_load_of_the_guide_is_measured() {
    let dir = machine();
    let load = spans(MECHANISMS)
        .find(|s| s.starts_with("load("))
        .expect("the load");
    let limits: Vec<String> = ["<= 6N", ">= -6N"]
        .map(|limit| format!("obligation(drive_force(guide, hub) {limit}, fdm);"))
        .to_vec();
    for words in ["`drive_force(guide, hub)`", "`<= 6N`", "`>= -6N`"] {
        assert!(MECHANISMS.contains(words), "{words}");
    }
    let loaded: Vec<String> = (program(MECHANISMS).lines())
        .map(|line| match line.trim_start() {
            l if l.starts_with("obligation(point_distance(") => load.to_string(),
            l if l.starts_with("obligation(frame_angle(") => limits.join("\n"),
            _ => line.to_string(),
        })
        .collect();
    std::fs::write(dir.path().join("loaded.datum"), loaded.join("\n")).expect("write it");
    let (exit, said) = datum_in(dir.path(), &["assembly", "loaded.datum", "--brief"]);
    assert_eq!(exit, 0, "{said}");
    assert_eq!(said.matches("PASS: drive_force(").count(), 2, "{said}");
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
