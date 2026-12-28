//! What `check`, `assembly`, `verify` and `bom` say of a connector that no deliverable has.

use std::process::Command;

const MACHINE: &str = r#"
struct Hole { d: Length }
fn hole(d: Length, z: Length, h: Length) -> Solid { return move(cylinder(d, h, datum_z()), -10mm, 0mm, z); }
fn mark(x: Length) -> Solid { return move(cylinder(2mm, 1mm, datum_z()), x, 0mm, 5mm); }
fn main() {
    process fdm;
    let pilot = hole(2.5mm, 2mm, 3mm);
    let through = hole(3.4mm, 5mm, 5mm);
    let base = cut(move(box(40mm, 20mm, 5mm), -20mm, -10mm, 0mm), pilot);
    let lid = cut(move(box(40mm, 20mm, 5mm), -20mm, -10mm, 5mm), through);
    glue(provide(base.top, Hole { d: 2mm }, mark(10mm)), provide(lid.under, Hole { d: 2mm }, mark(10mm)));
    BOLT
    EMIT
}
"#;

fn datum(command: &str, name: &str, bolt: &str, emit: &str) -> (bool, String) {
    run(&[command], name, bolt, emit)
}

fn run(args: &[&str], name: &str, bolt: &str, emit: &str) -> (bool, String) {
    let dir = std::env::temp_dir().join(format!("datum-unjoined-{}-{name}", std::process::id()));
    std::fs::create_dir_all(&dir).expect("a folder");
    let file = dir.join("m.datum");
    let source = MACHINE.replace("BOLT", bolt).replace("EMIT", emit);
    std::fs::write(&file, source).expect("the design");
    let out = Command::new(env!("CARGO_BIN_EXE_datum"))
        .args(args)
        .arg(&file)
        .env("DATUM_GATE_CACHE", "off")
        .output()
        .expect("datum runs");
    std::fs::remove_file(&file).expect("removed");
    std::fs::remove_dir(&dir).expect("removed");
    let text = [out.stdout, out.stderr].concat();
    (out.status.success(), String::from_utf8_lossy(&text).into())
}

const DEAD: &str = "bolt(provide(hole(2.6mm, 2mm, 3mm).wall, Hole { d: 2.5mm }, mark(-10mm)),
         provide(hole(3.6mm, 5mm, 5mm).wall, Hole { d: 3.4mm }, mark(-10mm)), cap_screw(M3, 30));";
const BOUND: &str = "bolt(provide(pilot.wall, Hole { d: 2.5mm }, mark(-10mm)),
         provide(through.wall, Hole { d: 3.4mm }, mark(-10mm)), cap_screw(M3, 30));";

#[test]
fn a_connector_that_joins_nothing_is_not_part_of_an_ok() {
    let emit = "emit assembly(base, lid);";
    let (ok, text) = datum("assembly", "dead", DEAD, emit);
    assert!(ok, "{text}");
    assert!(text.contains("[W0368]"), "{text}");
    assert!(!text.contains("all fasteners reachable"), "{text}");
    assert!(
        text.contains("OK, but for 1 connector(s) that join nothing"),
        "{text}"
    );
    let (ok, text) = datum("bom", "dead-bom", DEAD, emit);
    assert!(ok, "{text}");
    assert!(!text.contains("M3x30"), "{text}");
}

#[test]
fn connectors_of_parts_that_are_not_emitted_are_counted_by_assembly_and_verify() {
    let (ok, text) = datum("check", "part-check", BOUND, "emit mark(0mm);");
    assert!(ok, "{text}");
    assert!(!text.contains("0368") && !text.contains("note:"), "{text}");
    for command in ["assembly", "verify"] {
        let (_, text) = datum(command, command, BOUND, "emit mark(0mm);");
        assert!(
            text.contains("note: 2 connectors join parts that are not emitted here: not checked"),
            "{command}: {text}"
        );
    }
}

/// Two plates in two `emit`s: no assembly holds the glue or the bolt, and the OK of each says
/// that "reachable" is of what it holds. The same words in the JSON records.
#[test]
fn the_ok_of_an_assembly_with_connectors_not_checked_says_of_what_it_speaks() {
    for (name, emit) in [
        ("apart", "emit base; emit lid;"),
        ("own", "emit assembly(base, lid); emit base;"),
    ] {
        let (ok, text) = datum("check", &format!("{name}-check"), BOUND, emit);
        assert!(ok && !text.contains("note:"), "{text}");
    }
    let emit = "emit assembly(base, lid); emit mark(0mm);";
    let other = "bolt(provide(box(9mm, 9mm, 9mm).wall, Hole { d: 2.5mm }, mark(-10mm)),
         provide(box(8mm, 8mm, 8mm).wall, Hole { d: 3.4mm }, mark(-10mm)), cap_screw(M3, 30));
    let a = box(7mm, 7mm, 7mm); let b = box(6mm, 6mm, 6mm);
    glue(provide(a.side, Hole { d: 2mm }, mark(3mm)), provide(b.side, Hole { d: 2mm }, mark(3mm)));";
    for command in [&["assembly"][..], &["assembly", "--json"]] {
        let (ok, text) = run(command, &format!("of-{}", command.len()), other, emit);
        assert!(ok, "{text}");
        assert!(
            text.contains("note: 1 connector joins parts that are not emitted here: not checked"),
            "{text}"
        );
        assert!(
            text.contains("all fasteners reachable of the parts that are emitted here, "),
            "{text}"
        );
    }
    let (_, text) = datum("assembly", "apart", BOUND, "emit base; emit lid;");
    assert!(
        text.contains("2 connectors join parts that are not emitted together here"),
        "{text}"
    );
}
