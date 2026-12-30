//! `gear_drive` through `datum assembly` with the real kernel: a machine of two gears that is whole.

use std::process::Command;

/// Two gears of 24 and 18 teeth on pins of a plate, under a cover that is glued on.
const GEARBOX: &str = r#"
struct Fit { d: Length }
fn main() {
    process fdm;
    let z = datum_z();
    let pin_a = cylinder(5mm, 4mm, z);
    let pin_b = move(cylinder(5mm, 4mm, z), 21.1mm, 0mm, 0mm);
    let post = move(cylinder(8mm, 5.4mm, z), 10.5mm, 30mm, -1mm);
    let plate = fuse(move(box(60mm, 60mm, 3mm), -20mm, -20mm, -4mm), move(cylinder(5mm, 5.2mm, z), 0mm, 0mm, -1.1mm),
        move(cylinder(5mm, 5.2mm, z), 21.1mm, 0mm, -1.1mm), post);
    let cover = move(box(60mm, 60mm, 3mm), -20mm, -20mm, 4.4mm);
    let seat = move(cylinder(8mm, 1mm, z), 10.5mm, 30mm, 4.4mm);
    let first = spur_gear(1mm, 24, 20deg, 4mm);
    let second = move(rotate(spur_gear(1mm, 18, 20deg, 4mm), 0, 0, 1, 10deg), 21.1mm, 0mm, 0mm);
    let a = cut(first, cylinder(5.6mm, 4mm, z));
    let b = cut(second, move(cylinder(5.6mm, 4mm, z), 21.1mm, 0mm, 0mm));
    glue(provide(plate.top, Fit { d: 8mm }, seat), provide(cover.under, Fit { d: 8mm }, seat));
    pivot(provide(plate.a, Fit { d: 5mm }, pin_a), provide(a.bore, Fit { d: 5.6mm }, pin_a), -10deg, 10deg);
    pivot(provide(plate.b, Fit { d: 5mm }, pin_b), provide(b.bore, Fit { d: 5.6mm }, pin_b));
    gear_drive(first, second);
    emit assembly(plate, a, b, cover);
}
"#;

fn assembly(name: &str, source: &str) -> (Option<i32>, String) {
    let dir = std::env::temp_dir().join(format!("datum_cli_gear_{name}_{}", std::process::id()));
    std::fs::create_dir_all(&dir).expect("scratch dir");
    let file = dir.join("gearbox.datum");
    std::fs::write(&file, source).expect("write source");
    let out = Command::new(env!("CARGO_BIN_EXE_datum"))
        .args(["assembly", "--brief"])
        .arg(&file)
        .env("NO_COLOR", "1")
        .output()
        .expect("run datum");
    let _ = std::fs::remove_dir_all(&dir);
    let text = [out.stdout, out.stderr].map(|t| String::from_utf8_lossy(&t).to_string());
    (out.status.code(), text.concat())
}

// Value: protects=a machine fails by its teeth alone, with the code at the call; fails_when=what the finished parts say
// is not told or does not count; why_new=new; seam=the program
#[test]
fn a_gearbox_passes_with_its_teeth_and_fails_without_them() {
    let (code, out) = assembly("whole", GEARBOX);
    assert_eq!(code, Some(0), "{out}");
    assert!(
        out.contains("PASS: gears `a` / `b` — the finished teeth hold each other over the whole way (-10.00° to 10.00°"),
        "{out}"
    );
    // The second gear turned down to its root: nothing collides, nothing is loose, and nothing turns it.
    let smooth = GEARBOX.replace(
        "let b = cut(second,",
        "let b = cut(intersect(second, move(cylinder(15.4mm, 4mm, z), 21.1mm, 0mm, 0mm)),",
    );
    assert_ne!(smooth, GEARBOX);
    let (code, out) = assembly("smooth", &smooth);
    assert_eq!(code, Some(1), "{out}");
    for said in [
        "[E0526] Error: `gear_drive`: the teeth on the finished parts let go of each other",
        "gear_drive(first, second);",
        "error: a `gear_drive` lacks teeth where its gears need them",
    ] {
        assert!(out.contains(said), "{said:?} is not in:\n{out}");
    }
    assert!(!out.contains("PASS: gears"), "{out}");
}
