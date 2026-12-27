//! The ways a part goes in: along the walls of its pocket however that is turned, and never through a
//! wall that is thinner than the distance between two samples of the way.

use std::process::Command;

/// `datum assembly` of `source`: the exit code, and all it says.
fn assembly(name: &str, source: &str) -> (Option<i32>, String) {
    let file =
        std::env::temp_dir().join(format!("datum_ways_in_{name}_{}.datum", std::process::id()));
    std::fs::write(&file, source).expect("write the design");
    let out = Command::new(env!("CARGO_BIN_EXE_datum"))
        .args(["assembly", file.to_str().expect("a path in UTF-8")])
        .env("DATUM_GATE_CACHE", "off")
        .output()
        .expect("run datum");
    let _ = std::fs::remove_file(&file);
    let said = [out.stdout, out.stderr].map(|s| String::from_utf8_lossy(&s).into_owned());
    (out.status.code(), said.concat())
}

fn shut_in(name: &str, source: &str) {
    let (code, said) = assembly(name, source);
    assert_eq!(code, Some(1), "{source}\n{said}");
    assert!(said.contains("NO-ORDER"), "{said}");
}

// Value: protects=a sheet shut in below a wall thinner than the sample distance is not ordered through
// it, wherever the samples lie (the post sets that); fails_when=a sweep is judged at its samples alone.
#[test]
fn a_thin_sheet_does_not_pass_a_thin_wall() {
    for post in [21, 46] {
        shut_in(
            &format!("sheet_{post}"),
            &format!(
                "struct Seat {{ d: Length }}
fn main() {{
    process fdm;
    let room = fuse(move(box(20mm, 20mm, 5mm), 10mm, 10mm, 5mm), move(box(20mm, 20mm, 30mm), 10mm, 10mm, 10.8mm));
    let base = fuse(cut(box(40mm, 40mm, 20mm), room), move(box(5mm, 5mm, {post}mm), 35mm, 35mm, 0mm));
    let sheet = move(box(12mm, 12mm, 1mm), 14mm, 14mm, 5mm);
    let at = move(cylinder(1mm, 1mm, datum_z()), 20mm, 20mm, 5mm);
    glue(provide(base.s, Seat {{ d: 1mm }}, at), provide(sheet.s, Seat {{ d: 1mm }}, at));
    emit assembly(base, sheet);
}}"
            ),
        );
    }
}
