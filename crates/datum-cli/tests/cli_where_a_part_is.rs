//! `point_distance`, `frame_angle` and `backtrack` through the commands: the same verdict from
//! `check`, `verify` and `assembly`, and no file where a part is not where it has to be.
#![cfg(feature = "occt")]

use std::path::Path;
use std::process::Command;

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
        // (The arm of the example can slide off its pin, so its assembly is never complete.)
        let (code, text) = datum(dir.path(), &["assembly", file]);
        assert_eq!((code, &verdicts(&text)), (Some(1), want), "{text}");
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
        let bare = ["build", "d.datum", "-o", "c.step", "--no-check-obligations"];
        assert_eq!(datum(dir.path(), &bare).0, Some(0));
    }
}
