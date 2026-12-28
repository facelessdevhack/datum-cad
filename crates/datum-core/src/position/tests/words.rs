//! `point_distance` and `frame_angle` as a source says them, against closed formulas.

use super::*;
use crate::discharge::{ObligationResult, Status};

/// A parallelogram: two cranks of `ARM` at 80 mm, the platform on their pins `gap` apart. The
/// platform's middle starts at `c`. Joint 0 is driven.
const ARM: f64 = 50.0;

fn carrier(gap: f64, range: &str, more: &str) -> String {
    let up = 60.0_f64.to_radians();
    let a = [-40.0 + ARM * up.cos(), ARM * up.sin()];
    let b = [40.0 + ARM * up.cos(), ARM * up.sin()];
    let marks = [
        ("o", [-40.0, 0.0], None),
        ("q", [40.0, 0.0], None),
        ("a", a, None),
        ("b", b, None),
        ("far", [a[0] + gap, a[1]], None),
        ("c", [a[0] + 40.0, a[1]], None),
        ("h", [ARM * 90.0_f64.to_radians().cos(), ARM], None),
    ];
    let mut joints = joint("pivot", "base", "crank", "o", range)
        + &joint("pivot", "base", "rocker", "q", "")
        + &joint("pivot", "crank", "plate", "a", "");
    joints += "    pivot(provide(rocker.b_a, Seat { d: 1mm }, b), \
               provide(plate.b_b, Seat { d: 1.2mm }, far));\n";
    joints += "    let c_on = provide(plate.c_on, Seat { d: 1mm }, c);\n    \
               let start = provide(base.start, Seat { d: 1mm }, c);\n    \
               let top = provide(base.top, Seat { d: 1mm }, h);\n";
    machine(&marks, &(joints + more), "base, crank, plate, rocker")
}

pub(super) fn verdicts(src: &str) -> Vec<ObligationResult> {
    let r = crate::pipeline::compile(src);
    assert!(r.accepted(), "{:#?}\n{src}", r.diagnostics);
    let roots: Vec<_> = r.emits.iter().filter_map(|e| e.shape).collect();
    let design = r.design.expect("a design");
    super::super::judge(&design, &roots).into_values().collect()
}

pub(super) fn ask(what: &str) -> String {
    format!("    obligation({what}, fdm);\n")
}

/// As [`carrier`], with the sides of joint 0 given a name.
pub(super) fn with_sides(gap: f64, more: &str) -> String {
    let src = carrier(gap, ", 0deg, 60deg", more);
    let sides = "    let one = provide(base.o_a, Seat { d: 1mm }, o);\n    \
                 let two = provide(crank.o_b, Seat { d: 1.2mm }, o);\n    pivot(one, two";
    let was = "    pivot(provide(base.o_a, Seat { d: 1mm }, o), \
               provide(crank.o_b, Seat { d: 1.2mm }, o)";
    assert!(src.contains(was), "{src}");
    src.replace(was, sides)
}

// Value: protects=a right parallelogram passes where it is and how it is turned, over the whole
// motion and at a stated place, a limit that is met exactly included; fails_when=the proof or the
// comparison loses the machine it was built for.
#[test]
fn a_right_parallelogram_is_where_it_should_be() {
    let more = ask("frame_angle(start, c_on) <= 0.05deg")
        + &ask("point_distance(top, c_on, (one, two, 30deg)) <= 0.05mm")
        + &ask("point_distance(start, c_on, (one, two, 60deg)) <= 50mm")
        + &ask("50mm <= point_distance(start, c_on, (one, two, 60deg))");
    for v in verdicts(&with_sides(80.0, &more)) {
        assert_eq!(v.status, Status::Pass, "{v:?}");
    }
}

// Value: protects=a link 1 mm short fails, with the numbers of the plane formula;
// fails_when=the platform's turn or its miss is not seen, or measured at a pose the crank is not in.
#[test]
fn a_link_that_is_too_short_fails_with_its_true_numbers() {
    let more = ask("point_distance(start, c_on, (one, two, 0deg)) <= 0.05mm")
        + &ask("frame_angle(start, c_on, (one, two, 0deg)) <= 0.05deg");
    // (As built the short link pushes the crank a little below its drawn place.)
    let src = with_sides(79.0, &more).replace("0deg, 60deg", "0deg - 5deg, 60deg");
    let found = verdicts(&src);
    // Drawn with the pins 1 mm apart, the loop closes with the crank held and the rest giving way.
    let bar = FourBar {
        ground: 80.0,
        crank: ARM,
        rod: 79.0,
        rocker: ARM,
        drawn: 60.0_f64.to_radians(),
        side: 1.0,
    };
    let (_, rod, _) = [1.0, -1.0]
        .into_iter()
        .filter_map(|side| FourBar { side, ..bar }.pose(bar.drawn))
        .min_by(|a, b| a.1.abs().total_cmp(&b.1.abs()))
        .expect("a pose");
    // The middle of the platform is 40 mm along the rod, drawn 40 mm beside the pin.
    let miss = (40.0 * (rod.cos() - 1.0)).hypot(40.0 * rod.sin());
    let [far, turned] = &found[..] else {
        panic!("{found:?}");
    };
    assert_eq!((far.status, turned.status), (Status::Fail, Status::Fail));
    assert!(
        (far.measured.expect("mm") - miss).abs() < BAND.0,
        "{far:?} {miss}"
    );
    let angle = turned.measured.expect("rad");
    assert!((angle - rod.abs()).abs() < BAND.1, "{turned:?} {rod}");
}

// Value: protects=limits just beyond and just short of the true worst; fails_when=a comparison
// is turned round, or a bound is not cut fine enough.
#[test]
fn a_limit_by_the_true_worst_decides() {
    // The platform's middle leaves its start by the chord of 60 degrees: 50 mm.
    for (limit, status) in [
        ("<= 50.01mm", Status::Pass),
        ("<= 49.99mm", Status::Fail),
        (">= 0mm", Status::Pass),
        (">= 0.01mm", Status::Fail),
    ] {
        let more = ask(&format!("point_distance(start, c_on) {limit}"));
        let found = verdicts(&with_sides(80.0, &more));
        assert_eq!(found[0].status, status, "{limit}: {found:?}");
    }
}

// Value: protects=what cannot be decided says so and names the joint; fails_when=a free part passes.
#[test]
fn a_part_that_nothing_drives_is_not_decided() {
    let marks = [
        ("o", [0.0; 2], None),
        ("a", [10.0, 0.0], None),
        ("c", [30.0, 0.0], None),
    ];
    let joints = joint("pivot", "base", "crank", "o", ", 0deg, 60deg")
        + &joint("pivot", "crank", "plate", "a", "")
        + "    let c_on = provide(plate.c_on, Seat { d: 1mm }, c);\n    \
           let start = provide(base.start, Seat { d: 1mm }, c);\n"
        + &ask("point_distance(start, c_on) <= 1000mm")
        + &ask("frame_angle(start, c_on) <= 1deg");
    for v in verdicts(&machine(&marks, &joints, "base, crank, plate")) {
        assert_eq!(v.status, Status::Indeterminate, "{v:?}");
        assert!(v.detail.contains("pivot #1"), "{v:?}");
    }
}

// Value: protects=each wrong use has its code and says what to write; fails_when=one compiles or
// ends in a text that does not help.
#[test]
fn wrong_uses_are_told() {
    for (line, code, says) in [
        ("let x = point_distance(start, c_on);", "E0313", "inside `obligation(...)`"),
        ("obligation(point_distance(start, c_on) == 0mm, fdm);", "E0313", "write `<=`"),
        ("obligation(2 * point_distance(start, c_on) <= 1mm, fdm);", "E0313", "compares one"),
        ("obligation(point_distance(plate, base) <= 1mm, fdm);", "E0100", "give it a place"),
        ("obligation(point_distance(start, c_on, 30deg) <= 1mm, fdm);", "E0100", "(side, side, value)"),
        ("obligation(distance(start, c_on) <= 1mm, fdm);", "E0100", "`point_distance(a, b)`"),
        ("obligation(angle(start, c_on) <= 1deg, fdm);", "E0100", "`frame_angle(a, b)`"),
        ("obligation(offset(start, c_on) <= 1mm, fdm);", "E0100", "`point_distance(a, b)`"),
        ("obligation(turn(start, c_on) <= 1deg, fdm);", "E0100", "`frame_angle(a, b)`"),
        ("obligation(monotonic(start, c_on), fdm);", "E0100", "backtrack(from, to, point)"),
        (
            "let bare = provide(base.bare, Seat { d: 1mm }); \
             obligation(point_distance(bare, c_on) <= 1mm, fdm);",
            "E0787",
            "no place of its own",
        ),
        ("obligation(point_distance(start, c_on, (two, one, 3deg)) <= 1mm, fdm);", "E0788", "other way round"),
        ("obligation(point_distance(start, c_on, (one, c_on, 3deg)) <= 1mm, fdm);", "E0788", "not the two sides"),
        ("obligation(point_distance(start, c_on, (one, two, 3mm)) <= 1mm, fdm);", "E0788", "an Angle"),
        (
            "obligation(point_distance(start, c_on, (one, two, 3deg), (one, two, 4deg)) <= 1mm, fdm);",
            "E0788",
            "two positions",
        ),
        ("obligation(point_distance(start, c_on, (one, two, 61deg)) <= 1mm, fdm);", "E0789", "0.00° to 60.00°"),
    ] {
        let r = crate::pipeline::compile(&with_sides(80.0, &format!("    {line}\n")));
        let hit = |d: &crate::diag::Diagnostic| {
            d.code.as_deref() == Some(code) && d.message.contains(says)
        };
        assert!(r.diagnostics.iter().any(hit), "{line}: {:#?}", r.diagnostics);
        assert!(!r.accepted(), "{line}");
    }
}

// Value: protects=a drive elsewhere, and a plate on two rests, change no verdict; fails_when=every
// loop of the machine has a say again.
#[test]
fn what_moves_elsewhere_does_not_matter() {
    let more = ask("frame_angle(start, c_on) <= 0.05deg");
    let knob = "    let e = move(cylinder(1mm, 1mm, datum_z()), 0mm, -30mm, 0mm);\n    \
                let f = move(cylinder(1mm, 1mm, datum_z()), 20mm, -30mm, 0mm);\n    \
                let knob = move(box(4mm, 4mm, 1mm), 0mm, 0mm, 9mm);\n    \
                let lid = move(box(4mm, 4mm, 1mm), 0mm, 0mm, 10mm);\n"
        .to_string()
        + &joint("pivot", "base", "knob", "e", ", 0deg, 90deg")
        + "    rest(provide(base.r, Seat { d: 1mm }, e), provide(lid.r, Seat { d: 1mm }, e));\n    \
           rest(provide(base.s, Seat { d: 1mm }, f), provide(lid.s, Seat { d: 1mm }, f));\n";
    let src = with_sides(80.0, &(knob + &more)).replace(
        "assembly(base, crank, plate, rocker)",
        "assembly(base, crank, plate, rocker, knob, lid)",
    );
    let found = verdicts(&src);
    assert_eq!(found[0].status, Status::Pass, "{found:?}");
}
