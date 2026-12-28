//! Stated positions, limits at zero and what several assemblies or loose parts do to a verdict.

use super::words::{ask, verdicts, with_sides};
use super::*;
use crate::discharge::Status::{self, Fail, Indeterminate, Pass};

fn status(src: &str) -> (Vec<Status>, String) {
    let found = verdicts(src);
    let says: Vec<&str> = found.iter().map(|v| v.detail.as_str()).collect();
    (found.iter().map(|v| v.status).collect(), says.join("\n"))
}

/// `rail(a_m, b_m, range)` along x at marker `m`.
fn rail(a: &str, b: &str, m: &str, range: &str) -> String {
    format!(
        "    let {a}_{m} = provide({a}.{m}, Seat {{ d: 1mm }}, {m});\n    \
         let {b}_{m} = provide({b}.{m}, Seat {{ d: 1.2mm }}, {m});\n    \
         rail({a}_{m}, {b}_{m}, {range});\n"
    )
}

/// A place `name` on `part` at marker `m`.
fn place(name: &str, part: &str, m: &str) -> String {
    format!("    let {name} = provide({part}.at_{name}, Seat {{ d: 1mm }}, {m});\n")
}

const MARKS: [Mark; 4] = [
    ("m", [0.0; 2], Some(0.0)),
    ("n", [0.0, 20.0], Some(0.0)),
    ("c", [0.0, 5.0], None),
    ("d", [10.0, 5.0], None),
];

/// A carriage on two rails, 20 mm of the first and `second` of the other.
fn twin(second: &str, more: &str) -> String {
    let joints = rail("base", "shoe", "m", "0mm, 20mm, 0mm") + &rail("base", "shoe", "n", second);
    let places = place("from", "base", "c") + &place("on", "shoe", "c") + &place("by", "shoe", "d");
    machine(&MARKS, &(joints + &places + more), "base, shoe")
}

// Value: protects=a strict lower limit of 0 where the two places meet; fails_when=a bound that is
// cut at 0 counts as above it.
#[test]
fn nothing_is_not_more_than_zero() {
    let more = ask("point_distance(on, on) > 0mm")
        + &ask("frame_angle(on, by) > 0deg")
        + &ask("0mm < point_distance(from, on)")
        + &ask("point_distance(on, by) > 0mm")
        + &ask("point_distance(from, on) >= 0mm")
        + &ask("point_distance(from, on) > 0mm - 1mm");
    let (got, says) = status(&twin("0mm, 20mm", &more));
    let want = [
        Indeterminate,
        Indeterminate,
        Indeterminate,
        Pass,
        Pass,
        Pass,
    ];
    assert_eq!(got, want, "{says}");
    assert!(
        says.starts_with("0.0000mm, always, which is too near the limit to tell"),
        "{says}"
    );
}

// Value: protects=a stated position that the machine does not get to breaks the requirement, also
// for two places on one part; fails_when=they are measured without looking at the machine.
#[test]
fn a_position_that_is_not_reached_is_not_passed() {
    let more = ask("point_distance(on, by, (base_m, shoe_m, 4mm)) <= 11mm")
        + &ask("point_distance(on, by, (base_m, shoe_m, 10mm)) <= 11mm")
        + &ask("point_distance(from, on, (base_m, shoe_m, 10mm)) <= 11mm");
    let (got, says) = status(&twin("0mm, 5mm", &more));
    assert_eq!(got, [Pass, Fail, Fail], "{says}");
    assert!(
        says.contains("rail #1 (`n` / `n`) is past its range"),
        "{says}"
    );
}

// Value: protects=two drives that are both stated go to their places together; fails_when=one waits
// for the other and a loop that is closed all the way is called open.
#[test]
fn stated_drives_go_together() {
    let at = "(base_m, shoe_m, 10mm), (base_n, shoe_n, 10mm)";
    let off = "(base_m, shoe_m, 10mm), (base_n, shoe_n, 9mm)";
    let more = ask(&format!("point_distance(from, on, {at}) <= 10.001mm"))
        + &ask(&format!("point_distance(from, on, {at}) <= 9.999mm"))
        + &ask(&format!("point_distance(from, on, {off}) <= 100mm"));
    let (got, says) = status(&twin("0mm, 20mm, 0mm", &more));
    assert_eq!(got, [Pass, Fail, Indeterminate], "{says}");
}

// Value: protects=with two drives open it is said that one of them does not get through its range:
// broken where nothing else can make way for it, open where the other drive may;
// fails_when=only the choice of a drive is asked for, or a five-bar that one drive can free fails.
#[test]
fn an_open_drive_that_is_stuck_is_told() {
    let sled = "    let sled = move(box(4mm, 4mm, 1mm), 0mm, 0mm, 9mm);\n".to_string()
        + "    let e = move(rotate(cylinder(1mm, 1mm, datum_z()), 0, 1, 0, 90deg), 0mm, 9mm, 0mm);\n"
        + &rail("shoe", "sled", "e", "0mm, 10mm")
        + &place("far", "sled", "c")
        + &ask("point_distance(from, far) <= 100mm");
    let src = twin("0mm, 5mm", &sled).replace("assembly(base, shoe)", "assembly(base, shoe, sled)");
    let (got, says) = status(&src);
    assert_eq!(got, [Fail], "{says}");
    assert!(
        says.contains("rail #1 (`n` / `n`) is past its range"),
        "{says}"
    );

    let marks = [
        ("o", [-40.0, 0.0], None),
        ("q", [40.0, 0.0], None),
        ("a", [-40.0, 30.0], None),
        ("b", [40.0, 30.0], None),
        ("c", [0.0, 60.0], None),
    ];
    let joints = joint("pivot", "base", "left", "o", ", 0deg, 90deg")
        + &joint("pivot", "base", "right", "q", ", 0deg, 90deg")
        + &joint("pivot", "left", "up", "a", "")
        + &joint("pivot", "right", "down", "b", "")
        + &joint("pivot", "up", "down", "c", "")
        + &place("from", "base", "c")
        + &place("tip", "up", "c")
        + &ask("point_distance(from, tip) <= 500mm");
    let (got, says) = status(&machine(&marks, &joints, "base, left, right, up, down"));
    assert_eq!(got, [Indeterminate], "{says}");
    assert!(
        says.contains("pivot #0") && says.contains("pivot #1"),
        "{says}"
    );
    assert!(says.contains("With the others as built pivot #0"), "{says}");
}

// Value: protects=a part that no connector holds has no place in the machine; fails_when=what is on
// it is judged as if it had.
#[test]
fn a_loose_part_is_not_judged() {
    let more = "    let loose = move(box(4mm, 4mm, 1mm), 0mm, 0mm, 30mm);\n".to_string()
        + &place("p", "loose", "c")
        + &place("q", "loose", "d")
        + &ask("point_distance(p, q) <= 11mm")
        + &ask("point_distance(from, q) <= 11mm");
    let src =
        twin("0mm, 20mm", &more).replace("assembly(base, shoe)", "assembly(base, shoe, loose)");
    let (got, says) = status(&src);
    assert_eq!(got, [Indeterminate; 2], "{says}");
}

// Value: protects=the distance to a point on the axis of a part that turns freely is the same
// whichever place is named first; fails_when=the order decides, or a point beside the axis passes.
#[test]
fn the_order_of_two_places_does_not_matter() {
    let marks = [
        ("o", [0.0; 2], None),
        ("c", [10.0, 0.0], None),
        ("d", [3.0, 0.0], None),
    ];
    let bolt =
        "    bolt(provide(base.h, Seat { d: 3mm }, o), provide(plate.h, Seat { d: 3.4mm }, o), \
                cap_screw(M3, 10));\n";
    let pivot = joint("pivot", "base", "plate", "o", "");
    for holds in [bolt, &pivot] {
        let joints = holds.to_string()
            + &place("p", "plate", "o")
            + &place("q", "base", "c")
            + &place("r", "plate", "d")
            + &ask("point_distance(q, p) <= 10.01mm")
            + &ask("point_distance(p, q) <= 10.01mm")
            + &ask("point_distance(p, q) <= 9.99mm")
            + &ask("point_distance(q, r) <= 20mm")
            + &ask("point_distance(r, q) <= 20mm");
        let (got, says) = status(&machine(&marks, &joints, "base, plate"));
        assert_eq!(
            got,
            [Pass, Pass, Fail, Indeterminate, Indeterminate],
            "{says}"
        );
    }
}

// Value: protects=a line is judged where the point that moves on it is; fails_when=another emitted
// assembly of the same parts makes the source wrong.
#[test]
fn a_line_belongs_to_the_assembly_of_its_point() {
    let glue = |a: &str, b: &str, m: &str| {
        format!(
            "    glue(provide({a}.{m}_g{b}, Seat {{ d: 1mm }}, {m}), \
             provide({b}.{m}_g{a}, Seat {{ d: 1mm }}, {m}));\n"
        )
    };
    let more = "    let left = move(box(4mm, 4mm, 1mm), 0mm, 0mm, 30mm);\n    \
                let right = move(box(4mm, 4mm, 1mm), 0mm, 0mm, 31mm);\n"
        .to_string()
        + &glue("base", "left", "c")
        + &glue("base", "right", "d")
        + &place("a", "left", "c")
        + &place("b", "right", "d")
        + &ask("backtrack(a, b, on) <= 0mm");
    let src = twin("0mm, 20mm", &more)
        .replace("assembly(base, shoe)", "assembly(base, shoe, left, right)")
        .replace(
            "    emit m;\n",
            "    emit m;\n    emit assembly(left, right);\n",
        );
    let (got, says) = status(&src);
    assert_eq!(got, [Pass], "{says}");
}

// Value: protects=of several assemblies that break a limit the one that is farthest off is named, by
// its place among the emits; fails_when=the first one is.
#[test]
fn the_worst_assembly_is_named() {
    let bodies: String = ["low", "top", "thin", "thick"]
        .iter()
        .map(|n| format!("    let {n} = box(4mm, 4mm, 1mm);\n"))
        .collect();
    let mark = |z: f64| format!("move(cylinder(1mm, 1mm, datum_z()), 0mm, 0mm, {z}mm)");
    let glued = |s: &str, h: f64| {
        let join = |a: &str, b: &str, za: f64, zb: f64| {
            format!(
                "    glue(provide({a}.{s}_{b}, Seat {{ d: 1mm }}, {}), \
                 provide({b}.{s}_{a}, Seat {{ d: 1mm }}, {}));\n",
                mark(za),
                mark(zb)
            )
        };
        join("low", s, 0.0, 0.0) + &join(s, "top", h, 0.0)
    };
    let src = format!(
        "struct Seat {{ d: Length }}\nfn main() {{\n    process fdm;\n{bodies}{}{}    \
         let a = provide(low.a, Seat {{ d: 1mm }}, {});\n    \
         let b = provide(top.b, Seat {{ d: 1mm }}, {});\n{}    \
         let one = assembly(low, thin, top);\n    emit one;\n    emit one;\n    \
         emit assembly(low, thick, top);\n}}\n",
        glued("thin", 2.0),
        glued("thick", 20.0),
        mark(0.0),
        mark(0.0),
        ask("point_distance(a, b) <= 1mm") + &ask("point_distance(a, b) >= 30mm")
    );
    let found = verdicts(&src);
    let near = |k: usize, to: f64| (found[k].measured.unwrap() - to).abs() < BAND.0;
    assert!(
        near(0, 20.0) && found[0].detail.contains("(emit #3"),
        "{found:#?}"
    );
    assert!(
        near(1, 2.0) && found[1].detail.contains("(emit #1"),
        "{found:#?}"
    );
    // A bought part that is emitted counts, too.
    let first = "    let one = assembly(low, thin, top);\n";
    let found = verdicts(&src.replace(first, &format!("{first}    emit ball_bearing(608);\n")));
    assert!(found[0].detail.contains("(emit #4"), "{found:#?}");
    assert!(found[1].detail.contains("(emit #2"), "{found:#?}");
}

// Value: protects=the other joints of the machine go on being checked where a position is stated;
// fails_when=a stated position is taken for reached.
#[test]
fn a_stated_position_of_a_linkage_is_followed_to() {
    let more = ask("point_distance(c_on, c_on, (one, two, 30deg)) <= 1mm");
    let (got, says) = status(&with_sides(80.0, &more));
    assert_eq!(got, [Pass], "{says}");
    let src = with_sides(80.0, &more).replace(
        "provide(rocker.q_b, Seat { d: 1.2mm }, q)",
        "provide(rocker.q_b, Seat { d: 1.2mm }, q), 0deg, 20deg",
    );
    let (got, says) = status(&src);
    assert_eq!(got, [Fail], "{says}");
}

/// An arm on a driven pivot at the origin that a second bearing 10 mm beside it holds fast.
fn held_fast(more: &str, parts: &str) -> String {
    let marks = [("o", [0.0; 2], None), ("c", [10.0, 0.0], None)];
    let joints = "    let a = provide(base.axle, Seat { d: 1mm }, o);\n    \
                  let b = provide(arm.hub, Seat { d: 1.2mm }, o);\n    \
                  pivot(a, b, 0deg, 90deg, 0deg);\n"
        .to_string()
        + &joint("pivot", "base", "arm", "c", "")
        + &place("p", "arm", "o")
        + &place("t", "arm", "c")
        + more;
    machine(&marks, &joints, parts)
}

// Value: protects=a drive that a loop holds fast fails, also for two places on the driven part and
// with another drive open that has no part in that loop; fails_when=the other drive is asked for
// instead, or the places are measured without the machine.
#[test]
fn a_drive_that_is_held_fast_fails_whatever_else_is_open() {
    let more = ask("point_distance(p, t, (a, b, 90deg)) <= 10.1mm");
    let (got, says) = status(&held_fast(&more, "base, arm"));
    assert_eq!(got, [Fail], "{says}");
    let more = joint("slide", "arm", "shoe", "o", ", 0mm, 10mm, 0mm")
        + &place("s", "shoe", "o")
        + &ask("point_distance(a, s) <= 30mm");
    let (got, says) = status(&held_fast(&more, "base, arm, shoe"));
    assert_eq!(got, [Fail], "{says}");
    assert!(
        says.contains("pivot #0") && says.contains("does not close"),
        "{says}"
    );
}

// Value: protects=a stated position that a loop bars breaks the requirement, whatever drive outside
// of that loop is stated or open too, and only then; fails_when=such a drive is thought to make way,
// or one in the same loop is not.
#[test]
fn a_loop_that_bars_a_stated_position_fails_beside_another_drive() {
    let shoe = "    let g = provide(arm.guide, Seat { d: 1mm }, o);\n    \
                let h = provide(shoe.bush, Seat { d: 1.2mm }, o);\n    \
                slide(g, h, 0mm, 10mm, 0mm);\n"
        .to_string()
        + &place("s", "shoe", "o");
    let more = shoe
        + &ask("point_distance(a, s, (a, b, 90deg)) <= 30mm")
        + &ask("point_distance(a, s, (a, b, 90deg), (g, h, 0mm)) <= 30mm")
        + &ask("point_distance(a, s, (g, h, 5mm), (a, b, 90deg)) <= 30mm");
    let (got, says) = status(&held_fast(&more, "base, arm, shoe"));
    assert_eq!(got, [Fail; 3], "{says}");
    assert!(
        says.contains("a loop of the linkage does not close"),
        "{says}"
    );

    // Two cranks of 50 mm stand 80 mm apart, and two bars of 50 mm join their ends. With the second
    // crank as drawn the first one cannot go out by 90 degrees; if that one follows, it can.
    let marks = [
        ("o", [-40.0, 0.0], None),
        ("q", [40.0, 0.0], None),
        ("a", [-40.0, 50.0], None),
        ("b", [40.0, 50.0], None),
        ("c", [0.0, 80.0], None),
    ];
    let joints = "    let one = provide(base.axle, Seat { d: 1mm }, o);\n    \
                  let two = provide(left.hub, Seat { d: 1.2mm }, o);\n    \
                  pivot(one, two, 0deg, 90deg);\n"
        .to_string()
        + &joint("pivot", "base", "right", "q", ", 0deg, 90deg")
        + &joint("pivot", "left", "up", "a", "")
        + &joint("pivot", "right", "down", "b", "")
        + &joint("pivot", "up", "down", "c", "")
        + &place("from", "base", "c")
        + &place("tip", "up", "c")
        + &ask("point_distance(from, tip, (one, two, 90deg)) <= 500mm");
    let (got, says) = status(&machine(&marks, &joints, "base, left, right, up, down"));
    assert_eq!(got, [Indeterminate], "{says}");
    assert!(says.contains("is not shown to get"), "{says}");
}

// Value: protects=a drive that is shown not to get through its range breaks the requirement, also
// where a free spin leaves the place open or the other end of the range is only not decided;
// fails_when=what is not known is said before what is broken, or a spin alone breaks something.
#[test]
fn a_shown_stop_comes_before_what_is_not_known() {
    let more = joint("slide", "arm", "shoe", "o", ", 0mm, 10mm, 0mm")
        + &place("s", "shoe", "o")
        + &place("off", "shoe", "c")
        + &place("f", "base", "o")
        + &place("g", "base", "c")
        + &ask("frame_angle(a, s) <= 180deg")
        + &ask("backtrack(f, g, off) <= 100mm");
    let src = held_fast(&more, "base, arm, shoe");
    let (got, says) = status(&src);
    assert_eq!(got, [Fail; 2], "{says}");
    let free = src.replace(&joint("pivot", "base", "arm", "c", ""), "");
    assert_ne!(free, src);
    let (got, says) = status(&free);
    assert_eq!(got, [Indeterminate; 2], "{says}");
    let (angle, back) = says.split_once('\n').expect("two verdicts");
    assert!(
        angle.contains("state the position of all but one of pivot #0"),
        "{angle}"
    );
    // (A fourth argument of `backtrack` is E0100.)
    let glue = "a second `emit` that has a `glue` in place of all but one of pivot #0";
    assert!(back.contains(glue), "{back}");

    // Down the parallelogram lies flat after 60 degrees, up its rocker ends after 20.
    let src = with_sides(80.0, &ask("frame_angle(start, c_on) <= 1deg"))
        .replace("0deg, 60deg", "0deg - 90deg, 60deg")
        .replace(
            "provide(rocker.q_b, Seat { d: 1.2mm }, q)",
            "provide(rocker.q_b, Seat { d: 1.2mm }, q), 0deg - 100deg, 20deg",
        );
    let (got, says) = status(&src);
    assert_eq!(got, [Fail], "{says}");
    assert!(says.contains("is past its range"), "{says}");
}

// Value: protects=an emitted assembly without one of the places says nothing about them, whichever is
// named first; fails_when=two copies of the other one's part in it leave the requirement open.
#[test]
fn an_assembly_without_a_place_is_skipped_in_both_orders() {
    let mark = |x: f64| format!("move(cylinder(1mm, 1mm, datum_z()), {x}mm, 0mm, 0mm)");
    let glued = |a: &str, b: &str, name: &str| {
        format!(
            "    glue(provide({a}.{name}, Seat {{ d: 1mm }}, {0}), \
             provide({b}.{name}, Seat {{ d: 1mm }}, {0}));\n",
            mark(0.0)
        )
    };
    let src = format!(
        "struct Seat {{ d: Length }}\nfn main() {{\n    process fdm;\n    \
         let plate = box(20mm, 20mm, 1mm);\n    let support = move(plate, 0mm, 0mm, 0mm - 1mm);\n    \
         let one = move(plate, 0mm, 0mm, 5mm);\n    let two = move(plate, 0mm, 0mm, 6mm);\n    \
         let a = provide(plate.a, Seat {{ d: 1mm }}, {});\n    \
         let b = provide(support.b, Seat {{ d: 1mm }}, {});\n{}{}{}    \
         emit assembly(plate, support);\n    emit assembly(one, two);\n}}\n",
        mark(0.0),
        mark(10.0),
        glued("plate", "support", "down"),
        glued("one", "two", "up"),
        ask("point_distance(a, b) <= 11mm") + &ask("point_distance(b, a) <= 11mm")
    );
    let (got, says) = status(&src);
    assert_eq!(got, [Pass; 2], "{says}");
    assert_eq!(
        says.matches("not in emit #2: `b` is not in it").count(),
        2,
        "{says}"
    );
}

// Value: protects=a carriage on a path is named by what `rail_along` was given, at an arc length
// of the path, and stays undecided; fails_when=its track has to be marked, or the length is counted
// from where the carriage is drawn.
#[test]
fn a_carriage_on_a_path_is_named_by_its_own_words() {
    let src = |at: &str| {
        format!(
            "struct Seat {{ d: Length }}\nfn main() {{\n    process fdm;\n    \
             let path = point_path([(100mm * i / 20, 0.2mm * i * i, 0mm) for i in 0..21], (0, 0, 1));\n    \
             let track = sweep(polygon_profile([(-4mm, -3mm), (4mm, -3mm), (4mm, 0mm), (-4mm, 0mm)]), path);\n    \
             let shoe = on_path(move(box(6mm, 3mm, 6mm), -3mm, 0.5mm, -3mm), path, 20mm);\n    \
             let on = provide(shoe.rail, Seat {{ d: 1mm }}, on_path(cylinder(0.1mm, 0.1mm, datum_z()), path, 20mm));\n    \
             rail_along(track, on, path, 10mm, 30mm, 20mm);\n    \
             let mark = provide(track.mark, Seat {{ d: 1mm }}, cylinder(1mm, 1mm, datum_z()));\n{}    \
             emit assembly(track, shoe);\n}}\n",
            ask(&format!("point_distance(mark, on, (track, on, {at})) <= 100mm"))
        )
    };
    for at in ["10mm", "20mm", "30mm"] {
        let (got, says) = status(&src(at));
        assert_eq!(got, [Indeterminate], "{says}");
        assert!(says.contains("rail_along #0 (`rail`)"), "{says}");
    }
    let r = crate::pipeline::compile(&src("31mm"));
    let beyond = "never gets to 31.000mm: its range is 10.000mm to 30.000mm";
    let hit = |d: &crate::diag::Diagnostic| {
        d.code.as_deref() == Some("E0789") && d.message.contains(beyond)
    };
    assert!(r.diagnostics.iter().any(hit), "{:#?}", r.diagnostics);
}

// Value: protects=a marker that the finished part has turned inside out is an error at the marker,
// and only where no emitted part keeps it; fails_when=the requirement stays open without a word
// about the marker, or a mirrored twin spoils the part itself.
#[test]
fn a_marker_inside_a_mirrored_part_is_told() {
    let src = |emits: &str| {
        "struct Seat { d: Length }\nfn main() {\n    process fdm;\n    \
         let plate = box(20mm, 20mm, 2mm);\n    let o = cylinder(1mm, 1mm, datum_z());\n    \
         let a = provide(plate.a, Seat { d: 1mm }, o);\n    \
         let b = provide(plate.b, Seat { d: 1mm }, move(o, 5mm, 0mm, 0mm));\n"
            .to_string()
            + &ask("point_distance(a, b) <= 6mm")
            + emits
            + "}\n"
    };
    let one = src("    emit mirror(plate, 1.0, 0.0, 0.0);\n");
    let r = crate::pipeline::compile(&one);
    let told: Vec<_> = (r.diagnostics.iter())
        .filter(|d| d.code.as_deref() == Some("E0787"))
        .map(|d| &one[d.span.start..d.span.end])
        .collect();
    assert_eq!(told.len(), 2, "{:#?}", r.diagnostics);
    assert!(told[0].starts_with("provide(plate.a"), "{told:?}");
    let (got, says) = status(&src(
        "    emit plate;\n    emit mirror(plate, 1.0, 0.0, 0.0);\n",
    ));
    assert_eq!(got, [Pass], "{says}");
    assert!(says.contains("not in emit #2: `a` has no place"), "{says}");
}
