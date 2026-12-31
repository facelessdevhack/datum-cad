//! Gearboxes of a worm drive and one more stage: a spur gear, or a second worm, on the shaft of the wheel.

use datum_core::assembly::{build_graph, loose_parts, solve};
use datum_core::discharge::Status;
use datum_core::gear_drive::turns_with;
use datum_core::motion_check::check_motion;
use datum_core::pipeline::compile;
use datum_core::retention::prove_retention;
use datum_occt::OcctBackend;

/// A worm of one thread on a pin along +Z (part 1), its wheel of 40 teeth on a pin along -Y (part 2), and what that drives (part 3).
/// Part 3 has a collar below it only; above it its tab, 2 mm wide and 25 mm long, meets after 0.5 mm a roof that spans 8 mm to either
/// side between 22 mm and 28 mm from its axis: it leaves that past asin(9 / 25) = 21 degrees at the soonest.
const GEARBOX: &str = r#"
struct Seat { d: Length }
fn round(d: Length, from: Length, to: Length) -> Solid { return move(cylinder(d, to - from, datum_z()), 0mm, 0mm, from); }
fn second(s: Solid) -> Solid { return move(rotate(s, 1, 0, 0, 90deg), 25.715026mm, 0mm, 0mm); }
fn third(s: Solid) -> Solid { return PLACE; }
fn main() {
    process fdm;
    let screw = move(worm(1mm, 1, 20deg, 16mm, 5deg, 0.05mm), 0mm, 0mm, -8mm);
    let wheel = second(move(rotate(helical_gear(1mm, 40, 20deg, 4mm, 5deg, 0.05mm), 0, 0, 1, -0.083deg), 0mm, 0mm, -2mm));
    let small = second(SMALL);
    let big = third(BIG);
    let foot = fuse(move(box(90mm, 85mm, 3mm), -5mm, -55mm, -30mm), move(box(10mm, 3mm, 62mm), 20.7mm, 27mm, -30mm));
    let ends = fuse(round(4mm, -30mm, 30mm), round(7mm, -9.1mm, -8.1mm), round(7mm, 8.1mm, 9.1mm),
                    second(fuse(round(4mm, -30mm, 38mm), round(7mm, -3.1mm, -2.1mm), round(7mm, TOP, TOP + 1mm))));
    let roof = third(fuse(round(4mm, -30mm, HIGH + 4mm), round(7mm, HIGH - 5.1mm, HIGH - 4.1mm), move(box(35mm, 10mm, 3mm), -5mm, -5mm, -30mm),
                          move(box(3mm, 16mm, HIGH + 32mm), 27mm, -8mm, -30mm), move(box(6mm, 16mm, 2mm), 22mm, -8mm, HIGH + 1.3mm)));
    let frame = fuse(foot, ends, roof);
    let one = cut(screw, round(4.4mm, -20mm, 20mm));
    let two = cut(fuse(wheel, small, second(round(8mm, 0mm, TOP - 0.1mm))), second(fuse(round(4.4mm, -20mm, 40mm), round(4.4mm, -20mm, 40mm) CUT_2)));
    let three = cut(fuse(big, third(move(box(25mm, 2mm, 0.8mm), 0mm, -1mm, HIGH))), third(fuse(round(4.4mm, -20mm, 40mm), round(4.4mm, -20mm, 40mm) CUT_3)));
    let at = round(4mm, -2mm, 2mm);
    pivot(provide(frame.a, Seat { d: 4mm }, at), provide(one.c, Seat { d: 4.4mm }, at) RANGE_1);
    pivot(provide(frame.b, Seat { d: 4mm }, second(at)), provide(two.c, Seat { d: 4.4mm }, second(at)) RANGE_2);
    pivot(provide(frame.c, Seat { d: 4mm }, third(at)), provide(three.c, Seat { d: 4.4mm }, third(at)));
    gear_drive(screw, wheel);
    gear_drive(small, big);
    emit assembly(frame, one, two, three);
}
"#;

/// 20 teeth on 30, 25.05 mm above the shaft of the wheel, parallel to it.
const SPUR: [(&str, &str); 5] = [
    ("PLACE", "move(second(s), 0mm, 0mm, 25.05mm)"),
    (
        "SMALL",
        "move(spur_gear(1mm, 20, 20deg, 4mm, 0.05mm), 0mm, 0mm, 6mm)",
    ),
    (
        "BIG",
        "move(spur_gear(1mm, 30, 20deg, 4mm, 0.05mm), 0mm, 0mm, 6mm)",
    ),
    ("TOP", "10.1mm"),
    ("HIGH", "10mm"),
];

/// A second worm like the first one, 26 mm along the shaft, on a second wheel like the first one, whose shaft goes along +Z again.
const WORM: [(&str, &str); 5] = [
    ("PLACE", "move(s, 51.430052mm, -26mm, 0mm)"),
    ("SMALL", "move(worm(1mm, 1, 20deg, 16mm, 5deg, 0.05mm), 0mm, 0mm, 18mm)"),
    ("BIG", "move(rotate(helical_gear(1mm, 40, 20deg, 4mm, 5deg, 0.05mm), 0, 0, 1, -0.9196deg), 0mm, 0mm, -2mm)"),
    ("TOP", "34.1mm"),
    ("HIGH", "2mm"),
];

const HALF_A_TURN: Option<(usize, f64)> = Some((1, 180.0));

/// `ranged`: the part (1 or 2) whose pivot has a range, and how far that goes to either side (deg). `cut`: what is taken of parts 2 and
/// 3, in their own frames.
fn gearbox(stage: &[(&str, &str)], ranged: Option<(usize, f64)>, cut: [&str; 2]) -> String {
    let range = |part: usize| match ranged {
        Some((of, t)) if of == part => format!(", {}deg, {t}deg", -t),
        _ => String::new(),
    };
    let source = (stage.iter()).fold(GEARBOX.to_string(), |s, (name, what)| s.replace(name, what));
    source
        .replace(" RANGE_1", &range(1))
        .replace(" RANGE_2", &range(2))
        .replace(" CUT_2", cut[0])
        .replace(" CUT_3", cut[1])
}

/// What the teeth of both drives and the whole motion are told.
fn turned(source: &str) -> ([Status; 2], Status, String) {
    let result = compile(source);
    assert!(result.accepted(), "{:#?}\n{source}", result.diagnostics);
    let design = result.design.expect("a design");
    let graph = build_graph(&design);
    let report = check_motion(&design, &graph, &mut OcctBackend::new());
    let [first, second] = &report.teeth[..] else {
        panic!("two gear drives: {:?}", report.teeth);
    };
    let said = format!("{}\n{}", first.detail, second.detail);
    ([first.status, second.status], report.status(), said)
}

/// How far part 3 turns for one turn of the worm.
fn last_turns(source: &str) -> f64 {
    let design = compile(source).design.expect("a design");
    let graph = build_graph(&design);
    let of = turns_with(&design, &graph);
    let [(_, follow)] = &of[..] else {
        panic!("one leader: {of:?}");
    };
    follow.last().expect("part 3 turns").1
}

fn is_held(source: &str) -> bool {
    let result = compile(source);
    assert!(result.accepted(), "{:#?}\n{source}", result.diagnostics);
    let design = result.design.expect("a design");
    let graph = build_graph(&design);
    let solved = solve(&design, &graph);
    let loose = loose_parts(&design, &graph, &solved);
    let report = prove_retention(&design, &graph, &solved, &loose, &mut OcctBackend::new());
    let of = |member: usize| report.results.iter().filter(move |r| r.member == member);
    for stays in [1, 2] {
        assert!(
            of(stays).count() == 2 && of(stays).all(|r| r.status == Status::Pass),
            "{:?}",
            report.results
        );
    }
    assert_eq!(of(3).count(), 2, "{:?}", report.results);
    of(3).all(|r| r.status == Status::Pass)
}

// Value: protects=the usual gearbox, a worm drive and a spur stage behind it, passes, and each pair is asked for its own teeth; fails_when=
// the slides of a parallel pair are taken for those of a crossed one in the same train, or one pair answers for the other; why_new=no
// train had both; seam=none
#[test]
fn a_spur_stage_behind_a_worm_wheel() {
    let whole = gearbox(&SPUR, HALF_A_TURN, ["", ""]);
    // 1 / 40 for the wheel; 20 / 30 of that, backwards, for the last gear.
    assert!((last_turns(&whole) + 1.0 / 60.0).abs() < 1e-12);
    let (teeth, all, said) = turned(&whole);
    assert_eq!((teeth, all), ([Status::Pass; 2], Status::Pass), "{said}");
}

#[test]
fn a_tooth_that_one_stage_lacks_is_missing_there_only() {
    // A hole through the tooth of the wheel that stands at the worm (its own -X); in the test below one through a tooth of the last gear
    // beside the gap that stands on the pinion (its own -Y): 6 degrees on.
    let of_wheel = ", move(cylinder(3mm, 4mm, datum_z()), -20mm, 0mm, -2mm)";
    let (teeth, all, said) = turned(&gearbox(&SPUR, HALF_A_TURN, [of_wheel, ""]));
    assert_eq!(
        (teeth, all),
        ([Status::Fail, Status::Pass], Status::Fail),
        "{said}"
    );
}

#[test]
fn a_tooth_that_the_last_gear_lacks_is_missing_there_only() {
    let of_last = ", rotate(move(cylinder(3mm, 4mm, datum_z()), 15mm, 0mm, 6mm), 0, 0, 1, -84deg)";
    let (teeth, all, said) = turned(&gearbox(&SPUR, HALF_A_TURN, ["", of_last]));
    assert_eq!(
        (teeth, all),
        ([Status::Pass, Status::Fail], Status::Fail),
        "{said}"
    );
}

// Value: protects=the angles that the last gear of a train with crossed pairs takes on its pin; fails_when=a ratio is lost between a
// crossed and a parallel pair or between two crossed ones; why_new=retention knew one crossed pair alone; seam=retention
#[test]
fn the_last_gear_is_held_over_the_angles_that_the_worm_gives_it() {
    // Half a turn of the worm is 3 degrees of the spur gear, a quarter turn of the wheel 60.
    assert!(is_held(&gearbox(&SPUR, HALF_A_TURN, ["", ""])));
    assert!(!is_held(&gearbox(&SPUR, Some((2, 90.0)), ["", ""])));
    assert!(!is_held(&gearbox(&SPUR, None, ["", ""])));
}

#[test]
fn a_second_worm_behind_a_worm_wheel_passes_with_both_pairs() {
    // (A quarter of a turn of the first worm: the teeth are asked for alike, at less cost.)
    let whole = gearbox(&WORM, Some((1, 90.0)), ["", ""]);
    assert!((last_turns(&whole).abs() - 1.0 / 1600.0).abs() < 1e-12);
    let (teeth, all, said) = turned(&whole);
    assert_eq!((teeth, all), ([Status::Pass; 2], Status::Pass), "{said}");
}

#[test]
fn the_wheel_of_a_second_worm_is_held_over_its_angles() {
    // 0.1125 degrees for half a turn of the first worm.
    assert!(is_held(&gearbox(&WORM, HALF_A_TURN, ["", ""])));
}

#[test]
fn the_wheel_of_a_second_worm_without_a_range_is_not_held() {
    assert!(!is_held(&gearbox(&WORM, None, ["", ""])));
}
