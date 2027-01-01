//! Whether a worm and its wheel stay on their pins, judged by the angles that their teeth give them.

use datum_core::assembly::{build_graph, loose_parts, solve};
use datum_core::discharge::Status;
use datum_core::pipeline::compile;
use datum_core::retention::prove_retention;
use datum_occt::OcctBackend;

/// A worm on a pin along Z between two collars, and a wheel of 40 teeth, 4 mm wide, on a pin along -Y. The wheel has a collar on the
/// one side only; on the other one its tab, 2 mm wide and 25 mm long, meets after `lift` mm a roof that spans 8 mm to either side
/// between 22 mm and 28 mm from the axis. `ranges` (deg): of the worm's pivot and of the wheel's.
fn wheel_is_held(lift: f64, ranges: [&str; 2]) -> bool {
    let [of_worm, of_wheel] = ranges;
    let source = format!(
        "struct Seat {{ d: Length }}\n\
         fn pin() -> Solid {{ return move(cylinder(4mm, 60mm, datum_z()), 0mm, 0mm, -30mm); }}\n\
         fn aside(s: Solid) -> Solid {{ return move(rotate(s, 1, 0, 0, 90deg), 25.715026mm, 0mm, 0mm); }}\n\
         fn collar(z: Length) -> Solid {{ return move(cylinder(7mm, 1mm, datum_z()), 0mm, 0mm, z); }}\n\
         fn main() {{ process fdm;\n    \
         let a = move(worm(1mm, 1, 20deg, 16mm, 5deg, 0.05mm), 0mm, 0mm, -8mm);\n    \
         let b = aside(move(rotate(helical_gear(1mm, 40, 20deg, 4mm, 5deg, 0.05mm), 0, 0, 1, -0.083deg), 0mm, 0mm, -2mm));\n    \
         let foot = fuse(move(box(62mm, 32mm, 3mm), -5mm, -5mm, -30mm), move(box(10mm, 3mm, 35mm), 20.7mm, 27mm, -30mm));\n    \
         let roof = fuse(move(box(6mm, 16mm, 2mm), 22mm, -8mm, {}mm), move(box(3mm, 16mm, {}mm), 27mm, -8mm, -30mm), \
         move(box(35mm, 10mm, 3mm), -5mm, -5mm, -30mm));\n    \
         let frame = fuse(foot, pin(), collar(8.1mm), collar(-9.1mm), aside(pin()), aside(collar(-3.1mm)), aside(roof));\n    \
         let one = cut(a, pin_hole());\n    \
         let other = cut(fuse(b, aside(move(box(25mm, 2mm, 0.8mm), 0mm, -1mm, 2mm)), aside(move(box(12mm, 2mm, 1mm), 4mm, -1mm, 1mm))), \
         aside(pin_hole()));\n    \
         pivot(provide(frame.a, Seat {{ d: 4mm }}, pin()), provide(one.c, Seat {{ d: 4.4mm }}, pin()){of_worm});\n    \
         pivot(provide(frame.b, Seat {{ d: 4mm }}, aside(pin())), provide(other.c, Seat {{ d: 4.4mm }}, aside(pin())){of_wheel});\n    \
         gear_drive(a, b);\n    emit assembly(frame, one, other); }}\n\
         fn pin_hole() -> Solid {{ return move(cylinder(4.4mm, 40mm, datum_z()), 0mm, 0mm, -20mm); }}\n",
        2.8 + lift,
        34.8 + lift
    );
    let result = compile(&source);
    assert!(!result.has_errors(), "{:?}\n{source}", result.diagnostics);
    let design = result.design.expect("a design");
    let graph = build_graph(&design);
    let solved = solve(&design, &graph);
    let loose = loose_parts(&design, &graph, &solved);
    let report = prove_retention(&design, &graph, &solved, &loose, &mut OcctBackend::new());
    let of = |member: usize| report.results.iter().filter(move |r| r.member == member);
    assert_eq!(
        (of(1).count(), of(2).count()),
        (2, 2),
        "{:?}",
        report.results
    );
    assert!(
        of(1).all(|r| r.status == Status::Pass),
        "the worm stands between two collars: {:?}",
        report.results
    );
    of(2).all(|r| r.status == Status::Pass)
}

// Value: protects=a wheel is held on its pin at the angles that its worm leaves it, and only while the two are in mesh; fails_when=the
// teeth of a crossed pair hold no angle, or hold one that they have let go of; why_new=only gears on parallel shafts held one;
// seam=retention; no_claim=friction (a worm that locks itself)
#[test]
fn a_wheel_is_held_over_the_angles_that_its_worm_gives_it() {
    // The tab, 1 mm to either side, leaves the roof past asin(9 / 25) = 21 degrees at the soonest. Half a turn of the worm is 4.5
    // degrees of the wheel.
    let half_a_turn = [", -180deg, 180deg", ""];
    assert!(wheel_is_held(0.5, half_a_turn));
    // The teeth touch within 0.24 mm of the middle of the wheel's 4 mm: it is out of the thread after 1.8 mm, and turns freely.
    assert!(!wheel_is_held(3.0, half_a_turn));
}

#[test]
fn a_wheel_that_turns_past_its_roof_is_not_held() {
    assert!(!wheel_is_held(0.5, ["", ", -60deg, 60deg"]));
    assert!(!wheel_is_held(0.5, ["", ""]));
}
