//! Gear trains with high ratios: what turns hundreds of times is decided over the whole range of its drive.

use datum_core::discharge::Status;
use datum_core::motion_check::{check_motion, MotionReport};
use datum_core::pipeline::compile;
use datum_occt::OcctBackend;

fn motion_of(source: &str) -> MotionReport {
    let result = compile(source);
    assert!(!result.has_errors(), "{:?}", result.diagnostics);
    let design = result.design.expect("a design");
    let graph = datum_core::assembly::build_graph(&design);
    let m = check_motion(&design, &graph, &mut OcctBackend::new());
    assert_eq!((m.sweeps.len(), m.error.clone()), (1, None));
    m
}

/// Where (deg) the drive stands when parts `a` and `b` first collide.
fn hit(m: &MotionReport, (a, b): (usize, usize)) -> Option<f64> {
    let pair = m.sweeps[0].pairs.iter().find(|p| (p.a, p.b) == (a, b))?;
    pair.at.map(f64::to_degrees)
}

/// That nothing but `(a, b)` is in the way of anything, and where these two meet.
fn only_hit(m: &MotionReport, both: (usize, usize), [from, to]: [f64; 2]) {
    let at = hit(m, both).expect("they meet");
    assert!(at > from && at < to, "{at} is not in {from}..{to}");
    let others = m.sweeps[0].pairs.iter().filter(|p| (p.a, p.b) != both);
    let bad: Vec<_> = others.filter(|p| p.status != Status::Pass).collect();
    assert!(bad.is_empty(), "{bad:?}");
}

fn is_clear(m: &MotionReport) {
    let pairs = m.sweeps[0].pairs.iter();
    let bad: Vec<_> = pairs
        .filter(|p| p.status != Status::Pass || !p.certified)
        .collect();
    assert!(bad.is_empty(), "{bad:?}");
    assert_eq!(m.status(), Status::Pass);
}

const WORDS: &str = "struct Seat { d: Length }\n\
    fn round(d: Length, x: Length, from: Length, to: Length) -> Solid { return move(cylinder(d, to - from, datum_z()), x, 0mm, from); }\n\
    fn cog(n: Count, spin: Angle, x: Length, from: Length) -> Solid {\n    \
        return move(rotate(spur_gear(1mm, n, 20deg, 4mm), 0, 0, 1, spin), x, 0mm, from);\n}\n\
    fn finger(long: Length, at: Angle, x: Length, from: Length) -> Solid {\n    \
        return move(rotate(move(box(long, 2mm, 2mm), 0mm, -1mm, 0mm), 0, 0, 1, at), x, 0mm, from);\n}\n";

/// 80 teeth (part 1, the drive) on 10; on that shaft (part 2) 24 teeth on 18 (part 3). A finger on each of the last two,
/// both at one height above all gears: how long it is (mm) and which way it points as drawn (deg).
fn eightfold(range: &str, [first, second]: [[f64; 2]; 2]) -> String {
    let finger = |[long, at]: [f64; 2], x: &str| format!("finger({long}mm, {at}deg, {x}, 14mm)");
    let (first, second) = (finger(first, "0mm"), finger(second, "21.1mm"));
    format!(
        "{WORDS}fn main() {{\n    process fdm;\n    \
         let plate = fuse(move(box(150mm, 100mm, 3mm), -100mm, -50mm, -4mm), round(3mm, -45.15mm, -2mm, 5mm), \
             round(3mm, 0mm, -2mm, 14mm), round(3mm, 21.1mm, -2mm, 14mm));\n    \
         let a = cut(cog(80, 0deg, -45.15mm, 0mm), round(3.6mm, -45.15mm, -9mm, 50mm));\n    \
         let small = cog(10, 18deg, 0mm, 0mm);\n    let big = cog(24, 0deg, 0mm, 6mm);\n    \
         let one = cut(fuse(small, round(7mm, 0mm, 3mm, 7mm), big, round(8mm, 0mm, 9mm, 16mm), {first}), round(3.6mm, 0mm, -9mm, 50mm));\n    \
         let last = cog(18, 10deg, 21.1mm, 6mm);\n    \
         let two = cut(fuse(last, round(8mm, 21.1mm, 9mm, 16mm), {second}), round(3.6mm, 21.1mm, -9mm, 50mm));\n    \
         let (pin, bore) = (Seat {{ d: 3mm }}, Seat {{ d: 3.6mm }});\n    \
         pivot(provide(plate.a, pin, round(3mm, -45.15mm, 0mm, 4mm)), provide(a.bore, bore, round(3mm, -45.15mm, 0mm, 4mm)), {range});\n    \
         pivot(provide(plate.b, pin, round(3mm, 0mm, 0mm, 10mm)), provide(one.bore, bore, round(3mm, 0mm, 0mm, 10mm)));\n    \
         pivot(provide(plate.c, pin, round(3mm, 21.1mm, 6mm, 10mm)), provide(two.bore, bore, round(3mm, 21.1mm, 6mm, 10mm)));\n    \
         gear_drive(a, small);\n    gear_drive(big, last);\n    emit assembly(plate, a, one, two);\n}}\n"
    )
}

// Value: protects=what comes by only in the last turns of a long period of two gears is found, wherever the range begins
// and ends; fails_when=too short a period is taken for a pair, or one that ends past the range or before it;
// why_new=the pairs of a train were all looked at over the whole range; seam=check_motion
#[test]
fn fingers_that_meet_once_in_three_turns_are_found_where_the_range_has_it() {
    // Part 2 makes eight turns for one of the drive, part 3 24/18 of that. The two stand as before after three turns of
    // part 2: 135 deg of the drive. Its finger points at the other axis after 180, 540 and 900 deg, that of part 3, drawn
    // at 60 deg, has turned by 240, 720 and 1200 deg then: it stands at 300, 60 and 180 deg, so only the third time towards
    // the first. That is 112.5 deg of the drive (and -22.5), and 40 deg of part 2 before and after that the tips are 5 mm
    // apart. The second range is one degree longer than the period, the last one ends before they meet.
    let meet = [[12.0, 180.0], [12.0, 60.0]];
    only_hit(
        &motion_of(&eightfold("0deg, 360deg", meet)),
        (2, 3),
        [107.5, 112.5],
    );
    only_hit(
        &motion_of(&eightfold("-15deg, 121deg", meet)),
        (2, 3),
        [107.5, 112.5],
    );
}

#[test]
fn fingers_that_meet_once_in_three_turns_are_found_before_zero_or_not_at_all() {
    let meet = [[12.0, 180.0], [12.0, 60.0]];
    only_hit(
        &motion_of(&eightfold("-60deg, 60deg", meet)),
        (2, 3),
        [-27.5, -22.5],
    );
    is_clear(&motion_of(&eightfold("-15deg, 105deg", meet)));
    // Fingers too short for one another.
    is_clear(&motion_of(&eightfold(
        "0deg, 360deg",
        [[9.0, 180.0], [9.0, 60.0]],
    )));
}

/// Three pairs of gears, 80 on 10, 80 on 10, 160 on 10: the last shaft (part 4) turns 1024 times as far as the first one
/// (part 1). A finger on it, its end `long` mm off its axis, above all gears. A post of the plate (part 0), 1 mm thick,
/// stands 8 mm off that axis at 100 deg.
fn thousandfold(long: f64) -> String {
    format!(
        "{WORDS}fn main() {{\n    process fdm;\n    let (x1, x2, x3) = (45.15mm, 90.3mm, 175.45mm);\n    \
         let post = move(cylinder(1mm, 33mm, datum_z()), x3 + 8mm * cos(100deg), 8mm * sin(100deg), 0mm);\n    \
         let plate = fuse(move(box(300mm, 200mm, 3mm), -60mm, -100mm, 0mm), round(3mm, 0mm, 2mm, 15mm), round(3mm, x1, 2mm, 21mm), \
             round(3mm, x2, 2mm, 31mm), round(3mm, x3, 2mm, 31mm), post);\n    \
         let a = cut(cog(80, 0deg, 0mm, 10mm), round(3.6mm, 0mm, 0mm, 50mm));\n    \
         let small_1 = cog(10, 18deg, x1, 10mm);\n    let big_1 = cog(80, 0deg, x1, 16mm);\n    \
         let one = cut(fuse(small_1, round(7mm, x1, 13mm, 17mm), big_1), round(3.6mm, x1, 0mm, 50mm));\n    \
         let small_2 = cog(10, 18deg, x2, 16mm);\n    let big_2 = cog(160, 0deg, x2, 22mm);\n    \
         let two = cut(fuse(small_2, round(7mm, x2, 19mm, 23mm), big_2), round(3.6mm, x2, 0mm, 50mm));\n    \
         let teeth = cog(10, 18deg, x3, 22mm);\n    \
         let last = cut(fuse(teeth, round(7mm, x3, 25mm, 30mm), finger({long}mm, 0deg, x3, 28mm)), round(3.6mm, x3, 0mm, 50mm));\n    \
         let (pin, bore) = (Seat {{ d: 3mm }}, Seat {{ d: 3.6mm }});\n    \
         pivot(provide(plate.a, pin, round(3mm, 0mm, 10mm, 14mm)), provide(a.bore, bore, round(3mm, 0mm, 10mm, 14mm)), 0deg, 360deg);\n    \
         pivot(provide(plate.b, pin, round(3mm, x1, 10mm, 20mm)), provide(one.bore, bore, round(3mm, x1, 10mm, 20mm)));\n    \
         pivot(provide(plate.c, pin, round(3mm, x2, 16mm, 26mm)), provide(two.bore, bore, round(3mm, x2, 16mm, 26mm)));\n    \
         pivot(provide(plate.d, pin, round(3mm, x3, 22mm, 30mm)), provide(last.bore, bore, round(3mm, x3, 22mm, 30mm)));\n    \
         gear_drive(a, small_1);\n    gear_drive(big_1, small_2);\n    gear_drive(big_2, teeth);\n    \
         emit assembly(plate, a, one, two, last);\n}}\n"
    )
}

// Value: protects=a shaft that turns 1024 times over the range is decided, both ways; fails_when=its pairs are looked at over
// the whole range; why_new=the sweep of this machine had no end; seam=check_motion
#[test]
fn a_shaft_that_turns_a_thousand_times_is_decided() {
    // The last shaft turns back: its finger, drawn along +x, comes to the post after 260 deg. Its side runs 1 mm off its
    // middle and meets the post (radius 0.5) asin(1.5 / 8) before that.
    let turned = 260.0 - (1.5f64 / 8.0).asin().to_degrees();
    let from = turned / 1024.0;
    only_hit(
        &motion_of(&thousandfold(10.0)),
        (0, 4),
        [from - 1e-3, from + 0.02],
    );
}

#[test]
fn a_shaft_that_turns_a_thousand_times_and_hits_nothing_is_decided() {
    // The corner of a finger of 7 mm is hypot(7, 1) = 7.07 mm out, the post begins at 7.5 mm.
    is_clear(&motion_of(&thousandfold(7.0)));
}
