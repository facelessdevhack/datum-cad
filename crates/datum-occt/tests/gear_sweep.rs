//! What the sweep of a gear train finds: trains without a range are turned until everything stands as before.

use datum_core::discharge::Status;
use datum_core::motion_check::{check_motion, MotionReport};
use datum_core::pipeline::compile;
use datum_occt::OcctBackend;

fn motion_of(source: &str) -> MotionReport {
    let result = compile(source);
    assert!(!result.has_errors(), "{:?}", result.diagnostics);
    let design = result.design.expect("a design");
    let graph = datum_core::assembly::build_graph(&design);
    check_motion(&design, &graph, &mut OcctBackend::new())
}

/// 24 teeth on 18, the second gear at +21.1 mm in x, a finger 2 mm wide on each, above both gears: `fingers` is how long
/// it is (mm) and which way it points as drawn (deg). `post`: what else stands on the plate (part 0).
fn fingers(range: &str, fingers: [[f64; 2]; 2], post: &str) -> String {
    let finger = |[long, at]: [f64; 2]| {
        format!(
            "rotate(fuse(move(cylinder(8mm, 6mm, z), 0mm, 0mm, 3mm), \
             move(box({long}mm, 2mm, 2mm), 0mm, -1mm, 6mm)), 0, 0, 1, {at}deg)"
        )
    };
    let [first, second] = fingers.map(finger);
    format!(
        "struct Seat {{ d: Length }}\n\
         fn main() {{ process fdm; let z = datum_z();\n    \
         let pin_a = cylinder(5mm, 10mm, z); let pin_b = move(cylinder(5mm, 10mm, z), 21.1mm, 0mm, 0mm);\n    \
         let plate = fuse(move(box(80mm, 60mm, 3mm), -30mm, -30mm, -4mm), move(cylinder(5mm, 7mm, z), 0mm, 0mm, -2mm), \
         move(cylinder(5mm, 7mm, z), 21.1mm, 0mm, -2mm){post});\n    \
         let hole = move(cylinder(5.6mm, 20mm, z), 0mm, 0mm, -5mm);\n    \
         let first = spur_gear(1mm, 24, 20deg, 4mm);\n    \
         let second = move(rotate(spur_gear(1mm, 18, 20deg, 4mm), 0, 0, 1, 10deg), 21.1mm, 0mm, 0mm);\n    \
         let a = cut(fuse(first, {first}), hole);\n    \
         let b = cut(fuse(second, move({second}, 21.1mm, 0mm, 0mm)), move(hole, 21.1mm, 0mm, 0mm));\n    \
         pivot(provide(plate.a, Seat {{ d: 5mm }}, pin_a), provide(a.bore, Seat {{ d: 5.6mm }}, pin_a){range});\n    \
         pivot(provide(plate.b, Seat {{ d: 5mm }}, pin_b), provide(b.bore, Seat {{ d: 5.6mm }}, pin_b));\n    \
         gear_drive(first, second);\n    emit assembly(plate, a, b); }}\n"
    )
}

/// Where (deg) the drive of sweep `k` stands when parts `a` and `b` first collide.
fn hit(m: &MotionReport, k: usize, (a, b): (usize, usize)) -> Option<f64> {
    let pair = m.sweeps[k].pairs.iter().find(|p| (p.a, p.b) == (a, b))?;
    pair.at.map(f64::to_degrees)
}

fn is_whole(m: &MotionReport, k: usize, joint: usize, turns: f64) {
    let s = &m.sweeps[k];
    let deg = [s.lo, s.hi].map(f64::to_degrees);
    assert_eq!(s.joint, joint);
    assert!(
        deg[0].abs() < 1e-9 && (deg[1] - 360.0 * turns).abs() < 1e-6,
        "{deg:?}"
    );
}

// Value: protects=a gear train that no range bounds is swept; fails_when=a free leader is left out as other free pivots
// are; why_new=a finger that hits was found with a range only; seam=check_motion
#[test]
fn a_train_without_a_range_is_turned_and_what_it_hits_is_found() {
    // The post (radius 1) stands 14 mm from the second axis at +90 deg. The second gear turns back by 24/18, so its
    // finger comes to it from +180 deg, and its side (1 mm off its middle) meets it asin((1 + 1)/14) before.
    let turned = 270.0 - (2.0f64 / 14.0).asin().to_degrees();
    let want = turned * 18.0 / 24.0;
    let post = ", move(cylinder(2mm, 12mm, z), 21.1mm, 14mm, -2mm)";
    for range in ["", ", 0deg, 360deg"] {
        let m = motion_of(&fingers(range, [[5.0, 0.0], [16.0, 0.0]], post));
        assert_eq!(m.sweeps.len(), 1);
        is_whole(&m, 0, 0, if range.is_empty() { 3.0 } else { 1.0 });
        let at = hit(&m, 0, (0, 2)).expect("the finger hits the post");
        assert!(at > want - 0.1 && at < want + 3.0, "{at} against {want}");
        assert_eq!(m.status(), Status::Fail);
    }
}

// Value: protects=a free train is turned until everything stands as before; fails_when=one turn of the drive is taken for
// all there is; why_new=new; seam=check_motion
#[test]
fn what_meets_in_the_third_turn_only_is_found() {
    // The first finger points at the second axis after 180, 540 and 900 deg. The second one, drawn at 300 deg, has then
    // turned back by 240, 720 and 1200 deg: it stands at 60, 300 and 180 deg, so only the third time towards the first.
    let both = [[12.0, 180.0], [12.0, 300.0]];
    let m = motion_of(&fingers("", both, ""));
    is_whole(&m, 0, 0, 3.0);
    let at = hit(&m, 0, (1, 2)).expect("the fingers meet");
    // (40 deg before that their tips are 5 mm apart.)
    assert!(at > 860.0 && at < 900.0, "{at}");
    // One turn is what this range says.
    let m = motion_of(&fingers(", 0deg, 360deg", both, ""));
    assert_eq!((m.sweeps.len(), m.status()), (1, Status::Pass));
    // Short fingers never meet.
    let m = motion_of(&fingers("", [[9.0, 180.0], [9.0, 300.0]], ""));
    is_whole(&m, 0, 0, 3.0);
    assert_eq!((m.status(), m.unswept_free), (Status::Pass, vec![]));
}

// Value: protects=a second free leader of a train beside one with a range; fails_when=a range in the train is taken for a
// bound of all of it; why_new=new; seam=check_motion
#[test]
fn a_carrier_without_a_range_is_turned_beside_a_sun_that_has_one() {
    // The block on the plate begins 26 mm out at x = 1 mm. The side of the carrier's bar runs 3 mm off its middle:
    // 26 sin d - cos d = 3 where it meets that corner, d before 90 deg.
    let mut d = 0.0f64;
    for _ in 0..50 {
        d = ((3.0 + d.cos()) / 26.0).asin();
    }
    let want = 90.0 - d.to_degrees();
    let source = |block: &str| {
        format!(
            "struct Seat {{ d: Length }}\n\
             fn main() {{ process fdm; let z = datum_z();\n    \
             let pin = cylinder(5mm, 4mm, z); let top = move(cylinder(5mm, 3mm, z), 0mm, 0mm, 6mm);\n    \
             let far = move(cylinder(5mm, 4mm, z), 21.1mm, 0mm, 0mm);\n    \
             let plate = fuse(move(cylinder(100mm, 3mm, z), 0mm, 0mm, -5mm), move(cylinder(5mm, 13mm, z), 0mm, 0mm, -3mm), \
             move(cylinder(6mm, 14mm, z), 0mm, 42mm, -4mm){block});\n    \
             let first = spur_gear(1mm, 24, 20deg, 4mm);\n    \
             let second = move(rotate(spur_gear(1mm, 18, 20deg, 4mm), 0, 0, 1, 10deg), 21.1mm, 0mm, 0mm);\n    \
             let hole = move(cylinder(5.6mm, 20mm, z), 0mm, 0mm, -5mm);\n    \
             let sun = cut(first, hole); let planet = cut(second, move(hole, 21.1mm, 0mm, 0mm));\n    \
             let carrier = cut(fuse(move(box(35mm, 6mm, 3mm), -5mm, -3mm, 6mm), \
             move(cylinder(5mm, 7mm, z), 21.1mm, 0mm, 0mm)), hole);\n    \
             pivot(provide(plate.sun, Seat {{ d: 5mm }}, pin), provide(sun.bore, Seat {{ d: 5.6mm }}, pin), -10deg, 10deg);\n    \
             pivot(provide(plate.carrier, Seat {{ d: 5mm }}, top), provide(carrier.bore, Seat {{ d: 5.6mm }}, top));\n    \
             pivot(provide(carrier.pin, Seat {{ d: 5mm }}, far), provide(planet.bore, Seat {{ d: 5.6mm }}, far));\n    \
             gear_drive(first, second);\n    emit assembly(plate, sun, carrier, planet); }}\n"
        )
    };
    let m = motion_of(&source(", move(box(2mm, 16mm, 3mm), -1mm, 26mm, 6mm)"));
    assert_eq!((m.sweeps.len(), m.sweeps[0].joint), (2, 0));
    // The planet turns on the carrier by 24/18 of the carrier's turn.
    is_whole(&m, 1, 1, 3.0);
    assert_eq!(hit(&m, 0, (0, 2)), None);
    let at = hit(&m, 1, (0, 2)).expect("the carrier hits the block");
    assert!(at > want - 0.1 && at < want + 3.0, "{at} against {want}");
    let m = motion_of(&source(""));
    assert_eq!((m.sweeps.len(), m.status()), (2, Status::Pass));
}

// Value: protects=a train that comes back after too many turns is no pass; fails_when=it is left out or swept in part
// without a word; why_new=new; seam=check_motion
#[test]
fn a_train_that_comes_back_too_late_asks_for_a_range() {
    let source = |range: &str| {
        let gears = fingers(range, [[5.0, 0.0], [5.0, 0.0]], "").replace("21.1mm", "33.1mm");
        let gears = gears.replace("spur_gear(1mm, 24,", "spur_gear(1mm, 43,");
        gears.replace(
            "spur_gear(1mm, 18, 20deg, 4mm), 0, 0, 1, 10deg)",
            "spur_gear(1mm, 23, 20deg, 4mm), 0, 0, 1, 0deg)",
        )
    };
    // 23 turns of 43 teeth are 43 turns of 23.
    let m = motion_of(&source(""));
    assert_eq!((m.sweeps.len(), m.status()), (0, Status::Indeterminate));
    let (joint, why) = &m.unturned[0];
    assert_eq!((*joint, &m.unswept[..]), (0, &[0][..]));
    assert!(
        why.contains("only after 23 turns") && why.contains("43 times"),
        "{why}"
    );
    assert!(why.contains("`pivot(a, b, lo, hi)`"), "{why}");
    let m = motion_of(&source(", 0deg, 20deg"));
    assert_eq!((m.unturned.len(), m.status()), (0, Status::Pass));
}
