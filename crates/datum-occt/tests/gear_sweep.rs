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

/// Gears of 24 teeth 24.1 mm apart, the first one the crank of a slider: a stud 8 mm from its axis, a rod to a block 60 mm
/// off that runs along x. `gear`, `slide`: what the pivot of the second gear and the rail take after their interfaces.
fn crank_slider(gear: &str, slide: &str) -> String {
    let source = r#"
struct Seat { d: Length }
fn main() {
    process fdm;
    let z = datum_z();
    let px = 0mm - 24.1mm;
    let pin = cylinder(6mm, 18mm, z);
    let bore = move(cylinder(6.6mm, 30mm, z), 0mm, 0mm, -5mm);
    let plate = fuse(move(box(140mm, 60mm, 5mm), -50mm, -30mm, -5mm), move(cylinder(6mm, 19mm, z), 0mm, 0mm, -1mm),
        move(cylinder(6mm, 19mm, z), px, 0mm, -1mm), move(box(40mm, 4mm, 9mm), 40mm, -2mm, -1mm));
    let stud = move(cylinder(3mm, 10mm, z), 0mm, 8mm, 14mm);
    let first = move(spur_gear(1mm, 24, 20deg, 5mm), 0mm, 0mm, 10mm);
    let second = move(rotate(spur_gear(1mm, 24, 20deg, 5mm), 0, 0, 1, 7.5deg), px, 0mm, 10mm);
    let crank = fuse(cut(first, bore), stud);
    let other = cut(second, move(bore, px, 0mm, 0mm));
    let end = move(cylinder(3mm, 12mm, z), 60mm, 0mm, 12mm);
    let block = fuse(cut(move(box(10mm, 10mm, 10mm), 55mm, -5mm, 3mm), move(box(12mm, 4.6mm, 5.6mm), 54mm, -2.3mm, 2.9mm)), end);
    let eye = move(cylinder(8mm, 3mm, z), 0mm, 0mm, 20mm);
    let bar = move(rotate(move(box(60.5mm, 4mm, 3mm), 0mm, -2mm, 0mm), 0, 0, 1, -7.5946433685914deg), 0mm, 8mm, 20mm);
    let holes = fuse(move(cylinder(3.6mm, 9mm, z), 0mm, 8mm, 17mm), move(cylinder(3.6mm, 9mm, z), 60mm, 0mm, 17mm));
    let rod = cut(fuse(move(eye, 0mm, 8mm, 0mm), move(eye, 60mm, 0mm, 0mm), bar), holes);
    let fit = Seat { d: 3mm };
    let hole = Seat { d: 3.6mm };
    let way = move(rotate(cylinder(3mm, 5mm, z), 0, 1, 0, 90deg), 55mm, 0mm, 5mm);
    pivot(provide(plate.a, Seat { d: 6mm }, pin), provide(crank.bore, Seat { d: 6.6mm }, pin));
    pivot(provide(plate.b, Seat { d: 6mm }, move(pin, px, 0mm, 0mm)), provide(other.bore, Seat { d: 6.6mm }, move(pin, px, 0mm, 0mm))GEAR);
    pivot(provide(crank.stud, fit, stud), provide(rod.a, hole, stud));
    pivot(provide(block.end, fit, end), provide(rod.b, hole, end));
    rail(provide(plate.way, fit, way), provide(block.way, hole, way)SLIDE);
    gear_drive(crank, other);
    emit assembly(plate, crank, other, rod, block);
}
"#;
    source.replace("GEAR", gear).replace("SLIDE", slide)
}

// Value: protects=gears that a crank on a loop turns are not certified, and are where one of the gears is driven;
// fails_when=the poses of a loop count as a bound for the gears on it, or a train that hangs on a linkage never passes;
// why_new=asked of single pairs only; seam=check_motion; no_claim=how far the linkage turns
#[test]
fn a_crank_that_a_loop_turns_leaves_its_gears_undecided() {
    // The slider goes 2 mm to either side, which turns the crank about 14 deg: nothing is in the way of that.
    let m = motion_of(&crank_slider("", ", -2mm, 2mm"));
    assert_eq!(m.status(), Status::Indeterminate, "{:?}", m.sweeps);
    assert_eq!((m.sweeps.len(), m.sweeps[0].joint), (1, 4));
    let of = |a: usize, b: usize| {
        let pairs = &m.sweeps[0].pairs;
        let pair = pairs.iter().find(|p| (p.a, p.b) == (a, b)).expect("swept");
        (pair.status, pair.detail.clone())
    };
    for pair in [(0, 2), (1, 2)] {
        let (status, why) = of(pair.0, pair.1);
        assert_eq!(status, Status::Indeterminate, "{pair:?}");
        assert!(
            why.contains("turns with gears that a loop of the mechanism drives"),
            "{why}"
        );
    }
    assert_eq!(of(0, 4).0, Status::Pass);
    // Driven by the other gear, as far.
    let m = motion_of(&crank_slider(", -14deg, 14deg", ", -20mm, 20mm"));
    assert_eq!(m.sweeps[0].joint, 1);
    assert_eq!(m.status(), Status::Pass, "{:?}", m.sweeps);
}

fn miters(a: &str, b: &str, travel: f64) -> String {
    miter_drive(18, None, a, b, travel)
}

fn miter_drive(teeth: u32, trim: Option<f64>, a: &str, b: &str, travel: f64) -> String {
    // At 45° the back of the blank stands at z = teeth/2 + 1.25/sqrt(2),
    // the front at that height times (1 - width/R). Leave about 0.02 mm on each end.
    let (width, lo, hi) = if teeth == 8 {
        (2, 3.135, 4.90)
    } else {
        (4, 6.76, 9.90)
    };
    let blank = format!("bevel_gear(1mm, {teeth}, 20deg, {width}mm, 45deg, 0.1mm)");
    let wheel = match trim {
        None => blank,
        Some(degrees) => {
            format!("intersect({blank}, cone(0mm, 24mm * tan({degrees}deg), 12mm, datum_z()))")
        }
    };
    format!(
        "struct Fit {{ d: Length }}
        fn post(lo: Length, hi: Length) -> Solid {{
            let tube = cut(cylinder(5.5mm, hi - lo, datum_z()),
                move(cylinder(4.5mm, 3mm, datum_z()), 0mm, 0mm, -0.5mm));
            return move(tube, 0mm, 0mm, lo);
        }}
        fn right(s: Solid) -> Solid {{ return rotate(s, 0, 1, 0, 90deg); }}
        fn main() {{
            process fdm;
            let pin = cylinder(1mm, {hi}mm + 1mm, datum_z());
            let spindle = fuse(pin, cylinder(3.9mm, {lo}mm, datum_z()),
                move(cylinder(3.9mm, 1mm, datum_z()), 0mm, 0mm, {hi}mm));
            let frame = fuse(spindle, right(spindle));
            let bore = cylinder(1.6mm, 12mm, datum_z());
            let first = {wheel};
            let second = right(rotate({wheel}, 0, 0, 1, 180deg / {teeth}));
            let a = cut({a}, bore);
            let b = cut({b}, right(bore));
            let rod = Fit {{ d: 1mm }};
            let hole = Fit {{ d: 1.6mm }};
            pivot(provide(frame.pin, rod, pin), provide(a.bore, hole, pin), 0deg, {travel}deg);
            pivot(provide(frame.axle, rod, right(pin)), provide(b.bore, hole, right(pin)));
            gear_drive(a, b);
            emit assembly(frame, a, b);
        }}"
    )
}

// Value: protects=the swept bound for intersecting axes between two clear sampled poses;
// fails_when=only the poses count or relative motion is underestimated; why_new=bevel drive; seam=check_motion
#[test]
fn bevel_flag_between_poses() {
    // At 0.025° the flag at x = 199 has y = 0.0868. The post turns about X by -0.025°
    // and gains 20 sin(0.025°) = 0.0087 at z = 20. Both are 0.06 wide, clear at 0 and 0.05°.
    let a = "fuse(first, post(9mm, 17mm), move(box(201mm, 0.06mm, 8mm), 0mm, -0.03mm, 16mm))";
    let b = "fuse(second, right(post(9mm, 201mm)), move(box(1mm, 0.06mm, 25mm), 198.5mm, 0.0481mm, 0mm))";
    let m = motion_of(&miters(a, b, 0.8));
    assert_eq!(m.teeth[0].status, Status::Pass, "{:?}", m.teeth);
    assert_eq!(m.sweeps[0].samples, 17);
    let at = hit(&m, 0, (1, 2)).expect("the flag hits the post");
    assert!(at > 0.0 && at < 0.05, "{at}");
    assert_eq!(m.status(), Status::Fail);
}

// Value: protects=the sweep certifies a rolling bevel pair, and detects the same gears going tooth on tooth;
// fails_when=the pair is skipped or the normal has the wrong sign; why_new=bevel drive; seam=check_motion
#[test]
fn bevel_sweep_sees_wrong_sense() {
    let source = miters("first", "second", 5.0);
    let design = compile(&source).design.expect("miter pair");
    let mut graph = datum_core::assembly::build_graph(&design);
    let sweep =
        |g: &datum_core::assembly::AssemblyGraph| check_motion(&design, g, &mut OcctBackend::new());
    let good = sweep(&graph);
    assert_eq!(
        hit(&good, 0, (1, 2)),
        None,
        "correct sense, starting in phase"
    );
    assert_eq!(good.status(), Status::Pass, "{good:?}");

    // Reverse the follower's axis in the train only. Both physical gears and both pivots
    // are unchanged at zero, but now +5 degrees of the first gives +5 of the second.
    let (_, frame) = graph.gears[0].on[1].as_mut().expect("second gear");
    let frame = frame.as_mut().expect("frame");
    let flip = datum_core::assembly::Transform::rotation(1.0, 0.0, 0.0, std::f64::consts::PI)
        .expect("reverse Z");
    *frame = frame.compose(&flip);
    let bad = sweep(&graph);
    let at = hit(&bad, 0, (1, 2)).expect("the teeth hit");
    assert!(at > 0.0 && at <= 5.0, "collision at {at}°");
    assert_eq!(bad.status(), Status::Fail, "{bad:?}");
}

// Value: protects=the contact ratio alone does not clear a tip beyond the base cone;
// fails_when=8 on 8 simply passes; why_new=bevel drive; seam=check_motion
#[test]
fn bevel_eight_does_not_pass() {
    let source = miter_drive(8, None, "first", "second", 1.0);
    let m = motion_of(&source);
    assert_eq!(m.teeth[0].status, Status::Indeterminate, "{:?}", m.teeth);
    assert!(m.teeth[0].detail.contains("roots"));
    assert_ne!(m.status(), Status::Pass);
}

// Value: protects=the mesh cannot promise the teeth turn with a separate piece of the part;
// fails_when=just the gear blank earns a pass; why_new=bevel drive; seam=check_motion
#[test]
fn bevel_in_a_split_body_is_indeterminate() {
    let a = "fuse(first, move(box(2mm, 2mm, 2mm), 0mm, 0mm, 20mm))";
    let m = motion_of(&miters(a, "second", 1.0));
    assert_eq!(m.teeth[0].status, Status::Indeterminate, "{:?}", m.teeth);
    assert_ne!(m.status(), Status::Pass);
}

// Value: protects=material in the roots of the finished gear is an obstacle to the mate's tips;
// fails_when=the sweep overlooks added material; why_new=bevel drive; seam=check_motion
#[test]
fn bevel_tips_hit_filled_roots() {
    // At the heel the mate's tip reaches inward to (R - 1) sin 45 = 8.29 mm
    // and up to (R + 1) cos 45 = 9.71 mm. A disc up to radius 9 fills its way.
    let a = "fuse(first, move(cylinder(18mm, 1mm, datum_z()), 0mm, 0mm, 8.8mm))";
    let m = motion_of(&miters(a, "second", 20.0));
    assert_eq!(m.status(), Status::Fail, "{m:?}");
    assert!(hit(&m, 0, (1, 2)).is_some());
}

fn dressed_miters(teeth: u32, degrees: f64) -> MotionReport {
    motion_of(&miter_drive(teeth, Some(degrees), "first", "second", 45.0))
}

// Value: protects=the finished tip clears the mate's base cone; fails_when=the original blank decides;
// why_new=dressed pinions; seam=kernel
#[test]
fn dressed_eight_clears_the_roots() {
    let m = dressed_miters(8, 52.54);
    assert_eq!(m.teeth[0].status, Status::Pass, "{:?}", m.teeth);
    // Twice the roll from 45° to 52.54° divided by π cos 20° gives 1.113.
    assert!(m.teeth[0].detail.contains("ratio 1.11"), "{:?}", m.teeth);
    assert_eq!(m.status(), Status::Pass, "{m:?}");
}

// Value: protects=the printed contact ratio follows the remaining arcs of contact;
// fails_when=the virtual ratio of the blanks replaces the measured mean; why_new=dressed miters; seam=kernel
#[test]
fn bevel_ratio_is_measured_after_dressing() {
    let m = dressed_miters(18, 47.83);
    // Twice the roll from 45° to 47.83°, R acos(cos θ / cos base), divided by π cos 20°.
    let teeth = &m.teeth[0];
    let ratio = teeth.contact_ratio.expect("contact ratio");
    assert_eq!(teeth.status, Status::Pass, "{teeth:?}");
    assert!((ratio - 1.08).abs() < 0.005, "{teeth:?}");
    assert!(teeth.detail.contains("ratio 1.08"), "{teeth:?}");
    let too_short = dressed_miters(18, 47.0);
    assert_eq!(
        too_short.teeth[0].status,
        Status::Fail,
        "{:?}",
        too_short.teeth
    );
}

include!("../../datum-core/tests/fixtures/two_rack_follower.rs");

#[test]
fn a_curved_follower_of_two_racks_cannot_pass_on_poses_alone() {
    let report = motion_of(&two_rack_follower());
    let sweep = report
        .sweeps
        .iter()
        .find(|s| s.joint == 0)
        .expect("input rail");
    let pair = |a, b| sweep.pairs.iter().find(|p| (p.a, p.b) == (a, b));
    for (a, b) in [(0, 7), (0, 8), (1, 7), (4, 7)] {
        let p = pair(a, b).unwrap_or_else(|| panic!("missing pair {a}/{b}"));
        assert_eq!(p.status, Status::Indeterminate, "{p:?}");
        assert!(!p.certified && p.detail.contains("rail_along"), "{p:?}");
    }
    assert!(pair(7, 8).is_none());
    assert!(!sweep.others_apart);
}
