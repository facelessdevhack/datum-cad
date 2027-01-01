//! The mounting order of machines with a worm and its wheel: the worm is turned in like a screw past the wheel, or the wheel goes
//! in along its own axis or from the side.

use datum_core::assembly::{build_graph, solve};
use datum_core::insertion::{solve_order, InsertionOrder};
use datum_core::mounting::instructions;
use datum_core::pipeline::compile;
use datum_occt::OcctBackend;

/// The order of `source`, and its mounting instructions.
fn order_of(source: &str) -> (InsertionOrder, String) {
    let result = compile(source);
    assert!(!result.has_errors(), "{:?}\n{source}", result.diagnostics);
    let design = result.design.expect("a design");
    let graph = build_graph(&design);
    let solved = solve(&design, &graph);
    let begun = std::time::Instant::now();
    let order = solve_order(&design, &graph, &solved, &mut OcctBackend::new());
    let steps = instructions(&design, &graph, &solved, &order).steps;
    let told: Vec<String> = steps.into_iter().map(|s| s.text).collect();
    println!(
        "{source}\n{}\n{:?}\n{}\n{:.1} s",
        order.detail,
        order.no_way,
        told.join("\n"),
        begun.elapsed().as_secs_f64()
    );
    (order, told.join("\n"))
}

/// A worm of one thread (16 mm long, lead angle 5 degrees, right-handed) on a pin along +Z that ends above it, and a wheel of 40
/// teeth, 4 mm wide, on a pin along -Y that ends before it, 25.715 mm beside the first one. Each rests on the thicker part of its
/// pin. The capitals are filled in by [`machine`].
const DRIVE: &str = r#"
struct Seat { d: Length }
fn pin(d: Length, from: Length, to: Length) -> Solid { return move(cylinder(d, to - from, datum_z()), 0mm, 0mm, from); }
fn aside(s: Solid) -> Solid { return move(rotate(s, 1, 0, 0, 90deg), 25.715026mm, 0mm, 0mm); }
fn main() {
    process fdm;
    let screw = move(worm(1mm, 1, 20deg, 16mm, HAND 5deg, 0.05mm), 0mm, 0mm, -8mm);
    let teeth = aside(move(rotate(helical_gear(1mm, 40, 20deg, 4mm, HAND 5deg, 0.05mm), 0, 0, 1, PHASEdeg), 0mm, 0mm, -2mm));
    let foot = fuse(move(box(80mm, 65mm, 3mm), -25mm, -35mm, -33mm), pin(8mm, -31mm, -8mm), pin(4mm, -9mm, 9mm));
    let one = cut(SCREW, pin(4.6mm, -9mm, 11mm));
    SEAT_OF_THE_WHEEL
    let frame = fuse(foot, stand MORE);
    pivot(provide(frame.a, Seat { d: 4mm }, pin(4mm, -8mm, 8mm)), provide(one.c, Seat { d: 4.6mm }, pin(4mm, -8mm, 8mm)), -10deg, 10deg);
    let axis = aside(pin(4mm, -2mm, 2mm));
    pivot(provide(frame.b, Seat { d: 4mm }, axis), provide(other.c, Seat { d: 4.6mm }, axis));
    gear_drive(screw, teeth);
    emit assembly(frame, one, other);
}
"#;

/// The wheel turns on a pin that stands out of a wall behind it.
const ON_A_PIN: &str = r#"
    let stand = fuse(move(box(10mm, 5mm, 38mm), 20.7mm, 22mm, -33mm), aside(pin(8mm, -23mm, -2.1mm)), aside(pin(4mm, -3mm, 3mm)));
    let other = cut(TEETH, aside(pin(4.6mm, -9mm, 9mm)));
"#;

/// The wheel has its shaft, which lies in two walls open to +X.
const IN_FORKS: &str = r#"
    let wall = cut(move(box(20mm, 4mm, 39mm), 17mm, 0mm, -33mm), move(box(30mm, 6mm, 4.6mm), 25.715026mm, -1mm, -2.3mm));
    let forks = fuse(move(wall, 0mm, 4mm, 0mm), move(wall, 0mm, -8mm, 0mm));
    let stand = cut(forks, aside(pin(4.6mm, -20mm, 20mm)));
    let other = fuse(teeth, aside(pin(4mm, -10mm, 10mm)));
"#;

/// A worm with an arm on its upper end that reaches 14 mm to -X.
const WITH_AN_ARM: &str = "fuse(screw, move(box(14mm, 3mm, 2mm), -14mm, -1.5mm, 8mm))";
/// A post beside the arm: the worm can be lifted straight, but not turned round.
const BESIDE_THE_ARM: &str = ", move(box(3mm, 3mm, 60mm), -14mm, 5mm, -33mm)";
/// A wheel with a flag on its rim, 1 mm wide, that reaches 29 mm from its axis.
const WITH_A_FLAG: &str = "fuse(teeth, aside(move(box(10mm, 1mm, 1.5mm), 19mm, -0.5mm, 0mm)))";
/// A bar 0.3 mm beside the flag, along the wheel's axis, on the side that the wheel turns to when its teeth lead it off its pin
/// (0.8 mm at the flag's end): it can go that way straight, but not turning.
const BESIDE_THE_FLAG: &str = ", move(box(8mm, 5mm, 38mm), 48mm, 22mm, -33mm), aside(move(box(5mm, 2mm, 45mm), 24.5mm, BESIDE, -23mm))";

/// `shut`: whether the worm cannot turn on its way out, and whether the wheel cannot on its own. `hand`: 1 for right-handed
/// threads, -1 for left-handed ones.
fn machine(wheel: &str, shut: [bool; 2], hand: i32) -> String {
    let posts = [BESIDE_THE_ARM, BESIDE_THE_FLAG];
    let more: String = (posts.iter().zip(shut))
        .filter(|(_, shut)| *shut)
        .map(|(post, _)| *post)
        .collect();
    DRIVE
        .replace("SEAT_OF_THE_WHEEL", wheel)
        .replace(" MORE", &more)
        .replace("BESIDE", if hand > 0 { "0.8mm" } else { "-2.8mm" })
        .replace("SCREW", if shut[0] { WITH_AN_ARM } else { "screw" })
        .replace("TEETH", if shut[1] { WITH_A_FLAG } else { "teeth" })
        // (Seen in a mirror the lower face of the wheel is the upper one, 4 mm on: 4 mm * tan(5 deg) / 20 mm = 1.0026 degrees.)
        .replace("PHASE", if hand > 0 { "-0.083" } else { "0.9196" })
        .replace("HAND ", if hand > 0 { "" } else { "-" })
}

/// That part `member` alone is turned out along `along`: evenly, by `turn` rad about that for every mm of the first `length`, and
/// then straight on.
fn is_turned_out(
    order: &InsertionOrder,
    member: usize,
    along: [f64; 3],
    (turn, length): (f64, f64),
) {
    assert!(order.is_ordered(), "{}", order.detail);
    let who: Vec<_> = order.rigid_paths.keys().copied().collect();
    assert_eq!(who, [member], "{}", order.detail);
    let path = &order.rigid_paths[&member];
    let dot = |v: [f64; 3]| -> f64 { (0..3).map(|k| v[k] * along[k]).sum() };
    let mut before = 0.0;
    for pose in &path.poses {
        let on = dot(pose.offset);
        let beside = (0..3).map(|k| (pose.offset[k] - on * along[k]).abs());
        assert!(beside.fold(0.0, f64::max) < 1e-9, "{:?}", path.poses);
        assert!(on >= before, "{:?}", path.poses);
        before = on;
        let (about, expected) = (dot(pose.rotation), turn * on.min(length));
        assert!(
            (about - expected).abs() < 1e-3,
            "{on} mm: {about} for {expected}"
        );
    }
    let last = path.poses[path.along_teeth];
    assert!((dot(last.offset) - length).abs() < 1e-3, "{last:?}");
}

// The worm reaches 6.715 mm from its axis and the wheel 21 mm, 25.715 mm apart. So the wheel reaches sqrt(21^2 - 19^2) = 8.944 mm
// to either side of its axis where the worm goes past, and the worm 4.781 mm to either side of its own in the wheel.
const OF_THE_WORM: f64 = 8.0 + 8.9443;
const OF_THE_WHEEL: f64 = 2.0 + 4.7812;

// Value: protects=a worm that can only be turned in has a mounting order, whose instructions say how many turns, which way round and
// how it is held to begin with; fails_when=the way ends at the wheel's axis, the worm turns the wrong way, or no turns are told;
// why_new=no way in was found for any worm; seam=none
#[test]
fn a_worm_is_turned_out_like_a_screw() {
    // One turn for a lead of pi mm: 16.944 mm are 5 turns and 141.67 degrees.
    let (order, told) = order_of(&machine(ON_A_PIN, [false, true], 1));
    is_turned_out(&order, 1, [0.0, 0.0, 1.0], (2.0, OF_THE_WORM));
    assert!(
        told.contains("turned back from its seat by 141.67° counterclockwise"),
        "{told}"
    );
    assert!(
        told.contains("screw it in, 5 turns and 141.67° clockwise"),
        "{told}"
    );
    assert!(told.contains("seen the way it goes"), "{told}");
    let (order, told) = order_of(&machine(ON_A_PIN, [false, true], -1));
    is_turned_out(&order, 1, [0.0, 0.0, 1.0], (-2.0, OF_THE_WORM));
    assert!(
        told.contains("screw it in, 5 turns and 141.67° counterclockwise"),
        "{told}"
    );
}

// Value: protects=a wheel goes off its pin past the worm, turning by the little that its teeth lean; fails_when=the way ends at the
// worm's axis; why_new=the way is new for crossed shafts; seam=none
#[test]
fn a_wheel_is_turned_out_past_its_worm() {
    let turn = 5f64.to_radians().tan() / 20.0;
    let (order, told) = order_of(&machine(ON_A_PIN, [true, false], 1));
    is_turned_out(&order, 2, [0.0, -1.0, 0.0], (turn, OF_THE_WHEEL));
    assert!(told.contains("Then turn it 1.70° clockwise"), "{told}");
}

// Value: protects=a wheel whose bearings are open to the side is laid in straight; fails_when=it is only tried along the teeth;
// why_new=most worm drives are put together like this; seam=none
#[test]
fn a_wheel_is_laid_in_from_the_side() {
    let (order, _) = order_of(&machine(IN_FORKS, [true, false], 1));
    assert!(order.is_ordered(), "{}", order.detail);
    assert_eq!(order.withdrawals[2], Some([1.0, 0.0, 0.0]));
    assert!(order.rigid_paths.is_empty(), "{:?}", order.rigid_paths);
}

// Value: protects=no order is told for a machine that has none; fails_when=what stands in the way after the teeth is not looked at;
// why_new=the way is new for crossed shafts; seam=none
#[test]
fn a_worm_and_a_wheel_that_neither_can_turn_have_no_order() {
    let (order, _) = order_of(&machine(ON_A_PIN, [true, true], 1));
    assert!(!order.is_ordered(), "{}", order.detail);
    assert!(order.is_indeterminate(), "{}", order.detail);
}

// Value: protects=no worm is said to be screwed out where something in its groove meets the wheel; fails_when=the thread is taken for the
// whole worm; why_new=the thread is judged at once for the whole way; seam=none
#[test]
fn a_nib_in_the_groove_keeps_a_worm_in() {
    // 2 mm above its lower end the thread stands at 2 * 2 rad = 229.2 degrees, so the middle of the groove at 49.2: there a nib, much
    // smaller than the groove, which comes past the wheel on the way.
    let nib = "fuse(screw, move(rotate(move(box(2mm, 0.4mm, 0.4mm), 4.3mm, -0.2mm, 0mm), 0, 0, 1, 49.2deg), 0mm, 0mm, -6.2mm))";
    let source = machine(ON_A_PIN, [false, true], 1);
    assert!(source.contains("cut(screw,"));
    let (order, _) = order_of(&source.replace("cut(screw,", &format!("cut({nib},")));
    assert!(!order.is_ordered(), "{}", order.detail);
}

/// A peg of the frame 0.4 mm above the worm, 0.4 mm wide and high, that reaches as deep as 5 mm from its axis, `angle` (deg) round.
fn with_a_peg(angle: f64) -> String {
    let peg = format!(
        "rotate(fuse(move(box(6mm, 0.4mm, 0.4mm), 5mm, -0.2mm, 8.4mm), move(box(3mm, 3mm, 45mm), 9mm, -1.5mm, -33mm)), 0, 0, 1, {angle}deg)"
    );
    let source = machine(ON_A_PIN, [false, true], 1);
    assert!(source.contains("fuse(foot, stand"));
    source.replace("fuse(foot, stand", &format!("fuse(foot, {peg}, stand"))
}

// Value: protects=a worm is screwed out past what stands in its groove, and not past what stands in the way of its thread; fails_when=the room
// of the thread is not looked at, is taken to be the whole cylinder, or is turned wrongly; why_new=the thread is judged at once for
// the whole way; seam=none
#[test]
fn a_peg_lets_the_groove_of_a_worm_pass_and_not_its_thread() {
    // 16.6 mm above its lower end the thread would stand at 2 * 16.6 rad = 102.2 degrees: the peg meets it there, and is in the groove
    // on the other side.
    let (order, _) = order_of(&with_a_peg(282.2));
    is_turned_out(&order, 1, [0.0, 0.0, 1.0], (2.0, OF_THE_WORM));
}

#[test]
fn a_peg_that_meets_the_thread_of_a_worm_keeps_it_in() {
    let (order, _) = order_of(&with_a_peg(102.2));
    assert!(!order.is_ordered(), "{}", order.detail);
}

// Value: protects=the way of a worm that is drawn on its head; fails_when=the way is counted from the wrong end of the worm, or its thread is
// taken for one of the other hand; why_new=the way goes against its own +Z; seam=none
#[test]
fn a_worm_on_its_head_is_turned_out_the_same_way() {
    let upright = "move(worm(1mm, 1, 20deg, 16mm, 5deg, 0.05mm), 0mm, 0mm, -8mm)";
    let source = machine(ON_A_PIN, [false, true], 1);
    assert!(source.contains(upright));
    // (Turned over about X its thread stands 16.7 degrees to the other side of the wheel in the middle: a fortieth of twice that for the wheel.)
    let turned = source
        .replace(
            upright,
            "move(rotate(worm(1mm, 1, 20deg, 16mm, 5deg, 0.05mm), 1, 0, 0, 180deg), 0mm, 0mm, 8mm)",
        )
        .replace("-0.083deg", "-0.919deg");
    let (order, _) = order_of(&turned);
    is_turned_out(&order, 1, [0.0, 0.0, 1.0], (2.0, OF_THE_WORM));
}
