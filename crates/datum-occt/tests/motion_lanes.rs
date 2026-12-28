//! The motion check's SIDE LANE (`datum_core::motion_check::check_motion_on_lanes`): the
//! spring half of every sweep — the spring scene, the spring checks, the statics bounds, a
//! living hinge's certification — on a kernel backend of its own, beside the rigid half.
//! The report must be the one-backend reference's (`check_motion_in_view`), field for field
//! and number for number, on springs on rails and in passive linkages, settled statics and
//! living hinges.

use std::sync::atomic::{AtomicUsize, Ordering};

use datum_core::assembly::build_graph_for;
use datum_core::discharge::Status;
use datum_core::mechanism::Halt;
use datum_core::motion_check::{
    check_motion_in_view, check_motion_on_lanes, MotionReport, Undecided,
};
use datum_core::pipeline::compile;
use datum_occt::OcctBackend;

/// A compression spring between a base and a cap on a rail (the cap slides on the spring).
const RAIL: &str = r#"
struct Seat { d: Length }
fn main() {
    let base = box(24mm, 24mm, 4mm);
    let cap = box(24mm, 24mm, 4mm);
    let marker = cylinder(1mm, 1mm, datum_z());
    let deck = move(marker, 0mm, 0mm, 36mm);
    rail(provide(base.deck, Seat { d: 1mm }, deck), provide(cap.deck, Seat { d: 1mm }, marker), -4mm, 0mm, 0mm);
    let lower = move(marker, 12mm, 12mm, 4mm);
    let upper = move(marker, 12mm, 12mm, 0mm);
    let a = provide(base.spring_seat, Seat { d: 18mm }, lower);
    let b = provide(cap.spring_seat, Seat { d: 18mm }, upper);
    let coil = compression_spring(2mm, 16mm, 38mm, 6, spring_wire_dh);
    spring(a, b, coil);
    emit assembly(base, cap);
}
"#;

/// A crank turning around Y drives a rod and a cap along a rail, with a spring under the cap
/// (a passive linkage: the cap's travel reverses over the crank's range).
const CRANK: &str = r#"
struct Seat { d: Length }
fn main() {
    let base = move(box(30mm, 30mm, 4mm), 25mm, -15mm, 3mm);
    let crank = move(box(2mm, 2mm, 2mm), -10mm, 45mm, 0mm);
    let rod = move(box(2mm, 2mm, 2mm), 10mm, 55mm, 0mm);
    let cap = move(box(30mm, 30mm, 3mm), 25mm, -15mm, 25mm);
    let shaft = rotate(cylinder(4mm, 2mm, datum_z()), 1, 0, 0, -90deg);
    let cross = move(shaft, 0mm, 0mm, -5mm);
    let end = move(shaft, 0mm, 0mm, 25mm);
    let marker = cylinder(1mm, 1mm, datum_z());
    let deck = move(marker, 0mm, 0mm, 25mm);
    pivot(provide(base.axle, Seat { d: 4mm }, shaft), provide(crank.hub, Seat { d: 4.4mm }, shaft), -60deg, 60deg, -60deg);
    pivot(provide(crank.pin, Seat { d: 4mm }, cross), provide(rod.eye, Seat { d: 4.4mm }, cross));
    pivot(provide(rod.end, Seat { d: 4mm }, end), provide(cap.pin, Seat { d: 4.4mm }, end));
    rail(provide(base.rail, Seat { d: 1mm }, deck), provide(cap.rail, Seat { d: 1mm }, deck), -1mm, 11mm);
    let a = provide(base.spring_seat, Seat { d: 18mm }, move(marker, 40mm, 0mm, 3mm));
    let b = provide(cap.spring_seat, Seat { d: 18mm }, move(marker, 40mm, 0mm, 25mm));
    let coil = compression_spring(2mm, 16mm, 38mm, 6, spring_wire_dh);
    spring(a, b, coil);
    emit assembly(base, crank, rod, cap);
}
"#;

/// A crank carried round and round a small circle by its path drives a rod, barely longer than
/// the circle's radius, and a sprung slider: the linkage passes close to its flat pose twice a
/// turn, so the way along the path is out of work within five turns. The crank is short, so few
/// samples cover the sweep. A thin post stands in the way of its arm between two of them.
const ROUND: &str = r#"
struct Seat { d: Length }
fn main() {
    process fdm;
    let round = segment_path((0.5mm, 0mm, 0mm), 90deg, [path_turn(0.5mm, 360deg) for i in 0..5]);
    let marker = cylinder(1mm, 1mm, datum_z());
    let along = rotate(marker, 0, 1, 0, 90deg);
    let plate = move(box(98mm, 24mm, 4mm), -40mm, -12mm, -20mm);
    let post = rotate(move(box(0.6mm, 0.015mm, 40mm), 1.2mm, -0.0075mm, -20mm), 0, 0, 1, 92.8125deg);
    let wall = move(box(2mm, 24mm, 30mm), 56mm, -12mm, -20mm);
    let base = fuse(fuse(plate, post), wall);
    let crank = move(box(1.3mm, 0.015mm, 10mm), 0.2mm, -0.0075mm, 0mm);
    let rod = move(box(0.500025mm, 0.015mm, 1mm), 0.5mm, -0.0075mm, 12mm);
    let cap = move(box(2mm, 20mm, 20mm), 22mm, -10mm, -10mm);
    let frame = on_path(cylinder(0.5mm, 0.5mm, datum_z()), round, 0mm);
    let pin = move(marker, 0.5mm, 0mm, 0mm);
    let end = move(marker, 1.000025mm, 0mm, 0mm);
    rail_along(base, provide(crank.way, Seat { d: 4mm }, frame), round, 0mm, path_length(round), 0mm);
    pivot(provide(crank.pin, Seat { d: 1mm }, pin), provide(rod.pin, Seat { d: 1.6mm }, pin));
    pivot(provide(rod.end, Seat { d: 1mm }, end), provide(cap.end, Seat { d: 1.6mm }, end));
    slide(provide(base.way, Seat { d: 1mm }, along), provide(cap.way, Seat { d: 1.6mm }, along), -5mm, 1mm);
    let near = provide(cap.coil, Seat { d: 18mm }, move(along, 24mm, 0mm, 0mm));
    let far = provide(base.coil, Seat { d: 18mm }, move(along, 56mm, 0mm, 0mm));
    spring(near, far, compression_spring(2mm, 16mm, 38mm, 6, spring_wire_dh));
    emit assembly(base, crank, rod, cap);
}
"#;

/// The spring fixtures of the CLI tests: settled statics, living hinges, spring reviews.
const FIXTURES: &[(&str, &str)] = &[
    (
        "spring-statics/crossing_drivers",
        include_str!("../../datum-cli/tests/fixtures/spring-statics/crossing_drivers.datum"),
    ),
    (
        "spring_flexure/shared_hinge",
        include_str!("../../datum-cli/tests/fixtures/spring_flexure/shared_hinge.datum"),
    ),
    (
        "spring_flexure/different_hinges",
        include_str!("../../datum-cli/tests/fixtures/spring_flexure/different_hinges.datum"),
    ),
    (
        "spring_flexure/different_rigid_parts_and_hinges",
        include_str!(
            "../../datum-cli/tests/fixtures/spring_flexure/different_rigid_parts_and_hinges.datum"
        ),
    ),
    (
        "spring-review/slack_travel",
        include_str!("../../datum-cli/tests/fixtures/spring-review/slack_travel.datum"),
    ),
    (
        "spring-review/bind_hidden",
        include_str!("../../datum-cli/tests/fixtures/spring-review/bind_hidden.datum"),
    ),
];

/// Every emitted root of `source`: the reference report (one backend) and the report with
/// the side lane, which made `lanes` backends.
fn both_ways(
    name: &str,
    source: &str,
    slow_lane: bool,
) -> Vec<(MotionReport, MotionReport, usize)> {
    let result = compile(source);
    assert!(result.accepted(), "{name}: {:?}", result.diagnostics);
    let design = result.design.expect("a design");
    let mut out = Vec::new();
    for root in result.emits.iter().filter_map(|e| e.shape) {
        let scoped = design.scoped_to(root);
        let graph = build_graph_for(&scoped, root);
        let check = datum_core::mechanism::check_view(&scoped);
        let reference = check_motion_in_view(&check, &scoped, &graph, &mut OcctBackend::new());
        let made = AtomicUsize::new(0);
        let make = || {
            made.fetch_add(1, Ordering::Relaxed);
            if slow_lane {
                // The rigid half runs ahead of its spring half.
                std::thread::sleep(std::time::Duration::from_millis(300));
            }
            OcctBackend::new()
        };
        let laned = check_motion_on_lanes(
            &check,
            &scoped,
            &graph,
            &mut OcctBackend::new(),
            Some(&make),
        );
        out.push((reference, laned, made.load(Ordering::Relaxed)));
    }
    out
}

// Value: protects=the spring half of every sweep run on a backend of its own, beside the rigid
// half, gives exactly the one-backend report (pairs, springs, statics bounds, diagnostics, in
// sweep order); fails_when=the spring half reads state the rigid half left on its backend, a
// sweep's halves are merged out of order or into the wrong sweep, a plan misses the samples or
// the fixed drivers, the side lane never runs; why_new=the spring half ran only after the
// pairs on the one backend before; seam=none; no_claim=the wall-time gain itself
#[test]
fn the_spring_half_on_a_side_lane_reports_exactly_the_one_backend_check() {
    let mut cases: Vec<(&str, &str)> = vec![("rail", RAIL), ("crank", CRANK)];
    cases.extend_from_slice(FIXTURES);
    let mut laned_springs = 0;
    for (name, source) in cases {
        for (i, (reference, laned, made)) in both_ways(name, source, false).into_iter().enumerate()
        {
            assert_eq!(laned, reference, "{name} root {i}");
            // A side lane runs exactly where there are springs to check.
            let has_springs = reference.sweeps.iter().any(|s| !s.springs.is_empty());
            assert!(made <= 1, "{name} root {i}: {made} side backends");
            if has_springs {
                assert_eq!(made, 1, "{name} root {i}: the spring half ran inline");
                laned_springs += 1;
            }
        }
    }
    assert!(
        laned_springs >= 3,
        "too few cases had springs on the side lane"
    );
}

// Value: protects=the merge waits for the side lane's halves however late they arrive;
// fails_when=the rigid half reads a spring half before the lane answered, or drops one;
// why_new=new merge; seam=none; no_claim=none
#[test]
fn a_late_side_lane_still_merges_every_sweep_in_order() {
    for (name, source) in [("rail", RAIL), ("crank", CRANK)] {
        for (reference, laned, made) in both_ways(name, source, true) {
            assert_eq!(laned, reference, "{name}");
            assert_eq!(made, 1, "{name}");
        }
    }
}

// Value: protects=samples that are not decided for want of work take nothing from the finer look
// between the others: the collision of a crank with a thin post, met at no sample, is found
// although the sweep's far end is out of work, with the spring half on its own backend;
// fails_when=the first sample out of work stops the poses between samples for the whole sweep, or
// for one of the two halves only; why_new=the collision was left out and the sweep undecided;
// seam=motion_check's subdivision
#[test]
fn a_thin_post_is_found_beside_samples_that_are_out_of_work() {
    let result = compile(ROUND);
    assert!(result.accepted(), "{:?}", result.diagnostics);
    let design = result.design.expect("a design");
    let [root] = result
        .emits
        .iter()
        .filter_map(|e| e.shape)
        .collect::<Vec<_>>()[..]
    else {
        panic!("one assembly");
    };
    let scoped = design.scoped_to(root);
    let graph = build_graph_for(&scoped, root);
    let check = datum_core::mechanism::check_view(&scoped);
    let make = OcctBackend::new;
    // Both halves of the sweep, the rigid one and the spring one beside it, are in this report.
    let mut backend = OcctBackend::new();
    let report = check_motion_on_lanes(&check, &scoped, &graph, &mut backend, Some(&make));
    let [sweep] = &report.sweeps[..] else {
        panic!("one sweep: {report:#?}");
    };
    assert!(!sweep.springs.is_empty(), "{sweep:?}");
    let out_of_work = |u: &&Undecided| u.why == Halt::OutOfWork;
    let undecided = sweep.undecided.iter().filter(out_of_work);
    assert!(undecided.map(|u| u.samples).sum::<usize>() > 0, "{sweep:?}");
    assert!(sweep.unsolved.is_empty(), "{:?}", sweep.unsolved);
    let hit = sweep.pairs.iter().find(|p| (p.a, p.b) == (0, 1));
    let hit = hit.expect("base and crank");
    assert_eq!(hit.status, Status::Fail, "{hit:?}");
    let turns = hit.at.map(|s| s / (std::f64::consts::PI));
    assert!(
        turns.is_some_and(|t| (t.fract() - 92.8125 / 360.0).abs() < 0.004),
        "{turns:?}"
    );
}
