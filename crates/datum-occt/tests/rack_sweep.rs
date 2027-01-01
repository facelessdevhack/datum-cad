//! The sweep of a straight rack that goes past a pinion on a plain `rail`.

use datum_core::discharge::Status;
use datum_core::motion_check::{check_motion, MotionReport};
use datum_core::pipeline::compile;
use datum_occt::OcctBackend;

/// A jaw with a rack along +X beside a pinion of 10 teeth of module 1 on the base, a finger (2 mm wide, its middle 0 at
/// +X, 12 mm long) on the pinion, a post (radius 1) on the base 10 mm from its axis at -90 deg, `POST` tall: the finger
/// goes round above 12 mm of it.
const JAW: &str = r#"struct Seat { d: Length }
struct Rod { d: Length }
fn along(x: Length, y: Length, z: Length) -> Solid { return move(rotate(cylinder(4mm, 1mm, datum_z()), 0, 1, 0, 90deg), x, y, z); }
fn wide(x: Length, y: Length, z: Length) -> Solid { return move(rotate(cylinder(4.6mm, 1mm, datum_z()), 0, 1, 0, 90deg), x, y, z); }
fn line() -> Path { return point_path([(i * 10mm, 0mm, 0mm) for i in 0..11], (0, 0, 1)); }
fn toothed() -> Solid { return rack_along(line(), 1mm, 20deg, 4mm, (8mm, 6mm), (-1, 0), 5mm, 95mm); }
fn cog(x: Length, turn: Angle) -> Solid { return move(rotate(spur_gear(1mm, 10, 20deg, 4mm), 0, 0, 1, turn), x, 2.85mm, 4mm); }
fn pin(x: Length) -> Solid { return move(cylinder(2mm, 1mm, datum_z()), x, 2.85mm, 4mm); }
fn hole(x: Length) -> Solid { return move(cylinder(2.4mm, 1mm, datum_z()), x, 2.85mm, 4mm); }
fn station(k: Dimensionless) -> Length { return 5mm + k * 3.14159265358979mm; }

fn main() { process fdm; emit machine(); }
fn machine() -> Part {
    let at = station(8);
    let post = move(cylinder(2mm, POST, datum_z()), at, -7.15mm, -4mm);
    let foot = move(box(60mm, 40mm, 3mm), at - 30mm, -30mm, -6mm);
    let base = fuse(foot, move(cylinder(2mm, 15mm, datum_z()), at, 2.85mm, -4mm), move(cylinder(6mm, 7.8mm, datum_z()), at, 2.85mm, -4mm), post);
    let jaw = fuse(toothed(), move(box(100mm, 4mm, 4mm), 0mm, 9mm, 4mm));
    let gear = cog(at, 0deg);
    let pinion = cut(fuse(gear, move(cylinder(8mm, 4mm, datum_z()), at, 2.85mm, 7mm), move(box(12mm, 2mm, 2mm), at, 1.85mm, 9mm)), move(cylinder(2.4mm, 20mm, datum_z()), at, 2.85mm, 0mm));
    pivot(provide(base.post, Seat { d: 2mm }, pin(at)), provide(pinion.hub, Seat { d: 2.4mm }, hole(at)));
    let a = provide(base.bar, Rod { d: 4mm }, along(0mm, 11mm, 0mm));
    let b = provide(jaw.bore, Rod { d: 4.6mm }, wide(0mm, 11mm, 0mm));
    RAIL
    rack_drive(jaw, pinion);
    return assembly(base, jaw, pinion);
}
"#;

fn motion_of(rail: &str, post: &str) -> MotionReport {
    let source = JAW.replace("RAIL", rail).replace("POST", post);
    let result = compile(&source);
    assert!(!result.has_errors(), "{:?}", result.diagnostics);
    let design = result.design.expect("a design");
    let graph = datum_core::assembly::build_graph(&design);
    check_motion(&design, &graph, &mut OcctBackend::new())
}

// Value: protects=the pinion turns in the sweep of a plain rail as its rack pushes it, and what it hits is found;
// fails_when=it stands still, turns the other way or is posed a tooth off, so that its teeth meet those of the rack or the
// finger misses the post; why_new=only a `rail_along` rolled a pinion; seam=check_motion
#[test]
fn a_jaw_on_a_plain_rail_turns_the_pinion_and_its_finger_meets_the_post() {
    // The rack goes by u and turns the pinion by -u / 5. The side of the finger (1 mm off its middle) meets the post
    // asin((1 + 1) / 10) before -90 deg.
    let want = 5.0 * (std::f64::consts::FRAC_PI_2 - 0.2f64.asin());
    for (rail, way) in [
        ("rail(a, b, -9.5mm, 9.5mm);", 1.0),
        ("rail(b, a, -9.5mm, 9.5mm);", -1.0),
    ] {
        let m = motion_of(rail, "16mm");
        let hits = |p: &&datum_core::motion_check::PairMotion| p.status == Status::Fail;
        let failed: Vec<_> = m.sweeps[0].pairs.iter().filter(hits).collect();
        assert_eq!(failed.len(), 1, "{failed:#?}");
        assert_eq!((failed[0].a, failed[0].b), (0, 2));
        // (Counted down it is the last place at which they meet that comes first: past the post.)
        let at = way * failed[0].at.expect("a place");
        let past = 5.0 * (std::f64::consts::FRAC_PI_2 + 0.2f64.asin());
        assert!(
            at > want - 0.02 && at < past + 0.02,
            "{at}: {want} to {past}"
        );
        let m = motion_of(rail, "12mm");
        assert_eq!(m.status(), Status::Pass, "{m:#?}");
    }
}

include!("../../datum-core/tests/fixtures/jaw_bound.rs");

#[test]
fn the_second_jaws_peg_hits_between_refined_poses() {
    // At 129 even samples the neighbours are 0 and 1/64 rad. At 1/256 rad
    // the jaw has gone 6/256 = 0.0234375 mm. Even the midpoint misses:
    // 0.0234375 > 0.018 mm. Full overlap is 0.018 × 0.5 × 4 = 0.036 mm³.
    let source = include_str!("../../../examples/rack_gripper.datum")
        .replace(
            "fuse(slide_body, rack,",
            "fuse(slide_body, rack, move(box(0.018mm, 2mm, 4mm), -0.009mm, side * 18mm - 1mm, 3mm),",
        )
        .replace(
            "fuse(floor, wall,",
            "fuse(floor, wall, move(box(0.018mm, 0.5mm, 9mm), 0.0144375mm, -18.8mm, -1mm),",
        );
    let result = compile(&source);
    assert!(!result.has_errors(), "{:?}", result.diagnostics);
    let design = result.design.expect("a design");
    let graph = datum_core::assembly::build_graph(&design);
    let report = check_motion(&design, &graph, &mut OcctBackend::new());
    assert_eq!(report.sweeps.len(), 1);
    let sweep = &report.sweeps[0];
    assert_eq!((sweep.lo, sweep.hi, sweep.samples), (-1.0, 1.0, 129));
    let hit = sweep
        .pairs
        .iter()
        .find(|p| (p.a, p.b) == (0, 3))
        .expect("base and right jaw");
    assert_eq!(hit.status, Status::Fail, "{hit:?}");
    let angle = hit.at.expect("a place");
    assert!(angle > 0.0 && angle < 1.0 / 128.0);
    assert!((6.0 * angle - 0.0234375).abs() < 0.018, "{angle}");
    check_jaw_bound(&design, &graph);
}
