use datum_core::assembly::build_graph;
use datum_core::discharge::Status;
use datum_core::motion_check::{check_motion, MotionReport};
use datum_core::pipeline::compile;
use datum_occt::OcctBackend;

const STROKE: &str = include_str!("../../datum-core/tests/fixtures/couple_stop.datum");

fn sweep(code: &str) -> MotionReport {
    let r = compile(code);
    assert!(r.accepted(), "{:?}", r.diagnostics);
    let d = r.design.expect("design");
    check_motion(&d, &build_graph(&d), &mut OcctBackend::new())
}

#[test]
fn out_and_back_in_one_degree_hits_the_stop() {
    let r = sweep(STROKE);
    assert_eq!(r.status(), Status::Fail, "{r:?}");
    assert!(r.sweeps[0].moved_with.contains(&1));
    // Travel starts at 10°. The 3 mm gap closes after 3/5 of half a degree.
    let hit = r
        .sweeps
        .iter()
        .flat_map(|s| &s.pairs)
        .find(|p| p.a == 0 && p.b == 2)
        .and_then(|p| p.at);
    assert!(
        hit.is_some_and(|x| (x.to_degrees() - 10.3).abs() <= 0.05),
        "{r:?}"
    );
}

#[test]
fn geneva_is_clear_for_one_turn() {
    let r = sweep(include_str!("../../../examples/geneva.datum"));
    assert_eq!(r.status(), Status::Pass, "{r:?}");
    assert_eq!(r.sweeps.len(), 1);
    let s = &r.sweeps[0];
    assert!(s.samples >= 361 && (s.hi - s.lo - std::f64::consts::TAU).abs() < 1e-8);
    assert!(
        s.pairs.iter().any(|p| p.a == 1 && p.b == 2 && p.certified),
        "{s:?}"
    );
}

fn cam(body: &str) -> String {
    let base = STROKE
        .replace("2mm,2mm,", "6mm,6mm,")
        .replace("0mm,0mm,4mm);", "0mm,0mm,14.4mm);")
        .replace("0mm,5mm);", "0mm,20mm);")
        .replace(
            "[(0deg,0mm),(10deg,0mm),(10.5deg,5mm),(11deg,0mm),(360deg,0mm)]",
            "lift",
        );
    format!("fn lift(a: Angle) -> Length {{ {body} }} {base}")
}

#[test]
fn cosine_lift_hits_peg_at_thirteen_point_four_mm() {
    let r = sweep(&cam("return 10mm * (1 - cos(a));"));
    // The peg starts at 14.4 mm, the top of the carriage at 1 mm.
    let angle = (1_f64 - 1.34).acos().to_degrees();
    let hit = r
        .sweeps
        .iter()
        .flat_map(|s| &s.pairs)
        .find(|p| p.a == 0 && p.b == 2)
        .and_then(|p| p.at);
    assert!(
        hit.is_some_and(|x| (x.to_degrees() - angle).abs() <= 0.01),
        "{r:?}"
    );
}

#[test]
fn between_samples_the_formula_hits_the_peg() {
    // At 13.25° the carriage rises 15 mm. It is down outside a 0.1° stroke.
    let r = sweep(&cam(
        "let t = (a - 13.25deg) / 0.05deg; return 15mm * max(0, 1 - t*t);",
    ));
    assert_eq!(r.status(), Status::Fail, "{r:?}");
    assert!(r
        .sweeps
        .iter()
        .flat_map(|s| &s.pairs)
        .filter_map(|p| p.at)
        .any(|x| (13.2..13.3).contains(&x.to_degrees())));
}

#[test]
fn resting_contact_does_not_hide_a_short_stroke() {
    // At rest the two faces touch. At the top of the stroke they overlap by 1 mm.
    let code = cam("let t = (a - 13.25deg) / 0.05deg; return 1mm * max(0, 1 - t*t);")
        .replace("14.4mm", "1mm");
    let r = sweep(&code);
    assert!(
        r.sweeps.iter().flat_map(|s| &s.pairs).any(|p| p.a == 0
            && p.b == 2
            && p.status == Status::Fail
            && p.at.is_some_and(|x| (13.2..13.3).contains(&x.to_degrees()))),
        "{r:?}"
    );
}

#[test]
fn pinion_corner_checks_the_stop_and_the_travel_limit() {
    let report = sweep(include_str!(
        "../../datum-core/tests/fixtures/couple_rack.datum"
    ));
    let s = &report.sweeps[0];
    assert!(
        s.out_of_range.iter().any(|&(j, x, y)| j == 2
            && (x - 5. * 36.02_f64.to_radians()).abs() < 1e-6
            && (y - 5.).abs() < 1e-6),
        "{:?}",
        s.out_of_range
    );
    assert!(
        s.pairs
            .iter()
            .any(|p| p.a == 3 && p.b == 4 && p.status == Status::Fail),
        "{:?}",
        s.pairs
    );
}

#[test]
fn the_arm_crosses_a_thin_peg_between_coincident_samples() {
    let code = r#"
struct Fit { d: Length }
fn main() {
    process fdm;
    let peg = move(cylinder(0.6mm,2mm,datum_z()),0mm,1000mm,0mm);
    let input = move(cylinder(1mm,1mm,datum_z()),0mm,0mm,20mm);
    let arm = move(box(1001mm,0.5mm,1mm),0mm,-0.25mm,0mm);
    let pin = cylinder(1mm,1mm,datum_z());
    let hole = cylinder(2mm,1mm,datum_z());
    let a = pivot(provide(peg.a,Fit { d: 1mm },pin),provide(input.a,Fit { d: 2mm },hole),0deg,360deg);
    let b = pivot(provide(peg.b,Fit { d: 1mm },pin),provide(arm.b,Fit { d: 2mm },hole));
    couple(a,b,32);
    emit assembly(peg,input,arm);
}
"#;
    let formula = format!(
        "fn spin(x: Angle) -> Angle {{return 32*x;}} {}",
        code.replace("couple(a,b,32)", "couple(a,b,spin)")
    );
    for src in [code, formula.as_str()] {
        let report = sweep(src);
        let hit = report.sweeps[0]
            .pairs
            .iter()
            .find(|p| p.a == 0 && p.b == 2)
            .and_then(|p| p.at);
        // Every 11.25° of input repeats the arm. It points at +Y a quarter turn into each lap.
        assert!(
            hit.is_some_and(|x| ((32. * x.to_degrees()).rem_euclid(360.) - 90.).abs() < 0.05),
            "{hit:?}"
        );
    }
}

#[test]
fn review_earlier_pulse_precedes_broad_rise() {
    // At 3 mm of a 5 mm triangle the rising edge is 0.4 half-widths before the centre.
    let code = cam("let t=(a-10.32123deg)/0.00005deg; return 5mm*max(1-max(t,-t), (1-cos(a))/2);")
        .replace("14.4mm", "4mm");
    let r = sweep(&code);
    let p = r
        .sweeps
        .iter()
        .flat_map(|s| &s.pairs)
        .find(|p| p.a == 0 && p.b == 2)
        .expect("pair");
    assert!(p.detail.contains("at the latest at"), "{p:?}");
    let expected = 10.32123 - 0.4 * 0.00005;
    assert!(
        p.at.is_some_and(|x| (x.to_degrees() - expected).abs() < 0.00001),
        "{p:?}"
    );
}

/// A nut that a screw behind a 2:1 gear pair throws up 2 mm within one degree of the screw, under a wall `gap` above it.
fn thrown_nut(gap: f64) -> MotionReport {
    let wall = 34.0 + gap;
    sweep(&format!(
        "struct Fit {{ d: Length }}
         fn main() {{ process fdm;
            let pin0 = cylinder(4mm, 30mm, datum_z());
            let pin1 = move(cylinder(4mm, 30mm, datum_z()), 30.1mm, 0mm, 0mm);
            let post = move(box(4mm, 4mm, 60mm), 70mm, 0mm, 0mm);
            let wall = move(box(6mm, 6mm, 5mm), 70mm, 10mm, {wall}mm);
            let frame = fuse(box(200mm, 40mm, 5mm), pin0, pin1, post, wall);
            let mark = move(cylinder(4mm, 60mm, datum_z()), 70mm, 0mm, 0mm);
            let slow = cut(move(spur_gear(1mm, 40, 20deg, 6mm), 0mm, 0mm, 10mm), cylinder(4.6mm, 30mm, datum_z()));
            let fast = cut(move(rotate(spur_gear(1mm, 20, 20deg, 6mm), 0, 0, 1, 9deg), 30.1mm, 0mm, 10mm),
                           move(cylinder(4.6mm, 30mm, datum_z()), 30.1mm, 0mm, 0mm));
            let nut = cut(move(box(16mm, 30mm, 4mm), 70mm, 0mm, 30mm), move(box(4.6mm, 4.6mm, 60mm), 70mm, 0mm, 0mm));
            let screw = pivot(provide(frame.p0, Fit {{ d: 4mm }}, pin0), provide(slow.bore, Fit {{ d: 4.6mm }}, pin0));
            pivot(provide(frame.p1, Fit {{ d: 4mm }}, pin1), provide(fast.bore, Fit {{ d: 4.6mm }}, pin1), -180deg, 180deg);
            gear_drive(slow, fast);
            let travel = rail(provide(frame.way, Fit {{ d: 4mm }}, mark), provide(nut.way, Fit {{ d: 4.6mm }}, mark), 0mm, 2mm);
            couple(screw, travel, [(-90deg, 0mm), (40deg, 0mm), (40.5deg, 2mm), (41deg, 0mm), (90deg, 0mm)]);
            emit assembly(frame, slow, fast, nut); }}"
    ))
}

#[test]
fn a_short_stroke_behind_gears_hits_the_wall_between_samples() {
    let nut = |r: &MotionReport| {
        let pairs = r.sweeps.iter().flat_map(|s| &s.pairs);
        pairs
            .into_iter()
            .find(|p| p.a == 0 && p.b == 3)
            .cloned()
            .expect("frame and nut")
    };
    let hit = thrown_nut(1.5);
    assert_eq!(hit.status(), Status::Fail, "{hit:?}");
    // 1.5 of 2 mm: 0.125° of the screw beside its peak at 40.5°, 0.25° of the fast shaft, which turns the other way.
    let at = nut(&hit).at.expect("a place").to_degrees();
    assert!((at + 81.0).abs() <= 0.25 + 0.02, "{at}");
    let clear = nut(&thrown_nut(2.5));
    assert!(clear.status == Status::Pass && clear.certified, "{clear:?}");
}

#[test]
fn the_least_gap_counts_reversals_between_samples() {
    let source = r#"struct Seat { d: Length }
fn pulse(q: Angle) -> Length {
    return 0.02mm * (1 - cos(16 * q));
}
fn main() {
    process fdm;
    let base = move(box(5mm, 5mm, 1mm), -2mm, -2mm, 3.02mm);
    let crank = move(box(0.1mm, 0.1mm, 0.2mm), 0mm, 0mm, 20mm);
    let slider = box(1mm, 1mm, 1mm);
    let mark = cylinder(0.1mm, 0.1mm, datum_z());
    let a = pivot(provide(base.pin, Seat {d: 0.1mm}, mark),
                  provide(crank.bore, Seat {d: 0.2mm}, mark), 0deg, 360deg, 0deg);
    let b = rail(provide(base.guide, Seat {d: 0.1mm}, mark),
                 provide(slider.guide, Seat {d: 0.2mm}, mark), 0mm, 0.1mm);
    couple(a, b, pulse);
    obligation(clearance(base, slider) >= 1mm, fdm);
    emit assembly(base, crank, slider);
}
"#;
    let report = sweep(source);
    let gap = report.sweeps[0]
        .gaps
        .iter()
        .find(|p| (p.a, p.b) == (0, 2))
        .expect("base and slider");
    // All 17 samples have gap 3.02 - 1 = 2.02 mm. At pi/16 the lift is 0.04 mm.
    assert!(gap.nearest.least() <= 1.98, "{gap:?}");
}

#[test]
fn a_gap_on_a_rack_machine_is_told_from_the_poses() {
    let r = sweep(include_str!("../../../examples/rack_gripper.datum"));
    // Pinion and cap. No `couple`: nothing here turns back between two samples, so the
    // poses bound the gap, as closely as without the general joints.
    let gap = r.sweeps[0]
        .gaps
        .iter()
        .find(|p| (p.a, p.b) == (1, 4))
        .expect("pinion and cap");
    assert!(gap.nearest.least() >= 0.455, "{gap:?}");
}
