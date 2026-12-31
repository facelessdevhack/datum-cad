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
    let report = sweep(code);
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
