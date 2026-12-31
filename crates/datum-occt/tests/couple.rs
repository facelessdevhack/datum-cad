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
