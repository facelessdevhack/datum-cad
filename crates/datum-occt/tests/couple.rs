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
