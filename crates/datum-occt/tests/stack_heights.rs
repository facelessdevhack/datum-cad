//! The heights of stacked plates belong to the design: measured once, and told apart by whoever keeps
//! something under it.

use std::collections::BTreeMap;
use std::sync::atomic::{AtomicUsize, Ordering};

use datum_core::pipeline::{compile, CompileInput};
use datum_core::stack_height::{measure, measure_with};
use datum_occt::OcctBackend;

static MEASURED: AtomicUsize = AtomicUsize::new(0);

/// Two plates `t` thick with a notch each, one bolted on the other, under a ceiling 14 mm above the ground.
const SOURCE: &str = r#"
struct Bore { d: Length, fit: FitClass }
fn plate(t: Length) -> Solid {
    let bored = bore_hole(cylinder(40mm, t, datum_z()), 8mm, datum_z());
    let body = cut(bored, move(box(6mm, 6mm, 30mm), 17mm, -3mm, -1mm));
    provide(body.inner, Bore { d: 8.0mm, fit: H12 });
    provide(body.left, Bore { d: 8.0mm, fit: H12 });
    return body;
}
fn pair(t: Length) -> Part {
    let a = plate(t);
    let b = plate(t);
    bolt(a.inner, b.inner, cap_screw(M8, 40));
    bolt(a.left, b.left, cap_screw(M8, 40));
    let ceiling = reference(move(box(60mm, 60mm, 2mm), -30mm, -30mm, 14mm));
    obligation(clearance(b, ceiling) >= 1mm, cnc_mill);
    return assembly(a, b, ceiling);
}
fn main() { process cnc_mill; emit pair(t: 6mm); }
"#;

#[test]
fn a_probe_of_the_optimizer_has_the_measured_heights_and_nobody_measures_twice() {
    measure_with(|design, graphs| {
        MEASURED.fetch_add(1, Ordering::SeqCst);
        measure(design, graphs, &mut OcctBackend::new());
    });
    let compiled = compile(SOURCE);
    assert!(compiled.accepted(), "{:?}", compiled.diagnostics);
    let design = compiled.design.unwrap();
    assert_eq!(MEASURED.load(Ordering::SeqCst), 1);

    // What a cache keeps under a design (its `Debug`) is not taken for one without the heights.
    let mut unmeasured = design.clone();
    unmeasured.stacks = Default::default();
    assert_ne!(format!("{design:?}"), format!("{unmeasured:?}"));

    // What the optimizer compiles is that design.
    let probe = CompileInput::Source(SOURCE).compile_with_overrides(&BTreeMap::new());
    assert_eq!(
        format!("{:?}", probe.design.unwrap()),
        format!("{design:?}")
    );
    let before = MEASURED.load(Ordering::SeqCst);
    let root = compiled.emits[0].shape.unwrap();
    let mut backend = OcctBackend::new();
    datum_core::geom::lower_shape_to(&design, &mut backend, root).unwrap();
    let opts = datum_core::discharge::DischargeOptions::on_emitted(vec![root]);
    let report = datum_core::discharge::discharge_with(&design, &mut backend, &opts);
    let status = report.status();
    assert_eq!(status, datum_core::discharge::Status::Pass, "{report:?}");
    assert_eq!(MEASURED.load(Ordering::SeqCst), before);

    use datum_core::optimize::{optimize, Objective, OptimizeConfig};
    let config = OptimizeConfig::new(SOURCE, "t", 3.0, 9.0, Objective::maximize_param());
    let found = optimize(&config, &mut OcctBackend::new);
    let best = found.point().expect("a thickness is feasible").value;
    // (Both plates and the clearance fit under the ceiling: 2 t + 1 = 14.)
    assert!((best - 6.5).abs() < 0.01, "{best}");
}
