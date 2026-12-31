use datum_core::discharge::{discharge, ObligationResult, Status};
use datum_core::pipeline::compile;
use datum_occt::OcctBackend;

fn measure(src: &str) -> Vec<ObligationResult> {
    let c = compile(src);
    assert!(c.accepted(), "{:?}", c.diagnostics);
    discharge(&c.design.expect("design"), &mut OcctBackend::new()).results
}

fn boxes(requirements: &str) -> Vec<ObligationResult> {
    measure(&format!(
        "fn main() {{ process fdm {{ infill: 1.0 }};
        let a = box(20mm, 20mm, 10mm);
        let b = move(box(10mm, 20mm, 10mm), 22mm, 0mm, 0mm);
        let c = move(box(10mm, 20mm, 10mm), 34mm, 0mm, 0mm);
        a.material = pla; b.material = pla;
        {requirements}
        emit union(a, b, c); }}"
    ))
}

#[test]
fn arithmetic_on_both_sides() {
    // The volumes and both weights are in the ratio 2:1, and both gaps are 2 mm.
    let r = boxes(
        "obligation(volume(a) / volume(b) >= 1.5, fdm);
        obligation(volume(a) / volume(b) >= 2.1, fdm);
        obligation(clearance(a, b) + clearance(b, c) <= 5mm, fdm);
        obligation(mass(a) * standard_gravity() - weight(b) > weight(a) / 3, fdm);
        obligation(interference(a, b) + interference(b, c) < 1, fdm);
        obligation(volume(a) + volume(b) > 2 * volume(b), fdm);",
    );
    assert_eq!(
        r.iter().map(|x| x.status).collect::<Vec<_>>(),
        [
            Status::Pass,
            Status::Fail,
            Status::Pass,
            Status::Pass,
            Status::Pass,
            Status::Pass
        ],
        "{r:?}"
    );
    assert!(r[1].measured.is_some_and(|v| (v - 2.).abs() < 1e-8));
}

#[test]
fn bands_and_zero_divisors() {
    let r = boxes(
        "obligation(volume(a) - 2 * volume(b) >= 0, fdm);
        obligation(volume(a) / (volume(a) - 2 * volume(b)) > -100, fdm);
        obligation(clearance(a, b) + clearance(b, c) <= 4mm, fdm);
        obligation(volume(a) / (volume(b) - volume(a)) < -1.9, fdm);
        obligation(volume(a) / volume(b) == 2, fdm);",
    );
    assert_eq!(
        r.iter().map(|x| x.status).collect::<Vec<_>>(),
        [
            Status::Indeterminate,
            Status::Indeterminate,
            Status::Indeterminate,
            Status::Pass,
            Status::Indeterminate
        ],
        "{r:?}"
    );
    assert!(r[1].detail.contains("zero"), "{r:?}");
}

#[test]
fn names_values_then_result() {
    let r = boxes("obligation(volume(a) / volume(b) >= 2.1, fdm);");
    let detail = &r[0].detail;
    let (a, rest) = detail.split_once("volume(b)").expect("second call");
    assert!(a.contains("volume(a)") && a.contains("4000"), "{detail}");
    assert!(
        rest.contains("2000") && rest.contains("result 2") && rest.contains("2.1"),
        "{detail}"
    );
}

fn rail(pred: &str) -> Vec<ObligationResult> {
    measure(&format!(
        "struct Fit {{ d: Length }}
    fn main() {{
        process fdm;
        let base = move(box(2mm, 2mm, 2mm), 3mm, 0mm, 8mm);
        let car = box(2mm, 2mm, 2mm);
        let shaft = cylinder(1mm, 1mm, datum_z());
        rail(provide(base.guide, Fit {{d:1mm}}, shaft),
             provide(car.hub, Fit {{d:1.6mm}}, shaft), 0mm, 16mm, 0mm);
        {pred}
        emit assembly(base, car);
    }}"
    ))
}

#[test]
fn gap_in_the_middle() {
    // At either end the z gap is 6 mm. In the middle only the 1 mm x gap remains.
    let r = rail(
        "obligation(always(clearance(car, base) >= 0.5mm), fdm);
        obligation(always(1.5mm <= clearance(car, base)), fdm);
        obligation(always(clearance(car, base) > 1mm), fdm);",
    );
    assert_eq!(r[0].status, Status::Pass, "{r:?}");
    assert!(r[0].detail.contains("PROVEN"), "{r:?}");
    assert_eq!(r[1].status, Status::Fail, "{r:?}");
    assert!(r[1].detail.contains("rail #0 at"), "{r:?}");
    assert_eq!(r[2].status, Status::Indeterminate, "{r:?}");
}

#[test]
fn expressions_use_the_first_breaking_sample() {
    let r = rail(
        "obligation(always(clearance(car, base) + 1mm > 6.9mm), fdm);
        obligation(always(clearance(car, base) + 1mm > 1.9mm), fdm);",
    );
    assert_eq!(r[0].status, Status::Fail, "{r:?}");
    // Gap² = 1 + (6 - q)². At 1/8 mm it exceeds 5.9². At the midpoint
    // between 1/8 and 1/4 mm, q = 3/16 mm, it has fallen below 5.9².
    assert_eq!(
        r[0].computed.as_ref().and_then(|c| c.at),
        Some((0, 3. / 16.)),
        "{r:?}"
    );
    assert_eq!(r[1].status, Status::Pass, "{r:?}");
    assert!(r[1].detail.contains("TESTED"), "{r:?}");
}

#[test]
fn opposing_slides_are_not_proven() {
    // At either extreme alone 16 - 8 - 2 = 6 mm remain. Both out occupy z = 8..10.
    let r = measure(include_str!(
        "../../datum-cli/tests/fixtures/requirements/slides.datum"
    ));
    assert_eq!(r[0].status, Status::Pass, "{r:?}");
    assert!(
        r[0].detail.contains("TESTED") && !r[0].detail.contains("PROVEN"),
        "{r:?}"
    );
}

#[test]
fn arm_outside_reference_walls() {
    let r = measure(include_str!(
        "../../datum-cli/tests/fixtures/requirements/walls.datum"
    ));
    assert_eq!(r[0].status, Status::Fail, "{r:?}");
    assert!(
        r[0].detail.contains("rail #0 at 0.000mm") && r[0].detail.contains("overlap"),
        "{r:?}"
    );
    // The part extends 42 - 30 mm into the wall over 8 by 4 mm.
    assert!(r[0].detail.contains("384mm³ overlap"), "{r:?}");
    assert!(!r[0].detail.contains("result 0 >= 0"), "{r:?}");
}

#[test]
fn a_blank_only_bounds_what_is_left() {
    // At most the blank's 4000 mm³ remain, so the ratio can only be bounded above by 2.
    let r = measure(
        "fn main() {
        process fdm;
        let blank = box(20mm,20mm,10mm);
        let half = cut(blank, box(10mm,20mm,10mm));
        let b = move(box(10mm, 20mm, 10mm), 22mm, 0mm, 0mm);
        obligation(volume(blank) / volume(b) >= 1.5, fdm);
        obligation(volume(blank) / volume(b) <= 2.5, fdm);
        obligation(volume(blank) / volume(b) >= 2.5, fdm);
        emit union(half,b);
    }",
    );
    assert_eq!(
        r.iter().map(|x| x.status).collect::<Vec<_>>(),
        [Status::Indeterminate, Status::Pass, Status::Fail],
        "{r:?}"
    );
    assert!(r[1].detail.contains("before the cut"), "{r:?}");
    assert!(!r[1].detail.contains("left indeterminate"), "{r:?}");
}

#[test]
fn sparse_infill_leaves_the_weight_ratio_open() {
    let r = measure(
        "fn main() {
        process fdm { infill: 0.2 };
        let a = box(20mm, 20mm, 10mm);
        let b = move(box(10mm, 20mm, 10mm), 22mm, 0mm, 0mm);
        a.material = pla; b.material = pla;
        obligation(weight(a) / weight(b) > 1, fdm);
        emit union(a, b);
    }",
    );
    assert_eq!(r[0].status, Status::Indeterminate, "{r:?}");
    assert!(r[0].detail.contains("zero"), "{r:?}");
}
