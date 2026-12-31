use datum_core::assembly::build_graph;
use datum_core::discharge::Status;
use datum_core::retention::{test_links, LinkTest};
use datum_occt::OcctBackend;

const SLOT: &str = r#"
struct Fit { d: Length }
fn main() {
    process fdm;
    let width = HALF + 1mm;
    let stock = move(box(24mm,2*width,4mm),-12mm,-width,0mm);
    let slot = cut(stock,move(box(24mm,2*HALF,6mm),-10mm,-HALF,-1mm));
    let pin = cylinder(6mm,4mm,datum_z());
    let mark = cylinder(1mm,1mm,datum_z());
    let x = rotate(mark,0,1,0,90deg);
    rail(provide(slot.guide, Fit { d: 1mm },x),provide(pin.slide, Fit { d: 1mm },x),0mm,END,0mm);
    link(provide(slot.slot, Fit { d: 1mm },mark),provide(pin.pin, Fit { d: 1mm },mark),
        slide_x(),slide_z(),turn_x(),turn_y(),turn_z());
    emit assembly(slot,pin);
}
"#;

fn test(source: &str) -> LinkTest {
    let r = datum_core::pipeline::compile(source);
    assert!(r.accepted(), "{:?}", r.diagnostics);
    let d = r.design.expect("design");
    let results = test_links(&d, &build_graph(&d), &mut OcctBackend::new());
    assert_eq!(results.len(), 1, "{results:?}");
    results[0].clone()
}

#[test]
fn pin_play_and_wide_slot() {
    let slot = |half: &str, end: &str| SLOT.replace("HALF", half).replace("END", end);
    let good = test(&slot("3.15mm", "4mm"));
    assert_eq!(good.status, Status::Pass, "{good:?}");
    assert_eq!(good.poses, 33);
    // (6.3 - 6.0) / 2 = 0.15 mm on each side.
    assert!(
        (good.play.expect("measured") - 0.15).abs() < 0.01,
        "{good:?}"
    );
    let bad = test(&slot("8mm", "4mm"));
    assert_eq!(bad.status, Status::Fail, "{bad:?}");
    assert_eq!(bad.poses, 1);
    assert!(
        bad.detail.contains("went 2 mm and met nothing") && bad.detail.contains("y"),
        "{bad:?}"
    );
}

#[test]
fn the_pin_leaves_an_open_slot() {
    // At X = 11.9 the side wall reaches the centre. The next 0.5 mm step
    // puts the whole pin beyond the end at X = 12.
    let src = SLOT
        .replace("HALF", "0.45mm")
        .replace("END", "16mm")
        .replace(
            "cylinder(6mm,4mm,datum_z())",
            "move(cylinder(0.6mm,4mm,datum_z()),11.9mm,0mm,0mm)",
        );
    let r = test(&src);
    assert_eq!(r.status, Status::Fail, "{r:?}");
    assert_eq!(r.poses, 2, "{r:?}");
    assert!(
        r.detail.contains("0.500 mm") && r.detail.contains("went 2 mm and met nothing"),
        "{r:?}"
    );
}

#[test]
fn a_thin_stop_between_samples_is_not_skipped() {
    let src = SLOT
        .replace("HALF", "3.15mm")
        .replace("END", "4mm")
        .replace("+ 1mm", "+ 0.05mm")
        .replace("6mm,4mm", "0.05mm,4mm")
        .replace("3.15mm", "0.36mm");
    let r = test(&src);
    assert_eq!(r.status, Status::Pass, "{r:?}");
    // Wall at 0.36 mm, pin radius 0.025 mm.
    assert!((r.play.expect("measured") - 0.335).abs() < 0.01, "{r:?}");
}

#[test]
fn second_coordinate_sweeps_into_a_wall() {
    // At 90 degrees the bar covers X = -1..1 and Y = 0..10. At both ends it lies along X.
    let src = r#"
struct Fit { d: Length }
fn main() {
    process fdm;
    let wall = move(box(2mm,2mm,4mm),-1mm,6mm,0mm);
    let arm = move(box(10mm,2mm,4mm),0mm,-1mm,0mm);
    let m = cylinder(1mm,1mm,datum_z());
    let a = provide(wall.post, Fit { d: 1mm },m);
    let b = provide(arm.axis, Fit { d: 1mm },m);
    assume(link(a,b,slide_z(0mm,1mm,0mm),turn_z(0deg,180deg,0deg)), "a rotary slide");
    emit assembly(wall,arm);
}
"#;
    let r = datum_core::pipeline::compile(src);
    assert!(r.accepted(), "{:?}", r.diagnostics);
    let d = r.design.expect("design");
    let report =
        datum_core::motion_check::check_motion(&d, &build_graph(&d), &mut OcctBackend::new());
    assert_eq!(report.sweeps.len(), 2, "{report:?}");
    assert_eq!(report.sweeps[0].status(), Status::Pass);
    assert_eq!(report.sweeps[1].status(), Status::Fail);
}

#[test]
fn a_turn_is_measured_at_the_outer_radius() {
    let source = r#"
struct Fit { d: Length }
fn main() {
    process fdm;
    let stock = move(box(24mm,12mm,4mm),-12mm,-6mm,0mm);
    let slot = cut(stock,move(box(24mm,2.4mm,6mm),-9mm,-1.2mm,-1mm));
    let arm = move(box(10mm,2mm,4mm),0mm,-1mm,0mm);
    let mark = cylinder(1mm,1mm,datum_z());
    let a = provide(slot.slot,Fit { d: 1mm },mark);
    let b = provide(arm.arm,Fit { d: 2mm },mark);
    pivot(a,b);
    link(a,b,slide_x(),slide_y(),slide_z(),turn_x(),turn_y());
    emit assembly(slot,arm);
}
"#;
    let r = test(source);
    // The corner (10,1) reaches Y = 1.2 at asin(1.2/R) - asin(1/R).
    let radius = 101f64.sqrt();
    let arc = radius * ((1.2 / radius).asin() - (1. / radius).asin());
    assert_eq!(r.status, Status::Pass, "{r:?}");
    assert!((r.play.expect("measured") - arc).abs() < 0.01, "{r:?}");
}

#[test]
fn the_held_normal_follows_the_turn_before_a_slide() {
    // At 90 degrees local Y points along world -X. Only the slot's X walls stop the pin.
    let src = r#"
struct Fit { d: Length }
fn main() {
    process fdm;
    let stock = move(box(12mm,24mm,4mm),-6mm,-12mm,0mm);
    let slot = cut(stock,move(box(6.3mm,24mm,6mm),-3.15mm,-9mm,-1mm));
    let pin = cylinder(6mm,4mm,datum_z());
    let m = cylinder(1mm,1mm,datum_z());
    let a = provide(slot.slot,Fit { d: 1mm },m);
    let b = provide(pin.pin,Fit { d: 2mm },m);
    pivot(a,b,89.9deg,90deg,90deg);
    link(a,b,turn_z(),slide_x(),slide_z(),turn_x(),turn_y());
    emit assembly(slot,pin);
}
"#;
    let r = test(src);
    assert_eq!(r.status, Status::Pass, "{r:?}");
    assert!((r.play.expect("measured") - 0.15).abs() < 0.01, "{r:?}");
}

#[test]
fn moving_body_carries_a_rigid_link_with_no_relative_coordinate() {
    let src = r#"
struct Fit { d: Length }
fn main() {
    process fdm;
    let base = box(8mm,6mm,2mm);
    let carriage = move(box(2mm,4mm,2mm),0mm,0mm,3mm);
    let load = move(box(2mm,4mm,2mm),20mm,0mm,3mm);
    let m = cylinder(1mm,1mm,datum_z());
    let a = provide(base.first, Fit { d: 1mm },m);
    let b = provide(carriage.b, Fit { d: 1mm },m);
    let c = provide(load.c, Fit { d: 1mm },m);
    rail(a,b,0mm,3mm,0mm);
    assume(link(b,c),"attached to carriage");
    emit assembly(base,carriage,load);
}
"#;
    let d = datum_core::pipeline::compile(src).design.expect("design");
    let graph = build_graph(&d);
    let report = datum_core::motion_check::check_motion(&d, &graph, &mut OcctBackend::new());
    let sweep = &report.sweeps[0];
    assert!(sweep.moved_with.contains(&1), "{sweep:?}");
}
