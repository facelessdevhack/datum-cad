//! Measurements on the same solids as user programs and exports.
use datum_core::geom::{lower, GeometryBackend, Handle};
use datum_core::pipeline::compile;
use datum_occt::OcctBackend;

fn made(b: &mut OcctBackend, form: &str) -> Handle {
    let source = format!("fn main() {{ process fdm; emit {form}; }}");
    let r = compile(&source);
    assert!(r.accepted(), "{:?}", r.diagnostics);
    lower(&r.design.expect("design"), b).expect("gear")
}

#[test]
fn one_wall_per_curve_in_step() {
    // At 18 teeth each pitch has two involutes, two corner traces
    // and two circular lands. The other faces are the two end caps.
    for form in [
        "spur_gear(1mm, 18, 20deg, 4mm)",
        "helical_gear(1mm, 18, 20deg, 4mm, 20deg)",
    ] {
        let mut b = OcctBackend::new();
        let body = made(&mut b, form);
        let path = std::env::temp_dir().join(format!("teeth-{}.step", std::process::id()));
        b.write_step(body, &path).expect("STEP");
        let text = std::fs::read_to_string(&path).expect("read STEP");
        std::fs::remove_file(path).expect("temporary STEP");
        assert_eq!(text.matches("ADVANCED_FACE(").count(), 18 * 6 + 2, "{form}");
    }
}

#[test]
fn planetary_pair_has_the_promised_play() {
    let mut b = OcctBackend::new();
    let sun = made(
        &mut b,
        "rotate(spur_gear(1mm, 24, 20deg, 4mm, 0.05mm), 0, 0, 1, 7.5deg)",
    );
    let ring = made(&mut b, "ring_gear(1mm, 60, 20deg, 4mm, 72mm, 0deg, 0.05mm)");
    let planet = made(&mut b, "spur_gear(1mm, 18, 20deg, 4mm, 0.05mm)");
    // In the carrier frame the planet rolls through one pitch.
    // The sun turns back one pitch and the ring forward one pitch.
    let mut turned = |h, teeth: f64, part: f64| {
        b.rotate_z(h, part * std::f64::consts::TAU / teeth)
            .expect("turn")
    };
    let poses = (0..8)
        .map(|k| {
            let f = f64::from(k) / 8.0;
            [
                turned(planet, 18.0, f),
                turned(sun, 24.0, -f),
                turned(ring, 60.0, f),
            ]
        })
        .collect::<Vec<_>>();
    for [p, s, r] in poses {
        let p = b.translate(p, 21.0, 0.0, 0.0).expect("planet");
        for mate in [s, r] {
            let got = b.distance(p, mate).expect("distance");
            // Half the sum of two 0.05 mm allowances, projected on the line of action.
            assert!(
                (got - 0.05 * 20f64.to_radians().cos()).abs() < 0.001,
                "{got}"
            );
        }
    }
}

#[test]
fn the_screw_keeps_the_204_mm_tip_diameter() {
    // #707. At each height the middle of the tooth is on the
    // pitch helix. The probe radius is 0.01 mm, leaving 0.05 mm.
    let mut b = OcctBackend::new();
    let body = made(&mut b, "helical_gear(2mm, 100, 20deg, 60mm, 20deg)");
    let probe = b.cylinder(0.02, 0.02).expect("probe");
    for z in [0.01, 15.0, 30.0, 45.0, 59.99] {
        let angle = z * 20f64.to_radians().tan() / 100.0;
        let point = b
            .translate(probe, 102.06 * angle.cos(), 102.06 * angle.sin(), z - 0.01)
            .expect("pose");
        let gap = b.distance(body, point).expect("distance");
        assert!((gap - 0.05).abs() < 1e-4, "{z}: {gap}");
    }
}

#[test]
fn extruded_teeth_use_strips_in_the_collision_mesh() {
    // At most 24 edges per flank piece or circular land, two triangles
    // per edge and one more on each end face. No height subdivision.
    for (n, width) in [(12, 9), (18, 5), (60, 4)] {
        let mut b = OcctBackend::new();
        let body = made(
            &mut b,
            &format!("spur_gear(1mm, {n}, 20deg, {width}mm, 0.1mm)"),
        );
        let body = b.translate(body, 5.0, 0.0, 7.0).expect("placed gear");
        let blank = b.cylinder(4.0, 30.0).expect("drill");
        let drill = b.translate(blank, 5.0, 0.0, 0.0).expect("placed drill");
        let gear = b.cut(body, drill).expect("finished gear");
        let m = b.collision_mesh(gear).expect("collision mesh");
        assert!(
            m.mesh.triangle_count() <= n * 6 * 24 * 4,
            "{n}: {}",
            m.mesh.triangle_count()
        );
    }
}

#[test]
fn the_differential_has_compact_bevel_strips() {
    // Budget per pitch: 14 chords per flank and four on each land.
    // Two triangles per chord on the wall and one on each end.
    // The 6.2 mm bore fits 80 chords at 0.0025 mm sagitta.
    let mut b = OcctBackend::new();
    let gear = made(
        &mut b,
        "cut(bevel_gear(1mm, 18, 20deg, 4mm, 45deg, 0.1mm), cylinder(6.2mm, 12mm, datum_z()))",
    );
    let m = b.collision_mesh(gear).expect("closed bevel mesh");
    let count = m.mesh.triangle_count();
    assert!(count <= 4 * (18 * (2 * 14 + 2 * 4) + 80), "{count}");
    assert!(m.mesh.deviation <= 0.005, "{}", m.mesh.deviation);
}
