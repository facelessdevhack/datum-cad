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
fn rounded_teeth_allow_the_sum_of_both_thinnings() {
    // At nominal centres, travel from contact to contact at radius
    // 10 mm is 0.10 + 0.15 mm. The second gear starts half a pitch on.
    let mut b = OcctBackend::new();
    b.set_geom_cache_dir(None);
    let first = made(&mut b, "spur_gear(1mm, 20, 20deg, 4mm, 0.10mm)");
    let second = made(&mut b, "spur_gear(1mm, 20, 20deg, 4mm, 0.15mm)");
    let second = b
        .rotate_z(second, 9_f64.to_radians())
        .expect("gap facing tooth");
    let second = b.translate(second, 20.0, 0.0, 0.0).expect("pitch centres");
    let mut at = |turn| {
        let placed = b.rotate_z(first, turn).expect("turn");
        b.distance(placed, second).expect("gap")
    };
    let ends = [-1.0, 1.0].map(|sign| {
        let (mut lo, mut hi) = (0.0, 0.025);
        assert!(at(sign * hi) < 1e-6, "teeth never meet");
        for _ in 0..15 {
            let mid = (lo + hi) * 0.5;
            if at(sign * mid) > 1e-6 {
                lo = mid;
            } else {
                hi = mid;
            }
        }
        sign * hi
    });
    let reversal = ends[1] - ends[0];
    eprintln!(
        "reversal {} mm, {} degrees",
        10.0 * reversal,
        reversal.to_degrees()
    );
    // Two fitted flanks per contact, each within 0.0005 mm.
    assert!((10.0 * reversal - 0.25).abs() < 0.0025, "{ends:?}");
    assert!((reversal.to_degrees() - 1.43).abs() < 0.015, "{ends:?}");
}

#[test]
fn the_screw_keeps_the_204_mm_tip_diameter() {
    // #707. A pair of diametrically opposed probes rotates with
    // the pitch helix. Their inner edges are 204.10 mm apart.
    let mut b = OcctBackend::new();
    b.set_geom_cache_dir(None);
    let body = made(&mut b, "helical_gear(2mm, 100, 20deg, 60mm, 20deg)");
    let probe = b.cylinder(0.02, 0.02).expect("probe");
    for z in [30.0, 0.01, 15.0, 45.0, 59.99] {
        let angle = z * 20f64.to_radians().tan() / 100.0;
        let gaps = [102.06, -102.06].map(|r| {
            let point = b
                .translate(probe, r * angle.cos(), r * angle.sin(), z - 0.01)
                .expect("pose");
            b.distance(body, point).expect("distance")
        });
        let diameter = 204.10 - gaps[0] - gaps[1];
        assert!(
            (diameter - 204.0).abs() < 2e-4,
            "z={z}, diameter={diameter}"
        );
        assert!(
            gaps.iter().all(|d| (d - 0.05).abs() < 1e-4),
            "{z}: {gaps:?}"
        );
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
    let budget = 4 * (18 * (2 * 14 + 2 * 4) + 80);
    assert!(count <= budget, "{count}");
    let read = b.gear_mesh(gear, 0.005).expect("finished tooth mesh");
    assert!(
        read.tris.len() <= budget,
        "{} triangles to read",
        read.tris.len()
    );
    assert!(m.mesh.deviation <= 0.005, "{}", m.mesh.deviation);
}

#[test]
fn the_twelve_fourteen_pair_and_the_sharp_rack_are_solids() {
    let mut b = OcctBackend::new();
    for form in [
        "bevel_gear(1mm, 12, 20deg, 3mm, 40.6013deg, 0.05mm)",
        "bevel_gear(1mm, 14, 20deg, 3mm, 49.3987deg, 0.05mm)",
        "rack_along(point_path([(i * 10mm, 0mm, 0mm) for i in 0..5], (0, 0, 1)), 1mm, 33deg, 4mm, (8mm, 6mm), (-1, 0), 5mm, 35mm, 2mm, 0.1mm)"
    ]{
        let solid=made(&mut b,form);
        assert!(b.valid_single_solid(solid).expect("solid check"),"{form}");
    }
}
