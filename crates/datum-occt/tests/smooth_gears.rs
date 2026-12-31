use datum_core::gear::GearTeeth;
use datum_core::geom::{smooth_gear, GeometryBackend};
use datum_occt::OcctBackend;

#[path = "../../datum-core/src/gear/smooth/envelope.rs"]
mod envelope;

fn gear(teeth: u32, module: f64, helix: f64, ring: bool) -> GearTeeth {
    GearTeeth {
        module,
        teeth,
        pressure_angle: 20f64.to_radians(),
        width: 4.0 * module,
        helix_angle: helix.to_radians(),
        backlash: 0.05 * module,
        ring,
    }
}

fn measure(g: GearTeeth) -> f64 {
    let mut backend = OcctBackend::new();
    let body = smooth_gear(&mut backend, g, g.module * (g.teeth as f64 + 10.0))
        .unwrap_or_else(|e| panic!("{g:?}: {e}"));
    assert!(
        backend.valid_single_solid(body).expect("solid check"),
        "{g:?}"
    );
    let v = backend.volume(body).expect("volume");
    assert!(v > 0.0 && v.is_finite(), "{g:?}: {v}");
    v
}

#[test]
fn solids_match_the_rolled_rack_volume() {
    let mut worst = 0.0_f64;
    for teeth in [8, 10, 12, 17, 24, 60] {
        let g = gear(teeth, 1.0, 0.0, false);
        let expected = envelope::area(g) * g.width;
        for helix in [0.0_f64, -20.0, 45.0] {
            let got = measure(GearTeeth {
                helix_angle: helix.to_radians(),
                ..g
            });
            worst = worst.max((got / expected - 1.0).abs());
            assert!(
                (got / expected - 1.0).abs() < 0.0005,
                "{teeth} {helix}: {got} vs {expected}"
            );
        }
    }
    eprintln!("largest relative volume error {worst}");
}

#[test]
fn rings_are_closed() {
    for teeth in [18, 24, 40, 60] {
        let g = gear(teeth, 1.0, 0.0, true);
        let straight = measure(g);
        let helical = measure(gear(teeth, 1.0, 20.0, true));
        assert!(
            (helical / straight - 1.0).abs() < 0.0005,
            "{teeth}: {helical} vs {straight}"
        );
    }
}

#[test]
fn hundred_seeded_gears() {
    let mut seed = 53u32;
    let mut draw = || {
        seed = seed.wrapping_mul(1664525).wrapping_add(1013904223);
        f64::from(seed) / (1.0 + f64::from(u32::MAX))
    };
    for _ in 0..100 {
        let g = gear(
            8 + (193.0 * draw()) as u32,
            0.5 + 4.5 * draw(),
            45.0 * draw(),
            false,
        );
        measure(g);
    }
    for g in [gear(8, 0.5, 45.0, false), gear(200, 5.0, 0.0, false)] {
        measure(g);
    }
}

#[test]
fn the_screw_turns_one_half_pitch_to_a_space() {
    // At 45 degrees the tangential advance equals height. Half a pitch up,
    // a point just beyond the tip on +X faces the root of a space.
    use std::f64::consts::PI;
    let g = gear(18, 1.0, 45.0, false);
    let mut b = OcctBackend::new();
    let body = smooth_gear(&mut b, g, 0.0).expect("screw");
    let probe = b.cylinder(0.02, 0.02).expect("probe");
    let at = |b: &mut OcctBackend, z: f64| {
        let point = b.translate(probe, 10.06, 0.0, z - 0.01).expect("pose");
        b.distance(body, point).expect("distance")
    };
    assert!((at(&mut b, PI) - 0.05).abs() < 1e-4);
    assert!(at(&mut b, PI / 2.0) > 0.5);
}

#[test]
fn rack_pitch_can_be_extruded() {
    let a =
        datum_core::gear::smooth::rack_section(1.0, 20f64.to_radians(), 0.05, 1.0).expect("pitch");
    let mut b = OcctBackend::new();
    let face = b.profile_area(&a).expect("rack face");
    let solid = b.extrude(face, 4.0).expect("rack");
    assert!(b.valid_single_solid(solid).expect("solid check"));
}

#[test]
fn the_screw_keeps_the_204_mm_tip_diameter() {
    // #707. At each height the middle of the tooth is on the
    // pitch helix. The probe radius is 0.01 mm, leaving 0.05 mm.
    let g = GearTeeth {
        width: 60.0,
        ..gear(100, 2.0, 20.0, false)
    };
    let mut b = OcctBackend::new();
    let body = smooth_gear(&mut b, g, 0.0).expect("screw");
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
