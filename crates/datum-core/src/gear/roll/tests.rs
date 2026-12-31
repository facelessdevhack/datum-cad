use super::*;

fn gear(module: f64, teeth: u32, backlash: f64, ring: bool) -> GearTeeth {
    GearTeeth {
        module,
        teeth,
        pressure_angle: 20f64.to_radians(),
        width: 5.0,
        helix_angle: 0.0,
        backlash,
        ring,
    }
}

/// How deep two gears with their tips turned to the radii `tips` go into each other.
fn tipped(gears: [&GearTeeth; 2], tips: [f64; 2], distance: f64) -> f64 {
    let cut = [0, 1].map(|k| Outline::drawn(gears[k]).with_tips(tips[k]));
    let rolling = Rolling {
        gears: [&cut[0], &cut[1]],
        distance,
        angle: [0.0; 2],
        over: false,
    };
    rolling.depth(0.0, None, 0.0).unwrap()
}

/// How deep a gear digs into a ring at the difference of their pitch radii.
fn in_ring(module: f64, ring: u32, teeth: u32, backlash: f64) -> f64 {
    let ring = gear(module, ring, backlash, true);
    let inside = gear(module, teeth, 0.0, false);
    let distance = ring.radii().pitch - inside.radii().pitch;
    let deep = dig(&ring, &inside, distance).unwrap();
    let turned_round = dig(&inside, &ring, distance).unwrap();
    assert!((turned_round - deep).abs() < 2e-4);
    deep
}

fn outside(teeth: [u32; 2], distance: f64) -> f64 {
    let [a, b] = teeth.map(|z| gear(1.0, z, 0.0, false));
    dig(&a, &b, distance).unwrap()
}

// Value: protects=a ring that has too few teeth more than its planet is found, as deep as the exact involutes go into
// each other (the tips followed on exact curves, outside of datum); fails_when=the tips beside the mesh are not looked
// at, or play is not counted; why_new=the rolling is new; seam=none; no_claim=the last 0.003 mm (flats)
#[test]
fn a_ring_needs_enough_teeth_more_than_its_planet() {
    for (ring, planet, right) in [
        (34, 27, 0.0669),
        (34, 26, 0.0183),
        (40, 33, 0.0580),
        (40, 32, 0.0098),
        (60, 53, 0.0490),
        (60, 55, 0.1749),
        // The ring's tips in the roots of a small planet.
        (34, 12, 0.0447),
        (40, 16, 0.0117),
        (60, 18, 0.0012),
        (60, 24, 0.0),
    ] {
        let got = in_ring(1.0, ring, planet, 0.0);
        assert!(
            (got - right).abs() < 3e-3,
            "{planet} in {ring}: {got}, right is {right}"
        );
        let twice = in_ring(2.0, ring, planet, 0.0);
        assert!(
            (twice - 2.0 * got).abs() < 1e-3,
            "{planet} in {ring}: {twice}"
        );
    }
    // Eight teeth more roll freely with a play of 0.1 mm, seven do not.
    for ring in [34, 40, 60] {
        assert!(in_ring(1.0, ring, ring - 8, 0.1) <= 1e-3, "{ring}");
        assert!(in_ring(1.0, ring, ring - 7, 0.1) > 5e-3, "{ring}");
    }
}

// Value: protects=a pinion whose roots stand where the tips of the wheel go is found, and one with enough teeth is not;
// fails_when=the flanks below the base circle are not looked at; why_new=the rolling is new; seam=none; no_claim=as above
#[test]
fn the_tips_of_a_wheel_dig_into_the_roots_of_a_small_pinion() {
    for (teeth, right) in [
        ([10, 60], 0.0172),
        ([12, 60], 0.0059),
        ([8, 24], 0.0274),
        ([10, 10], 0.0026),
    ] {
        let distance = f64::from(teeth[0] + teeth[1]) / 2.0;
        let got = outside(teeth, distance);
        assert!(
            (got - right).abs() < 2e-3,
            "{teeth:?}: {got}, right is {right}"
        );
        let turned_round = outside([teeth[1], teeth[0]], distance);
        assert!(
            (turned_round - got).abs() < 2e-3,
            "{teeth:?}: {turned_round}"
        );
    }
    for teeth in [[17, 60], [18, 60], [18, 18]] {
        let distance = f64::from(teeth[0] + teeth[1]) / 2.0;
        assert!(outside(teeth, distance) < 1e-9, "{teeth:?}");
    }
}

// Value: protects=gears at a wrong distance dig in, also where one stands wholly in the metal of the other;
// fails_when=only corners near the outline are looked at; why_new=the rolling is new; seam=none
#[test]
fn gears_pressed_into_each_other_dig_in() {
    // 0.3 mm nearer, the tips stand 0.05 mm in the roots.
    assert!(outside([18, 24], 20.7) > 0.05);
    assert!(outside([18, 24], 3.0) > 1.0);
    assert_eq!(outside([18, 24], 24.0), 0.0);
    let ring = gear(1.0, 60, 0.0, true);
    let planet = gear(1.0, 18, 0.0, false);
    assert!(dig(&ring, &planet, 21.3).unwrap() > 0.05);
    assert!(dig(&ring, &planet, 31.0).unwrap() > 1.0);
    assert!(dig(&ring, &ring, 0.0).is_none());
    assert!(dig(&planet, &ring, f64::NAN).is_none());
}

// Value: protects=tips that were turned off, of an outer gear and of a ring, no longer dig in; fails_when=the drawn tips are
// rolled, or the tips of a ring are taken for its roots; why_new=new; seam=Outline::with_tips
#[test]
fn tips_that_are_turned_off_do_not_dig_in() {
    // 33 in 40 meet with their tips beside the mesh, 0.058 mm deep. Both turned to near their pitch circles reach nothing.
    let (ring, inside) = (gear(1.0, 40, 0.0, true), gear(1.0, 33, 0.0, false));
    let with = |tips: [f64; 2]| tipped([&ring, &inside], tips, 3.5);
    assert!((with([19.0, 17.5]) - 0.058).abs() < 3e-3);
    assert!(with([19.8, 16.7]) <= 1e-3, "{}", with([19.8, 16.7]));
    // The tips of a wheel in the roots of a pinion.
    let (pinion, wheel) = (gear(1.0, 10, 0.0, false), gear(1.0, 60, 0.0, false));
    let with = |tip: f64| tipped([&pinion, &wheel], [6.0, tip], 35.0);
    assert!(with(31.0) > 0.015 && with(30.4) <= 1e-3, "{}", with(30.4));
}

// Value: protects=the deepest place is found wherever in a pitch it is; fails_when=only some places of a pitch are tried;
// why_new=found by a second reader; seam=dig
// Expected: a second reader rolled the drawn outlines in fine steps, 0.00327 mm at 7.713 degrees of the gear inside.
#[test]
fn a_corner_that_goes_in_between_two_places_is_found() {
    let (ring, inside) = (gear(1.0, 40, 0.0, true), gear(1.0, 33, 0.1381, false));
    let deep = dig(&ring, &inside, 3.5).unwrap();
    assert!((deep - 0.00327).abs() < 1.5e-4, "{deep}");
}
