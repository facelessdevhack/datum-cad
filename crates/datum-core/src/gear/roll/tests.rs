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
    let cut = [0, 1].map(|k| {
        Outline::drawn(gears[k])
            .expect("valid section")
            .with_tips(tips[k])
    });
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

// End contacts calculated by intersecting the two tip circles. At a
// common point with angles θ about the ring, β about its planet, compare
// |rβ − Rθ| with Rψ(T) − rψ(t), in mm of pitch. At 40/33 the excess
// is 0.00794 mm per side, at 60/53 it is 0.02427 mm.
#[test]
fn a_ring_needs_enough_teeth_more_than_its_planet() {
    for (ring, planet) in [
        (34, 27),
        (34, 26),
        (40, 32),
        (60, 52),
        (34, 12),
        (40, 16),
        (60, 18),
        (60, 24),
    ] {
        assert!(
            in_ring(1.0, ring, planet, 0.0) < 0.001,
            "{planet} in {ring}"
        );
    }
    for (ring, planet, excess) in [
        (40, 33, 0.00794),
        (40, 34, 0.07274),
        (60, 53, 0.02427),
        (60, 55, 0.18977),
    ] {
        let deep = in_ring(1.0, ring, planet, 0.0);
        assert!(
            deep > 0.5 * excess && deep < excess,
            "{planet} in {ring}: {deep}"
        );
        assert!((in_ring(2.0, ring, planet, 0.0) - 2.0 * deep).abs() < 0.001);
        assert!(in_ring(1.0, ring, planet, 2.0 * excess + 0.002) < 0.001);
    }
}

#[test]
fn the_rolling_rack_clears_the_tips_of_external_gears() {
    for teeth in [
        [10, 60],
        [10, 20],
        [12, 60],
        [8, 24],
        [8, 8],
        [10, 10],
        [17, 60],
        [18, 60],
        [18, 18],
    ] {
        let distance = f64::from(teeth[0] + teeth[1]) / 2.0;
        for pair in [teeth, [teeth[1], teeth[0]]] {
            assert!(outside(pair, distance) < 0.001, "{pair:?}");
        }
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
    // 33 in 40 meet with their tips beside the mesh, with 0.00794 mm taken along the pitch. Both turned to near their pitch circles reach nothing.
    let (ring, inside) = (gear(1.0, 40, 0.0, true), gear(1.0, 33, 0.0, false));
    let with = |tips: [f64; 2]| tipped([&ring, &inside], tips, 3.5);
    assert!(with([19.0, 17.5]) > 0.004);
    assert!(with([19.8, 16.7]) <= 1e-3, "{}", with([19.8, 16.7]));
    // Tipping a wheel that already clears the undercut leaves it free.
    let (pinion, wheel) = (gear(1.0, 10, 0.0, false), gear(1.0, 60, 0.0, false));
    let with = |tip: f64| tipped([&pinion, &wheel], [6.0, tip], 35.0);
    assert!(with(31.0) <= 1e-3 && with(30.4) <= 1e-3, "{}", with(30.4));
}

// Value: protects=the deepest place is found wherever in a pitch it is; fails_when=only some places of a pitch are tried;
// why_new=found by a second reader; seam=dig
// At 0.008 mm of play, 0.00794 − 0.004 mm still has to clear per flank.
#[test]
fn a_corner_that_goes_in_between_two_places_is_found() {
    let (ring, inside) = (gear(1.0, 40, 0.0, true), gear(1.0, 33, 0.008, false));
    let deep = dig(&ring, &inside, 3.5).unwrap();
    assert!((0.002..0.004).contains(&deep), "{deep}");
}

/// `ring` (of module 1) with the edges of its tips cut off, `high` mm along the flank and `degrees` from the end of the tooth.
fn bevelled(ring: &GearTeeth, high: f64, degrees: f64) -> Outline {
    let mut of = Outline::drawn(ring).expect("valid section");
    let (tip, half) = (ring.radii().addendum, PI / f64::from(ring.teeth));
    let whole = &of.kinds[0].polar;
    let behind = whole.iter().rposition(|c| c[1] > tip + high).unwrap();
    let [a, b] = [whole[behind], whole[behind + 1]];
    let ends = a[0] + (a[1] - tip - high) / (a[1] - b[1]) * (b[0] - a[0]);
    let land = ends + high / degrees.to_radians().tan() / tip;
    let mut polar = vec![[-half, tip], [-land, tip], [-ends, tip + high]];
    polar.extend(whole.iter().filter(|c| c[1] > tip + high));
    polar.extend([[ends, tip + high], [land, tip], [half, tip]]);
    of.kinds[0] = Tooth::new(polar);
    of
}

// Value: protects=a tip that comes on the end of a tooth jams, one that meets a face it can push aside does not; fails_when=how
// deep a corner goes in is asked instead of how it comes out; why_new=play at one end is let pass now; seam=Rolling::pushed
// The 0.00794 mm step at the corner comes off with a 0.05 mm bevel.
#[test]
fn a_tip_that_meets_the_end_of_a_tooth_jams() {
    let (ring, inside) = (gear(1.0, 40, 0.0, true), gear(1.0, 33, 0.3, false));
    let inside = Outline::drawn(&inside).expect("valid section");
    let pushed = |ring: &Outline| {
        let both = |gears: [&Outline; 2]| {
            let rolling = Rolling {
                gears,
                distance: 3.5,
                angle: [0.0; 2],
                over: false,
            };
            // Half of the play of 0.3 mm, as a turn times the teeth: 7 teeth, 3.5 mm.
            [0.3, -0.3].map(|shift| rolling.pushed(shift, None, 0.002).unwrap())
        };
        let [a, b] = both([ring, &inside]);
        let [c, d] = both([&inside, ring]);
        [a, b, c, d]
    };
    for (outline, right) in [
        (
            Outline::drawn(&ring).expect("valid section"),
            Pushed::Stuck(0.00794),
        ),
        (bevelled(&ring, 0.05, 45.0), Pushed::Ahead(0.0)),
        (bevelled(&ring, 0.1, 20.0), Pushed::Ahead(0.0)),
        (bevelled(&ring, 0.1, 30.0), Pushed::Ahead(0.0)),
        (bevelled(&ring, 0.1, 45.0), Pushed::Ahead(0.0)),
    ] {
        for got in pushed(&outline) {
            match (got, right) {
                (Pushed::Stuck(_), Pushed::Stuck(0.0)) => {}
                (Pushed::Stuck(got), Pushed::Stuck(right))
                | (Pushed::Ahead(got), Pushed::Ahead(right)) => {
                    assert!((got - right).abs() < 2e-3, "{got}, right is {right}")
                }
                _ => panic!("{got:?}, right is {right:?}"),
            }
        }
    }
}

// Value: protects=a tooth unlike the others is found where it passes the mesh, on either gear and at any way of the first one;
// fails_when=the teeth that are looked at are not those that stand there; why_new=a second reader doubted it; seam=Rolling::pushed
// Expected: by hand, tooth k of a gear is in the mesh when the gear has turned back by k pitches.
#[test]
fn a_tooth_that_stands_out_is_found_where_it_passes() {
    let [small, large] =
        [12, 60].map(|teeth| Outline::drawn(&gear(1.0, teeth, 0.1, false)).expect("valid section"));
    // Tooth 3 has a rib on each flank, 0.2 mm out, near the tip.
    let ribbed = |plain: &Outline| {
        let mut of = plain.clone();
        let mut polar = plain.kinds[0].polar.clone();
        let tip = plain.tips();
        for c in polar.iter_mut().filter(|c| c[1] > tip - 0.5) {
            c[0] += c[0].signum() * 0.2 / c[1];
        }
        of.kinds.push(Tooth::new(polar));
        of.of[3] = 1;
        of
    };
    let found = |gears: [&Outline; 2], at: f64, over: bool| {
        let rolling = Rolling {
            gears,
            distance: 36.0,
            angle: [0.0, PI / gears[1].of.len() as f64],
            over,
        };
        let way = [at - 1.0, at + 1.0].map(f64::to_radians);
        let clear = |shift: f64| rolling.pushed(shift, Some(way), 0.02) == Some(Pushed::Ahead(0.0));
        let to_side = 0.5 * 0.2 * 72.0 / 36.0;
        !(clear(to_side) && clear(-to_side))
    };
    let (small_rib, large_rib) = (ribbed(&small), ribbed(&large));
    let mut wrong = Vec::new();
    for at in (-36..=36).map(|k| 10.0 * f64::from(k)) {
        for over in [false, true] {
            // Where tooth 3 of the ribbed gear stands from the mesh, in its own pitches, when the first gear has turned by `at`.
            let up = if over { -1.0 } else { 1.0 };
            let cases = [
                (found([&small_rib, &large], at, over), at / 30.0 + 3.0, 12.0),
                (found([&large_rib, &small], at, over), at / 6.0 + 3.0, 60.0),
                (
                    found([&large, &small_rib], at, over),
                    0.5 - at / 6.0 + up * 3.0,
                    12.0,
                ),
                (
                    found([&small, &large_rib], at, over),
                    0.5 - at / 30.0 + up * 3.0,
                    60.0,
                ),
            ];
            for (case, (found, from, teeth)) in cases.into_iter().enumerate() {
                let away = (from - teeth * (from / teeth).round()).abs();
                // (Its flanks work within about half a pitch, nothing of it does two pitches away.)
                if (away < 0.4 && !found) || (away > 2.0 && found) {
                    wrong.push((case, at, over, away, found));
                }
            }
        }
    }
    assert_eq!(wrong, []);
}

// Value: protects=how far a gear has to be ahead for a corner to be out of a tooth is found also where the corner lies just below
// the tip and goes along it; fails_when=the steps, as long as the corner is deep, end before the edge and the whole play is told; why_new=a
// rack round an arc with 0.06 mm to go was told to jam; seam=Rolling::out_of
// By hand: the way to the edge at the tip, brought to the pitch circle.
#[test]
fn a_corner_just_below_a_tip_finds_its_way_over_the_edge() {
    let [small, wheel] =
        [12, 60].map(|teeth| Outline::drawn(&gear(1.0, teeth, 0.0, false)).expect("valid section"));
    let rolling = Rolling {
        gears: [&small, &wheel],
        distance: 36.4,
        angle: [0.0; 2],
        over: false,
    };
    let tip = wheel.tips();
    let land = wheel.kinds[0].polar.iter().filter(|c| c[1] > tip - 1e-9);
    let edge = land.map(|c| c[0]).fold(0.0, f64::max);
    // (The flats of the tip lie up to 0.0002 mm inside its circle.)
    let below = tip - 3e-4;
    for far in [0.02, 0.06, 0.2] {
        let corner = Corner {
            own: 0,
            beside: [0; 5],
            angle: 0.0,
            r: 36.4 - below,
            turns: [-1.0, 1.0],
        };
        let by = rolling.out_of(&corner, 0.0, far / below - edge, 1, 0.5);
        let want = far * rolling.rolls_at(1) / below;
        assert!((by - want).abs() < 5e-4, "{far}: {by}, not {want}");
    }
}

#[test]
fn extra_edge_vertices_do_not_multiply_identical_meetings() {
    let plain = Tooth::new(vec![[-0.1, 10.0], [0.1, 10.0]]);
    let split = |extra: f64| {
        Tooth::new(vec![
            [-0.1, 10.0],
            [0.0, 10.0 * 0.1_f64.cos() + extra],
            [0.1, 10.0],
        ])
    };
    assert!(plain.is_like(&split(0.0)));
    assert!(split(0.0).is_like(&plain));
    assert!(!plain.is_like(&split(0.0001)));
}

#[test]
fn milling_another_tooth_does_not_fill_the_undercut() {
    let mut profile = Outline::drawn(&gear(1.0, 10, 0.05, false)).expect("pinion");
    // Cutter trace on the 0.164 rad ray leaves air at 4.45 mm.
    let in_pocket = |o: &Outline| o.at_tooth(0, 0.164, 4.45);
    assert!(!in_pocket(&profile));
    let half = PI / 10.0;
    // Mill tooth 3 to the 5 - 1.25 mm root.
    profile
        .kinds
        .push(Tooth::new(vec![[-half, 3.75], [0.0, 3.75], [half, 3.75]]));
    profile.of[3] = 1;
    assert!(profile.at_tooth(0, 0.0, 4.45));
    assert!(!profile.at_tooth(3, 0.0, 4.45));
    assert!(!in_pocket(&profile));
}
