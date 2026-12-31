use super::*;
use crate::mechanism::rot_z_transform;
use std::f64::consts::PI;

fn pair(module: f64, angle: f64, teeth: [u32; 2]) -> GearDrive {
    let gear = |side: usize| Gear {
        shape: ShapeId(side),
        operand: ShapeId(side),
        form: GearTeeth {
            module,
            teeth: teeth[side],
            pressure_angle: angle.to_radians(),
            width: [4.0, 6.0][side],
            helix_angle: 0.0,
            backlash: 0.0,
            ring: false,
        },
    };
    GearDrive {
        gears: [gear(0), gear(1)],
        span: Span::new(0, 0),
    }
}

/// The same with gear `side` a ring gear.
fn in_ring(side: usize, module: f64, teeth: [u32; 2]) -> GearDrive {
    let mut of = pair(module, 20.0, teeth);
    of.gears[side].form.ring = true;
    of
}

/// The profiles of two gears `distance` apart on X, each turned about its middle: do they overlap?
/// Nothing but the drawn outlines and a crossing test of their segments.
fn outlines_cross(of: &GearDrive, distance: f64, turns: [f64; 2]) -> bool {
    let outline = |side: usize| -> Vec<[f64; 2]> {
        let (s, c) = turns[side].sin_cos();
        let x = [0.0, distance][side];
        of.gears[side]
            .outline()
            .into_iter()
            .map(|(px, py)| [x + c * px - s * py, s * px + c * py])
            .collect()
    };
    let module = of.gears[0].module;
    let far = |side: usize| of.gears[side].pitch_radius() + module;
    let near = |p: &[f64; 2], x: f64, r: f64| (p[0] - x).hypot(p[1]) <= r + 0.5 * module;
    let segments = |side: usize| -> Vec<[[f64; 2]; 2]> {
        let points = outline(side);
        let (x, r) = ([distance, 0.0][side], far(1 - side));
        (0..points.len())
            .map(|i| [points[i], points[(i + 1) % points.len()]])
            .filter(|s| near(&s[0], x, r) || near(&s[1], x, r))
            .collect()
    };
    let turn = |a: [f64; 2], b: [f64; 2], c: [f64; 2]| {
        (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0])
    };
    let other = segments(1);
    segments(0).iter().any(|[a, b]| {
        other.iter().any(|[c, d]| {
            turn(*a, *b, *c) * turn(*a, *b, *d) < 0.0 && turn(*c, *d, *a) * turn(*c, *d, *b) < 0.0
        })
    })
}

// Value: protects=play, phase and the turn that repairs it are those of the drawn teeth; fails_when=the
// sign of the repair, the half pitch or the play at a longer distance is wrong; why_new=new formulas;
// seam=none
#[test]
fn the_play_and_the_phase_are_those_of_the_drawn_teeth() {
    for (ring, teeth, over, first, thinner) in [
        // (In a ring gear closer is looser. The ring is the first gear and then the second one.)
        (Some(0), [60, 24], -0.10, 0.0, [0.0; 2]),
        (Some(0), [60, 25], -0.30, 0.11, [0.0; 2]),
        (Some(1), [24, 60], -0.15, -0.21, [0.0; 2]),
        (Some(1), [21, 61], 0.0, 0.31, [0.12, 0.05]),
        (Some(0), [50, 20], 0.1, 0.31, [0.15, 0.1]),
        (None, [20, 30], 0.10, 0.0, [0.0; 2]),
        (None, [20, 30], 0.30, 0.11, [0.0; 2]),
        (None, [17, 24], 0.20, 0.23, [0.0; 2]),
        (None, [40, 25], 0.05, -0.31, [0.0; 2]),
        (None, [20, 30], 0.0, 0.11, [0.1, 0.06]),
        (None, [17, 24], 0.15, 0.23, [0.0, 0.2]),
        // (Closer than the pitch circles, which only thinner teeth can be.)
        (None, [40, 25], -0.1, -0.31, [0.15, 0.1]),
    ] {
        let mut of = match ring {
            Some(side) => in_ring(side, 1.0, teeth),
            None => pair(1.0, 20.0, teeth),
        };
        for (gear, thinner) in of.gears.iter_mut().zip(thinner) {
            gear.form.backlash = thinner;
        }
        let distance = of.nominal_distance() + over;
        // The second gear is drawn at an arbitrary angle and repaired by what is read.
        for second in [0.0, 0.05, 0.4] {
            let at = |turn: f64| {
                let frame = Transform::translation(distance, 0.0, 0.0);
                [
                    rot_z_transform(first),
                    frame.compose(&rot_z_transform(turn)),
                ]
            };
            let read = of.geometry(&at(second));
            let middle = second + read.repair;
            assert!(of.geometry(&at(middle)).phase.abs() < 1e-9);
            assert!(
                !outlines_cross(&of, distance, [first, middle]),
                "{teeth:?} {second}"
            );
            // The free turn to either side, by bisection on the outlines alone.
            let free = [1.0, -1.0].map(|way| {
                let (mut lo, mut hi) = (0.0, PI / f64::from(teeth[1]));
                assert!(outlines_cross(&of, distance, [first, middle + way * hi]));
                for _ in 0..40 {
                    let mid = 0.5 * (lo + hi);
                    match outlines_cross(&of, distance, [first, middle + way * mid]) {
                        true => hi = mid,
                        false => lo = mid,
                    }
                }
                0.5 * (lo + hi)
            });
            let [own, other] = teeth.map(f64::from);
            let rolling = if ring.is_some() {
                (other - own).abs()
            } else {
                other + own
            };
            let working = distance * other / rolling;
            let measured = (free[0] + free[1]) * working;
            // (The flanks are drawn as 14 chords.)
            let error = (measured - read.play).abs();
            assert!(
                error < 0.004,
                "{teeth:?}: {measured} mm, read {}",
                read.play
            );
            assert!((free[0] - free[1]).abs() * working < 0.004, "{free:?}");
        }
    }
}

// Value: protects=the contact ratio is the one of the text books; fails_when=an end of the path of
// contact is wrong; why_new=new formula; seam=none
// Expected: Shigley's tangent form, z1/2pi (tan a1 - tan aw) + z2/2pi (tan a2 - tan aw), worked out apart.
#[test]
fn the_contact_ratio_is_the_one_of_the_tables() {
    for (teeth, over, expected) in [
        ([20, 30], 0.0, 1.60518),
        ([25, 40], 0.0, 1.66259),
        ([20, 30], 0.4, 1.23013),
        ([40, 40], 0.5, 1.23948),
        ([30, 60], 0.25, 1.47647),
    ] {
        let of = pair(1.0, 20.0, teeth);
        let got = of.contact_ratio(of.nominal_distance() + over, 4.0);
        assert!(
            (got - expected).abs() < 2e-3,
            "{teeth:?} {over}: {got}, {expected}"
        );
    }
    // A gear of ten teeth has no flank below its base circle: less than the tangent form says.
    let small = pair(1.0, 20.0, [10, 20]);
    assert!(small.contact_ratio(small.nominal_distance(), 4.0) < 1.45);
    // In a ring gear: z/2pi (tan a - tan aw) of the gear less that of the ring, at its tips.
    for (teeth, closer, expected) in [
        ([60, 24], 0.0, 1.97219),
        ([60, 24], 0.15, 1.8186),
        ([48, 24], 0.2, 1.8396),
        ([80, 30], 0.05, 1.88812),
    ] {
        for side in [0, 1] {
            let teeth = if side == 0 {
                teeth
            } else {
                [teeth[1], teeth[0]]
            };
            let of = in_ring(side, 1.0, teeth);
            let got = of.contact_ratio(of.nominal_distance() - closer, 4.0);
            assert!(
                (got - expected).abs() < 2e-3,
                "{teeth:?} {closer}: {got}, {expected}"
            );
        }
    }
}

#[test]
fn what_is_read_does_not_depend_on_where_the_pair_stands_or_which_way_an_axis_points() {
    let of = pair(1.5, 20.0, [18, 27]);
    let distance = of.nominal_distance() + 0.08;
    let a = rot_z_transform(0.13);
    let b =
        Transform::translation(0.6 * distance, 0.8 * distance, -1.0).compose(&rot_z_transform(0.7));
    // The same teeth with the axis the other way round.
    let over = Transform::rotation(1.0, 0.0, 0.0, PI).expect("an axis");
    let flipped = b
        .compose(&Transform::translation(0.0, 0.0, 6.0))
        .compose(&over);
    let stand = Transform::translation(3.0, -7.0, 11.0)
        .compose(&Transform::rotation(1.0, 2.0, -0.5, 0.9).expect("an axis"));
    let plain = of.geometry(&[a, b]);
    assert!((plain.overlap - 4.0).abs() < 1e-9 && plain.tilt < 1e-9);
    let moved = of.geometry(&[stand.compose(&a), stand.compose(&b)]);
    let turned = of.geometry(&[a, flipped]);
    for (other, sign) in [(moved, 1.0), (turned, -1.0)] {
        assert!((other.distance - distance).abs() < 1e-9);
        assert!((other.overlap - plain.overlap).abs() < 1e-9);
        assert!(
            (other.phase - plain.phase).abs() < 1e-9,
            "{other:?} {plain:?}"
        );
        assert!((other.repair - sign * plain.repair).abs() < 1e-9);
    }
    let beside = of.geometry(&[a, Transform::translation(distance, 0.0, 4.5)]);
    assert!((beside.overlap + 0.5).abs() < 1e-9);
}

// Value: protects=one rule says which way every kind of pair turns; fails_when=a kind needs a sign of its own, or a
// gear is counted about the axis of the other one; why_new=the sign of outer gears was written into the train;
// seam=Pitch::senses
// Expected: the speed of the teeth at the pitch point, worked out by hand for each pair.
#[test]
fn one_rule_says_which_way_every_kind_of_pair_turns() {
    let at = |x: f64, y: f64, z: f64| Transform::translation(x, y, z);
    // Its own axis along +X: a quarter turn about +Y.
    let along_x =
        |t: Transform| t.compose(&Transform::rotation(0.0, 1.0, 0.0, 0.5 * PI).expect("an axis"));
    let over = Transform::rotation(1.0, 0.0, 0.0, PI).expect("an axis");
    let of = |point: [f64; 3], normal: [f64; 3], frames: [Transform; 2]| {
        let [a, b] = Pitch { point, normal }.senses(&frames);
        a * b
    };
    let y = [0.0, 1.0, 0.0];
    // Outer gears beside each other turn against each other; one of them upside down: the same way about its own axis.
    assert_eq!(
        of([10.0, 0.0, 0.0], y, [at(0.0, 0.0, 0.0), at(25.0, 0.0, 0.0)]),
        -1
    );
    assert_eq!(
        of(
            [10.0, 0.0, 0.0],
            y,
            [at(0.0, 0.0, 0.0), at(25.0, 0.0, 0.0).compose(&over)]
        ),
        1
    );
    // A pinion inside a ring turns the ring the same way.
    assert_eq!(
        of(
            [10.0, 0.0, 0.0],
            y,
            [at(0.0, 0.0, 0.0), at(-20.0, 0.0, 0.0)]
        ),
        1
    );
    // Bevels on +Z and +X, tips of their cones together: at (1, 0, 1) the one goes to +Y, the other to -Y.
    let origin = at(0.0, 0.0, 0.0);
    assert_eq!(of([1.0, 0.0, 1.0], y, [origin, along_x(origin)]), -1);
    // A worm on +Z, its wheel on +X above it (+Y). Turned to the left a right-hand thread goes down where the
    // wheel touches it: the lowest point of the wheel goes down when it turns to the left. A left-hand one goes up.
    let wheel = along_x(at(0.0, 5.0 + 20.0, 0.0));
    let (radius, lead) = (5.0, 0.5);
    assert_eq!(
        of([0.0, 5.0, 0.0], [-lead, 0.0, -radius], [origin, wheel]),
        1
    );
    assert_eq!(
        of([0.0, 5.0, 0.0], [-lead, 0.0, radius], [origin, wheel]),
        -1
    );
}

#[test]
fn a_pair_on_one_axis_touches_nowhere() {
    let of = pair(1.0, 20.0, [20, 30]);
    let at = |x: f64| [Transform::IDENTITY, Transform::translation(x, 0.0, 2.0)];
    assert_eq!(of.pitch(&at(0.0)), None);
    assert_eq!(
        of.pitch(&at(25.0)).expect("a pitch point").point,
        [10.0, 0.0, 0.0]
    );
}

fn beside(distance: f64, turn: f64) -> [Transform; 2] {
    let second = Transform::translation(distance, 0.0, 0.0).compose(&rot_z_transform(turn));
    [Transform::IDENTITY, second]
}

fn said(of: &GearDrive, distance: f64, turn: f64) -> (&'static str, String) {
    of.misfit(&beside(distance, turn))
        .unwrap_or(("", String::new()))
}

// Value: protects=a ring gear asks for its own distance, and gears that dig in beside the mesh are told with what helps;
// fails_when=the distance of outer gears is asked, or nothing rolls the outlines; why_new=ring gears are new; seam=misfit
// Expected: 30 - 9 = 21 mm; the depths of `roll/tests.rs`, worked out outside of datum.
#[test]
fn a_ring_gear_says_what_keeps_a_gear_from_meshing_in_it() {
    let of = in_ring(0, 1.0, [60, 18]);
    assert_eq!(said(&of, 21.0, 0.0), ("", String::new()));
    assert_eq!(said(&of, 20.8, 0.0), ("", String::new()));
    let (code, why) = said(&of, 21.1, 0.0);
    assert!(
        code == "E0526" && why.contains("30.0000mm - 9.0000mm = 21.0000mm"),
        "{why}"
    );
    assert!(why.contains("Move the axes closer"), "{why}");
    let (code, why) = said(&of, 20.4, 0.0);
    assert!(code == "E0526" && why.contains("do not mesh"), "{why}");
    // Beside each other these two would stand 39 mm apart.
    assert_eq!(said(&of, 39.0, 0.0).0, "E0526");
    // Half a tooth off.
    assert_eq!(said(&of, 21.0, PI / 18.0).0, "E0527");

    // Seven teeth more dig in whatever the play; 33 in 40 by 0.058 mm.
    let mut of = in_ring(0, 1.0, [40, 33]);
    of.gears[1].form.backlash = 0.1;
    let (code, why) = said(&of, 3.5, 0.0);
    assert!(code == "E0526" && why.contains("8 teeth more"), "{why}");
    assert!(why.contains("(32 teeth on it"), "{why}");
    // 32 in 40 by 0.0098 mm without play, and not at all with some.
    let mut of = in_ring(0, 1.0, [40, 32]);
    let (code, why) = said(&of, 4.0, 0.0);
    assert!(code == "E0526" && why.contains("for want of play"), "{why}");
    of.gears[1].form.backlash = 0.1;
    assert_eq!(said(&of, 4.0, 0.0), ("", String::new()));
}

#[test]
fn gears_that_mesh_nowhere_are_told_by_their_numbers() {
    let of = in_ring(0, 1.0, [60, 18]);
    assert_eq!(of.unlike(), None);
    let mut two = of.clone();
    two.gears[1].form.ring = true;
    assert!(two
        .unlike()
        .expect("two rings")
        .contains("both gears are ring gears"));
    for inside in [60, 61] {
        let why = in_ring(1, 1.0, [inside, 60]).unlike().expect("too large");
        assert!(
            why.contains("does not go into a ring gear with 60"),
            "{why}"
        );
    }
    let mut other = of;
    other.gears[1].form.module = 1.5;
    assert!(other.unlike().expect("modules").contains("module 1.5mm"));
}

fn helical(of: GearDrive, degrees: [f64; 2]) -> GearDrive {
    let mut of = of;
    for (gear, angle) in of.gears.iter_mut().zip(degrees) {
        gear.form.helix_angle = angle.to_radians();
    }
    of
}

// Value: protects=helical teeth are judged where both gears have them, also where their faces are not level or one stands on
// its head; fails_when=the phase is read off the lower faces, or a gear turned over changes its hand; why_new=helical gears
// are new; seam=GearDrive::geometry
// Expected: the outlines at three common heights, each turned as far as a helix of that angle turns by hand: free where the
// repair puts them and crossing just past the play.
#[test]
fn helical_teeth_are_in_phase_at_the_common_height() {
    let spur = |ring: Option<usize>, teeth| match ring {
        Some(side) => in_ring(side, 1.0, teeth),
        None => pair(1.0, 20.0, teeth),
    };
    for (ring, teeth, over, degrees, lift) in [
        (None, [20, 30], 0.1, [20.0, -20.0], 0.0),
        (None, [20, 30], 0.1, [20.0, -20.0], 1.7),
        (None, [17, 24], 0.2, [-35.0, 35.0], -2.5),
        (Some(0), [60, 24], -0.15, [15.0, 15.0], 2.2),
        (Some(1), [24, 60], -0.15, [-30.0, -30.0], -3.1),
    ] {
        let of = helical(spur(ring, teeth), degrees);
        let distance = of.nominal_distance() + over;
        for upside_down in [false, true] {
            let frame = |turn: f64| {
                let up = Transform::translation(distance, 0.0, lift);
                let over = Transform::rotation(1.0, 0.0, 0.0, PI).expect("an axis");
                let head = Transform::translation(0.0, 0.0, 6.0).compose(&over);
                let stood = if upside_down { up.compose(&head) } else { up };
                stood.compose(&rot_z_transform(turn))
            };
            let read = of.geometry(&[rot_z_transform(0.2), frame(0.3)]);
            let middle = 0.3 + read.repair;
            let fits = of.geometry(&[rot_z_transform(0.2), frame(middle)]);
            assert!(fits.phase.abs() < 1e-9);
            assert!((read.overlap - (4f64.min(6.0 + lift) - lift.max(0.0))).abs() < 1e-9);
            let per_mm = [0, 1].map(|k| 2.0 * degrees[k].to_radians().tan() / f64::from(teeth[k]));
            let [low, high] = [lift.max(0.0), 4f64.min(6.0 + lift)];
            for z in [low, 0.5 * (low + high), high] {
                let cross_at = |turn: f64| {
                    let own = 0.2 + per_mm[0] * z;
                    // (Seen from above a gear on its head turns the other way round, and shows a mirrored outline: that
                    // of teeth that are alike on both sides.)
                    let other = match upside_down {
                        false => turn + per_mm[1] * (z - lift),
                        true => -(turn + per_mm[1] * (6.0 + lift - z)),
                    };
                    outlines_cross(&of, distance, [own, other])
                };
                let half = 0.5 * read.play / of.working_radius(1, distance);
                assert!(!cross_at(middle), "{teeth:?} {degrees:?} {lift} at {z}");
                assert!(!cross_at(middle + 0.9 * half) && !cross_at(middle - 0.9 * half));
                assert!(cross_at(middle + 1.2 * half) && cross_at(middle - 1.2 * half));
            }
        }
    }
}

#[test]
fn helical_gears_need_the_hand_that_goes_with_their_mate() {
    let outer = pair(1.0, 20.0, [20, 30]);
    let ring = in_ring(0, 1.0, [60, 24]);
    let why = |of: &GearDrive, distance: f64| said(of, distance, 0.0);
    for (of, distance, right, wrong) in [
        (&outer, 25.1, [20.0, -20.0], [20.0, 20.0]),
        (&ring, 17.9, [20.0, 20.0], [20.0, -20.0]),
        (&outer, 25.1, [0.0, 0.0], [0.0, 15.0]),
        (&outer, 25.1, [20.0, -20.0], [20.0, -19.0]),
    ] {
        let (code, says) = why(&helical(of.clone(), wrong), distance);
        assert_eq!(code, "E0526", "{says}");
        let want = format!("Give the second one {:.4}°", right[1]).replace("-0.0", "0.0");
        assert!(says.replace("-0.0", "0.0").contains(&want), "{says}");
        assert_ne!(why(&helical(of.clone(), right), distance).0, "E0526");
    }
}

/// What a planet with `planet` teeth says that stands `place` round a sun of 24 teeth, turned by `sun`, in a ring gear of 60.
fn planet_at(place: f64, turn: f64, sun: f64, thinner: f64) -> Option<String> {
    let mut to_sun = pair(1.0, 20.0, [24, 18]);
    to_sun.gears[1].form.backlash = thinner;
    let mut to_ring = in_ring(0, 1.0, [60, 18]);
    to_ring.gears[1].form.backlash = thinner;
    let planet = rot_z_transform(place)
        .compose(&Transform::translation(21.0, 0.0, 0.0))
        .compose(&rot_z_transform(turn));
    let first = planets::Meshing {
        drive: &to_sun,
        members: [0, 1],
        frames: [rot_z_transform(sun), planet],
    };
    let second = planets::Meshing {
        drive: &to_ring,
        members: [0, 1],
        frames: [Transform::IDENTITY, planet],
    };
    let in_phase = |m: &planets::Meshing| m.drive.misfit(&m.frames).is_none();
    let why = planets::between(&first, &second).expect("one part, two gears on one axis");
    (!in_phase(&first) || !in_phase(&second)).then_some(why)
}

/// The number that `says` has after `before`.
fn number_after(says: &str, before: &str) -> f64 {
    let rest = says
        .split(before)
        .nth(1)
        .unwrap_or_else(|| panic!("{before:?} is not in {says}"));
    let end = rest.find('°').expect("an angle");
    rest[..end].parse().expect("a number")
}

// Value: protects=a planet that no turn fits is told where it can stand, and one that a turn fits is told that turn;
// fails_when=sun and ring are asked one by one, or the play is left out; why_new=new; seam=planets::between
// Expected: a sun turned `d` past the place that fits moves the places by 24 d / 84, and they come every 360 / 84 degrees.
#[test]
fn a_planet_between_sun_and_ring_is_told_where_it_can_stand() {
    let gap = 7.5f64.to_radians();
    let turn = |degrees: f64| degrees.to_radians();
    assert_eq!(planet_at(0.0, 0.0, gap, 0.0), None);
    for past in [2.0, -3.0, 6.0] {
        let why = planet_at(0.0, 0.0, gap + turn(past), 0.0).expect("no place for it");
        assert!(why.contains("no turn of it fits both"), "{why}");
        assert!(
            (number_after(&why, "every ") - 360.0 / 84.0).abs() < 1e-3,
            "{why}"
        );
        let near = 24.0 * past / 84.0;
        let other = near - past.signum() * 360.0 / 84.0;
        let got = [
            number_after(&why, "carry it on by "),
            number_after(&why, " or by "),
        ];
        assert!(
            (got[0] - near).abs() < 1e-3 && (got[1] - other).abs() < 1e-3,
            "{why}"
        );
        for place in got {
            // There a turn fits, and it is the one that is named.
            let why = planet_at(turn(place), 0.05, gap + turn(past), 0.0);
            let named = why.map_or(0.0, |why| number_after(&why, "Turn the part by "));
            assert_eq!(
                planet_at(turn(place), 0.05 + turn(named), gap + turn(past), 0.0),
                None,
                "{place}"
            );
        }
    }
    // 0.1 degrees of the sun are 0.021 mm on its pitch circle: too much without play, not with 0.06 mm.
    let why = planet_at(0.0, 0.0, gap + turn(0.1), 0.0).expect("no play");
    assert!(why.contains("no turn of it fits both"), "{why}");
    assert_eq!(planet_at(0.0, 0.0, gap + turn(0.1), 0.06), None);
    // 0.25 degrees are 0.052 mm: less than the 0.06 mm of both together, more than the half of one.
    let why = planet_at(0.0, 0.0, gap + turn(0.25), 0.06).expect("turned to the middle only");
    let named = turn(number_after(&why, "Turn the part by "));
    assert_eq!(planet_at(0.0, named, gap + turn(0.25), 0.06), None, "{why}");
}

#[test]
fn the_halves_of_a_herringbone_gear_have_to_agree() {
    let halves = [[20.0, -20.0], [-20.0, 20.0]].map(|d| helical(pair(1.0, 20.0, [20, 30]), d));
    let up = |z: f64| Transform::translation(0.0, 0.0, z);
    let (own, other) = (rot_z_transform(0.0), rot_z_transform(PI + PI / 30.0));
    let at = Transform::translation(25.1, 0.0, 0.0);
    let half = |k: usize, off: f64| planets::Meshing {
        drive: &halves[k],
        members: [3, 5],
        frames: [
            up(6.0 * k as f64).compose(&own),
            at.compose(&up(6.0 * k as f64))
                .compose(&other)
                .compose(&rot_z_transform(off)),
        ],
    };
    assert!(half(0, 0.0).drive.misfit(&half(0, 0.0).frames).is_none());
    assert!(half(1, 0.0).drive.misfit(&half(1, 0.0).frames).is_none());
    let off = 0.05;
    let why = planets::between(&half(0, 0.0), &half(1, off)).expect("one part with two gears");
    assert!(why.contains("no turn of it fits both"), "{why}");
    let named = number_after(&why, "that of the other `gear_drive` by ").to_radians();
    assert!((named + off).abs() < 1e-6, "{why}");
    // Two gears that are not on one axis have nothing to agree on.
    let mut beside = half(1, 0.0);
    beside.frames[0] = Transform::translation(-50.2, 0.0, 6.0);
    assert!(planets::between(&half(0, 0.0), &beside).is_none());
}
