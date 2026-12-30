use super::*;
use crate::mechanism::rot_z_transform;
use std::f64::consts::PI;

fn pair(module: f64, angle: f64, teeth: [u32; 2]) -> GearDrive {
    let gear = |side: usize| Gear {
        shape: ShapeId(side),
        operand: ShapeId(side),
        module,
        pressure_angle: angle.to_radians(),
        teeth: teeth[side],
        width: [4.0, 6.0][side],
        backlash: 0.0,
    };
    GearDrive {
        gears: [gear(0), gear(1)],
        span: Span::new(0, 0),
    }
}

/// The profiles of two gears `distance` apart on X, each turned about its middle: do they overlap?
/// Nothing but the drawn outlines and a crossing test of their segments.
fn outlines_cross(of: &GearDrive, distance: f64, turns: [f64; 2]) -> bool {
    let outline = |side: usize| -> Vec<[f64; 2]> {
        let (s, c) = turns[side].sin_cos();
        let x = [0.0, distance][side];
        of.gears[side]
            .profile()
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
    for (teeth, over, first, thinner) in [
        ([20, 30], 0.10, 0.0, [0.0; 2]),
        ([20, 30], 0.30, 0.11, [0.0; 2]),
        ([17, 24], 0.20, 0.23, [0.0; 2]),
        ([40, 25], 0.05, -0.31, [0.0; 2]),
        ([20, 30], 0.0, 0.11, [0.1, 0.06]),
        ([17, 24], 0.15, 0.23, [0.0, 0.2]),
        // (Closer than the pitch circles, which only thinner teeth can be.)
        ([40, 25], -0.1, -0.31, [0.15, 0.1]),
    ] {
        let mut of = pair(1.0, 20.0, teeth);
        for (gear, thinner) in of.gears.iter_mut().zip(thinner) {
            gear.backlash = thinner;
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
            let working = distance * f64::from(teeth[1]) / f64::from(teeth[0] + teeth[1]);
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
        let got = of.contact_ratio(of.nominal_distance() + over);
        assert!(
            (got - expected).abs() < 2e-3,
            "{teeth:?} {over}: {got}, {expected}"
        );
    }
    // A gear of ten teeth has no flank below its base circle: less than the tangent form says.
    let small = pair(1.0, 20.0, [10, 20]);
    assert!(small.contact_ratio(small.nominal_distance()) < 1.45);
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
