use super::flanks::{Flank, Flanks, Strip};
use super::held::Hold;
use super::*;
use crate::gear::roll::Outline;
use crate::mechanism::rot_z_transform;
use std::f64::consts::{PI, TAU};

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
        worm: None,
        bevel: None,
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
    assert_eq!(said(&of, 20.99, 0.0), ("", String::new()));
    assert_eq!(said(&of, 20.8, 0.0), ("", String::new()));
    // Without play the teeth press where the axes run 0.004 mm farther apart.
    let (code, why) = said(&of, 21.0, 0.0);
    assert!(code == "E0526" && why.contains("0.004mm nearer"), "{why}");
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
    assert_eq!(said(&of, 20.9, PI / 18.0).0, "E0527");
}

/// What the gears say over ten degrees with their teeth as they are drawn.
fn whole(of: &GearDrive, distance: f64, turn: f64) -> Hold {
    let drawn = of.gears.map(|gear| Flanks::drawn(&gear));
    hold(
        of,
        &beside(distance, turn),
        [&drawn[0], &drawn[1]],
        Some([0.0, 0.17]),
    )
}

/// [`GearDrive::hold`] of gears whose tips are where their flanks end.
fn hold(
    of: &GearDrive,
    frames: &[Transform; 2],
    flanks: [&Flanks; 2],
    turn: Option<[f64; 2]>,
) -> Hold {
    let outlines = [0, 1].map(|k| {
        let ends = flanks[k].kinds.iter().flatten().map(|s| s.r);
        let tip = match of.gears[k].ring {
            true => ends.map(|r| r[0]).reduce(f64::min),
            false => ends.map(|r| r[1]).reduce(f64::max),
        };
        let drawn = Outline::drawn(&of.gears[k].form);
        tip.map_or(drawn.clone(), |tip| drawn.with_tips(tip))
    });
    of.hold(frames, flanks, [&outlines[0], &outlines[1]], turn)
}

fn blocked(of: &GearDrive, distance: f64, turn: f64) -> String {
    match whole(of, distance, turn) {
        Hold::Blocked(why) => why,
        other => panic!("{other:?}"),
    }
}

/// The number (mm) that `says` has after `before`.
fn mm_after(says: &str, before: &str) -> f64 {
    let rest = says.split(before).nth(1);
    let number = rest.and_then(|r| r.split("mm").next());
    let number = number.unwrap_or_else(|| panic!("{before:?} is not in {says}"));
    number.trim().parse().expect("a number")
}

/// The first gear thinned by `thinner` mm.
fn thin(mut of: GearDrive, thinner: f64) -> GearDrive {
    of.gears[0].form.backlash = thinner;
    of
}

/// The turn of the second gear that puts a gap (a space) of it on the first tooth of the first one.
fn across(of: &GearDrive) -> f64 {
    let second = &of.gears[1];
    if of.gears.iter().any(|g| g.ring) || second.teeth % 2 == 1 {
        0.0
    } else {
        PI / f64::from(second.teeth)
    }
}

/// [`whole`] at the distance of the pitch circles.
fn at_pitch(of: &GearDrive) -> Hold {
    whole(of, of.nominal_distance(), across(of))
}

// Value: protects=gears whose tips touch before their flanks when one pushes the other turn freely, and the report says by how
// much the driven one is ahead then; fails_when=the depth at one end of the play is taken for a jam; why_new=10 on 20 teeth were
// refused whatever their play; seam=GearDrive::hold
// Expected: the drawn gears in the kernel, one of them held: how far the other one turns until `intersect` has some volume, at
// places 0.01 of a tooth pitch apart (some 0.0005 mm later than they touch). (Exact involutes outside of datum have up to 0.0025 mm more, and lose them bit by bit.)
#[test]
fn tips_that_touch_before_the_flanks_leave_the_gears_free() {
    for (of, right) in [
        (pair(1.0, 20.0, [10, 20]), 0.0085),
        (pair(1.0, 20.0, [20, 10]), 0.0085),
        (pair(1.0, 20.0, [12, 60]), 0.0060),
        (pair(1.0, 20.0, [8, 30]), 0.0342),
        (pair(1.0, 20.0, [20, 20]), 0.0),
        (in_ring(1, 1.0, [12, 60]), 0.0244),
        (in_ring(1, 1.0, [20, 30]), 0.0023),
        (in_ring(0, 1.0, [40, 31]), 0.0),
        (in_ring(0, 1.0, [60, 51]), 0.0),
    ] {
        for thinner in [0.1, 0.3] {
            let of = thin(of.clone(), thinner);
            let teeth = of.gears.each_ref().map(|g| g.teeth);
            let got = at_pitch(&of);
            let Hold::Whole { early, .. } = got else {
                panic!("{teeth:?}, {thinner}: {got:?}");
            };
            assert!(
                (early - right).abs() < 8e-4,
                "{teeth:?}, {thinner}: {early}, right is {right}"
            );
        }
    }
}

// Value: protects=a gear in a ring with too few teeth more is refused whatever the play is, since a tip comes on the end of a
// tooth when the ring pushes; fails_when=the play in the middle alone is asked, or a step is taken for a slope; why_new=as
// above; seam=GearDrive::hold
// Expected: exact involutes outside of datum, the free turns at 2400 places of a pitch: they fall by so much between two of them.
// 52 in 60 fall by 0.0024 mm, which is let pass, and by 0.0062 mm with the axes 0.004 mm closer. In the kernel 32 in 40 lose
// 0.0097 mm on the first 0.003 mm that the teeth roll.
#[test]
fn tips_that_come_on_the_end_of_a_tooth_are_refused_whatever_the_play() {
    for (teeth, thinner, right) in [
        ([40, 32], 0.02, 0.0124),
        ([40, 32], 0.1, 0.0124),
        ([40, 32], 0.3, 0.0124),
        ([40, 33], 0.3, 0.0745),
        ([60, 52], 0.1, 0.0062),
    ] {
        let mut of = in_ring(0, 1.0, teeth);
        of.gears[1].form.backlash = thinner;
        let why = blocked(&of, of.nominal_distance(), 0.0);
        let off = mm_after(&why, "end on, ");
        assert!((off - right).abs() < 2e-3, "{teeth:?}, {thinner}: {why}");
        let free = format!("{} teeth on the second gear", teeth[0] - 9);
        assert!(why.contains("9 teeth more") && why.contains(&free), "{why}");
        assert!(!why.contains("`backlash` of"), "{why}");
    }
}

// Value: protects=each number that a message gives is enough by itself, and the play not much more than what is missing;
// fails_when=a number is not tried as the gears are; why_new=as above; seam=GearDrive::hold
// Expected: as above; the tips take 0.0085 mm (10 on 20), 0.0342 mm (8 on 30) and 0.0615 mm (10 in 40) from either side, and
// 0.002 mm of overlap are let pass, with 0.003 mm less play where the axes run 0.004 mm nearer.
#[test]
fn what_a_message_names_is_enough() {
    for (of, thinner, play) in [
        (pair(1.0, 20.0, [10, 20]), 0.005, Some([0.015, 0.03])),
        (pair(1.0, 20.0, [8, 30]), 0.04, Some([0.06, 0.075])),
        (in_ring(1, 1.0, [10, 40]), 0.1, Some([0.115, 0.135])),
        (in_ring(1, 1.0, [32, 40]), 0.1, None),
        (in_ring(1, 1.0, [33, 40]), 0.02, None),
    ] {
        let of = thin(of, thinner);
        let teeth = of.gears.each_ref().map(|g| g.teeth);
        let (distance, turn) = (of.nominal_distance(), across(&of));
        let why = blocked(&of, distance, turn);
        let frees = |of: &GearDrive, distance: f64, what: &str| {
            let got = whole(of, distance, turn);
            assert!(
                matches!(got, Hold::Whole { .. }),
                "{teeth:?} {what}: {got:?}\n{why}"
            );
        };
        assert_eq!(why.contains("`backlash` of "), play.is_some(), "{why}");
        if let Some([least, most]) = play {
            let to = mm_after(&why, "`backlash` of ");
            assert!(least <= to && to <= most, "{teeth:?}: {why}");
            frees(&thin(of.clone(), to), distance, "backlash");
        }
        if why.contains("the axes ") {
            frees(&of, mm_after(&why, "the axes "), "distance");
        } else {
            assert!(play.is_none(), "{why}");
        }
        for (side, tips) in [
            (0, "tips of the first gear turned down to a radius of "),
            (1, "tips of the second gear turned down to a radius of "),
            (1, "tips of the second gear turned out to a radius of "),
        ] {
            if !why.contains(tips) {
                continue;
            }
            let mut flanks = of.gears.map(|gear| Flanks::drawn(&gear));
            let end = usize::from(!of.gears[side].ring);
            flanks[side].kinds[0][0].r[end] = mm_after(&why, tips);
            let got = hold(
                &of,
                &beside(distance, turn),
                [&flanks[0], &flanks[1]],
                Some([0.0, 0.17]),
            );
            assert!(
                matches!(got, Hold::Whole { .. }),
                "{teeth:?}: {got:?}\n{why}"
            );
        }
    }
    // 32 teeth in 40 are free with tips at 16.9 mm and not at 16.98 mm (rolled outside of datum).
    let why = blocked(&thin(in_ring(1, 1.0, [32, 40]), 0.1), 4.0, 0.0);
    let to = mm_after(&why, "first gear turned down to a radius of ");
    assert!((16.9..=16.97).contains(&to), "{why}");
}

// Value: protects=two gears that a pivot beside its axis brings into each other's roots in a turn are refused; fails_when=roots
// and tips are asked only where the axes are drawn; why_new=found by a second reader; seam=GearDrive::hold
// Expected by hand: tips at 11 mm, roots of 20 teeth at 8.75 and of 30 at 13.75: 24.7505 leaves 0.0005 mm, 0.004 mm nearer they
// stand 0.0035 mm in the root. 20 on 20 at 19.7491: 0.0009 mm, then 0.0049 mm in.
#[test]
fn the_roots_are_asked_where_the_axes_can_come_to() {
    for (teeth, thinner, distance, turn) in [
        ([20, 30], 0.13, 24.7505, PI + PI / 30.0),
        ([20, 20], 0.2, 19.7491, PI + PI / 20.0),
    ] {
        let mut of = pair(1.0, 20.0, teeth);
        for gear in &mut of.gears {
            gear.form.backlash = thinner;
        }
        assert!(of.misfit(&beside(distance, turn)).is_none());
        let why = blocked(&of, distance, turn);
        assert!(
            why.contains("in the roots") && why.contains("0.004mm nearer"),
            "{why}"
        );
        assert!(matches!(
            whole(&of, distance + 0.006, turn),
            Hold::Whole { .. }
        ));
    }
}

// Value: protects=gears whose flanks have no line on which they could touch are refused; fails_when=the angle that such a
// distance has no more is taken for 0; why_new=found by a second reader; seam=misfit
// Expected by hand: the base radii differ by 4 cos 20 = 3.7588 mm, and by 10 cos 14.5 = 9.6815 mm.
#[test]
fn a_gear_nearer_to_the_axis_of_its_ring_than_the_base_circles_allow_is_refused() {
    let thin = |mut of: GearDrive, by: f64| {
        for gear in &mut of.gears {
            gear.form.backlash = by;
        }
        of
    };
    let steep = thin(in_ring(0, 1.0, [40, 32]), 0.5);
    let mut flat = thin(in_ring(0, 1.0, [40, 20]), 0.05);
    for gear in &mut flat.gears {
        gear.form.pressure_angle = 14.5f64.to_radians();
    }
    // (The last one is there only when the axes run 0.004 mm closer.)
    for (of, distance, base) in [
        (&steep, 3.7, "3.7588mm"),
        (&flat, 9.65, "9.6815mm"),
        (&steep, 3.762, "3.7588mm"),
    ] {
        let (code, why) = said(of, distance, 0.0);
        assert!(
            code == "E0526" && why.contains("base circles") && why.contains(base),
            "{distance}: {code} {why}"
        );
    }
    assert!(!said(&steep, 3.77, 0.0).1.contains("base circles"));
}

#[test]
fn helical_teeth_that_do_not_reach_each_other_have_no_contact_ratio() {
    // Tips of 11 and 16 mm, 27.1 mm apart.
    let of = helical(pair(1.0, 20.0, [20, 30]), [30.0, -30.0]);
    assert_eq!(of.contact_ratio(27.1, 8.0), 0.0);
    assert!(of.contact_ratio(25.1, 8.0) > 2.0);
}

/// The drawn flanks of a gear with some of them changed: `(tooth, side)` and what is left there.
fn changed(gear: &Gear, teeth: &[(usize, usize)], left: Flank) -> Flanks {
    let mut flanks = Flanks::drawn(gear);
    flanks.kinds.push(left);
    for (tooth, side) in teeth {
        flanks.of[*tooth][*side] = 1;
    }
    flanks
}

/// How far (rad) the second gear turns, one way and the other, before the drawn outlines touch.
fn free_turns(of: &GearDrive, distance: f64, turn: f64) -> [f64; 2] {
    [1.0, -1.0].map(|way| {
        let (mut lo, mut hi) = (0.0, PI / f64::from(of.gears[1].teeth));
        for _ in 0..40 {
            let mid = 0.5 * (lo + hi);
            match outlines_cross(of, distance, [0.0, turn + way * mid]) {
                true => hi = mid,
                false => lo = mid,
            }
        }
        lo
    })
}

// Value: protects=with much play the teeth on both sides of a gap are the ones that are asked for; fails_when=the next
// tooth is the one that is nearest; why_new=found by a second reader; seam=GearDrive::line
// Expected: 40 teeth, 9 degrees a tooth: turned by 186.8 degrees the teeth 0 and 39 of the second gear stand 6.8 degrees
// past and 2.2 before the line between the axes, on both sides of the tooth of the first gear that points along it. In a
// ring of 80 that tooth (its 20th) stands in the space on the ring's -X, the 40th, and meets both sides of it.
#[test]
fn much_play_does_not_change_the_teeth_that_meet() {
    let thin = |mut of: GearDrive| {
        for gear in &mut of.gears {
            gear.form.backlash = 0.7;
        }
        of
    };
    let beside_it = thin(pair(1.0, 20.0, [40, 40]));
    let in_it = thin(in_ring(1, 1.0, [40, 80]));
    for (of, distance, turn, mirrored, needed) in [
        (
            &beside_it,
            40.4,
            186.8,
            173.2,
            [[(0, 0), (0, 1)], [(39, 0), (39, 1)]],
        ),
        (&in_it, 19.6, 1.1, -1.1, [[(40, 0); 2], [(40, 1); 2]]),
    ] {
        // (Turned down so far that the pairs of teeth take over from each other with little to spare.)
        let short = |by: f64| {
            let mut first = Flanks::drawn(&of.gears[0]);
            first.kinds[0][0].r[1] -= by;
            first
        };
        let at = |turn: f64| beside(distance, turn.to_radians());
        let whole = Flanks::drawn(&of.gears[1]);
        let holds_by = |by: f64| {
            let got = hold(of, &at(turn), [&short(by), &whole], None);
            matches!(got, Hold::Whole { .. })
        };
        let by = (0..200)
            .map(|k| 0.01 * f64::from(k))
            .take_while(|by| holds_by(*by))
            .last();
        let first = short(by.expect("whole gears hold"));
        let way = Some([-0.5f64.to_radians(), 0.5f64.to_radians()]);
        for (turn, mirrored) in [(turn, false), (mirrored, true)] {
            assert!(of.misfit(&at(turn)).is_none());
            let holds = |gone: &[(usize, usize)]| {
                let second = changed(&of.gears[1], gone, Flank::new());
                !matches!(hold(of, &at(turn), [&first, &second], way), Hold::Gap(_))
            };
            for gone in needed {
                // (Turned the other way round the teeth are counted the other way round, too.)
                let teeth = of.gears[1].teeth as usize;
                let gone = gone.map(|(tooth, side)| match mirrored {
                    true => ((teeth - tooth) % teeth, 1 - side),
                    false => (tooth, side),
                });
                assert!(!holds(&gone), "{gone:?} turned by {turn}");
            }
            assert!(holds(&[(20, 0), (20, 1)]), "turned by {turn}");
        }
    }
}

// Value: protects=the way of a range goes on by the play that is there on that side; fails_when=half of the play is taken
// for either side; why_new=found by a second reader; seam=GearDrive::held
// Expected: from a second reader. Off by 0.12 mm one flank is 0.241 mm away and the other one 0.016 mm (of 0.274 mm of play). Tooth 19 with its
// flank down to 9.8951 mm lets go 1.815 mm along the line, and 10 degrees are 1.640 mm.
#[test]
fn a_range_goes_on_by_the_play_on_that_side() {
    let mut of = pair(1.0, 20.0, [20, 20]);
    of.gears[0].form.backlash = 0.1;
    of.gears[1].form.backlash = 0.1;
    let middle = PI + PI / 20.0;
    let mut seen = Vec::new();
    for off in [0.12, -0.12] {
        let turn = middle + off / 10.05;
        let [ahead, _] = free_turns(&of, 20.1, turn).map(|t| t * 10.0 * 20f64.to_radians().cos());
        let whole = Flanks::drawn(&of.gears[0]).kinds[0][0].clone();
        let left = vec![Strip {
            r: [whole.r[0], 9.8951],
            ..whole
        }];
        let first = changed(&of.gears[0], &[(19, 0)], left);
        let second = Flanks::drawn(&of.gears[1]);
        let ten = Some([0.0, 10f64.to_radians()]);
        let got = hold(&of, &beside(20.1, turn), [&first, &second], ten);
        // (Where it has let go the edge of its flank pushes on, and the gear lags.)
        let Hold::Whole { lag, .. } = got else {
            panic!("{got:?}");
        };
        seen.push((ahead, lag > 0.0));
    }
    seen.sort_by(|a, b| a.0.total_cmp(&b.0));
    let [(near, short), (far, long)] = seen[..] else {
        panic!("{seen:?}");
    };
    assert!(
        (near - 0.016).abs() < 0.004 && (far - 0.241).abs() < 0.004,
        "{seen:?}"
    );
    assert!(!short && long, "{seen:?}");
}

// Value: protects=roots, width and the mean ratio are those of the finished gears; fails_when=the drawn blank is asked, or a
// pair that touches nowhere is left out of the mean; why_new=found by a second reader; seam=GearDrive::hold
#[test]
fn a_finished_gear_is_judged_as_it_is_left() {
    // Tips turned down to 10.85 mm leave 0.10 mm to the roots at 19.7 mm, those of 11 mm stand 0.05 mm in them.
    let mut of = pair(1.0, 20.0, [20, 20]);
    of.gears[0].form.backlash = 0.2;
    of.gears[1].form.backlash = 0.2;
    let turn = PI + PI / 20.0;
    assert!(of.misfit(&beside(19.7, turn)).is_none());
    let why = blocked(&of, 19.7, turn);
    assert!(why.contains("0.0500mm in the roots"), "{why}");
    let all = |gear: &Gear, r: Option<f64>, z: [f64; 2]| {
        let mut flanks = Flanks::drawn(gear);
        let strip = &mut flanks.kinds[0][0];
        *strip = Strip {
            r: [strip.r[0], r.unwrap_or(strip.r[1])],
            z: vec![z],
        };
        flanks
    };
    let way = Some([0.0, 0.3]);
    let [a, b] = of.gears.map(|g| all(&g, Some(10.85), [0.0, 4.0]));
    let got = hold(&of, &beside(19.7, turn), [&a, &b], way);
    let Hold::Whole { ratio, .. } = got else {
        panic!("{got:?}");
    };
    assert!((ratio - 1.674).abs() < 0.01, "{ratio}");

    // Faced down to 0.8 mm it is a gear 0.8 mm wide. One without any flank is none.
    let of = pair(1.0, 20.0, [20, 20]);
    let second = Flanks::drawn(&of.gears[1]);
    let narrow = all(&of.gears[0], None, [0.0, 0.8]);
    let got = hold(&of, &beside(20.1, turn), [&narrow, &second], way);
    assert!(matches!(got, Hold::Whole { .. }), "{got:?}");
    let mut bare = Flanks::drawn(&of.gears[0]);
    bare.kinds[0].clear();
    let got = hold(&of, &beside(20.1, turn), [&bare, &second], way);
    assert!(matches!(got, Hold::Gap(_)), "{got:?}");

    // Every other tooth taken out of 40 at 14.5 degrees: what was 2.052 pairs is 1.026 in the mean.
    let of = pair(0.5, 14.5, [40, 40]);
    let turn = PI + PI / 40.0;
    let others: Vec<_> = (0..20).flat_map(|k| [(2 * k, 0), (2 * k, 1)]).collect();
    let first = changed(&of.gears[0], &others, Flank::new());
    let second = Flanks::drawn(&of.gears[1]);
    let got = hold(&of, &beside(20.0, turn), [&first, &second], None);
    let Hold::Whole { ratio, .. } = got else {
        panic!("{got:?}");
    };
    assert!((ratio - 1.026).abs() < 0.01, "{ratio}");
    // One tooth of the 40 taken out, wherever it is counted from: 39/40 of 2.052 pairs.
    for gone in [0, 19, 20, 21] {
        let first = changed(&of.gears[0], &[(gone, 0), (gone, 1)], Flank::new());
        let got = hold(&of, &beside(20.0, turn), [&first, &second], None);
        let Hold::Whole { ratio, .. } = got else {
            panic!("{gone}: {got:?}");
        };
        assert!((ratio - 2.0007).abs() < 0.005, "{gone}: {ratio}");
    }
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
    assert_eq!(planet_at(0.0, 0.0, gap, 0.005), None);
    for past in [2.0, -3.0, 6.0] {
        let why = planet_at(0.0, 0.0, gap + turn(past), 0.005).expect("no place for it");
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
            let why = planet_at(turn(place), 0.05, gap + turn(past), 0.005);
            let named = why.map_or(0.0, |why| number_after(&why, "Turn the part by "));
            assert_eq!(
                planet_at(turn(place), 0.05 + turn(named), gap + turn(past), 0.005),
                None,
                "{place}"
            );
        }
    }
    // 0.1 degrees of the sun are 0.021 mm on its pitch circle: too much with 0.005 mm of play, not with 0.06 mm.
    let why = planet_at(0.0, 0.0, gap + turn(0.1), 0.005).expect("no play");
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

/// How far two gears may be off their equation (deg of the second one) by [`GearDrive::off_held`], with their axes up to
/// `aside` mm from where they are drawn and the second one from `slid[0]` to `slid[1]` mm higher.
fn off_by(of: &GearDrive, frames: &[Transform; 2], aside: f64, slid: [f64; 2]) -> Option<f64> {
    let whole = of.gears.map(|g| Flanks::drawn(&g));
    let off = of.off_held(
        frames,
        [&whole[0], &whole[1]],
        [-0.5, 0.5],
        (aside, slid),
        slid,
    );
    Some((off? / f64::from(of.gears[1].teeth)).to_degrees())
}

// Value: protects=how far a gear can turn while its mate stands still, wherever the pins let both be, is never told too
// small; fails_when=the play, a move to the side, one along the line of contact or the stretch where no flanks touch is
// left out; why_new=the angles at which a part is held rest on it; seam=none
#[test]
fn a_gear_is_never_farther_off_than_is_told() {
    // Nothing but the drawn outlines: with the axis of the second gear moved by up to `aside`, whatever the first gear's
    // angle, the second one runs into it before it is off by what is told, either way.
    let ring = in_ring(0, 1.0, [60, 24]);
    for (of, distance, aside) in [
        (pair(1.0, 20.0, [24, 18]), 21.1, 0.0),
        (pair(1.0, 20.0, [24, 18]), 21.1, 0.3),
        (pair(1.0, 20.0, [24, 18]), 21.1, 0.7),
        (ring.clone(), 17.9, 0.0),
        (ring, 17.9, 0.3),
    ] {
        let teeth = of.gears.each_ref().map(|g| g.count());
        // A tooth of the first gear on +X, a gap of the second one (in a ring: a space and a tooth).
        let drawn = if of.gears[0].ring {
            0.0
        } else {
            PI / teeth[1] + PI
        };
        let frames = [
            Transform::IDENTITY,
            Transform {
                trans: [distance, 0.0, 0.0],
                ..rot_z_transform(drawn)
            },
        ];
        assert!(of.geometry(&frames).phase.abs() < 1e-9);
        let told = off_by(&of, &frames, aside, [0.0; 2]).expect("teeth that hold");
        let mut most: f64 = 0.0;
        for (step, way) in (0..12).flat_map(|k| (0..8).map(move |w| (k, w))) {
            let turn = f64::from(step) / 12.0 * TAU / teeth[0];
            let to = f64::from(way) * PI / 4.0;
            let (x, y) = (distance + aside * to.cos(), aside * to.sin());
            // (Seen from a frame that turns with the line of centres.)
            let (far, seen) = (x.hypot(y), y.atan2(x));
            let runs = |off: f64| {
                let second = drawn - turn * teeth[0] / teeth[1] + off.to_radians();
                outlines_cross(&of, far, [turn - seen, second - seen])
            };
            assert!(
                runs(told) && runs(-told),
                "{told} at {step}, {way}, {aside}"
            );
            let free = (0..60)
                .map(|k| f64::from(k) / 60.0 * told)
                .filter(|off| !runs(*off));
            most = free.fold(most, f64::max);
        }
        assert!(most > 0.45 * told, "{most} of {told} at {aside}");
    }
}

// Value: protects=teeth hold each other only as far as they reach over each other wherever both gears slide, and helical
// ones turn on the way; fails_when=the faces are taken as drawn, one end of the way or the side of a gear upside down is
// mixed up; why_new=gears lift on their pins; seam=none
#[test]
fn teeth_hold_as_long_as_they_reach_over_each_other() {
    // Faces of 4 mm and 6 mm, both from 0 up: 3.5 mm higher or 5.5 mm lower the second one still shares 0.5 mm with the
    // first.
    let of = pair(1.0, 20.0, [24, 18]);
    let level = |of: &GearDrive, over: bool, up: f64| {
        let turn = rot_z_transform(PI / 18.0);
        let mut second = Transform {
            trans: [21.1, 0.0, up],
            ..turn
        };
        if over {
            // Turned over about its own X, its frame at the upper face.
            let head = Transform {
                rot: [[1.0, 0.0, 0.0], [0.0, -1.0, 0.0], [0.0, 0.0, -1.0]],
                trans: [0.0; 3],
            };
            second.rot = turn.compose(&head).rot;
            second.trans[2] = 6.0 + up;
        }
        let frames = [Transform::IDENTITY, second];
        assert!(of.geometry(&frames).phase.abs() < 1e-9);
        frames
    };
    for over in [false, true] {
        let holds = |slid: [f64; 2]| off_by(&of, &level(&of, over, 0.0), 0.0, slid).is_some();
        for (slid, held) in [
            ([0.0, 3.4], true),
            ([0.0, 3.6], false),
            ([-5.4, 0.0], true),
            ([-5.6, 0.0], false),
            // One height has to be there for both ends.
            ([-3.0, 3.0], false),
            ([-2.0, 3.4], true),
        ] {
            assert_eq!(holds(slid), held, "{slid:?}, upside down: {over}");
        }
    }
    // By hand: a helix of 20 deg turns a gear by tan 20 / 9 rad for each mm.
    let twisted = helical(of.clone(), [20.0, -20.0]);
    let at = |slid: f64| off_by(&twisted, &level(&of, false, 0.0), 0.0, [0.0, slid]);
    let more = at(1.0).expect("held") - at(0.0).expect("held");
    let by_hand = (20f64.to_radians().tan() / 9.0).to_degrees();
    assert!((more / by_hand - 1.0).abs() < 1e-6, "{more}, {by_hand}");
}

/// The drawn flanks of the gears of `of` with their tips turned to the radii `tips` (mm).
fn turned_to(of: &GearDrive, tips: [f64; 2]) -> [Flanks; 2] {
    [0, 1].map(|k| {
        let gear = &of.gears[k];
        let mut flanks = Flanks::drawn(gear);
        flanks.kinds[0][0].r[usize::from(!gear.ring)] = tips[k];
        flanks
    })
}

// Value: protects=low tips pass where their edges push on with little lag, which is told as the outlines have it, and are
// refused where it is more than 0.02 modules; fails_when=a contact ratio of 1 is asked for, the edge is put on the wrong
// flank or its lag is worked out wrong; why_new=a drive that works was refused; seam=GearDrive::hold
// Expected: `lag.py`, by trying: the pushing flank as 6000 points, tip land and root with it, against the outline of the
// mate, at 2000 places of a tooth pitch; with the axes 0.004 mm farther (in a ring closer), where it is most.
#[test]
fn where_no_flanks_touch_the_edges_of_the_tips_push_on() {
    let beside_it = |teeth| pair(1.0, 20.0, teeth);
    let ring = in_ring(1, 1.0, [18, 60]);
    let ring_first = in_ring(0, 1.0, [60, 18]);
    for (of, distance, tips, lag) in [
        (beside_it([20, 20]), 20.1, [10.55, 10.55], Some(0.00598)),
        (beside_it([20, 20]), 20.1, [10.5, 10.5], Some(0.01211)),
        (beside_it([20, 20]), 20.1, [10.4, 10.4], None),
        (beside_it([20, 20]), 20.1, [10.1, 11.0], Some(0.01011)),
        (beside_it([24, 18]), 21.1, [12.5, 9.5], Some(0.01125)),
        (beside_it([24, 18]), 21.1, [12.4, 9.4], None),
        (beside_it([12, 60]), 36.05, [6.5, 30.5], Some(0.00731)),
        (beside_it([60, 12]), 36.05, [30.5, 6.5], Some(0.0073)),
        (beside_it([12, 60]), 36.05, [6.4, 30.4], None),
        (beside_it([10, 20]), 15.1, [5.6, 10.6], Some(0.01067)),
        (beside_it([10, 20]), 15.1, [5.5, 10.6], None),
        (ring.clone(), 20.9, [9.4, 29.7], Some(0.00864)),
        (ring.clone(), 20.9, [9.3, 29.7], Some(0.01192)),
        (ring_first, 20.9, [29.7, 9.3], Some(0.01192)),
        (ring, 20.9, [9.2, 29.8], None),
    ] {
        // Large teeth lag as much more.
        for module in [1.0, 5.0] {
            let mut of = of.clone();
            (of.gears.iter_mut()).for_each(|g| g.form.module = module);
            let flanks = turned_to(&of, tips.map(|r| r * module));
            let turn = across(&of);
            // (The run-out is 0.004 mm, whatever the module: a fifth of it in modules changes the lag by up to 0.0005.)
            let near = if module == 1.0 { 0.0001 } else { 0.0006 };
            let frames = beside(distance * module, turn);
            let got = hold(&of, &frames, [&flanks[0], &flanks[1]], Some([0.0, 0.5]));
            let teeth = of.gears.map(|g| g.teeth);
            match (lag, got) {
                (
                    Some(lag),
                    Hold::Whole {
                        ratio, lag: got, ..
                    },
                ) => {
                    assert!(ratio < 1.0, "{teeth:?} {tips:?}: {ratio}");
                    let got = got / module;
                    assert!(
                        (got - lag).abs() < near,
                        "{teeth:?} {tips:?}: {got}, not {lag}"
                    );
                }
                (None, Hold::Gap(_)) => {}
                (_, got) => panic!("{teeth:?} {tips:?} with module {module}: {got:?}"),
            }
        }
    }
    // Whole teeth never let go.
    let of = beside_it([20, 20]);
    let got = whole(&of, 20.1, across(&of));
    assert!(matches!(got, Hold::Whole { lag: 0.0, .. }), "{got:?}");
}

// Value: protects=an edge pushes on up to the NEXT pair of teeth only, so a missing tooth stays a gap however little the gear
// lags over it; fails_when=only the lag is asked; why_new=one tooth of 60 on 60 gone lets the gear lag by 0.0053 mm only, less
// than tips that are low by design; seam=GearDrive::hold
// Expected: `lag.py`: 0.0053 modules without tooth 0 of 60, 0.0039 and 0.0193 with it 0.8 and 1 mm lower (20 teeth).
#[test]
fn a_missing_tooth_is_a_gap_however_little_the_gear_lags() {
    let way = Some([-0.2, 0.2]);
    let with_first = |of: &GearDrive, distance: f64, left: Flank| {
        let first = changed(&of.gears[0], &[(0, 0), (0, 1)], left);
        let second = Flanks::drawn(&of.gears[1]);
        hold(of, &beside(distance, across(of)), [&first, &second], way)
    };
    let many = pair(1.0, 20.0, [60, 60]);
    let got = with_first(&many, 60.1, Flank::new());
    assert!(matches!(got, Hold::Gap(_)), "{got:?}");
    // 0.2 mm of its width is not a tooth either: there are neighbours for that much only.
    let strip = |of: &GearDrive, tip: f64, z: [f64; 2]| {
        let r = of.gears[0].flank_reach();
        vec![Strip {
            r: [r[0], tip],
            z: vec![z],
        }]
    };
    let got = with_first(&many, 60.1, strip(&many, 31.0, [0.0, 0.2]));
    assert!(matches!(got, Hold::Gap(_)), "{got:?}");
    let few = pair(1.0, 20.0, [20, 20]);
    for (tip, lag) in [(10.2, 0.00389), (10.0, 0.01925)] {
        let got = with_first(&few, 20.1, strip(&few, tip, [0.0, 4.0]));
        let Hold::Whole { lag: got, .. } = got else {
            panic!("{tip}: {got:?}");
        };
        assert!((got - lag).abs() < 0.0001, "{tip}: {got}, not {lag}");
    }
    // Two strips of a flank, one above the other, push on over the same width, not over twice of it.
    let halves = |tip: f64, z: [f64; 2]| {
        let r = few.gears[0].flank_reach();
        let strip = |r: [f64; 2]| Strip { r, z: vec![z] };
        vec![strip([r[0], tip - 0.05]), strip([tip - 0.05, tip])]
    };
    let got = with_first(&few, 20.1, halves(10.2, [0.0, 0.7]));
    assert!(matches!(got, Hold::Gap(_)), "{got:?}");
}

// Value: protects=teeth that leave a stretch without contact let a gear lag by that stretch, and long ones free it;
// fails_when=the stretch is not added, or a pair that may slip a tooth still holds; why_new=tips are turned off and gears
// lift; seam=none
#[test]
fn a_gear_lags_by_the_stretch_without_contact() {
    // By hand: 24 on 18 teeth of module 1 at 21.1 mm, cos a' = 21 cos 20 / 21.1; with the tips at so many mm the flanks touch
    // over the two pieces of the line of contact, less 21.1 sin a', of a base pitch of pi cos 20.
    let of = pair(1.0, 20.0, [24, 18]);
    let frames = beside(21.1, PI / 18.0);
    let cos = 20f64.to_radians().cos();
    let line = 21.1 * (21.0 * cos / 21.1).acos().sin();
    let lags = |tips: [f64; 2]| {
        let turned = [0, 1].map(|k| {
            let gear = &of.gears[k];
            let mut flanks = Flanks::drawn(gear);
            flanks.kinds[0][0].r[1] = tips[k];
            flanks
        });
        let off = of.off_held(
            &frames,
            [&turned[0], &turned[1]],
            [-0.5, 0.5],
            (0.0, [0.0; 2]),
            [0.0; 2],
        );
        off.map(|off| (off / 18.0).to_degrees())
    };
    let whole = lags([13.0, 10.0]).expect("whole teeth");
    // (12.5 and 9.5 mm: `lag.py`, 0.01089 mm, where the edges push on. Else the whole stretch.)
    for (tips, held, lag) in [
        ([12.5, 9.5], true, Some(0.01089)),
        ([12.4, 9.4], true, None),
        ([12.2, 9.2], false, None),
    ] {
        let reach = |k: usize| (tips[k] * tips[k] - [144.0, 81.0][k] * cos * cos).sqrt();
        let ratio = (reach(0) + reach(1) - line) / (PI * cos);
        assert!(ratio < 1.0 && (ratio > 0.55) == held, "{ratio} at {tips:?}");
        let more = lags(tips).map(|off| off - whole);
        assert_eq!(more.is_some(), held, "{more:?} at {tips:?}, {ratio}");
        if let Some(more) = more {
            // (On the pitch circle of the second gear, 21.1 / 42 of 18 mm.)
            let by_hand = lag.map_or((1.0 - ratio) * 20.0, |mm: f64| {
                (mm / (21.1 / 42.0 * 18.0)).to_degrees()
            });
            let near = if lag.is_some() { 1e-3 } else { 1e-6 };
            assert!(
                (more - by_hand).abs() < near,
                "{more} at {tips:?}, {ratio}, by hand {by_hand}"
            );
        }
    }
}
