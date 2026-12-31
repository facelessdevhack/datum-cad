use super::super::flanks::Flanks;
use super::super::held::Hold;
use super::super::*;
use crate::gear::worm::Worm;
use crate::gear::AnyGear;
use std::f64::consts::{PI, TAU};

fn helical(teeth: u32, degrees: f64, module: f64, backlash: f64) -> AnyGear {
    AnyGear::Round(GearTeeth {
        module,
        teeth,
        pressure_angle: 20f64.to_radians(),
        width: 12.0,
        helix_angle: degrees.to_radians(),
        backlash,
        ring: false,
    })
}

/// A gear whose teeth have module 1 and 20° across them, with 0.05 mm less there.
fn alike(teeth: u32, degrees: f64) -> AnyGear {
    let slant = degrees.to_radians().cos();
    let AnyGear::Round(gear) = helical(teeth, degrees, 1.0 / slant, 0.05 / slant) else {
        unreachable!()
    };
    AnyGear::Round(GearTeeth {
        pressure_angle: (20f64.to_radians().tan() / slant).atan(),
        ..gear
    })
}

fn worm(starts: u32, degrees: f64) -> AnyGear {
    AnyGear::Worm(Worm {
        module: 1.0,
        starts,
        pressure_angle: 20f64.to_radians(),
        length: 24.0,
        lead_angle: degrees.to_radians(),
        backlash: 0.05,
    })
}

fn pair(gears: [AnyGear; 2]) -> GearDrive {
    let [first, second] = gears;
    GearDrive {
        gears: [
            Gear::new(ShapeId(0), ShapeId(0), first),
            Gear::new(ShapeId(1), ShapeId(1), second),
        ],
        span: Span::new(0, 0),
    }
}

fn turned(x: f64, y: f64, z: f64, angle: f64) -> Transform {
    Transform::rotation(x, y, z, angle).unwrap()
}

/// The first gear with the middle of its width at the origin, the second one `distance` along `+X`, its axis turned by
/// `shaft` (deg) about `+X` and itself by `turn` (rad) about its own; both turned from there with the space.
fn posed(of: &GearDrive, distance: f64, shaft: f64, turns: [f64; 2]) -> [Transform; 2] {
    let space = Transform::translation(3.0, -7.0, 11.0).compose(&turned(1.0, 2.0, -0.5, 0.7));
    let middle = |k: usize| Transform::translation(0.0, 0.0, -0.5 * of.gears[k].width);
    let spin = |k: usize| turned(0.0, 0.0, 1.0, turns[k]).compose(&middle(k));
    let second = Transform::translation(distance, 0.0, 0.0).compose(&turned(
        1.0,
        0.0,
        0.0,
        shaft.to_radians(),
    ));
    [
        space.compose(&spin(0)),
        space.compose(&second.compose(&spin(1))),
    ]
}

/// Half of the angle that a tooth takes at `radius`, by the definition of the involute.
fn half_tooth(gear: &Gear, radius: f64) -> f64 {
    let inv = |a: f64| a.tan() - a;
    let pitch = 0.5 * gear.module * f64::from(gear.teeth);
    let base = pitch * gear.pressure_angle.cos();
    let on_pitch = (0.5 * PI * gear.module - gear.backlash) / (2.0 * pitch);
    on_pitch + inv(gear.pressure_angle) - inv((base / radius.max(base)).acos())
}

/// By how much (rad) the second gear can turn on either way before a point of its flanks is in a tooth of the first one:
/// nothing but the points of both involute helicoids, close to each other.
fn free_turns(of: &GearDrive, frames: &[Transform; 2]) -> [f64; 2] {
    let [first, second] = &of.gears;
    let into = frames[0].inverse().compose(&frames[1]);
    let slope = |g: &Gear| g.helix_angle.tan() / g.pitch_radius();
    let radii = [first.radii(), second.radii()];
    let from = radii[1].dedendum.max(radii[1].base);
    let mut points = Vec::new();
    let steps = |lo: f64, hi: f64, step: f64| {
        let n = ((hi - lo) / step).ceil();
        (0..=n as usize).map(move |k| lo + (hi - lo) * k as f64 / n)
    };
    for z in steps(0.0, second.width, 0.06) {
        for r in steps(from, radii[1].addendum, 0.06) {
            for tooth in 0..second.teeth {
                for side in [-1.0, 1.0] {
                    let angle = TAU * f64::from(tooth) / f64::from(second.teeth)
                        + side * half_tooth(second, r)
                        + z * slope(second);
                    let seen = into.apply([r * angle.cos(), r * angle.sin(), z]);
                    if seen[0].hypot(seen[1]) < radii[0].addendum + 0.5 {
                        points.push((r, angle, z));
                    }
                }
            }
        }
    }
    let hits = |turn: f64| {
        points.iter().any(|&(r, angle, z)| {
            let a = angle + turn;
            let [x, y, h] = into.apply([r * a.cos(), r * a.sin(), z]);
            let radius = x.hypot(y);
            if radius > radii[0].addendum || !(0.0..=first.width).contains(&h) {
                return false;
            }
            let pitch = TAU / f64::from(first.teeth);
            let at = y.atan2(x) - h * slope(first);
            radius < radii[0].dedendum
                || (at - pitch * (at / pitch).round()).abs() < half_tooth(first, radius)
        })
    };
    assert!(!hits(0.0), "the pair is drawn tooth in tooth");
    [-1.0, 1.0].map(|way| {
        let (mut lo, mut hi) = (0.0, 0.5 * TAU / f64::from(second.teeth));
        for _ in 0..16 {
            let mid = 0.5 * (lo + hi);
            if hits(way * mid) {
                hi = mid;
            } else {
                lo = mid;
            }
        }
        lo
    })
}

fn crossing(of: &GearDrive, frames: &[Transform; 2]) -> super::Crossing {
    of.crossing(frames).expect("shafts that cross")
}

fn said(of: &GearDrive, frames: &[Transform; 2]) -> String {
    let (code, why) = of.misfit(frames).expect("a misfit");
    assert_eq!(code, "E0526", "{why}");
    why
}

fn number_after(says: &str, before: &str) -> f64 {
    let at = says
        .find(before)
        .unwrap_or_else(|| panic!("{before:?} is not in: {says}"));
    let rest = &says[at + before.len()..];
    let end = rest
        .find(|c: char| !(c.is_ascii_digit() || c == '.' || c == '-'))
        .unwrap_or(rest.len());
    rest[..end]
        .trim_end_matches('.')
        .parse()
        .unwrap_or_else(|_| panic!("no number after {before:?}: {says}"))
}

// Value: protects=play, phase and the repairing turn of gears on crossed shafts are those of their flanks; fails_when=the line of
// contact, the hand, the sign of the repair, the play of a longer distance or the numbers of a worm are wrong;
// why_new=crossed shafts are new; seam=none
#[test]
fn play_and_phase_are_those_of_the_flanks() {
    for (gears, shaft, farther) in [
        ([worm(1, 5.0), helical(40, 5.0, 1.0, 0.05)], 90.0, 0.0),
        ([worm(4, 20.0), helical(30, 20.0, 1.0, 0.05)], -90.0, 0.1),
        ([worm(2, -10.0), helical(30, -10.0, 1.0, 0.05)], 90.0, 0.0),
        // (The wheel named first, and shafts that do not stand square.)
        ([helical(30, 5.0, 1.0, 0.05), worm(1, 5.0)], 90.0, 0.05),
        ([alike(18, 45.0), alike(24, 45.0)], 90.0, 0.0),
        ([alike(18, 20.0), alike(24, 30.0)], -50.0, 0.1),
        ([alike(18, 20.0), alike(24, 30.0)], 130.0, 0.0),
        ([alike(18, -35.0), alike(24, 0.0)], 35.0, 0.0),
        ([alike(18, 50.0), alike(24, -20.0)], -30.0, 0.0),
    ] {
        let of = pair(gears);
        let distance = of.gears[0].pitch_radius() + of.gears[1].pitch_radius() + farther;
        let pitch = TAU / f64::from(of.gears[1].teeth);
        for own in [0.0, 0.4] {
            // To where they mesh, and from there a little to one side.
            let there = crossing(&of, &posed(&of, distance, shaft, [own, 0.0])).repair;
            assert!(there.abs() <= 0.5001 * pitch, "{there}");
            for beside in [0.0, 0.2] {
                let play = crossing(&of, &posed(&of, distance, shaft, [own, there])).play;
                let radius = 0.5
                    * f64::from(of.gears[1].teeth)
                    * of.gears[1].module
                    * of.gears[1].helix_angle.cos();
                let turn = there + beside * play / radius;
                let frames = posed(&of, distance, shaft, [own, turn]);
                let sits = crossing(&of, &frames);
                let [back, on] = free_turns(&of, &frames);
                let what = format!(
                    "{:?} at {shaft}°, {farther} farther, {own}, {beside}",
                    gears.map(|g| g.word())
                );
                let mm = |a: f64| a * radius;
                assert!(
                    (mm(back + on) - sits.play).abs() < 0.002,
                    "{what}: {} is told as {}",
                    mm(back + on),
                    sits.play
                );
                assert!(
                    (mm(on - back) / 2.0 - mm(sits.repair)).abs() < 0.002,
                    "{what}: {on} {back} {}",
                    sits.repair
                );
                assert!(
                    (mm(sits.repair).abs() - sits.phase.abs()).abs() < 1e-9,
                    "{what}"
                );
                assert_eq!(of.misfit(&frames), None, "{what}");
            }
        }
    }
}

// Value: protects=the play is the one that the kernel measures; fails_when=the backlash of a worm or a wheel is taken along the
// wrong way; why_new=crossed shafts are new; seam=none
// Expected: the gaps that the kernel measured between `worm` and `helical_gear`, 0.05 mm off each, half of the play on either
// side of a tooth, square to the flanks.
#[test]
fn half_of_the_play_is_the_gap_that_the_kernel_measures() {
    // (The flats of the wheel take from its teeth.)
    for (starts, lead, teeth, gap) in [
        (1, 5.0, 40, 0.0469),
        (2, 10.0, 30, 0.0465),
        (4, 20.0, 30, 0.0448),
        (6, 30.0, 30, 0.0414),
    ] {
        let of = pair([worm(starts, lead), helical(teeth, lead, 1.0, 0.05)]);
        let distance = of.gears[0].pitch_radius() + of.gears[1].pitch_radius();
        let sits = crossing(&of, &posed(&of, distance, 90.0, [0.0; 2]));
        let normal = (20f64.to_radians().tan() * f64::to_radians(lead).cos()).atan();
        let told = 0.5 * sits.play * normal.cos();
        assert!(
            (-1e-4..5e-4).contains(&(gap - told)),
            "lead {lead}°: {told}, measured {gap}"
        );
    }
}

// Value: protects=how many pairs of teeth touch at a time; fails_when=a base helix, a tip radius of a worm or the line's ends are
// wrong; why_new=crossed shafts are new; seam=none
// Expected: the books' formula for screw gears, worked out outside of datum (`book.py`).
#[test]
fn the_contact_ratio_is_the_one_of_the_books() {
    for (gears, shaft, ratio) in [
        ([alike(18, 45.0), alike(24, 45.0)], 90.0, 2.444421),
        ([alike(18, 20.0), alike(24, 30.0)], 130.0, 1.797666),
        ([worm(1, 5.0), helical(40, 5.0, 1.0, 0.05)], 90.0, 1.855402),
        (
            [worm(2, 10.0), helical(30, 10.0, 1.0, 0.05)],
            90.0,
            1.849733,
        ),
        (
            [worm(4, -20.0), helical(30, -20.0, 1.0, 0.05)],
            90.0,
            1.955260,
        ),
    ] {
        let of = pair(gears);
        let distance = of.gears[0].pitch_radius() + of.gears[1].pitch_radius();
        let told = crossing(&of, &posed(&of, distance, shaft, [0.0; 2])).contact_ratio;
        // (The tips of helical teeth are counted as far as every height has them: up to 0.0018 of their radius less.)
        assert!(
            (-0.05..1e-5).contains(&(told - ratio)),
            "{shaft}°: {told}, right is {ratio}"
        );
    }
}

// Value: protects=what crossed gears need is told with numbers that then mesh; fails_when=module or angle are compared as typed, or a
// hand, an angle, a distance or a face is not looked at; why_new=crossed shafts are new; seam=none
// Expected: 1 / cos 20° and 1 / cos 30° for a module of 1 across the teeth.
#[test]
fn what_keeps_crossed_gears_from_meshing_is_told_with_the_right_numbers() {
    let typed = pair([helical(18, 20.0, 1.0, 0.05), helical(24, 30.0, 1.0, 0.05)]);
    let why = said(&typed, &posed(&typed, 25.0, 130.0, [0.0; 2]));
    assert!(
        why.contains("1.064178") && why.contains("1.154701"),
        "{why}"
    );
    // As they are written there they are enough.
    let written = pair([(18, 20.0, 1.064178), (24, 30.0, 1.154701)].map(
        |(teeth, degrees, module)| {
            let AnyGear::Round(gear) = helical(teeth, degrees, module, 0.05) else {
                unreachable!()
            };
            let angle: f64 = if degrees == 20.0 {
                number_after(&why, "module 1.064178mm at ")
            } else {
                number_after(&why, "module 1.154701mm at ")
            };
            AnyGear::Round(GearTeeth {
                pressure_angle: angle.to_radians(),
                ..gear
            })
        },
    ));
    let distance = written.gears[0].pitch_radius() + written.gears[1].pitch_radius();
    let meshing = |of: &GearDrive, distance: f64, shaft: f64| {
        let turn = crossing(of, &posed(of, distance, shaft, [0.0; 2])).repair;
        posed(of, distance, shaft, [0.0, turn])
    };
    assert_eq!(written.misfit(&meshing(&written, distance, 130.0)), None);
    // The hand: at 50° the other way round only left-hand teeth go with each other.
    let why = said(&written, &posed(&written, distance, 50.0, [0.0; 2]));
    assert!(why.contains("80.0000°"), "{why}");

    let drive = pair([worm(1, 5.0), helical(40, 5.0, 1.0, 0.05)]);
    let distance = drive.gears[0].pitch_radius() + drive.gears[1].pitch_radius();
    let left = pair([worm(1, 5.0), helical(40, -5.0, 1.0, 0.05)]);
    let why = said(&left, &posed(&left, distance, 90.0, [0.0; 2]));
    assert!(
        (number_after(&why, "helix angle of ") - 5.0).abs() < 1e-9,
        "{why}"
    );
    let why = said(&drive, &posed(&drive, distance, 80.0, [0.0; 2]));
    assert!(why.contains("10.0000°"), "{why}");
    let why = said(&drive, &posed(&drive, distance, 0.0, [0.0; 2]));
    assert!(why.contains("parallel"), "{why}");
    let why = said(&drive, &posed(&drive, distance - 0.2, 90.0, [0.0; 2]));
    assert!(why.contains("pressed into each other"), "{why}");
    let why = said(&drive, &posed(&drive, distance + 0.6, 90.0, [0.0; 2]));
    assert!(why.contains("do not mesh"), "{why}");
    // The wheel beside the end of its worm, and far along its own axis.
    // (The heights that are told: 2.7358 and 0.2393 mm to both sides of where the shafts pass each other, by the books' line of
    // action worked out outside of datum (`book.py`), and a tenth of a module more.)
    for (which, by, at, far) in [
        ("first", [0.0, 0.0, 13.0], 12.0 + 13.0, 2.7358),
        ("second", [0.0, 7.0, 0.0], 6.0 + 7.0, 0.2393),
    ] {
        let mut frames = meshing(&drive, distance, 90.0);
        let space = frames[0].compose(&Transform::translation(0.0, 0.0, 12.0));
        let moved = space
            .compose(&Transform::translation(by[0], by[1], by[2]))
            .compose(&space.inverse());
        frames[1] = moved.compose(&frames[1]);
        let why = said(&drive, &frames);
        assert!(
            why.contains(&format!("{which} gear")) && why.contains("face"),
            "{why}"
        );
        let told = [
            number_after(&why, "at heights from "),
            number_after(&why, "mm to "),
        ];
        let far = far + 0.1 * 5f64.to_radians().cos();
        assert!((0.5 * (told[0] + told[1]) - at).abs() < 1e-3, "{why}");
        assert!(
            (0.5 * (told[1] - told[0]) - far).abs() < 0.03,
            "{far}: {why}"
        );
    }
    let (code, why) = drive
        .misfit(&posed(
            &drive,
            distance,
            90.0,
            [0.0, meshing_turn(&drive, distance) + PI / 40.0],
        ))
        .unwrap();
    assert_eq!(code, "E0527", "{why}");
}

fn meshing_turn(of: &GearDrive, distance: f64) -> f64 {
    crossing(of, &posed(of, distance, 90.0, [0.0; 2])).repair
}

// Value: protects=pairs that no shaft angle makes mesh are refused by name before they are placed; fails_when=a worm is taken
// for a round gear; why_new=worms in `gear_drive` are new; seam=none
#[test]
fn a_worm_turns_neither_a_worm_nor_a_ring_gear() {
    let AnyGear::Round(gear) = helical(40, 5.0, 1.0, 0.05) else {
        unreachable!()
    };
    let ring = AnyGear::Round(GearTeeth { ring: true, ..gear });
    let why = pair([worm(1, 5.0), worm(2, 5.0)]).unlike().unwrap();
    assert!(why.contains("two worms") || why.contains("both"), "{why}");
    let why = pair([ring, worm(1, 5.0)]).unlike().unwrap();
    assert!(why.contains("ring gear") && why.contains("worm"), "{why}");
    let why = pair([worm(1, 5.0), helical(40, 5.0, 1.5, 0.05)])
        .unlike()
        .unwrap();
    assert!(
        (number_after(&why, "second gear module ") - 1.0).abs() < 1e-9,
        "{why}"
    );
    assert_eq!(
        pair([worm(1, 5.0), helical(40, 5.0, 1.0, 0.0)]).unlike(),
        None
    );
    assert_eq!(pair([alike(18, 20.0), alike(24, 30.0)]).unlike(), None);
}

// Value: protects=the worm of the textbook turns its wheel the right way; fails_when=the sign or the starts are wrong;
// why_new=worms in `gear_drive` are new; seam=none
// Expected: the pose of the textbook (LANGUAGE.md), tried in the kernel: + starts / teeth for a right hand, - for a left one.
#[test]
fn a_worm_turns_its_wheel_by_starts_over_teeth() {
    for (starts, lead, teeth, sense) in [(1, 5.0, 40, 1), (4, 20.0, 30, 1), (2, -10.0, 30, -1)] {
        let of = pair([worm(starts, lead), helical(teeth, lead, 1.0, 0.05)]);
        let distance = of.gears[0].pitch_radius() + of.gears[1].pitch_radius();
        let frames = posed(&of, distance, 90.0, [0.0; 2]);
        let [own, wheel] = of.pitch(&frames).unwrap().senses(&frames);
        // z0 · s0 · turn0 = z1 · s1 · turn1
        assert_eq!(own * wheel, sense, "{lead}°");
        assert_eq!(
            of.gears.map(|g| g.count()),
            [f64::from(starts), f64::from(teeth)]
        );
    }
}

/// The flanks of a gear, there only between two heights and up to a radius.
fn kept(gear: &Gear, z: [f64; 2], tip: f64) -> Flanks {
    let mut flanks = Flanks::drawn(gear);
    for strip in flanks.kinds.iter_mut().flatten() {
        (strip.r[1], strip.z) = (strip.r[1].min(tip), vec![z]);
    }
    flanks
}

// Value: protects=a gear that slides needs its teeth where it slides to, and turns the other one by that; fails_when=a slide, its
// turn or the play of the shafts is left out; why_new=only pairs on parallel axes had this; seam=longest_gap_across,
// turned_by_slides, off_held_across
#[test]
fn a_worm_that_slides_needs_more_of_its_length() {
    let of = pair([worm(1, 5.0), helical(40, 5.0, 1.0, 0.05)]);
    let distance = 5.715026 + 20.0;
    let frames = posed(&of, distance, 90.0, [0.0, meshing_turn(&of, distance)]);
    let middle = 0.5 * of.gears[0].width;
    let still = [[0.0; 2]; 2];
    let gap = |half: f64, turn: Option<[f64; 2]>, slides: (f64, [[f64; 2]; 2])| {
        let short = kept(&of.gears[0], [middle - half, middle + half], 1e9);
        let whole = Flanks::drawn(&of.gears[1]);
        let found = of.longest_gap_across(&frames, [&short, &whole], turn, slides);
        found.expect("lines").is_some()
    };
    // By the books 1.4774 mm of it have to be there on either side (`tests/gear_worm_teeth.rs`), and where it slides so much more.
    let slid = [[-0.05, 0.05], [0.0; 2]];
    assert!(gap(1.46, None, (0.0, still)) && !gap(1.495, None, (0.0, still)));
    assert!(gap(1.51, None, (0.0, slid)) && !gap(1.545, None, (0.0, slid)));
    // On shafts at 90 degrees the worm slides along its wheel's plane as far as its shaft gets beside where it is drawn.
    assert!(gap(1.51, None, (0.05, still)));
    // Along its axis the worm moves its thread as a turn does: 2π for its lead of π mm. The wheel's teeth lie at 5 degrees.
    let by = |slides| of.turned_by_slides(&frames, slides).expect("lines");
    let wheel = 0.05 * 5.0_f64.to_radians().tan() / 20.0 * 40.0;
    assert!((by((0.0, slid)) - 0.1).abs() < 1e-6, "{}", by((0.0, slid)));
    let both = by((0.0, [[-0.05, 0.02], [0.0, 0.05]]));
    assert!(
        (both - 0.1 - wheel).abs() < 1e-6,
        "{both} for {}",
        0.1 + wheel
    );
    // Off by half of the play of 0.1 mm along the worm, 0.004 mm of run-out and some flats, and by the slides.
    let drawn = [0, 1].map(|k| Flanks::drawn(&of.gears[k]));
    let held = |slides| {
        of.off_held_across(&frames, [&drawn[0], &drawn[1]], None, slides)
            .expect("held")
    };
    let (least, more) = (held((0.0, still)), held((0.0, slid)));
    assert!(least > 0.1 && least < 0.13, "{least}");
    assert!((more - least - 0.1).abs() < 1e-6, "{more}");
    // Where teeth are missing it is not told how far the gears are off.
    let short = kept(&of.gears[0], [middle - 1.4, middle + 1.4], 1e9);
    assert_eq!(
        of.off_held_across(&frames, [&short, &drawn[1]], None, (0.0, still)),
        None
    );
}

// Value: protects=thin teeth may stand so close that tips come into roots; fails_when=that is not asked, or asked of tips that are
// turned off; why_new=only pairs on parallel axes had this; seam=hold_across; no_claim=what stands beside the drawn flanks
#[test]
fn tips_that_stand_in_the_roots_of_crossed_gears_are_refused() {
    let thin = AnyGear::Worm(Worm {
        backlash: 0.4,
        ..match worm(1, 5.0) {
            AnyGear::Worm(worm) => worm,
            AnyGear::Round(_) => unreachable!(),
        }
    });
    let of = pair([thin, helical(40, 5.0, 1.0, 0.4)]);
    let hold = |distance: f64, tip: f64| {
        let frames = posed(&of, distance, 90.0, [0.0, meshing_turn(&of, distance)]);
        let [a, b] = &of.gears;
        let worm = kept(a, [0.0, a.width], tip);
        of.hold_across(&frames, [&worm, &Flanks::drawn(b)], None)
    };
    // The tips end 1 module outside of the pitch circles, the roots lie 1.25 modules inside.
    let nominal = 5.715026 + 20.0;
    assert!(matches!(hold(nominal - 0.2, 1e9), Hold::Whole { .. }));
    match hold(nominal - 0.3, 1e9) {
        Hold::Blocked(why) => assert!(why.contains("0.0540mm in the roots"), "{why}"),
        other => panic!("{other:?}"),
    }
}

// Value: protects=a worm or a gear is turned on its shaft until it is past its mate, and not much farther; fails_when=the mate is
// taken to reach as far as its own faces do, at one angle of the shafts or for one of the two; why_new=the way out of a
// crossed pair; seam=the length of the way in `insertion/teeth.rs`
#[test]
fn how_far_a_mate_reaches_along_the_other_gear() {
    let pairs = [
        ([worm(1, 5.0), helical(40, 5.0, 1.0, 0.05)], 90.0),
        ([worm(1, 5.0), helical(40, 5.0, 1.0, 0.05)], 90.5),
        ([alike(18, 20.0), alike(24, 30.0)], -50.0),
        ([alike(18, -20.0), alike(24, -30.0)], 50.0),
        ([alike(18, 20.0), alike(24, 30.0)], 130.0),
        ([alike(18, 45.0), alike(24, 45.0)], 90.0),
    ];
    for (gears, shaft) in pairs {
        let of = pair(gears);
        let distance: f64 = of.gears.iter().map(|g| g.pitch_radius()).sum();
        let frames = posed(&of, distance + 0.1, shaft, [0.3, 1.1]);
        for own in [0, 1] {
            let mate = 1 - own;
            let into = frames[own].inverse().compose(&frames[mate]);
            let tips = of.gears.map(|g| g.radii().addendum);
            // The points of the cylinder round the mate's tips that lie in the endless one round those of `own`.
            let mut seen = [f64::INFINITY, f64::NEG_INFINITY];
            for (i, j, k) in (0..=200).flat_map(|i| {
                (0..720).flat_map(move |j| [1.0, 0.98, 0.96, 0.94, 0.92, 0.9].map(|k| (i, j, k)))
            }) {
                let angle = TAU * f64::from(j) / 720.0;
                let radius = tips[mate] * k;
                let high = of.gears[mate].width * f64::from(i) / 200.0;
                let [x, y, z] = into.apply([radius * angle.cos(), radius * angle.sin(), high]);
                if x.hypot(y) <= tips[own] {
                    seen = [seen[0].min(z), seen[1].max(z)];
                }
            }
            let told = of.mate_within(&frames, own).expect("shafts that cross");
            let more = [seen[0] - told[0], told[1] - seen[1]];
            let short = 0.12;
            assert!(
                more.iter()
                    .all(|m| *m > -1e-9
                        && *m < short + 0.35 * f64::from(u8::from(shaft != 90.0)) * 10.0),
                "{shaft}°, gear {own}: {told:?} for {seen:?}"
            );
        }
    }
}
