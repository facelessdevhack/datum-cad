use super::super::flanks::Flanks;
use super::super::tips::{Body, Tips};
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
        lead_angle: degrees.to_radians(),
        ..Worm::of_starts(starts)
    })
}

impl Worm {
    fn of_starts(starts: u32) -> Worm {
        Worm {
            module: 1.0,
            starts,
            pressure_angle: 20f64.to_radians(),
            length: 24.0,
            lead_angle: 5f64.to_radians(),
            backlash: 0.05,
        }
    }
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

// Value: protects=a gear that slides needs its teeth where it slides to, at each place those that touch there, and turns the other
// one by that; fails_when=a slide, its turn or the play of the shafts is left out, or only what of the teeth all places have in
// common is asked; why_new=only pairs on parallel axes had this; seam=gap_across, turned_by_slides, off_held_across
#[test]
fn a_worm_that_slides_needs_its_teeth_at_each_place() {
    let of = pair([worm(1, 5.0), helical(40, 5.0, 1.0, 0.05)]);
    let distance = 5.715026 + 20.0;
    let frames = posed(&of, distance, 90.0, [0.0, meshing_turn(&of, distance)]);
    let middle = 0.5 * of.gears[0].width;
    let still = [[0.0; 2]; 2];
    let whole = Flanks::drawn(&of.gears[1]);
    let slips = |half: f64, turn: Option<[f64; 2]>, slides: (f64, [[f64; 2]; 2])| {
        let short = kept(&of.gears[0], [middle - half, middle + half], 1e9);
        of.gap_across(&frames, [&short, &whole], turn, slides)
            .expect("lines")
    };
    let gap = |half: f64, slides: (f64, [[f64; 2]; 2])| slips(half, None, slides).is_some();
    let slid = |by: f64| (0.0, [[-by, by], [0.0; 2]]);
    // By the books 1.4774 mm of it have to be there on either side (`tests/gear_worm_teeth.rs`): 2.7555 mm for one pitch, and
    // 0.0996 mm at either end. Moved a little, what goes on the one side comes on the other.
    assert!(gap(1.46, (0.0, still)) && !gap(1.495, (0.0, still)));
    assert!(gap(1.46, slid(0.05)) && !gap(1.495, slid(0.05)));
    // Along the worm the teeth touch up to 2.9212 mm and 2.5378 mm of the line beyond the pitch point, 2.7360 mm and 2.3768 mm of
    // the axis. With the worm's end past the nearer one what is left is `2.3768 + half - 0.0996 - by`.
    assert!(!gap(1.6, slid(1.10)) && gap(1.6, slid(1.14)));
    // It is told where: the way of the worm to either side.
    let at = slips(1.6, None, slid(2.0)).expect("a gap").at;
    assert!(
        at[0].abs() > 1.11 && at[0].abs() < 2.0 && at[1] == 0.0,
        "{at:?}"
    );
    // On shafts at 90 degrees the worm slides along its wheel's plane as far as its shaft gets beside where it is drawn, and as much
    // farther away the teeth reach less far into each other.
    assert!(gap(1.6, (0.05, slid(1.10).1)));
    // Along its axis the worm moves its thread as a turn does: 2π for its lead of π mm. The wheel's teeth lie at 5 degrees.
    let by = |slides| of.turned_by_slides(&frames, slides).expect("lines");
    let wheel = 0.05 * 5.0_f64.to_radians().tan() / 20.0 * 40.0;
    assert!((by(slid(0.05)) - 0.1).abs() < 1e-6, "{}", by(slid(0.05)));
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
    let (least, more) = (held((0.0, still)), held(slid(0.05)));
    assert!(least > 0.1 && least < 0.13, "{least}");
    assert!((more - least - 0.1).abs() < 1e-6, "{more}");
    // Where teeth are missing it is not told how far the gears are off.
    let short = kept(&of.gears[0], [middle - 1.4, middle + 1.4], 1e9);
    assert_eq!(
        of.off_held_across(&frames, [&short, &drawn[1]], None, (0.0, still)),
        None
    );
}

/// How far out the drawn gear goes at an angle (rad) from the middle of a tooth.
fn drawn_out(gear: &Gear, angle: f64) -> f64 {
    let radii = gear.radii();
    let (mut lo, mut hi) = (radii.dedendum, radii.addendum);
    if angle <= half_tooth(gear, hi) {
        return hi;
    }
    // (Inside of its base circle a tooth is as wide as there.)
    if angle > half_tooth(gear, lo) {
        return lo;
    }
    for _ in 0..40 {
        let r = 0.5 * (lo + hi);
        match half_tooth(gear, r) >= angle {
            true => lo = r,
            false => hi = r,
        }
    }
    hi
}

/// Whether the tips pass: the gears `distance` apart on shafts at 90 degrees, `tips` and `grounds` of their finished teeth by
/// tooth and height, and between which heights the first one has teeth.
struct Passes<'a> {
    of: GearDrive,
    distance: f64,
    turn: Option<[f64; 2]>,
    first: [f64; 2],
    tips: [&'a dyn Fn(f64) -> f64; 2],
    grounds: [&'a dyn Fn(usize) -> f64; 2],
}

impl Passes<'_> {
    fn told(&self) -> Tips {
        let turns = [0.0, meshing_turn(&self.of, self.distance)];
        let frames = posed(&self.of, self.distance, 90.0, turns);
        let steps = 60;
        let of = [0, 1].map(|k| {
            let gear = &self.of.gears[k];
            let (drawn, reach) = (gear.radii(), gear.flank_reach());
            let z = [self.first, [0.0, gear.width]][k];
            let tip = |h: f64| (self.tips[k])(h).min(drawn.addendum);
            // One strip for each radius that some height has.
            let part = (z[1] - z[0]) / f64::from(steps);
            let all = (0..steps).map(|n| [n, n + 1].map(|n| z[0] + part * f64::from(n)));
            let mut parts: Vec<(f64, [f64; 2])> =
                all.map(|h| (tip(0.5 * (h[0] + h[1])), h)).collect();
            parts.sort_by(|a, b| a.0.total_cmp(&b.0));
            let mut radii: Vec<f64> = parts.iter().map(|p| p.0).collect();
            radii.dedup();
            let mut flank = Vec::new();
            for (n, r) in radii.iter().enumerate() {
                let from = n.checked_sub(1).map_or(reach[0], |n| radii[n]);
                let z = parts.iter().filter(|p| p.0 >= *r).map(|p| p.1);
                flank.push(super::super::flanks::Strip {
                    r: [from, *r],
                    z: z.collect(),
                });
            }
            let flanks = Flanks {
                kinds: vec![flank],
                of: vec![[0, 0]; gear.teeth as usize],
            };
            let heights = self.of.body_heights(&frames, k);
            let known = std::cell::RefCell::new(std::collections::BTreeMap::new());
            let body = Body::told(gear, heights, |tooth, angle, h| {
                let angle = angle.abs();
                let out = *(known.borrow_mut().entry(angle.to_bits()))
                    .or_insert_with(|| drawn_out(gear, angle));
                match (z[0]..=z[1]).contains(&h) {
                    true => out.min(tip(h)).max((self.grounds[k])(tooth)),
                    false => 0.0,
                }
            });
            (flanks, body)
        });
        let (flanks, bodies) = ([&of[0].0, &of[1].0], [&of[0].1, &of[1].1]);
        self.of
            .tips_across(&frames, (flanks, bodies), self.turn, 0.0)
            .expect("a line")
    }

    fn early(&self) -> f64 {
        match self.told() {
            Tips::Free { early } => early,
            other => panic!("{other:?}"),
        }
    }
}

fn wheel(teeth: u32) -> Passes<'static> {
    Passes {
        of: pair([worm(1, 5.0), helical(teeth, 5.0, 1.0, 0.05)]),
        distance: 5.715026 + 0.5 * f64::from(teeth),
        turn: None,
        first: [0.0, 24.0],
        tips: [&|_| 1e9; 2],
        grounds: [&|_| 0.0; 2],
    }
}

// Value: protects=tips that come to what lies between the roots of a gear and the beginning of its flanks pass there or do not;
// fails_when=only the radius of the roots is asked, or the play is not; why_new=found by a second reader (a wheel of 8 teeth passed);
// seam=tips_across. Expected: the free turns of a wheel on its worm from the points of both exact surfaces (Python, nothing of datum):
// with 40 teeth all of the play is free at every turn, with 12 and 10 teeth its ends move by 0.0127 mm and 0.0290 mm along the
// pitch circle, with 8 teeth nothing is free at some turns.
#[test]
fn tips_take_as_much_of_the_play_as_the_exact_surfaces_say() {
    assert_eq!(wheel(40).early(), 0.0);
    for (teeth, early) in [(12, 0.0127), (10, 0.0290)] {
        let found = wheel(teeth).early();
        assert!((found - early).abs() < 0.0035, "{teeth} teeth: {found}");
    }
    let Tips::Blocked(stands) = wheel(8).told() else {
        panic!("{:?}", wheel(8).told());
    };
    // Inside of its flanks, which begin at 4 mm * cos 20 = 3.7588 mm, and outside of its roots.
    assert!(stands.near > 2.75 && stands.near < 3.7588, "{stands:?}");
    assert_eq!(stands.side, 0);
    // The drive passes as long as it does not come there.
    let pitch = TAU;
    let at = stands.turn.rem_euclid(pitch);
    let mut short = wheel(8);
    short.turn = Some([at + 1.0, at + 1.5]);
    assert!(
        matches!(short.told(), Tips::Free { .. }),
        "{:?}",
        short.told()
    );
    short.turn = Some([at - 0.2, at + 0.2]);
    assert!(matches!(short.told(), Tips::Blocked(_)));
}

// Value: protects=the ground between the teeth of the finished wheel counts, not that of the drawn one, and only between the teeth
// that the worm comes to; fails_when=the drawn root is asked, or the highest ground of all teeth; why_new=found by a second
// reader; seam=tips_across. By hand: the tips of the worm come to 10.715 - 6.715 = 4 mm from the axis of a wheel of 10 teeth.
#[test]
fn the_ground_of_the_finished_wheel_counts() {
    let filled = |ground: f64| {
        Passes {
            grounds: [&|_| 0.0, &move |_| ground],
            ..wheel(10)
        }
        .told()
    };
    assert!(matches!(filled(3.98), Tips::Free { .. }));
    let Tips::Blocked(stands) = filled(4.15) else {
        panic!("{:?}", filled(4.15));
    };
    assert!(
        (stands.ground - stands.near - 0.15).abs() < 2e-3,
        "{stands:?}"
    );
    assert!((stands.tip - 6.715026).abs() < 1e-6 && stands.side == 0);
    // Between two teeth of 40 only. A turn of the worm takes the wheel on by one tooth, so in three turns to either side it comes to
    // it if it stands there within three teeth, whatever way they are counted.
    let one = |at: usize| {
        Passes {
            turn: Some([-3.0 * TAU, 3.0 * TAU]),
            grounds: [&|_| 0.0, &move |tooth| if tooth == at { 19.3 } else { 0.0 }],
            ..wheel(40)
        }
        .told()
    };
    // (The wheel's axis is on the worm's +X, so the worm is on the wheel's -X, where the tooth 20 is.)
    let passes = |at: usize| matches!(one(at), Tips::Free { .. });
    assert!(passes(0) && passes(14) && passes(26));
    assert!(!passes(18) && !passes(20) && !passes(22));
}

// Value: protects=the tips that count are those that come to the mate, at the height where they are; fails_when=the farthest tip
// anywhere on the gear is asked; why_new=found by a second reader; seam=tips_across. By hand, with the shafts 25.415 mm apart: a tip of
// 6.6 mm stands 25.415 - 6.6 - 18.75 = 0.065 mm before the wheel's roots in the middle; one of 6.715 mm would stand 0.05 mm in them there,
// and 3 mm along the worm's axis it is hypot(18.7, 3) - 18.75 = 0.189 mm before them.
#[test]
fn tips_beside_the_mesh_do_not_count() {
    let relieved = |half: f64| {
        let thin = AnyGear::Worm(Worm {
            backlash: 0.4,
            ..Worm::of_starts(1)
        });
        let mut passes = wheel(40);
        passes.of = pair([thin, helical(40, 5.0, 1.0, 0.4)]);
        passes.distance = 25.415;
        let low = move |h: f64| if (h - 12.0).abs() < half { 6.6 } else { 1e9 };
        Passes {
            tips: [&low, &|_| 20.88],
            ..passes
        }
        .told()
    };
    assert_eq!(relieved(3.0), Tips::Free { early: 0.0 });
    let Tips::Blocked(stands) = relieved(0.0) else {
        panic!("{:?}", relieved(0.0));
    };
    assert!(
        (stands.ground - stands.near - 0.05).abs() < 2e-3,
        "{stands:?}"
    );
}

// Value: protects=nothing is told of tips that would push where the worm has ended; fails_when=only radii are asked, not heights;
// why_new=found by a second reader; seam=tips_across. By the books the tips of the worm come past the beginning of the flanks of 10
// teeth when they are 5 mm * sin 20 on the line of contact beyond the pitch point, 1.60 mm along the worm; by the exact surfaces (as
// above) one that goes 1.4 mm to either side takes 0.001 mm of the play at most.
#[test]
fn tips_push_only_where_the_worm_goes() {
    let mut short = wheel(10);
    short.first = [12.0 - 1.4, 12.0 + 1.4];
    assert_eq!(short.early(), 0.0);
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

// Value: protects=the same decomposition gives shaft separation and travel even near parallel;
// fails_when=1 - cos² rounds to zero; why_new=travel and separation had different bases; seam=shafts
#[test]
fn one_basis_for_distance_and_travel() {
    let mut second = Transform::rotation(0.0, 1.0, 0.0, 5e-9).expect("shaft");
    // The second shaft starts exactly 1 mm along the first and 2 mm out of their plane.
    second.trans = [0.0, 2.0, 1.0];
    let frames = [Transform::IDENTITY, second];
    let pair = super::shafts(&frames).expect("crossed shafts");
    assert!((pair.distance - 2.0).abs() < 1e-9);
    assert!((pair.nearest[0] - 1.0).abs() < 1e-9);
    assert!(pair.nearest[1].abs() < 1e-9);
}
