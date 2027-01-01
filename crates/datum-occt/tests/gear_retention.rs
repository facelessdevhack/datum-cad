//! Whether gears stay on their pins, judged by the angles that their train gives them.

use datum_core::assembly::{build_graph, loose_parts, solve};
use datum_core::discharge::Status;
use datum_core::pipeline::compile;
use datum_core::retention::prove_retention;
use datum_occt::OcctBackend;

/// What is said of the two ways along its pin of part `member` of the machine.
fn told(source: &str, member: usize) -> [(Status, String); 2] {
    let result = compile(source);
    assert!(!result.has_errors(), "{:?}\n{source}", result.diagnostics);
    let design = result.design.expect("a design");
    let graph = build_graph(&design);
    let solved = solve(&design, &graph);
    let loose = loose_parts(&design, &graph, &solved);
    let report = prove_retention(&design, &graph, &solved, &loose, &mut OcctBackend::new());
    let own = (report.results.iter()).filter(|r| r.member == member);
    let own: Vec<_> = own.map(|r| (r.status, r.detail.clone())).collect();
    for (status, detail) in &own {
        println!("#{member} {status:?}: {detail}");
    }
    own.try_into().expect("two ways along the pin")
}

/// Whether part `member` of the machine is held both ways on its pins.
fn is_held(source: &str, member: usize) -> bool {
    told(source, member).iter().all(|r| r.0 == Status::Pass)
}

/// 24 teeth on 18, both on pins of 5 mm in bores of 5.6 mm, the second one at +21.1 mm in x and `up` mm higher. The first gear
/// has 1 mm of room below and 0.4 mm above. The second one has a tab, 1 mm off its middle to each side and 14 mm long, below
/// a roof that spans `half` mm to each side at 11 mm from the axis and that the tab meets after `lift` mm.
struct Roof {
    up: f64,
    half: f64,
    lift: f64,
    range: &'static str,
}

const ROOF: Roof = Roof {
    up: 0.0,
    half: 8.0,
    lift: 0.5,
    range: ", -10deg, 10deg",
};

impl Roof {
    /// `more`: what else the machine has, and its parts.
    fn with(&self, [more, parts]: [&str; 2]) -> String {
        let Roof {
            up,
            half,
            lift,
            range,
        } = self;
        let (wide, tab, pin) = (2.0 * half, 4.0 + up, 7.2 + up);
        let (roof, wall, collar) = (tab + 0.8 + lift, tab + lift + 3.8, up + 1.0);
        format!(
            "struct Seat {{ d: Length }}\n\
             fn main() {{ process fdm; let z = datum_z();\n    \
             let pin_a = cylinder(5mm, 4mm, z); let pin_b = move(cylinder(5mm, 4mm, z), 21.1mm, 0mm, 0mm);\n    \
             let plate = fuse(move(box(110mm, 60mm, 3mm), -70mm, -20mm, -4mm), move(cylinder(5mm, 5.2mm, z), 0mm, 0mm, -1.1mm), \
             move(cylinder(5mm, {pin}mm, z), 21.1mm, 0mm, -1.1mm), move(cylinder(8mm, {collar}mm, z), 21.1mm, 0mm, -1.1mm), \
             move(box(2mm, 16mm, {wall}mm), 36.1mm, -8mm, -1.1mm), move(box(6mm, {wide}mm, 2mm), 32.1mm, -{half}mm, {roof}mm), \
             move(box(2mm, 10mm, 9mm), -5mm, 20mm, -1.1mm), move(box(4mm, 32mm, 3mm), -5mm, -2mm, 4.4mm));\n    \
             let first = spur_gear(1mm, 24, 20deg, 4mm);\n    \
             let second = move(rotate(spur_gear(1mm, 18, 20deg, 4mm), 0, 0, 1, 10deg), 21.1mm, 0mm, {up}mm);\n    \
             let a = cut(first, cylinder(5.6mm, 4mm, z));\n    \
             let b = cut(fuse(second, move(cylinder(8mm, 2mm, z), 21.1mm, 0mm, {tab}mm), \
             move(box(14mm, 2mm, 0.8mm), 21.1mm, -1mm, {tab}mm)), move(cylinder(5.6mm, 6mm, z), 21.1mm, 0mm, {up}mm));\n    \
             pivot(provide(plate.a, Seat {{ d: 5mm }}, pin_a), provide(a.bore, Seat {{ d: 5.6mm }}, pin_a){range});\n    \
             pivot(provide(plate.b, Seat {{ d: 5mm }}, pin_b), provide(b.bore, Seat {{ d: 5.6mm }}, pin_b));\n    \
             gear_drive(first, second);\n{more}    emit assembly(plate, a, b{parts}); }}\n"
        )
    }

    fn holds(&self) -> bool {
        is_held(&self.with(["", ""]), 2)
    }
}

// Value: protects=a gear is held on its pin where the angles that its train gives it are held; fails_when=a gear without a
// range of its own counts as turning to any angle, or one that nothing bounds as standing; why_new=a tab under a roof was
// told loose; seam=retention
#[test]
fn a_gear_is_held_over_the_angles_that_its_train_gives_it() {
    // The tab is below the roof as far as asin(7/14) = 30 deg. The second gear turns 24/18 as far as the first one:
    // 13.3 deg, 80 deg.
    let ranges = [", -10deg, 10deg", ", -60deg, 60deg", ""];
    let held = ranges.map(|range| Roof { range, ..ROOF }.holds());
    assert_eq!(held, [true, false, false]);
}

// Value: protects=the angles of a train count only as far as its teeth reach over each other, wherever both gears get to
// on their pins; fails_when=a gear that lifts out of its mate is still taken to stand as the train says, or the play of
// the mate along its own pin is left out; why_new=a gear that comes off its pin was told retained; seam=retention
#[test]
fn a_gear_that_lifts_out_of_its_mate_turns_freely() {
    // The faces share 2 mm. The first gear can go down by 1 mm, the second one up by `lift`. 2.5 mm: out of its mate, then a
    // quarter turn beside the roof. 1.4 mm: the same when the first gear is down as well.
    let held = [0.3, 1.4, 2.5].map(|lift| {
        Roof {
            up: 2.0,
            lift,
            ..ROOF
        }
        .holds()
    });
    assert_eq!(held, [true, false, false]);
}

// Value: protects=a gear that is out of its mate is not taken to be held by it on a way of less than a tooth pitch;
// fails_when=the stretch without contact is counted only as long as the way; why_new=v0.49.0.0 told it retained;
// seam=retention
#[test]
fn a_gear_that_lifts_out_on_a_short_way_turns_freely() {
    let held = [0.3, 2.5].map(|lift| {
        Roof {
            up: 2.0,
            lift,
            range: ", -2deg, 2deg",
            ..ROOF
        }
        .holds()
    });
    assert_eq!(held, [true, false]);
}

// Value: protects=what the gears turn in their play and in that of their pins counts for the angles at which a gear is
// held; fails_when=only the turns of the equations count; why_new=a roof that the gear clears within its play was told to
// hold it; seam=retention
#[test]
fn the_play_of_the_teeth_and_the_pins_belongs_to_the_angles_of_a_gear() {
    // The first gear turns 10 deg, the second one 13.33 deg with it. Both bores are 0.3 mm wider than their pins all round:
    // moved past each other by 0.6 mm the second gear turns 0.6 / 9.04 = 3.8 deg more, and 0.24 deg in the play between
    // the teeth. The tab is clear of the roof where 14 sin x - cos x is half its width: 2.66 mm at 15 deg.
    let held = [8.0, 2.66].map(|half| Roof { half, ..ROOF }.holds());
    assert_eq!(held, [true, false]);
}

/// 24 teeth on 18 of module 0.5, on pins of 3 mm in bores of 3.2 mm. The second one, at x = 10.6 mm, has an arm, 1 mm off its
/// middle to each side, under a roof that spans `half` mm to each side from 11.5 mm off its axis on.
fn fine_gears(half: f64) -> String {
    let wide = 2.0 * half;
    format!(
        "struct Seat {{ d: Length }}\n\
         fn main() {{ process fdm; let z = datum_z();\n    \
         let pin_a = cylinder(3mm, 4mm, z); let pin_b = move(cylinder(3mm, 4mm, z), 10.6mm, 0mm, 0mm);\n    \
         let plate = fuse(move(box(47mm, 40mm, 3mm), -16mm, -20mm, -4mm), move(cylinder(3mm, 5.4mm, z), 0mm, 0mm, -1.1mm), \
         move(cylinder(3mm, 9.1mm, z), 10.6mm, 0mm, -1.1mm), move(cylinder(5mm, 0.9mm, z), 0mm, 0mm, -1.1mm), \
         move(cylinder(5mm, 0.9mm, z), 10.6mm, 0mm, -1.1mm), move(box(2mm, {wide}mm, 10.3mm), 26.1mm, -{half}mm, -1.1mm), \
         move(box(6mm, {wide}mm, 2mm), 22.1mm, -{half}mm, 7.2mm));\n    \
         let first = spur_gear(0.5mm, 24, 20deg, 4mm);\n    \
         let second = move(rotate(spur_gear(0.5mm, 18, 20deg, 4mm), 0, 0, 1, 10deg), 10.6mm, 0mm, 0mm);\n    \
         let a = cut(first, cylinder(3.2mm, 4mm, z));\n    \
         let b = cut(fuse(second, move(cylinder(6mm, 2.8mm, z), 10.6mm, 0mm, 4mm), move(box(14.5mm, 2mm, 0.8mm), 10.6mm, -1mm, 6mm)), \
         move(cylinder(3.2mm, 9mm, z), 10.6mm, 0mm, -1mm));\n    \
         pivot(provide(plate.a, Seat {{ d: 3mm }}, pin_a), provide(a.bore, Seat {{ d: 3.2mm }}, pin_a), -10deg, 10deg);\n    \
         pivot(provide(plate.b, Seat {{ d: 3mm }}, pin_b), provide(b.bore, Seat {{ d: 3.2mm }}, pin_b));\n    \
         gear_drive(first, second);\n    \
         let cap = move(cylinder(5mm, 1.5mm, z), 0mm, 0mm, 4.3mm); let top = move(cylinder(1mm, 1mm, z), 0mm, 0mm, 4.3mm);\n    \
         glue(provide(plate.top, Seat {{ d: 1mm }}, top), provide(cap.under, Seat {{ d: 1mm }}, top));\n    \
         emit assembly(plate, a, b, cap); }}\n"
    )
}

// Value: protects=gears of a small module on pins with little play are held by the angles of their train; fails_when=a pin is
// said to get farther to the side than its bore lets it; why_new=0.5 mm and more were counted where 0.1 mm is true, and a
// right machine was INDETERMINATE (v0.49.0.0); seam=prove_retention
#[test]
fn gears_with_little_play_on_their_pins_are_held_by_their_train() {
    // The second gear turns 13.33 deg with the first one and 0.48 deg in the play of the teeth. Both pins 0.1 mm aside are
    // 0.2 mm / cos 20 deg at a radius of 4.5 mm: 2.7 deg, 16.5 deg in all. The arm is under the roof as long as
    // 11.5 tan x - 1 / cos x is less than `half` (and 0.1 mm of play): up to 21.6 deg and 15.3 deg.
    let held = [3.6, 2.2].map(|half| is_held(&fine_gears(half), 2));
    assert_eq!(held, [true, false]);
}

// Value: protects=the angles of a gear are all that its own stop leaves where the play of the train makes them a full turn and
// more; fails_when=a full turn is cut with the stop as the numbers from 0 to 360 deg; why_new=the half below 0 deg was never
// asked, found by a second reader; seam=retention
#[test]
fn a_gear_between_stops_just_short_of_a_full_turn_is_asked_on_both_sides() {
    // The first gear leads (it has an `at`) and turns by 134.9 deg either way, the second one by 179.87 deg with it and by
    // more in the play: its own stops at 179.9 deg are what is left. The roof goes all round, 11 mm from the axis, but for a
    // gap of 4 mm that the tab of 2 mm gets through at one angle only, 90 or -90 deg.
    let gap = |at: &str| {
        let whole = Roof {
            range: ", -134.9deg, 134.9deg, 0deg",
            ..ROOF
        }
        .with(["", ""]);
        let roof = whole
            .replace("pin_b));", "pin_b), -179.9deg, 179.9deg);")
            .replace(
                "move(box(6mm, 16mm, 2mm), 32.1mm, -8mm, 5.3mm)",
                &format!(
                    "move(cut(cylinder(32mm, 2mm, z), fuse(cylinder(22mm, 2mm, z), {at})), 21.1mm, 0mm, 5.3mm)"
                ),
            );
        assert!(
            roof.contains("179.9deg") && roof.contains("cylinder(32mm"),
            "{roof}"
        );
        is_held(&roof, 2)
    };
    let held = [
        "cylinder(20mm, 2mm, z)",
        "move(box(4mm, 20mm, 2mm), -2mm, 0mm, 0mm)",
        "move(box(4mm, 20mm, 2mm), -2mm, -20mm, 0mm)",
    ]
    .map(gap);
    assert_eq!(held, [true, false, false]);
}

// Value: protects=a gear that leaves one of its mates and stays in another one has the angles that this one gives it;
// fails_when=one pair that lets go frees the whole train, or none of it; why_new=pairs were not asked one by one;
// seam=retention
#[test]
fn a_gear_that_stays_in_one_of_its_mates_is_held_by_that_one() {
    // The second gear lifts by 2.5 mm out of the first one. A third one of 24 teeth, 42.2 mm out along y from it, `width` mm
    // high from z = 2 mm, turns by 10 deg with a range of its own.
    let third = |width: f64| {
        let top = 2.0 + width + 0.4;
        let more = format!(
            "    let pin_c = move(cylinder(5mm, 4mm, z), 21.1mm, 21.1mm, 2mm);\n    \
             let third = move(rotate(spur_gear(1mm, 24, 20deg, {width}mm), 0, 0, 1, 7.5deg), 21.1mm, 21.1mm, 2mm);\n    \
             let c = cut(third, move(cylinder(5.6mm, {width}mm, z), 21.1mm, 21.1mm, 2mm));\n    \
             let stand = fuse(move(cylinder(5mm, {0}mm, z), 21.1mm, 21.1mm, -1.1mm), move(cylinder(8mm, 3mm, z), 21.1mm, 21.1mm, -1.1mm));\n    \
             let cap = move(cylinder(8mm, 2mm, z), 21.1mm, 21.1mm, {top}mm);\n    \
             glue(provide(plate.c, Seat {{ d: 4mm }}, move(cylinder(4mm, 1mm, z), 21.1mm, 21.1mm, -1mm)), \
             provide(stand.low, Seat {{ d: 4mm }}, move(cylinder(4mm, 1mm, z), 21.1mm, 21.1mm, -1mm)));\n    \
             glue(provide(stand.top, Seat {{ d: 5mm }}, move(cylinder(5mm, 1mm, z), 21.1mm, 21.1mm, {top}mm)), \
             provide(cap.low, Seat {{ d: 5mm }}, move(cylinder(5mm, 1mm, z), 21.1mm, 21.1mm, {top}mm)));\n    \
             pivot(provide(stand.pin, Seat {{ d: 5mm }}, pin_c), provide(c.bore, Seat {{ d: 5.6mm }}, pin_c), -10deg, 10deg);\n    \
             gear_drive(second, third);\n",
            top + 1.1
        );
        let roof = Roof {
            up: 2.0,
            lift: 2.5,
            range: "",
            ..ROOF
        };
        is_held(&roof.with([&more, ", stand, cap, c"]), 2)
    };
    assert_eq!([7.0, 3.0].map(third), [true, false]);
}

/// A pinion of 10 teeth on a carriage, z 0 to 4 mm on its pin, that a straight rack of the same width turns by 9 deg either
/// way, and a second gear on the carriage that it turns. Its tab meets a roof of the carriage 4.5 mm up.
const ON_A_RACK: &str = r#"
struct Seat { d: Length }
fn up(s: Solid) -> Solid { return move(rotate(s, 1, 0, 0, -90deg), 2.75mm, 4mm, 0mm); }
fn main() {
    process fdm;
    let z = datum_z();
    let path = point_path([(i * 5mm, 0mm, 0mm) for i in 0..21], (0, 0, 1));
    let rack = rack_along(path, 1mm, 20deg, 4mm, (8mm, 6mm), (-1, 0), 5mm, 95mm);
    let track = fuse(sweep(polygon_profile([(-12mm, -9mm), (12mm, -9mm), (12mm, 10mm), (10mm, 10mm), (10mm, -6mm), (-12mm, -6mm)]), path), rack);
    let home = 5mm + 8 * 3.14159265358979mm;
    let post = fuse(fuse(move(box(30mm, 24mm, 3mm), -24mm, -5mm, -5mm), move(cylinder(5mm, 14mm, z), 0mm, 0mm, -3mm)),
        fuse(move(cylinder(8mm, 2.9mm, z), 0mm, 0mm, -3mm), fuse(move(box(2mm, 10mm, 20mm), -14mm, -5mm, -3mm), move(box(6mm, 10mm, 2mm), -13mm, -5mm, 9.3mm))),
        move(cylinder(5mm, 8mm, z), 0mm, 10.1mm, -3mm));
    let carriage = on_path(up(post), path, home);
    let frame = on_path(cylinder(1mm, 1mm, z), path, home);
    rail_along(track, provide(carriage.rail, Seat { d: 1mm }, frame), path, home - 0.8mm, home + 0.8mm);
    let gear = on_path(up(rotate(spur_gear(1mm, 10, 20deg, 4mm), 0, 0, 1, 18deg)), path, home);
    let top = on_path(up(fuse(move(cylinder(8mm, 6mm, z), 0mm, 0mm, 4mm), move(box(10mm, 2mm, 0.8mm), -10mm, -1mm, 4mm))), path, home);
    let pinion = cut(fuse(gear, top), on_path(up(move(cylinder(5.6mm, 12mm, z), 0mm, 0mm, -1mm)), path, home));
    let seat = on_path(up(cylinder(5mm, 4mm, z)), path, home);
    pivot(provide(carriage.post, Seat { d: 5mm }, seat), provide(pinion.bore, Seat { d: 5.6mm }, seat));
    rack_drive(rack, pinion);
    let mate = on_path(up(move(rotate(spur_gear(1mm, 10, 20deg, 4mm), 0, 0, 1, TURN), 0mm, 10.1mm, 0mm)), path, home);
    let second = cut(mate, on_path(up(move(cylinder(5.6mm, 12mm, z), 0mm, 10.1mm, -1mm)), path, home));
    let other = on_path(up(move(cylinder(5mm, 4mm, z), 0mm, 10.1mm, 0mm)), path, home);
    pivot(provide(carriage.other, Seat { d: 5mm }, other), provide(second.bore, Seat { d: 5.6mm }, other));
    gear_drive(gear, mate);
    emit assembly(track, carriage, pinion, second);
}
"#;

// Value: protects=a pinion beside gears that gets off its rack is not told to stay; fails_when=its angle is read off the way
// of the rack although it may be out of that; why_new=a pinion that comes off its pin was told retained; seam=retention
#[test]
fn a_pinion_that_lifts_off_its_rack_is_not_held_by_its_angle() {
    assert!(!is_held(&ON_A_RACK.replace("TURN", "0deg"), 2));
}

/// The same pinion without the second gear: its tab meets the roof `lift` mm up, and the carriage goes `way` mm either way.
struct Lifts {
    lift: f64,
    way: f64,
    rail: &'static str,
}

const LIFTS: Lifts = Lifts {
    lift: 4.5,
    way: 0.8,
    rail: "rail_along(track, provide(carriage.rail, Seat { d: 1mm }, frame), path, home - WAY, home + WAY);",
};

const PLAIN_RAIL: &str = "rail(provide(track.way, Seat { d: 1mm }, mark), provide(carriage.rail, Seat { d: 1mm }, mark), -WAY, WAY);";
/// (The second one keeps the carriage from turning on the first one.)
const TWO_SLIDES: &str = "slide(provide(track.way, Seat { d: 1mm }, mark), provide(carriage.rail, Seat { d: 1.4mm }, mark), -WAY, WAY); \
     slide(provide(track.key, Seat { d: 1mm }, beside), provide(carriage.key, Seat { d: 1.4mm }, beside), -WAY, WAY);";

impl Lifts {
    fn source(&self) -> String {
        let second = ON_A_RACK.find("    let mate").expect("the second gear");
        let source = format!(
            "{}    emit assembly(track, carriage, pinion);\n}}\n",
            &ON_A_RACK[..second]
        );
        let rail = LIFTS.rail.replace("WAY", "0.8mm");
        assert!(source.contains(&rail) && source.contains("9.3mm)"));
        // A square bar on the track, along the path, in a square hole of the carriage: that keeps it from turning on a `rail`.
        let frame = "    let frame = on_path(cylinder(1mm, 1mm, z), path, home);\n";
        let guided = "    let carriage = cut(fuse(standing, move(box(10mm, 8mm, 8mm), home - 5mm, -21mm, -8mm)), \
            move(box(20mm, 4.6mm, 4.6mm), home - 10mm, -19.3mm, -6.3mm));\n    \
            let mark = move(rotate(cylinder(1mm, 1mm, z), 0, 1, 0, 90deg), home, -17mm, -4mm); let beside = move(mark, 0mm, 0mm, 20mm);\n";
        let source = source
            .replace(
                "let track = fuse(sweep(",
                "let track = fuse(move(box(104mm, 4mm, 4mm), -4mm, -19mm, -6mm), \
                move(box(6mm, 8mm, 4mm), -4mm, -19mm, -9mm), sweep(",
            )
            .replace("let carriage =", "let standing =")
            .replace(frame, &format!("{guided}{frame}"));
        source
            .replace(&rail, &self.rail.replace("WAY", &format!("{}mm", self.way)))
            .replace("9.3mm)", &format!("{}mm)", 4.8 + self.lift))
    }
}

// Value: protects=a pinion that can lift out of its rack is not told to stay on its pin, and one whose roof is lower than
// that still is; fails_when=the angle of a pinion is that of its rack at any height, or the rack holds none;
// why_new=#710: exit 0 for a pinion that falls out; seam=prove_retention
#[test]
fn a_rack_holds_the_angle_of_its_pinion_while_the_teeth_overlap() {
    for rail in [LIFTS.rail, PLAIN_RAIL] {
        held_until_the_teeth_part(rail);
    }
}

fn held_until_the_teeth_part(rail: &'static str) {
    let at = |lift: f64| {
        told(
            &Lifts {
                lift,
                rail,
                ..LIFTS
            }
            .source(),
            2,
        )
        .map(|r| r.0)
    };
    // Both are 4 mm wide and lie beside each other: 4.5 mm up nothing is left of that.
    let out = at(4.5);
    assert!(out.contains(&Status::Fail), "{rail}: {out:?}");
    assert_eq!(at(2.0), [Status::Pass; 2], "{rail}");
}

#[test]
fn a_rack_holds_the_angle_of_its_pinion_on_two_slides_a_short_way_and_a_little_overlap() {
    held_until_the_teeth_part(TWO_SLIDES);
    // The same on a way much shorter than a tooth pitch.
    let short = told(&Lifts { way: 0.1, ..LIFTS }.source(), 2).map(|r| r.0);
    assert!(short.contains(&Status::Fail), "{short:?}");
    // 0.2 mm of the teeth still stand in each other's way: not free, and not enough to be held.
    let little = told(&Lifts { lift: 3.8, ..LIFTS }.source(), 2).map(|r| r.0);
    assert!(little.contains(&Status::Indeterminate), "{little:?}");
    assert!(!little.contains(&Status::Fail), "{little:?}");
}

// Value: protects=a pinion turns past the angle of its rack by the play of the teeth and of its pin; fails_when=its angle is
// that of the rolling alone; why_new=only gears were asked with their play; seam=prove_retention
#[test]
fn the_play_of_a_rack_and_the_pin_belongs_to_the_angle_of_a_pinion() {
    // The tab gets past the roof when the pinion has turned by 36.2 deg from the rack's way alone, and the teeth
    // (2 * 0.25 mm * tan 20 deg), the pin (0.3 mm to each side) and the bar of the carriage (0.3 mm off the rack, * tan 20 deg) give
    // it the rest: 3.05 mm of way at a radius of 5 mm, 3.16 mm without the bar, and 3.51 mm when the axis only moves aside
    // (polygons clipped at each other, outside of datum).
    let at = |way: f64| {
        is_held(
            &Lifts {
                lift: 2.0,
                way,
                ..LIFTS
            }
            .source(),
            2,
        )
    };
    assert_eq!([2.9, 3.1].map(at), [true, false]);
}

// Value: protects=a narrow pinion that slides past a wide rack farther than it is wide itself is held by it all the way;
// fails_when=only what of its teeth touches in all of its places at once counts; why_new=2 mm of teeth that slide by 3 mm share no
// height with themselves; seam=prove_retention
#[test]
fn a_narrow_pinion_that_stays_in_a_wide_rack_is_held() {
    let at = |rack: &str| {
        let source = Lifts {
            lift: 3.0,
            way: 0.5,
            ..LIFTS
        }
        .source();
        // The teeth of the pinion are 4 to 6 mm up, those of the rack from 3 mm on.
        let put = |source: String, from: &str, to: &str| {
            assert_eq!(source.matches(from).count(), 1, "{from}");
            source.replace(from, to)
        };
        let source = put(source, "4mm, (8mm, 6mm)", rack);
        let source = put(source, "10, 20deg, 4mm)", "10, 20deg, 2mm)");
        let top = "cylinder(8mm, 6mm, z), 0mm, 0mm, 4mm)";
        let source = put(source, top, "cylinder(7.4mm, 8.5mm, z), 0mm, 0mm, 1.5mm)");
        told(&source, 2).map(|r| r.0)
    };
    assert_eq!(at("7mm, (8mm, 6.5mm)"), [Status::Pass; 2]);
    // One that ends 7 mm up: the pinion comes to 7 to 9 mm.
    assert!(at("4mm, (8mm, 5mm)").contains(&Status::Fail));
}

/// `source` with `from`, which it has once, replaced by `to`.
fn put(source: &str, from: &str, to: &str) -> String {
    assert_eq!(source.matches(from).count(), 1, "{from}");
    source.replace(from, to)
}

// Value: protects=a pinion or a gear that leans in a short bearing is told to get as far to the side as it does at its teeth;
// fails_when=the play in the bearing is taken for that of the teeth beside it; why_new=a pinion that turns out from under its
// roof was told retained once the play of a pin was read close to its wall; seam=prove_retention
#[test]
fn a_pinion_beside_a_short_bearing_leans_out_from_under_its_roof() {
    // The pin is 5 mm thick from 7.5 to 11 mm up only, the hub 0 to 10 mm long, 2 to 12 mm where the tab is at the roof: 0.3 mm to
    // the one side at 7.5 mm and to the other one at 11 mm are 0.3 (3.5 + 7) / 3.5 = 0.9 mm at 4 mm, the upper end of the
    // rack, and more below. Then the tab gets past the roof from 2.54 mm of way on, without leaning from 3.16 mm on (polygons
    // clipped at each other, outside of datum).
    let at = |way: f64, pin: &str| {
        let source = Lifts {
            lift: 2.0,
            way,
            ..LIFTS
        }
        .source();
        is_held(
            &put(&source, "move(cylinder(5mm, 14mm, z), 0mm, 0mm, -3mm)", pin),
            2,
        )
    };
    let thin = "fuse(move(cylinder(2mm, 14mm, z), 0mm, 0mm, -3mm), move(cylinder(5mm, 3.5mm, z), 0mm, 0mm, 7.5mm))";
    assert!(!at(2.9, thin));
    // Thin only between two bearings, the lower one at the teeth.
    let both = "fuse(move(cylinder(2mm, 14mm, z), 0mm, 0mm, -3mm), move(cylinder(5mm, 3.5mm, z), 0mm, 0mm, 7.5mm), \
         move(cylinder(5mm, 6mm, z), 0mm, 0mm, -3mm))";
    assert!(at(2.9, both));
    // The pin ends at 2.6 mm. Where the tab is at the roof the hub is on it from 2 mm on: 0.3 (0.6 + 2 * 1.4) / 0.6 = 1.7 mm at
    // 4 mm. As it is drawn that is 0.62 mm.
    let short = "move(cylinder(5mm, 5.6mm, z), 0mm, 0mm, -3mm)";
    let whole = "move(cylinder(5mm, 14mm, z), 0mm, 0mm, -3mm)";
    assert_eq!([short, whole].map(|pin| at(2.2, pin)), [false, true]);
}

// Value: protects=the same for a gear between the pins of its train; fails_when=only pinions on racks are asked how far they lean;
// why_new=as above; seam=prove_retention
#[test]
fn a_gear_beside_a_short_bearing_leans_out_from_under_its_roof() {
    // The pin of the second gear is 3 mm thick from 10 to 12 mm up only, 1.4 mm below, in a bore of 3.2 mm from 0 to 12 mm. At
    // the lower end it gets (3.2 - 1.4) / 2 = 0.9 mm aside, at 10 mm 0.1 mm, so 0.58 mm at 4 mm, the upper end of the teeth, and
    // 0.42 mm at the arm. With the 0.1 mm of the first gear it turns 13.33 + 0.48 + (0.68 / cos 20 deg) / 4.5 mm = 23.0 deg. The
    // arm is under the roof as long as 11.5 tan x - 1 / cos x is less than 3.6 - 0.42 mm: up to 20.3 deg.
    let at = |pin: &str| {
        let source = fine_gears(3.6);
        let source = put(
            &source,
            "move(cylinder(3mm, 9.1mm, z), 10.6mm, 0mm, -1.1mm)",
            pin,
        );
        let source = put(
            &source,
            "move(cylinder(6mm, 2.8mm, z)",
            "move(cylinder(6mm, 8mm, z)",
        );
        let bore = "move(cylinder(3.2mm, 9mm, z), 10.6mm, 0mm, -1mm)";
        is_held(&put(&source, bore, &bore.replace("9mm", "14mm")), 2)
    };
    let thin = "move(cylinder(1.4mm, 13.1mm, z), 10.6mm, 0mm, -1.1mm), move(cylinder(3mm, 2mm, z), 10.6mm, 0mm, 10mm)";
    assert!(!at(thin));
    let both = format!("{thin}, move(cylinder(3mm, 4.1mm, z), 10.6mm, 0mm, -1.1mm)");
    assert!(at(&both));
}

// Value: protects=a pinion whose carriage gives way on its guide is not told to stay in its rack for that; fails_when=only
// the way of the pinion on its own pin counts; why_new=0.7 mm of teeth were counted where the carriage lets go of them;
// seam=prove_retention
#[test]
fn the_play_of_a_carriage_on_its_guide_belongs_to_its_pinion() {
    // The teeth are 4 mm wide, the pinion lifts by `lift`, and the carriage by 1 mm on its bar: 4 mm in a hole of 6 mm.
    let on = |(lift, way): (f64, f64), hole: &str| {
        let source = Lifts { lift, way, ..LIFTS }.source();
        let bar = "move(box(20mm, 4.6mm, 4.6mm), home - 10mm, -19.3mm, -6.3mm)";
        is_held(&put(&source, bar, hole), 2)
    };
    let at = |lift: f64, hole: &str| on((lift, LIFTS.way), hole);
    let wide = "move(box(20mm, 4.6mm, 6mm), home - 10mm, -19.3mm, -7mm)";
    let close = "move(box(20mm, 4.6mm, 4.1mm), home - 10mm, -19.3mm, -6.05mm)";
    // 3.3 + 1 mm: out of the rack, and turned out from under the roof there.
    assert!(!at(3.3, wide));
    assert!(at(3.3, close));
    assert!(at(2.0, wide));
    // A groove that is open below: nothing keeps the carriage from lifting off its bar.
    let open = "move(box(20mm, 4.6mm, 6.3mm), home - 10mm, -19.3mm, -8mm)";
    assert!(!at(2.0, open));
    // 1 mm off the rack the flanks leave the pinion 1 mm * tan 20 deg more: past the roof from 2.80 mm of way on, with the bar in
    // its hole of 4.6 mm from 3.05 mm on.
    let aside = "move(box(20mm, 6mm, 4.6mm), home - 10mm, -20mm, -6.3mm)";
    let bar = "move(box(20mm, 4.6mm, 4.6mm), home - 10mm, -19.3mm, -6.3mm)";
    assert_eq!([aside, bar].map(|hole| on((2.0, 2.9), hole)), [false, true]);
}
