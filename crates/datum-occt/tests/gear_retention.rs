//! Whether gears stay on their pins, judged by the angles that their train gives them.

use datum_core::assembly::{build_graph, loose_parts, solve};
use datum_core::discharge::Status;
use datum_core::pipeline::compile;
use datum_core::retention::prove_retention;
use datum_occt::OcctBackend;

/// Whether part `member` of the machine is held both ways on its pins.
fn is_held(source: &str, member: usize) -> bool {
    let result = compile(source);
    assert!(!result.has_errors(), "{:?}\n{source}", result.diagnostics);
    let design = result.design.expect("a design");
    let graph = build_graph(&design);
    let solved = solve(&design, &graph);
    let loose = loose_parts(&design, &graph, &solved);
    let report = prove_retention(&design, &graph, &solved, &loose, &mut OcctBackend::new());
    let own: Vec<_> = (report.results.iter())
        .filter(|r| r.member == member)
        .collect();
    assert_eq!(own.len(), 2, "{:?}", report.results);
    for r in &own {
        println!("#{member} {:?}: {} {:?}", r.status, r.detail, r.slid.met);
    }
    own.iter().all(|r| r.status == Status::Pass)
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
