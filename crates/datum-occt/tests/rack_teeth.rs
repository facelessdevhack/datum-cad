//! Whether the finished pinion and the finished rack of a `rack_drive` still have the teeth that the way of the
//! carriage needs.

use datum_core::discharge::Status;
use datum_core::gear_drive::meshing::Teeth;
use datum_core::motion_check::check_motion;
use datum_core::pipeline::compile;
use datum_occt::OcctBackend;

/// A jaw with a rack along +X (pitch line at y = 8, teeth towards -Y, face from z = 4 to 8, tooth k at `station(k)`), 9.5 mm
/// either way past a pinion of 10 teeth of module 1 whose axis stands 5.15 mm from the pitch line beside tooth 8.
const JAW: &str = r#"struct Seat { d: Length }
struct Rod { d: Length }
fn along(x: Length, y: Length, z: Length) -> Solid { return move(rotate(cylinder(4mm, 1mm, datum_z()), 0, 1, 0, 90deg), x, y, z); }
fn wide(x: Length, y: Length, z: Length) -> Solid { return move(rotate(cylinder(4.6mm, 1mm, datum_z()), 0, 1, 0, 90deg), x, y, z); }
fn line() -> Path { return point_path([(i * 10mm, 0mm, 0mm) for i in 0..11], (0, 0, 1)); }
fn toothed() -> Solid { return rack_along(line(), 1mm, 20deg, 4mm, (8mm, 6mm), (-1, 0), 5mm, 95mm); }
fn cog(x: Length) -> Solid { return move(spur_gear(1mm, 10, 20deg, 4mm), x, 2.85mm, 4mm); }
fn round(x: Length, d: Length) -> Solid { return move(cylinder(d, 4mm, datum_z()), x, 2.85mm, 4mm); }
fn pin(x: Length) -> Solid { return move(cylinder(2mm, 1mm, datum_z()), x, 2.85mm, 4mm); }
fn hole(x: Length) -> Solid { return move(cylinder(2.4mm, 1mm, datum_z()), x, 2.85mm, 4mm); }
fn station(k: Dimensionless) -> Length { return 5mm + k * 3.14159265358979mm; }
// All of the rack's teeth from `x` over `long`, between the heights `lo` and `hi`.
fn teeth(x: Length, long: Length, lo: Length, hi: Length) -> Solid { return move(box(long, 3.2mm, hi - lo), x, 6mm, lo); }

fn main() { process fdm; emit machine(); }
fn machine() -> Part {
    let at = station(8);
    let foot = move(box(60mm, 40mm, 3mm), at - 30mm, -30mm, -6mm);
    let base = fuse(foot, move(cylinder(2mm, 15mm, datum_z()), at, 2.85mm, -4mm), move(cylinder(6mm, 7.8mm, datum_z()), at, 2.85mm, -4mm));
    let rack = toothed();
    let jaw = fuse(RACK, move(box(100mm, 4mm, 4mm), 0mm, 9mm, 4mm));
    let gear = cog(at);
    let pinion = cut(fuse(PINION, move(cylinder(7mm, 4mm, datum_z()), at, 2.85mm, 7mm)), move(cylinder(2.4mm, 20mm, datum_z()), at, 2.85mm, 0mm));
    pivot(provide(base.post, Seat { d: 2mm }, pin(at)), provide(pinion.hub, Seat { d: 2.4mm }, hole(at)));
    let a = provide(base.bar, Rod { d: 4mm }, along(0mm, 11mm, 0mm));
    let b = provide(jaw.bore, Rod { d: 4.6mm }, wide(0mm, 11mm, 0mm));
    rail(a, b, -9.5mm, 9.5mm);
    rack_drive(rack, gear);
    return assembly(base, jaw, pinion);
}
"#;

fn teeth_of(source: &str) -> Teeth {
    let result = compile(source);
    assert!(!result.has_errors(), "{:?}", result.diagnostics);
    let design = result.design.expect("a design");
    let graph = datum_core::assembly::build_graph(&design);
    let report = check_motion(&design, &graph, &mut OcctBackend::new());
    let said = report.teeth.first().cloned();
    said.expect("something is said of the teeth of the rack")
}

fn jaw(rack: &str, pinion: &str) -> Teeth {
    teeth_of(&JAW.replace("RACK", rack).replace("PINION", pinion))
}

// Value: protects=a rack and a pinion with their teeth hold each other, told with their contact ratio; fails_when=they are
// refused, or the line of contact is worked out wrong; why_new=nothing looked at the teeth of a rack; seam=check_motion
#[test]
fn a_whole_rack_and_pinion_hold_each_other() {
    let said = jaw("rack", "gear");
    assert_eq!(said.status, Status::Pass, "{}", said.detail);
    // By hand: rb = 5 cos 20 = 4.6985, so the flank of the pinion is 3.7315 mm of the line of contact long, of which the
    // rack (its tips 4.15 mm from the axis, nearer than the 4.415 mm at which the line leaves the base circle) misses
    // nothing; a pitch along it is pi cos 20 = 2.9521 mm.
    let ratio = said.contact_ratio.expect("a contact ratio");
    assert!((ratio - 3.7315 / 2.9521).abs() < 0.03, "{ratio}");
}

/// Every rack and pinion of `all` is refused.
fn all_are_missed(all: &[(&str, &str, &str)]) {
    let mut wrong = Vec::new();
    for &(name, rack, pinion) in all {
        let said = jaw(rack, pinion);
        if said.status != Status::Fail {
            wrong.push(format!("{name}: {:?} {}", said.status, said.detail));
        }
    }
    assert!(wrong.is_empty(), "{wrong:#?}");
}

// Value: protects=#703: a pinion or a rack whose teeth are gone where they are needed is refused; fails_when=the drawn teeth
// are believed; why_new=the false pass of #703; seam=check_motion
#[test]
fn teeth_that_are_gone_on_the_way_are_missed() {
    let all = [
        ("smooth pinion", "rack", "intersect(gear, round(at, 7.4mm))"),
        (
            "smooth rack",
            "cut(rack, teeth(0mm, 100mm, 3mm, 9mm))",
            "gear",
        ),
        // Contact goes from s = 20.6 to 39.6 mm; tooth 9 stands at 33.27 mm.
        (
            "tooth 9",
            "cut(rack, teeth(station(9) - 1.5mm, 3mm, 3mm, 9mm))",
            "gear",
        ),
        (
            "one flank of tooth 9",
            "cut(rack, teeth(station(9), 1.5mm, 3mm, 9mm))",
            "gear",
        ),
    ];
    all_are_missed(&all);
}

#[test]
fn low_tips_and_narrow_teeth_are_missed() {
    all_are_missed(&[
        // `lag.py` (outlines, by trying): the edge of a tip pushes on with 0.044 mm of lag, more than 0.02 modules.
        ("low tips", "rack", "intersect(gear, round(at, 9.6mm))"),
        // The pinion from z = 6.5 to 8, the rack up to 7.3: 0.8 mm in common, a module is needed.
        (
            "narrow",
            "cut(rack, teeth(0mm, 100mm, 7.3mm, 9mm))",
            "cut(gear, move(box(14mm, 14mm, 3.5mm), at - 7mm, -4.15mm, 3mm))",
        ),
    ]);
}

// Value: protects=teeth that are gone where nothing touches them are not asked for; fails_when=every tooth of the rack is
// asked for, or more of a tooth than touches; why_new=a right machine would be refused; seam=check_motion
#[test]
fn teeth_that_nothing_touches_may_be_gone() {
    let all = [
        (
            "tooth 20",
            "cut(rack, teeth(station(20) - 1.5mm, 3mm, 3mm, 9mm))",
            "gear",
        ),
        (
            "tips that still reach",
            "rack",
            "intersect(gear, round(at, 11.14mm))",
        ),
        (
            "wide enough",
            "cut(rack, teeth(0mm, 100mm, 7.6mm, 9mm))",
            "cut(gear, move(box(14mm, 14mm, 3.5mm), at - 7mm, -4.15mm, 3mm))",
        ),
    ];
    let mut wrong = Vec::new();
    for (name, rack, pinion) in all {
        let said = jaw(rack, pinion);
        if said.status != Status::Pass {
            wrong.push(format!("{name}: {:?} {}", said.status, said.detail));
        }
    }
    assert!(wrong.is_empty(), "{wrong:#?}");
}

// Value: protects=a pinion with low tips passes where their edges push on with little lag, which is told; fails_when=a pair of
// flanks is asked for at every moment; why_new=a rack drive that works was refused; seam=check_motion
// Expected: `lag.py` (outlines, by trying) and `rack.py` (closed forms), 0.004 mm farther off: nothing at 5.53 mm, 0.0037 mm at
// 5.1 mm, 0.0115 mm at 5.0 mm.
#[test]
fn a_pinion_with_low_tips_says_how_far_it_lags() {
    for (across, want) in [("11.06mm", 0.0), ("10.2mm", 0.0037), ("10.0mm", 0.0115)] {
        let said = jaw("rack", &format!("intersect(gear, round(at, {across}))"));
        assert_eq!(said.status, Status::Pass, "{across}: {}", said.detail);
        let told = said.detail.split("the pinion lags up to ").nth(1);
        let told = told.map(|t| t.split("mm").next().expect("mm").parse::<f64>());
        let lag = told.map_or(0.0, |t| t.expect("a number"));
        // (It is written with three digits, never smaller than it is.)
        let near = want - 2e-4 < lag && lag < want + 1.2e-3;
        assert!(near, "{across}: {lag}, not {want}");
        assert!(said.contact_ratio.expect("a ratio") < 1.0);
    }
}

// Value: protects=how far the tips of a rack push a pinion of few teeth ahead is told, and what stands in the way of its tips
// where one part pushes the other is refused; fails_when=the outlines are not rolled on each other, or only in the middle of
// the play; why_new=the sweep turns the pinion in the middle of its play; seam=check_motion
#[test]
fn the_tips_beside_the_flanks_that_push_are_rolled_past_the_mate() {
    // `rack.py` (closed forms): the rack's tips touch the flank below the base circle 0.0119 mm early.
    let said = jaw("rack", "gear").detail;
    let told = said.split("Tips touch up to ").nth(1).expect("early tips");
    let early: f64 = told
        .split("mm")
        .next()
        .expect("mm")
        .parse()
        .expect("a number");
    assert!((early - 0.0119).abs() < 0.0025, "{said}");
    // Tips that are turned down to 5 mm lag, and touch no earlier for it.
    let low = jaw("rack", "intersect(gear, round(at, 10.0mm))").detail;
    let told = low.split("Tips touch up to ").nth(1).expect("early tips");
    let early: f64 = told
        .split("mm")
        .next()
        .expect("mm")
        .parse()
        .expect("a number");
    assert!((early - 0.0119).abs() < 0.0025, "{low}");
    // On both flanks of tooth `k` a ledge that ends 0.5 mm below the pitch line (y = 8.5) and stands out by `wide`. Half of the play
    // is 0.0546 mm, so the tips pass 0.045 mm in the middle of it and come on it end on where the flanks push.
    let ledge = |k: u32, wide: f64| {
        let side = |sign: f64| {
            let at = |v: f64, out: f64| {
                let x = sign * (std::f64::consts::FRAC_PI_4 - v * 20f64.to_radians().tan() + out);
                format!("(station({k}) + {x}mm, {}mm)", 8.0 - v)
            };
            let mut line = [
                at(-1.25, 0.0),
                at(-0.5, 0.0),
                at(-0.5, wide),
                at(-1.25, wide),
            ];
            if sign > 0.0 {
                line.reverse();
            }
            let line = line.join(", ");
            format!("move(extrude(polygon_profile([{line}]), 4mm, datum_z()), 0mm, 0mm, 4mm)")
        };
        jaw(
            &format!("fuse(rack, {}, {})", side(1.0), side(-1.0)),
            "gear",
        )
    };
    let jams = ledge(9, 0.045);
    assert_eq!(jams.status, Status::Fail, "{}", jams.detail);
    assert!(jams.detail.contains("end on"), "{}", jams.detail);
    // Gaps that are closed over 0.8 mm at one side, where the pinion is cut away: nothing meets there.
    let closed = "fuse(rack, move(box(100mm, 2.3mm, 0.8mm), 0mm, 7mm, 7.2mm))";
    let narrow = "cut(gear, move(box(14mm, 14mm, 2mm), at - 7mm, -4.15mm, 7mm))";
    let beside = jaw(closed, narrow);
    assert_eq!(beside.status, Status::Pass, "{}", beside.detail);
    let through = jaw(closed, "gear");
    assert_eq!(through.status, Status::Fail, "{}", through.detail);
    // Tooth 20 does not come to the pinion.
    let beside = ledge(20, 0.045);
    assert_eq!(beside.status, Status::Pass, "{}", beside.detail);
}

const TRAVEL: &str = include_str!("../../../examples/path_rail_drive.datum");

// Value: protects=the teeth of a rack on a climbing bend are read where they stand; fails_when=they are looked for on a
// straight line, or by the arc length and not by how far the pinion rolls; why_new=#703 on a bent path; seam=check_motion
#[test]
fn a_rack_on_a_climbing_bend_is_read_along_its_path() {
    let whole = "Track { part: fuse(body, rack, wall), rack: rack }";
    let without = |s: &str| {
        // (A tooth stands across the path: 3 mm of it, from the tips to the roots.)
        let gone =
            format!("on_path(move(box(2.2mm, 8.0mm, 2.6mm), 10.7mm, 10.0mm, -1.3mm), path, {s})");
        TRAVEL.replace(
            whole,
            &format!("Track {{ part: fuse(body, cut(rack, {gone}), wall), rack: rack }}"),
        )
    };
    assert!(TRAVEL.contains(whole));
    let said = teeth_of(TRAVEL);
    assert_eq!(said.status, Status::Pass, "{}", said.detail);
    let stations = "rolling_stations(path, (11.75mm, 14.0mm, 0mm), 3.14159265358979mm, 20.0mm, path_length(path) - 20.0mm)";
    // The carriage goes from s = 30 to 80 mm.
    let (inside, outside) = (format!("{stations}[8]"), format!("{stations}[26]"));
    let said = teeth_of(&without(&inside));
    assert_eq!(said.status, Status::Fail, "{}", said.detail);
    let said = teeth_of(&without(&outside));
    assert_eq!(said.status, Status::Pass, "{}", said.detail);
    let bore = "cut(gear, bore)";
    assert!(TRAVEL.contains(bore));
    let round =
        "move(rotate(cylinder(9.4mm, 4.0mm, datum_z()), 1, 0, 0, -90deg), 5.25mm, 12.0mm, 0mm)";
    let said = teeth_of(&TRAVEL.replace(bore, &format!("cut(intersect(gear, {round}), bore)")));
    assert_eq!(said.status, Status::Fail, "{}", said.detail);
}

// Value: protects=a rack that is printed in two parts, one bonded to the other, has the teeth of both; fails_when=only the part
// that the call names is looked at; why_new=a right machine was refused on the second half of its way; seam=check_motion
#[test]
fn a_rack_in_two_parts_has_the_teeth_of_both() {
    let split = |glued: &str| {
        let half = "move(box(100mm, 5mm, 6mm), station(8.5), 6mm, 3mm)";
        let jaw = "let jaw = fuse(RACK, move(box(100mm, 4mm, 4mm), 0mm, 9mm, 4mm));";
        assert!(JAW.contains(jaw));
        let seat = "move(cylinder(1mm, 1mm, datum_z()), 60mm, 10.5mm, 4mm)";
        let two = format!(
            "let jaw = cut(fuse(rack, move(box(100mm, 4mm, 4mm), 0mm, 9mm, 4mm)), {half});
    let other = intersect(rack, {half});
    glue(provide(jaw.half, Seat {{ d: 1mm }}, {seat}), provide(other.half, Seat {{ d: 1mm }}, {seat}));"
        );
        let source = JAW.replace(jaw, &two).replace("PINION", "gear");
        let source = source.replace("rack_drive(rack, gear)", "rack_drive(jaw, pinion)");
        source.replace("assembly(base, jaw, pinion)", glued)
    };
    let whole = split("assembly(base, jaw, pinion, other)");
    let said = teeth_of(&whole);
    assert_eq!(said.status, Status::Pass, "{}", said.detail);
    // Without the other part.
    let alone: Vec<&str> = whole.lines().filter(|l| !l.contains("glue(")).collect();
    let alone = alone.join("\n").replace("pinion, other)", "pinion)");
    let said = teeth_of(&alone);
    assert_eq!(said.status, Status::Fail, "{}", said.detail);
}

// Value: protects=the pinion turns as it rolls, the right way and as far as the rack goes, so that the teeth it needs are asked
// for and no others; fails_when=it turns the other way or another amount; why_new=a pinion with a part of its teeth is right
// where the rest does not come to the rack; seam=check_motion
#[test]
fn the_teeth_of_the_pinion_that_come_to_the_rack_are_asked_for() {
    // The rack stands at +90 deg and goes 9.5 mm one way and 1 mm the other, which turns the pinion by 108.9 deg to the left
    // and 11.5 to the right. A tooth touches while its middle is within 9 + 24.65 deg of the rack: that of 126 deg to the
    // right of it is needed, that of 126 to the left is not.
    let without = |angle: &str| {
        let tooth = format!("move(rotate(move(box(2.5mm, 2.4mm, 5mm), 3.9mm, -1.2mm, -0.5mm), 0, 0, 1, {angle}), at, 2.85mm, 4mm)");
        let source = JAW
            .replace("RACK", "rack")
            .replace("PINION", &format!("cut(gear, {tooth})"));
        teeth_of(&source.replace("-9.5mm, 9.5mm", "-9.5mm, 1mm"))
    };
    let said = without("324deg");
    assert_eq!(said.status, Status::Fail, "{}", said.detail);
    let said = without("216deg");
    assert_eq!(said.status, Status::Pass, "{}", said.detail);
}

#[test]
fn the_finished_rack_needs_only_the_teeth_the_pivot_reaches() {
    // At r = 5 mm the pivot reaches ±1 mm. Tooth 6 (2π mm from home) is missed there,
    // but lies in the way at ±1.6 rad = ±8 mm.
    let source = JAW
        .replace(
            "RACK",
            "cut(rack, teeth(station(6) - 1.4mm, 2.8mm, 3mm, 9mm))",
        )
        .replace("PINION", "gear")
        .replace("hole(at)));", "hole(at)), -0.2rad, 0.2rad);");
    let short = teeth_of(&source);
    assert_eq!(short.status, Status::Pass, "{}", short.detail);
    let far = teeth_of(&source.replace("0.2rad", "1.6rad"));
    assert_eq!(far.status, Status::Fail, "{}", far.detail);
}
