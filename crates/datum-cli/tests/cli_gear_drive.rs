//! `gear_drive` through `datum assembly` with the real kernel: a machine of two gears that is whole.

use std::process::Command;

/// Two gears of 24 and 18 teeth on pins of a plate, under a cover that is glued on.
const GEARBOX: &str = r#"
struct Fit { d: Length }
fn main() {
    process fdm;
    let z = datum_z();
    let pin_a = cylinder(5mm, 4mm, z);
    let pin_b = move(cylinder(5mm, 4mm, z), 21.1mm, 0mm, 0mm);
    let post = move(cylinder(8mm, 5.4mm, z), 10.5mm, 30mm, -1mm);
    let plate = fuse(move(box(60mm, 60mm, 3mm), -20mm, -20mm, -4mm), move(cylinder(5mm, 5.2mm, z), 0mm, 0mm, -1.1mm),
        move(cylinder(5mm, 5.2mm, z), 21.1mm, 0mm, -1.1mm), post);
    let cover = move(box(60mm, 60mm, 3mm), -20mm, -20mm, 4.4mm);
    let seat = move(cylinder(8mm, 1mm, z), 10.5mm, 30mm, 4.4mm);
    let first = spur_gear(1mm, 24, 20deg, 4mm);
    let second = move(rotate(spur_gear(1mm, 18, 20deg, 4mm), 0, 0, 1, 10deg), 21.1mm, 0mm, 0mm);
    let a = cut(first, cylinder(5.6mm, 4mm, z));
    let b = cut(second, move(cylinder(5.6mm, 4mm, z), 21.1mm, 0mm, 0mm));
    glue(provide(plate.top, Fit { d: 8mm }, seat), provide(cover.under, Fit { d: 8mm }, seat));
    pivot(provide(plate.a, Fit { d: 5mm }, pin_a), provide(a.bore, Fit { d: 5.6mm }, pin_a), -10deg, 10deg);
    pivot(provide(plate.b, Fit { d: 5mm }, pin_b), provide(b.bore, Fit { d: 5.6mm }, pin_b));
    gear_drive(first, second);
    emit assembly(plate, a, b, cover);
}
"#;

fn assembly(name: &str, source: &str) -> (Option<i32>, String) {
    assembly_with(&["--brief"], name, source)
}

fn assembly_with(options: &[&str], name: &str, source: &str) -> (Option<i32>, String) {
    // (Tests side by side in one process may pick the same name.)
    static CALLS: std::sync::atomic::AtomicUsize = std::sync::atomic::AtomicUsize::new(0);
    let call = CALLS.fetch_add(1, std::sync::atomic::Ordering::Relaxed);
    let dir = std::env::temp_dir().join(format!(
        "datum_cli_gear_{name}_{}_{call}",
        std::process::id()
    ));
    std::fs::create_dir_all(&dir).expect("scratch dir");
    let file = dir.join("gearbox.datum");
    std::fs::write(&file, source).expect("write source");
    let out = Command::new(env!("CARGO_BIN_EXE_datum"))
        .arg("assembly")
        .args(options)
        .arg(&file)
        .env("NO_COLOR", "1")
        .output()
        .expect("run datum");
    let _ = std::fs::remove_dir_all(&dir);
    let text = [out.stdout, out.stderr].map(|t| String::from_utf8_lossy(&t).to_string());
    (out.status.code(), text.concat())
}

// Value: protects=a machine fails by its teeth alone, with the code at the call; fails_when=what the finished parts say
// is not told or does not count; why_new=new; seam=the program
#[test]
fn a_gearbox_passes_with_its_teeth_and_fails_without_them() {
    let (code, out) = assembly("whole", GEARBOX);
    assert_eq!(code, Some(0), "{out}");
    assert!(
        out.contains("PASS: gears `a` / `b` — the finished teeth hold each other over the whole way (-10.00° to 10.00°"),
        "{out}"
    );
    // By hand: 24 mm and 18 mm pitch circles 21.1 mm apart. cos a' = 21 cos 20 / 21.1 (a' = 20.733 deg), play
    // 2 * 21.1 * (inv a' - inv 20) = 0.0744 mm; working radii 21.1 * 24/42 and 21.1 * 18/42.
    assert!(
        out.contains(
            "24 teeth on 18, play 0.074mm (the first gear turns 0.35° in it, the second 0.47°)"
        ),
        "{out}"
    );
    assert!(
        out.contains("gears: turns for one turn of pivot #0: pivot #1 -1.3333"),
        "{out}"
    );
    // The second gear turned down to its root: nothing collides, nothing is loose, and nothing turns it.
    let smooth = GEARBOX.replace(
        "let b = cut(second,",
        "let b = cut(intersect(second, move(cylinder(15.4mm, 4mm, z), 21.1mm, 0mm, 0mm)),",
    );
    assert_ne!(smooth, GEARBOX);
    let (code, out) = assembly("smooth", &smooth);
    assert_eq!(code, Some(1), "{out}");
    for said in [
        "[E0526] Error: `gear_drive`: the teeth on the finished parts let go of each other",
        "gear_drive(first, second);",
        "error: a `gear_drive` lacks teeth where its gears need them",
    ] {
        assert!(out.contains(said), "{said:?} is not in:\n{out}");
    }
    assert!(!out.contains("PASS: gears"), "{out}");
}

// Value: protects=the second gear of a pair goes in along its own axis, its teeth between those of the one that is in;
// fails_when=the teeth of a gear that is in count as a wall round it; why_new=only the exit code said so; seam=the program
#[test]
fn a_gear_is_laid_between_the_teeth_of_the_one_that_is_in() {
    let (code, out) = assembly_with(&[], "order", GEARBOX);
    assert_eq!(code, Some(0), "{out}");
    for gear in ["a", "b"] {
        let lays = |l: &&str| l.contains(&format!("Lay `{gear}` onto its pin on `plate`"));
        let step = out.lines().find(lays);
        let step = step.unwrap_or_else(|| panic!("no step for `{gear}`: {out}"));
        assert!(step.ends_with("moving down (\u{2212}Z)."), "{step}");
    }
}

/// Whether the second gear of the gearbox with a tab below a roof is loose, with `range` in the place of the first pivot's one.
fn tab_is_loose(range: &str) -> bool {
    // The cover ends beside the second gear. That one has a tab, 1 mm off its middle to each side and 14 mm long, below a
    // roof that spans 8 mm to each side at 11 mm from the axis: it is below it as far as asin(7/14) = 30 deg.
    let source = GEARBOX
        .replace(
            "box(60mm, 60mm, 3mm), -20mm, -20mm, 4.4mm",
            "box(28mm, 60mm, 3mm), -20mm, -20mm, 4.4mm",
        )
        .replace(
            "let post = move(cylinder(8mm, 5.4mm, z), 10.5mm,",
            "let post = move(cylinder(8mm, 5.4mm, z), 0mm,",
        )
        .replace(
            "cylinder(8mm, 1mm, z), 10.5mm,",
            "cylinder(8mm, 1mm, z), 0mm,",
        )
        .replace(
            "0mm, -1.1mm), post);",
            "0mm, -1.1mm), post, move(box(2mm, 16mm, 8.3mm), 36.1mm, -8mm, -1.1mm), \
             move(box(6mm, 16mm, 2mm), 32.1mm, -8mm, 5.3mm));",
        )
        .replace(
            "let b = cut(second,",
            "let b = cut(fuse(second, move(box(14mm, 2mm, 0.8mm), 21.1mm, -1mm, 4mm)),",
        )
        .replace(
            "cylinder(5.6mm, 4mm, z), 21.1mm",
            "cylinder(5.6mm, 6mm, z), 21.1mm",
        );
    let (_, out) = assembly("tab", &source.replace(", -10deg, 10deg", range));
    assert!(out.contains("gears `a` / `b`"), "{out}");
    assert!(!out.contains("LOOSE: part #1"), "{out}");
    out.contains("LOOSE: part #2")
}

// Value: protects=a gear is held on its pin where the angles that its train gives it are held; fails_when=a gear without a
// range of its own counts as turning to any angle, or one that nothing bounds as standing; why_new=a tab under a roof was
// told loose; seam=retention
// The second gear turns 24/18 as far as the first one: 13.3 deg, 40 deg, or all the way round.
#[test]
fn a_gear_is_held_over_the_angles_that_its_train_gives_it() {
    assert!(!tab_is_loose(", -10deg, 10deg"));
}

#[test]
fn a_gear_is_not_held_where_its_train_turns_it_past_its_roof() {
    assert!(tab_is_loose(", -30deg, 30deg"));
}

#[test]
fn a_gear_without_a_range_is_not_held_by_its_angles() {
    assert!(tab_is_loose(""));
}

// Value: protects=gears of moved groups, by the name of a part or of the group, and of a gearbox that is there twice;
// fails_when=what a drive names is not carried over to the parts of the group; why_new=a drive that named a group was
// told to have no second gear; seam=into_machine
#[test]
fn gears_of_moved_groups_drive_each_other() {
    let is_whole = |name: &str, source: &str, gears: &[&str]| {
        let (code, out) = assembly(name, source);
        assert_eq!(code, Some(0), "{out}");
        for pair in gears {
            assert!(
                out.contains(&format!("PASS: gears {pair} — the finished teeth hold")),
                "{pair}: {out}"
            );
        }
    };
    let emit = "emit assembly(plate, a, b, cover);";
    let named = GEARBOX
        .replace("gear_drive(first, second);", "gear_drive(set, b);")
        .replace("    glue(", "    let spacer = move(cut(cylinder(8mm, 0.2mm, z), cylinder(5.6mm, 0.2mm, z)), 0mm, 0mm, 4mm);\n    \
             let set = move(rotate(union(a, spacer), 0, 0, 1, 0deg), 0mm, 0mm, 0mm);\n    \
             glue(provide(a.top, Fit { d: 8mm }, spacer), provide(spacer.under, Fit { d: 8mm }, spacer));\n    glue(")
        .replace(emit, "emit assembly(plate, set, b, cover);");
    is_whole("named", &named, &["`set/a` / `b`"]);
    // Two of them on one foot, the second one moved as a whole.
    let twice = GEARBOX
        .replace("fn main() {\n    process fdm;", "fn gearbox(foot: Solid, x: Length) -> Solid {")
        .replace("    glue(", "    let low = move(cylinder(8mm, 1mm, z), 10mm, 20mm, -4mm);\n    \
             glue(provide(foot.top, Fit { d: 8mm }, move(low, x, 0mm, 0mm)), provide(plate.low, Fit { d: 8mm }, low));\n    glue(")
        .replace(emit, "return union(plate, a, b, cover);");
    let twice = twice
        + "fn main() {\n    process fdm;\n    let foot = move(box(160mm, 60mm, 3mm), -20mm, -20mm, -7mm);\n    \
           emit assembly(foot, gearbox(foot, 0mm), move(gearbox(foot, 80mm), 80mm, 0mm, 0mm));\n}\n";
    is_whole("twice", &twice, &["`a` / `b`", "`move/a` / `move/b`"]);
}

// Value: protects=a machine with gears is swept as it is by itself beside another one with a load; fails_when=the load of
// the other machine has the poses of the gears settled by forces, so a range without an `at` is not swept; why_new=new;
// seam=the program
#[test]
fn a_load_on_another_machine_of_the_file_leaves_the_gears_swept() {
    let end = GEARBOX.rfind('}').expect("the end of main");
    let source = format!(
        "{}    let way = move(cylinder(2mm, 20mm, z), 0mm, 0mm, 300mm);
    let bed = move(box(40mm, 40mm, 5mm), -20mm, -20mm, 290mm);
    let sled = move(box(10mm, 10mm, 10mm), -5mm, -5mm, 300mm);
    rail(provide(bed.way, Fit {{ d: 2.4mm }}, way), provide(sled.way, Fit {{ d: 2mm }}, way), 0mm, 10mm, 0mm);
    load(provide(sled.top, Fit {{ d: 1mm }}, way), (0N, 0N, -5N));
    emit assembly(bed, sled);\n}}\n",
        &GEARBOX[..end]
    );
    let (_, out) = assembly("beside", &source);
    assert!(
        out.contains("PASS: motion of pivot #0 from -10.00° to 10.00°"),
        "{out}"
    );
}

// Value: protects=the shipped example is a whole machine: held, mounted, both drives swept, and it turns as Willis'
// formula says (both suns alike, so the carrier goes half of their sum, a planet 18 of 12 of what its sun turns against
// it); fails_when=a part of the example is loose, collides or has no way in, or a ratio is wrong; why_new=the examples'
// goldens only run `datum check`; seam=the program
#[test]
fn the_differential_of_the_examples_is_whole() {
    let example = include_str!("../../../examples/gear_differential.datum");
    let (code, out) = assembly("differential", example);
    assert_eq!(code, Some(0), "{out}");
    for line in [
        // The carrier turned once, the lower sun at rest; then the lower sun, the carrier at rest.
        "gears: turns for one turn of pivot #0: pivot #2 2.0000, pivot #3 1.5000, pivot #4 -1.5000\n",
        "gears: turns for one turn of pivot #1: pivot #2 -1.0000, pivot #3 -1.5000, pivot #4 1.5000\n",
        "PASS: motion of pivot #0 from 0.00° to 360.00°",
        "PASS: motion of pivot #1 from 0.00° to 360.00°",
        "ORDERED: ",
    ] {
        assert!(out.contains(line), "{line}: {out}");
    }
    assert_eq!(out.matches("PASS: gears ").count(), 3, "{out}");
}

// Value: protects=the shipped example is a whole machine: every part held, mounted and swept, and its two stages turn as
// Willis' formula says; fails_when=a part of the example is loose, collides or has no way in, or a ratio is wrong;
// why_new=the examples' goldens only run `datum check`, and no other test has a second stage on the first; seam=the program
#[test]
fn the_planetary_gearbox_of_the_examples_is_whole() {
    let example = include_str!("../../../examples/planetary_gearbox.datum");
    let (code, out) = assembly("planetary", example);
    assert_eq!(code, Some(0), "{out}");
    // For one turn of the hand, with the ring of 60 held: a cage that turns once goes with 1 + 60 / 24 = 3.5 turns of its
    // sun, and a planet of 18 turns 60 / 18 times on its pin. The second sun is on the first cage. So the crank turns
    // 3.5 * 3.5 times; the first cage on the shaft of the crank by the difference, 12.25 - 3.5; the planets of the first
    // stage 3.5 * 60 / 18 times.
    let (first, second) = ("11.6667", "3.3333");
    let turns = format!(
        "gears: turns for one turn of pivot #0: pivot #1 12.2500, pivot #2 8.7500, pivot #3 {first}, pivot #4 {first}, \
         pivot #5 {first}, pivot #6 {second}, pivot #7 {second}, pivot #8 {second}\n"
    );
    for line in [
        turns.as_str(),
        "PASS: motion of pivot #0 from 0.00° to 30.00°",
        "can move: 1 degree of freedom, driven by pivot #0; nothing else is free",
        "ORDERED: ",
    ] {
        assert!(out.contains(line), "{line}: {out}");
    }
    // Every planet with its sun and with the ring.
    assert_eq!(out.matches("PASS: gears ").count(), 12, "{out}");
}

// Value: protects=the shipped example is a whole machine: every part held, mounted and swept, its wheel turned by starts / teeth, the worm
// screwed in; fails_when=a part of the example is loose, collides or has no way in, or the ratio is wrong; why_new=the examples'
// goldens only run `datum check`; seam=the program
#[test]
fn the_worm_drive_of_the_examples_is_whole() {
    let example = include_str!("../../../examples/worm_drive.datum");
    let (code, out) = assembly_with(&[], "worm", example);
    assert_eq!(code, Some(0), "{out}");
    for line in [
        // One thread on 30 teeth.
        "1 start on 30 teeth",
        "gears: turns for one turn of pivot #0: pivot #1 0.0333\n",
        "PASS: motion of pivot #0 from 0.00° to 360.00°",
        "can move: 1 degree of freedom, driven by pivot #0; nothing else is free",
        // Half of the play of 2 * 0.15 mm, square to the flank: 0.15 * cos(5.04 deg) * cos(29.90 deg) = 0.1295 mm.
        "gap: `screw` / `wheel` — smallest gap seen 0.130mm",
        "ORDERED: ",
        // The wheel is 24 mm wide where the worm (10 mm) passes it, 31 mm away: sqrt(24^2 - 21^2) = 11.62 mm to either side of its
        // axis, and the thread reaches 9 mm to either side of the same line. A turn for every 1.5 pi mm.
        "Then screw it in, 4 turns and 135.",
        "° clockwise, while it slides on for 20.62 mm",
    ] {
        assert!(out.contains(line), "{line}: {out}");
    }
    assert_eq!(out.matches("PASS: gears ").count(), 1, "{out}");
}

#[test]
fn a_loaded_gear_report_states_the_ideal_mesh_assumption() {
    let loaded = GEARBOX
        .replace("-10deg, 10deg);", "-10deg, 10deg, 0deg);")
        .replace(
            "emit assembly",
            "load(provide(b.end, Fit { d: 1mm }, pin_b), (0N,0N,0N), (0N*1mm,0N*1mm,75N*1mm));
             emit assembly",
        );
    let (code, out) = assembly_with(&[], "loaded", &loaded);
    assert_eq!(code, Some(0), "{out}");
    assert!(out.contains("friction and worm self-locking"), "{out}");
    // Holding 75 N·mm on 18 teeth at a 24-tooth drive takes +100 N·mm.
    let torque = out.lines().find_map(|line| {
        line.strip_prefix("drive #0: ")?
            .split_once(" N·mm")?
            .0
            .parse::<f64>()
            .ok()
    });
    assert!(torque.is_some_and(|t| (t - 100.0).abs() < 0.00001), "{out}");
}

fn bevel_assembly(name: &str, source: &str, expected: i32) -> String {
    let (code, report) = assembly(name, source);
    assert_eq!(code, Some(expected), "{name}: {report}");
    report
}

fn bevel_pair(first: &str) -> String {
    format!(
        "struct Fit {{ d: Length }}
        fn post(d: Length, lo: Length, hi: Length) -> Solid {{
            return move(cylinder(d, hi - lo, datum_z()), 0mm, 0mm, lo);
        }}
        fn right(s: Solid) -> Solid {{ return rotate(s, 0, 1, 0, 90deg); }}
        fn spindle() -> Solid {{ return fuse(post(3mm, -1mm, 13mm), post(5mm, 2mm, 6.4mm)); }}
        fn miter() -> Solid {{
            return cut(bevel_gear(1mm, 18, 20deg, 4mm, 45deg, 0.1mm), post(3.6mm, 1mm, 12mm));
        }}
        fn collar() -> Solid {{ return cut(post(6mm, 10.3mm, 13mm), post(3.2mm, 10mm, 14mm)); }}
        fn main() {{
            process fdm;
            let frame = fuse(spindle(), right(spindle()));
            let a = {first};
            let b = right(rotate(miter(), 0, 0, 1, 10deg));
            let lid = collar();
            let cap = right(collar());
            let pin = post(3mm, 6.4mm, 10.3mm);
            let rod = Fit {{ d: 3mm }};
            let hole = Fit {{ d: 3.6mm }};
            pivot(provide(frame.pin, rod, pin), provide(a.bore, hole, pin), 0deg, 20deg);
            pivot(provide(frame.axle, rod, right(pin)), provide(b.bore, hole, right(pin)));
            gear_drive(a, b);
            let end = post(3mm, 10.3mm, 13mm);
            glue(provide(frame.end, rod, end), provide(lid.bore, rod, end));
            glue(provide(frame.tip, rod, right(end)), provide(cap.bore, rod, right(end)));
            emit assembly(frame, a, b, lid, cap);
        }}"
    )
}

// Value: protects=two stopped gears go on independently and roll without collision;
// fails_when=the sweep uses the wrong sense or a gear needs to go through the cap; why_new=bevel drive; seam=CLI
#[test]
fn bevel_stops_motion_and_mounting() {
    let src = bevel_pair("miter()");
    let report = bevel_assembly("mounted", &src, 0);
    // Virtual pitch radii 9 / cos 45, path per wheel sqrt((r+1)^2 - (r cos 20)^2) - r sin 20.
    assert!(
        report.contains("contact ratio 1.62") && report.contains("0.200mm"),
        "{report}"
    );
    assert!(report.contains("ORDERED: "), "{report}");
    let loose = src
        .replace("frame, a, b, lid, cap", "frame, a, b, cap")
        .replace(
            "glue(provide(frame.end, rod, end), provide(lid.bore, rod, end));",
            "",
        );
    let report = bevel_assembly("unheld", &loose, 1);
    assert!(report.contains("E0366"), "{report}");
}

// Value: protects=the driving range determines which finished teeth must be present;
// fails_when=the blank rather than the finished gear is read, or every tooth is demanded; why_new=bevel drive; seam=CLI
#[test]
fn bevel_finished_flanks_in_the_range() {
    let gap = "move(box(6mm, 2mm, 12mm), 5mm, -1mm, 0mm)";
    let other = bevel_pair(&format!("cut(miter(), rotate({gap}, 0, 0, 1, 180deg))"));
    bevel_assembly("other", &other, 0);
    for (name, tool) in [
        ("missing", gap),
        ("bore", "move(post(4mm, 1mm, 12mm), 8.4mm, 0.6mm, 0mm)"),
        ("short", "post(25mm, 0mm, 9.2mm)"),
    ] {
        let report = bevel_assembly(name, &bevel_pair(&format!("cut(miter(), {tool})")), 1);
        assert!(report.contains("E0526"), "{name}: {report}");
    }
    // Dressing the heel down to radius 9.3 leaves the entire profile at the toe.
    bevel_assembly(
        "dressed",
        &bevel_pair("intersect(miter(), post(18.6mm, 0mm, 12mm))"),
        0,
    );
    let report = bevel_assembly(
        "tips",
        &bevel_pair("intersect(miter(), post(12mm, 0mm, 12mm))"),
        1,
    );
    assert!(report.contains("E0526"), "{report}");
}

// Value: protects=the differential mounts, retains all seventeen parts and sweeps both inputs;
// fails_when=an output escapes or one of four pairs loses contact; why_new=bevel drive; seam=CLI
#[test]
fn bevel_differential() {
    let source = include_str!("../../../examples/bevel_differential.datum");
    let report = bevel_assembly("differential", source, 0);
    assert_eq!(report.matches("PASS: gears ").count(), 4, "{report}");
    assert!(report.contains("ORDERED: "), "{report}");
    for joint in [0, 1] {
        assert!(
            report.contains(&format!("PASS: motion of pivot #{joint} ")),
            "{report}"
        );
    }
}

// Value: protects=the end stops bound how far the tooth flanks must reach;
// fails_when=only the assembly pose is considered; why_new=bevel end float; seam=CLI
#[test]
fn bevel_outward_float_needs_contact() {
    // At 12.8 the stops let both gears move over 2.9 mm, more than the
    // total tooth depth of 2 modules even for just one shaft (2.9 sin 45).
    let wide = bevel_pair("miter()").replace("10.3mm", "12.8mm");
    let report = bevel_assembly("float", &wide, 3);
    // Equal outward travels h must satisfy 2 h sin 45 < 2 mm even at the heel.
    let limits = report
        .split_once("end float to at most ")
        .expect("travel limits")
        .1;
    let (a, b) = limits.split_once("mm and ").expect("one limit per shaft");
    let (b, _) = b.split_once("mm").expect("second travel in mm");
    assert_eq!(a, b, "{report}");
    let h = a.parse::<f64>().expect("travel in mm");
    assert!(h > 0.0 && h < 2.0_f64.sqrt(), "{report}");
}

// Value: protects=contact takes up play without jamming on inward shaft travel;
// fails_when=the threshold is hidden or the machine is refused; why_new=bevel end float; seam=CLI
#[test]
fn bevel_inward_float_takes_up_play() {
    // Toe play .2 (1 - 4/(9 sqrt 2)) divided by 2 sin 45 tan 20 - .1 cos 45 / (9 sqrt 2).
    let report = bevel_assembly("inward", &bevel_pair("miter()"), 0);
    assert!(
        report.contains("0.27mm of end float toward the mate takes up the play"),
        "{report}"
    );
}
