//! A limit on a drive's force or torque is judged over the travel of the machine, against levers
//! whose torque is known from the drawing.
#![cfg(feature = "occt")]

use std::process::Command;

const PLUNGER: &str = include_str!("../../../examples/spring_plunger.datum");

/// The lines of `datum verify` on the obligations, in the source's order.
fn obligations(source: &str) -> Vec<String> {
    let dir = tempfile::tempdir().unwrap();
    let file = dir.path().join("machine.datum");
    std::fs::write(&file, source).unwrap();
    let output = Command::new(env!("CARGO_BIN_EXE_datum"))
        .args(["verify", file.to_str().unwrap()])
        .env("DATUM_GATE_CACHE", "off")
        .output()
        .unwrap();
    let text = String::from_utf8(output.stdout).unwrap();
    let lines: Vec<String> = text
        .lines()
        .filter(|l| l.contains(" [fdm] — "))
        .map(str::to_string)
        .collect();
    let failed = lines.iter().any(|l| l.starts_with("FAIL"));
    if failed {
        assert_eq!(output.status.code(), Some(1), "{text}");
    }
    assert!(!lines.is_empty(), "{text}\n{:?}", output.stderr);
    lines
}

/// A lever of 50 mm on a pin, turned from -60 to 60 degrees and built at `at`, with a dead load
/// across it: it takes `hold * 50 mm * cos(turn)` to hold it.
fn lever(hold: f64, at: f64, limits: &[(&str, f64)]) -> String {
    let asked: String = limits
        .iter()
        .map(|(op, l)| format!("obligation(drive_torque(a, b) {op} {l:.3} * 1N * 1mm, fdm);\n"))
        .collect();
    format!(
        "struct Pin {{ d: Length }}
         fn lever(at: Angle) -> Part {{
             let post = fuse(move(box(20mm, 20mm, 4mm), -10mm, -10mm, 0mm), cylinder(8mm, 14mm, datum_z()));
             let bar = move(box(60mm, 10mm, 6mm), -8mm, -5mm, 6mm);
             let hole = move(cylinder(8.4mm, 8mm, datum_z()), 0mm, 0mm, 5mm);
             let arm = cut(bar, hole);
             let tip = move(cylinder(1mm, 1mm, datum_z()), 50mm, 0mm, 11mm);
             let a = provide(post.pin, Pin {{ d: 8mm }}, move(cylinder(8mm, 6mm, datum_z()), 0mm, 0mm, 6mm));
             let b = provide(arm.hub, Pin {{ d: 8.4mm }}, move(cylinder(8.4mm, 6mm, datum_z()), 0mm, 0mm, 6mm));
             pivot(a, b, -60deg, 60deg, at);
             load(provide(arm.tip, Pin {{ d: 1mm }}, tip), (0N, {:.3} * 1N, 0N));
             {asked}
             return assembly(post, arm);
         }}
         fn main() {{ process fdm; emit lever({at:.3} * 1deg); }}",
        -hold
    )
}

// Value: protects=a limit that is met where the machine is built and broken in the middle of the stroke fails, for a push and for a pull, and names the place; fails_when=only the built pose is judged, or the sign of the effort is dropped; why_new=no test judged an effort limit away from the built pose; seam=discharge/effort.rs over_travel on the settled samples; no_claim=does not say what lies between two samples
#[test]
fn a_limit_broken_in_the_middle_of_the_stroke_fails() {
    for (hold, broken, met) in [(10.0, "<=", ">="), (-10.0, ">=", "<=")] {
        let limit = 40.0 * hold;
        let far = 60.0 * hold;
        let lines = obligations(&lever(
            hold,
            -60.0,
            &[(broken, limit), (met, -limit), (broken, far), (met, limit)],
        ));
        // 250 N mm as built, 500 at 0 degrees.
        assert!(lines[0].starts_with("FAIL"), "{}", lines[0]);
        assert!(
            lines[0].ends_with("; with pivot #0 at 0.00°"),
            "{}",
            lines[0]
        );
        assert!(lines[0].contains("500N·mm"), "{}", lines[0]);
        for passing in &lines[1..3] {
            assert!(passing.starts_with("PASS"), "{passing}");
            assert!(
                passing.contains(
                    " poses over pivot #0 from -60.00° to 60.00°, not proven between them"
                ),
                "{passing}"
            );
        }
        // Broken where it is built, and nowhere by more than at the ends.
        assert!(lines[3].starts_with("FAIL"), "{}", lines[3]);
        assert!(lines[3].contains("250N·mm"), "{}", lines[3]);
    }
}

// Value: protects=over many loads, built turns and limits the verdict on a lever's torque is the one its formula gives over the whole range; fails_when=a sample is missed, a sign or a comparison is turned round, or a met limit fails; why_new=single designs do not try every combination of sign, side and place; seam=discharge/effort.rs judged against hold * 50 mm * cos(turn); no_claim=limits within 2 N mm of the extreme are not asked
#[test]
fn random_levers_agree_with_their_formula() {
    let mut seed: u64 = 0x5eed;
    let mut next = |lo: f64, hi: f64| {
        seed = seed
            .wrapping_mul(6364136223846793005)
            .wrapping_add(1442695040888963407);
        lo + (hi - lo) * ((seed >> 33) as f64 / (1u64 << 31) as f64)
    };
    for _ in 0..8 {
        let hold = next(2.0, 20.0) * if next(0.0, 1.0) < 0.5 { -1.0 } else { 1.0 };
        let at = next(-59.0, 59.0);
        // Over -60..60 degrees the cosine goes from 0.5 to 1.
        let mut ends = [25.0 * hold, 50.0 * hold];
        ends.sort_by(f64::total_cmp);
        let limits: Vec<(&str, f64)> = (0..8)
            .map(|k| {
                let near = ends[k / 2 % 2];
                let off = next(2.0, 200.0) * if next(0.0, 1.0) < 0.5 { -1.0 } else { 1.0 };
                (if k % 2 == 0 { "<=" } else { ">=" }, near + off)
            })
            .collect();
        for ((op, limit), line) in limits.iter().zip(obligations(&lever(hold, at, &limits))) {
            let holds = match *op {
                "<=" => ends[1] <= *limit,
                _ => ends[0] >= *limit,
            };
            let verdict = if holds { "PASS" } else { "FAIL" };
            assert!(line.starts_with(verdict), "{hold} N at {at}: {line}");
        }
    }
}

// Value: protects=where the effort is bounded over the whole travel the range decides, both of its ends with their sign, and the line names the motion; fails_when=the built value alone decides, or a bounded range is said to hold in the built position only; why_new=the certified range was printed and never judged; seam=EffortSweep::ends for a rail with one compression spring; no_claim=does not pin the wording of the numbers
#[test]
fn a_certified_range_decides_the_limit() {
    // 19.79 N as built; from -39.69 N at 1 mm to 0.10 N at 7 mm.
    let asked = [
        ("drive_force(g, c) >= -41N", "PASS"),
        ("drive_force(g, c) >= -39N", "FAIL"),
        ("drive_force(g, c) <= 1N", "PASS"),
        ("drive_force(g, c) <= 0N", "FAIL"),
        ("drive_force(g, c) <= -19N", "FAIL"),
        ("stop_reaction(stop) <= 1N", "PASS"),
        ("stop_reaction(stop) <= 0N", "PASS"),
    ];
    let text: String = asked
        .iter()
        .map(|(o, _)| format!("obligation({o}, fdm);\n"))
        .collect();
    let source = PLUNGER
        .replace("rail(g, c, 0mm, 8mm)", "rail(g, c, 1mm, 7mm, 4mm)")
        .replace("plunger(10N)", "plunger(20N)")
        .replace("obligation(stop_reaction(stop) >= 3N, fdm);", &text);
    let lines = obligations(&source);
    assert_eq!(lines.len(), asked.len(), "{lines:?}");
    for ((_, verdict), line) in asked.iter().zip(&lines) {
        assert!(line.starts_with(verdict), "{line}");
        if *verdict == "PASS" {
            let over = "; over rail #0 from 1.000mm to 7.000mm";
            assert!(line.ends_with(over), "{line}");
        }
    }
    assert!(
        lines[1].ends_with("; with rail #0 at 1.000mm"),
        "{}",
        lines[1]
    );
    assert!(
        lines[3].ends_with("; with rail #0 at 7.000mm"),
        "{}",
        lines[3]
    );
}

// Value: protects=the travel of every drive counts, also for the effort of another one: an arm that folds out loads the pivot that carries it; fails_when=only the drive the limit names is moved; why_new=no design had two drives of which one loads the other; seam=Machine::sweeps over all drives; no_claim=the combinations of two drives are not judged
#[test]
fn another_drive_can_break_the_limit() {
    let second = "let arm = move(box(60mm, 10mm, 6mm), -8mm, -5mm, 6mm);";
    let source = |limit: f64| {
        format!(
            "struct Pin {{ d: Length }}
             fn arms() -> Part {{
                 let pin = cylinder(8mm, 14mm, datum_z());
                 let post = fuse(move(box(20mm, 20mm, 4mm), -10mm, -10mm, 0mm), pin);
                 let hole = move(cylinder(8.4mm, 8mm, datum_z()), 0mm, 0mm, 5mm);
                 {second}
                 let first = fuse(cut(arm, hole), move(pin, 50mm, 0mm, 8mm));
                 let bar = rotate(cut(move(box(40mm, 10mm, 6mm), -8mm, -5mm, 6mm), hole), 0, 0, 1, 90deg);
                 let last = move(bar, 50mm, 0mm, 8mm);
                 let a = provide(post.pin, Pin {{ d: 8mm }}, move(cylinder(8mm, 6mm, datum_z()), 0mm, 0mm, 6mm));
                 let b = provide(first.hub, Pin {{ d: 8.4mm }}, move(cylinder(8.4mm, 6mm, datum_z()), 0mm, 0mm, 6mm));
                 pivot(a, b, -10deg, 10deg, 0deg);
                 let c = provide(first.pin, Pin {{ d: 8mm }}, move(cylinder(8mm, 6mm, datum_z()), 50mm, 0mm, 14mm));
                 let d = provide(last.hub, Pin {{ d: 8.4mm }}, move(cylinder(8.4mm, 6mm, datum_z()), 50mm, 0mm, 14mm));
                 pivot(c, d, -90deg, 0deg, 0deg);
                 let tip = move(cylinder(1mm, 1mm, datum_z()), 50mm, 30mm, 17mm);
                 load(provide(last.tip, Pin {{ d: 1mm }}, tip), (0N, 0N - 10N, 0N));
                 obligation(drive_torque(a, b) <= {limit:.1} * 1N * 1mm, fdm);
                 return assembly(post, first, last);
             }}
             fn main() {{ process fdm; emit arms(); }}"
        )
    };
    // 500 N mm as built, up to 544.5 over the first pivot and 800 over the second.
    let line = &obligations(&source(700.0))[0];
    assert!(line.starts_with("FAIL"), "{line}");
    assert!(line.contains("800N·mm"), "{line}");
    assert!(line.ends_with("; with pivot #1 at -90.00°"), "{line}");
    let line = &obligations(&source(900.0))[0];
    assert!(line.starts_with("PASS"), "{line}");
}

/// A lever of [`lever`] with 10 N across it, turned from `lo` to `hi` and built at `lo`.
fn lever_over(lo: f64, hi: f64, limit: &str) -> String {
    lever(10.0, lo, &[])
        .replace("-60deg, 60deg", &format!("{lo:.3} * 1deg, {hi:.3} * 1deg"))
        .replace(
            "return assembly",
            &format!("obligation({limit}, fdm);\nreturn assembly"),
        )
}

// Value: protects=the limit is judged at every pose the sweep settles and closer round the largest effort: 500 N mm at 0 degrees, 498.93 at the two starting samples beside it; fails_when=only the 17 starting samples are judged; why_new=the samples of the other tests hit the peak; seam=Machine::look_closer; no_claim=a second, higher peak between two fine steps
#[test]
fn a_limit_broken_between_the_starting_samples_fails() {
    // (The other range has its peak on no halving of a step.)
    for (lo, hi) in [(-56.25, 63.75), (-41.3, 72.9)] {
        let line = &obligations(&lever_over(
            lo,
            hi,
            "drive_torque(a, b) <= 499.5 * 1N * 1mm",
        ))[0];
        assert!(line.starts_with("FAIL"), "{line}");
        assert!(line.contains("500N·mm"), "{line}");
        assert!(
            line.ends_with("; with pivot #0 at 0.00°")
                || line.contains("at -0.0")
                || line.contains("at 0.0"),
            "{line}"
        );
        let line = &obligations(&lever_over(
            lo,
            hi,
            "drive_torque(a, b) <= 500.5 * 1N * 1mm",
        ))[0];
        assert!(line.starts_with("PASS"), "{line}");
    }
}

// Value: protects=of a machine with more drives than are settled finely none is left out, in whatever order they stand; fails_when=the drives past a bound are dropped and the limit passes on the built position; why_new=no design had nine drives; seam=Machine::sweeps; no_claim=what lies between the samples
#[test]
fn the_ninth_drive_is_judged_like_the_first() {
    let idle: String = (1..=8)
        .map(|k| {
            let y = 100 * k;
            format!(
                "let arm{k} = cut(move(box(30mm, 10mm, 6mm), -8mm, {y}mm - 5mm, 6mm), move(cylinder(8.4mm, 8mm, datum_z()), 0mm, {y}mm, 5mm));
                 pivot(provide(post.p{k}, Pin {{ d: 8mm }}, move(cylinder(8mm, 6mm, datum_z()), 0mm, {y}mm, 6mm)),
                       provide(arm{k}.hub, Pin {{ d: 8.4mm }}, move(cylinder(8.4mm, 6mm, datum_z()), 0mm, {y}mm, 6mm)), -10deg, 10deg, 0deg);\n"
            )
        })
        .collect();
    let posts: String = (1..=8)
        .map(|k| {
            let y = 100 * k;
            format!(", move(box(20mm, 104mm, 4mm), -10mm, {y}mm - 92mm, 0mm), move(cylinder(8mm, 14mm, datum_z()), 0mm, {y}mm, 0mm)")
        })
        .collect();
    let one = lever_over(-60.0, 60.0, "drive_torque(a, b) <= 400 * 1N * 1mm")
        .replace(
            "cylinder(8mm, 14mm, datum_z()));",
            &format!("cylinder(8mm, 14mm, datum_z()){posts});"),
        )
        .replace(
            "assembly(post, arm)",
            "assembly(post, arm, arm1, arm2, arm3, arm4, arm5, arm6, arm7, arm8)",
        );
    let loaded = "pivot(a, b,";
    let first = one.replace("load(", &format!("{idle}load("));
    let last = one.replace(loaded, &format!("{idle}{loaded}"));
    for (source, place) in [(first, "pivot #0"), (last, "pivot #8")] {
        let line = &obligations(&source)[0];
        assert!(
            line.starts_with("FAIL") && line.contains("500N·mm"),
            "{line}"
        );
        assert!(line.contains(&format!("; with {place} at ")), "{line}");
    }
}

// Value: protects=a pose that the motion check settles counts for the limit whatever else moves in the machine: a load on a path that bends to and fro takes 520 N mm at 45 mm, between two starting samples, and less than 515 at each of them; fails_when=a machine with more drives is judged at the starting samples alone; why_new=the lever of the test above has its peak beside the best starting sample; seam=Machine::sweeps for the drives that the motion check sweeps; no_claim=a drive past those
#[test]
fn a_peak_that_the_motion_check_settles_counts_beside_eight_other_drives() {
    // Along +Y, 20 degrees to +X, the other way from 45 mm on and back from 104.5 mm on.
    let (r, tilt) = (12.0, 20_f64.to_radians());
    let bend = 2.0 * r * tilt;
    let first = 45.0 - 0.5 * bend;
    let start = 52.0 - r * (1.0 - tilt.cos()) - first * tilt.sin();
    let lines = [first, 104.5 - 45.0 - bend, 160.001 - 104.5 - 0.5 * bend];
    let pin = |y: i32| format!("move(cylinder(8mm, 6mm, datum_z()), 0mm, {y}mm, 6mm)");
    let hole = |y: i32| format!("move(cylinder(8.4mm, 8mm, datum_z()), 0mm, {y}mm, 5mm)");
    let hub = |y: i32| pin(y).replace("8mm", "8.4mm");
    let (mut posts, mut idle, mut names) = (String::new(), String::new(), String::new());
    for k in 1..=7 {
        let y = -100 * k;
        posts += &format!(", move(box(20mm, 104mm, 4mm), -10mm, {y}mm - 8mm, 0mm), move(cylinder(8mm, 14mm, datum_z()), 0mm, {y}mm, 0mm)");
        idle += &format!(
            "let arm{k} = cut(move(box(30mm, 10mm, 6mm), -8mm, {y}mm - 5mm, 6mm), {});
             pivot(provide(post.p{k}, Pin {{ d: 8mm }}, {}), provide(arm{k}.hub, Pin {{ d: 8.4mm }}, {}), -10deg, 10deg, 0deg);\n",
            hole(y), pin(y), hub(y)
        );
        names += &format!(", arm{k}");
    }
    let lines = obligations(&format!(
        "struct Pin {{ d: Length }}
         fn machine() -> Part {{
             let post = fuse(move(box(20mm, 20mm, 4mm), -10mm, -10mm, 0mm), cylinder(8mm, 14mm, datum_z()){posts});
             let plate = cut(move(box(100mm, 170mm, 6mm), -8mm, -8mm, 6mm), {});
             let path = segment_path(({start:.6}mm, 0mm, 20mm), 70deg, [path_line({:.6}mm), path_turn(12mm, 40deg),
                 path_line({:.6}mm), path_turn(12mm, -40deg), path_line({:.6}mm)]);
             let car = on_path(move(box(4mm, 4mm, 4mm), -2mm, -2mm, -2mm), path, 0mm);
             let mark = on_path(cylinder(1mm, 1mm, datum_z()), path, 0mm);
             rail_along(plate, provide(car.way, Pin {{ d: 1mm }}, mark), path, 0mm, 160mm, 0mm);
             let a = provide(post.pin, Pin {{ d: 8mm }}, {});
             let b = provide(plate.hub, Pin {{ d: 8.4mm }}, {});
             pivot(a, b, 0deg, 1deg, 0deg);
             {idle}
             load(provide(car.load, Pin {{ d: 1mm }}, mark), (0N, -10N, 0N));
             obligation(drive_torque(a, b) <= 515 * 1N * 1mm, fdm);
             obligation(drive_torque(a, b) <= 521 * 1N * 1mm, fdm);
             return assembly(post, plate, car{names});
         }}
         fn main() {{ process fdm; emit machine(); }}",
        hole(0), lines[0], lines[1], lines[2], pin(0), hub(0)
    ));
    assert!(lines[0].starts_with("FAIL"), "{}", lines[0]);
    assert!(lines[0].contains("520N·mm"), "{}", lines[0]);
    assert!(
        lines[0].ends_with("; with rail_along #0 at 45.000mm"),
        "{}",
        lines[0]
    );
    assert!(lines[1].starts_with("PASS"), "{}", lines[1]);
}

// Value: protects=an effort is judged at every sample of the motion check and halfway between them, and one that the drive does not change is not searched for its largest value: two more poses show that; fails_when=the poses between the samples are left out, or 26 poses are settled for a level effort; why_new=no design had an unloaded drive with a limit; seam=Machine::sweeps and look_closer by the number of poses told; no_claim=none
#[test]
fn a_level_effort_is_not_searched() {
    let source = lever(10.0, 0.0, &[("<=", 5.0)]);
    let load = source.lines().find(|l| l.contains("load(")).unwrap();
    let dir = tempfile::tempdir().unwrap();
    let file = dir.path().join("machine.datum");
    std::fs::write(&file, source.replace(load, "").replace("60deg", "10deg")).unwrap();
    let output = Command::new(env!("CARGO_BIN_EXE_datum"))
        .args(["verify", file.to_str().unwrap()])
        .env("DATUM_GATE_CACHE", "off")
        .output()
        .unwrap();
    let text = String::from_utf8(output.stdout).unwrap();
    let before = |what: &str| -> usize {
        let rest = &text[..text.find(what).unwrap_or_else(|| panic!("{text}"))];
        let digits = rest.rsplit(|c: char| !c.is_ascii_digit()).next();
        digits.unwrap().parse().unwrap()
    };
    let samples = before(" samples, ");
    assert_eq!(
        before(" poses over pivot #0"),
        2 * samples - 1 + 2,
        "{text}"
    );
}

/// The plunger with its rail driven from 1 mm to `hi`, built at `at`.
fn driven_plunger(hi: &str, at: &str, limits: &str) -> String {
    PLUNGER
        .replace(
            "rail(g, c, 0mm, 8mm)",
            &format!("rail(g, c, 1mm, {hi}, {at})"),
        )
        .replace("plunger(10N)", "plunger(20N)")
        .replace("obligation(stop_reaction(stop) >= 3N, fdm);", limits)
}

// Value: protects=an effort that is not determined where the machine is built (a stop and the drive share it) is still judged along the travel; fails_when=the undetermined built pose ends the look; why_new=every other design has a determined built pose; seam=Limit::over_travel without a built effort; no_claim=none
#[test]
fn an_undetermined_built_effort_does_not_hide_a_broken_limit() {
    let source = |limit: &str| driven_plunger("8mm", "8mm", &format!("obligation({limit}, fdm);"));
    let line = &obligations(&source("drive_force(g, c) >= -39N"))[0];
    assert!(line.starts_with("FAIL"), "{line}");
    assert!(line.ends_with("; with rail #0 at 1.000mm"), "{line}");
    let line = &obligations(&source("drive_force(g, c) >= -41N"))[0];
    assert!(line.starts_with("INDETERMINATE"), "{line}");
}

// Value: protects=how hard a stop pushes at least is asked of the built position alone, and the line says so: a stop the drive leaves on the way is no fault; how hard it pushes at most counts all the way; fails_when=an open stop on the way fails the lower limit, or the upper one is judged as built only; why_new=no design drove a part off its stop; seam=Limit::everywhere; no_claim=none
#[test]
fn a_stop_that_the_drive_leaves_is_no_fault() {
    // Held down on its lower stop by a weak spring and 60 N where it is built, 8 mm open at the end.
    let source = |limits: &str| {
        driven_plunger("8mm", "1mm", limits)
            .replace("rail(g, c, 1mm, 8mm, 1mm)", "rail(g, c, 0mm, 6mm, 3mm)")
    };
    let lines = obligations(&source(
        "obligation(stop_reaction(stop) >= 0N, fdm);
         obligation(stop_reaction(stop) > 1N, fdm);
         obligation(stop_reaction(stop) <= 1N, fdm);",
    ));
    assert!(
        lines[0].ends_with("; in the built position only"),
        "{}",
        lines[0]
    );
    // Open where it is built: that is a fault there.
    assert!(lines[1].starts_with("FAIL"), "{}", lines[1]);
    assert!(
        !lines[2].contains("in the built position only"),
        "{}",
        lines[2]
    );
}

// Value: protects=a limit on a spring's force says that it was judged as built where something drives the machine, and does not where nothing does; fails_when=the line is silent about the travel; why_new=as above; seam=SpringForces::discharge; no_claim=none
#[test]
fn a_spring_force_says_where_it_was_judged() {
    let travel = include_str!("../../../examples/compression_spring_travel.datum");
    let still = include_str!("../../../examples/compression_spring.datum");
    let of = |source: &str| -> Vec<String> {
        let mut lines = obligations(source);
        lines.retain(|l| l.contains("spring_force"));
        assert!(!lines.is_empty());
        lines
    };
    for line in of(travel) {
        assert!(line.ends_with("; in the built position only"), "{line}");
    }
    for line in of(still) {
        assert!(!line.contains("in the built position only"), "{line}");
    }
}
