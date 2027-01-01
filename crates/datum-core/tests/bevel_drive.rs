//! Straight bevel pairs in the compiler and in the train of pivots.

use datum_core::assembly::build_graph;
use datum_core::gear_drive::turns_with;
use datum_core::pipeline::compile;

const MITER: &str = "bevel_gear(1mm, 18, 20deg, 4mm, 45deg, 0.1mm)";

fn pair(a: &str, b: &str, shafts: f64, phase: f64) -> String {
    format!(
        "struct Fit {{ d: Length }}
        fn main() {{
            process fdm;
            let frame = box(2mm, 2mm, 2mm);
            let a = {a};
            let b = rotate(rotate({b}, 0, 0, 1, {phase}deg), 0, 1, 0, {shafts}deg);
            let z = cylinder(2mm, 1mm, datum_z());
            let x = rotate(z, 0, 1, 0, {shafts}deg);
            pivot(provide(frame.left, Fit {{ d: 2mm }}, z), provide(a.hub, Fit {{ d: 2.6mm }}, z), 0deg, 60deg);
            pivot(provide(frame.right, Fit {{ d: 2mm }}, x), provide(b.hub, Fit {{ d: 2.6mm }}, x));
            gear_drive(a, b);
            emit assembly(frame, a, b);
        }}"
    )
}

fn refused(src: &str, code: &str, words: &[&str]) {
    let r = compile(src);
    let at = r
        .diagnostics
        .iter()
        .find(|d| d.code.as_deref() == Some(code));
    assert!(!r.accepted() && at.is_some(), "{src}\n{:#?}", r.diagnostics);
    let at = at.expect("the refusal");
    assert!(src[at.span.start..at.span.end].starts_with("gear_drive"));
    for word in words {
        assert!(
            at.message.contains(word),
            "missing {word} in {}",
            at.message
        );
    }
}

fn turns(src: &str) -> Vec<(usize, Vec<(usize, f64)>)> {
    let r = compile(src);
    assert!(r.accepted(), "{src}\n{:#?}", r.diagnostics);
    let design = r.design.expect("design");
    turns_with(&design, &build_graph(&design))
}

// Value: protects=the pitch cones share an apex, a generator and the pitch distances of both gears;
// fails_when=the sum of cone angles alone suffices; why_new=bevel drive; seam=source
#[test]
fn cones_must_roll_on_each_other() {
    let a = MITER.replace("18,", "20,");
    let b = MITER.replace("18,", "40,");
    refused(
        &pair(&a, &b, 90.0, 4.5),
        "E0526",
        &["cone distance", "26.565°", "63.435°"],
    );
    refused(
        &pair(MITER, MITER, 80.0, 10.0),
        "E0526",
        &["80.000°", "90.000°"],
    );
    refused(
        &pair(MITER, MITER, 0.0, 10.0),
        "E0526",
        &["0.000°", "90.000°"],
    );
    let away = format!("move({MITER}, 0mm, 0mm, 1mm)");
    refused(
        &pair(MITER, &away, 90.0, 10.0),
        "E0526",
        &["tips", "1.000", "0mm"],
    );
    for (from, to, wrong, right) in [
        ("1mm,", "2mm,", "2mm", "1mm"),
        ("20deg", "22deg", "22.000°", "20.000°"),
    ] {
        refused(
            &pair(MITER, &MITER.replacen(from, to, 1), 90.0, 10.0),
            "E0526",
            &[wrong, right],
        );
    }
    turns(&pair(MITER, &MITER.replace("4mm", "0.5mm"), 90.0, 10.0));
}

// Value: protects=phase repairs are signed about the second gear's own axis;
// fails_when=rotating both in the same sense appears to fix it; why_new=bevel drive; seam=source
#[test]
fn three_phases() {
    // At 18 teeth a gap is 10 degrees from a tooth. 4 + 3 needs 3 more, 4 + 9 needs 3 less.
    for (first, second, need) in [
        (0, 0.0, "10.0000°"),
        (4, 3.0, "by 3.0000°"),
        (4, 9.0, "by -3.0000°"),
    ] {
        let a = format!("rotate({MITER}, 0, 0, 1, {first}deg)");
        refused(&pair(&a, MITER, 90.0, second), "E0527", &[need]);
        turns(&pair(&a, MITER, 90.0, 10.0 - f64::from(first)));
    }
}

// Value: protects=the shared pitch normal gives opposite turns for intersecting axes in either order;
// fails_when=a ratio is read from the shaft angle or input order; why_new=bevel drive; seam=train
#[test]
fn opposite_turns_in_either_order() {
    // atan2(sin S, b/a + cos S) in degrees, with the other cone taking the rest.
    for (a, b, shafts, cone) in [
        (18, 18, 90.0, 45.0),
        (14, 28, 90.0, 26.565051177),
        (17, 23, 60.0, 25.050389317),
        (17, 30, 100.0, 31.756024405),
    ] {
        let gear = |n, angle| format!("bevel_gear(1mm, {n}, 20deg, 4mm, {angle}deg, 0.1mm)");
        let phase = if b % 2 == 0 {
            180.0 / f64::from(b)
        } else {
            0.0
        };
        let src = pair(&gear(a, cone), &gear(b, shafts - cone), shafts, phase);
        for src in [
            src.clone(),
            src.replace("gear_drive(a, b)", "gear_drive(b, a)"),
        ] {
            assert_eq!(
                turns(&src),
                vec![(0, vec![(1, -f64::from(a) / f64::from(b))])]
            );
        }
    }
}

// Value: protects=both backlashes cover the flank fit tolerance, and a short line of action is refused;
// fails_when=a zero gap or contact ratio below one is accepted; why_new=bevel drive; seam=source
#[test]
fn play_and_contact() {
    let tight = MITER.replace("0.1mm", "0mm");
    refused(
        &pair(&tight, &tight, 90.0, 10.0),
        "E0526",
        &["fit tolerance", "play", "0.0000mm"],
    );
    turns(&pair(&tight, MITER, 90.0, 10.0));
    turns(&pair(MITER, &tight, 90.0, 10.0));
    // Virtual pitch radii 1.5 / cos 45. Even base to base is just 2 r sin 20 / (pi cos 20) = 0.492 pitches.
    let few = "bevel_gear(1mm, 3, 20deg, 1mm, 45deg, 0.1mm)";
    refused(
        &pair(few, few, 90.0, 60.0),
        "E0526",
        &["contact ratio", "0.492", "1"],
    );
}

// Value: protects=unsupported mates and placements have names; fails_when=a cone is read as a spur;
// why_new=bevel drive; seam=source
#[test]
fn unsupported_pairs_are_named() {
    for other in [
        "spur_gear(1mm, 18, 20deg, 4mm)",
        "helical_gear(1mm, 18, 20deg, 4mm, 10deg)",
        "worm(1mm, 2, 20deg, 16mm, 10deg)",
        "ring_gear(1mm, 36, 20deg, 4mm, 44mm)",
    ] {
        let name = other.split('(').next().expect("gear name");
        for (a, b) in [(MITER, other), (other, MITER)] {
            refused(&pair(a, b, 90.0, 10.0), "E0526", &["bevel_gear", name]);
        }
    }
    let shifted = format!("move({MITER}, 0mm, 2mm, 0mm)");
    refused(
        &pair(MITER, &shifted, 90.0, 10.0),
        "E0526",
        &["axes", "2.000", "0mm"],
    );
    let flipped = format!("mirror({MITER}, 0, 1, 0)");
    refused(&pair(&flipped, MITER, 90.0, 10.0), "E0526", &["mirror"]);
}

// Value: protects=the four meshes leave both cage and half shaft free, with the other shaft following;
// fails_when=the pinions turn both outputs the same way relative to the cage; why_new=bevel differential; seam=train
#[test]
fn differential() {
    let src = std::fs::read_to_string("../../examples/bevel_differential.datum").expect("example");
    let r = compile(&src);
    assert!(r.accepted(), "{:#?}", r.diagnostics);
    assert_eq!(r.design.expect("design").gear_drives.len(), 4);
    let leaders = turns(&src);
    // Pivots 0, 1, 2 turn about the frame's +Z, respectively cage, lower and upper shaft.
    // One turn of either output against the cage subtracts one from the other, so b + t = 2 c.
    for (cage, lower) in [(1.0, 0.0), (1.0, 1.0), (1.0, 2.0), (0.0, -1.0)] {
        let mut upper = 0.0;
        for (drive, followers) in &leaders {
            let from = [cage, lower][*drive];
            for &(joint, by) in followers {
                if joint == 2 {
                    upper += from * by;
                }
            }
        }
        assert_eq!(lower + upper, 2.0 * cage);
    }
}

// Value: protects=the author and error references identify bevel pairs; fails_when=one omits them;
// why_new=bevel drive; seam=documentation
#[test]
fn bevel_references() {
    for doc in [
        include_str!("../../../LANGUAGE.md"),
        include_str!("../../../docs/AUTHORING.md"),
        include_str!("../../../docs/ERRORS.md"),
    ] {
        assert!(doc.contains("bevel_differential.datum") && doc.contains("gear_drive"));
    }
}

// Value: protects=the debug form in existing example snapshots; fails_when=a field appears on old gears;
// why_new=bevel drive; seam=recorded IR
#[test]
fn existing_gear_debug_is_unchanged() {
    let src = include_str!("../../../examples/planetary_gearbox.datum");
    let r = compile(src);
    let design = r.design.expect("planetary gearbox");
    let gear = &design.gear_drives[0].gears[0];
    assert!(!format!("{gear:#?}").contains("bevel"));
}

#[test]
fn bevel_holding_torque() {
    let src = pair(
        "bevel_gear(1mm, 14, 20deg, 4mm, 26.565051177deg, 0.1mm)",
        "bevel_gear(1mm, 28, 20deg, 4mm, 63.434948823deg, 0.1mm)",
        90.0,
        180.0 / 28.0,
    )
    .replace("0deg, 60deg);", "0deg, 60deg, 20deg);")
    .replace(
        "emit assembly",
        "load(provide(b.end, Fit { d: 2mm }, x),
            (0N,0N,0N),(200N*1mm,0N*1mm,0N*1mm)); emit assembly",
    );
    let report = compile(&src);
    assert!(report.accepted(), "{:?}", report.diagnostics);
    let design = report.design.expect("design");
    let graph = datum_core::assembly::build_graph(&design);
    let eq = datum_core::spring_statics::solve(&design, &graph, &[])
        .expect("settled")
        .expect("load");
    // The wheel's axis is +X and its turn is -14/28 of the driver's.
    let got = eq.drivers[0].effort.value().expect("unique");
    assert!((got - 100.0).abs() < 1e-5, "{got}");
}
