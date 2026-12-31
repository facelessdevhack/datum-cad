//! `worm` through the language, without the kernel: what it refuses, how far its wheel stands from it, and who refuses it by
//! name. (What it looks like and how it turns its wheel: `datum-occt/tests/gear_shapes.rs`.)

use datum_core::diag::Severity;
use datum_core::pipeline::{compile, CompileResult};

/// The one error of a design, which marks `place`.
fn refused(src: &str, r: &CompileResult, code: &str, place: &str) -> String {
    let errors: Vec<_> = r
        .diagnostics
        .iter()
        .filter(|d| d.severity == Severity::Error)
        .collect();
    assert_eq!(errors.len(), 1, "{src}: {:#?}", r.diagnostics);
    assert_eq!(errors[0].code.as_deref(), Some(code), "{src}");
    assert_eq!(&src[errors[0].span.start..errors[0].span.end], place);
    errors[0].message.clone()
}

// Value: protects=numbers that make no worm are refused with what to change; fails_when=one of them is built; why_new=`worm`
// is new; seam=none
#[test]
fn a_worm_that_cannot_be_is_refused_with_the_reason() {
    for (numbers, code, why) in [
        ("0mm, 1, 20deg, 16mm, 5deg", "E0404", "positive"),
        ("1mm, 1, 20deg, -16mm, 5deg", "E0404", "positive"),
        ("1mm, 0, 20deg, 16mm, 5deg", "E0404", "1 to 12 starts"),
        ("1mm, 13, 20deg, 16mm, 5deg", "E0404", "1 to 12 starts"),
        ("1mm, 1, 0deg, 16mm, 5deg", "E0404", "pressure angle"),
        ("1mm, 1, 20deg, 16mm, 0deg", "E0404", "0.5° to 45°"),
        ("1mm, 1, 20deg, 16mm, 46deg", "E0421", "at most 45°"),
        ("1mm, 1, 20deg, 16mm, -46deg", "E0421", "at most 45°"),
        // The pitch radius is 1 / (2 · tan 22°) = 1.238 mm, less than the 1.25 mm down to the roots.
        ("1mm, 1, 20deg, 16mm, 22deg", "E0404", "1.238mm"),
        // Along the axis the roots of a thread are π / 2 + 2 · 1.25 · tan 35° = 3.32 mm wide, the pitch is 3.14 mm.
        ("1mm, 2, 35deg, 16mm, 5deg", "E0404", "close before"),
        ("1mm, 3, 30deg, 12mm, 45deg", "E0404", "end in a point"),
        ("1mm, 1, 20deg, 16mm, 5deg, -0.1mm", "E0404", "backlash"),
        // Half of the thread: π / 4.
        ("1mm, 1, 20deg, 16mm, 5deg, 0.8mm", "E0404", "0.7853mm"),
        // 500 · π.
        ("1mm, 1, 20deg, 1600mm, 5deg", "E0404", "1570.7mm"),
    ] {
        let call = format!("worm({numbers})");
        let src = format!("fn main() {{ process fdm; emit {call}; }}");
        let said = refused(&src, &compile(&src), code, &call);
        assert!(said.contains(why), "{call}: {said}");
    }
    for numbers in [
        "1mm, 1, 20deg, 16mm, 5deg",
        "1mm, 12, 20deg, 16mm, -45deg, 0.5mm",
        "1mm, 1, 20deg, 1mm, 0.5deg",
    ] {
        let r = compile(&format!(
            "fn main() {{ process fdm; emit worm({numbers}); }}"
        ));
        assert!(r.accepted(), "{numbers}: {:#?}", r.diagnostics);
    }
}

// Value: protects=the wheel stands from its worm by the sum of the pitch radii, also when the worm is one piece with a
// thicker shaft; fails_when=the module is taken across the axis, or the shaft for the pitch circle; why_new=`worm` is new;
// seam=none
#[test]
fn center_distance_knows_the_pitch_radius_of_a_worm() {
    let ask = |of: &str| {
        format!(
            "fn main() {{
                process fdm;
                let screw = worm(1mm, 2, 20deg, 16mm, 10deg);
                let shaft = fuse(screw, move(cylinder(20mm, 5mm, datum_z()), 0mm, 0mm, -4mm));
                let wheel = helical_gear(1mm, 30, 20deg, 8mm, 10deg);
                let ring = ring_gear(1mm, 60, 20deg, 6mm, 72mm);
                let both = fuse(screw, move(spur_gear(1mm, 80, 20deg, 6mm), 0mm, 0mm, 16mm));
                ensure(center_distance({of}) == 20.671281820mm);
                emit union(screw, move(wheel, 60mm, 0mm, 0mm));
            }}"
        )
    };
    // 2 / (2 · tan 10°) + 15.
    for of in ["screw, wheel", "wheel, screw", "shaft, wheel"] {
        let r = compile(&ask(of));
        assert!(r.accepted(), "{of}: {:#?}", r.diagnostics);
    }
    for (of, why) in [
        ("screw, screw", "helical_gear"),
        ("screw, ring", "helical_gear"),
        ("both, wheel", "several"),
    ] {
        let src = ask(of);
        let place = format!("center_distance({of})");
        let said = refused(&src, &compile(&src), "E0312", &place);
        assert!(said.contains(why), "{said}");
    }
}

// Value: protects=`connect` and `rack_drive`, which know gears on parallel shafts and racks only, refuse a worm by its name;
// fails_when=the worm is placed beside its wheel like a spur gear, or is "no gear"; why_new=`worm` is new; seam=none
#[test]
fn who_does_not_know_worms_refuses_them_by_name() {
    let src = "struct GearMesh { module: Length, pa: Angle, teeth: Count }
        fn main() {
            process fdm;
            let screw = worm(1mm, 1, 20deg, 16mm, 5deg);
            let wheel = helical_gear(1mm, 30, 20deg, 8mm, 5deg);
            provide(screw.axis, GearMesh { module: 1mm, pa: 20deg, teeth: 1 });
            provide(wheel.axis, GearMesh { module: 1mm, pa: 20deg, teeth: 30 });
            connect(mesh(screw), mesh(wheel));
            emit assembly(screw, wheel);
        }";
    let place = "connect(mesh(screw), mesh(wheel))";
    let said = refused(src, &compile(src), "E0404", place);
    assert!(said.contains("`worm`"), "{said}");

    let drive = "fn main() {
            process fdm;
            let way = point_path([(0mm, 0mm, 0mm), (50mm, 1mm, 0mm), (100mm, 0mm, 0mm)], (0, 0, 1));
            let rack = rack_along(way, 1mm, 20deg, 4mm, (0mm, 6mm), (0, 1), 5mm, 95mm);
            let screw = worm(1mm, 1, 20deg, 16mm, 5deg);
            rack_drive(rack, screw);
            emit union(rack, screw);
        }";
    let said = refused(drive, &compile(drive), "E0526", "screw");
    assert!(said.contains("`worm`"), "{said}");
}
