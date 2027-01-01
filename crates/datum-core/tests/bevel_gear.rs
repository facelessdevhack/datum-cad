//! `bevel_gear` through the language, without the kernel: what it refuses, and who refuses it by name. (What it looks like and
//! how two of them roll: `datum-occt/tests/gear_shapes.rs`.)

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

// Value: protects=numbers that make no bevel gear are refused with what to change; fails_when=one of them is built;
// why_new=`bevel_gear` is new; seam=none
#[test]
fn a_bevel_gear_that_cannot_be_is_refused_with_the_reason() {
    for (numbers, why) in [
        ("0mm, 18, 20deg, 4mm, 45deg", "positive"),
        ("1mm, 18, 20deg, -4mm, 45deg", "positive"),
        ("1mm, 2, 20deg, 1mm, 45deg", "3 to 10000 teeth"),
        ("1mm, 1000000000, 20deg, 4mm, 45deg", "3 to 10000 teeth"),
        ("1mm, 18, 0deg, 4mm, 45deg", "pressure angle"),
        ("1mm, 18, 20deg, 4mm, 0deg", "1° to 85°"),
        ("1mm, 18, 20deg, 4mm, -45deg", "1° to 85°"),
        ("1mm, 18, 20deg, 4mm, 135deg", "1° to 85°"),
        // 80° and atan(2 · sin 80° / 12) = 9.32°.
        ("1mm, 12, 20deg, 1mm, 80deg", "89.32°"),
        // The cone is 18 / (2 · sin 45°) = 12.728 mm long, nine tenths of it are 11.455 mm.
        ("1mm, 18, 20deg, 11.5mm, 45deg", "11.455mm"),
        ("1mm, 40, 40deg, 4mm, 45deg", "close before"),
        ("1mm, 18, 20deg, 4mm, 45deg, -0.1mm", "backlash"),
        // Half of the tooth: π / 4.
        ("1mm, 40, 14.5deg, 4mm, 45deg, 0.8mm", "0.7853mm"),
    ] {
        let call = format!("bevel_gear({numbers})");
        let src = format!("fn main() {{ process fdm; emit {call}; }}");
        let said = refused(&src, &compile(&src), "E0404", &call);
        assert!(said.contains(why), "{call}: {said}");
    }
    for numbers in [
        "1mm, 18, 20deg, 4mm, 45deg",
        "1mm, 40, 14.5deg, 11mm, 45deg, 0.7mm",
        "1mm, 60, 20deg, 1mm, 85deg",
        "1mm, 12, 20deg, 1mm, 1deg",
        "1mm, 3, 20deg, 0.5mm, 45deg",
    ] {
        let r = compile(&format!(
            "fn main() {{ process fdm; emit bevel_gear({numbers}); }}"
        ));
        assert!(r.accepted(), "{numbers}: {:#?}", r.diagnostics);
    }
}

// Value: protects=who knows only gears on parallel shafts and racks refuses a bevel gear by its name; fails_when=it is placed
// beside its mate like a spur gear, has a distance to it, or is "no gear"; why_new=`bevel_gear` is new; seam=none
#[test]
fn who_does_not_know_bevel_gears_refuses_them_by_name() {
    let connected = "struct GearMesh { module: Length, pa: Angle, teeth: Count }
        fn main() {
            process fdm;
            let a = bevel_gear(1mm, 18, 20deg, 4mm, 45deg);
            let b = bevel_gear(1mm, 18, 20deg, 4mm, 45deg);
            provide(a.axis, GearMesh { module: 1mm, pa: 20deg, teeth: 18 });
            provide(b.axis, GearMesh { module: 1mm, pa: 20deg, teeth: 18 });
            connect(mesh(a), mesh(b));
            emit assembly(a, b);
        }";
    let distance = "fn main() {
            process fdm;
            let a = bevel_gear(1mm, 18, 20deg, 4mm, 45deg);
            let b = spur_gear(1mm, 18, 20deg, 4mm);
            ensure(center_distance(a, b) == 18mm);
            emit union(a, move(b, 40mm, 0mm, 0mm));
        }";
    let drive = "fn main() {
            process fdm;
            let way = point_path([(0mm, 0mm, 0mm), (50mm, 1mm, 0mm), (100mm, 0mm, 0mm)], (0, 0, 1));
            let rack = rack_along(way, 1mm, 20deg, 4mm, (0mm, 6mm), (0, 1), 5mm, 95mm);
            let a = bevel_gear(1mm, 18, 20deg, 4mm, 45deg);
            rack_drive(rack, a);
            emit union(rack, a);
        }";
    for (src, code, place, why) in [
        (
            connected,
            "E0404",
            "connect(mesh(a), mesh(b))",
            "`bevel_gear`",
        ),
        (distance, "E0312", "center_distance(a, b)", "bevel gears"),
        (drive, "E0526", "a", "`bevel_gear`"),
    ] {
        let said = refused(src, &compile(src), code, place);
        assert!(said.contains(why), "{said}");
    }
}
