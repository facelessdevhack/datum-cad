//! `ring_gear` through the language, without the kernel: what it refuses, how far a gear inside it stands from its
//! axis, and where `connect` puts the two. (What it looks like: `datum-occt/tests/gear_shapes.rs`.)

use datum_core::assembly::{build_graph, solve};
use datum_core::pipeline::{compile, CompileResult};

fn emitted(gear: &str) -> CompileResult {
    compile(&format!("fn main() {{ process fdm; emit {gear}; }}"))
}

/// The one error of a design, which marks `place`.
fn refused(src: &str, r: &CompileResult, code: &str, place: &str) -> String {
    let errors: Vec<_> = r
        .diagnostics
        .iter()
        .filter(|d| d.severity == datum_core::diag::Severity::Error)
        .collect();
    assert_eq!(errors.len(), 1, "{src}: {:#?}", r.diagnostics);
    assert_eq!(errors[0].code.as_deref(), Some(code), "{src}");
    if !place.is_empty() {
        assert_eq!(&src[errors[0].span.start..errors[0].span.end], place);
    }
    errors[0].message.clone()
}

// Value: protects=a design from before `ring_gear` that has a function of its own by that name stays what it was;
// fails_when=the builtin takes the name; why_new=designs with such a function exist, E0100 refused them;
// seam=typeck::is_yielding_builtin
#[test]
fn a_function_named_ring_gear_keeps_its_meaning() {
    let result = compile(
        "fn ring_gear(d: Length) -> Solid { return cylinder(d, 3mm, datum_z()); }\n\
         fn main() { process fdm; emit ring_gear(20mm); }\n",
    );
    assert!(result.accepted(), "{:#?}", result.diagnostics);
    let shapes = result.design.expect("a design").shapes;
    let is_ring =
        |s: &datum_core::ir::Shape| matches!(s.kind, datum_core::ir::ShapeKind::RingGear { .. });
    assert!(!shapes.iter().any(is_ring), "{shapes:#?}");
}

// Value: protects=numbers that make no ring are refused with what to change; fails_when=one of them is built;
// why_new=`ring_gear` is new; seam=none
#[test]
fn a_ring_that_cannot_be_is_refused_with_the_reason() {
    for (numbers, code, why) in [
        // The roots lie 1.25 modules outside the pitch circle: Ø 62.5.
        (
            "1mm, 60, 20deg, 6mm, 62.4mm",
            "E0404",
            "outer diameter of more than 62.50",
        ),
        ("1mm, 60, 20deg, 6mm, -72mm", "E0404", "outer diameter"),
        // inv 48.45° is more than a twelfth of half a turn and inv 20°.
        ("1mm, 6, 20deg, 6mm, 72mm", "E0404", "close before"),
        ("1mm, 60, 40deg, 6mm, 72mm", "E0404", "close before"),
        ("1mm, 0, 20deg, 6mm, 72mm", "E0404", "tooth"),
        (
            "1mm, 1000000000, 20deg, 6mm, 2000000000mm",
            "E0404",
            "at most 10000 teeth",
        ),
        ("-1mm, 60, 20deg, 6mm, 72mm", "E0404", "positive"),
        ("1mm, 60, 20deg, 0mm, 72mm", "E0404", "positive"),
        ("1mm, 60, 86deg, 6mm, 72mm", "E0404", "pressure angle"),
        ("1mm, 60, 20deg, 6mm, 72mm, 46deg", "E0421", "helix"),
        (
            "1mm, 60, 20deg, 6mm, 72mm, 0deg, -0.1mm",
            "E0404",
            "backlash",
        ),
        // Half of the tooth: π / 4.
        (
            "1mm, 60, 20deg, 6mm, 72mm, 0deg, 0.8mm",
            "E0404",
            "0.7853mm",
        ),
    ] {
        let call = format!("ring_gear({numbers})");
        let src = format!("fn main() {{ process fdm; emit {call}; }}");
        let said = refused(&src, &compile(&src), code, &call);
        assert!(said.contains(why), "{call}: {said}");
    }
    for numbers in [
        "1mm, 60, 20deg, 6mm, 62.6mm",
        "1mm, 7, 20deg, 6mm, 12mm",
        "1mm, 60, 20deg, 6mm, 72mm, -30deg, 0.7mm",
        // (However far its teeth turn: a screw.)
        "1mm, 20, 20deg, 400mm, 40mm, 45deg",
    ] {
        let r = emitted(&format!("ring_gear({numbers})"));
        assert!(r.accepted(), "{numbers}: {:#?}", r.diagnostics);
    }
}

// Value: protects=a gear stands in its ring by the difference of the pitch radii; fails_when=they are added, or a hub or
// housing round the ring is taken for its pitch circle; why_new=`ring_gear` is new; seam=none
#[test]
fn center_distance_is_the_difference_in_a_ring() {
    let ask = |of: &str| {
        format!(
            "fn main() {{
                process fdm;
                let ring = ring_gear(1mm, 60, 20deg, 6mm, 72mm);
                let planet = spur_gear(1mm, 18, 20deg, 6mm);
                let housing = fuse(ring, cut(cylinder(90mm, 6mm, datum_z()), move(cylinder(70mm, 8mm, datum_z()), 0mm, 0mm, -1mm)));
                let both = fuse(ring, move(spur_gear(1mm, 80, 20deg, 6mm), 0mm, 0mm, 6mm));
                let large = spur_gear(1mm, 60, 20deg, 6mm);
                ensure(center_distance({of}) == 21mm);
                emit union(ring, move(planet, 21mm, 0mm, 0mm));
            }}"
        )
    };
    for of in ["ring, planet", "planet, ring", "housing, planet"] {
        let r = compile(&ask(of));
        assert!(r.accepted(), "{of}: {:#?}", r.diagnostics);
    }
    for (of, why) in [
        ("ring, ring", "two ring gears"),
        ("ring, large", "inside"),
        ("both, planet", "several"),
    ] {
        let src = ask(of);
        let said = refused(
            &src,
            &compile(&src),
            "E0312",
            &format!("center_distance({of})"),
        );
        assert!(said.contains(why), "{said}");
    }
}

fn meshed(teeth: [u32; 2], gears: [&str; 2], connect: &str) -> String {
    format!(
        "struct GearMesh {{ module: Length, pa: Angle, teeth: Count }}
        fn main() {{
            process fdm;
            let a = {};
            let b = {};
            provide(a.axis, GearMesh {{ module: 1mm, pa: 20deg, teeth: {} }});
            provide(b.axis, GearMesh {{ module: 1mm, pa: 20deg, teeth: {} }});
            {connect};
            emit assembly(a, b);
        }}",
        gears[0], gears[1], teeth[0], teeth[1]
    )
}

const RING: &str = "ring_gear(1mm, 60, 20deg, 6mm, 72mm)";
const PLANET: &str = "spur_gear(1mm, 18, 20deg, 6mm)";

// Value: protects=`connect` puts a gear inside its ring, whichever is named first, at the difference of the pitch radii or
// the distance that is given; fails_when=it stands outside, at the sum; why_new=`ring_gear` is new; seam=none;
// no_claim=the teeth (`datum-occt/tests/gear_shapes.rs`)
#[test]
fn connect_puts_a_gear_inside_its_ring() {
    let mesh = "connect(mesh(a), mesh(b))";
    let closer = "connect(mesh(a), mesh(b), 20.9mm)";
    for (teeth, gears, connect, x) in [
        ([60, 18], [RING, PLANET], mesh, 21.0),
        ([18, 60], [PLANET, RING], mesh, -21.0),
        ([60, 18], [RING, PLANET], closer, 20.9),
        ([18, 60], [PLANET, RING], closer, -20.9),
    ] {
        let r = compile(&meshed(teeth, gears, connect));
        assert!(r.accepted(), "{:#?}", r.diagnostics);
        let design = r.design.unwrap();
        let graph = build_graph(&design);
        let placed = solve(&design, &graph).placement(1).expect("placed");
        assert!((placed.trans[0] - x).abs() < 1e-9, "{gears:?}: {placed:?}");
        assert!(placed.trans[1].abs() < 1e-9 && placed.trans[2].abs() < 1e-9);
    }
}

// Value: protects=what can never mesh is not connected; fails_when=two rings are put on one axis, or a gear with as many
// teeth as the ring at distance 0; why_new=`ring_gear` is new; seam=none
#[test]
fn connect_refuses_two_rings_and_a_gear_that_does_not_go_in() {
    for (teeth, gears, why) in [
        ([60, 60], [RING, RING], "two ring gears"),
        (
            [60, 60],
            [RING, "spur_gear(1mm, 60, 20deg, 6mm)"],
            "fewer teeth",
        ),
    ] {
        let connect = "connect(mesh(a), mesh(b))";
        let src = meshed(teeth, gears, connect);
        let said = refused(&src, &compile(&src), "E0404", "");
        assert!(said.contains(why), "{said}");
    }
}
