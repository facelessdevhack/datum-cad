//! `gear_drive` on shafts that cross: a worm with its wheel, and helical gears (kernel-free).

use datum_core::diag::Severity;
use datum_core::gear_drive::turns_with;
use datum_core::pipeline::compile;

/// A base with two pins that cross, and a gear on each: the first one on `Z`, the second one `distance` mm along `+X`, its
/// axis turned by `shaft` (deg) about `X`, the gear itself by `spin` about its own axis. Both are drawn from `z = -8 mm`.
struct Crossed<'a> {
    first: &'a str,
    second: &'a str,
    distance: f64,
    shaft: f64,
    spin: f64,
}

/// One start at 5° on 40 teeth: `1 / (2 · tan 5°) + 20` mm.
const WORM: Crossed<'static> = Crossed {
    first: "worm(1mm, 1, 20deg, 16mm, 5deg, 0.05mm)",
    second: "helical_gear(1mm, 40, 20deg, 16mm, 5deg, 0.05mm)",
    distance: 25.715026,
    shaft: 90.0,
    spin: 0.0,
};

impl Crossed<'_> {
    fn source(&self) -> String {
        let Crossed {
            first,
            second,
            distance: d,
            shaft,
            spin,
        } = self;
        format!(
            "struct Seat {{ d: Length }}\n\
             fn pin() -> Solid {{ return move(cylinder(4mm, 60mm, datum_z()), 0mm, 0mm, -30mm); }}\n\
             fn aside(s: Solid) -> Solid {{ return move(rotate(s, 1, 0, 0, {shaft}deg), {d}mm, 0mm, 0mm); }}\n\
             fn bored(s: Solid) -> Solid {{ return cut(s, move(cylinder(4.6mm, 40mm, datum_z()), 0mm, 0mm, -20mm)); }}\n\
             fn main() {{\n    process fdm;\n    let one = move({first}, 0mm, 0mm, -8mm);\n    \
             let other = aside(rotate(move({second}, 0mm, 0mm, -8mm), 0, 0, 1, {spin}deg));\n    \
             let base = fuse(pin(), aside(pin()), move(cylinder(76mm, 3mm, datum_z()), 0mm, 0mm, -28mm));\n    \
             let a = bored(one);\n    \
             let b = cut(other, aside(move(cylinder(4.6mm, 40mm, datum_z()), 0mm, 0mm, -20mm)));\n    \
             pivot(provide(base.a, Seat {{ d: 4mm }}, pin()), provide(a.c, Seat {{ d: 4.6mm }}, pin()), -180deg, 180deg);\n    \
             pivot(provide(base.b, Seat {{ d: 4mm }}, aside(pin())), provide(b.c, Seat {{ d: 4.6mm }}, aside(pin())));\n    \
             gear_drive(one, other);\n    emit assembly(base, a, b);\n}}\n"
        )
    }

    fn errors(&self) -> Vec<(String, String)> {
        let result = compile(&self.source());
        let errors = result
            .diagnostics
            .iter()
            .filter(|d| d.severity == Severity::Error);
        errors
            .map(|d| (d.code.clone().unwrap_or_default(), d.message.clone()))
            .collect()
    }

    /// The same, the second gear turned as the message says.
    fn in_mesh(self) -> Self {
        let errors = self.errors();
        let Some((code, why)) = errors.first() else {
            return self;
        };
        assert_eq!(code, "E0527", "{why}");
        let turn = why
            .split("Turn the second gear by ")
            .nth(1)
            .and_then(|w| w.split('°').next());
        let turn: f64 = turn.unwrap_or_else(|| panic!("{why}")).parse().unwrap();
        Crossed {
            spin: self.spin + turn,
            ..self
        }
    }

    /// How far the second gear turns for one turn of the first one, each about the axis of its pivot.
    fn turns(&self) -> f64 {
        assert_eq!(self.errors(), [], "{}", self.source());
        let design = compile(&self.source()).design.expect("a design");
        let graph = datum_core::assembly::build_graph(&design);
        let [(0, others)] = &turns_with(&design, &graph)[..] else {
            panic!("{:?}", turns_with(&design, &graph));
        };
        let [(1, wheel)] = others[..] else {
            panic!("{others:?}");
        };
        wheel
    }
}

// Value: protects=a worm in a machine turns its wheel by starts over teeth, the way the textbook has it; fails_when=`gear_drive`
// does not take a worm, or its teeth or the sign are wrong; why_new=worms in `gear_drive` are new; seam=none
// Expected: starts / teeth, + for a right hand in the pose of LANGUAGE.md (tried in the kernel), - for a left one.
#[test]
fn a_worm_turns_its_wheel_by_starts_over_teeth() {
    assert!((WORM.in_mesh().turns() - 1.0 / 40.0).abs() < 1e-12);
    let left = Crossed {
        first: "worm(1mm, 3, 20deg, 16mm, -10deg, 0.05mm)",
        second: "helical_gear(1mm, 30, 20deg, 16mm, -10deg, 0.05mm)",
        // 3 / (2 · tan 10°) + 15
        distance: 23.506923,
        ..WORM
    };
    assert!((left.in_mesh().turns() + 3.0 / 30.0).abs() < 1e-12);
}

// Value: protects=helical gears turn each other on crossed shafts, by the numbers across their teeth; fails_when=`gear_drive`
// compares the numbers as they are typed; why_new=crossed shafts are new; seam=none
// Expected: 18 / 24. Both of the right hand: seen along the line between the shafts each drives the other one away, so on
// shafts at 90° the first pushes -Y at the second one, which stands at +X with its +Z on -Y: + as with the worm.
#[test]
fn helical_gears_turn_each_other_on_crossed_shafts() {
    let square = Crossed {
        first: "helical_gear(1mm, 18, 20deg, 16mm, 45deg, 0.05mm)",
        second: "helical_gear(1mm, 24, 20deg, 16mm, 45deg, 0.05mm)",
        distance: 21.0,
        ..WORM
    };
    assert!((square.in_mesh().turns() - 0.75).abs() < 1e-12);
    // As typed 20° and 30° have not the same teeth; with the numbers of the message they have.
    let typed = Crossed {
        first: "helical_gear(1mm, 18, 20deg, 16mm, 20deg, 0.05mm)",
        second: "helical_gear(1mm, 24, 20deg, 16mm, 30deg, 0.05mm)",
        distance: 23.43401,
        shaft: -50.0,
        spin: 0.0,
    };
    let errors = typed.errors();
    let [(code, why)] = &errors[..] else {
        panic!("{errors:?}")
    };
    assert_eq!(code, "E0526");
    let given = |after: &str| -> String {
        let numbers = why.split(after).nth(1).and_then(|w| w.split('°').next());
        numbers
            .unwrap_or_else(|| panic!("{why}"))
            .replace(" at ", ", {z}, ")
            + "deg"
    };
    let [a, b] = ["the first gear module ", "the second gear module "].map(given);
    let a = format!(
        "helical_gear({}, 16mm, 20deg, 0.05mm)",
        a.replace("{z}", "18")
    );
    let b = format!(
        "helical_gear({}, 16mm, 30deg, 0.05mm)",
        b.replace("{z}", "24")
    );
    let right = Crossed {
        first: &a,
        second: &b,
        ..typed
    };
    assert!((right.in_mesh().turns().abs() - 0.75).abs() < 1e-12);
}

// Value: protects=pairs with a worm that cannot mesh are refused by name; fails_when=a worm is taken for a gear on a parallel
// shaft; why_new=worms in `gear_drive` are new; seam=none
#[test]
fn a_worm_that_cannot_turn_the_other_gear_is_refused() {
    let refused = |of: Crossed, words: &[&str]| {
        let errors = of.errors();
        let [(code, why)] = &errors[..] else {
            panic!("{errors:?}")
        };
        assert_eq!(code, "E0526", "{why}");
        for word in words {
            assert!(why.contains(word), "{word:?} is not in: {why}");
        }
    };
    refused(Crossed { shaft: 0.0, ..WORM }, &["parallel", "worm"]);
    refused(
        Crossed {
            second: WORM.first,
            ..WORM
        },
        &["both gears are worms"],
    );
    refused(
        Crossed {
            second: "ring_gear(1mm, 40, 20deg, 16mm, 60mm, 5deg)",
            ..WORM
        },
        &["ring gear", "worm"],
    );
    refused(
        Crossed {
            second: "helical_gear(1mm, 40, 20deg, 16mm, -5deg)",
            ..WORM
        },
        &["helix angle of 5.0000°"],
    );
    refused(
        Crossed {
            second: "helical_gear(1mm, 40, 20deg, 16mm, 6deg)",
            ..WORM
        },
        &["second gear module 1.001"],
    );
}

#[test]
fn worm_holding_torque() {
    let pair = Crossed {
        second: "helical_gear(1mm, 30, 20deg, 16mm, 5deg, 0.05mm)",
        distance: 15.0 + 0.5 / 5f64.to_radians().tan(),
        ..WORM
    }
    .in_mesh();
    let src = pair
        .source()
        .replace("-180deg, 180deg);", "-180deg, 180deg, 30deg);")
        .replace(
            "emit assembly",
            "load(provide(b.end, Seat { d: 4mm }, aside(pin())),
            (0N,0N,0N),(0N*1mm,300N*1mm,0N*1mm)); emit assembly",
        );
    let report = compile(&src);
    assert!(report.accepted(), "{:?}", report.diagnostics);
    let design = report.design.expect("design");
    let graph = datum_core::assembly::build_graph(&design);
    let eq = datum_core::spring_statics::solve(&design, &graph, &[])
        .expect("settled")
        .expect("load");
    // +Y is -300 N·mm on the wheel's -Y axis. One start on 30 teeth needs +10.
    let got = eq.drivers[0].effort.value().expect("unique");
    assert!((got - 10.0).abs() < 1e-5, "{got}");
}
