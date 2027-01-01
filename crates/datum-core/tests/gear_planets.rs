//! `gear_drive` with ring gears: what turns, what is refused (kernel-free).

use datum_core::gear_drive::turns_with;
use datum_core::pipeline::compile;

/// A base, a carrier that turns on it, and on the carrier a planet of 18 teeth in a ring gear of 60 round a sun of 24,
/// module 1. `held`: which of the two is a piece with the base; the other one has a pivot of its own.
struct Planetary<'a> {
    held: &'a str,
    ring: &'a str,
    sun: &'a str,
    planet: &'a str,
    /// How far the planet stands from the axis (mm) and is turned (deg).
    distance: f64,
    spin: f64,
}

const PLAIN: Planetary<'static> = Planetary {
    held: "ring",
    ring: "ring_gear(1mm, 60, 20deg, 6mm, 76mm, 0deg, 0.05mm)",
    sun: "rotate(spur_gear(1mm, 24, 20deg, 6mm, 0.05mm), 0, 0, 1, 7.5deg)",
    planet: "spur_gear(1mm, 18, 20deg, 6mm, 0.05mm)",
    distance: 21.0,
    spin: 0.0,
};

impl Planetary<'_> {
    fn source(&self) -> String {
        let Planetary {
            held,
            ring,
            sun,
            planet,
            distance: d,
            spin,
        } = self;
        let free = if *held == "ring" { "sun" } else { "ring" };
        format!(
            "struct Seat {{ d: Length }}\n\
             fn pin(x: Length) -> Solid {{ return move(cylinder(4mm, 60mm, datum_z()), x, 0mm, -30mm); }}\n\
             fn bored(s: Solid) -> Solid {{ return cut(s, move(cylinder(4.6mm, 40mm, datum_z()), 0mm, 0mm, -20mm)); }}\n\
             fn main() {{\n    process fdm;\n    let ring = {ring};\n    let sun = {sun};\n    \
             let base = fuse(pin(0mm), move(cylinder(76mm, 3mm, datum_z()), 0mm, 0mm, -10mm), {held});\n    \
             let carrier = fuse(bored(move(cylinder(60mm, 3mm, datum_z()), 0mm, 0mm, 10mm)), pin({d}mm));\n    \
             let teeth = {planet};\n    let planet = move(rotate(bored(teeth), 0, 0, 1, {spin}deg), {d}mm, 0mm, 0mm);\n    \
             let free = bored({free});\n    \
             pivot(provide(base.c, Seat {{ d: 4mm }}, pin(0mm)), provide(carrier.c, Seat {{ d: 4.6mm }}, pin(0mm)), -180deg, 180deg);\n    \
             pivot(provide(base.f, Seat {{ d: 4mm }}, pin(0mm)), provide(free.f, Seat {{ d: 4.6mm }}, pin(0mm)));\n    \
             pivot(provide(carrier.p, Seat {{ d: 4mm }}, pin({d}mm)), provide(planet.p, Seat {{ d: 4.6mm }}, pin({d}mm)));\n    \
             gear_drive(sun, planet);\n    gear_drive(ring, planet);\n    emit assembly(base, carrier, free, planet);\n}}\n"
        )
    }

    /// The turns of the free gear and of the planet on its pin for one of the carrier.
    fn turns(&self) -> [f64; 2] {
        let source = self.source();
        let result = compile(&source);
        assert!(result.accepted(), "{:#?}\n{source}", result.diagnostics);
        let design = result.design.expect("a design");
        let graph = datum_core::assembly::build_graph(&design);
        let [(0, others)] = &turns_with(&design, &graph)[..] else {
            panic!("{:?}", turns_with(&design, &graph));
        };
        let [(1, free), (2, planet)] = others[..] else {
            panic!("{others:?}");
        };
        [free, planet]
    }

    fn refused(&self, code: &str, says: &[&str]) -> String {
        let source = self.source();
        let result = compile(&source);
        let errors = result.diagnostics.iter();
        let errors: Vec<_> = errors
            .filter(|d| d.severity == datum_core::diag::Severity::Error)
            .collect();
        let [error] = &errors[..] else {
            panic!("expected {code} alone, got {errors:#?}\n{source}");
        };
        assert_eq!(error.code.as_deref(), Some(code), "{}", error.message);
        for word in says {
            let message = &error.message;
            assert!(message.contains(word), "{word:?} is not in: {message}");
        }
        error.message.clone()
    }
}

// Value: protects=a ring gear turns its planet the same way, and trains with one turn by Willis; fails_when=the ring is
// counted as an outer gear; why_new=ring gears are new; seam=Pitch::senses
// Expected: Willis, (sun - carrier) / (ring - carrier) = -60 / 24; the planet rolls 60 / 18 or 24 / 18 against the carrier.
#[test]
fn a_planetary_gearbox_turns_as_willis_has_it() {
    let near = |got: [f64; 2], want: [f64; 2]| {
        assert!(
            (got[0] - want[0]).abs() < 1e-12 && (got[1] - want[1]).abs() < 1e-12,
            "{got:?}, {want:?}"
        );
    };
    near(PLAIN.turns(), [1.0 + 60.0 / 24.0, -60.0 / 18.0]);
    let sun_held = Planetary {
        held: "sun",
        ..PLAIN
    };
    near(sun_held.turns(), [1.0 + 24.0 / 60.0, 24.0 / 18.0]);
}

#[test]
fn a_ring_gear_is_asked_for_its_own_distance_phase_and_teeth() {
    let with = |planet, distance, spin| Planetary {
        planet,
        distance,
        spin,
        ..PLAIN
    };
    // (Both gears of the planet are wrong then: the sun is taken away.)
    let alone = |of: Planetary, says: &[&str], code: &str| {
        let source = of.source().replace("gear_drive(sun, planet);", "");
        let result = compile(&source);
        let found: Vec<_> = result
            .diagnostics
            .iter()
            .filter_map(|d| d.code.as_deref())
            .collect();
        assert!(found.contains(&code), "{found:?} without {says:?}");
        let error = result
            .diagnostics
            .iter()
            .find(|d| d.code.as_deref() == Some(code))
            .expect("found");
        for word in says {
            assert!(
                error.message.contains(word),
                "{word:?} is not in: {}",
                error.message
            );
        }
    };
    let planet = PLAIN.planet;
    alone(
        with(planet, 21.2, 0.0),
        &["30.0000mm - 9.0000mm = 21.0000mm", "closer"],
        "E0526",
    );
    alone(with(planet, 21.0, 10.0), &["a tooth on a tooth"], "E0527");
    alone(
        with("spur_gear(1mm, 60, 20deg, 6mm)", 21.0, 0.0),
        &["fewer"],
        "E0526",
    );
}

// Value: protects=a planet that no turn fits is one error, with the places for it; fails_when=sun and ring are told one by
// one; why_new=new; seam=phase_diagnostics
// Expected: the sun stands 2 degrees past the place for it: 24 * 2 / 84 = 0.5714 degrees, or one place (360 / 84) back.
#[test]
fn a_planet_at_a_wrong_place_is_told_once_with_the_right_ones() {
    let sun = PLAIN.sun.replace("7.5deg", "9.5deg");
    let wrong = Planetary {
        sun: &sun,
        distance: 20.99,
        ..PLAIN
    };
    wrong.refused(
        "E0527",
        &[
            "no turn of it fits both",
            "every 4.2857°",
            "0.5714°",
            "-3.7143°",
        ],
    );
}

// Value: protects=the two forms of the days before `ring_gear` and `backlash` are answered with these words; fails_when=
// they fall to an error about frames or flanks; why_new=new; seam=eval_gear_drive
#[test]
fn a_disc_cut_with_a_gear_and_turned_copies_are_pointed_to_the_words_for_them() {
    let cut = Planetary {
        ring: "cut(cylinder(76mm, 6mm, datum_z()), move(spur_gear(1mm, 60, 20deg, 8mm), 0mm, 0mm, -1mm))",
        ..PLAIN
    };
    cut.refused("E0526", &["CUT with a gear", "`ring_gear("]);
    let copies = "intersect(rotate(spur_gear(1mm, 18, 20deg, 6mm), 0, 0, 1, 0.3deg), \
                  rotate(spur_gear(1mm, 18, 20deg, 6mm), 0, 0, 1, -0.3deg))";
    let thinned = Planetary {
        planet: copies,
        ..PLAIN
    };
    thinned.refused("E0526", &["turned copies", "`backlash`"]);
    // One gear, cut to itself.
    let source = PLAIN.source().replace(
        &format!("let teeth = {};", PLAIN.planet),
        "let g = spur_gear(1mm, 18, 20deg, 6mm); let teeth = intersect(rotate(g, 0, 0, 1, 0.3deg), rotate(g, 0, 0, 1, -0.3deg));",
    );
    let result = compile(&source);
    let said = result
        .diagnostics
        .iter()
        .find(|d| d.code.as_deref() == Some("E0526"));
    assert!(said.expect("an error").message.contains("`backlash`"));
    // A gear that a tool of the shape of a gear only touches elsewhere is still that gear.
    let keyed = Planetary {
        planet: "cut(spur_gear(1mm, 18, 20deg, 6mm, 0.05mm), move(cylinder(6mm, 2mm, datum_z()), 0mm, 0mm, 5mm))",
        ..PLAIN
    };
    keyed.turns();
}

// Value: protects=the numbers typed into a `GearMesh` are those of the drawn gear; fails_when=`connect` believes them; why_new=
// #700; seam=not_as_drawn; no_claim=which of several gears of a part is meant
#[test]
fn a_gear_mesh_that_says_other_teeth_than_are_drawn_is_refused() {
    let with = |first: &str, says: &str, second: &str| {
        format!(
            "struct GearMesh {{ module: Length, pa: Angle, teeth: Count }}\nfn main() {{ process fdm;\n    \
             let a = bore_hole({first}, 5mm, datum_z()); let b = bore_hole({second}, 5mm, datum_z());\n    \
             provide(a.axis, GearMesh {{ module: 1mm, pa: 20deg, teeth: {says} }}); \
             provide(b.axis, GearMesh {{ module: 1mm, pa: 20deg, teeth: 25 }});\n    \
             connect(mesh(a), mesh(b)); emit assembly(a, b); }}\n"
        )
    };
    let second = "spur_gear(1mm, 25, 20deg, 5mm)";
    let right = "spur_gear(1mm, 21, 20deg, 5mm)";
    assert_eq!(errors(&with(right, "21", second)), []);
    // A gear that nobody drew: a bought one stands for itself.
    assert_eq!(
        errors(&with("cylinder(23mm, 5mm, datum_z())", "31", second)),
        []
    );
    for (first, says, drawn) in [
        (right, "31", "21 teeth of module 1mm at 20.000°"),
        ("spur_gear(1.5mm, 21, 20deg, 5mm)", "21", "module 1.5mm"),
        ("spur_gear(1mm, 21, 25deg, 5mm)", "21", "at 25.000°"),
        ("helical_gear(1mm, 21, 20deg, 5mm, 15deg)", "22", "21 teeth"),
    ] {
        let found = errors(&with(first, says, second));
        let [(code, message)] = &found[..] else {
            panic!("{first} {says}: {found:?}");
        };
        assert_eq!(code, "E0405");
        assert!(
            message.contains(&format!("says {says} teeth")) && message.contains(drawn),
            "{message}"
        );
    }
}

// Expected: half of a tooth at its root is pi / 2z + inv(a) - inv(a at the root) of a turn's angle, worked out by hand:
// 1.04 of the pitch for 100 teeth at 35 degrees, 0.98 at 32.
#[test]
fn teeth_that_overlap_at_their_roots_are_refused() {
    let code = |gear: &str| {
        let source = format!("fn main() {{ process fdm; emit {gear}; }}");
        let result = datum_core::pipeline::compile(&source);
        let design = result.design.expect("a design");
        let mut backend = datum_core::geom::StubBackend::new();
        let built = datum_core::geom::lower(&design, &mut backend);
        built
            .err()
            .map(|all| all[0].clone())
            .map(|d| (d.code.clone().unwrap_or_default().to_string(), d.message))
    };
    for gear in [
        "spur_gear(1mm, 100, 35deg, 5mm)",
        "helical_gear(1mm, 100, 35deg, 5mm, 10deg)",
    ] {
        let (code, message) = code(gear).expect("overlapping teeth");
        assert_eq!(code, "E0404", "{message}");
        assert!(message.contains("overlap at their roots"), "{message}");
    }
    for gear in [
        "spur_gear(1mm, 100, 32deg, 5mm)",
        "spur_gear(1mm, 20, 35deg, 5mm)",
        "spur_gear(1mm, 8, 30deg, 5mm)",
    ] {
        assert!(code(gear).is_none(), "{gear}");
    }
}

/// What `compile` says is wrong: the code and the message of each error.
fn errors(source: &str) -> Vec<(String, String)> {
    let result = compile(source);
    let errors = (result.diagnostics.iter())
        .filter(|d| d.severity == datum_core::diag::Severity::Error)
        .map(|d| {
            (
                d.code.clone().unwrap_or_default().to_string(),
                d.message.clone(),
            )
        });
    errors.collect()
}

/// Two parts with a `GearMesh` of module 1 at 20 degrees each, put together by `connect`.
fn connected([first, one]: [&str; 2], [second, other]: [&str; 2]) -> String {
    format!(
        "struct GearMesh {{ module: Length, pa: Angle, teeth: Count }}\nfn main() {{ process fdm;\n    \
         let a = {first};\n    let b = {second};\n    \
         provide(a.axis, GearMesh {{ module: 1mm, pa: 20deg, teeth: {one} }}); \
         provide(b.axis, GearMesh {{ module: 1mm, pa: 20deg, teeth: {other} }});\n    \
         connect(mesh(a), mesh(b)); emit assembly(a, b); }}\n"
    )
}

// Value: protects=of several gears in one part the one that a `GearMesh` names by all of its numbers says how the mate stands;
// fails_when=the pressure angle is left out of the choice; why_new=found by a second reader; seam=gear_mates
// Expected: 60 and 18 teeth of module 1: 30 - 9 = 21 mm in the ring, 39 mm beside the other gear.
#[test]
fn a_gear_mesh_means_the_gear_that_has_its_pressure_angle() {
    let two = |ring: &str, spur: &str| {
        format!(
            "fuse(ring_gear(1mm, 60, {ring}, 5mm, 72mm), move(spur_gear(1mm, 60, {spur}, 5mm), 0mm, 0mm, 5mm))"
        )
    };
    let planet = ["spur_gear(1mm, 18, 20deg, 5mm)", "18"];
    for (part, right) in [(two("20deg", "25deg"), 21.0), (two("25deg", "20deg"), 39.0)] {
        let result = compile(&connected([&part, "60"], planet));
        assert!(result.accepted(), "{:#?}", result.diagnostics);
        let design = result.design.expect("a design");
        let graph = datum_core::assembly::build_graph(&design);
        let placed = datum_core::assembly::solve(&design, &graph).placement(1);
        let [x, y, _] = placed.expect("a place").trans;
        assert!((x.hypot(y) - right).abs() < 1e-9, "{part}: {x}, {y}");
    }
}

// Value: protects=a `GearMesh` of a part whose ring gear and outer gear both have its numbers is refused; fails_when=one of the
// two is taken without a word, at another distance; why_new=found by a second reader; seam=unify_gear_mesh
#[test]
fn a_gear_mesh_that_two_kinds_of_gears_have_is_refused() {
    let both = "fuse(ring, move(spur_gear(1mm, 60, 20deg, 5mm), 0mm, 0mm, 5mm))";
    let source = connected([both, "60"], ["spur_gear(1mm, 18, 20deg, 5mm)", "18"]).replace(
        "let a =",
        "let ring = ring_gear(1mm, 60, 20deg, 5mm, 72mm); let a =",
    );
    let found = errors(&source);
    let [(code, message)] = &found[..] else {
        panic!("{found:?}");
    };
    assert!(
        code == "E0405" && message.contains("ring gear and an outer gear"),
        "{code} {message}"
    );
    // The way out that it names: the interface on the gear that is meant, 30 - 9 = 21 mm.
    let named =
        (source.replace("provide(a.axis", "provide(ring.axis")).replace("mesh(a)", "mesh(ring)");
    let result = compile(&named);
    assert!(result.accepted(), "{:#?}", result.diagnostics);
    let design = result.design.expect("a design");
    let graph = datum_core::assembly::build_graph(&design);
    let placed = datum_core::assembly::solve(&design, &graph).placement(1);
    let [x, y, _] = placed.expect("a place").trans;
    assert!((x.hypot(y) - 21.0).abs() < 1e-9, "{x}, {y}");
}

// Value: protects=`connect` takes helical gears only by the hands that go with each other, as `gear_drive` does; fails_when=the
// drawn helix angles are not compared; why_new=found by a second reader; seam=unify_gear_mesh
#[test]
fn connect_asks_for_the_hand_of_helical_teeth() {
    let gear = |teeth: u32, helix: &str| format!("helical_gear(1mm, {teeth}, 20deg, 5mm, {helix})");
    let ring = |helix: &str| format!("ring_gear(1mm, 60, 20deg, 5mm, 72mm, {helix})");
    let both = |teeth: u32| {
        format!(
            "fuse({}, move({}, 0mm, 0mm, 5mm))",
            gear(teeth, "20deg"),
            gear(teeth, "-20deg")
        )
    };
    let mirrored = |helix: &str| format!("mirror({}, 1, 0, 0)", gear(18, helix));
    let straight = "spur_gear(1mm, 18, 20deg, 5mm)".to_string();
    let bought = "cylinder(18mm, 5mm, datum_z())".to_string();
    for (first, teeth, second, fits) in [
        (ring("20deg"), "60", gear(18, "20deg"), true),
        (ring("20deg"), "60", gear(18, "-20deg"), false),
        (ring("20deg"), "60", straight.clone(), false),
        (gear(24, "20deg"), "24", gear(18, "-20deg"), true),
        (gear(24, "20deg"), "24", gear(18, "20deg"), false),
        (gear(24, "20deg"), "24", gear(18, "-15deg"), false),
        (gear(24, "20deg"), "24", straight, false),
        (gear(24, "20deg"), "24", bought, true),
        (both(24), "24", both(18), true),
        // A mirror image has the other hand.
        (gear(24, "20deg"), "24", mirrored("-20deg"), false),
        (gear(24, "20deg"), "24", mirrored("20deg"), true),
        (ring("20deg"), "60", mirrored("20deg"), false),
        (ring("20deg"), "60", mirrored("-20deg"), true),
        (
            gear(24, "20deg"),
            "24",
            format!("mirror({}, 0, 1, 0)", mirrored("20deg")),
            false,
        ),
    ] {
        for turned_round in [false, true] {
            let ends = match turned_round {
                false => connected([&first, teeth], [&second, "18"]),
                true => connected([&second, "18"], [&first, teeth]),
            };
            let found = errors(&ends);
            match (&found[..], fits) {
                ([], true) => {}
                ([(code, message)], false) => {
                    assert!(
                        code == "E0404" && message.contains("helix angle"),
                        "{code} {message}"
                    )
                }
                _ => panic!("{first} and {second}: {found:?}"),
            }
        }
    }
}

// Value: protects=a gear has as many teeth as its numbers say; fails_when=a part of a tooth is rounded away where it is drawn and
// counted where it is placed; why_new=30.49 teeth were drawn as 30 and placed as 30.49; seam=check_dimensions, GearMesh
#[test]
fn a_tooth_count_is_a_whole_number() {
    let one = |gear: &str| format!("fn main() {{ process fdm; let n = 90 / 3; emit {gear}; }}\n");
    let with = |teeth: &str| {
        [
            format!("spur_gear(1mm, {teeth}, 20deg, 5mm)"),
            format!("helical_gear(1mm, {teeth}, 20deg, 5mm, 10deg)"),
            format!("ring_gear(1mm, {teeth}, 20deg, 5mm, 50mm)"),
        ]
    };
    for whole in ["30", "n", "0.1 * 300"] {
        for gear in with(whole) {
            assert_eq!(errors(&one(&gear)), [], "{gear}");
        }
    }
    for part in ["30.49", "29.5", "30.001"] {
        for gear in with(part) {
            let found = errors(&one(&gear));
            let [(code, message)] = &found[..] else {
                panic!("{gear}: {found:?}");
            };
            assert!(
                code == "E0404" && message.contains("whole number"),
                "{message}"
            );
        }
        // Of a gear that nobody drew the number in its `GearMesh` is all there is.
        let bought = ["cylinder(30mm, 5mm, datum_z())", part];
        let found = errors(&connected(bought, ["spur_gear(1mm, 18, 20deg, 5mm)", "18"]));
        assert!(
            found
                .iter()
                .any(|(code, says)| code == "E0404" && says.contains("whole number")),
            "{part}: {found:?}"
        );
    }
}

// Value: protects=a part with a drawn gear meshes at the distance of its teeth, whatever flange it has; fails_when=the widest
// round thing of a part is taken for its gear; why_new=a flange of 22 mm on 18 teeth gave 26 instead of 24 mm; seam=pitch_circle
#[test]
fn the_distance_of_two_gears_is_that_of_their_teeth() {
    let flange =
        |gear: &str| format!("fuse({gear}, move(cylinder(22mm, 2mm, datum_z()), 0mm, 0mm, 5mm))");
    let pinion = flange("spur_gear(1mm, 18, 20deg, 5mm)");
    let faced = flange("intersect(spur_gear(1mm, 18, 20deg, 8mm), cylinder(40mm, 5mm, datum_z()))");
    for (first, second, right) in [
        ("spur_gear(1mm, 30, 20deg, 5mm)", pinion.as_str(), "24mm"),
        (
            "ring_gear(1mm, 60, 20deg, 5mm, 72mm)",
            pinion.as_str(),
            "21mm",
        ),
        // Without teeth the widest cylinder is the pitch cylinder, as it was.
        (
            "cylinder(30mm, 5mm, datum_z())",
            "cylinder(18mm, 5mm, datum_z())",
            "24mm",
        ),
        (
            "cylinder(30mm, 5mm, datum_z())",
            &flange("cylinder(18mm, 5mm, datum_z())"),
            "26mm",
        ),
        // Faced down to 5 mm by an `intersect`.
        ("spur_gear(1mm, 30, 20deg, 5mm)", faced.as_str(), "24mm"),
        (
            "ring_gear(1mm, 60, 20deg, 5mm, 72mm)",
            faced.as_str(),
            "21mm",
        ),
        // Of two halves of one ring gear any is meant.
        (
            "fuse(ring_gear(1mm, 60, 20deg, 5mm, 72mm, 20deg), \
             mirror(ring_gear(1mm, 60, 20deg, 5mm, 72mm, 20deg), 0, 0, 1))",
            "helical_gear(1mm, 18, 20deg, 5mm, 20deg)",
            "21mm",
        ),
    ] {
        let source = format!(
            "fn main() {{ process fdm; let a = {first}; let b = {second}; \
             ensure(center_distance(a, b) == {right}); emit a; }}\n"
        );
        assert_eq!(errors(&source), [], "{first} and {second}");
    }
}

#[test]
fn the_sun_holds_the_carrier_and_the_orbiting_planet() {
    // q_carrier = q_sun/3.5. The planet turns -60/18 relative to its carrier,
    // so its absolute turn is (1 - 60/18)/3.5 = -2/3 of the sun's.
    for (member, load, expected) in [("carrier", 350, -100.0), ("planet", 150, 100.0)] {
        let source = PLAIN
            .source()
            .replace(
                "provide(free.f, Seat { d: 4.6mm }, pin(0mm)));",
                "provide(free.f, Seat { d: 4.6mm }, pin(0mm)), -90deg, 90deg, 35deg);",
            )
            .replace(
                "emit assembly",
                &format!(
                    "load(provide({member}.load, Seat {{ d: 4mm }}, pin(21mm)), (0N, 0N, 0N),
                (0N*1mm, 0N*1mm, {load}N*1mm)); emit assembly"
                ),
            );
        let report = compile(&source);
        assert!(report.accepted(), "{:?}", report.diagnostics);
        let design = report.design.expect("design");
        let graph = datum_core::assembly::build_graph(&design);
        let eq = datum_core::spring_statics::solve(&design, &graph, &[])
            .expect("settled")
            .expect("load");
        assert_eq!(eq.drivers[0].joint, 1);
        let got = eq.drivers[0].effort.value().expect("unique");
        assert!((got - expected).abs() < 0.0001, "{got}");
        assert!((eq.pose.coords[0][0].to_degrees() - 10.0).abs() < 1e-8);
    }
}

fn two_inputs() -> String {
    PLAIN.source()
        .replace("-10mm), ring);", "-10mm));")
        .replace("pivot(provide(base.c,", "let carrier_turn = pivot(provide(base.c,")
        .replace("pivot(provide(base.f,", "let sun_turn = pivot(provide(base.f,")
        .replace("pin(0mm)));\n    pivot(provide(carrier.p", "pin(0mm)), -30deg, 30deg);
    let ring_turn = pivot(provide(base.r, Seat { d: 4mm }, pin(0mm)), provide(ring.r, Seat { d: 4.6mm }, pin(0mm)), -30deg, 30deg);
    pivot(provide(carrier.p")
        .replace("free, planet);", "free, planet, ring);")
}

#[test]
fn the_two_inputs_need_one_common_slope_at_a_corner() {
    // (24 * 0.5 x + 60 * 0.2 y) / 84 = (x+y)/7 rad. The sled and bowls
    // cost 100 |x+y|/7 + x² + y² N mm. At (0.001,-0.001) the 5 N bias
    // releases 0.005 - 0.000002 = 0.004998 N mm. Without it zero is stable.
    let assembly = r#"    let qa = move(pin(0mm), 100mm, 0mm, 0mm);
    let qb = move(pin(0mm), 120mm, 0mm, 0mm);
    let y = move(pin(0mm), 140mm, 0mm, 0mm);
    let za = move(pin(0mm), 160mm, 0mm, 0mm);
    let zb = move(pin(0mm), 180mm, 0mm, 0mm);
    let a = move(box(5mm,5mm,1mm),100mm,0mm,50mm);
    let b = move(box(5mm,5mm,1mm),120mm,0mm,50mm);
    let sled = move(box(5mm,5mm,1mm),140mm,0mm,50mm);
    let ba = move(box(5mm,5mm,1mm),160mm,0mm,50mm);
    let bb = move(box(5mm,5mm,1mm),180mm,0mm,50mm);
    let al = provide(a.guide, Seat {d: 4.6mm},qa);
    let bl = provide(b.guide, Seat {d: 4.6mm},qb);
    let yl = provide(sled.guide, Seat {d: 4.6mm},y);
    let bal = provide(ba.guide, Seat {d: 4.6mm},za);
    let bbl = provide(bb.guide, Seat {d: 4.6mm},zb);
    let x = rail(provide(base.a,Seat {d: 4mm},qa),al,-0.01mm,0.01mm);
    let w = rail(provide(base.b,Seat {d: 4mm},qb),bl,-0.01mm,0.01mm);
    let v = rail(provide(base.y,Seat {d: 4mm},y),yl,0mm,1mm);
    let u = rail(provide(base.za,Seat {d: 4mm},za),bal,0mm,1mm);
    let t = rail(provide(base.zb,Seat {d: 4mm},zb),bbl,0mm,1mm);
    couple(x,sun_turn,0.5rad/1mm);
    couple(w,ring_turn,0.2rad/1mm);
    couple(carrier_turn,v,[(-180deg,3.141592653589793mm),(0deg,0mm),(180deg,3.141592653589793mm)]);
    couple(x,u,bowl);
    couple(w,t,bowl);
    load(al,(0N,0N,BIAS));
    load(yl,(0N,0N,-100N));
    load(bal,(0N,0N,-1N));
    load(bbl,(0N,0N,-1N));
    emit assembly(base, carrier, free, planet, ring, a,b,sled,ba,bb);"#;
    let source = two_inputs()
        .replace(
            "fn main()",
            "fn bowl(q: Length) -> Length { return q*q/1mm; } fn main()",
        )
        .replace(
            "emit assembly(base, carrier, free, planet, ring);",
            assembly,
        );
    let stable = compile(&source.replace("BIAS", "0N"));
    assert!(stable.accepted(), "{:?}", stable.diagnostics);
    // Without the bowls the direction (x,-x) costs exactly zero at every distance.
    let flat = compile(
        &source
            .replace("BIAS", "0N")
            .replace("(0N,0N,-1N)", "(0N,0N,0N)"),
    );
    assert!(
        flat.diagnostics
            .iter()
            .any(|d| d.code.as_deref() == Some("E0843")),
        "{:?}",
        flat.diagnostics
    );
    // Equal 5 N pulls need the same slope 5 * 7 / 100 = 0.35 on both rails.
    let equal = source
        .replace("BIAS", "5N")
        .replace("load(yl,", "load(bl,(0N,0N,5N)); load(yl,");
    let held = compile(&equal);
    assert!(held.accepted(), "{:?}", held.diagnostics);
    // A second corner on x can supply the missing 5 N if its slope spans ±10, but not ±1.
    let both = source.replace("BIAS", "5N").replace(
        "couple(x,u,bowl);",
        "couple(x,u,[(-0.01mm,0.1mm),(0mm,0mm),(0.01mm,0.1mm)]);",
    );
    let held = compile(&both);
    assert!(held.accepted(), "{:?}", held.diagnostics);
    let weak = compile(&both.replace("0.1mm)", "0.01mm)"));
    assert!(
        weak.diagnostics
            .iter()
            .any(|d| d.code.as_deref() == Some("E0843")),
        "{:?}",
        weak.diagnostics
    );
    let unstable = compile(&source.replace("BIAS", "5N"));
    assert!(
        unstable
            .diagnostics
            .iter()
            .any(|d| d.code.as_deref() == Some("E0843")),
        "{:?}",
        unstable.diagnostics
    );
}

#[test]
fn the_planetary_inputs_are_independent_of_declaration_order() {
    // 24s + 60r = 84c and r=s imply c=s. One input remains, with no planet spin relative to the carrier.
    let src = two_inputs().replace(
        "emit assembly",
        "couple(sun_turn,ring_turn,1); emit assembly",
    );
    let mut lines: Vec<_> = src.lines().collect();
    let at = |name| {
        lines
            .iter()
            .position(|line| line.contains(name))
            .expect("pivot")
    };
    let (a, b) = (at("let carrier_turn"), at("let sun_turn"));
    for sun in [1, 0] {
        let r = compile(&lines.join("\n"));
        assert!(r.accepted(), "{:?}", r.diagnostics);
        let d = r.design.expect("design");
        let g = datum_core::assembly::build_graph(&d);
        let p = datum_core::mechanism::solve_pose(&d, &g, &[(sun, 0, 0.1)]);
        assert!(
            p.reached() && (0..3).all(|j| (p.coords[j][0] - 0.1).abs() < 1e-8),
            "{p:?}"
        );
        assert!(p.coords[3][0].abs() < 1e-8);
        lines.swap(a, b);
    }
}
