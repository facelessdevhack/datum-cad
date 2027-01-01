//! `rack_drive` in each assembly on its own: which rail and which pivot it means there, and how far a pinion turns on a
//! straight rack beside a plain `rail` or `slide`.
//!
//! The machine: a rack along world +X, its pitch line at y = 8, z = 6, its teeth pointing to -y; a pinion of 10 teeth of
//! module 1 (pitch radius 5) on an axis along +Z, 0.15 mm farther off than that. The point of the pinion that touches the
//! rack stands still against it, so where the carriage goes by `u` along +X the pinion turns by `+u / 5` about +Z, and
//! where the rack goes by `u` and the axis stands, by `-u / 5`.

use datum_core::assembly::{build_graph, solve, Transform};
use datum_core::compile;
use datum_core::diag::Diagnostic;

const PI: f64 = std::f64::consts::PI;

const PARTS: &str = "
struct Seat { d: Length }
struct Rod { d: Length }
fn along(x: Length, y: Length, z: Length) -> Solid { return move(rotate(cylinder(4mm, 1mm, datum_z()), 0, 1, 0, 90deg), x, y, z); }
fn wide(x: Length, y: Length, z: Length) -> Solid { return move(rotate(cylinder(4.6mm, 1mm, datum_z()), 0, 1, 0, 90deg), x, y, z); }
fn line() -> Path { return point_path([(i * 10mm, 0mm, 0mm) for i in 0..11], (0, 0, 1)); }
fn toothed() -> Solid { return rack_along(line(), 1mm, 20deg, 4mm, (8mm, 6mm), (-1, 0), 5mm, 95mm); }
fn cog(x: Length, turn: Angle) -> Solid { return move(rotate(spur_gear(1mm, 10, 20deg, 4mm), 0, 0, 1, turn), x, 2.85mm, 4mm); }
fn pin(x: Length) -> Solid { return move(cylinder(2mm, 1mm, datum_z()), x, 2.85mm, 4mm); }
fn hole(x: Length) -> Solid { return move(cylinder(2.4mm, 1mm, datum_z()), x, 2.85mm, 4mm); }
fn station(k: Dimensionless) -> Length { return 5mm + k * 3.14159265358979mm; }
";

/// The carriage goes past a standing rack; `rail` joins `base` and `sled`.
fn carried(rail: &str, more: &str) -> String {
    format!(
        "{PARTS}
fn main() {{ process fdm; emit machine(); }}
fn machine() -> Part {{
    let rack = toothed();
    let base = fuse(rack, move(box(100mm, 4mm, 4mm), 0mm, 9mm, 4mm));
    let sled = move(box(10mm, 6mm, 3mm), station(8), 0mm, 0mm);
    let gear = cog(station(8), 0deg);
    let pinion = cut(gear, move(cylinder(2.4mm, 4mm, datum_z()), station(8), 2.85mm, 4mm));
    let a = provide(base.bar, Rod {{ d: 4mm }}, along(0mm, 0mm, 0mm));
    let b = provide(sled.bore, Rod {{ d: 4.6mm }}, wide(0mm, 0mm, 0mm));
    {rail}
    pivot(provide(sled.post, Seat {{ d: 2mm }}, pin(station(8))), provide(pinion.hub, Seat {{ d: 2.4mm }}, hole(station(8))));
    rack_drive(rack, pinion);
    {more}
    return assembly(base, sled, pinion);
}}"
    )
}

/// The rack goes past a pinion on the base.
fn pushed(rail: &str) -> String {
    format!(
        "{PARTS}
fn main() {{ process fdm; emit machine(); }}
fn machine() -> Part {{
    let base = move(box(10mm, 6mm, 3mm), station(8), 0mm, 0mm);
    let jaw = fuse(toothed(), move(box(100mm, 4mm, 4mm), 0mm, 9mm, 4mm));
    let pinion = cog(station(8), 0deg);
    pivot(provide(base.post, Seat {{ d: 2mm }}, pin(station(8))), provide(pinion.hub, Seat {{ d: 2.4mm }}, hole(station(8))));
    let a = provide(base.bar, Rod {{ d: 4mm }}, along(0mm, 0mm, 0mm));
    let b = provide(jaw.bore, Rod {{ d: 4.6mm }}, wide(0mm, 0mm, 0mm));
    {rail}
    rack_drive(jaw, pinion);
    return assembly(base, jaw, pinion);
}}"
    )
}

/// Where the parts stand against where they are drawn.
fn placed(source: &str) -> Vec<Transform> {
    let found = compile(source);
    assert!(found.accepted(), "{:#?}", found.diagnostics);
    let design = found.design.expect("a design");
    let graph = build_graph(&design);
    let solved = solve(&design, &graph);
    let all = (0..graph.parts.len()).map(|m| solved.placement(m).expect("placed"));
    all.collect()
}

fn refused(source: &str, code: &str) -> Diagnostic {
    let found = compile(source).diagnostics;
    let one = found.iter().find(|d| d.code.as_deref() == Some(code));
    one.unwrap_or_else(|| panic!("no {code}: {found:#?}"))
        .clone()
}

/// The turn about +Z (rad) in it.
fn turn(t: &Transform) -> f64 {
    t.rot[1][0].atan2(t.rot[0][0])
}

// Value: protects=a machine whose builder runs twice is right when one of the two is; fails_when=the rail of the other one
// counts as well (#538); why_new=the rail was looked for in the whole source; seam=rack seats
#[test]
fn a_machine_that_is_built_a_second_time_is_accepted() {
    let machine = include_str!("../../../examples/path_rail_drive.datum");
    let twice = machine.replace(
        "    let travel = drive(15deg);",
        "    let spare = drive(15deg);\n    let travel = drive(15deg);",
    );
    assert_ne!(machine, twice);
    let found = compile(&twice);
    assert!(found.accepted(), "{:#?}", found.diagnostics);
    // The spare one is wrong, and not emitted: nothing is said of it, as of its other joints.
    let found = compile(&twice.replace("let spare = drive(15deg)", "let spare = drive(0deg)"));
    assert!(found.accepted(), "{:#?}", found.diagnostics);
    let found = compile(&twice.replace("let travel = drive(15deg)", "let travel = drive(0deg)"));
    let codes: Vec<_> = found
        .diagnostics
        .iter()
        .filter_map(|d| d.code.as_deref())
        .collect();
    assert!(codes.contains(&"E0527"), "{codes:?}");
}

// Value: protects=a pinion rolls on a straight rack beside a plain rail, the right way and as far as the way over its
// pitch radius; fails_when=the rail is not found, or the pinion stands still or turns the other way; why_new=only a
// `rail_along` was taken; seam=rack seats, Coupling::value
#[test]
fn a_pinion_on_a_plain_rail_rolls_on_a_straight_rack() {
    for u in [12.5, -9.0] {
        let rail = |a: &str, b: &str, by: f64| format!("rail({a}, {b}, -15mm, 15mm, {by}mm);");
        // The rail named from either side: the sled goes along +X by `u` in both.
        for rail in [rail("a", "b", u), rail("b", "a", -u)] {
            let at = placed(&carried(&rail, ""));
            assert!((at[1].trans[0] - u).abs() < 1e-9, "{:?}", at[1]);
            assert!((turn(&at[2]) - u / 5.0).abs() < 1e-9, "{u}: {:?}", at[2]);
        }
        // A guide that points along -X.
        let back = carried(&rail("a", "b", -u), "").replace("0, 1, 0, 90deg", "0, 1, 0, -90deg");
        let at = placed(&back);
        assert!((at[1].trans[0] - u).abs() < 1e-9, "{:?}", at[1]);
        assert!((turn(&at[2]) - u / 5.0).abs() < 1e-9, "{u}: {:?}", at[2]);
        let at = placed(&pushed(&rail("a", "b", u)));
        assert!((at[1].trans[0] - u).abs() < 1e-9);
        assert!((turn(&at[2]) + u / 5.0).abs() < 1e-9, "{u}: {:?}", at[2]);
    }
}

// Value: protects=a rack on a round rod may turn about it out of its pinion; fails_when=one `slide` alone is taken, or a
// second rod beside it is not; why_new=slides are new for racks; seam=rack seats
#[test]
fn a_rack_on_a_round_slide_needs_something_that_keeps_it_from_turning() {
    let alone = "slide(a, b, -15mm, 15mm, 5mm);";
    let why = refused(&carried(alone, ""), "E0526").message;
    assert!(why.contains("`slide`") && why.contains("turn"), "{why}");
    let second = |y: &str| {
        format!(
            "slide(provide(base.rod, Rod {{ d: 4mm }}, along(0mm, {y}, 0mm)), provide(sled.eye, Rod {{ d: 4.6mm }}, \
             wide(0mm, {y}, 0mm)), -15mm, 15mm);"
        )
    };
    let at = placed(&carried(alone, &second("-20mm")));
    assert!((turn(&at[2]) - 1.0).abs() < 1e-9, "{:?}", at[2]);
    // A second one on the same axis keeps nothing.
    refused(&carried(alone, &second("0mm")), "E0526");
}

// Value: protects=two carriages on one rack each turn their own pinion; fails_when=they are told apart by the path alone;
// why_new=such a machine was refused; seam=rack seats
#[test]
fn two_carriages_on_one_rack_turn_their_own_pinions() {
    let one = |name: &str, k: u32, at: f64| {
        format!(
            "    let {name}_sled = move(box(10mm, 6mm, 3mm), station({k}), 0mm, 0mm);
    let {name} = cog(station({k}), 0deg);
    rail_along(rack, provide({name}_sled.on, Seat {{ d: 1mm }}, on_path(cylinder(1mm, 1mm, datum_z()), path, station({k}))), path, station({k}) - 9mm, station({k}) + 9mm, station({k}) + {at}mm);
    pivot(provide({name}_sled.post, Seat {{ d: 2mm }}, pin(station({k}))), provide({name}.hub, Seat {{ d: 2.4mm }}, hole(station({k}))));
    rack_drive(rack, {name});
"
        )
    };
    let source = format!(
        "{PARTS}
fn main() {{ process fdm; emit machine(); }}
fn machine() -> Part {{
    let path = line();
    let rack = toothed();
{}{}    return assembly(rack, left_sled, left, right_sled, right);
}}",
        one("left", 6, 4.0),
        one("right", 20, -7.0)
    );
    let at = placed(&source);
    assert!((turn(&at[2]) - 4.0 / 5.0).abs() < 1e-9, "{:?}", at[2]);
    assert!((turn(&at[4]) + 7.0 / 5.0).abs() < 1e-9, "{:?}", at[4]);
}

// Value: protects=what `rack_drive` cannot turn is refused and named; fails_when=a pinion without a pivot, a rack that
// nothing moves, a rack askew to its rail or a way past its end passes; why_new=these were asked of the whole source, and
// only of a `rail_along`; seam=rack seats, rack_drive_diagnostics
#[test]
fn a_rack_that_its_pinion_cannot_roll_on_is_refused() {
    let rail = "rail(a, b, -15mm, 15mm);";
    let good = carried(rail, "");
    placed(&good);
    let pivot = good.lines().find(|l| l.contains("pivot(")).unwrap();
    let why = refused(&good.replace(pivot, ""), "E0526").message;
    assert!(why.contains("turns on no `pivot`"), "{why}");
    let why = refused(&carried("glue(a, b);", ""), "E0526").message;
    assert!(why.contains("nothing moves the pinion along"), "{why}");
    // 0.01 degrees askew: 0.017 mm over the 100 mm of the rack.
    let askew = "along(0mm, 0mm, 0mm));\n    let b";
    let turned = good
        .replace(
            askew,
            "rotate(along(0mm, 0mm, 0mm), 0, 0, 1, 0.01deg));\n    let b",
        )
        .replace(
            "sled.bore, Rod { d: 4.6mm }, wide(0mm, 0mm, 0mm))",
            "sled.bore, Rod { d: 4.6mm }, rotate(wide(0mm, 0mm, 0mm), 0, 0, 1, 0.01deg))",
        );
    let why = refused(&turned, "E0526").message;
    assert!(why.contains("does not go along the rack"), "{why}");
    // The last tooth of the rack stands at 5 + 28 pi = 92.9646 mm, half a pitch on it ends: 94.5354. The pinion is drawn at
    // 5 + 8 pi, so it may go 64.4026 mm.
    let reach = 28.5 * PI - 8.0 * PI;
    let far = |hi: f64| carried(&format!("rail(a, b, -15mm, {hi}mm);"), "");
    placed(&far(reach - 0.01));
    let why = refused(&far(reach + 0.01), "E0526").message;
    assert!(
        why.contains("64.4026mm") && why.contains("last tooth"),
        "{why}"
    );
    // The same from the other side of the rail, where the way back is counted up.
    let back = |lo: f64| carried(&format!("rail(b, a, {lo}mm, 15mm);"), "");
    placed(&back(0.01 - reach));
    let why = refused(&back(-0.01 - reach), "E0526").message;
    assert!(why.contains("-64.4026mm"), "{why}");
}

#[test]
fn a_posed_pinion_pulls_the_carriage_but_a_duplicate_drive_is_refused() {
    let rail = "rail(a, b, -15mm, 15mm);";
    let posed = carried(rail, "").replace(
        "hole(station(8))));",
        "hole(station(8))), -90deg, 90deg, 10deg);",
    );
    // 10 degrees at a pitch radius of 5 mm.
    let at = placed(&posed);
    assert!((at[1].trans[0] - 5.0 * PI / 18.0).abs() < 1e-9);
    let why = refused(&carried(rail, "rack_drive(base, pinion);"), "E0526").message;
    assert!(
        why.contains("already driven by another `rack_drive`"),
        "{why}"
    );
}

// Value: protects=two stages from the same rack and gear, each with its own finished parts and its own `rack_drive`, are two
// machines; fails_when=a drive whose parts are in the other machine takes that one's pinion, found by what they are both
// made from; why_new=the second drive was told that its pinion is driven already; seam=rack seats
#[test]
fn two_stages_from_the_same_blanks_each_have_their_own_drive() {
    let one = carried("rail(a, b, -15mm, 15mm);", "")
        .replace("machine();", "machine(toothed(), cog(station(8), 0deg), 4mm); emit machine(toothed(), cog(station(8), 0deg), 6mm);")
        .replace("fn machine()", "fn machine(rack: Solid, gear: Solid, high: Length)")
        .replace("    let rack = toothed();\n", "")
        .replace("    let gear = cog(station(8), 0deg);\n", "")
        .replace("box(100mm, 4mm, 4mm)", "box(100mm, 4mm, high)")
        .replace("rack_drive(rack, pinion)", "rack_drive(base, pinion)");
    let shared = one.replace(
        "emit machine(toothed(), cog(station(8), 0deg), 4mm); emit machine(toothed(), cog(station(8), 0deg), 6mm);",
        "let rack = toothed(); let gear = cog(station(8), 0deg); emit machine(rack, gear, 4mm); emit machine(rack, gear, 6mm);",
    );
    assert_ne!(one, shared);
    for source in [one, shared] {
        let found = compile(&source);
        assert!(found.accepted(), "{:#?}", found.diagnostics);
        let design = found.design.expect("a design");
        let driven = found.emits.iter().map(|emit| {
            let graph =
                datum_core::assembly::build_graph_for(&design, emit.shape.expect("an assembly"));
            let coupled = graph.racks.iter().filter(|s| s.tied().is_some());
            coupled.map(|s| s.drive).collect::<Vec<_>>()
        });
        let driven: Vec<Vec<usize>> = driven.collect();
        assert_eq!(driven, [vec![0], vec![1]]);
    }
}

// Value: protects=the order of the calls does not matter; fails_when=the drive is asked for a pivot before it is written;
// why_new=it had to stand after the pivot; seam=rack seats
#[test]
fn a_rack_drive_may_stand_before_the_pivot() {
    let source = carried(
        "rack_drive(rack, pinion);\n    rail(a, b, -15mm, 15mm, 10mm);",
        "",
    );
    let late = "sled.post";
    let (head, tail) = source.split_once(late).unwrap();
    let source = format!(
        "{head}{late}{}",
        tail.replacen("    rack_drive(rack, pinion);\n", "", 1)
    );
    let at = placed(&source);
    assert!((turn(&at[2]) - 2.0).abs() < 1e-9, "{:?}", at[2]);
}

fn loaded(
    source: &str,
    overrides: &[(usize, usize, f64)],
) -> datum_core::spring_statics::Equilibrium {
    let report = compile(source);
    assert!(report.accepted(), "{:?}", report.diagnostics);
    let design = report.design.expect("design");
    let graph = build_graph(&design);
    datum_core::spring_statics::solve(&design, &graph, overrides)
        .expect("settled")
        .expect("the load belongs to this assembly")
}

fn effort(eq: &datum_core::spring_statics::Equilibrium, joint: usize, want: f64) {
    let got = eq
        .drivers
        .iter()
        .find(|d| d.joint == joint)
        .and_then(|d| d.effort.value())
        .expect("unique drive effort");
    assert!((got - want).abs() < 1e-5, "joint {joint}: {got} vs {want}");
}

fn loaded_carriage(guide: &str, at: &str) -> String {
    carried(guide, "load(b, (-10N,0N,0N)); obligation(drive_torque(axle,hub) <= 51N*1mm,fdm);")
        .replace("pivot(provide(sled.post, Seat { d: 2mm }, pin(station(8))), provide(pinion.hub, Seat { d: 2.4mm }, hole(station(8))));",
                 &format!("let axle = provide(sled.post, Seat {{ d: 2mm }}, pin(station(8)));
                    let hub = provide(pinion.hub, Seat {{ d: 2.4mm }}, hole(station(8)));
                    pivot(axle,hub{at});"))
}

#[test]
fn rack_load_on_a_rail_and_two_round_slides() {
    let slides = "slide(a,b,-15mm,15mm,5mm);
        slide(provide(base.rod, Rod { d: 4mm }, along(0mm,-20mm,0mm)),
              provide(sled.eye, Rod { d: 4.6mm }, wide(0mm,-20mm,0mm)), -15mm,15mm);";
    for (guide, pivot) in [("rail(a,b,-15mm,15mm,5mm);", 1), (slides, 2)] {
        let eq = loaded(&loaded_carriage(guide, ""), &[]);
        // ds/dφ = +5 mm on the upper rack. The opposing load is -10 N.
        effort(&eq, 0, 10.0);
        effort(&eq, pivot, 50.0);
        assert!((eq.pose.coords[pivot][0] - 1.0).abs() < 1e-9);
    }
}

#[test]
fn a_pinion_holds_a_carriage_load() {
    let src = loaded_carriage("rail(a,b,-5mm,5mm);", ", -1rad, 1rad, 0.2rad");
    for q in [-1.0, 0.2, 1.0] {
        let eq = loaded(&src, &[(1, 0, q)]);
        effort(&eq, 1, 50.0);
        assert!((eq.solved.placement(1).expect("sled").trans[0] - 5.0 * q).abs() < 1e-8);
    }
}

#[test]
fn a_pinion_couple_reaches_the_plain_rail() {
    // At 5 mm radius a -50 N·mm couple needs a +10 N carriage hold.
    let src = carried(
        "rail(a,b,-15mm,15mm,5mm);",
        "load(provide(pinion.pressed, Seat { d: 2.4mm }, hole(station(8))),
              (0N,0N,0N),(0N*1mm,0N*1mm,-50N*1mm));",
    );
    effort(&loaded(&src, &[]), 0, 10.0);
}

fn jaws(pivot: &str, top: &str, bottom: &str) -> String {
    format!("{PARTS}
fn main() {{
    process fdm;
    let base = box(20mm, 20mm, 2mm);
    let at = station(8);
    let pinion = move(rotate(spur_gear(1mm, 12, 20deg, 4mm), 0, 0, 1, 15deg), at, 0mm, 4mm);
    let upper = rack_along(line(), 1mm, 20deg, 4mm, (6.2mm, 6mm), (-1, 0), 5mm, 95mm);
    let lower = rack_along(line(), 1mm, 20deg, 4mm, (-6.2mm, 6mm), (1, 0), 5mm, 95mm);
    let axle = move(pin(at), 0mm, -2.85mm, 0mm);
    pivot(provide(base.post, Seat {{ d: 2mm }}, axle), provide(pinion.hub, Seat {{ d: 2.4mm }}, axle){pivot});
    let guide = along(0mm, 0mm, 0mm);
    rail(provide(base.a, Rod {{ d: 4mm }}, guide), provide(upper.a, Rod {{ d: 4.6mm }}, guide), {top});
    rail(provide(base.b, Rod {{ d: 4mm }}, guide), provide(lower.b, Rod {{ d: 4.6mm }}, guide), {bottom});
    rack_drive(upper, pinion);
    rack_drive(lower, pinion);
    emit assembly(base, pinion, upper, lower);
}}")
}

#[test]
fn either_jaw_or_the_pinion_drives_both_jaws() {
    let way = "-6mm, 6mm";
    for (p, a, b) in [
        (", -1rad, 1rad, 1rad", way, way),
        ("", "-6mm, 6mm, -6mm", way),
        ("", way, "-6mm, 6mm, 6mm"),
    ] {
        let at = placed(&jaws(p, a, b));
        assert!((turn(&at[1]) - 1.0).abs() < 1e-9);
        assert!((at[2].trans[0] + 6.0).abs() < 1e-9);
        assert!((at[3].trans[0] - 6.0).abs() < 1e-9);
    }
}

#[test]
fn the_pivots_range_must_fit_the_rail() {
    let source = pushed("rail(a, b, -4mm, 8mm);")
        .replace("hole(station(8))));", "hole(station(8))), -1rad, 1rad);");
    // A turn of +1 rad at the 5 mm pitch radius asks for -5 mm even when built at zero.
    let why = refused(&source, "E0777").message;
    assert!(why.contains("-5.") && why.contains("-4."), "{why}");
    let at = placed(
        &source
            .replace("-4mm, 8mm", "-5mm, 8mm")
            .replace("1rad);", "1rad, 1rad);"),
    );
    assert!((at[1].trans[0] + 5.0).abs() < 1e-9);
}

#[test]
fn curved_carriage_comes_back_to_the_same_station() {
    let source = include_str!("../../../examples/path_rail_drive.datum");
    let design = compile(source).design.expect("path drive");
    let graph = build_graph(&design);
    let ties = graph.racks[0].tied().expect("coupled");
    let pose = |j, v| datum_core::mechanism::solve_pose(&design, &graph, &[(j, 0, v)]);
    for s in [30.0, 38.125, 64.5, 80.0] {
        let u = s - ties.home;
        let there = pose(ties.rail, u);
        assert!(there.converged);
        let back = pose(ties.pivot, there.coords[ties.pivot][0]);
        assert!(
            back.converged && (back.coords[ties.rail][0] - u).abs() < 1e-6,
            "{s} {:?}",
            back.coords
        );
    }
    let invalid = pose(ties.pivot, 100.0);
    assert!(!invalid.converged);
    assert!(invalid.coords.iter().flatten().all(|v| v.is_finite()));
}

#[test]
fn an_idler_links_two_carriages() {
    // 12 : 16 : 24 with two external contacts. The last pinion turns +1/2 rad
    // and carries its lower rack +12/2 mm when the upper one goes -6 mm.
    let source = jaws("", "-6mm, 6mm, -6mm", "-6mm, 6mm")
        .replace("(-6.2mm, 6mm)", "(-12.2mm, 6mm)")
        .replace("(1, 0), 5mm, 95mm", "(1, 0), 39.2mm, 95mm")
        .replace(
            "rack_drive(lower, pinion);",
            "
    let mid = move(spur_gear(1mm, 16, 20deg, 4mm), at + 14.1mm, 0mm, 4mm);
    let last = move(rotate(spur_gear(1mm, 24, 20deg, 4mm), 0, 0, 1, 7.5deg), at + 34.2mm, 0mm, 4mm);
    let m = move(axle, 14.1mm, 0mm, 0mm);
    let n = move(axle, 34.2mm, 0mm, 0mm);
    pivot(provide(base.middle, Seat { d: 2mm }, m), provide(mid.hub, Seat { d: 2.4mm }, m));
    pivot(provide(base.end, Seat { d: 2mm }, n), provide(last.hub, Seat { d: 2.4mm }, n));
    gear_drive(pinion, mid);
    gear_drive(mid, last);
    rack_drive(lower, last);",
        )
        .replace("upper, lower);", "upper, lower, mid, last);");
    let at = placed(&source);
    assert!((turn(&at[4]) + 0.75).abs() < 1e-9);
    assert!((turn(&at[5]) - 0.5).abs() < 1e-9);
    assert!((at[3].trans[0] - 6.0).abs() < 1e-9);
}

fn compound() -> String {
    jaws("", "-6mm, 6mm, -6mm", "-9mm, 9mm")
        .replace("let pinion =", "let small =")
        .replace(
            "let upper =",
            "
    let large = move(rotate(spur_gear(1.375mm, 12, 20deg, 4mm), 0, 0, 1, 15deg), at, 0mm, 8mm);
    let pinion = fuse(small, large);
    let upper =",
        )
        .replace(
            "1mm, 20deg, 4mm, (-6.2mm, 6mm), (1, 0), 5mm",
            "1.375mm, 20deg, 4mm, (-8.45mm, 10mm), (1, 0), station(2.5)",
        )
        .replace("rack_drive(upper, pinion)", "rack_drive(upper, small)")
        .replace("rack_drive(lower, pinion)", "rack_drive(lower, large)")
}

#[test]
fn two_modules_on_one_shaft_use_their_own_radii() {
    // 12 teeth at m=1.375 give r=8.25 mm. Four pitches before station 8 is station 8 - 4·1.375 = 2.5.
    let at = placed(&compound());
    assert!((at[3].trans[0] - 8.25).abs() < 1e-9);
}

fn stacked_jaw() -> String {
    compound()
        .replace("(-8.45mm, 10mm), (1, 0)", "(8.45mm, 10mm), (-1, 0)")
        .replace("let axle =", "let jaw = fuse(upper, lower); let axle =")
        .replace("provide(upper.a", "provide(jaw.a")
        .replace("upper, lower);\n}", "jaw);\n}")
        .lines()
        .filter(|l| !l.contains("provide(base.b,"))
        .collect::<Vec<_>>()
        .join("\n")
}

#[test]
fn different_radii_on_the_same_side_lock_one_carriage() {
    let source = stacked_jaw();
    let why = refused(&source, "E0529").message;
    assert!(why.contains("jaw") && why.contains("pinion"), "{why}");
}

#[test]
fn a_rack_can_end_before_its_rails_stop() {
    // The pinion is at station 8. The rail would carry it before station 0,
    // but ±1 rad rolls just 5 mm.
    let source = pushed("rail(a, b, -30mm, 30mm);")
        .replace("hole(station(8))));", "hole(station(8))), -1rad, 1rad);");
    placed(&source);
}

#[test]
fn the_shaft_drives_two_equal_racks_on_a_single_jaw() {
    // The gears are at different heights, both on +Y. 6 mm × 0.5 rad = 3 mm to -X.
    let src = stacked_jaw()
        .replace("1.375mm", "1mm")
        .replace(
            "(8.45mm, 10mm), (-1, 0), station(2.5)",
            "(6.2mm, 10mm), (-1, 0), 5mm",
        )
        .replace("axle));", "axle), -1rad, 1rad, 0.5rad);")
        .replace("-6mm, 6mm, -6mm", "-6mm, 6mm");
    let at = placed(&src);
    assert!((at[2].trans[0] + 3.0).abs() < 1e-9);
}

fn axial_jaw(order: [usize; 5], stroke: &str, pivot: &str) -> String {
    let src = pushed("AXIAL").replace(
        "hole(station(8))));",
        &format!("hole(station(8))), {pivot});"),
    );
    let input = src
        .lines()
        .find(|line| line.contains("pivot(provide(base.post"))
        .expect("rack pivot");
    let calls = [
        format!("rail(a, b, {stroke});"),
        "pivot(provide(base.first, Seat { d: 4mm }, x), provide(first.h, Seat { d: 4.6mm }, x), -1rad, 1rad);".into(),
        "pivot(provide(jaw.mid, Seat { d: 4mm }, y), provide(mid.h, Seat { d: 4.6mm }, y));".into(),
        "pivot(provide(jaw.last, Seat { d: 4mm }, z), provide(last.h, Seat { d: 4.6mm }, z));".into(),
        input.into(),
    ];
    let joins = order.map(|i| calls[i].as_str()).join("\n");
    let more = format!("
    let x = along(0mm, 0mm, 0mm);
    let y = along(0mm, 0mm, -20.1mm);
    let z = along(0mm, 0mm, -40.2mm);
    let first = rotate(helical_gear(1mm, 16, 20deg, 6mm, -15deg), 0, 1, 0, 90deg);
    let mid = move(rotate(rotate(helical_gear(1mm, 24, 20deg, 6mm, 15deg), 0, 0, 1, 7.5deg), 0, 1, 0, 90deg), 0mm, 0mm, -20.1mm);
    let last = move(rotate(helical_gear(1mm, 16, 20deg, 6mm, -15deg), 0, 1, 0, 90deg), 0mm, 0mm, -40.2mm);
    {joins}
    gear_drive(first, mid);
    gear_drive(mid, last);
    ");
    src.replace(input, "").replace("AXIAL", &more).replace(
        "assembly(base, jaw, pinion)",
        "assembly(base, jaw, pinion, first, mid, last)",
    )
}

#[test]
fn a_rack_drives_a_helical_stage_in_every_declaration_order() {
    // -0.6 rad on r=5 gives +3 mm. At r=12 the added turn is 3 tan(15°)/12.
    // The 16-tooth wheel behind it turns -24/16 of that.
    let turn = 3.0 * 15f64.to_radians().tan() / 12.0;
    // All 5! orders of the input pivot, rail and three gear pivots.
    for mut n in 0..120 {
        let mut order = [0, 1, 2, 3, 4];
        for size in (2..=5).rev() {
            order.swap(n % size, size - 1);
            n /= size;
        }
        let joint = |i| order.iter().position(|&j| j == i).expect("joint");
        let src = axial_jaw(order, "-4mm, 4mm", "-0.6rad, 0.6rad, 0rad");
        let out = compile(&src);
        assert!(out.accepted(), "{:?}", out.diagnostics);
        let d = out.design.expect("design");
        let g = build_graph(&d);
        let pose = datum_core::mechanism::solve_pose(&d, &g, &[(joint(4), 0, -0.6)]);
        let at = |i| pose.coords[joint(i)][0];
        assert!(
            pose.converged
                && (at(0) - 3.0).abs() < 1e-9
                && (at(2) - turn).abs() < 1e-9
                && (at(3) + 1.5 * turn).abs() < 1e-9,
            "{order:?}: {:?}",
            pose.coords
        );
    }
}

#[test]
fn the_axial_stroke_is_the_way_of_the_rack() {
    // ±0.4 rad on r=5 means ±2 mm, leaving 4 mm of the 6 mm faces.
    let source = axial_jaw([4, 0, 1, 2, 3], "-10mm, 10mm", "-0.4rad, 0.4rad, 0.2rad");
    placed(&source);
    let why = refused(&source.replace("0.4rad", "1.1rad"), "E0526").message;
    assert!(why.contains("0.5000mm"), "{why}");
}

#[test]
fn a_rack_driven_guides_turns_reach_the_next_gear() {
    let source = axial_jaw([3, 2, 1, 0, 4], "-4mm, 4mm", "-0.6rad, 0.6rad, 0rad");
    let d = compile(&source).design.expect("gear train");
    let g = build_graph(&d);
    let ratios = datum_core::gear_drive::turns_with(&d, &g);
    // Input 4 gives -5 mm/rad. Pivot 1 turns by tan(15°)/12 per mm.
    // The following pivot 0 turns -24/16 times as far.
    let middle = -5.0 * 15f64.to_radians().tan() / 12.0;
    for (j, want) in [(0, -1.5 * middle), (1, middle)] {
        let turns = ratios
            .iter()
            .find(|r| r.0 == 4)
            .and_then(|r| r.1.iter().find(|t| t.0 == j));
        assert!(
            turns.is_some_and(|t| (t.1 - want).abs() < 1e-10),
            "{ratios:?}"
        );
    }
    assert!(ratios.iter().all(|(j, _)| *j != 3));
}

#[test]
fn a_pinion_holds_one_or_both_loaded_jaws() {
    let src = jaws(", -1rad, 1rad, 0.25rad", "-6mm, 6mm", "-6mm, 6mm");
    let top = "load(provide(upper.tip, Rod { d: 4mm }, guide),(10N,0N,0N));";
    let bottom = "load(provide(lower.tip, Rod { d: 4mm }, guide),(-10N,0N,0N));";
    for (a, b, torque) in [(top, bottom, 120.0), (top, "", 60.0), ("", bottom, 60.0)] {
        let source = src.replace("emit assembly", &format!("{a} {b} emit assembly"));
        // Upper moves -6 mm/rad, lower +6. Each load does -60 N·mm/rad of work.
        let eq = loaded(&source, &[]);
        effort(&eq, 0, torque);
        assert!((eq.pose.coords[1][0] + 1.5).abs() < 1e-9);
        assert!((eq.pose.coords[2][0] - 1.5).abs() < 1e-9);
    }
}

#[test]
fn sliding_helical_gear_transmits_work_to_the_rack_pinion() {
    // q_mid = -16/24 q_first + u tan(15°)/12, u = -5 q_pinion.
    // A +120 N·mm couple takes +80 on first and +50 tan(15°) on pinion.
    for order in [[4, 0, 1, 2, 3], [3, 2, 1, 0, 4]] {
        let src = axial_jaw(order, "-4mm, 4mm", "-0.6rad, 0.6rad, -0.2rad")
            .replace("-1rad, 1rad);", "-1rad, 1rad, 0rad);")
            .replace(
                "return assembly",
                "load(provide(mid.tip, Seat { d: 4mm }, y),
                  (0N,0N,0N),(120N*1mm,0N*1mm,0N*1mm)); return assembly",
            );
        let joint = |i| order.iter().position(|&k| k == i).expect("joint");
        let eq = loaded(&src, &[]);
        effort(&eq, joint(1), 80.0);
        effort(&eq, joint(4), 50.0 * 15f64.to_radians().tan());
        assert!((eq.pose.coords[joint(0)][0] - 1.0).abs() < 1e-9);
    }
}

#[test]
fn a_load_on_one_jaw_reaches_the_other_through_the_pinion() {
    let source = jaws("", "-6mm, 6mm, -2mm", "-6mm, 6mm").replace(
        "emit assembly",
        "load(provide(lower.tip, Rod { d: 4mm }, guide),(-10N,0N,0N)); emit assembly",
    );
    let eq = loaded(&source, &[]);
    // One mm of the upper jaw gives -1 mm of the lower one.
    effort(&eq, 1, -10.0);
    assert!((eq.pose.coords[2][0] - 2.0).abs() < 1e-8);
}
