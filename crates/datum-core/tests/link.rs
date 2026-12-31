use datum_core::mechanism::{joint_motion, pose_value};
use datum_core::pipeline::compile;

fn pair(calls: &str) -> String {
    format!(
        r#"
struct Fit {{ d: Length }}
fn motions(x: Motion) -> [Motion] {{ return [x]; }}
fn main() {{
    process fdm;
    let base = box(5mm, 6mm, 1mm);
    let top = move(box(6mm, 5mm, 1mm), 0mm, 0mm, 1mm);
    let mark = cylinder(1mm, 1mm, datum_z());
    let a = provide(base.upper, Fit {{ d: 1mm }}, mark);
    let b = provide(top.lower, Fit {{ d: 2mm }}, cylinder(2mm, 1mm, datum_z()));
    {calls}
    emit assembly(base, top);
}}
"#
    )
}

#[test]
fn motion_values_spread_in_product_order() {
    for (first, second, want) in [
        (
            "slide_x(0mm,4mm,3mm)",
            "turn_z(0deg,90deg,90deg)",
            [3., 0., 0.],
        ),
        (
            "turn_z(0deg,90deg,90deg)",
            "slide_x(0mm,4mm,3mm)",
            [0., 3., 0.],
        ),
    ] {
        let r = compile(&pair(&format!(
            "let face: Face = a; let act: Motion = {first}; let xs: [Motion] = motions(act);
            let ys = [{second}]; let j: JointRef = link(face,b,..xs,..ys);
            let z: MotionRef = j.turn_z;"
        )));
        assert!(r.accepted(), "{:?}", r.diagnostics);
        let d = r.design.expect("design");
        let p = joint_motion(&d, 0, &pose_value(&d, 0));
        // Rz(90) sends X to Y. Tx before Rz keeps the origin on X.
        for (x, y) in p.trans.iter().zip(want) {
            assert!((x - y).abs() < 1e-8, "{p:?}");
        }
    }
    let r = compile(&pair("let j: JointRef = link(a,b);"));
    assert!(r.accepted(), "{:?}", r.diagnostics);
    assert!(pose_value(&r.design.expect("design"), 0).is_empty());
}

#[test]
fn the_cache_keeps_the_calculation_behind_the_printed_formula() {
    let source = include_str!("../../../examples/indeterminate_obligation.datum");
    let design = compile(source).design.expect("gear pair");
    let requirement = &design.obligations[0];
    assert!(format!("{requirement:#?}").contains("clearance(g1, g2) >= clearance(g1, g2)"));
    // Both measurements and their operands have to reach the cache fingerprint.
    assert_eq!(
        format!("{requirement:?}").matches("Measurement {").count(),
        2
    );
}

#[test]
fn motion_signatures_and_directions_are_checked() {
    for call in [
        "slide_x(1deg,2deg)",
        "turn_y(0mm,1mm)",
        "slide_z(1mm)",
        "turn_x(20deg,10deg)",
        "slide_y(0mm,2mm,3mm)",
        "turn_x(),turn_x()",
        "slide_x(),..motions(slide_x())",
        "turn_z(),turn_x(-81deg,5deg),turn_y()",
        "..[2mm]",
    ] {
        let r = compile(&pair(&format!("link(a,b,{call});")));
        assert!(!r.accepted(), "{call}");
    }
}

#[test]
fn existing_functions_take_precedence_over_the_new_builtins() {
    for name in [
        "link", "assume", "couple", "way", "always", "slide_x", "slide_y", "slide_z", "turn_x",
        "turn_y", "turn_z",
    ] {
        let r = compile(&format!("fn {name}() -> Solid {{ return box(1mm,2mm,3mm); }} fn main() {{ process fdm; emit {name}(); }}"));
        assert!(r.accepted(), "{name}: {:?}", r.diagnostics);
        assert!(r.design.expect("design").mech_joints.is_empty());
    }
}

#[test]
fn imported_module_calls_its_own_link() {
    let dir = tempfile::tempdir().expect("module");
    let lib = dir.path().join("parts");
    std::fs::create_dir(&lib).expect("parts");
    std::fs::write(
        lib.join("parts.datum"),
        r#"
        pub fn link(d: Length) -> Solid { return box(d, 2mm, 3mm); }
        pub fn make() -> Solid { return link(5mm); }
    "#,
    )
    .expect("library");
    let entry = dir.path().join("main.datum");
    std::fs::write(
        &entry,
        r#"
        import "./parts";
        fn link() -> Solid { return parts::make(); }
        fn main() { process fdm; emit assembly(link(), parts::link(4mm)); }
    "#,
    )
    .expect("entry");
    let r = datum_core::pipeline::compile_path(&entry);
    assert!(r.accepted(), "{:?}", r.diagnostics);
    assert!(r.design.expect("design").mech_joints.is_empty());
}

const GATE: &str = r#"
import "std/links";
struct Fit { d: Length }
fn main() {
    process fdm;
    let base = box(80mm,60mm,1mm);
    let pusher = move(box(70mm,10mm,1mm),0mm,0mm,3mm);
    let gate = move(box(5mm,12mm,1mm),0mm,0mm,6mm);
    let mark = cylinder(1mm,1mm,datum_z());
    let x = rotate(mark,0,1,0,90deg);
    let y = rotate(mark,1,0,0,-90deg);
    let s = rotate(mark,0,0,1,-atan2(32mm,40mm));
    let slot = provide(pusher.slot, Fit { d: 1mm },s);
    let pin = provide(gate.pin, Fit { d: 1mm },s);
    links::pin_slot(slot,pin,-52mm,0mm);
    rail(provide(base.x, Fit { d: 1mm },x),provide(pusher.x, Fit { d: 1mm },x),0mm,40mm,40mm);
    rail(provide(base.y, Fit { d: 1mm },y),provide(gate.y, Fit { d: 1mm },y),0mm,32mm);
    emit assembly(base,pusher,gate);
}
"#;

fn with_library(src: &str) -> datum_core::pipeline::CompileResult {
    let dir = tempfile::tempdir().expect("design directory");
    let file = dir.path().join("main.datum");
    std::fs::write(&file, src).expect("design");
    datum_core::pipeline::compile_path(&file)
}

#[test]
fn one_drive_moves_the_cross_gate_32_mm() {
    use datum_core::{assembly::build_graph, mechanism::solve_pose};
    let r = with_library(GATE);
    assert!(r.accepted(), "{:?}", r.diagnostics);
    let d = r.design.expect("design");
    let pose = solve_pose(&d, &build_graph(&d), &[]);
    assert!(pose.reached(), "{pose:?}");
    // Across the slot: -40 sin(theta) + y cos(theta) = 0, tan(theta) = 32/40.
    assert!((pose.coords[2][0] - 32.).abs() < 1e-6, "{pose:?}");
    assert_eq!((pose.unknowns, pose.equations, pose.rank), (1, 1, 1));
    let short = with_library(&GATE.replace("-52mm", "-50mm"));
    assert!(
        short
            .diagnostics
            .iter()
            .any(|d| d.code.as_deref() == Some("E0777")),
        "{:?}",
        short.diagnostics
    );
}

#[test]
fn an_unresolved_link_cannot_place_a_part() {
    let r = compile(&pair("link(a,b,slide_z());"));
    assert!(!r.accepted(), "{:?}", r.diagnostics);
    let r = compile(&pair("link(a,b,slide_z(0mm,5mm));"));
    assert!(r.accepted(), "{:?}", r.diagnostics);
}

#[test]
fn assumptions_need_a_reason_and_cannot_override_the_solver() {
    for (calls, code) in [
        ("assume(link(a,b),\"   \");", "E0637"),
        (
            "assume(link(a,b,turn_x(-5deg,5deg,6deg)),\"motor\");",
            "E0773",
        ),
        (
            "assume(link(a,b),\"magnet\"); rail(a,b,0mm,3mm,2mm);",
            "E0776",
        ),
        (
            r#"assume(link(a,b,turn_z(),slide_z(-1mm,1mm)),"a bushing"); rail(a,b,0mm,3mm,2mm);"#,
            "E0777",
        ),
    ] {
        let r = compile(&pair(calls));
        assert!(
            r.diagnostics
                .iter()
                .any(|d| d.code.as_deref() == Some(code)),
            "{calls}: {:?}",
            r.diagnostics
        );
    }
    let r = compile(&pair("assume(link(a,b),\"a magnet holds it\");"));
    assert!(r.accepted(), "{:?}", r.diagnostics);
}

#[test]
fn unavailable_push_is_indeterminate_and_an_assumption_skips_it() {
    use datum_core::{assembly::build_graph, discharge::Status, geom::StubBackend, retention};
    let holds = |call: &str| {
        let d = compile(&pair(call)).design.expect("design");
        retention::test_links(&d, &build_graph(&d), &mut StubBackend::new())
    };
    let tried = holds("link(a,b);");
    assert_eq!(tried.len(), 6);
    assert!(tried.iter().all(|r| r.status == Status::Indeterminate));
    assert!(holds(r#"assume(link(a,b),"a magnet holds it");"#).is_empty());
}

#[test]
fn only_unknown_claims_can_be_assumed() {
    use datum_core::{assembly, basis::Basis, discharge::Status, geom::StubBackend, retention};
    let r = compile(&pair("assume(pivot(a,b),\"external thrust bearing\");"));
    assert!(r.accepted(), "{:?}", r.diagnostics);
    let d = r.design.expect("design");
    let g = assembly::build_graph(&d);
    let pose = assembly::solve(&d, &g);
    let lp = assembly::loose_parts(&d, &g, &pose);
    let report = retention::prove_retention(&d, &g, &pose, &lp, &mut StubBackend::new());
    assert_eq!(report.results.len(), 2);
    assert!(report
        .results
        .iter()
        .all(|r| r.status == Status::Pass && r.basis == Basis::Assumed));
}

#[test]
fn three_parts_carry_the_first_assumption() {
    use datum_core::{assembly::build_graph, basis::Basis, retention};
    let src = pair(
        r#"
        assume(link(a,b),"the base is magnetic");
        let third = move(box(4mm,5mm,1mm),0mm,0mm,3mm);
        glue(provide(top.top, Fit { d: 1mm },mark),provide(third.bottom, Fit { d: 1mm },mark));
    "#,
    )
    .replace("assembly(base, top)", "assembly(base, top,third)");
    let r = compile(&src);
    assert!(r.accepted(), "{:?}", r.diagnostics);
    let d = r.design.expect("design");
    let g = build_graph(&d);
    let report = retention::RetentionReport::default();
    let support = report.support(&d, &g);
    assert_eq!(
        support.members,
        vec![Basis::Proven, Basis::Assumed, Basis::Assumed]
    );
    assert_eq!(support.connector(&g, 1), Basis::Assumed);
    let r = compile(&src.replace("assume(link(a,b),\"the base is magnetic\")", "link(a,b)"));
    let d = r.design.expect("tested design");
    let g = build_graph(&d);
    assert_eq!(
        report.support(&d, &g).members,
        vec![Basis::Proven, Basis::Tested, Basis::Tested]
    );
}

#[test]
fn placed_solids_are_locators_on_their_own_parts() {
    use datum_core::assembly::{build_graph, solve};
    let src = r#"
struct Fit { d: Length }
fn main() {
    process fdm;
    let shaft = move(cylinder(4mm,6mm,datum_z()),4mm,3mm,0mm);
    let bore = move(cylinder(4.4mm,6mm,datum_z()),3mm,3mm,0mm);
    let hub = cut(box(9mm,9mm,4mm),bore);
    JOINT
    emit assembly(shaft,hub);
}
"#;
    let pose = |joint: &str| {
        let r = compile(&src.replace("JOINT", joint));
        assert!(r.accepted(), "{joint}: {:?}", r.diagnostics);
        let d = r.design.expect("design");
        let g = build_graph(&d);
        assert_eq!(g.edges.len(), 1);
        solve(&d, &g).placements
    };
    for joint in [
        "pivot(A,B,-30deg,30deg);",
        "slide(A,B,0mm,1mm);",
        "rail(A,B,0mm,1mm);",
        "rest(A,B);",
        "link(A,B);",
        "link(A,B,turn_z(-30deg,30deg));",
    ] {
        let direct = pose(&joint.replace('A', "shaft").replace('B', "bore"));
        let named = pose(
            &joint
                .replace('A', "provide(shaft.post,Fit { d: 4mm },shaft)")
                .replace('B', "provide(hub.hole,Fit { d: 4.4mm },bore)"),
        );
        assert_eq!(direct, named);
        // Centres at X = 4 and 3 mm, so the hub moves 1 mm.
        assert_eq!(direct[1].expect("hub").trans, [1., 0., 0.]);
    }
    let ambiguous = src.replace("JOINT", "pivot(shaft,bore);").replace(
        "assembly(shaft,hub)",
        "assembly(shaft,hub,cut(box(10mm,9mm,4mm),bore))",
    );
    let r = compile(&ambiguous);
    assert!(!r.accepted(), "{:?}", r.diagnostics);
}

#[test]
fn scissor_lift_keeps_the_platform_level() {
    use datum_core::assembly::{build_graph, solve};
    let src = include_str!("../../../examples/scissor_lift.datum");
    let r = with_library(&src.replace("0deg, 5deg, 0deg", "0deg, 5deg, 5deg"));
    assert!(r.accepted(), "{:?}", r.diagnostics);
    let d = r.design.expect("design");
    let s = solve(&d, &build_graph(&d));
    let top = s.placement(3).expect("platform");
    let freedom = datum_core::machine::freedom(&d, &build_graph(&d), &[0]);
    assert_eq!(freedom.degrees, 1);
    assert!(freedom.free.is_empty());
    // Rotating the (40,30) diagonal through 5° raises its end by 40 sin 5° + 30 (cos 5° - 1).
    let angle = 5f64.to_radians();
    assert!(
        (top.trans[1] - (40. * angle.sin() + 30. * (angle.cos() - 1.))).abs() < 1e-6,
        "{top:?}"
    );
    assert!(top.rot_is_identity_within(1e-6));
}

#[test]
fn a_link_on_a_longer_path_checks_each_limit() {
    let calls = "link(a,b,turn_z(),slide_z(-1mm,1mm)); rail(a,b,0mm,3mm,2mm);";
    let r = compile(&pair(calls));
    assert!(
        r.diagnostics
            .iter()
            .any(|d| d.code.as_deref() == Some("E0777") && d.message.contains("slide_z")),
        "{:?}",
        r.diagnostics
    );
    let r = compile(&pair(
        "link(a,b,turn_z(),slide_z(-2mm,2mm,1mm)); rail(a,b,0mm,3mm);",
    ));
    assert!(r.accepted(), "{:?}", r.diagnostics);
    let d = r.design.expect("design");
    let p = datum_core::assembly::solve(&d, &datum_core::assembly::build_graph(&d));
    assert!((p.coords[1][0] - 1.).abs() < 1e-7, "{p:?}");
}

#[test]
fn two_slides_close_at_the_intersection_of_their_axes() {
    // The X slide allows any X at Y = 0. The shifted Y slide fixes X = 2.
    let r = compile(&pair(
        r#"
        let shifted = move(mark,2mm,0mm,0mm);
        link(a,b,slide_x());
        link(provide(base.cross,Fit { d: 1mm },shifted), b,slide_y());
    "#,
    ));
    assert!(r.accepted(), "{:?}", r.diagnostics);
    let design = r.design.expect("design");
    let graph = datum_core::assembly::build_graph(&design);
    let at = datum_core::assembly::solve(&design, &graph)
        .placement(1)
        .expect("top");
    assert!(
        (at.trans[0] - 2.).abs() < 1e-6 && at.trans[1].abs() < 1e-6,
        "{at:?}"
    );
}

#[test]
fn a_complete_parallel_attachment_can_also_be_on_a_moving_body() {
    let source = pair(
        r#"
        rail(a,b,0mm,3mm,0mm);
        let third = move(box(4mm,5mm,1mm),0mm,0mm,3mm);
        let first = provide(top.pad,Fit {d:1mm},mark);
        let second = provide(third.foot,Fit {d:1mm},mark);
        glue(first,second);
        assume(link(first,second),"optional clamp");
    "#,
    )
    .replace("assembly(base, top)", "assembly(base, top,third)");
    let r = compile(&source);
    assert!(r.accepted(), "{:?}", r.diagnostics);
    let d = r.design.expect("design");
    let g = datum_core::assembly::build_graph(&d);
    let support = datum_core::retention::RetentionReport::default().support(&d, &g);
    assert_eq!(support.members[2], datum_core::basis::Basis::Proven);
}

#[test]
fn couple_on_link_uses_the_second_motion_and_preserves_the_first() {
    use datum_core::assembly::build_graph;
    use datum_core::mechanism::solve_pose;
    // 8 mm/revolution gives 2 mm at 90 degrees. X stays at the stated 3 mm.
    let src = pair("let j = link(a,b,slide_x(0mm,4mm,3mm),turn_z(0deg,360deg,90deg));
        let car = move(box(2mm,2mm,1mm),10mm,0mm,2mm);
        let travel = rail(provide(base.post,Fit { d: 1mm },mark),provide(car.eye,Fit { d: 2mm },mark),0mm,8mm);
        couple(j.turn_z,travel,8mm/360deg);")
        .replace("assembly(base, top)", "assembly(base, top, car)");
    let r = compile(&src);
    assert!(r.accepted(), "{:?}", r.diagnostics);
    let design = r.design.expect("design");
    let graph = build_graph(&design);
    let pose = solve_pose(&design, &graph, &[]);
    assert!(pose.reached(), "{pose:?}");
    assert!((pose.coords[0][0] - 3.).abs() < 1e-8);
    assert!((pose.coords[1][0] - 2.).abs() < 1e-8);
    let support = datum_core::retention::RetentionReport::default().support(&design, &graph);
    assert_eq!(support.members[2], datum_core::basis::Basis::Assumed);
}

#[test]
fn bundled_leadscrew_moves_one_pitch_per_revolution() {
    let source =
        include_str!("fixtures/couple_stop.datum").replace("0deg,360deg);", "0deg,360deg,90deg);");
    let law = source
        .lines()
        .find(|line| line.contains("couple("))
        .expect("law");
    let source = source.replace(law, "    links::leadscrew(turn,slideway,4mm);");
    let result = with_library(&format!("import \"std/links\";\n{source}"));
    assert!(result.accepted(), "{:?}", result.diagnostics);
    let d = result.design.expect("design");
    let pose = datum_core::mechanism::solve_pose(&d, &datum_core::assembly::build_graph(&d), &[]);
    // One quarter of 4 mm per turn.
    assert!((pose.coords[1][0] - 1.).abs() < 1e-8);
}
