use datum_core::pipeline::compile;

const PAIR: &str = r#"
struct Fit { d: Length }
fn main() {
    process fdm;
    let base = box(5mm, 6mm, 1mm);
    let shaft = move(box(6mm, 5mm, 1mm), 0mm, 0mm, 1mm);
    let sled = move(box(7mm, 5mm, 1mm), 0mm, 0mm, 5mm);
    let mark = cylinder(1mm, 1mm, datum_z());
    let bore = cylinder(2mm, 1mm, datum_z());
    let a = provide(base.upper, Fit { d: 1mm }, mark);
    let b = provide(shaft.lower, Fit { d: 2mm }, bore);
    let c = provide(base.post, Fit { d: 1mm }, mark);
    let d = provide(sled.lower, Fit { d: 2mm }, bore);
    let turn = pivot(a,b,0deg,360deg);
    let travel = rail(c,d,0mm,12mm);
    DRIVE
    emit assembly(base,shaft,sled);
}
"#;

fn pair(law: &str) -> String {
    PAIR.replace("DRIVE", &format!("couple(turn, travel, {law});"))
}

fn reject(code: &str, id: &str, words: &[&str]) {
    let r = compile(code);
    assert!(
        !r.accepted()
            && r.diagnostics
                .iter()
                .any(|d| d.code.as_deref() == Some(id)
                    && words.iter().all(|w| d.message.contains(w))),
        "{code}: {:?}",
        r.diagnostics
    );
}

#[test]
fn dimensions_follow_the_selected_coordinates() {
    let two_rails = |s: String| s.replace("pivot(a,b,0deg,360deg)", "rail(a,b,-10mm,0mm)");
    let two_turns = |s: String| s.replace("rail(c,d,0mm,12mm)", "pivot(c,d,-360deg,0deg)");
    for code in [
        pair("8mm/360deg"),
        two_rails(pair("-0.8")),
        two_turns(pair("-1")),
        two_turns(two_rails(pair("36deg / 1mm"))),
        pair("[(0deg,0mm),(90deg,12mm),(180deg,12mm),(360deg,0mm)]"),
    ] {
        let r = compile(&code);
        assert!(r.accepted(), "{:?}", r.diagnostics);
    }
    for law in ["2", "1deg/1mm", "[(0mm,0mm),(1mm,1mm)]"] {
        reject(&pair(law), "E0645", &["Angle", "Length"]);
    }
    reject(&two_turns(pair("1mm/1deg")), "E0645", &["Angle"]);
    reject(&two_rails(pair("1deg/1mm")), "E0645", &["Length"]);
}

#[test]
fn table_knots_domain_and_origin() {
    for (law, words) in [
        ("[(0deg,0mm)]", vec!["two"]),
        ("[(0deg,0mm),(0deg,1mm)]", vec!["increasing"]),
        ("[(0deg,0mm),(-90deg,1mm)]", vec!["increasing"]),
        ("[(0deg,0mm),(320deg,1mm)]", vec!["360", "320"]),
        ("[(-90deg,0mm),(90deg,6mm),(360deg,1mm)]", vec!["3", "mm"]),
    ] {
        reject(&pair(law), "E0646", &words);
    }
}

fn design(code: &str) -> datum_core::ir::Design {
    let r = compile(code);
    assert!(r.accepted(), "{:?}", r.diagnostics);
    r.design.expect("accepted")
}

#[test]
fn one_leader_and_no_cycles() {
    let first = "couple(turn, travel, 8mm/360deg);";
    for (code, word) in [
        (
            pair("8mm/360deg").replace("0mm,12mm)", "0mm,12mm,0mm)"),
            "at",
        ),
        (
            PAIR.replace("DRIVE", &format!("{first} {first}")),
            "already",
        ),
        (
            PAIR.replace(
                "DRIVE",
                &format!("{first} couple(travel, turn, 30deg/1mm);"),
            ),
            "cycle",
        ),
        (PAIR.replace("DRIVE", "couple(turn, turn, 1);"), "cycle"),
    ] {
        let r = compile(&code);
        assert!(
            r.diagnostics
                .iter()
                .any(|d| d.code.as_deref() == Some("E0647")
                    && d.message.contains(word)
                    && d.labels.iter().any(|l| l.span != d.span)),
            "{:?}",
            r.diagnostics
        );
    }
    let rest = pair("1").replace("rail(c,d,0mm,12mm)", "rest(c,d)");
    reject(&rest, "E0625", &["slide_x", "turn_z"]);
    design(&rest.replace("turn, travel,", "turn.turn_z, travel.turn_z,"));
}

#[test]
fn the_follower_range_is_a_limit() {
    let d = design(&pair("[(0deg,0mm),(13deg,13mm),(14deg,0mm),(360deg,0mm)]"));
    let g = datum_core::assembly::build_graph(&d);
    let r =
        datum_core::motion_check::check_motion(&d, &g, &mut datum_core::geom::StubBackend::new());
    assert_eq!(r.sweeps.len(), 1);
    let s = &r.sweeps[0];
    assert_eq!(s.joint, 0);
    // The highest point is 13 mm at 13°, beyond the 12 mm limit.
    assert!(
        s.out_of_range.iter().any(|&(j, x, y)| j == 1
            && (x.to_degrees() - 13.0).abs() < 1e-8
            && (y - 13.0).abs() < 1e-8),
        "{:?}",
        s.out_of_range
    );
}

#[test]
fn leadscrew_rails_and_cam_positions() {
    use datum_core::{assembly::build_graph, mechanism::solve_pose};
    let leadscrew = design(&pair("8mm/360deg"));
    let pose = solve_pose(
        &leadscrew,
        &build_graph(&leadscrew),
        &[(0, 0, std::f64::consts::TAU)],
    );
    assert!(
        pose.reached() && (pose.coords[1][0] - 8.0).abs() < 1e-8,
        "{pose:?}"
    );

    let rails = design(&pair("-0.8").replace("pivot(a,b,0deg,360deg)", "rail(a,b,-10mm,0mm,-5mm)"));
    let pose = solve_pose(&rails, &build_graph(&rails), &[]);
    assert!(
        pose.reached() && (pose.coords[1][0] - 4.0).abs() < 1e-8,
        "{pose:?}"
    );

    let cam = design(&pair(
        "[(0deg,0mm),(90deg,12mm),(180deg,12mm),(360deg,0mm)]",
    ));
    let graph = build_graph(&cam);
    for (degrees, mm) in [(45.0_f64, 6.0), (135.0, 12.0), (270.0, 6.0), (360.0, 0.0)] {
        let pose = solve_pose(&cam, &graph, &[(0, 0, degrees.to_radians())]);
        assert!(
            pose.reached() && (pose.coords[1][0] - mm).abs() < 1e-8,
            "{pose:?}"
        );
    }
}

#[test]
fn grab_the_cam_lifter_on_a_slope_and_on_the_dwell() {
    use datum_core::drag::{Drag, Grab, Sight};
    let d = design(&pair(
        "[(0deg,0mm),(90deg,12mm),(180deg,12mm),(360deg,0mm)]",
    ));
    let g = datum_core::assembly::build_graph(&d);
    let drag = Drag::new(&d, &g, &[]).expect("movable");
    let grab = Grab {
        member: 2,
        point: [0.; 3],
    };
    let pull = |deg: f64, z| {
        let mut q = drag.home().coordinates.clone();
        q[0][0] = deg.to_radians();
        let sight = Sight {
            from: [0., 0., z],
            direction: [0., 1., 0.],
            pixel: 0.01,
        };
        drag.pull(&q, &grab, &sight).expect("pull").pose.coordinates[0][0].to_degrees()
    };
    let up = pull(45., 7.);
    assert!(up > 45. && up <= 52.51, "{up}");
    assert!((pull(135., 8.) - 135.).abs() < 1e-6);
    let down = pull(270., 7.);
    assert!((254.99..270.).contains(&down), "{down}");
    let from_end = pull(360., 1.);
    assert!((344.99..360.).contains(&from_end), "{from_end}");
}

#[test]
fn the_driven_rail_closes_a_four_bar() {
    // The two parallel rails and the two pivots on the crossbar form a parallelogram.
    // The left and right slides must travel the same distance. The crossbar stays level.
    let code = PAIR.replace("DRIVE",r#"
        let right = move(box(5mm,5mm,3mm),20mm,0mm,0mm);
        let cross = box(25mm,3mm,2mm);
        let right_pin = move(mark,20mm,0mm,0mm);
        let right_eye = move(bore,20mm,0mm,0mm);
        rail(provide(base.right,Fit { d: 1mm },right_pin),provide(right.eye,Fit { d: 2mm },right_eye),0mm,12mm);
        pivot(provide(sled.left,Fit { d: 1mm },mark),provide(cross.left,Fit { d: 2mm },bore));
        pivot(provide(right.top,Fit { d: 1mm },right_pin),provide(cross.right,Fit { d: 2mm },right_eye));
        couple(turn,travel,8mm/360deg);
    "#).replace("base,shaft,sled)", "base,shaft,sled,right,cross)");
    let d = design(&code);
    let g = datum_core::assembly::build_graph(&d);
    let p = datum_core::mechanism::solve_pose(&d, &g, &[(0, 0, std::f64::consts::PI)]);
    assert!(p.reached() && (p.coords[2][0] - 4.).abs() < 1e-6, "{p:?}");
}

#[test]
fn reverse_declaration_and_a_selected_component() {
    let code=PAIR.replace("DRIVE",r#"
        let foot = box(8mm,5mm,2mm);
        let support = rest(provide(base.pad, Fit { d: 1mm },mark),provide(foot.pad,Fit { d: 2mm },bore));
        couple(travel, support.slide_y, -0.8);
        couple(turn,travel,8mm/360deg);
    "#).replace("base,shaft,sled)", "base,shaft,sled,foot)");
    let d = design(&code);
    let g = datum_core::assembly::build_graph(&d);
    let p = datum_core::mechanism::solve_pose(&d, &g, &[(0, 0, std::f64::consts::PI)]);
    // Half a turn advances 4 mm. The second rail travels -3.2 mm on y.
    assert!(
        p.reached() && p.coords[2][0] == 0. && (p.coords[2][1] + 3.2).abs() < 1e-8,
        "{p:?}"
    );
}

#[test]
fn coupled_motion_always_names_its_assumption() {
    let d = design(&pair("8mm/360deg"));
    let g = datum_core::assembly::build_graph(&d);
    let points = datum_core::mechanism::couple::assumptions(&d, &g);
    assert_eq!(points.len(), 1);
    assert_eq!(
        points[0].line(),
        "ASSUMED: motion of travel with turn (nothing in the design is seen to drive it)"
    );
}

#[test]
fn ratio_and_table_transmit_load_at_the_endpoint() {
    // A turn lifts 8 mm, so 100 N needs 800/(2π) N mm at either end.
    for law in ["8mm/360deg", "[(0deg,0mm),(360deg,8mm)]"] {
        let code = pair(law)
            .replace("pivot(a,b,0deg,360deg)", "pivot(a,b,0deg,360deg,0deg)")
            .replace("emit assembly", "load(d,(0N,0N,-100N)); emit assembly");
        for x in [0., std::f64::consts::PI] {
            let actual = torque(&code, x);
            assert!(
                (actual - 800. / std::f64::consts::TAU).abs() < 1e-4,
                "{actual}"
            );
        }
    }
}

#[test]
fn geneva_pin_runs_inside_the_slot() {
    let d = design(include_str!("../../../examples/geneva.datum"));
    let g = datum_core::assembly::build_graph(&d);
    for half in 0..=720 {
        let t = (half as f64 * 0.5).to_radians();
        let p = datum_core::mechanism::solve_pose(&d, &g, &[(0, 0, t)]);
        assert!(p.reached(), "{t}: {p:?}");
        let a = p.coords[1][0];
        // During the dwell the slot stands at -45°. The last stroke uses the next slot.
        if (90..=630).contains(&half) {
            assert!((a.to_degrees() + 45.).abs() < 1e-7);
        } else {
            // Rotate the vector from wheel to pin back into the wheel frame.
            let slot = if half < 90 {
                a
            } else {
                a + std::f64::consts::FRAC_PI_2
            };
            let x = 10. * (t.cos() - 2.0_f64.sqrt());
            let y = 10. * t.sin();
            let transverse = y * slot.cos() - x * slot.sin();
            let radial = -x * slot.cos() - y * slot.sin();
            assert!(
                transverse.abs() + 0.6 < 1.25 && radial > 3.6 && radial <= 10.00001,
                "{t} {a}"
            );
        }
        if half == 720 {
            assert!((a.to_degrees() + 90.).abs() < 1e-7);
        }
    }
}

#[test]
fn a_coupled_closing_rail_pulls_the_other_guide() {
    // Two guides on the same body. The second rail closes the loop.
    let code = pair("8mm/360deg").replace(
        "let travel =",
        r#"
        rail(provide(base.guide,Fit { d: 1mm },move(mark,5mm,0mm,0mm)),
             provide(sled.eye,Fit { d: 2mm },move(bore,5mm,0mm,0mm)),0mm,12mm);
        let travel ="#,
    );
    let d = design(&code);
    let g = datum_core::assembly::build_graph(&d);
    let p = datum_core::mechanism::solve_pose(&d, &g, &[(0, 0, std::f64::consts::PI)]);
    assert!(p.reached() && (p.coords[1][0] - 4.).abs() < 1e-6, "{p:?}");
}

#[test]
fn no_hidden_stroke_through_two_tables() {
    let code=PAIR.replace("DRIVE",r#"
        let end = box(8mm,5mm,2mm);
        let last = rail(provide(base.pin, Fit { d: 1mm },mark),provide(end.pad,Fit { d: 2mm },bore),0mm,3mm);
        couple(travel, last, [(0mm,0mm),(1.2mm,0mm),(1.25mm,5mm),(1.3mm,0mm),(12mm,0mm)]);
        couple(turn,travel,[(0deg,0mm),(120deg,12mm),(360deg,0mm)]);
    "#).replace("base,shaft,sled)", "base,shaft,sled,end)");
    let d = design(&code);
    let g = datum_core::assembly::build_graph(&d);
    let r =
        datum_core::motion_check::check_motion(&d, &g, &mut datum_core::geom::StubBackend::new());
    // On the rise 1.25 mm comes at 10°/mm * 1.25 mm. On the way down it comes at 360°-25°.
    assert!(
        r.sweeps
            .iter()
            .any(|s| s.out_of_range.iter().any(|&(j, x, y)| j == 2
                && (x.to_degrees() - 12.5).abs() < 1e-6
                && (y - 5.).abs() < 1e-6)),
        "{r:?}"
    );
}

#[test]
fn an_unbounded_stroke_is_indeterminate() {
    let d = design(&pair("[(i * 0.5deg, i * 0.01mm) for i in 0..721]"));
    let g = datum_core::assembly::build_graph(&d);
    let r =
        datum_core::motion_check::check_motion(&d, &g, &mut datum_core::geom::StubBackend::new());
    assert_eq!(r.status(), datum_core::discharge::Status::Indeterminate);
}

#[test]
fn the_rack_already_drives_the_pinion() {
    let code = include_str!("fixtures/twin_curved.datum")
        .replace("rail_along(track", "let way = rail_along(track")
        .replace("pivot(provide(car.a", "let wheel = pivot(provide(car.a")
        .replace(
            "rack_drive(a,left);",
            "couple(way,wheel,1deg/1mm); rack_drive(a,left);",
        );
    reject(&code, "E0647", &["rack_drive"]);
}

#[test]
fn a_requirement_measures_the_follower() {
    use datum_core::discharge::{discharge, Status};
    let code = pair("8mm/360deg").replace(
        "emit assembly",
        "obligation(point_distance(a,d,(a,b,360deg)) <= 7mm,fdm); emit assembly",
    );
    let d = design(&code);
    let r = discharge(&d, &mut datum_core::geom::StubBackend::new());
    assert!(
        r.results
            .iter()
            .any(|o| o.status == Status::Fail && o.measured.is_some_and(|x| (x - 8.).abs() < 1e-6)),
        "{r:?}"
    );
}

#[test]
fn the_dwell_can_fail_a_requirement() {
    use datum_core::discharge::{discharge, Status};
    let code = pair("[(0deg,0mm),(90deg,12mm),(180deg,12mm),(360deg,0mm)]").replace(
        "emit assembly",
        "obligation(point_distance(a,d,(a,b,135deg)) <= 11mm,fdm); emit assembly",
    );
    let d = design(&code);
    let r = discharge(&d, &mut datum_core::geom::StubBackend::new());
    assert!(r.results.iter().any(|o|o.status==Status::Fail && o.measured.is_some_and(|x|(x-12.).abs()<1e-6)), "{r:?}");
}

#[test]
fn the_short_stroke_is_seen_before_pruning_pairs() {
    let d = design(include_str!("fixtures/couple_stop.datum"));
    let g = datum_core::assembly::build_graph(&d);
    let r =
        datum_core::motion_check::check_motion(&d, &g, &mut datum_core::geom::StubBackend::new());
    let first = &r.sweeps[0];
    assert!(first.moved_with.contains(&1), "{first:?}");
    assert!(first
        .travels
        .iter()
        .any(|&(j, lo, hi)| j == 1 && lo.abs() < 1e-8 && (hi - 5.).abs() < 1e-8));
}

const LIFT: &str = "fn lift(a: Angle) -> Length { return 10mm * (1 - cos(a)); }";

fn cam(law: &str) -> String {
    format!("{LIFT}\n{}", pair(law).replace("12mm", "20mm"))
}

#[test]
fn function_law_checks_signature_units_and_zero() {
    design(&cam("lift").replace("turn, travel,", "turn.turn_z, travel.slide_z,"));
    for declaration in [
        "fn bad(a: Length) -> Length { return a; }",
        "fn bad(a: Angle) -> Angle { return -a; }",
        "fn bad(a: Angle, b: Length) -> Length { return b; }",
    ] {
        reject(
            &format!("{declaration} {}", pair("bad")),
            "E0645",
            &["Angle", "Length"],
        );
    }
    reject(
        &cam("lift").replace("10mm *", "2mm + 10mm *"),
        "E0646",
        &["zero", "2mm"],
    );
    design(&cam("lift").replace("10mm *", "0.000001mm + 10mm *"));
}

#[test]
fn imported_function_drives_the_pose() {
    use datum_core::{assembly::build_graph, mechanism::solve_pose, pipeline::compile_path};
    let project = tempfile::tempdir().expect("project");
    let lib = project.path().join("cams");
    std::fs::create_dir(&lib).expect("module");
    std::fs::write(lib.join("profile.datum"), format!("pub {LIFT}")).expect("function");
    let entry = project.path().join("main.datum");
    std::fs::write(&entry, format!("import \"cams\";\n{}", pair("cams::lift"))).expect("entry");
    let r = compile_path(&entry);
    assert!(r.accepted(), "{:?}", r.diagnostics);
    let d = r.design.expect("compiled");
    let p = solve_pose(&d, &build_graph(&d), &[(0, 0, std::f64::consts::FRAC_PI_2)]);
    // cos(90°) = 0.
    assert!(p.reached() && (p.coords[1][0] - 10.).abs() < 1e-10, "{p:?}");
}

#[test]
fn jumps_and_large_intermediate_are_refused() {
    let code = |body| format!("fn law(x: Angle) -> Length {{ {body} }} {}", pair("law"));
    reject(
        &code("if x < 30deg { return 0mm; } return 1mm;"),
        "E0666",
        &["jump"],
    );
    reject(
        &code("return (x / 1rad) * 500000000mm / 500000000;"),
        "E0665",
        &["1000000000"],
    );
    reject(
        &code("return 1mm * (atan2(sin(x)*1mm,cos(x)*1mm) / 1rad);"),
        "E0666",
        &["jump"],
    );
}

#[test]
fn hidden_formula_stroke_exceeds_follower_range() {
    // At 13.25 degrees the lift is 15 mm. Outside ±0.05 degrees the lift is zero.
    let code = format!(
        "fn stroke(a: Angle) -> Length {{
        let t = (a - 13.25deg) / 0.05deg;
        return 15mm * max(0, 1 - t*t);
    }} {}",
        pair("stroke")
    );
    let d = design(&code);
    let g = datum_core::assembly::build_graph(&d);
    let r =
        datum_core::motion_check::check_motion(&d, &g, &mut datum_core::geom::StubBackend::new());
    assert!(
        r.sweeps
            .iter()
            .any(|s| s.out_of_range.iter().any(|&(j, _, y)| j == 1 && y > 12.)),
        "{r:?}"
    );
}

#[test]
fn infinite_slope_leaves_a_sweep_open() {
    let code = format!(
        "fn law(x: Angle) -> Length {{ return sqrt(x/360deg)*10mm; }} {}",
        pair("law")
    );
    let d = design(&code);
    let g = datum_core::assembly::build_graph(&d);
    let r =
        datum_core::motion_check::check_motion(&d, &g, &mut datum_core::geom::StubBackend::new());
    assert_eq!(
        r.status(),
        datum_core::discharge::Status::Indeterminate,
        "{r:?}"
    );
}

#[test]
fn reverse_cam_stays_on_the_grabbed_side() {
    use datum_core::drag::{Drag, Grab, Sight};
    let d = design(&cam("lift"));
    let g = datum_core::assembly::build_graph(&d);
    let drag = Drag::new(&d, &g, &[]).expect("cam");
    let grab = Grab {
        member: 2,
        point: [0.; 3],
    };
    let pull = |deg: f64, z| {
        let mut q = drag.home().coordinates.clone();
        q[0][0] = deg.to_radians();
        let sight = Sight {
            from: [0., 0., z],
            direction: [0., 1., 0.],
            pixel: 0.001,
        };
        drag.pull(&q, &grab, &sight).expect("pull").pose.coordinates[0][0].to_degrees()
    };
    // 10 mm has the two solutions 90° and 270°. At 180° either side would fit.
    assert!((pull(85., 10.) - 90.).abs() < 0.01);
    assert!((pull(275., 10.) - 270.).abs() < 0.01);
    assert!((pull(180., 19.) - 180.).abs() < 1e-8);
}

#[test]
fn follower_drives_the_cam_through_a_loop() {
    // The second guide pushes the first up 10 mm. The rising half turn has one solution.
    let code = cam("lift").replace("360deg", "180deg").replace(
        "let travel =",
        r#"
        rail(provide(base.guide, Fit { d: 1mm },move(mark,5mm,0mm,0mm)),
             provide(sled.eye, Fit { d: 2mm },move(bore,5mm,0mm,0mm)),0mm,20mm);
        let travel ="#,
    );
    let d = design(&code);
    let p = datum_core::mechanism::solve_pose(
        &d,
        &datum_core::assembly::build_graph(&d),
        &[(1, 0, 10.)],
    );
    assert!(
        p.reached() && (p.coords[0][0].to_degrees() - 90.).abs() < 1e-5,
        "{p:?}"
    );
    // From zero on [-180°,180°], both -90° and +90° would reach the same guide height.
    let d = design(&code.replace("0deg,180deg", "-180deg,180deg"));
    let p = datum_core::mechanism::solve_pose(
        &d,
        &datum_core::assembly::build_graph(&d),
        &[(1, 0, 10.)],
    );
    assert!(!p.reached(), "{p:?}");
}

#[test]
fn lift_transmits_virtual_work_at_dead_centre_and_quarter_turn() {
    let code = cam("lift")
        .replace("360deg)", "360deg,0deg)")
        .replace("emit assembly", "load(d,(0N,0N,-100N)); emit assembly");
    let d = design(&code);
    let g = datum_core::assembly::build_graph(&d);
    // F dy/da = 100 N * 10 mm * sin(a) per radian. 1000 N mm = 1 N m.
    for (a, torque) in [
        (0., 0.),
        (std::f64::consts::FRAC_PI_2, 1000.),
        (3. * std::f64::consts::FRAC_PI_2, -1000.),
    ] {
        let eq = datum_core::spring_statics::solve(&d, &g, &[(0, 0, a)])
            .expect("equilibrium")
            .expect("loaded cam");
        let effort = eq
            .drivers
            .iter()
            .find(|e| e.joint == 0 && e.rotational)
            .expect("drive torque");
        let actual = effort.effort.value().expect("unique");
        assert!((actual - torque).abs() < 1e-4, "{a} rad: {actual} N mm");
    }
}

#[test]
fn seven_poses_and_one_degree_interpolation() {
    use datum_core::{assembly::build_graph, mechanism::solve_pose};
    let exact = design(&cam("lift"));
    let tab = design(&cam("[(i*1deg,lift(i*1deg)) for i in 0..361]"));
    let (a, b) = (build_graph(&exact), build_graph(&tab));
    // 10(1-cos a) at successive sixth turns.
    for (n, mm) in [0., 5., 15., 20., 15., 5., 0.].into_iter().enumerate() {
        let q = (n as f64 * 60.).to_radians();
        let p = solve_pose(&exact, &a, &[(0, 0, q)]);
        assert!(p.reached() && (p.coords[1][0] - mm).abs() < 1e-10, "{p:?}");
    }
    // Linear interpolation error ≤ max |f''| h² / 8 = 10 (π/180)² / 8 mm.
    for degree in 0..360 {
        let q = (degree as f64 + 0.5).to_radians();
        let f = solve_pose(&exact, &a, &[(0, 0, q)]);
        let t = solve_pose(&tab, &b, &[(0, 0, q)]);
        assert!(f.reached() && t.reached());
        assert!((f.coords[1][0] - t.coords[1][0]).abs() <= 0.0004);
    }
}

#[test]
fn geneva_formula_meets_both_dwells() {
    let code = include_str!("../../../examples/geneva.datum")
        .replace(
            "[(i * 1deg, index_angle(i * 1deg, r)) for i in 0..361]",
            "index",
        )
        .replace(
            "fn post",
            "fn index(a: Angle) -> Angle { return index_angle(a,10mm); } fn post",
        );
    let d = design(&code);
    let g = datum_core::assembly::build_graph(&d);
    // The slot stands at -45° from 45° to 315°. One full turn advances one slot.
    for (a, y) in [
        (0_f64, 0.),
        (45., -45.),
        (180., -45.),
        (315., -45.),
        (360., -90.),
    ] {
        let p = datum_core::mechanism::solve_pose(&d, &g, &[(0, 0, a.to_radians())]);
        assert!(
            p.reached() && (p.coords[1][0].to_degrees() - y).abs() < 1e-8,
            "{p:?}"
        );
    }
}

#[test]
fn formula_dump_is_deterministic_and_includes_expression() {
    let dump = |s: &str| format!("{:?}", design(s));
    let src = cam("lift");
    let a = dump(&src);
    assert!(a.contains("Formula") && a.contains("Cos"));
    assert_eq!(a, dump(&src));
    assert_ne!(a, dump(&src.replace("10mm *", "11mm *")));
}

#[test]
fn table_knots_after_formula_are_sweep_boundaries() {
    // Leader t in turns gives y = 16 t² mm. The 1.44 mm knot comes at 0.3 turn, or 108°.
    let code = PAIR.replace("DRIVE",r#"
        let end = box(8mm,5mm,2mm);
        let last = rail(provide(base.pin, Fit { d: 1mm },mark),provide(end.pad,Fit { d: 2mm },bore),0mm,3mm);
        couple(turn,travel,feed);
        couple(travel,last,[(0mm,0mm),(1.43999mm,0mm),(1.44mm,5mm),(1.44001mm,0mm),(17mm,0mm)]);
    "#).replace("12mm","16mm").replace("base,shaft,sled)","base,shaft,sled,end)");
    let d = design(&format!(
        "fn feed(a: Angle) -> Length {{ let t=a/360deg; return 16mm*t*t; }} {code}"
    ));
    let g = datum_core::assembly::build_graph(&d);
    let r =
        datum_core::motion_check::check_motion(&d, &g, &mut datum_core::geom::StubBackend::new());
    assert!(
        r.sweeps
            .iter()
            .any(|s| s.out_of_range.iter().any(|&(j, x, y)| j == 2
                && (x.to_degrees() - 108.).abs() < 1e-8
                && (y - 5.).abs() < 1e-6)),
        "{r:?}"
    );
}

fn torque(code: &str, at: f64) -> f64 {
    let d = design(code);
    let g = datum_core::assembly::build_graph(&d);
    let eq = datum_core::spring_statics::solve(&d, &g, &[(0, 0, at)])
        .expect("equilibrium")
        .expect("loaded");
    eq.drivers
        .iter()
        .find(|e| e.joint == 0 && e.rotational)
        .expect("driver")
        .effort
        .value()
        .expect("unique")
}

#[test]
fn review_sqrt_at_lower_end_uses_analytic_work() {
    let code = pair("rise")
        .replace("360deg)", "1rad,0.00005rad)")
        .replace("emit assembly", "load(d,(0N,0N,-100N)); emit assembly");
    let src = format!(
        "fn rise(a: Angle) -> Length {{ return 1mm*(sqrt(a/1rad + 0.00000001) - 0.0001); }} {code}"
    );
    // d sqrt(t + 10^-8)/dt = 1/(2 sqrt(t + 10^-8)), in mm/rad.
    let expected = 50. / (0.00005_f64 + 1e-8).sqrt();
    let actual = torque(&src, 0.00005);
    assert!((actual - expected).abs() < 0.001, "{actual}");
}

#[test]
fn review_chain_transmits_signed_work() {
    let src=cam("lift").replace("360deg)","180deg,90deg)").replace("emit assembly(base,shaft,sled);", r#"
        let mid = move(box(5mm,5mm,2mm),20mm,0mm,0mm);
        let end = move(box(5mm,5mm,2mm),40mm,0mm,0mm);
        let output = provide(end.track, Fit { d: 2mm }, bore);
        let second = rail(provide(base.middle,Fit { d: 1mm },mark),provide(mid.track,Fit { d: 2mm },bore),0mm,40mm);
        let last = rail(provide(base.last,Fit { d: 1mm },mark),output,-20mm,0mm);
        couple(travel,second,[(0mm,0mm),(20mm,40mm)]);
        couple(second,last,-0.5);
        load(output,(0N,0N,-100N));
        emit assembly(base,shaft,sled,mid,end);"#);
    // 100 N times 10 mm/rad times 2 times -1/2 = -1000 N mm.
    let actual = torque(&src, std::f64::consts::FRAC_PI_2);
    assert!((actual + 1000.).abs() < 1e-4, "{actual}");
}

#[test]
fn review_cancellation_before_an_identity_table() {
    let code=PAIR.replace("DRIVE",r#"
        let end = box(8mm,5mm,2mm);
        let last = rail(provide(base.pin, Fit { d: 1mm },mark),provide(end.pad,Fit { d: 2mm },bore),-1mm,1mm);
        couple(turn,travel,feed);
        couple(travel,last,[(-1mm,-1mm),(1mm,1mm)]);
    "#).replace("base,shaft,sled)","base,shaft,sled,end)");
    // The difference is exactly zero over the entire turn.
    let src = format!("fn feed(a: Angle) -> Length {{ return a/1rad*1mm - a/1rad*1mm; }} {code}");
    let d = design(&src);
    let p = datum_core::mechanism::solve_pose(
        &d,
        &datum_core::assembly::build_graph(&d),
        &[(0, 0, 5.)],
    );
    assert!(p.reached() && p.coords[2][0] == 0.);
    reject(&src.replace(" - a/1rad*1mm", ""), "E0646", &["outside"]);
    // These sines agree at every pose. Independent interval arguments can
    // overshoot the table after multiplication, even after the sample budget.
    let uncertain =
        design(&src.replace("a/1rad*1mm - a/1rad*1mm", "10000000mm*(sin(a)-sin(a+0rad))"));
    let report = datum_core::motion_check::check_motion(
        &uncertain,
        &datum_core::assembly::build_graph(&uncertain),
        &mut datum_core::geom::StubBackend::new(),
    );
    assert_eq!(
        report.status(),
        datum_core::discharge::Status::Indeterminate
    );
}

#[test]
fn review_cubic_drag_from_zero() {
    use datum_core::drag::{Drag, Grab, Sight};
    let d = design(&format!(
        "fn cubic(a: Angle) -> Length {{ let t=a/1rad; return 1mm*t*t*t; }} {}",
        pair("cubic").replace("360deg", "1rad")
    ));
    let drag = Drag::new(&d, &datum_core::assembly::build_graph(&d), &[]).expect("drag");
    let grab = Grab {
        member: 2,
        point: [0.; 3],
    };
    let sight = Sight {
        from: [0., 0., 0.125],
        direction: [0., 1., 0.],
        pixel: 0.00001,
    };
    let moved = drag
        .pull(&drag.home().coordinates, &grab, &sight)
        .expect("pull");
    // (1/2)^3 mm = 1/8 mm.
    assert!(
        (moved.pose.coordinates[0][0] - 0.5).abs() < 1e-5,
        "{moved:?}"
    );
}

#[test]
fn review_atan2_touches_one_endpoint_only() {
    let src = format!(
        "fn rise(a: Angle) -> Length {{ return (180deg - atan2(a/1rad*1mm,-1mm))*1mm/1rad; }} {}",
        pair("rise")
    );
    let d = design(&src);
    let p = datum_core::mechanism::solve_pose(
        &d,
        &datum_core::assembly::build_graph(&d),
        &[(0, 0, 1.)],
    );
    // atan2(1,-1) = 3π/4.
    assert!(p.reached() && (p.coords[1][0] - std::f64::consts::FRAC_PI_4).abs() < 1e-9);
    reject(
        &src.replace("0deg,360deg", "-1deg,1deg"),
        "E0666",
        &["jump"],
    );
}

#[test]
fn review_defaults_after_the_input() {
    let src = cam("lift")
        .replace("a: Angle)", "a: Angle, k: Length = 10mm, h: Length = 2*k)")
        .replace("10mm *", "h *");
    let d = design(&src);
    let p = datum_core::mechanism::solve_pose(
        &d,
        &datum_core::assembly::build_graph(&d),
        &[(0, 0, std::f64::consts::FRAC_PI_2)],
    );
    // h = 2 × 10 mm, cos(π/2) = 0.
    assert!(p.reached() && (p.coords[1][0] - 20.).abs() < 1e-9, "{p:?}");
}

#[test]
fn formula_uses_selected_coordinates_at_both_ends() {
    // At 90° the lift is 10 mm. The independent slides stay at zero.
    let src = format!(
        "{LIFT}\n{}",
        PAIR.replace("pivot(a,b,0deg,360deg)", "rest(a,b)")
            .replace("rail(c,d,0mm,12mm)", "rest(c,d)")
            .replace("DRIVE", "couple(turn.turn_z,travel.slide_y,lift);")
    );
    let d = design(&src);
    let g = datum_core::assembly::build_graph(&d);
    let p = datum_core::mechanism::solve_pose(&d, &g, &[(0, 2, std::f64::consts::FRAC_PI_2)]);
    assert!(p.reached() && (p.coords[1][1] - 10.).abs() < 1e-8, "{p:?}");
    assert_eq!(p.coords[1][0], 0.);
    assert_eq!(p.coords[1][2], 0.);
}

/// Two shafts with 40 and 20 teeth, the slow one a screw: its nut is the last part. `law` ties nut and screw, `at` is where
/// the fast shaft (joint 1) stands.
fn geared_screw(law: &str, at: &str) -> String {
    format!(
        "{LIFT} fn main() {{ process fdm;
            let frame = box(200mm, 20mm, 5mm);
            let pin0 = cylinder(4mm, 45mm, datum_z());
            let pin1 = move(cylinder(4mm, 45mm, datum_z()), 30.1mm, 0mm, 0mm);
            let mark = move(cylinder(4mm, 45mm, datum_z()), 70mm, 0mm, 0mm);
            let slow = spur_gear(1mm, 40, 20deg, 6mm);
            let fast = move(rotate(spur_gear(1mm, 20, 20deg, 6mm), 0, 0, 1, 9deg), 30.1mm, 0mm, 0mm);
            let nut = move(box(8mm, 8mm, 2mm), 70mm, 0mm, 20mm);
            let screw = pivot(provide(frame.p0, Fit {{ d: 4mm }}, pin0), provide(slow.bore, Fit {{ d: 4.6mm }}, pin0));
            pivot(provide(frame.p1, Fit {{ d: 4mm }}, pin1), provide(fast.bore, Fit {{ d: 4.6mm }}, pin1), -180deg, 180deg{at});
            gear_drive(slow, fast);
            let travel = rail(provide(frame.way, Fit {{ d: 4mm }}, mark), provide(nut.way, Fit {{ d: 4.6mm }}, mark), -25mm, 25mm);
            couple(screw, travel, {law});
            load(provide(nut.tip, Fit {{ d: 1mm }}, mark), (0N, 0N, -100N));
            emit assembly(frame, slow, fast, nut); }}
         struct Fit {{ d: Length }}"
    )
}

fn effort_of(source: &str, joint: usize, at: f64) -> datum_core::spring_statics::Effort {
    let d = design(source);
    let g = datum_core::assembly::build_graph(&d);
    let eq = datum_core::spring_statics::solve(&d, &g, &[(joint, 0, at)])
        .expect("equilibrium")
        .expect("loaded");
    let drive = eq.drivers.iter().find(|e| e.joint == joint);
    drive.expect("the drive").effort
}

#[test]
fn a_nut_behind_a_gear_pair_loads_the_faster_shaft() {
    // 100 N * 8 mm / 2π = 127.3 N mm on the screw, half of that (0.0637 N m) on the shaft that turns twice as fast, the
    // other way round.
    let source = geared_screw("8mm / 360deg", ", 0deg");
    for at in [0.0, 1.0, -3.0] {
        let got = effort_of(&source, 1, at).value().expect("unique");
        assert!((got + 63.661_977).abs() < 1e-4, "{at} rad: {got} N mm");
    }
}

#[test]
fn a_function_behind_a_gear_pair_loads_the_faster_shaft() {
    // The screw stands at -at/2: 100 N * 10 mm/rad * sin(-at/2) * (-1/2).
    let source = geared_screw("lift", ", 0deg");
    for at in [0.0_f64, 1.0, -2.0] {
        let got = effort_of(&source, 1, at).value().expect("unique");
        assert!(
            (got - 500.0 * (at / 2.0).sin()).abs() < 1e-3,
            "{at} rad: {got} N mm"
        );
    }
}

#[test]
fn a_corner_of_a_table_has_an_effort_from_either_side() {
    use datum_core::spring_statics::Effort;
    // 1 mm in 45° of the screw, then three times as steep. The fast shaft turns the other way, so its lower side is the
    // steep one.
    let source = geared_screw(
        "[(-180deg,-4mm),(0deg,0mm),(45deg,1mm),(180deg,10mm)]",
        ", 0deg",
    );
    let torque = |mm: f64| -100.0 * mm / std::f64::consts::FRAC_PI_4 / 2.0;
    let Effort::Sides([lower, higher]) = effort_of(&source, 1, -std::f64::consts::FRAC_PI_2) else {
        panic!("one effort in a corner");
    };
    assert!((lower - torque(3.0)).abs() < 1e-3 && (higher - torque(1.0)).abs() < 1e-3);
    let past = effort_of(&source, 1, -2.0).value().expect("unique");
    assert!((past - torque(3.0)).abs() < 1e-3, "{past}");
}

#[test]
fn a_corner_of_a_function_has_no_effort_and_says_so() {
    let source = geared_screw("bent", ", 0deg");
    let source = format!(
        "fn bent(a: Angle) -> Length {{ return max(a * (2mm / 90deg), a * (6mm / 90deg)); }} {source}"
    );
    reject(&source, "E0841", &["corner", "screw", "travel"]);
    // Beside it the force is known: the steep side is up, where the fast shaft turns back.
    let source = source.replace("180deg, 0deg", "180deg, -1rad");
    let got = effort_of(&source, 1, -1.0).value().expect("unique");
    let want = -100.0 * 6.0 / std::f64::consts::FRAC_PI_2 / 2.0;
    assert!((got - want).abs() < 1e-3, "{got} N mm");
}

#[test]
fn the_sweep_of_a_geared_couple_bounds_the_nut() {
    let source = geared_screw("8mm / 360deg", "").replace(
        "load(provide(nut.tip, Fit { d: 1mm }, mark), (0N, 0N, -100N));",
        "",
    );
    let d = design(&source);
    let g = datum_core::assembly::build_graph(&d);
    let boxes = vec![
        Some(datum_core::geom::BBox {
            min: [-10.; 3],
            max: [10.; 3]
        });
        g.parts.len()
    ];
    let bound = |m: usize| {
        datum_core::motion_check::test_travel_bound(
            &d,
            &g,
            &boxes,
            1,
            [m, 0],
            [0., std::f64::consts::PI],
        )
    };
    // Half a turn of the fast shaft is a quarter of the screw, 2 mm of the nut.
    assert!(
        bound(3).is_some_and(|x| (x - 2.0).abs() < 1e-6),
        "{:?}",
        bound(3)
    );
    let r =
        datum_core::motion_check::check_motion(&d, &g, &mut datum_core::geom::StubBackend::new());
    assert!(r.sweeps.iter().any(|s| s.joint == 1
        && s.travels
            .iter()
            .any(|&(j, lo, hi)| j == 2 && (lo + 2.0).abs() < 1e-6 && (hi - 2.0).abs() < 1e-6)));
}

#[test]
fn a_free_pivot_must_be_stable_on_both_sides_of_a_table_corner() {
    // At -0.0001 rad the sled drops 0.001 * 0.0001 / (0.02 * pi / 180) mm.
    // 100 N releases 0.02865 N mm, more than 20 * (1 - cos(0.0001)) N mm.
    let source = pair("[(-90deg,-0.001mm),(-0.02deg,-0.001mm),(0deg,0mm),(90deg,0mm)]")
        .replace("0deg,360deg", "-90deg,90deg")
        .replace("0mm,12mm", "-2mm,12mm")
        .replace(
            "emit assembly",
            "load(d,(0N,0N,-100N));
            load(provide(shaft.pull, Fit { d: 1mm }, move(mark, 2mm, 0mm, 1mm)),(10N,0N,0N));
            emit assembly",
        );
    reject(&source, "E0843", &[]);
    // Reverse the lift. The left slope restores the pivot and the pull restores the flat side.
    let rising = source.replace("-0.001mm", "0.001mm");
    design(&rising);
    // A V-shaped lift increases potential on each side, even without the pull's curvature.
    design(&rising.replace("(90deg,0mm)", "(90deg,1mm)"));
    // Reversing the pull lowers energy by 20 * (1 - cos(q)) on the flat right side.
    reject(&rising.replace("(10N,0N,0N)", "(-10N,0N,0N)"), "E0843", &[]);
}

#[test]
fn four_round_trips_along_an_arc_bound_eight_mm() {
    let source = r#"struct Seat { d: Length }
fn stroke(q: Angle) -> Length {
    return 0.5mm * (1 - cos(4 * q));
}
fn main() {
    process fdm;
    let track = move(box(0.01mm, 0.01mm, 0.01mm), 0mm, 0.1mm, 0mm);
    let crank = move(box(0.01mm, 0.01mm, 0.01mm), 0mm, 0mm, 1mm);
    let car = box(0.01mm, 0.01mm, 0.01mm);
    let m = cylinder(1mm, 1mm, datum_z());
    let a = pivot(provide(track.pin, Seat {d: 1mm}, m),
                  provide(crank.bore, Seat {d: 1.6mm}, m), 0deg, 360deg, 0deg);
    let path = arc_path(100mm, 90deg);
    let b = rail_along(track, provide(car.guide, Seat {d: 1.6mm}, m), path, 0mm, 2mm);
    couple(a, b, stroke);
    emit assembly(track, crank, car);
}
"#;
    let d = design(source);
    let g = datum_core::assembly::build_graph(&d);
    let boxes = vec![
        Some(datum_core::geom::BBox {
            min: [0.; 3],
            max: [0.01; 3]
        });
        g.parts.len()
    ];
    let bound = datum_core::motion_check::test_travel_bound(
        &d,
        &g,
        &boxes,
        0,
        [2, 0],
        [0., std::f64::consts::TAU],
    );
    // Four periods, each 0 to 1 mm and back. The frame origin alone travels 4 * 2 = 8 mm.
    assert!(bound.is_some_and(|x| x.is_finite() && x >= 8.), "{bound:?}");
}

fn loaded_table_after_a_ratio() -> String {
    pair("3")
        .replace("pivot(a,b,0deg,360deg)", "rail(a,b,-1mm,1mm,0.1mm)")
        .replace("0mm,12mm", "-12mm,12mm")
        .replace(
            "emit assembly(base,shaft,sled);",
            "
            let last = box(8mm,5mm,2mm);
            let output = provide(last.pad, Fit { d: 2mm }, bore);
            let end = rail(provide(base.last, Fit { d: 1mm }, mark),output,-12mm,12mm);
            couple(travel,end,[(-3mm,-3mm),(0.3mm,0.3mm),(3mm,5.7mm)]);
            load(output,(0N,0N,-100N));
            emit assembly(base,shaft,sled,last);",
        )
}

#[test]
fn a_nearer_endpoint_does_not_hide_a_table_corner() {
    use datum_core::spring_statics::Effort;
    let source = loaded_table_after_a_ratio()
        .replace("-1mm,1mm,0.1mm", "0mm,1mm,0.00000008mm")
        .replace(
            "(-3mm,-3mm),(0.3mm,0.3mm),(3mm,5.7mm)",
            "(0mm,0mm),(0.0000008mm,0.0000008mm),(3mm,5.9999992mm)",
        );
    // 3 * 0.00000008 = 0.00000024 mm is nearer the end, but within 1e-6 mm
    // of the corner. The two slopes give 3 * 100 N and 3 * 2 * 100 N.
    let effort = effort_of(&source, 0, 8e-8);
    assert!(
        matches!(effort, Effort::Sides([a,b]) if (a-300.).abs()<1e-5 && (b-600.).abs()<1e-5),
        "{effort:?}"
    );
}

#[test]
fn a_rounded_knot_after_a_ratio_has_both_efforts() {
    use datum_core::spring_statics::Effort;
    let source = loaded_table_after_a_ratio();
    // 0.1 * 3 = 0.3 mm. At this knot 100 N * 3 * (1 or 2) gives 300 or 600 N.
    for at in [0.1, 0.1 - 2e-7, 0.1 + 2e-7] {
        let effort = effort_of(&source, 0, at);
        assert!(
            matches!(effort, Effort::Sides([a,b]) if (a-300.).abs()<1e-5 && (b-600.).abs()<1e-5),
            "{effort:?}"
        );
    }
    assert!((effort_of(&source, 0, 0.100001).value().expect("past") - 600.).abs() < 1e-5);
}

#[test]
fn an_external_rail_drives_a_free_gear_pair() {
    let source = geared_screw("8mm / 360deg", "")
        .replace(
            "pivot(provide(frame.p1",
            "let shaft = pivot(provide(frame.p1",
        )
        .replace(
            "gear_drive(slow, fast);",
            "
            let slide = move(box(8mm, 8mm, 2mm), 100mm, 0mm, 20mm);
            let input = rail(provide(frame.input, Fit { d: 4mm }, mark),
                provide(slide.pad, Fit { d: 4.6mm }, mark), -1mm, 1mm, 0mm);
            couple(input, shaft, 1rad/1mm);
            gear_drive(slow, fast);",
        )
        .replace("fast, nut)", "fast, nut, slide)");
    // 1 rad/mm * (-20/40) * 8 mm/(2 pi rad) * 100 N = -63.662 N.
    let effort = effort_of(&source, 2, 0.).value().expect("holding force");
    assert!((effort + 63.662).abs() < 0.001, "{effort}");
    let held = source.replace("pin0));", "pin0), -180deg, 180deg, 0deg);");
    reject(&held, "E0647", &["gear_drive"]);
}

fn pivot_with_kink() -> String {
    format!(
        "fn lift(a: Angle) -> Length {{ return max(a/90deg, -a/90deg) * 2mm; }} {}",
        pair("lift")
            .replace("0deg,360deg", "-90deg,90deg,0deg")
            .replace(
                "emit assembly",
                "load(b,(0N,0N,0N),(0N*1mm,0N*1mm,100N*1mm)); emit assembly"
            )
    )
}

#[test]
fn a_transverse_force_does_no_work_through_a_kink() {
    let loaded = |force: &str| {
        pivot_with_kink().replace("emit assembly", &format!("load(d,{force}); emit assembly"))
    };
    // (100,0,0) N dotted with any (0,0,dz) mm is zero. Only +100 N mm needs cancelling.
    let effort = effort_of(&loaded("(100N,0N,0N)"), 0, 0.)
        .value()
        .expect("unique");
    assert!((effort + 100.).abs() < 1e-5, "{effort}");
    reject(&loaded("(100N,0N,1N)"), "E0841", &["corner"]);
}

#[test]
fn an_unloaded_kink_does_not_change_the_holding_torque() {
    let source = pivot_with_kink();
    // The unloaded sled does no work. The hold cancels +100 N mm in both directions.
    let effort = effort_of(&source, 0, 0.).value().expect("unique torque");
    assert!((effort + 100.).abs() < 1e-5, "{effort}");
    let zero = source.replace("emit assembly", "load(d,(0N,0N,0N)); emit assembly");
    assert!((effort_of(&zero, 0, 0.).value().expect("zero load") + 100.).abs() < 1e-5);
    // A second stage that carries load still needs the kink's slope.
    let loaded = source.replace(
        "emit assembly(base,shaft,sled);",
        "
        let last = box(8mm,5mm,2mm);
        let output = provide(last.pad, Fit { d: 2mm }, bore);
        let end = rail(provide(base.last, Fit { d: 1mm }, mark),output,0mm,12mm);
        couple(travel,end,1);
        load(output,(0N,0N,-100N));
        emit assembly(base,shaft,sled,last);",
    );
    reject(&loaded, "E0841", &["corner"]);
}

fn drag_from_a_corner(source: &str, target: f64) -> [f64; 2] {
    drag_member_from_corner(source, target, 2)
}

fn drag_member_from_corner(source: &str, target: f64, member: usize) -> [f64; 2] {
    use datum_core::drag::{Drag, Grab, Sight};
    let d = design(
        &source
            .replace("0deg,360deg", "-1rad,1rad,0rad")
            .replace("0mm,12mm", "-3mm,3mm"),
    );
    let drag = Drag::new(&d, &datum_core::assembly::build_graph(&d), &[]).expect("drag");
    let grab = Grab {
        member,
        point: [0.; 3],
    };
    let sight = Sight {
        from: [0., 0., target],
        direction: [0., 1., 0.],
        pixel: 1e-5,
    };
    let moved = drag
        .pull(&drag.home().coordinates, &grab, &sight)
        .expect("pull");
    let q = moved.pose.coordinates;
    [q[0][0], q[member - 1][0]]
}

#[test]
fn dragging_the_second_follower_off_a_dwell() {
    let source = pair("[(-1rad,-1mm),(0rad,0mm),(1rad,0mm)]").replace(
        "emit assembly(base,shaft,sled);",
        "
          let last = box(8mm,5mm,2mm);
          let end = rail(provide(base.last, Fit { d: 1mm }, mark),
              provide(last.pad, Fit { d: 2mm }, bore), -6mm, 6mm);
          couple(travel,end,2);
          emit assembly(base,shaft,sled,last);",
    );
    // -0.5 mm / 2 / (1 mm/rad) = -0.25 rad.
    let [angle, lift] = drag_member_from_corner(&source, -0.5, 3);
    assert!(
        (angle + 0.25).abs() < 1e-5 && (lift + 0.5).abs() < 1e-5,
        "{angle}, {lift}"
    );
}

#[test]
fn dragging_off_a_dwell_uses_the_moving_side() {
    // At 1 mm/rad on the left, -0.5 mm needs -0.5 rad. There is no positive lift.
    let code = pair("[(-1rad,-1mm),(0rad,0mm),(1rad,0mm)]");
    let [angle, lift] = drag_from_a_corner(&code, -0.5);
    assert!(
        (angle + 0.5).abs() < 1e-5 && (lift + 0.5).abs() < 1e-5,
        "{angle}, {lift}"
    );
    assert_eq!(drag_from_a_corner(&code, 0.5), [0., 0.]);
    let limited = code.replace("0mm,12mm", "-1mm,0mm");
    let [angle, _] = drag_from_a_corner(&limited, -0.5);
    assert!((angle + 0.5).abs() < 1e-5, "{angle}");
}

#[test]
fn dragging_through_a_function_kink_uses_each_side() {
    let code = format!(
        "fn lift(a: Angle) -> Length {{ return max(a/1rad, 2*a/1rad) * 1mm; }} {}",
        pair("lift")
    );
    // A half millimetre at 1 mm/rad on the left, 2 mm/rad on the right.
    for (target, want) in [(-0.5, -0.5), (0.5, 0.25)] {
        let [angle, lift] = drag_from_a_corner(&code, target);
        assert!(
            (angle - want).abs() < 1e-5 && (lift - target).abs() < 1e-5,
            "{angle}, {lift}"
        );
    }
}

#[test]
fn a_followers_coverage_includes_the_peak_between_poses() {
    // Each of the 16 periods has lift 0 at its ends and 0.02 * (1 - (-1)) = 0.04 mm halfway.
    let code = format!(
        "fn pulse(q: Angle) -> Length {{ return 0.02mm * (1 - cos(16*q)); }} {}",
        pair("pulse")
    );
    let d = design(&code);
    let g = datum_core::assembly::build_graph(&d);
    let r =
        datum_core::motion_check::check_motion(&d, &g, &mut datum_core::geom::StubBackend::new());
    let sweep = &r.sweeps[0];
    assert!(
        sweep
            .travels
            .iter()
            .any(|&(j, lo, hi)| j == 1 && lo.abs() < 1e-8 && (hi - 0.04).abs() < 1e-8),
        "{:?}",
        sweep.travels
    );
}
