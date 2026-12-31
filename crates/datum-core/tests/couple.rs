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
fn refuse_an_untransmitted_load() {
    let code = pair("8mm/360deg").replace("emit assembly", "load(d,(0N,0N,-100N)); emit assembly");
    reject(&code, "E0841", &["couple", "load", "force"]);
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
