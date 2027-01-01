use datum_core::assembly::build_graph;
use datum_core::discharge::Status;
use datum_core::drag::{Drag, Grab, Sight};
use datum_core::ir::Design;
use datum_core::mechanism::solve_pose;
use datum_core::motion_check::{check_motion, MotionReport};
use datum_core::pipeline::compile;

const HINGES: &str = include_str!("fixtures/couple_hinges.datum");
const RACK: &str = include_str!("fixtures/couple_rack.datum");
const STROKE: &str = include_str!("fixtures/couple_stop.datum");

fn design(code: &str) -> Design {
    let r = compile(code);
    assert!(r.accepted(), "{:?}", r.diagnostics);
    r.design.expect("design")
}

fn sweep(code: &str) -> MotionReport {
    let d = design(code);
    check_motion(
        &d,
        &build_graph(&d),
        &mut datum_core::geom::StubBackend::new(),
    )
}

fn stroke(law: &str) -> String {
    STROKE.replace(
        "[(0deg,0mm),(10deg,0mm),(10.5deg,5mm),(11deg,0mm),(360deg,0mm)]",
        law,
    )
}

#[test]
fn closing_pivot_counts_all_32_turns() {
    let r = sweep(HINGES);
    let s = &r.sweeps[0];
    assert!(
        s.out_of_range.iter().any(|&(j, x, y)| j == 2
            && (x.to_degrees() - 360.).abs() < 1e-6
            && (y.to_degrees() - 32. * 360.).abs() < 1e-5),
        "{:?}",
        s.out_of_range
    );
    assert!(s.moved_with.contains(&2));
    assert!(s
        .travels
        .iter()
        .any(|&(j, _, hi)| j == 2 && (hi.to_degrees() - 11520.).abs() < 1e-5));
    assert_eq!(r.status(), Status::Fail);
}

#[test]
fn unswept_rest_needs_a_range() {
    let code = stroke("1")
        .replace("pivot(", "rest(")
        .replace(",0deg,360deg);", ");")
        .replace("couple(turn,", "couple(turn.slide_y,");
    let r = sweep(&code);
    assert_eq!(r.status(), Status::Indeterminate);
    assert!(
        r.unturned
            .iter()
            .any(|(_, why)| why.contains("slide_y") && why.contains("range")),
        "{:?}",
        r.unturned
    );
    let no_ranges = code
        .replace("rail(", "pivot(")
        .replace(",0mm,5mm);", ");")
        .replace("slide_y,slideway,1);", "slide_y,slideway,1deg/1mm);");
    let free_pivot = stroke("8mm/360deg").replace(",0deg,360deg);", ");");
    for machine in [no_ranges, free_pivot] {
        let r = sweep(&machine);
        assert!(r.sweeps.is_empty() && r.status() == Status::Indeterminate);
        assert!(r
            .unturned
            .iter()
            .any(|(_, why)| why.contains("turn") && why.contains("range")));
    }
}

#[test]
fn the_pinion_reaches_a_table_corner() {
    let r = sweep(RACK);
    // Pitch radius 5 mm. Track coordinate is home + 5 mm times the pinion angle.
    let x = 5. * 36.02_f64.to_radians();
    assert!(
        r.sweeps.iter().any(|s| s
            .out_of_range
            .iter()
            .any(|&(j, q, y)| j == 2 && (q - x).abs() < 1e-6 && (y - 5.).abs() < 1e-6)),
        "{:?}",
        r.sweeps.iter().map(|s| &s.out_of_range).collect::<Vec<_>>()
    );
}

const CUT_LEADER: &str = include_str!("fixtures/couple_cut_leader.datum");

#[test]
fn a_closing_leader_at_270_degrees_advances_six_mm() {
    let d = design(CUT_LEADER);
    let p = solve_pose(&d, &build_graph(&d), &[(1, 0, 270_f64.to_radians())]);
    assert!(
        p.reached()
            && (p.coords[2][0].to_degrees() - 270.).abs() < 1e-5
            && (p.coords[3][0] - 6.).abs() < 1e-6,
        "{p:?}"
    );
}

#[test]
fn table_range_survives_the_geometry_cap() {
    let code=stroke("concat([(i * 0.01deg, 0mm) for i in 0..401],[(4.001deg,0mm),(4.002deg,8mm),(4.003deg,0mm),(360deg,0mm)])");
    let r = sweep(&code);
    assert!(r.sweeps[0]
        .out_of_range
        .iter()
        .any(|&(j, x, y)| j == 1 && (x.to_degrees() - 4.002).abs() < 1e-9 && y == 8.));
    assert_eq!(r.status(), Status::Fail);
    assert_eq!(
        sweep(&code.replace("4.002deg,8mm", "4.002deg,4mm")).status(),
        Status::Indeterminate
    );
}

fn pull(d: &Design, member: usize, start: f64, z: f64) -> Vec<Vec<f64>> {
    let drag = Drag::new(d, &build_graph(d), &[]).expect("movable");
    let mut q = drag.home().coordinates.clone();
    q[0][0] = start.to_radians();
    let grab = Grab {
        member,
        point: [0.; 3],
    };
    let sight = Sight {
        from: [0., 0., z],
        direction: [0., 1., 0.],
        pixel: 0.001,
    };
    // One pointer event allows four steps of at most 0.35 rad. Continue from its result.
    for _ in 0..4 {
        let next = drag.pull(&q, &grab, &sight).expect("pull");
        q = next.pose.coordinates;
        if next.end != datum_core::drag::End::Underway {
            break;
        }
    }
    q
}

#[test]
fn pulling_the_sled_turns_the_closing_hinge() {
    let d = design(&CUT_LEADER.replace(",0deg,360deg,0deg);", ");").replace(
        "wheel.c,Fit { d: 2mm },bore));",
        "wheel.c,Fit { d: 2mm },bore),0deg,360deg);",
    ));
    let q = pull(&d, 3, 0., 2.);
    assert!(
        (q[3][0] - 2.).abs() < 0.001
            && (q[2][0].to_degrees() - 90.).abs() < 0.05
            && (q[1][0] - q[2][0]).abs() < 1e-6,
        "{q:?}"
    );
}

#[test]
fn drag_follows_a_two_microdegree_rise() {
    let d = design(&stroke(
        "[(0deg,0mm),(0.000002deg,2mm),(0.000004deg,0mm),(360deg,0mm)]",
    ));
    let q = pull(&d, 2, 0.000001, 1.5);
    // 1 mm per microdegree on the rising branch.
    assert!(
        (q[1][0] - 1.5).abs() < 0.001 && (q[0][0].to_degrees() - 0.0000015).abs() < 1e-9,
        "{q:?}"
    );
}

#[test]
fn a_decimal_endpoint_matches_the_chained_stroke() {
    let code = stroke("0.1")
        .replace("pivot(", "rail(")
        .replace("0deg,360deg);", "0mm,3mm);")
        .replace(
            "emit assembly(stop,shaft,sled);",
            r#"
    let third = move(box(1mm,1mm,1mm),40mm,0mm,0mm);
    let guide = move(cylinder(1mm,1mm,datum_z()),40mm,0mm,0mm);
    let third_way = rail(provide(stop.third,Fit { d: 1mm },guide),
                         provide(third.track,Fit { d: 2mm },guide),0mm,3mm);
    couple(slideway,third_way,[(0mm,0mm),(0.3mm,1mm)]);
    emit assembly(stop,shaft,sled,third);"#,
        );
    let formula = with_function(&code, "0.1", "(x: Length) -> Length", "return x*0.1;");
    for code in [code, formula] {
        let d = design(&code);
        let p = solve_pose(&d, &build_graph(&d), &[(0, 0, 3.)]);
        assert!(p.reached() && (p.coords[2][0] - 1.).abs() < 1e-8, "{p:?}");
        assert!(!compile(&code.replace("0.3mm,1mm", "0.299mm,1mm")).accepted());
    }
}

#[test]
fn a_table_corner_is_found_through_the_closing_hinge() {
    // Two coaxial bearings. The second follows the same angle.
    let code=CUT_LEADER.replace("360deg,0deg);","120deg,0deg);")
        .replace("Fit { d: 1mm },mark),provide(wheel.c,Fit { d: 2mm },bore)", "Fit { d: 1mm },move(mark,0mm,0mm,3mm)),provide(wheel.c,Fit { d: 2mm },move(bore,0mm,0mm,3mm))")
        .replace("8mm/360deg","[(0deg,0mm),(73.11deg,0mm),(73.12deg,10mm),(73.13deg,0mm),(120deg,0mm)]");
    let formula = with_function(
        &code,
        "[(0deg,0mm),(73.11deg,0mm),(73.12deg,10mm),(73.13deg,0mm),(120deg,0mm)]",
        "(a: Angle) -> Length",
        "if a < 73.12deg { return 10mm*max(0,(a-73.11deg)/0.01deg); }
        return 10mm*max(0,(73.13deg-a)/0.01deg);",
    );
    for code in [code, formula] {
        let r = sweep(&code);
        assert!(r
            .sweeps
            .iter()
            .any(|s| s.out_of_range.iter().any(|&(j, x, y)| j == 3
                && (x.to_degrees() - 73.12).abs() < 1e-5
                && (y - 10.).abs() < 1e-4)));
    }
}

#[test]
fn the_curved_rack_reaches_the_pinion_peak() {
    let code = RACK
        .replace(
            "[(0mm,0mm,0mm),(35mm,0mm,0mm)]",
            "[(60mm*sin(5deg*i),60mm*(1-cos(5deg*i)),0.05mm*i*i) for i in 0..10]",
        )
        .replace("4.292036732051034mm,30mm", "20mm,35mm")
        .replace("-0.5mm", "0mm")
        .replace("20mm,28mm", "20mm,24mm");
    let formula = rack_formula(&code);
    for code in [code, formula] {
        let r = sweep(&code);
        let s = &r.sweeps[0];
        // The triangular stroke reaches 5 mm at 36.02° of pinion turn, whichever its sense.
        assert!(
            s.travels
                .iter()
                .any(|&(j, _, hi)| j == 2 && (hi - 5.).abs() < 1e-6),
            "{:?}",
            s.travels
        );
        assert!(
            s.out_of_range
                .iter()
                .any(|&(j, _, y)| j == 2 && (y - 5.).abs() < 1e-6),
            "{:?}",
            s.out_of_range
        );
    }
}

fn with_function(code: &str, old: &str, params: &str, body: &str) -> String {
    format!("fn law{params} {{ {body} }}\n{}", code.replace(old, "law"))
}

#[test]
fn formula_closing_follower_counts_32_turns() {
    let code = with_function(HINGES, "32", "(a: Angle) -> Angle", "return a*32;");
    let r = sweep(&code);
    assert!(
        r.sweeps.iter().any(|s| s
            .out_of_range
            .iter()
            .any(|&(j, _, v)| j == 2 && (v.to_degrees() - 11520.).abs() < 1e-5)),
        "{r:?}"
    );
}

#[test]
fn formula_rest_without_range_is_open() {
    let code = stroke("law")
        .replace("pivot(", "rest(")
        .replace(",0deg,360deg);", ");")
        .replace("couple(turn,", "couple(turn.slide_y,");
    let r = sweep(&format!("fn law(x: Length) -> Length {{return x;}} {code}"));
    assert_eq!(r.status(), Status::Indeterminate);
    assert!(r
        .unturned
        .iter()
        .any(|(_, why)| why.contains("slide_y") && why.contains("range")));
}

fn rack_formula(code: &str) -> String {
    let table = RACK
        .split("couple(wheel,follower,")
        .nth(1)
        .expect("law")
        .split(");")
        .next()
        .expect("table");
    with_function(
        code,
        table,
        "(a: Angle) -> Length",
        "if a < -36.02deg { return 5mm*max(0,(a+36.03deg)/0.01deg); }
        if a < 0deg { return 5mm*max(0,(-a-36.01deg)/0.01deg); }
        if a < 36.02deg { return 5mm*max(0,(a-36.01deg)/0.01deg); }
        return 5mm*max(0,(36.03deg-a)/0.01deg);",
    )
}

#[test]
fn formula_rack_visits_peak() {
    let code = rack_formula(RACK);
    let r = sweep(&code);
    // 5 mm pitch radius times the 36.02° position of the apex.
    let x = 5. * 36.02_f64.to_radians();
    assert!(
        r.sweeps.iter().any(|s| s
            .out_of_range
            .iter()
            .any(|&(j, q, y)| j == 2 && (q - x).abs() < 1e-6 && (y - 5.).abs() < 1e-6)),
        "{r:?}"
    );
}

fn screw(code: &str) -> String {
    with_function(
        code,
        "8mm/360deg",
        "(a: Angle) -> Length",
        "return 8mm*(a/360deg);",
    )
}

#[test]
fn formula_closing_leader_and_reverse_drag() {
    let d = design(&screw(CUT_LEADER));
    let p = solve_pose(&d, &build_graph(&d), &[(1, 0, 270_f64.to_radians())]);
    assert!(p.reached() && (p.coords[3][0] - 6.).abs() < 1e-6, "{p:?}");
    let d = design(&screw(
        &CUT_LEADER.replace(",0deg,360deg,0deg);", ");").replace(
            "wheel.c,Fit { d: 2mm },bore));",
            "wheel.c,Fit { d: 2mm },bore),0deg,360deg);",
        ),
    ));
    let q = pull(&d, 3, 0., 2.);
    assert!(
        (q[2][0].to_degrees() - 90.).abs() < 0.05 && (q[1][0] - q[2][0]).abs() < 1e-6,
        "{q:?}"
    );
}

#[test]
fn formula_preserves_range_failure_beyond_geometry_cap() {
    let code=stroke("concat([(i*0.01deg,0mm) for i in 0..401],[(4.001deg,0mm),(4.002deg,4mm),(4.003deg,0mm),(360deg,0mm)])")
        .replace("emit assembly(stop,shaft,sled);",r#"
        let end=box(2mm,2mm,1mm);
        let last=rail(provide(stop.end,Fit { d: 1mm },pin),provide(end.post,Fit { d: 2mm },bore),0mm,5mm);
        couple(slideway,last,twice);
        emit assembly(stop,shaft,sled,end);"#);
    let r = sweep(&format!(
        "fn twice(x: Length) -> Length {{return x*2;}} {code}"
    ));
    // The 4 mm knot doubles to 8 mm after the 400th point.
    assert!(
        r.sweeps
            .iter()
            .any(|s| s.out_of_range.iter().any(|&(j, x, y)| j == 2
                && (x.to_degrees() - 4.002).abs() < 1e-7
                && (y - 8.).abs() < 1e-6)),
        "{r:?}"
    );
}

#[test]
fn formula_drag_on_two_microdegree_rise() {
    let code = stroke("law");
    let d=design(&format!("fn law(a: Angle) -> Length {{ if a < 0.000002deg {{return a/0.000001deg*1mm;}} return max(0mm,4mm-a/0.000001deg*1mm); }} {code}"));
    let q = pull(&d, 2, 0.000001, 1.5);
    assert!((q[0][0].to_degrees() - 0.0000015).abs() < 1e-9, "{q:?}");
}
