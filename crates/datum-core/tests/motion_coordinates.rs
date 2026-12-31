use datum_core::assembly::{build_graph, solve};
use datum_core::drag::Drag;
use datum_core::geom::StubBackend;
use datum_core::ir::{Coordinate, Design, MechKind, MotionRef};
use datum_core::joint_table::{
    Motion::{About, Along},
    Motions,
};
use datum_core::mechanism::{joint_values, pose_value, solve_pose};
use datum_core::motion_check::check_motion;
use datum_core::pipeline::compile;

fn machine(closed: bool, reverse: bool) -> (Design, usize) {
    let source = r#"
struct Fit { d: Length }
fn main() {
    process fdm;
    let a = box(1mm, 3mm, 1mm);
    let b = move(box(1mm, 3mm, 1mm), 0mm, 0mm, 2mm);
    let zero = cylinder(1mm, 1mm, datum_z());
    let tip = move(zero, 0mm, 2mm, 0mm);
    let fit = Fit { d: 1mm };
    JOINTS
    emit assembly(a,b);
}
"#;
    let first = "rest(provide(a.base, fit, zero), provide(b.base, fit, zero));";
    let second = "rest(provide(a.tip, fit, tip), provide(b.tip, fit, tip));";
    let mut list = vec![first];
    if closed {
        list.push(second);
    }
    if reverse {
        list.reverse();
    }
    let r = compile(&source.replace("JOINTS", &list.join("\n")));
    assert!(r.accepted(), "{:?}", r.diagnostics);
    let mut d = r.design.expect("design");
    let j = usize::from(reverse);
    for c in &mut d.connectors {
        let Some(i) = c.kind.mech_joint() else {
            continue;
        };
        let ways = [Along(u8::from(i != j)), About(2)];
        let kind = MechKind::Motions(Motions::new(&ways).expect("two distinct motions"));
        let m = &mut d.mech_joints[i];
        m.kind = kind;
        let mut coordinates = [Coordinate::default(); 2];
        if i == j {
            coordinates[0].range = Some((-1.0, 1.0));
            coordinates[1].range = Some((0.0, std::f64::consts::FRAC_PI_2));
            coordinates[1].at = Some(0.0);
        }
        m.set_coordinates(&coordinates);
        c.kind = kind.connector(i);
        c.intended_free = kind.table().intended();
    }
    (d, j)
}

#[test]
fn driving_only_the_turn_pushes_the_slide_past_its_stop() {
    for reverse in [false, true] {
        let (d, j) = machine(true, reverse);
        let graph = build_graph(&d);
        let turn = MotionRef {
            joint: j,
            component: 1,
        };
        let slide = MotionRef {
            joint: j,
            component: 0,
        };
        let report = check_motion(&d, &graph, &mut StubBackend::new());
        assert_eq!(report.sweeps.len(), 1, "{report:?}");
        let s = &report.sweeps[0];
        assert_eq!(s.driver(), turn);
        assert!(s.unsolved.is_empty(), "{s:?}");
        // The point (0,2) stays at X=0. Thus x - 2 sin(theta) = 0.
        // On 16 equal intervals of 0..90°, the first past 30° is 6*90°/16.
        let theta = 6.0 * std::f64::consts::FRAC_PI_2 / 16.0;
        let &[(k, at, x)] = s.out_of_range.as_slice() else {
            panic!("{s:?}")
        };
        assert_eq!(d.motion_ref(k), slide);
        assert!((at - theta).abs() < 1e-9, "{at}");
        assert!((x - 2.0 * theta.sin()).abs() < 1e-7, "{x}");
        for (m, hi) in [(slide, 2.0), (turn, std::f64::consts::FRAC_PI_2)] {
            assert!(
                s.travels.iter().any(|&(k, l, h)| d.motion_ref(k) == m
                    && l.abs() < 1e-7
                    && (h - hi).abs() < 1e-7),
                "{s:?}"
            );
        }
    }
}

#[test]
fn each_coordinate_has_its_own_pose_override_and_drag_row() {
    let (mut d, j) = machine(false, false);
    d.mech_joints[j].at = Some(-0.2);
    let graph = build_graph(&d);
    assert_eq!(pose_value(&d, j), [-0.2, 0.0]);
    let pose = solve_pose(&d, &graph, &[(j, 1, 0.3)]);
    assert!(pose.converged);
    assert_eq!(pose.coords[j], [-0.2, 0.3]);
    let solved = solve(&d, &graph);
    assert_eq!(
        joint_values(&d, &graph, &solved)[j].as_deref(),
        Some(&[-0.2, 0.0][..])
    );
    let drag = Drag::new(&d, &graph, &[]).expect("two free motions");
    assert_eq!(drag.rows().len(), 2);
    for (r, row) in drag.rows().iter().enumerate() {
        let m = d.motion_ref(row.joint);
        let moved = drag
            .set(&drag.home().coordinates, r, 0.4)
            .expect("inside both ranges");
        let q = &moved.pose.coordinates[j];
        assert!((q[m.component] - 0.4).abs() < 1e-6);
        assert!((q[1 - m.component] - [-0.2, 0.0][1 - m.component]).abs() < 1e-6);
    }
}

#[test]
fn the_solver_refuses_a_singular_three_turn_pose() {
    let (mut d, j) = machine(false, false);
    let kind =
        MechKind::Motions(Motions::new(&[About(0), About(1), About(2)]).expect("three turns"));
    d.mech_joints[j].kind = kind;
    d.mech_joints[j].set_coordinates(&[Coordinate::default(); 3]);
    d.connectors[0].kind = kind.connector(j);
    d.connectors[0].intended_free = kind.table().intended();
    let graph = build_graph(&d);
    for angle in [80_f64, 90_f64] {
        let pose = solve_pose(&d, &graph, &[(j, 1, angle.to_radians())]);
        assert_eq!(pose.reached(), angle == 80.0);
    }
}

#[test]
fn the_pose_reports_the_passive_motion_on_a_cut() {
    let (mut d, j) = machine(true, true);
    let theta = 20_f64.to_radians();
    d.mech_joints[j].additional[0].at = Some(theta);
    let g = build_graph(&d);
    let pose = solve_pose(&d, &g, &[]);
    assert!(pose.reached());
    // Translation cancels the X offset of the rotated mark at Y=2.
    let x = 2.0 * theta.sin();
    assert!((pose.coords[j][0] - x).abs() < 1e-7, "{:?}", pose.coords);
    let solved = solve(&d, &g);
    let rows = datum_core::machine::joints(&d, &g, &solved);
    for (component, value) in [x, theta].into_iter().enumerate() {
        let row = rows
            .iter()
            .find(|row| row.joint == j && row.component == component)
            .expect("motion row");
        assert!((row.value.expect("value") - value).abs() < 1e-7);
        let slot = MotionRef {
            joint: j,
            component,
        }
        .slot(&d);
        assert_eq!(d.motion_angular(slot), component == 1);
    }
}

#[test]
fn two_slides_on_the_same_line_cannot_be_read_uniquely() {
    let (mut d, j) = machine(false, false);
    // Rz(90°) maps +Y to -X, so the two travels only determine a difference.
    let kind = MechKind::Motions(Motions::new(&[Along(0), About(2), Along(1)]).expect("axes"));
    d.mech_joints[j].kind = kind;
    d.mech_joints[j].set_coordinates(&[
        Coordinate::default(),
        Coordinate {
            at: Some(std::f64::consts::FRAC_PI_2),
            range: None,
        },
        Coordinate::default(),
    ]);
    d.connectors[0].kind = kind.connector(j);
    d.connectors[0].intended_free = kind.table().intended();
    let graph = build_graph(&d);
    let solved = solve(&d, &graph);
    assert!(!solve_pose(&d, &graph, &[]).reached());
    assert!(
        datum_core::mechanism::range_diagnostics(&d, &graph, &solved)
            .iter()
            .any(|e| e.code.as_deref() == Some("E0626"))
    );
}

#[test]
fn repeated_joints_require_the_same_motion_order_and_limits() {
    let source = r#"
struct Seat { d: Length }
fn make() -> Part {
    let base = box(5mm, 6mm, 1mm);
    let top = move(box(6mm, 5mm, 1mm), 0mm, 0mm, 1mm);
    let mark = cylinder(1mm, 1mm, datum_z());
    let seat = Seat { d: 1mm };
    rest(provide(base.upper, seat, mark), provide(top.lower, seat, mark));
    return assembly(base, top);
}
fn main() { process fdm; let spare = make(); emit make(); }
"#;
    let r = compile(source);
    assert!(r.accepted(), "{:?}", r.diagnostics);
    let roots: Vec<_> = r.emits.iter().filter_map(|e| e.shape).collect();
    let mut d = r.design.expect("design");
    let set = |d: &mut Design, i: usize, ways: [_; 2]| {
        let kind = MechKind::Motions(Motions::new(&ways).expect("two motions"));
        d.mech_joints[i].kind = kind;
        d.connectors[i].kind = kind.connector(i);
        d.connectors[i].intended_free = kind.table().intended();
    };
    let repeated = |d: &Design| {
        datum_core::unjoined::unjoined(d, &roots)
            .repeats
            .contains(&0)
    };
    let order = [Along(0), About(2)];
    set(&mut d, 0, order);
    set(&mut d, 1, order);
    assert!(repeated(&d));
    set(&mut d, 0, [About(2), Along(0)]);
    assert!(!repeated(&d), "turning before sliding changes the joint");
    set(&mut d, 0, order);
    let stops = Coordinate {
        range: Some((-0.5, 0.5)),
        at: Some(0.0),
    };
    for m in &mut d.mech_joints {
        m.set_coordinates(&[Coordinate::default(), stops]);
    }
    assert!(repeated(&d));
    d.mech_joints[0].additional[0].range = Some((-0.5, 0.25));
    assert!(!repeated(&d));
    d.mech_joints[0].additional[0] = stops;
    d.mech_joints[0].additional[0].at = Some(0.1);
    assert!(!repeated(&d));
}
