use super::*;

type Follows = (usize, Vec<(usize, f64)>);

/// The turns of a train of plain pivots, joint 0 leading: `(joint, follows, by)`.
fn turns(rows: &[&[(usize, i128)]]) -> (Vec<Follows>, Vec<Fault>) {
    let design = Design::default();
    let order = Order {
        design: &design,
        set: &[],
    };
    let (couplings, faults) = settle(&order, rows, &[]);
    (
        couplings
            .into_iter()
            .map(|c| {
                (
                    c.follower.joint,
                    c.of.into_iter().map(|(m, v)| (m.joint, v)).collect(),
                )
            })
            .collect(),
        faults,
    )
}

// Value: protects=turns of a train are those of the hand calculation; fails_when=a sign or a carrier is wrong
// in the elimination; why_new=new solver; seam=none
#[test]
fn trains_turn_as_worked_out_by_hand() {
    // 16 on 24 on 12 teeth: the idler turns back by 16/24, the last one forth by 16/12.
    let (got, faults) = turns(&[&[(0, 16), (1, 24)], &[(1, 24), (2, 12)]]);
    assert_eq!(got, [(1, vec![(0, -2.0 / 3.0)]), (2, vec![(0, 4.0 / 3.0)])]);
    assert_eq!(faults, []);
    // Two gears on one part (joint 1): 10 on 40, 12 on 36 of the same part: 1/4 · 1/3.
    let (got, _) = turns(&[&[(0, 10), (1, 40)], &[(1, 12), (2, 36)]]);
    assert_eq!(got[1], (2, vec![(0, 1.0 / 12.0)]));
    // A sun of 24 that stands on the frame, a planet of 12 (joint 1) on a carrier (joint 0): the sun turns by
    // -θ0 against the carrier, so the planet turns on it by +2.
    let (got, _) = turns(&[&[(0, -24), (1, 12)]]);
    assert_eq!(got, [(1, vec![(0, 2.0)])]);
}

#[test]
fn a_differential_of_two_planets_turns_its_carrier_by_the_mean() {
    // Joints: 0 and 1 the suns (18) on the frame, 2 the carrier on the frame, 3 and 4 the planets (12) on it.
    let sun = |s: usize, p: usize| [(s, 18), (2, -18), (p, 12)];
    let (got, faults) = turns(&[&sun(0, 3), &[(3, 12), (4, 12)], &sun(1, 4)]);
    assert_eq!(faults, []);
    // Willis: θ2 = (θ0 + θ1)/2; a planet against the carrier: -(18/12)(θ0 - θ2) = -0.75 θ0 + 0.75 θ1.
    let both = |a: f64, b: f64| vec![(0, a), (1, b)];
    assert_eq!(got[0], (2, both(0.5, 0.5)));
    assert_eq!(got[1], (3, both(-0.75, 0.75)));
    assert_eq!(got[2], (4, both(0.75, -0.75)));
}

fn locked_pairs(pairs: &[(&[(usize, i128)], usize)]) -> Vec<usize> {
    let order = Order {
        design: &Design::default(),
        set: &[],
    };
    let rows: Vec<_> = pairs.iter().map(|p| p.0).collect();
    let (couplings, _) = settle(&order, &rows, &[]);
    locked(order.design, pairs, &couplings)
}

#[test]
fn a_ring_of_three_locks_and_one_of_four_does_not() {
    let mesh = |a: usize, b: usize| [(a, 20), (b, 20)];
    let still = |pairs: &[(&[(usize, i128)], usize)]| locked_pairs(pairs).len();
    assert_eq!(
        still(&[(&mesh(0, 1), 1), (&mesh(1, 2), 1), (&mesh(2, 0), 1)]),
        3
    );
    let (got, faults) = turns(&[&mesh(0, 1), &mesh(1, 2), &mesh(2, 3), &mesh(3, 0)]);
    assert_eq!((got.len(), faults), (3, vec![]));
    // Four in a ring with other teeth on the way: two gears on one part ask for two turns.
    let other = [(2, 10), (3, 20)];
    let four = [&mesh(0, 1), &mesh(1, 2), &other, &mesh(3, 0)];
    assert_eq!(still(&four.map(|m| (&m[..], 1))), 4);
}

#[test]
fn numbers_too_large_to_count_exactly_are_a_fault_not_a_rounding() {
    let primes = [
        4_294_967_291_i128,
        4_294_967_279,
        4_294_967_231,
        4_294_967_197,
        4_294_967_189,
    ];
    let rows: Vec<[(usize, i128); 2]> = (0..4)
        .map(|k| [(k, primes[k]), (k + 1, primes[k + 1] - 2)])
        .collect();
    let rows: Vec<&[(usize, i128)]> = rows.iter().map(|r| &r[..]).collect();
    assert_eq!(turns(&rows).1, [Fault::TooLarge]);
}

/// Wheels of module 1 on pins of a plate: name, teeth, turn (deg), x (mm), what its `pivot` takes after its two
/// interfaces. `more`: the rest of `main` before the `emit`.
pub(crate) fn wheels(of: &[(&str, u32, f64, f64, &str)], more: &str) -> String {
    let mut plate = String::from("move(box(300mm, 100mm, 5mm), -100mm, -50mm, -5mm)");
    let (mut made, mut names) = (String::new(), String::new());
    for (name, teeth, spin, x, joint) in of {
        plate += &format!(", pin({x}mm)");
        made += &format!(
            "    let {name} = move(cut(rotate(spur_gear(1mm, {teeth}, 20deg, 6mm), 0, 0, 1, {spin}deg), \
             move(cylinder(6.6mm, 20mm, datum_z()), 0mm, 0mm, -5mm)), {x}mm, 0mm, 10mm);\n    \
             let {name}_on = provide({name}.bore, Seat {{ d: 6.6mm }}, pin({x}mm));\n"
        );
        names += &format!(", {name}");
        if *joint == "connect" {
            made = made.replace(
                &format!("{name}.bore, Seat {{ d: 6.6mm }}"),
                &format!("{name}.bore, Seat {{ d: 6mm }}"),
            );
        }
        let plate_pin = format!("provide(plate.{name}, Seat {{ d: 6mm }}, pin({x}mm))");
        made += &match *joint {
            "connect" => format!("    connect({plate_pin}, {name}_on);\n"),
            _ => format!("    pivot({plate_pin}, {name}_on{joint});\n"),
        };
    }
    format!(
        "struct Seat {{ d: Length }}\n\
         fn pin(x: Length) -> Solid {{ return move(cylinder(6mm, 40mm, datum_z()), x, 0mm, 0mm); }}\n\
         fn main() {{\n    process fdm;\n    let plate = fuse({plate});\n{made}{more}\n    \
         emit assembly(plate{names});\n}}\n"
    )
}

fn errors(src: &str) -> Vec<(String, String)> {
    let found = crate::pipeline::compile(src).diagnostics.into_iter();
    found
        .filter(|d| d.severity == crate::diag::Severity::Error)
        .map(|d| (d.code.unwrap_or_default().to_string(), d.message))
        .collect()
}

fn built(src: &str) -> (Design, AssemblyGraph) {
    let design = crate::motion_check::tests::design_of(src);
    let graph = crate::assembly::build_graph(&design);
    (design, graph)
}

// Value: protects=a pivot that is set and follows a train keeps its value or the pose is not reached; fails_when=the
// coupling overwrites what the caller asked for; why_new=an override of a follower was dropped silently; seam=none
#[test]
fn a_pivot_that_is_set_leads_its_train_or_the_pose_is_not_reached() {
    let (d, g) = built(&wheels(
        &[
            ("a", 16, 0.0, 0.0, ", -90deg, 90deg"),
            ("b", 24, 7.5, 20.1, ""),
        ],
        "    gear_drive(a, b);",
    ));
    let at = |set: &[(usize, usize, f64)]| {
        let pose = crate::mechanism::solve_pose(&d, &g, set);
        (pose.reached(), pose.coords[0][0], pose.coords[1][0])
    };
    let near = |got: (bool, f64, f64), a: f64, b: f64| {
        assert!(
            got.0 && (got.1 - a).abs() < 1e-9 && (got.2 - b).abs() < 1e-9,
            "{got:?}"
        );
    };
    // 16 teeth on 24: b turns back by two thirds of a.
    near(at(&[(0, 0, 0.3)]), 0.3, -0.2);
    near(at(&[(1, 0, -0.2)]), 0.3, -0.2);
    near(at(&[(0, 0, 0.3), (1, 0, -0.2)]), 0.3, -0.2);
    assert!(!at(&[(0, 0, 0.3), (1, 0, 0.1)]).0);
    assert!(!at(&[(0, 0, 0.0), (1, 0, 1e-4)]).0);
}

#[test]
fn poses_given_twice_in_a_train_have_to_agree() {
    let of = |b: &str| {
        let b = format!(", -60deg, 60deg, {b}");
        let a = ("a", 16, 0.0, 0.0, ", -90deg, 90deg, 30deg");
        wheels(&[a, ("b", 24, 7.5, 20.1, &b)], "    gear_drive(a, b);")
    };
    let good = of("-20deg");
    assert_eq!(errors(&good), []);
    let bad = errors(&of("-19deg"));
    assert_eq!(bad.len(), 1, "{bad:?}");
    assert_eq!(bad[0].0, "E0529");
    assert!(
        bad[0].1.contains("-20.000°") && bad[0].1.contains("-19.000°"),
        "{}",
        bad[0].1
    );
    // One of them moved takes the other along.
    let (d, g) = built(&good);
    let pose = crate::mechanism::solve_pose(&d, &g, &[(0, 0, 0.6)]);
    assert!(
        pose.reached() && (pose.coords[1][0] + 0.4).abs() < 1e-9,
        "{pose:?}"
    );
}

// Value: protects=an `at` that another `at` has a say in is held, not moved to a pose the writing order picks;
// fails_when=every follower goes along with a set joint; why_new=new; seam=geometric_pose
#[test]
fn which_of_two_given_poses_gives_way_is_never_chosen_silently() {
    let mut d = Design::default();
    let joint = |at: Option<f64>| crate::ir::MechJoint {
        assumption: None,
        additional: Vec::new(),
        kind: MechKind::Pivot,
        range: Some((-1.0, 1.0)),
        at,
        fit: None,
        span: crate::span::Span::new(0, 0),
    };
    d.mech_joints = vec![joint(None), joint(Some(0.0)), joint(Some(0.0))];
    // One equation over three pivots; joint 0 is set, 1 and 2 have an `at`.
    let row: &[(usize, i128)] = &[(0, 1), (1, 1), (2, 1)];
    let (all, _) = settle(
        &Order {
            design: &d,
            set: &[0],
        },
        &[row],
        &[],
    );
    assert_eq!(all.len(), 1);
    assert!(all[0].is_held(&d, &[0]), "{all:?}");
    let (all, _) = settle(
        &Order {
            design: &d,
            set: &[0, 1],
        },
        &[row],
        &[],
    );
    assert!(
        all[0].follower == 2.into() && !all[0].is_held(&d, &[0, 1]),
        "{all:?}"
    );
}

// Value: protects=E0777 of a follower that is whole turns past its range; fails_when=its turn is read off the frames,
// which look the same after a turn; why_new=ranges were asked of the wrapped angle; seam=range_diagnostics
#[test]
fn a_follower_a_whole_turn_past_its_range_is_out_of_it() {
    let of = |a: &str| {
        let a = format!(", 0deg, 180deg, {a}deg");
        wheels(
            &[
                ("a", 32, 0.0, 0.0, &a),
                ("b", 16, 11.25, 24.1, ", -30deg, 30deg"),
            ],
            "    gear_drive(a, b);",
        )
    };
    assert_eq!(errors(&of("15")), []);
    // 32 teeth on 16: twice as far. 16 deg is a little too far, 180 deg a whole turn, 172 deg ends at 16 deg.
    for (at, says) in [
        ("16", "-32.000°"),
        ("172", "-344.000°"),
        ("180", "-360.000°"),
    ] {
        let found = errors(&of(at));
        assert_eq!(found.len(), 1, "{at}: {found:?}");
        assert!(
            found[0].0 == "E0777" && found[0].1.contains(says),
            "{at}: {found:?}"
        );
    }
}

// Value: protects=a part that only a `connect` holds is no carrier: it turns freely; fails_when=every edge of the walk
// that is no moving joint counts as rigid; why_new=new; seam=mesh
#[test]
fn a_connect_that_leaves_a_turn_open_carries_no_gear() {
    let a = ("a", 16, 0.0, 0.0, "");
    let found = errors(&wheels(
        &[a, ("b", 24, 7.5, 20.1, "connect")],
        "    gear_drive(a, b);",
    ));
    let of_gears: Vec<_> = found.iter().filter(|e| e.0 == "E0526").collect();
    assert_eq!(of_gears.len(), 1, "{found:?}");
    assert!(of_gears[0].1.contains("`connect`"), "{found:?}");
}

// Value: protects=a pair that lags too far when a pivot beside its axis has turned half round; fails_when=the lag is asked at
// the drawn distance alone; why_new=new; seam=misfit
// Expected, outside of datum: the ISO 53 rack rolled numerically undercuts 6 teeth of module 1 up to a radius of 2.8978 mm;
// on the line of action, between that and the tips at 4 mm, that is a contact ratio of 0.521 at 6.331 mm.
#[test]
fn the_contact_ratio_holds_where_the_axes_run_farthest_apart() {
    let gear = crate::gear_drive::Gear {
        shape: crate::ir::ShapeId(0),
        operand: crate::ir::ShapeId(0),
        form: crate::gear::GearTeeth {
            module: 1.0,
            teeth: 6,
            pressure_angle: 20f64.to_radians(),
            width: 6.0,
            helix_angle: 0.0,
            backlash: 0.0,
            ring: false,
        },
        worm: None,
        bevel: None,
    };
    let drive = GearDrive {
        gears: [gear; 2],
        span: crate::span::Span::new(0, 0),
    };
    let at = |distance: f64| {
        let frames = [
            Transform::IDENTITY,
            Transform::translation(distance, 0.0, 0.0),
        ];
        (
            drive.geometry(&frames).contact_ratio,
            drive.misfit(&frames).map_or(String::new(), |m| m.1),
        )
    };
    let (ratio, why) = at(6.331);
    assert!((ratio - 0.521).abs() < 0.001, "{ratio}");
    assert!(why.contains("contact ratio 0.52"), "{why}");
    // Closer it stays below 1 (0.517 by the same calculation), and is refused for that.
    let (ratio, why) = at(6.3255);
    assert!((ratio - 0.517).abs() < 0.001, "{ratio}");
    assert!(why.contains("contact ratio 0.520"), "{why}");
}

#[test]
fn racks_that_agree_on_the_straight_only_are_not_shown_to_agree() {
    let source = include_str!("../../../tests/fixtures/gear_differential.datum");
    let d = crate::motion_check::tests::design_of(source);
    // The same way on both pitch circles, one forth and one back, the racks 5 mm apart: they part in the bend.
    let on = |drive: usize, way: f64| Rolled {
        drive,
        rail: 0.into(),
        by: way * d.rack_drives[drive].pitch_radius(),
        home: d.path_rails[0].home,
        way: 1.0,
    };
    let why = slip(&d, &[on(0, 1.0), on(1, -1.0)]).expect("they part");
    assert!(
        why.contains("not shown") && !why.contains("cannot move"),
        "{why}"
    );
    assert_eq!(slip(&d, &[on(0, 1.0), on(0, -1.0)]), None);
}

// Value: protects=a gear that lies upside down on its pin turns as its teeth push it; fails_when=its turn is counted
// about its own +Z in the sense and about the pin's in the equation; why_new=each gear is counted about its own axis;
// seam=mesh
#[test]
fn a_gear_upside_down_turns_as_the_one_that_is_not() {
    let source = |turned: &str| {
        let plain = "rotate(spur_gear(1mm, 24, 20deg, 6mm), 0, 0, 1, 7.5deg)";
        let of = wheels(
            &[
                ("a", 16, 0.0, 0.0, ", -90deg, 90deg"),
                ("b", 24, 7.5, 20.1, ""),
            ],
            "    gear_drive(a, b);",
        );
        assert!(of.contains(plain));
        of.replace(plain, turned)
    };
    for turned in [
        "rotate(spur_gear(1mm, 24, 20deg, 6mm), 0, 0, 1, 7.5deg)",
        "move(rotate(rotate(spur_gear(1mm, 24, 20deg, 6mm), 0, 0, 1, 7.5deg), 1, 0, 0, 180deg), 0mm, 0mm, 6mm)",
    ] {
        let source = source(turned);
        assert_eq!(errors(&source), []);
        let (d, g) = built(&source);
        let pose = crate::mechanism::solve_pose(&d, &g, &[(0, 0, 0.3)]);
        assert!(pose.reached() && (pose.coords[1][0] + 0.2).abs() < 1e-9, "{pose:?}");
    }
}

#[test]
fn two_gears_on_one_axis_are_refused() {
    let found = errors(&wheels(
        &[("a", 16, 0.0, 0.0, ""), ("b", 24, 7.5, 0.0, "")],
        "    gear_drive(a, b);",
    ));
    let of_gears: Vec<_> = found.iter().filter(|e| e.0 == "E0526").collect();
    assert_eq!(of_gears.len(), 1, "{found:?}");
    assert!(of_gears[0].1.contains("about one axis"), "{found:?}");
}

// Value: protects=the angles that a range on the second gear leaves the first one move as the helix has it where one of them
// slides on its pin; fails_when=the slide is left out, counted the wrong way round or taken for a range of the first gear's
// own; why_new=a helical gear that slides turns; seam=Way::turn_slid
#[test]
fn a_helical_gear_that_slides_moves_the_way_of_its_mate() {
    let of = |a: &str, b: &str| {
        let mut wheels = wheels(
            &[("a", 16, 0.0, 0.0, a), ("b", 24, 7.5, 20.1, b)],
            "    gear_drive(a, b);",
        );
        for (teeth, angle) in [(16, 15), (24, -15)] {
            wheels = wheels.replace(
                &format!("spur_gear(1mm, {teeth}, 20deg, 6mm)"),
                &format!("helical_gear(1mm, {teeth}, 20deg, 6mm, {angle}deg)"),
            );
        }
        let (d, g) = built(&wheels);
        // By hand: the teeth of the first gear turn by tan 15 deg / 8 mm going up, a right-hand helix. When the second one
        // stands 0.5 mm higher at the same angle, the first one meets it where it did 0.5 mm lower: 0.96 deg back.
        let lean = d.gear_drives[0].gears[0].turn_per_mm();
        let by_hand = 15f64.to_radians().tan() / 8.0;
        assert!((lean - by_hand).abs() < 1e-12);
        let all = ways_slid(&d, &g, &[(0, 0.5 * lean * 16.0)].into(), &BTreeMap::new());
        [[0.0, 0.5], [-0.5, 0.0]].map(|slid| {
            let turn = all[0].turn_slid(lean, slid).expect("a way");
            turn.map(|t| (t.to_degrees() * 1000.0).round() / 1000.0)
        })
    };
    let back = 0.96;
    // 24 teeth from -20 deg to 40 deg are 16 teeth from -60 deg to 30 deg.
    assert_eq!(
        of("", ", -20deg, 40deg"),
        [[-60.0 - back, 30.0], [-60.0, 30.0 + back]]
    );
    // Its own range is that of its pivot, however high it stands.
    assert_eq!(of(", -30deg, 30deg", ""), [[-30.0, 30.0]; 2]);
}

// Value: protects=how far the gears of a train turn against what carries them, from the ranges of the pivots and the
// racks; fails_when=a carrier's own turn, a sign or a bound of the other gear is left out; why_new=it says which teeth
// have to be there; seam=ways
#[test]
fn the_way_of_a_pair_is_what_the_ranges_leave_it() {
    let of = |a: &str, b: &str| {
        let (d, g) = built(&wheels(
            &[("a", 16, 0.0, 0.0, a), ("b", 24, 7.5, 20.1, b)],
            "    gear_drive(a, b);",
        ));
        let all = ways(&d, &g);
        assert_eq!(all.len(), 1);
        all[0].turn.map(|t| t.map(f64::to_degrees))
    };
    let near = |got: Option<[f64; 2]>, want: [f64; 2]| {
        let got = got.expect("a way");
        assert!(
            (got[0] - want[0]).abs() < 1e-9 && (got[1] - want[1]).abs() < 1e-9,
            "{got:?}, {want:?}"
        );
    };
    near(of(", -30deg, 90deg", ""), [-30.0, 90.0]);
    // 24 teeth from -20 deg to 40 deg are 16 teeth from -60 deg to 30 deg, the other way round.
    near(of("", ", -20deg, 40deg"), [-60.0, 30.0]);
    near(of(", -30deg, 90deg", ", -20deg, 40deg"), [-30.0, 30.0]);
    assert_eq!(of("", ""), None);
}

#[test]
fn the_way_of_a_differential_holds_every_pose_of_it() {
    let source = include_str!("../../../tests/fixtures/gear_differential.datum");
    let d = crate::motion_check::tests::design_of(source);
    let g = crate::assembly::build_graph(&d);
    let all = ways(&d, &g);
    assert_eq!(all.len(), d.gear_drives.len());
    for k in 0..=20 {
        let s = 5.0 * f64::from(k);
        let pose = crate::mechanism::solve_pose(&d, &g, &[(0, 0, s)]);
        assert!(pose.reached());
        // Joints: 1 and 2 the suns, 3 the carrier, 4 and 5 the planets on it (tests/gear_drive.rs has them by hand).
        // The first gears: the sun on joint 1, the planet on 4, the planet on 5.
        let at = |j: usize| pose.coords[j][0];
        for (way, turn) in all.iter().zip([at(1) - at(3), at(4), at(5)]) {
            let [lo, hi] = way.turn.expect("a way");
            assert!(
                turn > lo - 1e-9 && turn < hi + 1e-9,
                "{s}: {turn} in {lo}..{hi}"
            );
        }
    }
}

// Value: protects=teeth that nobody could look at are never a pass; fails_when=a backend without a mesh is taken for a
// whole gear; why_new=new; seam=check_motion
#[test]
fn teeth_that_cannot_be_read_are_indeterminate() {
    let (d, g) = built(&wheels(
        &[
            ("a", 16, 0.0, 0.0, ", -30deg, 30deg"),
            ("b", 24, 7.5, 20.1, ""),
        ],
        "    gear_drive(a, b);",
    ));
    let report = crate::motion_check::check_motion(&d, &g, &mut crate::geom::StubBackend::new());
    assert_eq!(report.teeth.len(), 1);
    let teeth = &report.teeth[0];
    assert_eq!(
        teeth.status,
        crate::discharge::Status::Indeterminate,
        "{teeth:?}"
    );
    assert!(
        teeth.detail.contains("could not be read"),
        "{}",
        teeth.detail
    );
    assert_eq!(teeth.error(&d), None);
}

// Value: protects=which pivots of a train no range bounds, and after how many of their turns everything stands as
// before; fails_when=a range of a follower or of another leader is taken for one of all, or a common number of turns is
// too small; why_new=these are swept; seam=frees
#[test]
fn what_no_range_bounds_is_free_until_everything_stands_as_before() {
    let of = |wheels_of: &[(&str, u32, f64, f64, &str)], more: &str| {
        let (d, g) = built(&wheels(wheels_of, more));
        let all = frees(&d, &g).into_iter();
        all.map(|f| (f.pivot, f.turns)).collect::<Vec<_>>()
    };
    let pair = |a: &str, b: &str| {
        let on = [("a", 24, 0.0, 0.0, a), ("b", 18, 10.0, 21.1, b)];
        of(&on, "    gear_drive(a, b);")
    };
    // 24 on 18 teeth: 3 turns of the first are 4 of the second.
    assert_eq!(pair("", ""), [(0, Some((3, 4)))]);
    assert_eq!(pair(", 0deg, 90deg", ""), []);
    assert_eq!(pair("", ", 0deg, 90deg"), []);
    // 16 on 24 on 12: 3 turns of the first are 2 of the idler and 4 of the last. 97 on 89: no common teeth.
    let idler = [
        ("a", 16, 0.0, 0.0, ""),
        ("b", 24, 7.5, 20.1, ""),
        ("c", 12, 0.0, 38.2, ""),
    ];
    let both = "    gear_drive(a, b);\n    gear_drive(b, c);";
    assert_eq!(of(&idler, both), [(0, Some((3, 4)))]);
    let prime = [("a", 97, 0.0, 0.0, ""), ("b", 89, 0.0, 93.1, "")];
    assert_eq!(of(&prime, "    gear_drive(a, b);"), [(0, Some((89, 97)))]);
    // Two trains: the range of the one says nothing about the other.
    let two = [
        ("a", 24, 0.0, 0.0, ", 0deg, 90deg"),
        ("b", 18, 10.0, 21.1, ""),
        ("c", 24, 0.0, 60.0, ""),
        ("d", 18, 10.0, 81.1, ""),
    ];
    assert_eq!(
        of(&two, "    gear_drive(a, b);\n    gear_drive(c, d);"),
        [(2, Some((3, 4)))]
    );
}

#[test]
fn a_leader_beside_one_with_a_range_is_free() {
    // Joints: 0 and 1 the suns (18) on the frame, 2 the carrier on the frame, 3 and 4 the planets (12) on it.
    let sun = |s: usize, p: usize| [(s, 18), (2, -18), (p, 12)];
    let rows: [&[(usize, i128)]; 3] = [&sun(0, 3), &[(3, 12), (4, 12)], &sun(1, 4)];
    let mut design = Design::default();
    let (one, _) = built(&wheels(&[("a", 24, 0.0, 0.0, ", 0deg, 90deg")], ""));
    let plain = |range| crate::ir::MechJoint {
        range,
        ..one.mech_joints[0].clone()
    };
    let free = |design: &mut Design, ranged: &[usize]| {
        let range = one.mech_joints[0].range;
        let of = |j: usize| plain(range.filter(|_| ranged.contains(&j)));
        design.mech_joints = (0..5).map(of).collect();
        let order = Order {
            design,
            set: ranged,
        };
        let all = frees_of(&order, &rows, &[]).into_iter();
        all.map(|f| (f.pivot, f.turns)).collect::<Vec<_>>()
    };
    // Willis: θ2 = (θ0 + θ1)/2, θ3 = -0.75 θ0 + 0.75 θ1 = -θ4. With the first sun at rest four turns of the other one
    // are two of the carrier and three of each planet.
    assert_eq!(free(&mut design, &[0]), [(1, Some((4, 4)))]);
    // With the carrier at rest the second sun goes back as the first one goes: θ3 = -1.5 θ0.
    assert_eq!(free(&mut design, &[2]), [(0, Some((2, 3)))]);
    assert_eq!(free(&mut design, &[0, 2]), []);
    assert_eq!(
        free(&mut design, &[]),
        [(0, Some((4, 4))), (1, Some((4, 4)))]
    );
}

// Value: protects=the teeth that a gear needs behind other pairs: it stands off its equation by the play of each of them;
// fails_when=the way of a pair is only what the equations say, or its own play is counted twice; why_new=the third gear of
// a row could lack a tooth that its pair needs; seam=ways
#[test]
fn the_way_of_a_pair_grows_by_the_play_of_the_pairs_before_it() {
    // Four gears of 20 teeth, 20.1 mm apart, a range on the first one. By hand: cos a' = 20 cos 20 / 20.1, half the play
    // 20.1 (inv a' - inv 20) = 0.0368 mm; at a radius of 10.05 mm that is 0.2097 deg for each pair before.
    let row = [
        ("a", 0.0, 0.0),
        ("b", 9.0, 20.1),
        ("c", 0.0, 40.2),
        ("d", 9.0, 60.3),
    ];
    let row = row.map(|(name, spin, x)| {
        (
            name,
            20,
            spin,
            x,
            if name == "a" { ", -10deg, 10deg" } else { "" },
        )
    });
    let drives = "    gear_drive(a, b);\n    gear_drive(b, c);\n    gear_drive(c, d);";
    let source = wheels(&row, drives);
    assert_eq!(errors(&source), []);
    let (d, g) = built(&source);
    let more: Vec<f64> = (ways(&d, &g).iter())
        .map(|way| {
            let [lo, hi] = way.turn.expect("a way").map(f64::to_degrees);
            assert!((lo + hi).abs() < 1e-9, "{lo} {hi}");
            hi - 10.0
        })
        .collect();
    // (The axes may stand 0.004 mm beside where they are drawn: that, the play it makes and the flats of the teeth, 0.001 mm,
    // are 0.007 mm at a base radius of 9.4 mm, or 0.043 deg at most.)
    let by_hand = 0.2097;
    assert!(more[0].abs() < 1e-9, "{more:?}");
    for (k, more) in (0..).map(f64::from).zip(&more) {
        assert!(
            (k * by_hand - 1e-3..k * (by_hand + 0.043) + 1e-9).contains(more),
            "{k}: {more}"
        );
    }
}

/// What the first error with `code` says and the source that it stands at.
fn told(src: &str, code: &str) -> (String, String) {
    let found = crate::pipeline::compile(src).diagnostics;
    let one = (found.iter().find(|d| d.code.as_deref() == Some(code)))
        .unwrap_or_else(|| panic!("no {code} in {found:?}"));
    (
        one.message.clone(),
        src[one.span.start..one.span.end].into(),
    )
}

// Value: protects=two gears whose axes a free joint can tilt or part are no pair; fails_when=the joint is taken as stiff
// since the walk does not move it; why_new=a hinge between the halves of a carrier passed; seam=mesh
#[test]
fn a_joint_that_turns_as_it_likes_carries_no_gear() {
    use crate::ir::ConnectorKind as Kind;
    let source = wheels(
        &[("a", 16, 0.0, 0.0, ""), ("b", 24, 7.5, 20.1, "")],
        "    gear_drive(a, b);",
    );
    let glue = |k: usize, onto: &str| {
        let seat = format!(
            "Seat {{ d: 6mm }}, move(cylinder(6mm, 5mm, datum_z()), 20.1mm, {}mm, -5mm)",
            7 * k
        );
        format!("    glue(provide(plate.h{k}, {seat}), provide({onto}.h{k}, {seat}));\n")
    };
    let halves = |glued_to: &[&str]| {
        let half = "    let half = move(box(20mm, 20mm, 5mm), 10.1mm, -10mm, -10mm);\n    \
                    let collar = move(box(9mm, 9mm, 5mm), 16mm, 0mm, -10mm);\n";
        let glues = glued_to.iter().enumerate().map(|(k, onto)| glue(k, onto));
        source
            .replace("provide(plate.b, ", "provide(half.b, ")
            .replace(
                "    let b = ",
                &format!("{half}{}    let b = ", glues.collect::<String>()),
            )
            .replace(
                "assembly(plate, a, b)",
                "assembly(plate, half, collar, a, b)",
            )
    };
    let of = |glued_to: &[&str], kinds: &[Kind]| {
        let mut design = crate::motion_check::tests::design_of(&halves(glued_to));
        let glued = design
            .connectors
            .iter_mut()
            .filter(|c| c.kind == Kind::Glued);
        glued.zip(kinds).for_each(|(c, kind)| c.kind = *kind);
        let graph = crate::assembly::build_graph(&design);
        match &Train::drawn(&design, &graph).meshes[0].1 {
            Ok(_) => String::new(),
            Err(NoMesh::Wrong(why)) => why.clone(),
            Err(NoMesh::Absent) => panic!("no gears"),
        }
    };
    assert_eq!(of(&["half"], &[Kind::Glued]), "");
    for kind in [Kind::Hinge { joint: 0 }, Kind::Ball { joint: 0 }] {
        let why = of(&["half", "collar"], &[kind, Kind::Glued]);
        assert!(
            why.contains(kind.name()) && why.contains("lock that joint"),
            "{why}"
        );
        // Locked by its collar, or glued as well, it is stiff.
        let lock = Kind::Lock { joint: 0 };
        assert_eq!(of(&["half", "collar"], &[kind, lock]), "");
        assert_eq!(of(&["half", "half"], &[kind, Kind::Glued]), "");
    }
}

// Value: protects=gears that lock each other are found whatever pivots they stand on, and a pivot that merely stands still
// is no lock; fails_when=only a single pivot that is forced to stand counts; why_new=two pivots in a row on each axis hid a
// lock; seam=train_diagnostics
#[test]
fn a_pair_is_locked_when_its_gears_cannot_turn() {
    let of = locked_pairs;
    // Gears of 20 teeth, each on two pivots in a row: three in a ring, four in a ring.
    let mesh = |a: usize, b: usize| [(2 * a, 20), (2 * a + 1, 20), (2 * b, 20), (2 * b + 1, 20)];
    assert_eq!(
        of(&[(&mesh(0, 1), 2), (&mesh(1, 2), 2), (&mesh(2, 0), 2)]),
        [0, 1, 2]
    );
    let four = [mesh(0, 1), mesh(1, 2), mesh(2, 3), mesh(3, 0)];
    assert_eq!(of(&four.each_ref().map(|m| (&m[..], 2))), [0usize; 0]);
    // A sun (0) and a planet (2) on a carrier (1), 20 teeth on 40 and 30 on 30: they go round only as one piece.
    let twice = [[(0, 20), (1, -20), (2, 40)], [(0, 30), (1, -30), (2, 30)]];
    assert_eq!(of(&twice.each_ref().map(|m| (&m[..], 2))), [0, 1]);
    // A carrier (1) between a sun (0, 20) and a ring (3, 60) that other gears turn by -1/3 of the sun: by Willis it stands,
    // the planet (2, 20) turns.
    let still: [(&[(usize, i128)], usize); 3] = [
        (&[(0, 20), (1, -20), (2, 20)], 2),
        (&[(2, 20), (3, -60), (1, 60)], 1),
        (&[(0, 20), (3, 60)], 1),
    ];
    assert_eq!(of(&still), [0usize; 0]);
}

// Value: protects=a turn asked of a pivot of a train counts all its whole turns; fails_when=it is taken as the same place;
// why_new=360 deg on the input left the other gear where it was; seam=solve_pose
#[test]
fn whole_turns_asked_of_a_train_turn_its_followers() {
    for range in ["", ", 0deg, 180deg"] {
        let (d, g) = built(&wheels(
            &[("a", 16, 0.0, 0.0, range), ("b", 24, 7.5, 20.1, "")],
            "    gear_drive(a, b);",
        ));
        // 16 teeth on 24: a turn of the first gear is -240 deg of the second one.
        for turns in [1.0, 3.0, -2.0] {
            let to = turns * std::f64::consts::TAU;
            let pose = crate::mechanism::solve_pose(&d, &g, &[(0, 0, to)]);
            assert!(pose.reached(), "{pose:?}");
            let [a, b] = [pose.coords[0][0], pose.coords[1][0]];
            assert!(
                (a - to).abs() < 1e-12 && (b + to * 2.0 / 3.0).abs() < 1e-9,
                "{a} {b}"
            );
        }
    }
}

// Value: protects=the pinion of a rack is out of its range when it is there only up to whole turns, without any
// `gear_drive`; fails_when=its turn is read off the frames; why_new=main passes it; seam=range_diagnostics
#[test]
fn a_pinion_on_a_rack_a_whole_turn_past_its_range_is_out_of_it() {
    // 10 teeth of module 1 on a carriage that has gone about 31.4 mm: a whole turn. (On main: no error.)
    let machine = crate::motion_check::MACHINE.replace("ORDER", "carriage, track, pinion, flag");
    let ranged = machine.replace("d: 1.2mm }, seat));", "d: 1.2mm }, seat), -30deg, 30deg);");
    let at = |at: &str| {
        ranged.replace(
            "path, 20.0mm, 80.0mm)",
            &format!("path, 20.0mm, 80.0mm{at})"),
        )
    };
    assert_ne!(at(", 65.07mm"), ranged);
    assert_eq!(errors(&at("")), []);
    let found = errors(&at(", 65.07mm"));
    assert_eq!(found.len(), 1, "{found:?}");
    assert!(
        found[0].0 == "E0777" && found[0].1.contains("is at 36"),
        "{found:?}"
    );
}

// Value: protects=the pair that asks for another angle is named, not one that agrees; fails_when=a part of the train is
// asked with the angles that the whole train gives; why_new=the wrong pair was named; seam=train_diagnostics
#[test]
fn the_pair_that_disagrees_is_the_one_that_is_named() {
    let train = |at: [&str; 3]| {
        let names = ["a", "b", "c"];
        let ranges = at.map(|at| format!(", -90deg, 90deg, {at}deg"));
        let row: Vec<_> = (0..3)
            .map(|k| {
                (
                    names[k],
                    20,
                    [0.0, 9.0][k % 2],
                    20.1 * k as f64,
                    &ranges[k][..],
                )
            })
            .collect();
        wheels(&row, "    gear_drive(a, b);\n    gear_drive(b, c);")
    };
    // Equal gears turn against each other: 0 and 5 deg disagree, 5 and -5 deg go together.
    let (why, at) = told(&train(["0", "5", "-5"]), "E0529");
    assert_eq!(at, "gear_drive(a, b)", "{why}");
    let (why, at) = told(&train(["5", "-5", "0"]), "E0529");
    assert_eq!(at, "gear_drive(b, c)", "{why}");
    assert_eq!(errors(&train(["5", "-5", "5"])), []);
}

// Value: protects=what is wrong with one gearbox is told beside what is wrong with another one; fails_when=the first error
// keeps the others back; why_new=they were hidden; seam=diagnostics
#[test]
fn the_faults_of_two_gearboxes_are_both_told() {
    let source = wheels(
        &[
            ("a", 20, 0.0, 0.0, ""),
            ("b", 20, 9.0, 25.0, ""),
            ("c", 20, 0.0, 60.0, ", -90deg, 90deg, 0deg"),
            ("d", 20, 9.0, 80.1, ", -90deg, 90deg, 5deg"),
        ],
        "    gear_drive(a, b);\n    gear_drive(c, d);",
    );
    assert_eq!(told(&source, "E0526").1, "gear_drive(a, b)");
    assert_eq!(told(&source, "E0529").1, "gear_drive(c, d)");
    // What a train does is not asked where one of its own pairs does not mesh.
    let one = source.replace(
        "gear_drive(c, d)",
        "gear_drive(b, c);\n    gear_drive(c, d)",
    );
    assert!(
        errors(&one).iter().all(|e| e.0 != "E0529"),
        "{:?}",
        errors(&one)
    );
}

#[test]
fn the_gear_equation_reads_and_sets_only_the_turn() {
    use crate::ir::{Coordinate, MechJoint};
    use crate::joint_table::{
        Motion::{About, Along},
        Motions,
    };
    let mut design = Design::default();
    let kind =
        MechKind::Motions(Motions::new(&[Along(0), About(2)]).expect("two distinct motions"));
    for (travel, angle) in [(None, Some(0.75)), (Some(5.0), None)] {
        design.mech_joints.push(MechJoint {
            assumption: None,
            kind,
            range: None,
            at: travel,
            additional: vec![Coordinate {
                range: None,
                at: angle,
            }],
            fit: None,
            span: crate::span::Span::new(0, 0),
        });
    }
    let g = crate::assembly::build_graph(&design);
    let mut q = vec![vec![3.0, 0.75], vec![5.0, 0.0]];
    let mut walk = FastWalk::build(&design, &g, &q);
    // 2a + 3b = 0, so a = 0.75 rad gives b = -0.5 rad. Neither slide moves.
    let rows = [&[(0, 2), (1, 3)][..]];
    let (couplings, faults) = settle(
        &Order {
            design: &design,
            set: &[],
        },
        &rows,
        &[],
    );
    assert!(faults.is_empty());
    walk.couplings = couplings;
    walk.couple(&design, &mut q).expect("unlimited");
    assert_eq!(q, [vec![3., 0.75], vec![5., -0.5]]);
}

#[test]
fn the_rack_equation_inverts_only_the_selected_travel() {
    use crate::ir::Coordinate;
    use crate::joint_table::Motions;
    let (mut d, g) = built(include_str!("../../../tests/fixtures/axial_jaws.datum"));
    let mut pinion = Train::drawn(&d, &g)
        .pinions
        .into_iter()
        .find(|p| p.pivot == 0)
        .expect("input pinion");
    let travel = MotionRef {
        joint: 1,
        component: 1,
    };
    pinion.rail = travel;
    let guide = &mut d.mech_joints[1];
    guide.kind = MechKind::Motions(Motions::new(&[Along(0), Along(2)]).expect("two slides"));
    guide.set_coordinates(&[
        Coordinate {
            range: Some((0., 0.1)),
            at: Some(0.1),
        },
        Coordinate {
            range: Some((-6., 6.)),
            at: None,
        },
    ]);
    let mut q = super::super::drawn(&d);
    q[0][0] = 0.5;
    q[1][0] = 0.1;
    let (all, faults) = settle(
        &Order {
            design: &d,
            set: &[0],
        },
        &[],
        &[pinion],
    );
    assert!(faults.is_empty(), "{faults:?}");
    let [by] = all.as_slice() else {
        panic!("{all:?}")
    };
    assert_eq!(by.follower, travel);
    // The upper rack goes against the input turn: -6 mm/rad × 0.5 rad.
    assert!((by.value(&d, &q).expect("in range") + 3.0).abs() < 1e-9);
    q[0][0] = 1.25;
    assert!(by.value(&d, &q).is_none());
}
