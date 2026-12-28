use super::*;
use crate::motion_check::tests::design_of;

/// A wedge: `drive` slides in +X on the base, `lift` is guided in +Y and follows the rail
/// between them, which runs along (−3, 4): `d` mm of the drive lift it by 4/3·d and take it
/// 5/3·d along that rail. The three rails with these ends of their ranges (`at`: of the
/// drive's), written in this order.
fn wedge(ends: [f64; 3], at: &str, order: [usize; 3]) -> (Design, AssemblyGraph) {
    let [x, y, s] = ends;
    let rails = [
        format!("rail(provide(base.x, Way {{ d: 2.4mm }}, line(10mm, 1, 0)), provide(drive.x, Way {{ d: 2mm }}, line(10mm, 1, 0)), 0mm, {x:.6}mm{at});"),
        format!("rail(provide(base.y, Way {{ d: 2.4mm }}, line(10mm, 0, 1)), provide(lift.y, Way {{ d: 2mm }}, line(10mm, 0, 1)), 0mm, {y:.6}mm);"),
        format!("rail(provide(drive.s, Way {{ d: 2.4mm }}, line(10mm, -3, 4)), provide(lift.s, Way {{ d: 2mm }}, line(10mm, -3, 4)), 0mm, {s:.6}mm);"),
    ];
    let rails: String = order.iter().map(|&i| rails[i].as_str()).collect();
    built(&format!(
        "struct Way {{ d: Length }}
fn line(len: Length, x: Count, y: Count) -> Solid {{ return rotate(cylinder(2mm, len, datum_z()), 0 - y, x, 0, 90deg); }}
fn wedge() -> Part {{
    let base = move(box(60mm, 60mm, 2mm), -30mm, -30mm, -10mm);
    let drive = move(box(4mm, 4mm, 4mm), -2mm, -2mm, -6mm);
    let lift = move(box(4mm, 4mm, 4mm), -2mm, -2mm, 4mm);
    {rails}
    return assembly(base, drive, lift);
}}
fn main() {{ process fdm; emit wedge(); }}"
    ))
}

fn built(src: &str) -> (Design, AssemblyGraph) {
    let design = design_of(src);
    let graph = crate::assembly::build_graph(&design);
    (design, graph)
}

const ORDERS: [[usize; 3]; 6] = [
    [0, 1, 2],
    [0, 2, 1],
    [1, 0, 2],
    [1, 2, 0],
    [2, 0, 1],
    [2, 1, 0],
];

/// The rails (0 the drive's, 1 the lift's, 2 the slanted one) `motions` drives.
fn driven(ends: [f64; 3], at: &str, order: [usize; 3]) -> Vec<Vec<usize>> {
    let (design, graph) = wedge(ends, at, order);
    motions(&design, &graph)
        .iter()
        .map(|m| {
            assert_eq!(m.joints, [0, 1, 2]);
            m.drives.iter().map(|&j| order[j]).collect()
        })
        .collect()
}

// Value: protects=the joint with an `at` drives, and without one the joint whose whole range the others can follow, whatever the order of the source lines; fails_when=the first ranged joint of the source is driven, or a joint is driven that the others cannot follow; why_new=the choice of the drives is new; seam=none; no_claim=what the sweep then finds
#[test]
fn the_order_of_the_source_never_decides_which_joint_drives() {
    for order in ORDERS {
        // The `at` decides, also where another joint could drive the same.
        assert_eq!(driven([9.0, 12.0, 15.0], ", 3mm", order), [[0]]);
        assert_eq!(driven([9.0, 40.0, 40.0], ", 0mm", order), [[0]]);
        // Without one: the others have more room than they need.
        assert_eq!(driven([9.0, 40.0, 40.0], "", order), [[0]]);
        assert_eq!(driven([40.0, 12.0, 40.0], "", order), [[1]]);
        // All three end together: any of them passes through the same poses, the first is taken.
        assert_eq!(driven([9.0, 12.0, 15.0], "", order), [[order[0]]]);
    }
    // Random ranges against the slope of the slanted rail: the joint that runs out first drives.
    let mut seed = 0x2545_f491_4f6c_dd1d_u64;
    let mut random = || {
        seed ^= seed << 13;
        seed ^= seed >> 7;
        seed ^= seed << 17;
        5.0 + 20.0 * (seed >> 11) as f64 / (1u64 << 53) as f64
    };
    for order in ORDERS {
        let ends = [random(), random(), random()];
        let turns = [ends[0], ends[1] * 0.75, ends[2] * 0.6];
        let first = (0..3)
            .min_by(|&a, &b| turns[a].total_cmp(&turns[b]))
            .unwrap();
        assert_eq!(driven(ends, "", order), [[first]], "{ends:?} {order:?}");
    }
}

// Value: protects=a crank that turns once drives its slide, not the slide the crank: the slide's range takes the crank through half its turn only; fails_when=the first joint whose range can be followed drives although it leaves poses out; why_new=as above; seam=none; no_claim=a mechanism where no joint passes through all poses
#[test]
fn of_two_that_can_drive_the_one_that_passes_through_every_pose_does() {
    let crank = "pivot(provide(base.pin, Pin { d: 4mm }, up(0mm)), provide(crank.bore, Pin { d: 4.4mm }, up(0mm)), 0deg, 360deg);";
    let slide = "rail(provide(base.way, Pin { d: 4.4mm }, along()), provide(slider.body, Pin { d: 4mm }, along()), -20mm, 0mm);";
    for [first, second] in [[crank, slide], [slide, crank]] {
        let (design, graph) = built(&format!(
            "struct Pin {{ d: Length }}
fn up(x: Length) -> Solid {{ return move(cylinder(4mm, 4mm, datum_z()), x, 0mm, 0mm); }}
fn along() -> Solid {{ return move(rotate(cylinder(4mm, 4mm, datum_z()), 0, 1, 0, 90deg), 40mm, 0mm, 20mm); }}
fn main() {{
    process fdm;
    let base = move(box(100mm, 100mm, 2mm), -50mm, -50mm, -20mm);
    let crank = move(box(14mm, 4mm, 4mm), -2mm, -2mm, 0mm);
    let rod = move(box(34mm, 4mm, 4mm), 8mm, -2mm, 5mm);
    let slider = move(box(4mm, 4mm, 4mm), 38mm, -2mm, 10mm);
    {first}
    {second}
    pivot(provide(crank.pin, Pin {{ d: 4mm }}, up(10mm)), provide(rod.a, Pin {{ d: 4.4mm }}, up(10mm)));
    pivot(provide(slider.pin, Pin {{ d: 4mm }}, up(40mm)), provide(rod.b, Pin {{ d: 4.4mm }}, up(40mm)));
    emit assembly(base, crank, rod, slider);
}}"
        ));
        let got = motions(&design, &graph);
        assert_eq!(got.len(), 1, "{got:?}");
        let kinds: Vec<_> = got[0]
            .drives
            .iter()
            .map(|&j| design.mech_joints[j].kind)
            .collect();
        assert_eq!(kinds, [MechKind::Pivot], "{got:?}");
    }
}

// Value: protects=the motions of an assembly are those of its own joints; fails_when=a joint of another assembly of the file is listed; why_new=as above; seam=none; no_claim=none
#[test]
fn an_assembly_has_only_its_own_motions() {
    let r = crate::pipeline::compile(
        "struct Way { d: Length }
fn line() -> Solid { return rotate(cylinder(2mm, 10mm, datum_z()), 0, 1, 0, 90deg); }
fn stage(hi: Length) -> Part {
    let base = move(box(60mm, 60mm, 2mm), -30mm, -30mm, -10mm);
    let car = move(box(4mm, 4mm, 4mm), -2mm, -2mm, -6mm);
    rail(provide(base.x, Way { d: 2.4mm }, line()), provide(car.x, Way { d: 2mm }, line()), 0mm, hi);
    return assembly(base, car);
}
fn main() { process fdm; emit stage(5mm); emit stage(10mm); }",
    );
    let roots: Vec<_> = r.emits.iter().filter_map(|e| e.shape).collect();
    let design = r.design.expect("a design");
    assert_eq!(roots.len(), 2);
    for (j, root) in roots.into_iter().enumerate() {
        let scoped = crate::joint::scoped_design(&design, Some(root));
        let graph = crate::assembly::build_graph(&scoped);
        assert_eq!(
            motions(&scoped, &graph),
            [Motion {
                drives: vec![j],
                joints: vec![j]
            }]
        );
    }
}

/// Two carriages A and B on parallel rails of one base (0: to ±11 mm, 1: to ±18 mm) and a rail
/// between them (2: to ±`between`), written in this order.
fn two_carriages(between: f64, order: [usize; 3]) -> (Design, AssemblyGraph) {
    let rail = |a: &str, b: &str, k: usize, hi: f64| {
        format!("rail(provide({a}.r{k}, Way {{ d: 2.4mm }}, line()), provide({b}.r{k}, Way {{ d: 2mm }}, line()), 0mm - {hi:.3}mm, {hi:.3}mm);")
    };
    let rails = [
        rail("base", "a", 0, 11.0),
        rail("base", "b", 1, 18.0),
        rail("a", "b", 2, between),
    ];
    let rails: String = order.iter().map(|&i| rails[i].as_str()).collect();
    built(&format!(
        "struct Way {{ d: Length }}
fn line() -> Solid {{ return rotate(cylinder(2mm, 10mm, datum_z()), 0, 1, 0, 90deg); }}
fn main() {{
    process fdm;
    let base = move(box(60mm, 60mm, 2mm), -30mm, -30mm, -10mm);
    let a = move(box(4mm, 4mm, 4mm), -2mm, -2mm, -6mm);
    let b = move(box(4mm, 4mm, 4mm), -2mm, -2mm, 4mm);
    {rails}
    emit assembly(base, a, b);
}}"
    ))
}

// Value: protects=a joint that moves along with a drive and could also move by itself is swept itself, over its whole range, in any order of the source; one that the others cannot follow to its ends is swept as far as they can, and where it could go on if they made way that is not taken for looked at; fails_when=every joint that a probe moves counts as looked at, so the second carriage is never driven; why_new=all other machines here have one freedom; seam=none; no_claim=poses with both carriages away from home
#[test]
fn a_joint_that_can_move_alone_keeps_its_sweep() {
    for order in ORDERS {
        // Past ±22 mm of the rail between them the first carriage, taken half the way, is at its
        // end; the second one alone takes that rail as far as it goes itself.
        for (between, ends) in [
            (20.0, [11.0, 18.0, 20.0]),
            (12.0, [11.0, 12.0, 12.0]),
            (40.0, [11.0, 18.0, 22.0]),
        ] {
            let (design, graph) = two_carriages(between, order);
            let ranged = ranged_joints(&design, &graph);
            let base = crate::mechanism::solve_pose(&design, &graph, &[]);
            let (solved, _) = crate::assembly::walk_with(&design, &graph, &base.coords);
            let values = crate::mechanism::joint_values(&design, &graph, &solved);
            let pose = |o: &[CoordOverride]| crate::motion_check::placements_at(&design, &graph, o);
            let (motions, _) = choose(&design, &graph, &ranged, &values, &pose, usize::MAX);
            let mut drives: Vec<(usize, f64, f64, bool)> = motions
                .iter()
                .flat_map(|(_, d)| d)
                .map(|d| {
                    (
                        order[d.joint],
                        d.range.0,
                        d.range.1,
                        d.undersampled.is_some(),
                    )
                })
                .collect();
            drives.sort_by_key(|d| d.0);
            for (d, (joint, hi)) in drives.iter().zip(ends.into_iter().enumerate()) {
                assert_eq!(d.0, joint, "{drives:?} {order:?}");
                assert!(
                    (d.1 + hi).abs() < 0.05 && (d.2 - hi).abs() < 0.05,
                    "{drives:?} {order:?}"
                );
                let whole = [11.0, 18.0, between][joint];
                assert_eq!(d.3, hi < whole, "{drives:?} {order:?}");
            }
            assert_eq!(drives.len(), 3, "{drives:?} {order:?}");
        }
    }
}
