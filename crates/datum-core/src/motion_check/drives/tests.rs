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

/// Two carriages A and B on parallel rails of one base (0 and 1) and a rail between them (2), with
/// these `ranges` in mm, written in this order.
fn two_carriages(ranges: [(f64, f64); 3], order: [usize; 3]) -> (Design, AssemblyGraph) {
    let rail = |k: usize| {
        let ((a, b), (lo, hi)) = ([("base", "a"), ("base", "b"), ("a", "b")][k], ranges[k]);
        format!("rail(provide({a}.r{k}, Way {{ d: 2.4mm }}, line()), provide({b}.r{k}, Way {{ d: 2mm }}, line()), 0mm - {:.3}mm, {hi:.3}mm);", -lo)
    };
    let rails: String = order.iter().map(|&k| rail(k)).collect();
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

/// The sweeps of [`two_carriages`]: each joint once, from where to where, and whether it is said
/// to go on.
fn swept(ranges: [(f64, f64); 3], order: [usize; 3]) -> Vec<(f64, f64, bool)> {
    let (design, graph) = two_carriages(ranges, order);
    let ranged = ranged_joints(&design, &graph);
    let base = crate::mechanism::solve_pose(&design, &graph, &[]);
    let (solved, _) = crate::assembly::walk_with(&design, &graph, &base.coords);
    let values = crate::mechanism::joint_values(&design, &graph, &solved);
    let posing = Posing {
        design: &design,
        actual: &design,
        graph: &graph,
        base: &solved,
        finished: None,
        geared: &[],
    };
    let (motions, _) = choose(&posing, &ranged, &values, usize::MAX);
    let mut drives: Vec<&Drive> = motions.iter().flat_map(|(_, d)| d).collect();
    drives.sort_by_key(|d| order[d.motion.joint]);
    let joints: Vec<usize> = drives.iter().map(|d| order[d.motion.joint]).collect();
    assert_eq!(joints, [0, 1, 2], "{ranges:?} {order:?}");
    let told = |d: &&Drive| (d.range.0, d.range.1, d.undersampled.is_some());
    drives.iter().map(told).collect()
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
            let ranges = [(-11.0, 11.0), (-18.0, 18.0), (-between, between)];
            let drives = swept(ranges, order);
            for (k, (d, hi)) in drives.iter().zip(ends).enumerate() {
                assert!(
                    (d.0 + hi).abs() < 1e-4 && (d.1 - hi).abs() < 1e-4,
                    "{drives:?} {order:?}"
                );
                assert_eq!(d.2, hi < ranges[k].1, "{drives:?} {order:?}");
            }
        }
    }
}

// Value: protects=a sweep that is cut because the joints that follow it are at their ends ends just there, and says so wherever it could go on with them standing still, by however little; fails_when=only the samples of the whole range are asked, or the last way to the end is left out in silence, or a joint that nothing more can take on is left undecided; why_new=the ends of the test above lie samples apart; seam=drives::Probe::goes_on against the reach of two carriages by hand; no_claim=ends nearer to each other than 0.01 mm
#[test]
fn a_cut_sweep_ends_where_it_must_and_says_whether_it_goes_on() {
    let same = |v: f64| (-v, v);
    let mut cases = vec![
        // They reach 23 mm, the next sample stands at 23.5.
        [same(11.0), same(12.0), same(23.5)],
        [same(11.0), same(11.0), same(23.5)],
        [same(11.0), same(11.1), same(30.0)],
        // One of them is out as soon as the rail between them moves.
        [(0.0, 11.0), (0.0, 12.0), same(23.5)],
        [(0.0, 11.0), (0.0, 12.0), (-20.0, 23.5)],
    ];
    let mut seed = 0x2545_f491_4f6c_dd1d_u64;
    let mut random = |lo: f64, hi: f64| {
        seed ^= seed << 13;
        seed ^= seed >> 7;
        seed ^= seed << 17;
        let v = lo + (hi - lo) * (seed >> 11) as f64 / (1u64 << 53) as f64;
        (v * 1e3).round() / 1e3
    };
    for _ in 0..40 {
        let mut range = |most: f64| {
            let lo = if random(0.0, 1.0) < 0.3 {
                0.0
            } else {
                -random(1.0, most)
            };
            (lo, random(1.0, most))
        };
        cases.push([range(20.0), range(20.0), range(40.0)]);
    }
    for (n, ranges) in cases.into_iter().enumerate() {
        let [a, b, between] = ranges;
        // The rail between them takes each carriage half the way; one that stands at its end
        // leaves the rest to the other.
        let up = [2.0 * b.1, -2.0 * a.0].map(|v| v.min(between.1));
        let down = [2.0 * b.0, -2.0 * a.1].map(|v| v.max(between.0));
        let ends = (down[0].max(down[1]), up[0].min(up[1]));
        let reach = ((b.0 - a.1).max(between.0), (b.1 - a.0).min(between.1));
        let more = [ends.0 - reach.0, reach.1 - ends.1];
        if more.iter().any(|m| (1e-9..0.01).contains(m)) {
            continue;
        }
        let got = swept(ranges, ORDERS[n % ORDERS.len()])[2];
        assert!(
            (got.0 - ends.0).abs() < 1e-4 && (got.1 - ends.1).abs() < 1e-4,
            "{ranges:?}: {got:?}, not {ends:?}"
        );
        assert_eq!(got.2, more.iter().any(|&m| m > 0.0), "{ranges:?}: {got:?}");
    }
}

// Value: protects=a turn read off the frames is told as the source counts it, however many turns that is; fails_when=only a turn or two are added; why_new=no pivot here is counted past a turn; seam=none; no_claim=a turn at both ends of a full turn's range
#[test]
fn a_turn_is_counted_as_the_source_does() {
    let mut design = wedge([9.0, 12.0, 15.0], "", [0, 1, 2]).0;
    design.mech_joints[0].kind = MechKind::Pivot;
    for turns in -9..=9 {
        for (lo, hi) in [(0.0, 4.7), (-0.4, 0.3), (-3.0, 3.2)] {
            for part in [0.02, 0.3, 0.97] {
                let from = f64::from(turns) * std::f64::consts::TAU;
                let turn = from + lo + part * (hi - lo);
                design.mech_joints[0].range = Some((from + lo, from + hi));
                let read = turn.sin().atan2(turn.cos());
                assert!((counted(&design, 0, read) - turn).abs() < 1e-9);
            }
        }
    }
}

#[test]
fn the_drive_covers_only_the_visited_range() {
    // At 0, 1, 0 mm the greatest visited displacement is 1 mm in either direction.
    for sign in [-1., 1.] {
        let code = include_str!("../../../tests/fixtures/couple_stop.datum")
            .replace("0mm,5mm);", "-2mm,2mm);")
            .replace("(10.5deg,5mm)", &format!("(10.5deg,{sign}mm)"))
            .replace("(360deg,0mm)", &format!("(360deg,{}mm)", 2. * sign));
        let design = design_of(&code);
        let sample = |angle: f64, value| vec![Some(angle.to_radians()), Some(value)];
        let ends = [sample(10., 0.), sample(11., 0.)];
        let travel = visited(
            &design,
            &[ends[0].clone(), sample(10.5, sign), ends[1].clone()],
        )[1]
        .expect("three poses");
        // The 10.5° knot is reached between 10° and 11°, the larger lift at 360° is not.
        assert_eq!(visited(&design, &ends)[1], Some(travel));
        let gap = [ends[0].clone(), vec![], ends[1].clone()];
        assert!(
            !visited(&design, &gap)[1]
                .expect("two isolated poses")
                .covers((-1., 0.))
                && !visited(&design, &gap)[1]
                    .expect("two isolated poses")
                    .covers((0., 1.))
        );
        assert!(travel.covers((sign.min(0.), sign.max(0.))));
        assert!(!travel.covers((2. * sign.min(0.), 2. * sign.max(0.))));
    }
}

#[test]
fn a_linkage_keeps_the_neighbour_allowance_for_coverage() {
    // At an interior maximum the old linkage allowance is max(0.209518 - 0.206, 0.209518 - 0.207).
    // That covers the extra 0.001482 mm up to the stated 0.211 mm end.
    let (design, _) = wedge([1., 0.211, 2.], "", [0, 1, 2]);
    let values: Vec<_> = [0., 0.206, 0.209518, 0.207, 0.]
        .into_iter()
        .map(|v| vec![None, Some(v), None])
        .collect();
    assert!(partly(&design, (0, 0., 1.), &[0, 1], &visited(&design, &values)).is_empty());
}
