use std::collections::BTreeMap;

use super::*;
use crate::assembly::{build_graph_for, connector_is_located, world_interface_frame, SolveResult};
use crate::joints::{JointReport, JointRequest, JointValue, SetBy};
use crate::mechanism;
use crate::module::tests::TempTree;
use crate::units::Quantity;

/// Parts are drawn where they are, so the two frames of a joint are one mark. Their bodies say
/// nothing here, but parts with names of their own have to differ.
const PARTS: &str = r#"
struct Seat { d: Length }
fn body(n: Count) -> Solid { return box(10mm + 1mm * n, 10mm, 4mm); }
/// An axis along z, y and x
fn up(x: Length, y: Length, z: Length) -> Solid { return move(cylinder(6mm, 4mm, datum_z()), x, y, z); }
fn across(x: Length, y: Length, z: Length) -> Solid { return move(rotate(cylinder(6mm, 4mm, datum_z()), 1, 0, 0, 90deg), x, y, z); }
fn along(x: Length, y: Length, z: Length) -> Solid { return move(rotate(cylinder(6mm, 4mm, datum_z()), 0, 1, 0, 90deg), x, y, z); }
fn pin() -> Seat { return Seat { d: 6mm }; }
fn bore() -> Seat { return Seat { d: 6.6mm }; }
"#;

struct Machine {
    tree: TempTree,
    design: Design,
    graph: AssemblyGraph,
    report: JointReport,
}

type Compiled = Result<(Design, AssemblyGraph, JointReport), Vec<String>>;

/// Compile what is in `tree` with these parameters and joint values in place of the source's.
fn compile(
    tree: &TempTree,
    parameters: &BTreeMap<String, Quantity>,
    joints: Vec<(crate::joints::JointName, JointValue)>,
) -> Compiled {
    let entry = tree.path("main.datum");
    let mut loaded = crate::module::load(&entry);
    let request = JointRequest {
        parameters: crate::tune::discover(&loaded),
        values: joints.into(),
    };
    crate::tune::apply(&mut loaded, &request.parameters, parameters).expect("parameters");
    let result = crate::pipeline::compile_loaded_with_joints(loaded, &entry, &request, &None);
    if !result.accepted() {
        let code = |d: &crate::diag::Diagnostic| d.code.clone().unwrap_or_default().to_string();
        return Err(result.diagnostics.iter().map(code).collect());
    }
    let root = result.emits.iter().filter_map(|e| e.shape).next_back();
    let design = result.design.expect("a design");
    let graph = build_graph_for(&design, root.expect("an assembly"));
    Ok((design, graph, result.joints.expect("asked for")))
}

/// `source` in a file of its own, after [`PARTS`].
fn machine(source: &str) -> Machine {
    alone(&format!("{PARTS}\n{source}"))
}

fn alone(source: &str) -> Machine {
    let tree = TempTree::new();
    tree.write("main.datum", source);
    let (design, graph, report) = compile(&tree, &BTreeMap::new(), Vec::new()).expect("compiles");
    Machine {
        tree,
        design,
        graph,
        report,
    }
}

impl Machine {
    fn drag(&self) -> Drag {
        Drag::new(&self.design, &self.graph, &self.report.sources).expect("something moves")
    }

    fn member(&self, name: &str) -> usize {
        let names = crate::assembly::member_display_names(&self.design, &self.graph);
        let found = names.iter().position(|n| n == name);
        found.unwrap_or_else(|| panic!("no `{name}` in {names:?}"))
    }

    fn grab(&self, name: &str, point: [f64; 3]) -> Grab {
        let member = self.member(name);
        Grab { member, point }
    }

    /// Judge a pose with datum's own measures and none of the drag's: every loop closed, every
    /// joint in the range the drag has for it, joints of one parameter at one value.
    fn judge(&self, drag: &Drag, pose: &Pose) {
        let mut design = self.design.clone();
        for (j, spec) in design.mech_joints.iter_mut().enumerate() {
            spec.range = drag.range(j);
        }
        let start = crate::assembly::solve(&design, &self.graph);
        let solved = SolveResult {
            placements: pose.members.clone(),
            coords: pose.coordinates.clone(),
            ..start
        };
        for &ci in &solved.redundant_connectors {
            let conn = &design.connectors[ci];
            if !connector_is_located(&design, conn) {
                continue;
            }
            let edge = self.graph.edges.iter().find(|e| e.connector == ci);
            let edge = edge.expect("an edge");
            let frame = |iface, member| {
                world_interface_frame(&design, &self.graph, &solved, iface, member).expect("placed")
            };
            let (off, turn) = mechanism::closure_residual(
                conn.kind,
                &frame(conn.a, edge.a),
                &frame(conn.b, edge.b),
            );
            // The angle comes from an arc cosine, which says nothing below 3e-8.
            assert!(off <= 1e-6 && turn <= 1e-7, "loop open: {off} mm, {turn}");
        }
        let out = mechanism::range_diagnostics(&design, &self.graph, &solved);
        let out: Vec<_> = out
            .iter()
            .filter(|d| d.code.as_deref() == Some("E0777"))
            .collect();
        assert!(out.is_empty(), "{out:?}");
        for joints in self.report.by_parameter().values() {
            // As the source has them: each path rail counts its travel from a home of its own.
            let shown = |j: usize| drag.shown(j, pose.coordinates[j][0]);
            let first = shown(joints[0]);
            assert!(joints.iter().all(|&j| (shown(j) - first).abs() <= 1e-9));
        }
    }

    /// Ask until the answer is final, judging every pose on the way.
    fn settle(
        &self,
        drag: &Drag,
        from: &Coordinates,
        ask: impl Fn(&Coordinates) -> Result<Moved, Refused>,
    ) -> Moved {
        let mut at = from.clone();
        for _ in 0..200 {
            let moved = ask(&at).expect("an answer");
            self.judge(drag, &moved.pose);
            if moved.end != End::Underway {
                return moved;
            }
            at = moved.pose.coordinates;
        }
        panic!("it never ends");
    }

    fn pull(&self, drag: &Drag, from: &Coordinates, grab: &Grab, sight: &Sight) -> Moved {
        self.settle(drag, from, |at| drag.pull(at, grab, sight))
    }

    fn set(&self, drag: &Drag, from: &Coordinates, row: usize, value: f64) -> Moved {
        self.settle(drag, from, |at| drag.set(at, row, value))
    }

    /// Let go, and compile the design with these numbers: every part has to stand where they
    /// say, within 1 µm, and that is where it was dragged but for the rounding.
    fn let_go(&self, drag: &Drag, at: &Pose) -> Numbers {
        let numbers = drag
            .let_go(&at.coordinates, &BTreeMap::new())
            .expect("a pose")
            .expect("numbers");
        let (parameters, joints) = self.values(drag, &numbers);
        let built = compile(&self.tree, &parameters, joints).expect("the numbers compile");
        let built = crate::assembly::solve(&built.0, &built.1).placements;
        assert_eq!(built.len(), numbers.pose.members.len());
        for (is, said) in built.iter().zip(&numbers.pose.members) {
            assert!(far(is, said) < 1e-3, "{is:?} {said:?}");
        }
        numbers
    }

    /// What the numbers put in the place of the source's.
    #[allow(clippy::type_complexity)]
    fn values(
        &self,
        drag: &Drag,
        numbers: &Numbers,
    ) -> (
        BTreeMap<String, Quantity>,
        Vec<(crate::joints::JointName, JointValue)>,
    ) {
        let mut parameters = BTreeMap::new();
        let mut joints = Vec::new();
        let name = |joint: usize| {
            let found = self.report.names.iter().find(|(_, j)| *j == joint);
            found.expect("a name").0.clone()
        };
        for &(row, shown) in &numbers.rows {
            let row = &drag.rows()[row];
            let value = drag.coordinate(row.joint, shown);
            match &row.parameter {
                Some(key) if self.design.mech_joints[row.joint].kind.is_angular() => {
                    parameters.insert(key.clone(), Quantity::rad(value));
                }
                Some(key) => {
                    parameters.insert(key.clone(), Quantity::mm(shown));
                }
                None => {
                    let turns = self.design.mech_joints[row.joint].kind.is_angular();
                    let value = if turns { value } else { shown };
                    joints.push((name(row.joint), JointValue::Position(value)));
                }
            }
        }
        joints.extend((numbers.released.iter()).map(|&j| (name(j), JointValue::Released)));
        (parameters, joints)
    }
}

/// How far the origins of two placements are apart, and the ends of their axes.
fn far(a: &Option<Transform>, b: &Option<Transform>) -> f64 {
    let (Some(a), Some(b)) = (a, b) else {
        return if a.is_none() && b.is_none() {
            0.0
        } else {
            f64::INFINITY
        };
    };
    let ends = [
        [0.0; 3],
        [100.0, 0.0, 0.0],
        [0.0, 100.0, 0.0],
        [0.0, 0.0, 100.0],
    ];
    let apart = |p: [f64; 3]| (Vector3::from(a.apply(p)) - Vector3::from(b.apply(p))).norm();
    ends.into_iter().map(apart).fold(0.0, f64::max)
}

fn sight(from: [f64; 3], direction: [f64; 3]) -> Sight {
    Sight {
        from,
        direction,
        pixel: 0.2,
    }
}

fn point(pose: &Pose, grab: &Grab) -> [f64; 3] {
    pose.members[grab.member].expect("placed").apply(grab.point)
}

const FRONT: [f64; 3] = [0.0, 1.0, 0.0];
const ABOVE: [f64; 3] = [0.0, 0.0, -1.0];

/// Fixed random numbers, 0 to 1 (splitmix64).
struct Random(u64);

impl Random {
    fn next(&mut self) -> f64 {
        self.0 = self.0.wrapping_add(0x9E37_79B9_7F4A_7C15);
        let mut z = self.0;
        z = (z ^ (z >> 30)).wrapping_mul(0xBF58_476D_1CE4_E5B9);
        z = (z ^ (z >> 27)).wrapping_mul(0x94D0_49BB_1331_11EB);
        ((z ^ (z >> 31)) >> 11) as f64 / (1u64 << 53) as f64
    }

    /// Every joint somewhere in its range.
    fn coordinates(&mut self, drag: &Drag) -> Coordinates {
        (0..drag.home().coordinates.len())
            .map(|j| {
                let (low, high) = drag.range(j).expect("a range");
                vec![low + (high - low) * self.next()]
            })
            .collect()
    }
}

// ---- An open chain: the six axes of examples/robot_arm.datum ----

const ARM: &str = include_str!("../../../../examples/robot_arm.datum");

/// Pull from one random pose to where another one has the point, as the view does: until it
/// stops, and then the other way if it is still away. How many of `count` get within 1 mm.
fn reached(arm: &Machine, drag: &Drag, grab: &Grab, direction: [f64; 3], count: usize) -> usize {
    let mut random = Random(7);
    let mut reached = 0;
    let moving = match &drag.mobility()[grab.member] {
        Mobility::Moves(rows) => rows.len(),
        other => panic!("{other:?}"),
    };
    for _ in 0..count {
        let from = random.coordinates(drag);
        let there = drag.pose_of(&random.coordinates(drag)).expect("a pose");
        let sight = sight(point(&there, grab), direction);
        let mut found = arm.pull(drag, &from, grab, &sight);
        if found.left > 1.0 {
            let stuck = found.pose.coordinates.clone();
            if let Some(way) = drag.other_way(&stuck, grab, &sight).expect("an answer") {
                for part in 0..=10 {
                    let part = f64::from(part) / 10.0;
                    let pose = drag.glide(&stuck, &way.pose.coordinates, part);
                    arm.judge(drag, &pose.expect("a pose"));
                }
                found = way;
            }
        }
        reached += usize::from(found.left <= 1.0);
        for j in moving..from.len() {
            assert_eq!(
                found.pose.coordinates[j], from[j],
                "joint {j} has no part in it"
            );
        }
    }
    reached
}

// Value: protects=an arm follows the pointer from anywhere to anywhere, held at the tool or at
// the forearm, and no joint is turned that cannot help; fails_when=the step gets stuck at the end
// of a range and the other starts do not free it, or a pose on the way leaves a range; no_claim=
// more than these targets: 1000 per view ran by hand, one in 6000 was missed.
#[test]
fn an_arm_follows_to_any_place_it_can_reach() {
    let arm = alone(ARM);
    let drag = arm.drag();
    let rows: Vec<usize> = drag.rows().iter().map(|r| r.joint).collect();
    assert_eq!(rows, [0, 1, 2, 3, 4, 5]);
    let tool = arm.grab("flange", [20.0, 0.0, 15.0]);
    let forearm = arm.grab("forearm", [60.0, 10.0, 14.3]);
    assert_eq!(reached(&arm, &drag, &tool, FRONT, 60), 60);
    assert_eq!(reached(&arm, &drag, &forearm, ABOVE, 60), 60);
}

// Value: protects=nothing flips for a pointer the arm cannot reach; fails_when=another start is
// taken although it comes no nearer.
#[test]
fn an_arm_does_not_flip_for_what_is_out_of_reach() {
    let arm = alone(ARM);
    let drag = arm.drag();
    let tool = arm.grab("flange", [0.0, 0.0, 10.0]);
    let sight = sight([2000.0, 0.0, 500.0], FRONT);
    let there = arm.pull(&drag, &drag.home().coordinates, &tool, &sight);
    assert!(matches!(there.end, End::Stopped { .. }), "{there:?}");
    let other = drag.other_way(&there.pose.coordinates, &tool, &sight);
    assert_eq!(other, Ok(None));
}

// Value: protects=the pose of a drag is the pose of the build after it, for joints without a
// parameter; fails_when=rounding, the joint values or the solver put a part elsewhere.
#[test]
fn an_arm_is_built_where_it_was_dragged() {
    let arm = alone(ARM);
    let drag = arm.drag();
    let mut random = Random(3);
    for _ in 0..3 {
        let dragged = drag.pose_of(&random.coordinates(&drag)).expect("a pose");
        let numbers = arm.let_go(&drag, &dragged);
        assert_eq!(numbers.rows.len(), 6);
        assert!(!numbers.other_side && numbers.released.is_empty());
        for &(row, shown) in &numbers.rows {
            let now = drag.shown(row, dragged.coordinates[row][0]);
            assert!((shown - now).abs() <= 0.01, "{shown} for {now}");
            assert_eq!(format!("{:.2}", shown).parse(), Ok(shown), "two digits");
        }
    }
}

// Value: protects=one question has one answer, to the last bit, for an open chain, for loops and
// for every kind of question; fails_when=Clarabel or anything around it depends on more than its
// input (a clock, threads, the order of a map).
#[test]
fn the_same_question_has_the_same_answer() {
    fn add(bits: &mut Vec<u64>, q: &Coordinates) {
        bits.extend(q.iter().flatten().map(|v| v.to_bits()));
    }
    let arm = || {
        let arm = alone(ARM);
        let drag = arm.drag();
        let tool = arm.grab("flange", [20.0, 0.0, 15.0]);
        let sight = sight([60.0, 90.0, 260.0], [0.3, 0.8, -0.2]);
        let mut at = drag.home().coordinates.clone();
        let mut bits = Vec::new();
        for _ in 0..4 {
            at = drag
                .pull(&at, &tool, &sight)
                .expect("an answer")
                .pose
                .coordinates;
            add(&mut bits, &at);
        }
        bits
    };
    // Every question there is, on the lift with its loops.
    let lifted = || {
        let machine = machine(LIFT);
        let drag = machine.drag();
        let grab = machine.grab("left/board", [3.0, 4.0, 5.0]);
        let sight = sight([10.0, 0.0, 60.0], FRONT);
        let home = drag.home().coordinates.clone();
        let mut bits = Vec::new();
        let set = drag.set(&home, 0, 0.6 * lift()).expect("an answer");
        add(&mut bits, &set.pose.coordinates);
        let pulled = drag
            .pull(&set.pose.coordinates, &grab, &sight)
            .expect("an answer");
        add(&mut bits, &pulled.pose.coordinates);
        let other = drag.other_way(&pulled.pose.coordinates, &grab, &sight);
        if let Some(way) = other.expect("an answer") {
            add(&mut bits, &way.pose.coordinates);
        }
        let numbers = drag
            .let_go(&pulled.pose.coordinates, &BTreeMap::new())
            .expect("a pose");
        let numbers = numbers.expect("numbers");
        bits.extend(numbers.rows.iter().map(|(_, v)| v.to_bits()));
        add(&mut bits, &numbers.pose.coordinates);
        bits
    };
    // And a loop that has another way, as in [`a_loop_gets_to_a_point_it_has_to_move_away_from`].
    let other_way = || {
        let bars = crank_rocker();
        let drag = bars.drag();
        let grab = bars.grab("left", [5.0, 30.0, 5.0]);
        let home = drag.home().coordinates.clone();
        let start = bars.set(&drag, &home, 0, 120f64.to_radians()).pose;
        let sight = sight(point(drag.home(), &grab), FRONT);
        let stuck = bars.pull(&drag, &start.coordinates, &grab, &sight).pose;
        let way = drag.other_way(&stuck.coordinates, &grab, &sight);
        let way = way.expect("an answer").expect("a way");
        let mut bits = Vec::new();
        add(&mut bits, &stuck.coordinates);
        add(&mut bits, &way.pose.coordinates);
        bits
    };
    assert_eq!(arm(), arm());
    assert_eq!(lifted(), lifted());
    assert_eq!(other_way(), other_way());
}

// ---- Loops ----

/// Two cranks and a coupler between them, drawn with both cranks up. `$1` is what the joint
/// between the second crank and the coupler has beside its marks: the walk comes to the coupler
/// over the first crank, so this joint closes the loop.
fn four_bar(closing: &str) -> Machine {
    machine(&format!(
        r#"
fn linkage(turn: Angle) -> Part {{
    let base = body(1); let left = body(2); let right = body(3); let coupler = body(4);
    base.name = "base"; left.name = "left"; right.name = "right"; coupler.name = "coupler";
    pivot(provide(base.a, pin(), up(0mm, 0mm, 0mm)), provide(left.a, bore(), up(0mm, 0mm, 0mm)));
    pivot(provide(base.b, pin(), up(60mm, 0mm, 0mm)), provide(right.b, bore(), up(60mm, 0mm, 0mm)));
    pivot(provide(left.c, pin(), up(5mm, 30mm, 5mm)), provide(coupler.c, bore(), up(5mm, 30mm, 5mm)));
    pivot(provide(right.d, pin(), up(55mm, 40mm, 5mm)), provide(coupler.d, bore(), up(55mm, 40mm, 5mm)){closing});
    return assembly(base, left, right, coupler);
}}
fn main() {{ process fdm; emit linkage(0deg); }}
"#
    ))
}

// Value: protects=a four-bar has one row, and the parameter's joint is it although it closes the
// loop and is no unknown of the solver; any of its parts can be pulled, up to the end of that
// joint's range; fails_when=the driven joint is looked for among the unknowns only.
#[test]
fn a_joint_that_closes_a_loop_can_be_the_driven_one() {
    let bars = four_bar(", -20deg, 15deg, turn");
    let drag = bars.drag();
    assert_eq!(drag.rows().len(), 1);
    assert_eq!(drag.rows()[0].joint, 3);
    assert_eq!(drag.rows()[0].parameter.as_deref(), Some("linkage.turn"));
    for name in ["left", "right", "coupler"] {
        assert_eq!(drag.mobility()[bars.member(name)], Mobility::Moves(vec![0]));
    }
    let home = &drag.home().coordinates;
    for (row_to, name) in [(9.0_f64, "left"), (-14.0, "right"), (-14.0, "coupler")] {
        let there = bars.set(&drag, home, 0, row_to.to_radians());
        assert_eq!(there.end, End::Reached);
        assert_eq!(there.pose.coordinates[3][0], row_to.to_radians());
        let grab = bars.grab(name, [30.0, 25.0, 0.0]);
        let there = point(&there.pose, &grab);
        let pulled = bars.pull(&drag, home, &grab, &sight(there, ABOVE));
        assert_eq!(pulled.end, End::Reached, "{name}");
        let turn = pulled.pose.coordinates[3][0].to_degrees();
        assert!((turn - row_to).abs() < 0.5, "{name}: {turn} for {row_to}");
        bars.let_go(&drag, &pulled.pose);
    }
    // Far past the end: it stands at the end, and the answer says whose end that is.
    let grab = bars.grab("left", [5.0, 30.0, 0.0]);
    for (to, end) in [([400.0, 0.0, 0.0], 15.0_f64), ([-400.0, 0.0, 0.0], -20.0)] {
        let pulled = bars.pull(&drag, home, &grab, &sight(to, ABOVE));
        assert_eq!(pulled.end, End::Stopped { by: vec![3] });
        assert!((pulled.pose.coordinates[3][0].abs() - end.to_radians().abs()).abs() < 1e-6);
    }
}

// Value: protects=a linkage drawn flat, where the loop seems to have two freedoms, has one row
// and gets out of there; fails_when=the rows are chosen by the pose of the source alone.
#[test]
fn a_linkage_drawn_flat_has_one_row() {
    let flat = machine(
        r#"
fn main() {
    process fdm;
    let base = body(1); let left = body(2); let right = body(3); let coupler = body(4);
    left.name = "left";
    pivot(provide(base.a, pin(), up(0mm, 0mm, 0mm)), provide(left.a, bore(), up(0mm, 0mm, 0mm)));
    pivot(provide(base.b, pin(), up(60mm, 0mm, 0mm)), provide(right.b, bore(), up(60mm, 0mm, 0mm)));
    pivot(provide(left.c, pin(), up(30mm, 0mm, 5mm)), provide(coupler.c, bore(), up(30mm, 0mm, 5mm)));
    pivot(provide(right.d, pin(), up(90mm, 0mm, 5mm)), provide(coupler.d, bore(), up(90mm, 0mm, 5mm)));
    let linkage = assembly(base, left, right, coupler);
    emit linkage;
}
"#,
    );
    let drag = flat.drag();
    assert_eq!(drag.rows().len(), 1);
    let grab = flat.grab("left", [30.0, 0.0, 0.0]);
    let to = [30.0 * 0.5_f64.cos(), 30.0 * 0.5_f64.sin(), 0.0];
    let pulled = flat.pull(&drag, &drag.home().coordinates, &grab, &sight(to, ABOVE));
    assert_eq!(pulled.end, End::Reached);
}

/// [`four_bar`] with a range on the left crank, its one row. The crank goes all the way round, and
/// near 100 degrees the coupler and the other crank are all but stretched: there the two branches
/// of the linkage come within a millimetre of each other.
fn crank_rocker() -> Machine {
    machine(
        r#"
fn main() {
    process fdm;
    let base = body(1); let left = body(2); let right = body(3); let coupler = body(4);
    base.name = "base"; left.name = "left"; right.name = "right"; coupler.name = "coupler";
    pivot(provide(base.a, pin(), up(0mm, 0mm, 0mm)), provide(left.a, bore(), up(0mm, 0mm, 0mm)), -20deg, 130deg);
    pivot(provide(base.b, pin(), up(60mm, 0mm, 0mm)), provide(right.b, bore(), up(60mm, 0mm, 0mm)));
    pivot(provide(left.c, pin(), up(5mm, 30mm, 5mm)), provide(coupler.c, bore(), up(5mm, 30mm, 5mm)));
    pivot(provide(right.d, pin(), up(55mm, 40mm, 5mm)), provide(coupler.d, bore(), up(55mm, 40mm, 5mm)));
    let linkage = assembly(base, left, right, coupler);
    emit linkage;
}
"#,
    )
}

/// Which way round the triangle of the crank's pin, the other pin and the other bearing goes: the
/// branch the linkage is in.
fn branch(bars: &Machine, pose: &Pose) -> f64 {
    let at = |name, to| Vector3::from(point(pose, &bars.grab(name, to)));
    let crank = at("left", [5.0, 30.0, 5.0]);
    let rocker = at("right", [55.0, 40.0, 5.0]) - crank;
    let bearing = at("base", [60.0, 0.0, 5.0]) - crank;
    rocker.cross(&bearing).z.signum()
}

// Value: protects=a point of a closed loop that first has to move away from the pointer gets there,
// by a way the crank can go; fails_when=only steps that come nearer are tried in a loop, or the
// glide leaves the closed poses.
#[test]
fn a_loop_gets_to_a_point_it_has_to_move_away_from() {
    let bars = crank_rocker();
    let drag = bars.drag();
    let grab = bars.grab("left", [5.0, 30.0, 5.0]);
    let home = drag.home().coordinates.clone();
    let start = bars.set(&drag, &home, 0, 120f64.to_radians()).pose;
    // Seen from the front only x counts. Where the pin is at home is right of here, and the pin
    // goes left first.
    let sight = sight(point(drag.home(), &grab), FRONT);
    let stuck = bars.pull(&drag, &start.coordinates, &grab, &sight);
    assert!(stuck.left > 20.0, "{stuck:?}");
    let way = drag.other_way(&stuck.pose.coordinates, &grab, &sight);
    let way = way.expect("an answer").expect("a way");
    assert!(way.left <= sight.pixel, "{way:?}");
    assert!(way.pose.coordinates[0][0].abs() < 0.02, "{way:?}");
    let mut furthest = 0.0f64;
    let mut last = stuck.pose.coordinates[0][0];
    for part in 0..=50 {
        let part = f64::from(part) / 50.0;
        let pose = drag.glide(&stuck.pose.coordinates, &way.pose.coordinates, part);
        let pose = pose.expect("a pose");
        bars.judge(&drag, &pose);
        assert_eq!(branch(&bars, &pose), branch(&bars, drag.home()), "{part}");
        assert!(
            (pose.coordinates[0][0] - last).abs() < 0.1,
            "a jump at {part}"
        );
        last = pose.coordinates[0][0];
        furthest = furthest.max((point(&pose, &grab)[0] - sight.from[0]).abs());
    }
    assert!(
        furthest > stuck.left + 1.0,
        "it never went away: {furthest}"
    );
    let end = drag.glide(&stuck.pose.coordinates, &way.pose.coordinates, 1.0);
    assert_eq!(end.as_ref(), Ok(&way.pose));
}

// Value: protects=whatever another way gives for a loop is on the branch it started on, at every
// pose of the glide, past the place where the branches nearly touch; fails_when=a pose is taken
// from a start of its own, or a piece of the way is so long that the solver changes the branch.
#[test]
fn a_loop_never_changes_its_branch() {
    let bars = crank_rocker();
    let drag = bars.drag();
    let grab = bars.grab("coupler", [20.0, 45.0, 5.0]);
    let home = drag.home().coordinates.clone();
    let of_home = branch(&bars, drag.home());
    let (mut random, mut taken) = (Random(11), 0);
    for _ in 0..40 {
        let mut crank = || (-20.0 + 150.0 * random.next()).to_radians();
        let from = bars.set(&drag, &home, 0, crank()).pose.coordinates;
        let there = bars.set(&drag, &home, 0, crank()).pose;
        let sight = sight(point(&there, &grab), FRONT);
        let stuck = bars.pull(&drag, &from, &grab, &sight).pose.coordinates;
        let Some(way) = drag.other_way(&stuck, &grab, &sight).expect("an answer") else {
            continue;
        };
        taken += 1;
        for part in 0..=20 {
            let part = f64::from(part) / 20.0;
            let pose = drag.glide(&stuck, &way.pose.coordinates, part);
            let pose = pose.expect("a pose");
            bars.judge(&drag, &pose);
            assert_eq!(branch(&bars, &pose), of_home, "{part}");
        }
    }
    assert!(taken > 0, "no target needed another way");
}

// Value: protects=a loop stays as it is for a pointer out of reach; fails_when=a pose that is only
// somewhat nearer is taken.
#[test]
fn a_loop_does_not_flip_for_what_is_out_of_reach() {
    let bars = crank_rocker();
    let drag = bars.drag();
    let grab = bars.grab("left", [5.0, 30.0, 5.0]);
    let home = drag.home().coordinates.clone();
    let start = bars.set(&drag, &home, 0, 120f64.to_radians()).pose;
    let sight = sight([200.0, 0.0, 0.0], FRONT);
    let there = bars.pull(&drag, &start.coordinates, &grab, &sight);
    assert!(matches!(there.end, End::Stopped { .. }), "{there:?}");
    let other = drag.other_way(&there.pose.coordinates, &grab, &sight);
    assert_eq!(other, Ok(None));
}

/// A crank, a rod and a slider on a rail; `$` stands for the slider's position.
const CRANK: &str = r#"
fn press(s: Length) -> Part {
    let base = body(1); let crank = body(2); let rod = body(3); let slider = body(4);
    base.name = "base"; crank.name = "crank"; rod.name = "rod"; slider.name = "slider";
    pivot(provide(base.a, pin(), up(0mm, 0mm, 0mm)), provide(crank.a, bore(), up(0mm, 0mm, 0mm)));
    pivot(provide(crank.b, pin(), up(0mm, 30mm, 5mm)), provide(rod.b, bore(), up(0mm, 30mm, 5mm)));
    pivot(provide(rod.c, pin(), up(40mm, 0mm, 5mm)), provide(slider.c, bore(), up(40mm, 0mm, 5mm)));
    rail(provide(base.r, pin(), along(40mm, 0mm, 0mm)), provide(slider.r, bore(), along(40mm, 0mm, 0mm)), -25mm, 45mm$);
    return assembly(base, crank, rod, slider);
}
fn main() { process fdm; emit press(0mm); }
"#;

// Value: protects=a crank can be pulled through its dead point, and letting go says whether the
// numbers put the linkage back on its other side; fails_when=the step holds the slider while it
// closes the loop (it cannot pass the point where it turns back), or the two poses the slider's
// number has are not compared.
#[test]
fn a_crank_goes_through_its_dead_point() {
    // Turning clockwise from the top, the slider is furthest out at -90 degrees and comes back.
    let past = |turn: f64| [30.0 * turn.sin(), 30.0 * turn.cos(), 0.0];
    let turn_to = |press: &Machine, drag: &Drag, end: f64| {
        let grab = press.grab("crank", [0.0, 30.0, 0.0]);
        let mut at = drag.home().clone();
        for step in 1..=8 {
            let to = past(end.to_radians() * f64::from(step) / 8.0);
            let pulled = press.pull(drag, &at.coordinates, &grab, &sight(to, ABOVE));
            assert_eq!(pulled.end, End::Reached, "step {step}");
            at = pulled.pose;
        }
        at
    };
    let by_slider = machine(&CRANK.replace('$', ", s"));
    let drag = by_slider.drag();
    assert_eq!(drag.rows().len(), 1);
    assert_eq!(drag.rows()[0].parameter.as_deref(), Some("press.s"));
    let before = by_slider.let_go(&drag, &turn_to(&by_slider, &drag, 60.0));
    assert!(!before.other_side);
    let after = turn_to(&by_slider, &drag, 140.0);
    let numbers = by_slider.let_go(&drag, &after);
    assert!(numbers.other_side, "{numbers:?}");
    let crank = numbers.pose.coordinates[0][0].to_degrees();
    assert!(crank > -90.0, "the build has the crank at {crank}");

    // The crank's own number says on which side it is.
    let by_crank = machine(&CRANK.replace('$', ""));
    let drag = by_crank.drag();
    assert_eq!(drag.rows().len(), 1);
    assert_eq!(drag.rows()[0].joint, 0);
    let after = turn_to(&by_crank, &drag, 140.0);
    assert!(!by_crank.let_go(&drag, &after).other_side);
}

// ---- What makes the Verschalung hard, small ----

/// Three posts guide one yoke; the walk comes to it over the second, so the slide of the first,
/// which `hub` sets, closes a loop. Two boards rest on the base, each joined to the yoke by two
/// levers on the same two axes. Lifted, the range is only as wide as the source writes it.
const LIFT: &str = r#"
fn lift() -> Length { return 50mm * (sin(43.3deg) - sin(30deg)); }
fn far() -> Length { return 20mm + 50mm * cos(30deg); }
fn machine(hub: Length, du: Length = 10mm) -> Part {
    let base = body(1); base.name = "base";
    let posts = [body(2) for i in 0..3];
    let yoke = body(3); yoke.name = "yoke";
    for i in [1, 0, 2] { glue(provide(base.post, pin(), up(40mm * i, 50mm, 0mm)), provide(posts[i].foot, pin(), up(40mm * i, 50mm, 0mm))); }
    for i in 0..3 {
        let guide = provide(posts[i].guide, pin(), up(40mm * i, 50mm, 40mm));
        let bush = provide(yoke.bush, bore(), up(40mm * i, 50mm, 40mm));
        if i == 0 {
            if hub == 0mm { slide(guide, bush, 0mm, lift(), hub); } else { slide(guide, bush, hub - 0.001mm, hub, hub); }
        } else { slide(guide, bush, 0mm, lift()); }
    }
    let left = board(base, yoke, -1);
    let right = board(base, yoke, 1);
    let motor = body(4); motor.name = "motor";
    rail(provide(base.groove, pin(), along(0mm, -80mm, 0mm)), provide(motor.tenon, bore(), along(0mm, -80mm, 0mm)), 9.9mm, 10mm, du);
    let tower = body(5); tower.name = "tower";
    rest(provide(base.place, pin(), up(0mm, 90mm, 0mm)), provide(tower.foot, pin(), up(0mm, 90mm, 0mm)));
    return assembly(base, posts[0], posts[1], posts[2], yoke, left, right, motor, tower);
}
fn board(base: Solid, yoke: Solid, side: Count) -> Part {
    let board = body(9 + side);
    rest(provide(base.top, pin(), up(far() * side, 0mm, 0mm)), provide(board.under, pin(), up(far() * side, 0mm, 0mm)));
    let levers = [body(7) for k in 0..2];
    for k in 0..2 {
        let y = 20mm * k;
        pivot(provide(yoke.pin, pin(), across(20mm * side, y, 40mm)), provide(levers[k].a, bore(), across(20mm * side, y, 40mm)));
        pivot(provide(board.pin, pin(), across(far() * side, y, 15mm)), provide(levers[k].b, bore(), across(far() * side, y, 15mm)));
    }
    return assembly(board, levers[0], levers[1]);
}
fn main() { process fdm; emit machine(0mm); }
"#;

/// The lift as the design has it: 9.29092 mm.
fn lift() -> f64 {
    let sine = |degrees: f64| (degrees * std::f64::consts::PI / 180.0).sin();
    50.0 * (sine(43.3) - sine(30.0))
}

// Value: protects=the machine is moved by any part of it, over the whole lift and back, and the
// numbers build; fails_when=the equations of the three guides, the same but for the rounding,
// hold the yoke, or a loop of the levers opens.
#[test]
fn a_lift_with_three_guides_follows_any_part() {
    let machine = machine(LIFT);
    let drag = machine.drag();
    let rows: Vec<_> = (drag.rows().iter())
        .map(|r| r.parameter.as_deref())
        .collect();
    assert_eq!(rows, [Some("machine.hub"), Some("machine.du")]);
    assert_eq!(drag.rows()[0].joint, 0);
    assert!(
        drag.walk.cuts.iter().any(|c| c.joint == Some(0)),
        "hub closes a loop"
    );
    let moves = |name: &str| drag.mobility()[machine.member(name)].clone();
    assert_eq!(moves("yoke"), Mobility::Moves(vec![0]));
    assert_eq!(moves("left/board"), Mobility::Moves(vec![0]));
    assert_eq!(moves("motor"), Mobility::Moves(vec![1]));
    assert_eq!(moves("tower"), Mobility::SetDown);
    assert_eq!(moves("base"), Mobility::Fixed);

    let home = drag.home().coordinates.clone();
    let way: Vec<Pose> = [0.25, 0.5, 1.0, 0.7, 0.0]
        .map(|part| machine.set(&drag, &home, 0, part * lift()).pose)
        .into();
    for (name, view) in [
        ("yoke", FRONT),
        ("left/board", FRONT),
        ("right/board", ABOVE),
    ] {
        let grab = machine.grab(name, [3.0, 4.0, 5.0]);
        let mut at = home.clone();
        for there in &way {
            let pulled = machine.pull(&drag, &at, &grab, &sight(point(there, &grab), view));
            assert_eq!(pulled.end, End::Reached, "{name}");
            let (is, to) = (pulled.pose.coordinates[0][0], there.coordinates[0][0]);
            assert!((is - to).abs() < 0.1, "{name}: {is} for {to}");
            at = pulled.pose.coordinates.clone();
        }
        let up = machine.pull(&drag, &at, &grab, &sight(point(&way[1], &grab), view));
        machine.let_go(&drag, &up.pose);
    }
}

// Value: protects=pulled past the end, every guide stands at the end to 1e-6 and the rounded
// number is inside the range; fails_when=the nearest number is taken (9.291 for 9.29092, an
// `E0773`), or the closing pushes a joint past its end.
#[test]
fn a_lift_stops_at_the_end_of_its_range() {
    let machine = machine(LIFT);
    let drag = machine.drag();
    let grab = machine.grab("yoke", [0.0, 0.0, 0.0]);
    let up = sight([0.0, 0.0, 500.0], FRONT);
    let top = machine.pull(&drag, &drag.home().coordinates, &grab, &up);
    let End::Stopped { by } = &top.end else {
        panic!("{:?}", top.end);
    };
    assert!(by.contains(&0), "{by:?}");
    for guide in &top.pose.coordinates[..3] {
        assert!((guide[0] - lift()).abs() <= 1e-6);
    }
    let numbers = machine.let_go(&drag, &top.pose);
    let down = (lift() * 1000.0).floor() / 1000.0;
    assert_eq!(numbers.rows, [(0, down)]);
    assert!(
        (lift() * 1000.0).round() / 1000.0 > lift(),
        "else this test says nothing"
    );
}

// Value: protects=a part that is only set down, and one that is fixed, stay where they are;
// fails_when=a rest outside of a loop is an unknown.
#[test]
fn what_is_only_set_down_cannot_be_pulled() {
    let machine = machine(LIFT);
    let drag = machine.drag();
    let home = drag.home();
    for name in ["tower", "base"] {
        let grab = machine.grab(name, [0.0; 3]);
        let moved = drag.pull(&home.coordinates, &grab, &sight([90.0, 0.0, 9.0], FRONT));
        let moved = moved.expect("an answer");
        assert_eq!(moved.end, End::Stopped { by: Vec::new() });
        assert_eq!(moved.pose, *home);
    }
}

// Value: protects=after letting go at half the lift, where the source narrows the range to a
// micrometre, the machine still moves over the whole lift; a range the drawn pose is outside of
// stays; fails_when=the ranges of the build on screen are used, or a design is trusted that is
// another machine.
#[test]
fn a_range_the_source_narrows_is_taken_from_the_drawn_pose() {
    let source = format!("{PARTS}\n{LIFT}");
    let half = alone(&source.replace("machine(0mm)", "machine(4.5mm)"));
    let mut drag = half.drag();
    let narrow = drag.range(0).expect("a range");
    assert!(narrow.1 - narrow.0 < 0.002);

    // Another machine under the same names: its levers are 1 mm higher on the yoke.
    let other = source.replace(
        "across(20mm * side, y, 40mm)",
        "across(20mm * side, y, 41mm)",
    );
    let other = alone(&other);
    drag.widen(|_| Some((other.design.clone(), other.graph.clone())));
    assert_eq!(drag.range(0), Some(narrow));

    let mut asked = Vec::new();
    drag.widen(|joints| {
        asked.push(joints.to_vec());
        let zero = |j: &usize| {
            let row = drag_row(&half, *j);
            (row, Quantity::mm(0.0))
        };
        let compiled = compile(&half.tree, &joints.iter().map(zero).collect(), Vec::new());
        compiled.ok().map(|(design, graph, _)| (design, graph))
    });
    // `du` at 0 is outside of its own range: the design is refused, and `hub` is tried alone.
    let du = half.design.mech_joints.len() - 2;
    assert_eq!(asked, [vec![0, du], vec![0], vec![du]]);
    assert_eq!(drag.range(0), Some((0.0, lift())));
    assert_eq!(drag.range(du), Some((9.9, 10.0)));

    let home = drag.home().coordinates.clone();
    for to in [lift(), 0.0] {
        let there = half.set(&drag, &home, 0, to);
        assert_eq!(there.pose.coordinates[0][0], to);
        half.let_go(&drag, &there.pose);
    }
}

/// The key of the parameter that sets a joint.
fn drag_row(machine: &Machine, joint: usize) -> String {
    match &machine.report.sources[joint].set_by {
        SetBy::Parameter { key, .. } => key.clone(),
        other => panic!("{other:?}"),
    }
}

// ---- Joints that have to do with each other ----

// Value: protects=two hinges of one door that both say 30 degrees: the door can be moved, and the
// build is told to drop the second position; fails_when=only the row's value is sent (`E0776`).
#[test]
fn two_hinges_on_one_axis_with_two_positions() {
    let hung = machine(
        r#"
fn main() {
    process fdm;
    let frame = body(1); let door = body(2); door.name = "door";
    pivot(provide(frame.low, pin(), up(0mm, 0mm, 0mm)), provide(door.low, bore(), up(0mm, 0mm, 0mm)), 0deg, 110deg, 30deg);
    pivot(provide(frame.high, pin(), up(0mm, 0mm, 90mm)), provide(door.high, bore(), up(0mm, 0mm, 90mm)), 0deg, 110deg, 30deg);
    let hung = assembly(frame, door);
    emit hung;
}
"#,
    );
    let drag = hung.drag();
    assert_eq!(drag.rows().len(), 1);
    let handle = hung.grab("door", [70.0, 0.0, 40.0]);
    let to = |turn: f64| {
        [
            70.0 * turn.to_radians().cos(),
            70.0 * turn.to_radians().sin(),
            0.0,
        ]
    };
    let open = hung.pull(
        &drag,
        &drag.home().coordinates,
        &handle,
        &sight(to(80.0), ABOVE),
    );
    assert_eq!(open.end, End::Reached);
    let numbers = hung.let_go(&drag, &open.pose);
    assert_eq!(numbers.released, [1]);
    let without = Numbers {
        released: Vec::new(),
        ..numbers
    };
    let (parameters, joints) = hung.values(&drag, &without);
    let refused = compile(&hung.tree, &parameters, joints).map(|_| ());
    assert_eq!(refused, Err(vec!["E0776".to_string()]));
}

// Value: protects=a number somebody has typed, or that stood there before the drag, is not rounded,
// but for one its range does not allow, and what stands at home is numbered only on request;
// fails_when=letting go rounds every number, or gives one that the compiler refuses.
#[test]
fn an_exact_number_is_kept_where_it_may_be() {
    let flaps = machine(
        r#"
fn flaps(one: Angle, two: Angle) -> Part {
    let base = body(1); let left = body(2); let right = body(3);
    pivot(provide(base.a, pin(), up(0mm, 0mm, 0mm)), provide(left.a, bore(), up(0mm, 0mm, 0mm)), 0deg, 90deg, one);
    pivot(provide(base.b, pin(), up(200mm, 0mm, 0mm)), provide(right.b, bore(), up(200mm, 0mm, 0mm)), 0deg, 90deg, two);
    return assembly(base, left, right);
}
fn main() { process fdm; emit flaps(10deg, 20deg); }
"#,
    );
    let drag = flaps.drag();
    let home = &drag.home().coordinates;
    let numbers = |to: f64, exact: &[(usize, f64)]| {
        let there = flaps.set(&drag, home, 0, to.to_radians());
        let exact = exact.iter().copied().collect();
        let numbers = drag.let_go(&there.pose.coordinates, &exact);
        numbers.expect("a pose").expect("numbers").rows
    };
    assert_eq!(numbers(33.3333, &[]), [(0, 33.33)]);
    assert_eq!(numbers(33.3333, &[(0, 33.3333)]), [(0, 33.3333)]);
    assert_eq!(numbers(90.0, &[(0, 90.000_000_5)]), [(0, 90.0)]);
    let both = [(0, 33.3333), (1, 20.0)];
    assert_eq!(numbers(33.3333, &[(1, 20.0)]), [(0, 33.33), (1, 20.0)]);
    assert_eq!(numbers(33.3333, &both), both);

    let there = flaps.set(&drag, home, 0, 0.5).pose.coordinates;
    let moved = |a, b| drag.moved_between(a, b).expect("poses");
    let joint = drag.rows()[0].joint;
    assert_eq!(moved(home, &there), BTreeSet::from([joint]));
    assert!(moved(&there, &there).is_empty());
}

// Value: protects=joints that one parameter sets have one value in every pose, whichever is
// pulled, and one row; fails_when=they are pulled as two joints ([`Machine::judge`] compares).
#[test]
fn joints_of_one_parameter_stay_together() {
    let flaps = machine(
        r#"
fn flaps(open: Angle) -> Part {
    let base = body(1); let left = body(2); let right = body(3);
    left.name = "left"; right.name = "right";
    pivot(provide(base.a, pin(), up(0mm, 0mm, 0mm)), provide(left.a, bore(), up(0mm, 0mm, 0mm)), 0deg, 90deg, open);
    pivot(provide(base.b, pin(), up(200mm, 0mm, 0mm)), provide(right.b, bore(), up(200mm, 0mm, 0mm)), -30deg, 70deg, open);
    return assembly(base, left, right);
}
fn main() { process fdm; emit flaps(10deg); }
"#,
    );
    let drag = flaps.drag();
    assert_eq!(drag.rows().len(), 1);
    assert_eq!(drag.rows()[0].joints, [0, 1]);
    let home = &drag.home().coordinates;
    let grab = flaps.grab("left", [50.0, 0.0, 0.0]);
    let to = |turn: f64| {
        [
            50.0 * turn.to_radians().cos(),
            50.0 * turn.to_radians().sin(),
            0.0,
        ]
    };
    let pulled = flaps.pull(&drag, home, &grab, &sight(to(42.0), ABOVE));
    assert_eq!(pulled.end, End::Reached);
    assert!((pulled.pose.coordinates[1][0].to_degrees() - 42.0).abs() < 0.1);
    flaps.let_go(&drag, &pulled.pose);
    // The left one could go on to 90 degrees; the right one cannot.
    let pulled = flaps.pull(&drag, home, &grab, &sight(to(88.0), ABOVE));
    assert_eq!(pulled.end, End::Stopped { by: vec![1] });
    assert!((pulled.pose.coordinates[0][0] - 70_f64.to_radians()).abs() < 1e-6);
    let slid = flaps.set(&drag, home, 0, 55_f64.to_radians());
    assert_eq!(slid.pose.coordinates[1][0], 55_f64.to_radians());
    // The compiler lets the right one go no further than that, and not by the slack of the solver.
    let past = BTreeMap::from([(0, 70.0000005)]);
    let numbers = drag.let_go(&pulled.pose.coordinates, &past);
    let numbers = numbers.expect("a pose").expect("numbers");
    assert_eq!(numbers.rows, [(0, 70.0)]);
}

// Value: protects=a slide seen at 45 degrees stays under the pointer; fails_when=the step aims at
// a point in a plane that faces the camera, which gets it half of the way.
#[test]
fn a_slide_seen_at_45_degrees_stays_under_the_pointer() {
    let sled = machine(
        r#"
fn main() {
    process fdm;
    let track = body(1); let sled = body(2); sled.name = "sled";
    rail(provide(track.r, pin(), along(0mm, 0mm, 0mm)), provide(sled.r, bore(), along(0mm, 0mm, 0mm)), 0mm, 300mm);
    let machine = assembly(track, sled);
    emit machine;
}
"#,
    );
    let drag = sled.drag();
    let grab = sled.grab("sled", [0.0; 3]);
    let half = std::f64::consts::FRAC_1_SQRT_2;
    // 70.7 mm to the side on the screen, which are 100 mm of the track.
    let to = sight(
        [100.0 * half * half, -100.0 * half * half, 0.0],
        [half, half, 0.0],
    );
    let pulled = sled.pull(&drag, &drag.home().coordinates, &grab, &to);
    assert_eq!(pulled.end, End::Reached);
    let along = pulled.pose.coordinates[0][0];
    assert!((along - 100.0).abs() * half <= to.pixel, "{along}");
}

// Value: protects=a part that could go on in both directions is not said to be at the end of a
// range; fails_when=a limit counts as active by how its multiplier compares with the others,
// which without an active limit are all the noise of the solver.
#[test]
fn a_part_in_the_middle_of_its_range_is_at_no_end() {
    let sled = machine(
        r#"
fn main() {
    process fdm;
    let track = body(1); let sled = body(2); sled.name = "sled";
    rail(provide(track.r, pin(), along(0mm, 0mm, 0mm)), provide(sled.r, bore(), along(0mm, 0mm, 0mm)), 0mm, 300mm);
    let machine = assembly(track, sled);
    emit machine;
}
"#,
    );
    let drag = sled.drag();
    let grab = sled.grab("sled", [0.0; 3]);
    let home = &drag.home().coordinates;
    for beside in [0.5, 5.0, 50.0] {
        let pulled = sled.pull(&drag, home, &grab, &sight([100.0, beside, 0.0], ABOVE));
        assert_eq!(pulled.end, End::Stopped { by: Vec::new() }, "{beside}");
        assert!((pulled.pose.coordinates[0][0] - 100.0).abs() < 0.1);
    }
}

// Value: protects=joints of one parameter move together when a path rail is one of them: the
// parameter is a length along the path, the path rail's coordinate a travel from where its
// carriage is drawn; fails_when=the joints are given one coordinate.
#[test]
fn a_parameter_of_a_path_rail_and_another_joint_moves_both() {
    let slide = "rail(provide(track.r, pin(), along(0mm, 30mm, 0mm)), \
                 provide(sled.r, bore(), along(0mm, 30mm, 0mm)), 0mm, 100mm, s);";
    let second = "let frame = on_path(cylinder(0.2mm, 0.1mm, datum_z()), path, 30mm);\n\
                  rail_along(track, provide(sled.rail, Seat { d: 1mm }, frame), path, 10mm, 90mm, s);";
    for other in [slide, second] {
        let machine = machine(&format!(
            r#"
fn main() {{ process fdm; emit carriages(45mm); }}
fn carriages(s: Length) -> Part {{
    let path = point_path([(100.0mm * i / 4, 0mm, 0mm) for i in 0..5], (0, 0, 1));
    let track = sweep(polygon_profile([(-9mm, -3mm), (9mm, -3mm), (9mm, 0mm), (-9mm, 0mm)]), path);
    let carriage = on_path(move(box(10mm, 3mm, 10mm), -5mm, 0.5mm, -5mm), path, 40mm);
    let frame = on_path(cylinder(0.1mm, 0.1mm, datum_z()), path, 40mm);
    rail_along(track, provide(carriage.rail, Seat {{ d: 1mm }}, frame), path, 20mm, 80mm, s);
    let sled = box(5mm, 6mm, 7mm); sled.name = "sled";
    {other}
    return assembly(track, carriage, sled);
}}
"#
        ));
        let drag = machine.drag();
        assert_eq!(drag.rows().len(), 1);
        assert_eq!(drag.rows()[0].joints, [0, 1]);
        let home = drag.home().coordinates.clone();
        let lengths = |pose: &Pose| [0, 1].map(|j| drag.shown(j, pose.coordinates[j][0]));
        assert_eq!(lengths(drag.home()), [45.0, 45.0]);

        let row = drag.rows()[0].joint;
        let set = machine.set(&drag, &home, 0, drag.coordinate(row, 50.0));
        assert_eq!(set.end, End::Reached);
        assert_eq!(lengths(&set.pose), [50.0, 50.0]);
        for name in ["carriage", "sled"] {
            let grab = machine.grab(name, [0.0; 3]);
            let there = machine
                .set(&drag, &home, 0, drag.coordinate(row, 60.0))
                .pose;
            let to = sight(point(&there, &grab), ABOVE);
            let pulled = machine.pull(&drag, &home, &grab, &to);
            assert_eq!(pulled.end, End::Reached, "{name}");
            assert!((lengths(&pulled.pose)[0] - 60.0).abs() < 0.1, "{name}");
            let numbers = machine.let_go(&drag, &pulled.pose);
            assert!(!numbers.other_side);
        }
    }
}

// ---- The other kinds of joint ----

// Value: protects=a carriage on a curved path is pulled along it and its pinion rolls with it,
// which has no row; fails_when=the pinion is an unknown, or the slope of the path is taken once.
#[test]
fn a_carriage_on_a_path_takes_its_pinion_along() {
    let drive = alone(include_str!("../../../../examples/path_rail_drive.datum"));
    let drag = drive.drag();
    assert_eq!(drag.rows().len(), 1);
    let rail = drag.rows()[0].joint;
    let pinion = crate::assembly::build_graph(&drive.design).racks[0]
        .tied()
        .expect("both joints")
        .pivot;
    let home = &drag.home().coordinates;
    let (low, high) = drag.range(rail).expect("a range");
    let grab = drive.grab("carriage", [0.0; 3]);
    for to in [low, high, 0.3 * low + 0.7 * high] {
        let there = drive.set(&drag, home, 0, to);
        assert_eq!(there.pose.coordinates[rail][0], to);
        let pulled = drive.pull(&drag, home, &grab, &sight(point(&there.pose, &grab), ABOVE));
        assert_eq!(pulled.end, End::Reached);
        assert!((pulled.pose.coordinates[rail][0] - to).abs() < 0.1);
        let rolled = (pulled.pose.coordinates[pinion][0] - home[pinion][0]).abs();
        assert!(rolled > 0.5, "the pinion turned by {rolled}");
    }
    let there = drive.set(&drag, home, 0, 0.3 * low + 0.7 * high);
    let numbers = drive.let_go(&drag, &there.pose);
    // The source counts from the start of the path, the coordinate from the carriage's home.
    let shown = drag.shown(rail, there.pose.coordinates[rail][0]);
    assert!((30.0..=80.0).contains(&shown) && (numbers.rows[0].1 - shown).abs() <= 1e-3);
}

// Value: protects=a printed hinge is dragged like a pivot, along the way its leaf bends;
// fails_when=its motion is taken for a plain turn about its axis.
#[test]
fn a_printed_hinge_is_dragged_like_a_pivot() {
    let clip = alone(include_str!(
        "../../../../examples/printed_living_hinge.datum"
    ));
    let drag = clip.drag();
    assert_eq!(drag.rows().len(), 1);
    assert_eq!(drag.rows()[0].parameter.as_deref(), Some("clip.angle"));
    let grab = clip.grab("lid", [20.0, 0.0, 4.0]);
    let home = &drag.home().coordinates;
    let there = clip.set(&drag, home, 0, 17_f64.to_radians());
    let pulled = clip.pull(&drag, home, &grab, &sight(point(&there.pose, &grab), ABOVE));
    assert!((pulled.pose.coordinates[0][0].to_degrees() - 17.0).abs() < 0.1);
    clip.let_go(&drag, &pulled.pose);
    let pulled = clip.pull(&drag, home, &grab, &sight([0.0, 500.0, 0.0], ABOVE));
    assert_eq!(pulled.end, End::Stopped { by: vec![0] });
}

// ---- What comes from outside ----

// Value: protects=coordinates and numbers from a browser are checked; fails_when=a pose that does
// not close, a wrong count or no number is worked with.
#[test]
fn what_is_no_pose_is_refused() {
    let bars = four_bar("");
    let drag = bars.drag();
    let home = drag.home().coordinates.clone();
    let grab = bars.grab("left", [0.0; 3]);
    let ahead = sight([0.0; 3], ABOVE);
    let mut open = home.clone();
    open[0][0] += 0.3;
    let mut none = home.clone();
    none[0][0] = f64::NAN;
    for wrong in [open, none, home[1..].to_vec()] {
        assert_eq!(drag.pull(&wrong, &grab, &ahead), Err(Refused::NoPose));
        assert_eq!(drag.let_go(&wrong, &BTreeMap::new()), Err(Refused::NoPose));
    }
    let nobody = Grab { member: 99, ..grab };
    assert_eq!(drag.pull(&home, &nobody, &ahead), Err(Refused::NoGoal));
    assert_eq!(
        drag.pull(&home, &grab, &sight([0.0; 3], [0.0; 3])),
        Err(Refused::NoGoal)
    );
    assert_eq!(drag.set(&home, 0, f64::INFINITY), Err(Refused::NoGoal));
    assert_eq!(drag.set(&home, 7, 0.0), Err(Refused::NoGoal));
}

// Value: protects=a door on two hinges with a whole turn of range can be opened and closed from
// where the source has it; fails_when=the hinge that closes the loop reads 360 degrees there, the
// other one 0, and each blocks one direction.
#[test]
fn two_hinges_at_the_start_of_a_full_turn() {
    for at in [", 0deg", ""] {
        let hung = machine(&format!(
            r#"
fn main() {{
    process fdm;
    let frame = body(1); let door = body(2); door.name = "door";
    pivot(provide(frame.low, pin(), up(0mm, 0mm, 0mm)), provide(door.low, bore(), up(0mm, 0mm, 0mm)), 0deg, 360deg{at});
    pivot(provide(frame.high, pin(), up(0mm, 0mm, 90mm)), provide(door.high, bore(), up(0mm, 0mm, 90mm)), 0deg, 360deg{at});
    let hung = assembly(frame, door);
    emit hung;
}}
"#
        ));
        let drag = hung.drag();
        let home = &drag.home().coordinates;
        assert_eq!((home[0][0], home[1][0]), (0.0, 0.0), "{at}");
        let open = hung.set(&drag, home, 0, 80f64.to_radians());
        assert_eq!(open.end, End::Reached, "{at}");
        // Let go, and on from there, back to where it began.
        let numbers = hung.let_go(&drag, &open.pose);
        let shut = hung.set(&drag, &numbers.pose.coordinates, 0, 0.0);
        assert_eq!(shut.end, End::Reached, "{at}");
        let numbers = hung.let_go(&drag, &shut.pose);
        let again = hung.set(&drag, &numbers.pose.coordinates, 0, 80f64.to_radians());
        assert_eq!(again.end, End::Reached, "{at}");
    }
}

// Value: protects=the same door from the other end of its range, and one that opens the other way
// round, whichever hinge the source puts there; fails_when=the hinge without a position stands at
// the end of its range the door is to turn past.
#[test]
fn two_hinges_at_the_end_of_a_full_turn() {
    let up = ["up", "up"];
    let over = ["up", "down"];
    for (at, low, high, ways, to) in [
        (360.0, ", 360deg", "", up, 280.0),
        (360.0, "", ", 360deg", up, 280.0),
        (360.0, ", 360deg", ", 360deg", up, 280.0),
        (0.0, ", 0deg", "", over, 80.0),
        (360.0, ", 360deg", "", over, 280.0),
        (360.0, "", ", 0deg", over, 280.0),
        (0.0, "", ", 360deg", over, 80.0),
        (0.0, "", ", 0deg", up, 80.0),
    ] {
        let of = format!("{at}: `{low}` `{high}` {ways:?}");
        let hung = machine(&format!(
            r#"
fn down(x: Length, y: Length, z: Length) -> Solid {{ return move(rotate(cylinder(6mm, 4mm, datum_z()), 1, 0, 0, 180deg), x, y, z); }}
fn main() {{
    process fdm;
    let frame = body(1); let door = body(2); door.name = "door";
    pivot(provide(frame.low, pin(), {0}(0mm, 0mm, 0mm)), provide(door.low, bore(), {0}(0mm, 0mm, 0mm)), 0deg, 360deg{low});
    pivot(provide(frame.high, pin(), {1}(0mm, 0mm, 90mm)), provide(door.high, bore(), {1}(0mm, 0mm, 90mm)), 0deg, 360deg{high});
    let hung = assembly(frame, door);
    emit hung;
}}
"#,
            ways[0], ways[1]
        ));
        let drag = hung.drag();
        let home = &drag.home().coordinates;
        let row = drag.rows()[0].joint;
        assert!((home[row][0].to_degrees() - at).abs() < 1e-9, "{of}");
        let open = hung.set(&drag, home, 0, f64::to_radians(to));
        assert_eq!(open.end, End::Reached, "{of}");
        let numbers = hung.let_go(&drag, &open.pose);
        let shut = hung.set(&drag, &numbers.pose.coordinates, 0, at.to_radians());
        assert_eq!(shut.end, End::Reached, "{of}");
    }
}

/// Ring 60 on the base, sun 24 and a planet of 18 between them. The planet's axle turns in the carrier, about an axis that
/// points down, so the joint is seen from its other side.
const PLANETARY: &str = r#"
fn low(d: Length) -> Solid { return cylinder(d, 4mm, datum_z()); }
fn down(d: Length) -> Solid { return move(rotate(low(d), 1, 0, 0, 180deg), 21mm, 0mm, 14mm); }
fn main() {
    process fdm;
    let ring = ring_gear(1mm, 60, 20deg, 4mm, 72mm, 0deg, 0.05mm);
    let base = fuse(cylinder(72mm, 3mm, datum_z()), ring, cylinder(4mm, 20mm, datum_z())); base.name = "base";
    let teeth = rotate(spur_gear(1mm, 24, 20deg, 4mm, 0.05mm), 0, 0, 1, 7.5deg);
    let sun = cut(teeth, low(4.6mm)); sun.name = "sun";
    let carrier = move(cylinder(56mm, 4mm, datum_z()), 0mm, 0mm, 10mm); carrier.name = "carrier";
    let planet = fuse(move(spur_gear(1mm, 18, 20deg, 4mm, 0.05mm), 21mm, 0mm, 0mm), down(4mm)); planet.name = "planet";
    let high = move(low(4mm), 0mm, 0mm, 10mm);
    pivot(provide(base.c, Seat { d: 4mm }, high), provide(carrier.c, Seat { d: 4.6mm }, high), 0deg, 360deg);
    pivot(provide(base.s, Seat { d: 4mm }, low(4mm)), provide(sun.s, Seat { d: 4.6mm }, low(4mm)));
    pivot(provide(planet.p, Seat { d: 4mm }, down(4mm)), provide(carrier.p, Seat { d: 4.6mm }, down(4mm)));
    gear_drive(sun, planet);
    gear_drive(ring, planet);
    emit assembly(base, carrier, sun, planet);
}
"#;

// Value: protects=the page is told how far every gear has turned, whole turns with it, the right way round also for a joint
// that is seen from its other side; fails_when=a turn is read off the frames, or its sense is that of the joint;
// why_new=#640; seam=Drag
#[test]
fn a_glide_tree_counts_the_turns_of_every_gear_640() {
    let machine = machine(PLANETARY);
    let drag = machine.drag();
    let edges: Vec<GlideEdge> = drag.glide_tree().collect();
    let home = &drag.home().coordinates;
    let edge = |name: &str| {
        let member = machine.member(name);
        edges.iter().find(|e| e.child == member).expect("an edge")
    };
    // Willis with the ring held: the sun turns 1 + 60 / 24 times for the carrier, the planet 60 / 18 times back
    // against it. About +Z that is; its axis here points down.
    let wanted = [
        ("carrier", "base", 1.0, 1.0),
        ("sun", "base", 1.0, 3.5),
        ("planet", "carrier", -1.0, 60.0 / 18.0),
    ];
    for degrees in [30.0, 100.0, 360.0] {
        let turned: f64 = f64::to_radians(degrees);
        let mut there = home.clone();
        there[0][0] = turned;
        let pose = drag.pose_of(&there).expect("a pose");
        for (name, parent, up, ratio) in wanted {
            let edge = edge(name);
            assert_eq!(edge.parent, machine.member(parent));
            assert!((edge.axis[2] - up).abs() < 1e-12, "{name}: {:?}", edge.axis);
            let by = edge.turned(home, &pose.coordinates);
            assert!(
                (by - ratio * turned).abs() < 1e-9,
                "{name}: {by} for {turned}"
            );
            let back = edge.turned(&pose.coordinates, home);
            assert!((back + by).abs() < 1e-12, "{name}: {back}");
        }
        // And it is where the parts are: the planet's far tooth, turned about the middle and about its own pin by hand.
        let planet = pose.members[machine.member("planet")].expect("placed");
        let home = drag.home().members[machine.member("planet")].expect("placed");
        let own = turned - 60.0 / 18.0 * turned;
        let got = planet.compose(&home.inverse()).apply([31.0, 0.0, 0.0]);
        let want = [
            21.0 * turned.cos() + 10.0 * own.cos(),
            21.0 * turned.sin() + 10.0 * own.sin(),
            0.0,
        ];
        let off = (0..3).map(|k| (got[k] - want[k]).abs()).fold(0.0, f64::max);
        assert!(off < 1e-9, "{degrees}: {got:?}, by hand {want:?}");
    }
}

// Value: protects=a train without a range stays where it was let go; fails_when=its first gear is numbered within half a turn,
// after which the gears behind it stand elsewhere; why_new=new; seam=Drag::let_go
#[test]
fn a_train_is_let_go_where_it_was_pulled_to() {
    // 24 teeth on 18: the second gear stands as before after three turns of the first one, not after one.
    let of = [("a", 24, 0.0, 0.0, ""), ("b", 18, 10.0, 21.1, "")];
    let source = crate::mechanism::gears::tests::wheels(&of, "    gear_drive(a, b);");
    let machine = alone(&source);
    let drag = machine.drag();
    let home = &drag.home().coordinates;
    let first = |numbers: &Numbers| numbers.rows[0].1;
    for (pulled, told) in [
        (100.0, 100.0),
        (370.0, 370.0),
        (-500.0, -500.0),
        (1090.0, 10.0),
    ] {
        let there = machine.set(&drag, home, 0, f64::to_radians(pulled));
        assert_eq!(there.end, End::Reached, "{pulled}");
        let numbers = machine.let_go(&drag, &there.pose);
        assert!(
            (first(&numbers) - told).abs() < 1e-6,
            "{pulled}: {numbers:?}"
        );
        for (is, was) in numbers.pose.members.iter().zip(&there.pose.members) {
            assert!(far(is, was) < 1e-3, "{pulled}: {is:?} {was:?}");
        }
    }
    // A pivot that turns nothing else is numbered as it always was.
    let of = [("a", 24, 0.0, 0.0, ""), ("b", 18, 10.0, 61.1, "")];
    let machine = alone(&crate::mechanism::gears::tests::wheels(&of, ""));
    let drag = machine.drag();
    let there = machine.set(&drag, &drag.home().coordinates, 0, f64::to_radians(370.0));
    let numbers = machine.let_go(&drag, &there.pose);
    assert!((first(&numbers) - 10.0).abs() < 1e-6, "{numbers:?}");
}

#[test]
fn pulling_either_jaw_moves_the_other_back() {
    let machine = alone(include_str!("../../../../examples/rack_gripper.datum"));
    let drag = machine.drag();
    assert_eq!(drag.rows().len(), 1);
    let home = drag.home();
    for (name, other) in [("left", "right"), ("right", "left")] {
        let grab = machine.grab(name, [0.0; 3]);
        let to = sight([1.5, 0.0, 0.0], ABOVE);
        let moved = machine.pull(&drag, &home.coordinates, &grab, &to);
        assert_eq!(moved.end, End::Reached);
        let opposite = machine.grab(other, [0.0; 3]);
        assert!((point(&moved.pose, &opposite)[0] + 1.5).abs() < 0.05);
        assert!(!machine.let_go(&drag, &moved.pose).other_side);
    }
}

#[test]
fn pose_of_rejects_an_unreachable_rack() {
    let machine = alone(include_str!("../../../../examples/rack_gripper.datum"));
    let drag = machine.drag();
    let mut q = drag.home().coordinates.clone();
    for sign in [-1.0, 1.0] {
        q[0][0] = sign;
        let pose = drag.pose_of(&q).expect("at the stops");
        assert!((pose.coordinates[2][0] - 6.0 * sign).abs() < 1e-9);
        // 1.01 rad at r = 6 mm asks each jaw for 6.06 mm.
        q[0][0] = 1.01 * sign;
        assert!(matches!(drag.pose_of(&q), Err(Refused::NoPose)));
        assert!(drag.let_go(&q, &BTreeMap::new()).is_err());
    }
}
