use std::collections::BTreeMap;

use super::*;
use crate::module::tests::TempTree;
use crate::pipeline::{compile_loaded, compile_loaded_with_joints, CompileResult, Phase};
use crate::units::Quantity;

/// Posts, each with a hub that turns on it. Their feet hold the posts to each other, or to a plate.
const PARTS: &str = r#"
struct Seat { d: Length }
struct Axle { d: Length }
struct Foot { d: Length }
pub struct Cfg { lean: Angle }
pub fn cfg(lean: Angle = 7deg) -> Cfg { return Cfg { lean: lean }; }
context c: Cfg = cfg();

pub fn on_the_ground(part: Solid) -> Solid {
    provide(part.foot, Foot { d: 1mm }, box(1mm, 1mm, 1mm));
    return part;
}
pub fn post(x: Length) -> Solid {
    let p = move(cylinder(8mm, 30mm, datum_z()), x, 0mm, 0mm);
    provide(p.axis, Axle { d: 8mm }, p);
    return on_the_ground(p);
}
pub fn hub(x: Length) -> Solid {
    let mark = move(cylinder(8.3mm, 6mm, datum_z()), x, 0mm, 12mm);
    let body = cut(move(box(20mm, 20mm, 6mm), x - 10mm, -10mm, 12mm), mark);
    provide(body.axis, Seat { d: 8.3mm }, mark);
    return body;
}
"#;

fn module(main: &str) -> TempTree {
    let tree = TempTree::new();
    tree.write("main.datum", &format!("{PARTS}\n{main}"));
    tree
}

fn compile(tree: &TempTree, values: &[(JointName, JointValue)]) -> CompileResult {
    let entry = tree.path("main.datum");
    let loaded = crate::module::load(&entry);
    let request = JointRequest {
        parameters: crate::tune::discover(&loaded),
        values: values.to_vec().into(),
    };
    compile_loaded_with_joints(loaded, &entry, &request, &None)
}

fn report(result: &CompileResult) -> &JointReport {
    assert!(result.accepted(), "{:#?}", result.diagnostics);
    result.joints.as_ref().expect("asked for")
}

/// Each joint's source as `parameter KEY`, `constant TEXT`, `formula TEXT` or `none`.
fn set_by(result: &CompileResult) -> Vec<String> {
    let text = |at: &Span| result.source[at.start..at.end].to_string();
    (report(result).sources.iter())
        .map(|s| match &s.set_by {
            SetBy::Nothing => "none".to_string(),
            SetBy::Constant { at } => format!("constant {}", text(at)),
            SetBy::Formula { text, .. } => format!("formula {text}"),
            SetBy::Parameter { key, .. } => format!("parameter {key}"),
        })
        .collect()
}

/// `fn main` emitting one machine of `n` pivots, the poses as `poses` writes them.
fn machine(params: &str, body: &str, poses: &[&str]) -> String {
    let mut parts = Vec::new();
    let mut joints = String::new();
    for (i, pose) in poses.iter().enumerate() {
        let x = 40 * i;
        joints += &format!("    let a{i} = post({x}mm);\n    let h{i} = hub({x}mm);\n");
        joints += &format!("    pivot(a{i}.axis, h{i}.axis{pose});\n");
        if i > 0 {
            joints += &format!("    glue(a0.foot, a{i}.foot);\n");
        }
        parts.push(format!("a{i}, h{i}"));
    }
    format!(
        "pub fn machine({params}) -> Part {{\n{body}{joints}    return assembly({});\n}}\n",
        parts.join(", ")
    )
}

const MAIN: &str = "fn main() {\n    process fdm;\n    emit machine();\n}\n";

// Value: protects=a joint set by a parameter unchanged carries the parameter panel's key;
// fails_when=an argument, `let`, default, context or struct field on the way loses it.
#[test]
fn a_number_handed_on_keeps_its_parameter() {
    let source = machine(
        "turn: Angle = 10deg, other: Angle = 20deg, unit: Cfg = cfg(lean: 30deg)",
        "    let held = other;\n    let again = one(turn);\n",
        &[
            ", -90deg, 90deg, turn",
            ", -90deg, 90deg, held",
            ", -90deg, 90deg, again",
            ", -90deg, 90deg, c.lean",
            ", -90deg, 90deg, unit.lean",
        ],
    );
    let tree = module(&format!(
        "fn one(a: Angle) -> Angle {{ return a; }}\n{source}{MAIN}"
    ));
    let result = compile(&tree, &[]);
    assert_eq!(
        set_by(&result),
        [
            "parameter machine.turn",
            "parameter machine.other",
            "parameter machine.turn",
            "parameter c.lean",
            "parameter machine.unit.lean",
        ]
    );
    assert_eq!(report(&result).by_parameter()["machine.turn"], [0, 2]);
}

// Value: protects=a position no parameter sets directly is told apart, with its formula;
// fails_when=arithmetic on a parameter is taken for the parameter, or a literal for a formula.
#[test]
fn constants_formulas_and_no_position() {
    let source = machine(
        "turn: Angle = 10deg",
        "    let fixed = 5deg;\n",
        &[
            ", -90deg, 90deg, turn / 2",
            ", -90deg, 90deg, -(turn)",
            ", -90deg, 90deg, -15deg",
            ", -90deg, 90deg, fixed",
            ", -90deg, 90deg",
            "",
        ],
    );
    let tree = module(&format!("{source}{MAIN}"));
    let result = compile(&tree, &[]);
    assert_eq!(
        set_by(&result),
        [
            "formula turn / 2",
            "formula -(turn)",
            "constant -15deg",
            "constant 5deg",
            "none",
            "none",
        ]
    );
    let sources = &report(&result).sources;
    let at = sources[0].position.expect("given");
    assert_eq!(&result.source[at.start..at.end], "turn / 2");
    assert_eq!(sources[4].position, None);
    let joint = sources[4].joint;
    assert!(result.source[joint.start..joint.end].starts_with("pivot(a4"));
}

// Value: protects=joints made by one line are named apart and share the parameter that sets
// them; fails_when=a name is per source line, or two emits of one name are not numbered.
#[test]
fn one_line_makes_several_joints_and_two_emits_are_numbered() {
    let tree = module(
        r#"
fn pair(plate: Solid, x: Length, turn: Angle) -> Part {
    let a = post(x);
    let h = hub(x);
    glue(plate.foot, a.foot);
    pivot(a.axis, h.axis, -90deg, 90deg, turn);
    return assembly(a, h);
}
pub fn machine(turn: Angle = 10deg) -> Part {
    let plate = on_the_ground(move(box(60mm, 20mm, 3mm), -10mm, -10mm, -3mm));
    let left = pair(plate, 0mm, turn);
    let right = pair(plate, 40mm, turn);
    return assembly(plate, left, right);
}
fn main() {
    process fdm;
    emit machine();
    emit machine(turn: 20deg);
}
"#,
    );
    let result = compile(&tree, &[]);
    let names: Vec<String> = (report(&result).names.iter())
        .map(|(n, _)| n.to_string())
        .collect();
    assert_eq!(
        names,
        [
            "the joint between `left/a` and `left/h` of `machine`",
            "the joint between `right/a` and `right/h` of `machine`",
            "the joint between `left/a` and `left/h` of `machine` (number 2)",
            "the joint between `right/a` and `right/h` of `machine` (number 2)",
        ]
    );
    let by = report(&result).by_parameter();
    assert_eq!(by.len(), 2, "{by:?}");
    assert!(by.values().all(|joints| joints.len() == 2));
}

/// One hub held by two pivots on one axis, both of which say 30 deg.
const TWICE: &str = r#"
pub fn machine() -> Part {
    let a = post(0mm);
    let h = hub(0mm);
    pivot(a.axis, h.axis, -90deg, 90deg, 30deg);
    pivot(a.axis, h.axis, -90deg, 90deg, 30deg);
    return assembly(a, h);
}
fn main() { process fdm; emit machine(); }
"#;

fn codes(result: &CompileResult) -> Vec<&str> {
    (result.diagnostics.iter())
        .filter(|d| d.severity == crate::diag::Severity::Error)
        .filter_map(|d| d.code.as_deref())
        .collect()
}

// Value: protects=the machine is solved and checked at the given positions; fails_when=the
// values come after the solver, "released" keeps the source's position, or a range is not held.
#[test]
fn given_and_released_positions() {
    let tree = module(TWICE);
    let plain = compile(&tree, &[]);
    let names = report(&plain).names.clone();
    assert_eq!((names[0].0.number, names[1].0.number), (1, 2), "{names:?}");
    let (first, second) = (names[0].0.clone(), names[1].0.clone());
    let turned = JointValue::Position(40f64.to_radians());

    let alone = compile(&tree, &[(first.clone(), turned)]);
    assert_eq!(codes(&alone), ["E0776"], "{:#?}", alone.diagnostics);

    let both = compile(
        &tree,
        &[
            (first.clone(), turned),
            (second.clone(), JointValue::Released),
        ],
    );
    let design = both.design.as_ref().expect("accepted");
    assert!(both.accepted(), "{:#?}", both.diagnostics);
    assert_eq!(design.mech_joints[0].at, Some(40f64.to_radians()));
    assert_eq!(design.mech_joints[1].at, None);

    let outside = compile(&tree, &[(first, JointValue::Position(2.0))]);
    assert_eq!(codes(&outside), ["E0773"], "{:#?}", outside.diagnostics);
}

// Value: protects=a value whose joint is gone is told to the caller and is no error;
// fails_when=it is dropped silently or rejects the design.
#[test]
fn an_unknown_name_comes_back_as_gone() {
    let tree = module(TWICE);
    let unknown = JointName {
        assembly: "machine".into(),
        copy: 2,
        copies: 2,
        members: ["a".into(), "h".into()],
        number: 1,
        angular: true,
    };
    let result = compile(&tree, &[(unknown.clone(), JointValue::Position(1.0))]);
    assert_eq!(report(&result).gone, [unknown]);
}

// Value: protects=a value for the first of two assemblies of one name is not given to another one
// when an `emit` is added or taken away; fails_when=a name does not hold how many there are.
#[test]
fn another_number_of_emits_makes_other_names() {
    let tree = module(TWICE);
    let first = report(&compile(&tree, &[])).names[0].0.clone();
    let emits = TWICE.replace("emit machine();", "emit machine(); emit machine();");
    let two = module(&emits);
    let result = compile(&two, &[(first.clone(), JointValue::Released)]);
    let names = &report(&result).names;
    assert_eq!((names[0].0.copy, names[0].0.copies), (1, 2));
    assert_eq!(report(&result).gone, [first]);
}

// Value: protects=what is typed for a `rail_along` is the length along its path, as in the source;
// fails_when=it is taken for the travel from where the carriage is drawn.
#[test]
fn a_length_along_a_path_is_given_as_the_source_writes_it() {
    let machine = |at: &str| {
        module(&format!(
            "fn main() {{ process fdm; emit machine(); }}\nfn machine() -> Part {{\n\
             let path = point_path([(100.0mm * i / 4, 0mm, 0mm) for i in 0..5], (0, 0, 1));\n\
             let track = sweep(polygon_profile([(-9mm, -3mm), (9mm, -3mm), (9mm, 0mm), (-9mm, 0mm)]), path);\n\
             let carriage = on_path(move(box(10mm, 3mm, 10mm), -5mm, 0.5mm, -5mm), path, 40mm);\n\
             let frame = on_path(cylinder(0.1mm, 0.1mm, datum_z()), path, 40mm);\n\
             rail_along(track, provide(carriage.rail, Seat {{ d: 1mm }}, frame), path, 20mm, 80mm{at});\n\
             return assembly(track, carriage);\n}}\n"
        ))
    };
    let at = |result: &CompileResult| result.design.as_ref().expect("a design").mech_joints[0].at;
    let written = compile(&machine(", 55mm"), &[]);
    assert_eq!(at(&written), Some(15.0));
    let (name, _) = report(&written).names[0].clone();
    let typed = JointValue::typed("55mm", "mm").expect("a length");
    let given = compile(&machine(""), &[(name, typed)]);
    assert_eq!(at(&given), at(&written));
    assert!(JointValue::typed("55deg", "mm").is_err());

    // Refused, it is said in the same lengths.
    let past = JointValue::typed("80.0001mm", "mm").expect("a length");
    let refused = compile(&machine(""), &[(report(&written).names[0].0.clone(), past)]);
    assert_eq!(codes(&refused), ["E0773"], "{:#?}", refused.diagnostics);
    let message = &refused.diagnostics[0].message;
    let said = "`at` = 80.0001mm of `rail_along` lies outside its range 20mm .. 80mm";
    assert!(message.contains(said), "{message}");
}

// Value: protects=asking about the joints changes nothing of the design; fails_when=recording
// where numbers were written changes a value, a diagnostic or the IR.
#[test]
fn asking_changes_nothing() {
    let source = machine(
        "turn: Angle = 10deg, n: Count = 2",
        "    let t = [turn * i for i in 0..n];\n",
        &[", -90deg, 90deg, t[1]", ", -90deg, 90deg, turn"],
    );
    let tree = module(&format!("{source}{MAIN}"));
    let entry = tree.path("main.datum");
    let plain = compile_loaded(
        crate::module::load(&entry),
        &entry,
        Phase::Check,
        &BTreeMap::<String, Quantity>::new(),
        &None,
    );
    let asked = compile(&tree, &[]);
    assert_eq!(plain.diagnostics, asked.diagnostics);
    assert_eq!(
        format!("{:?}", plain.design.expect("accepted")),
        format!("{:?}", asked.design.expect("accepted"))
    );
    assert!(plain.joints.is_none());
}

// Value: protects=the names survive the trip to a child process; fails_when=the values are
// written as a map, which has no text keys.
#[test]
fn joint_values_are_written_and_read() {
    let name = JointName {
        assembly: "m".into(),
        copy: 1,
        copies: 1,
        members: ["a".into(), "b".into()],
        number: 1,
        angular: true,
    };
    let values: JointValues = vec![(name, JointValue::Position(0.5))].into();
    let text = serde_json::to_string(&values).expect("written");
    assert_eq!(
        serde_json::from_str::<JointValues>(&text).expect("read"),
        values
    );
}

// Value: protects=a `rest` has no position to set, so it gets no name; fails_when=a row is
// offered for it.
#[test]
fn a_rest_has_no_name() {
    let tree = module(
        r#"
fn main() {
    process fdm;
    let a = post(0mm);
    let b = post(40mm);
    rest(a.axis, b.axis);
    emit assembly(a, b);
}
"#,
    );
    let result = compile(&tree, &[]);
    assert!(report(&result).names.is_empty());
    // Its slides along X and Y and its turn: nothing sets any of them.
    assert_eq!(set_by(&result), ["none", "none", "none"]);
}

/// The value and source of the position of the first joint of an example.
fn first_of_example(name: &str, edit: (&str, &str)) -> (Vec<String>, Option<f64>) {
    let path = format!("{}/../../examples/{name}", env!("CARGO_MANIFEST_DIR"));
    let source = std::fs::read_to_string(path).expect("the example");
    assert!(source.contains(edit.0), "{name} has changed");
    let tree = TempTree::new();
    tree.write("main.datum", &source.replace(edit.0, edit.1));
    let result = compile(&tree, &[]);
    let at = result.design.as_ref().and_then(|d| d.mech_joints[0].at);
    (set_by(&result), at)
}

// Value: protects=the pose of a flexure and of a rail along a path, which their own forms read,
// carries its parameter too; fails_when=one of them takes another argument for the pose.
#[test]
fn a_flexure_and_a_path_rail_tell_their_parameter() {
    let (set, at) = first_of_example("printed_living_hinge.datum", ("\n", "\n"));
    assert_eq!(set, ["parameter clip.angle"]);
    assert_eq!(at, Some(10f64.to_radians()));
    let (set, at) = first_of_example(
        "path_rail_drive.datum",
        ("30.0mm, 80.0mm);", "30.0mm, 80.0mm, 30.0mm + 5mm);"),
    );
    assert_eq!(set[0], "constant 30.0mm + 5mm");
    assert!(at.is_some());
}

// Value: protects=an angle given to a pivot is never a travel of the slide that has its place after
// an edit; fails_when=both have one name, and the slide goes 1.5708 mm.
#[test]
fn a_value_for_a_turn_is_not_given_to_a_travel() {
    let pivot = module(TWICE);
    let turns = report(&compile(&pivot, &[])).names[0].0.clone();
    let slide = module(
        "fn main() {\n    process fdm;\n    emit machine();\n}\n\
         pub fn machine() -> Part {\n    let a = post(0mm);\n    let h = hub(0mm);\n    \
         slide(a.axis, h.axis, 0mm, 10mm);\n    return assembly(a, h);\n}\n",
    );
    let quarter = JointValue::Position(90f64.to_radians());
    let result = compile(&slide, &[(turns.clone(), quarter)]);
    let (names, design) = (&report(&result).names, result.design.as_ref().unwrap());
    assert_eq!(names[0].0.members, turns.members);
    assert_eq!(report(&result).gone, [turns]);
    assert_eq!(design.mech_joints[0].at, None);
}

// Value: protects=a section view beside the machine has the parts where the given position puts them, as if the source had
// it; fails_when=the seats of a group inside a part are found before the position is given, and that view is E0338.
#[test]
fn a_view_beside_the_machine_takes_a_given_position_too() {
    let main = |at: &str| {
        module(&format!(
            "fn main() {{
    process fdm;
    let a = post(0mm);
    let h = hub(0mm);
    pivot(a.axis, h.axis, -90deg, 90deg{at});
    emit assembly(a, h);
    emit cut(union(a, h), move(box(60mm, 60mm, 60mm), 0mm, 0mm, 15mm));
}}
"
        ))
    };
    let source = main(", 10deg");
    let plain = compile(&source, &[]);
    let [(name, _)] = &report(&plain).names[..] else {
        panic!("one joint");
    };
    let shapes = |result: &CompileResult| -> Vec<_> {
        assert!(result.accepted(), "{:#?}", result.diagnostics);
        let shapes = result.design.iter().flat_map(|d| &d.shapes);
        shapes.map(|s| (s.kind.clone(), s.inputs.clone())).collect()
    };
    for (value, written) in [
        (JointValue::typed("40deg", "deg").unwrap(), ", 40deg"),
        (JointValue::typed("-90deg", "deg").unwrap(), ", -90deg"),
        (JointValue::Released, ""),
    ] {
        let given = compile(&source, &[(name.clone(), value)]);
        let written = compile(&main(written), &[]);
        assert_eq!(shapes(&given), shapes(&written));
    }
}
